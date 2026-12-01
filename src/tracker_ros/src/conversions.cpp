#include "tracker_ros/conversions.hpp"

#include <cmath>
#include <iomanip>
#include <sstream>
#include <string>

#include "tracker_core/kalman_filter.hpp"

namespace tracker_ros {

using tracker_core::kH;
using tracker_core::kL;
using tracker_core::kVx;
using tracker_core::kVy;
using tracker_core::kVz;
using tracker_core::kW;
using tracker_core::kX;
using tracker_core::kY;
using tracker_core::kYaw;
using tracker_core::kZ;

namespace {

constexpr double kTextHeightM = 1.0;  // m, size of the id label in RViz
constexpr double kTextOffsetM = 1.0;  // m, label height above the box top

// Distinct, stable colour per track id: the hue advances by the golden
// ratio, so consecutive ids get far-apart colours. An id switch is then
// visible in RViz as a colour change.
std_msgs::msg::ColorRGBA color_from_id(int id) {
  const double hue = std::fmod(id * 0.618033988749895, 1.0);  // [0, 1)
  // HSV -> RGB with saturation = value = 1.
  const double h6 = hue * 6.0;
  const double x = 1.0 - std::abs(std::fmod(h6, 2.0) - 1.0);
  double r = 0.0;
  double g = 0.0;
  double b = 0.0;
  switch (static_cast<int>(h6)) {
    case 0: r = 1.0; g = x; break;
    case 1: r = x; g = 1.0; break;
    case 2: g = 1.0; b = x; break;
    case 3: g = x; b = 1.0; break;
    case 4: r = x; b = 1.0; break;
    default: r = 1.0; b = x; break;
  }
  std_msgs::msg::ColorRGBA c;
  c.r = static_cast<float>(r);
  c.g = static_cast<float>(g);
  c.b = static_cast<float>(b);
  c.a = 0.8F;
  return c;
}

geometry_msgs::msg::Pose pose_from_state(const tracker_core::StateVector& x) {
  geometry_msgs::msg::Pose pose;
  pose.position.x = x(kX);
  pose.position.y = x(kY);
  pose.position.z = x(kZ);
  pose.orientation = quaternion_from_yaw(x(kYaw));
  return pose;
}

}  // namespace

double yaw_from_quaternion(const geometry_msgs::msg::Quaternion& q) {
  // z-component of the ZYX Euler angles; exact for a pure rotation around z,
  // where it reduces to 2 * atan2(z, w).
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

geometry_msgs::msg::Quaternion quaternion_from_yaw(double yaw) {
  geometry_msgs::msg::Quaternion q;
  q.x = 0.0;
  q.y = 0.0;
  q.z = std::sin(yaw / 2.0);
  q.w = std::cos(yaw / 2.0);
  return q;
}

double stamp_to_seconds(const builtin_interfaces::msg::Time& stamp) {
  return static_cast<double>(stamp.sec) + static_cast<double>(stamp.nanosec) * 1e-9;
}

std::optional<tracker_core::Detection> detection_from_msg(
    const vision_msgs::msg::Detection3D& msg) {
  if (msg.results.empty()) {
    return std::nullopt;
  }
  const auto& center = msg.bbox.center;
  const auto& size = msg.bbox.size;

  tracker_core::Detection d;
  d.z << center.position.x, center.position.y, center.position.z,
      yaw_from_quaternion(center.orientation), size.x, size.y, size.z;  // l, w, h
  d.class_name = msg.results[0].hypothesis.class_id;
  d.score = msg.results[0].hypothesis.score;
  return d;
}

vision_msgs::msg::Detection3D track_to_msg(const tracker_core::Track& track,
                                           const std_msgs::msg::Header& header) {
  const tracker_core::StateVector& x = track.kf.state();

  vision_msgs::msg::Detection3D msg;
  msg.header = header;
  msg.id = std::to_string(track.id);
  msg.bbox.center = pose_from_state(x);
  msg.bbox.size.x = x(kL);
  msg.bbox.size.y = x(kW);
  msg.bbox.size.z = x(kH);

  vision_msgs::msg::ObjectHypothesisWithPose hypothesis;
  hypothesis.hypothesis.class_id = track.class_name;
  hypothesis.hypothesis.score = track.score;
  hypothesis.pose.pose = msg.bbox.center;
  msg.results.push_back(hypothesis);
  return msg;
}

visualization_msgs::msg::MarkerArray tracks_to_markers(
    const std::vector<tracker_core::Track>& tracks, const std_msgs::msg::Header& header) {
  visualization_msgs::msg::MarkerArray array;

  // DELETEALL first: tracks die, and without it their markers would stay
  // in RViz forever. First, otherwise it would delete this frame's markers too.
  visualization_msgs::msg::Marker clear;
  clear.header = header;
  clear.action = visualization_msgs::msg::Marker::DELETEALL;
  array.markers.push_back(clear);

  for (const tracker_core::Track& track : tracks) {
    const tracker_core::StateVector& x = track.kf.state();

    visualization_msgs::msg::Marker box;
    box.header = header;
    box.ns = "tracks";
    box.id = track.id;  // marker id = track id, unique within the namespace
    box.type = visualization_msgs::msg::Marker::CUBE;
    box.action = visualization_msgs::msg::Marker::ADD;
    box.pose = pose_from_state(x);
    box.scale.x = x(kL);
    box.scale.y = x(kW);
    box.scale.z = x(kH);
    box.color = color_from_id(track.id);
    array.markers.push_back(box);

    visualization_msgs::msg::Marker text;
    text.header = header;
    text.ns = "track_ids";
    text.id = track.id;
    text.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    text.action = visualization_msgs::msg::Marker::ADD;
    text.pose.position.x = x(kX);
    text.pose.position.y = x(kY);
    text.pose.position.z = x(kZ) + x(kH) / 2.0 + kTextOffsetM;
    text.pose.orientation.w = 1.0;
    text.scale.z = kTextHeightM;  // TEXT uses only scale.z (letter height)
    text.color.r = 1.0F;
    text.color.g = 1.0F;
    text.color.b = 1.0F;
    text.color.a = 1.0F;
    text.text = std::to_string(track.id);
    array.markers.push_back(text);
  }
  return array;
}

int64_t seconds_to_microseconds(double t) { return std::llround(t * 1e6); }

std::string frame_to_json_line(int64_t timestamp_us,
                               const std::vector<tracker_core::Track>& tracks) {
  std::ostringstream out;
  // Fixed notation, 6 decimals: 1 um on positions, never an exponent.
  out << std::fixed << std::setprecision(6);
  out << "{\"timestamp_us\": " << timestamp_us << ", \"tracks\": [";
  for (std::size_t i = 0; i < tracks.size(); ++i) {
    const tracker_core::Track& t = tracks[i];
    const tracker_core::StateVector& x = t.kf.state();
    if (i > 0) {
      out << ", ";
    }
    out << "{\"id\": " << t.id << ", \"class\": \"" << t.class_name << "\""
        << ", \"score\": " << t.score << ", \"x\": " << x(kX) << ", \"y\": " << x(kY)
        << ", \"z\": " << x(kZ) << ", \"yaw\": " << x(kYaw) << ", \"l\": " << x(kL)
        << ", \"w\": " << x(kW) << ", \"h\": " << x(kH) << ", \"vx\": " << x(kVx)
        << ", \"vy\": " << x(kVy) << ", \"vz\": " << x(kVz) << "}";
  }
  out << "]}";
  return out.str();
}

}  // namespace tracker_ros
