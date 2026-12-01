#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <vector>

#include "tracker_ros/conversions.hpp"

namespace tracker_ros {
namespace {

using tracker_core::kH;
using tracker_core::kL;
using tracker_core::kPi;
using tracker_core::kW;
using tracker_core::kX;
using tracker_core::kY;
using tracker_core::kYaw;
using tracker_core::kZ;
using visualization_msgs::msg::Marker;

TEST(Quaternion, ZeroYawIsIdentity) {
  const auto q = quaternion_from_yaw(0.0);
  EXPECT_DOUBLE_EQ(q.w, 1.0);
  EXPECT_DOUBLE_EQ(q.x, 0.0);
  EXPECT_DOUBLE_EQ(q.y, 0.0);
  EXPECT_DOUBLE_EQ(q.z, 0.0);
}

// Round trip on the whole circle, including values close to +-pi.
TEST(Quaternion, YawRoundTrip) {
  for (double yaw = -3.1; yaw <= 3.1; yaw += 0.2) {
    EXPECT_NEAR(yaw_from_quaternion(quaternion_from_yaw(yaw)), yaw, 1e-12) << "yaw " << yaw;
  }
}

// The field order of geometry_msgs/Quaternion is x, y, z, w (nuScenes is
// w, x, y, z): a 90 degree turn around z has z = w = sqrt(2) / 2.
TEST(Quaternion, NinetyDegreesFromNamedFields) {
  geometry_msgs::msg::Quaternion q;
  q.z = std::sqrt(0.5);
  q.w = std::sqrt(0.5);
  EXPECT_NEAR(yaw_from_quaternion(q), kPi / 2.0, 1e-12);
}

TEST(Stamp, ToSeconds) {
  builtin_interfaces::msg::Time stamp;
  stamp.sec = 1533151603;  // nuScenes-like epoch seconds
  stamp.nanosec = 500000000;
  EXPECT_DOUBLE_EQ(stamp_to_seconds(stamp), 1533151603.5);
}

vision_msgs::msg::Detection3D make_msg() {
  vision_msgs::msg::Detection3D msg;
  msg.bbox.center.position.x = 10.0;
  msg.bbox.center.position.y = -5.0;
  msg.bbox.center.position.z = 1.0;
  msg.bbox.center.orientation = quaternion_from_yaw(0.7);
  msg.bbox.size.x = 4.5;  // length
  msg.bbox.size.y = 1.9;  // width
  msg.bbox.size.z = 1.6;  // height
  vision_msgs::msg::ObjectHypothesisWithPose h;
  h.hypothesis.class_id = "car";
  h.hypothesis.score = 0.8;
  msg.results.push_back(h);
  return msg;
}

TEST(DetectionFromMsg, FieldsAndSizeOrder) {
  const auto d = detection_from_msg(make_msg());
  ASSERT_TRUE(d.has_value());
  EXPECT_DOUBLE_EQ(d->z(kX), 10.0);
  EXPECT_DOUBLE_EQ(d->z(kY), -5.0);
  EXPECT_DOUBLE_EQ(d->z(kZ), 1.0);
  EXPECT_NEAR(d->z(kYaw), 0.7, 1e-12);
  EXPECT_DOUBLE_EQ(d->z(kL), 4.5);  // size.x is the length, not the width
  EXPECT_DOUBLE_EQ(d->z(kW), 1.9);
  EXPECT_DOUBLE_EQ(d->z(kH), 1.6);
  EXPECT_EQ(d->class_name, "car");
  EXPECT_DOUBLE_EQ(d->score, 0.8);
}

TEST(DetectionFromMsg, NoHypothesisIsRejected) {
  vision_msgs::msg::Detection3D msg = make_msg();
  msg.results.clear();
  EXPECT_FALSE(detection_from_msg(msg).has_value());
}

tracker_core::Track make_track(int id) {
  const auto d = detection_from_msg(make_msg());
  tracker_core::Track t{id, d->class_name,
                        tracker_core::KalmanFilter(d->z, tracker_core::KalmanParams::defaults())};
  t.score = d->score;
  return t;
}

// Detection3D -> Track -> Detection3D gives back the same box.
TEST(TrackToMsg, RoundTrip) {
  std_msgs::msg::Header header;
  header.frame_id = "map";
  const vision_msgs::msg::Detection3D msg = track_to_msg(make_track(42), header);

  EXPECT_EQ(msg.id, "42");
  EXPECT_EQ(msg.header.frame_id, "map");
  const auto back = detection_from_msg(msg);
  ASSERT_TRUE(back.has_value());
  EXPECT_TRUE(back->z.isApprox(detection_from_msg(make_msg())->z, 1e-12));
  EXPECT_EQ(back->class_name, "car");
  EXPECT_DOUBLE_EQ(back->score, 0.8);
}

TEST(TracksToMarkers, DeleteAllFirstThenBoxAndTextPerTrack) {
  std_msgs::msg::Header header;
  header.frame_id = "map";
  const auto array = tracks_to_markers({make_track(3), make_track(7)}, header);

  ASSERT_EQ(array.markers.size(), 1u + 2u * 2u);
  EXPECT_EQ(array.markers[0].action, Marker::DELETEALL);
  for (std::size_t k = 1; k < array.markers.size(); ++k) {
    EXPECT_EQ(array.markers[k].action, Marker::ADD);
    EXPECT_EQ(array.markers[k].header.frame_id, "map");
  }
  EXPECT_EQ(array.markers[1].type, Marker::CUBE);
  EXPECT_EQ(array.markers[1].id, 3);
  EXPECT_DOUBLE_EQ(array.markers[1].scale.x, 4.5);  // length along the heading
  EXPECT_EQ(array.markers[2].type, Marker::TEXT_VIEW_FACING);
  EXPECT_EQ(array.markers[2].text, "3");
  EXPECT_GT(array.markers[2].pose.position.z, array.markers[1].pose.position.z);
  EXPECT_EQ(array.markers[3].id, 7);
}

TEST(SecondsToMicroseconds, RoundsTheStampError) {
  // 1533151603.512345 s through sec/nanosec truncation and back.
  builtin_interfaces::msg::Time stamp;
  stamp.sec = 1533151603;
  stamp.nanosec = 512344999;  // 1 ns short of the true value
  EXPECT_EQ(seconds_to_microseconds(stamp_to_seconds(stamp)), 1533151603512345);
}

TEST(FrameToJsonLine, EmptyFrame) {
  EXPECT_EQ(frame_to_json_line(42, {}), "{\"timestamp_us\": 42, \"tracks\": []}");
}

TEST(FrameToJsonLine, TrackFields) {
  const std::string line = frame_to_json_line(7, {make_track(3), make_track(4)});
  EXPECT_EQ(line.rfind("{\"timestamp_us\": 7, \"tracks\": [{\"id\": 3, \"class\": \"car\"", 0), 0u);
  EXPECT_NE(line.find("\"score\": 0.800000"), std::string::npos);
  EXPECT_NE(line.find("\"x\": 10.000000, \"y\": -5.000000, \"z\": 1.000000"), std::string::npos);
  EXPECT_NE(line.find("\"l\": 4.500000, \"w\": 1.900000, \"h\": 1.600000"), std::string::npos);
  EXPECT_NE(line.find("\"vx\": 0.000000"), std::string::npos);
  EXPECT_NE(line.find("}, {\"id\": 4"), std::string::npos);  // separator
  EXPECT_EQ(line.back(), '}');
  EXPECT_EQ(line.find('\n'), std::string::npos);  // exactly one line
}

TEST(TracksToMarkers, NoTracksOnlyDeleteAll) {
  const auto array = tracks_to_markers({}, std_msgs::msg::Header{});
  ASSERT_EQ(array.markers.size(), 1u);
  EXPECT_EQ(array.markers[0].action, Marker::DELETEALL);
}

}  // namespace
}  // namespace tracker_ros
