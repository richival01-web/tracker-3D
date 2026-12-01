// ROS 2 node of the tracker: subscribes to `detections`, runs
// tracker_core::TrackManager once per message and publishes the confirmed
// tracks on `tracks` (Detection3DArray, id = track id) and their markers on
// `tracks/markers`. With the parameter `output_path` it also appends one
// JSON line per frame to that file (full track state, for the nuScenes
// results export). All the tracking logic lives in tracker_core.

#include <cstdint>
#include <fstream>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <vision_msgs/msg/detection3_d_array.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "tracker_core/track_manager.hpp"
#include "tracker_ros/conversions.hpp"

namespace tracker_ros {

class TrackerNode : public rclcpp::Node {
 public:
  TrackerNode() : Node("tracker_node"), manager_(declare_track_manager_params()) {
    detections_sub_ = create_subscription<vision_msgs::msg::Detection3DArray>(
        "detections", 10,
        [this](const vision_msgs::msg::Detection3DArray& msg) { on_detections(msg); });
    tracks_pub_ = create_publisher<vision_msgs::msg::Detection3DArray>("tracks", 10);
    markers_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("tracks/markers", 10);

    const std::string output_path = declare_parameter("output_path", std::string());
    if (!output_path.empty()) {
      // Truncate: one file = one run (use loop:=false when exporting).
      output_.open(output_path, std::ios::out | std::ios::trunc);
      if (!output_) {
        throw std::runtime_error("cannot open output_path '" + output_path + "'");
      }
      RCLCPP_INFO(get_logger(), "Writing tracks to %s", output_path.c_str());
    }
  }

 private:
  // Declares the ROS parameters and returns them as TrackManagerParams.
  // Called in the member initializer list, so manager_ is built once with
  // the right values (the rclcpp::Node base is already constructed there).
  // The defaults come from TrackManagerParams: they live in one place only.
  tracker_core::TrackManagerParams declare_track_manager_params() {
    tracker_core::TrackManagerParams p;
    p.max_distance = declare_parameter("max_distance", p.max_distance);
    p.min_hits = static_cast<int>(declare_parameter("min_hits", static_cast<int64_t>(p.min_hits)));
    p.max_age = declare_parameter("max_age", p.max_age);
    // Fail at startup, not with silently wrong tracks.
    if (p.max_distance <= 0.0 || p.min_hits < 1 || p.max_age < 0.0) {
      throw std::invalid_argument(
          "invalid parameters: need max_distance > 0, min_hits >= 1, max_age >= 0");
    }
    RCLCPP_INFO(get_logger(), "Tracker started: max_distance %.2f m, min_hits %d, max_age %.2f s",
                p.max_distance, p.min_hits, p.max_age);
    return p;
  }

  void on_detections(const vision_msgs::msg::Detection3DArray& msg) {
    const double t = stamp_to_seconds(msg.header.stamp);
    if (last_stamp_s_ && t < *last_stamp_s_) {
      // The TrackManager resets itself; logged here because it is the
      // visible effect of the simulator looping (loop:=true).
      RCLCPP_INFO(get_logger(), "Time went back by %.2f s: scene restarted, tracks reset.",
                  *last_stamp_s_ - t);
    }
    last_stamp_s_ = t;

    std::vector<tracker_core::Detection> detections;
    detections.reserve(msg.detections.size());
    for (const auto& det_msg : msg.detections) {
      if (auto det = detection_from_msg(det_msg)) {
        detections.push_back(*det);
      } else {
        RCLCPP_WARN_ONCE(get_logger(), "Detection without hypothesis (no class): skipped.");
      }
    }

    const std::vector<tracker_core::Track> tracks = manager_.step(t, detections);

    // Same header as the input: the tracks refer to the same time and frame.
    vision_msgs::msg::Detection3DArray tracks_msg;
    tracks_msg.header = msg.header;
    for (const tracker_core::Track& track : tracks) {
      tracks_msg.detections.push_back(track_to_msg(track, msg.header));
    }
    tracks_pub_->publish(tracks_msg);
    markers_pub_->publish(tracks_to_markers(tracks, msg.header));
    if (output_.is_open()) {
      // Flushed every frame (std::endl): the file is complete even if the
      // node is killed with Ctrl+C.
      output_ << frame_to_json_line(seconds_to_microseconds(t), tracks) << std::endl;
    }

    RCLCPP_INFO(get_logger(), "%zu detections -> %zu tracks published (%zu alive).",
                detections.size(), tracks.size(), manager_.tracks().size());
  }

  tracker_core::TrackManager manager_;
  std::optional<double> last_stamp_s_;  // only for the restart log message
  std::ofstream output_;                 // tracks file, open only with output_path
  rclcpp::Subscription<vision_msgs::msg::Detection3DArray>::SharedPtr detections_sub_;
  rclcpp::Publisher<vision_msgs::msg::Detection3DArray>::SharedPtr tracks_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_pub_;
};

}  // namespace tracker_ros

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<tracker_ros::TrackerNode>());
  rclcpp::shutdown();
  return 0;
}
