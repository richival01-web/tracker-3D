#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <std_msgs/msg/header.hpp>
#include <vision_msgs/msg/detection3_d.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "tracker_core/track_manager.hpp"

// Conversions between ROS messages and tracker_core types. Conventions:
//  - everything in the global frame of the messages (frame_id "map");
//  - BoundingBox3D.size is in the box frame, x along the heading:
//    size.x = length, size.y = width, size.z = height (the nuScenes wlh
//    order is converted by the publisher, never here);
//  - boxes only rotate around z (yaw).
namespace tracker_ros {

// Yaw (rotation around z) of a quaternion, in [-pi, pi].
double yaw_from_quaternion(const geometry_msgs::msg::Quaternion& q);

// Quaternion of a pure rotation by `yaw` around z.
geometry_msgs::msg::Quaternion quaternion_from_yaw(double yaw);

// builtin_interfaces/Time -> seconds.
double stamp_to_seconds(const builtin_interfaces::msg::Time& stamp);

// Detection3D -> tracker_core::Detection (class and score from the first
// hypothesis). Returns nullopt if the message has no hypothesis, i.e. no class.
std::optional<tracker_core::Detection> detection_from_msg(
    const vision_msgs::msg::Detection3D& msg);

// Track -> Detection3D: id = track id, one hypothesis with class and score.
vision_msgs::msg::Detection3D track_to_msg(const tracker_core::Track& track,
                                           const std_msgs::msg::Header& header);

// One CUBE (colour from the track id) + one TEXT with the id per track,
// after a DELETEALL that removes the markers of the previous frame.
visualization_msgs::msg::MarkerArray tracks_to_markers(
    const std::vector<tracker_core::Track>& tracks, const std_msgs::msg::Header& header);

// Seconds -> integer microseconds (nuScenes timestamps), rounded: the stamp
// went through sec/nanosec and double, so it can be off by a few ns.
int64_t seconds_to_microseconds(double t);

// One line of the tracks file (JSON Lines, one line per frame, also with no
// tracks), with the full state of every published track, velocity included:
// {"timestamp_us": T, "tracks": [{"id": 3, "class": "car", "score": 0.8,
//   "x": .., "y": .., "z": .., "yaw": .., "l": .., "w": .., "h": ..,
//   "vx": .., "vy": .., "vz": ..}, ...]}
// Read by nusc_tools/export_results.py. Class names are written as they are
// (the 7 nuScenes names need no JSON escaping). No trailing newline.
std::string frame_to_json_line(int64_t timestamp_us,
                               const std::vector<tracker_core::Track>& tracks);

}  // namespace tracker_ros
