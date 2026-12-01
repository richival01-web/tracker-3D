#pragma once

#include <optional>
#include <string>
#include <vector>

#include "tracker_core/kalman_filter.hpp"

namespace tracker_core {

// One 3D detection in the global frame. Size order is l, w, h (the nuScenes
// devkit uses w, l, h: the conversion happens once, in the ROS node).
struct Detection {
  MeasVector z;            // x, y, z, yaw, l, w, h
  std::string class_name;  // one of the 7 nuScenes tracking classes
  double score = 0.0;
};

struct Track {
  int id;
  std::string class_name;
  KalmanFilter kf;
  int hits = 1;                    // number of updates (birth included)
  double time_since_update = 0.0;  // s
  double score = 0.0;              // score of the last associated detection
  bool confirmed = false;          // true once hits >= min_hits, never goes back
};

struct TrackManagerParams {
  KalmanParams kalman = KalmanParams::defaults();
  // Defaults chosen on mini_val in G12 (01.12.2026), to be re-tuned on
  // mini_train in G17. A newborn track has zero velocity, so max_distance / dt
  // is the fastest object that can be confirmed: 5 m at 2 Hz = 10 m/s.
  double max_distance = 5.0;  // m, centre-distance gate
  int min_hits = 2;           // updates before a track is published
  double max_age = 5.0;       // s without updates before a confirmed track dies
                              // (covers occlusions; coasting tracks are not published)
};

// Track management: predict, per-class association, update, birth,
// confirmation and death of the tracks.
class TrackManager {
 public:
  explicit TrackManager(const TrackManagerParams& params);

  // Processes one frame (timestamp in s). Returns the confirmed tracks
  // updated in this frame. A timestamp earlier than the previous one (scene
  // restart) resets all tracks first.
  std::vector<Track> step(double timestamp, const std::vector<Detection>& detections);

  // All alive tracks (tentative, confirmed and coasting), mainly for tests.
  const std::vector<Track>& tracks() const;

  // Deletes all tracks and forgets the last timestamp. IDs are not reused.
  void reset();

 private:
  TrackManagerParams params_;
  std::vector<Track> tracks_;
  int next_id_ = 0;
  std::optional<double> last_timestamp_;  // empty before the first frame
};

}  // namespace tracker_core
