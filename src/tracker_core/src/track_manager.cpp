#include "tracker_core/track_manager.hpp"

#include <algorithm>
#include <set>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include "tracker_core/association.hpp"

namespace tracker_core {

TrackManager::TrackManager(const TrackManagerParams& params) : params_(params) {}

const std::vector<Track>& TrackManager::tracks() const { return tracks_; }

void TrackManager::reset() {
  tracks_.clear();
  last_timestamp_.reset();
  // next_id_ is NOT reset: an ID must never be given to two different objects.
}

std::vector<Track> TrackManager::step(double timestamp, const std::vector<Detection>& detections) {
  // 1. Time. First frame: dt = 0, nothing to predict. Going back in time
  // means the scene restarted (e.g. bag played with loop:=true): start over.
  double dt = 0.0;
  if (last_timestamp_) {
    dt = timestamp - *last_timestamp_;
    if (dt < 0.0) {
      reset();
      dt = 0.0;
    }
  }
  last_timestamp_ = timestamp;  // after reset(), which clears it

  // 2. Predict every track to the current time.
  for (Track& t : tracks_) {
    t.kf.predict(dt);
  }

  // 3. + 4. Associate class by class and update the matched tracks. Only the
  // matches are used; the flags tell afterwards who stayed unmatched (also
  // the tracks of classes with no detection in this frame).
  std::vector<bool> track_matched(tracks_.size(), false);
  std::vector<bool> det_matched(detections.size(), false);

  std::set<std::string> classes;
  for (const Detection& d : detections) {
    classes.insert(d.class_name);
  }

  for (const std::string& cls : classes) {
    // Sub-lists of this class + their indices in tracks_ / detections.
    std::vector<std::size_t> track_idx;
    std::vector<MeasVector> track_meas;
    for (std::size_t i = 0; i < tracks_.size(); ++i) {
      if (tracks_[i].class_name == cls) {
        track_idx.push_back(i);
        track_meas.push_back(tracks_[i].kf.predicted_measurement());
      }
    }
    std::vector<std::size_t> det_idx;
    std::vector<MeasVector> det_meas;
    for (std::size_t j = 0; j < detections.size(); ++j) {
      if (detections[j].class_name == cls) {
        det_idx.push_back(j);
        det_meas.push_back(detections[j].z);
      }
    }

    const Eigen::MatrixXd cost = center_distance_cost(track_meas, det_meas);
    const AssociationResult result = associate(cost, params_.max_distance);

    for (const auto& [i, j] : result.matches) {
      const std::size_t ti = track_idx[static_cast<std::size_t>(i)];
      const std::size_t dj = det_idx[static_cast<std::size_t>(j)];
      Track& t = tracks_[ti];
      const Detection& d = detections[dj];

      t.kf.update(d.z);
      ++t.hits;
      t.time_since_update = 0.0;
      t.score = d.score;
      if (t.hits >= params_.min_hits) {
        t.confirmed = true;  // never goes back to tentative
      }
      track_matched[ti] = true;
      det_matched[dj] = true;
    }
  }

  // 5. Unmatched tracks only coast on the prediction.
  for (std::size_t i = 0; i < tracks_.size(); ++i) {
    if (!track_matched[i]) {
      tracks_[i].time_since_update += dt;
    }
  }

  // 6. Birth: one tentative track per unmatched detection. After step 5,
  // because push_back makes tracks_ longer than track_matched.
  for (std::size_t j = 0; j < detections.size(); ++j) {
    if (!det_matched[j]) {
      const Detection& d = detections[j];
      Track t{next_id_++, d.class_name, KalmanFilter(d.z, params_.kalman)};
      t.score = d.score;
      t.confirmed = t.hits >= params_.min_hits;  // only if min_hits <= 1
      tracks_.push_back(t);
    }
  }

  // 7. Death. Tentative tracks die at their first miss, confirmed ones after
  // max_age seconds without updates. Newborn tracks have
  // time_since_update == 0, so they are kept.
  const auto is_dead = [&](const Track& t) {
    if (!t.confirmed) {
      return t.time_since_update > 0.0;
    }
    return t.time_since_update > params_.max_age;
  };
  tracks_.erase(std::remove_if(tracks_.begin(), tracks_.end(), is_dead), tracks_.end());

  // 8. Output: confirmed tracks updated in this frame (0.0 is assigned
  // exactly in the update, so == is safe). Coasting tracks are not published.
  std::vector<Track> output;
  for (const Track& t : tracks_) {
    if (t.confirmed && t.time_since_update == 0.0) {
      output.push_back(t);
    }
  }
  return output;
}

}  // namespace tracker_core
