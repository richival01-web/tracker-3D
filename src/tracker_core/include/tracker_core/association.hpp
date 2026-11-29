#pragma once

#include <utility>
#include <vector>

#include <Eigen/Dense>

#include "tracker_core/kalman_filter.hpp"

namespace tracker_core {

// Cost = 2D (bird's-eye view) distance between the centres, rows = tracks,
// cols = detections. z is ignored, as in the nuScenes matching.
Eigen::MatrixXd center_distance_cost(const std::vector<MeasVector>& tracks,
                                     const std::vector<MeasVector>& detections);

// Optimal assignment minimising the total cost. Works on rectangular
// matrices. Returns, for each row, the assigned column or -1.
std::vector<int> hungarian(const Eigen::MatrixXd& cost);

struct AssociationResult {
  std::vector<std::pair<int, int>> matches;  // (track, detection)
  std::vector<int> unmatched_tracks;
  std::vector<int> unmatched_detections;
};

// Gating + Hungarian: pairs with cost > max_cost are never matched.
AssociationResult associate(const Eigen::MatrixXd& cost, double max_cost);

}  // namespace tracker_core
