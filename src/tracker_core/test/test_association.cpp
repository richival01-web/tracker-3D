#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "tracker_core/association.hpp"

namespace tracker_core {
namespace {

// --- helpers --------------------------------------------------------------

// A measurement with only the centre set (the cost ignores the rest).
MeasVector at(double x, double y, double z = 0.0) {
  MeasVector m = MeasVector::Zero();
  m(kX) = x;
  m(kY) = y;
  m(kZ) = z;
  return m;
}

// Reference solver: tries every assignment, so it is obviously correct but
// O(m!). Only for small matrices (<= 6x6), to check hungarian().
// Returns the minimum total cost; every row (or column, if there are fewer
// columns) is assigned, as hungarian() must do.
double brute_force_min_cost(const Eigen::MatrixXd& cost) {
  if (cost.rows() > cost.cols()) {
    // Fewer columns than rows: same problem on the transpose.
    return brute_force_min_cost(Eigen::MatrixXd(cost.transpose()));
  }
  const Eigen::Index n = cost.rows();
  const Eigen::Index m = cost.cols();
  if (n == 0) {
    return 0.0;
  }
  // perm is a permutation of all m columns; row i takes column perm[i] and
  // the last m - n columns stay free. Some assignments are visited more than
  // once when n < m, which is fine for a test.
  std::vector<Eigen::Index> perm(static_cast<std::size_t>(m));
  std::iota(perm.begin(), perm.end(), Eigen::Index{0});
  double best = std::numeric_limits<double>::infinity();
  do {
    double total = 0.0;
    for (Eigen::Index i = 0; i < n; ++i) {
      total += cost(i, perm[static_cast<std::size_t>(i)]);
    }
    best = std::min(best, total);
  } while (std::next_permutation(perm.begin(), perm.end()));
  return best;
}

// Checks that `assignment` (row -> column or -1) is a valid matching for
// `cost` and returns its total cost. Valid means: one entry per row, columns
// in range and never used twice, and min(rows, cols) rows assigned (with
// finite costs a complete matching is always possible and cheaper to find).
double checked_assignment_cost(const Eigen::MatrixXd& cost,
                               const std::vector<int>& assignment) {
  EXPECT_EQ(static_cast<Eigen::Index>(assignment.size()), cost.rows());
  std::vector<bool> column_used(static_cast<std::size_t>(cost.cols()), false);
  Eigen::Index assigned = 0;
  double total = 0.0;
  for (std::size_t i = 0; i < assignment.size(); ++i) {
    const int j = assignment[i];
    if (j == -1) {
      continue;
    }
    EXPECT_GE(j, 0) << "row " << i;
    EXPECT_LT(j, cost.cols()) << "row " << i;
    if (j < 0 || j >= cost.cols()) {
      continue;  // already reported, avoid reading out of bounds
    }
    EXPECT_FALSE(column_used[static_cast<std::size_t>(j)]) << "column " << j << " used twice";
    column_used[static_cast<std::size_t>(j)] = true;
    total += cost(static_cast<Eigen::Index>(i), j);
    ++assigned;
  }
  EXPECT_EQ(assigned, std::min(cost.rows(), cost.cols()));
  return total;
}

// --- center_distance_cost ---------------------------------------------------

TEST(CenterDistanceCost, KnownDistance) {
  const Eigen::MatrixXd cost = center_distance_cost({at(0.0, 0.0)}, {at(3.0, 4.0)});
  ASSERT_EQ(cost.rows(), 1);
  ASSERT_EQ(cost.cols(), 1);
  EXPECT_NEAR(cost(0, 0), 5.0, 1e-12);
}

// Bird's-eye-view distance: a different height must not change the cost.
TEST(CenterDistanceCost, IgnoresZ) {
  const Eigen::MatrixXd cost =
      center_distance_cost({at(0.0, 0.0, 0.0)}, {at(3.0, 4.0, 10.0)});
  EXPECT_NEAR(cost(0, 0), 5.0, 1e-12);
}

// Rows are tracks, columns are detections: check every entry, so a swapped
// index (cost(j, i)) would be caught.
TEST(CenterDistanceCost, KnownMatrix2x3) {
  const std::vector<MeasVector> tracks = {at(0.0, 0.0), at(10.0, 0.0)};
  const std::vector<MeasVector> detections = {at(3.0, 4.0), at(10.0, 1.0), at(0.0, -2.0)};
  const Eigen::MatrixXd cost = center_distance_cost(tracks, detections);

  ASSERT_EQ(cost.rows(), 2);
  ASSERT_EQ(cost.cols(), 3);
  Eigen::MatrixXd expected(2, 3);
  expected << 5.0, std::hypot(10.0, 1.0), 2.0,
              std::hypot(7.0, 4.0), 1.0, std::hypot(10.0, 2.0);
  EXPECT_TRUE(cost.isApprox(expected, 1e-12));
}

// No tracks or no detections is a normal frame, not an error.
TEST(CenterDistanceCost, EmptyInputs) {
  const std::vector<MeasVector> none;
  const std::vector<MeasVector> two = {at(0.0, 0.0), at(1.0, 1.0)};

  const Eigen::MatrixXd no_tracks = center_distance_cost(none, two);
  EXPECT_EQ(no_tracks.rows(), 0);
  EXPECT_EQ(no_tracks.cols(), 2);

  const Eigen::MatrixXd no_detections = center_distance_cost(two, none);
  EXPECT_EQ(no_detections.rows(), 2);
  EXPECT_EQ(no_detections.cols(), 0);
}

// --- hungarian ----------------------------------------------------------------

// Sanity check of the reference itself on the case where greedy fails:
// greedy takes 1 + 100 = 101, the optimum is 2 + 2 = 4.
TEST(BruteForce, GreedyCounterexample) {
  Eigen::MatrixXd cost(2, 2);
  cost << 1.0, 2.0,
          2.0, 100.0;
  EXPECT_DOUBLE_EQ(brute_force_min_cost(cost), 4.0);
}

TEST(BruteForce, Rectangular) {
  Eigen::MatrixXd cost(2, 3);
  cost << 5.0, 1.0, 9.0,
          1.0, 7.0, 2.0;
  EXPECT_DOUBLE_EQ(brute_force_min_cost(cost), 2.0);  // (0,1) + (1,0)
  EXPECT_DOUBLE_EQ(brute_force_min_cost(Eigen::MatrixXd(cost.transpose())), 2.0);
}

// Hungarian vs brute force on random matrices of every shape up to 6x6.
// Half of the trials use small integer costs, so there are many ties
// (several optimal assignments), which is where bugs usually hide.
// Fixed seed: a failure is reproducible.
TEST(Hungarian, MatchesBruteForceOnRandomMatrices) {
  std::mt19937 rng(42);
  std::uniform_int_distribution<int> size_dist(1, 6);
  std::uniform_real_distribution<double> real_cost(0.0, 10.0);
  std::uniform_int_distribution<int> int_cost(0, 3);

  for (int trial = 0; trial < 200; ++trial) {
    const int rows = size_dist(rng);
    const int cols = size_dist(rng);
    const bool with_ties = trial % 2 == 1;
    Eigen::MatrixXd cost(rows, cols);
    for (int i = 0; i < rows; ++i) {
      for (int j = 0; j < cols; ++j) {
        cost(i, j) = with_ties ? int_cost(rng) : real_cost(rng);
      }
    }
    SCOPED_TRACE("trial " + std::to_string(trial) + ", " + std::to_string(rows) +
                 "x" + std::to_string(cols));
    EXPECT_NEAR(checked_assignment_cost(cost, hungarian(cost)),
                brute_force_min_cost(cost), 1e-9);
  }
}

// Hand-written cases with a unique optimum, so the exact assignment can be
// checked (the random test only compares costs). Readable when debugging.

TEST(Hungarian, OneByOne) {
  Eigen::MatrixXd cost(1, 1);
  cost << 3.0;
  EXPECT_EQ(hungarian(cost), (std::vector<int>{0}));
}

// Greedy would take (0,0) = 1 and then be forced into (1,1) = 100.
TEST(Hungarian, BeatsGreedy) {
  Eigen::MatrixXd cost(2, 2);
  cost << 1.0, 2.0,
          2.0, 100.0;
  EXPECT_EQ(hungarian(cost), (std::vector<int>{1, 0}));
}

// Unique optimum 1 + 2 + 2 = 5 (the other 5 permutations cost 6 to 11).
TEST(Hungarian, ThreeByThree) {
  Eigen::MatrixXd cost(3, 3);
  cost << 4.0, 1.0, 3.0,
          2.0, 0.0, 5.0,
          3.0, 2.0, 2.0;
  EXPECT_EQ(hungarian(cost), (std::vector<int>{1, 0, 2}));
}

// More detections than tracks: every track gets one, column 2 stays free.
TEST(Hungarian, WideMatrix) {
  Eigen::MatrixXd cost(2, 3);
  cost << 5.0, 1.0, 9.0,
          1.0, 7.0, 2.0;
  EXPECT_EQ(hungarian(cost), (std::vector<int>{1, 0}));
}

// More tracks than detections (transpose path): one track stays -1.
TEST(Hungarian, TallMatrix) {
  Eigen::MatrixXd cost(3, 2);
  cost << 5.0, 1.0,
          1.0, 7.0,
          9.0, 2.0;
  EXPECT_EQ(hungarian(cost), (std::vector<int>{1, 0, -1}));
}

// The unassigned row can be anywhere, not only after the first `cols` rows:
// the transpose path writes result[t[j]], where t[j] is any original row.
TEST(Hungarian, TallMatrixUnassignedRowInTheMiddle) {
  Eigen::MatrixXd cost(3, 2);
  cost << 1.0, 9.0,
          9.0, 9.0,
          9.0, 1.0;
  EXPECT_EQ(hungarian(cost), (std::vector<int>{0, -1, 1}));
}

TEST(Hungarian, EmptyMatrices) {
  EXPECT_TRUE(hungarian(Eigen::MatrixXd(0, 0)).empty());
  EXPECT_TRUE(hungarian(Eigen::MatrixXd(0, 3)).empty());
  EXPECT_EQ(hungarian(Eigen::MatrixXd(3, 0)), (std::vector<int>{-1, -1, -1}));
}

// --- associate ----------------------------------------------------------------

using Match = std::pair<int, int>;

// Gating must happen BEFORE the Hungarian. On the raw costs the optimum is
// (0,0) + (1,1) = 2.2, but (1,1) = 2.1 is beyond the threshold, leaving only
// one match. With gating the solver picks (0,1) + (1,0) = 3.8: two matches.
TEST(Associate, GatingBeforeHungarian) {
  Eigen::MatrixXd cost(2, 2);
  cost << 0.1, 1.9,
          1.9, 2.1;
  const AssociationResult r = associate(cost, 2.0);
  EXPECT_EQ(r.matches, (std::vector<Match>{{0, 1}, {1, 0}}));
  EXPECT_TRUE(r.unmatched_tracks.empty());
  EXPECT_TRUE(r.unmatched_detections.empty());
}

TEST(Associate, AllPairsBeyondThreshold) {
  Eigen::MatrixXd cost(2, 2);
  cost << 5.0, 6.0,
          7.0, 8.0;
  const AssociationResult r = associate(cost, 2.0);
  EXPECT_TRUE(r.matches.empty());
  EXPECT_EQ(r.unmatched_tracks, (std::vector<int>{0, 1}));
  EXPECT_EQ(r.unmatched_detections, (std::vector<int>{0, 1}));
}

// One pair valid, the other gated: only the valid one is kept, the gated
// track and detection both become unmatched.
TEST(Associate, MixedValidAndGated) {
  Eigen::MatrixXd cost(2, 2);
  cost << 0.5, 9.0,
          9.0, 9.0;
  const AssociationResult r = associate(cost, 2.0);
  EXPECT_EQ(r.matches, (std::vector<Match>{{0, 0}}));
  EXPECT_EQ(r.unmatched_tracks, (std::vector<int>{1}));
  EXPECT_EQ(r.unmatched_detections, (std::vector<int>{1}));
}

// The threshold is inclusive: cost == max_cost is still a match.
TEST(Associate, ThresholdIsInclusive) {
  Eigen::MatrixXd cost(1, 1);
  cost << 2.0;
  EXPECT_EQ(associate(cost, 2.0).matches, (std::vector<Match>{{0, 0}}));
}

// New objects: more detections than tracks.
TEST(Associate, ExtraDetectionsUnmatched) {
  Eigen::MatrixXd cost(1, 3);
  cost << 4.0, 0.3, 1.0;
  const AssociationResult r = associate(cost, 2.0);
  EXPECT_EQ(r.matches, (std::vector<Match>{{0, 1}}));
  EXPECT_TRUE(r.unmatched_tracks.empty());
  EXPECT_EQ(r.unmatched_detections, (std::vector<int>{0, 2}));
}

// First frame (no tracks) and a frame with no detections are normal cases.
TEST(Associate, EmptySides) {
  const AssociationResult no_tracks = associate(Eigen::MatrixXd(0, 3), 2.0);
  EXPECT_TRUE(no_tracks.matches.empty());
  EXPECT_TRUE(no_tracks.unmatched_tracks.empty());
  EXPECT_EQ(no_tracks.unmatched_detections, (std::vector<int>{0, 1, 2}));

  const AssociationResult no_detections = associate(Eigen::MatrixXd(2, 0), 2.0);
  EXPECT_TRUE(no_detections.matches.empty());
  EXPECT_EQ(no_detections.unmatched_tracks, (std::vector<int>{0, 1}));
  EXPECT_TRUE(no_detections.unmatched_detections.empty());
}

// Large costs (e.g. a future cost in other units): a fixed "big number" like
// 1e6 would not dominate them, gate_cost derived from max_cost does.
TEST(Associate, GatingScalesWithThreshold) {
  Eigen::MatrixXd cost(2, 2);
  cost << 1e5, 1.9e7,
          1.9e7, 2.1e7;
  const AssociationResult r = associate(cost, 2e7);
  EXPECT_EQ(r.matches, (std::vector<Match>{{0, 1}, {1, 0}}));
}

// End to end with real positions: cost from the centres, then association.
TEST(Associate, WithCenterDistanceCost) {
  const std::vector<MeasVector> tracks = {at(0.0, 0.0), at(10.0, 0.0), at(50.0, 50.0)};
  const std::vector<MeasVector> detections = {at(10.3, 0.4), at(0.2, -0.1), at(-30.0, 0.0)};
  const AssociationResult r = associate(center_distance_cost(tracks, detections), 2.0);
  EXPECT_EQ(r.matches, (std::vector<Match>{{0, 1}, {1, 0}}));
  EXPECT_EQ(r.unmatched_tracks, (std::vector<int>{2}));        // track lost
  EXPECT_EQ(r.unmatched_detections, (std::vector<int>{2}));    // new object
}

// Property test: on random matrices every track and every detection appears
// exactly once (matched or unmatched), and every match is within the gate.
TEST(Associate, PartitionOnRandomMatrices) {
  std::mt19937 rng(7);
  std::uniform_int_distribution<int> size_dist(0, 6);
  std::uniform_real_distribution<double> cost_dist(0.0, 4.0);
  const double max_cost = 2.0;

  for (int trial = 0; trial < 200; ++trial) {
    const int rows = size_dist(rng);
    const int cols = size_dist(rng);
    Eigen::MatrixXd cost(rows, cols);
    for (int i = 0; i < rows; ++i) {
      for (int j = 0; j < cols; ++j) {
        cost(i, j) = cost_dist(rng);
      }
    }
    SCOPED_TRACE("trial " + std::to_string(trial));
    const AssociationResult r = associate(cost, max_cost);

    std::vector<int> track_count(static_cast<std::size_t>(rows), 0);
    std::vector<int> detection_count(static_cast<std::size_t>(cols), 0);
    for (const auto& [i, j] : r.matches) {
      EXPECT_LE(cost(i, j), max_cost);
      ++track_count[static_cast<std::size_t>(i)];
      ++detection_count[static_cast<std::size_t>(j)];
    }
    for (int i : r.unmatched_tracks) {
      ++track_count[static_cast<std::size_t>(i)];
    }
    for (int j : r.unmatched_detections) {
      ++detection_count[static_cast<std::size_t>(j)];
    }
    for (int c : track_count) {
      EXPECT_EQ(c, 1);
    }
    for (int c : detection_count) {
      EXPECT_EQ(c, 1);
    }
  }
}

}  // namespace
}  // namespace tracker_core
