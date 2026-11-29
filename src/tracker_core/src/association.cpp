#include "tracker_core/association.hpp"

#include <algorithm>
#include <limits>
#include <vector>

namespace tracker_core {

Eigen::MatrixXd center_distance_cost(const std::vector<MeasVector>& tracks,
                                     const std::vector<MeasVector>& detections) {
  const auto n = static_cast<Eigen::Index>(tracks.size());
  const auto m = static_cast<Eigen::Index>(detections.size());
  Eigen::MatrixXd cost(n, m);
  for (Eigen::Index i = 0; i < n; ++i) {
    for (Eigen::Index j = 0; j < m; ++j) {
      cost(i, j) = (tracks[i].head<2>() - detections[j].head<2>()).norm();
    }
  }
  return cost;
}

namespace {

// Hungarian algorithm (Kuhn-Munkres with potentials and shortest augmenting
// paths), for n rows <= m columns. Returns row -> column (0-based); with
// n <= m every row gets a column. O(n^2 m).
//
// Internally 1-based, with a dummy column 0 that "holds" the row being
// inserted, so the path always starts from a column.
//   u[i], v[j]  potentials; reduced cost c(i, j) - u[i] - v[j] stays >= 0,
//               and every assigned pair has reduced cost 0 (=> optimal)
//   p[j]        row occupying column j (0 = free); p[0] = row being inserted
//   way[j]      previous column on the path to j, to flip the path back
//   minv[j]     smallest reduced cost found so far to reach column j
//   used[j]     column j is already in the search tree
std::vector<int> hungarian_rows_le_cols(const Eigen::MatrixXd& cost) {
  const int n = static_cast<int>(cost.rows());
  const int m = static_cast<int>(cost.cols());
  const double inf = std::numeric_limits<double>::infinity();
  const auto sz = [](int k) { return static_cast<std::size_t>(k); };

  std::vector<double> u(sz(n + 1), 0.0);
  std::vector<double> v(sz(m + 1), 0.0);
  std::vector<int> p(sz(m + 1), 0);
  std::vector<int> way(sz(m + 1), 0);
  std::vector<double> minv(sz(m + 1));
  std::vector<bool> used(sz(m + 1));

  // Insert the rows one at a time; u, v, p keep the solution built so far.
  for (int i = 1; i <= n; ++i) {
    p[0] = i;  // the new row starts in the dummy column
    int j0 = 0;
    std::fill(minv.begin(), minv.end(), inf);
    std::fill(used.begin(), used.end(), false);

    // A. Dijkstra-like search for the shortest augmenting path.
    do {
      used[sz(j0)] = true;  // add column j0 to the tree...
      const int i0 = p[sz(j0)];  // ...and explore from the row sitting in it
      double delta = inf;
      int j1 = 0;
      // Relax the edges from row i0 to every column outside the tree and
      // pick the cheapest one to reach (j1).
      for (int j = 1; j <= m; ++j) {
        if (!used[sz(j)]) {
          const double cur = cost(i0 - 1, j - 1) - u[sz(i0)] - v[sz(j)];
          if (cur < minv[sz(j)]) {
            minv[sz(j)] = cur;
            way[sz(j)] = j0;
          }
          if (minv[sz(j)] < delta) {
            delta = minv[sz(j)];
            j1 = j;
          }
        }
      }
      // Update the potentials with the final delta (column 0 included: it
      // holds the new row). Tree pairs keep their reduced cost (+delta on
      // the row, -delta on the column), edges leaving the tree get cheaper
      // by delta, and the edge to j1 becomes tight (reduced cost 0).
      for (int j = 0; j <= m; ++j) {
        if (used[sz(j)]) {
          u[sz(p[sz(j)])] += delta;
          v[sz(j)] -= delta;
        } else {
          minv[sz(j)] -= delta;
        }
      }
      j0 = j1;
    } while (p[sz(j0)] != 0);  // stop at a free column

    // B. Flip the path: walking back from the free column, every column
    // takes the row of the previous one; the new row leaves column 0.
    do {
      const int j1 = way[sz(j0)];
      p[sz(j0)] = p[sz(j1)];
      j0 = j1;
    } while (j0 != 0);
  }

  // Column -> row (1-based) to row -> column (0-based).
  std::vector<int> result(sz(n), -1);
  for (int j = 1; j <= m; ++j) {
    if (p[sz(j)] != 0) {
      result[sz(p[sz(j)] - 1)] = j - 1;
    }
  }
  return result;
}

}  // namespace

std::vector<int> hungarian(const Eigen::MatrixXd& cost) {
  if (cost.rows() <= cost.cols()) {
    return hungarian_rows_le_cols(cost);  // also covers the empty matrix
  }
  // More rows than columns: solve the transpose, where the original columns
  // are the rows. Its result maps original column j -> original row t[j]
  // (already 0-based), and every column is assigned.
  const std::vector<int> t = hungarian_rows_le_cols(Eigen::MatrixXd(cost.transpose()));
  std::vector<int> result(static_cast<std::size_t>(cost.rows()), -1);
  for (int j = 0; j < static_cast<int>(t.size()); ++j) {
    result[t[j]] = j;
  }
  return result;  // the rows left without a column stay -1
}

AssociationResult associate(const Eigen::MatrixXd& cost, double max_cost) {
  const Eigen::Index n = cost.rows();
  const Eigen::Index m = cost.cols();

  // Gating BEFORE the Hungarian: pairs beyond the threshold get a cost so
  // high that the solver uses one only if no assignment with fewer of them
  // exists. Any set of valid pairs costs at most min(n, m) * max_cost, so
  // gate_cost above that makes the solver first maximise the number of
  // valid matches, then minimise their cost. Derived from max_cost instead
  // of a magic 1e6 (which would be too small for large costs), and finite
  // because inf - inf = NaN inside the algorithm.
  const double gate_cost =
      static_cast<double>(std::min(n, m) + 1) * std::max(max_cost, 0.0) + 1.0;
  Eigen::MatrixXd gated = cost;
  for (Eigen::Index i = 0; i < n; ++i) {
    for (Eigen::Index j = 0; j < m; ++j) {
      if (cost(i, j) > max_cost) {
        gated(i, j) = gate_cost;
      }
    }
  }

  const std::vector<int> assignment = hungarian(gated);

  // The solver may still use gated pairs (when nothing better exists):
  // they are rejected here, and both sides become unmatched.
  AssociationResult result;
  std::vector<bool> detection_matched(static_cast<std::size_t>(m), false);
  for (int i = 0; i < static_cast<int>(n); ++i) {
    const int j = assignment[static_cast<std::size_t>(i)];
    if (j != -1 && cost(i, j) <= max_cost) {
      result.matches.emplace_back(i, j);
      detection_matched[static_cast<std::size_t>(j)] = true;
    } else {
      result.unmatched_tracks.push_back(i);
    }
  }
  for (int j = 0; j < static_cast<int>(m); ++j) {
    if (!detection_matched[static_cast<std::size_t>(j)]) {
      result.unmatched_detections.push_back(j);
    }
  }
  return result;
}

}  // namespace tracker_core
