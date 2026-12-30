// Computes the Edge AI model inputs from the bridge topic /model_input (stage 5b, 29.12.2026).
// It knows nothing about ROS or PX4, so it is tested against Python on recorded flights.
//
// The definitions must match tools/measurement/dataset.py exactly, since the model was trained on that data:
//   loss moment t0: t - gnss_lost_time on the first row where gnss_ok drops from 1 to 0 (bridge clock)
//   "before" window: the 10 s before t0 (-10 <= t - t0 < 0), mean of the rows
//   decision window: 0 <= t - t0 <= 4, mean and last row
//   means skip NaN values (same as pandas mean), the last row is taken as it is
// The decision is made when the first row after the decision window arrives (one LiDAR scan, about 0.1 s later).
#pragma once

#include <array>
#include <cmath>
#include <deque>
#include <limits>
#include <optional>
#include <vector>

// Column order of the bridge INPUT_NAMES (odometry_bridge.cpp). If the bridge changes, this must change too.
enum InputColumn {
  C_T = 0, C_STATE, C_LOST, C_INLIER_RATIO, C_VARIANCE, C_STRUCTURAL_COMPLEXITY, C_STRUCTURAL_DISTRIBUTION,
  C_ICP_CORRESPONDENCES, C_LOCAL_MAP, C_CAMERA_DIFF, C_CAMERA_OK, C_GNSS_OK, C_GNSS_LOST_TIME, C_EPH, C_SPEED,
  C_COLUMN_COUNT
};

using InputRow = std::array<double, C_COLUMN_COUNT>;

// Model input order: cross_validation.py FEW_INPUTS and data_collection/model_np/mlp_info.json "inputs".
constexpr int kModelInputCount = 8;
inline constexpr const char *kModelInputNames[kModelInputCount] = {
    "remaining_path_m",       "structural_complexity_before", "structural_complexity_mean", "variance_before",
    "inlier_ratio_before",    "icp_correspondences_before",   "camera_diff_before",         "camera_diff_last"};
using ModelInputs = std::array<double, kModelInputCount>;

// Path left along the route from the PX4 position estimate (north, east) to the target. Route: start (0, 0),
// waypoint, target. Same as remaining_path in dataset.py: once progress on the first leg passes 1, the waypoint
// counts as passed.
inline double remainingPath(double wp_north, double wp_east, double target_north, double target_east, double north,
                            double east) {
  const double aa = wp_north * wp_north + wp_east * wp_east;
  const double s  = aa > 0.0 ? (north * wp_north + east * wp_east) / aa : 1.0;
  if (s < 1.0) {
    return std::hypot(wp_north - north, wp_east - east) + std::hypot(target_north - wp_north, target_east - wp_east);
  }
  return std::hypot(target_north - north, target_east - east);
}

class ModelInput {
public:
  explicit ModelInput(double before = 10.0, double window = 4.0) : before_(before), window_(window) {}

  // Called on every /model_input message. When the decision window has ended it returns the inputs, once per
  // GNSS loss. Element 0 (remaining path) is NaN and filled in by the caller.
  std::optional<ModelInputs> add(const InputRow &r) {
    std::optional<ModelInputs> result;
    if (!rows_.empty()) {
      const bool previous_gnss = rows_.back()[C_GNSS_OK] == 1.0;
      if (previous_gnss && r[C_GNSS_OK] == 0.0) {
        t0_      = r[C_T] - r[C_GNSS_LOST_TIME];
        waiting_ = true;
      } else if (r[C_GNSS_OK] == 1.0) {
        waiting_ = false;  // GNSS came back, the loss ended before a decision
      }
    }
    if (waiting_ && r[C_T] - t0_ > window_) {
      result   = compute();
      waiting_ = false;
    }
    rows_.push_back(r);
    while (rows_.size() > 1 && rows_.back()[C_T] - rows_.front()[C_T] > before_ + window_ + 5.0) {
      rows_.pop_front();
    }
    return result;
  }

  bool decisionPending() const { return waiting_; }
  double lossMoment() const { return t0_; }

private:
  ModelInputs compute() const {
    constexpr double kNone = std::numeric_limits<double>::quiet_NaN();
    Mean   sc_before, sc_mean, var_before, inl_before, icp_before, cd_before;
    double cd_last = kNone;
    for (const auto &r : rows_) {
      const double t = r[C_T] - t0_;
      if (t >= -before_ && t < 0.0) {
        sc_before.add(r[C_STRUCTURAL_COMPLEXITY]);
        var_before.add(r[C_VARIANCE]);
        inl_before.add(r[C_INLIER_RATIO]);
        icp_before.add(r[C_ICP_CORRESPONDENCES]);
        cd_before.add(r[C_CAMERA_DIFF]);
      } else if (t >= 0.0 && t <= window_) {
        sc_mean.add(r[C_STRUCTURAL_COMPLEXITY]);
        cd_last = r[C_CAMERA_DIFF];
      }
    }
    return {kNone,           sc_before.value(),  sc_mean.value(),  var_before.value(), inl_before.value(),
            icp_before.value(), cd_before.value(), cd_last};
  }

  // Mean that skips NaN values (like pandas mean). NaN if there is no value.
  struct Mean {
    double sum = 0.0;
    int    n   = 0;
    void   add(double v) {
      if (std::isfinite(v)) {
        sum += v;
        ++n;
      }
    }
    double value() const { return n ? sum / n : std::numeric_limits<double>::quiet_NaN(); }
  };

  double               before_, window_;
  std::deque<InputRow> rows_;
  double               t0_      = 0.0;
  bool                 waiting_ = false;
};
