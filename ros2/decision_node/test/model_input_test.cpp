// Unit tests for model_input.hpp: window limits, loss moment, NaN skipping, remaining path.
#include <gtest/gtest.h>

#include "decision_node/model_input.hpp"

namespace {
InputRow row(double t, bool gnss, double gnss_lost, double sc, double cd) {
  InputRow r{};
  r[C_T]                     = t;
  r[C_GNSS_OK]               = gnss ? 1.0 : 0.0;
  r[C_GNSS_LOST_TIME]        = gnss_lost;
  r[C_STRUCTURAL_COMPLEXITY] = sc;
  r[C_CAMERA_DIFF]           = cd;
  r[C_VARIANCE]              = 0.01;
  r[C_INLIER_RATIO]          = 0.3;
  r[C_ICP_CORRESPONDENCES]   = 8000.0;
  return r;
}
}  // namespace

TEST(ModelInput, WindowsAndDecisionMoment) {
  ModelInput in;
  // t = 0..10.2 with GNSS, sc 0.5. GNSS was lost at 9.95 (last fix), the bridge notices at 10.3.
  // The loss moment is put between rows so that the window limit does not depend on floating point rounding.
  for (int i = 0; i < 103; ++i) {
    EXPECT_FALSE(in.add(row(i * 0.1, true, 0.0, 0.5, 0.1)));
  }
  std::optional<ModelInputs> result;
  int decision_row = -1;
  for (int i = 103; i < 200 && !result; ++i) {
    const double t = i * 0.1;
    result       = in.add(row(t, false, t - 9.95, 0.2, i == 139 ? 2.0 : 0.3));
    decision_row = i;
  }
  ASSERT_TRUE(result);
  EXPECT_NEAR(in.lossMoment(), 9.95, 1e-9);
  EXPECT_EQ(decision_row, 140);           // first row with t - t0 > 4 (14.0), 13.9 is the last row of the window
  EXPECT_TRUE(std::isnan((*result)[0]));  // remaining path is filled in by the caller
  EXPECT_NEAR((*result)[1], 0.5, 1e-12);  // before: t 0..9.9, all 0.5
  // decision window 10.0..13.9: rows 10.0-10.2 with GNSS (0.5), 10.3-13.9 without (0.2)
  EXPECT_NEAR((*result)[2], (3 * 0.5 + 37 * 0.2) / 40.0, 1e-12);
  EXPECT_NEAR((*result)[7], 2.0, 1e-12);  // camera difference of the last row (13.9)
  EXPECT_FALSE(in.decisionPending());
}

TEST(ModelInput, NanIsSkipped) {
  ModelInput in;
  for (int i = 0; i < 100; ++i) {
    in.add(row(i * 0.1, true, 0.0, 0.5, i % 2 ? std::nan("") : 0.2));
  }
  std::optional<ModelInputs> r;
  for (int i = 100; i < 160 && !r; ++i) {
    r = in.add(row(i * 0.1, false, i * 0.1 - 9.95, 0.5, 0.2));
  }
  ASSERT_TRUE(r);
  EXPECT_NEAR((*r)[6], 0.2, 1e-12);
}

TEST(ModelInput, NoDecisionIfGnssReturns) {
  ModelInput in;
  for (int i = 0; i < 100; ++i) in.add(row(i * 0.1, true, 0.0, 0.5, 0.1));
  for (int i = 100; i < 120; ++i) EXPECT_FALSE(in.add(row(i * 0.1, false, i * 0.1 - 9.95, 0.5, 0.1)));
  for (int i = 120; i < 200; ++i) EXPECT_FALSE(in.add(row(i * 0.1, true, 0.0, 0.5, 0.1)));
}

TEST(RemainingPath, TwoLegs) {
  // waypoint (100, 0), target (100, 50)
  EXPECT_NEAR(remainingPath(100, 0, 100, 50, 20, 0), 80 + 50, 1e-9);
  EXPECT_NEAR(remainingPath(100, 0, 100, 50, 100, 20), 30, 1e-9);
}
