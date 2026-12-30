#include <gtest/gtest.h>

#include "decision_node/ground_map.hpp"

namespace {
// 20 m x 20 m of ground, one point every 0.25 m
GroundMap flatGround() {
  GroundMap m(0.5);
  for (double n = -10; n < 10; n += 0.25) {
    for (double e = -10; e < 10; e += 0.25) {
      m.add(n, e, 0.0);
    }
  }
  return m;
}
void tree(GroundMap &m, double n0, double e0, double r) {
  for (double n = -r; n <= r; n += 0.1) {
    for (double e = -r; e <= r; e += 0.1) {
      if (n * n + e * e <= r * r) {
        m.add(n0 + n, e0 + e, 3.0);
      }
    }
  }
}
}  // namespace

TEST(Ground, OpenAreaGivesTargetItself) {
  const auto m = flatGround();
  const auto p = m.nearestFreeSpot({2.1, 3.1}, 6.0, 1.5);
  ASSERT_TRUE(p);
  EXPECT_NEAR(p->north, 2.25, 1e-9);
  EXPECT_NEAR(p->east, 3.25, 1e-9);
}

TEST(Ground, MovesAwayFromTree) {
  auto m = flatGround();
  tree(m, 0.0, 0.0, 1.0);
  const auto p = m.nearestFreeSpot({0.0, 0.5}, 6.0, 1.5);
  ASSERT_TRUE(p);
  EXPECT_GE(std::hypot(p->north, p->east), 2.4);
  EXPECT_LE(std::hypot(p->north, p->east - 0.5), 3.5);
}

TEST(Ground, UnobservedSpotNotChosen) {
  GroundMap m(0.5);
  EXPECT_FALSE(m.nearestFreeSpot({0.0, 0.0}, 6.0, 1.5));
}

TEST(Ground, SearchRadiusNotExceeded) {
  auto m = flatGround();
  tree(m, 0.0, 0.0, 6.0);
  EXPECT_FALSE(m.nearestFreeSpot({0.0, 0.0}, 6.0, 1.5));
}

// 29.12.2026: the map ended 150 m from the take-off point and no landing spot was found on a long route.
TEST(Ground, DistantSpotsAreKept) {
  GroundMap m(0.5);
  for (double n = 990; n < 1010; n += 0.25) {
    for (double e = -510; e < -490; e += 0.25) {
      m.add(n, e, 0.0);
    }
  }
  m.add(1000.2, -500.2, 5.0);
  EXPECT_TRUE(m.hasObstacle({1000.2, -500.2}));
  EXPECT_FALSE(m.hasObstacle({-1000.2, 500.2}));
  const auto p = m.nearestFreeSpot({1005.0, -495.0}, 6.0, 3.0);
  ASSERT_TRUE(p);
  EXPECT_NEAR(p->north, 1005.25, 1e-9);
  EXPECT_NEAR(p->east, -494.75, 1e-9);
}

TEST(Ground, FallbackChoosesMostOpenCell) {
  auto m = flatGround();
  tree(m, 0.0, 0.0, 1.0);
  tree(m, 0.0, 5.0, 1.0);
  // No spot with 3 m clearance between the two trees, the most open one is in the middle
  EXPECT_FALSE(m.nearestFreeSpot({0.0, 1.0}, 2.0, 3.0));
  const auto p = m.mostOpenSpot({0.0, 1.0}, 2.0, 3.0);
  ASSERT_TRUE(p);
  EXPECT_NEAR(p->point.east, 2.5, 0.6);
  EXPECT_GE(p->clearance, 1.0);
}

TEST(Ground, FallbackSkipsUnobservedSpot) {
  GroundMap m(0.5);
  EXPECT_FALSE(m.mostOpenSpot({0.0, 0.0}, 6.0, 3.0));
}

// 29.12.2026: the PX4 height estimate drifted 0.9 m after GNSS loss and a fixed 0.3 m limit took ground for obstacles.
TEST(Ground, RecognisesGroundWithHeightDrift) {
  GroundMap m(0.5);
  for (double n = -10; n < 10; n += 0.25) {
    for (double e = -10; e < 10; e += 0.25) {
      m.add(n, e, 0.9);
    }
  }
  for (double n = -1; n <= 1; n += 0.1) {
    for (double e = -1; e <= 1; e += 0.1) {
      m.add(n, e, 3.9);
    }
  }
  EXPECT_TRUE(m.groundObserved({5.0, 5.0}));
  EXPECT_FALSE(m.hasObstacle({5.0, 5.0}));
  EXPECT_TRUE(m.hasObstacle({0.0, 0.0}));
  const auto p = m.nearestFreeSpot({0.0, 0.5}, 6.0, 1.5);
  ASSERT_TRUE(p);
  EXPECT_GE(std::hypot(p->north, p->east), 2.4);
}

TEST(Ground, NoGroundIfOnlyBranchesSeen) {
  GroundMap m(0.5);
  for (double n = -10; n < 10; n += 0.25) {
    for (double e = -10; e < 10; e += 0.25) {
      m.add(n, e, 3.0);
    }
  }
  EXPECT_FALSE(m.nearestFreeSpot({0.0, 0.0}, 6.0, 1.5));
  EXPECT_FALSE(m.mostOpenSpot({0.0, 0.0}, 6.0, 3.0));
}

TEST(Ground, SingleLowPointDoesNotShiftLevel) {
  auto m = flatGround();
  m.add(3.1, 3.1, -5.0);
  tree(m, 0.0, 0.0, 1.0);
  EXPECT_TRUE(m.hasObstacle({0.0, 0.0}));
  EXPECT_TRUE(m.groundObserved({5.0, 5.0}));
}
