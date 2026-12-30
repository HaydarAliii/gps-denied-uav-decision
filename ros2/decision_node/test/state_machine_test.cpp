#include <gtest/gtest.h>

#include "decision_node/state_machine.hpp"

namespace {
constexpr auto H = Odometry::HEALTHY;
constexpr auto L = Odometry::LOST;
constexpr auto R = Odometry::REJECTED;
}  // namespace

TEST(Decision, OdometryIrrelevantWithGnss) {
  StateMachine m(4.0, 0.5);
  EXPECT_EQ(m.update(0.0, true, L), State::NORMAL);
  EXPECT_EQ(m.update(9.0, true, R), State::NORMAL);
}

TEST(Decision, MissionContinuesWithHealthyOdometry) {
  StateMachine m(4.0, 0.5);
  EXPECT_EQ(m.update(0.0, true, H), State::NORMAL);
  EXPECT_EQ(m.update(0.1, false, H), State::GNSS_LOSS);
}

TEST(Decision, ReturnsAfterConfirmationFollowingShortLoss) {
  StateMachine m(4.0, 0.5);
  m.update(0.0, false, H);
  EXPECT_EQ(m.update(1.0, false, L), State::UNCERTAIN);
  EXPECT_EQ(m.update(4.0, false, H), State::UNCERTAIN);
  EXPECT_EQ(m.update(4.4, false, H), State::UNCERTAIN);
  EXPECT_EQ(m.update(4.5, false, H), State::GNSS_LOSS);
}

TEST(Decision, LandsAfterLongLoss) {
  StateMachine m(4.0, 0.5);
  EXPECT_EQ(m.update(1.0, false, L), State::UNCERTAIN);
  EXPECT_EQ(m.update(4.9, false, L), State::UNCERTAIN);
  EXPECT_EQ(m.update(5.0, false, L), State::SAFE);
}

TEST(Decision, TimerRestartsIfReturnedOdometryIsLostAgain) {
  StateMachine m(4.0, 0.5);
  m.update(0.0, false, L);
  m.update(3.0, false, H);
  EXPECT_EQ(m.update(3.2, false, L), State::UNCERTAIN);
  EXPECT_EQ(m.update(7.0, false, L), State::UNCERTAIN);
  EXPECT_EQ(m.update(7.2, false, L), State::SAFE);
}

TEST(Decision, RejectedOdometryLandsImmediately) {
  StateMachine m(4.0, 0.5);
  m.update(0.0, false, L);
  EXPECT_EQ(m.update(3.0, false, R), State::SAFE);
}

TEST(Decision, LandingIsNotUndone) {
  StateMachine m(4.0, 0.5);
  m.update(0.0, false, R);
  EXPECT_EQ(m.update(1.0, true, H), State::SAFE);
}

TEST(Decision, GnssReturnWhileUncertainGivesNormal) {
  StateMachine m(4.0, 0.5);
  m.update(0.0, false, L);
  EXPECT_EQ(m.update(1.0, true, L), State::NORMAL);
}

// The Edge AI "land" decision only acts in GNSS_LOSS and does not change the states set by the rules.
TEST(StateMachine, ModelLandDecisionOnlyInGnssLoss) {
  StateMachine m(4.0, 0.5);
  m.update(0.0, true, Odometry::HEALTHY);
  EXPECT_EQ(m.landDecision(), State::NORMAL);
  m.update(1.0, false, Odometry::HEALTHY);
  EXPECT_EQ(m.state(), State::GNSS_LOSS);
  EXPECT_EQ(m.landDecision(), State::SAFE);
  EXPECT_EQ(m.update(2.0, true, Odometry::HEALTHY), State::SAFE);  // SAFE is never left

  StateMachine b(4.0, 0.5);
  b.update(0.0, false, Odometry::LOST);
  EXPECT_EQ(b.landDecision(), State::UNCERTAIN);
}
