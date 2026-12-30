// State machine that decides what to do from the state of the position sources.
// It knows nothing about PX4 or ROS, so it can be tested without flying and reused on another vehicle.
#pragma once

enum class Odometry { HEALTHY = 0, LOST = 1, REJECTED = 2 };

enum class State {
  NORMAL,     // GNSS healthy
  GNSS_LOSS,  // no GNSS, odometry healthy: the mission continues
  UNCERTAIN,  // neither: the vehicle stops and waits for odometry to come back
  SAFE        // odometry did not come back or was rejected: the vehicle lands. This state is never left.
};

inline const char *name(State s) {
  switch (s) {
    case State::NORMAL: return "NORMAL";
    case State::GNSS_LOSS: return "GNSS_LOSS";
    case State::UNCERTAIN: return "UNCERTAIN";
    default: return "SAFE";
  }
}

class StateMachine {
public:
  // max_wait: time allowed without odometry in UNCERTAIN [s]
  // return_confirm: time odometry must stay healthy without a break before the mission resumes [s]
  StateMachine(double max_wait, double return_confirm) : max_wait_(max_wait), return_confirm_(return_confirm) {}

  State update(double t, bool gnss_healthy, Odometry odom) {
    if (state_ == State::SAFE) {
      return state_;
    }
    if (gnss_healthy) {
      return state_ = State::NORMAL;
    }
    if (odom == Odometry::REJECTED) {
      return state_ = State::SAFE;
    }
    if (odom == Odometry::LOST) {
      if (state_ != State::UNCERTAIN || return_start_ >= 0.0) {
        loss_start_ = t;
      }
      return_start_ = -1.0;
      return state_ = (t - loss_start_ >= max_wait_) ? State::SAFE : State::UNCERTAIN;
    }
    if (state_ == State::UNCERTAIN) {
      if (return_start_ < 0.0) {
        return_start_ = t;
      }
      if (t - return_start_ < return_confirm_) {
        return state_;
      }
    }
    return_start_ = -1.0;
    return state_ = State::GNSS_LOSS;
  }

  State state() const { return state_; }

  // "Land" decision of the Edge AI model (stage 5b). Only effective in GNSS_LOSS: the model may be more cautious
  // than the rules but cannot relax them, so it never changes UNCERTAIN or SAFE.
  State landDecision() {
    if (state_ == State::GNSS_LOSS) {
      state_ = State::SAFE;
    }
    return state_;
  }

private:
  double max_wait_, return_confirm_;
  State  state_        = State::NORMAL;
  double loss_start_   = 0.0;
  double return_start_ = -1.0;  // moment odometry came back while UNCERTAIN
};
