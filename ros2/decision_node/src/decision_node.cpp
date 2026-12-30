// Decision node: watches the state of GNSS and LiDAR odometry and tells PX4 to stop, continue or land.
//
// The decision itself is made in state_machine.hpp, this file only talks to PX4.
//   UNCERTAIN: the vehicle is stopped and the current target is stored.
//   Return from UNCERTAIN: the vehicle continues to the stored target.
//   SAFE: land command. It is given while the PX4 position estimate is still good so that the vehicle does not
//   drift sideways.
//   If the PX4 horizontal position is still trustworthy (e.g. with optical flow, small eph) the landing starts
//   once the vehicle has reached the chosen spot. PX4's land mode lands where the vehicle is. If the vehicle lands
//   while still moving it can touch the branches at the edge of the chosen spot (22.12, in one flight it hit a
//   branch at 1 m and tipped over).
// Commands are only given in Hold mode. In any other mode (take-off, remote control, PX4's own landing) the node
// does not interfere.
//
// Decision method (decision_method parameter, the three methods of the 2209-A proposal):
//   rule (default): wide-limit rules. The mission continues as long as odometry stays healthy.
//   conservative: same rules, and 4 s after GNSS loss the odometry health is checked against a fixed threshold
//     (structural complexity, threshold from the training data, tools/measurement/conservative_threshold.py).
//   edge_ai: same rules, and 4 s after the loss the model decides from 8 inputs computed from the bridge topic
//     /model_input.
// "Land" moves GNSS_LOSS to SAFE (stop, choose a spot, land). The rules (odometry loss, rejection) always apply,
// and neither the conservative threshold nor the model can relax them.
//
// The stopping point is chosen from the ground map: among the places seen while LiDAR was healthy, the cell
// closest to the braking point with no obstacle around it. Since the vehicle lands where it stops, the stopping
// point is also the possible landing spot.

#include <cmath>
#include <deque>
#include <fstream>
#include <limits>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <px4_msgs/msg/position_setpoint_triplet.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_command_ack.hpp>
#include <px4_msgs/msg/vehicle_gnss.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_msgs/msg/u_int8.hpp>

#include "decision_node/edge_ai_model.hpp"
#include "decision_node/ground_map.hpp"
#include "decision_node/model_input.hpp"
#include "decision_node/state_machine.hpp"

using OdometryMsg = nav_msgs::msg::Odometry;
using px4_msgs::msg::PositionSetpointTriplet;
using px4_msgs::msg::VehicleCommand;
using px4_msgs::msg::VehicleCommandAck;
using px4_msgs::msg::VehicleGnss;
using px4_msgs::msg::VehicleLocalPosition;
using px4_msgs::msg::VehicleStatus;
using sensor_msgs::msg::PointCloud2;

// PX4 appends _v1, _v2 to the topic names of messages whose version was increased.
template <typename T>
std::string topicName(const std::string &name) {
  return T::MESSAGE_VERSION > 0 ? name + "_v" + std::to_string(T::MESSAGE_VERSION) : name;
}

class DecisionNode : public rclcpp::Node {
public:
  DecisionNode() : Node("decision_node") {
    // PX4 switches to its own landing about 4.8 s after losing position and does not hold horizontally.
    // The decision must come before that.
    max_wait_       = declare_parameter<double>("max_wait", 4.0);        // [s]
    return_confirm_ = declare_parameter<double>("return_confirm", 0.5);  // [s]
    brake_accel_    = declare_parameter<double>("brake_accel", 3.0);     // [m/s^2] MPC_ACC_HOR
    brake_delay_    = declare_parameter<double>("brake_delay", 0.6);     // [s] same as the PX4 navigator
    ground_check_   = declare_parameter<bool>("ground_check", true);
    search_radius_  = declare_parameter<double>("search_radius", 6.0);   // [m] around the braking point
    // [m] minimum distance of the landing spot from obstacles. With 2 m the flow vehicle came within 1.9 m of a
    // trunk, 3 m by user decision (22.12)
    clearance_      = declare_parameter<double>("clearance", 3.0);
    map_file_       = declare_parameter<std::string>("map_file", "");     // if set, the map is written at decision time
    lidar_height_   = declare_parameter<double>("lidar_height", 0.30);   // [m] relative to the body
    arrival_radius_ = declare_parameter<double>("arrival_radius", 0.3);  // [m] land once this close to the spot
    arrival_speed_  = declare_parameter<double>("arrival_speed", 0.2);   // [m/s] and horizontal speed below this
    max_arrival_    = declare_parameter<double>("max_arrival_time", 5.0);  // [s] longest wait for arrival
    // Without flow eph was 1.5-1.6 m at 4 s, with optical flow 0.7-0.85 m (22.12). The threshold separates the two.
    max_eph_        = declare_parameter<double>("max_eph", 1.0);         // [m]
    machine_        = StateMachine(max_wait_, return_confirm_);
    method_         = declare_parameter<std::string>("decision_method", "rule");
    model_threshold_ = declare_parameter<double>("model_threshold", 0.984345534482278);  // mlp_info.json "threshold"
    conservative_threshold_ =
        declare_parameter<double>("conservative_threshold", 0.66105);  // conservative_threshold.json "threshold"
    if (method_ != "rule" && method_ != "conservative" && method_ != "edge_ai") {
      throw std::invalid_argument("decision_method must be rule, conservative or edge_ai");
    }
    // Route in the PX4 local frame (north, east): waypoint and target. The remaining path is the first model input.
    route_ = declare_parameter<std::vector<double>>("route", std::vector<double>{});
    if (method_ == "edge_ai") {
      const auto file = declare_parameter<std::string>("model_file", "");
      if (route_.size() != 4) {
        throw std::invalid_argument("edge_ai needs route [wp_north, wp_east, target_north, target_east]");
      }
      model_ = std::make_unique<EdgeAiModel>(file);
      RCLCPP_INFO(get_logger(), "edge_ai: model %s threshold %.6f", file.c_str(), model_threshold_);
    }
    if (method_ != "rule") {
      input_sub_ = create_subscription<std_msgs::msg::Float32MultiArray>(
          "/model_input", 50, [this](std_msgs::msg::Float32MultiArray::ConstSharedPtr m) { inputArrived(*m); });
      decision_pub_ = create_publisher<std_msgs::msg::Float32MultiArray>("/model_decision", 10);
      RCLCPP_INFO(get_logger(), "decision_method %s", method_.c_str());
    }

    const auto qos = rclcpp::SensorDataQoS();
    gnss_sub_ = create_subscription<VehicleGnss>("/fmu/out/vehicle_gnss", qos, [this](VehicleGnss::ConstSharedPtr m) {
      gnss_time_ = m->timestamp * 1e-6;
      gnss_fix_  = m->receiver.fix_type >= 3;
    });
    odom_sub_ = create_subscription<std_msgs::msg::UInt8>(
        "/odometry_status", 10, [this](std_msgs::msg::UInt8::ConstSharedPtr m) {
          odom_time_ = now_;
          odom_      = static_cast<Odometry>(m->data);
        });
    status_sub_ = create_subscription<VehicleStatus>(
        topicName<VehicleStatus>("/fmu/out/vehicle_status"), qos, [this](VehicleStatus::ConstSharedPtr m) {
          const bool armed = m->arming_state == VehicleStatus::ARMING_STATE_ARMED;
          if (armed && !armed_) {
            machine_         = StateMachine(max_wait_, return_confirm_);
            input_           = ModelInput();
            model_land_      = false;
            command_         = Command::NONE;
            awaiting_arrival_ = false;
            has_stop_point_  = false;
          }
          armed_ = armed;
          hold_  = m->nav_state == VehicleStatus::NAVIGATION_STATE_AUTO_LOITER;
        });
    target_sub_ = create_subscription<PositionSetpointTriplet>(
        "/fmu/out/position_setpoint_triplet", qos, [this](PositionSetpointTriplet::ConstSharedPtr m) {
          // While the vehicle is stopped PX4 shows the stopping point as target, do not overwrite the real target.
          if (machine_.state() != State::UNCERTAIN && command_ == Command::NONE) {
            target_ = m;
          }
        });
    ack_sub_ = create_subscription<VehicleCommandAck>(
        topicName<VehicleCommandAck>("/fmu/out/vehicle_command_ack"), qos,
        [this](VehicleCommandAck::ConstSharedPtr m) { ackArrived(*m); });
    position_sub_ = create_subscription<VehicleLocalPosition>(
        topicName<VehicleLocalPosition>("/fmu/out/vehicle_local_position"), qos,
        [this](VehicleLocalPosition::ConstSharedPtr m) {
          position_ = m;
          // Remaining path from the PX4 position at the last moment GNSS had a fix (same moment as px4_position
          // in dataset.py, at most one position message apart).
          if (gnss_fix_) {
            loss_north_ = m->x;
            loss_east_  = m->y;
          }
          px4_history_.push_back(m);
          while (m->timestamp - px4_history_.front()->timestamp > 2000000) {
            px4_history_.pop_front();
          }
          px4_stamp_ = m->timestamp;
          now_       = m->timestamp * 1e-6;
          loop();
        });
    cloud_sub_ = create_subscription<PointCloud2>("/lidar_3d/points", qos, [this](PointCloud2::ConstSharedPtr m) {
      clouds_[key(m->header)] = m;
      while (clouds_.size() > 5) {
        clouds_.erase(clouds_.begin());
      }
    });
    lidar_odom_sub_ = create_subscription<OdometryMsg>("/lidar_odom", 10, [this](OdometryMsg::ConstSharedPtr m) {
      addToMap(*m);
    });
    command_pub_ = create_publisher<VehicleCommand>(topicName<VehicleCommand>("/fmu/in/vehicle_command"), 10);
    RCLCPP_INFO(get_logger(), "started: max_wait=%.1f s return_confirm=%.1f s", max_wait_, return_confirm_);
  }

private:
  enum class Command { NONE, STOP, CONTINUE, LAND };

  // Runs on every PX4 position message. All times are measured with the PX4 clock.
  void loop() {
    if (!armed_) {
      return;
    }
    const bool     gnss     = gnss_fix_ && now_ - gnss_time_ < 1.0;
    const Odometry odom     = now_ - odom_time_ < 0.5 ? odom_ : Odometry::LOST;
    const State    previous = machine_.state();
    State          next     = machine_.update(now_, gnss, odom);
    if (next != State::GNSS_LOSS && next != State::UNCERTAIN) {
      model_land_ = false;  // GNSS came back or the rules are already landing
    }
    if (model_land_ && next == State::GNSS_LOSS) {
      next        = machine_.landDecision();
      model_land_ = false;
      RCLCPP_WARN(get_logger(), "%s: land decision applied", method_.c_str());
    }
    if (next != previous) {
      RCLCPP_WARN(get_logger(), "STATE %s > %s t=%.3f hold=%d", name(previous), name(next), now_, hold_);
      if (next == State::SAFE) {
        // If SAFE was entered directly while moving (the bridge rejected odometry, e.g. camera check), a stopping
        // point is chosen first, otherwise the vehicle lands fast where it is and can touch nearby branches (26.12,
        // it tipped over in one full-forest flight). The arrival wait is extended to cover braking.
        arrival_time_ = max_arrival_;
        if (previous == State::GNSS_LOSS && positionTrusted()) {
          start(Command::STOP);
          arrival_time_ = max_arrival_ + max_wait_;
        }
        if (has_stop_point_ && positionTrusted()) {
          RCLCPP_INFO(get_logger(), "position trusted (eph %.2f m), waiting to reach the chosen spot (distance %.2f m)",
                      position_->eph, stopDistance());
          awaiting_arrival_ = true;
          arrival_start_    = now_;
        } else {
          start(Command::LAND);
        }
      } else if (next == State::UNCERTAIN) {
        start(Command::STOP);
      } else if (previous == State::UNCERTAIN) {
        start(Command::CONTINUE);
      }
    }
    if (awaiting_arrival_) {
      const double distance = stopDistance(), speed = std::hypot(position_->vx, position_->vy);
      const char  *reason   = nullptr;
      if (machine_.state() != State::SAFE) {
        awaiting_arrival_ = false;
      } else if (!positionTrusted()) {
        reason = "position no longer trusted";
      } else if (distance < arrival_radius_ && speed < arrival_speed_) {
        reason = "reached the chosen spot";
      } else if (now_ - arrival_start_ > arrival_time_) {
        reason = "arrival time over";
      }
      if (reason) {
        RCLCPP_WARN(get_logger(), "%s: distance %.2f m speed %.2f m/s eph %.2f m, landing after %.1f s", reason,
                    distance, speed, position_->eph, now_ - arrival_start_);
        awaiting_arrival_ = false;
        start(Command::LAND);
      }
    }
    if (command_ != Command::NONE && now_ - last_sent_ >= 0.3) {
      send();
    }
  }

  // Model input row from the bridge. When the decision window ends the model runs. A "land" decision is applied
  // in the next loop, or once the state returns to GNSS_LOSS if it is UNCERTAIN (odometry lost).
  void inputArrived(const std_msgs::msg::Float32MultiArray &m) {
    if (m.data.size() < C_COLUMN_COUNT || !armed_) {
      return;
    }
    InputRow r{};
    for (int i = 0; i < C_COLUMN_COUNT; ++i) {
      r[i] = m.data[i];
    }
    auto in = input_.add(r);
    if (!in) {
      return;
    }
    if (route_.size() == 4) {
      (*in)[0] = remainingPath(route_[0], route_[1], route_[2], route_[3], loss_north_, loss_east_);
    }
    // Conservative: the score is the decision-window mean of structural complexity. Edge AI: the model's
    // probability of "continue". If the score is not a number (missing input), land.
    const double p         = model_ ? model_->continueProbability(*in) : (*in)[2];
    const double threshold = model_ ? model_threshold_ : conservative_threshold_;
    const bool   go_on     = std::isfinite(p) && p >= threshold;
    model_land_            = !go_on;
    RCLCPP_WARN(get_logger(),
                "%s decision %s p=%.6f remaining_path=%.1f m sc_before=%.3f sc_mean=%.3f var=%.5f inl=%.3f icp=%.0f "
                "cd_before=%.3f cd_last=%.3f state=%s",
                method_.c_str(), go_on ? "CONTINUE" : "LAND", p, (*in)[0], (*in)[1], (*in)[2], (*in)[3], (*in)[4],
                (*in)[5], (*in)[6], (*in)[7], name(machine_.state()));
    std_msgs::msg::Float32MultiArray d;
    for (double v : *in) {
      d.data.push_back(static_cast<float>(v));
    }
    d.data.push_back(static_cast<float>(p));
    d.data.push_back(go_on ? 1.0F : 0.0F);
    decision_pub_->publish(d);
  }

  bool positionTrusted() const {
    return position_ && position_->xy_valid && std::isfinite(position_->eph) && position_->eph < max_eph_;
  }

  double stopDistance() const { return std::hypot(position_->x - stop_north_, position_->y - stop_east_); }

  void start(Command c) {
    if (!hold_) {
      RCLCPP_WARN(get_logger(), "vehicle not in Hold mode, no command given");
      command_ = Command::NONE;
      return;
    }
    if (c == Command::STOP) {
      stopPoint();
    }
    command_   = c;
    attempts_  = 0;
    last_sent_ = -1.0;
  }

  template <typename Header>
  static int64_t key(const Header &h) {
    return rclcpp::Time(h.stamp).nanoseconds();
  }

  // The points of a scan are moved into the PX4 frame with the odometry and PX4 position of the same moment.
  // The map is only updated while the bridge finds odometry healthy.
  void addToMap(const OdometryMsg &o) {
    const auto c = clouds_.find(key(o.header));
    if (c == clouds_.end() || odom_ != Odometry::HEALTHY || now_ - odom_time_ > 0.5 || px4_history_.empty()) {
      return;
    }
    const uint64_t t = static_cast<uint64_t>(key(o.header) / 1000);
    VehicleLocalPosition::ConstSharedPtr px4;
    for (const auto &k : px4_history_) {
      if (!px4 ||
          std::llabs(static_cast<int64_t>(k->timestamp - t)) < std::llabs(static_cast<int64_t>(px4->timestamp - t))) {
        px4 = k;
      }
    }
    if (std::llabs(static_cast<int64_t>(px4->timestamp - t)) > 100000 || !px4->xy_valid) {
      return;
    }
    const auto  &q   = o.pose.pose.orientation;
    // Odometry is in the front-left-up (FLU) frame, PX4 in north-east-down. Heading difference as in the bridge.
    const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    const double a   = px4->heading + yaw;
    const double ca = std::cos(a), sa = std::sin(a);
    // Rotation from the body to the odometry frame (from the quaternion)
    const double r00 = 1 - 2 * (q.y * q.y + q.z * q.z), r01 = 2 * (q.x * q.y - q.w * q.z), r02 = 2 * (q.x * q.z + q.w * q.y);
    const double r10 = 2 * (q.x * q.y + q.w * q.z), r11 = 1 - 2 * (q.x * q.x + q.z * q.z), r12 = 2 * (q.y * q.z - q.w * q.x);
    const double r20 = 2 * (q.x * q.z - q.w * q.y), r21 = 2 * (q.y * q.z + q.w * q.x), r22 = 1 - 2 * (q.x * q.x + q.y * q.y);
    const double height0 = -px4->z;

    sensor_msgs::PointCloud2ConstIterator<float> x(*c->second, "x"), y(*c->second, "y"), z(*c->second, "z");
    for (size_t i = 0; x != x.end(); ++x, ++y, ++z, ++i) {
      if (i % 3 != 0 || !std::isfinite(*x) || *x * *x + *y * *y > 900.0F) {
        continue;  // one point in three, within 30 m
      }
      const double gz = *z + lidar_height_;
      const double dx = r00 * *x + r01 * *y + r02 * gz, dy = r10 * *x + r11 * *y + r12 * gz, dz = r20 * *x + r21 * *y + r22 * gz;
      // The (dx, dy) offset in the odometry frame goes first to FRD (y changes sign), then to north-east with the
      // heading difference
      const double north = px4->x + ca * dx + sa * dy;
      const double east  = px4->y + sa * dx - ca * dy;
      ground_.add(north, east, height0 + dz);
    }
    ++scan_count_;
  }

  // Current position plus braking distance. PX4's position-free "stop" command is not used: within NAV_LOITER_RAD
  // (80 m) of the target it keeps the old target and the vehicle does not stop (tests of 21.12.2026).
  void stopPoint() {
    constexpr double kEarthRadius = 6371000.0;
    constexpr double kDeg         = 180.0 / M_PI;
    const double speed = std::hypot(position_->vx, position_->vy);
    const double time  = speed / (2.0 * brake_accel_) + brake_delay_;  // same as PX4 TrajMath
    Point2       p{position_->x + position_->vx * time, position_->y + position_->vy * time};
    RCLCPP_INFO(get_logger(), "braking point: north %.1f east %.1f (speed %.1f m/s, braking %.1f m, map %d scans)",
                p.north, p.east, speed, speed * time, scan_count_);
    if (!map_file_.empty()) {
      std::ofstream f(map_file_);
      f << "# braking point " << p.north << ',' << p.east << '\n';
      ground_.write(f);
    }
    if (ground_check_) {
      if (const auto spot = ground_.nearestFreeSpot(p, search_radius_, clearance_)) {
        RCLCPP_INFO(get_logger(), "free spot: north %.1f east %.1f (%.1f m from the braking point)", spot->north,
                    spot->east, std::hypot(spot->north - p.north, spot->east - p.east));
        p = *spot;
      } else if (const auto open = ground_.mostOpenSpot(p, search_radius_, clearance_)) {
        RCLCPP_WARN(get_logger(),
                    "no free spot found, most open spot: north %.1f east %.1f clearance %.1f m (%.1f m from the "
                    "braking point)",
                    open->point.north, open->point.east, open->clearance,
                    std::hypot(open->point.north - p.north, open->point.east - p.east));
        p = open->point;
      } else {
        RCLCPP_WARN(get_logger(), "no observed ground within %.0f m, stopping at the braking point", search_radius_);
      }
    }
    stop_north_     = p.north;
    stop_east_      = p.east;
    has_stop_point_ = true;
    stop_lat_       = position_->ref_lat + p.north / kEarthRadius * kDeg;
    stop_lon_       = position_->ref_lon + p.east / (kEarthRadius * std::cos(position_->ref_lat / kDeg)) * kDeg;
  }

  // Repeated every 0.3 s until PX4 accepts.
  void send() {
    if (!hold_ || ++attempts_ > 10) {
      RCLCPP_ERROR(get_logger(), "command dropped: hold=%d attempts=%d", hold_, attempts_);
      command_ = Command::NONE;
      return;
    }
    last_sent_ = now_;

    constexpr float kNone = std::numeric_limits<float>::quiet_NaN();
    VehicleCommand  c{};
    c.timestamp        = px4_stamp_;
    c.target_system    = 1;
    c.target_component = 1;
    c.source_system    = 1;
    c.source_component = 1;
    c.from_external    = true;
    c.param1 = c.param4 = c.param7 = kNone;
    c.param5 = c.param6 = std::numeric_limits<double>::quiet_NaN();
    if (command_ == Command::LAND) {
      c.command = VehicleCommand::VEHICLE_CMD_NAV_LAND;
    } else {
      const bool has_target = target_ && target_->current.valid;
      c.command = VehicleCommand::VEHICLE_CMD_DO_REPOSITION;
      c.param2  = 1.0F;  // stay in Hold mode
      if (has_target) {
        c.param1 = target_->current.cruising_speed;
      }
      if (command_ == Command::STOP) {
        c.param5 = stop_lat_;
        c.param6 = stop_lon_;
      } else if (!has_target) {
        RCLCPP_ERROR(get_logger(), "no stored target, vehicle waits in place");
        command_ = Command::NONE;
        return;
      } else {
        c.param5 = target_->current.lat;
        c.param6 = target_->current.lon;
        c.param7 = target_->current.alt;
      }
    }
    command_pub_->publish(c);
  }

  void ackArrived(const VehicleCommandAck &m) {
    const auto expected =
        command_ == Command::LAND ? VehicleCommand::VEHICLE_CMD_NAV_LAND : VehicleCommand::VEHICLE_CMD_DO_REPOSITION;
    if (command_ == Command::NONE || attempts_ == 0 || m.command != expected) {
      return;
    }
    if (m.result == VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED) {
      static const char *const names[] = {"none", "STOP", "CONTINUE", "LAND"};
      RCLCPP_INFO(get_logger(), "PX4 accepted: %s t=%.3f", names[static_cast<int>(command_)], now_);
      command_ = Command::NONE;
    }
  }

  double      max_wait_ = 0.0, return_confirm_ = 0.0;
  double      brake_accel_ = 0.0, brake_delay_ = 0.0;
  double      stop_lat_ = 0.0, stop_lon_ = 0.0;
  double      stop_north_ = 0.0, stop_east_ = 0.0;
  bool        has_stop_point_ = false;
  double      arrival_time_ = 0.0;
  double      arrival_radius_ = 0.0, arrival_speed_ = 0.0, max_arrival_ = 0.0, max_eph_ = 0.0;
  bool        awaiting_arrival_ = false;
  double      arrival_start_ = 0.0;
  bool        ground_check_ = true;
  std::string map_file_;
  double      search_radius_ = 0.0, clearance_ = 0.0, lidar_height_ = 0.0;
  GroundMap   ground_{0.5};
  int         scan_count_ = 0;
  std::map<int64_t, PointCloud2::ConstSharedPtr>   clouds_;
  std::deque<VehicleLocalPosition::ConstSharedPtr> px4_history_;
  rclcpp::Subscription<PointCloud2>::SharedPtr     cloud_sub_;
  rclcpp::Subscription<OdometryMsg>::SharedPtr     lidar_odom_sub_;
  StateMachine machine_{0.0, 0.0};

  uint64_t px4_stamp_ = 0;
  double   now_       = 0.0;
  double   gnss_time_ = -10.0;
  double   odom_time_ = -10.0;
  bool     gnss_fix_  = false;
  bool     armed_     = false;
  bool     hold_      = false;
  Odometry odom_      = Odometry::LOST;

  Command command_   = Command::NONE;  // command waiting for PX4 to accept
  int     attempts_  = 0;
  double  last_sent_ = -1.0;

  PositionSetpointTriplet::ConstSharedPtr target_;
  VehicleLocalPosition::ConstSharedPtr    position_;
  rclcpp::Subscription<VehicleGnss>::SharedPtr             gnss_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr    odom_sub_;
  rclcpp::Subscription<VehicleStatus>::SharedPtr           status_sub_;
  rclcpp::Subscription<PositionSetpointTriplet>::SharedPtr target_sub_;
  rclcpp::Subscription<VehicleCommandAck>::SharedPtr       ack_sub_;
  rclcpp::Subscription<VehicleLocalPosition>::SharedPtr    position_sub_;
  rclcpp::Publisher<VehicleCommand>::SharedPtr             command_pub_;

  std::string                  method_;
  double                       model_threshold_        = 1.0;
  double                       conservative_threshold_ = 1.0;
  std::vector<double>          route_;
  std::unique_ptr<EdgeAiModel> model_;
  ModelInput                   input_;
  bool                         model_land_ = false;
  double                       loss_north_ = std::numeric_limits<double>::quiet_NaN();
  double                       loss_east_  = std::numeric_limits<double>::quiet_NaN();
  rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr input_sub_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr    decision_pub_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DecisionNode>());
  rclcpp::shutdown();
  return 0;
}
