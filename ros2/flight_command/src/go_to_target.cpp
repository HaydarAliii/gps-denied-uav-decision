// Sends the vehicle to a point given relative to the take-off point (PX4 DO_REPOSITION command).
// The node exits once PX4 accepts the command. The flight itself is run by PX4's own Hold mode, so the behaviour
// seen at GNSS loss is the PX4 default behaviour.
//
// ros2 run flight_command go_to_target --ros-args -p north:=0.0 -p east:=40.0 -p altitude:=8.0 -p speed:=4.0

#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_command_ack.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <rclcpp/rclcpp.hpp>

using namespace std::chrono_literals;
using px4_msgs::msg::VehicleCommand;
using px4_msgs::msg::VehicleCommandAck;
using px4_msgs::msg::VehicleLocalPosition;

// PX4 appends _v1, _v2 to the topic names of messages whose version was increased.
template <typename T>
std::string topicName(const std::string &name) {
  return T::MESSAGE_VERSION > 0 ? name + "_v" + std::to_string(T::MESSAGE_VERSION) : name;
}

class GoToTarget : public rclcpp::Node {
public:
  GoToTarget() : Node("go_to_target") {
    north_    = declare_parameter<double>("north", 0.0);
    east_     = declare_parameter<double>("east", 0.0);
    altitude_ = declare_parameter<double>("altitude", 8.0);
    speed_    = declare_parameter<double>("speed", 4.0);

    const auto qos = rclcpp::SensorDataQoS();
    position_sub_ = create_subscription<VehicleLocalPosition>(
        topicName<VehicleLocalPosition>("/fmu/out/vehicle_local_position"), qos,
        [this](VehicleLocalPosition::ConstSharedPtr m) { position_ = m; });
    ack_sub_ = create_subscription<VehicleCommandAck>(
        topicName<VehicleCommandAck>("/fmu/out/vehicle_command_ack"), qos,
        [this](VehicleCommandAck::ConstSharedPtr m) { ackArrived(*m); });
    command_pub_ = create_publisher<VehicleCommand>(topicName<VehicleCommand>("/fmu/in/vehicle_command"), 10);
    timer_       = create_wall_timer(500ms, [this]() { send(); });
  }

  bool accepted() const { return accepted_; }

private:
  void send() {
    if (!position_ || !position_->xy_global || !position_->z_global) {
      return;  // PX4 has no global reference yet
    }
    if (command_pub_->get_subscription_count() == 0 || ack_sub_->get_publisher_count() == 0) {
      return;  // PX4 has not connected to the command and ack topics yet
    }
    if (++attempts_ > 20) {
      RCLCPP_ERROR(get_logger(), "PX4 did not accept the command");
      rclcpp::shutdown();
      return;
    }
    constexpr double kEarthRadius = 6371000.0;
    constexpr double kDeg         = 180.0 / M_PI;

    VehicleCommand c{};
    c.timestamp        = position_->timestamp;  // PX4 clock
    c.command          = VehicleCommand::VEHICLE_CMD_DO_REPOSITION;
    c.param1           = static_cast<float>(speed_);
    c.param2           = 1.0F;  // switch to Hold mode
    c.param4           = NAN;   // let PX4 choose the heading
    c.param5           = position_->ref_lat + north_ / kEarthRadius * kDeg;
    c.param6           = position_->ref_lon + east_ / (kEarthRadius * std::cos(position_->ref_lat / kDeg)) * kDeg;
    c.param7           = static_cast<float>(position_->ref_alt + altitude_);
    c.target_system    = 1;
    c.target_component = 1;
    c.source_system    = 1;
    c.source_component = 1;
    c.from_external    = true;
    command_pub_->publish(c);
  }

  void ackArrived(const VehicleCommandAck &m) {
    if (attempts_ == 0 || m.command != VehicleCommand::VEHICLE_CMD_DO_REPOSITION) {
      return;
    }
    if (m.result == VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED) {
      RCLCPP_INFO(get_logger(), "PX4 accepted the command: north %.1f east %.1f altitude %.1f m", north_, east_,
                  altitude_);
      accepted_ = true;
      rclcpp::shutdown();
    } else {
      RCLCPP_WARN(get_logger(), "PX4 rejected the command: result %u", m.result);
    }
  }

  double north_, east_, altitude_, speed_;
  int    attempts_ = 0;
  bool   accepted_ = false;

  VehicleLocalPosition::ConstSharedPtr                  position_;
  rclcpp::Subscription<VehicleLocalPosition>::SharedPtr position_sub_;
  rclcpp::Subscription<VehicleCommandAck>::SharedPtr    ack_sub_;
  rclcpp::Publisher<VehicleCommand>::SharedPtr          command_pub_;
  rclcpp::TimerBase::SharedPtr                          timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<GoToTarget>();
  rclcpp::spin(node);
  return node->accepted() ? 0 : 1;
}
