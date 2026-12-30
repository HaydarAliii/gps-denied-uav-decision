// GNSS health monitor
//
// The MRS GPS estimator reads the position from the PX4 EKF2 output and only checks whether the message arrives on
// time. When the GPS receiver loses its fix, EKF2 keeps propagating the estimate from the IMU for a while, so the
// loss is not visible in MRS.
//
// This node watches the raw receiver state (hw_api/gnss_status: fix type, horizontal accuracy). If the loss is
// confirmed over consecutive messages, it calls the MRS eland service and lands the vehicle in a controlled way
// while the position estimate can still be trusted.

#include <chrono>
#include <memory>
#include <string>

#include <mrs_msgs/msg/gps_info.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

using namespace std::chrono_literals;

class GnssHealthMonitor : public rclcpp::Node {
public:
  GnssHealthMonitor() : Node("gnss_health_monitor") {
    const auto uav = declare_parameter<std::string>("uav_name", "uav1");
    min_fix_type_  = declare_parameter<int>("min_fix_type", 3);          // 3: 3D fix
    max_h_acc_     = declare_parameter<double>("max_h_acc", 5.0);        // [m]
    timeout_       = declare_parameter<double>("timeout", 0.5);          // [s] if no message arrives
    consecutive_   = declare_parameter<int>("consecutive_messages", 3);  // to confirm the loss
    action_        = declare_parameter<std::string>("action", "eland");  // eland | none

    sub_ = create_subscription<mrs_msgs::msg::GpsInfo>(
        "/" + uav + "/hw_api/gnss_status", rclcpp::SensorDataQoS(),
        [this](mrs_msgs::msg::GpsInfo::ConstSharedPtr msg) { messageArrived(*msg); });

    event_pub_ = create_publisher<std_msgs::msg::String>("~/event", rclcpp::QoS(10).transient_local());
    eland_     = create_client<std_srvs::srv::Trigger>("/" + uav + "/control_manager/eland");
    timer_     = create_wall_timer(50ms, [this]() { checkTimeout(); });

    RCLCPP_INFO(get_logger(), "started: min_fix_type=%d max_h_acc=%.1f m timeout=%.2f s consecutive=%d action=%s",
                min_fix_type_, max_h_acc_, timeout_, consecutive_, action_.c_str());
  }

private:
  void messageArrived(const mrs_msgs::msg::GpsInfo &m) {
    last_message_     = now();
    message_received_ = true;

    const bool healthy = m.fix_type >= min_fix_type_ && m.h_acc <= max_h_acc_;

    if (healthy) {
      bad_count_ = 0;
      if (!was_healthy_) {
        was_healthy_ = true;  // the fix search before take-off is not counted as a loss
        RCLCPP_INFO(get_logger(), "GNSS healthy, monitoring active (fix=%u h_acc=%.2f m)", m.fix_type, m.h_acc);
      }
      return;
    }

    if (!was_healthy_ || loss_declared_) {
      return;
    }
    if (++bad_count_ >= consecutive_) {
      declareLoss("fix=" + std::to_string(m.fix_type) + " h_acc=" + std::to_string(m.h_acc));
    }
  }

  void checkTimeout() {
    if (!was_healthy_ || loss_declared_ || !message_received_) {
      return;
    }
    const double elapsed = (now() - last_message_).seconds();
    if (elapsed > timeout_) {
      declareLoss("no messages (" + std::to_string(elapsed) + " s)");
    }
  }

  void declareLoss(const std::string &reason) {
    loss_declared_ = true;
    RCLCPP_WARN(get_logger(), "GNSS LOSS: %s", reason.c_str());

    std_msgs::msg::String event;
    event.data = "gnss_loss;" + std::to_string(now().seconds()) + ";" + reason;
    event_pub_->publish(event);

    if (action_ != "eland") {
      return;
    }
    if (!eland_->service_is_ready()) {
      RCLCPP_ERROR(get_logger(), "eland service not ready");
      return;
    }
    eland_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>(),
                               [this](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture f) {
                                 const auto r = f.get();
                                 RCLCPP_WARN(get_logger(), "eland called: success=%d message='%s'", r->success,
                                             r->message.c_str());
                                 std_msgs::msg::String e;
                                 e.data = std::string("eland;") + std::to_string(now().seconds()) + ";" +
                                          (r->success ? "1" : "0") + ";" + r->message;
                                 event_pub_->publish(e);
                               });
  }

  int         min_fix_type_;
  double      max_h_acc_;
  double      timeout_;
  int         consecutive_;
  std::string action_;

  bool         was_healthy_      = false;
  bool         loss_declared_    = false;
  bool         message_received_ = false;
  int          bad_count_        = 0;
  rclcpp::Time last_message_{0, 0, RCL_ROS_TIME};

  rclcpp::Subscription<mrs_msgs::msg::GpsInfo>::SharedPtr sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr     event_pub_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr       eland_;
  rclcpp::TimerBase::SharedPtr                            timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GnssHealthMonitor>());
  rclcpp::shutdown();
  return 0;
}
