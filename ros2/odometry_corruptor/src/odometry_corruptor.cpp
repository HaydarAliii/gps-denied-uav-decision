// Test only: sits between RTAB-Map and the bridge and corrupts the odometry on purpose.
//
// Until a /corrupt message arrives everything is passed through unchanged. After the message the odometry is shown
// as lost for "loss_time" seconds, then a position marked "healthy" but shifted sideways by "shift" metres is given.
// If "velocity_error" > 0, after the return the position also drifts along the odometry x axis at this speed: the
// motion between scans is wrong too (to test the bridge's velocity fallback).
// If "corrupt_distance" > 0 no message is waited for, the corruption starts by itself once the vehicle is this far
// from the start.

#include <cmath>
#include <memory>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rtabmap_msgs/msg/odom_info.hpp>
#include <std_msgs/msg/empty.hpp>

using nav_msgs::msg::Odometry;
using rtabmap_msgs::msg::OdomInfo;

class OdometryCorruptor : public rclcpp::Node {
public:
  OdometryCorruptor() : Node("odometry_corruptor") {
    loss_time_      = declare_parameter<double>("loss_time", 3.0);       // [s]
    shift_          = declare_parameter<double>("shift", 0.0);           // [m]
    velocity_error_ = declare_parameter<double>("velocity_error", 0.0);  // [m/s]

    corrupt_distance_ = declare_parameter<double>("corrupt_distance", 0.0);  // [m]

    odom_pub_    = create_publisher<Odometry>("/corrupted_odom", 10);
    info_pub_    = create_publisher<OdomInfo>("/corrupted_odom_info", 10);
    corrupt_sub_ = create_subscription<std_msgs::msg::Empty>("/corrupt", 1, [this](std_msgs::msg::Empty::ConstSharedPtr) {
      start();
    });
    odom_sub_ = create_subscription<Odometry>("/lidar_odom", 10, [this](Odometry::UniquePtr m) {
      last_stamp_ = rclcpp::Time(m->header.stamp).seconds();
      if (corrupt_distance_ > 0.0 && m->pose.covariance[0] < 9999.0 &&
          std::hypot(m->pose.pose.position.x, m->pose.pose.position.y) >= corrupt_distance_) {
        start();
      }
      if (lost(last_stamp_)) {
        m->pose.covariance[0] = m->pose.covariance[7] = 9999.0;  // this is how RTAB-Map reports a loss
      } else if (corrupted(last_stamp_)) {
        m->pose.pose.position.y += shift_;
        m->pose.pose.position.x += velocity_error_ * (last_stamp_ - start_ - loss_time_);
      }
      odom_pub_->publish(std::move(m));
    });
    info_sub_ = create_subscription<OdomInfo>("/lidar_odom_info_lite", 10, [this](OdomInfo::UniquePtr m) {
      if (lost(rclcpp::Time(m->header.stamp).seconds())) {
        m->lost = true;
      }
      info_pub_->publish(std::move(m));
    });
  }

private:
  void start() {
    if (start_ < 0.0) {
      start_ = last_stamp_;
      RCLCPP_WARN(get_logger(), "CORRUPTION started t=%.3f loss=%.1f s shift=%.1f m velocity_error=%.2f m/s", start_,
                  loss_time_, shift_, velocity_error_);
    }
  }
  bool corrupted(double t) const { return start_ >= 0.0 && t > start_; }
  bool lost(double t) const { return corrupted(t) && t <= start_ + loss_time_; }

  double loss_time_, shift_, velocity_error_, corrupt_distance_;
  double start_      = -1.0;
  double last_stamp_ = 0.0;

  rclcpp::Publisher<Odometry>::SharedPtr                odom_pub_;
  rclcpp::Publisher<OdomInfo>::SharedPtr                info_pub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr corrupt_sub_;
  rclcpp::Subscription<Odometry>::SharedPtr             odom_sub_;
  rclcpp::Subscription<OdomInfo>::SharedPtr             info_sub_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OdometryCorruptor>());
  rclcpp::shutdown();
  return 0;
}
