// Gives the PX4 attitude estimate and IMU measurements to RTAB-Map as sensor_msgs/Imu (26.12.2026).
//
// Pure LiDAR odometry drifts in pitch on long routes: 96 m vertical and 16 m horizontal error after 340 m
// (data_collection pilot, Sorunlar_Gunlugu.md). If icp_odometry gets an IMU topic and Icp/Force4DoF is on, ICP only
// estimates x, y, z and yaw, and roll and pitch come from the IMU.
// The Gazebo IMU sensor is not used: it gives the attitude from the simulation ground truth (truth leak).
// The PX4 EKF2 attitude (gyroscope, accelerometer, compass) exists on a real vehicle too.
//
// SensorCombined is an unversioned message (no MESSAGE_VERSION), the topic name is used as it is.
// Attitude from /fmu/out/vehicle_attitude (FRD body to NED world), angular rate and acceleration from
// /fmu/out/sensor_combined (FRD). In ROS the world is ENU and the body FLU. Time stamps use the PX4 clock (the
// simulation clock in SITL, UXRCE_DDS_SYNCT=0).

#include <cmath>
#include <memory>
#include <string>

#include <px4_msgs/msg/sensor_combined.hpp>
#include <px4_msgs/msg/vehicle_attitude.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <tf2/LinearMath/Quaternion.h>

using px4_msgs::msg::SensorCombined;
using px4_msgs::msg::VehicleAttitude;
using sensor_msgs::msg::Imu;

template <typename T>
std::string topicName(const std::string &name) {
  return T::MESSAGE_VERSION > 0 ? name + "_v" + std::to_string(T::MESSAGE_VERSION) : name;
}

class Px4Imu : public rclcpp::Node {
public:
  Px4Imu() : Node("px4_imu") {
    // NED to ENU: 90 degrees about z and 180 degrees about x (px4_ros_com frame_transforms)
    ned_enu_.setRPY(M_PI, 0.0, M_PI_2);
    frd_flu_.setRPY(M_PI, 0.0, 0.0);
    const auto qos = rclcpp::SensorDataQoS();
    imu_sub_ = create_subscription<SensorCombined>(
        "/fmu/out/sensor_combined", qos, [this](SensorCombined::ConstSharedPtr m) { imu_ = m; });
    attitude_sub_ = create_subscription<VehicleAttitude>(
        topicName<VehicleAttitude>("/fmu/out/vehicle_attitude"), qos, [this](VehicleAttitude::ConstSharedPtr m) { send(*m); });
    pub_ = create_publisher<Imu>("/px4_imu", rclcpp::SensorDataQoS());
  }

private:
  void send(const VehicleAttitude &a) {
    if (!std::isfinite(a.q[0])) {
      return;
    }
    const tf2::Quaternion q_ned_frd(a.q[1], a.q[2], a.q[3], a.q[0]);  // PX4 order w, x, y, z
    tf2::Quaternion       q = ned_enu_ * q_ned_frd * frd_flu_;
    q.normalize();

    Imu m;
    m.header.stamp    = rclcpp::Time(static_cast<int64_t>(a.timestamp_sample) * 1000);
    m.header.frame_id = "base_link";
    m.orientation.x   = q.x();
    m.orientation.y   = q.y();
    m.orientation.z   = q.z();
    m.orientation.w   = q.w();
    m.orientation_covariance = {0.0003, 0, 0, 0, 0.0003, 0, 0, 0, 0.003};  // about 1 degree roll/pitch, about 3 degrees yaw
    if (imu_) {
      // FRD to FLU: y and z change sign
      m.angular_velocity.x    = imu_->gyro_rad[0];
      m.angular_velocity.y    = -imu_->gyro_rad[1];
      m.angular_velocity.z    = -imu_->gyro_rad[2];
      m.linear_acceleration.x = imu_->accelerometer_m_s2[0];
      m.linear_acceleration.y = -imu_->accelerometer_m_s2[1];
      m.linear_acceleration.z = -imu_->accelerometer_m_s2[2];
    } else {
      m.angular_velocity_covariance[0]    = -1.0;  // no measurement
      m.linear_acceleration_covariance[0] = -1.0;
    }
    pub_->publish(m);
  }

  tf2::Quaternion                               ned_enu_, frd_flu_;
  SensorCombined::ConstSharedPtr                imu_;
  rclcpp::Subscription<SensorCombined>::SharedPtr  imu_sub_;
  rclcpp::Subscription<VehicleAttitude>::SharedPtr attitude_sub_;
  rclcpp::Publisher<Imu>::SharedPtr             pub_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Px4Imu>());
  rclcpp::shutdown();
  return 0;
}
