// Bridge that passes LiDAR odometry to PX4
//
// Checks the RTAB-Map /lidar_odom position and gives it to EKF2 on /fmu/in/vehicle_visual_odometry.
// It runs from the start of the flight. While GNSS is available EKF2 learns the offset between the two sources,
// and after GNSS loss it keeps using the LiDAR position with that alignment.
//
// Scans not sent to PX4:
//   - odometry lost (lost, or covariance 9999)
//   - low inlier ratio. In the tree crash of 17.12.2026 the odometry was 50 m off while lost and covariance
//     looked normal, but the inlier ratio dropped at once (normal flight >= 0.257, after the crash < 0.23).
//
// Return check: if odometry is lost and comes back while there is no GNSS, its position is not trusted at once.
// The motion seen by the odometry and by the PX4 estimate during the loss are compared. If the difference is large
// or the loss was long, the data is not given to PX4 until GNSS returns. Without position PX4 starts its own landing.
//
// Velocity fallback: the position of rejected odometry is not given to PX4, but the velocity from consecutive
// scans is. When the position jumps, the motion between scans usually stays correct. The velocity is sent in the
// body frame (front-right-down), so it is not affected if the odometry's initial heading has drifted too. A
// measurement far from the current PX4 velocity estimate is dropped. PX4 then holds its horizontal position during
// the landing. The velocity bit (4) of EKF2_EV_CTRL must be set.
// Off by default: a constant velocity error of 0.3 m/s passed the comparison and the vehicle drifted into branches
// at that speed (decision_tests, 22.12.2026). It can be enabled once the velocity is checked against an independent
// source (e.g. the camera).
//
// Camera fallback: while LiDAR is lost or rejected, PX4 gets the position of the camera odometry (/camera_odom,
// RTAB-Map rgbd_odometry). The camera counts from its own start, so while LiDAR is healthy the transform between
// the two odometries is updated on every scan, and when LiDAR is lost the camera position is moved into the LiDAR
// frame with the last transform. PX4 thus sees a position in the same frame without a jump, and the reset counter
// is not increased. Switching sources with a stored offset is the same method as in MRS (Sorunlar_Gunlugu.md,
// 22.12.2026). If the camera is lost and restarts, the transform is invalid and the camera is not used until LiDAR
// is healthy again. Only the LiDAR state is reported to the decision node: the camera only holds the position
// during stopping, waiting and landing (user decision).
// Camera check (26.12): in sparse forest LiDAR drifts without breaking off, and the lost flag, covariance and
// inlier ratio do not change. When GNSS is lost the camera-LiDAR alignment is frozen and the LiDAR position is
// compared with the aligned camera. If the horizontal difference exceeds max_drift, LiDAR is rejected until GNSS
// returns (state 2), PX4 gets the camera and the decision node lands the vehicle. If the camera is lost the check
// cannot be made and LiDAR is used as it is.
// The threshold grows with distance (29.12.2026): max_drift + drift_rate x horizontal path flown by LiDAR since
// the GNSS loss. Odometry drift is measured as a percentage of the path flown (KITTI, 0.5-1.4% for LiDAR
// odometry). A fixed 1 m threshold stopped 33 of the 50 training flights that could safely arrive on long routes.
// The rate was chosen on the training seeds (101-110): in arriving flights the difference was a median of 1.4% of
// the path, and 1 m + 2% stops 7 of those 50 flights (Sorunlar_Gunlugu.md).
// If LiDAR was never healthy (no structure in the scan in an open field, RTAB-Map does not start) the camera is
// aligned with the PX4 position itself: while GNSS is healthy the offset between the camera and the PX4
// north-east position and heading is updated continuously. After GNSS loss the camera position is given with
// this last offset in the north-east (NED) frame. With EKF2_EV_CTRL 1 PX4 only uses the horizontal position
// (23.12.2026, open field test).
//
// North-east frame (26.12.2026): in the FRD frame PX4 adds the product of the heading uncertainty and the squared
// distance from the origin to the uncertainty of the external position (EKF2 ev_pos_control.cpp). On a 1000 m route
// the uncertainty jumped from 0.5 m to 21 m at GNSS loss and PX4 started its safety landing. With ned_frame on, the
// heading difference between odometry and PX4 is averaged on every scan while GNSS is available, the position is
// converted to the north-east frame, and the difference is frozen at GNSS loss. PX4 learns the offset between the
// two frames itself while GNSS is available (ev_pos_bias).
//
// The result of each scan is reported to the decision node on /odometry_status: 0 healthy, 1 lost, 2 rejected.
//
// Model input (stage 5b, 26.12.2026): on every scan numbers are published on /model_input in a fixed order
// (order in INPUT_NAMES). They are recorded during data collection, and on the vehicle the Edge AI model reads the
// same topic.
// force_continue: labelling run. The camera is tracked and its difference from LiDAR is published, but the camera
// is not given to PX4 and the camera check does not reject LiDAR. The vehicle flies as far as LiDAR allows.

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <string>

#include <nav_msgs/msg/odometry.hpp>
#include <px4_msgs/msg/vehicle_gnss.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rtabmap_msgs/msg/odom_info.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <tf2/LinearMath/Transform.h>

using nav_msgs::msg::Odometry;
using px4_msgs::msg::VehicleGnss;
using px4_msgs::msg::VehicleLocalPosition;
using px4_msgs::msg::VehicleOdometry;
using rtabmap_msgs::msg::OdomInfo;

// Order of the /model_input array. If it changes, the training data and the model on the vehicle no longer match.
// New values must be appended at the end.
constexpr const char *INPUT_NAMES =
    "t,state,lost,inlier_ratio,variance,structural_complexity,structural_distribution,icp_correspondences,"
    "local_map,camera_diff,camera_ok,gnss_ok,gnss_lost_time,eph,speed";

// PX4 appends _v1, _v2 to the topic names of messages whose version was increased.
template <typename T>
std::string topicName(const std::string &name) {
  return T::MESSAGE_VERSION > 0 ? name + "_v" + std::to_string(T::MESSAGE_VERSION) : name;
}

class OdometryBridge : public rclcpp::Node {
public:
  OdometryBridge() : Node("odometry_bridge") {
    min_inlier_ratio_ = declare_parameter<double>("min_inlier_ratio", 0.24);
    max_variance_     = declare_parameter<double>("max_variance", 1.0);  // [m^2]
    min_std_          = declare_parameter<double>("min_std", 0.1);       // [m] ICP is overconfident

    return_check_    = declare_parameter<bool>("return_check", true);
    max_return_diff_ = declare_parameter<double>("max_return_diff", 1.0);  // [m] between odometry and PX4 estimate
    max_loss_time_   = declare_parameter<double>("max_loss_time", 5.0);    // [s] after that the PX4 estimate is not trusted either

    velocity_fallback_ = declare_parameter<bool>("velocity_fallback", false);  // off: cannot catch a constant velocity error (22.12)
    max_velocity_diff_ = declare_parameter<double>("max_velocity_diff", 1.0);  // [m/s] relative to the PX4 estimate

    camera_fallback_      = declare_parameter<bool>("camera_fallback", false);
    max_camera_time_diff_ = declare_parameter<double>("max_camera_time_diff", 0.05);  // [s] match with the LiDAR scan
    camera_check_         = declare_parameter<bool>("camera_check", true);  // with camera_fallback on
    max_drift_            = declare_parameter<double>("max_drift", 1.0);    // [m] at most 0.55 m seen in full forest (26.12)
    drift_rate_           = declare_parameter<double>("drift_rate", 0.02);  // this share of the GNSS-free path is added
    force_continue_       = declare_parameter<bool>("force_continue", false);  // labelling run (stage 5b)
    ned_frame_            = declare_parameter<bool>("ned_frame", true);

    const auto px4_qos = rclcpp::SensorDataQoS();
    px4_sub_ = create_subscription<VehicleLocalPosition>(
        topicName<VehicleLocalPosition>("/fmu/out/vehicle_local_position"), px4_qos,
        [this](VehicleLocalPosition::ConstSharedPtr m) {
          px4_history_.push_back({m->timestamp * 1e-6, m->x, m->y, m->heading, m->xy_valid, m->vx, m->vy, m->z});
          px4_eph_ = m->eph;
          while (px4_history_.back().t - px4_history_.front().t > 2.0) {
            px4_history_.pop_front();
          }
        });
    gnss_sub_ = create_subscription<VehicleGnss>("/fmu/out/vehicle_gnss", px4_qos, [this](VehicleGnss::ConstSharedPtr m) {
      gnss_time_ = m->timestamp * 1e-6;
      gnss_fix_  = m->receiver.fix_type >= 3;
      if (gnss_fix_) {
        last_fix_time_ = gnss_time_;
      }
    });
    odom_sub_ = create_subscription<Odometry>("/lidar_odom", 10, [this](Odometry::ConstSharedPtr m) {
      pending_odom_[key(m->header)] = m;
      match(key(m->header));
    });
    info_sub_ = create_subscription<OdomInfo>("/lidar_odom_info_lite", 10, [this](OdomInfo::ConstSharedPtr m) {
      pending_info_[key(m->header)] = m;
      match(key(m->header));
    });
    if (camera_fallback_ || force_continue_) {
      camera_sub_ =
          create_subscription<Odometry>("/camera_odom", 10, [this](Odometry::ConstSharedPtr m) { cameraArrived(*m); });
    }
    pub_        = create_publisher<VehicleOdometry>("/fmu/in/vehicle_visual_odometry", 10);
    status_pub_ = create_publisher<std_msgs::msg::UInt8>("/odometry_status", 10);
    input_pub_  = create_publisher<std_msgs::msg::Float32MultiArray>("/model_input", 10);
    RCLCPP_INFO(get_logger(), "started: min_inlier_ratio=%.2f max_variance=%.2f%s", min_inlier_ratio_, max_variance_,
                force_continue_ ? " FORCE CONTINUE (labelling run)" : "");
  }

private:
  struct Px4Position {
    double t, north, east, heading;
    bool   valid;
    double vnorth, veast;
    double down;
  };
  struct RawPosition {  // odometry position in its own frame, for the velocity fallback
    double t, x, y, z;
  };
  struct CameraPose {
    double         t;
    tf2::Transform pose;
  };
  struct Px4Alignment {  // from the camera frame to the PX4 north-east frame
    double angle, cx, cy, cz, north, east, down;  // heading difference, camera and PX4 positions at alignment time
  };
  struct Pair {  // odometry and PX4 position of the same moment
    double      t = -1.0, x = 0.0, y = 0.0, heading = 0.0;
    Px4Position px4{0.0, 0.0, 0.0, 0.0, false, 0.0, 0.0, 0.0};
  };

  template <typename Header>
  static int64_t key(const Header &h) {
    return rclcpp::Time(h.stamp).nanoseconds();
  }

  // Position and quality come on separate topics, the ones belonging to the same scan are joined.
  void match(int64_t t) {
    const auto o = pending_odom_.find(t);
    const auto i = pending_info_.find(t);
    if (o == pending_odom_.end() || i == pending_info_.end()) {
      return;
    }
    checkAndSend(*o->second, *i->second);
    pending_odom_.erase(pending_odom_.begin(), std::next(o));
    pending_info_.erase(pending_info_.begin(), std::next(i));
  }

  void checkAndSend(const Odometry &o, const OdomInfo &info) {
    camera_diff_        = std::numeric_limits<double>::quiet_NaN();
    const uint8_t state = check(o, info);
    reportState(state);
    publishInput(o, info, state);
  }

  // Checks the scan and gives it to PX4 if healthy. Returns the state: 0 healthy, 1 lost, 2 rejected.
  uint8_t check(const Odometry &o, const OdomInfo &info) {
    const double variance = std::max(o.pose.covariance[0], o.pose.covariance[7]);
    const bool   healthy  = !info.lost && std::isfinite(variance) && variance <= max_variance_ &&
                         info.icp_inliers_ratio >= min_inlier_ratio_;

    if (!healthy) {
      if (previous_healthy_) {
        RCLCPP_WARN(get_logger(), "odometry not given to PX4: lost=%d variance=%.4f inliers=%.2f", info.lost, variance,
                    info.icp_inliers_ratio);
      }
      previous_healthy_ = false;
      raw_history_.clear();  // the first scan after a loss can jump, the velocity must not rely on it
      return rejected_ ? 2 : 1;
    }

    const Pair now = pair(o);
    if (drift_reject_) {  // LiDAR that diverged from the camera is not used until GNSS returns
      if (!(gnss_fix_ && std::abs(now.t - gnss_time_) < 1.0)) {
        previous_healthy_ = false;
        return 2;
      }
      RCLCPP_INFO(get_logger(), "GNSS back, camera check rejection lifted");
      drift_reject_ = false;
    }
    const bool gap = !previous_healthy_ || now.t - last_good_.t > 0.5;
    if (return_check_ && (rejected_ || gap) && !returnTrusted(now)) {
      previous_healthy_ = false;
      if (velocity_fallback_) {
        sendVelocity(o, now);
      }
      return 2;
    }
    raw_history_.clear();
    if (gnss_fix_ && std::abs(now.t - gnss_time_) < 1.0 && now.px4.valid) {
      updateHeadingDiff(now.px4.heading - now.heading);
    }
    if (gap) {
      RCLCPP_INFO(get_logger(), "odometry healthy, given to PX4 (inliers %.2f)", info.icp_inliers_ratio);
      ++reset_counter_;  // EKF2 should treat the position after a gap as a new start
    }
    previous_healthy_ = true;
    rejected_         = false;
    last_good_        = now;
    if ((camera_fallback_ || force_continue_) && !alignCamera(o)) {
      drift_reject_     = true;
      previous_healthy_ = false;
      return 2;
    }
    send(o, variance);
    return 0;
  }

  void reportState(uint8_t state) {
    std_msgs::msg::UInt8 m;
    m.data = state;
    status_pub_->publish(m);
  }

  void publishInput(const Odometry &o, const OdomInfo &info, uint8_t state) {
    const double t        = static_cast<double>(key(o.header)) * 1e-9;
    const double variance = std::max(o.pose.covariance[0], o.pose.covariance[7]);
    const bool   gnss_ok  = gnss_fix_ && std::abs(t - gnss_time_) < 1.0;
    double       speed    = std::numeric_limits<double>::quiet_NaN();
    if (!px4_history_.empty()) {
      speed = std::hypot(px4_history_.back().vnorth, px4_history_.back().veast);
    }
    std_msgs::msg::Float32MultiArray m;
    if (input_count_++ % 100 == 0) {
      m.layout.dim.resize(1);
      m.layout.dim[0].label = INPUT_NAMES;  // every 100 messages: recording starts after the bridge, the first one is missed
    }
    // t loses millisecond resolution in float32, it is counted from the start of the flight
    if (first_t_ < 0.0) {
      first_t_ = t;
    }
    m.data = {static_cast<float>(t - first_t_),
              static_cast<float>(state),
              info.lost ? 1.0F : 0.0F,
              info.icp_inliers_ratio,
              static_cast<float>(variance),
              info.icp_structural_complexity,
              info.icp_structural_distribution,
              static_cast<float>(info.icp_correspondences),
              static_cast<float>(info.local_scan_map_size),
              static_cast<float>(camera_diff_),
              camera_aligned_ ? 1.0F : 0.0F,
              gnss_ok ? 1.0F : 0.0F,
              static_cast<float>(last_fix_time_ < 0.0 ? 0.0 : std::max(0.0, t - last_fix_time_)),
              px4_eph_,
              static_cast<float>(speed)};
    input_pub_->publish(m);
  }

  // Odometry arrives 0.2 s late, the PX4 position at the measurement time is found in the history.
  Pair pair(const Odometry &o) const {
    const auto &q = o.pose.pose.orientation;
    Pair p;
    p.t       = static_cast<double>(key(o.header)) * 1e-9;
    p.x       = o.pose.pose.position.x;
    p.y       = -o.pose.pose.position.y;  // FLU to FRD
    p.heading = -std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    for (const auto &k : px4_history_) {
      if (std::abs(k.t - p.t) < 0.1 && std::abs(k.t - p.t) < std::abs(p.px4.t - p.t)) {
        p.px4 = k;
      }
    }
    return p;
  }

  // Can odometry returning from a loss be trusted?
  bool returnTrusted(const Pair &now) {
    if (last_good_.t < 0.0) {
      return true;  // first data, no history to compare with
    }
    if (gnss_fix_ && std::abs(now.t - gnss_time_) < 1.0) {
      return true;  // with GNSS, EKF2 corrects the offset itself
    }
    if (rejected_) {
      return false;  // the PX4 estimate is too old for comparison now, only GNSS lifts this
    }
    const double duration = now.t - last_good_.t;
    double       diff     = std::numeric_limits<double>::infinity();
    if (now.px4.valid && last_good_.px4.valid) {
      // The odometry motion is turned into north-east axes with the heading difference before the loss.
      const double a  = last_good_.px4.heading - last_good_.heading;
      const double dx = now.x - last_good_.x, dy = now.y - last_good_.y;
      const double dn = std::cos(a) * dx - std::sin(a) * dy, de = std::sin(a) * dx + std::cos(a) * dy;
      diff = std::hypot(dn - (now.px4.north - last_good_.px4.north), de - (now.px4.east - last_good_.px4.east));
    }
    rejected_ = !(duration <= max_loss_time_ && diff <= max_return_diff_);
    if (rejected_) {
      RCLCPP_ERROR(get_logger(), "returning odometry REJECTED: %.1f s lost, PX4 estimate difference %.2f m", duration,
                   diff);
    } else {
      RCLCPP_INFO(get_logger(), "returning odometry accepted: %.1f s lost, PX4 estimate difference %.2f m", duration,
                  diff);
    }
    return !rejected_;
  }

  // Velocity from the position difference of two scans in the last ~0.3 s, turned from the odometry frame to the body.
  void sendVelocity(const Odometry &o, const Pair &now) {
    const auto &p = o.pose.pose.position;
    raw_history_.push_back({now.t, p.x, p.y, p.z});
    while (raw_history_.back().t - raw_history_.front().t > 0.3) {
      raw_history_.pop_front();
    }
    const RawPosition &a = raw_history_.front(), &b = raw_history_.back();
    const double       dt = b.t - a.t;
    if (dt < 0.15) {
      return;
    }
    const double wx = (b.x - a.x) / dt, wy = (b.y - a.y) / dt, wz = (b.z - a.z) / dt;  // odometry frame, FLU
    // World frame to body: inverse (transpose) of the quaternion rotation matrix
    const auto  &q   = o.pose.pose.orientation;
    const double r00 = 1 - 2 * (q.y * q.y + q.z * q.z), r01 = 2 * (q.x * q.y - q.w * q.z), r02 = 2 * (q.x * q.z + q.w * q.y);
    const double r10 = 2 * (q.x * q.y + q.w * q.z), r11 = 1 - 2 * (q.x * q.x + q.z * q.z), r12 = 2 * (q.y * q.z - q.w * q.x);
    const double r20 = 2 * (q.x * q.z - q.w * q.y), r21 = 2 * (q.y * q.z + q.w * q.x), r22 = 1 - 2 * (q.x * q.x + q.y * q.y);
    const double fwd  = r00 * wx + r10 * wy + r20 * wz;
    const double left = r01 * wx + r11 * wy + r21 * wz;
    const double up   = r02 * wx + r12 * wy + r22 * wz;

    // The PX4 velocity estimate is turned into the body front-right axes (ignoring tilt) and compared.
    if (now.px4.t > 0.0) {
      const double h         = now.px4.heading;
      const double px4_fwd   = std::cos(h) * now.px4.vnorth + std::sin(h) * now.px4.veast;
      const double px4_right = -std::sin(h) * now.px4.vnorth + std::cos(h) * now.px4.veast;
      const double diff      = std::hypot(fwd - px4_fwd, -left - px4_right);
      if (diff > max_velocity_diff_) {
        RCLCPP_WARN(get_logger(), "velocity fallback: %.2f m/s from the PX4 estimate, not sent", diff);
        return;
      }
    }
    if (velocity_count_++ == 0) {
      RCLCPP_INFO(get_logger(), "velocity fallback started: forward %.2f right %.2f m/s", fwd, -left);
    }

    constexpr float kNone = std::numeric_limits<float>::quiet_NaN();
    VehicleOdometry v{};
    v.timestamp_sample     = static_cast<uint64_t>((a.t + b.t) * 0.5e6);  // middle of the difference
    v.timestamp            = static_cast<uint64_t>(b.t * 1e6);
    v.pose_frame           = VehicleOdometry::POSE_FRAME_FRD;
    v.position             = {kNone, kNone, kNone};
    v.q                    = {kNone, kNone, kNone, kNone};
    v.velocity_frame       = VehicleOdometry::VELOCITY_FRAME_BODY_FRD;
    v.velocity             = {static_cast<float>(fwd), static_cast<float>(-left), static_cast<float>(-up)};
    v.angular_velocity     = {kNone, kNone, kNone};
    v.position_variance    = {kNone, kNone, kNone};
    v.orientation_variance = {kNone, kNone, kNone};
    v.velocity_variance    = {0.0225F, 0.0225F, 0.0225F};  // 0.15 m/s
    v.reset_counter        = reset_counter_;
    pub_->publish(v);
  }

  // Horizontal path of the LiDAR position since GNSS was lost. Reset while GNSS is available.
  void updateGnssFreePath(const tf2::Vector3 &p, bool gnss_ok) {
    if (gnss_ok || !previous_lidar_) {
      gnss_free_path_ = gnss_ok ? 0.0 : gnss_free_path_;
      previous_lidar_ = p;
      return;
    }
    gnss_free_path_ += std::hypot(p.x() - previous_lidar_->x(), p.y() - previous_lidar_->y());
    previous_lidar_ = p;
  }

  static tf2::Transform pose(const Odometry &o) {
    const auto &p = o.pose.pose.position;
    const auto &q = o.pose.pose.orientation;
    return tf2::Transform(tf2::Quaternion(q.x, q.y, q.z, q.w), tf2::Vector3(p.x, p.y, p.z));
  }

  // Finds the camera pose of the same moment as a healthy LiDAR scan and stores the transform from the camera frame
  // to the LiDAR frame. Returns false if LiDAR has diverged from the camera.
  bool alignCamera(const Odometry &lidar) {
    const double      t       = static_cast<double>(key(lidar.header)) * 1e-9;
    const CameraPose *nearest = nullptr;
    for (const auto &k : camera_history_) {
      if (!nearest || std::abs(k.t - t) < std::abs(nearest->t - t)) {
        nearest = &k;
      }
    }
    if (!nearest || std::abs(nearest->t - t) > max_camera_time_diff_) {
      return true;
    }
    const bool gnss_ok = gnss_fix_ && std::abs(t - gnss_time_) < 1.0;
    updateGnssFreePath(pose(lidar).getOrigin(), gnss_ok);
    if (camera_aligned_) {
      const tf2::Vector3 diff = pose(lidar).getOrigin() - (camera_transform_ * nearest->pose).getOrigin();
      camera_diff_ = std::hypot(diff.x(), diff.y());  // model input, with GNSS the alignment is renewed on every scan
    }
    if ((camera_check_ || force_continue_) && camera_aligned_ && !gnss_ok) {
      // Without GNSS the alignment is not updated, otherwise the LiDAR drift would leak into it
      const double r = camera_diff_;
      if (force_continue_) {
        return true;  // labelling run: the difference is only recorded
      }
      const double limit = max_drift_ + drift_rate_ * gnss_free_path_;
      if (r > limit) {
        RCLCPP_ERROR(get_logger(),
                     "LiDAR diverged %.2f m from the camera (limit %.2f m, GNSS-free path %.0f m), REJECTED until GNSS "
                     "returns",
                     r, limit, gnss_free_path_);
        return false;
      }
      return true;
    }
    camera_transform_ = pose(lidar) * nearest->pose.inverse();
    if (!camera_aligned_) {
      RCLCPP_INFO(get_logger(), "camera aligned with the LiDAR frame");
    }
    camera_aligned_ = true;
    return true;
  }

  void cameraArrived(const Odometry &k) {
    // With more than one publisher the positions mix (22.12: processes left over from earlier flights), the camera
    // is not used.
    if (count_publishers("/camera_odom") > 1) {
      if (!multiple_publishers_) {
        RCLCPP_ERROR(get_logger(), "/camera_odom has %zu publishers, camera not used", count_publishers("/camera_odom"));
      }
      multiple_publishers_ = true;
      camera_aligned_      = false;
      return;
    }
    const double t        = static_cast<double>(key(k.header)) * 1e-9;
    const double variance = std::max(k.pose.covariance[0], k.pose.covariance[7]);
    if (!std::isfinite(variance) || variance >= 9998.0) {
      // Lost: with ResetCountdown the camera will count from a new start, the old transform no longer holds
      if (camera_aligned_) {
        RCLCPP_WARN(get_logger(), "camera odometry lost, alignment invalid");
      }
      camera_aligned_ = false;
      px4_aligned_    = false;
      camera_history_.clear();
      return;
    }
    camera_history_.push_back({t, pose(k)});
    // Camera position and heading in the PX4 front-right-down convention (FLU to FRD)
    const auto  &kq        = k.pose.pose.orientation;
    const double k_x       = k.pose.pose.position.x, k_y = -k.pose.pose.position.y;
    const double k_heading = -std::atan2(2.0 * (kq.w * kq.z + kq.x * kq.y), 1.0 - 2.0 * (kq.y * kq.y + kq.z * kq.z));
    const bool   gnss_ok   = gnss_fix_ && std::abs(t - gnss_time_) < 1.0;
    if (gnss_ok) {
      const Px4Position *nearest = nullptr;
      for (const auto &p : px4_history_) {
        if (p.valid && std::abs(p.t - t) < 0.1 && (!nearest || std::abs(p.t - t) < std::abs(nearest->t - t))) {
          nearest = &p;
        }
      }
      if (nearest) {
        px4_alignment_ = {nearest->heading - k_heading, k_x, k_y, k.pose.pose.position.z,
                          nearest->north,              nearest->east, nearest->down};
        if (!px4_aligned_) {
          RCLCPP_INFO(get_logger(), "camera aligned with the PX4 position");
        }
        px4_aligned_ = true;
      }
    }
    while (camera_history_.back().t - camera_history_.front().t > 1.0) {
      camera_history_.pop_front();
    }
    if (force_continue_) {
      return;  // labelling run: PX4 only sees LiDAR
    }
    // If the camera was never aligned with LiDAR and there is no GNSS, it is given with the PX4 alignment in the
    // north-east frame
    if (!camera_aligned_ && !(previous_healthy_ && t - last_good_.t < 0.3)) {
      if (px4_aligned_ && !gnss_ok) {
        if (!camera_ned_) {
          RCLCPP_WARN(get_logger(), "no GNSS and no LiDAR, camera position given to PX4 (PX4 alignment)");
          camera_ned_ = true;
          ++reset_counter_;
        }
        const double a = px4_alignment_.angle, dx = k_x - px4_alignment_.cx, dy = k_y - px4_alignment_.cy;
        // Height is not used with EKF2_EV_CTRL 1, but PX4 drops the message if any of the three components is not a
        // number (EKF2.cpp, ev_odom_pos.isAllFinite). The camera height change is added to the PX4 height at the
        // alignment moment.
        sendNed(k, px4_alignment_.north + std::cos(a) * dx - std::sin(a) * dy,
                px4_alignment_.east + std::sin(a) * dx + std::cos(a) * dy,
                px4_alignment_.down - (k.pose.pose.position.z - px4_alignment_.cz), variance);
      }
      return;
    }
    // While LiDAR goes to PX4 the camera is not sent. The camera takes over 0.3 s after the last LiDAR message.
    if (!camera_aligned_ || (previous_healthy_ && t - last_good_.t < 0.3)) {
      if (camera_sending_ && previous_healthy_) {
        RCLCPP_INFO(get_logger(), "LiDAR back, camera released");
        camera_sending_ = false;
      }
      return;
    }
    if (!camera_sending_) {
      RCLCPP_WARN(get_logger(), "no LiDAR, camera position given to PX4");
      camera_sending_ = true;
    }
    const tf2::Transform l = camera_transform_ * pose(k);
    Odometry             o = k;
    o.pose.pose.position.x    = l.getOrigin().x();
    o.pose.pose.position.y    = l.getOrigin().y();
    o.pose.pose.position.z    = l.getOrigin().z();
    const tf2::Quaternion q   = l.getRotation();
    o.pose.pose.orientation.x = q.x();
    o.pose.pose.orientation.y = q.y();
    o.pose.pose.orientation.z = q.z();
    o.pose.pose.orientation.w = q.w();
    send(o, variance);
  }

  // Horizontal position only, in the PX4 north-east frame (EKF2_EV_CTRL 1)
  void sendNed(const Odometry &o, double north, double east, double down, double variance) {
    constexpr float kNone = std::numeric_limits<float>::quiet_NaN();
    VehicleOdometry v{};
    v.timestamp_sample     = static_cast<uint64_t>(key(o.header) / 1000);
    v.timestamp            = v.timestamp_sample;
    v.pose_frame           = VehicleOdometry::POSE_FRAME_NED;
    v.position             = {static_cast<float>(north), static_cast<float>(east), static_cast<float>(down)};
    v.q                    = {kNone, kNone, kNone, kNone};
    v.velocity_frame       = VehicleOdometry::VELOCITY_FRAME_UNKNOWN;
    v.velocity             = {kNone, kNone, kNone};
    v.angular_velocity     = {kNone, kNone, kNone};
    const float vp         = static_cast<float>(std::max(variance, min_std_ * min_std_));
    v.position_variance    = {vp, vp, vp};
    v.orientation_variance = {kNone, kNone, kNone};
    v.velocity_variance    = {kNone, kNone, kNone};
    v.reset_counter        = reset_counter_;
    pub_->publish(v);
  }

  // Heading difference as an exponential mean of unit vectors (about 5 s at 10 Hz), not affected by the angle wrap
  // at (-pi, pi)
  void updateHeadingDiff(double a) {
    constexpr double kWeight = 0.02;
    if (!has_heading_diff_) {
      heading_cos_      = std::cos(a);
      heading_sin_      = std::sin(a);
      has_heading_diff_ = true;
      RCLCPP_INFO(get_logger(), "heading difference between LiDAR and PX4 %.1f degrees, position will be given in the "
                                "north-east frame",
                  a * 180.0 / M_PI);
    }
    heading_cos_ += kWeight * (std::cos(a) - heading_cos_);
    heading_sin_ += kWeight * (std::sin(a) - heading_sin_);
  }

  void send(const Odometry &o, double variance) {
    if (ned_frame_ && has_heading_diff_) {
      const double a = std::atan2(heading_sin_, heading_cos_);
      const double x = o.pose.pose.position.x, y = -o.pose.pose.position.y;  // FLU to FRD
      sendNed(o, std::cos(a) * x - std::sin(a) * y, std::sin(a) * x + std::cos(a) * y, -o.pose.pose.position.z,
              variance);
      return;
    }
    constexpr float kNone = std::numeric_limits<float>::quiet_NaN();
    VehicleOdometry v{};
    // The PX4 SITL clock is the Gazebo simulation clock. With UXRCE_DDS_SYNCT=0 the stamp is used as it is.
    v.timestamp_sample = static_cast<uint64_t>(key(o.header) / 1000);
    v.timestamp        = v.timestamp_sample;

    // ROS body and world axes are front-left-up (FLU), PX4 front-right-down (FRD): y and z change sign.
    // Odometry counts from its own initial heading. With the FRD frame declared, EKF2 aligns the heading itself.
    v.pose_frame  = VehicleOdometry::POSE_FRAME_FRD;
    const auto &p = o.pose.pose.position;
    const auto &q = o.pose.pose.orientation;
    v.position    = {static_cast<float>(p.x), static_cast<float>(-p.y), static_cast<float>(-p.z)};
    v.q           = {static_cast<float>(q.w), static_cast<float>(q.x), static_cast<float>(-q.y), static_cast<float>(-q.z)};

    v.velocity_frame   = VehicleOdometry::VELOCITY_FRAME_UNKNOWN;
    v.velocity         = {kNone, kNone, kNone};
    v.angular_velocity = {kNone, kNone, kNone};

    const float vp         = static_cast<float>(std::max(variance, min_std_ * min_std_));
    v.position_variance    = {vp, vp, vp};
    v.orientation_variance = {0.0025F, 0.0025F, 0.0025F};  // about 3 degrees
    v.velocity_variance    = {kNone, kNone, kNone};
    v.reset_counter        = reset_counter_;
    pub_->publish(v);
  }

  double  min_inlier_ratio_, max_variance_, min_std_;
  double  max_return_diff_, max_loss_time_;
  bool    return_check_;
  bool    velocity_fallback_;
  double  max_velocity_diff_;
  int     velocity_count_ = 0;
  std::deque<RawPosition> raw_history_;
  bool    previous_healthy_ = false;
  bool    rejected_         = false;
  bool    gnss_fix_         = false;
  double  gnss_time_        = -1.0;
  uint8_t reset_counter_    = 0;

  bool    camera_fallback_      = false;
  double  max_camera_time_diff_ = 0.05;
  bool    camera_aligned_       = false;
  bool    camera_sending_       = false;
  bool    multiple_publishers_  = false;
  bool    px4_aligned_          = false;
  bool    camera_check_;
  double  max_drift_;
  double  drift_rate_     = 0.02;
  double  gnss_free_path_ = 0.0;
  std::optional<tf2::Vector3> previous_lidar_;
  bool    drift_reject_     = false;
  bool    camera_ned_       = false;
  bool    force_continue_   = false;
  bool    ned_frame_        = true;
  bool    has_heading_diff_ = false;
  double  heading_cos_      = 1.0;
  double  heading_sin_      = 0.0;
  double  camera_diff_      = std::numeric_limits<double>::quiet_NaN();
  double  last_fix_time_    = -1.0;
  float   px4_eph_          = std::numeric_limits<float>::quiet_NaN();
  double  first_t_          = -1.0;
  uint64_t     input_count_ = 0;
  Px4Alignment px4_alignment_{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  tf2::Transform         camera_transform_;
  std::deque<CameraPose> camera_history_;  // last 1 s
  rclcpp::Subscription<Odometry>::SharedPtr camera_sub_;

  Pair                    last_good_;    // last position given to PX4
  std::deque<Px4Position> px4_history_;  // last 2 s

  std::map<int64_t, Odometry::ConstSharedPtr> pending_odom_;
  std::map<int64_t, OdomInfo::ConstSharedPtr> pending_info_;
  rclcpp::Subscription<Odometry>::SharedPtr   odom_sub_;
  rclcpp::Subscription<OdomInfo>::SharedPtr   info_sub_;
  rclcpp::Subscription<VehicleLocalPosition>::SharedPtr px4_sub_;
  rclcpp::Subscription<VehicleGnss>::SharedPtr          gnss_sub_;
  rclcpp::Publisher<VehicleOdometry>::SharedPtr         pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr    status_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr input_pub_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OdometryBridge>());
  rclcpp::shutdown();
  return 0;
}
