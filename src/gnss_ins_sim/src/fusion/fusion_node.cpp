#include "gnss_ins_sim/navigation/gnss_ins_estimator.hpp"
#include "gnss_ins_sim/navigation/geodesy.hpp"
#include "gnss_ins_sim/common/types.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/nav_sat_status.hpp>

namespace gnss_ins_sim
{
using Eigen::Matrix3d;
using Eigen::Quaterniond;
using Eigen::Vector3d;
using Imu = sensor_msgs::msg::Imu;
using Fix = sensor_msgs::msg::NavSatFix;

class FusionNode : public rclcpp::Node
{
public:
  FusionNode()
  : Node("gnss_ins_fusion")
  {
    const std::string imu_topic = declare_parameter<std::string>("imu_topic", "/imu/data_raw");
    const std::string gnss_topic = declare_parameter<std::string>("gnss_topic", "/gnss/fix");
    const std::string odometry_topic = declare_parameter<std::string>("odometry_topic", "/ins/odometry");
    const std::string fix_topic = declare_parameter<std::string>("fused_fix_topic", "/ins/fix");
    const std::string path_topic = declare_parameter<std::string>("path_topic", "/ins/path");
    lever_arm_ = Vector3d(
      declare_parameter<double>("lever_arm_x", 0.045),
      declare_parameter<double>("lever_arm_y", 0.46),
      declare_parameter<double>("lever_arm_z", -0.238));
    initial_rpy_deg_ = Vector3d(
      declare_parameter<double>("initial_roll_deg", 1.573),
      declare_parameter<double>("initial_pitch_deg", 0.705),
      declare_parameter<double>("initial_yaw_deg", 278.554));
    fusion_method_ = fusion_method_from_id(declare_parameter<int>("fusion_method", 0));
    RCLCPP_INFO(get_logger(), "Fusion method: %s", fusion_method_name(fusion_method_));
    accel_noise_ = declare_parameter<double>("accel_noise_density", 0.02);
    gyro_noise_ = declare_parameter<double>("gyro_noise_density", 0.002);
    accel_bias_rw_ = declare_parameter<double>("accel_bias_random_walk", 0.0002);
    gyro_bias_rw_ = declare_parameter<double>("gyro_bias_random_walk", 0.00002);
    path_stride_ = declare_parameter<int>("path_publish_stride", 200);
    path_point_stride_ = declare_parameter<int>("path_point_stride", 10);
    gnss_fusion_enabled_ = declare_parameter<bool>("gnss_fusion_enabled", true);
    gnss_fusion_rate_hz_ = declare_parameter<double>("gnss_fusion_rate_hz", 1.0);
    if (lever_arm_.norm() > 100.0 || path_stride_ < 1 || path_point_stride_ < 1 ||
      gnss_fusion_rate_hz_ < 0.0 || accel_noise_ < 0.0 || gyro_noise_ < 0.0 ||
      accel_bias_rw_ < 0.0 || gyro_bias_rw_ < 0.0)
    {
      throw std::invalid_argument("invalid fusion parameter value");
    }

    odometry_publisher_ = create_publisher<nav_msgs::msg::Odometry>(odometry_topic, 10);
    fix_publisher_ = create_publisher<Fix>(fix_topic, 10);
    path_publisher_ = create_publisher<nav_msgs::msg::Path>(
      path_topic, rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local());
    path_.header.frame_id = "map";

    imu_subscription_ = create_subscription<Imu>(
      imu_topic, rclcpp::SensorDataQoS(),
      std::bind(&FusionNode::on_imu, this, std::placeholders::_1));
    gnss_subscription_ = create_subscription<Fix>(
      gnss_topic, rclcpp::QoS(10),
      std::bind(&FusionNode::on_gnss, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(), "Waiting for IMU on %s and GNSS origin on %s",
                imu_topic.c_str(), gnss_topic.c_str());
    if (gnss_fusion_enabled_) {
      RCLCPP_INFO(get_logger(), "GNSS corrections enabled; maximum rate %.3f Hz (0 means all fixes)",
        gnss_fusion_rate_hz_);
    } else {
      RCLCPP_WARN(get_logger(), "GNSS corrections disabled; first fix is used only as local origin");
    }
  }

private:
  static double seconds(const builtin_interfaces::msg::Time & stamp)
  {
    return static_cast<double>(stamp.sec) + static_cast<double>(stamp.nanosec) * 1e-9;
  }

  static Vector3d gnss_sigma_ned(const Fix & message)
  {
    if (message.position_covariance_type == Fix::COVARIANCE_TYPE_UNKNOWN) {
      return Vector3d::Constant(1.0);
    }
    const auto safe_sigma = [](double variance) {
        return std::sqrt(std::max(variance, 1e-6));
      };
    // NavSatFix covariance is ENU; the filter measurement covariance is NED.
    return {safe_sigma(message.position_covariance[4]),
      safe_sigma(message.position_covariance[0]), safe_sigma(message.position_covariance[8])};
  }

  void on_gnss(const Fix::SharedPtr message)
  {
    if (!std::isfinite(message->latitude) || !std::isfinite(message->longitude) ||
      !std::isfinite(message->altitude))
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Ignoring invalid GNSS fix");
      return;
    }
    if (!filter_) {
      initialize_from_gnss(*message);
      while (!startup_imu_.empty()) {
        const Imu::SharedPtr queued = startup_imu_.front();
        startup_imu_.pop_front();
        if (seconds(queued->header.stamp) > origin_sample_.time) {
          process_imu(*queued);
        }
      }
      return;
    }
    if (!gnss_fusion_enabled_) {
      return;
    }
    const double gnss_time = seconds(message->header.stamp);
    if (have_last_fused_gnss_time_ && gnss_time <= last_fused_gnss_time_) {
      return;
    }
    if (gnss_fusion_rate_hz_ > 0.0 && have_last_fused_gnss_time_ &&
      gnss_time - last_fused_gnss_time_ + 1e-9 < 1.0 / gnss_fusion_rate_hz_)
    {
      return;
    }
    last_fused_gnss_time_ = gnss_time;
    have_last_fused_gnss_time_ = true;
    pending_gnss_.push_back(message);
    if (have_imu_time_ && gnss_time <= last_imu_time_) {
      apply_pending_gnss(last_imu_time_);
    }
  }

  void initialize_from_gnss(const Fix & message)
  {
    origin_sample_ = {seconds(message.header.stamp), message.latitude, message.longitude,
      message.altitude, gnss_sigma_ned(message)};
    local_ned_ = std::make_unique<LocalNed>(origin_sample_);
    const Quaterniond initial_attitude = attitude_from_rpy_deg(initial_rpy_deg_);
    const Vector3d antenna_position_ned = Vector3d::Zero();
    filter_ = std::make_unique<GnssInsEstimator>(
      antenna_position_ned - initial_attitude * lever_arm_, Vector3d::Zero(),
      initial_attitude, lever_arm_, accel_noise_, gyro_noise_, accel_bias_rw_, gyro_bias_rw_,
      fusion_method_);
    RCLCPP_INFO(get_logger(),
      "Initialized local map at GNSS %.8f, %.8f, %.3f; initial RPY %.3f, %.3f, %.3f deg",
      message.latitude, message.longitude, message.altitude,
      initial_rpy_deg_.x(), initial_rpy_deg_.y(), initial_rpy_deg_.z());
  }

  void on_imu(const Imu::SharedPtr message)
  {
    if (!filter_) {
      // A bag may deliver IMU before the first fix; retain a short startup queue.
      startup_imu_.push_back(message);
      if (startup_imu_.size() > 1000) {
        startup_imu_.pop_front();
      }
      return;
    }
    process_imu(*message);
  }

  void process_imu(const Imu & message)
  {
    const double time = seconds(message.header.stamp);
    if (have_imu_time_) {
      const double dt = time - last_imu_time_;
      if (dt <= 0.0) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
          "Ignoring IMU sample with non-increasing timestamp");
        return;
      }
      // The bag stores ROS FLU rates and specific force. Convert back to the
      // filter's FRD increments, then integrate using the message timestamps.
      const Vector3d delta_angle(
        message.angular_velocity.x * dt,
        -message.angular_velocity.y * dt,
        -message.angular_velocity.z * dt);
      const Vector3d delta_velocity(
        message.linear_acceleration.x * dt,
        -message.linear_acceleration.y * dt,
        -message.linear_acceleration.z * dt);
      filter_->propagate(delta_angle, delta_velocity, dt);
    }
    last_imu_time_ = time;
    have_imu_time_ = true;
    apply_pending_gnss(time);
    publish_estimate(message.header.stamp);
  }

  void apply_pending_gnss(double imu_time)
  {
    while (!pending_gnss_.empty() && seconds(pending_gnss_.front()->header.stamp) <= imu_time + 1e-9) {
      const Fix & message = *pending_gnss_.front();
      const Vector3d measured_position = local_ned_->to_ned(
        message.latitude, message.longitude, message.altitude);
      filter_->update_gnss(measured_position, gnss_sigma_ned(message));
      pending_gnss_.pop_front();
    }
  }

  void publish_estimate(const builtin_interfaces::msg::Time & stamp)
  {
    const Vector3d position_enu = ned_to_enu(filter_->position());
    const Vector3d velocity_enu = ned_to_enu(filter_->velocity());
    const Quaterniond orientation = rotation_to_ros_enu_flu(filter_->attitude());

    nav_msgs::msg::Odometry odometry;
    odometry.header.stamp = stamp;
    odometry.header.frame_id = "map";
    odometry.child_frame_id = "base_link";
    odometry.pose.pose.position.x = position_enu.x();
    odometry.pose.pose.position.y = position_enu.y();
    odometry.pose.pose.position.z = position_enu.z();
    odometry.pose.pose.orientation.x = orientation.x();
    odometry.pose.pose.orientation.y = orientation.y();
    odometry.pose.pose.orientation.z = orientation.z();
    odometry.pose.pose.orientation.w = orientation.w();
    odometry.twist.twist.linear.x = velocity_enu.x();
    odometry.twist.twist.linear.y = velocity_enu.y();
    odometry.twist.twist.linear.z = velocity_enu.z();
    const Matrix3d ned_to_enu = (Matrix3d() << 0.0, 1.0, 0.0,
      1.0, 0.0, 0.0, 0.0, 0.0, -1.0).finished();
    const Matrix3d position_cov = ned_to_enu * filter_->covariance().block<3, 3>(0, 0) *
      ned_to_enu.transpose();
    const Matrix3d velocity_cov = ned_to_enu * filter_->covariance().block<3, 3>(3, 3) *
      ned_to_enu.transpose();
    for (int row = 0; row < 3; ++row) {
      for (int col = 0; col < 3; ++col) {
        odometry.pose.covariance[static_cast<std::size_t>(row * 6 + col)] = position_cov(row, col);
        odometry.twist.covariance[static_cast<std::size_t>(row * 6 + col)] = velocity_cov(row, col);
      }
    }
    odometry_publisher_->publish(odometry);

    const Geodetic geodetic = local_ned_->from_ned(filter_->position());
    Fix fused_fix;
    fused_fix.header = odometry.header;
    fused_fix.header.frame_id = "base_link";
    fused_fix.status.status = sensor_msgs::msg::NavSatStatus::STATUS_FIX;
    fused_fix.status.service = sensor_msgs::msg::NavSatStatus::SERVICE_GPS;
    fused_fix.latitude = geodetic.latitude;
    fused_fix.longitude = geodetic.longitude;
    fused_fix.altitude = geodetic.height;
    fused_fix.position_covariance_type = Fix::COVARIANCE_TYPE_UNKNOWN;
    fix_publisher_->publish(fused_fix);

    geometry_msgs::msg::PoseStamped pose;
    pose.header = odometry.header;
    pose.pose = odometry.pose.pose;
    path_.header.stamp = stamp;
    ++imu_count_;
    if (imu_count_ % static_cast<std::size_t>(path_point_stride_) == 0) {
      path_.poses.push_back(pose);
    }
    if (imu_count_ % static_cast<std::size_t>(path_stride_) == 0) {
      path_publisher_->publish(path_);
    }
  }

  Vector3d lever_arm_ = Vector3d::Zero();
  Vector3d initial_rpy_deg_ = Vector3d::Zero();
  FusionMethod fusion_method_ = FusionMethod::kEkf;
  double accel_noise_ = 0.02;
  double gyro_noise_ = 0.002;
  double accel_bias_rw_ = 0.0002;
  double gyro_bias_rw_ = 0.00002;
  int path_stride_ = 100;
  int path_point_stride_ = 10;
  bool have_imu_time_ = false;
  double last_imu_time_ = 0.0;
  bool gnss_fusion_enabled_ = true;
  double gnss_fusion_rate_hz_ = 1.0;
  bool have_last_fused_gnss_time_ = false;
  double last_fused_gnss_time_ = 0.0;
  std::size_t imu_count_ = 0;
  GnssSample origin_sample_{};
  std::unique_ptr<LocalNed> local_ned_;
  std::unique_ptr<GnssInsEstimator> filter_;
  std::deque<Fix::SharedPtr> pending_gnss_;
  std::deque<Imu::SharedPtr> startup_imu_;
  nav_msgs::msg::Path path_;
  rclcpp::Subscription<Imu>::SharedPtr imu_subscription_;
  rclcpp::Subscription<Fix>::SharedPtr gnss_subscription_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_publisher_;
  rclcpp::Publisher<Fix>::SharedPtr fix_publisher_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_publisher_;
};

std::shared_ptr<rclcpp::Node> make_fusion_node()
{
  return std::make_shared<FusionNode>();
}
}  // namespace gnss_ins_sim

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(gnss_ins_sim::make_fusion_node());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("gnss_ins_fusion"), "Fusion node error: %s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
