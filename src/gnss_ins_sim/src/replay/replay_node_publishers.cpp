#include "replay_node_internal.hpp"
#include "message_converter.hpp"

#include <cmath>

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <sensor_msgs/msg/nav_sat_status.hpp>

namespace gnss_ins_sim
{
using Eigen::Vector3d;

builtin_interfaces::msg::Time ReplayNode::stamp_for(double time) const
{
  const std::int64_t nanoseconds = base_stamp_ns_ + static_cast<std::int64_t>(
    std::llround((time - start_time_) * 1e9));
  rclcpp::Time stamp(nanoseconds, get_clock()->get_clock_type());
  return static_cast<builtin_interfaces::msg::Time>(stamp);
}

void ReplayNode::publish_imu(const ImuSample & sample, double dt)
{
  if (dt <= 0.0) {
    return;
  }
  sensor_msgs::msg::Imu message;
  message.header.stamp = stamp_for(sample.time);
  message.header.frame_id = "imu_link";
  const Vector3d angular_rate = frd_to_flu(sample.delta_angle / dt);
  const Vector3d specific_force = frd_to_flu(sample.delta_velocity / dt);
  message.angular_velocity.x = angular_rate.x();
  message.angular_velocity.y = angular_rate.y();
  message.angular_velocity.z = angular_rate.z();
  message.linear_acceleration.x = specific_force.x();
  message.linear_acceleration.y = specific_force.y();
  message.linear_acceleration.z = specific_force.z();
  message.orientation_covariance[0] = -1.0;
  imu_publisher_->publish(message);
}

void ReplayNode::publish_gnss(const GnssSample & sample)
{
  sensor_msgs::msg::NavSatFix message;
  message.header.stamp = stamp_for(sample.time);
  message.header.frame_id = "gnss_link";
  message.status.status = sensor_msgs::msg::NavSatStatus::STATUS_FIX;
  message.status.service = sensor_msgs::msg::NavSatStatus::SERVICE_GPS;
  message.latitude = sample.latitude;
  message.longitude = sample.longitude;
  message.altitude = sample.height;
  message.position_covariance_type = sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN;
  message.position_covariance[0] = sample.sigma_lat_lon_height.y() * sample.sigma_lat_lon_height.y();
  message.position_covariance[4] = sample.sigma_lat_lon_height.x() * sample.sigma_lat_lon_height.x();
  message.position_covariance[8] = sample.sigma_lat_lon_height.z() * sample.sigma_lat_lon_height.z();
  gnss_publisher_->publish(message);
}

namespace
{
InsState truth_state(const LocalNed & frame, const TruthSample & sample)
{
  return {frame.to_ned(sample.latitude, sample.longitude, sample.height),
    sample.velocity_ned, attitude_from_rpy_deg(sample.rpy_deg)};
}
}  // namespace

void ReplayNode::publish_odometry(const ImuSample & sample)
{
  odometry_publisher_->publish(ros::to_odometry(result_.state, stamp_for(sample.time),
    "base_link", &result_.covariance));
}

void ReplayNode::publish_truth(const TruthSample & truth)
{
  truth_publisher_->publish(ros::to_odometry(truth_state(engine_->frame(), truth),
    stamp_for(truth.time), "base_link_truth"));
}

void ReplayNode::publish_paths(const ImuSample & sample, const TruthSample * truth)
{
  const auto stamp = stamp_for(sample.time);
  estimate_path_.append(ros::to_pose(result_.state, stamp));
  estimate_path_publisher_->publish(estimate_path_.message(stamp));
  if (truth) {
    const auto truth_stamp = stamp_for(truth->time);
    truth_path_.append(ros::to_pose(truth_state(engine_->frame(), *truth), truth_stamp));
    truth_path_publisher_->publish(truth_path_.message(truth_stamp));
  }
}
}  // namespace gnss_ins_sim
