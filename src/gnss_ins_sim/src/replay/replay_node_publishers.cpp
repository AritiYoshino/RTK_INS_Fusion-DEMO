#include "replay_node_internal.hpp"

#include <cmath>

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <sensor_msgs/msg/nav_sat_status.hpp>

namespace gnss_ins_sim
{
using Eigen::Matrix3d;
using Eigen::Quaterniond;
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

void ReplayNode::publish_odometry(const ImuSample & sample)
{
  nav_msgs::msg::Odometry message;
  message.header.stamp = stamp_for(sample.time);
  message.header.frame_id = "map";
  message.child_frame_id = "base_link";
  const Vector3d position_enu = ned_to_enu(filter_->position());
  const Vector3d velocity_enu = ned_to_enu(filter_->velocity());
  message.pose.pose.position.x = position_enu.x();
  message.pose.pose.position.y = position_enu.y();
  message.pose.pose.position.z = position_enu.z();
  const Quaterniond q = rotation_to_ros_enu_flu(filter_->attitude());
  message.pose.pose.orientation.x = q.x();
  message.pose.pose.orientation.y = q.y();
  message.pose.pose.orientation.z = q.z();
  message.pose.pose.orientation.w = q.w();
  message.twist.twist.linear.x = velocity_enu.x();
  message.twist.twist.linear.y = velocity_enu.y();
  message.twist.twist.linear.z = velocity_enu.z();

  const Matrix3d ned_to_enu_rotation = (Matrix3d() << 0.0, 1.0, 0.0,
    1.0, 0.0, 0.0, 0.0, 0.0, -1.0).finished();
  const Matrix3d position_covariance = ned_to_enu_rotation *
    filter_->covariance().block<3, 3>(0, 0) * ned_to_enu_rotation.transpose();
  const Matrix3d velocity_covariance = ned_to_enu_rotation *
    filter_->covariance().block<3, 3>(3, 3) * ned_to_enu_rotation.transpose();
  const Matrix3d frd_to_flu_rotation = (Matrix3d() << 1.0, 0.0, 0.0,
    0.0, -1.0, 0.0, 0.0, 0.0, -1.0).finished();
  const Matrix3d attitude_covariance = frd_to_flu_rotation *
    filter_->covariance().block<3, 3>(6, 6) * frd_to_flu_rotation.transpose();
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 3; ++col) {
      message.pose.covariance[static_cast<std::size_t>(row * 6 + col)] = position_covariance(row, col);
      message.pose.covariance[static_cast<std::size_t>((row + 3) * 6 + col + 3)] =
        attitude_covariance(row, col);
      message.twist.covariance[static_cast<std::size_t>(row * 6 + col)] = velocity_covariance(row, col);
    }
  }
  odometry_publisher_->publish(message);
}

void ReplayNode::publish_truth(const TruthSample & truth)
{
  nav_msgs::msg::Odometry message;
  message.header.stamp = stamp_for(truth.time);
  message.header.frame_id = "map";
  message.child_frame_id = "base_link_truth";
  const Vector3d position_enu = ned_to_enu(local_ned_->to_ned(
    truth.latitude, truth.longitude, truth.height));
  const Vector3d velocity_enu = ned_to_enu(truth.velocity_ned);
  message.pose.pose.position.x = position_enu.x();
  message.pose.pose.position.y = position_enu.y();
  message.pose.pose.position.z = position_enu.z();
  const Quaterniond q = rotation_to_ros_enu_flu(attitude_from_rpy_deg(truth.rpy_deg));
  message.pose.pose.orientation.x = q.x();
  message.pose.pose.orientation.y = q.y();
  message.pose.pose.orientation.z = q.z();
  message.pose.pose.orientation.w = q.w();
  message.twist.twist.linear.x = velocity_enu.x();
  message.twist.twist.linear.y = velocity_enu.y();
  message.twist.twist.linear.z = velocity_enu.z();
  truth_publisher_->publish(message);
}

void ReplayNode::publish_paths(const ImuSample & sample, const TruthSample * truth)
{
  geometry_msgs::msg::PoseStamped estimate_pose;
  estimate_pose.header.stamp = stamp_for(sample.time);
  estimate_pose.header.frame_id = "map";
  const Vector3d position_enu = ned_to_enu(filter_->position());
  estimate_pose.pose.position.x = position_enu.x();
  estimate_pose.pose.position.y = position_enu.y();
  estimate_pose.pose.position.z = position_enu.z();
  const Quaterniond estimate_orientation = rotation_to_ros_enu_flu(filter_->attitude());
  estimate_pose.pose.orientation.x = estimate_orientation.x();
  estimate_pose.pose.orientation.y = estimate_orientation.y();
  estimate_pose.pose.orientation.z = estimate_orientation.z();
  estimate_pose.pose.orientation.w = estimate_orientation.w();
  estimate_path_.header.stamp = estimate_pose.header.stamp;
  estimate_path_.poses.push_back(estimate_pose);
  estimate_path_publisher_->publish(estimate_path_);

  if (truth == nullptr) {
    return;
  }
  geometry_msgs::msg::PoseStamped truth_pose;
  truth_pose.header.stamp = stamp_for(truth->time);
  truth_pose.header.frame_id = "map";
  const Vector3d truth_position_enu = ned_to_enu(local_ned_->to_ned(
    truth->latitude, truth->longitude, truth->height));
  truth_pose.pose.position.x = truth_position_enu.x();
  truth_pose.pose.position.y = truth_position_enu.y();
  truth_pose.pose.position.z = truth_position_enu.z();
  const Quaterniond truth_orientation = rotation_to_ros_enu_flu(
    attitude_from_rpy_deg(truth->rpy_deg));
  truth_pose.pose.orientation.x = truth_orientation.x();
  truth_pose.pose.orientation.y = truth_orientation.y();
  truth_pose.pose.orientation.z = truth_orientation.z();
  truth_pose.pose.orientation.w = truth_orientation.w();
  truth_path_.header.stamp = truth_pose.header.stamp;
  truth_path_.poses.push_back(truth_pose);
  truth_path_publisher_->publish(truth_path_);
}
}  // namespace gnss_ins_sim
