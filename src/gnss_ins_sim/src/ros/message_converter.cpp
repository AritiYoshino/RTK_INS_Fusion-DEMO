#include "message_converter.hpp"

#include "gnss_ins_sim/navigation/math.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace gnss_ins_sim::ros
{
namespace
{
double seconds(const Stamp & stamp)
{
  return static_cast<double>(stamp.sec) + stamp.nanosec * 1e-9;
}
}  // namespace

Stamp stamp_for_seconds(double seconds)
{
  const auto ns = std::llround(seconds * 1e9);
  Stamp stamp;
  stamp.sec = static_cast<std::int32_t>(ns / 1000000000);
  stamp.nanosec = static_cast<std::uint32_t>(ns % 1000000000);
  return stamp;
}

ImuReading from_imu(const Imu & message)
{
  const auto & w = message.angular_velocity;
  const auto & f = message.linear_acceleration;
  // FLU <-> FRD is its own inverse.
  return {seconds(message.header.stamp), frd_to_flu({w.x, w.y, w.z}), frd_to_flu({f.x, f.y, f.z})};
}

GnssSample from_fix(const Fix & message)
{
  Eigen::Vector3d sigma = Eigen::Vector3d::Ones();
  if (message.position_covariance_type != Fix::COVARIANCE_TYPE_UNKNOWN) {
    const auto stddev = [](double value) {return std::sqrt(std::max(value, 1e-6));};
    const auto & c = message.position_covariance;
    sigma = {stddev(c[4]), stddev(c[0]), stddev(c[8])};
  }
  return {seconds(message.header.stamp), message.latitude, message.longitude, message.altitude, sigma};
}

geometry_msgs::msg::PoseStamped to_pose(const InsState & state, const Stamp & stamp)
{
  geometry_msgs::msg::PoseStamped pose;
  pose.header.stamp = stamp;
  pose.header.frame_id = "map";
  const auto position = ned_to_enu(state.position_ned);
  const auto q = rotation_to_ros_enu_flu(state.q_ned_frd);
  pose.pose.position.x = position.x();
  pose.pose.position.y = position.y();
  pose.pose.position.z = position.z();
  pose.pose.orientation.x = q.x();
  pose.pose.orientation.y = q.y();
  pose.pose.orientation.z = q.z();
  pose.pose.orientation.w = q.w();
  return pose;
}

Odometry to_odometry(const InsState & state, const Stamp & stamp, const std::string & child_frame,
                     const Matrix15d * covariance)
{
  const auto pose = to_pose(state, stamp);
  Odometry odometry;
  odometry.header = pose.header;
  odometry.child_frame_id = child_frame;
  odometry.pose.pose = pose.pose;

  // Pose is expressed in map (ENU); twist is expressed in the child (FLU).
  const Eigen::Matrix3d rotation = state.q_ned_frd.toRotationMatrix();
  const Eigen::Vector3d body = rotation.transpose() * state.velocity_ned;
  const auto velocity = frd_to_flu(body);
  odometry.twist.twist.linear.x = velocity.x();
  odometry.twist.twist.linear.y = velocity.y();
  odometry.twist.twist.linear.z = velocity.z();
  if (!covariance) {return odometry;}

  // The filter uses a right attitude perturbation in FRD. Include velocity /
  // attitude correlations when rotating the uncertain velocity into the body.
  const auto & enu = ned_to_enu_matrix();
  const auto & flu = frd_to_flu_matrix();
  Eigen::Matrix<double, 6, 9> pose_jac = Eigen::Matrix<double, 6, 9>::Zero();
  pose_jac.topLeftCorner<3, 3>() = enu;
  pose_jac.bottomRightCorner<3, 3>() = enu * rotation;
  Eigen::Matrix<double, 3, 6> velocity_jac;
  velocity_jac << flu * rotation.transpose(), flu * skew(body);
  using RowMajor6 = Eigen::Matrix<double, 6, 6, Eigen::RowMajor>;
  Eigen::Map<RowMajor6> pose_cov(odometry.pose.covariance.data());
  Eigen::Map<RowMajor6> twist_cov(odometry.twist.covariance.data());
  pose_cov = pose_jac * covariance->topLeftCorner<9, 9>() * pose_jac.transpose();
  twist_cov.topLeftCorner<3, 3>() =
    velocity_jac * covariance->block<6, 6>(kVelocity, kVelocity) * velocity_jac.transpose();
  return odometry;
}

Fix to_fix(const Geodetic & position, const Odometry & odometry)
{
  Fix fix;
  fix.header = odometry.header;
  fix.header.frame_id = odometry.child_frame_id;
  fix.status.status = sensor_msgs::msg::NavSatStatus::STATUS_FIX;
  fix.status.service = sensor_msgs::msg::NavSatStatus::SERVICE_GPS;
  fix.latitude = position.latitude;
  fix.longitude = position.longitude;
  fix.altitude = position.height;
  fix.position_covariance_type = Fix::COVARIANCE_TYPE_KNOWN;
  for (std::size_t i = 0; i < 3; ++i) {
    for (std::size_t j = 0; j < 3; ++j) {
      fix.position_covariance[3 * i + j] = odometry.pose.covariance[6 * i + j];
    }
  }
  return fix;
}
}  // namespace gnss_ins_sim::ros
