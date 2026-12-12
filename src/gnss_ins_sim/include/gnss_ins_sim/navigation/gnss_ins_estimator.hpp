#pragma once

#include "gnss_ins_sim/navigation/eskf.hpp"
#include "gnss_ins_sim/navigation/ins_mechanization.hpp"

namespace gnss_ins_sim
{
// Combines strapdown mechanization and ESKF while keeping their responsibilities
// in separate classes. ROS nodes use this facade for each IMU/GNSS epoch.
class GnssInsEstimator
{
public:
  GnssInsEstimator(const Eigen::Vector3d & position_ned,
                   const Eigen::Vector3d & velocity_ned,
                   const Eigen::Quaterniond & q_ned_frd,
                   const Eigen::Vector3d & lever_arm_frd,
                   double accel_noise,
                   double gyro_noise,
                   double accel_bias_rw,
                   double gyro_bias_rw);

  void propagate(const Eigen::Vector3d & raw_delta_angle,
                 const Eigen::Vector3d & raw_delta_velocity,
                 double dt);
  Eigen::Vector3d update_gnss(const Eigen::Vector3d & antenna_position_ned,
                              const Eigen::Vector3d & sigma_ned);

  const Eigen::Vector3d & position() const;
  const Eigen::Vector3d & velocity() const;
  const Eigen::Quaterniond & attitude() const;
  const Matrix15d & covariance() const;

private:
  InsMechanization mechanization_;
  GnssInsEskf eskf_;
  Eigen::Vector3d lever_arm_frd_;
};
}  // namespace gnss_ins_sim
