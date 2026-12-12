#include "gnss_ins_sim/navigation/gnss_ins_estimator.hpp"

namespace gnss_ins_sim
{
GnssInsEstimator::GnssInsEstimator(const Eigen::Vector3d & position_ned,
                                   const Eigen::Vector3d & velocity_ned,
                                   const Eigen::Quaterniond & q_ned_frd,
                                   const Eigen::Vector3d & lever_arm_frd,
                                   double accel_noise,
                                   double gyro_noise,
                                   double accel_bias_rw,
                                   double gyro_bias_rw,
                                   FusionMethod method)
: mechanization_(InsState{position_ned, velocity_ned, q_ned_frd}),
  eskf_(accel_noise, gyro_noise, accel_bias_rw, gyro_bias_rw),
  lever_arm_frd_(lever_arm_frd),
  update_strategy_(make_gnss_update_strategy(method))
{
}

void GnssInsEstimator::propagate(const Eigen::Vector3d & raw_delta_angle,
                                 const Eigen::Vector3d & raw_delta_velocity,
                                 double dt)
{
  if (dt <= 0.0) {
    return;
  }
  const Eigen::Vector3d corrected_delta_angle =
    raw_delta_angle - eskf_.gyro_bias() * dt;
  const Eigen::Vector3d corrected_delta_velocity =
    raw_delta_velocity - eskf_.accel_bias() * dt;
  const Eigen::Vector3d angular_rate = corrected_delta_angle / dt;
  const Eigen::Vector3d specific_force = corrected_delta_velocity / dt;

  mechanization_.propagate(corrected_delta_angle, corrected_delta_velocity, dt);
  elapsed_since_gnss_update_s_ += dt;
  eskf_.propagate_covariance(mechanization_.state(), angular_rate, specific_force, dt);
}

Eigen::Vector3d GnssInsEstimator::update_gnss(const Eigen::Vector3d & antenna_position_ned,
                                               const Eigen::Vector3d & sigma_ned)
{
  Eigen::Vector3d residual_ned;
  const ErrorState15d correction = update_strategy_->update(
    mechanization_.state(), lever_arm_frd_, antenna_position_ned, sigma_ned,
    eskf_.covariance(), residual_ned, elapsed_since_gnss_update_s_);
  mechanization_.apply_correction(
    correction.segment<3>(0), correction.segment<3>(3), correction.segment<3>(6));
  eskf_.apply_bias_correction(correction.segment<3>(9), correction.segment<3>(12));
  elapsed_since_gnss_update_s_ = 0.0;
  return residual_ned;
}

const Eigen::Vector3d & GnssInsEstimator::position() const
{
  return mechanization_.state().position_ned;
}

const Eigen::Vector3d & GnssInsEstimator::velocity() const
{
  return mechanization_.state().velocity_ned;
}

const Eigen::Quaterniond & GnssInsEstimator::attitude() const
{
  return mechanization_.state().q_ned_frd;
}

const Matrix15d & GnssInsEstimator::covariance() const
{
  return eskf_.covariance();
}
}  // namespace gnss_ins_sim
