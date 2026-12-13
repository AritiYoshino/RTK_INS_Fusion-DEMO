#include "gnss_ins_sim/navigation/gnss_ins_estimator.hpp"

#include "gnss_ins_sim/fusion/algorithms/propagation.hpp"

namespace gnss_ins_sim
{
namespace
{
PropagationModel propagation_for(TightFusionMethod method)
{
  switch (method) {
    case TightFusionMethod::ukf: return PropagationModel::unscented;
    case TightFusionMethod::ckf: return PropagationModel::cubature;
    case TightFusionMethod::inekf: return PropagationModel::invariant;
    default: return PropagationModel::linearized;
  }
}
}  // namespace

GnssInsEstimator::GnssInsEstimator(const Eigen::Vector3d & position_ned,
                                   const Eigen::Vector3d & velocity_ned,
                                   const Eigen::Quaterniond & q_ned_frd,
                                   const Eigen::Vector3d & lever_arm_frd,
                                   double accel_noise,
                                   double gyro_noise,
                                   double accel_bias_rw,
                                   double gyro_bias_rw,
                                   FusionMethod method,
                                   TightFusionMethod tight_method)
: mechanization_(InsState{position_ned, velocity_ned, q_ned_frd}),
  eskf_(accel_noise, gyro_noise, accel_bias_rw, gyro_bias_rw),
  lever_arm_frd_(lever_arm_frd),
  tight_method_(tight_fusion_method_from_id(static_cast<int>(tight_method))),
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
  angular_rate_frd_ = corrected_delta_angle / dt;
  const auto transition = propagate_inertial(mechanization_, eskf_, corrected_delta_angle,
                                             corrected_delta_velocity, dt, propagation_for(tight_method_));
  if (tight_) {tight_->transport(transition);}
  elapsed_since_gnss_update_s_ += dt;
}

Eigen::Vector3d GnssInsEstimator::update_gnss(const Eigen::Vector3d & antenna_position_ned,
                                               const Eigen::Vector3d & sigma_ned)
{
  Eigen::Vector3d residual_ned;
  const ErrorState15d correction = update_strategy_->update(
    mechanization_.state(), lever_arm_frd_, antenna_position_ned, sigma_ned,
    eskf_.covariance(), residual_ned, elapsed_since_gnss_update_s_);
  mechanization_.apply_correction(
    correction.segment<3>(kPosition), correction.segment<3>(kVelocity), correction.segment<3>(kAttitude));
  eskf_.apply_bias_correction(correction.segment<3>(kAccelBias), correction.segment<3>(kGyroBias));
  elapsed_since_gnss_update_s_ = 0.0;
  return residual_ned;
}

TightUpdateCounts GnssInsEstimator::update_gnss_tight(
  const std::vector<GpsRangeMeasurement> & measurements,
  const Eigen::Vector3d & origin_ecef,
  const Eigen::Matrix3d & ecef_to_ned,
  const CarrierOptions & options)
{
  if (!tight_) {tight_ = std::make_unique<TightFusion>(tight_method_);}
  const auto used = tight_->update(mechanization_, eskf_, lever_arm_frd_, angular_rate_frd_,
                                   measurements, origin_ecef, ecef_to_ned, options);
  if (used) {elapsed_since_gnss_update_s_ = 0.0;}
  return used;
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
