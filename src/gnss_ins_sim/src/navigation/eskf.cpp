#include "gnss_ins_sim/navigation/eskf.hpp"

#include "gnss_ins_sim/navigation/math.hpp"

namespace gnss_ins_sim
{
namespace
{
using Eigen::Matrix3d;
using Eigen::Vector3d;
using Matrix315d = Eigen::Matrix<double, 3, 15>;
}

GnssInsEskf::GnssInsEskf(double accel_noise,
                         double gyro_noise,
                         double accel_bias_rw,
                         double gyro_bias_rw)
: accel_noise_(accel_noise), gyro_noise_(gyro_noise),
  accel_bias_rw_(accel_bias_rw), gyro_bias_rw_(gyro_bias_rw)
{
  ErrorState15d standard_deviation;
  standard_deviation << 1.0, 1.0, 2.0, 2.0, 2.0, 2.0,
    0.03, 0.03, 0.10, 0.10, 0.10, 0.10, 0.01, 0.01, 0.01;
  covariance_ = standard_deviation.array().square().matrix().asDiagonal();
  identity_.setIdentity();
}

void GnssInsEskf::propagate_covariance(const InsState & state,
                                       const Vector3d & angular_rate_frd,
                                       const Vector3d & specific_force_frd,
                                       double dt)
{
  if (dt <= 0.0) {
    return;
  }

  Matrix15d system = Matrix15d::Zero();
  system.block<3, 3>(0, 3).setIdentity();
  system.block<3, 3>(3, 6) =
    -state.q_ned_frd.toRotationMatrix() * skew(specific_force_frd);
  system.block<3, 3>(3, 9) = -state.q_ned_frd.toRotationMatrix();
  system.block<3, 3>(6, 6) = -skew(angular_rate_frd);
  system.block<3, 3>(6, 12) = -Matrix3d::Identity();

  const Matrix15d transition = identity_ + system * dt;
  covariance_ = transition * covariance_ * transition.transpose();
  covariance_.block<3, 3>(3, 3).diagonal().array() += accel_noise_ * accel_noise_ * dt;
  covariance_.block<3, 3>(6, 6).diagonal().array() += gyro_noise_ * gyro_noise_ * dt;
  covariance_.block<3, 3>(9, 9).diagonal().array() += accel_bias_rw_ * accel_bias_rw_ * dt;
  covariance_.block<3, 3>(12, 12).diagonal().array() += gyro_bias_rw_ * gyro_bias_rw_ * dt;
  covariance_ = 0.5 * (covariance_ + covariance_.transpose());
}

ErrorState15d GnssInsEskf::update_gnss(const InsState & state,
                                       const Vector3d & lever_arm_frd,
                                       const Vector3d & antenna_position_ned,
                                       const Vector3d & sigma_ned,
                                       Vector3d & residual_ned)
{
  const Matrix3d rotation = state.q_ned_frd.toRotationMatrix();
  residual_ned = antenna_position_ned -
    (state.position_ned + rotation * lever_arm_frd);
  Matrix315d observation = Matrix315d::Zero();
  observation.block<3, 3>(0, 0).setIdentity();
  observation.block<3, 3>(0, 6) = -rotation * skew(lever_arm_frd);
  const Matrix3d measurement_covariance = sigma_ned.array().square().matrix().asDiagonal();
  const Matrix3d innovation_covariance =
    observation * covariance_ * observation.transpose() + measurement_covariance;
  const Eigen::Matrix<double, 15, 3> gain =
    innovation_covariance.ldlt().solve(observation * covariance_).transpose();
  const ErrorState15d correction = gain * residual_ned;

  const Matrix15d residual_map = identity_ - gain * observation;
  covariance_ = residual_map * covariance_ * residual_map.transpose() +
                gain * measurement_covariance * gain.transpose();
  covariance_ = 0.5 * (covariance_ + covariance_.transpose());
  return correction;
}

void GnssInsEskf::apply_bias_correction(const Vector3d & accel_bias_error,
                                        const Vector3d & gyro_bias_error)
{
  accel_bias_ += accel_bias_error;
  gyro_bias_ += gyro_bias_error;
}

const Eigen::Vector3d & GnssInsEskf::accel_bias() const {return accel_bias_;}
const Eigen::Vector3d & GnssInsEskf::gyro_bias() const {return gyro_bias_;}
const Matrix15d & GnssInsEskf::covariance() const {return covariance_;}
}  // namespace gnss_ins_sim
