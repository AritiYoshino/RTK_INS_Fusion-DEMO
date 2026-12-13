#include "gnss_ins_sim/fusion/algorithms/eskf_core.hpp"

#include "gnss_ins_sim/navigation/math.hpp"

namespace gnss_ins_sim
{
namespace
{
using Eigen::Matrix3d;
using Eigen::Vector3d;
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

Matrix15d GnssInsEskf::process_noise(double dt) const
{
  Matrix15d q = Matrix15d::Zero();
  q.block<3, 3>(kVelocity, kVelocity).diagonal().array() += accel_noise_ * accel_noise_ * dt;
  q.block<3, 3>(kAttitude, kAttitude).diagonal().array() += gyro_noise_ * gyro_noise_ * dt;
  q.block<3, 3>(kAccelBias, kAccelBias).diagonal().array() += accel_bias_rw_ * accel_bias_rw_ * dt;
  q.block<3, 3>(kGyroBias, kGyroBias).diagonal().array() += gyro_bias_rw_ * gyro_bias_rw_ * dt;
  return q;
}

Matrix15d GnssInsEskf::propagate_covariance(const InsState & state,
                                           const Vector3d & angular_rate_frd,
                                           const Vector3d & specific_force_frd,
                                           double dt)
{
  if (dt <= 0.0) {
    return identity_;
  }

  Matrix15d system = Matrix15d::Zero();
  system.block<3, 3>(kPosition, kVelocity).setIdentity();
  system.block<3, 3>(kVelocity, kAttitude) =
    -state.q_ned_frd.toRotationMatrix() * skew(specific_force_frd);
  system.block<3, 3>(kVelocity, kAccelBias) = -state.q_ned_frd.toRotationMatrix();
  system.block<3, 3>(kAttitude, kAttitude) = -skew(angular_rate_frd);
  system.block<3, 3>(kAttitude, kGyroBias) = -Matrix3d::Identity();

  const Matrix15d transition = identity_ + system * dt;
  covariance_ = transition * covariance_ * transition.transpose();
  covariance_ += process_noise(dt);
  covariance_ = (0.5 * (covariance_ + covariance_.transpose())).eval();
  return transition;
}

void GnssInsEskf::apply_bias_correction(const Vector3d & accel_bias_error,
                                        const Vector3d & gyro_bias_error)
{
  accel_bias_ += accel_bias_error;
  gyro_bias_ += gyro_bias_error;
}

Matrix15d & GnssInsEskf::covariance() {return covariance_;}
const Eigen::Vector3d & GnssInsEskf::accel_bias() const {return accel_bias_;}
const Eigen::Vector3d & GnssInsEskf::gyro_bias() const {return gyro_bias_;}
const Matrix15d & GnssInsEskf::covariance() const {return covariance_;}
}  // namespace gnss_ins_sim
