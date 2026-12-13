#pragma once

#include "gnss_ins_sim/navigation/error_state.hpp"
#include "gnss_ins_sim/navigation/ins_state.hpp"

#include <Eigen/Dense>

namespace gnss_ins_sim
{
// Error-state Kalman filter. This class estimates error/bias states and their
// covariance; InsMechanization owns and integrates the nominal INS state.
class GnssInsEskf
{
public:
  GnssInsEskf(double accel_noise,
              double gyro_noise,
              double accel_bias_rw,
              double gyro_bias_rw);

  Matrix15d process_noise(double dt) const;
  Matrix15d propagate_covariance(const InsState & state,
                                 const Eigen::Vector3d & angular_rate_frd,
                                 const Eigen::Vector3d & specific_force_frd,
                                 double dt);
  void apply_bias_correction(const Eigen::Vector3d & accel_bias_error,
                             const Eigen::Vector3d & gyro_bias_error);

  const Eigen::Vector3d & accel_bias() const;
  const Eigen::Vector3d & gyro_bias() const;
  Matrix15d & covariance();
  const Matrix15d & covariance() const;

private:
  Eigen::Vector3d accel_bias_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d gyro_bias_ = Eigen::Vector3d::Zero();
  double accel_noise_;
  double gyro_noise_;
  double accel_bias_rw_;
  double gyro_bias_rw_;
  Matrix15d covariance_;
  Matrix15d identity_;
};
}  // namespace gnss_ins_sim
