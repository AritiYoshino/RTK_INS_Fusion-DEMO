#pragma once

#include "gnss_ins_sim/navigation/ins_state.hpp"

#include <Eigen/Dense>

namespace gnss_ins_sim
{
using Matrix15d = Eigen::Matrix<double, 15, 15>;
using ErrorState15d = Eigen::Matrix<double, 15, 1>;

// Error-state Kalman filter. This class estimates error/bias states and their
// covariance; InsMechanization owns and integrates the nominal INS state.
class GnssInsEskf
{
public:
  GnssInsEskf(double accel_noise,
              double gyro_noise,
              double accel_bias_rw,
              double gyro_bias_rw);

  void propagate_covariance(const InsState & state,
                            const Eigen::Vector3d & angular_rate_frd,
                            const Eigen::Vector3d & specific_force_frd,
                            double dt);
  ErrorState15d update_gnss(const InsState & state,
                            const Eigen::Vector3d & lever_arm_frd,
                            const Eigen::Vector3d & antenna_position_ned,
                            const Eigen::Vector3d & sigma_ned,
                            Eigen::Vector3d & residual_ned);
  void apply_bias_correction(const Eigen::Vector3d & accel_bias_error,
                             const Eigen::Vector3d & gyro_bias_error);

  const Eigen::Vector3d & accel_bias() const;
  const Eigen::Vector3d & gyro_bias() const;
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
