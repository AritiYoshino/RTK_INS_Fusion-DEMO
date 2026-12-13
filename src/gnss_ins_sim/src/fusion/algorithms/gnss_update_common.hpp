#pragma once

#include "gnss_ins_sim/fusion/algorithms/eskf_core.hpp"
#include "gnss_ins_sim/navigation/math.hpp"

namespace gnss_ins_sim::detail
{
using Matrix315d = Eigen::Matrix<double, 3, kInsDim>;
using Gain153d = Eigen::Matrix<double, kInsDim, 3>;

inline void linearize_gnss(const InsState & state,
                           const Eigen::Vector3d & lever_arm,
                           const Eigen::Vector3d & measurement,
                           Matrix315d & observation,
                           Eigen::Vector3d & residual)
{
  const Eigen::Matrix3d rotation = state.q_ned_frd.toRotationMatrix();
  residual = measurement - (state.position_ned + rotation * lever_arm);
  observation.setZero();
  observation.block<3, 3>(0, 0).setIdentity();
  observation.block<3, 3>(0, kAttitude) = -rotation * skew(lever_arm);
}

inline Eigen::Matrix3d measurement_covariance(const Eigen::Vector3d & sigma)
{
  return sigma.cwiseMax(Eigen::Vector3d::Constant(1e-3)).array().square().matrix().asDiagonal();
}

inline Gain153d gain(const Matrix15d & covariance,
                     const Matrix315d & observation,
                     const Eigen::Matrix3d & noise)
{
  const Eigen::Matrix3d innovation = observation * covariance * observation.transpose() + noise;
  return innovation.ldlt().solve(observation * covariance).transpose();
}

inline void joseph_update(Matrix15d & covariance,
                          const Matrix315d & observation,
                          const Eigen::Matrix3d & noise,
                          const Gain153d & kalman_gain)
{
  const Matrix15d residual_map = Matrix15d::Identity() - kalman_gain * observation;
  covariance = residual_map * covariance * residual_map.transpose() +
    kalman_gain * noise * kalman_gain.transpose();
  covariance = (0.5 * (covariance + covariance.transpose())).eval();
}
}  // namespace gnss_ins_sim::detail
