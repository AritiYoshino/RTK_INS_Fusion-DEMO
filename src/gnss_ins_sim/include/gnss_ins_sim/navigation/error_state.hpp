#pragma once

#include <Eigen/Core>

namespace gnss_ins_sim
{
// Common covariance layout for all backends. Carrier states start at kInsDim.
inline constexpr int kPosition = 0;   // NED metres
inline constexpr int kVelocity = 3;   // NED metres per second
inline constexpr int kAttitude = 6;   // right rotation error in FRD, radians
inline constexpr int kAccelBias = 9;
inline constexpr int kGyroBias = 12;
inline constexpr int kInsDim = 15;

using Matrix15d = Eigen::Matrix<double, kInsDim, kInsDim>;
using ErrorState15d = Eigen::Matrix<double, kInsDim, 1>;
using ErrorJacobian = Eigen::Matrix<double, 1, kInsDim>;
}  // namespace gnss_ins_sim
