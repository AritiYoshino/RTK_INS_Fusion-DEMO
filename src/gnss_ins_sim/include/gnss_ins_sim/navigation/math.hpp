#pragma once

#include <Eigen/Core>

namespace gnss_ins_sim
{
inline Eigen::Matrix3d skew(const Eigen::Vector3d & value)
{
  Eigen::Matrix3d result;
  result << 0.0, -value.z(), value.y(),
    value.z(), 0.0, -value.x(),
    -value.y(), value.x(), 0.0;
  return result;
}
}  // namespace gnss_ins_sim
