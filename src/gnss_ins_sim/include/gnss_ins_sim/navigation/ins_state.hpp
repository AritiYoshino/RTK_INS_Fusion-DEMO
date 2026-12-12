#pragma once

#include <Eigen/Geometry>

namespace gnss_ins_sim
{
// Nominal navigation state in the local NED frame, with body axes FRD.
struct InsState
{
  Eigen::Vector3d position_ned = Eigen::Vector3d::Zero();
  Eigen::Vector3d velocity_ned = Eigen::Vector3d::Zero();
  Eigen::Quaterniond q_ned_frd = Eigen::Quaterniond::Identity();
};
}  // namespace gnss_ins_sim
