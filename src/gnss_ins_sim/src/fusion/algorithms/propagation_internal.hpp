#pragma once

#include "gnss_ins_sim/fusion/algorithms/propagation.hpp"

namespace gnss_ins_sim::tight
{
Matrix15d sigma_propagate(bool cubature, InsMechanization & ins, GnssInsEskf & eskf,
                          const Eigen::Vector3d & angle, const Eigen::Vector3d & velocity, double dt);
Matrix15d invariant_transition(const Eigen::Matrix3d & before, const Eigen::Matrix3d & after,
                               const Eigen::Vector3d & angle, const Eigen::Vector3d & velocity, double dt);
}  // namespace gnss_ins_sim::tight
