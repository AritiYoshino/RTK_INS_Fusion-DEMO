#pragma once

#include "gnss_ins_sim/fusion/algorithms/eskf_core.hpp"
#include "gnss_ins_sim/fusion/algorithms/fusion_method.hpp"

#include <memory>

namespace gnss_ins_sim
{
// Measurement-update strategies are kept independent from strapdown propagation.
class GnssUpdateStrategy
{
public:
  virtual ~GnssUpdateStrategy() = default;
  virtual ErrorState15d update(const InsState & state,
                               const Eigen::Vector3d & lever_arm_frd,
                               const Eigen::Vector3d & antenna_position_ned,
                               const Eigen::Vector3d & sigma_ned,
                               Matrix15d & covariance,
                               Eigen::Vector3d & residual_ned,
                               double elapsed_since_update_s) = 0;
  virtual const char * name() const = 0;
};

std::unique_ptr<GnssUpdateStrategy> make_gnss_update_strategy(FusionMethod method);
}  // namespace gnss_ins_sim
