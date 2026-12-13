#pragma once

#include "gnss_ins_sim/fusion/algorithms/eskf_core.hpp"
#include "gnss_ins_sim/navigation/ins_mechanization.hpp"

namespace gnss_ins_sim
{
enum class PropagationModel {linearized, unscented, cubature, invariant};

// Propagate only the nominal state and its 15-dimensional marginal. Consumers
// of the returned transition (carrier, window, ...) transport their own state.
Matrix15d propagate_inertial(InsMechanization & ins, GnssInsEskf & eskf,
                            const Eigen::Vector3d & angle, const Eigen::Vector3d & velocity,
                            double dt, PropagationModel model);
}  // namespace gnss_ins_sim
