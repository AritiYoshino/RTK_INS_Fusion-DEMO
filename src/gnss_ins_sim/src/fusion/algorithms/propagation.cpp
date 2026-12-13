#include "gnss_ins_sim/fusion/algorithms/propagation.hpp"
#include "propagation_internal.hpp"

namespace gnss_ins_sim
{
Matrix15d propagate_inertial(InsMechanization & ins, GnssInsEskf & eskf,
                            const Eigen::Vector3d & angle, const Eigen::Vector3d & velocity,
                            double dt, PropagationModel model)
{
  if (dt <= 0.0) {return Matrix15d::Identity();}
  if (model == PropagationModel::unscented || model == PropagationModel::cubature) {
    return tight::sigma_propagate(model == PropagationModel::cubature, ins, eskf, angle, velocity, dt);
  }
  if (model == PropagationModel::invariant) {
    const Eigen::Matrix3d before = ins.state().q_ned_frd.toRotationMatrix();
    ins.propagate(angle, velocity, dt);
    const auto transition = tight::invariant_transition(
      before, ins.state().q_ned_frd.toRotationMatrix(), angle, velocity, dt);
    auto & p = eskf.covariance();
    p = transition * p * transition.transpose() + eskf.process_noise(dt);
    p = (0.5 * (p + p.transpose())).eval();
    return transition;
  }
  ins.propagate(angle, velocity, dt);
  return eskf.propagate_covariance(ins.state(), angle / dt, velocity / dt, dt);
}
}  // namespace gnss_ins_sim
