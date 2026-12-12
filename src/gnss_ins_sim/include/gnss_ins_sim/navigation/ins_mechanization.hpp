#pragma once

#include "gnss_ins_sim/navigation/ins_state.hpp"

namespace gnss_ins_sim
{
// Strapdown INS mechanization: integrates bias-corrected IMU increments into
// the nominal position, velocity, and attitude. It contains no Kalman state.
class InsMechanization
{
public:
  explicit InsMechanization(const InsState & initial_state);

  void propagate(const Eigen::Vector3d & delta_angle_frd,
                 const Eigen::Vector3d & delta_velocity_frd,
                 double dt);
  void apply_correction(const Eigen::Vector3d & position_error_ned,
                        const Eigen::Vector3d & velocity_error_ned,
                        const Eigen::Vector3d & attitude_error_frd);

  const InsState & state() const;

private:
  InsState state_;
};
}  // namespace gnss_ins_sim
