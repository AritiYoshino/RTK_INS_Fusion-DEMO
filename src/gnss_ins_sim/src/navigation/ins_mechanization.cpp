#include "gnss_ins_sim/navigation/ins_mechanization.hpp"

#include <cmath>

namespace gnss_ins_sim
{
namespace
{
constexpr double kGravity = 9.80665;
}

InsMechanization::InsMechanization(const InsState & initial_state)
: state_(initial_state)
{
  state_.q_ned_frd.normalize();
}

void InsMechanization::propagate(const Eigen::Vector3d & delta_angle_frd,
                                 const Eigen::Vector3d & delta_velocity_frd,
                                 double dt)
{
  if (dt <= 0.0) {
    return;
  }

  const double angle = delta_angle_frd.norm();
  Eigen::Vector3d rotation_axis = Eigen::Vector3d::UnitX();
  Eigen::Quaterniond delta_q = Eigen::Quaterniond::Identity();
  if (angle > 1e-15) {
    rotation_axis = delta_angle_frd / angle;
    delta_q = Eigen::Quaterniond(Eigen::AngleAxisd(angle, rotation_axis));
  }

  const Eigen::Quaterniond q_mid = (state_.q_ned_frd *
    Eigen::Quaterniond(Eigen::AngleAxisd(0.5 * angle, rotation_axis))).normalized();
  const Eigen::Vector3d specific_force_frd = delta_velocity_frd / dt;
  const Eigen::Vector3d acceleration_ned =
    q_mid * specific_force_frd + Eigen::Vector3d(0.0, 0.0, kGravity);
  const Eigen::Vector3d previous_velocity = state_.velocity_ned;
  state_.velocity_ned += acceleration_ned * dt;
  state_.position_ned += 0.5 * (previous_velocity + state_.velocity_ned) * dt;
  state_.q_ned_frd = (state_.q_ned_frd * delta_q).normalized();
}

void InsMechanization::apply_correction(const Eigen::Vector3d & position_error_ned,
                                        const Eigen::Vector3d & velocity_error_ned,
                                        const Eigen::Vector3d & attitude_error_frd)
{
  state_.position_ned += position_error_ned;
  state_.velocity_ned += velocity_error_ned;
  const double correction_angle = attitude_error_frd.norm();
  if (correction_angle > 1e-15) {
    state_.q_ned_frd = (state_.q_ned_frd * Eigen::Quaterniond(Eigen::AngleAxisd(
      correction_angle, attitude_error_frd / correction_angle))).normalized();
  }
}

const InsState & InsMechanization::state() const
{
  return state_;
}
}  // namespace gnss_ins_sim
