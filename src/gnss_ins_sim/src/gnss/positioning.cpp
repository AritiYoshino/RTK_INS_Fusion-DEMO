#include "gnss_ins_sim/gnss/gps.hpp"

#include <algorithm>
#include <cmath>
#include <Eigen/QR>

namespace gnss_ins_sim
{
namespace
{
// Weighted four-unknown initialization (position or velocity, plus clock).
// Retry without a single inconsistent satellite only when redundancy allows.
std::optional<Eigen::Vector4d> solve_initial_state(
  const GpsObservationEpoch & epoch, const Eigen::Vector3d & receiver, bool velocity)
{
  const Eigen::Index count = static_cast<Eigen::Index>(epoch.measurements.size());
  if (count < 4) {return std::nullopt;}
  Eigen::MatrixXd design(count, 4);
  Eigen::VectorXd residual(count);
  Eigen::Vector4d best = Eigen::Vector4d::Zero();
  double best_error = 4.0;
  bool solved = false;
  for (Eigen::Index omit = -1; omit < count; ++omit) {
    Eigen::Vector4d state = Eigen::Vector4d::Zero();
    if (!velocity) {state.head<3>() = receiver;}
    for (int iteration = 0; iteration < 10; ++iteration) {
      Eigen::Index n = 0;
      for (Eigen::Index i = 0; i < count; ++i) {
        if (i == omit) {continue;}
        const auto obs = gps_observable(epoch.measurements[i], velocity ? receiver : state.head<3>());
        if (!obs || (velocity && !obs->projected_velocity_mps)) {continue;}
        const double sigma = velocity ? obs->rate_sigma_mps : obs->code_sigma_m;
        design.row(n) << obs->gradient_ecef.transpose(), 1.0;
        residual(n) = velocity ? *obs->projected_velocity_mps - design.row(n).dot(state) :
          obs->code_residual_m - state[3];
        design.row(n) /= sigma;
        residual(n++) /= sigma;
      }
      if (n < 4 || (omit >= 0 && n < 5)) {break;}
      const auto qr = design.topRows(n).colPivHouseholderQr();
      if (qr.rank() != 4) {break;}
      const Eigen::Vector4d step = qr.solve(residual.head(n));
      if (!step.allFinite()) {break;}
      state += step;
      if (velocity ? state.head<3>().norm() > 100.0 :
        (state.head<3>() - receiver).norm() > 100000.0) {break;}
      if (step.norm() > 1e-3) {continue;}
      const double error = residual.head(n).cwiseAbs().maxCoeff();
      if (error < best_error) {
        if (omit == -1) {return state;}
        best_error = error;
        best = state;
        solved = true;
      }
      break;
    }
  }
  if (!solved) {return std::nullopt;}
  return best;
}
}  // namespace

std::optional<Eigen::Vector3d> solve_gps_code_position(const GpsObservationEpoch & epoch,
                                                       const Eigen::Vector3d & initial_ecef,
                                                       double * receiver_clock_m)
{
  const auto solution = solve_initial_state(epoch, initial_ecef, false);
  if (!solution || solution->head<3>().norm() < 6.3e6 || solution->head<3>().norm() > 6.4e6) {
    return std::nullopt;
  }
  if (receiver_clock_m != nullptr) {*receiver_clock_m = (*solution)[3];}
  return solution->head<3>();
}

std::optional<Eigen::Vector3d> solve_gps_velocity(
  const GpsObservationEpoch & epoch, const Eigen::Vector3d & receiver_ecef)
{
  const auto solution = solve_initial_state(epoch, receiver_ecef, true);
  if (!solution) {return std::nullopt;}
  return solution->head<3>();
}
}  // namespace gnss_ins_sim
