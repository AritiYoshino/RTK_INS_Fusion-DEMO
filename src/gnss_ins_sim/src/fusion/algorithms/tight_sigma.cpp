#include "tight_internal.hpp"
#include "propagation_internal.hpp"

#include <cmath>
#include <stdexcept>

namespace gnss_ins_sim::tight
{
namespace
{
// CKF: spherical-radial cubature. UKF: scaled UT, alpha=1, beta=2, kappa=1.
// The positive weights also allow a sum-of-outer-products posterior update.
struct Points
{
  MatrixXd x;
  VectorXd mean, weight;

  bool generate(const MatrixXd & p, bool cubature)
  {
    const Index n = p.rows();
    const double spread = cubature ? n : n + 1.0;
    const Index count = cubature ? 2 * n : 2 * n + 1;
    Eigen::LLT<MatrixXd> llt(p);
    if (llt.info() != Eigen::Success) {
      // A successful integer constraint can leave a semidefinite covariance.
      MatrixXd regularized = p;
      regularized.diagonal().array() += 1e-10;
      llt.compute(regularized);
      if (llt.info() != Eigen::Success) {return false;}
    }
    x = MatrixXd::Zero(n, count);
    x.leftCols(n) = llt.matrixL();
    x.leftCols(n) *= std::sqrt(spread);
    x.middleCols(n, n) = -x.leftCols(n);
    mean = VectorXd::Constant(count, 0.5 / spread);
    weight = mean;
    if (!cubature) {
      mean[2 * n] = 1.0 / spread;
      weight[2 * n] = mean[2 * n] + 2.0;
    }
    return true;
  }
};

Vector3d log_rotation(const Eigen::Quaterniond & q)
{
  const Eigen::AngleAxisd rotation(q);
  return rotation.axis() * rotation.angle();
}
}  // namespace

Matrix15d sigma_propagate(bool cubature, InsMechanization & ins, GnssInsEskf & eskf,
                          const Vector3d & angle, const Vector3d & velocity, double dt)
{
  // Only the INS marginal drives the nonlinear motion. Transport its carrier
  // cross-covariance using Cov(x_next,x) P^{-1} rather than an EKF transition.
  auto & p = eskf.covariance();
  Points points;
  if (!points.generate(p, cubature)) {throw std::runtime_error("Invalid sigma-point INS covariance");}
  const Index count = points.x.cols();
  MatrixXd propagated = points.x;
  std::vector<Eigen::Quaterniond> rotations(count);
  for (Index i = 0; i < count; ++i) {
    InsMechanization sample = ins;
    const auto x = points.x.col(i);
    sample.apply_correction(x.head<3>(), x.segment<3>(kVelocity), x.segment<3>(kAttitude));
    sample.propagate(angle - dt * x.segment<3>(kGyroBias), velocity - dt * x.segment<3>(kAccelBias), dt);
    propagated.col(i).head<3>() = sample.state().position_ned;
    propagated.col(i).segment<3>(kVelocity) = sample.state().velocity_ned;
    rotations[i] = sample.state().q_ned_frd;
  }
  ins.propagate(angle, velocity, dt);
  InsState center = ins.state();
  center.position_ned = propagated.topRows(3) * points.mean;
  center.velocity_ned = propagated.middleRows(kVelocity, 3) * points.mean;
  propagated.topRows(3).colwise() -= center.position_ned;
  propagated.middleRows(kVelocity, 3).colwise() -= center.velocity_ned;
  for (int k = 0; k < 5; ++k) {
    for (Index i = 0; i < count; ++i) {
      propagated.col(i).segment<3>(kAttitude) = log_rotation(center.q_ned_frd.conjugate() * rotations[i]);
    }
    const Vector3d delta = propagated.middleRows(kAttitude, 3) * points.mean;
    if (delta.norm() < 1e-12 || k == 4) {break;}
    center.q_ned_frd = (center.q_ned_frd * Eigen::Quaterniond(
      Eigen::AngleAxisd(delta.norm(), delta.normalized()))).normalized();
  }
  ins = InsMechanization(center);
  const MatrixXd weighted = propagated * points.weight.asDiagonal();
  const Matrix15d transition = p.ldlt().solve(points.x * weighted.transpose()).transpose();
  p = weighted * propagated.transpose() + eskf.process_noise(dt);
  p = (0.5 * (p + p.transpose())).eval();
  return transition;
}

bool sigma_update(bool cubature, const Observations & obs, const MatrixXd & prior, Solution & out)
{
  Points points;
  if (!points.generate(prior, cubature)) {return false;}
  MatrixXd z(obs.y.size(), points.x.cols());
  for (Index i = 0; i < points.x.cols(); ++i) {z.col(i) = obs.predict(points.x.col(i));}
  const VectorXd center = z * points.mean;
  z.colwise() -= center;
  const MatrixXd weighted = z * points.weight.asDiagonal();
  const MatrixXd s = weighted * z.transpose() + obs.r;
  const auto ldlt = s.ldlt();
  if (ldlt.info() != Eigen::Success || !ldlt.isPositive()) {return false;}
  const MatrixXd gain = ldlt.solve(weighted * points.x.transpose()).transpose();
  out.dx = gain * (obs.y - center);
  const MatrixXd error = points.x - gain * z;
  auto & p = out.covariance;
  p = error * points.weight.asDiagonal() * error.transpose() + gain * obs.r * gain.transpose();
  p = (0.5 * (p + p.transpose())).eval();
  return out.dx.allFinite() && p.allFinite();
}
}  // namespace gnss_ins_sim::tight
