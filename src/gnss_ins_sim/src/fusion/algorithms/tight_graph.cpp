#include "tight_internal.hpp"

namespace gnss_ins_sim::tight
{
bool Graph::solve(const Observations & obs, const MatrixXd & prior,
                  const std::vector<Index> & parents, Solution & out)
{
  // Each node is an error about the nominal INS/phase state at its GNSS time.
  // Cost: marginal prior + sum ||x_k - F_k(x_{k-1} - injected_{k-1})||_Q^2
  //                     + sum ||y_k - prediction_k(x_k)||_R^2.
  // Store the first two terms in covariance form so deterministic transitions
  // (e.g. retained ambiguities) need no artificial variance or inverse of Q.
  if (factors.size() == kWindow) {
    // Absorb ONLY the departing GNSS factor, then marginalize its node. Using
    // the full window posterior as the next prior would count live factors twice.
    const auto & old = factors.front();
    const Index n = old.h.cols();
    MatrixXd h = MatrixXd::Zero(old.y.size(), mean.size()), local;
    const VectorXd prediction = old.predict(point.head(n), &local);
    h.leftCols(n) = local;
    Solution marginal;
    if (!condition(covariance, h, old.r, old.y - prediction + h * (point - mean), marginal)) {
      return false;
    }
    const Index keep = mean.size() - n;
    mean = (mean + marginal.dx).tail(keep).eval();
    covariance = marginal.covariance.bottomRightCorner(keep, keep);
    point = point.tail(keep).eval();
    factors.pop_front();
  }

  const Index n = prior.rows();
  const Index old_size = mean.size();
  const Index size = old_size + n;
  if (factors.empty()) {
    mean = VectorXd::Zero(n);
    covariance = prior;
  } else {
    const Index prev = last_posterior.rows();
    MatrixXd f = MatrixXd::Zero(n, prev);
    f.topLeftCorner<kInsDim, kInsDim>() = imu_transition;
    for (std::size_t i = 0; i < parents.size(); ++i) {
      if (parents[i] >= 0) {f.row(kInsDim + i) = carrier_map.row(parents[i]);}
    }
    // Recover accumulated IMU process noise, new arcs and rover phase noise
    // from the propagated covariance; do not add a second posterior prior.
    const MatrixXd q = prior - f * last_posterior * f.transpose();
    const MatrixXd cross = covariance.rightCols(prev) * f.transpose();
    const MatrixXd next = f * cross.bottomRows(prev) + q;
    covariance.conservativeResize(size, size);
    covariance.topRightCorner(old_size, n) = cross;
    covariance.bottomLeftCorner(n, old_size) = cross.transpose();
    covariance.bottomRightCorner(n, n) = 0.5 * (next + next.transpose());
    const VectorXd offset = f * (mean.tail(prev) - point.tail(prev));
    mean.conservativeResize(size);
    mean.tail(n) = offset;
  }
  imu_transition.setIdentity();
  point.conservativeResize(size);
  point.tail(n).setZero();
  factors.push_back(obs);

  // Joint Gauss-Newton solve in observation space (Woodbury). All retained
  // nodes are relinearized and smoothed; only the newest is injected online.
  Index rows = 0;
  for (const auto & factor : factors) {rows += factor.y.size();}
  MatrixXd h = MatrixXd::Zero(rows, size), r = MatrixXd::Zero(rows, rows);
  VectorXd residual(rows);
  for (int iteration = 1; iteration <= 5; ++iteration) {
    Index row = 0, col = 0;
    for (const auto & factor : factors) {
      const Index m = factor.y.size(), width = factor.h.cols();
      MatrixXd local;
      const VectorXd prediction = factor.predict(point.segment(col, width), &local);
      residual.segment(row, m) = factor.y - prediction;
      h.block(row, col, m, width) = local;
      r.block(row, row, m, m) = factor.r;
      row += m;
      col += width;
    }
    const MatrixXd hp = h * covariance;
    const MatrixXd s = hp * h.transpose() + r;
    const auto ldlt = s.ldlt();
    if (ldlt.info() != Eigen::Success || !ldlt.isPositive()) {return false;}
    const VectorXd next = mean + hp.transpose() * ldlt.solve(residual + h * (point - mean));
    if (!next.allFinite()) {return false;}
    const double step = (next - point).norm();
    point = next;
    if (step < 1e-7 || iteration == 5) {
      const MatrixXd gain = ldlt.solve(hp.rightCols(n)).transpose();
      MatrixXd a = -gain * h;
      a.rightCols(n).diagonal().array() += 1.0;
      const MatrixXd p = a * covariance * a.transpose() + gain * r * gain.transpose();
      last_posterior = 0.5 * (p + p.transpose());
      out = {point.tail(n), last_posterior, iteration};
      return last_posterior.allFinite();
    }
  }
  return false;
}
}  // namespace gnss_ins_sim::tight
