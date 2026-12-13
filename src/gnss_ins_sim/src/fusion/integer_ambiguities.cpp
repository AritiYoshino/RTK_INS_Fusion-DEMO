#include "gnss_ins_sim/fusion/gps_carrier.hpp"

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <limits>

namespace gnss_ins_sim
{
namespace
{
using Eigen::MatrixXd;
using Eigen::VectorXd;

// Integer Gauss transformations preserve the integer lattice. Keep the
// transformation on the constraint rows so no inverse transform is necessary.
void reduce(MatrixXd & d, MatrixXd & q)
{
  for (Eigen::Index i = 0; i < q.rows(); ++i) {
    Eigen::Index pivot;
    q.diagonal().tail(q.rows() - i).minCoeff(&pivot);
    pivot += i;
    q.row(i).swap(q.row(pivot));
    q.col(i).swap(q.col(pivot));
    d.row(i).swap(d.row(pivot));
    if (q(i, i) <= 0.0) {return;}
    for (Eigen::Index j = i + 1; j < q.rows(); ++j) {
      const double scale = std::round(q(j, i) / q(i, i));
      d.row(j) -= scale * d.row(i);
      q.row(j) -= scale * q.row(i);
      q.col(j) -= scale * q.col(i);
    }
  }
}

// Enumerate the two nearest integer vectors in whitened distance, pruning
// partial solutions outside the current second-best sphere. Fail closed if
// the bounded search cannot certify both candidates.
struct IntegerSearch
{
  const MatrixXd & lower;
  const VectorXd & floating;
  VectorXd trial, whitened, best;
  double first = std::numeric_limits<double>::infinity();
  double second = std::numeric_limits<double>::infinity();
  int budget = 10000;

  void visit(Eigen::Index i, double cost)
  {
    if (i == floating.size()) {
      if (cost < first) {
        second = first;
        first = cost;
        best = trial;
      } else if (cost < second) {
        second = cost;
      }
      return;
    }
    const double center = floating[i] + lower.row(i).head(i).dot(whitened.head(i));
    const double nearest = std::round(center);
    const double direction = center >= nearest ? 1.0 : -1.0;
    for (int j = 0; budget > 0; ++j) {
      --budget;
      trial[i] = nearest + direction * ((j % 2) ? (j + 1) / 2 : -j / 2);
      whitened[i] = (trial[i] - center) / lower(i, i);
      const double next = cost + whitened[i] * whitened[i];
      if (next >= second) {return;}
      visit(i + 1, next);
    }
  }
};
}  // namespace

bool try_fix_ambiguities(const std::vector<CarrierRow> & tracks,
                         const Eigen::VectorXd & prior_m, Eigen::MatrixXd & posterior,
                         Eigen::VectorXd & correction, double & ratio)
{
  ratio = 0.0;
  std::vector<Eigen::Index> locked;
  for (std::size_t i = 0; i < tracks.size(); ++i) {
    if (tracks[i].locks >= 10 && tracks[i].sigma <= 0.05) {locked.push_back(i);}
  }
  if (locked.size() < 5 || locked.size() > 13) {return false;}
  const Eigen::Index n = locked.size() - 1;
  MatrixXd d = MatrixXd::Zero(n, prior_m.size());
  for (Eigen::Index i = 0; i < n; ++i) {
    d(i, locked[0]) = -1.0 / kGpsL1Wavelength;
    d(i, locked[i + 1]) = 1.0 / kGpsL1Wavelength;
  }
  // The TDCP clone and current rover noise, if present, follow the ambiguities.
  MatrixXd q = d * posterior.block(kInsDim, kInsDim, prior_m.size(), prior_m.size()) * d.transpose();
  if (!q.allFinite()) {return false;}
  reduce(d, q);
  if (q.diagonal().maxCoeff() > 0.25 || q.diagonal().minCoeff() < 1e-10) {return false;}
  const Eigen::LLT<MatrixXd> factor(q);
  if (factor.info() != Eigen::Success) {return false;}
  const MatrixXd lower = factor.matrixL();
  const VectorXd floating = d * (prior_m + correction.segment(kInsDim, prior_m.size()));
  IntegerSearch search{lower, floating, VectorXd(n), VectorXd(n), VectorXd(n)};
  search.visit(0, 0.0);
  if (search.budget <= 0 || !std::isfinite(search.second)) {return false;}
  ratio = search.second / std::max(search.first, 1e-10);
  if (ratio < 3.0 || search.first > 4.0 * n) {return false;}
  const MatrixXd cross = posterior.middleCols(kInsDim, prior_m.size()) * d.transpose();
  const VectorXd delta = cross * factor.solve(search.best - floating);
  if (!delta.allFinite() || delta.head<3>().norm() > 0.25 || delta.segment<3>(kVelocity).norm() > 0.1) {
    return false;
  }
  const MatrixXd fixed = posterior - cross * factor.solve(cross.transpose());
  if (!fixed.allFinite() || fixed.diagonal().minCoeff() < -1e-10) {return false;}
  posterior = 0.5 * (fixed + fixed.transpose());
  correction += delta;
  return true;
}
}  // namespace gnss_ins_sim
