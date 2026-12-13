#include "tight_internal.hpp"

#include <algorithm>
#include <cmath>

namespace gnss_ins_sim::tight
{
bool condition(const MatrixXd & prior, const MatrixXd & h, const MatrixXd & r,
               const VectorXd & residual, Solution & out)
{
  const MatrixXd hp = h * prior;
  const MatrixXd innovation = hp * h.transpose() + r;
  const auto ldlt = innovation.ldlt();
  if (ldlt.info() != Eigen::Success || !ldlt.isPositive()) {return false;}
  const MatrixXd gain = ldlt.solve(hp).transpose();
  out.dx = gain * residual;
  const MatrixXd a = MatrixXd::Identity(prior.rows(), prior.cols()) - gain * h;
  auto & p = out.covariance;
  p = a * prior * a.transpose() + gain * r * gain.transpose();
  p = (0.5 * (p + p.transpose())).eval();
  return out.dx.allFinite() && p.allFinite();
}

bool kalman(TightFusionMethod method, const Observations & obs, const MatrixXd & prior,
            std::array<double, 4> & scales, Solution & out)
{
  if (method == TightFusionMethod::iekf) {
    VectorXd x = VectorXd::Zero(prior.rows());
    for (int i = 0; i < 5; ++i) {
      MatrixXd h;
      const VectorXd prediction = obs.predict(x, &h);
      // Always return to the same prior. Iterations are not new observations.
      if (!condition(prior, h, obs.r, obs.y - prediction + h * x, out)) {return false;}
      out.iterations = i + 1;
      if ((out.dx - x).norm() < 1e-7) {break;}
      x = out.dx;
    }
    return true;
  }
  if (method == TightFusionMethod::stkf) {
    const MatrixXd s = obs.h * prior * obs.h.transpose() + obs.r;
    const auto ldlt = s.ldlt();
    if (ldlt.info() != Eigen::Success || !ldlt.isPositive()) {return false;}
    const double nis = obs.y.dot(ldlt.solve(obs.y));
    // Directional fading: only inflate the observable part of position and
    // velocity (K S K'). Repeated scalar inflation of the full prior makes
    // weakly observed biases diverge during sustained multipath or outages.
    MatrixXd faded = prior;
    const double excess = std::clamp(nis / obs.y.size() - 1.0, 0.0, 1.0);
    const MatrixXd cross = prior.topRows(6) * obs.h.transpose();
    faded.topLeftCorner<6, 6>() += excess * cross * ldlt.solve(cross.transpose());
    return condition(faded, obs.h, obs.r, obs.y, out);
  }
  const bool adaptive = method == TightFusionMethod::adaptive || method == TightFusionMethod::robust_adaptive;
  const bool robust = method == TightFusionMethod::robust || method == TightFusionMethod::robust_adaptive;
  if (!adaptive && !robust) {return condition(prior, obs.h, obs.r, obs.y, out);}

  MatrixXd r = obs.r;
  Index start = 0;
  for (std::size_t g = 0; g < obs.sizes.size(); ++g) {
    const Index n = obs.sizes[g];
    if (!n) {continue;}
    const auto h = obs.h.middleRows(start, n);
    const auto y = obs.y.segment(start, n);
    auto block = r.block(start, start, n, n);
    const MatrixXd s = h * prior * h.transpose() + scales[g] * block;
    const auto ldlt = s.ldlt();
    if (ldlt.info() != Eigen::Success || !ldlt.isPositive()) {return false;}
    const VectorXd score = ldlt.solve(y);
    if (adaptive) {
      // Separate bounded innovation matching for the four different noise laws.
      const double energy = std::clamp(y.dot(score) / n, 0.2, 10.0);
      scales[g] = std::clamp(scales[g] * (0.9 + 0.1 * energy), 0.25, 25.0);
      block *= scales[g];
    }
    if (robust) {
      // Conditional standardized innovations account for the shared reference.
      // Huber weights act by congruence, preserving a positive definite R.
      const VectorXd precision = ldlt.solve(MatrixXd::Identity(n, n)).diagonal();
      for (Index i = 0; i < n; ++i) {
        const double z = std::abs(score[i]) / std::sqrt(precision[i]);
        const double inflate = std::sqrt(std::clamp(z / 1.5, 1.0, 25.0));
        block.row(i) *= inflate;
        block.col(i) *= inflate;
      }
    }
    start += n;
  }
  return condition(prior, obs.h, r, obs.y, out);
}
}  // namespace gnss_ins_sim::tight
