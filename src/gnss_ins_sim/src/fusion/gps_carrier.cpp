#include "gnss_ins_sim/fusion/gps_carrier.hpp"

#include <Eigen/Dense>

#include <algorithm>

namespace gnss_ins_sim
{
using Eigen::Index;
using Eigen::MatrixXd;

std::vector<Index> CarrierState::prepare(TightMethod mode, const std::vector<CarrierRow> & pairs,
                                         const std::vector<CarrierRow> & rover)
{
  CarrierState next;
  std::vector<Index> keep;
  if (uses_rtk(mode) && pairs.empty()) {
    // Preserve the ambiguity posterior through gaps in the slower base stream.
    next.ambiguities = ambiguities;
    for (std::size_t i = 0; i < ambiguities.size(); ++i) {keep.push_back(i);}
  }
  std::vector<double> offsets;
  for (const auto & row : pairs) {
    const auto old = std::find_if(ambiguities.begin(), ambiguities.end(), [&](const auto & prev) {
      return row.satellite == prev.satellite && row.rover_arc == prev.rover_arc &&
             row.base_arc == prev.base_arc;
    });
    next.ambiguities.push_back(row);
    if (old == ambiguities.end()) {
      keep.push_back(-1);
    } else {
      next.ambiguities.back().locks = old->locks + 1;
      keep.push_back(old - ambiguities.begin());
      offsets.push_back(row.phase - values[keep.back()]);
    }
  }
  for (const auto & row : rover) {
    const auto old = std::find_if(previous.begin(), previous.end(), [&](const auto & prev) {
      return row.satellite == prev.satellite && row.rover_arc == prev.rover_arc;
    });
    if (old == previous.end()) {continue;}
    next.previous.push_back(row);
    keep.push_back(ambiguities.size() + (old - previous.begin()));
  }
  // Align new ambiguities to the arbitrary clock datum of the retained arcs.
  std::sort(offsets.begin(), offsets.end());
  const double offset = offsets.empty() ? 0.0 : offsets[offsets.size() / 2];
  const Index n = keep.size();
  next.values.resize(n);
  next.cross = MatrixXd::Zero(kInsDim, n);
  next.covariance = MatrixXd::Zero(n, n);
  for (Index i = 0; i < n; ++i) {
    if (keep[i] < 0) {
      next.values[i] = next.ambiguities[i].phase - offset;
      next.covariance(i, i) = 1e4;
      continue;
    }
    next.values[i] = values[keep[i]];
    next.cross.col(i) = cross.col(keep[i]);
    for (Index j = 0; j < n; ++j) {
      if (keep[j] >= 0) {next.covariance(i, j) = covariance(keep[i], keep[j]);}
    }
    if (i < static_cast<Index>(pairs.size())) {next.covariance(i, i) += 1e-5;}
  }
  *this = std::move(next);
  return keep;
}

MatrixXd CarrierState::augmented(const Matrix15d & p, const std::vector<CarrierRow> & rover) const
{
  const Index n = values.size();
  const Index size = kInsDim + n + rover.size();
  MatrixXd prior = MatrixXd::Zero(size, size);
  prior.topLeftCorner(kInsDim, kInsDim) = p;
  prior.block(0, kInsDim, kInsDim, n) = cross;
  prior.block(kInsDim, 0, n, kInsDim) = cross.transpose();
  prior.block(kInsDim, kInsDim, n, n) = covariance;
  // Each current L1 phase error occurs ONCE, even when both RTK and TDCP
  // observe it. Its posterior is also needed when forming the next TDCP clone.
  for (const auto & row : rover) {
    const Index i = kInsDim + n + row.rover_index;
    prior(i, i) = row.sigma * row.sigma;
  }
  return prior;
}

MatrixXd CarrierState::commit(const std::vector<CarrierRow> & rover, const MatrixXd & posterior,
                               const Eigen::VectorXd & correction)
{
  const Index na = ambiguities.size();
  const Index n = na + rover.size();
  MatrixXd map = MatrixXd::Zero(n, posterior.rows());
  map.block(0, kInsDim, na, na).setIdentity();
  values.conservativeResize(n);
  for (const auto & row : rover) {
    const Index i = na + row.rover_index;
    values[i] = row.phase;
    map.row(i).head(kInsDim) = -row.h;
    map(i, posterior.rows() - rover.size() + row.rover_index) = -1.0;
  }
  values += map * correction;
  cross = posterior.topRows(kInsDim) * map.transpose();
  covariance = map * posterior * map.transpose();
  covariance = (0.5 * (covariance + covariance.transpose())).eval();
  previous = rover;
  return map;
}
}  // namespace gnss_ins_sim
