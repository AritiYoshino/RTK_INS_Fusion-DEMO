#include "tight_internal.hpp"
#include "gnss_ins_sim/navigation/math.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace gnss_ins_sim
{
namespace
{
struct ObservationRow
{
  ErrorJacobian h = ErrorJacobian::Zero();
  double residual;
  double sigma;
  std::size_t geometry;
  Eigen::Index extra = -1;
  Eigen::Index phase_noise = -1;

  Eigen::RowVectorXd design(Eigen::Index n) const
  {
    Eigen::RowVectorXd row = Eigen::RowVectorXd::Zero(n);
    row.head<kInsDim>() = h;
    if (extra >= 0) {row[kInsDim + extra] = 1.0;}
    if (phase_noise >= 0) {row[kInsDim + phase_noise] = 1.0;}
    return row;
  }
};

// Gate around a robust estimate of the common clock term, BEFORE choosing a
// reference. Allow more innovation after an outage as the INS uncertainty grows.
void screen(std::vector<ObservationRow> & rows, const Eigen::MatrixXd & p, double floor,
            bool differential_code = false)
{
  if (rows.size() < 2) {rows.clear(); return;}
  std::sort(rows.begin(), rows.end(), [](const auto & a, const auto & b) {
    return a.residual < b.residual;
  });
  const auto & a = rows[(rows.size() - 1) / 2];
  const auto & b = rows[rows.size() / 2];
  const double median = 0.5 * (a.residual + b.residual);
  const Eigen::RowVectorXd h_mid = 0.5 * (a.design(p.rows()) + b.design(p.rows()));
  for (auto & row : rows) {
    const Eigen::RowVectorXd dh = row.design(p.rows()) - h_mid;
    const double prior = std::max(0.0, (dh * p * dh.transpose()).value());
    const double scale = std::sqrt(floor * floor + prior);
    const double z = std::abs(row.residual - median) / scale;
    if (z > 4.0) {
      row.sigma = 0.0;
    } else if (z > 1.5) {
      // Code outliers from either receiver can bias a short common-view arc.
      // Inflate sigma quadratically in that tail, keeping one clock estimate.
      const double inflation = z / 1.5;
      row.sigma *= differential_code ? inflation * inflation : inflation;
    }
  }
  rows.erase(std::remove_if(rows.begin(), rows.end(), [](const auto & row) {
    return row.sigma == 0.0;
  }), rows.end());
  if (rows.size() < 2) {rows.clear();}
}
}  // namespace

std::optional<tight::PreparedEpoch> tight::build_observations(
  const InsState & state, const Matrix15d & covariance, const CarrierState & carrier,
  const Vector3d & lever, const Vector3d & omega,
  const std::vector<GpsRangeMeasurement> & measurements, const Vector3d & origin_ecef,
  const Matrix3d & ecef_to_ned, const CarrierOptions & options)
{
  if (measurements.size() < 2) {return {};}
  tight::Observations model;
  model.rotation = state.q_ned_frd.toRotationMatrix();
  model.lever = lever;
  model.omega = omega;
  const Eigen::Vector3d antenna_ned = state.position_ned + model.rotation * lever;
  const Eigen::Vector3d receiver_ecef = origin_ecef + ecef_to_ned.transpose() * antenna_ned;
  const Eigen::Vector3d lever_rate = omega.cross(lever);
  const Eigen::Vector3d velocity = state.velocity_ned + model.rotation * lever_rate;
  std::vector<ObservationRow> codes, rates, differences, phases, time_differences;
  std::vector<CarrierRow> pairs, rover;
  for (const auto & measurement : measurements) {
    const auto obs = gps_observable(measurement, receiver_ecef);
    if (!obs) {continue;}
    const Eigen::RowVector3d los = (ecef_to_ned * obs->gradient_ecef).transpose();
    auto & code = codes.emplace_back();
    code.geometry = model.geometry.size();
    model.geometry.push_back({ecef_to_ned * (receiver_ecef - measurement.satellite_ecef),
      velocity - ecef_to_ned * measurement.satellite_velocity_ecef});
    code.h.segment<3>(kPosition) = los;
    code.h.segment<3>(kAttitude) = -los * model.rotation * skew(lever);
    code.residual = obs->code_residual_m;
    code.sigma = obs->code_sigma_m;
    Eigen::Index rover_index = -1;
    if (uses_tdcp(options.method) && obs->phase_residual_m) {
      rover_index = rover.size();
      rover.push_back({measurement.satellite, measurement.phase_arc, 0, code.h,
        *obs->phase_residual_m, 0.004 * code.sigma, 1, code.geometry, rover_index});
    }
    if (uses_rtk(options.method) && options.base) {
      const auto & base = options.base->measurements;
      const auto it = std::find_if(base.begin(), base.end(), [&](const auto & m) {
        return m.satellite == measurement.satellite && m.signal == measurement.signal;
      });
      if (it != base.end()) {
        if (const auto ref = gps_observable(*it, options.base_ecef)) {
          auto & diff = differences.emplace_back(code);
          diff.residual -= ref->code_residual_m;
          diff.sigma = std::hypot(code.sigma, ref->code_sigma_m) * 0.5;
          if (obs->phase_residual_m && ref->phase_residual_m) {
            pairs.push_back({measurement.satellite, measurement.phase_arc, it->phase_arc,
              code.h, *obs->phase_residual_m - *ref->phase_residual_m, 0.008 * diff.sigma,
              1, code.geometry, rover_index});
          }
        }
      }
    }
    if (obs->projected_velocity_mps) {
      auto & rate = rates.emplace_back();
      rate.geometry = code.geometry;
      rate.h.segment<3>(kVelocity) = los;
      rate.h.segment<3>(kAttitude) = -los * model.rotation * skew(lever_rate);
      rate.h.segment<3>(kGyroBias) = los * model.rotation * skew(lever);
      rate.residual = *obs->projected_velocity_mps - los.dot(velocity);
      rate.sigma = obs->rate_sigma_mps;
    }
  }

  // Only successful epochs may advance a track, the adaptive scale, or the graph.
  CarrierState candidate = carrier;
  auto parents = candidate.prepare(options.method, pairs, rover);
  Eigen::MatrixXd p = candidate.augmented(covariance, rover);
  const Eigen::Index na = candidate.ambiguities.size();
  const Eigen::Index noise_start = candidate.values.size();
  for (std::size_t i = 0; i < pairs.size(); ++i) {
    const auto & row = pairs[i];
    ObservationRow phase{row.h, row.phase - candidate.values[i], row.sigma, row.geometry,
      static_cast<Eigen::Index>(i)};
    if (row.rover_index >= 0) {
      // The shared rover error is explicit in P. Only base noise belongs in R.
      const double sigma = rover[row.rover_index].sigma;
      phase.sigma = std::sqrt(std::max(1e-12, row.sigma * row.sigma - sigma * sigma));
      phase.phase_noise = noise_start + row.rover_index;
    }
    phases.push_back(phase);
  }
  for (Eigen::Index i = 0; i < static_cast<Eigen::Index>(candidate.previous.size()); ++i) {
    const auto & row = candidate.previous[i];
    // Independent temporal modelling floor; both epochs' receiver errors are in P.
    time_differences.push_back({row.h, row.phase - candidate.values[na + i], 0.002,
      row.geometry, na + i, noise_start + row.rover_index});
  }
  screen(differences, p, 2.0, true);
  const bool differential = !differences.empty();
  if (differential) {
    codes = std::move(differences);
  } else {
    screen(codes, p, 3.0);
  }
  screen(rates, p, 0.20);
  screen(phases, p, 0.035);
  screen(time_differences, p, 0.035);
  const std::array<const std::vector<ObservationRow> *, 4> groups{
    &codes, &rates, &phases, &time_differences};
  Eigen::Index rows = 0;
  for (std::size_t i = 0; i < groups.size(); ++i) {
    model.sizes[i] = groups[i]->empty() ? 0 : groups[i]->size() - 1;
    rows += model.sizes[i];
  }
  if (rows == 0) {return {};}
  model.h.resize(rows, p.rows());
  model.y.resize(rows);
  model.r = Eigen::MatrixXd::Zero(rows, rows);
  Eigen::Index index = 0;
  // Separate satellite differences eliminate clock bias/drift. Within each
  // group all rows share the reference noise, including off-diagonal entries.
  for (const auto * group : groups) {
    if (group->empty()) {continue;}
    const auto & ref = group->front();
    const Eigen::Index n = group->size() - 1;
    model.r.block(index, index, n, n).setConstant(ref.sigma * ref.sigma);
    for (std::size_t i = 1; i < group->size(); ++i, ++index) {
      const auto & row = (*group)[i];
      model.h.row(index) = row.design(p.rows()) - ref.design(p.rows());
      model.y[index] = row.residual - ref.residual;
      model.r(index, index) += row.sigma * row.sigma;
      model.differences.push_back({row.geometry, ref.geometry, group == &rates});
    }
  }

  TightUpdateCounts counts{codes.size(), rates.size(), phases.size() + time_differences.size(), differential};
  counts.rtk_phases = phases.size();
  counts.tdcp_phases = time_differences.size();
  return PreparedEpoch{std::move(model), std::move(candidate), std::move(rover), std::move(parents),
    std::move(p), counts};
}
}  // namespace gnss_ins_sim
