#include "gnss_ins_sim/gnss/gps.hpp"

#include <algorithm>
#include <cmath>
#include <array>

namespace gnss_ins_sim
{
void GpsPhaseTracker::track(GpsObservationEpoch & epoch)
{
  const double dt = epoch.gps_time_s - time_;
  std::map<std::string, GpsRangeMeasurement> current;
  for (auto & m : epoch.measurements) {
    if (!m.phase_m) {continue;}
    const auto it = previous_.find(m.satellite);
    bool continuous = dt > 0.0 && dt <= 1.5 && it != previous_.end();
    if (continuous) {
      const auto & old = it->second;
      continuous = old.signal == m.signal;
      if (m.geometry_free_m && old.geometry_free_m && m.secondary_signal == old.secondary_signal) {
        continuous &= std::abs(*m.geometry_free_m - *old.geometry_free_m) < 0.08;
      }
      if (m.range_rate_mps && old.range_rate_mps) {
        const double change = 0.5 * (*m.range_rate_mps + *old.range_rate_mps) * dt;
        continuous &= std::abs(*m.phase_m - *old.phase_m - change) < 0.08 + 0.08 * dt;
      }
    }
    m.phase_arc = continuous ? it->second.phase_arc : next_arc_++;
    current.emplace(m.satellite, m);
  }
  previous_ = std::move(current);
  time_ = epoch.gps_time_s;
}

const GpsObservationEpoch * matching_base(const GpsBaseEpochs & base, double gps_time_s)
{
  // Rover timestamps can be 1-3 ms off the 1 Hz base grid.
  constexpr double tolerance = kBaseToleranceS;
  const auto it = base.lower_bound(gps_time_s - tolerance);
  if (it == base.end() || std::abs(it->first - gps_time_s) > tolerance) {return nullptr;}
  return &it->second;
}

std::optional<Eigen::Vector3d> estimate_static_base(
  const GpsBaseEpochs & epochs, const Eigen::Vector3d & seed)
{
  std::array<std::vector<double>, 3> coordinates;
  for (const auto & [time, epoch] : epochs) {
    if (const auto position = solve_gps_code_position(epoch, seed)) {
      for (int i = 0; i < 3; ++i) {coordinates[i].push_back((*position)[i]);}
    }
    if (coordinates[0].size() >= 120) {break;}
  }
  if (coordinates[0].size() < 10) {return std::nullopt;}
  Eigen::Vector3d result;
  for (int i = 0; i < 3; ++i) {
    auto & values = coordinates[i];
    std::sort(values.begin(), values.end());
    if (values[values.size() * 3 / 4] - values[values.size() / 4] > 20.0) {return std::nullopt;}
    result[i] = values[values.size() / 2];
  }
  return result;
}
}  // namespace gnss_ins_sim
