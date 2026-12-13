#include "gnss_ins_sim/gnss/gps.hpp"

#include <algorithm>
#include <cmath>

namespace gnss_ins_sim
{
std::optional<GpsObservable> gps_observable(
  const GpsRangeMeasurement & m, const Eigen::Vector3d & receiver_ecef)
{
  const Eigen::Vector3d delta = receiver_ecef - m.satellite_ecef;
  const double range = delta.norm();
  if (!std::isfinite(range) || range < 1.0 || !std::isfinite(m.pseudorange_m) ||
    !std::isfinite(m.satellite_clock_s) || !std::isfinite(m.sigma_m) ||
    !std::isfinite(m.cn0_dbhz) || m.sigma_m <= 0.0)
  {
    return std::nullopt;
  }
  GpsObservable obs;
  obs.gradient_ecef = delta / range;
  const double sin_el = -obs.gradient_ecef.dot(receiver_ecef.normalized());
  if (sin_el < 0.08 || (m.cn0_dbhz > 0.0 && m.cn0_dbhz < 20.0)) {return std::nullopt;}
  const double signal_weight = m.cn0_dbhz > 0.0 ?
    std::clamp(std::pow(10.0, (36.0 - m.cn0_dbhz) / 20.0), 1.0, 4.0) : 1.0;
  const double scale = signal_weight / std::sqrt(std::max(sin_el, 0.15));
  obs.code_sigma_m = std::max(m.sigma_m, 1.0) * scale;
  obs.code_residual_m = m.pseudorange_m - range + kSpeedOfLight * m.satellite_clock_s;
  if (!std::isfinite(obs.code_residual_m) || !std::isfinite(obs.code_sigma_m)) {return std::nullopt;}
  if (m.phase_m && std::isfinite(*m.phase_m)) {
    obs.phase_residual_m = *m.phase_m - range + kSpeedOfLight * m.satellite_clock_s;
  }
  obs.rate_sigma_mps = 0.15 * scale;
  if (m.range_rate_mps) {
    const double rate = *m.range_rate_mps + kSpeedOfLight * m.satellite_clock_drift +
      obs.gradient_ecef.dot(m.satellite_velocity_ecef);
    if (std::isfinite(rate)) {obs.projected_velocity_mps = rate;}
  }
  return obs;
}
}  // namespace gnss_ins_sim
