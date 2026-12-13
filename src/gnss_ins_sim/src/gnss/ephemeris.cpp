#include "gnss_ins_sim/gnss/gps.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace gnss_ins_sim
{
namespace
{
constexpr double kMu = 3.986005e14;
constexpr double kEarthRate = 7.2921151467e-5;
constexpr double kGpsWeek = 604800.0;

double wrap_week(double seconds)
{
  return std::remainder(seconds, kGpsWeek);
}

std::pair<Eigen::Vector3d, double> satellite_state(const GpsEphemeris & eph, double transmit_time)
{
  const double toe_absolute = eph.week * kGpsWeek + eph.toe;
  const double tk = wrap_week(transmit_time - toe_absolute);
  const double a = eph.sqrt_a * eph.sqrt_a;
  const double n = std::sqrt(kMu / (a * a * a)) + eph.delta_n;
  const double mean = eph.mean_anomaly + n * tk;
  double eccentric = mean;
  for (int i = 0; i < 12; ++i) {
    const double delta = (eccentric - eph.eccentricity * std::sin(eccentric) - mean) /
      (1.0 - eph.eccentricity * std::cos(eccentric));
    eccentric -= delta;
    if (std::abs(delta) < 1e-13) {break;}
  }
  const double true_anomaly = std::atan2(
    std::sqrt(1.0 - eph.eccentricity * eph.eccentricity) * std::sin(eccentric),
    std::cos(eccentric) - eph.eccentricity);
  const double phi = true_anomaly + eph.argument_perigee;
  const double twice_phi = 2.0 * phi;
  const double u = phi + eph.cus * std::sin(twice_phi) + eph.cuc * std::cos(twice_phi);
  const double radius = a * (1.0 - eph.eccentricity * std::cos(eccentric)) +
    eph.crs * std::sin(twice_phi) + eph.crc * std::cos(twice_phi);
  const double inclination = eph.inclination0 + eph.inclination_dot * tk +
    eph.cis * std::sin(twice_phi) + eph.cic * std::cos(twice_phi);
  const double x_orbit = radius * std::cos(u);
  const double y_orbit = radius * std::sin(u);
  const double omega = eph.omega0 + (eph.omega_dot - kEarthRate) * tk - kEarthRate * eph.toe;
  Eigen::Vector3d position(
    x_orbit * std::cos(omega) - y_orbit * std::cos(inclination) * std::sin(omega),
    x_orbit * std::sin(omega) + y_orbit * std::cos(inclination) * std::cos(omega),
    y_orbit * std::sin(inclination));
  const double clock_dt = wrap_week(transmit_time - eph.toc_gps_s);
  const double clock = eph.af0 + eph.af1 * clock_dt + eph.af2 * clock_dt * clock_dt +
    (-4.442807633e-10) * eph.eccentricity * eph.sqrt_a * std::sin(eccentric) - eph.tgd;
  return {position, clock};
}

const GpsEphemeris * closest_ephemeris(const std::vector<GpsEphemeris> & candidates, double gps_time)
{
  if (candidates.empty()) {return nullptr;}
  const GpsEphemeris * best = nullptr;
  double best_age = std::numeric_limits<double>::infinity();
  for (const auto & eph : candidates) {
    const double age = std::abs(gps_time - (eph.week * kGpsWeek + eph.toe));
    if (age < best_age && age < 4.0 * 3600.0) {
      best_age = age;
      best = &eph;
    }
  }
  return best;
}

}  // namespace

void cache_gps_ephemeris(GpsEphemerisMap & cache, const GpsEphemeris & eph)
{
  auto & records = cache[eph.satellite];
  for (auto & old : records) {
    if (old.week != eph.week || std::abs(old.toe - eph.toe) > 1e-3) {continue;}
    if (old.iode == eph.iode) {return;}
    // Some broadcast records have the same PRN/Toe but describe different orbits.
    // Prefer the one continuous with the previous broadcast, not the last arrival.
    const double time = eph.week * kGpsWeek + eph.toe;
    const GpsEphemeris * previous = nullptr;
    for (const auto & other : records) {
      const double toe = other.week * kGpsWeek + other.toe;
      if (toe < time - 1e-3 && (!previous || toe > previous->week * kGpsWeek + previous->toe)) {
        previous = &other;
      }
    }
    if (previous) {
      const Eigen::Vector3d expected = satellite_state(*previous, time).first;
      if ((satellite_state(eph, time).first - expected).norm() <
        (satellite_state(old, time).first - expected).norm())
      {
        old = eph;
      }
    }
    return;
  }
  records.push_back(eph);
}

bool apply_ephemeris(const GpsEphemerisMap & cache, double gps_time_s, GpsRangeMeasurement & m)
{
  const auto found = cache.find(m.satellite);
  if (found == cache.end() || !std::isfinite(m.pseudorange_m) || m.pseudorange_m <= 0.0) {
    return false;
  }
  const auto * eph = closest_ephemeris(found->second, gps_time_s);
  if (!eph) {return false;}
  const double travel_time = m.pseudorange_m / kSpeedOfLight;
  const double transmit_time = gps_time_s - travel_time;
  const auto [position, clock] = satellite_state(*eph, transmit_time);
  const double angle = kEarthRate * travel_time;
  Eigen::Matrix3d sagnac;
  sagnac << std::cos(angle), std::sin(angle), 0.0,
    -std::sin(angle), std::cos(angle), 0.0,
    0.0, 0.0, 1.0;
  m.satellite_ecef = sagnac * position;
  m.satellite_clock_s = clock;
  if (m.range_rate_mps) {
    const auto before = satellite_state(*eph, transmit_time - 0.5);
    const auto after = satellite_state(*eph, transmit_time + 0.5);
    m.satellite_velocity_ecef = sagnac * (after.first - before.first);
    m.satellite_clock_drift = after.second - before.second;
  }
  return true;
}
}  // namespace gnss_ins_sim
