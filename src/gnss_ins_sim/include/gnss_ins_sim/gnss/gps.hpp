#pragma once

#include <Eigen/Core>

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace gnss_ins_sim
{
inline constexpr double kBaseToleranceS = 0.005;
inline constexpr double kSpeedOfLight = 299792458.0;
inline constexpr double kGpsL1Wavelength = kSpeedOfLight / 1575.42e6;
inline constexpr double kGpsL2Wavelength = kSpeedOfLight / 1227.60e6;

struct GpsEphemeris
{
  std::string satellite;
  double toc_gps_s = 0.0;
  double af0 = 0.0;
  double af1 = 0.0;
  double af2 = 0.0;
  double iode = 0.0;
  double crs = 0.0;
  double delta_n = 0.0;
  double mean_anomaly = 0.0;
  double cuc = 0.0;
  double eccentricity = 0.0;
  double cus = 0.0;
  double sqrt_a = 0.0;
  double toe = 0.0;
  double cic = 0.0;
  double omega0 = 0.0;
  double cis = 0.0;
  double inclination0 = 0.0;
  double crc = 0.0;
  double argument_perigee = 0.0;
  double omega_dot = 0.0;
  double inclination_dot = 0.0;
  double tgd = 0.0;
  int week = 0;
};

struct GpsRangeMeasurement
{
  Eigen::Vector3d satellite_ecef = Eigen::Vector3d::Zero();
  double pseudorange_m = 0.0;
  double satellite_clock_s = 0.0;
  double sigma_m = 3.0;
  std::string satellite;
  double cn0_dbhz = 0.0;
  std::optional<double> range_rate_mps;
  Eigen::Vector3d satellite_velocity_ecef = Eigen::Vector3d::Zero();
  double satellite_clock_drift = 0.0;
  std::string signal;
  std::optional<double> phase_m;
  std::optional<double> geometry_free_m;
  std::string secondary_signal;
  std::uint64_t phase_arc = 0;
};

struct GpsObservationEpoch
{
  double gps_time_s = 0.0;
  std::vector<GpsRangeMeasurement> measurements;
};

using GpsEphemerisMap = std::map<std::string, std::vector<GpsEphemeris>>;
using GpsBaseEpochs = std::map<double, GpsObservationEpoch>;

// Track continuity at the native receiver rate. Only the arc identifier, never
// an intermediate position/velocity correction, crosses the fusion rate gate.
class GpsPhaseTracker
{
public:
  void track(GpsObservationEpoch & epoch);

private:
  std::map<std::string, GpsRangeMeasurement> previous_;
  double time_ = 0.0;
  std::uint64_t next_arc_ = 1;
};

const GpsObservationEpoch * matching_base(const GpsBaseEpochs & base, double gps_time_s);
std::optional<Eigen::Vector3d> estimate_static_base(
  const GpsBaseEpochs & epochs, const Eigen::Vector3d & seed);

// Clock terms are common to all satellites and are removed by differencing.
struct GpsObservable
{
  Eigen::Vector3d gradient_ecef;
  double code_residual_m;
  double code_sigma_m;
  std::optional<double> phase_residual_m;
  std::optional<double> projected_velocity_mps;
  double rate_sigma_mps;
};

std::optional<GpsObservable> gps_observable(
  const GpsRangeMeasurement & measurement, const Eigen::Vector3d & receiver_ecef);
// Populate satellite position, clock and (for Doppler) velocity at transmit time.
bool apply_ephemeris(const GpsEphemerisMap & cache, double gps_time_s,
                     GpsRangeMeasurement & measurement);
void cache_gps_ephemeris(GpsEphemerisMap & cache, const GpsEphemeris & eph);
std::optional<Eigen::Vector3d> solve_gps_code_position(
  const GpsObservationEpoch & epoch,
  const Eigen::Vector3d & initial_ecef,
  double * receiver_clock_m = nullptr);
std::optional<Eigen::Vector3d> solve_gps_velocity(
  const GpsObservationEpoch & epoch, const Eigen::Vector3d & receiver_ecef);
}  // namespace gnss_ins_sim
