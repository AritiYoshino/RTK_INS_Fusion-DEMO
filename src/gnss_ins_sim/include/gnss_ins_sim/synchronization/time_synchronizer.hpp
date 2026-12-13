#pragma once

#include "gnss_ins_sim/common/types.hpp"
#include "gnss_ins_sim/gnss/gps.hpp"

#include <cstddef>
#include <map>
#include <optional>
#include <variant>
#include <vector>

namespace gnss_ins_sim
{
// Interval-ending rates, not the angle and velocity increments in an IMU file.
struct ImuReading
{
  double time;
  Eigen::Vector3d angular_rate_frd;
  Eigen::Vector3d specific_force_frd;
};

struct TimingConfig
{
  double reorder_window_s = 0.25;
  std::size_t capacity = 4096;
  double gap_warning_s = 0.1;
};

struct TimingStatistics
{
  std::size_t late = 0;
  std::size_t duplicates = 0;
  std::size_t invalid = 0;
  std::size_t overflow = 0;
  std::size_t gaps = 0;
};

using Observation = std::variant<GnssSample, GpsObservationEpoch>;
struct TimedObservation
{
  double time;  // IMU clock, distinct from GPS time used for base matching
  Observation measurement;
};

struct ImuInterval
{
  ImuReading imu;
  std::vector<TimedObservation> observations;
};

// Only the IMU clock advances the watermark. Never extrapolate to a future fix,
// nor apply a late correction to a state which has already been published.
class TimeSynchronizer
{
public:
  explicit TimeSynchronizer(TimingConfig config);
  void push_imu(const ImuReading & sample);
  void push_observation(TimedObservation sample);
  std::optional<ImuInterval> pop(bool flush);
  const TimingStatistics & statistics() const {return stats_;}

private:
  bool accepts(double time);
  TimingConfig config_;
  TimingStatistics stats_;
  std::optional<double> committed_;
  std::map<double, ImuReading> imu_;
  std::map<double, Observation> observations_;
};
}  // namespace gnss_ins_sim
