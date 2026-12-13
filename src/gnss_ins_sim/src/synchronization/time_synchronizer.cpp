#include "gnss_ins_sim/synchronization/time_synchronizer.hpp"

#include <cmath>
#include <iterator>
#include <stdexcept>
#include <utility>

namespace gnss_ins_sim
{
TimeSynchronizer::TimeSynchronizer(TimingConfig config) : config_(config)
{
  if (!std::isfinite(config.reorder_window_s) || config.reorder_window_s < 0 ||
      !std::isfinite(config.gap_warning_s) || config.gap_warning_s <= 0 || !config.capacity) {
    throw std::invalid_argument("invalid IMU timing window, gap threshold or buffer capacity");
  }
}

bool TimeSynchronizer::accepts(double time)
{
  if (!std::isfinite(time) || time < 0) {
    ++stats_.invalid;
    return false;
  }
  if (committed_ && time <= *committed_) {
    ++stats_.late;
    return false;
  }
  return true;
}

void TimeSynchronizer::push_imu(const ImuReading & sample)
{
  if (!accepts(sample.time)) {return;}
  if (!sample.angular_rate_frd.allFinite() || !sample.specific_force_frd.allFinite()) {
    ++stats_.invalid;
    return;
  }
  if (!imu_.emplace(sample.time, sample).second) {++stats_.duplicates;}
}

void TimeSynchronizer::push_observation(TimedObservation sample)
{
  if (!accepts(sample.time)) {return;}
  if (auto * fix = std::get_if<GnssSample>(&sample.measurement)) {
    if (!(std::abs(fix->latitude) <= 90) || !(std::abs(fix->longitude) <= 180) ||
        !std::isfinite(fix->height) || !fix->sigma_lat_lon_height.allFinite() ||
        fix->sigma_lat_lon_height.minCoeff() <= 0) {
      ++stats_.invalid;
      return;
    }
  } else {
    const auto gps_time = std::get<GpsObservationEpoch>(sample.measurement).gps_time_s;
    if (!std::isfinite(gps_time) || gps_time < 0) {
      ++stats_.invalid;
      return;
    }
  }
  if (!observations_.try_emplace(sample.time, std::move(sample.measurement)).second) {
    ++stats_.duplicates;
  }
  if (observations_.size() > config_.capacity) {
    observations_.erase(std::prev(observations_.end()));  // keep the nearest observations
    ++stats_.overflow;
  }
}

std::optional<ImuInterval> TimeSynchronizer::pop(bool flush)
{
  if (imu_.empty()) {return {};}
  const auto first = imu_.begin();
  const double end = first->first;
  if (imu_.size() > config_.capacity) {
    ++stats_.overflow;  // release the oldest IMU early instead of losing its increment
  } else if (!flush && config_.reorder_window_s > 0 &&
             imu_.rbegin()->first - end <= config_.reorder_window_s) {
    return {};
  }
  ImuInterval interval{first->second, {}};
  imu_.erase(first);
  while (!observations_.empty() && observations_.begin()->first <= end) {
    auto it = observations_.begin();
    interval.observations.push_back({it->first, std::move(it->second)});
    observations_.erase(it);
  }
  if (committed_ && end - *committed_ > config_.gap_warning_s + 1e-9) {++stats_.gaps;}
  committed_ = end;
  return interval;
}
}  // namespace gnss_ins_sim
