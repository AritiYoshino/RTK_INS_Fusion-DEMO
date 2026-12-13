#include "gnss_ins_sim/fusion/fusion_engine.hpp"

#include <stdexcept>
#include <utility>

namespace gnss_ins_sim
{
void FusionEngine::reset()
{
  sync_ = TimeSynchronizer(config_.timing);
  schedule_ = CorrectionSchedule(config_.enabled, config_.rate_hz);
  rover_tracker_ = {};
  base_grid_s_.reset();
  frame_.reset();
  filter_.reset();
  filter_time_ = 0.0;
  stats_ = {};
}

void FusionEngine::push_gnss(const GnssSample & fix)
{
  if (config_.mode != CouplingMode::loose) {throw std::logic_error("unexpected loose GNSS fix");}
  sync_.push_observation({fix.time, fix});
}

void FusionEngine::push_raw(double time, GpsObservationEpoch epoch)
{
  if (config_.mode != CouplingMode::tight) {throw std::logic_error("unexpected raw GNSS epoch");}
  sync_.push_observation({time, std::move(epoch)});
}

std::vector<FusionResult> FusionEngine::push_imu(const ImuReading & imu)
{
  sync_.push_imu(imu);
  return drain(false);
}

std::vector<FusionResult> FusionEngine::flush()
{
  return drain(true);
}

std::vector<FusionResult> FusionEngine::drain(bool flush)
{
  std::vector<FusionResult> results;
  while (auto interval = sync_.pop(flush)) {
    std::vector<Correction> corrections;
    for (auto & observation : interval->observations) {
      process(observation, interval->imu, corrections);
    }
    if (!filter_) {continue;}
    propagate(interval->imu, interval->imu.time);
    results.push_back({filter_time_, {filter_->position(), filter_->velocity(), filter_->attitude()},
      filter_->covariance(), std::move(corrections)});
  }
  return results;
}

void FusionEngine::propagate(const ImuReading & imu, double time)
{
  const double dt = time - filter_time_;
  if (dt <= 0.0) {return;}
  filter_->propagate(imu.angular_rate_frd * dt, imu.specific_force_frd * dt, dt);
  filter_time_ = time;
}

void FusionEngine::process(TimedObservation & observation, const ImuReading & imu,
                           std::vector<Correction> & corrections)
{
  auto * raw = std::get_if<GpsObservationEpoch>(&observation.measurement);
  // Track at the receiver rate, in timestamp order, even between correction slots.
  if (raw && config_.enabled && config_.model != TightMethod::code) {rover_tracker_.track(*raw);}
  if (!filter_) {
    initialize(observation);
    return;
  }
  const double time = observation.time;
  if (!schedule_.due(time, base_grid_s_)) {return;}
  if (raw && raw->measurements.size() < 2) {
    ++stats_.rejected;
    return;
  }
  propagate(imu, time);
  const Eigen::Vector3d before = filter_->position();
  TightUpdateCounts used;
  if (raw) {
    CarrierOptions options;
    options.method = config_.model;
    if (base_position_) {
      options.base_ecef = *base_position_;
      options.base = matching_base(base_, raw->gps_time_s);
      options.allow_fix = config_.allow_fix;
    }
    used = filter_->update_gnss_tight(raw->measurements, frame().origin_ecef(),
                                      frame().ecef_to_ned(), options);
    if (!used) {
      ++stats_.rejected;
      return;
    }
  } else {
    const auto & fix = std::get<GnssSample>(observation.measurement);
    filter_->update_gnss(frame().to_ned(fix.latitude, fix.longitude, fix.height),
                         fix.sigma_lat_lon_height);
  }
  ++stats_.corrections;
  corrections.push_back({time, schedule_.mark(time), (filter_->position() - before).head<2>().norm(), used});
}
}  // namespace gnss_ins_sim
