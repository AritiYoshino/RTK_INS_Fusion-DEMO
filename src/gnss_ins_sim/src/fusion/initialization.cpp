#include "gnss_ins_sim/fusion/fusion_engine.hpp"

#include <cmath>
#include <stdexcept>
#include <utility>

namespace gnss_ins_sim
{
void FusionConfig::validate() const
{
  if (!lever_arm_frd.allFinite() || lever_arm_frd.norm() > 100 || !initial_rpy_deg.allFinite() ||
      !initial_velocity_ned.allFinite() || !initial_position_ecef.allFinite()) {
    throw std::invalid_argument("invalid lever arm or initial navigation state");
  }
  for (double noise : {accel_noise, gyro_noise, accel_bias_rw, gyro_bias_rw}) {
    if (!std::isfinite(noise) || noise < 0) {
      throw std::invalid_argument("IMU noise and random walks must be finite and non-negative");
    }
  }
  if (mode == CouplingMode::loose) {
    fusion_method_from_id(static_cast<int>(loose_method));
    return;
  }
  tight_fusion_method_from_id(static_cast<int>(tight_method));
  if (mode != CouplingMode::tight || model < TightMethod::code || model > TightMethod::rtk_tdcp) {
    throw std::invalid_argument("invalid coupling mode or tight_coupling_method");
  }
  if (initial_position_ecef.norm() < 6.2e6 || initial_position_ecef.norm() > 6.5e6) {
    throw std::invalid_argument("tight initialization requires an ECEF seed in metres");
  }
  if (surveyed_base_ecef && (!surveyed_base_ecef->allFinite() ||
      surveyed_base_ecef->norm() < 6.3e6 || surveyed_base_ecef->norm() > 6.4e6)) {
    throw std::invalid_argument("invalid ECEF base position in metres");
  }
  if (uses_rtk(model) && allow_fix && !surveyed_base_ecef) {
    throw std::invalid_argument("RTK FIX requires surveyed base_position_ecef_m");
  }
}

FusionEngine::FusionEngine(FusionConfig config, GpsBaseEpochs base)
: config_(std::move(config)), base_(std::move(base)), sync_(config_.timing),
  schedule_(config_.enabled, config_.rate_hz)
{
  config_.validate();
  if (config_.mode == CouplingMode::tight && config_.enabled && uses_rtk(config_.model)) {
    GpsPhaseTracker tracker;
    for (auto & entry : base_) {tracker.track(entry.second);}
    if (!base_.empty()) {
      base_position_ = config_.surveyed_base_ecef;
      if (!base_position_) {base_position_ = estimate_static_base(base_, config_.initial_position_ecef);}
    }
    if (!base_position_) {
      config_.model = uses_tdcp(config_.model) ? TightMethod::tdcp : TightMethod::code;
      base_.clear();
    }
  }
}

void FusionEngine::initialize(const TimedObservation & observation)
{
  Eigen::Vector3d velocity = config_.initial_velocity_ned;
  Eigen::Vector3d alignment = config_.initial_rpy_deg;
  if (auto * fix = std::get_if<GnssSample>(&observation.measurement)) {
    frame_.emplace(*fix);
  } else {
    const auto & epoch = std::get<GpsObservationEpoch>(observation.measurement);
    const auto position = solve_gps_code_position(epoch, config_.initial_position_ecef);
    if (!position) {
      ++stats_.initialization_failures;
      return;
    }
    const auto geo = ecef_to_geodetic(*position);
    frame_.emplace(GnssSample{observation.time, geo.latitude, geo.longitude, geo.height,
      Eigen::Vector3d::Constant(3.0)});
    velocity = frame().ecef_to_ned() * solve_gps_velocity(epoch, *position).value_or(Eigen::Vector3d::Zero());
    if (velocity.norm() < 0.5) {velocity.setZero();}
    if (velocity.head<2>().norm() > 2.0) {
      alignment.z() = std::atan2(velocity.y(), velocity.x()) * 180.0 / std::acos(-1.0);
    }
    if (base_position_) {
      base_grid_s_ = observation.time + (base_.begin()->first - epoch.gps_time_s);
    }
  }
  const auto attitude = attitude_from_rpy_deg(alignment);
  const bool tight = config_.mode == CouplingMode::tight && config_.enabled;
  filter_ = std::make_unique<GnssInsEstimator>(-(attitude * config_.lever_arm_frd), velocity,
    attitude, config_.lever_arm_frd, config_.accel_noise, config_.gyro_noise, config_.accel_bias_rw,
    config_.gyro_bias_rw, config_.loose_method, tight ? config_.tight_method : TightFusionMethod::eskf);
  filter_time_ = observation.time;
  schedule_.mark(filter_time_);
}
}  // namespace gnss_ins_sim
