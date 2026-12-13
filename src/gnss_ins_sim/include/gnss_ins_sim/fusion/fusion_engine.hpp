#pragma once

#include "gnss_ins_sim/fusion/correction_schedule.hpp"
#include "gnss_ins_sim/navigation/geodesy.hpp"
#include "gnss_ins_sim/navigation/gnss_ins_estimator.hpp"
#include "gnss_ins_sim/synchronization/time_synchronizer.hpp"

#include <memory>
#include <optional>
#include <vector>

namespace gnss_ins_sim
{
enum class CouplingMode {loose, tight};

struct FusionConfig
{
  CouplingMode mode = CouplingMode::loose;
  FusionMethod loose_method = FusionMethod::kEkf;
  TightFusionMethod tight_method = TightFusionMethod::eskf;
  TightMethod model = TightMethod::code;
  bool enabled = true;
  double rate_hz = 1.0;
  TimingConfig timing;
  Eigen::Vector3d lever_arm_frd = Eigen::Vector3d::Zero();
  Eigen::Vector3d initial_rpy_deg = Eigen::Vector3d::Zero();
  Eigen::Vector3d initial_velocity_ned = Eigen::Vector3d::Zero();
  Eigen::Vector3d initial_position_ecef = Eigen::Vector3d::Zero();  // required in tight mode
  std::optional<Eigen::Vector3d> surveyed_base_ecef;
  bool allow_fix = false;
  double accel_noise = 0.02;
  double gyro_noise = 0.002;
  double accel_bias_rw = 0.0002;
  double gyro_bias_rw = 0.00002;

  void validate() const;
};

struct Correction
{
  double time;
  double interval;
  double horizontal_step;
  TightUpdateCounts used;
};

struct FusionResult
{
  double time;
  InsState state;
  Matrix15d covariance;
  std::vector<Correction> corrections;
};

struct FusionStatistics
{
  std::size_t initialization_failures = 0;
  std::size_t corrections = 0;
  std::size_t rejected = 0;
};

// Single-owner, synchronous pipeline. Feed samples in their measurement clock.
// With zero buffering, enqueue GNSS up to and including t before the IMU at t.
class FusionEngine
{
public:
  explicit FusionEngine(FusionConfig config, GpsBaseEpochs base = {});
  void push_gnss(const GnssSample & fix);
  void push_raw(double time, GpsObservationEpoch epoch);
  std::vector<FusionResult> push_imu(const ImuReading & imu);
  std::vector<FusionResult> flush();
  void reset();

  bool initialized() const {return filter_ != nullptr;}
  const LocalNed & frame() const {return frame_.value();}
  const FusionStatistics & statistics() const {return stats_;}
  const TimingStatistics & timing_statistics() const {return sync_.statistics();}
  const std::optional<Eigen::Vector3d> & base_position() const {return base_position_;}

private:
  std::vector<FusionResult> drain(bool flush);
  void initialize(const TimedObservation & observation);
  void propagate(const ImuReading & imu, double time);
  void process(TimedObservation & observation, const ImuReading & imu,
               std::vector<Correction> & corrections);

  FusionConfig config_;
  GpsBaseEpochs base_;
  std::optional<Eigen::Vector3d> base_position_;
  TimeSynchronizer sync_;
  CorrectionSchedule schedule_;
  GpsPhaseTracker rover_tracker_;
  std::optional<double> base_grid_s_;
  std::optional<LocalNed> frame_;
  std::unique_ptr<GnssInsEstimator> filter_;
  double filter_time_ = 0.0;
  FusionStatistics stats_;
};
}  // namespace gnss_ins_sim
