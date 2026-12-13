#include "gnss_ins_sim/gnss/gps.hpp"
#include "gnss_ins_sim/fusion/fusion_engine.hpp"
#include "gnss_ins_sim/navigation/geodesy.hpp"
#include "gnss_ins_sim/navigation/gnss_ins_estimator.hpp"

#include <gtest/gtest.h>

#include <array>
#include <limits>
#include <tuple>

namespace gnss_ins_sim
{
namespace
{
using Eigen::Vector3d;
constexpr double kC = 299792458.0;
const Vector3d kReceiver(6378137.0, 0.0, 0.0);
const Vector3d kReceiverVelocity(0.0, 1.25, 0.65);
const Eigen::Matrix3d kNed = ecef_to_ned_rotation(0.0, 0.0);

GpsObservationEpoch make_epoch()
{
  const std::array<Vector3d, 7> directions{{
    {1, 2, 0}, {1, -2, 0}, {1, 0, 2}, {1, 0, -2}, {1, 0, 0}, {2, 1, 1}, {2, -1, -1}}};
  GpsObservationEpoch epoch;
  for (const auto & direction : directions) {
    auto & m = epoch.measurements.emplace_back();
    m.satellite = "G0" + std::to_string(epoch.measurements.size());
    m.signal = "1C";
    const Vector3d los = direction.normalized();
    m.satellite_ecef = kReceiver + 22000000.0 * los;
    m.satellite_velocity_ecef = Vector3d(800.0, -1000.0, 500.0);
    m.satellite_clock_s = 1e-5 * direction.y();
    m.satellite_clock_drift = 1e-10 * direction.z();
    // Receiver clock bias of 1200 m, drift of 15 m/s.
    m.pseudorange_m = 22000000.0 + 1200.0 - kC * m.satellite_clock_s;
    m.range_rate_mps = los.dot(m.satellite_velocity_ecef - kReceiverVelocity) + 15.0 -
      kC * m.satellite_clock_drift;
  }
  return epoch;
}

GnssInsEstimator make_filter(const Vector3d & position = Vector3d::Zero())
{
  return GnssInsEstimator(position, Vector3d::Zero(), Eigen::Quaterniond::Identity(),
    Vector3d::Zero(), 0.02, 0.002, 0.0002, 0.00002);
}

TEST(GpsTight, InitializesPositionAndVelocityDespiteOneBadCode)
{
  auto epoch = make_epoch();
  epoch.measurements[0].pseudorange_m += 72.0;
  double clock = 0.0;
  const auto position = solve_gps_code_position(epoch, kReceiver + Vector3d(250, -750, 100), &clock);
  ASSERT_TRUE(position);
  EXPECT_LT((*position - kReceiver).norm(), 1e-4);
  EXPECT_NEAR(clock, 1200.0, 1e-4);
  const auto velocity = solve_gps_velocity(epoch, *position);
  ASSERT_TRUE(velocity);
  EXPECT_LT((*velocity - kReceiverVelocity).norm(), 1e-6);
}

TEST(GpsTight, ScreensCodeAndDopplerIndependently)
{
  auto epoch = make_epoch();
  epoch.measurements[0].pseudorange_m += 72.0;
  auto filter = make_filter();
  const auto used = filter.update_gnss_tight(epoch.measurements, kReceiver, kNed);
  EXPECT_EQ(used.pseudoranges, 6u);
  EXPECT_EQ(used.dopplers, 7u);
  EXPECT_LT(filter.position().norm(), 1e-6);
  EXPECT_LT((filter.velocity() - kNed * kReceiverVelocity).norm(), 0.05);
  EXPECT_TRUE(filter.covariance().isApprox(filter.covariance().transpose()));
}

TEST(GpsTight, TwoSatellitesConstrainOneAxisButCannotInitialize)
{
  auto epoch = make_epoch();
  epoch.measurements.resize(2);
  EXPECT_FALSE(solve_gps_code_position(epoch, kReceiver));
  EXPECT_FALSE(solve_gps_velocity(epoch, kReceiver));
  auto filter = make_filter();
  const auto used = filter.update_gnss_tight(epoch.measurements, kReceiver, kNed);
  EXPECT_EQ(used.pseudoranges, 2u);
  EXPECT_EQ(used.dopplers, 2u);
  EXPECT_NEAR(filter.velocity().y(), kReceiverVelocity.y(), 0.05);
  EXPECT_NEAR(filter.velocity().x(), 0.0, 1e-9);
  epoch.measurements.resize(1);
  const Matrix15d before = filter.covariance();
  EXPECT_FALSE(filter.update_gnss_tight(epoch.measurements, kReceiver, kNed));
  EXPECT_EQ(before, filter.covariance());
}

TEST(GpsTight, MissingDopplerStillAllowsCodeUpdates)
{
  auto epoch = make_epoch();
  for (auto & m : epoch.measurements) {m.range_rate_mps.reset();}
  EXPECT_FALSE(solve_gps_velocity(epoch, kReceiver));
  auto filter = make_filter(Vector3d(0.0, 2.0, 0.0));
  const auto used = filter.update_gnss_tight(epoch.measurements, kReceiver, kNed);
  EXPECT_EQ(used.pseudoranges, 7u);
  EXPECT_EQ(used.dopplers, 0u);
  EXPECT_LT(filter.position().norm(), 2.0);
  EXPECT_TRUE(filter.velocity().isZero());
}

TEST(GpsTight, RejectsInvalidAndDegenerateMeasurements)
{
  auto epoch = make_epoch();
  const auto first = epoch.measurements.front();
  epoch.measurements.assign(5, first);
  EXPECT_FALSE(solve_gps_code_position(epoch, kReceiver));
  EXPECT_FALSE(solve_gps_velocity(epoch, kReceiver));
  auto m = first;
  m.cn0_dbhz = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(gps_observable(m, kReceiver));
  m.cn0_dbhz = 12.0;
  EXPECT_FALSE(gps_observable(m, kReceiver));
  m = first;
  m.range_rate_mps = std::numeric_limits<double>::infinity();
  const auto obs = gps_observable(m, kReceiver);
  ASSERT_TRUE(obs);
  EXPECT_FALSE(obs->projected_velocity_mps);
}

TEST(GpsCarrier, ArcRestartsOnSlipEvenBetweenRateLimitedUpdates)
{
  GpsPhaseTracker tracker;
  auto epoch = make_epoch();
  epoch.measurements.resize(1);
  auto & m = epoch.measurements[0];
  m.phase_m = 22000000.0;
  m.range_rate_mps = 0.0;
  m.geometry_free_m = 3.0;
  epoch.gps_time_s = 100.0;
  tracker.track(epoch);
  const auto first = m.phase_arc;
  epoch.gps_time_s += 0.1;
  tracker.track(epoch);
  EXPECT_EQ(m.phase_arc, first);
  *m.phase_m += kGpsL1Wavelength;
  epoch.gps_time_s += 0.1;
  tracker.track(epoch);
  EXPECT_NE(m.phase_arc, first);
  const auto second = m.phase_arc;
  *m.geometry_free_m += 0.2;
  epoch.gps_time_s += 0.1;
  tracker.track(epoch);
  EXPECT_NE(m.phase_arc, second);
  const auto third = m.phase_arc;
  epoch.gps_time_s += 5.0;
  tracker.track(epoch);
  EXPECT_NE(m.phase_arc, third);
}

TEST(GpsCarrier, MatchesBaseWithinFiveMillisecondsOnly)
{
  GpsBaseEpochs base;
  EXPECT_FALSE(matching_base(base, 100.0));
  base.emplace(100.0, make_epoch());
  EXPECT_TRUE(matching_base(base, 100.003));
  EXPECT_TRUE(matching_base(base, 99.997));
  EXPECT_FALSE(matching_base(base, 100.1));
  EXPECT_FALSE(estimate_static_base(base, kReceiver));
  for (int i = 1; i < 15; ++i) {base.emplace(100.0 + i, make_epoch());}
  const auto xyz = estimate_static_base(base, kReceiver + Vector3d(50, 100, 250));
  ASSERT_TRUE(xyz);
  EXPECT_LT((*xyz - kReceiver).norm(), 1e-4);
}

TEST(GpsCarrier, TdcpConstrainsDisplacementAndExcludesNewArc)
{
  auto epoch = make_epoch();
  for (auto & m : epoch.measurements) {
    m.range_rate_mps.reset();
    m.phase_m = m.pseudorange_m + 25.0;
    m.phase_arc = 1;
  }
  auto filter = make_filter();
  CarrierOptions options;
  options.method = TightMethod::tdcp;
  auto update = [&]() {return filter.update_gnss_tight(epoch.measurements, kReceiver, kNed, options);};
  EXPECT_EQ(update().phases, 0u);
  filter.propagate(Vector3d::Zero(), Vector3d(0, 0, -9.80665), 1.0);
  epoch.measurements[0].phase_arc = 2;
  *epoch.measurements[0].phase_m += 200.0;
  for (auto & m : epoch.measurements) {
    *m.phase_m += (kReceiver - m.satellite_ecef).normalized().y() + 125.0;
  }
  EXPECT_EQ(update().phases, 6u);
  EXPECT_NEAR(filter.velocity().y(), 1.0, 0.03);
  EXPECT_TRUE(filter.covariance().isApprox(filter.covariance().transpose()));
}

TEST(GpsCarrier, DoubleDifferencesCancelClocksAndFallBackWithoutBase)
{
  auto rover = make_epoch();
  auto base = rover;
  CarrierOptions options;
  options.method = TightMethod::rtk;
  options.base_ecef = kReceiver + Vector3d(0, 1000, 0);
  options.base = &base;
  for (std::size_t i = 0; i < rover.measurements.size(); ++i) {
    auto & m = rover.measurements[i];
    auto & b = base.measurements[i];
    m.range_rate_mps.reset();
    m.phase_m = m.pseudorange_m + kGpsL1Wavelength * (i + 2);
    b.pseudorange_m = (options.base_ecef - b.satellite_ecef).norm() - kC * b.satellite_clock_s - 980.0;
    b.phase_m = b.pseudorange_m + kGpsL1Wavelength * (i * 3);
  }
  auto filter = make_filter();
  auto update = [&]() {return filter.update_gnss_tight(rover.measurements, kReceiver, kNed, options);};
  const auto first = update();
  EXPECT_TRUE(first.differential);
  EXPECT_EQ(first.phases, 7u);
  EXPECT_FALSE(first.fixed);
  filter.propagate(Vector3d::Zero(), Vector3d(0, 0, -9.80665), 1.0);
  for (auto & m : rover.measurements) {
    *m.phase_m += 500.0 + (kReceiver - m.satellite_ecef).normalized().y();
  }
  EXPECT_TRUE(update().differential);
  EXPECT_NEAR(filter.velocity().y(), 1.0, 0.03);
  options.base = nullptr;
  const auto fallback = update();
  EXPECT_FALSE(fallback.differential);
  EXPECT_EQ(fallback.phases, 0u);
  EXPECT_EQ(fallback.pseudoranges, 7u);
  EXPECT_TRUE(filter.covariance().allFinite());
}

TEST(GpsCarrier, SuppressesLargeBaseCodeResidualBeforeHardRejection)
{
  const auto rover = make_epoch();
  auto base = rover;
  CarrierOptions options;
  options.method = TightMethod::rtk;
  options.base_ecef = kReceiver;
  options.base = &base;
  auto displacement = [&](double error) {
    base.measurements.front().pseudorange_m = rover.measurements.front().pseudorange_m + error;
    auto filter = make_filter();
    const auto used = filter.update_gnss_tight(rover.measurements, kReceiver, kNed, options);
    EXPECT_TRUE(used.differential);
    EXPECT_EQ(used.pseudoranges, rover.measurements.size());
    return filter.position().norm();
  };
  const double small = displacement(2.0);
  EXPECT_GT(small, 0.0);
  EXPECT_LT(displacement(7.0), 0.5 * small);
}

TEST(GpsCarrier, IntegerSearchRejectsTiesAndRequiresLockHistory)
{
  std::vector<CarrierRow> tracks(5);
  for (auto & row : tracks) {row.sigma = 0.02; row.locks = 10;}
  Eigen::MatrixXd p = Eigen::MatrixXd::Identity(20, 20) * 0.0004;
  Eigen::VectorXd dx = Eigen::VectorXd::Zero(20);
  Eigen::VectorXd prior(5);
  prior << 12.0, -2.5, 3.0, 4.0, -9.0;
  prior *= kGpsL1Wavelength;
  double ratio;
  EXPECT_FALSE(try_fix_ambiguities(tracks, prior, p, dx, ratio));
  EXPECT_NEAR(ratio, 1.0, 1e-6);
  EXPECT_TRUE(dx.isZero());
  prior[1] = -2.98 * kGpsL1Wavelength;
  tracks[2].locks = 1;
  EXPECT_FALSE(try_fix_ambiguities(tracks, prior, p, dx, ratio));
  tracks[2].locks = 10;
  ASSERT_TRUE(try_fix_ambiguities(tracks, prior, p, dx, ratio));
  EXPECT_GT(ratio, 3.0);
  const Eigen::VectorXd result = (prior + dx.tail(5)) / kGpsL1Wavelength;
  EXPECT_NEAR(result[0] - result[1], 15.0, 1e-8);
}

TEST(TightFusion, IndependentSelector)
{
  EXPECT_THROW(tight_fusion_method_from_id(-1), std::invalid_argument);
  EXPECT_THROW(tight_fusion_method_from_id(10), std::invalid_argument);
  const char * names[] = {"ESKF", "IEKF", "Robust-EKF", "Adaptive-EKF", "UKF", "CKF", "STKF",
    "Robust-Adaptive-EKF", "InEKF", "FGO"};
  for (int i = 0; i <= 9; ++i) {
    EXPECT_STREQ(tight_fusion_method_name(tight_fusion_method_from_id(i)), names[i]);
  }
}

GpsObservationEpoch static_epoch()
{
  auto epoch = make_epoch();
  for (auto & m : epoch.measurements) {
    *m.range_rate_mps += (m.satellite_ecef - kReceiver).normalized().dot(kReceiverVelocity);
    m.phase_m = m.pseudorange_m + 0.5 * m.satellite_clock_s * kC;
    m.phase_arc = 1;
  }
  return epoch;
}

TEST(FusionEngineTight, MatchesBaseInGpsTimeAndDoesNotChargeRejectedEpoch)
{
  FusionConfig config;
  config.mode = CouplingMode::tight;
  config.model = TightMethod::rtk;
  config.initial_position_ecef = kReceiver;
  config.surveyed_base_ecef = kReceiver;
  config.timing.reorder_window_s = 0.0;
  config.rate_hz = 1.0;
  auto base = static_epoch();
  base.gps_time_s = 1002.0;
  FusionEngine engine(config, {{1002.0, base}});
  auto feed = [&](double time, GpsObservationEpoch epoch) {
      epoch.gps_time_s = 1000.0 + time;
      engine.push_raw(time, std::move(epoch));
      return engine.push_imu({time, Vector3d::Zero(), {0, 0, -9.80665}});
    };
  EXPECT_TRUE(feed(0.0, {}).empty());
  EXPECT_EQ(engine.statistics().initialization_failures, 1u);
  EXPECT_TRUE(feed(1.0, static_epoch()).at(0).corrections.empty());
  auto paired = feed(2.0, static_epoch()).at(0).corrections.at(0);
  EXPECT_TRUE(paired.used.differential);
  EXPECT_GT(paired.used.rtk_phases, 0u);
  EXPECT_FALSE(paired.used.fixed);
  EXPECT_TRUE(feed(3.0, {}).at(0).corrections.empty());
  auto unpaired = feed(4.0, static_epoch()).at(0).corrections.at(0);
  EXPECT_FALSE(unpaired.used.differential);
  EXPECT_DOUBLE_EQ(unpaired.interval, 2.0);
  EXPECT_EQ(engine.statistics().rejected, 1u);
  EXPECT_EQ(engine.statistics().corrections, 2u);
}

TEST(FusionEngineTight, TracksSlipsOnSkippedEpochsWhenRtkFallsBackToTdcp)
{
  FusionConfig config;
  config.mode = CouplingMode::tight;
  config.model = TightMethod::rtk_tdcp;
  config.initial_position_ecef = kReceiver;
  config.timing.reorder_window_s = 0.0;
  config.rate_hz = 1.0;
  FusionEngine engine(config);
  auto feed = [&](double t, bool slip = false) {
      auto epoch = static_epoch();
      epoch.gps_time_s = 1000 + t;
      for (auto & m : epoch.measurements) {
        m.range_rate_mps.reset();
        if (slip) {m.phase_m.reset();}
      }
      engine.push_raw(t, std::move(epoch));
      return engine.push_imu({t, Vector3d::Zero(), {0, 0, -9.80665}}).at(0);
    };
  feed(0);
  EXPECT_EQ(feed(1).corrections.at(0).used.tdcp_phases, 0u);
  EXPECT_GT(feed(2).corrections.at(0).used.tdcp_phases, 0u);
  EXPECT_TRUE(feed(2.5, true).corrections.empty());
  EXPECT_EQ(feed(3).corrections.at(0).used.tdcp_phases, 0u);
  EXPECT_GT(feed(4).corrections.at(0).used.tdcp_phases, 0u);
}

GnssInsEstimator make_tight_filter(TightFusionMethod algorithm, const Vector3d & error,
                                  const Vector3d & lever = Vector3d::Zero())
{
  return GnssInsEstimator(error - lever, Vector3d::Zero(), Eigen::Quaterniond::Identity(),
    lever, 0.02, 0.002, 0.0002, 0.00002, FusionMethod::kComplementary, algorithm);
}

class TightCombination : public testing::TestWithParam<std::tuple<int, int>> {};

TEST_P(TightCombination, JointUpdateAcrossGapsSlipsAndWindowBoundary)
{
  const auto [model, algorithm] = GetParam();
  CarrierOptions options;
  options.method = static_cast<TightMethod>(model);
  options.base_ecef = kReceiver;
  auto rover = static_epoch();
  auto base = rover;
  const Vector3d lever(1.2, 0.4, 0.15);
  auto filter = make_tight_filter(tight_fusion_method_from_id(algorithm), {0.4, -0.5, 0.2}, lever);
  for (int i = 0; i < 10; ++i) {
    SCOPED_TRACE(i);
    options.base = i == 2 || i == 6 ? nullptr : &base;
    if (i == 4) {
      rover.measurements[0].phase_arc++;
      *rover.measurements[0].phase_m += 15.0;
    }
    if (i == 7) {for (auto & m : base.measurements) {m.phase_m.reset();}}
    if (i == 8) {
      base = static_epoch();
      for (auto & m : base.measurements) {m.phase_arc++;}
    }
    for (auto & m : rover.measurements) {*m.phase_m += 125.0;}
    filter.propagate(Vector3d::Zero(), Vector3d(0, 0, -9.80665 * 0.2), 0.2);
    const auto before = filter.covariance();
    ASSERT_FALSE(filter.update_gnss_tight({}, kReceiver, kNed, options));
    EXPECT_EQ(before, filter.covariance());
    const auto used = filter.update_gnss_tight(rover.measurements, kReceiver, kNed, options);
    ASSERT_TRUE(used);
    EXPECT_EQ(used.differential, model >= 2 && options.base);
    EXPECT_EQ(used.rtk_phases, used.differential && i != 7 ? 7u : 0u);
    const bool tdcp = (model == 1 || model == 3) && i > 0;
    EXPECT_EQ(used.tdcp_phases, tdcp ? (i == 4 ? 6u : 7u) : 0u);
    EXPECT_EQ(used.phases, used.rtk_phases + used.tdcp_phases);
    EXPECT_EQ(used.window_size, algorithm == 9 ? std::min(5, i + 1) : 0);
    if (i == 0 && (algorithm == 1 || algorithm == 9)) {EXPECT_GT(used.iterations, 1);}
    EXPECT_FALSE(used.fixed);
    EXPECT_TRUE(filter.position().allFinite());
    EXPECT_TRUE(filter.velocity().allFinite());
    EXPECT_NEAR(filter.attitude().norm(), 1.0, 1e-10);
    EXPECT_TRUE(filter.covariance().isApprox(filter.covariance().transpose()));
    EXPECT_EQ(filter.covariance().llt().info(), Eigen::Success);
  }
  EXPECT_LT((filter.position() + filter.attitude() * lever).norm(), 0.65);
}

INSTANTIATE_TEST_SUITE_P(AllModelsAndAlgorithms, TightCombination,
  testing::Combine(testing::Range(0, 4), testing::Range(0, 10)));

TEST(TightFusion, ChangesMeasurementAndProcessWeighting)
{
  auto epoch = static_epoch();
  for (auto & m : epoch.measurements) {m.sigma_m = 1.0; m.range_rate_mps.reset();}
  epoch.measurements[4].pseudorange_m += 5.0;
  auto displacement = [&](TightFusionMethod method) {
    auto filter = make_tight_filter(method, Vector3d::Zero());
    const auto used = filter.update_gnss_tight(epoch.measurements, kReceiver, kNed);
    EXPECT_EQ(used.pseudoranges, 7u);
    return filter.position().norm();
  };
  const double nominal = displacement(TightFusionMethod::eskf);
  EXPECT_LT(displacement(TightFusionMethod::robust), nominal);
  EXPECT_NE(displacement(TightFusionMethod::adaptive), nominal);
  EXPECT_NE(displacement(TightFusionMethod::robust_adaptive), displacement(TightFusionMethod::adaptive));
  auto maneuver = [&](TightFusionMethod method) {
    auto filter = make_tight_filter(method, {4, 4, 0});
    EXPECT_TRUE(filter.update_gnss_tight(epoch.measurements, kReceiver, kNed));
    return filter.covariance().trace();
  };
  EXPECT_GT(maneuver(TightFusionMethod::stkf), maneuver(TightFusionMethod::eskf));
}

TEST(TightFusion, SigmaMotionAndInvariantErrorsAreNotEkfAliases)
{
  auto propagate = [](TightFusionMethod method) {
    auto filter = make_tight_filter(method, Vector3d::Zero());
    filter.propagate(Vector3d(0.01, 0.02, -0.04), Vector3d(0.4, 0.01, -1), 0.1);
    return std::make_pair(filter.velocity(), filter.covariance());
  };
  const auto eskf = propagate(TightFusionMethod::eskf);
  const auto ukf = propagate(TightFusionMethod::ukf);
  const auto ckf = propagate(TightFusionMethod::ckf);
  EXPECT_GT((ukf.first - eskf.first).norm(), 1e-5);
  EXPECT_GT((ckf.first - ukf.first).norm(), 1e-8);
  EXPECT_FALSE(eskf.second.isApprox(propagate(TightFusionMethod::inekf).second));
}

TEST(TightFusion, StrongTrackingDoesNotFadeUnobservedBiases)
{
  auto filter = make_tight_filter(TightFusionMethod::stkf, {4, 4, 0});
  const Matrix15d initial = filter.covariance();
  auto epoch = static_epoch();
  for (auto & m : epoch.measurements) {
    m.sigma_m = 1.0;
    m.range_rate_mps.reset();
  }
  // Without a motion step there is no coupling to biases. Even a long run
  // of conflicting code observations must not inflate their uncertainty.
  for (int i = 0; i < 50; ++i) {
    for (auto & m : epoch.measurements) {
      const double east = i % 2 == 0 ? 4.0 : -4.0;
      m.pseudorange_m = (kReceiver + Vector3d(0, east, 0) - m.satellite_ecef).norm() +
        1200.0 - kC * m.satellite_clock_s;
    }
    ASSERT_TRUE(filter.update_gnss_tight(epoch.measurements, kReceiver, kNed));
  }
  EXPECT_TRUE(filter.covariance().bottomRightCorner(6, 6).isApprox(initial.bottomRightCorner(6, 6)));
}

TEST(TightFusion, JointPhaseNoiseIsNotTwoIndependentRoverSamples)
{
  auto rover = static_epoch();
  for (auto & m : rover.measurements) {m.range_rate_mps.reset();}
  const auto base = rover;
  auto east_variance = [&](TightMethod method) {
    auto filter = make_filter();
    CarrierOptions options{method, &base, kReceiver, false};
    EXPECT_TRUE(filter.update_gnss_tight(rover.measurements, kReceiver, kNed, options));
    filter.propagate(Vector3d::Zero(), Vector3d(0, 0, -9.80665), 1.0);
    const auto used = filter.update_gnss_tight(rover.measurements, kReceiver, kNed, options);
    EXPECT_EQ(used.tdcp_phases, 7u);
    EXPECT_EQ(used.rtk_phases, uses_rtk(method) ? 7u : 0u);
    return filter.covariance()(4, 4);
  };
  // The two rover samples already constrain displacement via TDCP. Adding
  // the same samples in DD with noisy base data cannot halve its variance.
  const double tdcp = east_variance(TightMethod::tdcp);
  const double joint = east_variance(TightMethod::rtk_tdcp);
  EXPECT_GT(joint, 0.9 * tdcp);
  EXPECT_LE(joint, tdcp);
}

TEST(TightFusion, GraphMarginalizesWithoutReusingMeasurements)
{
  auto epoch = static_epoch();
  auto graph = make_tight_filter(TightFusionMethod::fgo, Vector3d::Zero());
  auto iterated = make_tight_filter(TightFusionMethod::iekf, Vector3d::Zero());
  CarrierOptions options;
  options.method = TightMethod::rtk_tdcp;
  options.base_ecef = kReceiver;
  for (int i = 0; i < 14; ++i) {
    options.base = i % 3 == 0 ? &epoch : nullptr;
    for (auto * filter : {&graph, &iterated}) {
      filter->propagate(Vector3d::Zero(), Vector3d(0, 0, -0.980665), 0.1);
      ASSERT_TRUE(filter->update_gnss_tight(epoch.measurements, kReceiver, kNed, options));
    }
    // At zero innovation the linearized joint posterior and the sequential
    // posterior coincide, even after marginalization and dimension changes.
    EXPECT_TRUE(graph.covariance().isApprox(iterated.covariance(), 1e-6));
  }
}

TEST(GpsCarrier, IntegerConstraintsDoNotMistakeTdcpForAmbiguities)
{
  std::vector<CarrierRow> tracks(5);
  for (auto & row : tracks) {row.sigma = 0.02; row.locks = 10;}
  Eigen::MatrixXd p = Eigen::MatrixXd::Identity(30, 30);
  p.block(15, 15, 5, 5) *= 0.0004;
  Eigen::VectorXd dx = Eigen::VectorXd::Zero(30);
  Eigen::VectorXd prior(5);
  prior << 12.0, -2.98, 3.0, 4.0, -9.0;
  prior *= kGpsL1Wavelength;
  double ratio;
  ASSERT_TRUE(try_fix_ambiguities(tracks, prior, p, dx, ratio));
  EXPECT_FALSE(dx.segment(15, 5).isZero());
  EXPECT_TRUE(dx.tail(10).isZero());
  EXPECT_TRUE(p.bottomRightCorner(10, 10).isIdentity());
}

TEST(CorrectionSchedule, LimitsSuccessfulCorrectionsByMeasurementTime)
{
  CorrectionSchedule limit(true, 0.2);
  limit.mark(0.0);
  EXPECT_FALSE(limit.due(4.9));
  EXPECT_TRUE(limit.due(5.0));
  EXPECT_TRUE(limit.due(5.1));  // Epoch 5 was rejected, so it consumed no slot.
  EXPECT_FALSE(limit.due(5.1, 0.0));
  EXPECT_TRUE(limit.due(6.002, 0.0));
  EXPECT_DOUBLE_EQ(limit.mark(6.0), 6.0);
  EXPECT_FALSE(limit.due(10.999));
  EXPECT_TRUE(limit.due(11.0));
  EXPECT_TRUE(CorrectionSchedule(true, 0.0).due(0.001));
  EXPECT_FALSE(CorrectionSchedule(false, 0.0).due(99.0));
  EXPECT_THROW(CorrectionSchedule(true, -1.0), std::invalid_argument);
  EXPECT_THROW(CorrectionSchedule(true, std::numeric_limits<double>::quiet_NaN()), std::invalid_argument);
}
}  // namespace
}  // namespace gnss_ins_sim
