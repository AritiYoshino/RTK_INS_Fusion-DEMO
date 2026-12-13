#include "gnss_ins_sim/fusion/fusion_engine.hpp"

#include <gtest/gtest.h>

#include <limits>

namespace gnss_ins_sim
{
namespace
{
using Eigen::Vector3d;

ImuReading imu(double t)
{
  return {t, Vector3d::Zero(), {1.0, 0.0, -9.80665}};
}

GnssSample fix(double t, double latitude = 30.0)
{
  return {t, latitude, 10.0, 0.0, Vector3d::Ones()};
}

FusionConfig offline()
{
  FusionConfig config;
  config.timing.reorder_window_s = 0.0;
  config.rate_hz = 0.0;
  return config;
}

// Same measured trajectory, different ROS delivery order. A 200 ms delay must
// not move a 1.5 s correction to a different state or alter its covariance.
TEST(FusionEngine, OrdersByMeasurementTimeAndFlushesTailOnce)
{
  auto run = [](bool delayed) {
      auto config = offline();
      config.timing.reorder_window_s = 0.25;
      FusionEngine engine(config);
      engine.push_gnss(fix(1.0));
      std::size_t count = 0;
      for (int i = 0; i <= 50; ++i) {
        if (i == (delayed ? 36 : 25)) {engine.push_gnss(fix(1.5, 30.000027));}
        for (const auto & result : engine.push_imu(imu(1.0 + i * 0.02))) {
          if (!result.corrections.empty()) {
            EXPECT_DOUBLE_EQ(result.time, 1.5);
            EXPECT_DOUBLE_EQ(result.corrections.front().time, 1.5);
          }
          ++count;
        }
      }
      const auto tail = engine.flush();
      EXPECT_EQ(count + tail.size(), 51u);
      EXPECT_TRUE(engine.flush().empty());
      EXPECT_EQ(engine.statistics().corrections, 1u);
      return tail.at(tail.size() - 1);
    };
  const auto a = run(false);
  const auto b = run(true);
  EXPECT_DOUBLE_EQ(a.time, 2.0);
  EXPECT_TRUE(a.state.position_ned.isApprox(b.state.position_ned));
  EXPECT_TRUE(a.covariance.isApprox(b.covariance));
}

TEST(FusionEngine, SplitsImuIntervalsAndOrdersMultipleFixes)
{
  auto run = [](bool split) {
      FusionEngine engine(offline());
      engine.push_gnss(fix(0.0));
      engine.push_imu(imu(0.0));
      engine.push_gnss(fix(0.08, 30.000004));
      engine.push_gnss(fix(0.03, 30.000003));
      if (split) {
        engine.push_imu(imu(0.03));
        engine.push_imu(imu(0.08));
      }
      auto result = engine.push_imu(imu(0.1)).at(0);
      EXPECT_EQ(engine.statistics().corrections, 2u);
      if (!split) {
        EXPECT_DOUBLE_EQ(result.corrections.at(0).time, 0.03);
        EXPECT_DOUBLE_EQ(result.corrections.at(1).time, 0.08);
      }
      return result;
    };
  const auto one = run(false);
  const auto many = run(true);
  EXPECT_TRUE(one.state.position_ned.isApprox(many.state.position_ned));
  EXPECT_TRUE(one.covariance.isApprox(many.covariance));
}

TEST(FusionEngine, RejectsStaleDuplicatesAndInvalidSamplesAndCanRestart)
{
  FusionEngine engine(offline());
  engine.push_gnss(fix(0));
  engine.push_gnss(fix(0));
  engine.push_imu(imu(0));
  engine.push_imu(imu(0.3));
  engine.push_gnss(fix(0.1));
  engine.push_imu(imu(0.2));
  engine.push_imu(imu(std::numeric_limits<double>::infinity()));
  engine.push_gnss(fix(0.4, std::numeric_limits<double>::quiet_NaN()));
  EXPECT_EQ(engine.timing_statistics().late, 2u);
  EXPECT_EQ(engine.timing_statistics().duplicates, 1u);
  EXPECT_EQ(engine.timing_statistics().invalid, 2u);
  EXPECT_EQ(engine.timing_statistics().gaps, 1u);
  EXPECT_EQ(engine.statistics().corrections, 0u);
  engine.reset();
  EXPECT_FALSE(engine.initialized());
  EXPECT_EQ(engine.timing_statistics().late, 0u);
  engine.push_gnss(fix(0.0));
  EXPECT_EQ(engine.push_imu(imu(0.0)).size(), 1u);
}

TEST(FusionEngine, BoundsBothBuffersAndSortsImu)
{
  auto config = offline();
  config.timing.capacity = 2;
  config.timing.reorder_window_s = 1.0;
  FusionEngine engine(config);
  engine.push_gnss(fix(0));
  engine.push_gnss(fix(3));
  engine.push_gnss(fix(2));
  engine.push_imu(imu(0.2));
  engine.push_imu(imu(0.1));
  EXPECT_DOUBLE_EQ(engine.push_imu(imu(0.3)).at(0).time, 0.1);
  EXPECT_EQ(engine.timing_statistics().overflow, 2u);
  auto results = engine.flush();
  ASSERT_EQ(results.size(), 2u);
  EXPECT_DOUBLE_EQ(results.back().time, 0.3);
  EXPECT_EQ(engine.statistics().corrections, 0u);
}

TEST(FusionEngine, InitializationOnlyKeepsPropagating)
{
  auto config = offline();
  config.enabled = false;
  FusionEngine engine(config);
  engine.push_gnss(fix(0));
  engine.push_imu(imu(0));
  engine.push_gnss(fix(0.5, 31.0));
  const auto result = engine.push_imu(imu(1.0)).at(0);
  EXPECT_NEAR(result.state.position_ned.x(), 0.5, 1e-12);
  EXPECT_EQ(engine.statistics().corrections, 0u);
}

TEST(FusionEngine, RejectsInvalidConfig)
{
  auto config = offline();
  config.timing.reorder_window_s = -1.0;
  EXPECT_THROW(FusionEngine{config}, std::invalid_argument);
  config = offline();
  config.gyro_noise = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(FusionEngine{config}, std::invalid_argument);
  config = offline();
  config.mode = CouplingMode::tight;
  config.model = TightMethod::rtk;
  config.initial_position_ecef = {6378137, 0, 0};
  config.allow_fix = true;
  EXPECT_THROW(FusionEngine{config}, std::invalid_argument);
}

class LooseMethod : public testing::TestWithParam<int> {};

TEST_P(LooseMethod, PropagatesAndUpdates)
{
  auto config = offline();
  config.loose_method = fusion_method_from_id(GetParam());
  config.rate_hz = 1.0;
  FusionEngine engine(config);
  engine.push_gnss(fix(0.0));
  engine.push_imu(imu(0.0));
  engine.push_gnss(fix(0.5));
  engine.push_gnss(fix(1.0));
  auto result = engine.push_imu(imu(1.0)).at(0);
  ASSERT_EQ(result.corrections.size(), 1u);
  EXPECT_DOUBLE_EQ(result.corrections.at(0).interval, 1.0);
  EXPECT_LT(result.state.position_ned.x(), 0.5);
  EXPECT_TRUE(result.covariance.isApprox(result.covariance.transpose()));
  EXPECT_EQ(result.covariance.llt().info(), Eigen::Success);
}
INSTANTIATE_TEST_SUITE_P(All, LooseMethod, testing::Range(0, 7));
}  // namespace
}  // namespace gnss_ins_sim
