#include "gnss_ins_sim/adapters/urbannav.hpp"

#include <gtest/gtest.h>

namespace gnss_ins_sim
{
namespace
{
constexpr double kC = 299792458.0;
GpsEphemeris make_ephemeris()
{
  GpsEphemeris eph;
  eph.satellite = "G13";
  eph.week = 2000;
  eph.toe = 1000.0;
  eph.toc_gps_s = 1209601000.0;
  eph.sqrt_a = 5153.79;
  eph.inclination0 = 0.94;
  return eph;
}

TEST(GpsTight, ResolvesConflictingOrbitsWithSameToeInEitherOrder)
{
  const auto prior = make_ephemeris();
  auto good = prior;
  good.toc_gps_s += 60.0;
  good.toe += 60.0;
  good.mean_anomaly += 0.0001458 * 60.0;
  good.iode = 66.0;
  auto bad = good;
  bad.iode = 87.0;
  bad.mean_anomaly += 0.5;
  for (bool good_first : {false, true}) {
    GpsEphemerisMap cache;
    cache_gps_ephemeris(cache, prior);
    cache_gps_ephemeris(cache, good_first ? good : bad);
    cache_gps_ephemeris(cache, good_first ? bad : good);
    ASSERT_EQ(cache.at("G13").size(), 2u);
    EXPECT_EQ(cache.at("G13").back().iode, good.iode);
  }
}

TEST(GpsTight, UsesMatchingL1SignalAndAbsoluteGpsWeek)
{
  const std::string json = R"({"gps_time":1209601000.0,"bag_time":12.5,
    "satellites":[{"sv":"G13","observations":{"C1W":{"value":22000000},
    "D1C":{"value":10},"D1W":{"value":-50},"S1W":{"value":41}}}]})";
  auto eph = make_ephemeris();
  const auto epoch = parse_gps_observations(json, {{"G13", {eph}}});
  ASSERT_EQ(epoch.measurements.size(), 1u);
  EXPECT_EQ(epoch.bag_time_s, 12.5);
  const auto & m = epoch.measurements.front();
  ASSERT_TRUE(m.range_rate_mps);
  EXPECT_NEAR(*m.range_rate_mps, 50.0 * kC / 1575.42e6, 1e-9);
  EXPECT_EQ(m.cn0_dbhz, 41.0);
  EXPECT_TRUE(m.satellite_velocity_ecef.allFinite());
  --eph.week;
  EXPECT_TRUE(parse_gps_observations(json, {{"G13", {eph}}}).measurements.empty());
}

TEST(GpsCarrier, RejectsLostLockAndHalfCyclesButKeepsCode)
{
  const GpsEphemerisMap cache{{"G13", {make_ephemeris()}}};
  for (int lli : {0, 1, 2, 3, 4}) {
    const std::string json = R"({"gps_time":1209601000.0,"satellites":[{"sv":"G13",
      "observations":{"C1C":{"value":22000000},"L1C":{"value":123456789,"lli":")" +
      std::to_string(lli) + R"("},"L2W":{"value":95000000}}}]})";
    const auto epoch = parse_gps_observations(json, cache);
    ASSERT_EQ(epoch.measurements.size(), 1u);
    const auto & m = epoch.measurements.front();
    EXPECT_EQ(m.phase_m.has_value(), (lli & 3) == 0);
    if (m.phase_m) {
      EXPECT_NEAR(*m.phase_m, 123456789 * kGpsL1Wavelength, 1e-6);
      EXPECT_TRUE(m.geometry_free_m);
    }
  }
}

}  // namespace
}  // namespace gnss_ins_sim
