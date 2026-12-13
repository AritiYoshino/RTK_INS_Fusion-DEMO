#pragma once

#include "gnss_ins_sim/gnss/gps.hpp"

namespace gnss_ins_sim
{
// Only the recording adapter knows about the optional second clock in legacy bags.
struct UrbanNavEpoch : GpsObservationEpoch
{
  std::optional<double> bag_time_s;
};

std::vector<GpsEphemeris> parse_gps_ephemerides(const std::string & json);
UrbanNavEpoch parse_gps_observations(const std::string & json, const GpsEphemerisMap & ephemerides);
}  // namespace gnss_ins_sim
