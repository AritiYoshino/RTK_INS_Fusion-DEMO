#pragma once

#include "parameters.hpp"
#include "gnss_ins_sim/adapters/urbannav.hpp"

namespace gnss_ins_sim::ros
{
class UrbanNavSource
{
public:
  GpsBaseEpochs preload(const NodeConfig & config);
  void add_ephemeris(const std::string & json);
  void submit(const std::string & json, FusionEngine & engine);

private:
  GpsEphemerisMap ephemerides_;
  std::optional<double> gps_origin_s_;
};
}  // namespace gnss_ins_sim::ros
