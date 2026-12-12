#pragma once

#include <string>
#include <vector>

#include "gnss_ins_sim/common/types.hpp"

namespace gnss_ins_sim
{
std::vector<ImuSample> read_imu(const std::string & path);
std::vector<GnssSample> read_gnss(const std::string & path);
std::vector<TruthSample> read_truth(const std::string & path);
}  // namespace gnss_ins_sim
