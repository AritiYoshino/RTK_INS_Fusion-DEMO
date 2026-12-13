#pragma once

#include <memory>
#include <string>

namespace gnss_ins_sim
{
enum class FusionMethod
{
  kEkf = 0,
  kIekf = 1,
  kRobustAdaptiveEkf = 2,
  kComplementary = 3,
  kUkf = 4,
  kCkf = 5,
  kStkf = 6
};

FusionMethod fusion_method_from_id(int id);
const char * fusion_method_name(FusionMethod method);
FusionMethod fusion_method_from_name(const std::string & name);
}  // namespace gnss_ins_sim
