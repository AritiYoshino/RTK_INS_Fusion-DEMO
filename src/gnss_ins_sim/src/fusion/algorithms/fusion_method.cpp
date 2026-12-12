#include "gnss_ins_sim/fusion/algorithms/fusion_method.hpp"

#include <stdexcept>

namespace gnss_ins_sim
{
FusionMethod fusion_method_from_id(int id)
{
  switch (id) {
    case 0: return FusionMethod::kEkf;
    case 1: return FusionMethod::kIekf;
    case 2: return FusionMethod::kRobustAdaptiveEkf;
    case 3: return FusionMethod::kComplementary;
    case 4: return FusionMethod::kUkf;
    case 5: return FusionMethod::kCkf;
    case 6: return FusionMethod::kStkf;
    default: throw std::invalid_argument("fusion_method must be in [0, 6]: 0=EKF, 1=IEKF, 2=robust/adaptive EKF, 3=complementary, 4=UKF, 5=CKF, 6=STKF");
  }
}

const char * fusion_method_name(FusionMethod method)
{
  switch (method) {
    case FusionMethod::kEkf: return "EKF";
    case FusionMethod::kIekf: return "IEKF";
    case FusionMethod::kRobustAdaptiveEkf: return "robust_adaptive_ekf";
    case FusionMethod::kComplementary: return "complementary";
    case FusionMethod::kUkf: return "UKF (sigma-point GNSS update)";
    case FusionMethod::kCkf: return "CKF (cubature GNSS update)";
    case FusionMethod::kStkf: return "STKF (strong-tracking EKF)";
  }
  throw std::invalid_argument("unknown fusion method");
}

FusionMethod fusion_method_from_name(const std::string & name)
{
  if (name == "EKF" || name == "ekf") {return FusionMethod::kEkf;}
  if (name == "IEKF" || name == "iekf") {return FusionMethod::kIekf;}
  if (name == "robust_adaptive_ekf" || name == "robust-adaptive-ekf") {
    return FusionMethod::kRobustAdaptiveEkf;
  }
  if (name == "complementary") {return FusionMethod::kComplementary;}
  if (name == "UKF" || name == "ukf") {return FusionMethod::kUkf;}
  if (name == "CKF" || name == "ckf") {return FusionMethod::kCkf;}
  if (name == "STKF" || name == "stkf") {return FusionMethod::kStkf;}
  throw std::invalid_argument("unknown fusion method name: " + name);
}
}  // namespace gnss_ins_sim
