#include "gnss_ins_sim/fusion/algorithms/gnss_update_strategy.hpp"

#include <stdexcept>

namespace gnss_ins_sim
{
std::unique_ptr<GnssUpdateStrategy> make_ekf_update();
std::unique_ptr<GnssUpdateStrategy> make_iekf_update();
std::unique_ptr<GnssUpdateStrategy> make_robust_adaptive_update();
std::unique_ptr<GnssUpdateStrategy> make_complementary_update();
std::unique_ptr<GnssUpdateStrategy> make_ukf_update();
std::unique_ptr<GnssUpdateStrategy> make_ckf_update();
std::unique_ptr<GnssUpdateStrategy> make_stkf_update();

std::unique_ptr<GnssUpdateStrategy> make_gnss_update_strategy(FusionMethod method)
{
  switch (method) {
    case FusionMethod::kEkf: return make_ekf_update();
    case FusionMethod::kIekf: return make_iekf_update();
    case FusionMethod::kRobustAdaptiveEkf: return make_robust_adaptive_update();
    case FusionMethod::kComplementary: return make_complementary_update();
    case FusionMethod::kUkf: return make_ukf_update();
    case FusionMethod::kCkf: return make_ckf_update();
    case FusionMethod::kStkf: return make_stkf_update();
  }
  throw std::invalid_argument("no GNSS update strategy for selected method");
}
}  // namespace gnss_ins_sim
