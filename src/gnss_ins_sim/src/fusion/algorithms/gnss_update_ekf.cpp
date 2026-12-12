#include "gnss_ins_sim/fusion/algorithms/gnss_update_strategy.hpp"
#include "gnss_update_common.hpp"

namespace gnss_ins_sim
{
namespace
{
class EkfUpdate final : public GnssUpdateStrategy
{
public:
  ErrorState15d update(const InsState & state, const Eigen::Vector3d & lever,
                       const Eigen::Vector3d & measurement, const Eigen::Vector3d & sigma,
                       Matrix15d & covariance, Eigen::Vector3d & residual, double) override
  {
    detail::Matrix315d h;
    detail::linearize_gnss(state, lever, measurement, h, residual);
    const Eigen::Matrix3d r = detail::measurement_covariance(sigma);
    const auto k = detail::gain(covariance, h, r);
    const ErrorState15d correction = k * residual;
    detail::joseph_update(covariance, h, r, k);
    return correction;
  }
  const char * name() const override {return "EKF";}
};
}
std::unique_ptr<GnssUpdateStrategy> make_ekf_update() {return std::make_unique<EkfUpdate>();}
}  // namespace gnss_ins_sim
