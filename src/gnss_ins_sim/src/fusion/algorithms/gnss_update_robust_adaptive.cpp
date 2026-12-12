#include "gnss_ins_sim/fusion/algorithms/gnss_update_strategy.hpp"
#include "gnss_update_common.hpp"

#include <algorithm>

namespace gnss_ins_sim
{
namespace
{
class RobustAdaptiveUpdate final : public GnssUpdateStrategy
{
public:
  ErrorState15d update(const InsState & state, const Eigen::Vector3d & lever,
                       const Eigen::Vector3d & measurement, const Eigen::Vector3d & sigma,
                       Matrix15d & covariance, Eigen::Vector3d & residual, double) override
  {
    detail::Matrix315d h;
    detail::linearize_gnss(state, lever, measurement, h, residual);
    const Eigen::Matrix3d base_r = detail::measurement_covariance(sigma);
    const Eigen::Matrix3d innovation = h * covariance * h.transpose() + base_r * noise_scale_;
    const double nis = residual.dot(innovation.ldlt().solve(residual));
    // Three-dimensional 99% chi-square threshold. Large innovations inflate R,
    // while a bounded EWMA adapts to persistent under/over-estimation.
    const double robust_weight = std::clamp(11.345 / std::max(nis, 1e-9), 0.05, 1.0);
    const double target_scale = std::clamp(nis / 3.0, 0.25, 100.0);
    noise_scale_ = std::clamp(0.95 * noise_scale_ + 0.05 * target_scale, 0.25, 100.0);
    const Eigen::Matrix3d effective_r = base_r * noise_scale_ / robust_weight;
    const auto k = detail::gain(covariance, h, effective_r);
    const ErrorState15d correction = k * residual;
    detail::joseph_update(covariance, h, effective_r, k);
    return correction;
  }
  const char * name() const override {return "robust_adaptive_ekf";}
private:
  double noise_scale_ = 1.0;
};
}
std::unique_ptr<GnssUpdateStrategy> make_robust_adaptive_update() {return std::make_unique<RobustAdaptiveUpdate>();}
}  // namespace gnss_ins_sim
