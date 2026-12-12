#include "gnss_ins_sim/fusion/algorithms/gnss_update_strategy.hpp"
#include "gnss_update_common.hpp"

#include <algorithm>

namespace gnss_ins_sim
{
namespace
{
class StrongTrackingUpdate final : public GnssUpdateStrategy
{
public:
  ErrorState15d update(const InsState & state, const Eigen::Vector3d & lever,
                       const Eigen::Vector3d & measurement, const Eigen::Vector3d & sigma,
                       Matrix15d & covariance, Eigen::Vector3d & residual, double) override
  {
    detail::Matrix315d h;
    detail::linearize_gnss(state, lever, measurement, h, residual);
    const Eigen::Matrix3d r = detail::measurement_covariance(sigma);
    const Eigen::Matrix3d innovation = h * covariance * h.transpose() + r;
    const double nis = residual.dot(innovation.ldlt().solve(residual));
    // Fading-memory factor: inflate the prior when innovation energy exceeds
    // the expected three-dimensional measurement energy.
    const double fading = std::clamp(nis / 3.0, 1.0, 100.0);
    covariance *= fading;
    const auto k = detail::gain(covariance, h, r);
    const ErrorState15d correction = k * residual;
    detail::joseph_update(covariance, h, r, k);
    return correction;
  }
  const char * name() const override {return "STKF (strong-tracking EKF)";}
};
}
std::unique_ptr<GnssUpdateStrategy> make_stkf_update() {return std::make_unique<StrongTrackingUpdate>();}
}  // namespace gnss_ins_sim
