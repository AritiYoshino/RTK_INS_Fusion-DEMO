#include "gnss_ins_sim/fusion/algorithms/gnss_update_strategy.hpp"
#include "gnss_update_common.hpp"

namespace gnss_ins_sim
{
namespace
{
class IekfUpdate final : public GnssUpdateStrategy
{
public:
  ErrorState15d update(const InsState & state, const Eigen::Vector3d & lever,
                       const Eigen::Vector3d & measurement, const Eigen::Vector3d & sigma,
                       Matrix15d & covariance, Eigen::Vector3d & residual, double) override
  {
    const Matrix15d prior = covariance;
    const Eigen::Matrix3d r = detail::measurement_covariance(sigma);
    ErrorState15d total = ErrorState15d::Zero();
    detail::Matrix315d h = detail::Matrix315d::Zero();
    detail::Gain153d k;
    for (int iteration = 0; iteration < 5; ++iteration) {
      InsState iterated = state;
      iterated.position_ned += total.segment<3>(kPosition);
      const Eigen::Vector3d angle = total.segment<3>(kAttitude);
      if (angle.norm() > 1e-15) {
        iterated.q_ned_frd = (iterated.q_ned_frd * Eigen::Quaterniond(
          Eigen::AngleAxisd(angle.norm(), angle.normalized()))).normalized();
      }
      Eigen::Vector3d iterated_residual;
      detail::linearize_gnss(iterated, lever, measurement, h, iterated_residual);
      k = detail::gain(prior, h, r);
      const ErrorState15d next = k * (iterated_residual + h * total);
      residual = iterated_residual;
      if ((next - total).norm() < 1e-7) {
        total = next;
        break;
      }
      total = next;
    }
    detail::joseph_update(covariance, h, r, k);
    return total;
  }
  const char * name() const override {return "IEKF";}
};
}
std::unique_ptr<GnssUpdateStrategy> make_iekf_update() {return std::make_unique<IekfUpdate>();}
}  // namespace gnss_ins_sim
