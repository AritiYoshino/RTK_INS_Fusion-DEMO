#include "gnss_ins_sim/fusion/algorithms/gnss_update_strategy.hpp"
#include "gnss_update_common.hpp"

namespace gnss_ins_sim
{
namespace
{
class ComplementaryUpdate final : public GnssUpdateStrategy
{
public:
  explicit ComplementaryUpdate(double time_constant_s) : time_constant_s_(time_constant_s) {}

  ErrorState15d update(const InsState & state, const Eigen::Vector3d & lever,
                       const Eigen::Vector3d & measurement, const Eigen::Vector3d & sigma,
                       Matrix15d & covariance, Eigen::Vector3d & residual,
                       double elapsed_s) override
  {
    residual = measurement - (state.position_ned + state.q_ned_frd * lever);
    const double alpha = elapsed_s > 0.0 ?
      elapsed_s / (time_constant_s_ + elapsed_s) : 0.0;
    ErrorState15d correction = ErrorState15d::Zero();
    correction.segment<3>(kPosition) = alpha * residual;

    // Use the same position-only blend in a Joseph covariance update, keeping
    // position uncertainty consistent with the correction applied above.
    detail::Matrix315d h = detail::Matrix315d::Zero();
    h.leftCols<3>().setIdentity();
    detail::Gain153d k = detail::Gain153d::Zero();
    k.topRows<3>() = alpha * Eigen::Matrix3d::Identity();
    detail::joseph_update(covariance, h, detail::measurement_covariance(sigma), k);
    return correction;
  }
  const char * name() const override {return "complementary";}
private:
  double time_constant_s_;
};
}
std::unique_ptr<GnssUpdateStrategy> make_complementary_update() {
  return std::make_unique<ComplementaryUpdate>(2.0);
}
}  // namespace gnss_ins_sim
