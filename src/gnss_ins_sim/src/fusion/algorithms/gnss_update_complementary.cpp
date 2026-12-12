#include "gnss_ins_sim/fusion/algorithms/gnss_update_strategy.hpp"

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
    correction.segment<3>(0) = alpha * residual;

    // Use the same position-only blend in a Joseph covariance update, keeping
    // position uncertainty consistent with the correction applied above.
    detail_h_.setZero();
    detail_h_.block<3, 3>(0, 0).setIdentity();
    Eigen::Matrix<double, 15, 3> k = Eigen::Matrix<double, 15, 3>::Zero();
    k.block<3, 3>(0, 0) = alpha * Eigen::Matrix3d::Identity();
    Eigen::Matrix3d r = sigma.cwiseMax(Eigen::Vector3d::Constant(1e-3))
      .array().square().matrix().asDiagonal();
    const Matrix15d a = Matrix15d::Identity() - k * detail_h_;
    covariance = a * covariance * a.transpose() + k * r * k.transpose();
    covariance = 0.5 * (covariance + covariance.transpose());
    return correction;
  }
  const char * name() const override {return "complementary";}
private:
  double time_constant_s_;
  Eigen::Matrix<double, 3, 15> detail_h_;
};
}
std::unique_ptr<GnssUpdateStrategy> make_complementary_update() {
  return std::make_unique<ComplementaryUpdate>(2.0);
}
}  // namespace gnss_ins_sim
