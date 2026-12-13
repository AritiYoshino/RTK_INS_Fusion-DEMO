#include "gnss_ins_sim/fusion/algorithms/gnss_update_strategy.hpp"

#include <Eigen/Eigenvalues>
#include <cmath>
#include <vector>

namespace gnss_ins_sim
{
namespace
{
class SigmaPointUpdate final : public GnssUpdateStrategy
{
public:
  explicit SigmaPointUpdate(bool cubature) : cubature_(cubature) {}

  ErrorState15d update(const InsState & state, const Eigen::Vector3d & lever,
                       const Eigen::Vector3d & measurement, const Eigen::Vector3d & sigma,
                       Matrix15d & covariance, Eigen::Vector3d & residual, double) override
  {
    constexpr int n = kInsDim;
    Eigen::SelfAdjointEigenSolver<Matrix15d> solver(0.5 * (covariance + covariance.transpose()));
    Matrix15d root = solver.eigenvectors() * solver.eigenvalues().cwiseMax(1e-12).cwiseSqrt().asDiagonal();
    const int count = cubature_ ? 2 * n : 2 * n + 1;
    const double spread = std::sqrt(static_cast<double>(n));
    std::vector<ErrorState15d> points;
    std::vector<double> mean_weights;
    std::vector<double> covariance_weights;
    points.reserve(count);
    mean_weights.reserve(count);
    covariance_weights.reserve(count);
    if (!cubature_) {
      points.push_back(ErrorState15d::Zero());
      mean_weights.push_back(0.0);
      covariance_weights.push_back(2.0);
    }
    for (int i = 0; i < n; ++i) {
      const ErrorState15d delta = spread * root.col(i);
      points.push_back(delta);
      points.push_back(-delta);
      const double weight = 1.0 / (2.0 * n);
      mean_weights.push_back(weight);
      mean_weights.push_back(weight);
      covariance_weights.push_back(weight);
      covariance_weights.push_back(weight);
    }

    std::vector<Eigen::Vector3d> measurements;
    measurements.reserve(points.size());
    Eigen::Vector3d predicted = Eigen::Vector3d::Zero();
    for (std::size_t i = 0; i < points.size(); ++i) {
      InsState perturbed = state;
      perturbed.position_ned += points[i].segment<3>(kPosition);
      const Eigen::Vector3d angle = points[i].segment<3>(kAttitude);
      if (angle.norm() > 1e-15) {
        perturbed.q_ned_frd = (perturbed.q_ned_frd * Eigen::Quaterniond(
          Eigen::AngleAxisd(angle.norm(), angle.normalized()))).normalized();
      }
      measurements.push_back(perturbed.position_ned + perturbed.q_ned_frd * lever);
      predicted += mean_weights[i] * measurements.back();
    }
    residual = measurement - predicted;
    Eigen::Matrix3d innovation = Eigen::Matrix3d::Zero();
    Eigen::Matrix<double, kInsDim, 3> cross = Eigen::Matrix<double, kInsDim, 3>::Zero();
    for (std::size_t i = 0; i < points.size(); ++i) {
      const Eigen::Vector3d dy = measurements[i] - predicted;
      innovation.noalias() += covariance_weights[i] * dy * dy.transpose();
      cross.noalias() += covariance_weights[i] * points[i] * dy.transpose();
    }
    innovation.diagonal().array() += sigma.cwiseMax(Eigen::Vector3d::Constant(1e-3)).array().square();
    const Eigen::Matrix<double, kInsDim, 3> k = innovation.ldlt().solve(cross.transpose()).transpose();
    const ErrorState15d correction = k * residual;
    covariance -= k * innovation * k.transpose();
    covariance = (0.5 * (covariance + covariance.transpose())).eval();
    return correction;
  }
  const char * name() const override {return cubature_ ? "CKF GNSS update" : "UKF GNSS update";}
private:
  bool cubature_;
};
}
std::unique_ptr<GnssUpdateStrategy> make_ukf_update() {return std::make_unique<SigmaPointUpdate>(false);}
std::unique_ptr<GnssUpdateStrategy> make_ckf_update() {return std::make_unique<SigmaPointUpdate>(true);}
}  // namespace gnss_ins_sim
