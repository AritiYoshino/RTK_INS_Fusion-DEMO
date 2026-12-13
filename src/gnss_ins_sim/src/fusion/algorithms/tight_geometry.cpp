#include "tight_internal.hpp"
#include "propagation_internal.hpp"
#include "gnss_ins_sim/navigation/math.hpp"

#include <cmath>

namespace gnss_ins_sim::tight
{
namespace
{
Matrix3d exp_so3(const Vector3d & a)
{
  const double t = a.norm();
  if (t < 1e-12) {return Matrix3d::Identity() + skew(a);}
  return Eigen::AngleAxisd(t, a / t).toRotationMatrix();
}

Matrix3d left_jacobian(const Vector3d & a)
{
  const Matrix3d k = skew(a);
  const double t = a.norm();
  if (t < 1e-5) {return Matrix3d::Identity() + 0.5 * k + k * k / 6.0;}
  return Matrix3d::Identity() + ((1.0 - std::cos(t)) / (t * t)) * k +
    ((t - std::sin(t)) / (t * t * t)) * k * k;
}

// Map the left-invariant error (body translation and velocity) to the
// estimator's public NED covariance basis. Attitude and biases are body errors.
Matrix15d to_ned(const Matrix3d & rotation)
{
  Matrix15d t = Matrix15d::Identity();
  t.block<3, 3>(kPosition, kPosition) = rotation;
  t.block<3, 3>(kVelocity, kVelocity) = rotation;
  return t;
}
}  // namespace

VectorXd Observations::predict(const VectorXd & x, MatrixXd * jacobian) const
{
  const Vector3d phi = x.segment<3>(kAttitude);
  const Matrix3d updated = rotation * exp_so3(phi);
  const Vector3d spin = (omega - x.segment<3>(kGyroBias)).cross(lever);
  const Vector3d dp = x.head<3>() + (updated - rotation) * lever;
  const Vector3d dv = x.segment<3>(kVelocity) + updated * spin - rotation * omega.cross(lever);
  using Derivative = Eigen::Matrix<double, 3, kInsDim>;
  Derivative position, velocity;
  if (jacobian) {
    *jacobian = h;
    const Matrix3d jr = left_jacobian(-phi);
    position.setZero();
    position.leftCols<3>().setIdentity();
    position.middleCols<3>(kAttitude) = -updated * skew(lever) * jr;
    velocity.setZero();
    velocity.middleCols<3>(kVelocity).setIdentity();
    velocity.middleCols<3>(kAttitude) = -updated * skew(spin) * jr;
    velocity.middleCols<3>(kGyroBias) = updated * skew(lever);
  }
  // Ambiguities, the previous clone and this epoch's phase noise are linear.
  const Index extra = x.size() - kInsDim;
  VectorXd result = h.rightCols(extra) * x.tail(extra);
  for (Index i = 0; i < result.size(); ++i) {
    const auto & d = differences[i];
    if (jacobian) {jacobian->row(i).head<kInsDim>().setZero();}
    auto project = [&](const Geometry & g, double sign) {
      const Vector3d delta = g.receiver_minus_satellite + dp;
      const double range = delta.norm();
      const Vector3d los = delta / range;
      if (d.rate) {
        const Vector3d relative = g.relative_velocity + dv;
        result[i] += sign * (los.dot(relative) - g.receiver_minus_satellite.normalized().dot(g.relative_velocity));
        if (jacobian) {
          const Vector3d gradient = (relative - los * los.dot(relative)) / range;
          jacobian->row(i).head<kInsDim>() += sign * (los.transpose() * velocity + gradient.transpose() * position);
        }
      } else {
        // Difference of squared ranges avoids subtracting two ~20,000 km norms.
        result[i] += sign * dp.dot(delta + g.receiver_minus_satellite) /
          (range + g.receiver_minus_satellite.norm());
        if (jacobian) {jacobian->row(i).head<kInsDim>() += sign * los.transpose() * position;}
      }
    };
    project(geometry[d.satellite], 1.0);
    project(geometry[d.reference], -1.0);
  }
  return result;
}

Matrix15d invariant_transition(const Matrix3d & before, const Matrix3d & after,
                               const Vector3d & angle, const Vector3d & velocity, double dt)
{
  // Left-invariant SE_2(3) error: X_true = X_hat Exp(xi). In body axes the
  // gravity terms cancel. Bias errors are additive, in the same FRD frame.
  Matrix15d a = Matrix15d::Zero();
  for (int i : {kPosition, kVelocity, kAttitude}) {a.block<3, 3>(i, i) = -skew(angle);}
  a.block<3, 3>(kPosition, kVelocity) = dt * Matrix3d::Identity();
  a.block<3, 3>(kVelocity, kAttitude) = -skew(velocity);
  a.block<3, 3>(kVelocity, kAccelBias) = -dt * Matrix3d::Identity();
  a.block<3, 3>(kAttitude, kGyroBias) = -dt * Matrix3d::Identity();
  const Matrix15d phi = Matrix15d::Identity() + a + 0.5 * a * a;
  return to_ned(after) * phi * to_ned(before).transpose();
}

void invariant_retract(const Matrix3d & rotation, Solution & solution)
{
  // The linear solve can be performed in NED (H_body = H_ned T). Apply the
  // exact group exponential, then transport the posterior to the new tangent.
  const Matrix15d t = to_ned(rotation);
  const ErrorState15d xi = t.transpose() * solution.dx.head<kInsDim>();
  const Vector3d phi = xi.segment<3>(kAttitude);
  const Matrix3d j = rotation * left_jacobian(phi);
  solution.dx.head<3>() = j * xi.head<3>();
  solution.dx.segment<3>(kVelocity) = j * xi.segment<3>(kVelocity);

  Matrix15d ad = Matrix15d::Zero();
  for (int i : {kPosition, kVelocity, kAttitude}) {ad.block<3, 3>(i, i) = skew(phi);}
  ad.block<3, 3>(kPosition, kAttitude) = skew(xi.head<3>());
  ad.block<3, 3>(kVelocity, kAttitude) = skew(xi.segment<3>(kVelocity));
  // Right Jacobian of SE_2(3), sum (-ad)^k / (k+1)!.
  Matrix15d jr = Matrix15d::Identity(), term = Matrix15d::Identity();
  for (int k = 1; k <= 12; ++k) {
    term = -term * ad / (k + 1.0);
    jr += term;
    if (term.squaredNorm() < 1e-28) {break;}
  }
  MatrixXd reset = MatrixXd::Identity(solution.dx.size(), solution.dx.size());
  reset.topLeftCorner<kInsDim, kInsDim>() = to_ned(rotation * exp_so3(phi)) * jr * t.transpose();
  auto & p = solution.covariance;
  p = reset * p * reset.transpose();
  p = (0.5 * (p + p.transpose())).eval();
}
}  // namespace gnss_ins_sim::tight
