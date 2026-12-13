#pragma once

#include "gnss_ins_sim/fusion/algorithms/tight_fusion.hpp"

#include <array>
#include <deque>
#include <optional>

namespace gnss_ins_sim::tight
{
using Eigen::Index;
using Eigen::Matrix3d;
using Eigen::MatrixXd;
using Eigen::Vector3d;
using Eigen::VectorXd;

// Geometry and the selected reference satellites are frozen for the duration
// of a solve. Only the geometric prediction changes at a new linearization.
struct Geometry
{
  Vector3d receiver_minus_satellite;
  Vector3d relative_velocity;
};

struct Difference
{
  std::size_t satellite, reference;
  bool rate;
};

struct Observations
{
  Matrix3d rotation;
  Vector3d lever, omega;
  std::vector<Geometry> geometry;
  std::vector<Difference> differences;
  std::array<Index, 4> sizes{};  // code, Doppler, DD phase, TDCP
  MatrixXd h, r;
  VectorXd y;

  VectorXd predict(const VectorXd & x, MatrixXd * jacobian = nullptr) const;
};

// Carries a trial epoch through screening, solving and validation. Failed updates
// discard the trial, never changing the retained phase tracks or solver state.
struct PreparedEpoch
{
  Observations model;
  CarrierState carrier;
  std::vector<CarrierRow> rover;
  std::vector<Index> parents;
  MatrixXd prior;
  TightUpdateCounts counts;
};

std::optional<PreparedEpoch> build_observations(
  const InsState & state, const Matrix15d & covariance, const CarrierState & carrier,
  const Vector3d & lever, const Vector3d & omega,
  const std::vector<GpsRangeMeasurement> & measurements, const Vector3d & origin_ecef,
  const Matrix3d & ecef_to_ned, const CarrierOptions & options);

struct Solution
{
  VectorXd dx;
  MatrixXd covariance;
  int iterations = 1;
};

bool condition(const MatrixXd & prior, const MatrixXd & h, const MatrixXd & r,
               const VectorXd & residual, Solution & out);
bool kalman(TightFusionMethod method, const Observations & obs, const MatrixXd & prior,
            std::array<double, 4> & scales, Solution & out);
bool sigma_update(bool cubature, const Observations & obs, const MatrixXd & prior, Solution & out);
void invariant_retract(const Matrix3d & rotation, Solution & solution);

// The graph stores the joint Gaussian induced by the marginalized prior and
// linearized inertial/phase transitions, separately from all live GNSS factors.
struct Graph
{
  static constexpr std::size_t kWindow = 5;
  std::deque<Observations> factors;
  Matrix15d imu_transition = Matrix15d::Identity();
  MatrixXd carrier_map, last_posterior, covariance;
  VectorXd mean, point;

  bool solve(const Observations & obs, const MatrixXd & prior,
             const std::vector<Index> & parents, Solution & out);
};

struct Backend
{
  explicit Backend(TightFusionMethod method);
  bool solve(const PreparedEpoch & epoch, Solution & solution);
  TightFusionMethod method;
  std::array<double, 4> scales{{1.0, 1.0, 1.0, 1.0}};
  std::optional<Graph> graph;
};
}  // namespace gnss_ins_sim::tight
