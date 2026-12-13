#pragma once

#include "gnss_ins_sim/navigation/error_state.hpp"
#include "gnss_ins_sim/gnss/gps.hpp"

namespace gnss_ins_sim
{
enum class TightMethod {code = 0, tdcp = 1, rtk = 2, rtk_tdcp = 3};

inline bool uses_rtk(TightMethod method)
{
  return method == TightMethod::rtk || method == TightMethod::rtk_tdcp;
}

inline bool uses_tdcp(TightMethod method)
{
  return method == TightMethod::tdcp || method == TightMethod::rtk_tdcp;
}

struct CarrierOptions
{
  TightMethod method = TightMethod::code;
  const GpsObservationEpoch * base = nullptr;
  Eigen::Vector3d base_ecef = Eigen::Vector3d::Zero();
  bool allow_fix = false;
};

struct CarrierRow
{
  std::string satellite;
  std::uint64_t rover_arc;
  std::uint64_t base_arc;
  ErrorJacobian h;
  double phase;
  double sigma;
  int locks = 1;
  std::size_t geometry = 0;
  Eigen::Index rover_index = -1;
};

// Retained state order: single-difference ambiguities, previous rover phase
// residuals. Both blocks are correlated with the INS and with each other.
struct CarrierState
{
  std::vector<CarrierRow> ambiguities, previous;
  Eigen::VectorXd values;
  Eigen::MatrixXd cross, covariance;

  // Returns the previous state index for each surviving track (-1 for new arcs).
  std::vector<Eigen::Index> prepare(TightMethod mode, const std::vector<CarrierRow> & pairs,
                                    const std::vector<CarrierRow> & rover);
  Eigen::MatrixXd augmented(const Matrix15d & p, const std::vector<CarrierRow> & rover) const;
  // Returns the linear map from this epoch's errors to the retained carrier errors.
  Eigen::MatrixXd commit(const std::vector<CarrierRow> & rover, const Eigen::MatrixXd & posterior,
                         const Eigen::VectorXd & correction);
};

// Constrain integer *differences*, never the common receiver clock/phase datum.
bool try_fix_ambiguities(const std::vector<CarrierRow> & tracks,
                         const Eigen::VectorXd & prior_m, Eigen::MatrixXd & posterior,
                         Eigen::VectorXd & correction, double & ratio);
}  // namespace gnss_ins_sim
