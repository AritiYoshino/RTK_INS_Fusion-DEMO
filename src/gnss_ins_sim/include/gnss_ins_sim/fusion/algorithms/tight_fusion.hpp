#pragma once

#include "gnss_ins_sim/fusion/algorithms/eskf_core.hpp"
#include "gnss_ins_sim/fusion/gps_carrier.hpp"
#include "gnss_ins_sim/navigation/ins_mechanization.hpp"

#include <memory>

namespace gnss_ins_sim
{
// Independent of the loose-coupled FusionMethod numbering.
enum class TightFusionMethod
{
  eskf = 0, iekf, robust, adaptive, ukf, ckf, stkf, robust_adaptive, inekf, fgo
};

TightFusionMethod tight_fusion_method_from_id(int id);
const char * tight_fusion_method_name(TightFusionMethod method);

struct TightUpdateCounts
{
  std::size_t pseudoranges = 0;
  std::size_t dopplers = 0;
  std::size_t phases = 0;
  bool differential = false;
  bool fixed = false;
  double ratio = 0.0;
  std::size_t rtk_phases = 0;
  std::size_t tdcp_phases = 0;
  int iterations = 0;
  std::size_t window_size = 0;

  explicit operator bool() const {return pseudoranges != 0 || dopplers != 0 || phases != 0;}
};

namespace tight {struct Backend;}

class TightFusion
{
public:
  explicit TightFusion(TightFusionMethod method);
  ~TightFusion();
  void transport(const Matrix15d & transition);
  TightUpdateCounts update(InsMechanization & ins, GnssInsEskf & eskf,
                            const Eigen::Vector3d & lever, const Eigen::Vector3d & angular_rate,
                            const std::vector<GpsRangeMeasurement> & measurements,
                            const Eigen::Vector3d & origin_ecef, const Eigen::Matrix3d & ecef_to_ned,
                            const CarrierOptions & options);

private:
  CarrierState carrier_;
  std::unique_ptr<tight::Backend> backend_;
};
}  // namespace gnss_ins_sim
