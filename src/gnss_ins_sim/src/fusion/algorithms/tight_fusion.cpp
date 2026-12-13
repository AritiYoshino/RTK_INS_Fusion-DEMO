#include "tight_internal.hpp"

#include <stdexcept>
#include <utility>

namespace gnss_ins_sim
{
namespace
{
constexpr std::array<const char *, 10> kNames{
  "ESKF", "IEKF", "Robust-EKF", "Adaptive-EKF", "UKF", "CKF", "STKF",
  "Robust-Adaptive-EKF", "InEKF", "FGO"};
}  // namespace

TightFusionMethod tight_fusion_method_from_id(int id)
{
  if (id < 0 || id >= static_cast<int>(kNames.size())) {
    throw std::invalid_argument("tight_fusion_method must be an integer in [0, 9]");
  }
  return static_cast<TightFusionMethod>(id);
}

const char * tight_fusion_method_name(TightFusionMethod method)
{
  return kNames.at(static_cast<std::size_t>(method));
}

TightFusion::TightFusion(TightFusionMethod method)
: backend_(std::make_unique<tight::Backend>(method)) {}

TightFusion::~TightFusion() = default;

void TightFusion::transport(const Matrix15d & transition)
{
  if (carrier_.cross.cols()) {carrier_.cross = transition * carrier_.cross;}
  auto & graph = backend_->graph;
  if (graph && !graph->factors.empty()) {
    graph->imu_transition = transition * graph->imu_transition;
  }
}

TightUpdateCounts TightFusion::update(InsMechanization & ins, GnssInsEskf & eskf,
  const Eigen::Vector3d & lever, const Eigen::Vector3d & omega,
  const std::vector<GpsRangeMeasurement> & measurements, const Eigen::Vector3d & origin_ecef,
  const Eigen::Matrix3d & ecef_to_ned, const CarrierOptions & options)
{
  auto trial = tight::build_observations(ins.state(), eskf.covariance(), carrier_, lever, omega,
    measurements, origin_ecef, ecef_to_ned, options);
  if (!trial) {return {};}

  auto backend = *backend_;
  tight::Solution solution;
  if (!backend.solve(*trial, solution)) {return {};}
  auto & candidate = trial->carrier;
  auto & used = trial->counts;
  auto & dx = solution.dx;
  auto & posterior = solution.covariance;
  used.iterations = solution.iterations;
  if (backend.graph) {used.window_size = backend.graph->factors.size();}
  if (options.allow_fix && used.differential && used.rtk_phases >= 5 &&
      used.rtk_phases == candidate.ambiguities.size()) {
    used.fixed = try_fix_ambiguities(candidate.ambiguities, candidate.values.head(used.rtk_phases),
                                    posterior, dx, used.ratio);
  }
  if (backend.method == TightFusionMethod::inekf) {
    tight::invariant_retract(trial->model.rotation, solution);
  }
  if (!dx.allFinite() || !posterior.allFinite() || posterior.diagonal().minCoeff() < -1e-9 ||
      posterior.topLeftCorner<kInsDim, kInsDim>().llt().info() != Eigen::Success) {return {};}
  const auto map = candidate.commit(trial->rover, posterior, dx);
  if (!candidate.values.allFinite() || !candidate.covariance.allFinite()) {return {};}
  if (backend.graph) {
    // Integer constraints become the prior of the next window.
    if (used.fixed) {backend.graph.emplace();}
    else {backend.graph->carrier_map = map;}
  }
  *backend_ = std::move(backend);
  carrier_ = std::move(candidate);
  eskf.covariance() = posterior.topLeftCorner<kInsDim, kInsDim>();
  ins.apply_correction(dx.segment<3>(kPosition), dx.segment<3>(kVelocity), dx.segment<3>(kAttitude));
  eskf.apply_bias_correction(dx.segment<3>(kAccelBias), dx.segment<3>(kGyroBias));
  return used;
}
}  // namespace gnss_ins_sim
