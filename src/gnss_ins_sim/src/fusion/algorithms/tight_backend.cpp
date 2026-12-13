#include "tight_internal.hpp"

namespace gnss_ins_sim::tight
{
Backend::Backend(TightFusionMethod selected)
: method(tight_fusion_method_from_id(static_cast<int>(selected)))
{
  if (method == TightFusionMethod::fgo) {graph.emplace();}
}

bool Backend::solve(const PreparedEpoch & epoch, Solution & solution)
{
  if (graph) {
    return graph->solve(epoch.model, epoch.prior, epoch.parents, solution);
  }
  if (method == TightFusionMethod::ukf || method == TightFusionMethod::ckf) {
    return sigma_update(method == TightFusionMethod::ckf, epoch.model, epoch.prior, solution);
  }
  return kalman(method, epoch.model, epoch.prior, scales, solution);
}
}  // namespace gnss_ins_sim::tight
