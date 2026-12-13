#include "replay_node_internal.hpp"

#include <filesystem>
#include <iomanip>
#include <stdexcept>

namespace gnss_ins_sim
{
void ReplayNode::write_csv(const ImuSample & sample, const TruthSample * truth,
                           double horizontal_error, double position_error)
{
  if (!csv_) {
    return;
  }
  const Geodetic position = engine_->frame().from_ned(result_.state.position_ned);
  csv_ << sample.time << ',' << position.latitude << ',' << position.longitude << ',' <<
    position.height << ',';
  if (truth) {
    csv_ << truth->latitude << ',' << truth->longitude << ',' << truth->height << ',' <<
      horizontal_error << ',' << position_error;
  } else {
    csv_ << ",,,,";
  }
  csv_ << '\n';
}

void ReplayNode::open_csv()
{
  if (output_csv_.empty()) {
    return;
  }
  const std::filesystem::path path(output_csv_);
  if (path.has_parent_path()) {
    std::filesystem::create_directories(path.parent_path());
  }
  csv_.open(path);
  if (!csv_) {
    throw std::runtime_error("Cannot create output CSV: " + output_csv_);
  }
  csv_ << "gps_time_sow,estimate_lat_deg,estimate_lon_deg,estimate_height_m,"
       << "truth_lat_deg,truth_lon_deg,truth_height_m,horizontal_error_m,position_error_3d_m\n";
  csv_ << std::setprecision(12);
}
}  // namespace gnss_ins_sim
