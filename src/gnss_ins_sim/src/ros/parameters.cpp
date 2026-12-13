#include "parameters.hpp"

#include <rclcpp/rclcpp.hpp>

#include <stdexcept>

namespace gnss_ins_sim::ros
{
namespace
{
std::size_t positive(rclcpp::Node & node, const std::string & name, int fallback)
{
  const auto value = node.declare_parameter<int>(name, fallback);
  if (value <= 0) {throw std::invalid_argument(name + " must be positive");}
  return static_cast<std::size_t>(value);
}

Eigen::Vector3d xyz(const std::vector<double> & values, const std::string & name)
{
  if (values.size() != 3) {throw std::invalid_argument(name + " requires XYZ");}
  return {values[0], values[1], values[2]};
}
}  // namespace

FusionConfig read_fusion_config(rclcpp::Node & node, FusionConfig config)
{
  const auto mode = node.declare_parameter<std::string>("coupling_mode", "loose");
  if (mode == "tight") {
    config.mode = CouplingMode::tight;
    config.tight_method = tight_fusion_method_from_id(node.declare_parameter<int>("tight_fusion_method", 0));
    config.model = static_cast<TightMethod>(node.declare_parameter<int>("tight_coupling_method", 0));
    // Preserve the old Tokyo seed for topic-only users of this adapter.
    config.initial_position_ecef = xyz(node.declare_parameter<std::vector<double>>(
      "initial_position_ecef_m", {-3959531.43, 3352536.53, 3697497.19}), "initial_position_ecef_m");
    const auto base = node.declare_parameter<std::vector<double>>("base_position_ecef_m", std::vector<double>{});
    if (!base.empty()) {config.surveyed_base_ecef = xyz(base, "base_position_ecef_m");}
    config.allow_fix = node.declare_parameter<bool>("rtk_fix_enabled", false);
  } else if (mode == "loose") {
    config.loose_method = fusion_method_from_id(node.declare_parameter<int>("fusion_method", 0));
  } else {
    throw std::invalid_argument("coupling_mode must be loose or tight");
  }
  auto & arm = config.lever_arm_frd;
  arm.x() = node.declare_parameter<double>("lever_arm_x", arm.x());
  arm.y() = node.declare_parameter<double>("lever_arm_y", arm.y());
  arm.z() = node.declare_parameter<double>("lever_arm_z", arm.z());
  auto & rpy = config.initial_rpy_deg;
  rpy.x() = node.declare_parameter<double>("initial_roll_deg", rpy.x());
  rpy.y() = node.declare_parameter<double>("initial_pitch_deg", rpy.y());
  rpy.z() = node.declare_parameter<double>("initial_yaw_deg", rpy.z());
  config.accel_noise = node.declare_parameter<double>("accel_noise_density", config.accel_noise);
  config.gyro_noise = node.declare_parameter<double>("gyro_noise_density", config.gyro_noise);
  config.accel_bias_rw = node.declare_parameter<double>("accel_bias_random_walk", config.accel_bias_rw);
  config.gyro_bias_rw = node.declare_parameter<double>("gyro_bias_random_walk", config.gyro_bias_rw);
  config.enabled = node.declare_parameter<bool>("gnss_fusion_enabled", config.enabled);
  config.rate_hz = node.declare_parameter<double>("gnss_fusion_rate_hz", config.rate_hz);
  auto & timing = config.timing;
  timing.reorder_window_s = node.declare_parameter<double>("reorder_window_s", timing.reorder_window_s);
  timing.capacity = positive(node, "buffer_capacity", static_cast<int>(timing.capacity));
  timing.gap_warning_s = node.declare_parameter<double>("imu_gap_warning_s", timing.gap_warning_s);
  config.validate();
  return config;
}

std::size_t read_path_capacity(rclcpp::Node & node)
{
  return positive(node, "path_max_points", 20000);
}

NodeConfig read_node_config(rclcpp::Node & node)
{
  NodeConfig result;
  result.fusion = read_fusion_config(node);
  result.imu_topic = node.declare_parameter<std::string>("imu_topic", "/imu/data_raw");
  result.gnss_topic = node.declare_parameter<std::string>("gnss_topic", "/gnss/fix");
  result.rover_topic = node.declare_parameter<std::string>("rover_observation_topic", "/gnss/raw_observations/trimble");
  result.base_topic = node.declare_parameter<std::string>("base_observation_topic", "/gnss/base_observations/trimble");
  result.ephemeris_topic = node.declare_parameter<std::string>("ephemeris_topic", "/gnss/broadcast_ephemeris");
  result.odometry_topic = node.declare_parameter<std::string>("odometry_topic", "/ins/odometry");
  result.fix_topic = node.declare_parameter<std::string>("fused_fix_topic", "/ins/fix");
  result.path_topic = node.declare_parameter<std::string>("path_topic", "/ins/path");
  result.update_topic = node.declare_parameter<std::string>("update_topic", "/ins/gnss_update");
  result.bag_path = node.declare_parameter<std::string>("bag_path", "");
  result.publish_stride = positive(node, "path_publish_stride", 100);
  result.point_stride = positive(node, "path_point_stride", 10);
  result.max_points = read_path_capacity(node);
  if (uses_rtk(result.fusion.model) && result.rover_topic == result.base_topic) {
    throw std::invalid_argument("base_observation_topic must differ from the rover topic");
  }
  return result;
}
}  // namespace gnss_ins_sim::ros
