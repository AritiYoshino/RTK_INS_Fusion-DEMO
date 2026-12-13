#include "fusion_publisher.hpp"

#include <iomanip>
#include <sstream>

namespace gnss_ins_sim::ros
{
FusionPublisher::FusionPublisher(rclcpp::Node & node, const NodeConfig & config)
: config_(config), path_(config.max_points)
{
  updates_ = node.create_publisher<std_msgs::msg::String>(config.update_topic, 20);
  fixes_ = node.create_publisher<Fix>(config.fix_topic, 10);
  odometry_ = node.create_publisher<Odometry>(config.odometry_topic, 10);
  paths_ = node.create_publisher<nav_msgs::msg::Path>(
    config.path_topic, rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local());
}

void FusionPublisher::report(const Correction & correction)
{
  const auto & [stamp, interval, horizontal, used] = correction;
  const bool tight = config_.fusion.mode == CouplingMode::tight;
  std::string mode = tight ? "CODE_DOPPLER" : "LOOSE";
  if (used.differential) {mode = "DD_CODE";}
  if (used.rtk_phases) {mode = used.fixed ? "RTK_FIX" : "RTK_FLOAT";}
  if (used.tdcp_phases) {
    mode = used.differential || used.rtk_phases ? mode + "+TDCP" : "TDCP";
  }
  std::ostringstream text;
  text << std::fixed << std::setprecision(3) << "t=" << stamp << "s  dt=" << interval
       << "s  " << 1.0 / interval << " Hz  " << mode << "  horizontal_step=" << horizontal << "m";
  if (tight) {
    text << "  code=" << used.pseudoranges << "  doppler=" << used.dopplers
         << "  phase=" << used.phases << "  rtk=" << used.rtk_phases << "  tdcp=" << used.tdcp_phases
         << "  algorithm=" << tight_fusion_method_name(config_.fusion.tight_method)
         << "  iterations=" << used.iterations;
    if (used.window_size) {text << "  window=" << used.window_size;}
    if (used.ratio > 0.0) {text << "  ratio=" << used.ratio;}
  }
  std_msgs::msg::String message;
  message.data = text.str();
  updates_->publish(message);
}

void FusionPublisher::publish(const FusionResult & result, const LocalNed & frame)
{
  for (const auto & correction : result.corrections) {report(correction);}
  const auto stamp = stamp_for_seconds(result.time);
  const auto odom = to_odometry(result.state, stamp, "base_link", &result.covariance);
  odometry_->publish(odom);
  fixes_->publish(to_fix(frame.from_ned(result.state.position_ned), odom));
  ++imu_count_;
  if (imu_count_ % config_.point_stride == 0) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = odom.header;
    pose.pose = odom.pose.pose;
    path_.append(std::move(pose));
  }
  if (imu_count_ % config_.publish_stride == 0) {
    paths_->publish(path_.message(stamp));
  }
}
}  // namespace gnss_ins_sim::ros
