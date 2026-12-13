#pragma once

#include "message_converter.hpp"
#include "parameters.hpp"
#include "path_history.hpp"

#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

namespace gnss_ins_sim::ros
{
class FusionPublisher
{
public:
  FusionPublisher(rclcpp::Node & node, const NodeConfig & config);
  void publish(const FusionResult & result, const LocalNed & frame);

private:
  void report(const Correction & correction);
  const NodeConfig & config_;
  std::size_t imu_count_ = 0;
  PathHistory path_;
  rclcpp::Publisher<Odometry>::SharedPtr odometry_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr updates_;
  rclcpp::Publisher<Fix>::SharedPtr fixes_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr paths_;
};
}  // namespace gnss_ins_sim::ros
