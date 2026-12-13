#pragma once

#include "gnss_ins_sim/fusion/fusion_engine.hpp"

#include <string>

namespace rclcpp {class Node;}

namespace gnss_ins_sim::ros
{
struct NodeConfig
{
  FusionConfig fusion;
  std::string imu_topic, gnss_topic, rover_topic, base_topic, ephemeris_topic;
  std::string odometry_topic, fix_topic, path_topic, update_topic;
  std::string bag_path;
  std::size_t publish_stride, point_stride, max_points;
};

FusionConfig read_fusion_config(rclcpp::Node & node, FusionConfig defaults = {});
std::size_t read_path_capacity(rclcpp::Node & node);
NodeConfig read_node_config(rclcpp::Node & node);
}  // namespace gnss_ins_sim::ros
