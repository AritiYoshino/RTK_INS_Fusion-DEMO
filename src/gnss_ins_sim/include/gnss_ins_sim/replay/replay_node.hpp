#pragma once

#include <memory>

#include <rclcpp/rclcpp.hpp>

namespace gnss_ins_sim
{
std::shared_ptr<rclcpp::Node> make_replay_node();
}  // namespace gnss_ins_sim
