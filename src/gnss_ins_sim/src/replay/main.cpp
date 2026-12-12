#include "gnss_ins_sim/replay/replay_node.hpp"

#include <exception>

#include <rclcpp/rclcpp.hpp>

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(gnss_ins_sim::make_replay_node());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("gnss_ins_replay"), "Startup/runtime error: %s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
