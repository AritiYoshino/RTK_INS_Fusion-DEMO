#include "path_history.hpp"

#include <chrono>
#include <memory>
#include <optional>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>

namespace gnss_ins_sim::ros
{
// Visualization only. Keep recorded map poses independent of the estimator.
class TruthPathNode : public rclcpp::Node
{
public:
  TruthPathNode()
  : Node("gnss_ins_truth_path"), history_(capacity())
  {
    paths_ = create_publisher<nav_msgs::msg::Path>(
      "/ins/truth_path", rclcpp::QoS(1).reliable().transient_local());
    truth_ = create_subscription<nav_msgs::msg::Odometry>(
      "/ins/truth", rclcpp::SensorDataQoS().keep_last(100),
      [this](const nav_msgs::msg::Odometry & msg) {
        if (msg.header.frame_id != "map") {return;}
        const auto time = rclcpp::Time(msg.header.stamp).nanoseconds();
        if (last_time_ && time < *last_time_) {
          history_.clear();  // Playback restarted or jumped backwards.
          sampled_time_.reset();
        }
        last_time_ = time;
        // Retain about five points per recorded second regardless of playback speed.
        if (sampled_time_ && time - *sampled_time_ < 200000000 - 1000) {return;}
        geometry_msgs::msg::PoseStamped pose;
        pose.header = msg.header;
        pose.pose = msg.pose.pose;
        history_.append(std::move(pose));
        sampled_time_ = time;
        pending_ = msg.header.stamp;
      });
    // Limit full-path serialization at high playback rates and drain on pause.
    timer_ = create_wall_timer(std::chrono::milliseconds(200), [this] {
      if (pending_) {
        paths_->publish(history_.message(*pending_));
        pending_.reset();
      }
    });
  }

private:
  std::size_t capacity()
  {
    const int limit = declare_parameter<int>("path_max_points", 20000);
    if (limit <= 0) {throw std::invalid_argument("path_max_points must be positive");}
    return static_cast<std::size_t>(limit);
  }

  PathHistory history_;
  std::optional<int64_t> last_time_, sampled_time_;
  std::optional<builtin_interfaces::msg::Time> pending_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr paths_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr truth_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace gnss_ins_sim::ros

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<gnss_ins_sim::ros::TruthPathNode>());
  rclcpp::shutdown();
  return 0;
}
