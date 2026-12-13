#include "fusion_publisher.hpp"
#include "urbannav_source.hpp"

#include <algorithm>
#include <chrono>
#include <memory>

namespace gnss_ins_sim
{
class FusionNode : public rclcpp::Node
{
public:
  FusionNode()
  : Node("gnss_ins_fusion"), config_(ros::read_node_config(*this)),
    engine_(config_.fusion, source_.preload(config_)), output_(*this, config_)
  {
    const auto & fusion = config_.fusion;
    const bool tight = fusion.mode == CouplingMode::tight;
    RCLCPP_INFO(get_logger(), "%s fusion: %s; GNSS corrections %s, limit %.3f Hz, reorder %.3f s",
      tight ? "Tight" : "Loose", tight ? tight_fusion_method_name(fusion.tight_method) :
      fusion_method_name(fusion.loose_method), fusion.enabled ? "enabled" : "disabled",
      fusion.rate_hz, fusion.timing.reorder_window_s);
    if (tight) {
      if (uses_rtk(fusion.model) && fusion.enabled) {
        if (const auto & base = engine_.base_position()) {
          RCLCPP_INFO(get_logger(), "RTK %s ECEF [%.3f, %.3f, %.3f] m, %s",
            fusion.surveyed_base_ecef ? "surveyed" : "estimated", base->x(), base->y(), base->z(),
            fusion.allow_fix ? "integer search enabled" : "FLOAT only");
        } else {
          RCLCPP_WARN(get_logger(), "No usable base; falling back to %s",
            uses_tdcp(fusion.model) ? "TDCP" : "code/Doppler");
        }
      }
      if (config_.bag_path.empty()) {
        ephemeris_ = create_subscription<String>(config_.ephemeris_topic, rclcpp::QoS(20000).reliable(),
          [this](const String & message) {on_raw(message, true);});
      }
      raw_ = create_subscription<String>(config_.rover_topic, 100,
        [this](const String & message) {on_raw(message, false);});
    } else {
      fixes_ = create_subscription<ros::Fix>(config_.gnss_topic, 100,
        [this](const ros::Fix & message) {
          if (message.status.status < sensor_msgs::msg::NavSatStatus::STATUS_FIX) {return;}
          engine_.push_gnss(ros::from_fix(message));
        });
    }

    // A topic stream has no EOF. Drain its buffered tail when the IMU goes
    // idle, including when simulated time freezes after the final bag message.
    if (fusion.timing.reorder_window_s > 0.0) {
      const auto timeout = std::chrono::duration<double>(std::max(1.0, 2 * fusion.timing.reorder_window_s));
      idle_ = create_wall_timer(timeout, [this] {
        idle_->cancel();
        publish(engine_.flush());
      });
      idle_->cancel();
    }
    imu_ = create_subscription<ros::Imu>(config_.imu_topic, rclcpp::SensorDataQoS().keep_last(500),
      [this](const ros::Imu & message) {
        if (idle_) {idle_->reset();}
        publish(engine_.push_imu(ros::from_imu(message)));
      });
  }

private:
  using String = std_msgs::msg::String;

  void on_raw(const String & message, bool navigation)
  {
    try {
      if (navigation) {source_.add_ephemeris(message.data);}
      else {source_.submit(message.data, engine_);}
    } catch (const std::exception & error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Invalid GNSS message: %s", error.what());
    }
  }

  void publish(const std::vector<FusionResult> & results)
  {
    if (!results.empty() && !announced_) {
      announced_ = true;
      RCLCPP_INFO(get_logger(), "Initialized local frame; first output at %.6f s", results.front().time);
    }
    for (const auto & result : results) {output_.publish(result, engine_.frame());}
    const auto & s = engine_.timing_statistics();
    const auto issues = s.late + s.invalid + s.duplicates + s.overflow + s.gaps;
    if (issues != last_issues_) {
      last_issues_ = issues;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "Sensor timing totals: late=%zu invalid=%zu duplicate=%zu overflow=%zu gaps=%zu",
        s.late, s.invalid, s.duplicates, s.overflow, s.gaps);
    }
    if (!announced_ && engine_.statistics().initialization_failures) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "Waiting for a valid GPS code position; check ephemerides, seed and satellite coverage");
    }
  }

  const ros::NodeConfig config_;
  ros::UrbanNavSource source_;
  FusionEngine engine_;
  ros::FusionPublisher output_;
  bool announced_ = false;
  std::size_t last_issues_ = 0;
  rclcpp::TimerBase::SharedPtr idle_;
  rclcpp::Subscription<ros::Imu>::SharedPtr imu_;
  rclcpp::Subscription<ros::Fix>::SharedPtr fixes_;
  rclcpp::Subscription<String>::SharedPtr raw_, ephemeris_;
};
}  // namespace gnss_ins_sim

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<gnss_ins_sim::FusionNode>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("gnss_ins_fusion"), "Fusion node error: %s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
