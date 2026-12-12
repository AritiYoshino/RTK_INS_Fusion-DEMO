#pragma once

#include "gnss_ins_sim/data/dataset.hpp"
#include "gnss_ins_sim/navigation/geodesy.hpp"
#include "gnss_ins_sim/navigation/gnss_ins_estimator.hpp"

#include <chrono>
#include <cstdint>
#include <fstream>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>

namespace gnss_ins_sim
{
// Internal ROS adapter for replay. Implementations are grouped by responsibility
// in replay_node.cpp, replay_node_playback.cpp, replay_node_publishers.cpp,
// and replay_node_csv.cpp.
class ReplayNode : public rclcpp::Node
{
public:
  ReplayNode();

private:
  std::string nonempty_parameter(const std::string & name, const std::string & default_value);
  std::size_t nearest_truth_index(double time) const;
  rcl_interfaces::msg::SetParametersResult on_parameters(
    const std::vector<rclcpp::Parameter> & parameters);
  builtin_interfaces::msg::Time stamp_for(double time) const;

  void publish_imu(const ImuSample & sample, double dt);
  void publish_gnss(const GnssSample & sample);
  void publish_odometry(const ImuSample & sample);
  void publish_truth(const TruthSample & truth);
  void publish_paths(const ImuSample & sample, const TruthSample * truth);
  void write_csv(const ImuSample & sample, const TruthSample * truth,
                 double horizontal_error, double position_error);
  void open_csv();
  void process_gnss_until(double time);
  void process_sample(std::size_t index);
  void finish();
  void tick();

  std::vector<ImuSample> imu_;
  std::vector<GnssSample> gnss_;
  std::vector<TruthSample> truth_;
  std::unique_ptr<LocalNed> local_ned_;
  std::unique_ptr<GnssInsEstimator> filter_;
  std::size_t imu_index_ = 0;
  std::size_t end_index_ = 0;
  std::size_t gnss_index_ = 0;
  double start_time_ = 0.0;
  double start_offset_ = 0.0;
  double duration_ = 0.0;
  double playback_rate_ = 20.0;
  double simulation_elapsed_ = 0.0;
  bool shutdown_on_completion_ = false;
  bool have_previous_imu_ = false;
  bool finished_ = false;
  double previous_imu_time_ = 0.0;
  double last_truth_time_ = std::numeric_limits<double>::quiet_NaN();
  std::int64_t base_stamp_ns_ = 0;
  std::chrono::steady_clock::time_point last_wall_time_;
  std::string output_csv_;
  std::string imu_topic_;
  std::string gnss_topic_;
  std::string odometry_topic_;
  std::string truth_topic_;
  std::string estimate_path_topic_;
  std::string truth_path_topic_;
  int path_publish_stride_ = 200;
  nav_msgs::msg::Path estimate_path_;
  nav_msgs::msg::Path truth_path_;
  std::ofstream csv_;
  std::size_t imu_count_ = 0;
  std::size_t gnss_count_ = 0;
  std::size_t truth_count_ = 0;
  double horizontal_error_sq_sum_ = 0.0;
  double position_error_sq_sum_ = 0.0;
  double max_position_error_ = 0.0;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr gnss_publisher_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_publisher_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr truth_publisher_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr estimate_path_publisher_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr truth_path_publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_;
};
}  // namespace gnss_ins_sim
