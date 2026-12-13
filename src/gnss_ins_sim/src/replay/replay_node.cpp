#include "replay_node_internal.hpp"
#include "parameters.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <functional>
#include <stdexcept>
#include <string>

#include <Eigen/Geometry>

namespace gnss_ins_sim
{

ReplayNode::ReplayNode()
: Node("gnss_ins_replay"), last_wall_time_(std::chrono::steady_clock::now()),
  estimate_path_(ros::read_path_capacity(*this)), truth_path_(estimate_path_)
{
  const char * data_env = std::getenv("GNSS_INS_DATA_DIR");
  const std::string default_data_dir = data_env ? data_env :
    (std::filesystem::current_path() / "data").string();
  const std::string data_dir = declare_parameter<std::string>("data_dir", default_data_dir);
  const std::string imu_default = data_dir + "/ADIS16460/ADIS16460/ADIS16460.txt";
  const std::string gnss_default = data_dir + "/GNSS RTK/GNSS_RTK.pos";
  const std::string truth_default = data_dir + "/ADIS16460/ADIS16460/truth.nav";
  const std::string imu_path = nonempty_parameter("imu_file", imu_default);
  const std::string gnss_path = nonempty_parameter("gnss_file", gnss_default);
  const std::string truth_path = nonempty_parameter("truth_file", truth_default);
  output_csv_ = declare_parameter<std::string>("output_csv", "output/gnss_ins.csv");
  playback_rate_ = declare_parameter<double>("playback_rate", 20.0);
  start_offset_ = declare_parameter<double>("start_offset_sec", 0.0);
  duration_ = declare_parameter<double>("duration_sec", 0.0);
  shutdown_on_completion_ = declare_parameter<bool>("shutdown_on_completion", false);
  const bool attitude_from_truth = declare_parameter<bool>("initial_attitude_from_truth", true);
  FusionConfig defaults;
  defaults.lever_arm_frd = {0.045, 0.46, -0.238};
  defaults.rate_hz = 0.0;
  defaults.timing.reorder_window_s = 0.0;
  auto fusion = ros::read_fusion_config(*this, defaults);
  if (fusion.mode != CouplingMode::loose || fusion.timing.reorder_window_s != 0.0) {
    throw std::invalid_argument("file replay requires ordered loose input with reorder_window_s=0");
  }
  RCLCPP_INFO(get_logger(), "Fusion method: %s", fusion_method_name(fusion.loose_method));
  imu_topic_ = declare_parameter<std::string>("imu_topic", "/imu/data_raw");
  gnss_topic_ = declare_parameter<std::string>("gnss_topic", "/gnss/fix");
  odometry_topic_ = declare_parameter<std::string>("odometry_topic", "/ins/odometry");
  truth_topic_ = declare_parameter<std::string>("truth_topic", "/ins/truth");
  estimate_path_topic_ = declare_parameter<std::string>("estimate_path_topic", "/ins/path");
  truth_path_topic_ = declare_parameter<std::string>("truth_path_topic", "/ins/truth_path");
  path_publish_stride_ = declare_parameter<int>("path_publish_stride", 200);

  if (!std::isfinite(playback_rate_) || !std::isfinite(start_offset_) || !std::isfinite(duration_) ||
      playback_rate_ < 0.0 || start_offset_ < 0.0 || duration_ < 0.0) {
    throw std::invalid_argument("playback_rate, start_offset_sec and duration_sec must be non-negative");
  }
  if (path_publish_stride_ < 1) {
    throw std::invalid_argument("path_publish_stride must be at least one");
  }

  imu_ = read_imu(imu_path);
  gnss_ = read_gnss(gnss_path);
  truth_ = read_truth(truth_path);
  if (truth_.empty()) {
    RCLCPP_WARN(get_logger(), "No truth file loaded; truth odometry and CSV error columns will be empty");
  }
  start_time_ = imu_.front().time + start_offset_;
  imu_index_ = static_cast<std::size_t>(std::lower_bound(
    imu_.begin(), imu_.end(), start_time_,
    [](const ImuSample & sample, double time) {return sample.time < time;}) - imu_.begin());
  if (imu_index_ >= imu_.size()) {
    throw std::invalid_argument("start_offset_sec is beyond the IMU recording");
  }
  end_index_ = imu_.size();
  if (duration_ > 0.0) {
    const double end_time = start_time_ + duration_;
    end_index_ = static_cast<std::size_t>(std::upper_bound(
      imu_.begin(), imu_.end(), end_time,
      [](double time, const ImuSample & sample) {return time < sample.time;}) - imu_.begin());
    end_index_ = std::min(end_index_, imu_.size());
  }
  if (end_index_ <= imu_index_) {
    throw std::invalid_argument("selected replay duration contains no IMU samples");
  }

  if (!truth_.empty() && attitude_from_truth) {
    const TruthSample & initial_truth = truth_[nearest_truth_index(start_time_)];
    fusion.initial_rpy_deg = initial_truth.rpy_deg;
    fusion.initial_velocity_ned = initial_truth.velocity_ned;
    RCLCPP_INFO(get_logger(), "Initial roll/pitch/yaw taken from truth data: %.3f, %.3f, %.3f deg",
      initial_truth.rpy_deg.x(), initial_truth.rpy_deg.y(), initial_truth.rpy_deg.z());
  } else if (attitude_from_truth) {
    RCLCPP_WARN(get_logger(),
      "Truth initialization requested but no truth data is available; using angle parameters");
  }
  // If playback starts mid-recording, seed from the last known fix. Otherwise
  // wait for a real fix instead of using a future observation before its time.
  engine_ = std::make_unique<FusionEngine>(fusion);
  const double first = imu_[imu_index_].time;
  const auto next = std::upper_bound(gnss_.begin(), gnss_.end(), first,
    [](double time, const GnssSample & sample) {return time < sample.time;});
  gnss_index_ = static_cast<std::size_t>(next - gnss_.begin());
  if (gnss_index_ > 0) {
    auto origin = gnss_[gnss_index_ - 1];
    origin.time = first;
    engine_->push_gnss(origin);
  } else if (gnss_.front().time > imu_[end_index_ - 1].time) {
    throw std::invalid_argument("no GNSS origin before the end of the selected IMU window");
  }

  imu_publisher_ = create_publisher<sensor_msgs::msg::Imu>(imu_topic_, rclcpp::SensorDataQoS());
  gnss_publisher_ = create_publisher<sensor_msgs::msg::NavSatFix>(gnss_topic_, 10);
  odometry_publisher_ = create_publisher<nav_msgs::msg::Odometry>(odometry_topic_, 10);
  truth_publisher_ = create_publisher<nav_msgs::msg::Odometry>(truth_topic_, 10);
  const auto path_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
  estimate_path_publisher_ = create_publisher<nav_msgs::msg::Path>(estimate_path_topic_, path_qos);
  truth_path_publisher_ = create_publisher<nav_msgs::msg::Path>(truth_path_topic_, path_qos);
  open_csv();
  base_stamp_ns_ = get_clock()->now().nanoseconds();
  last_wall_time_ = std::chrono::steady_clock::now();
  timer_ = create_wall_timer(std::chrono::milliseconds(10), std::bind(&ReplayNode::tick, this));
  parameter_callback_ = add_on_set_parameters_callback(
    std::bind(&ReplayNode::on_parameters, this, std::placeholders::_1));

  RCLCPP_INFO(get_logger(), "C++ GNSS/INS replay ready");
  RCLCPP_INFO(get_logger(), "IMU: %s (%zu rows), GNSS: %s (%zu rows)",
    imu_path.c_str(), imu_.size(), gnss_path.c_str(), gnss_.size());
  RCLCPP_INFO(get_logger(), "Replay window: %.3f s, speed %.2fx; output CSV: %s",
    imu_[end_index_ - 1].time - start_time_, playback_rate_,
    output_csv_.empty() ? "disabled" : output_csv_.c_str());
}

std::string ReplayNode::nonempty_parameter(const std::string & name, const std::string & default_value)
{
  const std::string value = declare_parameter<std::string>(name, "");
  return value.empty() ? default_value : value;
}

std::shared_ptr<rclcpp::Node> make_replay_node()
{
  return std::make_shared<ReplayNode>();
}
}  // namespace gnss_ins_sim
