#include "replay_node_internal.hpp"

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
using Eigen::Quaterniond;
using Eigen::Vector3d;

ReplayNode::ReplayNode()
: Node("gnss_ins_replay"), last_wall_time_(std::chrono::steady_clock::now())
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
  const double initial_roll = declare_parameter<double>("initial_roll_deg", 0.0);
  const double initial_pitch = declare_parameter<double>("initial_pitch_deg", 0.0);
  const double initial_yaw = declare_parameter<double>("initial_yaw_deg", 0.0);
  const Vector3d lever_arm(
    declare_parameter<double>("lever_arm_x", 0.045),
    declare_parameter<double>("lever_arm_y", 0.46),
    declare_parameter<double>("lever_arm_z", -0.238));
  const FusionMethod fusion_method = fusion_method_from_id(
    declare_parameter<int>("fusion_method", 0));
  RCLCPP_INFO(get_logger(), "Fusion method: %s", fusion_method_name(fusion_method));
  const double accel_noise = declare_parameter<double>("accel_noise_density", 0.02);
  const double gyro_noise = declare_parameter<double>("gyro_noise_density", 0.002);
  const double accel_bias_rw = declare_parameter<double>("accel_bias_random_walk", 0.0002);
  const double gyro_bias_rw = declare_parameter<double>("gyro_bias_random_walk", 0.00002);
  imu_topic_ = declare_parameter<std::string>("imu_topic", "/imu/data_raw");
  gnss_topic_ = declare_parameter<std::string>("gnss_topic", "/gnss/fix");
  odometry_topic_ = declare_parameter<std::string>("odometry_topic", "/ins/odometry");
  truth_topic_ = declare_parameter<std::string>("truth_topic", "/ins/truth");
  estimate_path_topic_ = declare_parameter<std::string>("estimate_path_topic", "/ins/path");
  truth_path_topic_ = declare_parameter<std::string>("truth_path_topic", "/ins/truth_path");
  path_publish_stride_ = declare_parameter<int>("path_publish_stride", 200);

  if (playback_rate_ < 0.0 || start_offset_ < 0.0 || duration_ < 0.0) {
    throw std::invalid_argument("playback_rate, start_offset_sec and duration_sec must be non-negative");
  }
  if (lever_arm.norm() > 100.0) {
    throw std::invalid_argument("lever arm is implausibly large; values are in meters");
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

  const auto gnss_near_start = std::lower_bound(
    gnss_.begin(), gnss_.end(), start_time_,
    [](const GnssSample & sample, double time) {return sample.time < time;});
  std::size_t initial_gnss_index = gnss_near_start == gnss_.end() ? gnss_.size() - 1 :
    static_cast<std::size_t>(gnss_near_start - gnss_.begin());
  if (initial_gnss_index > 0 &&
    std::abs(gnss_[initial_gnss_index - 1].time - start_time_) <=
    std::abs(gnss_[initial_gnss_index].time - start_time_))
  {
    --initial_gnss_index;
  }
  const GnssSample & initial_fix = gnss_[initial_gnss_index];
  local_ned_ = std::make_unique<LocalNed>(initial_fix);
  Quaterniond initial_attitude = attitude_from_rpy_deg({initial_roll, initial_pitch, initial_yaw});
  Vector3d initial_velocity = Vector3d::Zero();
  if (!truth_.empty() && attitude_from_truth) {
    const TruthSample & initial_truth = truth_[nearest_truth_index(start_time_)];
    initial_attitude = attitude_from_rpy_deg(initial_truth.rpy_deg);
    initial_velocity = initial_truth.velocity_ned;
    RCLCPP_INFO(get_logger(), "Initial roll/pitch/yaw taken from truth data: %.3f, %.3f, %.3f deg",
      initial_truth.rpy_deg.x(), initial_truth.rpy_deg.y(), initial_truth.rpy_deg.z());
  } else if (attitude_from_truth) {
    RCLCPP_WARN(get_logger(),
      "Truth initialization requested but no truth data is available; using angle parameters");
  }
  const Vector3d initial_antenna_position = local_ned_->to_ned(
    initial_fix.latitude, initial_fix.longitude, initial_fix.height);
  filter_ = std::make_unique<GnssInsEstimator>(
    initial_antenna_position - initial_attitude * lever_arm, initial_velocity,
    initial_attitude, lever_arm, accel_noise, gyro_noise, accel_bias_rw, gyro_bias_rw,
    fusion_method);
  gnss_index_ = static_cast<std::size_t>(std::lower_bound(
    gnss_.begin(), gnss_.end(), start_time_,
    [](const GnssSample & sample, double time) {return sample.time < time;}) - gnss_.begin());
  if (gnss_index_ < gnss_.size() && gnss_[gnss_index_].time <= start_time_ + 1e-9) {
    ++gnss_index_;  // The nearby fix already initialized the position.
  }

  imu_publisher_ = create_publisher<sensor_msgs::msg::Imu>(imu_topic_, rclcpp::SensorDataQoS());
  gnss_publisher_ = create_publisher<sensor_msgs::msg::NavSatFix>(gnss_topic_, 10);
  odometry_publisher_ = create_publisher<nav_msgs::msg::Odometry>(odometry_topic_, 10);
  truth_publisher_ = create_publisher<nav_msgs::msg::Odometry>(truth_topic_, 10);
  const auto path_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
  estimate_path_publisher_ = create_publisher<nav_msgs::msg::Path>(estimate_path_topic_, path_qos);
  truth_path_publisher_ = create_publisher<nav_msgs::msg::Path>(truth_path_topic_, path_qos);
  estimate_path_.header.frame_id = "map";
  truth_path_.header.frame_id = "map";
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
