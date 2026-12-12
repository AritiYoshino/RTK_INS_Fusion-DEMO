#include "replay_node_internal.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

namespace gnss_ins_sim
{
std::size_t ReplayNode::nearest_truth_index(double time) const
{
  const auto it = std::lower_bound(
    truth_.begin(), truth_.end(), time,
    [](const TruthSample & sample, double value) {return sample.time < value;});
  if (it == truth_.begin()) {
    return 0;
  }
  if (it == truth_.end()) {
    return truth_.size() - 1;
  }
  const std::size_t index = static_cast<std::size_t>(it - truth_.begin());
  return std::abs(truth_[index - 1].time - time) <= std::abs(truth_[index].time - time) ?
         index - 1 : index;
}

rcl_interfaces::msg::SetParametersResult ReplayNode::on_parameters(
  const std::vector<rclcpp::Parameter> & parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  for (const auto & parameter : parameters) {
    if (parameter.get_name() == "playback_rate") {
      if (parameter.as_double() < 0.0) {
        result.successful = false;
        result.reason = "playback_rate must be non-negative";
        return result;
      }
      playback_rate_ = parameter.as_double();
      RCLCPP_INFO(get_logger(), "Playback speed changed to %.2fx", playback_rate_);
    }
  }
  return result;
}

void ReplayNode::process_gnss_until(double time)
{
  while (gnss_index_ < gnss_.size() && gnss_[gnss_index_].time <= time) {
    const GnssSample & sample = gnss_[gnss_index_++];
    const Eigen::Vector3d measured_position = local_ned_->to_ned(
      sample.latitude, sample.longitude, sample.height);
    const Eigen::Vector3d sigma_ned(sample.sigma_lat_lon_height.x(),
                                    sample.sigma_lat_lon_height.y(),
                                    sample.sigma_lat_lon_height.z());
    filter_->update_gnss(measured_position, sigma_ned);
    publish_gnss(sample);
    ++gnss_count_;
  }
}

void ReplayNode::process_sample(std::size_t index)
{
  const ImuSample & sample = imu_[index];
  const double dt = have_previous_imu_ ? sample.time - previous_imu_time_ : 0.0;
  if (dt > 0.0) {
    filter_->propagate(sample.delta_angle, sample.delta_velocity, dt);
  }
  publish_imu(sample, dt);
  process_gnss_until(sample.time);

  const TruthSample * truth = nullptr;
  double horizontal_error = std::numeric_limits<double>::quiet_NaN();
  double position_error = std::numeric_limits<double>::quiet_NaN();
  if (!truth_.empty()) {
    truth = &truth_[nearest_truth_index(sample.time)];
    const Eigen::Vector3d truth_position = local_ned_->to_ned(
      truth->latitude, truth->longitude, truth->height);
    const Eigen::Vector3d error = filter_->position() - truth_position;
    horizontal_error = error.head<2>().norm();
    position_error = error.norm();
    horizontal_error_sq_sum_ += horizontal_error * horizontal_error;
    position_error_sq_sum_ += position_error * position_error;
    max_position_error_ = std::max(max_position_error_, position_error);
    ++truth_count_;
    if (truth->time != last_truth_time_) {
      publish_truth(*truth);
      last_truth_time_ = truth->time;
    }
  }

  publish_odometry(sample);
  write_csv(sample, truth, horizontal_error, position_error);
  if (imu_count_ % static_cast<std::size_t>(path_publish_stride_) == 0 ||
    index + 1 == end_index_)
  {
    publish_paths(sample, truth);
  }
  ++imu_count_;
  previous_imu_time_ = sample.time;
  have_previous_imu_ = true;
}

void ReplayNode::finish()
{
  if (finished_) {
    return;
  }
  finished_ = true;
  timer_->cancel();
  if (csv_) {
    csv_.flush();
    csv_.close();
  }
  if (truth_count_ > 0) {
    RCLCPP_INFO(get_logger(),
      "Replay complete: %zu IMU, %zu GNSS; position RMSE %.3f m, horizontal RMSE %.3f m, max error %.3f m",
      imu_count_, gnss_count_, std::sqrt(position_error_sq_sum_ / truth_count_),
      std::sqrt(horizontal_error_sq_sum_ / truth_count_), max_position_error_);
  } else {
    RCLCPP_INFO(get_logger(), "Replay complete: %zu IMU and %zu GNSS messages", imu_count_, gnss_count_);
  }
  if (!output_csv_.empty()) {
    RCLCPP_INFO(get_logger(), "CSV saved to %s", output_csv_.c_str());
  }
  if (shutdown_on_completion_) {
    rclcpp::shutdown();
  }
}

void ReplayNode::tick()
{
  if (finished_) {
    return;
  }
  const auto now = std::chrono::steady_clock::now();
  const std::chrono::duration<double> elapsed = now - last_wall_time_;
  last_wall_time_ = now;
  if (playback_rate_ > 0.0) {
    simulation_elapsed_ += elapsed.count() * playback_rate_;
  } else {
    simulation_elapsed_ = std::numeric_limits<double>::infinity();
  }
  const double target_time = start_time_ + simulation_elapsed_;
  while (imu_index_ < end_index_ && imu_[imu_index_].time <= target_time) {
    process_sample(imu_index_++);
  }
  if (imu_index_ >= end_index_) {
    finish();
  }
}
}  // namespace gnss_ins_sim
