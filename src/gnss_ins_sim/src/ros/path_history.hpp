#pragma once

#include <cstddef>
#include <deque>
#include <stdexcept>
#include <utility>

#include <nav_msgs/msg/path.hpp>

namespace gnss_ins_sim::ros
{
// Appending at IMU rate costs O(1). Only build a contiguous ROS message at
// publication time, after applying the independent point and publish strides.
class PathHistory
{
public:
  explicit PathHistory(std::size_t capacity) : capacity_(capacity)
  {
    if (!capacity) {throw std::invalid_argument("path_max_points must be positive");}
  }

  void clear() {poses_.clear();}

  void append(geometry_msgs::msg::PoseStamped pose)
  {
    if (poses_.size() == capacity_) {poses_.pop_front();}
    poses_.push_back(std::move(pose));
  }

  nav_msgs::msg::Path message(const builtin_interfaces::msg::Time & stamp) const
  {
    nav_msgs::msg::Path path;
    path.header.frame_id = "map";
    path.header.stamp = stamp;
    path.poses.assign(poses_.begin(), poses_.end());
    return path;
  }

private:
  std::size_t capacity_;
  std::deque<geometry_msgs::msg::PoseStamped> poses_;
};
}  // namespace gnss_ins_sim::ros
