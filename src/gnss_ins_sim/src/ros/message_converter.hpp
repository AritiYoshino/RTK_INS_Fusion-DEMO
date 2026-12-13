#pragma once

#include "gnss_ins_sim/fusion/fusion_engine.hpp"

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>

namespace gnss_ins_sim::ros
{
using Stamp = builtin_interfaces::msg::Time;
using Imu = sensor_msgs::msg::Imu;
using Fix = sensor_msgs::msg::NavSatFix;
using Odometry = nav_msgs::msg::Odometry;

Stamp stamp_for_seconds(double seconds);
ImuReading from_imu(const Imu & message);
GnssSample from_fix(const Fix & message);
geometry_msgs::msg::PoseStamped to_pose(const InsState & state, const Stamp & stamp);
Odometry to_odometry(const InsState & state, const Stamp & stamp, const std::string & child_frame,
                     const Matrix15d * covariance = nullptr);
Fix to_fix(const Geodetic & position, const Odometry & odometry);
}  // namespace gnss_ins_sim::ros
