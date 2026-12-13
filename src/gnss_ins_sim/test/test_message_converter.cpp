#include "message_converter.hpp"
#include "path_history.hpp"

#include <gtest/gtest.h>

namespace gnss_ins_sim::ros
{
TEST(PathHistory, RetainsTheMostRecentPointsInOrder)
{
  EXPECT_THROW(PathHistory{0}, std::invalid_argument);
  PathHistory path(2);
  for (int i = 1; i <= 3; ++i) {path.append(to_pose(InsState{}, stamp_for_seconds(i)));}
  const auto message = path.message(stamp_for_seconds(4));
  EXPECT_EQ(message.header.frame_id, "map");
  EXPECT_EQ(message.header.stamp.sec, 4);
  ASSERT_EQ(message.poses.size(), 2u);
  EXPECT_EQ(message.poses.front().header.stamp.sec, 2);
  EXPECT_EQ(message.poses.back().header.stamp.sec, 3);
}

TEST(MessageConverter, PoseInMapTwistInBody)
{
  InsState state;
  state.position_ned = {2, 3, 4};
  state.velocity_ned = {0.4, 0.0, 0.0};
  Matrix15d p = Matrix15d::Zero();
  p.diagonal().head<9>() << 1, 2, 3, 4, 5, 6, 0.1, 0.2, 0.3;
  auto odom = to_odometry(state, stamp_for_seconds(1.4), "base_link", &p);
  EXPECT_EQ(odom.header.frame_id, "map");
  EXPECT_EQ(odom.child_frame_id, "base_link");
  EXPECT_DOUBLE_EQ(odom.pose.pose.position.x, 3.0);
  EXPECT_DOUBLE_EQ(odom.pose.pose.position.y, 2.0);
  EXPECT_DOUBLE_EQ(odom.pose.pose.position.z, -4.0);
  EXPECT_DOUBLE_EQ(odom.twist.twist.linear.x, 0.4);
  EXPECT_DOUBLE_EQ(odom.twist.twist.linear.y, 0.0);
  EXPECT_DOUBLE_EQ(odom.pose.covariance[0], 2.0);
  EXPECT_DOUBLE_EQ(odom.twist.covariance[0], 4.0);
  EXPECT_DOUBLE_EQ(odom.twist.covariance[7], 5.0 + 0.16 * 0.3);
  const auto fix = to_fix({30, 10, 2}, odom);
  EXPECT_EQ(fix.header.stamp.nanosec, 400000000u);
  EXPECT_TRUE(from_fix(fix).sigma_lat_lon_height.isApprox(Eigen::Vector3d(1, std::sqrt(2), std::sqrt(3))));
  state.q_ned_frd = attitude_from_rpy_deg({0, 0, 90});
  odom = to_odometry(state, Stamp{}, "base_link_truth", &p);
  EXPECT_NEAR(odom.twist.twist.linear.x, 0.0, 1e-12);
  EXPECT_NEAR(odom.twist.twist.linear.y, 0.4, 1e-12);
  EXPECT_NEAR(odom.twist.covariance[7], 4.0, 1e-12);
}

TEST(MessageConverter, ChangesFluToFrdWithoutScalingRates)
{
  Imu imu;
  imu.header.stamp = stamp_for_seconds(0.25);
  imu.angular_velocity.y = 0.02;
  imu.linear_acceleration.z = 9.80665;
  auto sample = from_imu(imu);
  EXPECT_DOUBLE_EQ(sample.time, 0.25);
  EXPECT_DOUBLE_EQ(sample.angular_rate_frd.y(), -0.02);
  EXPECT_DOUBLE_EQ(sample.specific_force_frd.z(), -9.80665);
}
}  // namespace gnss_ins_sim::ros
