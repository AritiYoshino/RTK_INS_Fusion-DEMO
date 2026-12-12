#pragma once

#include <Eigen/Core>

namespace gnss_ins_sim
{
struct ImuSample
{
  double time;
  Eigen::Vector3d delta_angle;
  Eigen::Vector3d delta_velocity;
};

struct GnssSample
{
  double time;
  double latitude;
  double longitude;
  double height;
  Eigen::Vector3d sigma_lat_lon_height;
};

struct TruthSample
{
  double time;
  double latitude;
  double longitude;
  double height;
  Eigen::Vector3d velocity_ned;
  Eigen::Vector3d rpy_deg;
};

struct Geodetic
{
  double latitude;
  double longitude;
  double height;
};
}  // namespace gnss_ins_sim
