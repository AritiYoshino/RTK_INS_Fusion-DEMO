#pragma once

#include <Eigen/Geometry>

#include "gnss_ins_sim/common/types.hpp"

namespace gnss_ins_sim
{
Eigen::Vector3d geodetic_to_ecef(double latitude_deg, double longitude_deg, double height);
Geodetic ecef_to_geodetic(const Eigen::Vector3d & ecef);
Eigen::Matrix3d ecef_to_ned_rotation(double latitude_deg, double longitude_deg);
Eigen::Quaterniond attitude_from_rpy_deg(const Eigen::Vector3d & rpy_deg);
const Eigen::Matrix3d & ned_to_enu_matrix();
const Eigen::Matrix3d & frd_to_flu_matrix();
Eigen::Quaterniond rotation_to_ros_enu_flu(const Eigen::Quaterniond & q_ned_frd);
Eigen::Vector3d ned_to_enu(const Eigen::Vector3d & value);
Eigen::Vector3d frd_to_flu(const Eigen::Vector3d & value);

class LocalNed
{
public:
  explicit LocalNed(const GnssSample & origin);
  Eigen::Vector3d to_ned(double latitude, double longitude, double height) const;
  Geodetic from_ned(const Eigen::Vector3d & ned) const;
  const Eigen::Vector3d & origin_ecef() const {return origin_ecef_;}
  const Eigen::Matrix3d & ecef_to_ned() const {return ecef_to_ned_;}

private:
  Eigen::Vector3d origin_ecef_;
  Eigen::Matrix3d ecef_to_ned_;
};
}  // namespace gnss_ins_sim
