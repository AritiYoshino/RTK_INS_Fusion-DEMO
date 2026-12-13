#include "gnss_ins_sim/navigation/geodesy.hpp"

#include <algorithm>
#include <cmath>

namespace gnss_ins_sim
{
namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kWgs84A = 6378137.0;
constexpr double kWgs84F = 1.0 / 298.257223563;
constexpr double kWgs84E2 = kWgs84F * (2.0 - kWgs84F);
}  // namespace

Eigen::Vector3d geodetic_to_ecef(double latitude_deg, double longitude_deg, double height)
{
  const double latitude = latitude_deg * kPi / 180.0;
  const double longitude = longitude_deg * kPi / 180.0;
  const double sin_latitude = std::sin(latitude);
  const double n = kWgs84A / std::sqrt(1.0 - kWgs84E2 * sin_latitude * sin_latitude);
  return {
    (n + height) * std::cos(latitude) * std::cos(longitude),
    (n + height) * std::cos(latitude) * std::sin(longitude),
    (n * (1.0 - kWgs84E2) + height) * sin_latitude};
}

Geodetic ecef_to_geodetic(const Eigen::Vector3d & ecef)
{
  const double x = ecef.x();
  const double y = ecef.y();
  const double z = ecef.z();
  const double longitude = std::atan2(y, x);
  const double p = std::hypot(x, y);
  double latitude = std::atan2(z, p * (1.0 - kWgs84E2));
  double height = 0.0;
  for (int i = 0; i < 10; ++i) {
    const double sin_latitude = std::sin(latitude);
    const double n = kWgs84A / std::sqrt(1.0 - kWgs84E2 * sin_latitude * sin_latitude);
    height = p / std::max(std::abs(std::cos(latitude)), 1e-15) - n;
    const double next = std::atan2(z, p * (1.0 - kWgs84E2 * n / (n + height)));
    if (std::abs(next - latitude) < 1e-13) {
      latitude = next;
      break;
    }
    latitude = next;
  }
  const double sin_latitude = std::sin(latitude);
  const double n = kWgs84A / std::sqrt(1.0 - kWgs84E2 * sin_latitude * sin_latitude);
  height = p / std::max(std::abs(std::cos(latitude)), 1e-15) - n;
  return {latitude * 180.0 / kPi, longitude * 180.0 / kPi, height};
}

Eigen::Matrix3d ecef_to_ned_rotation(double latitude_deg, double longitude_deg)
{
  const double lat = latitude_deg * kPi / 180.0;
  const double lon = longitude_deg * kPi / 180.0;
  Eigen::Matrix3d rotation;
  rotation << -std::sin(lat) * std::cos(lon), -std::sin(lat) * std::sin(lon), std::cos(lat),
    -std::sin(lon), std::cos(lon), 0.0,
    -std::cos(lat) * std::cos(lon), -std::cos(lat) * std::sin(lon), -std::sin(lat);
  return rotation;
}

LocalNed::LocalNed(const GnssSample & origin)
: origin_ecef_(geodetic_to_ecef(origin.latitude, origin.longitude, origin.height)),
  ecef_to_ned_(ecef_to_ned_rotation(origin.latitude, origin.longitude)) {}

Eigen::Vector3d LocalNed::to_ned(double latitude, double longitude, double height) const
{
  return ecef_to_ned_ * (geodetic_to_ecef(latitude, longitude, height) - origin_ecef_);
}

Geodetic LocalNed::from_ned(const Eigen::Vector3d & ned) const
{
  return ecef_to_geodetic(origin_ecef_ + ecef_to_ned_.transpose() * ned);
}

Eigen::Quaterniond attitude_from_rpy_deg(const Eigen::Vector3d & rpy_deg)
{
  const double scale = kPi / 180.0;
  return Eigen::AngleAxisd(rpy_deg.z() * scale, Eigen::Vector3d::UnitZ()) *
         Eigen::AngleAxisd(rpy_deg.y() * scale, Eigen::Vector3d::UnitY()) *
         Eigen::AngleAxisd(rpy_deg.x() * scale, Eigen::Vector3d::UnitX());
}

const Eigen::Matrix3d & ned_to_enu_matrix()
{
  static const Eigen::Matrix3d rotation = (Eigen::Matrix3d() <<
    0.0, 1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, -1.0).finished();
  return rotation;
}

const Eigen::Matrix3d & frd_to_flu_matrix()
{
  static const Eigen::Matrix3d rotation = Eigen::Vector3d(1.0, -1.0, -1.0).asDiagonal();
  return rotation;
}

Eigen::Quaterniond rotation_to_ros_enu_flu(const Eigen::Quaterniond & q_ned_frd)
{
  return Eigen::Quaterniond(ned_to_enu_matrix() * q_ned_frd.toRotationMatrix() *
    frd_to_flu_matrix()).normalized();
}

Eigen::Vector3d ned_to_enu(const Eigen::Vector3d & value)
{
  return ned_to_enu_matrix() * value;
}

Eigen::Vector3d frd_to_flu(const Eigen::Vector3d & value)
{
  return frd_to_flu_matrix() * value;
}
}  // namespace gnss_ins_sim
