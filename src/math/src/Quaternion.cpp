#include "sim/math/Quaternion.hpp"

#include <cmath>

namespace sim::math {

Quaternion::Quaternion() : Quaternion(1.0, 0.0, 0.0, 0.0) {}

Quaternion::Quaternion(double w, double x, double y, double z)
    : w_(w), x_(x), y_(y), z_(z) {}

Quaternion Quaternion::from_euler(double roll, double pitch, double yaw) {
  const double cr = std::cos(roll * 0.5);
  const double sr = std::sin(roll * 0.5);
  const double cp = std::cos(pitch * 0.5);
  const double sp = std::sin(pitch * 0.5);
  const double cy = std::cos(yaw * 0.5);
  const double sy = std::sin(yaw * 0.5);

  return Quaternion(
      cr * cp * cy + sr * sp * sy,
      sr * cp * cy - cr * sp * sy,
      cr * sp * cy + sr * cp * sy,
      cr * cp * sy - sr * sp * cy);
}

Vec3 Quaternion::rotate(const Vec3& vector) const {
  const double inverse_norm =
      1.0 / std::sqrt(w_ * w_ + x_ * x_ + y_ * y_ + z_ * z_);
  const double w = w_ * inverse_norm;
  const double x = x_ * inverse_norm;
  const double y = y_ * inverse_norm;
  const double z = z_ * inverse_norm;

  const double tx = 2.0 * (y * vector.z() - z * vector.y());
  const double ty = 2.0 * (z * vector.x() - x * vector.z());
  const double tz = 2.0 * (x * vector.y() - y * vector.x());

  return Vec3(
      vector.x() + w * tx + y * tz - z * ty,
      vector.y() + w * ty + z * tx - x * tz,
      vector.z() + w * tz + x * ty - y * tx);
}

}  // namespace sim::math