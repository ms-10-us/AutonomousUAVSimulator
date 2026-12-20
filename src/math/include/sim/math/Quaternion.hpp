#pragma once

#include "Vec3.hpp"

namespace sim::math {

class Quaternion {
public:
  Quaternion();
  Quaternion(double w, double x, double y, double z);

  static Quaternion from_euler(double roll, double pitch, double yaw);
  Vec3 rotate(const Vec3& vector) const;

private:
  double w_;
  double x_;
  double y_;
  double z_;
};

}  // namespace sim::math