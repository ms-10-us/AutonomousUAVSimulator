#pragma once

#include "Vec3.hpp"


namespace sim::math {
struct EulerAngles {
  double roll;
  double pitch;
  double yaw;
};

double wrap_to_pi(double angle);

class Quaternion {
public:
  Quaternion();
  Quaternion(double w, double x, double y, double z);

  static Quaternion from_euler(double roll, double pitch, double yaw);
  double w() const;
  double x() const;
  double y() const;
  double z() const;
  void normalize();
  EulerAngles to_euler() const;
  Vec3 rotate(const Vec3 &vector) const;

private:
  double w_;
  double x_;
  double y_;
  double z_;
};

} // namespace sim::math