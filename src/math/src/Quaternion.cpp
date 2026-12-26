#include <cmath>
#include <numbers>

#include "../include/sim/math/Quaternion.hpp"
#include <algorithm>

using namespace std;
using namespace sim::math;

Quaternion::Quaternion() : w_(1.0), x_(0.0), y_(0.0), z_(0.0) {}

Quaternion::Quaternion(double w, double x, double y, double z)
    : w_(w), x_(x), y_(y), z_(z) {}

double sim::math::wrap_to_pi(double angle) {
  constexpr double pi = numbers::pi;
  constexpr double two_pi = 2.0 * pi;
  angle = fmod(angle + pi, two_pi);
  if (angle < 0.0) {
    angle += two_pi;
  }
  return angle - pi;
}

double Quaternion::w() const { return w_; }

double Quaternion::x() const { return x_; }

double Quaternion::y() const { return y_; }

double Quaternion::z() const { return z_; }

void Quaternion::normalize() {
  const double norm = sqrt(w_ * w_ + x_ * x_ + y_ * y_ + z_ * z_);
  if (norm <= 0.0) {
    w_ = 1.0;
    x_ = 0.0;
    y_ = 0.0;
    z_ = 0.0;
    return;
  }

  w_ /= norm;
  x_ /= norm;
  y_ /= norm;
  z_ /= norm;
}

EulerAngles Quaternion::to_euler() const {
  const double norm = sqrt(w_ * w_ + x_ * x_ + y_ * y_ + z_ * z_);
  if (norm <= 0.0) {
    return {0.0, 0.0, 0.0};
  }

  const double w = w_ / norm;
  const double x = x_ / norm;
  const double y = y_ / norm;
  const double z = z_ / norm;

  EulerAngles angles{};

  const double sinr_cosp = 2.0 * (w * x + y * z);
  const double cosr_cosp = 1.0 - 2.0 * (x * x + y * y);
  angles.roll = atan2(sinr_cosp, cosr_cosp);

  const double sinp = 2.0 * (w * y - z * x);
  angles.pitch = asin(clamp(sinp, -1.0, 1.0));

  const double siny_cosp = 2.0 * (w * z + x * y);
  const double cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
  angles.yaw = atan2(siny_cosp, cosy_cosp);

  return angles;
}
