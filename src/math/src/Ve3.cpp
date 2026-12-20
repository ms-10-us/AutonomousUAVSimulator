#include "sim/math/Vec3.hpp"

namespace sim::math {

Vec3::Vec3() : Vec3(0.0, 0.0, 0.0) {}

Vec3::Vec3(double x, double y, double z) : x_(x), y_(y), z_(z) {}

double Vec3::x() const { return x_; }
double Vec3::y() const { return y_; }
double Vec3::z() const { return z_; }

}  // namespace sim::math