#pragma once

namespace sim::math {

class Vec3 {
public:
  Vec3();
  Vec3(double x, double y, double z);

  double x() const;
  double y() const;
  double z() const;

private:
  double x_;
  double y_;
  double z_;
};

}  // namespace sim::math