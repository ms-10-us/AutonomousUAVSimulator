#pragma once

#include <algorithm>
#include <cmath>

namespace sim::math {
struct Gains {
  double kp, ki, kd;
};

class Pid {

public:
  Pid(Gains gains, double out_min, double out_max);
  void reset();
  double update(double setpoint, double measurement, double dt);
  void set_gains(Gains gains);

private:
  Gains gains_;
  double out_min_;
  double out_max_;

  double integral_;
  double prev_measurements_;
  double last_output_;
  bool initialized_;
};

} // namespace sim::math
