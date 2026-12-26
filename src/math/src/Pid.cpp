#include "../include/sim/math/Pid.hpp"

using namespace std;
using namespace sim::math;

Pid::Pid(Gains gains, double out_min, double out_max)
    : gains_(gains), out_min_(out_min), out_max_(out_max) {
  if (out_min_ > out_max_) {
    swap(out_min_, out_max_);
  }
}

void Pid::reset() {
  integral_ = 0.0;
  prev_measurements_ = 0.0;
  last_output_ = 0.0;
  initialized_ = false;
}

void Pid::set_gains(Gains gains) { gains_ = gains; }

double Pid::update(double setpoint, double measurement, double dt) {
  if (dt < 0.0 || isnan(dt) || isinf(dt)) {
    return last_output_;
  }

  const double error = setpoint - measurement;

  const double p_term = gains_.kp * error;

  double d_term = 0.0;
  if (initialized_) {
    const double d_measurement = (measurement - prev_measurements_) / dt;
    d_term = gains_.kd * d_measurement;
  } else {
    initialized_ = true;
  }
  prev_measurements_ = measurement;

  integral_ += gains_.ki * error * dt;

  const double max_i = out_max_ - (p_term + d_term);
  const double min_i = out_min_ - (p_term + d_term);

  if (max_i > min_i) {
    clamp(integral_, min_i, max_i);
  } else {
    integral_ = 0.0;
  }

  const double raw_output = p_term + integral_ + d_term;
  last_output_ = clamp(raw_output, out_min_, out_max_);

  return last_output_;
}