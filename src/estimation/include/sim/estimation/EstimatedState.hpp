#pragma once

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include "../../../../dynamics/include/sim/dynamics/DynamicsState.hpp"
#include "../../../../math/include/sim/math/Quaternion.hpp"

using namespace Eigen;
using namespace sim::dynamics;
using namespace sim::math;

namespace sim::estimation {
struct EstimatedState {
  double timestamp = 0.0;
  Vector3d position_ned;
  Vector3d velocity_ned;
  Quaterniond attitude;
  Vector3d angular_rate_body;

  // Sensor bias estimates
  Vector3d gyro_bias;
  Vector3d accel_bias;

  static EstimatedState from_dynamics(const DynamicsState &s, double t) {
    EstimatedState est;
    est.timestamp = t;
    est.position_ned = s.position_ned;
    est.velocity_ned = s.velocity_ned;
    est.attitude = s.attitude;
    est.angular_rate_body = s.omega_body;
    est.gyro_bias.setZero();
    est.accel_bias.setZero();
    return est;
  }
};

} // namespace sim::estimation