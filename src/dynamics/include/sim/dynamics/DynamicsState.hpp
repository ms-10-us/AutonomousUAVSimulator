#pragma once

#include "../../../../math/include/sim/math/Quaternion.hpp"

#include <Eigen/Dense>
#include <Eigen/Geometry>

using namespace Eigen;
using namespace sim::math;

namespace sim::dynamics {

struct DynamicsState {
  Vector3d position_ned;          // m
  Vector3d velocity_ned;          // m/s
  sim::math::Quaternion attitude; // q_B_to_NED, unit
  Vector3d omega_body;            // rad/s

  static DynamicsState rest_at(Vector3d pos_ned) {
    return DynamicsState{pos_ned, Vector3d::Zero(),
                         sim::math::Quaternion(1.0, 0.0, 0.0, 0.0),
                         Vector3d::Zero()};
  }
};
} // namespace sim::dynamics