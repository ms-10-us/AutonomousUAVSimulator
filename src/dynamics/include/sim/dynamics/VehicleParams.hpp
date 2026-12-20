#pragma once
#include <Eigen/Dense>

using namespace Eigen;

namespace sim::dynamics {

struct VehicleParams {
  double mass;      // kg
  Matrix3d inertia; // kg·m²

  double arm_length;      // m
  double c_thrust;        // N . s^2
  double c_torque;        // N.m.s^2
  double max_motor_speed; // rad/s

  Matrix3d drag_linear; // N·s/m

  Vector3d gravity_ned; // m/s²
};

} // namespace sim::dynamics
