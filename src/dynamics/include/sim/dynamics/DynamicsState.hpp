#pragma once
#include <Eigen/Dense>
#include <Eigen/Geometry>

using namespace Eigen;

namespace sim::dynamics {

struct DynamicsState {
  Vector3d position_ned; // m
  Vector3d velocity_ned; // m/s
  Quaterniond attitude;  // q_B_to_NED, unit
  Vector3d omega_body;   // rad/s

  static DynamicsState rest_at(Vector3d pos_ned) {
    return DynamicsState{pos_ned, Vector3d::Zero(), Quaterniond::Identity(),
                         Vector3d::Zero()};
  }
};
} // namespace sim::dynamics