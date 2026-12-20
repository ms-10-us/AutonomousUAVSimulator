#pragma once
#include "VehicleParams.hpp"
#include <Eigen/Dense>
#include <array>

using namespace std;
using namespace Eigen;

namespace sim::dynamics {

struct MotorOutput {
  Vector3d force_body;
  Vector3d torque_body;
};

MotorOutput compute_motor_output(const array<double, 4> &motor_speeds,
                                 const VehicleParams &params);

} // namespace sim::dynamics