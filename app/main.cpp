// app/main.cpp — Phase 2 free-fall demo.
// Runs 1 s of free fall from 100 m, prints final state and compares to
// analytic.
#include <cmath>
#include <iomanip>
#include <iostream>

#include "../src/dynamics/include/sim/dynamics/ActuatorCommands.hpp"
#include "../src/dynamics/include/sim/dynamics/DynamicsModel.hpp"
#include "../src/dynamics/include/sim/dynamics/DynamicsState.hpp"
#include "../src/dynamics/include/sim/dynamics/VehicleParams.hpp"

using namespace sim::dynamics;
using namespace Eigen;
using namespace std;

int main() {
  VehicleParams params;
  params.mass = 1.0;
  params.inertia = Matrix3d::Zero();
  params.inertia(0, 0) = 0.02;
  params.inertia(1, 1) = 0.02;
  params.inertia(2, 2) = 0.04;
  params.arm_length = 0.20;
  params.c_thrust = 1.0e-5;
  params.c_torque = 2.0e-7;
  params.max_motor_speed = 1200.0;
  params.drag_linear = Matrix3d::Zero(); // no drag for demo
  params.gravity_ned = Vector3d(0.0, 0.0, 9.80665);

  DynamicsModel model(params);

  DynamicsState state = DynamicsState::rest_at(Vector3d(0.0, 0.0, -100.0));
  const ActuatorCommands cmd{{0.0, 0.0, 0.0, 0.0}};

  const double dt = 0.005;
  const int steps = 200; // 1.0 s
  for (int i = 0; i < steps; ++i)
    state = model.step(state, cmd, dt);

  const double t = steps * dt;
  const double g = 9.80665;
  const double evz = g * t;
  const double epz = -100.0 + 0.5 * g * t * t;

  cout << "uav_sim v0.1.0 — Phase 2 free-fall demo\n";
  cout << fixed << setprecision(6);
  cout << "t = " << t << " s\n";
  cout << "position_ned = (" << state.position_ned.x() << ", "
       << state.position_ned.y() << ", " << state.position_ned.z() << ") m\n";
  cout << "velocity_ned = (" << state.velocity_ned.x() << ", "
       << state.velocity_ned.y() << ", " << state.velocity_ned.z() << ") m/s\n";
  cout << "expected_z   = " << epz << " m\n";
  cout << "expected_vz  = " << evz << " m/s\n";
  cout << "|z  - z_exp|  = " << abs(state.position_ned.z() - epz) << " m\n";
  cout << "|vz - vz_exp| = " << abs(state.velocity_ned.z() - evz) << " m/s\n";
  return 0;
}