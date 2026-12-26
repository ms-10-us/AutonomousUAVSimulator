// app/main.cpp — Phase 2 free-fall demo.
// Runs 1 s of free fall from 100 m, prints final state and compares to
// analytic.
#include <cmath>
#include <iomanip>
#include <iostream>

#include "../src/control/include/sim/control/AttitudeController.hpp"
#include "../src/dynamics/include/sim/dynamics/ActuatorCommands.hpp"
#include "../src/dynamics/include/sim/dynamics/DynamicsModel.hpp"
#include "../src/dynamics/include/sim/dynamics/DynamicsState.hpp"
#include "../src/dynamics/include/sim/dynamics/VehicleParams.hpp"

using namespace sim::dynamics;
using namespace sim::control;
using namespace Eigen;
using namespace std;

VehicleParams demo_params() {
  VehicleParams params;
  params.mass = 1.0;
  params.inertia = Matrix3d::Zero();
  params.inertia(0, 0) = 0.02; // Ixx
  params.inertia(1, 1) = 0.02; // Iyy
  params.inertia(2, 2) = 0.04; // Izz
  params.arm_length = 0.20;
  params.c_thrust = 1.0e-5;
  params.c_torque = 2.0e-7;
  params.max_motor_speed = 1200.0;
  params.drag_linear = Matrix3d::Zero();
  params.gravity_ned = Vector3d(0.0, 0.0, 9.80665);
  return params;
}

int main() {
  VehicleParams params = demo_params();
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

  // =====================================================================
  // Part 2: Attitude step-response demo
  // =====================================================================

  AttitudeController controller(params);
  controller.set_gains(
      // Angle loops (outer): rad/s per rad of error
      4.0, 0.0, 0.0, // roll   kp, ki, kd
      4.0, 0.0, 0.0, // pitch  kp, ki, kd
      2.0, 0.0, 0.0, // yaw    kp, ki, kd
      // Rate loops (inner): N·m per (rad/s)
      0.10, 0.0, 0.0, // roll rate kp, ki, kd
      0.10, 0.0, 0.0, // pitch rate kp, ki, kd
      0.05, 0.0, 0.0  // yaw rate kp, ki, kd)
  );

  const double hover_thrust = params.mass * abs(params.gravity_ned.z());

  cout << "=== Phase 2 attitude step-response demo ===\n";
  cout << fixed << setprecision(4);
  cout << "t(s)   roll(deg) pitch(deg) yaw(deg) | p(rad/s) q(rad/s) r(rad/s)\n";
  cout << "       cmd      cmd      cmd      |  act     act     act\n";

  double roll_cmd = 0.0, pitch_cmd = 0.0, yaw_cmd = 0.0;
  for (int i = 0; i < steps; i++) {
    const double t = i * dt;

    if (t >= 0.5) {
      roll_cmd = 0.3;
    }
    if (t >= 1.0) {
      pitch_cmd = -0.2;
    }
    if (t >= 1.5) {
      yaw_cmd = 0.5;
    }

    AttitudeCommand acmd;
    acmd.roll_cmd = roll_cmd;
    acmd.pitch_cmd = pitch_cmd;
    acmd.yaw_cmd = yaw_cmd;
    acmd.total_thrust = hover_thrust;

    AttitudeOutput out = controller.update(acmd, state, dt);
    state = model.step(state, out.commands, dt);

    const EulerAngles angles = state.attitude.to_euler();
    const Vector3d &w = state.omega_body;

    if (i % 20 == 0) { // print every 0.1 s
      cout << setw(5) << t << "  " << setw(8) << angles.roll * 180.0 / M_PI
           << " " << setw(8) << angles.pitch * 180.0 / M_PI << " " << setw(8)
           << angles.yaw * 180.0 / M_PI << " | " << setw(8) << w.x() << " "
           << setw(8) << w.y() << " " << setw(8) << w.z() << "\n";
    }

    const EulerAngles final_angles = state.attitude.to_euler();
    cout << "\nFinal attitude error (deg):\n";
    cout << "  roll : " << (final_angles.roll - roll_cmd) * 180.0 / M_PI
         << "\n";
    cout << "  pitch: " << (final_angles.pitch - pitch_cmd) * 180.0 / M_PI
         << "\n";
    cout << "  yaw  : " << (final_angles.yaw - yaw_cmd) * 180.0 / M_PI << "\n";
    cout << "Final body rates (rad/s): " << state.omega_body.x() << ", "
         << state.omega_body.y() << ", " << state.omega_body.z() << "\n";
  }

  return 0;
}