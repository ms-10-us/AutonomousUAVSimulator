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
#include "sim/control/PositionController.hpp"

using namespace sim::dynamics;
using namespace sim::control;
using namespace Eigen;
using namespace std;

sim::math::EulerAngles to_euler(const Quaterniond &q) {
  const double w = q.w();
  const double x = q.x();
  const double y = q.y();
  const double z = q.z();

  sim::math::EulerAngles angles{};
  angles.roll =
      std::atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y));
  angles.pitch =
      std::asin(std::clamp(2.0 * (w * y - z * x), -1.0, 1.0));
  angles.yaw =
      std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
  return angles;
}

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

    const EulerAngles angles = to_euler(state.attitude);
    const Vector3d &w = state.omega_body;

    if (i % 20 == 0) { // print every 0.1 s
      cout << setw(5) << t << "  " << setw(8) << angles.roll * 180.0 / M_PI
           << " " << setw(8) << angles.pitch * 180.0 / M_PI << " " << setw(8)
           << angles.yaw * 180.0 / M_PI << " | " << setw(8) << w.x() << " "
           << setw(8) << w.y() << " " << setw(8) << w.z() << "\n";
    }

    const EulerAngles final_angles = to_euler(state.attitude);
    cout << "\nFinal attitude error (deg):\n";
    cout << "  roll : " << (final_angles.roll - roll_cmd) * 180.0 / M_PI
         << "\n";
    cout << "  pitch: " << (final_angles.pitch - pitch_cmd) * 180.0 / M_PI
         << "\n";
    cout << "  yaw  : " << (final_angles.yaw - yaw_cmd) * 180.0 / M_PI << "\n";
    cout << "Final body rates (rad/s): " << state.omega_body.x() << ", "
         << state.omega_body.y() << ", " << state.omega_body.z() << "\n";
  }

  PositionController position_controller(params);
  AttitudeController attitude_controller(params);

  position_controller.set_position_gains(1.0, 0.0, 0.0);
  position_controller.set_velocity_gains(3.0, 0.0, 0.0);
  position_controller.set_altitude_gains(2.0, 0.1, 0.0);
  position_controller.set_max_tilt(0.4);

  attitude_controller.set_gains(5.0, 0.0, 0.0,  // roll angle
                                5.0, 0.0, 0.0,  // pitch angle
                                3.0, 0.0, 0.0,  // yaw angle
                                0.15, 0.0, 0.0, // roll rate
                                0.15, 0.0, 0.0, // pitch rate
                                0.08, 0.0, 0.0  // yaw rate)
  );

  PositionCommand pcmd;
  pcmd.x_cmd = 0.0;
  pcmd.y_cmd = 0.0;
  pcmd.z_cmd = -5.0;
  pcmd.Vx_cmd = 0.0;
  pcmd.Vy_cmd = 0.0;
  pcmd.Vz_cmd = 0.0;
  pcmd.yaw_cmd = 0.0;

  DynamicsState stateDemo = DynamicsState::rest_at(Vector3d(0.0, 0.0, 0.0));

  cout << "=== Phase 3 position/altitude step-response demo ===\n";
  cout << fixed << setprecision(4);
  cout << "t(s)   x(m)   y(m)   z(m)   | vx vy vz | roll pitch yaw\n";

  for (int i = 0; i < steps; ++i) {
    const double t = i * dt;

    // Outer position controller -> attitude command + thrust.
    PositionOutput pout = position_controller.update(pcmd, stateDemo, dt);

    // Inner attitude controller -> motor speeds.
    AttitudeOutput aout =
        attitude_controller.update(pout.attitude_cmd, stateDemo, dt);

    stateDemo = model.step(stateDemo, aout.commands, dt);

    if (i % 100 == 0) { // every 0.5 s
      const EulerAngles angles = to_euler(stateDemo.attitude);
      cout << setw(5) << t << "  " << setw(7) << stateDemo.position_ned.x()
           << " " << setw(7) << stateDemo.position_ned.y() << " " << setw(7)
           << stateDemo.position_ned.z() << " | " << setw(5)
           << stateDemo.velocity_ned.x() << " " << setw(5)
           << stateDemo.velocity_ned.y() << " " << setw(5)
           << stateDemo.velocity_ned.z() << " | " << setw(7)
           << angles.roll * 180.0 / M_PI << " " << setw(7)
           << angles.pitch * 180.0 / M_PI << " " << setw(7)
           << angles.yaw * 180.0 / M_PI << "\n";
    }
  }

  cout << "\nFinal position error (m): x="
       << (pcmd.x_cmd - state.position_ned.x())
       << " y=" << (pcmd.y_cmd - state.position_ned.y())
       << " z=" << (pcmd.z_cmd - state.position_ned.z()) << "\n";

  return 0;
}