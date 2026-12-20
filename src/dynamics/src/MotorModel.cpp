// MotorModel.cpp — thrust and torque from motor speeds.
// Implements Phase 2 Section 6.3 exactly:
//   F_thrust_body = [0, 0, -T_total]^T,  T_total = c_thrust * Σ Ω_i²
//   τ_x = d · c_thrust · (Ω3² + Ω4² − Ω1² − Ω2²)
//   τ_y = d · c_thrust · (Ω1² − Ω2² − Ω3² + Ω4²)
//   τ_z = c_torque     · (Ω1² − Ω2² + Ω3² − Ω4²)
// with d = arm_length / sqrt(2) and each Ω_i clamped to [0, max_motor_speed].

#include "../include/sim/dynamics/MotorModel.hpp"

#include <algorithm>
#include <cmath>

using namespace std;
using namespace Eigen;

namespace sim::dynamics {
MotorOutput compute_motor_output(const array<double, 4> &motor_speeds,
                                 const VehicleParams &params) {

  double omega2[4];
  for (int i = 0; i < 4; i++) {
    const double omega = clamp(motor_speeds[i], 0.0, params.max_motor_speed);
    omega2[i] = omega * omega;
  }

  const double T_total =
      params.c_thrust * (omega2[0] + omega2[1] + omega2[2] + omega2[3]);

  const double d = params.arm_length / sqrt(2.0);

  MotorOutput out;
  out.force_body = Vector3d(0.0, 0.0, -T_total);

  out.torque_body.x() =
      d * params.c_thrust * (omega2[2] + omega2[3] - omega2[0] - omega2[1]);

  out.torque_body.y() =
      d * params.c_thrust * (omega2[0] - omega2[1] - omega2[2] + omega2[3]);

  out.torque_body.z() =
      params.c_torque * (omega2[0] - omega2[1] + omega2[2] - omega2[3]);

  return out;
}
} // namespace sim::dynamics