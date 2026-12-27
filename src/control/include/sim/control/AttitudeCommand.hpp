#pragma once

namespace sim::control {

/// Commanded attitude and angular rates for the attitude controller.
struct AttitudeCommand {
  double roll_cmd = 0.0;       // rad
  double pitch_cmd = 0.0;      // rad
  double yaw_cmd = 0.0;        // rad
  double roll_rate_cmd = 0.0;  // rad/s
  double pitch_rate_cmd = 0.0; // rad/s
  double yaw_rate_cmd = 0.0;   // rad/s
  double total_thrust = 0.0;   // N, collective thrust command
};

} // namespace sim::control