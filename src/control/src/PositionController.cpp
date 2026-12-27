#include "../include/sim/control/PositionController.hpp"

#include <cmath>
#include <numbers>

#include "../../dynamics/include/sim/dynamics/VehicleParams.hpp"
#include "../include/sim/control/AttitudeCommand.hpp"

using namespace std;
using namespace sim::control;

constexpr double kPi = numbers::pi;

PositionController::PositionController(const VehicleParams &params)
    : params_(params), x_pos_pid_({0.0, 0.0, 0.0}, -5.0, 5.0),
      y_pos_pid_({0.0, 0.0, 0.0}, -5.0, 5.0),
      z_pos_pid_({0.0, 0.0, 0.0}, -5.0, 5.0),
      x_vel_pid_({0.0, 0.0, 0.0}, -15.0, 15.0),
      y_vel_pid_({0.0, 0.0, 0.0}, -15.0, 15.0),
      z_vel_pid_({0.0, 0.0, 0.0}, -15.0, 15.0) {}

PositionOutput PositionController::update(const PositionCommand &cmd,
                                          const DynamicsState &state,
                                          double dt) {
  const double vx_d = x_pos_pid_.update(cmd.x_cmd, state.position_ned.x(), dt);
  const double vy_d = y_pos_pid_.update(cmd.y_cmd, state.position_ned.y(), dt);
  const double vz_d = z_pos_pid_.update(cmd.z_cmd, state.position_ned.z(), dt);

  const double ax_d = x_vel_pid_.update(vx_d, state.velocity_ned.x(), dt);
  const double ay_d = y_vel_pid_.update(vy_d, state.velocity_ned.y(), dt);
  const double az_d = z_vel_pid_.update(vz_d, state.velocity_ned.z(), dt);

  const Vector3d gravity = params_.gravity_ned;
  const Vector3d force_needed =
      params_.mass * (Vector3d(ax_d, ay_d, az_d) - gravity);

  const double thrust_needed = force_needed.norm();

  Vector3d thrust_dir_ned = force_needed.normalized();

  const double cosph =
      std::sqrt(std::max(0.0, 1.0 - thrust_dir_ned.x() * thrust_dir_ned.x()));
  double pitch_cmd = std::asin(std::clamp(thrust_dir_ned.x(), -1.0, 1.0));
  double roll_cmd = std::atan2(-thrust_dir_ned.y(), -thrust_dir_ned.z());

  // Clamp tilt for safety.
  roll_cmd = std::clamp(roll_cmd, -max_tilt_, max_tilt_);
  pitch_cmd = std::clamp(pitch_cmd, -max_tilt_, max_tilt_);

  // Total thrust: project force_needed onto the thrust axis.
  // When tilted, the vertical component needed is larger by 1/(cos*cos).
  const double total_thrust = thrust_needed;

  // Yaw command passes through directly.
  const double yaw_cmd = cmd.yaw_cmd;

  PositionOutput out;
  out.attitude_cmd.roll_cmd = roll_cmd;
  out.attitude_cmd.pitch_cmd = pitch_cmd;
  out.attitude_cmd.yaw_cmd = yaw_cmd;
  out.attitude_cmd.total_thrust = total_thrust;
  out.total_thrust = total_thrust;
  out.accel_cmd_ned = Vector3d(ax_d, ay_d, az_d);
  return out;
}

void PositionController::reset() {
  x_pos_pid_.reset();
  y_pos_pid_.reset();
  z_pos_pid_.reset();
  x_vel_pid_.reset();
  y_vel_pid_.reset();
  z_vel_pid_.reset();
}

void PositionController::set_position_gains(double kp, double ki, double kd) {
  x_pos_pid_.set_gains({kp, ki, kd});
  y_pos_pid_.set_gains({kp, ki, kd});
  z_pos_pid_.set_gains({kp, ki, kd});
}

void PositionController::set_velocity_gains(double kp, double ki, double kd) {
  x_vel_pid_.set_gains({kp, ki, kd});
  y_vel_pid_.set_gains({kp, ki, kd});
  z_vel_pid_.set_gains({kp, ki, kd});
}

void PositionController::set_altitude_gains(double kp, double ki, double kd) {
  z_pos_pid_.set_gains({kp, ki, kd});
  z_vel_pid_.set_gains({kp, ki, kd});
}

void PositionController::set_max_tilt(double rad) { max_tilt_ = rad; }
