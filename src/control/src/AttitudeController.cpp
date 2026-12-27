#include "../include/sim/control/AttitudeController.hpp"
#include "sim/math/Quaternion.hpp"

#include <cmath>
#include <numbers>

using namespace std;
using namespace sim::control;
using namespace sim::dynamics;

constexpr double kPi = numbers::pi;

AttitudeController::AttitudeController(const VehicleParams &params)
    : params_(params), roll_angle_pid_({1.0, 0.0, 0.0}, -10.0, 10.0),
      pitch_angle_pid_({1.0, 0.0, 0.0}, -10.0, 10.0),
      yaw_angle_pid_({1.0, 0.0, 0.0}, -10.0, 10.0),
      roll_rate_pid_({0.1, 0.0, 0.0}, -1.0, 1.0),
      pitch_rate_pid_({0.1, 0.0, 0.0}, -1.0, 1.0),
      yaw_rate_pid_({0.1, 0.0, 0.0}, -1.0, 1.0) {}

AttitudeOutput AttitudeController::update(const AttitudeCommand &cmd,
                                          const DynamicsState &state,
                                          double dt) {
  const double w = state.attitude.w();
  const double x = state.attitude.x();
  const double y = state.attitude.y();
  const double z = state.attitude.z();

  EulerAngles angles{};
  const double sinr_cosp = 2.0 * (w * x + y * z);
  const double cosr_cosp = 1.0 - 2.0 * (x * x + y * y);
  angles.roll = std::atan2(sinr_cosp, cosr_cosp);

  const double sinp_cosp = 2.0 * (w * y - z * x);
  angles.pitch = std::asin(std::clamp(sinp_cosp, -1.0, 1.0));

  const double siny_cosp = 2.0 * (w * z + x * y);
  const double cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
  angles.yaw = std::atan2(siny_cosp, cosy_cosp);

  const double roll_err = wrap_to_pi(cmd.roll_cmd - angles.roll);
  const double pitch_err = wrap_to_pi(cmd.pitch_cmd - angles.pitch);
  const double yaw_err = wrap_to_pi(cmd.yaw_cmd - angles.yaw);

  const double p_d = roll_angle_pid_.update(roll_err, 0.0, dt);
  const double q_d = pitch_angle_pid_.update(pitch_err, 0.0, dt);
  const double r_d = yaw_angle_pid_.update(yaw_err, 0.0, dt);

  const double p = state.omega_body.x();
  const double q = state.omega_body.y();
  const double r = state.omega_body.z();

  const double tau_x = roll_rate_pid_.update(p_d, p, dt);
  const double tau_y = pitch_rate_pid_.update(q_d, q, dt);
  const double tau_z = yaw_rate_pid_.update(r_d, r, dt);

  const array<double, 4> motor_speeds =
      mix(cmd.total_thrust, tau_x, tau_y, tau_z);

  AttitudeOutput out;
  out.commands.motor_speeds = motor_speeds;
  out.torque_body = Vector3d(tau_x, tau_y, tau_z);
  out.rate_command = Vector3d(p_d, q_d, r_d);

  return out;
}

void AttitudeController::reset() {
  roll_angle_pid_.reset();
  pitch_angle_pid_.reset();
  yaw_angle_pid_.reset();
  roll_rate_pid_.reset();
  pitch_rate_pid_.reset();
  yaw_rate_pid_.reset();
}

void AttitudeController::set_gains(double roll_kp, double roll_ki,
                                   double roll_kd, double pitch_kp,
                                   double pitch_ki, double pitch_kd,
                                   double yaw_kp, double yaw_ki, double yaw_kd,
                                   double roll_rate_kp, double roll_rate_ki,
                                   double roll_rate_kd, double pitch_rate_kp,
                                   double pitch_rate_ki, double pitch_rate_kd,
                                   double yaw_rate_kp, double yaw_rate_ki,
                                   double yaw_rate_kd) {
  roll_angle_pid_.set_gains({roll_kp, roll_ki, roll_kd});
  pitch_angle_pid_.set_gains({pitch_kp, pitch_ki, pitch_kd});
  yaw_angle_pid_.set_gains({yaw_kp, yaw_ki, yaw_kd});
  roll_rate_pid_.set_gains({roll_rate_kp, roll_rate_ki, roll_rate_kd});
  pitch_rate_pid_.set_gains({pitch_rate_kp, pitch_rate_ki, pitch_rate_kd});
  yaw_rate_pid_.set_gains({yaw_rate_kp, yaw_rate_ki, yaw_rate_kd});
}

array<double, 4> AttitudeController::mix(double total_thrust, double tau_x,
                                         double tau_y, double tau_z) const {
  const double d = params_.arm_length / std::sqrt(2.0);

  // Squared-speed terms from the mixer equations.
  const double w_sum = total_thrust / params_.c_thrust;
  const double w_x = tau_x / (d * params_.c_thrust);
  const double w_y = tau_y / (d * params_.c_thrust);
  const double w_z = tau_z / params_.c_torque;

  double w[4];
  w[0] = (w_sum + w_y + w_z - w_x) / 4.0; // m1
  w[1] = (w_sum - w_y + w_z + w_x) / 4.0; // m2
  w[2] = (w_sum - w_y - w_z - w_x) / 4.0; // m3
  w[3] = (w_sum + w_y - w_z + w_x) / 4.0; // m4

  std::array<double, 4> out;
  for (int i = 0; i < 4; ++i) {
    const double omega2 = std::max(0.0, w[i]);
    const double omega = std::sqrt(omega2);
    out[i] = std::clamp(omega, 0.0, params_.max_motor_speed);
  }
  return out;
}
