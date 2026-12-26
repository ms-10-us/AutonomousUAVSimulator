#pragma once

#include <Eigen/Dense>
#include <array>

#include "../../../../dynamics/include/sim/dynamics/ActuatorCommands.hpp"
#include "../../../../dynamics/include/sim/dynamics/DynamicsState.hpp"
#include "../../../../dynamics/include/sim/dynamics/VehicleParams.hpp"
#include "../../../../math/include/sim/math/Pid.hpp"

using namespace std;
using namespace sim::dynamics;
using namespace sim::math;
using namespace Eigen;

namespace sim::control {

struct AttitudeCommand {
  double roll_cmd = 0.0;
  double pitch_cmd = 0.0;
  double yaw_cmd = 0.0;

  double roll_rate_cmd = 0.0;
  double pitch_rate_cmd = 0.0;
  double yaw_rate_cmd = 0.0;

  double total_thrust = 0.0;
};

struct AttitudeOutput {
  ActuatorCommands commands;
  Vector3d torque_body;
  Vector3d rate_command;
};

class AttitudeController {
public:
  explicit AttitudeController(const VehicleParams &params);

  AttitudeOutput update(const AttitudeCommand &cmd, const DynamicsState &state,
                        double dt);

  void reset();

  void set_gains(double roll_kp, double roll_ki, double roll_kd,
                 double pitch_kp, double pitch_ki, double pitch_kd,
                 double yaw_kp, double yaw_ki, double yaw_kd,
                 double roll_rate_kp, double roll_rate_ki, double roll_rate_kd,
                 double pitch_rate_kp, double pitch_rate_ki,
                 double pitch_rate_kd, double yaw_rate_kp, double yaw_rate_ki,
                 double yaw_rate_kd);

private:
  const VehicleParams &params_;

  Pid roll_angle_pid_;
  Pid pitch_angle_pid_;
  Pid yaw_angle_pid_;

  Pid roll_rate_pid_;
  Pid pitch_rate_pid_;
  Pid yaw_rate_pid_;

  array<double, 4> mix(double total_thrust, double tau_x, double tau_y,
                       double tau_z) const;
};

} // namespace sim::control