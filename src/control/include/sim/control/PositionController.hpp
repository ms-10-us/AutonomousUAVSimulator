#pragma once

#include <array>

#include "../../../../dynamics/include/sim/dynamics/DynamicsState.hpp"
#include "../../../../dynamics/include/sim/dynamics/VehicleParams.hpp"
#include "../../../../math/include/sim/math/Pid.hpp"
#include "AttitudeCommand.hpp"

using namespace sim::dynamics;

namespace sim::control {
struct PositionCommand {
  double x_cmd = 0.0;
  double y_cmd = 0.0;
  double z_cmd = 0.0;
  double Vx_cmd = 0.0;
  double Vy_cmd = 0.0;
  double Vz_cmd = 0.0;
  double yaw_cmd = 0.0;
};

struct PositionOutput {
  AttitudeCommand attitude_cmd;
  double total_thrust;
  Vector3d accel_cmd_ned;
};

class PositionController {
public:
  PositionController(const VehicleParams &params);

  PositionOutput update(const PositionCommand &cmd, const DynamicsState &state,
                        double dt);

  void reset();

  void set_position_gains(double kp, double ki, double kd);

  void set_velocity_gains(double kp, double ki, double kd);

  void set_altitude_gains(double kp, double ki, double kd);

  void set_max_tilt(double rad);

private:
  const VehicleParams &params_;

  Pid x_pos_pid_;
  Pid y_pos_pid_;
  Pid z_pos_pid_;

  Pid x_vel_pid_;
  Pid y_vel_pid_;
  Pid z_vel_pid_;

  double max_tilt_ = 0.5;
};

} // namespace sim::control