#include "../include/sim/plotting/SimulationPlotter.hpp"

#include <iomanip>
#include <iostream>

#include "../../control/include/sim/control/PositionController.hpp"
#include "../../navigation/include/sim/navigation/Navigator.hpp"

using namespace sim::plotting;

SimulationPlotter::SimulationPlotter()
    : logger_(DataLogger::instance()), plot_pos_x_(40, 200),
      plot_pos_y_(40, 200), plot_pos_z_(40, 200), plot_vel_x_(40, 200),
      plot_vel_y_(40, 200), plot_vel_z_(40, 200), plot_roll_(40, 200),
      plot_pitch_(40, 200), plot_yaw_(40, 200), plot_rate_p_(40, 200),
      plot_rate_q_(40, 200), plot_rate_r_(40, 200), plot_motor0_(40, 200),
      plot_motor1_(40, 200), plot_motor2_(40, 200), plot_motor3_(40, 200) {}

void SimulationPlotter::log_cycle(double t, const DynamicsState &true_state,
                                  const EstimatedState &est_state,
                                  const PositionCommand &pos_cmd,
                                  const AttitudeCommand &att_cmd,
                                  const ActuatorCommands &motor_cmd,
                                  const sim::navigation::Navigator *navigator) {

  logger_.log("true_pos_x", t, true_state.position_ned.x(), "m");
  logger_.log("true_pos_y", t, true_state.position_ned.y(), "m");
  logger_.log("true_pos_z", t, true_state.position_ned.z(), "m");
  logger_.log("true_vel_x", t, true_state.velocity_ned.x(), "m/s");
  logger_.log("true_vel_y", t, true_state.velocity_ned.y(), "m/s");
  logger_.log("true_vel_z", t, true_state.velocity_ned.z(), "m/s");

  double w = true_state.attitude.w();
  double x = true_state.attitude.x();
  double y = true_state.attitude.y();
  double z = true_state.attitude.z();
  double roll = std::atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y));
  double sinp = 2.0 * (w * y - z * x);
  sinp = std::clamp(sinp, -1.0, 1.0);
  double pitch = std::asin(sinp);
  double yaw = std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
  logger_.log("true_roll", t, roll, "rad");
  logger_.log("true_pitch", t, pitch, "rad");
  logger_.log("true_yaw", t, yaw, "rad");

  logger_.log("true_rate_p", t, true_state.omega_body.x(), "rad/s");
  logger_.log("true_rate_q", t, true_state.omega_body.y(), "rad/s");
  logger_.log("true_rate_r", t, true_state.omega_body.z(), "rad/s");

  logger_.log("est_pos_x", t, est_state.position_ned.x(), "m");
  logger_.log("est_pos_y", t, est_state.position_ned.y(), "m");
  logger_.log("est_pos_z", t, est_state.position_ned.z(), "m");
  logger_.log("est_vel_x", t, est_state.velocity_ned.x(), "m/s");
  logger_.log("est_vel_y", t, est_state.velocity_ned.y(), "m/s");
  logger_.log("est_vel_z", t, est_state.velocity_ned.z(), "m/s");

  logger_.log("err_pos_x", t,
              est_state.position_ned.x() - true_state.position_ned.x(), "m");
  logger_.log("err_pos_y", t,
              est_state.position_ned.y() - true_state.position_ned.y(), "m");
  logger_.log("err_pos_z", t,
              est_state.position_ned.z() - true_state.position_ned.z(), "m");

  logger_.log("cmd_pos_x", t, pos_cmd.x_cmd, "m");
  logger_.log("cmd_pos_y", t, pos_cmd.y_cmd, "m");
  logger_.log("cmd_pos_z", t, pos_cmd.z_cmd, "m");
  logger_.log("cmd_vel_x", t, pos_cmd.Vx_cmd, "m/s");
  logger_.log("cmd_vel_y", t, pos_cmd.Vy_cmd, "m/s");
  logger_.log("cmd_vel_z", t, pos_cmd.Vz_cmd, "m/s");
  logger_.log("cmd_yaw", t, pos_cmd.yaw_cmd, "rad");

  logger_.log("cmd_roll", t, att_cmd.roll_cmd, "rad");
  logger_.log("cmd_pitch", t, att_cmd.pitch_cmd, "rad");
  logger_.log("cmd_yaw_att", t, att_cmd.yaw_cmd, "rad");
  logger_.log("cmd_thrust", t, att_cmd.total_thrust, "N");

  for (int i = 0; i < 4; ++i) {
    logger_.log("motor_" + std::to_string(i), t, motor_cmd.motor_speeds[i],
                "rad/s");
  }

  last_t_ = t;
}

void SimulationPlotter::flush(const std::string &dir) const {
  logger_.flush(dir);

  std::vector<std::string> key_channels = {
      "true_pos_x",  "true_pos_y",  "true_pos_z", "true_vel_x", "true_vel_y",
      "true_vel_z",  "true_roll",   "true_pitch", "true_yaw",   "true_rate_p",
      "true_rate_q", "true_rate_r", "est_pos_x",  "est_pos_y",  "est_pos_z",
      "cmd_pos_x",   "cmd_pos_y",   "cmd_pos_z",  "cmd_roll",   "cmd_pitch",
      "cmd_yaw_att", "cmd_thrust",  "motor_0",    "motor_1",    "motor_2",
      "motor_3",
  };

  logger_.gnuplot_script(dir + "/plot_all.gnuplot", key_channels,
                         dir + "/plot_all.png");
}

void SimulationPlotter::draw_live() {
  if (!live_) {
    return;
  }
  static int call_count = 0;
  call_count++;

  int idx = call_count % 8;
  const char *labels[] = {"pos_x", "pos_y", "pos_z", "vel_x",
                          "vel_y", "roll",  "pitch", "yaw"};

  (void)idx;
  (void)labels;
}
