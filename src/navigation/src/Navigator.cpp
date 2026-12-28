#include "../include/sim/navigation/Navigator.hpp"

#include <algorithm>
#include <cmath>

using namespace sim::control;

namespace sim::navigation {

Navigator::Navigator() = default;

void Navigator::load_mission(const WaypointMission &mission) {
  wp_manager_.load_mission(mission);
  has_prev_cmd_ = false;
}

void Navigator::start() { wp_manager_.start(); }

void Navigator::pause() { wp_manager_.pause(); }

void Navigator::resume() { wp_manager_.resume(); }

Navigator::UpdateResult Navigator::update(const EstimatedState &state,
                                          double dt) {
  const auto wp_result = wp_manager_.update(state, dt);
  PositionCommand cmd = wp_result.cmd;

  // Rate-limit the command to avoid discontinuities.
  cmd = rate_limit(cmd, dt);

  // Clamp horizontal speed.
  double hspd = std::hypot(cmd.Vx_cmd, cmd.Vy_cmd);
  if (hspd > max_speed_ && hspd > 0.0) {
    double scale = max_speed_ / hspd;
    cmd.Vx_cmd *= scale;
    cmd.Vy_cmd *= scale;
  }

  // Clamp vertical rate.
  cmd.Vz_cmd = std::clamp(cmd.Vz_cmd, -max_vertical_rate_, max_vertical_rate_);

  Navigator::UpdateResult result;
  result.cmd = wp_result.cmd;
  result.status = wp_result.status;
  result.current_wp_index = wp_result.current_wp_index;
  result.progress = wp_result.progress;

  return result;
}

PositionCommand Navigator::rate_limit(const PositionCommand &cmd, double dt) {
  PositionCommand out = cmd;

  if (!has_prev_cmd_) {
    out = cmd;
    prev_cmd_ = cmd;
    has_prev_cmd_ = true;
    return out;
  }

  // Limit position command jumps (max 5 m/s equivalent).
  double max_pos_step = 5.0 * dt;
  double dx = cmd.x_cmd - prev_cmd_.x_cmd;
  double dy = cmd.y_cmd - prev_cmd_.y_cmd;
  double dz = cmd.z_cmd - prev_cmd_.z_cmd;
  double step = std::sqrt(dx * dx + dy * dy + dz * dz);
  if (step > max_pos_step) {
    double scale = max_pos_step / step;
    out.x_cmd = prev_cmd_.x_cmd + dx * scale;
    out.y_cmd = prev_cmd_.y_cmd + dy * scale;
    out.z_cmd = prev_cmd_.z_cmd + dz * scale;
  }

  // Limit velocity command jumps (max 3 m/s² equivalent accel).
  double max_vel_step = 3.0 * dt;
  double dvx = cmd.Vx_cmd - prev_cmd_.Vx_cmd;
  double dvy = cmd.Vy_cmd - prev_cmd_.Vy_cmd;
  double dvz = cmd.Vz_cmd - prev_cmd_.Vz_cmd;
  double dvel = std::sqrt(dvx * dvx + dvy * dvy + dvz * dvz);
  if (dvel > max_vel_step) {
    double scale = max_vel_step / dvel;
    out.Vx_cmd = prev_cmd_.Vx_cmd + dvx * scale;
    out.Vy_cmd = prev_cmd_.Vy_cmd + dvy * scale;
    out.Vz_cmd = prev_cmd_.Vz_cmd + dvz * scale;
  }

  // Limit yaw jump (max 2 rad/s).
  double max_yaw_step = 2.0 * dt;
  double dyaw = cmd.yaw_cmd - prev_cmd_.yaw_cmd;
  dyaw = std::atan2(std::sin(dyaw), std::cos(dyaw)); // wrap
  if (std::abs(dyaw) > max_yaw_step) {
    out.yaw_cmd = prev_cmd_.yaw_cmd + std::copysign(max_yaw_step, dyaw);
  }

  prev_cmd_ = out;
  return out;
}

void Navigator::set_max_speed(double mps) { max_speed_ = mps; }

void Navigator::set_max_vertical_rate(double mps) { max_vertical_rate_ = mps; }

} // namespace sim::navigation