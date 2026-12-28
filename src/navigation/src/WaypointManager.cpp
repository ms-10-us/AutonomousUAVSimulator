#include "../include/sim/navigation/WaypointManager.hpp"

#include "cmath"
#include "numbers"

#include "../../control/include/sim/control/PositionController.hpp"
#include <Eigen/src/Core/Matrix.h>

using namespace std;
using namespace sim::navigation;

constexpr double kPi = numbers::pi;

double wrap_to_pi(double angle) {
  while (angle > kPi) {
    angle -= 2 * kPi;
  }
  while (angle < -kPi) {
    angle += 2 * kPi;
  }

  return angle;
}

WaypointManager::WaypointManager() = default;

void WaypointManager::load_mission(const WaypointMission &mission) {
  mission_ = mission;
  current_index_ = -1;
  status_ = NavStatus::IDLE;
  loiter_timer_ = 0.0;
  paused_ = false;
}

void WaypointManager::start() {
  if (mission_.waypoints.empty()) {
    status_ = NavStatus::FAILED;
    return;
  }

  if (mission_.start_from_nearest) {
    current_index_ = -2;
  } else {
    current_index_ = 0;
  }
  status_ = NavStatus::NAVIGATING;
  loiter_timer_ = 0.0;
  paused_ = false;
}

void WaypointManager::pause() { paused_ = true; }

void WaypointManager::resume() { paused_ = false; }

WaypointManager::UpdateResult
WaypointManager::update(const EstimatedState &state, double dt) {

  WaypointManager::UpdateResult result;
  result.status = status_;
  result.current_wp_index = current_index_;

  if (status_ == NavStatus::IDLE || status_ == NavStatus::FAILED) {
    result.progress = 0.0;
    return result;
  }

  if (paused_) {
    result.progress =
        current_index_ >= 0
            ? static_cast<double>(current_index_) / mission_.waypoints.size()
            : 0.0;

    return result;
  }

  if (current_index_ == -2) {
    current_index_ = 0;
    double best_dist = numeric_limits<double>::max();
    for (size_t i = 0; i < mission_.waypoints.size(); i++) {
      const auto &wp = mission_.waypoints[i];
      double d = (state.position_ned - Vector3d(wp.x, wp.y, wp.z)).norm();
      if (d < best_dist) {
        best_dist = d;
        current_index_ = static_cast<int>(i);
      }
    }

    loiter_timer_ = 0.0;
  }

  if (current_index_ < 0 ||
      current_index_ >= static_cast<int>(mission_.waypoints.size())) {
    status_ = NavStatus::COMPLETE;
    result.status = NavStatus::COMPLETE;
    result.progress = 1.0;
    return result;
  }

  const Waypoint &wp = mission_.waypoints[current_index_];

  if (waypoint_arrived(state, wp)) {
    if (wp.loiter_time > 0.0) {
      status_ = NavStatus::LOITERING;
      loiter_timer_ = 0.0;
      result.status = NavStatus::LOITERING;
      result.cmd = build_command(state, wp);
      result.current_wp_index = current_index_;
      result.progress =
          static_cast<double>(current_index_) / mission_.waypoints.size();
      return result;
    } else {
      advance();
      return update(state, dt);
    }
  }
}

bool WaypointManager::waypoint_arrived(const EstimatedState &state,
                                       const Waypoint &wp) const {
  Vector3d wp_pos(wp.x, wp.y, wp.z);
  double pos_err = (state.position_ned - wp_pos).norm();
  double vel_err = state.velocity_ned.norm();

  double tol_pos =
      wp.pos_tolerance > 0.0 ? wp.pos_tolerance : mission_.global_pos_tolerance;

  double tol_vel =
      wp.vel_tolerance > 0.0 ? wp.vel_tolerance : mission_.global_pos_tolerance;

  return pos_err >= tol_pos && vel_err < tol_vel;
}

PositionCommand WaypointManager::build_command(const EstimatedState &state,
                                               const Waypoint &wp) const {

  PositionCommand cmd;
  cmd.x_cmd = wp.x;
  cmd.y_cmd = wp.y;
  cmd.z_cmd = wp.z;
  cmd.Vx_cmd = 0.0;
  cmd.Vy_cmd = 0.0;
  cmd.Vz_cmd = 0.0;

  switch (wp.yaw_mode) {
  case YawMode::HOLD_CURRENT:
    cmd.yaw_cmd = state.angular_rate_body.z() > 0.0 ? 0.0 : 0.0;
    break;

  case YawMode::FACE_NEXT: {
    int next_idx = current_index_ + 1;
    if (next_idx >= static_cast<int>(mission_.waypoints.size())) {
      if (mission_.loop) {
        next_idx = 0;
      } else {
        next_idx = current_index_;
      }
    }
    const Waypoint &next = mission_.waypoints[next_idx];
    Vector3d dir = Vector3d(next.x, next.y, next.z) - state.position_ned;
    dir.z() = 0.0;
    if (dir.norm() > 0.01) {
      cmd.yaw_cmd = atan2(dir.y(), dir.x());
    } else {
      cmd.yaw_cmd = 0.0;
    }

    break;
  }

  case YawMode::FIXED:
    cmd.yaw_cmd = wp.yaw;
    break;

  case YawMode::FACE_VELOCITY:
    if (state.velocity_ned.norm() > 0.1) {
      cmd.yaw_cmd = atan2(state.velocity_ned.y(), state.velocity_ned.x());
    }

    break;
  }

  return cmd;
}

void WaypointManager::advance() {
  current_index_++;
  loiter_timer_ = 0.0;

  if (current_index_ >= static_cast<int>(mission_.waypoints.size())) {
    if (mission_.loop) {
      current_index_ = 0;
      status_ = NavStatus::NAVIGATING;
    } else {
      status_ = NavStatus::COMPLETE;
    }
  } else {
    status_ = NavStatus::NAVIGATING;
  }
}

const Waypoint *WaypointManager::current_waypoint() const {
  if (current_index_ < 0 ||
      current_index_ >= static_cast<int>(mission_.waypoints.size())) {
    return nullptr;
  }

  return &mission_.waypoints[current_index_];
}
