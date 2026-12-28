#pragma once

#include <Eigen/Dense>
#include <string>
#include <vector>

using namespace std;

namespace sim::navigation {

enum class YawMode { HOLD_CURRENT, FACE_NEXT, FIXED, FACE_VELOCITY };

struct Waypoint {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double yaw = 0.0;
  YawMode yaw_mode = YawMode::HOLD_CURRENT;

  double pos_tolerance = 0.5;
  double vel_tolerance = 0.5;
  double loiter_time = 0.0;

  double approach_speed = 2.0;

  string name;
};

struct WaypointMission {
  vector<Waypoint> waypoints;
  double global_pos_tolerance = 0.5;
  double global_vel_tolerance = 0.5;
  bool loop = false;
  bool start_from_nearest = false;
};

enum class NavStatus { IDLE, NAVIGATING, LOITERING, COMPLETE, FAILED };

} // namespace sim::navigation