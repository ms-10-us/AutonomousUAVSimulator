#pragma once

#include "../../../../control/include/sim/control/PositionController.hpp"
#include "../../../../estimation/include/sim/estimation/EstimatedState.hpp"
#include "Waypoint.hpp"
#include "WaypointManager.hpp"

namespace sim::navigation {
class Navigator {
public:
  Navigator();

  void load_mission(const WaypointMission &mission);

  void start();
  void pause();
  void resume();

  struct UpdateResult {
    PositionCommand cmd;
    NavStatus status;
    int current_wp_index = -1;
    double progress = 0.0;
  };

  UpdateResult update(const EstimatedState &state, double dt);

  bool is_complete() const { return wp_manager_.is_complete(); }
  bool is_active() const { return wp_manager_.is_active(); }

  void set_max_speed(double mps);

  void set_max_vertical_rate(double mps);

private:
  WaypointManager wp_manager_;
  double max_speed_ = 3.0;
  double max_vertical_rate_ = 2.0;

  PositionCommand prev_cmd_;
  bool has_prev_cmd_ = false;

  PositionCommand rate_limit(const PositionCommand &cmd, double dt);
};
} // namespace sim::navigation