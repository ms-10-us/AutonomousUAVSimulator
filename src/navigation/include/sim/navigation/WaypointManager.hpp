#pragma once

#include "../../../../control/include/sim/control/PositionController.hpp"
#include "../../../../estimation/include/sim/estimation/EstimatedState.hpp"
#include "../../../../navigation/include/sim/navigation/Waypoint.hpp"

using namespace sim::control;
using namespace sim::estimation;

namespace sim::navigation {
class WaypointManager {
public:
  WaypointManager();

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

  bool is_complete() const { return status_ == NavStatus::COMPLETE; }

  bool is_active() const { return status_ != NavStatus::IDLE; }

  const WaypointMission &mission() const { return mission_; }

  const Waypoint *current_waypoint() const;

private:
  WaypointMission mission_;
  int current_index_ = -1;
  NavStatus status_ = NavStatus::IDLE;
  double loiter_timer_ = 0.0;
  bool paused_ = false;

  bool waypoint_arrived(const EstimatedState &state, const Waypoint &wp) const;

  PositionCommand build_command(const EstimatedState &state,
                                const Waypoint &wp) const;

  void advance();
};
} // namespace sim::navigation
