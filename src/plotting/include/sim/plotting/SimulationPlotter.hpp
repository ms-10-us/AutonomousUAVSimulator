#pragma once

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include "../../../../control/include/sim/control/AttitudeController.hpp"
#include "../../../../control/include/sim/control/PositionController.hpp"
#include "../../../../dynamics/include/sim/dynamics/DynamicsState.hpp"
#include "../../../../estimation/include/sim/estimation/EstimatedState.hpp"
#include "../../../../navigation/include/sim/navigation/Navigator.hpp"
#include "../../../../navigation/include/sim/navigation/Waypoint.hpp"
#include "ConsolePlotter.hpp"
#include "DataLogger.hpp"

using namespace std;
using namespace sim::navigation;

namespace sim::plotting {
class SimulationPlotter {
public:
  SimulationPlotter();

  void log_cycle(double t, const DynamicsState &true_state,
                 const EstimatedState &est_state,
                 const PositionCommand &pos_cmd, const AttitudeCommand &att_cmd,
                 const ActuatorCommands &motor_cmd,
                 const Navigator *navigator = nullptr);

  void flush(const string &dir = "./logs") const;

  void draw_live();

  void set_live(bool enable) { live_ = enable; }

private:
  DataLogger &logger_;
  double last_t_ = 0.0;

  ConsolePlotter plot_pos_x_;
  ConsolePlotter plot_pos_y_;
  ConsolePlotter plot_pos_z_;
  ConsolePlotter plot_vel_x_;
  ConsolePlotter plot_vel_y_;
  ConsolePlotter plot_vel_z_;
  ConsolePlotter plot_roll_;
  ConsolePlotter plot_pitch_;
  ConsolePlotter plot_yaw_;
  ConsolePlotter plot_rate_p_;
  ConsolePlotter plot_rate_q_;
  ConsolePlotter plot_rate_r_;
  ConsolePlotter plot_motor0_;
  ConsolePlotter plot_motor1_;
  ConsolePlotter plot_motor2_;
  ConsolePlotter plot_motor3_;

  bool live_ = true;
};
} // namespace sim::plotting