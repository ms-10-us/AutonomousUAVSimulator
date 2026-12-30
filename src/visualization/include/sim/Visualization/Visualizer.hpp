#pragma once

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <Eigen/src/Core/Matrix.h>
#include <Eigen/src/Geometry/Quaternion.h>
#include <string>
#include <vector>

#include "../../../../control/include/sim/control/AttitudeController.hpp"
#include "../../../../control/include/sim/control/PositionController.hpp"
#include "../../../../dynamics/include/sim/dynamics/DynamicsState.hpp"
#include "../../../../estimation/include/sim/estimation/EstimatedState.hpp"
#include "../../../../navigation/include/sim/navigation/Navigator.hpp"

using namespace std;
using namespace Eigen;

namespace sim::visualization {
struct VisualizerConfig {
  bool enabled = true;
  int update_interval_cycles = 10;
  bool save_png_on_exit = true;
  string output_dir = "./plots";
  double triad_length = 0.5;
  int triad_stride = 50;
};

class Visualizer {
public:
  Visualizer();

  explicit Visualizer(const VisualizerConfig &config);

  void init();

  void update(double t, const DynamicsState &true_state,
              const EstimatedState &est_state,
              const sim::control::PositionCommand &pos_cmd,
              const sim::control::AttitudeCommand &att_cmd,
              const sim::dynamics::ActuatorCommands &motor_cmd,
              const sim::navigation::Navigator *navigator = nullptr);

  void draw_attitude_triads(const vector<Vector3d> &positions,
                            const vector<Quaterniond> &attitudes);

  void shutdown();

  bool enabled() const { return config_.enabled; }

private:
  VisualizerConfig config_;
  int cycle_counter_ = 0;

  std::vector<double> t_hist_;
  std::vector<Eigen::Vector3d> pos_hist_true_;
  std::vector<Eigen::Vector3d> pos_hist_est_;
  std::vector<Eigen::Vector3d> vel_hist_true_;
  std::vector<Eigen::Vector3d> vel_hist_est_;
  std::vector<Eigen::Quaterniond> att_hist_true_;
  std::vector<Eigen::Quaterniond> att_hist_est_;
  std::vector<Eigen::Vector3d> rate_hist_true_;
  std::vector<Eigen::Vector3d> rate_hist_est_;
  std::vector<Eigen::Vector4d> motor_hist_;
  std::vector<Eigen::Vector3d> pos_cmd_hist_;
  std::vector<Eigen::Vector3d> att_cmd_hist_;
  std::vector<double> thrust_hist_;

  static Vector3d quat_to_euler(const Quaterniond &q);

  static void attitude_triad(const Quaterniond &q, const Vector3d &origin,
                             double length, Vector3d &x_axis, Vector3d &y_axis,
                             Vector3d &z_axis);
};

} // namespace sim::visualization
