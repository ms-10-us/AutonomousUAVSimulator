#include "../include/sim/Visualization/Visualizer.hpp"

#include <Eigen/src/Core/Matrix.h>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <string>

#include "../../../third_party/matplotlib-cpp/matplotlibcpp.h"

namespace plt = matplotlibcpp;

using namespace sim::visualization;

constexpr double kPi = 3.14159265358979323846;

double wrap_to_pi(double angle) {
  while (angle > kPi) {
    angle -= 2.0 * kPi;
  }
  while (angle < -kPi) {
    angle += 2.0 * kPi;
  }

  return angle;
}

Visualizer::Visualizer() = default;

Visualizer::Visualizer(const VisualizerConfig &config) : config_(config) {}

void Visualizer::init() {
  if (!config_.enabled) {
    return;
  }

  plt::figure_size(1200, 800);

  plt::ion();

  plt::figure(1);
  plt::clf();
  plt::title("3D NED Trajectory with Attitude Triads");
  plt::xlabel("X (North) [m]");
  plt::ylabel("Y (East) [m]");
  plt::set_zlabel("Z (Down) [m]");

  plt::figure(2);
  plt::clf();
  plt::suptitle("Flight Data Time Series");

  plt::figure(3);
  plt::clf();
  plt::suptitle("Live Telemetry (updates each cycle)");

  plt::pause(0.001);
}

void Visualizer::update(double t, const DynamicsState &true_state,
                        const EstimatedState &est_state,
                        const sim::control::PositionCommand &pos_cmd,
                        const sim::control::AttitudeCommand &att_cmd,
                        const sim::dynamics::ActuatorCommands &motor_cmd,
                        const sim::navigation::Navigator *navigator) {

  if (!config_.enabled) {
    return;
  }

  cycle_counter_++;

  t_hist_.push_back(t);
  pos_hist_true_.push_back(true_state.position_ned);
  pos_hist_est_.push_back(est_state.position_ned);
  vel_hist_true_.push_back(true_state.velocity_ned);
  vel_hist_est_.push_back(est_state.velocity_ned);
  att_hist_true_.push_back(true_state.attitude);
  att_hist_est_.push_back(est_state.attitude);
  rate_hist_true_.push_back(true_state.omega_body);
  rate_hist_est_.push_back(est_state.angular_rate_body);

  Vector4d motors;
  for (int i = 0; i < 4; ++i) {
    motors[i] = motor_cmd.motor_speeds[i];
  }
  motor_hist_.push_back(motors);

  pos_cmd_hist_.push_back(
      Vector3d(pos_cmd.x_cmd, pos_cmd.y_cmd, pos_cmd.z_cmd));

  att_cmd_hist_.push_back(
      Vector3d(att_cmd.roll_cmd, att_cmd.pitch_cmd, att_cmd.yaw_cmd));

  thrust_hist_.push_back(att_cmd.total_thrust);

  if (cycle_counter_ % config_.update_interval_cycles != 0) {
    return;
  }

  plt::figure(1);
  plt::clf();
  plt::title("3D NED Trajectory with Attitude Triads");
  plt::xlabel("X (North) [m]");
  plt::ylabel("Y (East) [m]");
  plt::set_zlabel("Z (Down) [m]");

  std::vector<double> xt, yt, zt;
  std::vector<double> xe, ye, ze;
  for (size_t i = 0; i < pos_hist_true_.size(); ++i) {
    xt.push_back(pos_hist_true_[i].x());
    yt.push_back(pos_hist_true_[i].y());
    zt.push_back(pos_hist_true_[i].z());
    xe.push_back(pos_hist_est_[i].x());
    ye.push_back(pos_hist_est_[i].y());
    ze.push_back(pos_hist_est_[i].z());
  }

  plt::plot3(xt, yt, zt,
             {{"color", "blue"},
              {"linestyle", "-"},
              {"label", "True trajectory"}});
  plt::plot3(xe, ye, ze,
             {{"color", "red"},
              {"linestyle", "--"},
              {"label", "Estimated trajectory"}});
  plt::legend();
  plt::grid(true);

  // Draw attitude triads at intervals.
  if (!pos_hist_true_.empty() && config_.triad_stride > 0) {
    int stride = config_.triad_stride;
    int count = 0;
    for (size_t i = 0; i < pos_hist_true_.size(); i += stride) {
      if (count++ >= 20)
        break; // limit triads for readability
      Eigen::Vector3d x_axis, y_axis, z_axis;
      attitude_triad(att_hist_true_[i], pos_hist_true_[i], config_.triad_length,
                     x_axis, y_axis, z_axis);

      // X axis (red)
      plt::plot3(std::vector<double>{pos_hist_true_[i].x(), pos_hist_true_[i].x() + x_axis.x()},
                 std::vector<double>{pos_hist_true_[i].y(), pos_hist_true_[i].y() + x_axis.y()},
                 std::vector<double>{pos_hist_true_[i].z(), pos_hist_true_[i].z() + x_axis.z()},
                 {{"color", "red"}, {"linestyle", "-"}, {"linewidth", "2"}});
      // Y axis (green)
      plt::plot3(std::vector<double>{pos_hist_true_[i].x(), pos_hist_true_[i].x() + y_axis.x()},
                 std::vector<double>{pos_hist_true_[i].y(), pos_hist_true_[i].y() + y_axis.y()},
                 std::vector<double>{pos_hist_true_[i].z(), pos_hist_true_[i].z() + y_axis.z()},
                 {{"color", "green"}, {"linestyle", "-"}, {"linewidth", "2"}});
      // Z axis (blue)
      plt::plot3(std::vector<double>{pos_hist_true_[i].x(), pos_hist_true_[i].x() + z_axis.x()},
                 std::vector<double>{pos_hist_true_[i].y(), pos_hist_true_[i].y() + z_axis.y()},
                 std::vector<double>{pos_hist_true_[i].z(), pos_hist_true_[i].z() + z_axis.z()},
                 {{"color", "blue"}, {"linestyle", "-"}, {"linewidth", "2"}});
    }
  }

  // Commanded waypoints (from navigator).
  if (navigator) {
    // Note: Navigator doesn't expose waypoint list publicly in current design.
    // You can add a getter if you want to plot waypoint markers.
  }

  plt::pause(0.001);

  // ---- Figure 2: Time Series ----
  plt::figure(2);
  plt::clf();

  // Position subplot.
  plt::subplot(3, 2, 1);
  plt::title("Position (NED)");
  plt::plot(t_hist_, xt, {{"color", "blue"}, {"linestyle", "-"}, {"label", "True X"}});
  plt::plot(t_hist_, yt, {{"color", "green"}, {"linestyle", "-"}, {"label", "True Y"}});
  plt::plot(t_hist_, zt, {{"color", "red"}, {"linestyle", "-"}, {"label", "True Z"}});
  plt::legend();
  plt::grid(true);

  // Velocity subplot.
  std::vector<double> vxt, vyt, vzt;
  for (size_t i = 0; i < vel_hist_true_.size(); ++i) {
    vxt.push_back(vel_hist_true_[i].x());
    vyt.push_back(vel_hist_true_[i].y());
    vzt.push_back(vel_hist_true_[i].z());
  }
  plt::subplot(3, 2, 2);
  plt::title("Velocity (NED)");
  plt::plot(t_hist_, vxt, {{"color", "blue"}, {"linestyle", "-"}, {"label", "Vx"}});
  plt::plot(t_hist_, vyt, {{"color", "green"}, {"linestyle", "-"}, {"label", "Vy"}});
  plt::plot(t_hist_, vzt, {{"color", "red"}, {"linestyle", "-"}, {"label", "Vz"}});
  plt::legend();
  plt::grid(true);

  // Attitude subplot.
  std::vector<double> rt, pit, ywt;
  for (size_t i = 0; i < att_hist_true_.size(); ++i) {
    auto e = quat_to_euler(att_hist_true_[i]);
    rt.push_back(e.x());
    pit.push_back(e.y());
    ywt.push_back(e.z());
  }
  plt::subplot(3, 2, 3);
  plt::title("Attitude (Euler)");
  plt::plot(t_hist_, rt, {{"color", "blue"}, {"linestyle", "-"}, {"label", "Roll"}});
  plt::plot(t_hist_, pit, {{"color", "green"}, {"linestyle", "-"}, {"label", "Pitch"}});
  plt::plot(t_hist_, ywt, {{"color", "red"}, {"linestyle", "-"}, {"label", "Yaw"}});
  plt::legend();
  plt::grid(true);

  // Angular rate subplot.
  std::vector<double> pt, qt, rtt;
  for (size_t i = 0; i < rate_hist_true_.size(); ++i) {
    pt.push_back(rate_hist_true_[i].x());
    qt.push_back(rate_hist_true_[i].y());
    rtt.push_back(rate_hist_true_[i].z());
  }
  plt::subplot(3, 2, 4);
  plt::title("Angular Rates");
  plt::plot(t_hist_, pt, {{"color", "blue"}, {"linestyle", "-"}, {"label", "p"}});
  plt::plot(t_hist_, qt, {{"color", "green"}, {"linestyle", "-"}, {"label", "q"}});
  plt::plot(t_hist_, rtt, {{"color", "red"}, {"linestyle", "-"}, {"label", "r"}});
  plt::legend();
  plt::grid(true);

  // Motor speeds subplot.
  std::vector<double> m0, m1, m2, m3;
  for (size_t i = 0; i < motor_hist_.size(); ++i) {
    m0.push_back(motor_hist_[i][0]);
    m1.push_back(motor_hist_[i][1]);
    m2.push_back(motor_hist_[i][2]);
    m3.push_back(motor_hist_[i][3]);
  }
  plt::subplot(3, 2, 5);
  plt::title("Motor Speeds");
  plt::plot(t_hist_, m0, {{"label", "M1"}});
  plt::plot(t_hist_, m1, {{"label", "M2"}});
  plt::plot(t_hist_, m2, {{"label", "M3"}});
  plt::plot(t_hist_, m3, {{"label", "M4"}});
  plt::legend();
  plt::grid(true);

  // Thrust subplot.
  plt::subplot(3, 2, 6);
  plt::title("Total Thrust Command");
  plt::plot(t_hist_, thrust_hist_,
            {{"color", "black"}, {"linestyle", "-"}, {"label", "Thrust (N)"}});
  plt::legend();
  plt::grid(true);

  plt::tight_layout();
  plt::pause(0.001);

  // ---- Figure 3: Live Sparklines ----
  plt::figure(3);
  plt::clf();
  plt::suptitle("Live Telemetry");

  // Position error (est - true).
  std::vector<double> err_x, err_y, err_z;
  for (size_t i = 0; i < pos_hist_true_.size(); ++i) {
    err_x.push_back(pos_hist_est_[i].x() - pos_hist_true_[i].x());
    err_y.push_back(pos_hist_est_[i].y() - pos_hist_true_[i].y());
    err_z.push_back(pos_hist_est_[i].z() - pos_hist_true_[i].z());
  }
  plt::subplot(2, 2, 1);
  plt::title("Position Estimation Error");
  plt::plot(t_hist_, err_x, {{"color", "blue"}, {"linestyle", "-"}, {"label", "Err X"}});
  plt::plot(t_hist_, err_y, {{"color", "green"}, {"linestyle", "-"}, {"label", "Err Y"}});
  plt::plot(t_hist_, err_z, {{"color", "red"}, {"linestyle", "-"}, {"label", "Err Z"}});
  plt::legend();
  plt::grid(true);

  // Attitude error.
  std::vector<double> err_roll, err_pitch, err_yaw;
  for (size_t i = 0; i < att_hist_true_.size(); ++i) {
    auto et = quat_to_euler(att_hist_true_[i]);
    auto ee = quat_to_euler(att_hist_est_[i]);
    err_roll.push_back(ee.x() - et.x());
    err_pitch.push_back(ee.y() - et.y());
    err_yaw.push_back(::wrap_to_pi(ee.z() - et.z()));
  }
  plt::subplot(2, 2, 2);
  plt::title("Attitude Estimation Error");
  plt::plot(t_hist_, err_roll, {{"color", "blue"}, {"linestyle", "-"}, {"label", "Err Roll"}});
  plt::plot(t_hist_, err_pitch, {{"color", "green"}, {"linestyle", "-"}, {"label", "Err Pitch"}});
  plt::plot(t_hist_, err_yaw, {{"color", "red"}, {"linestyle", "-"}, {"label", "Err Yaw"}});
  plt::legend();
  plt::grid(true);

  // Command vs true position.
  std::vector<double> cmd_x, cmd_y, cmd_z;
  for (size_t i = 0; i < pos_cmd_hist_.size(); ++i) {
    cmd_x.push_back(pos_cmd_hist_[i].x());
    cmd_y.push_back(pos_cmd_hist_[i].y());
    cmd_z.push_back(pos_cmd_hist_[i].z());
  }
  plt::subplot(2, 2, 3);
  plt::title("Position Command vs True");
  plt::plot(t_hist_, xt, {{"color", "blue"}, {"linestyle", "-"}, {"label", "True X"}});
  plt::plot(t_hist_, cmd_x, {{"color", "blue"}, {"linestyle", "--"}, {"label", "Cmd X"}});
  plt::plot(t_hist_, yt, {{"color", "green"}, {"linestyle", "-"}, {"label", "True Y"}});
  plt::plot(t_hist_, cmd_y, {{"color", "green"}, {"linestyle", "--"}, {"label", "Cmd Y"}});
  plt::legend();
  plt::grid(true);

  // Thrust.
  plt::subplot(2, 2, 4);
  plt::title("Thrust Command");
  plt::plot(t_hist_, thrust_hist_,
            {{"color", "black"}, {"linestyle", "-"}, {"label", "Thrust (N)"}});
  plt::legend();
  plt::grid(true);

  plt::tight_layout();
  plt::pause(0.001);
}

void Visualizer::draw_attitude_triads(
    const std::vector<Eigen::Vector3d> &positions,
    const std::vector<Eigen::Quaterniond> &attitudes) {

  if (!config_.enabled || positions.empty()) {
    return;
  }

  plt::figure(1);
  for (size_t i = 0; i < positions.size(); ++i) {
    Vector3d x_axis, y_axis, z_axis;
    attitude_triad(attitudes[i], positions[i], config_.triad_length, x_axis,
                   y_axis, z_axis);
    plt::plot3(std::vector<double>{positions[i].x(), positions[i].x() + x_axis.x()},
               std::vector<double>{positions[i].y(), positions[i].y() + x_axis.y()},
               std::vector<double>{positions[i].z(), positions[i].z() + x_axis.z()},
               {{"color", "red"}, {"linestyle", "-"}, {"linewidth", "2"}});
    plt::plot3(std::vector<double>{positions[i].x(), positions[i].x() + y_axis.x()},
               std::vector<double>{positions[i].y(), positions[i].y() + y_axis.y()},
               std::vector<double>{positions[i].z(), positions[i].z() + y_axis.z()},
               {{"color", "green"}, {"linestyle", "-"}, {"linewidth", "2"}});
    plt::plot3(std::vector<double>{positions[i].x(), positions[i].x() + z_axis.x()},
               std::vector<double>{positions[i].y(), positions[i].y() + z_axis.y()},
               std::vector<double>{positions[i].z(), positions[i].z() + z_axis.z()},
               {{"color", "blue"}, {"linestyle", "-"}, {"linewidth", "2"}});
  }

  plt::pause(0.001);
}

void Visualizer::shutdown() {
  if (!config_.enabled)
    return;

  if (config_.save_png_on_exit) {
    std::filesystem::create_directories(config_.output_dir);
    plt::figure(1);
    plt::save(config_.output_dir + "/trajectory_3d.png");
    plt::figure(2);
    plt::save(config_.output_dir + "/time_series.png");
    plt::figure(3);
    plt::save(config_.output_dir + "/live_telemetry.png");
    std::cout << "[Visualizer] Plots saved to " << config_.output_dir << "/\n";
  }

  plt::ioff();
  plt::show(); // keep windows open at end
}

Eigen::Vector3d Visualizer::quat_to_euler(const Eigen::Quaterniond &q) {
  double w = q.w(), x = q.x(), y = q.y(), z = q.z();
  Eigen::Vector3d e;
  e.x() =
      std::atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y)); // roll
  double sinp = 2.0 * (w * y - z * x);
  sinp = std::clamp(sinp, -1.0, 1.0);
  e.y() = std::asin(sinp); // pitch
  e.z() = std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)); // yaw
  return e;
}

void Visualizer::attitude_triad(const Eigen::Quaterniond &q,
                                const Eigen::Vector3d &origin, double length,
                                Eigen::Vector3d &x_axis,
                                Eigen::Vector3d &y_axis,
                                Eigen::Vector3d &z_axis) {
  // Rotate body axes [1,0,0], [0,1,0], [0,0,1] by quaternion to NED.
  Eigen::Vector3d ex(1.0, 0.0, 0.0);
  Eigen::Vector3d ey(0.0, 1.0, 0.0);
  Eigen::Vector3d ez(0.0, 0.0, 1.0);

  x_axis = origin + length * (q * ex);
  y_axis = origin + length * (q * ey);
  z_axis = origin + length * (q * ez);
}
