#include "../src/dynamics/include/sim/dynamics/DynamicsModel.hpp"
#include "../src/dynamics/include/sim/dynamics/VehicleParams.hpp"
#include <cmath>
#include <gtest/gtest.h>

using namespace sim::dynamics;
using namespace Eigen;

namespace {
VehicleParams reference_params() {
  VehicleParams p;
  p.mass = 1.0;
  p.inertia = Matrix3d::Zero();
  p.inertia(0, 0) = 0.02;
  p.inertia(1, 1) = 0.02;
  p.inertia(2, 2) = 0.04;
  p.arm_length = 0.02;
  p.c_thrust = 1.0e-5;
  p.c_torque = 2.0e-7;
  p.max_motor_speed = 1200.0;
  p.drag_linear = Matrix3d::Zero();
  p.drag_linear(1, 1) = 0.1;
  p.drag_linear(0, 0) = p.drag_linear(1, 1);
  p.drag_linear(2, 2) = 0.2;
  p.gravity_ned = Vector3d(0.0, 0.0, 9.80665);
  return p;
}
} // namespace

class FreeFallDT : public ::testing::TestWithParam<double> {};

TEST_P(FreeFallDT, MatchesAnalytic) {
  const double dt = GetParam();

  VehicleParams p = reference_params();
  p.drag_linear.setZero();
  DynamicsModel model(p);

  DynamicsState state = DynamicsState::rest_at(Vector3d(0.0, 0.0, -100.0));
  const ActuatorCommands cmd({0.0, 0.0, 0.0, 0.0});

  const double T = 1.0;
  const int steps = static_cast<int>(round(T / dt));
  for (int i = 0; i < steps; i++) {
    state = model.step(state, cmd, dt);
  }

  const double g = 9.80665;
  const double t = steps * dt;
  const double vz = g * t;
  const double pz = -100.0 + 0.5 * g * t * t;

  EXPECT_NEAR(state.velocity_ned.x(), 0.0, 1.0e-12);
  EXPECT_NEAR(state.position_ned.y(), 0.0, 1.0e-12);
  EXPECT_NEAR(state.position_ned.z(), pz, 1.0e-10);

  EXPECT_NEAR(state.velocity_ned.x(), 0.0, 1e-12);
  EXPECT_NEAR(state.velocity_ned.y(), 0.0, 1.0e-12);
  EXPECT_NEAR(state.velocity_ned.z(), vz, 1.0e-10);
}
