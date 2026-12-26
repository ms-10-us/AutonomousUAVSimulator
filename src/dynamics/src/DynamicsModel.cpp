#include "../include/sim/dynamics/DynamicsModel.hpp"
#include "../../math/include/sim/math/Quaternion.hpp"
#include "../include/sim/dynamics/ActuatorCommands.hpp"
#include "../include/sim/dynamics/Aerodynamics.hpp"
#include "../include/sim/dynamics/DynamicsState.hpp"
#include "../include/sim/dynamics/MotorModel.hpp"

#include <Eigen/Dense>

#include <boost/numeric/odeint/stepper/runge_kutta4.hpp>
#include <cmath>
#include <utility>

using namespace std;
using namespace sim::dynamics;
using namespace sim::math;

namespace sim::dynamics {

namespace {

using StateVec = Matrix<double, 13, 1>;

using Stepper = boost::numeric::odeint::runge_kutta4<
    StateVec, double, StateVec, double,
    boost::numeric::odeint::vector_space_algebra>;

struct DynamicsRhs {
  const VehicleParams &params;
  const Matrix3d &inertia_inv;
  const ActuatorCommands &cmd;

  void operator()(const StateVec &x, StateVec &dxdt, double) const {
    const Vector3d v_ned = x.segment<3>(3);
    Quaterniond q(x(6), x(7), x(8), x(9));
    q.normalize();
    const Vector3d omega = x.segment<3>(10);

    const MotorOutput motor = compute_motor_output(cmd.motor_speeds, params);
    Vector3d F_body = motor.force_body;
    const Vector3d tau_body = motor.torque_body;

    const Vector3d v_body = q.conjugate() * v_ned;
    F_body += compute_drag_body(v_body, params);

    const Matrix3d R = q.toRotationMatrix();
    const Vector3d F_ned = R * F_body + params.mass * params.gravity_ned;

    dxdt.segment<3>(0) = v_ned;
    dxdt.segment<3>(3) = F_ned / params.mass;

    const Quaterniond omega_quat(0.0, omega.x(), omega.y(), omega.z());
    Quaterniond dq = q * omega_quat;
    dq.coeffs() *= 0.5;
    dxdt(6) = dq.w();
    dxdt(7) = dq.x();
    dxdt(8) = dq.y();
    dxdt(9) = dq.z();

    const Vector3d I_omega = params.inertia * omega;
    dxdt.segment<3>(10) = inertia_inv * (tau_body - omega.cross(I_omega));
  }
}; // namespace

StateVec pack(const DynamicsState &s) {
  StateVec x;
  x.segment<3>(0) = s.position_ned;
  x.segment<3>(3) = s.velocity_ned;
  x(6) = s.attitude.w();
  x(7) = s.attitude.x();
  x(8) = s.attitude.y();
  x(9) = s.attitude.z();
  x.segment<3>(10) = s.omega_body;
  return x;
}

DynamicsState unpack(const StateVec &x) {
  DynamicsState s;
  s.position_ned = x.segment<3>(0);
  s.velocity_ned = x.segment<3>(3);
  s.attitude = sim::math::Quaternion(x(6), x(7), x(8), x(9));
  s.attitude.normalize();
  s.omega_body = x.segment<3>(10);
  return s;
}

} // namespace

DynamicsModel::DynamicsModel(VehicleParams params)
    : params_(std::move(params)), inertia_inv_(params_.inertia.inverse()) {}

DynamicsState DynamicsModel::step(const DynamicsState &state,
                                  const ActuatorCommands &cmd,
                                  double dt) const {
  const StateVec x_in = pack(state);
  StateVec x_out = StateVec::Zero();

  DynamicsRhs rhs{params_, inertia_inv_, cmd};

  Stepper stepper;
  stepper.do_step(rhs, x_in, 0.0, x_out, dt);

  DynamicsState out = unpack(x_out);
  out.attitude.normalize();
  return out;
}

} // namespace sim::dynamics
