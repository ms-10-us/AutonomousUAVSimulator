#include "../include/sim/estimation/ComplementaryFilter.hpp"

#include <Eigen/src/Core/Matrix.h>
#include <cmath>
#include <numbers>

using namespace std;
using namespace sim::estimation;

constexpr double kPi = numbers::pi;
constexpr double kGravity = 9.80665;

Quaterniond normalize_quat(Quaterniond q) {
  q.normalize();
  if (q.w() < 0.0) {
    q.coeffs() = -q.coeffs();
  }

  return q;
}

ComplementaryFilter::ComplementaryFilter(const VehicleParams &params,
                                         const SensorParams &sensor_params)
    : params_(params), sensor_params_(sensor_params) {}

void ComplementaryFilter::predict(const ImuReading &imu) {
  double dt = imu.timestamp - last_imu_time_;
  if (dt <= 0.0 || dt > 0.1) {
    dt = 0.001;
  }
  last_imu_time_ = imu.timestamp;

  Vector3d omega = imu.gyro_body - state_.gyro_bias;

  Quaterniond omega_quat(0.0, omega.x(), omega.y(), omega.z());
  Quaterniond dq = state_.attitude * omega_quat;
  dq.coeffs() *= 0.5 * dt;
  state_.attitude.coeffs() += dq.coeffs();
  state_.attitude = normalize_quat(state_.attitude);

  state_.angular_rate_body = omega;

  Matrix3d R = state_.attitude.toRotationMatrix();
  Vector3d gravity_body = R.transpose() * params_.gravity_ned;
  Vector3d accel_body = imu.accel_body - state_.accel_bias + gravity_body;

  Vector3d accel_ned = R * accel_body;

  state_.velocity_ned += accel_ned * dt;
  state_.position_ned += state_.velocity_ned * dt + 0.5 * accel_ned * dt * dt;
  state_.timestamp = imu.timestamp;
}

void ComplementaryFilter::update_mag(const MagReading &mag) {
  Matrix3d R = state_.attitude.toRotationMatrix();
  Vector3d mag_ned = R.transpose() * mag.mag_body;

  double yaw_mag = atan2(mag_ned.y(), mag_ned.x());

  const double w = state_.attitude.w();
  const double x = state_.attitude.x();
  const double y = state_.attitude.y();
  const double z = state_.attitude.z();
  double yaw_est =
      std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
  double yaw_err = yaw_mag - yaw_est;
  while (yaw_err > kPi) {
    yaw_err -= 2.0 * kPi;
  }
  while (yaw_err < -kPi) {
    yaw_err += 2.0 * kPi;
  }

  double yaw_correction = k_attitude_ * yaw_err;
  yaw_correction = clamp(yaw_correction, -0.5, 0.5);

  Quaterniond delta_q =
      Quaterniond(AngleAxisd(yaw_correction, Vector3d::UnitZ()));
  state_.attitude = normalize_quat(state_.attitude * delta_q);
}

void ComplementaryFilter::update_baro(const BaroReading &baro) {
  double z_err = baro.altitude - state_.position_ned.z();

  state_.position_ned.z() += k_altitude_ * z_err;

  state_.velocity_ned.z() *= 0.98;

  state_.accel_bias.z() += k_bias_ * z_err * 0.01;
  state_.accel_bias.z() = clamp(state_.accel_bias.z(), -2.0, 2.0);
}

void ComplementaryFilter::update_gps(const GpsReading &gps) {
  if (!gps.valid) {
    return;
  }

  Vector3d pos_err = gps.position_ned - state_.position_ned;

  state_.position_ned += k_position_ * pos_err;

  state_.velocity_ned += k_velocity_ * (gps.velocity_ned - state_.velocity_ned);

  state_.accel_bias += k_bias_ * pos_err * 0.01;
  state_.accel_bias = state_.accel_bias.cwiseMax(Vector3d(-2.0, -2.0, -2.0))
                          .cwiseMin(Vector3d(2.0, 2.0, 2.0));
}

void ComplementaryFilter::reset(const EstimatedState &initial) {
  state_ = initial;
  last_imu_time_ = state_.timestamp;
}

Vector3d ComplementaryFilter::rotate_by_quat(const Quaterniond &q,
                                             const Vector3d &v) {
  return q * v;
}

Vector3d ComplementaryFilter::attitude_error(const Quaterniond &q_est,
                                             const Quaterniond &q_ref) {
  Quaterniond dq = q_est.conjugate() * q_ref;
  dq = normalize_quat(dq);
  return 2.0 * dq.vec();
}
