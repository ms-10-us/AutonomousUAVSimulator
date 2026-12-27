#pragma once

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <Eigen/src/Core/Matrix.h>
#include <system_error>

#include "../../../../dynamics/include/sim/dynamics/DynamicsState.hpp"
#include "../../../../dynamics/include/sim/dynamics/VehicleParams.hpp"
#include "EstimatedState.hpp"
#include "SensorModel.hpp"

namespace sim::estimation {
class ComplementaryFilter {
public:
  ComplementaryFilter(const VehicleParams &params,
                      const SensorParams &sensor_params);

  void predict(const ImuReading &imu);

  void update_mag(const MagReading &mag);

  void update_baro(const BaroReading &baro);

  void update_gps(const GpsReading &gps);

  const EstimatedState &state() const { return state_; }

  double timestamp() const { return state_.timestamp; }

  void reset(const EstimatedState &initial);

private:
  const VehicleParams &params_;
  const SensorParams &sensor_params_;

  EstimatedState state_;
  double last_imu_time_ = 0.0;

  double k_attitude_ = 2.0;
  double k_velocity_ = 2.0;
  double k_position_ = 0.5;
  double k_altitude_ = 1.0;
  double k_bias_ = 0.1;

  static Vector3d rotate_by_quat(const Quaterniond &q, const Vector3d &v);

  static Vector3d attitude_error(const Quaterniond &q_est,
                                 const Quaterniond &q_ref);
};

} // namespace sim::estimation
