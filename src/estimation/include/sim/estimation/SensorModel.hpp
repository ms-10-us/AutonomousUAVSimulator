#pragma once

#include <Eigen/Dense>
#include <Eigen/src/Core/Matrix.h>
#include <array>

using namespace Eigen;

namespace sim::estimation {
struct ImuReading {
  double timestamp = 0.0;
  Vector3d accel_body;
  Vector3d gyro_body;
};

struct MagReading {
  double timestamp = 0.0;
  Vector3d mag_body;
};

struct BaroReading {
  double timestamp = 0.0;
  double altitude;
};

struct GpsReading {
  double timestamp = 0.0;
  Vector3d position_ned;
  Vector3d velocity_ned;
  bool valid = false;
};

struct SensorParams {
  // IMU noise densities (per sqrt(Hz))
  double accel_noise_density = 0.05;
  double gyro_noise_density = 0.005;

  // IMU biases (constant offset)
  Vector3d accel_bias = Vector3d::Zero(); // m/s^2
  Vector3d gyro_bias = Vector3d::Zero();  // rad/s

  // Magnetometer
  Vector3d mag_ned = Vector3d(20.0, 0.0, 45.0);
  double mag_noise = 0.5;

  // Barometer
  double baro_noise = 0.5;

  // GPS
  double gps_pos_noise = 1.0;
  double gps_vel_noise = 0.1;
};

} // namespace sim::estimation