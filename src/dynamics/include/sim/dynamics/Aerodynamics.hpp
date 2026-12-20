#pragma once
#include "VehicleParams.hpp"
#include <Eigen/Dense>

using namespace Eigen;

namespace sim::dynamics {

Vector3d compute_drag_body(const Vector3d &v_body, const VehicleParams &params);

}