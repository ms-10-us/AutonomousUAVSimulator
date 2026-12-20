#include "../include/sim/dynamics/Aerodynamics.hpp"

using namespace Eigen;

namespace sim::dynamics {

Vector3d compute_drag_body(const Vector3d &v_body,
                           const VehicleParams &params) {
  return -params.drag_linear * v_body;
}

} // namespace sim::dynamics