#pragma once
#include "ActuatorCommands.hpp"
#include "DynamicsState.hpp"
#include "VehicleParams.hpp"
#include <Eigen/Dense>

using namespace Eigen;

namespace sim::dynamics {

/// Rigid-body 6-DOF dynamics with RK4 integration.
/// Public API per Phase 2 Section 8.4.
class DynamicsModel {
public:
  explicit DynamicsModel(VehicleParams params);

  /// Advance the state by exactly one fixed step of length dt.
  /// The returned state's attitude is renormalized to unit norm.
  DynamicsState step(const DynamicsState &state, const ActuatorCommands &cmd,
                     double dt) const;

private:
  VehicleParams params_;
  Matrix3d inertia_inv_; // cached inverse of inertia tensor
};

} // namespace sim::dynamics