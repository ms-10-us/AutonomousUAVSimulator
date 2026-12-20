#pragma once
#include <array>

using namespace std;

namespace sim::dynamics {

struct ActuatorCommands {
  array<double, 4> motor_speeds; // rad/s, order: [m1, m2, m3, m4]
};

} // namespace sim::dynamics
