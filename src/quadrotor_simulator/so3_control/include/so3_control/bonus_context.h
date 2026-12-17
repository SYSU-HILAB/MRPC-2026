#pragma once
#include <Eigen/Core>

namespace mrpc_bonus {
// SI units, world frame (z up). No gravity in baseline_acceleration.
// update is called once per new odometry timestamp; dt=0 after reset.
struct Context {
  Eigen::Vector3d position, velocity;
  Eigen::Vector3d reference_position, reference_velocity, reference_acceleration;
  Eigen::Vector3d baseline_acceleration;
  double dt;
};
}
