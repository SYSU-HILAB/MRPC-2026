#pragma once
#include <Eigen/Geometry>

namespace mrpc_v8 {
// SI units. Position, velocity, acceleration are in world FLU (z up).
// Angular velocity is expressed in body coordinates; quaternion order is xyzw.
struct Context {
  double time = 0.0, dt = 0.0;
  Eigen::Vector3d position, velocity, angular_velocity;
  Eigen::Vector4d quaternion_xyzw;
  Eigen::Vector3d reference_position, reference_velocity, reference_acceleration;
  // Fixed plant data, supplied by the original ROS controller adapter.
  double reference_yaw=0.0, reference_yaw_rate=0.0, mass=1.72, gravity=9.81;
  Eigen::Vector3d inertia_diagonal=Eigen::Vector3d(.00615,.00670,.0112);
  Eigen::Vector3d kp, kd, kR, kOmega;
};

// Matches the original SO3Command. The original simulator still projects force
// onto the actual body z axis, mixes four motors and applies actuator dynamics.
struct Command {
  Eigen::Vector3d force_world=Eigen::Vector3d::Zero();  // N, world FLU
  Eigen::Vector4d orientation_xyzw=Eigen::Vector4d(0,0,0,1); // desired body-to-world
  Eigen::Vector3d moment_body=Eigen::Vector3d::Zero(); // N m, body FLU
};

struct RigidBodyInput {
  double mass, gravity, thrust;
  Eigen::Matrix3d rotation, inertia;
  Eigen::Vector3d velocity, angular_velocity;
  Eigen::Vector3d external_force, drag_force, moment, external_moment;
};
struct RigidBodyOutput {
  Eigen::Vector3d acceleration, angular_acceleration;
};
}  // namespace mrpc_v8
