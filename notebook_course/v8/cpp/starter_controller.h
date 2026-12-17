#pragma once
#include "course_api.h"
#include <cmath>

namespace mrpc_student {
class Controller {
public:
  void reset() {}  // Initialize every filter/integrator state here when adding one.

  // Input: world position/velocity/reference (m, m/s, m/s²), three-axis gains.
  // Output: world acceleration (m/s²), excluding gravity.
  Eigen::Vector3d outer_acceleration(const mrpc_v8::Context& c) {
    const Eigen::Vector3d velocity_target =
        c.reference_velocity + 0.8 * (c.reference_position - c.position);
    return 2.5 * (velocity_target - c.velocity);
  }

  // Input/output: one 100 Hz control step; dt=0 on the first call.
  mrpc_v8::Command update(const mrpc_v8::Context& c) {
    mrpc_v8::Command command;
    const Eigen::Vector3d acceleration = outer_acceleration(c);
    command.force_world = c.mass * (acceleration + c.gravity * Eigen::Vector3d::UnitZ());

    // Convert the desired force direction and yaw into a desired attitude.
    Eigen::Vector3d body_z = Eigen::Vector3d::UnitZ();
    const double force_norm = command.force_world.stableNorm();
    if (force_norm > 1e-9) body_z = command.force_world / force_norm;
    const Eigen::Vector3d heading(std::cos(c.reference_yaw), std::sin(c.reference_yaw), 0.0);
    Eigen::Vector3d body_y = body_z.cross(heading);
    if (body_y.norm() < 1e-9) body_y = body_z.unitOrthogonal();
    body_y.normalize();
    Eigen::Matrix3d desired_rotation;
    desired_rotation.col(0) = body_y.cross(body_z).normalized();
    desired_rotation.col(1) = body_y;
    desired_rotation.col(2) = body_z;
    command.orientation_xyzw = Eigen::Quaterniond(desired_rotation).coeffs();

    // Original attitude/body-rate feedback, expressed as a matrix calculation.
    const Eigen::Matrix3d rotation = Eigen::Quaterniond(c.quaternion_xyzw).normalized().toRotationMatrix();
    const Eigen::Matrix3d E = 0.5 * (desired_rotation.transpose() * rotation
                                 - rotation.transpose() * desired_rotation);
    const Eigen::Vector3d attitude_error(E(2,1), E(0,2), E(1,0));
    const Eigen::Vector3d angular_momentum = c.inertia_diagonal.cwiseProduct(c.angular_velocity);
    command.moment_body = -c.kR.cwiseProduct(attitude_error)
                         -c.kOmega.cwiseProduct(c.angular_velocity)
                         +c.angular_velocity.cross(angular_momentum);
    return command;
  }
};
}  // namespace mrpc_student
