#pragma once
#include "course_api.h"
#include <cmath>

namespace mrpc_student {
class Controller {
public:
  // 位置环、速度环、姿态环、角速度环增益，顺序为 x、y、z。
  const Eigen::Vector3d kp = Eigen::Vector3d(2.0, 2.0, 2.0);
  const Eigen::Vector3d kd = Eigen::Vector3d(2.5, 2.5, 2.5);
  const Eigen::Vector3d kR = Eigen::Vector3d(0.12, 0.1307317073, 0.2185365854);
  const Eigen::Vector3d kOmega = Eigen::Vector3d(0.045, 0.0490243902, 0.0819512195);

  void reset() {}  // Initialize every filter/integrator state here when adding one.

  // 补全: 完成[3A-3C]部分的公式补全。3C 使用上面的 kp、kd。
  // Input: world position/velocity/reference (m, m/s, m/s²), three-axis gains.
  // Output: world acceleration (m/s²), excluding gravity.
  Eigen::Vector3d outer_acceleration(const mrpc_v8::Context& c) {
    const Eigen::Vector3d position_error = 3A;
    const Eigen::Vector3d velocity_error = 3B;
    const Eigen::Vector3d acceleration = 3C;
    return acceleration;
  }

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
    command.moment_body = -kR.cwiseProduct(attitude_error)
                         -kOmega.cwiseProduct(c.angular_velocity)
                         +c.angular_velocity.cross(angular_momentum);
    return command;
  }
};
}  // namespace mrpc_student
