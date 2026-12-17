#pragma once
#include <Eigen/Geometry>
#include <stdexcept>
#include <cmath>

namespace mrpc_student {
inline Eigen::Vector3d desired_force(
    const Eigen::Vector3d& position_error, const Eigen::Vector3d& velocity_error,
    const Eigen::Vector3d& desired_acceleration, const Eigen::Vector3d& kx,
    const Eigen::Vector3d& kv, double mass, double gravity, double max_acceleration) {
  // TODO C1：PD + 前馈，先限非重力加速度的范数，再加入重力补偿。
  throw std::logic_error("C1: desired_force not implemented");
}

inline Eigen::Matrix3d desired_attitude(const Eigen::Vector3d& force, double yaw) {
  // TODO C2：用推力方向和偏航构造右手正交基，并处理退化情况。
  throw std::logic_error("C2: desired_attitude not implemented");
}
}  // namespace mrpc_student
