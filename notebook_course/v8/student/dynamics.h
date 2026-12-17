#pragma once
#include "course_api.h"
#include <stdexcept>

namespace mrpc_student {
// 问题2：计算当前状态下的瞬时加速度，不在本函数中积分或修改输入状态。
// 输入 s：RigidBodyInput 只读引用；mass>0，inertia 正定，rotation 为机体到世界旋转。
// 标量 double：mass[kg]、gravity[m/s²]、thrust[N]。
// Matrix3d(3×3)：rotation[无量纲]、inertia[kg·m²]。
// Vector3d(3×1)：velocity[世界系 m/s]、angular_velocity[机体系 rad/s]；
// external_force/drag_force[世界系 N]、moment/external_moment[机体系 N·m]。
// 返回 RigidBodyOutput：acceleration[世界系 m/s²]、angular_acceleration[机体系 rad/s²]，
// 两项均为有限的 Eigen::Vector3d。重力方向为世界系负 z。
inline mrpc_v8::RigidBodyOutput rigid_body(const mrpc_v8::RigidBodyInput& s) {
  // 输入：推力沿机体z轴；external_force、drag_force在世界系；力矩在机体系。
  // drag_force已含方向，平动力合成时减去它。惯量单位kg*m^2。
  mrpc_v8::RigidBodyOutput result;
  // ===== 【补全 1A】：替换下一行，计算平动加速度（见式1.2） =====
  result.acceleration.setZero();
  // ===== 【补全 1B】：替换下一行，计算机体系角加速度（见式1.2） =====
  result.angular_acceleration.setZero();
  // 两处填完后删除下一行 throw，保留 return result。
  throw std::logic_error("请完成第1章平动与转动动力学两式");
  return result;
}
}  // namespace mrpc_student
