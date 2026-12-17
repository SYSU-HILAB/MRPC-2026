#pragma once
#include <so3_control/bonus_context.h>

namespace mrpc_bonus {
class Controller {
public:
  void reset() {
    // TODO：如有积分器、滤波器或观测器，在这里初始化。
  }
  Eigen::Vector3d update(const Context& c) {
    // TODO：返回世界系加速度修正量 [m/s^2]，不含重力。
    // 零修正可以直接运行，用作附加题的对照组。
    // 可以保存状态；仅在 c.dt > 0 时推进状态。
    (void)c;
    return Eigen::Vector3d::Zero();
  }
};
}
