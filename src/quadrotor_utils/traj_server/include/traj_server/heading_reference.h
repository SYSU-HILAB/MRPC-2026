#pragma once
#include <algorithm>
#include <cmath>

// A velocity direction is undefined at rest. Keep the last heading there,
// and turn along the shortest arc at a bounded rate while moving.
class HeadingReference {
 public:
  void reset(double yaw) { yaw_ = yaw; }
  double update(double vx, double vy, double dt) {
    rate_ = 0.0;
    if (dt <= 0.0 || dt > 0.1 || std::hypot(vx, vy) < 0.1) return yaw_;
    const double error = std::atan2(std::sin(std::atan2(vy, vx) - yaw_),
                                    std::cos(std::atan2(vy, vx) - yaw_));
    rate_ = std::max(-0.5, std::min(0.5, error / dt));  // rad/s
    yaw_ = std::atan2(std::sin(yaw_ + rate_ * dt), std::cos(yaw_ + rate_ * dt));
    return yaw_;
  }
  double rate() const { return rate_; }
 private:
  double yaw_ = 0.0, rate_ = 0.0;
};
