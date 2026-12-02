#pragma once
#include <cmath>
#include <initializer_list>
namespace aubo_real {
// 真机运动分发的最后一道条件检查：预览、松键、故障、过时会话和断流均不能发新命令。
inline bool commandAllowed(bool enabled, bool active, bool pressed, bool faulted,
                           unsigned long planned, unsigned long current, double age, double timeout) {
  return enabled && active && pressed && !faulted && planned == current &&
         std::isfinite(age) && age >= 0 && std::isfinite(timeout) && timeout > 0 && age <= timeout;
}
inline bool limitsValid(double scale, double radius, double step, double timeout,
                        double velocity, double acceleration) {
  for (double x : {scale, radius, step, timeout, velocity, acceleration})
    if (!std::isfinite(x) || x <= 0) return false;
  return radius <= 0.1 && step <= 0.005 && velocity <= 0.1 && acceleration <= 0.2;
}
}
