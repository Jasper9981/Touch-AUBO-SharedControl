#pragma once
#include <array>
#include <cmath>
#include <cstddef>
namespace aubo_real {
// 对照原 catkin_ws/aubo_driver 的 publishIOMsg：
// 控制器 DI 0/8 为急停双通道，DI 1/9 为防护停止双通道；任一通道为 0 即停止。
// 与旧代码的未初始化数组不同，缺失、非法或冲突读数都视为未知，禁止使能。
class ControllerSafetyInputs {
  std::array<double, 4> values_{{-1, -1, -1, -1}};
  std::array<bool, 4> seen_{{false, false, false, false}};
  bool invalid_ = false;
 public:
  void observe(int address, double value) {
    const std::array<int, 4> addresses{{0, 1, 8, 9}};
    for (std::size_t i = 0; i < addresses.size(); ++i) {
      if (addresses[i] != address) continue;
      if (!std::isfinite(value) || (value != 0 && value != 1) || (seen_[i] && values_[i] != value))
        invalid_ = true;
      values_[i] = value; seen_[i] = true; return;
    }
  }
  bool valid() const {
    if (invalid_) return false;
    for (bool seen : seen_) if (!seen) return false;
    return true;
  }
  bool emergencyStop() const { return !valid() || values_[0] == 0 || values_[2] == 0; }
  bool protectiveStop() const { return !valid() || values_[1] == 0 || values_[3] == 0; }
  bool clear() const { return valid() && !emergencyStop() && !protectiveStop(); }
  double value(std::size_t index) const { return values_.at(index); }
};
}
