#pragma once
#include <algorithm>
#include <stdexcept>
namespace aubo_real {
// 原 AUBO ROS 驱动按 5 ms 插补，诊断缓冲长度以六关节数据数量计。
// 目标保留 8 点（约 40 ms），超过 12 点（约 60 ms）视为异常，不继续堆积目标。
struct StreamingPolicy {
  static double pointPeriod() { return 0.005; }
  static int targetPoints() { return 8; }
  static int maximumPoints() { return 12; }
  static int queuedPoints(int raw_count) {
    if (raw_count < 0) throw std::invalid_argument("Negative controller buffer size");
    return (raw_count + 5) / 6;
  }
  static int pointsToSend(int raw_count) {
    int queued = queuedPoints(raw_count);
    if (queued > maximumPoints()) throw std::runtime_error("Controller buffer exceeded streaming limit");
    return std::max(0, targetPoints() - queued);
  }
};
enum class StreamRelease { NotOwned, Released, StopFailed, LeaveFailed };
// 先停止、再退出自己取得的控制模式；停止失败时不能假装已经退出。
template<class Stop, class Leave>
StreamRelease releaseOwnedStream(bool owned, Stop stop, Leave leave) {
  if (!owned) return StreamRelease::NotOwned;
  if (stop() != 0) return StreamRelease::StopFailed;
  if (leave() != 0) return StreamRelease::LeaveFailed;
  return StreamRelease::Released;
}
}
