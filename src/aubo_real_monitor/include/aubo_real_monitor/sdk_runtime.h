#pragma once
#include <fstream>
#include <ostream>
#include <initializer_list>
namespace aubo_real {
// SDK 登录过程中使用相对配置路径；在调用 SDK 前给出明确错误，避免库内部直接退出。
inline bool runtimeFilesAvailable(std::ostream& error) {
  bool ok = true;
  for (const char* path : {"./config/tracelog.properties", "./config/auborobot.conf"}) {
    std::ifstream file(path);
    if (!file.good()) { error << "SDK_CONFIG_MISSING: " << path << std::endl; ok = false; }
  }
  if (!ok) error << "Use the supplied ROS launch (cwd=node) and rebuild with scripts/build.sh --real." << std::endl;
  return ok;
}
}
