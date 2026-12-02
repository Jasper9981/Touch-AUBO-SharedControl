// 只检查 SDK 库初始化，不登录、不连接机器人、不调用任何运动接口。
#include <serviceinterface.h>
#include <iostream>
#include <aubo_real_monitor/sdk_runtime.h>
int main() {
  std::cout << "SDK_CONFIG_CHECK_START" << std::endl;
  if (!aubo_real::runtimeFilesAvailable(std::cerr)) return 2;
  ServiceInterface sdk;
  std::cout << "SDK_CONFIG_CHECK_OK (no robot login or motion)" << std::endl;
  return 0;
}
