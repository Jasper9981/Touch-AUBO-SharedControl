#pragma once
#include <AuboRobotMetaType.h>
#include <aubo_real_monitor/controller_safety_inputs.h>
namespace aubo_real {
// 两个真机执行模式共享同一就绪判断，避免连续模式漏掉已验证的保护条件。
inline bool robotReady(const aubo_robot_namespace::RobotDiagnosis& d,
                       const ControllerSafetyInputs& inputs, int io_code) {
  return io_code == 0 && inputs.clear() && d.armPowerStatus && !d.softEmergency && !d.remoteEmergency &&
         !d.robotCollision && !d.jointCollisionDetect && !d.armCanbusStatus && !d.jointErrorStatus &&
         !d.encoderErrorStatus && !d.encoderLinesError && !d.robotCurrentAlarm &&
         !d.singularityOverSpeedAlarm && !d.forceControlMode;
}
}
