// Touch 实机采集节点：读取位置与按键，转换单位后发布一条完整的主手状态消息。
#include <ros/ros.h>
#include <HD/hd.h>
#include <touch_aubo_teleop/MasterState.h>
#include <cmath>

// 异步采样回调与同步快照回调都在 HD 调度线程执行，避免 ROS 线程直接读写采样缓存。
struct Sample { double p[3] = {}; int buttons = 0; bool valid = false; };
Sample state;
HHD device = HD_INVALID_HANDLE;
HDCallbackCode HDCALLBACK sample(void*) {
  // HD 帧包围一次设备状态访问；位置原始单位为毫米，按键以位掩码表示。
  hdBeginFrame(device);
  hdGetDoublev(HD_CURRENT_POSITION, state.p);
  hdGetIntegerv(HD_CURRENT_BUTTONS, &state.buttons);
  hdEndFrame(device);
  // 设备错误、未完成标定或非有限坐标均会使当前样本失效。
  state.valid = !HD_DEVICE_ERROR(hdGetError()) && hdCheckCalibration() == HD_CALIBRATION_OK;
  for (double x : state.p) state.valid = state.valid && std::isfinite(x);
  return HD_CALLBACK_CONTINUE;
}
HDCallbackCode HDCALLBACK snapshot(void* data) {
  // 单次拷贝后立即返回；不在 HD 高优先级线程中执行 ROS 发布或日志输出。
  *static_cast<Sample*>(data) = state;
  return HD_CALLBACK_DONE;
}
int main(int argc, char** argv) {
  ros::init(argc, argv, "touch_master");
  ros::NodeHandle nh, priv("~");
  int button; priv.param("clutch_button", button, 1);
  if (button != 1 && button != 2) { ROS_FATAL("clutch_button must be 1 or 2"); return 1; }
  device = hdInitDevice(HD_DEFAULT_DEVICE);
  if (HD_DEVICE_ERROR(hdGetError())) { ROS_FATAL("Touch initialization failed; check driver/configuration"); return 1; }
  // 当前仅采集输入，不开启力输出；HD 调度器负责高频采样，ROS 以 100 Hz 发布快照。
  HDSchedulerHandle callback = hdScheduleAsynchronous(sample, nullptr, HD_DEFAULT_SCHEDULER_PRIORITY);
  hdStartScheduler();
  if (HD_DEVICE_ERROR(hdGetError())) {
    ROS_FATAL("HD scheduler failed"); hdStopScheduler(); hdUnschedule(callback); hdDisableDevice(device); return 1;
  }
  auto pub = nh.advertise<touch_aubo_teleop::MasterState>("/teleop/master", 1);
  ros::WallRate rate(100);
  while (ros::ok()) {
    Sample s;
    // 同步等待快照回调完成，使位置、按键和有效性来自同一份缓存。
    hdScheduleSynchronous(snapshot, &s, HD_DEFAULT_SCHEDULER_PRIORITY);
    touch_aubo_teleop::MasterState msg;
    msg.header.stamp = ros::Time::now(); msg.header.frame_id = "touch_base";
    // 从毫米转换为 ROS 使用的米；下游映射与半径参数统一使用米。
    msg.pose.position.x = s.p[0] * 0.001;
    msg.pose.position.y = s.p[1] * 0.001;
    msg.pose.position.z = s.p[2] * 0.001;
    msg.pose.orientation.w = 1.0; // 仅控制位置；单位四元数是占位值，并非主手姿态测量。
    // clutch_button 从 1 开始编号，对应位掩码的第 button-1 位。
    msg.valid = s.valid; msg.clutch = s.valid && (s.buttons & (1 << (button-1)));
    if (!s.valid) ROS_WARN_THROTTLE(2, "Touch sample invalid or calibration required; use TouchCheckup");
    pub.publish(msg); ros::spinOnce(); rate.sleep();
  }
  // 先停止调度，再注销回调并释放设备，防止回调继续访问失效句柄。
  hdStopScheduler(); hdUnschedule(callback); hdDisableDevice(device);
  return 0;
}
