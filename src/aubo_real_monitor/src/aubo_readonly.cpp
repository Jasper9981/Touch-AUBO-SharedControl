// 首次真机接入只读节点：只登录、查询状态、退出，不切换控制权、不上电、不发送运动。
#include <ros/ros.h>
#include <sensor_msgs/JointState.h>
#include <std_msgs/String.h>
#include <serviceinterface.h>
#include <algorithm>
#include <cmath>
#include <sstream>
#include <string>
#include <vector>
#include <iostream>
#include <aubo_real_monitor/sdk_runtime.h>

int main(int argc, char** argv) {
  if (!aubo_real::runtimeFilesAvailable(std::cerr)) return 2;
  ros::init(argc, argv, "aubo_readonly");
  ros::NodeHandle nh, priv("~");
  std::string host, username, password;
  int port;
  priv.param<std::string>("robot_ip", host, "192.168.10.2");
  priv.param("robot_port", port, 8899);
  priv.param<std::string>("username", username, "aubo");
  priv.param<std::string>("password", password, "123456");
  // 关节顺序沿用本机 AUBO-i5 模型；正式控制前仍需核对真实机型与示教器读数。
  std::vector<std::string> names = {"shoulder_joint", "upperArm_joint", "foreArm_joint",
                                   "wrist1_joint", "wrist2_joint", "wrist3_joint"};
  auto joints = nh.advertise<sensor_msgs::JointState>("/aubo_real/joint_states", 1);
  auto status = nh.advertise<std_msgs::String>("/aubo_real/status", 1, true);
  auto report = [&](const std::string& text) {
    std_msgs::String msg; msg.data = text; status.publish(msg); ROS_INFO_STREAM(text);
  };
  ServiceInterface sdk;
  ROS_INFO_STREAM("Read-only connection to " << host << ":" << port);
  int code = sdk.robotServiceLogin(host.c_str(), port, username.c_str(), password.c_str());
  if (code != 0) {
    report("LOGIN_FAILED code=" + std::to_string(code));
    ROS_ERROR("Check controller version, network and SDK login configuration; no motion was requested.");
    return 1;
  }
  bool real = false;
  code = sdk.robotServiceGetIsRealRobotExist(real);
  if (code != 0 || !real) {
    report("REAL_ROBOT_NOT_CONFIRMED code=" + std::to_string(code));
    sdk.robotServiceLogout(); return 1;
  }
  // 这些是设备信息，不应将设备 revision 字段误认为示教器软件版本。
  aubo_robot_namespace::RobotDevInfo device{};
  if (sdk.robotServiceGetRobotDevInfoService(device) == 0) {
    auto field = [](const char* data, size_t size) {
      return std::string(data, std::find(data, data+size, '\0'));
    };
    ROS_INFO_STREAM("Reported joint type: " << field(device.joint_type, sizeof(device.joint_type))
                    << "; device revision: " << field(device.revision, sizeof(device.revision)));
  }
  report("CONNECTED_READ_ONLY");
  ros::WallRate rate(20);
  int failures = 0;
  while (ros::ok()) {
    aubo_robot_namespace::wayPoint_S point{};
    code = sdk.robotServiceGetCurrentWaypointInfo(point);
    bool valid = code == 0;
    for (double joint : point.jointpos) valid = valid && std::isfinite(joint);
    if (!valid) {
      // 读取失败不补发旧位置，避免 RViz/诊断把缓存值当作新的真机状态。
      ROS_WARN_THROTTLE(1, "Real joint read failed; code=%d", code);
      if (++failures >= 5) { report("STATE_READ_FAILED"); break; }
    } else {
      failures = 0;
      sensor_msgs::JointState msg;
      msg.header.stamp = ros::Time::now(); msg.name = names;
      msg.position.assign(point.jointpos, point.jointpos+6);
      joints.publish(msg);
    }
    ros::spinOnce(); rate.sleep();
  }
  sdk.robotServiceLogout();
  report("DISCONNECTED");
  return failures ? 1 : 0;
}
