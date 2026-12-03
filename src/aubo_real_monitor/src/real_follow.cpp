// 真机低速位置跟随：只用真实反馈初始化，不回零，不覆盖工具负载/TCP，不启动夹爪或力控。
// 首次联调采用小段关节运动；默认仅预览目标，motion_enabled=true 才允许 SDK 运动调用。
#include <ros/ros.h>
#include <sensor_msgs/JointState.h>
#include <geometry_msgs/PoseStamped.h>
#include <std_msgs/String.h>
#include <touch_aubo_teleop/MasterState.h>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/planning_scene/planning_scene.h>
#include <serviceinterface.h>
#include <aubo_real_monitor/command_gate.h>
#include <aubo_real_monitor/position_mapping.h>
#include <aubo_real_monitor/controller_safety_inputs.h>
#include <aubo_real_monitor/robot_readiness.h>
#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <iostream>
#include <sstream>
#include <aubo_real_monitor/sdk_runtime.h>

class RealFollow {
  using Clock = std::chrono::steady_clock;
  ros::NodeHandle nh_, priv_{"~"};
  robot_model_loader::RobotModelLoader loader_{"robot_description"};
  moveit::core::RobotModelPtr model_;
  std::unique_ptr<moveit::core::RobotState> state_;
  std::unique_ptr<planning_scene::PlanningScene> scene_;
  const moveit::core::JointModelGroup* group_;
  const moveit::core::LinkModel* tip_;
  ServiceInterface sdk_;
  ros::Publisher joint_pub_, actual_pub_, target_pub_, status_pub_, diagnostics_pub_;
  ros::Subscriber master_sub_;
  bool logged_in_ = false, motion_enabled_, ready_ = false, active_ = false, release_required_ = true;
  bool pressed_ = false, have_previous_ = false, own_move_ = false, faulted_ = false;
  bool limits_configured_ = false;
  unsigned long generation_ = 0;
  double last_stamp_ = -1, scale_, radius_, step_, timeout_, joint_speed_, joint_acceleration_;
  Eigen::Vector3d master_, previous_, master_anchor_, slave_anchor_;
  Eigen::Matrix3d orientation_;
  std::vector<int> mapping_signs_;
  std::vector<double> goal_;
  Clock::time_point received_ = Clock::now(), sent_ = Clock::now();
  aubo_robot_namespace::RobotState robot_status_ = aubo_robot_namespace::RobotStopped;
  aubo_robot_namespace::RobotDiagnosis diagnosis_{};
  aubo_real::ControllerSafetyInputs safety_inputs_;
  int safety_io_code_ = -1;
  std::string status_;
  unsigned int diagnostic_ticks_ = 0;

  void status(const std::string& text) {
    if (status_ == text) return;
    status_ = text; std_msgs::String msg; msg.data = text; status_pub_.publish(msg);
    ROS_INFO_STREAM("real follow: " << text);
  }
  void stop(const std::string& reason) {
    ++generation_;
    active_ = false; release_required_ = true;
    // 只停止本节点已发出的运动，不因预览/旁观而停止示教器发起的其他运动。
    if (logged_in_ && own_move_) {
      int code = sdk_.rootServiceRobotMoveControl(aubo_robot_namespace::RobotMoveStop);
      if (code != 0) { faulted_ = true; status("STOP_FAILED_USE_PENDANT code=" + std::to_string(code)); return; }
      // 保留 own_move_，直到反馈确认停止；这期间不发下一段目标。
    }
    status(reason);
  }
  geometry_msgs::PoseStamped pose(const Eigen::Isometry3d& transform) {
    geometry_msgs::PoseStamped msg;
    msg.header.stamp = ros::Time::now(); msg.header.frame_id = model_->getModelFrame();
    msg.pose.position.x = transform.translation().x(); msg.pose.position.y = transform.translation().y();
    msg.pose.position.z = transform.translation().z(); Eigen::Quaterniond q(transform.linear());
    msg.pose.orientation.x = q.x(); msg.pose.orientation.y = q.y();
    msg.pose.orientation.z = q.z(); msg.pose.orientation.w = q.w(); return msg;
  }
  bool healthy() const {
    // 使用原驱动已经采用的急停/防护停止双通道输入作为许可依据。
    // remoteHalt 的原始值继续输出，不再根据未确认的布尔极性增加独立许可条件。
    return aubo_real::robotReady(diagnosis_, safety_inputs_, safety_io_code_);
  }
  std::string readinessDetails() const {
    // 输出真实 SDK 诊断值，不根据示教器能否移动来推断远程控制是否就绪。
    std::ostringstream out;
    out << "robot_state=" << int(robot_status_) << " ready=" << healthy()
        << " armPowerStatus=" << int(diagnosis_.armPowerStatus)
        << " softEmergency=" << int(diagnosis_.softEmergency)
        << " remoteEmergency=" << int(diagnosis_.remoteEmergency)
        << " remoteHalt=" << int(diagnosis_.remoteHalt)
        << " robotCollision=" << int(diagnosis_.robotCollision)
        << " jointCollisionDetect=" << int(diagnosis_.jointCollisionDetect)
        << " armCanbusStatus=" << int(diagnosis_.armCanbusStatus)
        << " jointErrorStatus=" << int(diagnosis_.jointErrorStatus)
        << " encoderErrorStatus=" << int(diagnosis_.encoderErrorStatus)
        << " encoderLinesError=" << int(diagnosis_.encoderLinesError)
        << " robotCurrentAlarm=" << int(diagnosis_.robotCurrentAlarm)
        << " singularityOverSpeedAlarm=" << int(diagnosis_.singularityOverSpeedAlarm)
        << " forceControlMode=" << int(diagnosis_.forceControlMode)
        << " safety_io_code=" << safety_io_code_
        << " safety_io_valid=" << safety_inputs_.valid()
        << " DI0=" << safety_inputs_.value(0) << " DI8=" << safety_inputs_.value(2)
        << " DI1=" << safety_inputs_.value(1) << " DI9=" << safety_inputs_.value(3);
    return out.str();
  }
  void explainNotReady() const {
    ROS_WARN_STREAM_THROTTLE(1.0, "ROBOT_NOT_READY_REASON: " << readinessDetails());
  }
  void input(const touch_aubo_teleop::MasterState::ConstPtr& msg) {
    double age = (ros::Time::now()-msg->header.stamp).toSec();
    Eigen::Vector3d p(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);
    if (!msg->valid || msg->header.frame_id != "touch_base" || !p.allFinite() ||
        msg->header.stamp.toSec() <= last_stamp_ || age < -0.05 || age > timeout_) {
      stop("INVALID_MASTER_WAIT_RELEASE"); return;
    }
    if (have_previous_ && std::chrono::duration<double>(Clock::now()-received_).count() > timeout_)
      stop("MASTER_TIMEOUT_WAIT_RELEASE");
    received_ = Clock::now(); last_stamp_ = msg->header.stamp.toSec(); master_ = p;
    if (!msg->clutch) {
      if (pressed_ || active_) stop("RELEASED");
      pressed_ = false; release_required_ = false; previous_ = p; have_previous_ = true;
      if (!faulted_) status(motion_enabled_ ? "READY_LOW_SPEED" : "READY_PREVIEW_ONLY");
      return;
    }
    pressed_ = true;
    if (!ready_ || faulted_ || release_required_) return;
    if (have_previous_ && (p-previous_).norm() > 0.03) { stop("MASTER_JUMP_WAIT_RELEASE"); return; }
    previous_ = p; have_previous_ = true;
    if (!active_ && !own_move_) {
      if (robot_status_ != aubo_robot_namespace::RobotStopped) { stop("ROBOT_NOT_STOPPED_WAIT_RELEASE"); return; }
      if (!healthy()) { explainNotReady(); stop("ROBOT_NOT_READY_WAIT_RELEASE"); return; }
      master_anchor_ = p;
      auto transform = state_->getGlobalLinkTransform(tip_);
      slave_anchor_ = transform.translation(); orientation_ = transform.linear(); active_ = true;
      ++generation_;
      status(motion_enabled_ ? "FOLLOWING_LOW_SPEED" : "PREVIEW_ONLY_NO_MOTION");
    }
  }
  bool read() {
    aubo_robot_namespace::wayPoint_S point{};
    if (sdk_.robotServiceGetCurrentWaypointInfo(point) != 0 ||
        sdk_.robotServiceGetRobotCurrentState(robot_status_) != 0 ||
        sdk_.robotServiceGetRobotDiagnosisInfo(diagnosis_) != 0) return false;
    for (int i = 0; i < 6; ++i) if (!std::isfinite(point.jointpos[i])) return false;
    // 与原 AUBO 驱动读取相同类型和地址；每次重新采样，读取失败不能沿用上次的正常值。
    safety_inputs_ = aubo_real::ControllerSafetyInputs();
    std::vector<aubo_robot_namespace::RobotIoType> types{aubo_robot_namespace::RobotBoardControllerDI};
    std::vector<aubo_robot_namespace::RobotIoDesc> inputs;
    safety_io_code_ = sdk_.robotServiceGetBoardIOStatus(types, inputs);
    if (safety_io_code_ == 0)
      for (const auto& input : inputs) safety_inputs_.observe(input.ioAddr, input.ioValue);
    std::vector<double> q(point.jointpos, point.jointpos+6);
    state_->setJointGroupPositions(group_, q); state_->update();
    if (!state_->satisfiesBounds(group_)) return false;
    sensor_msgs::JointState msg; msg.header.stamp = ros::Time::now();
    msg.name = group_->getVariableNames(); msg.position = q; joint_pub_.publish(msg);
    actual_pub_.publish(pose(state_->getGlobalLinkTransform(tip_))); ready_ = true;
    // 独立话题可在不操作主手的情况下查看；首帧及之后每约 1 秒更新一次。
    if (diagnostic_ticks_++ % 20 == 0) {
      std_msgs::String details; details.data = readinessDetails(); diagnostics_pub_.publish(details);
      if (!healthy()) explainNotReady();
    }
    return true;
  }
  bool pathValid(const std::vector<double>& from, const std::vector<double>& to) {
    // 限制逆解分支变化，并采样小段关节路径；当前模型尚未包含夹爪和传感器几何。
    double maximum = 0;
    for (int i = 0; i < 6; ++i) maximum = std::max(maximum, std::abs(to[i]-from[i]));
    if (maximum > 0.08) return false;
    moveit::core::RobotState candidate(*state_);
    int n = std::max(1, int(std::ceil(maximum/0.005)));
    for (int j = 0; j <= n; ++j) {
      auto q = from;
      for (int i = 0; i < 6; ++i) q[i] += (to[i]-from[i])*j/n;
      candidate.setJointGroupPositions(group_, q); candidate.update();
      if (!candidate.satisfiesBounds(group_) || scene_->isStateColliding(candidate, "manipulator_i5")) return false;
    }
    return true;
  }
  void update() {
    if (faulted_) return;
    if (active_ && std::chrono::duration<double>(Clock::now()-received_).count() > timeout_)
      stop("MASTER_TIMEOUT_WAIT_RELEASE");
    if (own_move_) {
      if (!healthy()) { explainNotReady(); stop("ROBOT_FAULT_WAIT_RELEASE"); faulted_ = true; return; }
      if (robot_status_ == aubo_robot_namespace::RobotStopped) {
        std::vector<double> q; state_->copyJointGroupPositions(group_, q);
        double error = 0;
        for (int i = 0; i < 6; ++i) error = std::max(error, std::abs(q[i]-goal_[i]));
        double elapsed = std::chrono::duration<double>(Clock::now()-sent_).count();
        if (!active_ || error < 0.002) { own_move_ = false; return; }
        if (elapsed > 1.0) { stop("COMMAND_DID_NOT_REACH_TARGET"); faulted_ = true; }
      }
      if (std::chrono::duration<double>(Clock::now()-sent_).count() > 5.0) {
        stop("MOTION_TIMEOUT"); faulted_ = true;
      }
      return;
    }
    if (!active_) return;
    unsigned long planned_generation = generation_;
    if (!healthy() || robot_status_ != aubo_robot_namespace::RobotStopped) {
      explainNotReady();
      stop("ROBOT_NOT_READY_WAIT_RELEASE"); return;
    }
    Eigen::Vector3d delta=aubo_real::mappedMasterDelta(master_-master_anchor_,scale_,mapping_signs_);
    if (delta.norm() > radius_) delta *= radius_/delta.norm();
    Eigen::Isometry3d target = Eigen::Isometry3d::Identity();
    target.linear() = orientation_; target.translation() = slave_anchor_+delta;
    target_pub_.publish(pose(target));
    auto current = state_->getGlobalLinkTransform(tip_);
    Eigen::Vector3d offset = target.translation()-current.translation();
    if (offset.norm() < 0.001) return;
    if (offset.norm() > step_) offset *= step_/offset.norm();
    target.translation() = current.translation()+offset;
    moveit::core::RobotState candidate(*state_);
    if (!candidate.setFromIK(group_, target, "wrist3_Link", 0.02)) {
      stop("IK_FAILED_WAIT_RELEASE"); return;
    }
    std::vector<double> q, next;
    state_->copyJointGroupPositions(group_, q); candidate.copyJointGroupPositions(group_, next);
    if (!pathValid(q, next)) { stop("PATH_INVALID_WAIT_RELEASE"); return; }
    if (!motion_enabled_) return; // 默认预览：在此返回，不设置速度，不发送任何运动。
    // 仅设置本会话的关节速度/加速度，不调用全局初始化、上电或工具参数设置接口。
    if (!limits_configured_) {
      aubo_robot_namespace::JointVelcAccParam speed{}, acc{};
      for (int i = 0; i < 6; ++i) { speed.jointPara[i] = joint_speed_; acc.jointPara[i] = joint_acceleration_; }
      if (sdk_.robotServiceSetGlobalMoveJointMaxVelc(speed) != 0 || sdk_.robotServiceSetGlobalMoveJointMaxAcc(acc) != 0) {
        stop("SET_LIMITS_FAILED"); faulted_ = true; return;
      }
      limits_configured_ = true;
    }
    // 规划完成后再次检查输入时效，避免阻塞期间的旧输入产生新运动。
    ros::spinOnce();
    if (!aubo_real::commandAllowed(motion_enabled_, active_, pressed_, faulted_, planned_generation, generation_,
        std::chrono::duration<double>(Clock::now()-received_).count(), timeout_)) return;
    double joints[6]; for (int i = 0; i < 6; ++i) joints[i] = next[i];
    // 在调用前标记本节点拥有这次运动请求；即使应答丢失，也会尝试请求停止。
    goal_ = next; sent_ = Clock::now(); own_move_ = true;
    int code = sdk_.robotServiceJointMove(joints, false);
    if (code != 0) { stop("MOVE_REJECTED code="+std::to_string(code)); faulted_ = true; return; }
  }
 public:
  RealFollow() {
    priv_.param("mapping_signs",mapping_signs_,std::vector<int>{1,1,1});
    if(!aubo_real::validMappingSigns(mapping_signs_))throw std::runtime_error("Invalid mapping_signs");
    priv_.param("motion_enabled", motion_enabled_, false);
    priv_.param("scale", scale_, 0.5); priv_.param("radius", radius_, 0.05);
    priv_.param("step", step_, 0.003); priv_.param("input_timeout", timeout_, 0.2);
    priv_.param("joint_speed", joint_speed_, 0.08); priv_.param("joint_acceleration", joint_acceleration_, 0.15);
    // 初次联调入口的硬上限独立于仿真，防止误加载高速仿真配置。
    if (!aubo_real::limitsValid(scale_, radius_, step_, timeout_, joint_speed_, joint_acceleration_))
      throw std::runtime_error("Real commissioning limits exceeded");
    model_ = loader_.getModel(); if (!model_) throw std::runtime_error("Robot model unavailable");
    group_ = model_->getJointModelGroup("manipulator_i5"); tip_ = model_->getLinkModel("wrist3_Link");
    if (!group_ || !tip_ || group_->getVariableCount() != 6) throw std::runtime_error("AUBO-i5 model required");
    state_.reset(new moveit::core::RobotState(model_)); state_->setToDefaultValues();
    scene_.reset(new planning_scene::PlanningScene(model_));
    joint_pub_ = nh_.advertise<sensor_msgs::JointState>("/aubo_real/joint_states", 1);
    actual_pub_ = nh_.advertise<geometry_msgs::PoseStamped>("/aubo_real/actual_pose", 1);
    target_pub_ = nh_.advertise<geometry_msgs::PoseStamped>("/aubo_real/target", 1);
    status_pub_ = nh_.advertise<std_msgs::String>("/aubo_real/status", 1, true);
    diagnostics_pub_ = nh_.advertise<std_msgs::String>("/aubo_real/diagnostics", 1, true);
    std::string ip, username, password; int port;
    priv_.param<std::string>("robot_ip", ip, "192.168.10.2"); priv_.param("robot_port", port, 8899);
    priv_.param<std::string>("username", username, "aubo"); priv_.param<std::string>("password", password, "123456");
    int code = sdk_.robotServiceLogin(ip.c_str(), port, username.c_str(), password.c_str());
    if (code != 0) throw std::runtime_error("SDK login failed code="+std::to_string(code)+
        " at "+ip+":"+std::to_string(port)+
        (code == 10003 ? "; TCP connection failed. Run scripts/check_connection.sh" : ""));
    logged_in_ = true; bool real = false;
    if (sdk_.robotServiceGetIsRealRobotExist(real) != 0 || !real || !read())
      throw std::runtime_error("Cannot confirm real robot and feedback");
    // 收到第一份真实反馈后才订阅主手，绝不以仿真的 home 姿态初始化真机命令。
    master_sub_ = nh_.subscribe("/aubo_real/master", 1, &RealFollow::input, this, ros::TransportHints().tcpNoDelay());
    status(motion_enabled_ ? "MOTION_ENABLED_WAIT_RELEASE" : "PREVIEW_ONLY_WAIT_RELEASE");
  }
  ~RealFollow() {
    if (logged_in_) { stop("SHUTDOWN"); sdk_.robotServiceLogout(); }
  }
  void run() {
    ros::WallRate rate(20);
    while (ros::ok()) {
      if (!read()) { stop("FEEDBACK_LOST"); faulted_ = true; break; }
      ros::spinOnce(); update(); rate.sleep();
    }
  }
};
int main(int argc, char** argv) {
  if (!aubo_real::runtimeFilesAvailable(std::cerr)) return 2;
  ros::init(argc, argv, "aubo_real_follow");
  try { RealFollow follow; follow.run(); }
  catch (const std::exception& error) {
    // 退出过快时 rosout 可能未收到最后一条日志，标准错误仍能保留明确原因。
    std::cerr << "AUBO_REAL_STARTUP_ERROR: " << error.what() << std::endl;
    ROS_FATAL_STREAM(error.what()); return 1;
  }
  return 0;
}
