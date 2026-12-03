// 真机连续位置跟随：沿用原驱动的 TCP–CAN 200 Hz 接口，目标平滑、限速后短批次发送。
// 真实关节反馈只用于显示/校验；command_ 是已接受命令的队尾状态，绝不假冒真机反馈。
#include <ros/ros.h>
#include <sensor_msgs/JointState.h>
#include <geometry_msgs/PoseStamped.h>
#include <std_msgs/String.h>
#include <touch_aubo_teleop/MasterState.h>
#include <touch_aubo_teleop/servo_math.h>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/planning_scene/planning_scene.h>
#include <serviceinterface.h>
#include <aubo_real_monitor/sdk_runtime.h>
#include <aubo_real_monitor/robot_readiness.h>
#include <aubo_real_monitor/streaming_policy.h>
#include <aubo_real_monitor/command_gate.h>
#include <aubo_real_monitor/position_mapping.h>
#include <chrono>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>

class RealServo {
  using Clock = std::chrono::steady_clock;
  ros::NodeHandle nh_, priv_{"~"};
  robot_model_loader::RobotModelLoader loader_{"robot_description", false};
  moveit::core::RobotModelPtr model_;
  std::unique_ptr<moveit::core::RobotState> actual_, command_;
  std::unique_ptr<planning_scene::PlanningScene> scene_;
  const moveit::core::JointModelGroup* group_;
  const moveit::core::LinkModel* tip_;
  ServiceInterface sdk_;
  ros::Publisher joint_pub_, pose_pub_, target_pub_, status_pub_, diagnostics_pub_;
  ros::Subscriber master_sub_;
  aubo_robot_namespace::RobotDiagnosis diagnosis_{};
  aubo_robot_namespace::RobotState robot_state_ = aubo_robot_namespace::RobotStopped;
  aubo_real::ControllerSafetyInputs safety_;
  int io_code_ = -1;
  bool logged_in_ = false, enabled_, active_ = false, release_required_ = true;
  bool pressed_ = false, have_input_ = false, mode_owned_ = false, stop_requested_ = false;
  bool faulted_ = false, sent_points_ = false;
  unsigned long generation_ = 0;
  unsigned int ticks_ = 0;
  std::string status_;
  Clock::time_point received_ = Clock::now(), last_send_ = Clock::now(), first_send_ = Clock::now();
  Clock::time_point last_io_ = Clock::now() - std::chrono::seconds(1);
  Clock::time_point feedback_received_ = Clock::now() - std::chrono::seconds(1);
  double stamp_ = -1, scale_, radius_, timeout_, speed_, acceleration_, cart_speed_, gain_, tau_, damping_;
  Eigen::Vector3d master_, previous_master_, master_anchor_, slave_anchor_, filtered_;
  Eigen::Matrix3d orientation_;
  std::vector<int> mapping_signs_;
  Eigen::VectorXd velocity_, limits_, acceleration_limits_;
  static double elapsed(Clock::time_point time) { return std::chrono::duration<double>(Clock::now()-time).count(); }

  void status(const std::string& value) {
    if (value == status_) return;
    status_ = value; std_msgs::String msg; msg.data = value; status_pub_.publish(msg);
    ROS_INFO_STREAM("real continuous: " << value);
  }
  void latch(const std::string& reason) {
    active_ = false; release_required_ = true; stop_requested_ = true; ++generation_; status(reason);
  }
  bool healthy() const {
    return elapsed(last_io_) <= 0.1 && elapsed(feedback_received_) <= 0.05 &&
           aubo_real::robotReady(diagnosis_, safety_, io_code_);
  }
  geometry_msgs::PoseStamped pose(const Eigen::Isometry3d& transform) const {
    geometry_msgs::PoseStamped msg; msg.header.stamp = ros::Time::now();
    msg.header.frame_id = model_->getModelFrame();
    msg.pose.position.x = transform.translation().x(); msg.pose.position.y = transform.translation().y();
    msg.pose.position.z = transform.translation().z(); Eigen::Quaterniond q(transform.linear());
    msg.pose.orientation.x=q.x(); msg.pose.orientation.y=q.y(); msg.pose.orientation.z=q.z(); msg.pose.orientation.w=q.w();
    return msg;
  }
  void input(const touch_aubo_teleop::MasterState::ConstPtr& msg) {
    double age = (ros::Time::now()-msg->header.stamp).toSec();
    Eigen::Vector3d p(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);
    if (!msg->valid || msg->header.frame_id != "touch_base" || !p.allFinite() ||
        msg->header.stamp.toSec() <= stamp_ || age < -0.05 || age > timeout_) {
      latch("INVALID_MASTER_WAIT_RELEASE"); return;
    }
    if (have_input_ && elapsed(received_) > timeout_) latch("MASTER_TIMEOUT_WAIT_RELEASE");
    bool was_pressed = pressed_;
    stamp_ = msg->header.stamp.toSec(); received_ = Clock::now(); master_ = p;
    pressed_ = msg->clutch; have_input_ = true;
    if (!pressed_) {
      if (was_pressed || active_) { active_ = false; stop_requested_ = true; ++generation_; }
      release_required_ = false; previous_master_ = p;
      if (!mode_owned_ && !faulted_) status(enabled_ ? "READY_CONTINUOUS" : "READY_PREVIEW_ONLY");
      return;
    }
    if (!release_required_ && was_pressed && (p-previous_master_).norm() > 0.03)
      latch("MASTER_JUMP_WAIT_RELEASE");
    previous_master_ = p;
  }
  bool read() {
    aubo_robot_namespace::wayPoint_S point{};
    if (sdk_.robotServiceGetCurrentWaypointInfo(point) != 0) return false;
    feedback_received_ = Clock::now();
    if (sdk_.robotServiceGetRobotDiagnosisInfo(diagnosis_) != 0 ||
        sdk_.robotServiceGetRobotCurrentState(robot_state_) != 0) return false;
    for (int i=0; i<6; ++i) if (!std::isfinite(point.jointpos[i])) return false;
    actual_->setJointGroupPositions(group_, point.jointpos); actual_->update();
    if (!actual_->satisfiesBounds(group_)) return false;
    // 与原驱动相同的安全输入，约 50 Hz 刷新；失败后立即失效，不沿用旧的正常值。
    if (elapsed(last_io_) >= 0.02) {
      safety_ = aubo_real::ControllerSafetyInputs();
      std::vector<aubo_robot_namespace::RobotIoType> types{aubo_robot_namespace::RobotBoardControllerDI};
      std::vector<aubo_robot_namespace::RobotIoDesc> inputs;
      io_code_ = sdk_.robotServiceGetBoardIOStatus(types, inputs);
      if (io_code_ == 0) for (const auto& item : inputs) safety_.observe(item.ioAddr, item.ioValue);
      last_io_ = Clock::now();
    }
    sensor_msgs::JointState joints; joints.header.stamp = ros::Time::now(); joints.name = group_->getVariableNames();
    actual_->copyJointGroupPositions(group_, joints.position); joint_pub_.publish(joints);
    pose_pub_.publish(pose(actual_->getGlobalLinkTransform(tip_)));
    if (ticks_++ % 100 == 0) {
      std::ostringstream out;
      out << "mode=continuous robot_state=" << int(robot_state_) << " ready=" << healthy()
          << " stream_owned=" << mode_owned_ << " buffer_points="
          << aubo_real::StreamingPolicy::queuedPoints(diagnosis_.macTargetPosDataSize)
          << " armPowerStatus=" << int(diagnosis_.armPowerStatus) << " remoteHalt=" << int(diagnosis_.remoteHalt)
          << " safety_io_code=" << io_code_ << " safety_io_valid=" << safety_.valid()
          << " DI0=" << safety_.value(0) << " DI8=" << safety_.value(2)
          << " DI1=" << safety_.value(1) << " DI9=" << safety_.value(3);
      std_msgs::String msg; msg.data = out.str(); diagnostics_pub_.publish(msg);
    }
    return true;
  }
  void stopStream() {
    // 松键/故障时先请求控制器停止，再退出本节点拥有的透传模式。
    // 不对其他程序持有的模式执行“先退出再抢占”。
    int stop_code=0, leave_code=0;
    auto result = aubo_real::releaseOwnedStream(mode_owned_,
        [&] { return stop_code=sdk_.rootServiceRobotMoveControl(aubo_robot_namespace::RobotMoveStop); },
        [&] { return leave_code=sdk_.robotServiceLeaveTcp2CanbusMode(); });
    stop_requested_=false;
    if (result == aubo_real::StreamRelease::NotOwned) return;
    if (result == aubo_real::StreamRelease::StopFailed) {
      faulted_=true; active_=false; release_required_=true;
      status("STOP_FAILED_USE_PENDANT code="+std::to_string(stop_code)); return;
    }
    if (result == aubo_real::StreamRelease::LeaveFailed) {
      faulted_=true; active_=false; release_required_=true;
      status("LEAVE_STREAM_FAILED_USE_PENDANT code="+std::to_string(leave_code)); return;
    }
    mode_owned_ = false; sent_points_ = false; stop_requested_ = false; velocity_.setZero();
  }
  bool begin() {
    if (!healthy() || robot_state_ != aubo_robot_namespace::RobotStopped) {
      latch("ROBOT_NOT_READY_WAIT_RELEASE"); return false;
    }
    master_anchor_ = master_;
    auto transform = actual_->getGlobalLinkTransform(tip_);
    slave_anchor_ = filtered_ = transform.translation(); orientation_ = transform.linear();
    *command_ = *actual_; velocity_.setZero(); sent_points_ = false;
    if (enabled_) {
      if (diagnosis_.macTargetPosDataSize != 0) { latch("CONTROLLER_BUFFER_NOT_EMPTY_WAIT_RELEASE"); return false; }
      // 只在有效按键会话开始时取得控制权；不回零、不上电、不改工具参数。
      int code = sdk_.robotServiceEnterTcp2CanbusMode();
      if (code != 0) { latch("ENTER_STREAM_REJECTED code="+std::to_string(code)); faulted_=true; return false; }
      mode_owned_ = true;
    }
    active_ = true; ++generation_; status(enabled_ ? "FOLLOWING_CONTINUOUS" : "PREVIEW_ONLY_NO_MOTION"); return true;
  }
  void cycle() {
    if (faulted_) return;
    if (have_input_ && elapsed(received_) > timeout_) {
      if (active_ || !release_required_) latch("MASTER_TIMEOUT_WAIT_RELEASE");
      return;
    }
    if (!have_input_ || !pressed_ || release_required_ || stop_requested_) return;
    if (!active_ && !begin()) return;
    if (!healthy()) { latch("ROBOT_FAULT_WAIT_RELEASE"); return; }
    if (mode_owned_ && robot_state_ == aubo_robot_namespace::RobotPaused) {
      latch("CONTROLLER_PAUSED_WAIT_RELEASE"); return;
    }
    Eigen::Vector3d delta=aubo_real::mappedMasterDelta(master_-master_anchor_,scale_,mapping_signs_);
    Eigen::Vector3d target = slave_anchor_+touch_aubo::capped(delta, radius_);
    Eigen::Isometry3d desired = Eigen::Isometry3d::Identity(); desired.translation()=target; desired.linear()=orientation_;
    target_pub_.publish(pose(desired));
    if (!enabled_) return; // 预览不进入透传、不发送任何点；只检查映射与实际反馈。
    std::vector<double> actual_q, command_q;
    actual_->copyJointGroupPositions(group_, actual_q); command_->copyJointGroupPositions(group_, command_q);
    for (int i=0; i<6; ++i) if (std::abs(actual_q[i]-command_q[i]) > 0.05) {
      latch("TRACKING_ERROR_WAIT_RELEASE"); return;
    }
    int count;
    try { count = aubo_real::StreamingPolicy::pointsToSend(diagnosis_.macTargetPosDataSize); }
    catch (const std::exception&) { latch("BUFFER_LIMIT_WAIT_RELEASE"); return; }
    if (sent_points_ && elapsed(first_send_) > 0.08 && diagnosis_.macTargetPosDataSize == 0) {
      latch("STREAM_UNDERRUN_WAIT_RELEASE"); return;
    }
    if (sent_points_ && elapsed(last_send_) > 0.05) { latch("STREAM_CYCLE_LATE_WAIT_RELEASE"); return; }
    if (!count) return;
    // 从已发送队尾继续积分，保留速度；一次短批次全部检查通过后才送给控制器。
    auto next_state = *command_;
    Eigen::VectorXd next_velocity = velocity_;
    Eigen::Vector3d next_filtered = filtered_;
    std::vector<aubo_robot_namespace::wayPoint_S> batch;
    const double dt = aubo_real::StreamingPolicy::pointPeriod();
    unsigned long session = generation_;
    for (int point=0; point<count; ++point) {
      next_filtered = touch_aubo::filtered(next_filtered, target, dt, tau_);
      Eigen::Isometry3d transform = next_state.getGlobalLinkTransform(tip_);
      Eigen::Matrix<double,6,1> twist;
      twist.head<3>() = touch_aubo::capped(gain_*(next_filtered-transform.translation()), cart_speed_);
      Eigen::AngleAxisd error(orientation_*transform.linear().transpose());
      twist.tail<3>() = touch_aubo::capped(6*error.angle()*error.axis(), 1.0);
      Eigen::MatrixXd j;
      if (!next_state.getJacobian(group_, tip_, Eigen::Vector3d::Zero(), j)) { latch("JACOBIAN_FAILED_WAIT_RELEASE"); return; }
      auto base = group_->getJointModels().front()->getParentLinkModel();
      Eigen::Matrix3d rotation = next_state.getGlobalLinkTransform(base).linear();
      j.topRows(3) = (rotation*j.topRows(3)).eval(); j.bottomRows(3) = (rotation*j.bottomRows(3)).eval();
      next_velocity = touch_aubo::jointVelocity(j, twist, next_velocity, limits_, acceleration_limits_, dt, damping_);
      if (!next_velocity.allFinite()) { latch("INVALID_VELOCITY_WAIT_RELEASE"); return; }
      std::vector<double> q; next_state.copyJointGroupPositions(group_, q);
      for (int i=0; i<6; ++i) q[i] += next_velocity[i]*dt;
      next_state.setJointGroupPositions(group_, q); next_state.update();
      if (!next_state.satisfiesBounds(group_) || scene_->isStateColliding(next_state, "manipulator_i5")) {
        latch("COLLISION_OR_LIMIT_WAIT_RELEASE"); return;
      }
      if ((next_state.getGlobalLinkTransform(tip_).translation()-slave_anchor_).norm() > radius_+0.015) {
        latch("WORKSPACE_LIMIT_WAIT_RELEASE"); return;
      }
      aubo_robot_namespace::wayPoint_S waypoint{};
      for (int i=0; i<6; ++i) waypoint.jointpos[i]=q[i];
      batch.push_back(waypoint);
    }
    // 处理计算期间到达的松键信号；会话变化后丢弃尚未发送的批次。
    ros::spinOnce();
    if (release_required_ || !aubo_real::commandAllowed(enabled_,active_,pressed_,faulted_,session,generation_,elapsed(received_),timeout_)) return;
    if (sent_points_ && elapsed(last_send_) > 0.05) { latch("STREAM_CYCLE_LATE_WAIT_RELEASE"); return; }
    if (!healthy()) { latch("ROBOT_FAULT_WAIT_RELEASE"); return; }
    int code = sdk_.robotServiceSetRobotPosData2Canbus(batch);
    if (code != 0) { latch("STREAM_SEND_FAILED code="+std::to_string(code)); faulted_=true; return; }
    *command_=next_state; velocity_=next_velocity; filtered_=next_filtered; last_send_=Clock::now();
    if (!sent_points_) first_send_=last_send_;
    sent_points_=true;
  }
 public:
  RealServo() {
    priv_.param("mapping_signs",mapping_signs_,std::vector<int>{1,1,1});
    if(!aubo_real::validMappingSigns(mapping_signs_))throw std::runtime_error("Invalid mapping_signs");
    priv_.param("motion_enabled", enabled_, false);
    priv_.param("scale", scale_, 1.0); priv_.param("radius", radius_, 0.1); priv_.param("input_timeout", timeout_, 0.2);
    priv_.param("joint_speed", speed_, 0.08); priv_.param("joint_acceleration", acceleration_, 0.15);
    priv_.param("max_cartesian_speed", cart_speed_, 0.05); priv_.param("position_gain", gain_, 6.0);
    priv_.param("filter_time_constant", tau_, 0.06); priv_.param("damping", damping_, 0.03);
    for (double x : {scale_,radius_,timeout_,speed_,acceleration_,cart_speed_,gain_,tau_,damping_})
      if (!std::isfinite(x) || x<=0) throw std::runtime_error("Invalid continuous-control parameters");
    if (scale_>2 || radius_>0.1 || speed_>0.1 || acceleration_>0.2 || cart_speed_>0.08 || timeout_>0.25)
      throw std::runtime_error("Real continuous commissioning limits exceeded");
    model_=loader_.getModel(); if (!model_) throw std::runtime_error("Robot model unavailable");
    group_=model_->getJointModelGroup("manipulator_i5"); tip_=model_->getLinkModel("wrist3_Link");
    if (!group_ || !tip_ || group_->getVariableCount()!=6) throw std::runtime_error("AUBO-i5 model required");
    actual_.reset(new moveit::core::RobotState(model_)); actual_->setToDefaultValues();
    command_.reset(new moveit::core::RobotState(*actual_)); scene_.reset(new planning_scene::PlanningScene(model_));
    velocity_=Eigen::VectorXd::Zero(6); limits_.resize(6); acceleration_limits_.resize(6);
    for (int i=0;i<6;++i) {
      const auto& b=model_->getVariableBounds(group_->getVariableNames()[i]);
      limits_[i]=b.velocity_bounded_ ? std::min(speed_,b.max_velocity_) : speed_;
      acceleration_limits_[i]=b.acceleration_bounded_ ? std::min(acceleration_,b.max_acceleration_) : acceleration_;
      if (limits_[i]<=0 || acceleration_limits_[i]<=0) throw std::runtime_error("Invalid model limits");
    }
    joint_pub_=nh_.advertise<sensor_msgs::JointState>("/aubo_real/joint_states",1);
    pose_pub_=nh_.advertise<geometry_msgs::PoseStamped>("/aubo_real/actual_pose",1);
    target_pub_=nh_.advertise<geometry_msgs::PoseStamped>("/aubo_real/target",1);
    status_pub_=nh_.advertise<std_msgs::String>("/aubo_real/status",1,true);
    diagnostics_pub_=nh_.advertise<std_msgs::String>("/aubo_real/diagnostics",1,true);
    std::string ip,user,password; int port;
    priv_.param<std::string>("robot_ip",ip,"192.168.10.2"); priv_.param("robot_port",port,8899);
    priv_.param<std::string>("username",user,"aubo"); priv_.param<std::string>("password",password,"123456");
    int code=sdk_.robotServiceLogin(ip.c_str(),port,user.c_str(),password.c_str());
    if (code!=0) throw std::runtime_error("SDK login failed code="+std::to_string(code));
    logged_in_=true; bool real=false;
    if (sdk_.robotServiceGetIsRealRobotExist(real)!=0 || !real || !read())
      throw std::runtime_error("Cannot confirm real robot feedback");
    master_sub_=nh_.subscribe("/aubo_real/master",1,&RealServo::input,this,ros::TransportHints().tcpNoDelay());
    status(enabled_ ? "CONTINUOUS_ENABLED_WAIT_RELEASE" : "PREVIEW_ONLY_WAIT_RELEASE");
  }
  ~RealServo() { if (logged_in_) { stopStream(); sdk_.robotServiceLogout(); } }
  void run() {
    ros::WallRate rate(100);
    while (ros::ok()) {
      ros::spinOnce();
      if (stop_requested_) stopStream();
      if (!read()) { latch("FEEDBACK_LOST"); faulted_=true; stopStream(); break; }
      ros::spinOnce();
      if (stop_requested_) stopStream();
      cycle();
      if (stop_requested_) stopStream();
      rate.sleep();
    }
  }
};
int main(int argc,char**argv) {
  if (!aubo_real::runtimeFilesAvailable(std::cerr)) return 2;
  ros::init(argc,argv,"aubo_real_follow");
  try { RealServo node; node.run(); }
  catch (const std::exception& error) { std::cerr<<"AUBO_REAL_STARTUP_ERROR: "<<error.what()<<std::endl; ROS_FATAL_STREAM(error.what()); return 1; }
  return 0;
}
