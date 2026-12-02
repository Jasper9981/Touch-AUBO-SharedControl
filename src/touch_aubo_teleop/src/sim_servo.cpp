// 连续运动学仿真节点：Touch 相对位移 → 末端速度 → 微分逆解 → 仿真关节状态。
// 此节点直接生成 /joint_states；仅用于当前 RViz 仿真，不是 AUBO 实机驱动。
#include <ros/ros.h>
#include <sensor_msgs/JointState.h>
#include <geometry_msgs/PoseStamped.h>
#include <std_msgs/String.h>
#include <moveit_msgs/PlanningScene.h>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/planning_scene/planning_scene.h>
#include <touch_aubo_teleop/MasterState.h>
#include <touch_aubo_teleop/servo_math.h>
#include <chrono>
#include <stdexcept>

class SimServo {
  // 单线程运行：订阅回调和控制更新通过 spinOnce 顺序执行，无需共享状态互斥锁。
  ros::NodeHandle nh_, priv_{"~"};
  robot_model_loader::RobotModelLoader loader_{"robot_description", false};
  moveit::core::RobotModelPtr model_;
  std::unique_ptr<moveit::core::RobotState> state_;
  std::unique_ptr<planning_scene::PlanningScene> scene_;
  const moveit::core::JointModelGroup* group_;
  const moveit::core::LinkModel* tip_;
  ros::Publisher joint_pub_, pose_pub_, target_pub_, status_pub_;
  ros::Subscriber master_sub_, scene_sub_;
  // 关节量单位：速度 rad/s、加速度 rad/s²；末端位置与主手位置均使用米。
  Eigen::VectorXd velocity_, limits_, accelerations_;
  // 两端锚点在每次重新按下离合键时记录，用相对位移避免绝对坐标不匹配。
  Eigen::Vector3d master_, previous_master_, master_anchor_, slave_anchor_, filtered_target_;
  // 按键按下时的末端旋转矩阵，是本次跟随期间的姿态参考。
  Eigen::Matrix3d orientation_;
  std::vector<int> axes_, signs_;
  double scale_, radius_, timeout_, speed_, gain_, tau_, damping_, acceleration_, joint_speed_, last_stamp_ = -1;
  // 启动或故障后必须先收到松键信号，禁止一直按住时自动恢复运动。
  bool active_ = false, release_required_ = true, have_previous_ = false;
  double master_jump_;
  std::string status_;
  // 单调时钟用于断流检测与周期计算，避免系统时钟校正影响超时判断。
  using Clock = std::chrono::steady_clock;
  Clock::time_point received_ = Clock::now();

  void status(const std::string& text) {
    // 状态变化时才发布日志；话题采用锁存，新启动的诊断工具能立即看到当前状态。
    if (text == status_) return;
    status_ = text;
    std_msgs::String msg; msg.data = text; status_pub_.publish(msg);
    ROS_INFO_STREAM("sim servo: " << text);
  }
  void stop(const std::string& reason) {
    // 松键或故障时冻结仿真位置，并清零速度；正常跟随时速度不会逐周期清零。
    active_ = false; release_required_ = true; velocity_.setZero(); status(reason);
  }
  geometry_msgs::PoseStamped pose(const Eigen::Isometry3d& transform) {
    // 将 Eigen 刚体变换转换成 ROS 位姿，统一标记为机器人模型的全局参考系。
    geometry_msgs::PoseStamped msg;
    msg.header.stamp = ros::Time::now(); msg.header.frame_id = model_->getModelFrame();
    msg.pose.position.x = transform.translation().x();
    msg.pose.position.y = transform.translation().y();
    msg.pose.position.z = transform.translation().z();
    Eigen::Quaterniond q(transform.linear());
    msg.pose.orientation.x = q.x(); msg.pose.orientation.y = q.y();
    msg.pose.orientation.z = q.z(); msg.pose.orientation.w = q.w();
    return msg;
  }
  void input(const touch_aubo_teleop::MasterState::ConstPtr& msg) {
    Eigen::Vector3d p(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);
    double stamp = msg->header.stamp.toSec();
    double age = (ros::Time::now() - msg->header.stamp).toSec();
    // 同时校验采样有效性、坐标系、有限数值、时间先后与消息时效，拒绝旧帧重放。
    if (!msg->valid || msg->header.frame_id != "touch_base" || !p.allFinite() ||
        stamp <= last_stamp_ || age < -0.05 || age > timeout_) {
      have_previous_ = false; stop("INVALID_INPUT_WAIT_RELEASE"); return;
    }
    // 即使新消息已恢复，也要识别此前的断流，避免按键持续按住时直接重新使能。
    if (have_previous_ && std::chrono::duration<double>(Clock::now()-received_).count() > timeout_)
      stop("INPUT_TIMEOUT_WAIT_RELEASE");
    last_stamp_ = stamp; received_ = Clock::now(); master_ = p;
    if (!msg->clutch) {
      // 松键允许下一次按下重新对齐；松键期间移动主手不会带动从端。
      active_ = false; release_required_ = false; velocity_.setZero();
      previous_master_ = p; have_previous_ = true; status("READY"); return;
    }
    if (release_required_) return;
    if (have_previous_ && (p - previous_master_).norm() > master_jump_) {
      // 按逐采样位移检测突跳，而不是按主从总误差判断。
      stop("MASTER_JUMP_WAIT_RELEASE"); return;
    }
    previous_master_ = p; have_previous_ = true;
    if (!active_) {
      // 新的按键会话：记录两端当前位置和从端姿态，滤波器从当前位姿开始。
      master_anchor_ = p;
      const auto& transform = state_->getGlobalLinkTransform(tip_);
      slave_anchor_ = filtered_target_ = transform.translation();
      orientation_ = transform.linear(); velocity_.setZero(); active_ = true;
      status("FOLLOWING");
    }
  }
  void scene(const moveit_msgs::PlanningScene::ConstPtr& msg) {
    // 同步 MoveIt 的完整/增量场景；碰撞检查始终使用本节点的候选关节状态。
    if (!scene_->usePlanningSceneMsg(*msg)) stop("SCENE_UPDATE_FAILED_WAIT_RELEASE");
  }
 public:
  SimServo() {
    // 启动时检查仿真配置，避免将直接发布关节状态的节点误当成实机控制器。
    bool simulation_only = false;
    priv_.param("simulation_only", simulation_only, false);
    if (!simulation_only) throw std::runtime_error("sim_servo requires simulation_only=true");
    std::string controller;
    nh_.getParam("/move_group/moveit_controller_manager", controller);
    if (controller != "moveit_fake_controller_manager/MoveItFakeControllerManager")
      throw std::runtime_error("sim_servo requires the fake simulation controller");
    model_ = loader_.getModel();
    if (!model_) throw std::runtime_error("Robot model unavailable");
    group_ = model_->getJointModelGroup("manipulator_i5");
    tip_ = model_->getLinkModel("wrist3_Link");
    if (!group_ || !tip_ || group_->getVariableCount() != 6)
      throw std::runtime_error("AUBO-i5 group/tip unavailable");
    state_.reset(new moveit::core::RobotState(model_));
    state_->setToDefaultValues();
    if (!state_->setToDefaultValues(group_, "home")) throw std::runtime_error("Home state unavailable");
    state_->update();
    scene_.reset(new planning_scene::PlanningScene(model_));
    // 参数由 teleop.yaml 加载；位置映射、滤波、阻尼及运动限制可分别调整。
    priv_.param("mapping/scale", scale_, 1.5);
    priv_.param("mapping/radius", radius_, 0.25);
    priv_.param("mapping/master_jump", master_jump_, 0.03);
    priv_.param("input_timeout", timeout_, 0.25);
    priv_.param("servo/max_cartesian_speed", speed_, 0.8);
    priv_.param("servo/position_gain", gain_, 8.0);
    priv_.param("servo/filter_time_constant", tau_, 0.04);
    priv_.param("servo/damping", damping_, 0.03);
    priv_.param("servo/max_joint_acceleration", acceleration_, 6.0);
    priv_.param("servo/max_joint_velocity", joint_speed_, 2.0);
    priv_.param("mapping/axes", axes_, std::vector<int>{2, 0, 1});
    priv_.param("mapping/signs", signs_, std::vector<int>{-1, -1, 1});
    auto sorted_axes = axes_; std::sort(sorted_axes.begin(), sorted_axes.end());
    if (sorted_axes != std::vector<int>({0, 1, 2}) || signs_.size() != 3 ||
        std::any_of(signs_.begin(), signs_.end(), [](int x){return x != -1 && x != 1;}))
      throw std::runtime_error("Invalid axis mapping");
    for (double x : {scale_, radius_, master_jump_, timeout_, speed_, gain_, tau_, damping_, acceleration_, joint_speed_})
      if (!std::isfinite(x) || x <= 0) throw std::runtime_error("Servo parameters must be positive and finite");
    velocity_ = Eigen::VectorXd::Zero(6); limits_.resize(6); accelerations_.resize(6);
    double velocity_scale, acceleration_scale;
    priv_.param("velocity_scaling", velocity_scale, 1.0);
    priv_.param("acceleration_scaling", acceleration_scale, 1.0);
    if (!(velocity_scale > 0 && velocity_scale <= 1 && acceleration_scale > 0 && acceleration_scale <= 1))
      throw std::runtime_error("Invalid joint scaling");
    for (int i = 0; i < 6; ++i) {
      // 配置上限与模型上限取较小值，再应用速度/加速度缩放比例。
      const auto& bounds = model_->getVariableBounds(group_->getVariableNames()[i]);
      limits_[i] = (bounds.velocity_bounded_ ? std::min(joint_speed_, bounds.max_velocity_) : joint_speed_) * velocity_scale;
      accelerations_[i] = (bounds.acceleration_bounded_ ? std::min(acceleration_, bounds.max_acceleration_) : acceleration_) * acceleration_scale;
      if (limits_[i] <= 0 || accelerations_[i] <= 0) throw std::runtime_error("Invalid model limits");
    }
    // 连续模式下本节点是唯一的仿真关节状态源；队列为 1，优先处理最新数据。
    joint_pub_ = nh_.advertise<sensor_msgs::JointState>("/joint_states", 1);
    pose_pub_ = nh_.advertise<geometry_msgs::PoseStamped>("/teleop/slave_pose", 1);
    target_pub_ = nh_.advertise<geometry_msgs::PoseStamped>("/teleop/target", 1);
    status_pub_ = nh_.advertise<std_msgs::String>("/teleop/status", 1, true);
    master_sub_ = nh_.subscribe("/teleop/master", 1, &SimServo::input, this, ros::TransportHints().tcpNoDelay());
    scene_sub_ = nh_.subscribe("/move_group/monitored_planning_scene", 1, &SimServo::scene, this);
    status("WAIT_RELEASE");
  }
  void update(double dt) {
    if (active_ && std::chrono::duration<double>(Clock::now()-received_).count() > timeout_)
      stop("INPUT_TIMEOUT_WAIT_RELEASE");
    if (active_) {
      // 先将主手相对位移做轴置换、符号变换与比例缩放，再限制会话目标半径。
      Eigen::Vector3d delta;
      for (int i = 0; i < 3; ++i) delta[i] = scale_ * signs_[i] * (master_[axes_[i]] - master_anchor_[axes_[i]]);
      Eigen::Vector3d target = slave_anchor_ + touch_aubo::capped(delta, radius_);
      // 一阶低通滤波削弱手部抖动和采样阶梯；时间常数越大越平滑，但滞后也越大。
      filtered_target_ = touch_aubo::filtered(filtered_target_, target, dt, tau_);
      const Eigen::Isometry3d current = state_->getGlobalLinkTransform(tip_);
      Eigen::Matrix<double, 6, 1> twist;
      // twist 前三项为线速度，后三项为角速度；位置误差反馈产生跟随速度。
      twist.head<3>() = touch_aubo::capped(gain_ * (filtered_target_ - current.translation()), speed_);
      // 旋转误差用轴角表达，驱动末端保持按键按下时的姿态。
      Eigen::AngleAxisd error(orientation_ * current.linear().transpose());
      twist.tail<3>() = touch_aubo::capped(6.0 * error.angle() * error.axis(), 1.5);
      Eigen::MatrixXd jacobian;
      if (!state_->getJacobian(group_, tip_, Eigen::Vector3d::Zero(), jacobian)) {
        stop("JACOBIAN_FAILED_WAIT_RELEASE"); return;
      }
      // MoveIt 的组雅可比以首关节父坐标系表达；将线、角速度部分均转到全局系。
      // 这样雅可比与上面的全局末端误差使用同一个参考系。
      const auto* base = group_->getJointModels().front()->getParentLinkModel();
      Eigen::Matrix3d rotation = state_->getGlobalLinkTransform(base).linear();
      jacobian.topRows(3) = (rotation * jacobian.topRows(3)).eval();
      jacobian.bottomRows(3) = (rotation * jacobian.bottomRows(3)).eval();
      // 阻尼最小二乘逆解，并以保留的上一周期速度限制加速度，避免频繁起停。
      Eigen::VectorXd next_velocity = touch_aubo::jointVelocity(jacobian, twist, velocity_, limits_, accelerations_, dt, damping_);
      if (!next_velocity.allFinite()) { stop("INVALID_VELOCITY_WAIT_RELEASE"); return; }
      std::vector<double> q; state_->copyJointGroupPositions(group_, q);
      moveit::core::RobotState candidate(*state_);
      // 按关节位移细分本周期运动，同时检查中间状态与终点，减少跨越障碍的可能。
      // 这是离散碰撞采样，并不等同于严格的连续碰撞检测。
      int subdivisions = std::max(1, int(std::ceil(next_velocity.cwiseAbs().maxCoeff() * dt / 0.01)));
      for (int j = 1; j <= subdivisions; ++j) {
        auto next = q;
        for (int i = 0; i < 6; ++i) next[i] += next_velocity[i] * dt * j / subdivisions;
        candidate.setJointGroupPositions(group_, next); candidate.update();
        if (!candidate.satisfiesBounds(group_) || scene_->isStateColliding(candidate, "manipulator_i5")) {
          stop("COLLISION_OR_LIMIT_WAIT_RELEASE"); return;
        }
      }
      // 所有候选状态均通过检查后才提交，出错时保持上一个已接受的仿真位置。
      *state_ = candidate; velocity_ = next_velocity;
      Eigen::Isometry3d desired = Eigen::Isometry3d::Identity();
      desired.translation() = target; desired.linear() = orientation_;
      target_pub_.publish(pose(desired));
    }
  }
  void publish() {
    // 即使处于松键/停止状态也持续发布，保证 TF、RViz 和诊断工具及时获取状态。
    sensor_msgs::JointState msg;
    msg.header.stamp = ros::Time::now(); msg.name = group_->getVariableNames();
    state_->copyJointGroupPositions(group_, msg.position);
    msg.velocity.assign(velocity_.data(), velocity_.data()+velocity_.size());
    joint_pub_.publish(msg); pose_pub_.publish(pose(state_->getGlobalLinkTransform(tip_)));
  }
  void run() {
    // 使用墙钟按 100 Hz 调度，不依赖 Gazebo /clock；这不是硬实时保证。
    ros::WallRate rate(100);
    auto previous = Clock::now();
    while (ros::ok()) {
      ros::spinOnce();
      auto now = Clock::now(); double dt = std::chrono::duration<double>(now-previous).count(); previous = now;
      // 周期严重超时时停止；积分步长另外限幅，避免调度延迟变成一次大位移。
      if (dt > 0.05 && active_) stop("SERVO_OVERRUN_WAIT_RELEASE");
      update(std::max(0.001, std::min(dt, 0.02))); publish(); rate.sleep();
    }
  }
};
int main(int argc, char** argv) {
  ros::init(argc, argv, "sim_servo");
  try { SimServo servo; servo.run(); }
  catch (const std::exception& error) { ROS_FATAL_STREAM(error.what()); return 1; }
  return 0;
}
