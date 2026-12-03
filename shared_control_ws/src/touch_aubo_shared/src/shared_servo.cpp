// 独立共享控制仿真：本文件由原连续仿真复制演进，原工程不修改。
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
#include <touch_aubo_shared/control.h>
#include <touch_aubo_shared/online_scene.h>
#include <visualization_msgs/MarkerArray.h>
#include <shape_msgs/SolidPrimitive.h>
#include <fstream>
#include <chrono>
#include <stdexcept>
#include <sstream>
#include <iomanip>

class SharedServo {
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
  std::vector<shared::Sphere> obstacles_;
  shared::Actor actor_;
  Eigen::Vector3d task_start_,task_goal_,task_waypoint_;
  bool has_waypoint_=false;
  std::vector<Eigen::Vector3d> task_waypoints_;
  shared::TaskProgress task_progress_;
  double goal_tolerance_=0.02;
  std::string method_;
  double alpha_=0, fixed_=0.5;
  std::ofstream log_;
  ros::Publisher markers_pub_, evidence_pub_;
  std::vector<geometry_msgs::Point> human_path_, actual_path_;
  unsigned evidence_ticks_=0;
  // 统计终点之前已越过的球；中间目标访问顺序单独记录。
  int requiredObstacles() const {
    const Eigen::Vector3d forward=(task_goal_-task_start_).normalized();
    int required=0;
    for(const auto& o:obstacles_)if((task_goal_-o.p).dot(forward)>o.r+shared::TOOL_RADIUS+goal_tolerance_)++required;
    return required;
  }
  int passedObstacles(const Eigen::Vector3d& p) const {
    const Eigen::Vector3d forward=(task_goal_-task_start_).normalized();
    int passed=0;
    for(const auto& o:obstacles_)if((task_goal_-o.p).dot(forward)>o.r+shared::TOOL_RADIUS+goal_tolerance_ &&
      (p-o.p).dot(forward)>o.r+shared::TOOL_RADIUS)++passed;
    return passed;
  }
  void evidence(const Eigen::Vector3d& p,const Eigen::Vector3d& target,const Eigen::Vector3d& human,
                const shared::Decision& d,const Eigen::Vector3d& actual,bool blocked) {
    // 图形只以约 10 Hz 更新，CSV 仍逐周期记录，避免长轨迹显示拖慢伺服。
    if(++evidence_ticks_%10==0 || blocked) {
    visualization_msgs::MarkerArray out;
    auto point=[](const Eigen::Vector3d& v){geometry_msgs::Point q;q.x=v.x();q.y=v.y();q.z=v.z();return q;};
    auto marker=[&](int id,int type){visualization_msgs::Marker m;m.header.frame_id=model_->getModelFrame();m.header.stamp=ros::Time::now();m.ns="attribution";m.id=id;m.type=type;m.action=m.ADD;m.pose.orientation.w=1;m.color.a=1;return m;};
    std::vector<Eigen::Vector3d> vectors{human,d.guide.autonomous,d.velocity-human,actual};
    const double colors[4][3]={{0.2,0.6,1},{1,.65,.1},{1,.2,.8},{.2,1,.35}};
    for(int i=0;i<4;++i){auto m=marker(i,visualization_msgs::Marker::ARROW);m.points={point(p),point(p+.35*vectors[i])};m.scale.x=.005;m.scale.y=.012;m.scale.z=.016;m.color.r=colors[i][0];m.color.g=colors[i][1];m.color.b=colors[i][2];out.markers.push_back(m);}
    auto hud=marker(4,visualization_msgs::Marker::TEXT_VIEW_FACING);hud.pose.position=point(Eigen::Vector3d(-.25,0,1.30));hud.scale.z=.035;
    hud.color.r=hud.color.g=hud.color.b=1;
    std::ostringstream label;label<<std::fixed<<std::setprecision(3)<<method_<<" alpha="<<d.alpha<<" correction="<<(d.velocity-human).norm()<<" m/s"<<(blocked?" BLOCKED":"")<<"\nBlue=human Orange=auto Pink=correction Green=executed";
    hud.text=label.str()+"\nApproach obstacles="+std::to_string(passedObstacles(p))+"/"+std::to_string(requiredObstacles())+"  Stage="+std::string(task_progress_.complete?"COMPLETE":(task_progress_.next_waypoint<task_waypoints_.size()?("TO WAYPOINT "+std::to_string(task_progress_.next_waypoint+1)):"TO GOAL"))+"  Goal error="+std::to_string((p-task_goal_).norm())+" m"+((p-task_goal_).norm()<=goal_tolerance_?" (inside goal region)":"");out.markers.push_back(hud);
    if(human_path_.size()>1200){human_path_.erase(human_path_.begin());actual_path_.erase(actual_path_.begin());}
    human_path_.push_back(point(target));actual_path_.push_back(point(state_->getGlobalLinkTransform(tip_).translation()));
    for(int i=0;i<2;++i){auto trail=marker(5+i,visualization_msgs::Marker::LINE_STRIP);trail.scale.x=.003;trail.color.r=i?0.2:0.2;trail.color.g=i?1.:.6;trail.color.b=i?.35:1.;trail.points=i?actual_path_:human_path_;out.markers.push_back(trail);}
    evidence_pub_.publish(out);
    }
    if(log_){log_<<std::setprecision(12)<<ros::Time::now().toSec()<<','<<method_<<','<<d.alpha<<','<<p.x()<<','<<p.y()<<','<<p.z()<<','<<target.x()<<','<<target.y()<<','<<target.z()<<','<<human.norm()<<','<<(d.velocity-human).norm()<<','<<d.guide.distance<<','<<blocked;
      for(const auto&v:{human,d.guide.autonomous,d.velocity,actual})log_<<','<<v.x()<<','<<v.y()<<','<<v.z();log_<<','<<(p-task_goal_).norm()<<','<<passedObstacles(p)<<','<<requiredObstacles()<<','<<((p-task_goal_).norm()<=goal_tolerance_ && passedObstacles(p)==requiredObstacles() && (!has_waypoint_||task_progress_.waypoint_reached))<<','<<task_progress_.waypoint_reached<<','<<task_progress_.next_waypoint<<','<<task_progress_.complete<<'\n';}
  }
  void setupShared() {
    priv_.param<std::string>("method",method_,"rule");
    priv_.param("fixed_weight",fixed_,0.5);
    if(method_!="manual"&&method_!="fixed"&&method_!="rule"&&method_!="sac")throw std::runtime_error("Invalid shared method");
    if(fixed_<0||fixed_>1||!std::isfinite(fixed_))throw std::runtime_error("Invalid fixed weight");
    if(method_=="sac") {std::string path;priv_.param<std::string>("policy",path,"");actor_.load(path);}
    std::string scenario;priv_.param<std::string>("scenario",scenario,"single");
    if(scenario!="none"&&scenario!="single"&&scenario!="multi")throw std::runtime_error("Invalid scenario");
    auto origin=state_->getGlobalLinkTransform(tip_).translation();
    // 三种场景共用 home 起点和终点，只改变障碍布局，便于配对比较。
    task_start_=origin;
    std::vector<double> goal_offset;
    priv_.param(scenario=="multi"?"task/multi_goal_offset":"task/goal_offset",goal_offset,scenario=="multi"?std::vector<double>{0,0.40,0}:std::vector<double>{0,0.24,0});
    if(goal_offset.size()!=3)throw std::runtime_error("Invalid task goal offset");
    Eigen::Vector3d offset(goal_offset[0],goal_offset[1],goal_offset[2]);
    if(!offset.allFinite()||offset.norm()>radius_||offset.norm()<.04)throw std::runtime_error("Goal outside mapping workspace");
    task_goal_=task_start_+offset;
    task_waypoint_=shared::taskWaypoint(task_start_,task_goal_);
    has_waypoint_=scenario=="multi";
    priv_.param("task/goal_tolerance",goal_tolerance_,0.02);
    if(!std::isfinite(goal_tolerance_)||goal_tolerance_<=0||goal_tolerance_>.05)throw std::runtime_error("Invalid goal tolerance");
    // 默认桌面略低于初始笔尖；球心高度 = 桌面高度 + 球半径。
    double table_top;
    priv_.param("table_height",table_top,origin.z()-0.055);
    if(!std::isfinite(table_top)||table_top<=0.05)throw std::runtime_error("Invalid table height");
    int scene_seed;priv_.param("scene_seed",scene_seed,-1);
    if(scene_seed<0)scene_seed=int(std::random_device{}() & 0x7fffffff);
    priv_.setParam("resolved_scene_seed",scene_seed);
    if(scenario=="single")obstacles_.push_back({origin+Eigen::Vector3d(0,0.14,0),0.035});
    if(scenario=="multi")obstacles_=shared::randomTableObstacles(task_start_,task_goal_,table_top,unsigned(scene_seed));
    // 可选完整覆盖障碍列表：[全局 x,y,z,半径]，不自动从相机获取。
    std::vector<double> custom;
    if(priv_.getParam("obstacles",custom)){
      if(custom.size()%4||custom.size()>20)throw std::runtime_error("Use at most five [x,y,z,r] spheres");
      obstacles_.clear();for(size_t i=0;i<custom.size();i+=4){
        for(int k=0;k<4;++k)if(!std::isfinite(custom[i+k]))throw std::runtime_error("Invalid obstacle");
        if(custom[i+3]<=0)throw std::runtime_error("Invalid radius");
        obstacles_.push_back({Eigen::Vector3d(custom[i],custom[i+1],custom[i+2]),custom[i+3]});
      }
    }
    for(auto& obstacle:obstacles_)obstacle.p.z()=table_top+obstacle.r;
    if(has_waypoint_){
      if(obstacles_.size()!=3)throw std::runtime_error("Waypoint multi scene requires three spheres");
      task_waypoints_=shared::obstacleWaypoints(obstacles_,task_start_.z());
      task_waypoint_=task_waypoints_.front();
    }
    visualization_msgs::MarkerArray markers;
    // 桌板和桌腿均使用与可视化一致的 BOX 加入碰撞场景。
    auto box=[&](int id,const Eigen::Vector3d& center,const Eigen::Vector3d& size,double yaw=0){
      moveit_msgs::CollisionObject object;object.header.frame_id=model_->getModelFrame();
      object.id="experiment_table_"+std::to_string(id);
      shape_msgs::SolidPrimitive shape;shape.type=shape_msgs::SolidPrimitive::BOX;
      shape.dimensions={size.x(),size.y(),size.z()};
      geometry_msgs::Pose pose;pose.orientation.w=std::cos(yaw/2);pose.orientation.z=std::sin(yaw/2);
      pose.position.x=center.x();pose.position.y=center.y();pose.position.z=center.z();
      object.primitives.push_back(shape);object.primitive_poses.push_back(pose);object.operation=object.ADD;
      if(!scene_->processCollisionObjectMsg(object))throw std::runtime_error("Cannot add table");
      visualization_msgs::Marker marker;marker.header=object.header;marker.ns="experiment_table";
      marker.id=id;marker.type=marker.CUBE;marker.action=marker.ADD;marker.pose=pose;
      marker.scale.x=size.x();marker.scale.y=size.y();marker.scale.z=size.z();
      marker.color.r=.55;marker.color.g=.38;marker.color.b=.22;marker.color.a=1;
      markers.markers.push_back(marker);
    };
    // 根据球的水平范围扩展桌板，保证自定义球也有支撑。
    double xmin=origin.x()-.20,xmax=origin.x()+.20;
    double ymin=origin.y()+.065,ymax=origin.y()+.505;
    for(const auto& o:obstacles_){xmin=std::min(xmin,o.p.x()-o.r-.02);xmax=std::max(xmax,o.p.x()+o.r+.02);
      ymin=std::min(ymin,o.p.y()-o.r-.02);ymax=std::max(ymax,o.p.y()+o.r+.02);}
    box(0,Eigen::Vector3d((xmin+xmax)/2,(ymin+ymax)/2,table_top-.010),Eigen::Vector3d(ymax-ymin,xmax-xmin,.02),1.5707963267948966);
    int leg=1;
    for(double x:{xmin+.025,xmax-.025})for(double y:{ymin+.025,ymax-.025})
      box(leg++,Eigen::Vector3d(x,y,(table_top-.02)/2),Eigen::Vector3d(.030,.030,table_top-.02));
    int index=0;
    for(const auto&o:obstacles_){
      moveit_msgs::CollisionObject object;object.header.frame_id=model_->getModelFrame();object.id="shared_"+std::to_string(index);
      shape_msgs::SolidPrimitive sphere;sphere.type=shape_msgs::SolidPrimitive::SPHERE;sphere.dimensions={o.r};
      geometry_msgs::Pose p;p.position.x=o.p.x();p.position.y=o.p.y();p.position.z=o.p.z();p.orientation.w=1;
      object.primitives.push_back(sphere);object.primitive_poses.push_back(p);object.operation=moveit_msgs::CollisionObject::ADD;
      if(!scene_->processCollisionObjectMsg(object))throw std::runtime_error("Cannot add obstacle");
      visualization_msgs::Marker marker;marker.header=object.header;marker.ns="obstacles";marker.id=index++;marker.type=visualization_msgs::Marker::SPHERE;
      marker.action=visualization_msgs::Marker::ADD;marker.pose=p;marker.scale.x=marker.scale.y=marker.scale.z=2*o.r;
      marker.color.r=1;marker.color.g=0.25;marker.color.b=0.1;marker.color.a=0.8;markers.markers.push_back(marker);
    }
    // 标记是任务参考，不加入碰撞场景，也不会替操作者自动驶向终点。
    for(int i=0;i<(2+int(task_waypoints_.size()));++i){
      const Eigen::Vector3d point=i==0?task_start_:(i==1?task_goal_:task_waypoints_[i-2]);
      visualization_msgs::Marker mark;mark.header.frame_id=model_->getModelFrame();
      mark.ns="task_endpoints";mark.id=i;mark.type=mark.CYLINDER;mark.action=mark.ADD;
      mark.pose.orientation.w=1;mark.pose.position.x=point.x();mark.pose.position.y=point.y();mark.pose.position.z=point.z();
      mark.scale.x=mark.scale.y=2*goal_tolerance_;mark.scale.z=.003;
      mark.color.r=i>=2?1:0;mark.color.g=1;mark.color.b=i==1?1:0;mark.color.a=.8;markers.markers.push_back(mark);
      mark.id=i+4;mark.type=mark.TEXT_VIEW_FACING;mark.pose.position.z+=.065;
      mark.scale.z=.025;mark.color.r=mark.color.g=mark.color.b=1;
      mark.text=i==0?"START":(i==1?"GOAL (2 cm)":("WAYPOINT "+std::to_string(i-1)+" (2 cm)"));markers.markers.push_back(mark);
    }
    if(scene_->isStateColliding(*state_,"manipulator_i5"))throw std::runtime_error("Initial scene collides: change obstacles");
    markers_pub_=nh_.advertise<visualization_msgs::MarkerArray>("/shared/obstacles",1,true);markers_pub_.publish(markers);
    std::string path;priv_.param<std::string>("log_file",path,"");
    if(!path.empty()){
      log_.open(path);if(!log_)throw std::runtime_error("Cannot open experiment log");
      std::ofstream meta(path+".metadata.json");
      meta<<"{\"method\":\""<<method_<<"\",\"mapping_scale\":"<<scale_<<",\"mapping_radius\":"<<radius_<<",\"table_height\":"<<table_top<<",\"table_yaw\":1.5707963267948966,\"scene_seed\":"<<scene_seed<<",\"start\":["<<task_start_.x()<<','<<task_start_.y()<<','<<task_start_.z()<<"],\"goal\":["<<task_goal_.x()<<','<<task_goal_.y()<<','<<task_goal_.z()<<"],\"goal_tolerance\":"<<goal_tolerance_<<",\"requires_waypoint\":"<<(has_waypoint_?"true":"false")<<",\"waypoint\":["<<task_waypoint_.x()<<','<<task_waypoint_.y()<<','<<task_waypoint_.z()<<"],\"waypoints\":[";
      for(size_t i=0;i<task_waypoints_.size();++i){const auto& w=task_waypoints_[i];if(i)meta<<',';meta<<'['<<w.x()<<','<<w.y()<<','<<w.z()<<']';}
      meta<<"],\"obstacles\":[";
      for(size_t i=0;i<obstacles_.size();++i){const auto&o=obstacles_[i];if(i)meta<<',';meta<<'['<<o.p.x()<<','<<o.p.y()<<','<<o.p.z()<<','<<o.r<<']';}meta<<"]}";
      log_<<"time,method,alpha,x,y,z,target_x,target_y,target_z,human_speed,correction,tip_clearance,blocked,human_vx,human_vy,human_vz,auto_vx,auto_vy,auto_vz,mixed_vx,mixed_vy,mixed_vz,actual_vx,actual_vy,actual_vz,goal_error,passed_obstacles,required_obstacles,inside_goal_after_obstacles,waypoint_reached,waypoints_reached,task_complete\n";
    }
    ROS_INFO_STREAM("SHARED SIMULATION ONLY method="<<method_<<" scenario="<<scenario<<" seed="<<scene_seed<<" obstacles="<<obstacles_.size()<<" start="<<task_start_.transpose()<<" goal="<<task_goal_.transpose());
  }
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
    if(text!="FOLLOWING") {
      visualization_msgs::MarkerArray idle;
      for(int i=0;i<4;++i){visualization_msgs::Marker m;m.header.frame_id=model_->getModelFrame();m.ns="attribution";m.id=i;m.action=m.DELETE;idle.markers.push_back(m);}
      visualization_msgs::Marker hud;hud.header.frame_id=model_->getModelFrame();hud.ns="attribution";hud.id=4;hud.action=hud.ADD;hud.type=hud.TEXT_VIEW_FACING;hud.pose.orientation.w=1;hud.pose.position.x=-.25;hud.pose.position.z=1.3;hud.scale.z=.035;hud.color.r=hud.color.g=hud.color.b=hud.color.a=1;hud.text=method_+" INACTIVE: "+text;idle.markers.push_back(hud);evidence_pub_.publish(idle);
    }
    std_msgs::String msg; msg.data = text; status_pub_.publish(msg);
    ROS_INFO_STREAM("sim servo: " << text);
  }
  void stop(const std::string& reason) {
    // 松键或故障时冻结仿真位置，并清零速度；正常跟随时速度不会逐周期清零。
    active_ = false; release_required_ = true; velocity_.setZero(); alpha_=0; status(reason);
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
    if (!msg->valid || msg->header.frame_id != "touch_input" || !p.allFinite() ||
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
      orientation_ = transform.linear(); velocity_.setZero(); alpha_=0; active_ = true;
      status("FOLLOWING");
    }
  }
  void scene(const moveit_msgs::PlanningScene::ConstPtr& msg) {
    // 同步 MoveIt 的完整/增量场景；碰撞检查始终使用本节点的候选关节状态。
    if (!scene_->usePlanningSceneMsg(*msg)) stop("SCENE_UPDATE_FAILED_WAIT_RELEASE");
  }
 public:
  SharedServo() {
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
    priv_.param("mapping/signs", signs_, std::vector<int>{1, 1, 1});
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
    master_sub_ = nh_.subscribe("/teleop/master", 1, &SharedServo::input, this, ros::TransportHints().tcpNoDelay());
    // 本工程独占本地场景，障碍来自启动配置；不接受其他工作空间的场景覆盖。
    evidence_pub_=nh_.advertise<visualization_msgs::MarkerArray>("/shared/evidence",1,true);
    setupShared();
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
      Eigen::Isometry3d intent=Eigen::Isometry3d::Identity();intent.translation()=target;intent.linear()=orientation_;
      target_pub_.publish(pose(intent)); // 即使保护拒绝执行，也保留人工目标证据。
      // 一阶低通滤波削弱手部抖动和采样阶梯；时间常数越大越平滑，但滞后也越大。
      filtered_target_ = touch_aubo::filtered(filtered_target_, target, dt, tau_);
      const Eigen::Isometry3d current = state_->getGlobalLinkTransform(tip_);
      Eigen::Matrix<double, 6, 1> twist;
      // twist 前三项为线速度，后三项为角速度；位置误差反馈产生跟随速度。
      Eigen::Vector3d human=touch_aubo::capped(gain_*(filtered_target_-current.translation()),speed_);
      std::vector<double> positions;state_->copyJointGroupPositions(group_,positions);
      Eigen::Map<Eigen::VectorXd> q_current(positions.data(),6);
      auto decision=shared::decide(current.translation(),human,q_current,velocity_,obstacles_,alpha_,dt,method_,fixed_,&actor_);
      alpha_=decision.alpha;twist.head<3>()=decision.velocity;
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
          evidence(current.translation(),target,human,decision,Eigen::Vector3d::Zero(),true);
          stop("COLLISION_OR_LIMIT_WAIT_RELEASE"); return;
        }
      }
      // 所有候选状态均通过检查后才提交，出错时保持上一个已接受的仿真位置。
      *state_ = candidate; velocity_ = next_velocity;
      task_progress_.observe(state_->getGlobalLinkTransform(tip_).translation(),task_waypoints_,task_goal_,goal_tolerance_,active_);
      evidence(current.translation(),target,human,decision,(state_->getGlobalLinkTransform(tip_).translation()-current.translation())/dt,false);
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
  ros::init(argc, argv, "shared_servo");
  try { SharedServo servo; servo.run(); }
  catch (const std::exception& error) { ROS_FATAL_STREAM(error.what()); return 1; }
  return 0;
}
