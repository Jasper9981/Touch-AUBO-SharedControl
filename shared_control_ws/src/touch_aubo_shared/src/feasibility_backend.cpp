// Audit-only backend fork: identical integration plus candidate reasons and state snapshots.
// 无 ROS master 的真实 AUBO 运动学训练后端；不链接/调用任何实机 SDK。
#include <touch_aubo_shared/control.h>
#include <moveit/robot_model/robot_model.h>
#include <moveit/robot_state/robot_state.h>
#include <moveit/planning_scene/planning_scene.h>
#include <urdf_parser/urdf_parser.h>
#include <srdfdom/model.h>
#include <ros/time.h>
#include <moveit_msgs/CollisionObject.h>
#include <shape_msgs/SolidPrimitive.h>
#include <fstream>
#include <sstream>
#include <memory>
#include <iostream>
namespace {
std::string contents(const char*path){std::ifstream f(path);if(!f)throw std::runtime_error("Missing model file");std::ostringstream s;s<<f.rdbuf();return s.str();}
struct Env {
 moveit::core::RobotModelPtr model;std::unique_ptr<moveit::core::RobotState>state;
 std::unique_ptr<planning_scene::PlanningScene>scene;
 const moveit::core::JointModelGroup*group;const moveit::core::LinkModel*tip;
 Eigen::VectorXd velocity=Eigen::VectorXd::Zero(6),limits=Eigen::VectorXd::Constant(6,2),acc=Eigen::VectorXd::Constant(6,6);
 Eigen::Matrix3d orientation;Eigen::Vector3d target,filtered;std::vector<shared::Sphere>obstacles;
 std::string last_reason="none";
 double alpha=0;shared::Actor actor;
 Eigen::Matrix<double,12,1> evidence=Eigen::Matrix<double,12,1>::Zero();
 Env(const char*u,const char*s){
  ros::Time::init();auto urdf=urdf::parseURDF(contents(u));if(!urdf)throw std::runtime_error("URDF parse failed");
  auto srdf=std::make_shared<srdf::Model>();if(!srdf->initString(*urdf,contents(s)))throw std::runtime_error("SRDF parse failed");
  model.reset(new moveit::core::RobotModel(urdf,srdf));group=model->getJointModelGroup("manipulator_i5");tip=model->getLinkModel("wrist3_Link");
  if(!group||!tip||group->getVariableCount()!=6)throw std::runtime_error("AUBO model required");
  state.reset(new moveit::core::RobotState(model));reset();
  for(int i=0;i<6;++i){const auto&b=model->getVariableBounds(group->getVariableNames()[i]);if(b.velocity_bounded_)limits[i]=std::min(2.,b.max_velocity_);if(b.acceleration_bounded_)acc[i]=std::min(6.,b.max_acceleration_);}
 }
 Eigen::Vector3d position()const{return state->getGlobalLinkTransform(tip).translation();}
 void reset(){state->setToDefaultValues();if(!state->setToDefaultValues(group,"home"))throw std::runtime_error("Missing home");state->update();scene.reset(new planning_scene::PlanningScene(model));obstacles.clear();velocity.setZero();alpha=0;target=filtered=position();orientation=state->getGlobalLinkTransform(tip).linear();}
 Eigen::Vector3d human()const{return touch_aubo::capped(8*(filtered-position()),shared::SPEED);}
 Eigen::VectorXd observe()const{std::vector<double>q;state->copyJointGroupPositions(group,q);Eigen::Map<Eigen::VectorXd>qm(q.data(),6);auto h=human();return shared::observation(position(),h,shared::guidance(position(),h,obstacles),qm,velocity,alpha,obstacles);}
 bool add(const double*data,int count){
  if(count<0||count>5)throw std::runtime_error("At most five obstacles");
  obstacles.clear();scene.reset(new planning_scene::PlanningScene(model));
  for(int i=0;i<count;++i){shared::Sphere o{Eigen::Vector3d(data[4*i],data[4*i+1],data[4*i+2]),data[4*i+3]};
   if(!o.p.allFinite()||!std::isfinite(o.r)||o.r<=0)throw std::runtime_error("Invalid sphere");obstacles.push_back(o);
   moveit_msgs::CollisionObject m;m.header.frame_id=model->getModelFrame();m.id="obs"+std::to_string(i);m.operation=m.ADD;
   shape_msgs::SolidPrimitive p;p.type=p.SPHERE;p.dimensions={o.r};geometry_msgs::Pose pose;pose.orientation.w=1;pose.position.x=o.p.x();pose.position.y=o.p.y();pose.position.z=o.p.z();m.primitives.push_back(p);m.primitive_poses.push_back(pose);scene->processCollisionObjectMsg(m);
  }
  return !scene->isStateColliding(*state,"manipulator_i5");
 }
 bool step(double wanted,double dt,double*stats){
  if(!std::isfinite(wanted)||wanted<0||wanted>1||!std::isfinite(dt)||dt<=0||dt>0.05)throw std::runtime_error("Invalid step");
  last_reason="none";
  const Eigen::Vector3d step_start=position();
  int sub=int(std::ceil(dt/0.01));double tick=dt/sub;bool blocked=false;
  shared::Decision d;double correction=0,human_speed=0;
  for(int k=0;k<sub;++k){
   filtered=touch_aubo::filtered(filtered,target,tick,0.04);
   std::vector<double>q;state->copyJointGroupPositions(group,q);Eigen::Map<Eigen::VectorXd>qm(q.data(),6);
   evidence.segment<3>(0)=human();
   d=shared::decide(position(),human(),qm,velocity,obstacles,alpha,tick,"fixed",wanted);alpha=d.alpha;correction=(d.velocity-human()).norm();human_speed=human().norm();
   evidence.segment<3>(3)=d.guide.autonomous;evidence.segment<3>(6)=d.velocity;
   Eigen::Matrix<double,6,1>twist;twist.head<3>()=d.velocity;
   Eigen::AngleAxisd error(orientation*state->getGlobalLinkTransform(tip).linear().transpose());twist.tail<3>()=touch_aubo::capped(6*error.angle()*error.axis(),1.5);
   Eigen::MatrixXd j;if(!state->getJacobian(group,tip,Eigen::Vector3d::Zero(),j))throw std::runtime_error("Jacobian failed");
   Eigen::Matrix3d r=state->getGlobalLinkTransform(group->getJointModels().front()->getParentLinkModel()).linear();j.topRows(3)=(r*j.topRows(3)).eval();j.bottomRows(3)=(r*j.bottomRows(3)).eval();
   auto v=touch_aubo::jointVelocity(j,twist,velocity,limits,acc,tick,0.03);
   moveit::core::RobotState next(*state);int slices=std::max(1,int(std::ceil(v.cwiseAbs().maxCoeff()*tick/0.01)));
   for(int t=1;t<=slices;++t){auto nq=q;for(int i=0;i<6;++i)nq[i]+=v[i]*tick*t/slices;next.setJointGroupPositions(group,nq);next.update();
    if(!v.allFinite()||!next.satisfiesBounds(group)||scene->isStateColliding(next,"manipulator_i5")){
     if(!v.allFinite())last_reason="nonfinite_velocity";
     else if(!next.satisfiesBounds(group))last_reason="joint_limit";
     else {
      collision_detection::CollisionRequest request;request.group_name="manipulator_i5";request.contacts=true;request.max_contacts=30;
      collision_detection::CollisionResult result;scene->checkCollision(request,result,next);
      last_reason="collision";
      for(const auto& contact:result.contacts)last_reason+="|"+contact.first.first+"/"+contact.first.second;
     }
     blocked=true;break;
    }
   }
   if(blocked){velocity.setZero();break;}*state=next;velocity=v;
  }
  evidence.segment<3>(9)=(position()-step_start)/dt;
  stats[0]=shared::guidance(position(),human(),obstacles).distance;stats[1]=alpha;stats[2]=correction;stats[3]=human_speed;stats[4]=blocked?1:0;
  return !blocked;
 }
};
thread_local std::string last_error;
template<class F>int checked(F f){try{f();last_error.clear();return 0;}catch(const std::exception&e){last_error=e.what();return -1;}}
}
extern "C" {
const char* sc_error(){return last_error.c_str();}
void* sc_create(const char*u,const char*s){try{return new Env(u,s);}catch(const std::exception&e){last_error=e.what();return nullptr;}}
void sc_destroy(void*p){delete static_cast<Env*>(p);}
int sc_reset(void*p){return checked([&]{static_cast<Env*>(p)->reset();});}
int sc_position(void*p,double*out){return checked([&]{auto v=static_cast<Env*>(p)->position();for(int i=0;i<3;++i)out[i]=v[i];});}
int sc_target(void*p,const double*t){return checked([&]{Eigen::Vector3d target(t[0],t[1],t[2]);if(!target.allFinite())throw std::runtime_error("Invalid target");static_cast<Env*>(p)->target=target;});}
int sc_obstacles(void*p,const double*t,int n){return checked([&]{if(!static_cast<Env*>(p)->add(t,n))throw std::runtime_error("Initial collision");});}
int sc_observe(void*p,double*out){return checked([&]{auto v=static_cast<Env*>(p)->observe();for(int i=0;i<shared::OBS;++i)out[i]=v[i];});}
int sc_step(void*p,double action,double dt,double*out){return checked([&]{static_cast<Env*>(p)->step(action,dt,out);});}
int sc_vectors(void*p,double*out){return checked([&]{auto&v=static_cast<Env*>(p)->evidence;for(int i=0;i<12;++i)out[i]=v[i];});}
int sc_actor_load(void*p,const char*path){return checked([&]{static_cast<Env*>(p)->actor.load(path);});}
int sc_actor_predict(void*p,const double*obs,double*out){return checked([&]{Eigen::Map<const Eigen::VectorXd>x(obs,shared::OBS);*out=static_cast<Env*>(p)->actor.predict(x);});}
const char* fa_reason(void*p){return static_cast<Env*>(p)->last_reason.c_str();}
const char* fa_contacts(void*p){
 auto&e=*static_cast<Env*>(p);collision_detection::CollisionRequest request;request.group_name="manipulator_i5";request.contacts=true;request.max_contacts=30;
 collision_detection::CollisionResult result;e.scene->checkCollision(request,result,*e.state);e.last_reason=result.collision?"collision":"clear";
 for(const auto&contact:result.contacts)e.last_reason+="|"+contact.first.first+"/"+contact.first.second;
 return e.last_reason.c_str();
}
int fa_snapshot(void*p,double*out){return checked([&]{auto&e=*static_cast<Env*>(p);std::vector<double>q;e.state->copyJointGroupPositions(e.group,q);
 for(int i=0;i<6;++i){out[i]=q[i];out[6+i]=e.velocity[i];}out[12]=e.alpha;
 for(int i=0;i<3;++i){out[13+i]=e.target[i];out[16+i]=e.filtered[i];}
 for(int r=0;r<3;++r)for(int c=0;c<3;++c)out[19+3*r+c]=e.orientation(r,c);
});}
int fa_restore(void*p,const double*in){return checked([&]{auto&e=*static_cast<Env*>(p);e.state->setJointGroupPositions(e.group,in);e.state->update();
 for(int i=0;i<6;++i)e.velocity[i]=in[6+i];e.alpha=in[12];
 for(int i=0;i<3;++i){e.target[i]=in[13+i];e.filtered[i]=in[16+i];}
 for(int r=0;r<3;++r)for(int c=0;c<3;++c)e.orientation(r,c)=in[19+3*r+c];
});}

int fa_orientation_error(void*p,double*out){return checked([&]{auto&e=*static_cast<Env*>(p);Eigen::AngleAxisd difference(e.orientation*e.state->getGlobalLinkTransform(e.tip).linear().transpose());*out=std::abs(difference.angle());});}

}
