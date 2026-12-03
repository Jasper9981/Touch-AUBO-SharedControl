#pragma once
// 训练与 Touch 在线仿真共用的仲裁、障碍表征及确定性策略推理；单位均为米和秒。
#include <Eigen/Dense>
#include <touch_aubo_teleop/servo_math.h>
#include <vector>
#include <algorithm>
#include <fstream>
#include <stdexcept>
namespace shared {
constexpr int OBS=44, MAX_OBSTACLES=5;
constexpr double SPEED=0.8, TOOL_RADIUS=0.025, INFLUENCE=0.16;
struct Sphere { Eigen::Vector3d p; double r; };
struct Guidance { Eigen::Vector3d autonomous; double distance=2, risk=0; };
inline Guidance guidance(const Eigen::Vector3d& p,const Eigen::Vector3d& human,const std::vector<Sphere>& objects) {
  Guidance g; g.autonomous=human;
  // 最近障碍优先；切向分量用于绕行，法向分量用于恢复安全间距。不是全局规划器。
  std::vector<Sphere> sorted=objects;
  std::sort(sorted.begin(),sorted.end(),[&](const Sphere&a,const Sphere&b){return (p-a.p).norm()-a.r < (p-b.p).norm()-b.r;});
  for(const auto&o:sorted) {
    Eigen::Vector3d diff=p-o.p; double norm=diff.norm(), d=norm-o.r-TOOL_RADIUS;
    g.distance=std::min(g.distance,d);
    if(d>=INFLUENCE) continue;
    Eigen::Vector3d n=norm>1e-8 ? Eigen::Vector3d(diff/norm) : Eigen::Vector3d::UnitX();
    // 已远离障碍且间距足够时不再施加切向辅助，避免目标附近残余偏移。
    if(human.dot(n)>=0 && d>0.035) continue;
    double risk=std::max(0.,std::min(1.,(INFLUENCE-d)/0.12));
    g.risk=std::max(g.risk,risk);
    double inward=std::min(0.,g.autonomous.dot(n));
    Eigen::Vector3d tangent=g.autonomous-g.autonomous.dot(n)*n;
    if(tangent.norm()<0.05 && human.norm()>0.01) {
      // 正对障碍时选固定绕行侧，避免左右抖动；复杂死胡同可能仍会停滞。
      tangent=Eigen::Vector3d::UnitZ()-n.z()*n;
      if(tangent.norm()<0.1) tangent=Eigen::Vector3d::UnitY()-n.y()*n;
      tangent.normalize(); tangent*=std::min(0.4,human.norm());
    }
    g.autonomous-=risk*inward*n;
    g.autonomous+=risk*(tangent*0.7+n*std::max(0.,(0.035-d)*3.));
  }
  g.autonomous=touch_aubo::capped(g.autonomous,SPEED); return g;
}
inline Eigen::VectorXd observation(const Eigen::Vector3d&p,const Eigen::Vector3d&human,const Guidance&g,
 const Eigen::VectorXd&q,const Eigen::VectorXd&v,double previous,const std::vector<Sphere>&objects) {
  Eigen::VectorXd out=Eigen::VectorXd::Zero(OBS);
  out.segment<3>(0)=human/SPEED;out.segment<3>(3)=g.autonomous/SPEED;out[6]=previous;
  out.segment(7,6)=q/3.141592653589793;out.segment(13,6)=v/2.;
  auto sorted=objects;std::sort(sorted.begin(),sorted.end(),[&](const Sphere&a,const Sphere&b){return(p-a.p).norm()-a.r<(p-b.p).norm()-b.r;});
  for(int i=0;i<std::min(MAX_OBSTACLES,int(sorted.size()));++i) {
    out.segment<3>(19+5*i)=(sorted[i].p-p)/0.5;out[22+5*i]=sorted[i].r/0.15;out[23+5*i]=1;
  }
  return out.cwiseMax(-5.).cwiseMin(5.);
}
class Actor {
  std::vector<Eigen::MatrixXd>w_;std::vector<Eigen::VectorXd>b_;
 public:
  void load(const std::string&path) {
    std::ifstream f(path);std::string magic;int layers=0;f>>magic>>layers;
    if(magic!="TOUCH_SAC_V1"||layers!=3)throw std::runtime_error("Invalid SAC actor file");
    w_.clear();b_.clear();int expected=OBS;
    for(int k=0;k<layers;++k){int rows=0,cols=0;f>>rows>>cols;
      if(cols!=expected||rows!=(k==2?1:64))throw std::runtime_error("SAC dimensions mismatch");
      Eigen::MatrixXd w(rows,cols);Eigen::VectorXd b(rows);
      for(int r=0;r<rows;++r)for(int c=0;c<cols;++c)f>>w(r,c);
      for(int r=0;r<rows;++r)f>>b[r];
      if(!f||!w.allFinite()||!b.allFinite())throw std::runtime_error("Invalid SAC weights");
      w_.push_back(w);b_.push_back(b);expected=rows;
    }
  }
  double predict(Eigen::VectorXd x)const{
    if(w_.size()!=3)throw std::runtime_error("SAC actor not loaded");
    for(int i=0;i<3;++i){x=(w_[i]*x+b_[i]).eval();if(i<2)x=x.cwiseMax(0.);}
    return 0.5*(std::tanh(x[0])+1.);
  }
};
struct Decision {Eigen::Vector3d velocity;double alpha;Guidance guide;};
inline Decision decide(const Eigen::Vector3d&p,const Eigen::Vector3d&human,const Eigen::VectorXd&q,
 const Eigen::VectorXd&v,const std::vector<Sphere>&objects,double previous,double dt,const std::string&mode,
 double fixed,const Actor*actor=nullptr) {
  auto g=guidance(p,human,objects);double wanted;
  if(mode=="manual")wanted=0;
  else if(mode=="fixed")wanted=fixed;
  else if(mode=="rule")wanted=g.risk;
  else if(mode=="sac"&&actor)wanted=actor->predict(observation(p,human,g,q,v,previous,objects));
  else throw std::runtime_error("Unknown mode or SAC actor missing");
  double a= mode=="manual"?0:previous+std::max(-dt*5.,std::min(dt*5.,wanted-previous));
  return {(1-a)*human+a*g.autonomous,a,g};
}
}
