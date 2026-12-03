#pragma once
// 共线三球任务：起点 → 间隙1中点 → 间隙2中点 → 独立终点。
#include <touch_aubo_shared/control.h>
#include <random>
namespace shared {
inline Eigen::Vector3d taskWaypoint(const Eigen::Vector3d& start,const Eigen::Vector3d& goal){
  return start+.55*(goal-start);
}
struct TaskProgress {
  size_t next_waypoint=0;
  bool waypoint_reached=false,complete=false;
  void observe(const Eigen::Vector3d& p,const std::vector<Eigen::Vector3d>& waypoints,
               const Eigen::Vector3d& goal,double tolerance,bool enabled){
    if(!enabled)return;
    // 每次只接受当前要求的中间点，禁止先访问后一个点来跳过任务。
    if(next_waypoint<waypoints.size() && (p-waypoints[next_waypoint]).norm()<=tolerance)++next_waypoint;
    waypoint_reached=!waypoints.empty() && next_waypoint==waypoints.size();
    if(next_waypoint==waypoints.size() && (p-goal).norm()<=tolerance)complete=true;
  }
  void observe(const Eigen::Vector3d& p,const Eigen::Vector3d& waypoint,const Eigen::Vector3d& goal,
               double tolerance,bool requires_waypoint,bool enabled){
    observe(p,requires_waypoint?std::vector<Eigen::Vector3d>{waypoint}:std::vector<Eigen::Vector3d>{},goal,tolerance,enabled);
  }
};
inline std::vector<Eigen::Vector3d> obstacleWaypoints(const std::vector<Sphere>& objects,double height){
  if(objects.size()!=3)throw std::runtime_error("Line task requires three spheres");
  std::vector<Eigen::Vector3d> points;
  for(size_t i=0;i<2;++i){Eigen::Vector3d point=(objects[i].p+objects[i+1].p)/2;point.z()=height;points.push_back(point);}
  return points;
}
inline std::vector<Sphere> randomTableObstacles(const Eigen::Vector3d& start,
 const Eigen::Vector3d& goal,double table_top,unsigned seed) {
  Eigen::Vector3d forward=goal-start;forward.z()=0;
  double length=forward.norm();
  if(length<.399999)throw std::runtime_error("Three sphere line task requires at least 40 cm horizontal length");
  forward/=length;Eigen::Vector3d side(forward.y(),-forward.x(),0);
  std::mt19937 rng(seed);std::uniform_real_distribution<double> jitter(-.001,.001),angle(-.025,.025);
  double tilt=angle(rng);Eigen::Vector3d line=std::cos(tilt)*forward+std::sin(tilt)*side;
  std::vector<Sphere> result;
  for(int i=0;i<3;++i){
    Eigen::Vector3d point=start+.5*length*forward+((i-1)*.31*length+jitter(rng))*line;
    point.z()=table_top+.02;result.push_back({point,.02});
  }
  return result;
}
}
