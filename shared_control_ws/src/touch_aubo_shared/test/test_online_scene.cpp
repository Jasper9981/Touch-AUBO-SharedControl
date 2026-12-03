#include <touch_aubo_shared/online_scene.h>
#include <iostream>
int main(){
  const Eigen::Vector3d start(-.481,-.126,.952),goal=start+Eigen::Vector3d(0,.40,0);
  bool varied=false;
  for(unsigned seed=0;seed<1000;++seed){
    const auto objects=shared::randomTableObstacles(start,goal,.897,seed);
    const auto repeat=shared::randomTableObstacles(start,goal,.897,seed);
    if(objects.size()!=3)return 1;
    for(size_t i=0;i<3;++i){
      const auto& o=objects[i];
      if(o.p!=repeat[i].p || o.r!=repeat[i].r)return 2;
      if(std::abs(o.p.z()-o.r-.897)>1e-12)return 3;
      if(i==0 && (o.p.y()-o.r<=start.y() || o.p.y()+o.r+shared::TOOL_RADIUS+.02>=goal.y()))return 4;
      if((o.p-goal).norm()-o.r<shared::TOOL_RADIUS+.02)return 8;
      for(size_t j=0;j<i;++j)if((o.p-objects[j].p).head<2>().norm()-o.r-objects[j].r<.08-1e-12)return 5;
    }
    const auto waypoints=shared::obstacleWaypoints(objects,start.z());
    if(waypoints.size()!=2)return 9;
    for(size_t i=0;i<2;++i){
      const Eigen::Vector2d midpoint=(objects[i].p.head<2>()+objects[i+1].p.head<2>())/2;
      if((midpoint-waypoints[i].head<2>()).norm()>1e-12)return 22;
      if(i && waypoints[i].y()<=waypoints[i-1].y())return 23;
      for(const auto& o:objects)if((waypoints[i]-o.p).norm()-o.r<shared::TOOL_RADIUS+.02)return 24;
    }
    // 三球在同一水平直线上，起终点在球列两端。
    const auto first=(objects[1].p-objects[0].p).head<2>().eval();
    const auto second=(objects[2].p-objects[1].p).head<2>().eval();
    if(std::abs(first.x()*second.y()-first.y()*second.x())>1e-12)return 25;
    if(objects.front().p.y()<=start.y() || objects.back().p.y()>=goal.y())return 26;
    if(seed && (objects[0].p-shared::randomTableObstacles(start,goal,.897,0)[0].p).norm()>1e-4)varied=true;
  }
  if(!varied)return 6;
  try{shared::randomTableObstacles(start,start,.897,0);return 7;}catch(const std::runtime_error&){}
  const auto waypoint=shared::taskWaypoint(start,goal);
  shared::TaskProgress task;
  task.observe(goal,waypoint,goal,.02,true,true);
  if(task.complete || task.waypoint_reached)return 10;
  task.observe(waypoint,waypoint,goal,.02,true,false);
  if(task.waypoint_reached)return 11;
  task.observe(waypoint,waypoint,goal,.02,true,true);
  if(!task.waypoint_reached || task.complete)return 12;
  task.observe(goal,waypoint,goal,.02,true,true);
  if(!task.complete)return 13;
  task=shared::TaskProgress{};
  if(task.complete || task.waypoint_reached)return 14;
  // 两个中间目标点的任务顺序与起终点位置无关。
  const std::vector<Eigen::Vector3d> route{start+Eigen::Vector3d(0,.08,0),start+Eigen::Vector3d(0,.16,0)};
  task.observe(route[1],route,goal,.02,true);
  if(task.next_waypoint!=0 || task.complete)return 15;
  task.observe(goal,route,goal,.02,true);
  if(task.complete)return 16;
  task.observe(route[0],route,goal,.02,true);
  if(task.next_waypoint!=1 || task.complete)return 17;
  task.observe(goal,route,goal,.02,true);
  if(task.complete)return 18;
  task.observe(route[1],route,goal,.02,false);
  if(task.next_waypoint!=1)return 19;
  task.observe(route[1],route,goal,.02,true);
  if(task.next_waypoint!=2 || task.complete)return 20;
  task.observe(goal,route,goal,.02,true);
  if(!task.complete)return 21;
  std::cout<<"1000 layouts: reproducible, separated, on table, two gap waypoints on a three-sphere line; ordered task checks passed\n";
}
