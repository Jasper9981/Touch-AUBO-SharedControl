#pragma once
#include <Eigen/Dense>
#include <vector>
#include <algorithm>
#include <stdexcept>
namespace aubo_real {
inline bool validMappingSigns(const std::vector<int>& signs) {
  return signs.size()==3 && std::all_of(signs.begin(),signs.end(),[](int value){return value==1 || value==-1;});
}
// 从臂XYZ对应主手ZXY；水平两轴已按实测反馈改为正向，上下仍保持原方向。
inline Eigen::Vector3d mappedMasterDelta(const Eigen::Vector3d& delta,double scale,const std::vector<int>& signs) {
  if(!validMappingSigns(signs))throw std::runtime_error("mapping_signs must contain three +/-1 values");
  return Eigen::Vector3d(scale*signs[0]*delta.z(),scale*signs[1]*delta.x(),scale*signs[2]*delta.y());
}
}
