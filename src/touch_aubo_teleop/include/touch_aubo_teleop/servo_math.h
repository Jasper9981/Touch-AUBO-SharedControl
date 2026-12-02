#pragma once
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>

namespace touch_aubo {
// 按向量模长限幅，保持方向，避免分别截断坐标分量造成方向偏移。
inline Eigen::Vector3d capped(Eigen::Vector3d value, double maximum) {
  if (value.norm() > maximum) value *= maximum / value.norm();
  return value;
}
// 一阶低通的指数离散形式：alpha = 1-exp(-dt/tau)，适应实际控制周期的轻微变化。
// previous/target 为位置，dt 为周期秒数，tau 为滤波时间常数（秒）。
inline Eigen::Vector3d filtered(const Eigen::Vector3d& previous,
                                const Eigen::Vector3d& target, double dt, double tau) {
  return previous + (1.0 - std::exp(-dt / tau)) * (target - previous);
}
// 输入末端六维速度 twist=[vx,vy,vz,wx,wy,wz]，输出连续的关节速度。
// previous 是上周期速度；limits 与 accelerations 分别为各关节速度、加速度上限。
inline Eigen::VectorXd jointVelocity(const Eigen::MatrixXd& jacobian,
                                     const Eigen::Matrix<double, 6, 1>& twist,
                                     const Eigen::VectorXd& previous,
                                     const Eigen::VectorXd& limits,
                                     const Eigen::VectorXd& accelerations,
                                     double dt, double damping) {
  // 阻尼最小二乘：q_dot = J^T (J J^T + lambda² I)^-1 twist。
  // 正阻尼减轻接近奇异位形时速度放大的问题；LDLT 求解避免显式求逆。
  Eigen::Matrix<double, 6, 6> normal = jacobian * jacobian.transpose();
  normal.diagonal().array() += damping * damping;
  Eigen::VectorXd desired = jacobian.transpose() * normal.ldlt().solve(twist);
  double scale = 1.0;
  // 对全部关节速度统一缩放，使限速前后的关节速度方向保持一致。
  for (int i = 0; i < desired.size(); ++i)
    scale = std::max(scale, std::abs(desired[i]) / limits[i]);
  desired /= scale;
  // 限制相邻周期的速度变化：|q_dot_new-q_dot_old| <= a_max*dt。
  // 这是连续跟随时不再“一段一停”的关键，松键/故障的立即停止由上层处理。
  for (int i = 0; i < desired.size(); ++i) {
    double change = accelerations[i] * dt;
    desired[i] = std::max(previous[i] - change, std::min(previous[i] + change, desired[i]));
  }
  return desired;
}
}
