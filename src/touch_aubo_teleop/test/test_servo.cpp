// 连续控制离线测试：先验证数学限制，再用实际 AUBO 模型验证收敛与碰撞约束。
#include <gtest/gtest.h>
#include <touch_aubo_teleop/servo_math.h>
#include <moveit/robot_state/robot_state.h>
#include <moveit/planning_scene/planning_scene.h>
#include <urdf_parser/urdf_parser.h>
#include <srdfdom/model.h>
#include <ros/time.h>
#include <fstream>
#include <sstream>
#include <cstdlib>

TEST(ServoMath, FilterDoesNotJumpToNewTarget) {
  // 阶跃目标不应直接跳变，但滤波后的目标应逐步收敛到输入位置。
  Eigen::Vector3d p = Eigen::Vector3d::Zero(), target(0.1, 0, 0);
  auto next = touch_aubo::filtered(p, target, 0.01, 0.04);
  EXPECT_GT(next.x(), 0); EXPECT_LT(next.x(), 0.025);
  for (int i = 0; i < 50; ++i) p = touch_aubo::filtered(p, target, 0.01, 0.04);
  EXPECT_LT((p-target).norm(), 1e-5);
}
TEST(ServoMath, JointSpeedAndAccelerationRemainBounded) {
  // 持续加速和突然反向时，都必须遵守速度上限与逐周期加速度限制。
  Eigen::MatrixXd j = Eigen::MatrixXd::Identity(6, 6);
  Eigen::Matrix<double, 6, 1> twist = Eigen::Matrix<double, 6, 1>::Constant(100);
  Eigen::VectorXd velocity = Eigen::VectorXd::Zero(6);
  Eigen::VectorXd limits = Eigen::VectorXd::Constant(6, 1.0), accelerations = Eigen::VectorXd::Constant(6, 6.0);
  for (int i = 0; i < 50; ++i) {
    auto next = touch_aubo::jointVelocity(j, twist, velocity, limits, accelerations, 0.01, 0.03);
    EXPECT_LE(next.cwiseAbs().maxCoeff(), 1.000001);
    EXPECT_LE((next-velocity).cwiseAbs().maxCoeff(), 0.060001);
    velocity = next;
  }
  twist.setConstant(-100);
  auto reversed = touch_aubo::jointVelocity(j, twist, velocity, limits, accelerations, 0.01, 0.03);
  EXPECT_LE((reversed-velocity).cwiseAbs().maxCoeff(), 0.060001);
}
TEST(ServoMath, SingularJacobianProducesFiniteVelocity) {
  // 完全退化的雅可比也不能产生 NaN、无穷值或无界关节速度。
  Eigen::MatrixXd j = Eigen::MatrixXd::Zero(6, 6);
  Eigen::Matrix<double, 6, 1> twist = Eigen::Matrix<double, 6, 1>::Ones();
  auto v = touch_aubo::jointVelocity(j, twist, Eigen::VectorXd::Zero(6),
      Eigen::VectorXd::Ones(6), Eigen::VectorXd::Ones(6), 0.01, 0.03);
  EXPECT_TRUE(v.allFinite()); EXPECT_DOUBLE_EQ(v.norm(), 0);
}

std::string contents(const char* name) {
  const char* path = std::getenv(name);
  if (!path) throw std::runtime_error(std::string("Set ") + name + " to run AUBO model tests");
  std::ifstream in(path); if (!in) throw std::runtime_error(std::string("Cannot read ") + path);
  std::ostringstream out; out << in.rdbuf(); return out.str();
}
TEST(AuboModel, ContinuousServoConvergesWithoutPerSegmentStops) {
  // 从环境变量读取展开的 URDF 与 SRDF；此处不使用 ROS 参数服务器。
  ros::Time::init();
  auto urdf = urdf::parseURDF(contents("TELEOP_TEST_URDF"));
  ASSERT_TRUE(bool(urdf));
  auto srdf = std::make_shared<srdf::Model>();
  ASSERT_TRUE(srdf->initString(*urdf, contents("TELEOP_TEST_SRDF")));
  moveit::core::RobotModelPtr model(new moveit::core::RobotModel(urdf, srdf));
  moveit::core::RobotState state(model);
  state.setToDefaultValues();
  auto group = model->getJointModelGroup("manipulator_i5");
  ASSERT_TRUE(state.setToDefaultValues(group, "home")); state.update();
  auto tip = model->getLinkModel("wrist3_Link");
  planning_scene::PlanningScene scene(model);
  ASSERT_FALSE(scene.isStateColliding(state, "manipulator_i5"));
  Eigen::Isometry3d start = state.getGlobalLinkTransform(tip);
  Eigen::Vector3d target = start.translation() + Eigen::Vector3d(0, 0.025, 0.015);
  Eigen::Vector3d filtered = start.translation();
  Eigen::VectorXd velocity = Eigen::VectorXd::Zero(6);
  Eigen::VectorXd limits(6), accelerations = Eigen::VectorXd::Constant(6, 6.0);
  for (int i = 0; i < 6; ++i) limits[i] = std::min(2.0, model->getVariableBounds(group->getVariableNames()[i]).max_velocity_);
  double travel = 0;
  // 按 10 ms 周期积分 500 次，速度跨周期保留，并在每步验证模型边界和碰撞。
  for (int tick = 0; tick < 500; ++tick) {
    filtered = touch_aubo::filtered(filtered, target, 0.01, 0.04);
    Eigen::Isometry3d current = state.getGlobalLinkTransform(tip);
    Eigen::Matrix<double, 6, 1> twist;
    twist.head<3>() = touch_aubo::capped(8 * (filtered-current.translation()), 0.8);
    Eigen::AngleAxisd error(start.linear() * current.linear().transpose());
    twist.tail<3>() = touch_aubo::capped(6 * error.angle() * error.axis(), 1.5);
    Eigen::MatrixXd j;
    ASSERT_TRUE(state.getJacobian(group, tip, Eigen::Vector3d::Zero(), j));
    Eigen::Matrix3d r = state.getGlobalLinkTransform(group->getJointModels().front()->getParentLinkModel()).linear();
    j.topRows(3) = (r*j.topRows(3)).eval(); j.bottomRows(3) = (r*j.bottomRows(3)).eval();
    auto next = touch_aubo::jointVelocity(j, twist, velocity, limits, accelerations, 0.01, 0.03);
    ASSERT_TRUE(next.allFinite());
    EXPECT_LE((next-velocity).cwiseAbs().maxCoeff(), 0.060001);
    velocity = next;
    std::vector<double> q; state.copyJointGroupPositions(group, q);
    for (int i = 0; i < 6; ++i) q[i] += velocity[i] * 0.01;
    state.setJointGroupPositions(group, q); state.update();
    ASSERT_TRUE(state.satisfiesBounds(group));
    ASSERT_FALSE(scene.isStateColliding(state, "manipulator_i5"));
    travel += (state.getGlobalLinkTransform(tip).translation()-current.translation()).norm();
  }
  EXPECT_GT(travel, 0.02);
  EXPECT_LT((state.getGlobalLinkTransform(tip).translation()-target).norm(), 0.001);
  Eigen::AngleAxisd error(start.linear() * state.getGlobalLinkTransform(tip).linear().transpose());
  EXPECT_LT(std::abs(error.angle()), 0.01);
}
int main(int argc, char** argv) { testing::InitGoogleTest(&argc, argv); return RUN_ALL_TESTS(); }
