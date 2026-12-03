#include <aubo_real_monitor/position_mapping.h>
#include <gtest/gtest.h>
#include <aubo_real_monitor/streaming_policy.h>
#include <aubo_real_monitor/robot_readiness.h>
#include <touch_aubo_teleop/servo_math.h>
#include <moveit/robot_state/robot_state.h>
#include <moveit/planning_scene/planning_scene.h>
#include <urdf_parser/urdf_parser.h>
#include <srdfdom/model.h>
#include <ros/time.h>
#include <fstream>
#include <sstream>
#include <cstdlib>

TEST(StreamBuffer, BatchesAreBoundedAndDoNotAccumulateHistoricalTargets) {
  using Policy=aubo_real::StreamingPolicy;
  EXPECT_DOUBLE_EQ(Policy::pointPeriod(),0.005);
  EXPECT_EQ(Policy::pointsToSend(0),8);
  EXPECT_EQ(Policy::pointsToSend(36),2);
  EXPECT_EQ(Policy::pointsToSend(48),0);
  EXPECT_EQ(Policy::pointsToSend(49),0); // 不足完整六关节的数据也保守地计作一个点。
  EXPECT_THROW(Policy::pointsToSend(73),std::runtime_error);
  EXPECT_THROW(Policy::pointsToSend(-1),std::invalid_argument);
  int queued=8;
  for(int tick=0;tick<500;++tick) {
    queued-=2; // 每 10 ms 消耗两个 5 ms 插补点。
    queued+=Policy::pointsToSend(queued*6);
    EXPECT_EQ(queued,8);
  }
}
TEST(StreamOwnership, StopPrecedesLeaveAndForeignModesAreNotTouched) {
  std::string calls;
  auto stop=[&]{calls+='S';return 0;}; auto leave=[&]{calls+='L';return 0;};
  EXPECT_EQ(aubo_real::releaseOwnedStream(false,stop,leave),aubo_real::StreamRelease::NotOwned);
  EXPECT_TRUE(calls.empty());
  EXPECT_EQ(aubo_real::releaseOwnedStream(true,stop,leave),aubo_real::StreamRelease::Released);
  EXPECT_EQ(calls,"SL"); calls.clear();
  EXPECT_EQ(aubo_real::releaseOwnedStream(true,[&]{calls+='S';return 1;},leave),aubo_real::StreamRelease::StopFailed);
  EXPECT_EQ(calls,"S"); calls.clear();
  EXPECT_EQ(aubo_real::releaseOwnedStream(true,stop,[&]{calls+='L';return 1;}),aubo_real::StreamRelease::LeaveFailed);
  EXPECT_EQ(calls,"SL");
}
TEST(StreamReadiness, BothExecutionModesUseTheSameHardwareChecks) {
  aubo_robot_namespace::RobotDiagnosis d{}; d.armPowerStatus=true; d.remoteHalt=true;
  aubo_real::ControllerSafetyInputs inputs;
  for(int address:{0,1,8,9}) inputs.observe(address,1);
  EXPECT_TRUE(aubo_real::robotReady(d,inputs,0));
  d.robotCollision=true; EXPECT_FALSE(aubo_real::robotReady(d,inputs,0)); d.robotCollision=false;
  d.softEmergency=true; EXPECT_FALSE(aubo_real::robotReady(d,inputs,0)); d.softEmergency=false;
  EXPECT_FALSE(aubo_real::robotReady(d,inputs,1));
  EXPECT_FALSE(aubo_real::robotReady(d,aubo_real::ControllerSafetyInputs(),0));
}
TEST(StreamMath, SmallRealJointLimitsRemainContinuousAcrossBatchBoundaries) {
  Eigen::MatrixXd j=Eigen::MatrixXd::Identity(6,6);
  Eigen::Matrix<double,6,1> twist=Eigen::Matrix<double,6,1>::Constant(1);
  Eigen::VectorXd v=Eigen::VectorXd::Zero(6), limits=Eigen::VectorXd::Constant(6,0.08);
  Eigen::VectorXd acceleration=Eigen::VectorXd::Constant(6,0.15);
  for(int batch=0;batch<100;++batch) for(int point=0;point<2;++point) {
    auto next=touch_aubo::jointVelocity(j,twist,v,limits,acceleration,0.005,0.03);
    EXPECT_LE(next.cwiseAbs().maxCoeff(),0.08000001);
    EXPECT_LE((next-v).cwiseAbs().maxCoeff(),0.00075001);
    if(batch>60) EXPECT_GT(next.minCoeff(),0.079);
    v=next;
  }
  twist.setConstant(-1);
  auto reversed=touch_aubo::jointVelocity(j,twist,v,limits,acceleration,0.005,0.03);
  EXPECT_GT(reversed.minCoeff(),0.079);
  EXPECT_LE((reversed-v).cwiseAbs().maxCoeff(),0.00075001);
}
std::string fileContents(const char* variable) {
  const char* path=std::getenv(variable);
  if(!path) throw std::runtime_error(std::string("Set ")+variable+" using test_continuous.sh");
  std::ifstream file(path); if(!file) throw std::runtime_error(std::string("Cannot read ")+path);
  std::ostringstream out;out<<file.rdbuf();return out.str();
}
TEST(StreamAuboModel, LowSpeedContinuousIntegrationConvergesWithPoseAndCollisionChecks) {
  ros::Time::init();
  auto urdf=urdf::parseURDF(fileContents("TELEOP_TEST_URDF")); ASSERT_TRUE(bool(urdf));
  auto srdf=std::make_shared<srdf::Model>(); ASSERT_TRUE(srdf->initString(*urdf,fileContents("TELEOP_TEST_SRDF")));
  moveit::core::RobotModelPtr model(new moveit::core::RobotModel(urdf,srdf));
  moveit::core::RobotState state(model); state.setToDefaultValues();
  auto group=model->getJointModelGroup("manipulator_i5"); ASSERT_TRUE(state.setToDefaultValues(group,"home")); state.update();
  auto tip=model->getLinkModel("wrist3_Link"); planning_scene::PlanningScene scene(model);
  const Eigen::Isometry3d start=state.getGlobalLinkTransform(tip);
  Eigen::Vector3d target=start.translation()+Eigen::Vector3d(0,0.015,0.01), filtered=start.translation();
  Eigen::VectorXd v=Eigen::VectorXd::Zero(6), limits=Eigen::VectorXd::Constant(6,0.08);
  Eigen::VectorXd acceleration=Eigen::VectorXd::Constant(6,0.15);
  for(int tick=0;tick<1500;++tick) {
    auto current=state.getGlobalLinkTransform(tip);
    filtered=touch_aubo::filtered(filtered,target,0.005,0.06);
    Eigen::Matrix<double,6,1> twist;
    twist.head<3>()=touch_aubo::capped(6*(filtered-current.translation()),0.05);
    Eigen::AngleAxisd rotation_error(start.linear()*current.linear().transpose());
    twist.tail<3>()=touch_aubo::capped(6*rotation_error.angle()*rotation_error.axis(),1.0);
    Eigen::MatrixXd j; ASSERT_TRUE(state.getJacobian(group,tip,Eigen::Vector3d::Zero(),j));
    Eigen::Matrix3d r=state.getGlobalLinkTransform(group->getJointModels().front()->getParentLinkModel()).linear();
    j.topRows(3)=(r*j.topRows(3)).eval();j.bottomRows(3)=(r*j.bottomRows(3)).eval();
    auto next=touch_aubo::jointVelocity(j,twist,v,limits,acceleration,0.005,0.03);
    ASSERT_TRUE(next.allFinite()); EXPECT_LE(next.cwiseAbs().maxCoeff(),0.08000001);
    EXPECT_LE((next-v).cwiseAbs().maxCoeff(),0.00075001);v=next;
    std::vector<double> q;state.copyJointGroupPositions(group,q);
    for(int k=0;k<6;++k) q[k]+=v[k]*0.005;
    state.setJointGroupPositions(group,q);state.update();
    ASSERT_TRUE(state.satisfiesBounds(group));ASSERT_FALSE(scene.isStateColliding(state,"manipulator_i5"));
  }
  EXPECT_LT((state.getGlobalLinkTransform(tip).translation()-target).norm(),0.001);
  Eigen::AngleAxisd error(start.linear()*state.getGlobalLinkTransform(tip).linear().transpose());
  EXPECT_LT(std::abs(error.angle()),0.01);
}
int main(int argc,char**argv) {testing::InitGoogleTest(&argc,argv);return RUN_ALL_TESTS();}

TEST(RealMapping, CorrectHorizontalDirectionsAndPreserveVertical) {
  const Eigen::Vector3d master_delta(.001,.002,.003);
  const auto corrected=aubo_real::mappedMasterDelta(master_delta,1.,{1,1,1});
  const auto previous=aubo_real::mappedMasterDelta(master_delta,1.,{-1,-1,1});
  EXPECT_DOUBLE_EQ(corrected.x(),.003);EXPECT_DOUBLE_EQ(corrected.y(),.001);EXPECT_DOUBLE_EQ(corrected.z(),.002);
  EXPECT_DOUBLE_EQ(corrected.x(),-previous.x());EXPECT_DOUBLE_EQ(corrected.y(),-previous.y());EXPECT_DOUBLE_EQ(corrected.z(),previous.z());
  EXPECT_FALSE(aubo_real::validMappingSigns({1,1}));
  EXPECT_FALSE(aubo_real::validMappingSigns({1,0,1}));
}
