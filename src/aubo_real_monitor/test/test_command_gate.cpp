#include <gtest/gtest.h>
#include <aubo_real_monitor/command_gate.h>
#include <aubo_real_monitor/controller_safety_inputs.h>
#include <limits>
TEST(RealCommandGate, PreviewCannotSendEvenWithFreshPressedInput) {
  EXPECT_FALSE(aubo_real::commandAllowed(false, true, true, false, 1, 1, 0.01, 0.2));
}
TEST(RealCommandGate, ReleaseFaultAndOldPlanningSessionBlockMotion) {
  EXPECT_FALSE(aubo_real::commandAllowed(true, true, false, false, 1, 1, 0.01, 0.2));
  EXPECT_FALSE(aubo_real::commandAllowed(true, false, true, false, 1, 1, 0.01, 0.2));
  EXPECT_FALSE(aubo_real::commandAllowed(true, true, true, true, 1, 1, 0.01, 0.2));
  EXPECT_FALSE(aubo_real::commandAllowed(true, true, true, false, 1, 2, 0.01, 0.2));
}
TEST(RealCommandGate, StaleAndInvalidTimingBlockMotion) {
  for (double age : {0.21, -1.0, std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()})
    EXPECT_FALSE(aubo_real::commandAllowed(true, true, true, false, 1, 1, age, 0.2));
}
TEST(RealCommandGate, OnlyCurrentFreshEnabledSessionCanSend) {
  EXPECT_TRUE(aubo_real::commandAllowed(true, true, true, false, 2, 2, 0.01, 0.2));
}
TEST(RealLimits, SimulationSpeedAndExcessiveStepsAreRejected) {
  EXPECT_TRUE(aubo_real::limitsValid(0.5, 0.05, 0.003, 0.2, 0.08, 0.15));
  EXPECT_FALSE(aubo_real::limitsValid(1.5, 0.25, 0.05, 0.25, 2, 6));
  EXPECT_FALSE(aubo_real::limitsValid(0.5, 0.05, 0.006, 0.2, 0.08, 0.15));
  EXPECT_FALSE(aubo_real::limitsValid(0.5, 0.05, 0.003, 0.2, 0.11, 0.15));
}
aubo_real::ControllerSafetyInputs releasedInputs() {
  aubo_real::ControllerSafetyInputs input;
  for (int address : {0, 1, 8, 9}) input.observe(address, 1);
  return input;
}
TEST(ControllerSafetyInputs, MatchesOriginalDriverReleasedDualChannels) {
  auto input = releasedInputs();
  EXPECT_TRUE(input.valid()); EXPECT_TRUE(input.clear());
  EXPECT_FALSE(input.emergencyStop()); EXPECT_FALSE(input.protectiveStop());
}
TEST(ControllerSafetyInputs, EitherEmergencyChannelBlocks) {
  for (int stopped : {0, 8}) {
    aubo_real::ControllerSafetyInputs input;
    for (int address : {0, 1, 8, 9}) input.observe(address, address == stopped ? 0 : 1);
    EXPECT_TRUE(input.valid()); EXPECT_TRUE(input.emergencyStop()); EXPECT_FALSE(input.clear());
  }
}
TEST(ControllerSafetyInputs, EitherProtectiveChannelBlocks) {
  for (int stopped : {1, 9}) {
    aubo_real::ControllerSafetyInputs input;
    for (int address : {0, 1, 8, 9}) input.observe(address, address == stopped ? 0 : 1);
    EXPECT_TRUE(input.valid()); EXPECT_TRUE(input.protectiveStop()); EXPECT_FALSE(input.clear());
  }
}
TEST(ControllerSafetyInputs, MissingMalformedOrConflictingInputBlocks) {
  aubo_real::ControllerSafetyInputs missing;
  for (int address : {0, 1, 8}) missing.observe(address, 1);
  EXPECT_FALSE(missing.valid()); EXPECT_FALSE(missing.clear());
  for (double bad : {0.5, std::numeric_limits<double>::quiet_NaN()}) {
    aubo_real::ControllerSafetyInputs input;
    for (int address : {0, 1, 8}) input.observe(address, 1);
    input.observe(9, bad); EXPECT_FALSE(input.clear());
  }
  auto conflicting = releasedInputs(); conflicting.observe(0, 0);
  EXPECT_FALSE(conflicting.valid()); EXPECT_FALSE(conflicting.clear());
}
TEST(ControllerSafetyInputs, FailedReadMustNotKeepPreviousReleasedValues) {
  auto input = releasedInputs(); EXPECT_TRUE(input.clear());
  input = aubo_real::ControllerSafetyInputs(); EXPECT_FALSE(input.clear());
}
int main(int argc, char** argv) { testing::InitGoogleTest(&argc, argv); return RUN_ALL_TESTS(); }
