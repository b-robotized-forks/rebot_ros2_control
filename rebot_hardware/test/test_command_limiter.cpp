// Copyright 2026 reBot ros2_control contributors
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>

#include "rebot_hardware/command_limiter.hpp"

using rebot_hardware::CommandLimits;
using rebot_hardware::limit_position_command;

namespace
{
// Gripper as configured in rebot_b601_dm.ros2_control.xacro.
const CommandLimits kGripper{0.0, 0.05, 0.01, 0.005, 0.015};
constexpr double kDt = 0.01;  // 100 Hz
}  // namespace

// The 2026-12-15 failure: closed gripper, one goal at 0.07 m.
TEST(CommandLimiter, GripperStepBecomesSlowRampAndStopsBeforeFullOpen)
{
  double cmd = 0.0, measured = 0.0;
  int cycles = 0;
  while (cmd < 0.05 - 1e-9 && cycles < 10000) {
    const double next = limit_position_command(0.07, cmd, measured, kDt, kGripper);
    EXPECT_LE(next - cmd, 0.01 * kDt + 1e-12);  // never faster than 10 mm/s
    cmd = next;
    measured = cmd;  // joint follows
    ++cycles;
  }
  EXPECT_DOUBLE_EQ(cmd, 0.05);  // never beyond the open limit
  EXPECT_NEAR(cycles * kDt, 5.0, 0.02);  // 0 -> 0.05 m takes 5 s
  EXPECT_DOUBLE_EQ(limit_position_command(0.0715, 0.05, 0.05, kDt, kGripper), 0.05);
}

TEST(CommandLimiter, BlockedJointLimitsCommandLag)
{
  // Fingers blocked at 0.02 m: the command never runs away from them.
  double cmd = 0.02;
  for (int i = 0; i < 1000; ++i) {
    cmd = limit_position_command(0.05, cmd, 0.02, kDt, kGripper);
  }
  EXPECT_NEAR(cmd, 0.025, 1e-12);
}

TEST(CommandLimiter, GripperClosesWithMoreLagThanItOpens)
{
  // Fingers held at 0.0267 m, goal 0.0 (close): command may get 15 mm ahead.
  double cmd = 0.0267;
  for (int i = 0; i < 1000; ++i) {
    cmd = limit_position_command(0.0, cmd, 0.0267, kDt, kGripper);
  }
  EXPECT_NEAR(cmd, 0.0117, 1e-12);
  // Free fingers still close fully, at the same 10 mm/s ramp.
  EXPECT_NEAR(limit_position_command(0.0, 0.0267, 0.0267, kDt, kGripper), 0.0266, 1e-12);
}

TEST(CommandLimiter, LateCycleCannotReleaseLargeStep)
{
  EXPECT_NEAR(limit_position_command(0.05, 0.0, 0.0, 2.0, kGripper), 0.01 * 0.05, 1e-12);
  EXPECT_DOUBLE_EQ(limit_position_command(0.05, 0.0, 0.0, -1.0, kGripper), 0.0);
}

TEST(CommandLimiter, ArmJointRampOnly)
{
  const CommandLimits arm{-3.14, 0.0, 1.0, 0.0};
  EXPECT_NEAR(limit_position_command(-1.57, 0.0, 0.0, kDt, arm), -0.01, 1e-12);
  EXPECT_DOUBLE_EQ(limit_position_command(0.5, 0.0, 0.0, kDt, arm), 0.0);  // upper limit
  EXPECT_DOUBLE_EQ(limit_position_command(-0.005, 0.0, -0.3, kDt, arm), -0.005);  // small step passes
}

TEST(CommandLimiter, ZeroDisablesRampAndLag)
{
  const CommandLimits plain{-1.0, 1.0, 0.0, 0.0};
  EXPECT_DOUBLE_EQ(limit_position_command(0.9, 0.0, 0.0, kDt, plain), 0.9);
  EXPECT_DOUBLE_EQ(limit_position_command(5.0, 0.0, 0.0, kDt, plain), 1.0);
}
