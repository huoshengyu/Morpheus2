// ---------------------------------------------------------------------------
// Morpheus2: ROS2 control and feedback for manual teleoperation research
// Copyright (C) 2026 Brian Huo
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <https://www.gnu.org/licenses/>.
// ---------------------------------------------------------------------------

#include <gtest/gtest.h>

#include <cmath>
#include <string>

#include "morpheus_haptics/band_haptics.hpp"

using morpheus_haptics::BandHapticsConfig;
using morpheus_haptics::classifyBandLink;
using morpheus_haptics::computeBandCommand;
using morpheus_haptics::formatBandSerialMessage;

TEST(BandHapticsTest, MapsLinksToThreeGroups)
{
  EXPECT_EQ(classifyBandLink("wrist_3_link", "obstacle"), '1');
  EXPECT_EQ(classifyBandLink("ee_gripper_link", "table"), '1');
  EXPECT_EQ(classifyBandLink("lower_forearm_link", "obstacle"), '2');
  EXPECT_EQ(classifyBandLink("forearm_link", "obstacle"), '2');
  EXPECT_EQ(classifyBandLink("upper_arm_link", "obstacle"), '3');
  EXPECT_EQ(classifyBandLink("shoulder_link", "obstacle"), '3');
  EXPECT_EQ(classifyBandLink("base_link", "obstacle"), '3');
  EXPECT_EQ(classifyBandLink("robotiq_85_base_link", "obstacle"), '1');
  EXPECT_EQ(classifyBandLink("onrobot_rg2_base_link", "obstacle"), '1');
}

TEST(BandHapticsTest, ProximityDecoupledFromNormalXAndControlsFrequency)
{
  BandHapticsConfig cfg;
  // Same depth with pure radial normal vs heavy axial nx must produce same pulse period
  const double nx_heavy = 0.8;
  const double ny_heavy = 0.6;  // hypot(0.8, 0.6, 0) == 1.0
  const auto cmd_radial = computeBandCommand('1', 0.04, 0.0, 1.0, 0.0, cfg);
  const auto cmd_tilted = computeBandCommand('1', 0.04, nx_heavy, ny_heavy, 0.0, cfg);

  ASSERT_TRUE(cmd_radial.active);
  ASSERT_TRUE(cmd_tilted.active);
  EXPECT_EQ(cmd_radial.period_ms, cmd_tilted.period_ms);

  // Closer depth must yield higher frequency (shorter period)
  const auto cmd_far = computeBandCommand('1', 0.07, 0.0, 1.0, 0.0, cfg);
  const auto cmd_near = computeBandCommand('1', 0.01, 0.0, 1.0, 0.0, cfg);
  ASSERT_TRUE(cmd_far.active);
  ASSERT_TRUE(cmd_near.active);
  EXPECT_EQ(cmd_far.period_ms, 500);
  EXPECT_EQ(cmd_near.period_ms, 83);
  EXPECT_GT(cmd_far.period_ms, cmd_near.period_ms);

  // Beyond threshold or negative penetration clamping
  const auto cmd_out = computeBandCommand('1', 0.08, 0.0, 1.0, 0.0, cfg);
  EXPECT_FALSE(cmd_out.active);
  EXPECT_EQ(formatBandSerialMessage(cmd_out), "<M:0>\n");

  const auto cmd_pen = computeBandCommand('1', -0.02, 0.0, 1.0, 0.0, cfg);
  ASSERT_TRUE(cmd_pen.active);
  EXPECT_EQ(cmd_pen.period_ms, 83);
}

TEST(BandHapticsTest, DirectionEncodesDutyCycleAcrossNinetyDegreePair)
{
  BandHapticsConfig cfg;
  cfg.max_duty_pct = 75;

  // Aligned with +Y (0 deg -> motor 0): < 100% so pulse edges stay audible/tactile
  const auto cmd_0 = computeBandCommand('2', 0.04, 0.0, 1.0, 0.0, cfg);
  ASSERT_TRUE(cmd_0.active);
  EXPECT_EQ(cmd_0.group_id, 2);
  EXPECT_EQ(cmd_0.duty_pct[0], 75);
  EXPECT_EQ(cmd_0.duty_pct[1], 0);
  EXPECT_EQ(cmd_0.duty_pct[2], 0);
  EXPECT_EQ(cmd_0.duty_pct[3], 0);

  // 45 deg between +Y (0 deg) and +Z (90 deg): equal non-zero duty on motors 0 and 1
  const double diag = std::sqrt(0.5);
  const auto cmd_45 = computeBandCommand('2', 0.04, 0.0, diag, diag, cfg);
  ASSERT_TRUE(cmd_45.active);
  EXPECT_EQ(cmd_45.duty_pct[0], cmd_45.duty_pct[1]);
  EXPECT_GT(cmd_45.duty_pct[0], 0);
  EXPECT_EQ(cmd_45.duty_pct[2], 0);
  EXPECT_EQ(cmd_45.duty_pct[3], 0);

  // 15 deg off motor 0: motor 0 stronger than motor 1, motor 1 still >= min_on_time_ms floor
  const double rad15 = 15.0 * 3.14159265358979323846 / 180.0;
  const auto cmd_15 = computeBandCommand('2', 0.01, 0.0, std::cos(rad15), std::sin(rad15), cfg);
  ASSERT_TRUE(cmd_15.active);
  EXPECT_GT(cmd_15.duty_pct[0], cmd_15.duty_pct[1]);
  EXPECT_GE(cmd_15.duty_pct[1] * cmd_15.period_ms / 100.0, cfg.min_on_time_ms - 1e-6);

  // Per-group rotation offset shifts +Y from motor 0 to motor 3 when offset = +90 deg
  cfg.group_angle_offsets_deg = {0.0, 90.0, 0.0};
  const auto cmd_rot = computeBandCommand('2', 0.04, 0.0, 1.0, 0.0, cfg);
  ASSERT_TRUE(cmd_rot.active);
  EXPECT_EQ(cmd_rot.duty_pct[0], 0);
  EXPECT_EQ(cmd_rot.duty_pct[3], 75);
}

TEST(BandHapticsTest, AxialFallbackSupportsPulseAndSilentModes)
{
  BandHapticsConfig cfg;
  cfg.silent_on_axial = false;
  cfg.axial_fallback_duty_pct = 50;

  // Purely axial contact (normal = +X) pulses all 4 motors uniformly at proximity frequency
  const auto cmd_pulse = computeBandCommand('3', 0.04, 1.0, 0.0, 0.0, cfg);
  ASSERT_TRUE(cmd_pulse.active);
  EXPECT_EQ(cmd_pulse.group_id, 3);
  for (int duty : cmd_pulse.duty_pct)
  {
    EXPECT_EQ(duty, 50);
  }
  EXPECT_EQ(
    formatBandSerialMessage(cmd_pulse),
    "<M:3, P:" + std::to_string(cmd_pulse.period_ms) + ", D:50,50,50,50>\n");

  // silent_on_axial = true suppresses output cleanly
  cfg.silent_on_axial = true;
  const auto cmd_silent = computeBandCommand('3', 0.04, 1.0, 0.0, 0.0, cfg);
  EXPECT_FALSE(cmd_silent.active);
  EXPECT_EQ(formatBandSerialMessage(cmd_silent), "<M:0>\n");
}


TEST(BandHapticsTest, InvalidGroupAndNonFiniteInputsHandledSafely)
{
  morpheus_haptics::BandHapticsConfig cfg;
  EXPECT_EQ(morpheus_haptics::classifyBandLink("unknown_link_a", "unknown_link_b"), '1');

  const auto bad_low = morpheus_haptics::computeBandCommand('0', 0.03, 0.0, 1.0, 0.0, cfg);
  EXPECT_FALSE(bad_low.active);

  const auto bad_high = morpheus_haptics::computeBandCommand('4', 0.03, 0.0, 1.0, 0.0, cfg);
  EXPECT_FALSE(bad_high.active);

  const auto nan_depth = morpheus_haptics::computeBandCommand(
    '1', std::nan(""), 0.0, 1.0, 0.0, cfg);
  EXPECT_FALSE(nan_depth.active);

  const auto nan_normal = morpheus_haptics::computeBandCommand(
    '1', 0.03, 0.0, std::nan(""), std::nan(""), cfg);
  EXPECT_TRUE(nan_normal.active);
  for (int duty : nan_normal.duty_pct)
  {
    EXPECT_EQ(duty, cfg.axial_fallback_duty_pct);
  }
}

TEST(BandHapticsTest, EqualThresholdsAndMinDutyCutoffWorkCorrectly)
{
  morpheus_haptics::BandHapticsConfig cfg;
  cfg.threshold_distance = 0.05;
  cfg.full_strength_distance = 0.05;
  cfg.min_pulse_freq_hz = 2.0;
  cfg.max_pulse_freq_hz = 10.0;
  cfg.min_duty_threshold_pct = 30;
  cfg.direction_exponent = 2.0;

  // At 60 degrees in YZ plane, motor 0 (0 deg, cos=0.5 -> dot^2=0.25 -> ~19%)
  // drops below min_duty_threshold_pct=30, while motor 1 (90 deg, sin=0.866 -> dot^2=0.75) stays active.
  const auto cmd = morpheus_haptics::computeBandCommand(
    '2', 0.05, 0.0, 0.5, std::sqrt(3.0) * 0.5, cfg);
  ASSERT_TRUE(cmd.active);
  EXPECT_EQ(cmd.group_id, 2);
  EXPECT_EQ(cmd.period_ms, 100);
  EXPECT_EQ(cmd.duty_pct[0], 0);
  EXPECT_GT(cmd.duty_pct[1], 30);
  EXPECT_EQ(cmd.duty_pct[2], 0);
  EXPECT_EQ(cmd.duty_pct[3], 0);
}
