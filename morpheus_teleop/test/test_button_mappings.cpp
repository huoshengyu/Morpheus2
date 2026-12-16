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

#include <stdexcept>

#include "morpheus_teleop/button_mappings.hpp"

TEST(ButtonMappingsTest, LoadsProfilesAndAliasesWithoutButtonAxisCollision)
{
  const auto mappings =
    morpheus_teleop::load_button_mappings(BUTTON_MAPPINGS_YAML_PATH);

  ASSERT_NE(mappings.find("gamepad"), mappings.end());
  ASSERT_NE(mappings.find("ps3"), mappings.end());
  ASSERT_NE(mappings.find("ps4"), mappings.end());
  ASSERT_NE(mappings.find("xbox360"), mappings.end());

  const auto & gamepad = mappings.at("gamepad");
  const auto & ps3 = mappings.at("ps3");
  const auto & ps4 = mappings.at("ps4");
  const auto & xbox360 = mappings.at("xbox360");

  EXPECT_EQ(ps3.buttons, gamepad.buttons);
  EXPECT_EQ(ps3.axes, gamepad.axes);
  EXPECT_EQ(ps4.buttons, gamepad.buttons);
  EXPECT_EQ(ps4.axes, gamepad.axes);

  EXPECT_EQ(gamepad.buttons.at("SLEEP_POSE"), 4);
  EXPECT_EQ(gamepad.buttons.at("FRAME_SWAP"), 5);
  EXPECT_EQ(gamepad.buttons.at("FLIP_EE_X"), 7);
  EXPECT_EQ(gamepad.buttons.at("FLIP_EE_ROLL"), 8);
  EXPECT_EQ(gamepad.axes.at("EE_Y_INC"), 4);
  EXPECT_EQ(gamepad.axes.at("EE_Y_DEC"), 5);

  EXPECT_EQ(xbox360.buttons.at("SLEEP_POSE"), 4);
  EXPECT_EQ(xbox360.buttons.at("GRIPPER_CLOSE"), 3);
  EXPECT_EQ(xbox360.axes.at("EE_Y_INC"), 2);
  EXPECT_EQ(xbox360.axes.at("EE_ROLL"), 3);
  EXPECT_EQ(xbox360.axes.at("EE_Y_DEC"), 5);
}

TEST(ButtonMappingsTest, LoadsDefaultInstalledYamlViaAmentIndex)
{
  const auto mappings = morpheus_teleop::load_button_mappings();
  ASSERT_NE(mappings.find("gamepad"), mappings.end());
  ASSERT_NE(mappings.find("xbox360"), mappings.end());
  EXPECT_EQ(mappings.at("gamepad").buttons.at("FLIP_EE_X"), 7);
  EXPECT_EQ(mappings.at("gamepad").buttons.at("FLIP_EE_ROLL"), 8);
}

TEST(ButtonMappingsTest, ThrowsOnMissingYaml)
{
  EXPECT_THROW(
    morpheus_teleop::load_button_mappings("/nonexistent/button_mappings.yaml"),
    std::exception);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
