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
#include <morpheus_collision/marker_utils.hpp>

namespace
{

std_msgs::msg::ColorRGBA makeColor(float r, float g, float b, float a = 1.0f)
{
  std_msgs::msg::ColorRGBA c;
  c.r = r;
  c.g = g;
  c.b = b;
  c.a = a;
  return c;
}

}  // namespace

TEST(MarkerUtilsTest, HandlesEmptyAndSingleColorVectors)
{
  const auto empty_res = morpheus_collision::interpolateContactColor(0.2, {});
  EXPECT_FLOAT_EQ(empty_res.a, 1.0f);

  const auto single = makeColor(0.25f, 0.5f, 0.75f, 0.8f);
  const auto single_res = morpheus_collision::interpolateContactColor(1.0, {single});
  EXPECT_FLOAT_EQ(single_res.r, 0.25f);
  EXPECT_FLOAT_EQ(single_res.g, 0.5f);
  EXPECT_FLOAT_EQ(single_res.b, 0.75f);
  EXPECT_FLOAT_EQ(single_res.a, 0.8f);
}

TEST(MarkerUtilsTest, SafelyClampsUpperDepthWithoutOutOfBoundsRead)
{
  const auto near_color = makeColor(1.0f, 0.0f, 0.0f, 0.5f);
  const auto far_color = makeColor(0.0f, 1.0f, 0.0f, 0.5f);
  const std::vector<std_msgs::msg::ColorRGBA> palette{near_color, far_color};

  // Near collision (<= 0.05 m) clamps to near_color
  const auto c_near = morpheus_collision::interpolateContactColor(0.01, palette);
  EXPECT_FLOAT_EQ(c_near.r, 1.0f);
  EXPECT_FLOAT_EQ(c_near.g, 0.0f);

  // Mid-range (> 0.05 m) interpolates strictly inside [0, 1]
  const auto c_mid = morpheus_collision::interpolateContactColor(0.20, palette);
  EXPECT_NEAR(c_mid.r, 0.5f, 1e-4f);
  EXPECT_NEAR(c_mid.g, 0.5f, 1e-4f);

  // Extremely large distance approaches 1.0 proportion safely without OOB access
  const auto c_far = morpheus_collision::interpolateContactColor(10000.0, palette);
  EXPECT_GE(c_far.g, 0.99f);
  EXPECT_LE(c_far.r, 0.01f);
  EXPECT_FLOAT_EQ(c_far.a, 0.5f);
}


TEST(MarkerUtilsTest, InterpolatesGradientAndGuardsNegativeDepth)
{
  std_msgs::msg::ColorRGBA near_red;
  near_red.r = 1.0f;
  near_red.a = 1.0f;
  std_msgs::msg::ColorRGBA mid_yellow;
  mid_yellow.r = 1.0f;
  mid_yellow.g = 1.0f;
  mid_yellow.a = 1.0f;
  std_msgs::msg::ColorRGBA far_green;
  far_green.g = 1.0f;
  far_green.a = 1.0f;

  const std::vector<std_msgs::msg::ColorRGBA> colors{near_red, mid_yellow, far_green};

  const auto negative = morpheus_collision::interpolateContactColor(-0.1, colors);
  EXPECT_FLOAT_EQ(negative.r, 1.0f);
  EXPECT_FLOAT_EQ(negative.g, 0.0f);

  // sqrt(0.050 / 0.200) = 0.5 -> color_proportion = 0.5 -> lands on mid_yellow
  const auto mid = morpheus_collision::interpolateContactColor(0.200, colors);
  EXPECT_NEAR(mid.r, 1.0f, 1e-5f);
  EXPECT_NEAR(mid.g, 1.0f, 1e-5f);
  EXPECT_NEAR(mid.b, 0.0f, 1e-5f);
  EXPECT_NEAR(mid.a, 1.0f, 1e-5f);
}
