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

#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

#include <std_msgs/msg/color_rgba.hpp>

namespace morpheus_collision
{

/**
 * @brief Interpolate an RGBA color across a gradient vector using contact depth.
 *
 * Red/near saturates around 50 mm from contact; larger depths transition across
 * the remaining colors without reading past the end of @p colors.
 */
inline std_msgs::msg::ColorRGBA interpolateContactColor(
  double depth,
  const std::vector<std_msgs::msg::ColorRGBA>& colors)
{
  std_msgs::msg::ColorRGBA color;
  if (colors.empty())
  {
    color.a = 1.0f;
    return color;
  }
  if (colors.size() == 1)
  {
    return colors[0];
  }

  const double color_d = std::max(0.0001, depth);
  const double color_proportion =
    std::max(0.0, std::min(1.0, 1.0 - std::sqrt(0.050 / color_d)));
  const double scaled = color_proportion * static_cast<double>(colors.size() - 1);
  const std::size_t color_index_1 =
    std::min(static_cast<std::size_t>(std::floor(scaled)), colors.size() - 2);
  const std::size_t color_index_2 = color_index_1 + 1;
  const double factor = scaled - static_cast<double>(color_index_1);

  const auto& color_1 = colors[color_index_1];
  const auto& color_2 = colors[color_index_2];
  color.r = static_cast<float>(color_1.r * (1.0 - factor) + color_2.r * factor);
  color.g = static_cast<float>(color_1.g * (1.0 - factor) + color_2.g * factor);
  color.b = static_cast<float>(color_1.b * (1.0 - factor) + color_2.b * factor);
  color.a = static_cast<float>(color_1.a * (1.0 - factor) + color_2.a * factor);
  return color;
}

}  // namespace morpheus_collision
