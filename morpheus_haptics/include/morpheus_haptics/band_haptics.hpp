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
#include <array>
#include <cmath>
#include <sstream>
#include <string>

namespace morpheus_haptics
{

struct BandHapticsConfig
{
  double threshold_distance{0.07};
  double full_strength_distance{0.01};
  double min_pulse_freq_hz{2.0};
  double max_pulse_freq_hz{12.0};
  int max_duty_pct{75};
  double min_on_time_ms{20.0};
  int min_duty_threshold_pct{8};
  double direction_exponent{1.0};
  double min_radial_norm{0.05};
  bool silent_on_axial{false};
  int axial_fallback_duty_pct{50};
  std::array<double, 3> group_angle_offsets_deg{0.0, 0.0, 0.0};
};

struct BandPulseCommand
{
  bool active{false};
  int group_id{0};
  int period_ms{0};
  std::array<int, 4> duty_pct{0, 0, 0, 0};
};

/**
 * @brief Map collided link names onto the 3 physical 4-motor band groups ('1'..'3').
 *
 * Group mapping:
 *   '1' = End effector & wrist (distal)
 *   '2' = Forearm & elbow (middle)
 *   '3' = Upper arm & shoulder/base (proximal)
 */
inline char classifyBandLink(const std::string& link1, const std::string& link2)
{
  auto classify_single = [](const std::string& link, char& out) -> bool {
    auto has = [&](const std::string& pattern) {
      return link.find(pattern) != std::string::npos;
    };
    if (has("gripper") || has("tool0") || has("ee_gripper") ||
        has("finger") || has("wrist") || has("robotiq") ||
        has("onrobot") || has("rg2") || has("rg6"))
    {
      out = '1';
      return true;
    }
    if (has("forearm") || has("elbow"))
    {
      out = '2';
      return true;
    }
    if (has("upper_arm") || has("shoulder") || has("base_link") || has("waist"))
    {
      out = '3';
      return true;
    }
    return false;
  };

  char out = '1';
  if (classify_single(link1, out) || classify_single(link2, out))
  {
    return out;
  }
  return '1';
}

/**
 * @brief Compute 3x4 band pulse timing command from 3D contact depth and normal.
 *
 * Proximity (depth) maps strictly to pulse period (frequency), decoupled from
 * normal.x, while direction in (normal.y, normal.z) maps to per-motor duty cycles
 * across the active group's four 90-degree motors.
 */
inline BandPulseCommand computeBandCommand(
  char group_char,
  double depth,
  double /*nx*/,
  double ny,
  double nz,
  const BandHapticsConfig& cfg)
{
  BandPulseCommand cmd;
  if (group_char < '1' || group_char > '3')
  {
    return cmd;
  }
  if (!std::isfinite(depth) || depth > cfg.threshold_distance)
  {
    return cmd;
  }

  const int group_id = group_char - '0';
  const double clamped_depth = std::clamp(depth, cfg.full_strength_distance, cfg.threshold_distance);
  double closeness = 1.0;
  if (cfg.threshold_distance > cfg.full_strength_distance)
  {
    closeness = (cfg.threshold_distance - clamped_depth) /
                (cfg.threshold_distance - cfg.full_strength_distance);
  }
  closeness = std::clamp(closeness, 0.0, 1.0);

  const double min_freq = std::max(0.5, cfg.min_pulse_freq_hz);
  const double max_freq = std::max(min_freq, cfg.max_pulse_freq_hz);
  const double freq_hz = min_freq + closeness * (max_freq - min_freq);
  const int period_ms = std::clamp(static_cast<int>(std::lround(1000.0 / freq_hz)), 40, 2000);

  const int max_duty = std::clamp(cfg.max_duty_pct, 1, 99);
  const int min_on_pct = std::min(
    max_duty,
    static_cast<int>(std::ceil(100.0 * std::max(0.0, cfg.min_on_time_ms) / period_ms)));

  const double safe_ny = std::isfinite(ny) ? ny : 0.0;
  const double safe_nz = std::isfinite(nz) ? nz : 0.0;
  const double radial_norm = std::hypot(safe_ny, safe_nz);

  if (radial_norm < cfg.min_radial_norm)
  {
    if (cfg.silent_on_axial || cfg.axial_fallback_duty_pct <= 0)
    {
      return cmd;
    }
    const int uniform_duty = std::clamp(cfg.axial_fallback_duty_pct, min_on_pct, max_duty);
    cmd.active = true;
    cmd.group_id = group_id;
    cmd.period_ms = period_ms;
    cmd.duty_pct.fill(uniform_duty);
    return cmd;
  }

  const double uy = safe_ny / radial_norm;
  const double uz = safe_nz / radial_norm;
  constexpr double kPi = 3.14159265358979323846;
  const double offset_rad = cfg.group_angle_offsets_deg[static_cast<size_t>(group_id - 1)] * kPi / 180.0;
  const double exponent = std::max(0.1, cfg.direction_exponent);

  bool any_active = false;
  for (int k = 0; k < 4; ++k)
  {
    const double angle = offset_rad + static_cast<double>(k) * (kPi / 2.0);
    const double dot = std::max(0.0, std::cos(angle) * uy + std::sin(angle) * uz);
    const double weight = std::pow(dot, exponent);
    int duty = static_cast<int>(std::lround(weight * static_cast<double>(max_duty)));
    if (duty < cfg.min_duty_threshold_pct)
    {
      duty = 0;
    }
    else
    {
      duty = std::clamp(duty, min_on_pct, max_duty);
      any_active = true;
    }
    cmd.duty_pct[static_cast<size_t>(k)] = duty;
  }

  if (!any_active)
  {
    return BandPulseCommand{};
  }

  cmd.active = true;
  cmd.group_id = group_id;
  cmd.period_ms = period_ms;
  return cmd;
}

/**
 * @brief Format a 3x4 band command for vibro_serial.ino:
 *        "<M:g, P:period_ms, D:d0,d1,d2,d3>\n" or "<M:0>\n" on stop.
 */
inline std::string formatBandSerialMessage(const BandPulseCommand& cmd)
{
  if (!cmd.active || cmd.group_id < 1 || cmd.group_id > 3)
  {
    return "<M:0>\n";
  }

  std::ostringstream ss;
  ss << "<M:" << cmd.group_id
     << ", P:" << cmd.period_ms
     << ", D:" << cmd.duty_pct[0]
     << "," << cmd.duty_pct[1]
     << "," << cmd.duty_pct[2]
     << "," << cmd.duty_pct[3]
     << ">\n";
  return ss.str();
}

}  // namespace morpheus_haptics
