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

#ifndef MORPHEUS_TELEOP__BUTTON_MAPPINGS_HPP_
#define MORPHEUS_TELEOP__BUTTON_MAPPINGS_HPP_

#include <yaml-cpp/yaml.h>

#include <filesystem>
#include <map>
#include <stdexcept>
#include <string>
#include <utility>

#include <ament_index_cpp/get_package_share_directory.hpp>

namespace morpheus_teleop
{

struct ControllerMapping
{
  std::map<std::string, int> buttons;
  std::map<std::string, int> axes;
};

inline std::string default_button_mappings_path()
{
  const std::string share_dir =
    ament_index_cpp::get_package_share_directory("morpheus_teleop");
  return (std::filesystem::path(share_dir) / "config" / "button_mappings.yaml").string();
}

inline std::map<std::string, int> parse_index_section(const YAML::Node & section)
{
  std::map<std::string, int> result;
  if (!section || !section.IsMap()) {
    return result;
  }
  for (const auto & kv : section) {
    const int idx = kv.second.as<int>();
    if (idx < 0) {
      throw std::runtime_error(
        "Negative mapping index for key '" + kv.first.as<std::string>() + "'");
    }
    result[kv.first.as<std::string>()] = idx;
  }
  return result;
}

inline std::map<std::string, ControllerMapping> load_button_mappings(
  const std::string & yaml_path = "")
{
  const std::string path =
    yaml_path.empty() ? default_button_mappings_path() : yaml_path;
  const YAML::Node root = YAML::LoadFile(path);
  const YAML::Node controllers = root["controllers"];
  if (!controllers || !controllers.IsMap()) {
    throw std::runtime_error(
      "Missing 'controllers' map in button mappings YAML: " + path);
  }

  std::map<std::string, ControllerMapping> mappings;
  for (const auto & entry : controllers) {
    const std::string name = entry.first.as<std::string>();
    const YAML::Node & spec = entry.second;
    ControllerMapping mapping;
    mapping.buttons = parse_index_section(spec["buttons"]);
    mapping.axes = parse_index_section(spec["axes"]);
    mappings.emplace(name, std::move(mapping));
  }

  const YAML::Node aliases = root["aliases"];
  if (aliases && aliases.IsMap()) {
    for (const auto & alias : aliases) {
      const std::string alias_name = alias.first.as<std::string>();
      const std::string target_name = alias.second.as<std::string>();
      const auto it = mappings.find(target_name);
      if (it == mappings.end()) {
        throw std::runtime_error(
          "Alias '" + alias_name + "' points to unknown controller '" +
          target_name + "' in " + path);
      }
      mappings[alias_name] = it->second;
    }
  }

  return mappings;
}

}  // namespace morpheus_teleop

#endif  // MORPHEUS_TELEOP__BUTTON_MAPPINGS_HPP_
