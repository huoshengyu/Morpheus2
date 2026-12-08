# ---------------------------------------------------------------------------
# Morpheus2: ROS2 control and feedback for manual teleoperation research
# Copyright (C) 2026 Brian Huo
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <https://www.gnu.org/licenses/>.
# ---------------------------------------------------------------------------

import os
import sys
import yaml

from ament_index_python.packages import get_package_share_directory
import launch
import launch_ros.actions


def _flatten_yaml_params(data, prefix=''):
    params = {}
    if isinstance(data, dict):
        for k, v in data.items():
            key = f'{prefix}.{k}' if prefix else str(k)
            params.update(_flatten_yaml_params(v, key))
    else:
        params[prefix] = data
    return params


def _load_trajectory_params():
    share_dir = get_package_share_directory('morpheus_trajectory')
    merged = {}
    for rel in ('config/goal_transform.yaml', 'config/trajectory_presets.yaml'):
        path = os.path.join(share_dir, rel)
        if os.path.exists(path):
            with open(path, 'r') as f:
                loaded = yaml.safe_load(f) or {}
            merged.update(_flatten_yaml_params(loaded))
    return merged


def generate_launch_description():
    yaml_params = _load_trajectory_params()
    ld = launch.LaunchDescription([
        launch.actions.DeclareLaunchArgument(
            name='trajectory_name',
            default_value=''
        ),
        launch.actions.DeclareLaunchArgument(
            name='goal_name_vector',
            default_value='trossen_home hera_ceiling hera_floor hera_crouch_front hera_crouch_right hera_arch_over hera_arch_over_pick'
        ),
        launch.actions.DeclareLaunchArgument(
            name='arm_group',
            default_value='arm'
        ),
        launch.actions.DeclareLaunchArgument(
            name='gripper_group',
            default_value='gripper'
        ),
        launch.actions.DeclareLaunchArgument(
            name='mode',
            default_value='preset'
        ),
        launch.actions.DeclareLaunchArgument(
            name='controller',
            default_value='gamepad'
        ),
        launch.actions.DeclareLaunchArgument(
            name='trajectory_haptics',
            default_value='false'
        ),
        launch_ros.actions.Node(
            package='morpheus_trajectory',
            executable='goal_vibration',
            name='goal_vibration',
            output='screen',
            parameters=[
                yaml_params,
                {
                    'goal/name_vector': launch.substitutions.LaunchConfiguration('goal_name_vector')
                },
                {
                    'goal/trajectory_name': launch.substitutions.LaunchConfiguration('trajectory_name')
                }
            ],
            condition=launch.conditions.IfCondition(
                launch.substitutions.LaunchConfiguration('trajectory_haptics'))
        ),
        launch_ros.actions.Node(
            package='morpheus_trajectory',
            executable='visualization',
            name='trajectory',
            output='screen',
            parameters=[
                yaml_params,
                {
                    'goal/name_vector': launch.substitutions.LaunchConfiguration('goal_name_vector')
                },
                {
                    'goal/trajectory_name': launch.substitutions.LaunchConfiguration('trajectory_name')
                },
                {
                    'arm_group': launch.substitutions.LaunchConfiguration('arm_group')
                },
                {
                    'gripper_group': launch.substitutions.LaunchConfiguration('gripper_group')
                },
                {
                    'mode': launch.substitutions.LaunchConfiguration('mode')
                },
                {
                    'controller': launch.substitutions.LaunchConfiguration('controller')
                }
            ]
        )
    ])
    return ld


if __name__ == '__main__':
    generate_launch_description()
