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
import yaml

from ament_index_python.packages import get_package_share_directory
import launch
import launch.conditions
from launch_ros.parameter_descriptions import ParameterValue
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
            name='namespace',
            default_value=''
        ),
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
            default_value='cartesian'
        ),
        launch.actions.DeclareLaunchArgument(
            name='controller',
            default_value='gamepad'
        ),
        launch.actions.DeclareLaunchArgument(
            name='trajectory_haptics',
            default_value='false'
        ),
        launch.actions.DeclareLaunchArgument(
            name='haptics_serial_port',
            default_value='/dev/arduino'
        ),
        launch.actions.DeclareLaunchArgument(
            name='haptics_mock_mode',
            default_value='false'
        ),
        launch_ros.actions.Node(
            package='morpheus_trajectory',
            executable='goal_vibration',
            name='goal_vibration',
            namespace=launch.substitutions.LaunchConfiguration('namespace'),
            output='screen',
            parameters=[
                {
                    'serial_port': ParameterValue(
                        launch.substitutions.LaunchConfiguration('haptics_serial_port'),
                        value_type=str),
                    'mock_mode': ParameterValue(
                        launch.substitutions.LaunchConfiguration('haptics_mock_mode'),
                        value_type=bool),
                }
            ],
            condition=launch.conditions.IfCondition(
                launch.substitutions.LaunchConfiguration('trajectory_haptics'))
        ),
        launch_ros.actions.Node(
            package='morpheus_trajectory',
            executable='visualization',
            name='trajectory',
            namespace=launch.substitutions.LaunchConfiguration('namespace'),
            output='screen',
            parameters=[
                yaml_params,
                {
                    'goal/name_vector': ParameterValue(
                        launch.substitutions.LaunchConfiguration('goal_name_vector'), value_type=str)
                },
                {
                    'goal/trajectory_name': ParameterValue(
                        launch.substitutions.LaunchConfiguration('trajectory_name'), value_type=str)
                },
                {
                    'arm_group': ParameterValue(
                        launch.substitutions.LaunchConfiguration('arm_group'), value_type=str)
                },
                {
                    'gripper_group': ParameterValue(
                        launch.substitutions.LaunchConfiguration('gripper_group'), value_type=str)
                },
                {
                    'mode': ParameterValue(
                        launch.substitutions.LaunchConfiguration('mode'), value_type=str)
                },
                {
                    'controller': ParameterValue(
                        launch.substitutions.LaunchConfiguration('controller'), value_type=str)
                }
            ]
        )
    ])
    return ld


if __name__ == '__main__':
    generate_launch_description()
