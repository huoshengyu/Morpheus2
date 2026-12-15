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
#
# Compatibility wrapper redirecting to xsarm_control.launch.py

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument('robot_model', default_value='vx300s'),
        DeclareLaunchArgument('robot_name', default_value=LaunchConfiguration('robot_model')),
        DeclareLaunchArgument('hardware_type', default_value='actual'),
        DeclareLaunchArgument('use_mock_hardware', default_value='false'),
        DeclareLaunchArgument('use_sim', default_value='false'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('initial_arm_controller', default_value='cartesian_motion_controller'),
    ]
    return LaunchDescription(declared_arguments + [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    FindPackageShare('morpheus_driver'),
                    'launch',
                    'xsarm_control.launch.py',
                ])
            ),
            launch_arguments={
                'robot_model': LaunchConfiguration('robot_model'),
                'robot_name': LaunchConfiguration('robot_name'),
                'hardware_type': LaunchConfiguration('hardware_type'),
                'use_mock_hardware': LaunchConfiguration('use_mock_hardware'),
                'use_sim': LaunchConfiguration('use_sim'),
                'use_rviz': LaunchConfiguration('use_rviz'),
                'initial_arm_controller': LaunchConfiguration('initial_arm_controller'),
            }.items(),
        )
    ])
