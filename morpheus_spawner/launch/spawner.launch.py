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

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    ld = LaunchDescription([
        DeclareLaunchArgument(
            name='namespace',
            default_value='',
        ),
        DeclareLaunchArgument(
            name='arm_group',
            default_value='arm',
        ),
        DeclareLaunchArgument(
            name='use_sim_time',
            default_value='false',
        ),
        Node(
            package='morpheus_spawner',
            executable='spawner',
            name='morpheus_spawner',
            namespace=LaunchConfiguration('namespace'),
            output='screen',
            parameters=[
                os.path.join(
                    get_package_share_directory('morpheus_spawner'),
                    'config',
                    'collision_objects.yaml',
                ),
                {
                    'arm_group': LaunchConfiguration('arm_group'),
                    'use_sim_time': ParameterValue(
                        LaunchConfiguration('use_sim_time'), value_type=bool
                    ),
                },
            ],
        ),
    ])
    return ld


if __name__ == '__main__':
    generate_launch_description()
