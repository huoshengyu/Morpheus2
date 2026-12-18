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

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            name='namespace',
            default_value='',
            description='ROS namespace for goal_haptics node'
        ),
        DeclareLaunchArgument(
            name='world_frame',
            default_value='base_link',
            description='World frame for goal haptics'
        ),
        DeclareLaunchArgument(
            name='ee_frame',
            default_value='tool0',
            description='End effector frame for goal haptics'
        ),
        DeclareLaunchArgument(
            name='toggle_button',
            default_value='7',
            description='Joy button index toggling goal haptics (default: 7 = L-stick press)'
        ),
        DeclareLaunchArgument(
            name='goal_pose',
            default_value='[0.35, 0.20, 0.40, 0.0, 0.0, 0.0, 1.0]',
            description='Target goal pose [x, y, z, qx, qy, qz, qw]'
        ),
        DeclareLaunchArgument(
            name='goal_weights',
            default_value='[1.0, 1.0, 1.0, 0.2, 0.2, 0.2, 0.2]',
            description='Target cost weights for position and orientation'
        ),
        Node(
            package='morpheus_trajectory',
            executable='goal_haptics.py',
            name='goal_haptics',
            namespace=LaunchConfiguration('namespace'),
            output='screen',
            parameters=[
                {'world_frame': ParameterValue(LaunchConfiguration('world_frame'), value_type=str)},
                {'ee_frame': ParameterValue(LaunchConfiguration('ee_frame'), value_type=str)},
                {'toggle_button': ParameterValue(LaunchConfiguration('toggle_button'), value_type=int)},
                {'goal_pose': ParameterValue(LaunchConfiguration('goal_pose'), value_type=list[float])},
                {'goal_weights': ParameterValue(LaunchConfiguration('goal_weights'), value_type=list[float])},
            ]
        ),
    ])


if __name__ == '__main__':
    generate_launch_description()
