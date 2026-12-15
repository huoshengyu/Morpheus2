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

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_data_dir = (
        '/root/ros2_ws/data' if os.path.isdir('/root/ros2_ws') else os.path.expanduser('~/morpheus_data')
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            'data_dir',
            default_value=default_data_dir,
            description='Directory containing recorded CSV trial files',
        ),
        DeclareLaunchArgument(
            'filename',
            default_value='',
            description='CSV filename or path to analyze',
        ),
        Node(
            package='morpheus_analysis',
            executable='morpheus_analysis',
            name='analysis_server',
            output='screen',
            parameters=[
                {
                    'data_dir': LaunchConfiguration('data_dir'),
                    'filename': LaunchConfiguration('filename'),
                }
            ],
        ),
    ])


if __name__ == '__main__':
    generate_launch_description()
