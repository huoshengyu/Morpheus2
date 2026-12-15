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
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Launch UR5e Gazebo simulation alongside MoveIt."""
    declared_arguments = [
        DeclareLaunchArgument(
            'ur_type',
            default_value='ur5e',
            description='Type/series of used UR robot.',
        ),
        DeclareLaunchArgument(
            'ee_type',
            default_value='',
            choices=['', 'robotiq', 'onrobot'],
            description='End effector attached in simulation.',
        ),
        DeclareLaunchArgument(
            'initial_joint_controller',
            default_value='joint_trajectory_controller',
            description='Initial arm controller started in Gazebo.',
        ),
        DeclareLaunchArgument(
            'launch_servo',
            default_value='false',
            description='Launch MoveIt Servo (requires forward_position_controller).',
        ),
    ]

    ur_sim_gz_pkg_path = FindPackageShare('ur_simulation_gz')
    ur_sim_control_launch_file = PathJoinSubstitution(
        [ur_sim_gz_pkg_path, 'launch', 'ur_sim_control.launch.py']
    )

    moveit_config_pkg_path = FindPackageShare('morpheus_moveit')
    moveit_launch_file = PathJoinSubstitution(
        [moveit_config_pkg_path, 'launch', 'ur_moveit.launch.py']
    )

    morpheus_sim_pkg_path = FindPackageShare('morpheus_sim')
    controllers_file = PathJoinSubstitution(
        [morpheus_sim_pkg_path, 'config', 'ur', 'ur5e', 'ur_controllers.yaml']
    )

    morpheus_description_pkg_path = FindPackageShare('morpheus_description')
    description_file = PathJoinSubstitution([morpheus_sim_pkg_path, 'urdf', 'ur_gz.urdf.xacro'])
    rviz_config_file = PathJoinSubstitution(
        [morpheus_description_pkg_path, 'rviz', 'morpheus_ur5e.rviz']
    )

    ur_sim_control_description = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([ur_sim_control_launch_file]),
        launch_arguments=[
            ('ur_type', LaunchConfiguration('ur_type')),
            ('ee_type', LaunchConfiguration('ee_type')),
            ('controllers_file', controllers_file),
            ('description_file', description_file),
            ('rviz_config_file', rviz_config_file),
            ('initial_joint_controller', LaunchConfiguration('initial_joint_controller')),
            ('use_sim_time', 'true'),
            ('launch_rviz', 'false'),
        ],
    )

    moveit_description = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([moveit_launch_file]),
        launch_arguments=[
            ('ur_type', LaunchConfiguration('ur_type')),
            ('robot_name', ''),
            ('ee_type', LaunchConfiguration('ee_type')),
            ('launch_servo', LaunchConfiguration('launch_servo')),
            ('use_gazebo', 'true'),
            ('use_sim_time', 'true'),
            ('launch_rviz', 'true'),
        ],
    )

    return LaunchDescription(declared_arguments + [ur_sim_control_description, moveit_description])


if __name__ == '__main__':
    generate_launch_description()
