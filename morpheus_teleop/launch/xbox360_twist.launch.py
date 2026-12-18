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
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def launch_setup(context):
    namespace = LaunchConfiguration('namespace')
    use_sim_time = LaunchConfiguration('use_sim_time')
    frame_id = LaunchConfiguration('frame_id')
    arm_group = LaunchConfiguration('arm_group')
    end_effector = LaunchConfiguration('end_effector')

    gamepad_twist = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare('morpheus_teleop'), 'launch', 'gamepad_twist.launch.py']
            )
        ),
        launch_arguments={
            'namespace': namespace,
            'controller_type': 'xbox360',
            'use_sim_time': use_sim_time,
            'frame_id': frame_id,
            'arm_group': arm_group,
            'end_effector': end_effector,
            'launch_joy_node': LaunchConfiguration('launch_joy_node'),
            'device_id': LaunchConfiguration('device_id'),
            'device_name': LaunchConfiguration('device_name'),
            'deadzone': LaunchConfiguration('deadzone'),
            'joy_topic': LaunchConfiguration('joy_topic'),
            'twist_topic': LaunchConfiguration('twist_topic'),
            'wrench_topic': LaunchConfiguration('wrench_topic'),
            'pose_topic': LaunchConfiguration('pose_topic'),
            'gripper_topic': LaunchConfiguration('gripper_topic'),
        }.items()
    )

    return [gamepad_twist]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            name='namespace',
            default_value='',
            description='Namespace for the node and topics',
        ),
        DeclareLaunchArgument(
            name='launch_joy_node',
            default_value='true',
            description='Launch joy_node alongside teleop_twist',
        ),
        DeclareLaunchArgument(
            name='device_id',
            default_value='0',
            description='Joystick device index',
        ),
        DeclareLaunchArgument(
            name='device_name',
            default_value='',
            description='Optional joystick device name',
        ),
        DeclareLaunchArgument(
            name='deadzone',
            default_value='0.05',
            description='Joystick deadzone',
        ),
        DeclareLaunchArgument(
            name='use_sim_time',
            default_value='false',
            description='Use simulation clock if true',
        ),
        DeclareLaunchArgument(
            name='frame_id',
            default_value='base_link',
            description='Reference frame id for twist control',
        ),
        DeclareLaunchArgument(
            name='arm_group',
            default_value='arm',
            description='Planning group name',
        ),
        DeclareLaunchArgument(
            name='end_effector',
            default_value='tool0',
            description='End effector frame id',
        ),
        DeclareLaunchArgument(
            name='joy_topic',
            default_value='joy',
        ),
        DeclareLaunchArgument(
            name='twist_topic',
            default_value='target_twist',
        ),
        DeclareLaunchArgument(
            name='wrench_topic',
            default_value='target_wrench',
        ),
        DeclareLaunchArgument(
            name='pose_topic',
            default_value='target_frame',
        ),
        DeclareLaunchArgument(
            name='gripper_topic',
            default_value='gripper_command',
        ),
        OpaqueFunction(function=launch_setup),
    ])


if __name__ == '__main__':
    generate_launch_description()
