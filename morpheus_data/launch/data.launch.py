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

import ast
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _parse_topics(raw_topics: str):
    try:
        parsed = ast.literal_eval(raw_topics)
        if isinstance(parsed, (list, tuple)):
            return [str(t).strip() for t in parsed if str(t).strip()]
        if str(parsed).strip():
            return [str(parsed).strip()]
    except Exception:
        pass
    return [t.strip().strip("'\"") for t in raw_topics.strip('[]').split(',') if t.strip()]


def _launch_setup(context):
    use_sim_time_val = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    auto_start_val = LaunchConfiguration('auto_start').perform(context).lower() == 'true'
    topics_list = _parse_topics(LaunchConfiguration('recorded_topics').perform(context))

    session_manager_node = Node(
        package='morpheus_data',
        executable='session_manager.py',
        name='session_manager',
        namespace=LaunchConfiguration('namespace'),
        output='screen',
        parameters=[
            {
                'subject_id': ParameterValue(LaunchConfiguration('subject_id'), value_type=str),
                'task_name': ParameterValue(LaunchConfiguration('task_name'), value_type=str),
                'trial': ParameterValue(LaunchConfiguration('trial'), value_type=int),
                'auto_start': auto_start_val,
                'basename_topic': ParameterValue(
                    LaunchConfiguration('basename_topic'), value_type=str
                ),
                'recording_topic': ParameterValue(
                    LaunchConfiguration('recording_topic'), value_type=str
                ),
                'use_sim_time': use_sim_time_val,
            }
        ],
    )

    data_recorder_node = Node(
        package='morpheus_data',
        executable='data_recorder.py',
        name='data_recorder',
        namespace=LaunchConfiguration('namespace'),
        output='screen',
        parameters=[
            {
                'base_dir': ParameterValue(LaunchConfiguration('base_dir'), value_type=str),
                'log_rate_hz': ParameterValue(
                    LaunchConfiguration('log_rate_hz'), value_type=float
                ),
                'record_csv': ParameterValue(LaunchConfiguration('record_csv'), value_type=bool),
                'record_bag': ParameterValue(LaunchConfiguration('record_bag'), value_type=bool),
                'auto_start': auto_start_val,
                'record_all_topics': ParameterValue(
                    LaunchConfiguration('record_all_topics'), value_type=bool
                ),
                'recorded_topics': topics_list,
                'basename_topic': ParameterValue(
                    LaunchConfiguration('basename_topic'), value_type=str
                ),
                'recording_topic': ParameterValue(
                    LaunchConfiguration('recording_topic'), value_type=str
                ),
                'use_sim_time': use_sim_time_val,
            }
        ],
    )

    return [session_manager_node, data_recorder_node]


def generate_launch_description():
    default_base_dir = (
        '/root/ros2_ws/data' if os.path.isdir('/root/ros2_ws') else os.path.expanduser('~/morpheus_data')
    )
    declared_arguments = [
        DeclareLaunchArgument(
            'namespace',
            default_value='',
            description='ROS namespace for morpheus_data nodes',
        ),
        DeclareLaunchArgument(
            'base_dir',
            default_value=default_base_dir,
            description='Target directory for CSV and rosbag2 output',
        ),
        DeclareLaunchArgument(
            'log_rate_hz',
            default_value='20.0',
            description='Data logging frequency in Hz',
        ),
        DeclareLaunchArgument(
            'record_csv',
            default_value='true',
            description='Whether to log data to synchronized CSV',
        ),
        DeclareLaunchArgument(
            'record_bag',
            default_value='false',
            description='Whether to simultaneously record rosbag2',
        ),
        DeclareLaunchArgument(
            'record_all_topics',
            default_value='false',
            description='Whether to record all available topics to CSV and rosbag2',
        ),
        DeclareLaunchArgument(
            'recorded_topics',
            default_value="['joint_states', 'joy', 'collision/torques', 'ee_pose']",
            description='List of topic names to record to CSV and rosbag2',
        ),
        DeclareLaunchArgument(
            'basename_topic',
            default_value='session/basename',
            description='Topic carrying session output file basename',
        ),
        DeclareLaunchArgument(
            'recording_topic',
            default_value='session/recording',
            description='Topic toggling active data recording',
        ),
        DeclareLaunchArgument(
            'subject_id',
            default_value='subject_01',
            description='Experimental participant / subject identifier',
        ),
        DeclareLaunchArgument(
            'task_name',
            default_value='teleoperation',
            description='Task or condition name',
        ),
        DeclareLaunchArgument(
            'trial',
            default_value='1',
            description='Trial index number',
        ),
        DeclareLaunchArgument(
            'auto_start',
            default_value='true',
            description='Whether recording starts active automatically',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock if true',
        ),
    ]

    return LaunchDescription(declared_arguments + [OpaqueFunction(function=_launch_setup)])


if __name__ == '__main__':
    generate_launch_description()
