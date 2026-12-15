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

from typing import List

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument(
            'namespace',
            default_value='',
            description='Namespace for the node and topics',
        ),
        DeclareLaunchArgument(
            'serial_port',
            default_value='/dev/arduino',
            description='Path to serial device for haptic feedback microcontroller',
        ),
        DeclareLaunchArgument(
            'baud_rate',
            default_value='115200',
            description='Serial communication baud rate',
        ),
        DeclareLaunchArgument(
            'mock_mode',
            default_value='false',
            description='Run in mock mode without physical serial hardware',
        ),
        DeclareLaunchArgument(
            'arm_type',
            default_value='vx300s',
            description='Manipulator model type (e.g. vx300s, ur5e)',
        ),
        DeclareLaunchArgument(
            'protocol',
            default_value='sleeve',
            description='Haptic device protocol (sleeve for morpheus_haptic_driver, band for vibro_serial)',
        ),
        DeclareLaunchArgument(
            'contact_topic',
            default_value='collision/yaw/contact',
            description='Contact information topic from morpheus_collision',
        ),
        DeclareLaunchArgument(
            'joint_state_topic',
            default_value='joint_states',
            description='Joint states topic for posture filtering',
        ),
        DeclareLaunchArgument(
            'threshold_distance',
            default_value='0.07',
            description='Proximity distance threshold in meters to trigger haptic feedback',
        ),
        DeclareLaunchArgument(
            'filter_sleep_state',
            default_value='true',
            description='Suppress haptic feedback when manipulator is parked in sleep posture',
        ),
        DeclareLaunchArgument(
            'full_strength_distance',
            default_value='0.01',
            description='Proximity distance in meters at which band pulse frequency reaches maximum',
        ),
        DeclareLaunchArgument(
            'min_pulse_freq_hz',
            default_value='2.0',
            description='Minimum band pulse frequency (Hz) at threshold_distance',
        ),
        DeclareLaunchArgument(
            'max_pulse_freq_hz',
            default_value='12.0',
            description='Maximum band pulse frequency (Hz) at full_strength_distance',
        ),
        DeclareLaunchArgument(
            'max_duty_pct',
            default_value='75',
            description='Maximum per-motor pulse duty cycle (%) when aligned directly with stimulus',
        ),
        DeclareLaunchArgument(
            'min_on_time_ms',
            default_value='20.0',
            description='Minimum ON duration (ms) for active band motors to overcome ERM inertia',
        ),
        DeclareLaunchArgument(
            'min_duty_threshold_pct',
            default_value='8',
            description='Minimum angular duty cycle (%) below which peripheral motors stay off',
        ),
        DeclareLaunchArgument(
            'direction_exponent',
            default_value='1.0',
            description='Angular cosine sharpness exponent for duty-cycle gradation',
        ),
        DeclareLaunchArgument(
            'min_radial_norm',
            default_value='0.05',
            description='Minimum radial (ny, nz) norm below which contact is treated as axial',
        ),
        DeclareLaunchArgument(
            'silent_on_axial',
            default_value='false',
            description='Stay silent instead of uniformly pulsing all 4 group motors on purely axial (+/-X) contact',
        ),
        DeclareLaunchArgument(
            'axial_fallback_duty_pct',
            default_value='50',
            description='Uniform pulse duty cycle (%) across active group on purely axial contact when silent_on_axial is false',
        ),
        DeclareLaunchArgument(
            'group_angle_offsets_deg',
            default_value='[0.0, 0.0, 0.0]',
            description='Per-group mounting angle offsets in degrees for calibration [g1, g2, g3]',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock if true',
        ),
    ]

    collision_serial_node = Node(
        package='morpheus_haptics',
        executable='collision_serial',
        name='collision_serial',
        namespace=LaunchConfiguration('namespace'),
        parameters=[{
            'serial_port': ParameterValue(LaunchConfiguration('serial_port'), value_type=str),
            'baud_rate': ParameterValue(LaunchConfiguration('baud_rate'), value_type=int),
            'mock_mode': ParameterValue(LaunchConfiguration('mock_mode'), value_type=bool),
            'arm_type': ParameterValue(LaunchConfiguration('arm_type'), value_type=str),
            'protocol': ParameterValue(LaunchConfiguration('protocol'), value_type=str),
            'contact_topic': ParameterValue(LaunchConfiguration('contact_topic'), value_type=str),
            'joint_state_topic': ParameterValue(LaunchConfiguration('joint_state_topic'), value_type=str),
            'threshold_distance': ParameterValue(LaunchConfiguration('threshold_distance'), value_type=float),
            'filter_sleep_state': ParameterValue(LaunchConfiguration('filter_sleep_state'), value_type=bool),
            'full_strength_distance': ParameterValue(
                LaunchConfiguration('full_strength_distance'), value_type=float
            ),
            'min_pulse_freq_hz': ParameterValue(
                LaunchConfiguration('min_pulse_freq_hz'), value_type=float
            ),
            'max_pulse_freq_hz': ParameterValue(
                LaunchConfiguration('max_pulse_freq_hz'), value_type=float
            ),
            'max_duty_pct': ParameterValue(LaunchConfiguration('max_duty_pct'), value_type=int),
            'min_on_time_ms': ParameterValue(
                LaunchConfiguration('min_on_time_ms'), value_type=float
            ),
            'min_duty_threshold_pct': ParameterValue(
                LaunchConfiguration('min_duty_threshold_pct'), value_type=int
            ),
            'direction_exponent': ParameterValue(
                LaunchConfiguration('direction_exponent'), value_type=float
            ),
            'min_radial_norm': ParameterValue(
                LaunchConfiguration('min_radial_norm'), value_type=float
            ),
            'silent_on_axial': ParameterValue(
                LaunchConfiguration('silent_on_axial'), value_type=bool
            ),
            'axial_fallback_duty_pct': ParameterValue(
                LaunchConfiguration('axial_fallback_duty_pct'), value_type=int
            ),
            'group_angle_offsets_deg': ParameterValue(
                LaunchConfiguration('group_angle_offsets_deg'), value_type=List[float]
            ),
            'use_sim_time': ParameterValue(
                LaunchConfiguration('use_sim_time'), value_type=bool
            ),
        }],
        output='screen',
    )

    return LaunchDescription(declared_arguments + [collision_serial_node])
