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
            'direction_exponent',
            default_value='1.0',
            description='Angular cosine sharpness exponent for duty-cycle gradation',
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
    ]

    collision_serial_node = Node(
        package='morpheus_haptics',
        executable='collision_serial',
        name='collision_serial',
        namespace=LaunchConfiguration('namespace'),
        parameters=[{
            'serial_port': LaunchConfiguration('serial_port'),
            'baud_rate': LaunchConfiguration('baud_rate'),
            'mock_mode': LaunchConfiguration('mock_mode'),
            'arm_type': LaunchConfiguration('arm_type'),
            'protocol': LaunchConfiguration('protocol'),
            'contact_topic': LaunchConfiguration('contact_topic'),
            'joint_state_topic': LaunchConfiguration('joint_state_topic'),
            'threshold_distance': LaunchConfiguration('threshold_distance'),
            'filter_sleep_state': LaunchConfiguration('filter_sleep_state'),
            'full_strength_distance': LaunchConfiguration('full_strength_distance'),
            'min_pulse_freq_hz': LaunchConfiguration('min_pulse_freq_hz'),
            'max_pulse_freq_hz': LaunchConfiguration('max_pulse_freq_hz'),
            'max_duty_pct': LaunchConfiguration('max_duty_pct'),
            'min_on_time_ms': LaunchConfiguration('min_on_time_ms'),
            'direction_exponent': LaunchConfiguration('direction_exponent'),
            'silent_on_axial': LaunchConfiguration('silent_on_axial'),
            'axial_fallback_duty_pct': LaunchConfiguration('axial_fallback_duty_pct'),
            'group_angle_offsets_deg': LaunchConfiguration('group_angle_offsets_deg'),
        }],
        output='screen',
    )

    return LaunchDescription(declared_arguments + [collision_serial_node])
