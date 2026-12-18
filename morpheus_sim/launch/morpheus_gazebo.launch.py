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
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.substitutions import (
    Command,
    FindExecutable,
    IfElseSubstitution,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
import yaml


def _resolve_kinematics_params(context, ur_type_str: str, ee_type_str: str):
    explicit = LaunchConfiguration('kinematics_params_file').perform(context).strip()
    if explicit:
        return explicit
    if ur_type_str == 'ur5e' and ee_type_str in ('robotiq', 'onrobot'):
        desc_share = get_package_share_directory('morpheus_description')
        fname = f'ur_{ee_type_str}_calibration.yaml'
        candidate = os.path.join(desc_share, 'config', 'ur5e', fname)
        if os.path.isfile(candidate):
            return candidate
    return PathJoinSubstitution(
        [FindPackageShare('ur_description'), 'config', ur_type_str, 'default_kinematics.yaml']
    )


def _prefix_controllers_yaml(controllers_path: str, prefix: str) -> str:
    if not prefix:
        return controllers_path
    with open(controllers_path, 'r', encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}

    ur_joints = [
        'shoulder_pan_joint',
        'shoulder_lift_joint',
        'elbow_joint',
        'wrist_1_joint',
        'wrist_2_joint',
        'wrist_3_joint',
    ]
    link_keys = {
        'end_effector_link',
        'robot_base_link',
        'ft_sensor_ref_link',
        'compliance_ref_link',
    }

    def _rewrite(obj):
        if isinstance(obj, dict):
            out = {}
            for k, v in obj.items():
                if k in link_keys and isinstance(v, str) and not v.startswith(prefix):
                    out[k] = prefix + v
                elif k == 'joint' and isinstance(v, str) and not v.startswith(prefix):
                    out[k] = prefix + v
                else:
                    out[k] = _rewrite(v)
            return out
        if isinstance(obj, list):
            return [
                prefix + item
                if isinstance(item, str)
                and any(item == j for j in ur_joints)
                and not item.startswith(prefix)
                else _rewrite(item)
                for item in obj
            ]
        return obj

    rewritten = _rewrite(data)
    fd, tmp_path = tempfile.mkstemp(prefix='morpheus_gz_ctrl_', suffix='.yaml')
    with os.fdopen(fd, 'w', encoding='utf-8') as f:
        yaml.safe_dump(rewritten, f, sort_keys=False)
    return tmp_path


def launch_setup(context):
    ros_gz_sim_pkg_path = FindPackageShare('ros_gz_sim')
    ros_gz_sim_launch_path = PathJoinSubstitution(
        [ros_gz_sim_pkg_path, 'launch', 'gz_sim.launch.py']
    )

    ur_type = LaunchConfiguration('ur_type')
    robot_ip = LaunchConfiguration('robot_ip')
    # End effector arguments
    ee_type = LaunchConfiguration('ee_type')
    # General arguments
    safety_limits = LaunchConfiguration('safety_limits')
    safety_pos_margin = LaunchConfiguration('safety_pos_margin')
    safety_k_position = LaunchConfiguration('safety_k_position')
    kinematics_params_file = _resolve_kinematics_params(
        context, ur_type.perform(context).strip(), ee_type.perform(context).strip()
    )
    physical_params_file = LaunchConfiguration('physical_params_file')
    visual_params_file = LaunchConfiguration('visual_params_file')
    joint_limit_params_file = LaunchConfiguration('joint_limit_params_file')
    description_file = LaunchConfiguration('description_file')
    tf_prefix = LaunchConfiguration('tf_prefix')
    tf_prefix_str = tf_prefix.perform(context)
    use_mock_hardware = LaunchConfiguration('use_mock_hardware')
    mock_sensor_commands = LaunchConfiguration('mock_sensor_commands')
    headless_mode = LaunchConfiguration('headless_mode')
    use_tool_communication = LaunchConfiguration('use_tool_communication')
    tool_parity = LaunchConfiguration('tool_parity')
    tool_baud_rate = LaunchConfiguration('tool_baud_rate')
    tool_stop_bits = LaunchConfiguration('tool_stop_bits')
    tool_rx_idle_chars = LaunchConfiguration('tool_rx_idle_chars')
    tool_tx_idle_chars = LaunchConfiguration('tool_tx_idle_chars')
    tool_device_name = LaunchConfiguration('tool_device_name')
    tool_tcp_port = LaunchConfiguration('tool_tcp_port')
    tool_voltage = LaunchConfiguration('tool_voltage')
    reverse_ip = LaunchConfiguration('reverse_ip')
    script_command_port = LaunchConfiguration('script_command_port')
    reverse_port = LaunchConfiguration('reverse_port')
    script_sender_port = LaunchConfiguration('script_sender_port')
    trajectory_port = LaunchConfiguration('trajectory_port')

    gazebo_gui = LaunchConfiguration('gazebo_gui')
    world_file = LaunchConfiguration('world_file')
    controllers_file_str = _prefix_controllers_yaml(
        LaunchConfiguration('controllers_file').perform(context), tf_prefix_str
    )
    initial_joint_controller_str = (
        LaunchConfiguration('initial_joint_controller').perform(context).strip()
    )
    namespace_str = LaunchConfiguration('namespace').perform(context).strip('/')
    cm_name = f'/{namespace_str}/controller_manager' if namespace_str else '/controller_manager'
    node_ns = namespace_str if namespace_str else None
    robot_desc_topic = (
        f'/{namespace_str}/robot_description' if namespace_str else 'robot_description'
    )
    gz_model_name = namespace_str or ur_type.perform(context).strip() or 'ur'

    script_filename = PathJoinSubstitution(
        [
            FindPackageShare('ur_client_library'),
            'resources',
            'external_control.urscript',
        ]
    )
    input_recipe_filename = PathJoinSubstitution(
        [FindPackageShare('ur_robot_driver'), 'resources', 'rtde_input_recipe.txt']
    )
    output_recipe_filename = PathJoinSubstitution(
        [FindPackageShare('ur_robot_driver'), 'resources', 'rtde_output_recipe.txt']
    )

    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name='xacro')]),
            ' ',
            description_file,
            ' ',
            'robot_ip:=',
            robot_ip,
            ' ',
            'joint_limit_params:=',
            joint_limit_params_file,
            ' ',
            'kinematics_params:=',
            kinematics_params_file,
            ' ',
            'physical_params:=',
            physical_params_file,
            ' ',
            'visual_params:=',
            visual_params_file,
            ' ',
            'safety_limits:=',
            safety_limits,
            ' ',
            'safety_pos_margin:=',
            safety_pos_margin,
            ' ',
            'safety_k_position:=',
            safety_k_position,
            ' ',
            'name:=',
            ur_type,
            ' ',
            'script_filename:=',
            script_filename,
            ' ',
            'input_recipe_filename:=',
            input_recipe_filename,
            ' ',
            'output_recipe_filename:=',
            output_recipe_filename,
            ' ',
            'tf_prefix:=',
            tf_prefix,
            ' ',
            'use_mock_hardware:=',
            use_mock_hardware,
            ' ',
            'mock_sensor_commands:=',
            mock_sensor_commands,
            ' ',
            'headless_mode:=',
            headless_mode,
            ' ',
            'use_tool_communication:=',
            use_tool_communication,
            ' ',
            'tool_parity:=',
            tool_parity,
            ' ',
            'tool_baud_rate:=',
            tool_baud_rate,
            ' ',
            'tool_stop_bits:=',
            tool_stop_bits,
            ' ',
            'tool_rx_idle_chars:=',
            tool_rx_idle_chars,
            ' ',
            'tool_tx_idle_chars:=',
            tool_tx_idle_chars,
            ' ',
            'tool_device_name:=',
            tool_device_name,
            ' ',
            'tool_tcp_port:=',
            tool_tcp_port,
            ' ',
            'tool_voltage:=',
            tool_voltage,
            ' ',
            'reverse_ip:=',
            reverse_ip,
            ' ',
            'script_command_port:=',
            script_command_port,
            ' ',
            'reverse_port:=',
            reverse_port,
            ' ',
            'script_sender_port:=',
            script_sender_port,
            ' ',
            'trajectory_port:=',
            trajectory_port,
            ' ',
            'ee_type:=',
            ee_type,
            ' ',
            'simulation_controllers:=',
            controllers_file_str,
            ' ',
            'ros_namespace:=',
            namespace_str,
            ' ',
            'sim_gazebo:=true',
            ' ',
            'force_abs_paths:=true',
            ' ',
        ]
    )

    robot_description = {
        'robot_description': ParameterValue(robot_description_content, value_type=str)
    }

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace=node_ns,
        output='screen',
        parameters=[{'use_sim_time': True}, robot_description],
    )

    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', cm_name],
    )

    arm_controllers = [
        'joint_trajectory_controller',
        'scaled_joint_trajectory_controller',
        'forward_position_controller',
        'cartesian_motion_controller',
        'cartesian_force_controller',
        'cartesian_compliance_controller',
    ]
    active_arm_controller = initial_joint_controller_str or 'joint_trajectory_controller'
    inactive_arm_controllers = [c for c in arm_controllers if c != active_arm_controller]

    arm_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[active_arm_controller, '-c', cm_name],
    )

    inactive_arm_controllers_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['--inactive', *inactive_arm_controllers, '-c', cm_name],
    )

    ros_gz_spawn = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-topic',
            robot_desc_topic,
            '-name',
            gz_model_name,
            '-allow_renaming',
            'true',
        ],
    )

    ros_gz_sim_launch_description = IncludeLaunchDescription(
        ros_gz_sim_launch_path,
        launch_arguments={
            'gz_args': IfElseSubstitution(
                gazebo_gui,
                if_value=[' -r -v 4 ', world_file],
                else_value=[' -s -r -v 4 ', world_file],
            )
        }.items(),
    )

    # Make the /clock topic available in ROS
    ros_gz_sim_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        ],
        output='screen',
    )

    nodes_to_start = [
        robot_state_publisher_node,
        ros_gz_spawn,
        ros_gz_sim_launch_description,
        ros_gz_sim_bridge,
        joint_state_broadcaster_spawner,
        arm_controller_spawner,
        inactive_arm_controllers_spawner,
    ]
    ee_type_str = ee_type.perform(context)
    if ee_type_str == 'robotiq':
        nodes_to_start.append(
            Node(
                package='controller_manager',
                executable='spawner',
                arguments=['robotiq_gripper_controller', '-c', cm_name],
            )
        )
    elif ee_type_str == 'onrobot':
        nodes_to_start.append(
            Node(
                package='controller_manager',
                executable='spawner',
                arguments=['onrobot_gripper_controller', '-c', cm_name],
            )
        )

    return nodes_to_start


def generate_launch_description():

    declared_arguments = []

    declared_arguments.append(
        DeclareLaunchArgument(
            'ur_type',
            description='Type/series of used UR robot.',
            choices=[
                'ur3',
                'ur5',
                'ur10',
                'ur3e',
                'ur5e',
                'ur7e',
                'ur10e',
                'ur12e',
                'ur16e',
                'ur8long',
                'ur15',
                'ur18',
                'ur20',
                'ur30',
            ],
            default_value='ur5e',
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'robot_ip',
            default_value='0.0.0.0',
            description='IP address by which the robot can be reached.'
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'ee_type',
            description='Type/series of end effector.',
            choices=[
                '',
                'robotiq',
                'onrobot',
            ],
            default_value='',
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'safety_limits',
            default_value='true',
            description='Enables the safety limits controller if true.',
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'safety_pos_margin',
            default_value='0.15',
            description='The margin to lower and upper limits in the safety controller.',
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'safety_k_position',
            default_value='20',
            description='k-position factor in the safety controller.',
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'joint_limit_params_file',
            default_value=PathJoinSubstitution(
                [
                    FindPackageShare('ur_description'),
                    'config',
                    LaunchConfiguration('ur_type'),
                    'joint_limits.yaml',
                ]
            ),
            description=(
                'Config file containing the joint limits (e.g. velocities, positions) '
                'of the robot.'
            ),
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'kinematics_params_file',
            default_value='',
            description='The calibration configuration of the actual robot used.',
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'physical_params_file',
            default_value=PathJoinSubstitution(
                [
                    FindPackageShare('ur_description'),
                    'config',
                    LaunchConfiguration('ur_type'),
                    'physical_parameters.yaml',
                ]
            ),
            description=(
                'Config file containing the physical parameters (e.g. masses, inertia) '
                'of the robot.'
            ),
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'visual_params_file',
            default_value=PathJoinSubstitution(
                [
                    FindPackageShare('ur_description'),
                    'config',
                    LaunchConfiguration('ur_type'),
                    'visual_parameters.yaml',
                ]
            ),
            description='Config file containing the visual parameters (e.g. meshes) of the robot.',
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'description_file',
            default_value=PathJoinSubstitution(
                [
                    FindPackageShare('morpheus_sim'),
                    'urdf',
                    'ur_gz.urdf.xacro',
                ]
            ),
            description='URDF/XACRO description file with the robot.',
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'tf_prefix',
            default_value='',
            description='tf_prefix of the joint names, useful for '
            "multi-robot setup. If changed, also joint names in the controllers' configuration "
            'have to be updated.',
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'use_mock_hardware',
            default_value='false',
            description='Start robot with mock hardware mirroring command to its states.',
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'mock_sensor_commands',
            default_value='false',
            description='Enable mock command interfaces for sensors used for simple simulations. '
            "Used only if 'use_mock_hardware' parameter is true.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'headless_mode',
            default_value='false',
            description='Enable headless mode for robot control',
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'use_tool_communication',
            default_value='false',
            description='Only available for e series!',
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'tool_parity',
            default_value='0',
            description='Parity configuration for serial communication. Only effective, if '
            'use_tool_communication is set to True.',
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'tool_baud_rate',
            default_value='115200',
            description='Baud rate configuration for serial communication. Only effective, if '
            'use_tool_communication is set to True.',
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'tool_stop_bits',
            default_value='1',
            description='Stop bits configuration for serial communication. Only effective, if '
            'use_tool_communication is set to True.',
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'tool_rx_idle_chars',
            default_value='1.5',
            description='RX idle chars configuration for serial communication. Only effective, '
            'if use_tool_communication is set to True.',
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'tool_tx_idle_chars',
            default_value='3.5',
            description='TX idle chars configuration for serial communication. Only effective, '
            'if use_tool_communication is set to True.',
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'tool_device_name',
            default_value='/tmp/ttyUR',
            description=(
                'File descriptor that will be generated for the tool communication '
                'device. The user has be be allowed to write to this location. '
                'Only effective, if use_tool_communication is set to True.'
            ),
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'tool_tcp_port',
            default_value='54321',
            description="Remote port that will be used for bridging the tool's serial device. "
            'Only effective, if use_tool_communication is set to True.',
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'tool_voltage',
            default_value='0',  # 0 being a conservative value that won't destroy anything
            description='Tool voltage that will be setup.',
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'reverse_ip',
            default_value='0.0.0.0',
            description=(
                'IP that will be used for the robot controller to communicate back to '
                'the driver.'
            ),
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'script_command_port',
            default_value='50004',
            description='Port that will be opened to forward URScript commands to the robot.',
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'reverse_port',
            default_value='50001',
            description=(
                'Port that will be opened to send cyclic instructions from the driver '
                'to the robot controller.'
            ),
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'script_sender_port',
            default_value='50002',
            description=(
                'The driver will offer an interface to query the external_control '
                'URScript on this port.'
            ),
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'trajectory_port',
            default_value='50003',
            description='Port that will be opened for trajectory control.',
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            'namespace',
            default_value='',
            description='Top-level namespace',
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            'gazebo_gui', default_value='true', description='Start gazebo with GUI?'
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'world_file',
            default_value='empty.sdf',
            description=(
                'Gazebo world file (absolute path or filename from the gazebosim '
                'worlds collection) containing a custom world.'
            ),
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'controllers_file',
            default_value=PathJoinSubstitution(
                [FindPackageShare('morpheus_sim'), 'config', 'ur', 'ur5e', 'ur_controllers.yaml']
            ),
            description='Absolute path to YAML file with the controllers configuration.',
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'initial_joint_controller',
            default_value='joint_trajectory_controller',
            choices=[
                'joint_trajectory_controller',
                'scaled_joint_trajectory_controller',
                'forward_position_controller',
                'cartesian_motion_controller',
                'cartesian_force_controller',
                'cartesian_compliance_controller',
            ],
            description='Initial active arm controller spawned in Gazebo.',
        )
    )

    return LaunchDescription(declared_arguments + [OpaqueFunction(function=launch_setup)])


if __name__ == '__main__':
    generate_launch_description()
