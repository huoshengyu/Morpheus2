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
from interbotix_xs_modules.xs_common import (
    get_interbotix_xsarm_models,
)
from interbotix_xs_modules.xs_launch import (
    declare_interbotix_xsarm_robot_description_launch_arguments,
)
from interbotix_xs_modules.xs_launch.xs_launch import determine_use_sim_time_param
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
    AndSubstitution,
    OrSubstitution,
    NotSubstitution,
    IfElseSubstitution,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile
from launch_ros.substitutions import FindPackageShare


def launch_setup(context, *args, **kwargs):
    robot_model_launch_arg = LaunchConfiguration('robot_model')
    robot_name_launch_arg = LaunchConfiguration('robot_name')
    use_rviz_launch_arg = LaunchConfiguration('use_rviz')
    rviz_config_file = LaunchConfiguration("rviz_config_file")
    motor_configs_launch_arg = LaunchConfiguration('motor_configs')
    mode_configs_launch_arg = LaunchConfiguration('mode_configs')
    load_configs_launch_arg = LaunchConfiguration('load_configs')
    use_sim_launch_arg = LaunchConfiguration('use_sim')
    robot_description_launch_arg = LaunchConfiguration('robot_description')
    use_mock_hardware_launch_arg = LaunchConfiguration('use_mock_hardware')
    xs_driver_logging_level_launch_arg = LaunchConfiguration('xs_driver_logging_level')
    controller_spawner_timeout = LaunchConfiguration('controller_spawner_timeout').perform(context)
    initial_arm_controller = LaunchConfiguration('initial_arm_controller').perform(context)
    hardware_type_launch_arg = LaunchConfiguration('hardware_type')

    # sets use_sim_time parameter to 'true' if using gazebo hardware
    use_sim_time_param = determine_use_sim_time_param(
        context=context,
        hardware_type_launch_arg=hardware_type_launch_arg
    )

    robot_model_str = LaunchConfiguration('robot_model').perform(context).strip()
    driver_share = get_package_share_directory('morpheus_driver')
    ctrl_candidate = os.path.join(
        driver_share, 'config', 'trossen', robot_model_str, 'controllers.yaml'
    )
    ctrl_path = (
        ctrl_candidate
        if os.path.isfile(ctrl_candidate)
        else os.path.join(driver_share, 'config', 'trossen', 'vx300s', 'controllers.yaml')
    )
    ros2_control_controllers_config_parameter_file = ParameterFile(
        param_file=ctrl_path,
        allow_substs=True
    )

    # 1. Hardware Driver Layer
    nodes_to_start = []

    xs_sdk_node = Node(
        condition=UnlessCondition(
            OrSubstitution(
                use_sim_launch_arg,
                use_mock_hardware_launch_arg
            ),
        ),
        package='interbotix_xs_sdk',
        executable='xs_sdk',
        name='xs_sdk',
        namespace=robot_name_launch_arg,
        arguments=[],
        parameters=[{
            'motor_configs': motor_configs_launch_arg,
            'mode_configs': mode_configs_launch_arg,
            'load_configs': load_configs_launch_arg,
            'robot_description': robot_description_launch_arg,
            'use_sim_time': use_sim_time_param,
            'xs_driver_logging_level': xs_driver_logging_level_launch_arg,
            'hardware_type': hardware_type_launch_arg,
        }],
        output={'both': 'screen'},
    )
    nodes_to_start.append(xs_sdk_node)

    xs_sdk_sim_node = Node(
        condition=IfCondition(
            AndSubstitution(
                use_sim_launch_arg,
                NotSubstitution(use_mock_hardware_launch_arg)
            )
        ),
        package='interbotix_xs_sdk',
        executable='xs_sdk_sim.py',
        name='xs_sdk_sim',
        namespace=robot_name_launch_arg,
        arguments=[],
        parameters=[{
            'motor_configs': motor_configs_launch_arg,
            'mode_configs': mode_configs_launch_arg,
            'robot_description': robot_description_launch_arg,
            'use_sim_time': use_sim_time_param,
            'hardware_type': hardware_type_launch_arg,
        }],
        output={'both': 'screen'},
    )
    nodes_to_start.append(xs_sdk_sim_node)
    
    xsarm_descriptions_launch_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('interbotix_xsarm_descriptions'),
                'launch',
                'xsarm_description.launch.py',
            ])
        ]),
        launch_arguments={
            'robot_model': robot_model_launch_arg,
            'robot_name': robot_name_launch_arg,
            'use_rviz': use_rviz_launch_arg,
            'rvizconfig': rviz_config_file,
            'robot_description': robot_description_launch_arg,
            'hardware_type': hardware_type_launch_arg,
            'use_sim_time': use_sim_time_param,
        }.items(),
    )
    nodes_to_start.append(xsarm_descriptions_launch_include)

    # 2. Controller Manager (ros2_control_node)
    controller_manager_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        namespace=robot_name_launch_arg,
        parameters=[
            {'robot_description': robot_description_launch_arg, 'use_sim_time': use_sim_time_param},
            ros2_control_controllers_config_parameter_file,
        ],
        output={'both': 'screen'},
    )
    nodes_to_start.append(controller_manager_node)

    # 3. Controller Spawners
    # On real hardware xs_sdk already publishes joint_states and control.urdf.xacro
    # omits gripper from ros2_control; only spawn joint_state_broadcaster in sim/mock.
    spawn_joint_state_broadcaster_node = Node(
        condition=IfCondition(
            OrSubstitution(
                use_sim_launch_arg,
                use_mock_hardware_launch_arg,
            )
        ),
        name='joint_state_broadcaster_spawner',
        package='controller_manager',
        executable='spawner',
        namespace=robot_name_launch_arg,
        arguments=[
            '-c',
            'controller_manager',
            '--controller-manager-timeout',
            controller_spawner_timeout,
            'joint_state_broadcaster',
        ],
        output={'both': 'screen'},
    )
    nodes_to_start.append(spawn_joint_state_broadcaster_node)

    spawn_gripper_controller_node = Node(
        name='gripper_controller_spawner',
        package='controller_manager',
        executable='spawner',
        namespace=robot_name_launch_arg,
        arguments=[
            '-c',
            'controller_manager',
            '--controller-manager-timeout',
            controller_spawner_timeout,
            'gripper_controller',
        ],
        output={'both': 'screen'},
    )
    nodes_to_start.append(spawn_gripper_controller_node)

    gripper_action_bridge_node = Node(
        package='morpheus_driver',
        executable='gripper_action_controller.py',
        name='gripper_action_controller',
        namespace=robot_name_launch_arg,
        output='screen',
        parameters=[
            {
                'action_name': 'gripper_controller/gripper_cmd',
                'gripper_command_topic': 'gripper_command',
                'joint_state_topic': 'joint_states',
                'gripper_joint': 'left_finger',
                'open_position': 0.057,
                'closed_position': 0.021,
                'max_velocity': 1.0,
                'max_effort': 5.0,
                'use_sim_time': use_sim_time_param,
            }
        ],
    )
    nodes_to_start.append(gripper_action_bridge_node)

    # Arm controllers: Cartesian teleop, Joint trajectory, or Forward position (FACTR)
    # Active controller is started immediately; alternative arm controllers are loaded inactive
    # so MoveIt or teleoperation can switch seamlessly without spawning during runtime
    all_arm_ctrls = [
        'cartesian_motion_controller',
        'arm_controller',
        'forward_position_controller',
        'cartesian_compliance_controller',
        'cartesian_force_controller',
        'motion_control_handle',
    ]
    cartesian_ctrls = {
        'cartesian_motion_controller',
        'cartesian_compliance_controller',
        'cartesian_force_controller',
        'motion_control_handle',
    }
    active_arm_ctrl = (
        initial_arm_controller
        if initial_arm_controller in all_arm_ctrls
        else 'cartesian_motion_controller'
    )
    inactive_arm_ctrls = [c for c in all_arm_ctrls if c != active_arm_ctrl]

    cartesian_ros_args = []
    for remap in [
        '-r cartesian_motion_controller/target_frame:=target_frame',
        '-r cartesian_compliance_controller/target_frame:=target_frame',
        '-r cartesian_compliance_controller/target_wrench:=target_wrench',
        '-r cartesian_compliance_controller/ft_sensor_wrench:=ft_data',
        '-r cartesian_force_controller/target_wrench:=target_wrench',
        '-r cartesian_force_controller/ft_sensor_wrench:=ft_data',
        '-r motion_control_handle/target_frame:=target_frame',
    ]:
        cartesian_ros_args.extend(['--controller-ros-args', remap])

    active_controller_args = [
        '-c',
        'controller_manager',
        '--controller-manager-timeout',
        controller_spawner_timeout,
    ]
    if active_arm_ctrl in cartesian_ctrls:
        active_controller_args.extend(cartesian_ros_args)
    active_controller_args.append(active_arm_ctrl)

    spawn_active_arm_controller_node = Node(
        name='arm_controller_spawner',
        package='controller_manager',
        executable='spawner',
        namespace=robot_name_launch_arg,
        arguments=active_controller_args,
        output={'both': 'screen'},
    )
    nodes_to_start.append(spawn_active_arm_controller_node)

    inactive_controller_args = [
        '-c',
        'controller_manager',
        '--controller-manager-timeout',
        controller_spawner_timeout,
        '--inactive',
    ] + cartesian_ros_args + inactive_arm_ctrls

    spawn_inactive_controllers_node = Node(
        name='inactive_controllers_spawner',
        package='controller_manager',
        executable='spawner',
        namespace=robot_name_launch_arg,
        arguments=inactive_controller_args,
        output={'both': 'screen'},
    )
    nodes_to_start.append(spawn_inactive_controllers_node)

    robot_name_str = robot_name_launch_arg.perform(context).strip('/')
    world_frame = f'{robot_name_str}/base_link' if robot_name_str else 'base_link'
    ee_frame = f'{robot_name_str}/ee_gripper_link' if robot_name_str else 'ee_gripper_link'

    ee_pose_node = Node(
        package='morpheus_driver',
        executable='ee_pose_publisher.py',
        name='ee_pose_publisher',
        namespace=robot_name_launch_arg,
        output='screen',
        parameters=[
            {
                'world_frame': world_frame,
                'ee_frame': ee_frame,
                'publish_rate_hz': 50.0,
                'pose_topic': 'ee_pose',
                'use_sim_time': use_sim_time_param,
            }
        ],
    )
    nodes_to_start.append(ee_pose_node)

    return nodes_to_start


def generate_launch_description():
    declared_arguments = []
    declared_arguments.append(
        DeclareLaunchArgument(
            'robot_model',
            choices=get_interbotix_xsarm_models(),
            default_value='vx300s',
            description=(
                "model type of the Interbotix Arm such as 'wx200' or 'vx300s'."
            ),
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'robot_name',
            default_value=LaunchConfiguration('robot_model'),
            description=(
                'name of the robot (typically equal to `robot_model`, but could be anything).'
            ),
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'use_mock_hardware',
            default_value='false',
            description='use mock hardware driver if set to `true`.',
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'initial_arm_controller',
            default_value='cartesian_motion_controller',
            choices=(
                'cartesian_motion_controller',
                'arm_controller',
                'forward_position_controller',
                'cartesian_compliance_controller',
                'cartesian_force_controller',
                'motion_control_handle',
            ),
            description='arm controller to activate initially at startup.',
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'controller_spawner_timeout',
            default_value='10',
            description='timeout for controller spawner service availability in seconds.',
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            description='launches RViz if set to `true`.',
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "rviz_config_file",
            default_value=PathJoinSubstitution(
                [FindPackageShare("morpheus_description"), "rviz", "xsarm_description.rviz"]
            ),
            description="RViz config file (absolute path) to use when launching rviz.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'motor_configs',
            default_value=[PathJoinSubstitution([
                FindPackageShare('interbotix_xsarm_control'),
                'config',
                LaunchConfiguration('robot_model')]),
                '.yaml'
            ],
            description="the file path to the 'motor config' YAML file.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'mode_configs',
            default_value=PathJoinSubstitution([
                FindPackageShare('interbotix_xsarm_ros_control'),
                'config',
                'modes.yaml',
            ]),
            description="the file path to the 'mode config' YAML file.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'load_configs',
            default_value='true',
            choices=('true', 'false'),
            description=(
                'a boolean that specifies whether or not the initial register values '
                "(under the 'motors' heading) in a Motor Config file should be written "
                "to the motors; as the values being written are stored in each motor's "
                'EEPROM (which means the values are retained even after a power cycle), '
                'this can be set to `false` after the first time using the robot. Setting '
                'to `false` also shortens the node startup time by a few seconds and '
                'preserves the life of the EEPROM.'
            ),
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'xs_driver_logging_level',
            default_value='INFO',
            choices=('DEBUG', 'INFO', 'WARN', 'ERROR', 'FATAL'),
            description='set the logging level of the X-Series Driver.'
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'use_sim',
            default_value='false',
            choices=('true', 'false'),
            description=(
                'if `true`, the DYNAMIXEL simulator node is run; use RViz to visualize the'
                " robot's motion; if `false`, the real DYNAMIXEL driver node is run."
            ),
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            choices=('true', 'false'),
            description=(
                'tells ROS nodes asking for time to get the Gazebo-published simulation time, '
                'published over the ROS topic /clock; this value is automatically set to `true` if'
                ' using Gazebo hardware.'
            )
        )
    )
    declared_arguments.extend(
        declare_interbotix_xsarm_robot_description_launch_arguments(
            hardware_type=IfElseSubstitution(
                LaunchConfiguration('use_mock_hardware'),
                'fake',
                'actual'
            ),
        )
    )

    return LaunchDescription(declared_arguments + [OpaqueFunction(function=launch_setup)])
