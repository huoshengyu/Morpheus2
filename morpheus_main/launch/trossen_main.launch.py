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
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    GroupAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.substitutions import FindPackageShare


def launch_setup(context):
    # Robot arguments
    robot_model = LaunchConfiguration('robot_model').perform(context)
    robot_name = LaunchConfiguration('robot_name').perform(context)
    use_mock_hardware = LaunchConfiguration('use_mock_hardware').perform(context).lower() == 'true'
    use_sim_time = LaunchConfiguration('use_sim_time')
    
    # Control arguments
    controller = LaunchConfiguration('controller').perform(context)
    frame_id = LaunchConfiguration('frame_id').perform(context)
    end_effector = LaunchConfiguration('end_effector').perform(context)
    use_mock_leader_arg = LaunchConfiguration('use_mock_leader').perform(context).strip().lower()
    sim_leader_gui = LaunchConfiguration('sim_leader_gui').perform(context).lower() == 'true'
    
    # MoveIt & Collision arguments
    collision = LaunchConfiguration('collision').perform(context).lower() == 'true'
    collision_haptics = LaunchConfiguration('collision_haptics').perform(context).lower() == 'true'
    haptics_protocol = LaunchConfiguration('haptics_protocol')
    silent_on_axial = LaunchConfiguration('silent_on_axial')
    launch_rviz = LaunchConfiguration('launch_rviz').perform(context)

    # Experiment & Recording arguments
    spawner = LaunchConfiguration('spawner').perform(context).lower() == 'true'
    data = LaunchConfiguration('data').perform(context).lower() == 'true'

    hardware_type = 'fake' if use_mock_hardware else 'actual'
    initial_arm_controller = (
        'forward_position_controller'
        if controller in ['leader_follower', 'factr']
        else 'cartesian_motion_controller'
    )

    # 1. Driver & Hardware Control (Controller Manager, Spawners, Driver)
    xsarm_control_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('morpheus_driver'),
                'launch',
                'xsarm_control.launch.py',
            ])
        ),
        launch_arguments={
            'robot_model': robot_model,
            'robot_name': robot_name,
            'use_mock_hardware': 'true' if use_mock_hardware else 'false',
            'hardware_type': hardware_type,
            'initial_arm_controller': initial_arm_controller,
            'use_sim_time': use_sim_time,
            'use_rviz': launch_rviz,
        }.items(),
    )

    control_nodes = []

    # 2. Teleoperation Controller
    if controller == 'keyboard':
        control_nodes.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([
                        FindPackageShare('morpheus_teleop'),
                        'launch',
                        'key_gamepad_twist.launch.py',
                    ])
                ),
                launch_arguments={
                    'namespace': robot_name,
                    'frame_id': frame_id,
                    'arm_group': 'interbotix_arm',
                    'end_effector': end_effector,
                    'use_sim_time': use_sim_time,
                }.items(),
            )
        )
    elif controller in ['xbox', 'xbox360']:
        control_nodes.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([
                        FindPackageShare('morpheus_teleop'),
                        'launch',
                        'xbox360_twist.launch.py',
                    ])
                ),
                launch_arguments={
                    'namespace': robot_name,
                    'frame_id': frame_id,
                    'arm_group': 'interbotix_arm',
                    'end_effector': end_effector,
                    'use_sim_time': use_sim_time,
                }.items(),
            )
        )
    elif controller in ['gamepad', 'ps4']:
        control_nodes.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([
                        FindPackageShare('morpheus_teleop'),
                        'launch',
                        'gamepad_twist.launch.py',
                    ])
                ),
                launch_arguments={
                    'namespace': robot_name,
                    'controller_type': 'ps4' if controller == 'ps4' else 'gamepad',
                    'frame_id': frame_id,
                    'arm_group': 'interbotix_arm',
                    'end_effector': end_effector,
                    'use_sim_time': use_sim_time,
                }.items(),
            )
        )
    elif controller in ['leader_follower', 'factr']:
        mock_leader = (
            use_mock_leader_arg == 'true'
            if use_mock_leader_arg in ['true', 'false']
            else use_mock_hardware
        )
        factr_vx300s_node = Node(
            package='factr_teleop',
            namespace=robot_name,
            executable='factr_teleop_ur_ros',
            name='factr_teleop_vx300s',
            output='screen',
            parameters=[
                {'use_mock_hardware': mock_leader},
                {'config_file': LaunchConfiguration('factr_config')},
                {'use_sim_time': use_sim_time.perform(context).lower() == 'true'},
            ],
        )
        control_nodes.append(factr_vx300s_node)
        if mock_leader and sim_leader_gui:
            sim_leader_gui_node = Node(
                package='joint_state_publisher_gui',
                executable='joint_state_publisher_gui',
                name='factr_sim_leader_gui',
                namespace=robot_name,
                output='screen',
                remappings=[('joint_states', 'leader/joint_states')],
            )
            control_nodes.append(sim_leader_gui_node)

    # 3. MoveIt & Collision Avoidance Pipeline
    if collision:
        # MoveGroup and MoveIt execution pipeline
        moveit_node = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    FindPackageShare('morpheus_moveit'),
                    'launch',
                    'xsarm_moveit.launch.py',
                ])
            ),
            launch_arguments={
                'robot_model': robot_model,
                'robot_name': robot_name,
                'use_mock_hardware': 'true' if use_mock_hardware else 'false',
                'hardware_type': hardware_type,
                'launch_rviz': 'false',
                'use_sim_time': use_sim_time,
                'publish_robot_description_semantic': 'true',
            }.items(),
        )

        collision_node = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    FindPackageShare('morpheus_collision'),
                    'launch',
                    'collision.launch.py',
                ])
            ),
            launch_arguments={
                'robot_name': robot_name,
                'arm_group': 'interbotix_arm',
                'gripper_group': 'interbotix_gripper',
                'kinematics_file': PathJoinSubstitution([
                    FindPackageShare('interbotix_xsarm_moveit'),
                    'config',
                    'kinematics.yaml',
                ]),
                'planning_scene_topic': 'monitored_planning_scene',
                'planning_scene_world_topic': 'planning_scene_world',
                'planning_scene_service': 'get_planning_scene',
                'use_sim_time': use_sim_time,
            }.items(),
        )
        named_target_node = Node(
            package='morpheus_trajectory',
            executable='move_to_named_target_action_server',
            name='move_to_named_target_action_server',
            namespace=robot_name,
            output='screen',
            parameters=[
                {
                    'arm_group': 'interbotix_arm',
                    'gripper_group': 'interbotix_gripper',
                    'trajectory_controller': 'arm_controller',
                    'use_sim_time': use_sim_time.perform(context).lower() == 'true',
                }
            ],
        )
        control_nodes.append(moveit_node)
        control_nodes.append(collision_node)
        control_nodes.append(named_target_node)

    # 4. Spawner (Experiment objects)
    if spawner:
        spawner_node = GroupAction([
            PushRosNamespace(robot_name),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([
                        FindPackageShare('morpheus_spawner'),
                        'launch',
                        'spawner.launch.py',
                    ])
                ),
                launch_arguments={
                    'arm_group': 'interbotix_arm',
                    'use_sim_time': use_sim_time,
                }.items(),
            ),
        ])
        control_nodes.append(spawner_node)

    # 5. Haptic Feedback (if requested)
    if collision_haptics:
        haptics_proto_str = haptics_protocol.perform(context).strip().lower()
        haptics_contact_topic = (
            'collision/relative/contact'
            if haptics_proto_str in ('band', 'vibro_band')
            else 'collision/yaw/contact'
        )
        haptics_node = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    FindPackageShare('morpheus_haptics'),
                    'launch',
                    'collision_send.launch.py',
                ])
            ),
            launch_arguments={
                'namespace': robot_name,
                'mock_mode': 'true' if use_mock_hardware else 'false',
                'arm_type': robot_model,
                'protocol': haptics_protocol,
                'silent_on_axial': silent_on_axial,
                'contact_topic': haptics_contact_topic,
                'joint_state_topic': 'joint_states',
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            }.items(),
        )
        control_nodes.append(haptics_node)

    # 6. Data Recording (if requested)
    if data:
        data_node = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    FindPackageShare('morpheus_data'),
                    'launch',
                    'data.launch.py',
                ])
            ),
            launch_arguments={
                'namespace': robot_name,
                'recorded_topics': "['joint_states', 'joy', 'collision/torques', 'ee_pose']",
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            }.items(),
        )
        control_nodes.append(data_node)

    nodes_to_start = [
        xsarm_control_node,
    ] + control_nodes

    return nodes_to_start


def generate_launch_description():
    declared_arguments = [
        # Robot arguments
        DeclareLaunchArgument(
            'robot_model',
            default_value='vx300s',
            description='Model of the Interbotix robot arm (vx300s, wx250s, etc.)',
        ),
        DeclareLaunchArgument(
            'robot_name',
            default_value=LaunchConfiguration('robot_model'),
            description='Name / namespace of the robot',
        ),
        DeclareLaunchArgument(
            'use_mock_hardware',
            default_value='false',
            description='Use mock hardware driver for the follower robot if true',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock if true',
        ),
        # Control arguments
        DeclareLaunchArgument(
            'controller',
            default_value='gamepad',
            choices=['gamepad', 'ps4', 'keyboard', 'xbox', 'xbox360', 'leader_follower', 'factr', 'none'],
            description='Teleoperation controller interface',
        ),
        DeclareLaunchArgument(
            'frame_id',
            default_value=[LaunchConfiguration('robot_name'), '/base_link'],
            description='Reference frame for control commands',
        ),
        DeclareLaunchArgument(
            'end_effector',
            default_value=[LaunchConfiguration('robot_name'), '/ee_gripper_link'],
            description='End effector link frame name',
        ),
        DeclareLaunchArgument(
            'use_mock_leader',
            default_value='',
            choices=['', 'true', 'false'],
            description="Use mock hardware for the FACTR leader arm ('true', 'false', or '' to match use_mock_hardware)",
        ),
        DeclareLaunchArgument(
            'factr_config',
            default_value='vx300s.yaml',
            description='FACTR YAML configuration file under factr_teleop/configs',
        ),
        DeclareLaunchArgument(
            'sim_leader_gui',
            default_value='false',
            description='Launch joint_state_publisher_gui for interactive simulated FACTR leader control when the leader uses mock hardware',
        ),
        # MoveIt & Collision arguments
        DeclareLaunchArgument(
            'collision',
            default_value='false',
            description='Launch MoveIt and Morpheus collision pipeline',
        ),
        DeclareLaunchArgument(
            'collision_haptics',
            default_value='false',
            description='Launch haptic serial feedback',
        ),
        DeclareLaunchArgument(
            'haptics_protocol',
            default_value='sleeve',
            choices=['sleeve', 'band', 'vibro_band'],
            description="Haptic feedback serial protocol ('sleeve' or 'band'/'vibro_band')",
        ),
        DeclareLaunchArgument(
            'silent_on_axial',
            default_value='false',
            description='Stay silent on purely axial (+/-X) contact when using band haptics',
        ),
        DeclareLaunchArgument(
            'launch_rviz',
            default_value='true',
            description='Launch RViz visualization',
        ),
        # Experiment & Logging arguments
        DeclareLaunchArgument(
            'spawner',
            default_value='false',
            description='Launch cylinder spawner for collision experiment',
        ),
        DeclareLaunchArgument(
            'data',
            default_value='false',
            description='Launch session manager and data recorder',
        ),
    ]

    return LaunchDescription(declared_arguments + [OpaqueFunction(function=launch_setup)])
