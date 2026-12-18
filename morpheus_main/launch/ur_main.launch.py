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
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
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
    ur_type = LaunchConfiguration("ur_type")
    robot_ip = LaunchConfiguration("robot_ip")
    use_mock_hardware = LaunchConfiguration("use_mock_hardware")
    use_sim_time = LaunchConfiguration("use_sim_time")

    # End effector arguments
    ee_type = LaunchConfiguration("ee_type")
    connection_type = LaunchConfiguration("connection_type")
    gripper_ip = LaunchConfiguration("gripper_ip")
    gripper_port = LaunchConfiguration("gripper_port")
    tool_tcp_port = LaunchConfiguration("tool_tcp_port")

    # Control arguments
    controller = LaunchConfiguration("controller").perform(context)
    frame_id = LaunchConfiguration("frame_id").perform(context)
    factr_config = LaunchConfiguration("factr_config").perform(context)
    use_mock_leader_arg = LaunchConfiguration("use_mock_leader").perform(context).strip().lower()
    sim_leader_gui = LaunchConfiguration("sim_leader_gui").perform(context).lower() == "true"

    # MoveIt & Collision arguments
    collision = LaunchConfiguration("collision").perform(context)
    collision_haptics = LaunchConfiguration("collision_haptics").perform(context).lower() == "true"
    haptics_protocol = LaunchConfiguration("haptics_protocol")
    silent_on_axial = LaunchConfiguration("silent_on_axial")
    launch_rviz = LaunchConfiguration("launch_rviz").perform(context)

    # Experiment & Recording arguments
    spawner = LaunchConfiguration("spawner").perform(context).lower() == "true"
    data = LaunchConfiguration("data").perform(context).lower() == "true"
    ur_type_str = ur_type.perform(context)

    # Determine arm and gripper group names
    ee_str = ee_type.perform(context)
    arm_group = "arm" if ee_str else "ur_manipulator"
    gripper_group = "gripper"
    robot_name = LaunchConfiguration("robot_name")
    tf_prefix = LaunchConfiguration("tf_prefix")
    tf_prefix_str = tf_prefix.perform(context)
    if frame_id == "base_link" and tf_prefix_str:
        frame_id = f"{tf_prefix_str}base_link"
    end_effector_link = "gripper_tcp" if ee_str == "onrobot" else "tool0"
    end_effector = f"{tf_prefix_str}{end_effector_link}" if tf_prefix_str else end_effector_link
    initial_joint_controller = (
        "forward_position_controller"
        if controller in ["leader_follower", "factr"]
        else "cartesian_motion_controller"
    )
    traj_ctrl_default = (
        "joint_trajectory_controller"
        if use_mock_hardware.perform(context).lower() == "true"
        else "scaled_joint_trajectory_controller"
    )
    traj_ctrl_arg = LaunchConfiguration("trajectory_controller").perform(context).strip()
    traj_ctrl_name = traj_ctrl_arg if traj_ctrl_arg else traj_ctrl_default

    # 1. Driver & Hardware Control
    ur_control_node = IncludeLaunchDescription(
        launch_description_source=PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("morpheus_driver"), "launch", "ur_control.launch.py"]
            )
        ),
        launch_arguments={
            "ur_type": ur_type,
            "robot_ip": robot_ip,
            "robot_name": robot_name,
            "tf_prefix": tf_prefix,
            "ee_type": ee_type,
            "initial_joint_controller": initial_joint_controller,
            "trajectory_controller": traj_ctrl_name,
            "use_mock_hardware": use_mock_hardware,
            "use_sim_time": use_sim_time,
            "launch_rviz": launch_rviz,
            "connection_type": connection_type,
            "gripper_ip": gripper_ip,
            "gripper_port": gripper_port,
            "tool_tcp_port": tool_tcp_port,
        }.items(),
    )

    control_nodes = []

    # 2. Teleoperation Controller
    if controller == "gamepad":
        control_nodes.append(
            IncludeLaunchDescription(
                launch_description_source=PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [FindPackageShare("morpheus_teleop"), "launch", "gamepad_twist.launch.py"]
                    )
                ),
                launch_arguments={
                    "controller_type": "gamepad",
                    "use_sim_time": use_sim_time,
                    "arm_group": arm_group,
                    "frame_id": frame_id,
                    "end_effector": end_effector,
                }.items(),
            )
        )
    elif controller == "ps4":
        control_nodes.append(
            IncludeLaunchDescription(
                launch_description_source=PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [FindPackageShare("morpheus_teleop"), "launch", "gamepad_twist.launch.py"]
                    )
                ),
                launch_arguments={
                    "controller_type": "ps4",
                    "use_sim_time": use_sim_time,
                    "arm_group": arm_group,
                    "frame_id": frame_id,
                    "end_effector": end_effector,
                }.items(),
            )
        )
    elif controller in ["xbox", "xbox360"]:
        control_nodes.append(
            IncludeLaunchDescription(
                launch_description_source=PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [FindPackageShare("morpheus_teleop"), "launch", "xbox360_twist.launch.py"]
                    )
                ),
                launch_arguments={
                    "use_sim_time": use_sim_time,
                    "arm_group": arm_group,
                    "frame_id": frame_id,
                    "end_effector": end_effector,
                }.items(),
            )
        )
    elif controller == "keyboard":
        control_nodes.append(
            IncludeLaunchDescription(
                launch_description_source=PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [FindPackageShare("morpheus_teleop"), "launch", "key_gamepad_twist.launch.py"]
                    )
                ),
                launch_arguments={
                    "use_sim_time": use_sim_time,
                    "arm_group": arm_group,
                    "frame_id": frame_id,
                    "end_effector": end_effector,
                }.items(),
            )
        )
    elif controller in ["leader_follower", "factr"]:
        follower_mock_hw = use_mock_hardware.perform(context).lower() == "true"
        mock_leader = (
            use_mock_leader_arg == "true"
            if use_mock_leader_arg in ["true", "false"]
            else follower_mock_hw
        )
        factr_node = Node(
            package="factr_teleop",
            executable="factr_teleop_ur_ros",
            name="factr_teleop_ur_ros",
            output="screen",
            parameters=[
                {"use_mock_hardware": mock_leader},
                {"config_file": factr_config},
                {"use_sim_time": use_sim_time.perform(context).lower() == "true"},
            ],
        )
        control_nodes.append(factr_node)
        if mock_leader and sim_leader_gui:
            sim_leader_gui_node = Node(
                package="joint_state_publisher_gui",
                executable="joint_state_publisher_gui",
                name="factr_sim_leader_gui",
                output="screen",
                remappings=[("joint_states", "leader/joint_states")],
            )
            control_nodes.append(sim_leader_gui_node)

    # 3. MoveIt & Collision Avoidance Pipeline
    if collision.lower() == "true":
        moveit_node = IncludeLaunchDescription(
            launch_description_source=PythonLaunchDescriptionSource(
                PathJoinSubstitution(
                    [FindPackageShare("morpheus_moveit"), "launch", "ur_moveit.launch.py"]
                )
            ),
            launch_arguments={
                "ur_type": ur_type,
                "robot_ip": robot_ip,
                "robot_name": robot_name,
                "tf_prefix": tf_prefix,
                "ee_type": ee_type,
                "trajectory_controller": traj_ctrl_name,
                "use_mock_hardware": use_mock_hardware,
                "launch_rviz": "false",
                "use_sim_time": use_sim_time,
            }.items(),
        )
        collision_node = IncludeLaunchDescription(
            launch_description_source=PythonLaunchDescriptionSource(
                PathJoinSubstitution(
                    [FindPackageShare("morpheus_collision"), "launch", "collision.launch.py"]
                )
            ),
            launch_arguments={
                "arm_group": arm_group,
                "gripper_group": gripper_group,
                "planning_scene_topic": "monitored_planning_scene",
                "use_sim_time": use_sim_time,
            }.items(),
        )
        named_target_node = Node(
            package="morpheus_trajectory",
            executable="move_to_named_target_action_server",
            name="move_to_named_target_action_server",
            output="screen",
            parameters=[
                {
                    "arm_group": arm_group,
                    "gripper_group": gripper_group,
                    "trajectory_controller": traj_ctrl_name,
                    "use_sim_time": use_sim_time.perform(context).lower() == "true",
                }
            ],
        )
        control_nodes.append(moveit_node)
        control_nodes.append(collision_node)
        control_nodes.append(named_target_node)

    # 4. Spawner (Experiment objects)
    if spawner:
        spawner_node = IncludeLaunchDescription(
            launch_description_source=PythonLaunchDescriptionSource(
                PathJoinSubstitution(
                    [FindPackageShare("morpheus_spawner"), "launch", "spawner.launch.py"]
                )
            ),
            launch_arguments={
                "arm_group": arm_group,
                "use_sim_time": use_sim_time,
            }.items(),
        )
        control_nodes.append(spawner_node)

    # 5. Haptic Feedback (if requested)
    if collision_haptics:
        haptics_proto_str = haptics_protocol.perform(context).strip().lower()
        haptics_contact_topic = (
            "collision/relative/contact"
            if haptics_proto_str in ("band", "vibro_band")
            else "collision/yaw/contact"
        )
        haptics_node = IncludeLaunchDescription(
            launch_description_source=PythonLaunchDescriptionSource(
                PathJoinSubstitution(
                    [FindPackageShare("morpheus_haptics"), "launch", "collision_send.launch.py"]
                )
            ),
            launch_arguments={
                "mock_mode": "true" if use_mock_hardware.perform(context).lower() == "true" else "false",
                "arm_type": ur_type,
                "protocol": haptics_protocol,
                "silent_on_axial": silent_on_axial,
                "contact_topic": haptics_contact_topic,
                "joint_state_topic": "joint_states",
                "use_sim_time": use_sim_time,
            }.items(),
        )
        control_nodes.append(haptics_node)

    nodes_to_start = [ur_control_node]
    if control_nodes:
        nodes_to_start.append(
            GroupAction([
                PushRosNamespace(robot_name),
                *control_nodes,
            ])
        )

    # 6. Data Recording (if requested)
    if data:
        data_node = IncludeLaunchDescription(
            launch_description_source=PythonLaunchDescriptionSource(
                PathJoinSubstitution(
                    [FindPackageShare("morpheus_data"), "launch", "data.launch.py"]
                )
            ),
            launch_arguments={
                "namespace": robot_name,
                "recorded_topics": "['joint_states', 'joy', 'collision/torques', 'ee_pose']",
                "use_sim_time": use_sim_time,
            }.items(),
        )
        nodes_to_start.append(data_node)

    return nodes_to_start


def generate_launch_description():
    declared_arguments = [
        # Robot arguments
        DeclareLaunchArgument(
            "ur_type",
            description="Type/series of used UR robot.",
            choices=[
                "ur3",
                "ur5",
                "ur10",
                "ur3e",
                "ur5e",
                "ur7e",
                "ur10e",
                "ur12e",
                "ur16e",
                "ur8long",
                "ur15",
                "ur18",
                "ur20",
                "ur30",
            ],
            default_value="ur5e",
        ),
        DeclareLaunchArgument(
            "robot_ip",
            default_value="192.168.1.102",
            description="IP address by which the robot can be reached.",
        ),
        DeclareLaunchArgument(
            "use_mock_hardware",
            default_value="false",
            description="Start follower robot with mock hardware mirroring command to its states.",
        ),
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            description="Use simulation clock if true.",
        ),
        # End effector arguments
        DeclareLaunchArgument(
            "ee_type",
            description="Type/series of end effector.",
            choices=[
                "",
                "robotiq",
                "onrobot",
            ],
            default_value="",
        ),
        DeclareLaunchArgument(
            "connection_type",
            default_value="tcp",
            description="Gripper connection interface type ('tcp' or 'serial').",
        ),
        DeclareLaunchArgument(
            "gripper_ip",
            default_value="",
            description="Optional override IP for TCP gripper (defaults to 192.168.1.1 for onrobot).",
        ),
        DeclareLaunchArgument(
            "gripper_port",
            default_value="",
            description="Optional override TCP port for gripper (defaults to 502 for onrobot, 63352 for robotiq).",
        ),
        DeclareLaunchArgument(
            "tool_tcp_port",
            default_value="54321",
            description="UR tool communication TCP port.",
        ),
        # Control arguments
        DeclareLaunchArgument(
            "controller",
            description="Type of control device.",
            choices=[
                "",
                "none",
                "gamepad",
                "ps4",
                "xbox",
                "xbox360",
                "keyboard",
                "leader_follower",
                "factr",
            ],
            default_value="gamepad",
        ),
        DeclareLaunchArgument(
            "robot_name",
            default_value=LaunchConfiguration("ur_type"),
            description="Namespace / name of the UR robot.",
        ),
        DeclareLaunchArgument(
            "tf_prefix",
            default_value="",
            description="tf_prefix for UR joints and links.",
        ),
        DeclareLaunchArgument(
            "trajectory_controller",
            default_value="",
            description="Trajectory controller override for UR MoveIt named-target actions.",
        ),
        DeclareLaunchArgument(
            "frame_id",
            description="Reference frame for control commands.",
            default_value="base_link",
        ),
        DeclareLaunchArgument(
            "use_mock_leader",
            default_value="",
            choices=["", "true", "false"],
            description="Use mock hardware for the FACTR leader arm ('true', 'false', or '' to match use_mock_hardware).",
        ),
        DeclareLaunchArgument(
            "factr_config",
            default_value="ur5e.yaml",
            description="FACTR YAML configuration file under factr_teleop/configs.",
        ),
        DeclareLaunchArgument(
            "sim_leader_gui",
            description="Launch joint_state_publisher_gui for interactive simulated FACTR leader control when the leader uses mock hardware.",
            default_value="false",
        ),
        # MoveIt & Collision arguments
        DeclareLaunchArgument(
            "collision",
            description="Whether or not to use collision detection.",
            default_value="false",
        ),
        DeclareLaunchArgument(
            "collision_haptics",
            description="Whether to activate serial haptic feedback on collisions.",
            default_value="false",
        ),
        DeclareLaunchArgument(
            "haptics_protocol",
            default_value="sleeve",
            choices=["sleeve", "band", "vibro_band"],
            description="Haptic feedback serial protocol ('sleeve' or 'band'/'vibro_band').",
        ),
        DeclareLaunchArgument(
            "silent_on_axial",
            default_value="false",
            description="Stay silent on purely axial (+/-X) contact when using band haptics.",
        ),
        DeclareLaunchArgument(
            "launch_rviz",
            description="Whether to launch RViz visualization.",
            default_value="true",
        ),
        # Experiment & Logging arguments
        DeclareLaunchArgument(
            "spawner",
            description="Whether to launch MoveIt collision object spawner.",
            default_value="false",
        ),
        DeclareLaunchArgument(
            "data",
            description="Whether to launch morpheus_data recorder.",
            default_value="false",
        ),
    ]

    return LaunchDescription(declared_arguments + [OpaqueFunction(function=launch_setup)])
