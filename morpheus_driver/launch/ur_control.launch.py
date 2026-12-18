# ---------------------------------------------------------------------------
# Morpheus2: ROS2 control and feedback for manual teleoperation research
# Copyright (C) 2026 Brian Huo
#
# Based on ur_control.launch.py from Universal_Robots_ROS2_Driver
# Copyright (c) 2021 PickNik, Inc.
# Author: Denis Stogl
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
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    ExecuteProcess,
    GroupAction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import (
    AndSubstitution,
    LaunchConfiguration,
    NotSubstitution,
    PathJoinSubstitution,
)
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.parameter_descriptions import ParameterFile
from launch_ros.substitutions import FindPackagePrefix, FindPackageShare


def launch_setup(context):
    # UR specific arguments
    ur_type = LaunchConfiguration("ur_type")
    robot_ip = LaunchConfiguration("robot_ip")
    # End effector arguments
    ee_type = LaunchConfiguration("ee_type")
    # General arguments
    robot_name = LaunchConfiguration("robot_name")
    controllers_file = LaunchConfiguration("controllers_file")
    description_launchfile = LaunchConfiguration("description_launchfile")
    description_file = LaunchConfiguration("description_file")
    use_mock_hardware = LaunchConfiguration("use_mock_hardware")
    use_sim_time = LaunchConfiguration("use_sim_time")
    use_sim_time_bool = use_sim_time.perform(context).lower() == "true"
    controller_spawner_timeout = LaunchConfiguration("controller_spawner_timeout")
    initial_joint_controller = LaunchConfiguration("initial_joint_controller")
    activate_joint_controller = LaunchConfiguration("activate_joint_controller")
    trajectory_controller = LaunchConfiguration("trajectory_controller")
    launch_rviz = LaunchConfiguration("launch_rviz")
    rviz_config_file = LaunchConfiguration("rviz_config_file")
    headless_mode = LaunchConfiguration("headless_mode")
    launch_dashboard_client = LaunchConfiguration("launch_dashboard_client")
    use_tool_communication = LaunchConfiguration("use_tool_communication")
    tool_device_name = LaunchConfiguration("tool_device_name")
    tool_tcp_port = LaunchConfiguration("tool_tcp_port")
    update_rate_config_file = LaunchConfiguration("update_rate_config_file")
    
    tf_prefix_str = LaunchConfiguration("tf_prefix").perform(context)
    ur_type_str = ur_type.perform(context)
    ee_str = ee_type.perform(context)
    clean_robot_name = robot_name.perform(context).strip('/')
    robot_namespace = [PushRosNamespace(f"/{clean_robot_name}")] if clean_robot_name else []

    driver_share = get_package_share_directory("morpheus_driver")
    controllers_file_str = controllers_file.perform(context).strip()
    if not controllers_file_str:
        ur_ctrl_candidate = os.path.join(driver_share, "config", "ur", ur_type_str, "ur_controllers.yaml")
        controllers_file_str = (
            ur_ctrl_candidate
            if os.path.isfile(ur_ctrl_candidate)
            else os.path.join(driver_share, "config", "ur", "ur5e", "ur_controllers.yaml")
        )

    # ---------------------------------------------------------------------------
    # 1. Controller Manager (ros2_control Node)
    # ---------------------------------------------------------------------------
    control_params = [
        update_rate_config_file,
        {
            "use_sim_time": use_sim_time_bool,
            "hardware_synchronization.expect_blocking_read_write": LaunchConfiguration(
                "blocking_read"
            ),
            "overruns.print_warnings": NotSubstitution(LaunchConfiguration("headless_mode")),
        },
        ParameterFile(controllers_file_str, allow_substs=True),
        # We use the tf_prefix as substitution in there, so that's why we keep it as an
        # argument for this launchfile
    ]
    if ee_str:
        ee_candidate = os.path.join(driver_share, "config", "ur", ur_type_str, f"{ee_str}_controllers.yaml")
        ee_controllers_file = (
            ee_candidate
            if os.path.isfile(ee_candidate)
            else os.path.join(driver_share, "config", "ur", "ur5e", f"{ee_str}_controllers.yaml")
        )
        control_params.append(ParameterFile(ee_controllers_file, allow_substs=True))
    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=control_params,
        output="screen",
        arguments=[
            '--ros-args',
            '-r',
            'motion_control_handle/target_frame:=target_frame',
            '-r',
            'cartesian_motion_controller/target_frame:=target_frame',
            '-r',
            'cartesian_compliance_controller/target_frame:=target_frame',
            '-r',
            'cartesian_force_controller/target_wrench:=target_wrench',
            '-r',
            'cartesian_compliance_controller/target_wrench:=target_wrench',
            '-r',
            'cartesian_force_controller/ft_sensor_wrench:=ft_data',
            '-r',
            'cartesian_compliance_controller/ft_sensor_wrench:=ft_data',
        ]
    )

    # ---------------------------------------------------------------------------
    # 2. UR Driver & Dashboard Client Nodes
    # ---------------------------------------------------------------------------
    dashboard_client_node = IncludeLaunchDescription(
        condition=IfCondition(
            AndSubstitution(launch_dashboard_client, NotSubstitution(use_mock_hardware))
        ),
        launch_description_source=AnyLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("ur_robot_driver"), "launch", "ur_dashboard_client.launch.py"]
            )
        ),
        launch_arguments={
            "robot_ip": robot_ip,
        }.items(),
    )

    robot_state_helper_node = Node(
        package="ur_robot_driver",
        executable="robot_state_helper",
        name="ur_robot_state_helper",
        output="screen",
        condition=UnlessCondition(use_mock_hardware),
        parameters=[
            {"headless_mode": headless_mode},
            {"robot_ip": robot_ip},
        ],
    )

    tool_comm_path = PathJoinSubstitution(
        [
            FindPackagePrefix("ur_client_library"),
            "lib",
            "ur_client_library",
            "tool_communication.py",
        ]
    )

    tool_communication_script = ExecuteProcess(
        name="ur_tool_comm",
        condition=IfCondition(use_tool_communication),
        cmd=[
            tool_comm_path,
            robot_ip,
            "--tcp-port",
            tool_tcp_port,
            "--device-name",
            tool_device_name,
        ],
        output="screen",
    )

    urscript_interface = Node(
        package="ur_robot_driver",
        executable="urscript_interface",
        parameters=[{"robot_ip": robot_ip}],
        output="screen",
        condition=UnlessCondition(use_mock_hardware),
    )

    controller_stopper_node = Node(
        package="ur_robot_driver",
        executable="controller_stopper_node",
        name="controller_stopper",
        output="screen",
        emulate_tty=True,
        condition=UnlessCondition(use_mock_hardware),
        parameters=[
            {"headless_mode": headless_mode},
            {"joint_controller_active": activate_joint_controller},
            {
                "consistent_controllers": [
                    "io_and_status_controller",
                    "force_torque_sensor_broadcaster",
                    "joint_state_broadcaster",
                    "speed_scaling_state_broadcaster",
                    "tcp_pose_broadcaster",
                    "ur_configuration_controller",
                    #"gravity_update_controller",
                ]
            },
        ],
    )

    rviz_node = Node(
        package="rviz2",
        condition=IfCondition(launch_rviz),
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", rviz_config_file],
        parameters=[{"use_sim_time": use_sim_time_bool}],
    )

    trajectory_until_node = Node(
        package="ur_robot_driver",
        condition=UnlessCondition(use_mock_hardware),
        executable="trajectory_until_node",
        name="trajectory_until_node",
        output="screen",
        parameters=[
            {
                "motion_controller": trajectory_controller,
            },
        ],
    )

    # ---------------------------------------------------------------------------
    # 3. Controller Spawners & End-Effector Drivers
    # ---------------------------------------------------------------------------
    def controller_spawner(controllers, active=True):
        inactive_flags = ["--inactive"] if not active else []
        return Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "--controller-manager",
                "controller_manager",
                "--controller-manager-timeout",
                controller_spawner_timeout,
            ]
            + inactive_flags
            + controllers,
        )

    controllers_active = [
        "joint_state_broadcaster",
        "io_and_status_controller",
        "speed_scaling_state_broadcaster",
        "force_torque_sensor_broadcaster",
        "tcp_pose_broadcaster",
        "ur_configuration_controller",
        #"gravity_update_controller",
        "friction_model_controller",
    ]
    controllers_inactive = [
        "scaled_joint_trajectory_controller",
        "joint_trajectory_controller",
        "forward_velocity_controller",
        "forward_position_controller",
        "forward_effort_controller",
        "force_mode_controller",
        "passthrough_trajectory_controller",
        "freedrive_mode_controller",
        "tool_contact_controller",
        #"twist_controller",
        "cartesian_compliance_controller",
        "cartesian_force_controller",
        "cartesian_motion_controller",
    ]
    if activate_joint_controller.perform(context).lower() == "true":
        init_ctrl = initial_joint_controller.perform(context)
        if init_ctrl not in controllers_active:
            controllers_active.append(init_ctrl)
        if init_ctrl in controllers_inactive:
            controllers_inactive.remove(init_ctrl)

    if use_mock_hardware.perform(context).lower() == "true":
        for hw_only_ctrl in (
            "io_and_status_controller",
            "speed_scaling_state_broadcaster",
            "tcp_pose_broadcaster",
            "ur_configuration_controller",
            "friction_model_controller",
        ):
            if hw_only_ctrl in controllers_active:
                controllers_active.remove(hw_only_ctrl)
    
    ee_nodes = []
    if ee_str == "robotiq":
        controllers_active.append("robotiq_activation_controller")
        controllers_active.append("robotiq_gripper_controller")
        robotiq_control = Node(
            package="morpheus_driver",
            executable="robotiq_action_controller.py",
            name="robotiq_action_controller",
            output="screen",
            parameters=[
                {
                    "gripper_command_topic": "gripper_command",
                    "joint_state_topic": "joint_states",
                    "gripper_joint": f"{tf_prefix_str}robotiq_85_left_knuckle_joint",
                    "use_sim_time": use_sim_time_bool,
                },
            ],
        )
        ee_nodes.append(robotiq_control)
    elif ee_str == "onrobot":
        controllers_active.append("onrobot_gripper_controller")
        onrobot_control = Node(
            package="morpheus_driver",
            executable="onrobot_action_controller.py",
            name="onrobot_action_control",
            output="screen",
            parameters=[
                {
                    "gripper_command_topic": "gripper_command",
                    "joint_state_topic": "joint_states",
                    "gripper_joint": f"{tf_prefix_str}finger_width",
                    "use_sim_time": use_sim_time_bool,
                },
            ],
        )
        ee_nodes.append(onrobot_control)

    controller_spawners = [
        controller_spawner(controllers_active),
        controller_spawner(controllers_inactive, active=False),
    ]

    # ---------------------------------------------------------------------------
    # 4. Robot State Publisher & Description
    # ---------------------------------------------------------------------------
    connection_type_val = LaunchConfiguration("connection_type").perform(context)
    gripper_ip_val = LaunchConfiguration("gripper_ip").perform(context).strip()
    gripper_port_val = LaunchConfiguration("gripper_port").perform(context).strip()
    tool_tcp_port_val = LaunchConfiguration("tool_tcp_port").perform(context).strip()

    if not gripper_ip_val:
        gripper_ip_val = "192.168.1.1" if ee_str == "onrobot" else robot_ip.perform(context)
    if not gripper_port_val:
        if ee_str == "onrobot":
            gripper_port_val = "502"
        elif ee_str == "robotiq":
            gripper_port_val = "63352" if tool_tcp_port_val == "54321" else tool_tcp_port_val
        else:
            gripper_port_val = tool_tcp_port_val

    rsp = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(description_launchfile),
        launch_arguments={
            "robot_ip": robot_ip,
            "ur_type": ur_type,
            "ee_type": ee_type,
            "description_file": description_file,
            "tf_prefix": tf_prefix_str,
            "use_mock_hardware": use_mock_hardware,
            "mock_sensor_commands": LaunchConfiguration("mock_sensor_commands"),
            "headless_mode": LaunchConfiguration("headless_mode"),
            "safety_limits": LaunchConfiguration("safety_limits"),
            "safety_pos_margin": LaunchConfiguration("safety_pos_margin"),
            "safety_k_position": LaunchConfiguration("safety_k_position"),
            "use_tool_communication": LaunchConfiguration("use_tool_communication"),
            "tool_parity": LaunchConfiguration("tool_parity"),
            "tool_baud_rate": LaunchConfiguration("tool_baud_rate"),
            "tool_stop_bits": LaunchConfiguration("tool_stop_bits"),
            "tool_rx_idle_chars": LaunchConfiguration("tool_rx_idle_chars"),
            "tool_tx_idle_chars": LaunchConfiguration("tool_tx_idle_chars"),
            "tool_device_name": LaunchConfiguration("tool_device_name"),
            "tool_tcp_port": LaunchConfiguration("tool_tcp_port"),
            "tool_voltage": LaunchConfiguration("tool_voltage"),
            "reverse_ip": LaunchConfiguration("reverse_ip"),
            "script_command_port": LaunchConfiguration("script_command_port"),
            "reverse_port": LaunchConfiguration("reverse_port"),
            "script_sender_port": LaunchConfiguration("script_sender_port"),
            "trajectory_port": LaunchConfiguration("trajectory_port"),
            "connection_type": connection_type_val,
            "ip_address": gripper_ip_val,
            "port": gripper_port_val,
            "use_sim_time": use_sim_time,
        }.items(),
    )

    ee_frame_str = f"{tf_prefix_str}gripper_tcp" if ee_str == "onrobot" else f"{tf_prefix_str}tool0"

    ee_pose_node = Node(
        package="morpheus_driver",
        executable="ee_pose_publisher.py",
        name="ee_pose_publisher",
        output="screen",
        parameters=[
            {
                "world_frame": f"{tf_prefix_str}base_link",
                "ee_frame": ee_frame_str,
                "publish_rate_hz": 50.0,
                "pose_topic": "ee_pose",
                "use_sim_time": use_sim_time_bool,
            }
        ],
    )

    nodes_to_start = robot_namespace + [
        control_node,
        dashboard_client_node,
        robot_state_helper_node,
        tool_communication_script,
        controller_stopper_node,
        urscript_interface,
        rsp,
        rviz_node,
        trajectory_until_node,
        ee_pose_node,
    ] + controller_spawners + ee_nodes

    return [GroupAction(nodes_to_start)]


def generate_launch_description():
    declared_arguments = []
    # UR specific arguments
    declared_arguments.append(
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
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "robot_ip", 
            default_value="192.168.1.102",
            description="IP address by which the robot can be reached."
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "ee_type",
            description="Type/series of end effector.",
            choices=[
                "",
                "robotiq",
                "onrobot",
            ],
            default_value="",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'robot_name',
            default_value=LaunchConfiguration('ur_type'),
            description=(
                'name of the robot (typically equal to `robot_model`, but could be anything).'
            ),
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "safety_limits",
            default_value="true",
            description="Enables the safety limits controller if true.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "safety_pos_margin",
            default_value="0.15",
            description="The margin to lower and upper limits in the safety controller.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "safety_k_position",
            default_value="20",
            description="k-position factor in the safety controller.",
        )
    )
    # General arguments
    declared_arguments.append(
        DeclareLaunchArgument(
            "controllers_file",
            default_value="",
            description="YAML file with the controllers configuration (auto-selects config/ur/<ur_type>/ur_controllers.yaml with ur5e fallback when empty).",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "description_launchfile",
            default_value=PathJoinSubstitution(
                [FindPackageShare("morpheus_driver"), "launch", "ur_rsp.launch.py"]
            ),
            description="Launchfile (absolute path) providing the description. "
            "The launchfile has to start a robot_state_publisher node that "
            "publishes the description topic.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "description_file",
            default_value=PathJoinSubstitution(
                [FindPackageShare("morpheus_driver"), "urdf", "ur_endeffector_control.urdf.xacro"]
            ),
            description="URDF/Xacro file (absolute path) providing the description. ",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "tf_prefix",
            default_value="",
            description="tf_prefix of the joint names, useful for "
            "multi-robot setup. If changed, also joint names in the controllers' configuration "
            "have to be updated.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "use_mock_hardware",
            default_value="false",
            description="Start robot with mock hardware mirroring command to its states.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            description="Use simulation clock if true.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "mock_sensor_commands",
            default_value="false",
            description="Enable mock command interfaces for sensors used for simple simulations. "
            "Used only if 'use_mock_hardware' parameter is true.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "headless_mode",
            default_value="false",
            description="Enable headless mode for robot control",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "controller_spawner_timeout",
            default_value="10",
            description="Timeout used when spawning controllers.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "initial_joint_controller",
            default_value="cartesian_motion_controller",
            choices=[
                "scaled_joint_trajectory_controller",
                "joint_trajectory_controller",
                "forward_velocity_controller",
                "forward_position_controller",
                "freedrive_mode_controller",
                "passthrough_trajectory_controller",
                "cartesian_compliance_controller",
                "cartesian_force_controller",
                "cartesian_motion_controller",
            ],
            description="Initially loaded robot controller.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "activate_joint_controller",
            default_value="true",
            description="Activate loaded joint controller.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "trajectory_controller",
            default_value="scaled_joint_trajectory_controller",
            description="Controller for trajectory execution.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument("launch_rviz", default_value="true", description="Launch RViz?")
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "rviz_config_file",
            default_value=PathJoinSubstitution(
                [FindPackageShare("morpheus_description"), "rviz", "morpheus_ur5e.rviz"]
            ),
            description="RViz config file (absolute path) to use when launching rviz.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "launch_dashboard_client",
            default_value="true",
            description="Launch Dashboard Client?",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "use_tool_communication",
            default_value="false",
            description="Only available for e series!",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "tool_parity",
            default_value="0",
            description="Parity configuration for serial communication. Only effective, if "
            "use_tool_communication is set to True.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "tool_baud_rate",
            default_value="115200",
            description="Baud rate configuration for serial communication. Only effective, if "
            "use_tool_communication is set to True.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "tool_stop_bits",
            default_value="1",
            description="Stop bits configuration for serial communication. Only effective, if "
            "use_tool_communication is set to True.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "tool_rx_idle_chars",
            default_value="1.5",
            description="RX idle chars configuration for serial communication. Only effective, "
            "if use_tool_communication is set to True.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "tool_tx_idle_chars",
            default_value="3.5",
            description="TX idle chars configuration for serial communication. Only effective, "
            "if use_tool_communication is set to True.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "tool_device_name",
            default_value="/tmp/ttyUR",
            description="File descriptor that will be generated for the tool communication device. "
            "The user has be be allowed to write to this location. "
            "Only effective, if use_tool_communication is set to True.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "tool_tcp_port",
            default_value="54321",
            description="Remote port that will be used for bridging the tool's serial device. "
            "Only effective, if use_tool_communication is set to True.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "tool_voltage",
            default_value="0",  # 0 being a conservative value that won't destroy anything
            description="Tool voltage that will be setup.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "reverse_ip",
            default_value="0.0.0.0",
            description="IP that will be used for the robot controller to communicate back to the driver.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "script_command_port",
            default_value="50004",
            description="Port that will be opened to forward URScript commands to the robot.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "reverse_port",
            default_value="50001",
            description="Port that will be opened to send cyclic instructions from the driver to the robot controller.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "script_sender_port",
            default_value="50002",
            description="The driver will offer an interface to query the external_control URScript on this port.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "trajectory_port",
            default_value="50003",
            description="Port that will be opened for trajectory control.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            name="update_rate_config_file",
            default_value=[
                PathJoinSubstitution(
                    [
                        FindPackageShare("ur_robot_driver"),
                        "config",
                    ]
                ),
                "/",
                LaunchConfiguration("ur_type"),
                "_update_rate.yaml",
            ],
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "blocking_read",
            default_value="false",
            description="Block in read() effectively synchronizing the driver with the robot controller.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "connection_type",
            default_value="tcp",
            description="Gripper connection interface type ('tcp' or 'serial').",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "gripper_ip",
            default_value="",
            description="IP address for gripper controller (defaults to 192.168.1.1 for OnRobot Compute Box, or robot_ip otherwise).",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "gripper_port",
            default_value="",
            description="TCP port for gripper controller (defaults to 502 for OnRobot, 63352 for Robotiq, or tool_tcp_port otherwise).",
        )
    )
    return LaunchDescription(declared_arguments + [OpaqueFunction(function=launch_setup)])