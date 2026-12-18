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
from pathlib import Path
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder


def load_yaml(package_name, file_path):
    """Safely load a YAML configuration file from a ROS package."""
    try:
        package_path = get_package_share_directory(package_name)
        absolute_file_path = os.path.join(package_path, file_path)
        with open(absolute_file_path) as file:
            return yaml.safe_load(file)
    except OSError:
        return None


def declare_arguments():
    declared_arguments = [
        DeclareLaunchArgument(
            "launch_rviz",
            default_value="false",
            description="Launch RViz visualization?",
        ),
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
            "tf_prefix",
            default_value="",
            description="tf_prefix of the UR arm and end-effector links.",
        ),
        DeclareLaunchArgument(
            "use_mock_hardware",
            default_value="false",
            description="Select joint_trajectory_controller as default when using mock hardware.",
        ),
        DeclareLaunchArgument(
            "use_gazebo",
            default_value="false",
            description="Select joint_trajectory_controller as default in Gazebo.",
        ),
        DeclareLaunchArgument(
            "trajectory_controller",
            default_value="",
            description="Optional override for default MoveIt trajectory controller.",
        ),
        DeclareLaunchArgument(
            'robot_name',
            default_value=LaunchConfiguration('ur_type'),
            description='Name / namespace of the robot',
        ),
        DeclareLaunchArgument(
            "warehouse_sqlite_path",
            default_value=os.path.expanduser("~/.ros/warehouse_ros.sqlite"),
            description="Path where the warehouse database should be stored",
        ),
        DeclareLaunchArgument(
            "launch_servo",
            default_value="false",
            description="Launch MoveIt Servo?",
        ),
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="true",
            description="Using or not time from simulation",
        ),
        DeclareLaunchArgument(
            "publish_robot_description_semantic",
            default_value="true",
            description="MoveGroup publishes robot description semantic",
        ),
    ]
    return declared_arguments


def launch_setup(context):
    launch_rviz = LaunchConfiguration("launch_rviz").perform(context).lower() == "true"
    ur_type = LaunchConfiguration("ur_type")
    ur_type_str = ur_type.perform(context)
    ee_type = LaunchConfiguration("ee_type")
    ee_str = ee_type.perform(context)
    tf_prefix_str = LaunchConfiguration("tf_prefix").perform(context)
    robot_name = LaunchConfiguration("robot_name")
    warehouse_sqlite_path = LaunchConfiguration("warehouse_sqlite_path").perform(context)
    launch_servo = LaunchConfiguration("launch_servo").perform(context).lower() == "true"
    use_sim_time = LaunchConfiguration("use_sim_time")
    publish_robot_description_semantic = LaunchConfiguration("publish_robot_description_semantic")
    use_mock_or_gz = (
        LaunchConfiguration("use_mock_hardware").perform(context).lower() == "true"
        or LaunchConfiguration("use_gazebo").perform(context).lower() == "true"
    )

    moveit_share = Path(get_package_share_directory("morpheus_moveit"))
    cfg_dir = "ur5e"
    if (moveit_share / "config" / ur_type_str / "kinematics.yaml").is_file():
        cfg_dir = ur_type_str
    elif ur_type_str != "ur5e":
        print(
            f"[ur_moveit] No config directory for '{ur_type_str}'; "
            "falling back to 'ur5e' MoveIt configs."
        )

    # 1. Build MoveIt Configurations
    moveit_config_builder = (
        MoveItConfigsBuilder(robot_name="ur", package_name="morpheus_moveit")
    )
    srdf_file = get_package_share_directory("morpheus_description") / Path("srdf") / Path("scenes") / "ur.srdf.xacro"
    if ee_str:
        srdf_file = get_package_share_directory("morpheus_description") / Path("srdf") / Path("scenes") / Path("ur_" + ee_str + ".srdf.xacro")
    moveit_config_builder.robot_description_semantic(srdf_file, {"name": ur_type, "prefix": tf_prefix_str})
    moveit_config_builder.robot_description_kinematics(Path("config") / cfg_dir / "kinematics.yaml")
    moveit_config_builder.joint_limits(Path("config") / cfg_dir / "joint_limits.yaml")
    moveit_config_builder.pilz_cartesian_limits(Path("config") / cfg_dir / "pilz_cartesian_limits.yaml")
    moveit_config_builder.trajectory_execution(Path("config") / cfg_dir / "moveit_controllers.yaml")
    moveit_config_builder.sensors_3d(Path("config") / cfg_dir / "sensors_3d.yaml")

    moveit_config = moveit_config_builder.to_moveit_configs()

    # MoveItConfigsBuilder only scans config/ (not config/<cfg_dir>/), so load
    # planning pipelines explicitly when stored under config/<cfg_dir>/.
    pipeline_names = []
    planning_pipelines_override = {}
    for pname in ("ompl", "chomp", "pilz_industrial_motion_planner"):
        pdata = load_yaml("morpheus_moveit", f"config/{cfg_dir}/{pname}_planning.yaml")
        if isinstance(pdata, dict):
            pipeline_names.append(pname)
            if pname == "ompl" and "planner_configs" not in pdata:
                try:
                    import moveit_configs_utils
                    ompl_defaults = Path(moveit_configs_utils.__file__).parent / "default_configs" / "ompl_defaults.yaml"
                    if ompl_defaults.is_file():
                        with open(ompl_defaults, "r") as f:
                            pdata.update(yaml.safe_load(f) or {})
                except Exception as exc:
                    print(f"[ur_moveit] Failed to load ompl_defaults.yaml: {exc}")
            planning_pipelines_override[pname] = pdata
    if pipeline_names:
        planning_pipelines_override["planning_pipelines"] = pipeline_names
        planning_pipelines_override["default_planning_pipeline"] = (
            "ompl" if "ompl" in pipeline_names else pipeline_names[0]
        )

    joint_limits_override = {}
    if tf_prefix_str and isinstance(moveit_config.joint_limits, dict):
        planning_dict = dict(moveit_config.joint_limits.get("robot_description_planning", {}))
        orig_limits = planning_dict.get("joint_limits", {})
        if isinstance(orig_limits, dict):
            planning_dict["joint_limits"] = {
                (k if k.startswith(tf_prefix_str) else f"{tf_prefix_str}{k}"): v
                for k, v in orig_limits.items()
            }
            joint_limits_override = {"robot_description_planning": planning_dict}

    controllers_yaml = load_yaml("morpheus_moveit", f"config/{cfg_dir}/moveit_controllers.yaml") or {}
    mgr_cfg = dict(controllers_yaml.get("moveit_simple_controller_manager", {}))
    ctrl_names = list(mgr_cfg.get("controller_names", ["scaled_joint_trajectory_controller", "joint_trajectory_controller"]))
    traj_ctrl_override = LaunchConfiguration("trajectory_controller").perform(context).strip()
    default_traj_ctrl = traj_ctrl_override or (
        "joint_trajectory_controller" if use_mock_or_gz else "scaled_joint_trajectory_controller"
    )
    for arm_ctrl in ("scaled_joint_trajectory_controller", "joint_trajectory_controller"):
        if arm_ctrl in mgr_cfg:
            mgr_cfg[arm_ctrl] = dict(mgr_cfg[arm_ctrl])
            mgr_cfg[arm_ctrl]["joints"] = [f"{tf_prefix_str}{j}" for j in mgr_cfg[arm_ctrl]["joints"]]
            mgr_cfg[arm_ctrl]["default"] = arm_ctrl == default_traj_ctrl
    if ee_str == "robotiq":
        ctrl_names.append("robotiq_gripper_controller")
        mgr_cfg["robotiq_gripper_controller"] = {
            "action_ns": "gripper_cmd",
            "type": "ParallelGripperCommand",
            "default": True,
            "joints": [f"{tf_prefix_str}robotiq_85_left_knuckle_joint"],
        }
    elif ee_str == "onrobot":
        ctrl_names.append("onrobot_gripper_controller")
        mgr_cfg["onrobot_gripper_controller"] = {
            "action_ns": "gripper_cmd",
            "type": "ParallelGripperCommand",
            "default": True,
            "joints": [f"{tf_prefix_str}finger_width"],
        }
    mgr_cfg["controller_names"] = ctrl_names
    dynamic_controller_override = {
        "moveit_simple_controller_manager": mgr_cfg,
        "moveit_controller_manager": "moveit_simple_controller_manager/MoveItSimpleControllerManager",
    }

    warehouse_ros_config = {
        "warehouse_plugin": "warehouse_ros_sqlite::DatabaseConnection",
        "warehouse_host": warehouse_sqlite_path,
    }

    clean_robot_name = robot_name.perform(context).strip('/')
    base_ns = context.launch_configurations.get("ros_namespace", "").strip('/')
    node_ns = clean_robot_name if (clean_robot_name and clean_robot_name != base_ns) else None

    # 2. Synchronize on robot description publication
    wait_robot_description = Node(
        namespace=node_ns,
        package="ur_robot_driver",
        executable="wait_for_robot_description",
        output="screen",
    )

    # 3. MoveGroup Node
    move_group_node = Node(
        namespace=node_ns,
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            planning_pipelines_override,
            joint_limits_override,
            dynamic_controller_override,
            warehouse_ros_config,
            {
                "use_sim_time": use_sim_time.perform(context).lower() == "true",
                "publish_robot_description_semantic": publish_robot_description_semantic.perform(context).lower() == "true",
            },
        ],
    )

    # 4. MoveIt Servo Node (optional)
    servo_yaml = load_yaml("morpheus_moveit", f"config/{cfg_dir}/ur_servo.yaml")
    if servo_yaml is None:
        servo_yaml = load_yaml("ur_moveit_config", "config/ur_servo.yaml")
    if isinstance(servo_yaml, dict):
        servo_yaml = dict(servo_yaml)
        servo_yaml["move_group_name"] = "arm" if ee_str else "ur_manipulator"
        servo_yaml["use_gazebo"] = use_sim_time.perform(context).lower() == "true"
        servo_yaml["planning_frame"] = f"{tf_prefix_str}base_link"
        ee_link = f"{tf_prefix_str}gripper_tcp" if ee_str == "onrobot" else f"{tf_prefix_str}tool0"
        servo_yaml["ee_frame"] = ee_link
        servo_yaml["robot_link_command_frame"] = ee_link
    servo_params = {"moveit_servo": servo_yaml}
    servo_node = Node(
        namespace=node_ns,
        package="moveit_servo",
        executable="servo_node",
        parameters=[
            moveit_config.to_dict(),
            planning_pipelines_override,
            joint_limits_override,
            servo_params,
            {
                "use_sim_time": use_sim_time.perform(context).lower() == "true",
            },
        ],
        output="screen",
    )

    # 5. MoveIt RViz Node (optional)
    rviz_config_file = PathJoinSubstitution(
        [FindPackageShare("morpheus_description"), "rviz", "morpheus_ur5e.rviz"]
    )
    rviz_node = Node(
        namespace=node_ns,
        package="rviz2",
        executable="rviz2",
        name="rviz2_moveit",
        output="log",
        arguments=["-d", rviz_config_file],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            planning_pipelines_override or moveit_config.planning_pipelines,
            joint_limits_override or moveit_config.joint_limits,
            warehouse_ros_config,
            {
                "use_sim_time": use_sim_time.perform(context).lower() == "true",
            },
        ],
    )

    on_exit_actions = [move_group_node]
    if launch_rviz:
        on_exit_actions.append(rviz_node)
    if launch_servo:
        on_exit_actions.append(servo_node)

    # MoveGroup, RViz, and Servo are started after robot description is published
    wait_event_handler = RegisterEventHandler(
        OnProcessExit(
            target_action=wait_robot_description,
            on_exit=on_exit_actions,
        )
    )

    return [
        wait_robot_description,
        wait_event_handler,
    ]


def generate_launch_description():
    ld = LaunchDescription(declare_arguments())
    ld.add_action(OpaqueFunction(function=launch_setup))
    return ld
