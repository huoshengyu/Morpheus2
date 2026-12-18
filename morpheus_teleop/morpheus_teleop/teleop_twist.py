#! /usr/bin/env python3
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


# Standard Library Imports
from collections import deque
from copy import deepcopy
from threading import Lock

# ROS & General Imports
from geometry_msgs.msg import PoseStamped, TwistStamped, WrenchStamped
from morpheus_msgs.action import MoveToNamedTarget
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.task import Future
from rclpy.time import Duration, Time
from sensor_msgs.msg import JointState, Joy
import tf2_ros
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

# Local Imports
try:
    from morpheus_teleop.frame_utils import rearrange_command, transform_command
    from morpheus_teleop.joy_utils import joy_msg_to_dict
    from morpheus_teleop.teleop_base import TeleopBase
    from morpheus_teleop.utils import apply_twist, transform_to_pose
except (ImportError, ModuleNotFoundError):
    from frame_utils import rearrange_command, transform_command
    from joy_utils import joy_msg_to_dict
    from teleop_base import TeleopBase
    from utils import apply_twist, transform_to_pose


class TeleopTwist(TeleopBase):
    """
    Teleoperation class for interpreting joystick inputs as twist commands.

    Receives inputs from controller drivers (ROS2 joy package).
    Converts buttons and axes to twist commands and other motion commands.
    Optionally transforms control frame between world frame and end effector frame.
    Sends outputs to robot drivers (UR, Interbotix) and gripper drivers (Robotiq, Onrobot).
    """

    def __init__(self, node_name='teleop_node'):
        super().__init__(node_name)

        # Set controller type and planning group
        self.controller_type = self.declare_parameter('controller_type', 'gamepad').value
        self.arm_group = self.declare_parameter('arm_group', 'arm').value
        self.get_logger().info(
            f'Started teleop_twist node with controller type: {self.controller_type}'
        )

        # Initialize frame swap variables
        self.frame_id = self.declare_parameter('frame_id', 'base_link').value
        self.end_effector = self.declare_parameter('end_effector', 'tool0').value
        self._already_swapped = False
        self._use_ee_frame = False

        # Initialize trajectory control
        self._move_to_named_target_action_client = ActionClient(
            self, MoveToNamedTarget, 'move_to_named_target'
        )
        self._move_to_named_target_response_future = Future()
        self._move_to_named_target_result_future = Future()
        self._waiting = False
        self._waiting_since = None
        self.named_target_timeout_sec = float(
            self.declare_parameter('named_target_timeout_sec', 60.0).value
        )

        # Listen for robot state
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_stamped = tf2_ros.TransformStamped()

        # Initialize state variables
        self.joy_msg = Joy()
        self.joy_msg_mutex = Lock()
        self.input_dict = {}

        # Initialize command variables
        # [linear_x, linear_y, linear_z, angular_x, angular_y, angular_z]
        self.command = np.zeros(6)
        self.twist_stamped = TwistStamped()
        self.wrench_stamped = WrenchStamped()
        self.pose_stamped = PoseStamped()
        self.gripper_command = JointState()
        self.gripper_command.name = ['gripper_joint']
        self.gripper_command.position = [0.0]  # 1 = closed, 0 = open
        self.gripper_command.velocity = [0.0]  # m/s
        self.gripper_command.effort = [0.0]  # N
        self.gripper_step = float(self.declare_parameter('gripper_step', 0.05).value)
        self._last_gripper_update_time = self.get_clock().now()
        self._last_gripper_pub_time = self.get_clock().now()
        self._last_gripper_pub_pos = None
        self._last_update_time = None

        # Get topics
        self.joy_topic = self.declare_parameter('joy_topic', 'joy').value
        self.twist_topic = self.declare_parameter('twist_topic', 'target_twist').value
        self.wrench_topic = self.declare_parameter('wrench_topic', 'target_wrench').value
        self.pose_topic = self.declare_parameter('pose_topic', 'target_frame').value
        self.gripper_topic = self.declare_parameter('gripper_topic', 'gripper_command').value

        # Initialize joystick subscriber and twist command publishers
        self.joy_sub = self.create_subscription(Joy, self.joy_topic, self._joy_callback, 10)
        self.twist_pub = self.create_publisher(TwistStamped, self.twist_topic, 1)
        self.wrench_pub = self.create_publisher(WrenchStamped, self.wrench_topic, 1)
        self.pose_pub = self.create_publisher(PoseStamped, self.pose_topic, 1)
        self.gripper_pub = self.create_publisher(JointState, self.gripper_topic, 1)

        # Set scaling factor on inputs
        self.linear_scale = 2
        self.angular_scale = 10
        # A constant scaling factor is used for update_pose instead of dynamic dt,
        # since the target pose is calculated each step from the tf transform
        # and not based on the previous target pose
        self.dt = 0.05

        # Set limits on raw inputs and outputs
        self.input_min = 0.05  # Deadzone for joystick inputs
        self.input_max = 1.0
        self.output_max = 10.0

        # Initialize buffer arrays to enable moving average filtering of outputs
        self.twist_filter_size = 5  # Adjust this value for the moving average window size
        self.linear_x_buffer = deque(maxlen=self.twist_filter_size)
        self.linear_y_buffer = deque(maxlen=self.twist_filter_size)
        self.linear_z_buffer = deque(maxlen=self.twist_filter_size)
        self.angular_x_buffer = deque(maxlen=self.twist_filter_size)
        self.angular_y_buffer = deque(maxlen=self.twist_filter_size)
        self.angular_z_buffer = deque(maxlen=self.twist_filter_size)
        self.buffer_list = [
            self.linear_x_buffer,
            self.linear_y_buffer,
            self.linear_z_buffer,
            self.angular_x_buffer,
            self.angular_y_buffer,
            self.angular_z_buffer,
        ]

    def update(self, joy_msg: Joy) -> None:
        try:
            now = self.get_clock().now()
            # Unstick waiting flag if action server hangs or dies after goal acceptance
            if self._waiting and self._waiting_since is not None:
                elapsed_wait = (now - self._waiting_since).nanoseconds * 1e-9
                if elapsed_wait > self.named_target_timeout_sec:
                    self.get_logger().warn(
                        f'Named target action timed out after {elapsed_wait:.1f}s; '
                        'resuming teleop.'
                    )
                    self._waiting = False
                    self._waiting_since = None
            # If waiting on an action to complete, do nothing
            if self._waiting:
                return
            self.update_input_dict(joy_msg)
            self.update_gripper()
            # Keep constant scaling step (self.dt) matching pose/wrench comment above
            # instead of scaling dynamically with joy callback interval.
            # Get the latest transform from the end effector to the base frame
            tf = self.get_transform(
                target_frame=self.frame_id,
                source_frame=self.end_effector,
                time=Time())
            if tf is None:
                self.get_logger().warn(
                    f'TF unavailable ({self.frame_id} -> {self.end_effector}); '
                    'skipping twist/wrench/pose publish.',
                    throttle_duration_sec=5.0,
                )
                self.publish_non_tf_commands()
                return
            self.tf_stamped = tf
            # Update commands
            self.update_frame()
            self.update_buffer_list()
            self.update_command()
            self.update_twist()
            self.update_wrench()
            # A constant scaling factor is used for update_pose instead of dt,
            # since the target pose is calculated each step from the tf transform
            # and not based on the previous target pose
            self.update_pose()
            self.publish()
        except Exception as e:
            self.get_logger().warn(f'Exception in update for teleop_twist: {e}')

    def update_input_dict(self, joy_msg: Joy) -> dict:
        # Convert joy_msg to input_dict
        input_dict = joy_msg_to_dict(
            joy_msg,
            linear_scale=self.linear_scale,
            angular_scale=self.angular_scale,
            input_min=self.input_min,
            input_max=self.input_max,
            output_max=self.output_max,
            logger=self.get_logger(),
            controller_type=self.controller_type)
        rearranged = rearrange_command([
            input_dict['EE_X'],
            input_dict['EE_Y'],
            input_dict['EE_Z'],
            input_dict['EE_ROLL'],
            input_dict['EE_PITCH'],
            input_dict['WAIST'],
        ])
        (
            input_dict['EE_X'],
            input_dict['EE_Y'],
            input_dict['EE_Z'],
            input_dict['EE_ROLL'],
            input_dict['EE_PITCH'],
            input_dict['WAIST'],
        ) = rearranged
        self.input_dict = input_dict
        return input_dict

    def update_frame(self) -> None:
        # Update the control frame based on the current input dictionary
        if self.input_dict['FRAME_SWAP'] == 1 and not self._already_swapped:
            self._use_ee_frame = not self._use_ee_frame
            self._already_swapped = True
            active_frame = self.end_effector if self._use_ee_frame else self.frame_id
            self.get_logger().info(f'Swapping control frame to {active_frame} frame.')
        elif self.input_dict['FRAME_SWAP'] == 0:
            self._already_swapped = False

    def update_buffer_list(self) -> None:
        # Get command based on the input dictionary
        command = [
            self.input_dict['EE_X'],
            self.input_dict['EE_Y'],
            self.input_dict['EE_Z'],
            self.input_dict['EE_ROLL'],
            self.input_dict['EE_PITCH'],
            self.input_dict['WAIST'],
        ]
        if self._use_ee_frame:
            # Transform command from end effector frame to base frame
            command = transform_command(command, self.tf_stamped, logger=self.get_logger())
        # Append inputs on each axis to the respective buffers
        for i, buffer in enumerate(self.buffer_list):
            buffer.append(command[i])

    def update_command(self) -> None:
        # Update the command based on the current buffer values
        self.command = self.get_mean_command()

    def update_twist(self) -> TwistStamped:
        # Assign a new twist command
        twist = TwistStamped()
        twist.header.stamp = self.tf_stamped.header.stamp
        twist.header.frame_id = self.frame_id
        twist.twist.linear.x = self.command[0]
        twist.twist.linear.y = self.command[1]
        twist.twist.linear.z = self.command[2]
        twist.twist.angular.x = self.command[3]
        twist.twist.angular.y = self.command[4]
        twist.twist.angular.z = self.command[5]
        self.twist_stamped = twist
        return self.twist_stamped

    def update_wrench(self) -> WrenchStamped:
        # Update wrench based on twist
        wrench = WrenchStamped()
        wrench.header.stamp = self.tf_stamped.header.stamp
        wrench.header.frame_id = self.frame_id
        wrench.wrench.force.x = self.command[0] * self.dt
        wrench.wrench.force.y = self.command[1] * self.dt
        wrench.wrench.force.z = self.command[2] * self.dt
        wrench.wrench.torque.x = self.command[3] * self.dt
        wrench.wrench.torque.y = self.command[4] * self.dt
        wrench.wrench.torque.z = self.command[5] * self.dt
        self.wrench_stamped = wrench
        return self.wrench_stamped

    def update_pose(self) -> PoseStamped:
        # Update pose based on linear velocity and dt
        pose = PoseStamped()
        pose.header.stamp = self.tf_stamped.header.stamp
        pose.header.frame_id = self.frame_id
        pose.pose = apply_twist(
            self.twist_stamped.twist,
            transform_to_pose(self.tf_stamped.transform),
            dt=self.dt,
        )
        self.pose_stamped = pose
        return self.pose_stamped

    def update_gripper(self) -> None:
        """Update incremental gripper command based on open/close button inputs."""
        now = self.get_clock().now()
        elapsed_s = min(max((now - self._last_gripper_update_time).nanoseconds * 1e-9, 0.0), 0.2)
        self._last_gripper_update_time = now
        dt_scale = (elapsed_s / self.dt) if self.dt > 0.0 and elapsed_s > 0.0 else 1.0

        gripper_command = JointState()
        gripper_command.name = ['gripper_joint']
        # 1 = closed, 0 = open
        raw_delta = self.input_dict['GRIPPER_CLOSE'] - self.input_dict['GRIPPER_OPEN']
        gripper_delta = raw_delta * self.gripper_step * dt_scale
        new_pos = float(np.clip(self.gripper_command.position[0] + gripper_delta, 0.0, 1.0))
        gripper_command.position = [new_pos]
        gripper_command.velocity = [0.05]  # m/s
        gripper_command.effort = [5]  # N
        self.gripper_command = gripper_command

    def _handle_named_targets_and_gripper(self) -> bool:
        """Handle named-target triggers and throttled gripper publishing."""
        home_target = 'Home' if self.arm_group == 'interbotix_arm' else 'home'
        sleep_target = 'Sleep' if self.arm_group == 'interbotix_arm' else 'up'
        if self.input_dict['HOME_POSE'] == 1:
            if self.move_to_named_target(home_target):
                return True
        elif self.input_dict['SLEEP_POSE'] == 1:
            if self.move_to_named_target(sleep_target):
                return True

        now = self.get_clock().now()
        curr_pos = self.gripper_command.position[0]
        pos_changed = (
            self._last_gripper_pub_pos is None or abs(curr_pos - self._last_gripper_pub_pos) > 1e-4
        )
        if pos_changed and (now - self._last_gripper_pub_time).nanoseconds >= 50_000_000:
            self.gripper_pub.publish(self.gripper_command)
            self._last_gripper_pub_pos = curr_pos
            self._last_gripper_pub_time = now
        return False

    def publish_non_tf_commands(self) -> None:
        """Publish named targets and gripper commands when TF is unavailable."""
        if not self._waiting:
            self._handle_named_targets_and_gripper()

    def publish(self) -> None:
        """Publish teleop twist, wrench, pose, gripper, and named-target goals."""
        if self._waiting:
            return
        if self._handle_named_targets_and_gripper():
            return
        self.twist_pub.publish(self.twist_stamped)
        self.wrench_pub.publish(self.wrench_stamped)
        self.pose_pub.publish(self.pose_stamped)

    def get_transform(
        self, target_frame=None, source_frame=None, time=Time(), timeout=Duration(seconds=0)
    ) -> tf2_ros.TransformStamped:
        """Look up a transform from the tf_buffer with error handling."""
        target_frame = target_frame if target_frame is not None else self.frame_id
        source_frame = source_frame if source_frame is not None else self.end_effector
        try:
            tf_stamped = self.tf_buffer.lookup_transform(
                target_frame=target_frame,
                source_frame=source_frame,
                time=time,
                timeout=timeout,
            )
            return tf_stamped
        except (
            tf2_ros.LookupException,
            tf2_ros.ConnectivityException,
            tf2_ros.ExtrapolationException,
        ) as e:
            self.get_logger().debug(f'Exception in lookup_transform for twist_to_pose: {e}')
        except Exception as e:
            self.get_logger().warn(f'Failed lookup_transform for twist_to_pose: {e}')

    def get_mean_command(self) -> np.ndarray:
        # Obtain a moving average from each buffer
        return np.array([np.mean(np.array(buffer)) for buffer in self.buffer_list])

    def move_to_named_target(self, name) -> bool:
        # Check if the action server is ready
        client = self._move_to_named_target_action_client
        if client is None or not client.server_is_ready():
            self.get_logger().info(
                'Move to named target action server is not ready. '
                'Skipping move to named target command.',
                throttle_duration_sec=1.0,
            )
            return False
        self.get_logger().info('Attempting trajectory to position: ' + name)

        # Create goal message to move to named position
        goal_msg = MoveToNamedTarget.Goal()
        goal_msg.target_name = name

        # Send goal to action server and mark waiting immediately to prevent duplicates
        self._waiting = True
        self._waiting_since = self.get_clock().now()
        self._move_to_named_target_response_future = (
            self._move_to_named_target_action_client.send_goal_async(goal_msg)
        )
        self._move_to_named_target_response_future.add_done_callback(
            self._move_to_named_target_response_callback
        )
        return True

    def _move_to_named_target_response_callback(self, future) -> None:
        # Clear wait flag if the action goal is rejected or fails
        try:
            goal_handle = future.result()
        except Exception as e:
            self.get_logger().warn(f'Move to named target goal request failed: {e}')
            self._waiting = False
            self._waiting_since = None
            return
        if not goal_handle.accepted:
            self.get_logger().info('Move to named target rejected')
            self._waiting = False
            self._waiting_since = None
            return
        self.get_logger().info('Move to named target accepted')
        self._waiting = True

        # Empty the buffers to prevent a sudden jump in commands when teleop is resumed
        for _ in range(self.twist_filter_size):
            for buffer in self.buffer_list:
                buffer.append(0)

        # Get the action result future so the result callback can process the result
        self._move_to_named_target_result_future = goal_handle.get_result_async()
        self._move_to_named_target_result_future.add_done_callback(
            self._move_to_named_target_result_callback
        )

    def _move_to_named_target_result_callback(self, future) -> None:
        # Stop waiting and allow controls to resume publishing, regardless of result
        try:
            result = future.result().result
            self.get_logger().info('Move to named target result: {0}'.format(result.error_code))
        except Exception as e:
            self.get_logger().warn(f'Move to named target result error: {e}')
        finally:
            self._waiting = False
            self._waiting_since = None

    def _joy_callback(self, msg) -> None:
        # Retrieve joy_msg and store a safe copy
        with self.joy_msg_mutex:
            self.joy_msg = deepcopy(msg)
            joy_copy = self.joy_msg
        # Process and publish
        self.update(joy_copy)


def main(args=None):
    teleop_twist = None
    try:
        rclpy.init(args=args)

        teleop_twist = TeleopTwist()
        # Ensure tf_buffer.lookup_transform() works before control loop begins
        rclpy.spin_once(teleop_twist, timeout_sec=0.1)
        rclpy.spin(teleop_twist)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if teleop_twist is not None:
            teleop_twist.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
