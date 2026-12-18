#!/usr/bin/env python3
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

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener


class EEPosePublisher(Node):
    """
    Publishes the resolved End-Effector Cartesian pose from the TF tree.
    Makes the current end-effector pose available system-wide as a standard PoseStamped topic.
    """
    def __init__(self):
        super().__init__('ee_pose_publisher')

        self.declare_parameter('world_frame', 'base_link')
        self.declare_parameter('ee_frame', 'tool0')
        self.declare_parameter('publish_rate_hz', 50.0)
        self.declare_parameter('pose_topic', 'ee_pose')

        self.world_frame = self.get_parameter('world_frame').value
        self.ee_frame = self.get_parameter('ee_frame').value
        publish_rate_hz = self.get_parameter('publish_rate_hz').value
        pose_topic = self.get_parameter('pose_topic').value

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.pose_pub = self.create_publisher(PoseStamped, pose_topic, 10)

        timer_period = 1.0 / max(publish_rate_hz, 1.0)
        self.timer = self.create_timer(timer_period, self.publish_pose)

        self.get_logger().info(
            f"ee_pose_publisher started: {self.world_frame} -> {self.ee_frame} "
            f"@ {publish_rate_hz:.1f}Hz -> topic: '{pose_topic}'"
        )

    def publish_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform(
                self.world_frame, self.ee_frame, Time()
            )
            trans = tf.transform.translation
            rot = tf.transform.rotation

            msg = PoseStamped()
            if tf.header.stamp.sec > 0 or tf.header.stamp.nanosec > 0:
                msg.header.stamp = tf.header.stamp
            else:
                msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self.world_frame
            msg.pose.position.x = trans.x
            msg.pose.position.y = trans.y
            msg.pose.position.z = trans.z
            msg.pose.orientation.x = rot.x
            msg.pose.orientation.y = rot.y
            msg.pose.orientation.z = rot.z
            msg.pose.orientation.w = rot.w

            self.pose_pub.publish(msg)
        except TransformException as exc:
            self.get_logger().debug(
                f"TF lookup {self.world_frame} -> {self.ee_frame} pending: {exc}",
                throttle_duration_sec=5.0,
            )


def main(args=None):
    rclpy.init(args=args)
    node = EEPosePublisher()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
