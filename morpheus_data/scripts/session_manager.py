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

import datetime
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String, Bool


class SessionManager(Node):
    """
    ROS2 Experimental Session Manager
    Publishes session identifiers and recording trigger topics for data logging.
    """
    def __init__(self, node_name='session_manager'):
        super().__init__(node_name)

        self.declare_parameter('subject_id', 'subject_01')
        self.declare_parameter('task_name', 'teleoperation')
        self.declare_parameter('trial', 1)
        self.declare_parameter('auto_start', True)
        self.declare_parameter('basename_topic', 'session/basename')
        self.declare_parameter('recording_topic', 'session/recording')

        self.subject_id = self.get_parameter('subject_id').value
        self.task_name = self.get_parameter('task_name').value
        self.trial = self.get_parameter('trial').value
        self.auto_start = self.get_parameter('auto_start').value
        basename_topic = self.get_parameter('basename_topic').value
        recording_topic = self.get_parameter('recording_topic').value

        # Publishers (relative topics resolve within node namespace by default)
        latched_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.basename_pub = self.create_publisher(String, basename_topic, 10)
        self.recording_pub = self.create_publisher(Bool, recording_topic, latched_qos)

        # Periodic status publication (1 Hz for basename; auto_start published once)
        self.timer = self.create_timer(1.0, self.publish_status)
        self.timestamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        self._initial_recording_sent = False

        self.get_logger().info(
            f"SessionManager initialized: ID={self.subject_id}, Date={self.timestamp}, Task={self.task_name}, Trial={self.trial}"
        )

    def get_basename(self) -> str:
        ns = self.get_namespace().strip('/').replace('/', '_')
        prefix = f"{ns}_" if ns else ""
        return f"{prefix}{self.subject_id}_{self.timestamp}_{self.task_name}_trial{self.trial}"

    def publish_status(self):
        basename_msg = String()
        basename_msg.data = self.get_basename()
        self.basename_pub.publish(basename_msg)

        if not self._initial_recording_sent:
            rec_msg = Bool()
            rec_msg.data = self.auto_start
            self.recording_pub.publish(rec_msg)
            self._initial_recording_sent = True


def main(args=None):
    rclpy.init(args=args)
    node = SessionManager()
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
