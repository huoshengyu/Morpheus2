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
from sensor_msgs.msg import JointState
from rclpy.executors import ExternalShutdownException
import time
from gello.robots.robotiq_gripper import RobotiqGripper


class RobotiqSocketController(Node, RobotiqGripper):
    """Controls a Robotiq gripper using gello's Robotiq Gripper interface"""
    
    def __init__(self, node_name: str = 'robotiq_socket_controller'):
        """Constructor."""
        Node.__init__(self, node_name)
        RobotiqGripper.__init__(self)
        
        # Declare parameters
        self._declare_parameters()
        
        # Create subscriptions for gripper commands and joint states
        self.create_subscription(JointState, self.get_parameter('gripper_command_topic').value, self._gripper_command_callback, 10)
    
    def _declare_parameters(self) -> None:
        """Helper to allow child classes to easily change parameter defaults."""
        # Parameters for socket connection
        self.declare_parameter('robot_ip', '192.168.1.102')
        self.declare_parameter('robot_port', 63352)

        # Parameters for gripper limits
        self.declare_parameter('open_position', 0.0)            # Defined by gripper hardware interface
        self.declare_parameter('closed_position', 1.0)          # Defined by gripper hardware interface
        self.declare_parameter('max_velocity', 0.150)           # Defined by gripper hardware interface
        self.declare_parameter('max_effort', 40.0)              # Defined by gripper hardware interface
        
        # Parameters for gripper control
        self.declare_parameter('gripper_command_topic', 'gripper_command')
        self.declare_parameter('joint_state_topic', 'joint_states')
        self.declare_parameter('gripper_joint', 'gripper_joint')
    
    def _gripper_command_callback(self, msg: JointState) -> None:
        """Handle incoming gripper command messages."""
        try:
            if len(msg.position) == 0:
                return
            pos = msg.position[0]
            vel = msg.velocity[0] if len(msg.velocity) > 0 else self.get_parameter('max_velocity').value
            eff = msg.effort[0] if len(msg.effort) > 0 else self.get_parameter('max_effort').value
            self.get_logger().debug(
                f'Received gripper command: position={pos:.3f}m, '
                f'velocity={vel:.3f}mm/s, effort={eff:.1f}N'
            )
            self.move(
                position=pos,
                speed=vel,
                force=eff,
            )
        except Exception as e:
            self.get_logger().warn(f'Error processing gripper command: {e}')


def main(args=None):
    gripper = None
    try:
        rclpy.init(args=args)
        gripper = RobotiqSocketController()
        gripper.connect(
            hostname=gripper.get_parameter('robot_ip').value,
            port=int(gripper.get_parameter('robot_port').value),
        )
        gripper.activate()
        rclpy.spin(gripper)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if gripper is not None:
            gripper.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == "__main__":
    main()