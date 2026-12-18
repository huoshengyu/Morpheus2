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
#!/usr/bin/env python3
# ---------------------------------------------------------------------------



import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from rclpy.executors import ExternalShutdownException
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
    
    def _gripper_command_callback(self, msg: JointState) -> None:
        """Handle incoming gripper command messages."""
        try:
            if len(msg.position) == 0:
                return
            max_vel = max(float(self.get_parameter('max_velocity').value), 1e-6)
            max_eff = max(float(self.get_parameter('max_effort').value), 1e-6)

            pos_norm = max(0.0, min(1.0, float(msg.position[0])))
            vel = float(msg.velocity[0]) if len(msg.velocity) > 0 else max_vel
            eff = float(msg.effort[0]) if len(msg.effort) > 0 else max_eff

            pos_reg = int(round(pos_norm * 255.0))
            vel_reg = int(round(max(0.0, min(1.0, vel / max_vel)) * 255.0))
            eff_reg = int(round(max(0.0, min(1.0, eff / max_eff)) * 255.0))

            self.get_logger().debug(
                f'Received gripper command: pos={pos_norm:.3f} ({pos_reg}), '
                f'vel={vel:.3f} ({vel_reg}), eff={eff:.1f} ({eff_reg})'
            )
            self.move(
                position=pos_reg,
                speed=vel_reg,
                force=eff_reg,
            )
        except Exception as e:
            self.get_logger().warn(f'Error processing gripper command: {e}')


def main(args=None):
    gripper = None
    try:
        rclpy.init(args=args)
        gripper = RobotiqSocketController()
        robot_ip = gripper.get_parameter('robot_ip').value
        robot_port = int(gripper.get_parameter('robot_port').value)
        try:
            gripper.connect(hostname=robot_ip, port=robot_port)
            gripper.activate()
        except Exception as exc:
            gripper.get_logger().error(
                f'Failed to connect/activate Robotiq gripper at {robot_ip}:{robot_port}: {exc}'
            )
            return
        rclpy.spin(gripper)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if gripper is not None:
            try:
                gripper.disconnect()
            except Exception:
                pass
            gripper.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == "__main__":
    main()