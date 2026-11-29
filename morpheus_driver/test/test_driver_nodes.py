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

import inspect
from unittest.mock import MagicMock, patch

import pytest
import rclpy
from sensor_msgs.msg import JointState

from morpheus_driver.gripper_action_controller import GripperActionController
from morpheus_driver import onrobot_action_controller


@pytest.fixture(scope='module', autouse=True)
def ros_context():
    rclpy.init()
    yield
    if rclpy.ok():
        rclpy.shutdown()


def test_gripper_command_callback_handles_partial_joint_state():
    with patch.object(GripperActionController, '_wait_for_action_server', return_value=None):
        node = GripperActionController(node_name='test_gripper_ctrl')
    try:
        node.move_to_position = MagicMock()

        # Empty JointState should be ignored cleanly
        node._gripper_command_callback(JointState())
        node.move_to_position.assert_not_called()

        # Position-only JointState should not raise IndexError
        msg = JointState()
        msg.position = [0.42]
        node._gripper_command_callback(msg)
        node.move_to_position.assert_called_once_with(
            position=0.42,
            velocity=None,
            effort=None,
            wait_for_result=False,
        )
    finally:
        node.destroy_node()


def test_onrobot_main_spins_without_demo_sequence():
    src = inspect.getsource(onrobot_action_controller.main)
    assert 'Demo Complete' not in src
    assert 'rclpy.spin(controller)' in src
