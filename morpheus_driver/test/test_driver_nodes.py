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

from morpheus_driver import (
    gripper_action_controller,
    onrobot_action_controller,
    robotiq_action_controller,
    robotiq_socket_controller,
)
from morpheus_driver.gripper_action_controller import GripperActionController
from morpheus_driver.onrobot_action_controller import OnRobotGripperController
from morpheus_driver.robotiq_action_controller import RobotiqGripperController
from morpheus_driver.robotiq_socket_controller import RobotiqSocketController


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



def test_move_to_position_normalizes_current_position():
    """Verify move_to_position normalizes current_position to [0, 1] for ramp scaling."""
    mock_ctrl = MagicMock()
    mock_ctrl.current_position = 0.039

    def get_param(name):
        param = MagicMock()
        param.value = {'open_position': 0.057, 'closed_position': 0.021}[name]
        return param

    mock_ctrl.get_parameter.side_effect = get_param
    mock_ctrl._calculate_effort.return_value = 25.0
    mock_ctrl._calculate_velocity.return_value = 0.5
    mock_ctrl.move.return_value = 'goal_future'

    result = GripperActionController.move_to_position(mock_ctrl, 0.75)

    assert result == 'goal_future'
    mock_ctrl._calculate_effort.assert_called_once_with(pytest.approx(0.25), 1.0)
    mock_ctrl._calculate_velocity.assert_called_once_with(pytest.approx(0.25), 1.0)
    mock_ctrl.move.assert_called_once_with(0.75, 0.5, 25.0, False)


def test_robotiq_socket_handles_position_only_and_empty_joint_state():
    """Verify RobotiqSocketController ignores empty commands and scales [0,1] -> [0..255]."""
    mock_ctrl = MagicMock()

    def get_param(name):
        param = MagicMock()
        param.value = {'max_velocity': 0.1, 'max_effort': 50.0}[name]
        return param

    mock_ctrl.get_parameter.side_effect = get_param

    empty_msg = JointState()
    RobotiqSocketController._gripper_command_callback(mock_ctrl, empty_msg)
    mock_ctrl.move.assert_not_called()

    pos_only_msg = JointState()
    pos_only_msg.position = [0.6]
    RobotiqSocketController._gripper_command_callback(mock_ctrl, pos_only_msg)
    mock_ctrl.move.assert_called_once_with(position=153, speed=255, force=255)

    mock_ctrl.move.reset_mock()
    scaled_msg = JointState()
    scaled_msg.position = [1.2]
    scaled_msg.velocity = [0.05]
    scaled_msg.effort = [25.0]
    RobotiqSocketController._gripper_command_callback(mock_ctrl, scaled_msg)
    mock_ctrl.move.assert_called_once_with(position=255, speed=128, force=128)


def test_gripper_subclasses_instantiate_cleanly_with_action_name():
    """Verify OnRobot and Robotiq gripper subclasses declare action_name without crashing."""
    with patch.object(GripperActionController, '_wait_for_action_server', return_value=None):
        onrobot_node = OnRobotGripperController(node_name='test_onrobot_ctrl')
        robotiq_node = RobotiqGripperController(node_name='test_robotiq_ctrl')
    try:
        assert (
            onrobot_node.get_parameter('action_name').value
            == 'onrobot_gripper_controller/gripper_cmd'
        )
        assert (
            robotiq_node.get_parameter('action_name').value
            == 'robotiq_gripper_controller/gripper_cmd'
        )
        assert robotiq_action_controller.main is not None
    finally:
        onrobot_node.destroy_node()
        robotiq_node.destroy_node()


def test_gripper_mains_spin_without_demo_sequence():
    """Verify controller main entrypoints spin cleanly instead of running demos."""
    for fn in (gripper_action_controller.main, robotiq_socket_controller.main):
        src = inspect.getsource(fn)
        assert 'open_gripper' not in src
        assert 'close_gripper' not in src
        assert 'time.sleep' not in src
        assert 'rclpy.spin' in src
