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

"""Unit tests for morpheus_teleop helper utilities."""

from geometry_msgs.msg import TransformStamped, Twist
from morpheus_teleop.frame_utils import transform_command
from morpheus_teleop.joy_utils import joy_msg_to_dict
from morpheus_teleop.utils import twist_to_wrench
import numpy as np
from sensor_msgs.msg import Joy


def test_transform_command_handles_invalid_quaternion():
    """Verify transform_command returns input unchanged on zero quaternion."""
    tf_stamped = TransformStamped()
    tf_stamped.transform.rotation.w = 0.0
    cmd = np.array([1.0, 2.0, 3.0, 0.1, 0.2, 0.3])
    out = transform_command(cmd, tf_stamped)
    assert np.allclose(out, cmd)


def test_joy_msg_to_dict_handles_long_arrays():
    """Verify joy_msg_to_dict handles >21 button and axis entries."""
    msg = Joy()
    msg.buttons = [0] * 30
    msg.buttons[1] = 1
    msg.axes = [0.0] * 30
    msg.axes[0] = 0.5
    joy_dict = joy_msg_to_dict(msg, linear_scale=2.0)
    assert joy_dict['GRIPPER_OPEN'] == 1
    assert np.isclose(joy_dict['EE_X'], 1.0)


def test_twist_to_wrench_scaling():
    """Verify twist_to_wrench scales linear and angular components."""
    twist = Twist()
    twist.linear.x = 2.0
    twist.angular.z = -4.0
    wrench = twist_to_wrench(twist, scaling_factor=0.5)
    assert np.isclose(wrench.force.x, 1.0)
    assert np.isclose(wrench.torque.z, -2.0)
