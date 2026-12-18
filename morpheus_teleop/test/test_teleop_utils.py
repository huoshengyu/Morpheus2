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
from morpheus_teleop.frame_utils import rearrange_command, transform_command
from morpheus_teleop.joy_utils import bm, bm_xbox360, button_mappings
from morpheus_teleop.joy_utils import joy_msg_to_dict, load_button_mappings
from morpheus_teleop.key_to_joy import build_key_mapping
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


def test_rearrange_command_maps_axes():
    """Verify rearrange_command rotates linear and angular teleop axes as configured."""
    result = rearrange_command(np.array([1.0, 2.0, 3.0, 4.0, 5.0, 6.0]))
    assert np.allclose(result, [1.0, -3.0, 2.0, -5.0, -4.0, 6.0])


def test_transform_command_rotates_90_deg_z():
    """Verify transform_command applies the TF quaternion after sign inversion."""
    tf = TransformStamped()
    half_sqrt2 = np.sqrt(0.5)
    tf.transform.rotation.z = half_sqrt2
    tf.transform.rotation.w = half_sqrt2
    result = transform_command(np.array([1.0, 0.0, 0.0, 0.0, 1.0, 0.0]), tf)
    assert np.allclose(result, [0.0, 1.0, 0.0, 1.0, 0.0, 0.0])


def test_joy_msg_to_dict_deadzone_and_short_arrays():
    """Verify joy_msg_to_dict zeroes deadzoned axes and pads short inputs."""
    joy = Joy()
    joy.buttons = [1, 0]
    joy.axes = [0.02, 1.5]
    result = joy_msg_to_dict(
        joy,
        linear_scale=2.0,
        input_min=0.05,
        input_max=1.0,
        output_max=1.0,
    )
    assert result['GRIPPER_PWM_DEC'] == 1
    assert np.isclose(result['EE_X'], 0.0)
    assert np.isclose(result['EE_Z'], 1.0)
    assert np.isclose(result['EE_Y'], 0.0)


def test_joy_msg_to_dict_xbox360_triggers_and_right_stick():
    """Verify xbox360 controller_type maps resting triggers (+1->0) and right stick axes."""
    joy = Joy()
    joy.buttons = [0] * 15
    # Resting triggers at +1.0 -> 0.0; LT=-1.0 (full press -> 1.0), RT=+1.0 (unpressed -> 0.0)
    joy.axes = [0.0, 0.0, -1.0, 0.5, -0.5, 1.0]
    result = joy_msg_to_dict(
        joy,
        linear_scale=1.0,
        angular_scale=1.0,
        controller_type='xbox360',
    )
    assert np.isclose(result['EE_Y_INC'], 1.0)
    assert np.isclose(result['EE_Y_DEC'], 0.0)
    assert np.isclose(result['EE_Y'], 0.5)
    assert np.isclose(result['EE_ROLL'], 0.5)
    assert np.isclose(result['EE_PITCH'], -0.5)


def test_button_mappings_yaml_profiles_and_aliases():
    """Verify shared YAML loads profiles, aliases, and distinct button/axis tuples."""
    loaded = load_button_mappings()
    for profile in ('gamepad', 'ps3', 'ps4', 'xbox360'):
        assert profile in loaded
        assert profile in button_mappings
    assert loaded['ps3'] == loaded['gamepad']
    assert loaded['ps4'] == loaded['gamepad']
    assert bm == loaded['gamepad']
    assert bm_xbox360 == loaded['xbox360']

    # Same raw index (4, 5) in buttons vs axes remains distinct via (kind, idx)
    assert bm['SLEEP_POSE'] == (0, 4)
    assert bm['EE_Y_INC'] == (1, 4)
    assert bm['FRAME_SWAP'] == (0, 5)
    assert bm['EE_Y_DEC'] == (1, 5)
    assert bm_xbox360['EE_Y_INC'] == (1, 2)
    assert bm_xbox360['EE_ROLL'] == (1, 3)


def test_key_to_joy_mapping_tracks_button_mappings_yaml():
    """Verify key_to_joy builds gamepad and xbox360 keybinds from shared YAML."""
    kb_gamepad = build_key_mapping('gamepad')
    kb_xbox = build_key_mapping('xbox360')
    assert kb_gamepad['0'] == [0, 4, 1]
    assert kb_gamepad['q'] == [1, 4, 1]
    assert kb_xbox['q'] == [1, 2, -1.0]
    assert kb_xbox['o'] == [1, 5, -1.0]
    assert kb_xbox['j'] == [1, 3, 1]
