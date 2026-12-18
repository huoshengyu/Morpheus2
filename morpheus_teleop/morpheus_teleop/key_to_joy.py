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
from threading import Lock

from morpheus_teleop.joy_utils import bm, button_mappings
# Keyboard Input Imports
try:
    from pynput import keyboard
except Exception:
    keyboard = None
# ROS Imports
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
import sensor_msgs.msg


_KEY_ACTION_MAP = [
    ('1', 'GRIPPER_PWM_DEC', 1),
    ('2', 'GRIPPER_OPEN', 1),
    ('3', 'GRIPPER_PWM_INC', 1),
    ('4', 'GRIPPER_CLOSE', 1),
    ('0', 'SLEEP_POSE', 1),
    ('=', 'FRAME_SWAP', 1),
    ('-', 'HOME_POSE', 1),
    ('x', 'FLIP_EE_X', 1),
    (',', 'FLIP_EE_ROLL', 1),
    ('e', 'WAIST_CCW', 1),
    ('u', 'WAIST_CW', 1),
    ('t', 'SPEED_INC', 1),
    ('g', 'SPEED_DEC', 1),
    ('f', 'SPEED_COARSE', 1),
    ('h', 'SPEED_FINE', 1),
    ('a', 'EE_X', 1),
    ('d', 'EE_X', -1),
    ('w', 'EE_Z', 1),
    ('s', 'EE_Z', -1),
    ('j', 'EE_ROLL', 1),
    ('l', 'EE_ROLL', -1),
    ('i', 'EE_PITCH', 1),
    ('k', 'EE_PITCH', -1),
    ('q', 'EE_Y_INC', 1),
    ('o', 'EE_Y_DEC', 1),
]


def build_key_mapping(controller: str = 'gamepad'):
    """Build keyboard key -> [kind, index, value] mapping from button_mappings.yaml."""
    active_bm = button_mappings.get(controller, bm)
    is_xbox360 = controller == 'xbox360'
    keybinds = {}
    for key, action, active_val in _KEY_ACTION_MAP:
        kind, idx = active_bm[action]
        val = active_val
        if is_xbox360 and kind == 1 and action in ('EE_Y_INC', 'EE_Y_DEC'):
            val = -1.0
        keybinds[key] = [kind, idx, val]
    return keybinds


class KeyToJoy(Node):
    """Keyboard-to-Joy emulator using shared button_mappings.yaml."""

    def __init__(self):
        super().__init__('key_to_joy')

        controller = self.declare_parameter('controller', 'gamepad').value
        joy_topic = self.declare_parameter('joy_topic', 'joy').value
        self.joy_pub = self.create_publisher(sensor_msgs.msg.Joy, joy_topic, 5)
        self.joy = sensor_msgs.msg.Joy()

        self.keybinds = build_key_mapping(controller)
        self.get_logger().info('Key to Joy using controller ' + controller + '.')

        max_btn_idx = max((v[1] for v in self.keybinds.values() if v[0] == 0), default=20)
        max_axis_idx = max((v[1] for v in self.keybinds.values() if v[0] == 1), default=7)
        num_axes = max(8, max_axis_idx + 1)
        num_buttons = max(21, max_btn_idx + 1)

        self._default_axes = [0.0] * num_axes
        if controller == 'xbox360':
            # Triggers rest at +1.0 when unpressed
            active_bm = button_mappings.get('xbox360', bm)
            for action in ('EE_Y_INC', 'EE_Y_DEC'):
                _, trig_idx = active_bm[action]
                if 0 <= trig_idx < num_axes:
                    self._default_axes[trig_idx] = 1.0
        self._default_buttons = [0] * num_buttons
        # Initialize joystick values as native Python lists for ROS 2 Jazzy rosidl type checks
        self.joy.axes = list(self._default_axes)
        self.joy.buttons = list(self._default_buttons)
        self._joy_lock = Lock()
        self._held_keys = set()
        self._exit_requested = False

        # Create keyboard listener object
        if keyboard is not None:
            self.listener = keyboard.Listener(
                on_press=self.on_press,
                on_release=self.on_release
            )
            self.listener.start()
        else:
            self.listener = None
            self.get_logger().warn(
                'pynput keyboard listener unavailable (no display / dependency).'
            )

        # Create timer to publish at a fixed rate
        timer_rate = 125  # Xbox and PS4 controller polling rate is 125 Hz
        timer_period = 1.0 / timer_rate
        self.timer = self.create_timer(timer_period, self.timer_callback)

    def on_press(self, key):
        # If key in binds, send command value (only takes one key at a time)
        # Note that instance is checked first to avoid requesting nonexistent attributes
        if isinstance(key, keyboard.KeyCode) and key.char in self.keybinds.keys():
            k = key.char
            with self._joy_lock:
                self._held_keys.add(k)
                if self.keybinds[k][0] == 0:
                    self.joy.buttons[self.keybinds[k][1]] = int(self.keybinds[k][2])
                elif self.keybinds[k][0] == 1:
                    self.joy.axes[self.keybinds[k][1]] = float(self.keybinds[k][2])
        elif keyboard is not None and isinstance(key, keyboard.Key) and key == keyboard.Key.esc:
            self._exit_requested = True
            if self.listener is not None:
                self.listener.stop()

    def on_release(self, key):
        # If key in binds, reset to default value (preserving opposing held key on shared axis)
        # Note that instance is checked first to avoid requesting nonexistent attributes
        if isinstance(key, keyboard.KeyCode) and key.char in self.keybinds.keys():
            k = key.char
            with self._joy_lock:
                self._held_keys.discard(k)
                kind, idx, _ = self.keybinds[k]
                other = next(
                    (
                        hk for hk in self._held_keys
                        if self.keybinds[hk][0] == kind and self.keybinds[hk][1] == idx
                    ),
                    None,
                )
                if kind == 0:
                    val = (
                        int(self.keybinds[other][2])
                        if other is not None
                        else int(self._default_buttons[idx])
                    )
                    self.joy.buttons[idx] = val
                elif kind == 1:
                    val = (
                        float(self.keybinds[other][2])
                        if other is not None
                        else float(self._default_axes[idx])
                    )
                    self.joy.axes[idx] = val

    def publish(self):
        with self._joy_lock:
            self.joy.header.stamp = self.get_clock().now().to_msg()
            self.joy_pub.publish(self.joy)

    def timer_callback(self):
        if self._exit_requested:
            self.timer.cancel()
            raise SystemExit(0)
        self.publish()


def main(args=None):
    key_to_joy = None
    try:
        rclpy.init(args=args)

        key_to_joy = KeyToJoy()

        rclpy.spin(key_to_joy)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if key_to_joy is not None:
            if key_to_joy.listener is not None:
                key_to_joy.listener.stop()
            key_to_joy.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
