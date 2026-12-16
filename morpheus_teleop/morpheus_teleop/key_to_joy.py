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

# ROS2 Joy controller button mappings
# https://github.com/ros-drivers/joystick_drivers/blob/ros2/joy/README.md
# 'key':[i,j] where i,j select input channel [buttons, axes][i][j]
# Buttons:      [X/A, O/B, S/X, T/Y, Share, Xbox/PS, Menu, Lstick, Rstick, LB, RB, Dpad U, D, L, R]
# Axes:         [-Lstick x, Lstick y, -Rstick x, Rstick y, LT, RT]
button_mapping = {
    # Keyboard Input    Gamepad Input       UR5e Output         Interbotix Output
    # Buttons:  [X/A, O/B, S/X, T/Y, Share, Xbox/PS, Menu, Lstick, Rstick, LB, RB, Dpad U, D, L, R]
    '1': [0, 0, 1],      # X/Down            Close gripper       Gripper PWM decrease
    '2': [0, 1, 1],      # O/Right           Open gripper        Open gripper
    '3': [0, 2, 1],      # S/Left                                Close gripper
    '4': [0, 3, 1],      # T/Up                                  Gripper PWM increase
    '0': [0, 4, 1],      # Share             Controller haptics  Sleep pose
    '=': [0, 5, 1],      # PS4               Frame change        Torque enable
    '-': [0, 6, 1],      # Menu              Home pose           Home pose
    'x': [0, 7, 1],      # Lstick press      Prev waypoint       Prev waypoint
    ',': [0, 8, 1],      # Rstick press      Next waypoint       Next waypoint
    'e': [0, 9, 1],      # LB                Translate up        Pan left
    'u': [0, 10, 1],     # RB                Roll right          Pan right
    't': [0, 11, 1],     # Dpad up                               Speed up
    'g': [0, 12, 1],     # Dpad down                             Speed down
    'f': [0, 13, 1],     # Dpad left                             Speed coarse
    'h': [0, 14, 1],     # Dpad right                            Speed fine
    # Axes:     [-Lstick x, Lstick y, -Rstick x, Rstick y, LT, RT]
    'a': [1, 0, 1],      # Lstick left       Translate left      Translate forward
    'd': [1, 0, -1],     # Lstick right      Translate right     Translate back
    'w': [1, 1, 1],      # Lstick up         Translate forward   Translate up
    's': [1, 1, -1],     # Lstick down       Translate backward  Translate down
    'j': [1, 2, 1],      # Rstick left       Yaw left            Roll left
    'l': [1, 2, -1],     # Rstick right      Yaw right           Roll right
    'i': [1, 3, 1],      # Rstick up         Pitch up            Pitch up
    'k': [1, 3, -1],     # Rstick down       Pitch down          Pitch down
    'q': [1, 4, 1],      # LT                Translate down      Rotate left
    'o': [1, 5, 1],      # RT                Roll left           Rotate right
}


class KeyToJoy(Node):
    def __init__(self):
        super().__init__('key_to_joy')

        self.joy_pub = self.create_publisher(sensor_msgs.msg.Joy, 'joy', 5)
        self.joy = sensor_msgs.msg.Joy()

        # Set controller type
        controller = self.declare_parameter('controller', 'gamepad').value
        self.keybinds = button_mapping
        self.get_logger().info('Key to Joy using controller ' + controller + '.')

        # Keep a record of what keys should be when not pressed
        if controller == 'xbox360':
            # Triggers should be 1 when unpressed
            self._default_axes = [0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0]
        else:
            # Triggers should be 0 when unpressed
            self._default_axes = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        self._default_buttons = [0] * 21  # Need 21 buttons to accommodate arbitrary controllers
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
