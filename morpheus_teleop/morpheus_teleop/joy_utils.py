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


# General Imports
import numpy as np
# ROS Imports
from rclpy.logging import get_logger

# ROS2 Joy controller button mappings
# https://github.com/ros-drivers/joystick_drivers/blob/ros2/joy/README.md
# 'key':[i,j] where i,j select input channel [buttons, axes][i][j]
# Buttons:      [X/A, O/B, S/X, T/Y, Share, Xbox/PS, Menu, Lstick, Rstick, LB, RB, Dpad U, D, L, R]
# Axes:         [-Lstick x, Lstick y, -Rstick x, Rstick y, LT, RT]
bm = {
    # Command           Gamepad Input
    # Buttons:  [X/A, O/B, S/X, T/Y, Share, Xbox/PS, Menu, Lstick, Rstick, LB, RB, Dpad U, D, L, R]
    'GRIPPER_PWM_DEC':  (0, 0),
    'GRIPPER_OPEN':     (0, 1),
    'GRIPPER_PWM_INC':  (0, 2),
    'GRIPPER_CLOSE':    (0, 3),
    'SLEEP_POSE':       (0, 4),
    'FRAME_SWAP':       (0, 5),
    'HOME_POSE':        (0, 6),
    'FLIP_EE_X':        (0, 7),
    'FLIP_EE_ROLL':     (0, 8),
    'WAIST_CCW':        (0, 9),
    'WAIST_CW':         (0, 10),
    'SPEED_INC':        (0, 11),
    'SPEED_DEC':        (0, 12),
    'SPEED_COARSE':     (0, 13),
    'SPEED_FINE':       (0, 14),
    # Axes:     [-Lstick x, Lstick y, -Rstick x, Rstick y, LT, RT]
    'EE_X':             (1, 0),
    'EE_Z':             (1, 1),
    'EE_ROLL':          (1, 2),
    'EE_PITCH':         (1, 3),
    'EE_Y_INC':         (1, 4),
    'EE_Y_DEC':         (1, 5),
    }


bm_xbox360 = {
    'GRIPPER_PWM_DEC':  (0, 0),
    'GRIPPER_OPEN':     (0, 1),
    'GRIPPER_PWM_INC':  (0, 2),
    'GRIPPER_CLOSE':    (0, 3),
    'SLEEP_POSE':       (0, 4),
    'FRAME_SWAP':       (0, 5),
    'HOME_POSE':        (0, 6),
    'FLIP_EE_X':        (0, 7),
    'FLIP_EE_ROLL':     (0, 8),
    'WAIST_CCW':        (0, 9),
    'WAIST_CW':         (0, 10),
    'SPEED_INC':        (0, 11),
    'SPEED_DEC':        (0, 12),
    'SPEED_COARSE':     (0, 13),
    'SPEED_FINE':       (0, 14),
    # Axes: [-Lstick x, Lstick y, LT(1..-1), -Rstick x, Rstick y, RT(1..-1)]
    'EE_X':             (1, 0),
    'EE_Z':             (1, 1),
    'EE_Y_INC':         (1, 2),
    'EE_ROLL':          (1, 3),
    'EE_PITCH':         (1, 4),
    'EE_Y_DEC':         (1, 5),
}


def joy_msg_to_dict(
    msg,
    linear_scale=1.0,
    angular_scale=0.1,
    input_min=0.05,
    input_max=1.0,
    output_max=1.0,
    logger=get_logger('joy_utils'),
    controller_type='gamepad',
):
    """Convert joy_msg inputs to command outputs."""
    # Get button and axis values from joy_msg
    buttons = np.array(msg.buttons)
    axes = np.array(msg.axes, dtype=float)
    is_xbox360 = controller_type == 'xbox360'
    active_bm = bm_xbox360 if is_xbox360 else bm

    if is_xbox360:
        # Normalize Xbox 360 LT (axis 2) and RT (axis 5) from resting +1.0..-1.0 into [0, 1]
        for trig_idx in (2, 5):
            if trig_idx < len(axes):
                axes[trig_idx] = (1.0 - float(np.clip(axes[trig_idx], -1.0, 1.0))) * 0.5

    # Set a deadzone and a limit in input values
    for i in range(len(axes)):
        if abs(axes[i]) < input_min:
            axes[i] = 0
        if abs(axes[i]) > input_max:
            axes[i] = np.clip(axes[i], -input_max, input_max)

    # Calculate joy_dict values based on button and axis inputs
    # Pad or truncate buttons and axes to fixed length (21)
    max_len = 21
    btn_slice = buttons[:max_len]
    axis_slice = axes[:max_len]
    padded_buttons = np.pad(btn_slice, (0, max_len - len(btn_slice)), constant_values=0)
    padded_axes = np.pad(axis_slice, (0, max_len - len(axis_slice)), constant_values=0.0)
    cmd = np.array([padded_buttons, padded_axes])
    joy_dict = {}
    try:
        # Retrieve movement controls by name
        for key, value in active_bm.items():
            joy_dict[key] = cmd[value]
        # Apply motion scaling factors
        joy_dict['EE_X'] *= linear_scale
        joy_dict['EE_Y_INC'] *= linear_scale
        joy_dict['EE_Y_DEC'] *= linear_scale
        joy_dict['EE_Z'] *= linear_scale
        joy_dict['EE_ROLL'] *= angular_scale
        joy_dict['EE_PITCH'] *= angular_scale
        joy_dict['WAIST_CCW'] *= angular_scale
        joy_dict['WAIST_CW'] *= angular_scale
        # Combine controls to get final outputs
        joy_dict['EE_Y'] = (joy_dict['EE_Y_INC'] - joy_dict['EE_Y_DEC']) / 2
        joy_dict['WAIST'] = (joy_dict['WAIST_CCW'] - joy_dict['WAIST_CW'])
        joy_dict['SPEED_TYPE'] = (joy_dict['SPEED_COARSE'] - joy_dict['SPEED_FINE'])
        joy_dict['SPEED'] = (joy_dict['SPEED_INC'] - joy_dict['SPEED_DEC'])
        # Enforce a safety limit on speed
        for key, value in joy_dict.items():
            joy_dict[key] = np.clip(value, -output_max, output_max)
    except IndexError as e:
        logger.error(f'IndexError: {e}')
        logger.error(f'Joy message had {len(axes)} axes and {len(buttons)} buttons.')

    return joy_dict
