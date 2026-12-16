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
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from ament_index_python.packages import PackageNotFoundError
import numpy as np
# ROS Imports
from rclpy.logging import get_logger
import yaml


def default_button_mappings_path():
    """Return the path to the shared button_mappings.yaml file."""
    source_path = Path(__file__).resolve().parents[1] / 'config' / 'button_mappings.yaml'
    try:
        share_path = (
            Path(get_package_share_directory('morpheus_teleop'))
            / 'config'
            / 'button_mappings.yaml'
        )
        if share_path.is_file():
            return share_path
    except PackageNotFoundError:
        pass
    return source_path


def load_button_mappings(yaml_path=None):
    """Load controller button/axis mappings from YAML into (kind, index) dicts."""
    path = Path(yaml_path) if yaml_path is not None else default_button_mappings_path()
    with path.open('r', encoding='utf-8') as stream:
        data = yaml.safe_load(stream) or {}

    controllers = data.get('controllers')
    if not isinstance(controllers, dict):
        raise ValueError(f"Missing 'controllers' map in {path}")

    mappings = {}
    for name, spec in controllers.items():
        if not isinstance(spec, dict):
            continue
        profile = {}
        for action, idx in (spec.get('buttons') or {}).items():
            profile[str(action)] = (0, int(idx))
        for action, idx in (spec.get('axes') or {}).items():
            profile[str(action)] = (1, int(idx))
        mappings[str(name)] = profile

    aliases = data.get('aliases') or {}
    for alias_name, target_name in aliases.items():
        target_key = str(target_name)
        if target_key not in mappings:
            raise ValueError(
                f"Alias '{alias_name}' points to unknown controller '{target_key}' in {path}"
            )
        mappings[str(alias_name)] = dict(mappings[target_key])

    return mappings


# ROS2 Joy controller button mappings
# https://github.com/ros-drivers/joystick_drivers/blob/ros2/joy/README.md
# 'key': (i, j) where i, j select input channel [buttons, axes][i][j]
button_mappings = load_button_mappings()
bm = button_mappings['gamepad']
bm_xbox360 = button_mappings['xbox360']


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
    active_bm = button_mappings.get(controller_type, bm)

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
