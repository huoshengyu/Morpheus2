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

import os
import subprocess
import tempfile

from ament_index_python.packages import get_package_share_directory


def _run_xacro(path, **mappings):
    cmd = ['xacro', path] + [f'{k}:={v}' for k, v in mappings.items()]
    res = subprocess.run(cmd, capture_output=True, text=True, check=True)
    return res.stdout


def test_ur_srdf_forwards_tf_prefix():
    desc_share = get_package_share_directory('morpheus_description')
    srdf_path = os.path.join(desc_share, 'srdf', 'scenes', 'ur.srdf.xacro')
    xml = _run_xacro(srdf_path, name='ur5e', prefix='arm1_')
    assert 'arm1_base_link' in xml
    assert 'arm1_wrist_3_link' in xml


def test_environment_macros_and_robotiq_2f140_expand():
    desc_share = get_package_share_directory('morpheus_description')
    macros = [
        (
            'dragon_mesh.xacro',
            '<xacro:dragon_mesh prefix="" parent="world">'
            '<origin xyz="0 0 0" rpy="0 0 0"/></xacro:dragon_mesh>',
        ),
        ('Test_Block_1.xacro', '<xacro:test_block_1 prefix="" parent="world"/>'),
        (
            'd415_mount_macro.xacro',
            '<xacro:d415_mount prefix="arm1_" parent="arm1_wrist_3_link">'
            '<origin xyz="0 0 0" rpy="0 0 0"/></xacro:d415_mount>',
        ),
    ]
    for macro_file, macro_call in macros:
        macro_path = os.path.join(desc_share, 'urdf', 'macros', macro_file)
        wrapper = (
            '<?xml version="1.0"?>\n'
            '<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="test">\n'
            '  <link name="world"/>\n'
            '  <link name="arm1_wrist_3_link"/>\n'
            f'  <xacro:include filename="{macro_path}"/>\n'
            f'  {macro_call}\n'
            '</robot>\n'
        )
        with tempfile.NamedTemporaryFile('w', suffix='.xacro', delete=False) as tf:
            tf.write(wrapper)
            tmp_path = tf.name
        try:
            xml = _run_xacro(tmp_path)
        finally:
            os.remove(tmp_path)
        if macro_file == 'd415_mount_macro.xacro':
            assert 'arm1_camera_link' in xml
        if macro_file == 'Test_Block_1.xacro':
            assert 'Test_Block_1.STL' in xml

    robotiq_share = get_package_share_directory('robotiq_description')
    xacro_140 = os.path.join(robotiq_share, 'urdf', 'robotiq_2f_140_gripper.urdf.xacro')
    xml_140 = _run_xacro(xacro_140, use_fake_hardware='true')
    assert 'robotiq_2f_140' in xml_140 or 'finger_joint' in xml_140
