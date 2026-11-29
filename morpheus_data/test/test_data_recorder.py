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

import csv
import importlib.util
import os
import tempfile

import pytest
import rclpy
from rclpy.parameter import Parameter
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState

SCRIPTS_DIR = os.path.join(os.path.dirname(os.path.dirname(__file__)), 'scripts')


def _load_module(name, filename):
    spec = importlib.util.spec_from_file_location(name, os.path.join(SCRIPTS_DIR, filename))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


data_recorder_mod = _load_module('data_recorder', 'data_recorder.py')
session_manager_mod = _load_module('session_manager', 'session_manager.py')


@pytest.fixture(scope='module', autouse=True)
def ros_context():
    rclpy.init()
    yield
    if rclpy.ok():
        rclpy.shutdown()


def test_data_recorder_parses_topics_and_writes_topic_only_csv():
    with tempfile.TemporaryDirectory() as tmpdir:
        node = data_recorder_mod.DataRecorder(node_name='test_data_recorder_node')
        try:
            node.base_dir = tmpdir
            node.recorded_topics = ['/ur5e/joint_states', '/ur5e/ee_pose']
            node.current_basename = 'trial_test'
            node.record_csv = True
            node.record_bag = False
            node.flush_each_row = True
            node.init_csv_file()

            js = JointState()
            js.position = [0.1, -1.5]
            js.effort = [0.0, 2.5]
            pose = PoseStamped()
            pose.pose.position.x = 0.25
            pose.pose.orientation.w = 1.0

            node.data_cache['/ur5e/joint_states'] = js
            node.data_cache['/ur5e/ee_pose'] = pose
            node.log_tick()

            csv_path = os.path.join(tmpdir, 'trial_test.csv')
            assert os.path.isfile(csv_path)
            with open(csv_path, 'r', newline='') as f:
                rows = list(csv.reader(f))

            assert rows[0] == ['timestamp', 'ur5e_joint_states', 'ur5e_ee_pose']
            assert 'ee_x' not in rows[0]
            assert len(rows) == 2
            assert 'pos:[0.1000;-1.5000]|eff:[0.0000;2.5000]' == rows[1][1]
            assert '0.2500;0.0000;0.0000;0.0000;0.0000;0.0000;1.0000' == rows[1][2]
        finally:
            node.destroy_node()


def test_session_manager_basename():
    mgr = session_manager_mod.SessionManager()
    try:
        name = mgr.get_basename()
        assert name.startswith('subject_01_')
        assert name.endswith('_teleoperation_trial1')
    finally:
        mgr.destroy_node()
