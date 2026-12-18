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
import re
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
        assert re.match(r'^subject_01_\d{8}_\d{6}_teleoperation_trial1$', name)
    finally:
        mgr.destroy_node()


def test_data_recorder_avoids_filename_collisions():
    with tempfile.TemporaryDirectory() as tmpdir:
        node = data_recorder_mod.DataRecorder(node_name='test_collision_node')
        try:
            node.base_dir = tmpdir
            node.record_csv = True
            node.record_bag = False
            node.append = False

            node.current_basename = 'dup_trial'
            node.init_csv_file()
            first_path = os.path.join(tmpdir, 'dup_trial.csv')
            assert os.path.isfile(first_path)
            node.csv_file.close()
            node.csv_file = None
            node.csv_writer = None

            # Simulate a second session with the same logical basename
            node.resolved_basename = None
            node._resolved_for = None
            node.init_csv_file()
            second_path = os.path.join(tmpdir, 'dup_trial_1.csv')
            assert os.path.isfile(second_path)

            # Repeating basename_callback with the same logical basename must not roll again
            node.basename_callback(data_recorder_mod.String(data='dup_trial'))
            assert not os.path.isfile(os.path.join(tmpdir, 'dup_trial_2.csv'))
        finally:
            node.destroy_node()


def test_data_recorder_and_session_manager_namespace_resolution():
    orig_node_init = rclpy.node.Node.__init__
    orig_popen = data_recorder_mod.subprocess.Popen

    def _ns_node_init(self, node_name, **kwargs):
        kwargs['namespace'] = '/ur5e'
        return orig_node_init(self, node_name, **kwargs)

    captured_cmds = []

    class _DummyPopen:
        pid = 999999

        def __init__(self, cmd, **kwargs):
            captured_cmds.append(list(cmd))

        def poll(self):
            return None

        def wait(self, timeout=None):
            return 0

        def terminate(self):
            pass

    rclpy.node.Node.__init__ = _ns_node_init
    dr = None
    sm = None
    try:
        sm = session_manager_mod.SessionManager()
        dr = data_recorder_mod.DataRecorder()

        assert sm.get_namespace() == '/ur5e'
        assert sm.basename_pub.topic_name == '/ur5e/session/basename'
        assert sm.recording_pub.topic_name == '/ur5e/session/recording'
        assert re.match(r'^ur5e_subject_01_\d{8}_\d{6}_teleoperation_trial1$', sm.get_basename())

        assert dr.get_namespace() == '/ur5e'
        assert dr.basename_sub.topic_name == '/ur5e/session/basename'
        assert dr.rec_sub.topic_name == '/ur5e/session/recording'
        assert dr.recorded_topics == ['joint_states', 'joy', 'collision/torques', 'ee_pose']
        assert dr._resolve_topic('joint_states') == '/ur5e/joint_states'
        assert dr._resolve_topic('collision/torques') == '/ur5e/collision/torques'
        assert dr._resolve_topic('/global_topic') == '/global_topic'
        assert dr._resolve_topic('~/priv') == '/ur5e/data_recorder/priv'

        sub_topics = {s.topic_name for s in dr.subs}
        assert '/ur5e/joint_states' in sub_topics
        assert '/ur5e/joy' in sub_topics
        assert '/ur5e/collision/torques' in sub_topics
        assert '/ur5e/ee_pose' in sub_topics

        # Verify _discover_all_graph_topics avoids duplicating resolved relative topics
        dr.get_topic_names_and_types = lambda: [
            ('/ur5e/joint_states', ['sensor_msgs/msg/JointState']),
            ('/ur5e/extra_topic', ['std_msgs/msg/String']),
            ('/parameter_events', ['rcl_interfaces/msg/ParameterEvent']),
        ]
        dr._discover_all_graph_topics()
        assert dr.recorded_topics.count('/ur5e/joint_states') == 0
        assert dr.recorded_topics.count('joint_states') == 1
        assert '/ur5e/extra_topic' in dr.recorded_topics

        # Verify _start_bag_recording resolves relative topics against the node namespace
        with tempfile.TemporaryDirectory() as tmpdir:
            dr.base_dir = tmpdir
            dr.current_basename = 'ns_trial'
            dr.record_bag = True
            dr.record_all_topics = False
            data_recorder_mod.subprocess.Popen = _DummyPopen
            dr._start_bag_recording()
            assert len(captured_cmds) == 1
            topics_idx = captured_cmds[0].index('--topics')
            bag_topics = captured_cmds[0][topics_idx + 1:]
            assert '/ur5e/joint_states' in bag_topics
            assert '/ur5e/collision/torques' in bag_topics
            assert '/joint_states' not in bag_topics
            dr.bag_process = None
    finally:
        rclpy.node.Node.__init__ = orig_node_init
        data_recorder_mod.subprocess.Popen = orig_popen
        if dr is not None:
            dr.destroy_node()
        if sm is not None:
            sm.destroy_node()


def test_data_recorder_stops_bag_on_recording_false():
    with tempfile.TemporaryDirectory() as tmpdir:
        node = data_recorder_mod.DataRecorder(node_name='test_bag_stop_node')
        try:
            node.base_dir = tmpdir
            node.record_csv = False
            node.record_bag = True
            stopped = {'terminated': False, 'waited': False}

            class _FakeBagProc:
                pid = 999999

                def poll(self):
                    return None if not stopped['terminated'] else 0

                def terminate(self):
                    stopped['terminated'] = True

                def wait(self, timeout=None):
                    stopped['waited'] = True
                    return 0

            node.bag_process = _FakeBagProc()
            node.recording_callback(data_recorder_mod.Bool(data=False))
            assert stopped['terminated']
            assert stopped['waited']
            assert node.bag_process is None
        finally:
            node.destroy_node()


def test_log_tick_starts_bag_once_with_csv_and_infers_types():
    orig_popen = data_recorder_mod.subprocess.Popen
    captured_cmds = []

    class _FakeBagProc:
        pid = 999999
        stderr = iter([])

        def poll(self):
            return None

        def wait(self, timeout=None):
            return 0

        def terminate(self):
            pass

    def _fake_popen(cmd, **kwargs):
        captured_cmds.append(list(cmd))
        return _FakeBagProc()

    data_recorder_mod.subprocess.Popen = _fake_popen
    try:
        with tempfile.TemporaryDirectory() as tmpdir:
            node = data_recorder_mod.DataRecorder(
                node_name='test_single_bag_node',
            )
            try:
                node.base_dir = tmpdir
                node.record_csv = True
                node.record_bag = True
                node.current_basename = 'once_trial'
                node.log_tick()
                node.log_tick()
                assert len(captured_cmds) == 1
                assert os.path.isfile(os.path.join(tmpdir, 'once_trial.csv'))

                node.get_topic_names_and_types = lambda: [
                    ('/robot_description', ['std_msgs/msg/String']),
                    ('/tf_static', ['tf2_msgs/msg/TFMessage']),
                    ('/ur5e/extra', ['std_msgs/msg/String']),
                ]
                node._discover_all_graph_topics()
                assert '/robot_description' not in node.recorded_topics
                assert '/tf_static' not in node.recorded_topics
                assert '/ur5e/extra' in node.recorded_topics

                assert node._get_msg_type_for_topic('collision/yaw/yaw_distance').__name__ == 'Vector3'
                assert node._get_msg_type_for_topic('collision/yaw/contact').__name__ == 'ContactInformation'
                assert node._get_msg_type_for_topic('collision/contactmap/msg').__name__ == 'ContactMap'
            finally:
                node.bag_process = None
                node.destroy_node()
    finally:
        data_recorder_mod.subprocess.Popen = orig_popen


def test_session_manager_and_data_recorder_use_transient_local_qos():
    mgr = session_manager_mod.SessionManager()
    dr = data_recorder_mod.DataRecorder(node_name='test_qos_node')
    try:
        assert (
            mgr.recording_pub.qos_profile.durability
            == session_manager_mod.DurabilityPolicy.TRANSIENT_LOCAL
        )
        assert (
            dr.rec_sub.qos_profile.durability
            == data_recorder_mod.DurabilityPolicy.TRANSIENT_LOCAL
        )
    finally:
        dr.destroy_node()
        mgr.destroy_node()
