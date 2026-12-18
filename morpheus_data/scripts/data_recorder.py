#!/usr/bin/env python3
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
import datetime
import os
import signal
import subprocess
import threading
import time
from typing import Dict, List, Any

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import JointState, Joy
from std_msgs.msg import String, Bool, Float64, Float64MultiArray
from geometry_msgs.msg import PoseStamped, TwistStamped, Vector3, WrenchStamped
from rosidl_runtime_py.utilities import get_message


class DataRecorder(Node):
    """
    Streamlined ROS 2 Data Recorder for manual and bilateral teleoperation experiments.
    Supports customizable topic recording, synchronized CSV export,
    and optional rosbag2 capture with support for all-topic recording.
    """
    def __init__(self, node_name='data_recorder'):
        super().__init__(node_name)

        # Base configuration parameters (prefer /root/ros2_ws/data inside Docker, else ~/morpheus_data)
        default_base_dir = '/root/ros2_ws/data' if os.path.isdir('/root/ros2_ws') else os.path.expanduser('~/morpheus_data')
        self.declare_parameter('base_dir', default_base_dir)
        self.declare_parameter('basename_topic', 'session/basename')
        self.declare_parameter('recording_topic', 'session/recording')
        self.declare_parameter('auto_start', True)
        self.declare_parameter('log_rate_hz', 20.0)
        self.declare_parameter('append', False)
        self.declare_parameter('flush_each_row', False)
        self.declare_parameter('record_csv', True)
        self.declare_parameter('record_bag', False)
        self.declare_parameter('record_all_topics', False)
        self.declare_parameter(
            'excluded_topics',
            [
                '/parameter_events',
                '/rosout',
                '/robot_description',
                '/robot_description_semantic',
                '/tf_static',
            ],
        )

        # Customizable list of recorded ROS topics (relative by default for namespace support)
        default_topics = ['joint_states', 'joy', 'collision/torques', 'ee_pose']
        self.declare_parameter('recorded_topics', default_topics)

        self.base_dir = self.get_parameter('base_dir').value
        basename_topic = self.get_parameter('basename_topic').value
        recording_topic = self.get_parameter('recording_topic').value
        auto_start = bool(self.get_parameter('auto_start').value)
        log_rate_hz = self.get_parameter('log_rate_hz').value
        self.append = self.get_parameter('append').value
        self.flush_each_row = self.get_parameter('flush_each_row').value
        self.record_csv = self.get_parameter('record_csv').value
        self.record_bag = self.get_parameter('record_bag').value
        self.record_all_topics = self.get_parameter('record_all_topics').value
        self.excluded_topics = {
            str(t).strip() for t in (self.get_parameter('excluded_topics').value or []) if str(t).strip()
        }

        raw_topics = self.get_parameter('recorded_topics').value
        if isinstance(raw_topics, str):
            import ast
            try:
                parsed = ast.literal_eval(raw_topics)
                if isinstance(parsed, (list, tuple)):
                    self.recorded_topics = [str(t).strip() for t in parsed if str(t).strip()]
                else:
                    self.recorded_topics = [str(parsed).strip()]
            except Exception:
                self.recorded_topics = [
                    t.strip().strip("'\"") for t in raw_topics.strip("[]").split(",") if t.strip()
                ]
        elif isinstance(raw_topics, (list, tuple)):
            self.recorded_topics = [str(t).strip() for t in raw_topics if str(t).strip()]
        else:
            self.recorded_topics = list(default_topics)

        # Warning when neither recording format is enabled
        if not self.record_csv and not self.record_bag:
            self.get_logger().warn(
                "Neither CSV nor rosbag2 recording is selected (record_csv=False, record_bag=False). "
                "No data will be recorded!"
            )

        os.makedirs(self.base_dir, exist_ok=True)

        self.start_time = self.get_clock().now()
        self.current_basename = None
        self.resolved_basename = None
        self._resolved_for = None
        self._using_fallback_basename = False
        self._csv_rows_written = 0
        self.is_recording = auto_start
        self.csv_file = None
        self.csv_writer = None
        self.lock = threading.Lock()
        self.bag_process = None
        self._topic_subs = {}
        self._topic_msg_types = {}
        self._unresolved_topics = set()

        # Data cache for recorded topics
        self.data_cache: Dict[str, Any] = {}
        for topic in self.recorded_topics:
            self.data_cache[topic] = None

        # Subscriptions for control signals
        latched_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.basename_sub = self.create_subscription(
            String, basename_topic, self.basename_callback, 10
        )
        self.rec_sub = self.create_subscription(
            Bool, recording_topic, self.recording_callback, latched_qos
        )

        # Dynamic subscriptions for recorded topics
        self._setup_topic_subscriptions()

        # Logging timer
        timer_period = 1.0 / max(log_rate_hz, 1.0)
        self.timer = self.create_timer(timer_period, self.log_tick)

        self.get_logger().info(
            f"{node_name} initialized. Logging mode: [CSV={self.record_csv}, Bag={self.record_bag}, AllTopics={self.record_all_topics}]. Target dir: {self.base_dir}"
        )

    def _resolve_topic(self, topic: str) -> str:
        """Resolve a relative, private, or remapped topic name against this node's namespace."""
        clean = topic.strip()
        if not clean:
            return ''
        if hasattr(self, 'resolve_topic_name'):
            try:
                return self.resolve_topic_name(clean)
            except Exception:
                pass
        if clean.startswith('~/'):
            ns = self.get_namespace().rstrip('/')
            sub = clean[2:]
            return f'{ns}/{self.get_name()}/{sub}' if ns else f'/{self.get_name()}/{sub}'
        if not clean.startswith('/'):
            ns = self.get_namespace().rstrip('/')
            return f'{ns}/{clean}' if ns else f'/{clean}'
        return clean

    def _is_topic_excluded(self, topic_name: str) -> bool:
        if topic_name in self.excluded_topics:
            return True
        suffix = '/' + topic_name.strip('/').split('/')[-1]
        return suffix in {'/robot_description', '/robot_description_semantic', '/tf_static'}

    def _discover_all_graph_topics(self):
        """Query ROS graph and append discovered active topics."""
        topic_types = self.get_topic_names_and_types()
        with self.lock:
            resolved_existing = {self._resolve_topic(t) for t in self.recorded_topics if t.strip()}
            for topic_name, type_list in topic_types:
                if not type_list:
                    continue
                if self._is_topic_excluded(topic_name):
                    continue
                if topic_name not in self.recorded_topics and topic_name not in resolved_existing:
                    self.recorded_topics.append(topic_name)
                    resolved_existing.add(topic_name)
                    if topic_name not in self.data_cache:
                        self.data_cache[topic_name] = None

    def _get_msg_type_for_topic(self, topic: str, return_source: bool = False):
        # 1. Query topic types from graph using resolved topic name
        resolved_topic = self._resolve_topic(topic)
        topic_types = dict(self.get_topic_names_and_types())
        matched_types = topic_types.get(resolved_topic) or topic_types.get(topic)
        if matched_types:
            type_str = matched_types[0]
            try:
                msg_cls = get_message(type_str)
                if msg_cls is not None:
                    return (msg_cls, True) if return_source else msg_cls
            except Exception:
                pass

        # 2. Heuristic fallback
        clean = topic.lower()
        inferred = None
        if 'joy' in clean:
            inferred = Joy
        elif 'contactmap' in clean:
            try:
                inferred = get_message('morpheus_msgs/msg/ContactMap')
            except Exception:
                inferred = None
        elif clean.endswith('/contact') or clean == 'contact' or 'contact_info' in clean:
            try:
                inferred = get_message('moveit_msgs/msg/ContactInformation')
            except Exception:
                inferred = None
        elif 'directional_distance' in clean or 'yaw_distance' in clean:
            inferred = Vector3
        elif 'torque' in clean or 'joint' in clean:
            inferred = JointState
        elif 'twist' in clean:
            inferred = TwistStamped
        elif 'wrench' in clean:
            inferred = WrenchStamped
        elif 'pose' in clean or 'target_frame' in clean:
            inferred = PoseStamped
        elif 'commands' in clean:
            inferred = Float64MultiArray
        elif 'distance' in clean:
            inferred = Float64

        if inferred is None:
            self.get_logger().warn(
                f"Could not infer message type for '{topic}'; defaulting to JointState"
            )
            inferred = JointState
        return (inferred, False) if return_source else inferred

    def _subscribe_topic(self, clean_topic: str):
        msg_type, from_graph = self._get_msg_type_for_topic(clean_topic, return_source=True)
        if not from_graph:
            self._unresolved_topics.add(clean_topic)
        else:
            self._unresolved_topics.discard(clean_topic)

        if clean_topic in self._topic_subs and self._topic_msg_types.get(clean_topic) is msg_type:
            return

        old_sub = self._topic_subs.pop(clean_topic, None)
        if old_sub is not None:
            try:
                self.destroy_subscription(old_sub)
            except Exception:
                pass
            if old_sub in self.subs:
                self.subs.remove(old_sub)

        try:
            sub = self.create_subscription(
                msg_type,
                clean_topic,
                lambda msg, t=clean_topic: self._generic_callback(t, msg),
                10
            )
            self.subs.append(sub)
            self._topic_subs[clean_topic] = sub
            self._topic_msg_types[clean_topic] = msg_type
            self.get_logger().info(f"Subscribed to topic '{clean_topic}' as {msg_type.__name__}")
        except Exception as e:
            self.get_logger().warn(f"Failed to subscribe to '{clean_topic}': {e}")

    def _refresh_unresolved_subscriptions(self):
        if not self._unresolved_topics:
            return
        topic_types = dict(self.get_topic_names_and_types())
        for clean_topic in list(self._unresolved_topics):
            resolved = self._resolve_topic(clean_topic)
            if resolved in topic_types or clean_topic in topic_types:
                self._subscribe_topic(clean_topic)

    def _setup_topic_subscriptions(self):
        """Create subscriptions for recorded topics."""
        if self.record_all_topics:
            self._discover_all_graph_topics()

        self.subs = []
        self._topic_subs = {}
        self._topic_msg_types = {}
        self._unresolved_topics = set()
        for topic in self.recorded_topics:
            clean_topic = topic.strip()
            if not clean_topic:
                continue
            self._subscribe_topic(clean_topic)

    def _generic_callback(self, topic: str, msg):
        with self.lock:
            self.data_cache[topic] = msg

    def init_csv_file(self):
        # If record_all_topics is enabled, refresh discovered topics before opening file
        if self.record_all_topics:
            with self.lock:
                prev_count = len(self.recorded_topics)
            self._discover_all_graph_topics()
            with self.lock:
                new_topics = list(self.recorded_topics[prev_count:])
            for topic in new_topics:
                clean_topic = topic.strip()
                if clean_topic:
                    self._subscribe_topic(clean_topic)
        self._refresh_unresolved_subscriptions()

        if self.record_csv:
            with self.lock:
                if self.csv_file:
                    self.csv_file.close()

                resolved_name = self._get_resolved_basename()
                csv_path = os.path.join(self.base_dir, f"{resolved_name}.csv")
                file_exists = os.path.isfile(csv_path)
                mode = 'a' if self.append and file_exists else 'w'
                self.csv_file = open(csv_path, mode=mode, newline='')
                self.csv_writer = csv.writer(self.csv_file)
                self._csv_rows_written = 0

                if mode == 'w':
                    header = ['timestamp']
                    for topic in self.recorded_topics:
                        col_name = topic.strip('/').replace('/', '_')
                        header.append(col_name)

                    self.csv_writer.writerow(header)
                    self.csv_file.flush()

        # Start rosbag2 recording if requested
        if self.record_bag:
            self._start_bag_recording()

    def _default_fallback_basename(self) -> str:
        ns = self.get_namespace().strip('/').replace('/', '_')
        prefix = f"{ns}_" if ns else ""
        ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        return f"{prefix}session_log_{ts}"

    def _get_resolved_basename(self) -> str:
        requested = self.current_basename or self._default_fallback_basename()
        safe_name = os.path.basename(requested).replace('..', '_')
        if self.resolved_basename is not None and self._resolved_for == safe_name:
            return self.resolved_basename

        candidate = safe_name
        if not self.append:
            suffix = 1
            while (
                os.path.exists(os.path.join(self.base_dir, f"{candidate}.csv"))
                or os.path.exists(os.path.join(self.base_dir, f"{candidate}_bag"))
            ):
                candidate = f"{safe_name}_{suffix}"
                suffix += 1
        self._resolved_for = safe_name
        self.resolved_basename = candidate
        return candidate

    def _stop_bag_recording(self):
        if self.bag_process:
            try:
                pgid = os.getpgid(self.bag_process.pid)
                os.killpg(pgid, signal.SIGINT)
                self.bag_process.wait(timeout=5.0)
            except Exception:
                try:
                    self.bag_process.terminate()
                    self.bag_process.wait(timeout=2.0)
                except Exception:
                    try:
                        self.bag_process.kill()
                        self.bag_process.wait(timeout=1.0)
                    except Exception:
                        pass
            self.bag_process = None

    def _start_bag_recording(self):
        if not self.record_bag:
            return

        self._stop_bag_recording()

        resolved_name = self._get_resolved_basename()
        bag_path = os.path.join(self.base_dir, f"{resolved_name}_bag")
        if self.record_all_topics:
            cmd = ['ros2', 'bag', 'record', '-a', '-o', bag_path]
            self.get_logger().info(f"Started rosbag2 recording (all topics: -a) to {bag_path}")
        else:
            with self.lock:
                configured_topics = list(self.recorded_topics)
            topics_to_bag = []
            for t in configured_topics:
                resolved = self._resolve_topic(t)
                if resolved and resolved not in topics_to_bag:
                    topics_to_bag.append(resolved)
            if not topics_to_bag:
                self.get_logger().warn("No valid topics configured for rosbag2 recording; skipping bag start.")
                return
            cmd = ['ros2', 'bag', 'record', '-o', bag_path, '--topics'] + topics_to_bag
            self.get_logger().info(f"Started rosbag2 recording ({len(topics_to_bag)} topics: {topics_to_bag}) to {bag_path}")

        try:
            self.bag_process = subprocess.Popen(
                cmd,
                start_new_session=True,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.PIPE
            )
            ret = self.bag_process.poll()
            if ret is not None and ret != 0:
                err = self.bag_process.stderr.read().decode(errors='replace').strip()
                self.get_logger().error(f"rosbag2 exited immediately with code {ret}: {err}")
                self.bag_process = None
            else:
                def _drain_stderr(proc):
                    stderr_lines = []
                    try:
                        for raw_line in proc.stderr:
                            line = raw_line.decode(errors='replace').strip()
                            if line:
                                stderr_lines.append(line)
                                self.get_logger().debug(f"[rosbag2] {line}")
                        ret_code = proc.wait()
                        if ret_code not in (0, -signal.SIGINT, -signal.SIGTERM) and self.bag_process is proc:
                            tail = " | ".join(stderr_lines[-5:])
                            self.get_logger().error(
                                f"rosbag2 exited unexpectedly with code {ret_code}: {tail}"
                            )
                    except Exception:
                        pass

                threading.Thread(
                    target=_drain_stderr, args=(self.bag_process,), daemon=True
                ).start()
        except Exception as e:
            self.get_logger().error(f"Failed to start rosbag2: {e}")

    def basename_callback(self, msg: String):
        new_name = os.path.basename(msg.data.strip()).replace('..', '_')
        if new_name and new_name != self.current_basename:
            if self._using_fallback_basename and self._csv_rows_written == 0:
                old_resolved = self.resolved_basename
                with self.lock:
                    if self.csv_file:
                        self.csv_file.close()
                        self.csv_file = None
                        self.csv_writer = None
                if old_resolved:
                    old_csv = os.path.join(self.base_dir, f"{old_resolved}.csv")
                    if os.path.isfile(old_csv):
                        try:
                            os.remove(old_csv)
                        except OSError:
                            pass
            self._using_fallback_basename = False
            self.current_basename = new_name
            self.resolved_basename = None
            self._resolved_for = None
            if self.is_recording:
                self.init_csv_file()

    def recording_callback(self, msg: Bool):
        was_recording = self.is_recording
        self.is_recording = msg.data
        if not self.is_recording and self.bag_process is not None:
            self._stop_bag_recording()
        elif self.is_recording and not was_recording:
            # Force a fresh incremented trial name on resume to avoid rosbag2 dir collision
            self.resolved_basename = None
            self._resolved_for = None
            with self.lock:
                if self.csv_file:
                    self.csv_file.close()
                    self.csv_file = None
                    self.csv_writer = None

    def _format_msg_for_csv(self, msg) -> str:
        if msg is None:
            return ""
        if isinstance(msg, JointState):
            pos = ";".join(f"{v:.4f}" for v in msg.position) if msg.position else ""
            eff = ";".join(f"{v:.4f}" for v in msg.effort) if msg.effort else ""
            return f"pos:[{pos}]|eff:[{eff}]"
        elif isinstance(msg, Joy):
            axes = ";".join(f"{v:.4f}" for v in msg.axes) if msg.axes else ""
            btns = ";".join(str(v) for v in msg.buttons) if msg.buttons else ""
            return f"axes:[{axes}]|btns:[{btns}]"
        elif isinstance(msg, PoseStamped):
            p = msg.pose.position
            o = msg.pose.orientation
            return f"{p.x:.4f};{p.y:.4f};{p.z:.4f};{o.x:.4f};{o.y:.4f};{o.z:.4f};{o.w:.4f}"
        elif isinstance(msg, TwistStamped):
            lin = msg.twist.linear
            ang = msg.twist.angular
            return f"{lin.x:.4f};{lin.y:.4f};{lin.z:.4f};{ang.x:.4f};{ang.y:.4f};{ang.z:.4f}"
        elif isinstance(msg, WrenchStamped):
            f = msg.wrench.force
            t = msg.wrench.torque
            return f"{f.x:.4f};{f.y:.4f};{f.z:.4f};{t.x:.4f};{t.y:.4f};{t.z:.4f}"
        elif isinstance(msg, Vector3):
            return f"{msg.x:.4f};{msg.y:.4f};{msg.z:.4f}"
        elif isinstance(msg, Float64MultiArray):
            return ";".join(f"{v:.4f}" for v in msg.data)
        elif isinstance(msg, Float64):
            return f"{msg.data:.4f}"
        elif isinstance(msg, String):
            return msg.data.replace('\n', ' ')
        elif isinstance(msg, Bool):
            return str(msg.data)
        elif hasattr(msg, 'data'):
            data_val = getattr(msg, 'data')
            if isinstance(data_val, (list, tuple)):
                return ";".join(f"{v:.4f}" if isinstance(v, float) else str(v) for v in data_val)
            return str(data_val).replace('\n', ' ')
        else:
            return str(msg).replace('\n', ' ').replace('\r', '')

    def log_tick(self):
        self._refresh_unresolved_subscriptions()

        if not self.is_recording:
            return

        if self.current_basename is None:
            if (self.get_clock().now() - self.start_time).nanoseconds * 1e-9 < 2.5:
                return
            self._using_fallback_basename = True
            self.current_basename = self._default_fallback_basename()

        if self.record_csv:
            if self.csv_file is None:
                self.init_csv_file()
                if self.csv_file is None:
                    return
        elif self.record_bag and self.bag_process is None:
            self._start_bag_recording()
            return

        if not self.record_csv:
            return

        now = self.get_clock().now().nanoseconds * 1e-9

        row = [f"{now:.4f}"]

        # Formatted data for each configured topic
        with self.lock:
            topics_snapshot = list(self.recorded_topics)
            cache_snapshot = [self.data_cache.get(topic) for topic in topics_snapshot]
        for msg in cache_snapshot:
            row.append(self._format_msg_for_csv(msg))

        with self.lock:
            if self.csv_writer:
                self.csv_writer.writerow(row)
                self._csv_rows_written += 1
                if self.flush_each_row:
                    self.csv_file.flush()

    def destroy_node(self):
        with self.lock:
            self.csv_writer = None
            if self.csv_file:
                self.csv_file.close()
                self.csv_file = None
        self._stop_bag_recording()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = DataRecorder()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
