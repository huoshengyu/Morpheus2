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

import argparse
import csv
import os
import re
from typing import Dict, List, Optional, Tuple

import matplotlib.animation as animation
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation as R


class Analysis:
    """Offline analyzer and 3D visualizer for morpheus_data synchronized CSV logs."""

    def __init__(self, filename: Optional[str] = None, out_dir: Optional[str] = None):
        if out_dir is None:
            out_dir = (
                '/root/ros2_ws/data/analysis'
                if os.path.isdir('/root/ros2_ws')
                else os.path.expanduser('~/morpheus_analysis')
            )
        self.filename = filename
        self.out_dir = out_dir
        self.headers: List[str] = []
        self.rows: List[Dict[str, str]] = []
        self.timestamps: np.ndarray = np.array([], dtype=np.float64)
        if filename is not None:
            self.read(filename)

    def read(self, filename: str) -> None:
        self.filename = filename
        with open(filename, 'r', newline='') as f:
            reader = csv.DictReader(f)
            self.headers = list(reader.fieldnames or [])
            self.rows = list(reader)

        if 'timestamp' in self.headers and self.rows:
            t_raw = np.array(
                [float(r['timestamp']) if r.get('timestamp') else np.nan for r in self.rows],
                dtype=np.float64,
            )
            valid = ~np.isnan(t_raw)
            if np.any(valid):
                t0 = t_raw[valid][0]
                self.timestamps = t_raw - t0
            else:
                self.timestamps = np.arange(len(self.rows), dtype=np.float64)
        else:
            self.timestamps = np.arange(len(self.rows), dtype=np.float64)

    @staticmethod
    def _parse_joint_state_cell(cell: Optional[str]) -> Tuple[List[float], List[float]]:
        pos: List[float] = []
        eff: List[float] = []
        if not cell:
            return pos, eff
        pos_match = re.search(r'pos:\[([^\]]*)\]', cell)
        eff_match = re.search(r'eff:\[([^\]]*)\]', cell)
        if pos_match and pos_match.group(1):
            pos = [float(v) for v in pos_match.group(1).split(';') if v]
        if eff_match and eff_match.group(1):
            eff = [float(v) for v in eff_match.group(1).split(';') if v]
        return pos, eff

    @staticmethod
    def _parse_joy_cell(cell: Optional[str]) -> Tuple[List[float], List[int]]:
        axes: List[float] = []
        btns: List[int] = []
        if not cell:
            return axes, btns
        axes_match = re.search(r'axes:\[([^\]]*)\]', cell)
        btns_match = re.search(r'btns:\[([^\]]*)\]', cell)
        if axes_match and axes_match.group(1):
            axes = [float(v) for v in axes_match.group(1).split(';') if v]
        if btns_match and btns_match.group(1):
            btns = [int(float(v)) for v in btns_match.group(1).split(';') if v]
        return axes, btns

    @staticmethod
    def _parse_pose_cell(cell: str) -> Optional[np.ndarray]:
        if not cell:
            return None
        parts = [float(v) for v in cell.split(';') if v]
        if len(parts) != 7:
            return None
        return np.array(parts, dtype=np.float64)

    def plot(self, save: bool = False, show: bool = True) -> None:
        if not self.rows:
            print('No data rows to plot. Run read(filename) first.')
            return

        t = self.timestamps
        animations = []

        # 1. Plot scalar numeric columns (e.g., collision distance, goal cost)
        scalar_cols = []
        for col in self.headers:
            if col == 'timestamp':
                continue
            sample = next((r[col] for r in self.rows if r.get(col)), '')
            if sample:
                try:
                    float(sample)
                    scalar_cols.append(col)
                except ValueError:
                    pass

        if scalar_cols:
            fig = plt.figure('Scalar Metrics')
            for col in scalar_cols:
                vals = []
                for r in self.rows[:len(t)]:
                    raw = r.get(col, '')
                    if raw:
                        try:
                            vals.append(float(raw))
                        except ValueError:
                            vals.append(np.nan)
                    else:
                        vals.append(np.nan)
                plt.plot(t[:len(vals)], vals, label=col)
            plt.xlabel('Time (s)')
            plt.legend(loc='best')
            plt.tight_layout()
            if save:
                self.save_figure(fig, 'scalar_metrics.png')

        # 2. Plot joint states & collision torques (pos:[...]|eff:[...] payloads)
        joint_state_cols = [
            c for c in self.headers if c.endswith('joint_states') or c.endswith('torques')
        ]
        for col in joint_state_cols:
            is_torque = col.endswith('torques')
            field_idx = 1 if is_torque else 0
            parsed = [self._parse_joint_state_cell(r.get(col, ''))[field_idx] for r in self.rows]
            max_joints = max((len(p) for p in parsed), default=0)
            if max_joints > 0:
                mat = np.full((len(parsed), max_joints), np.nan)
                for idx, p in enumerate(parsed):
                    mat[idx, :len(p)] = p
                fig_title = f'Collision Torques ({col})' if is_torque else f'Joint Positions ({col})'
                fig = plt.figure(fig_title)
                for j in range(max_joints):
                    plt.plot(t[:len(mat)], mat[:, j], label=f'joint_{j}')
                plt.xlabel('Time (s)')
                plt.ylabel('Torque (Nm)' if is_torque else 'Position (rad)')
                plt.legend(loc='best')
                plt.tight_layout()
                if save:
                    self.save_figure(fig, f'{col}.png')

        # 2b. Plot joystick axes (axes:[...]|btns:[...] payloads)
        joy_cols = [c for c in self.headers if c == 'joy' or c.endswith('_joy')]
        for col in joy_cols:
            parsed = [self._parse_joy_cell(r.get(col, ''))[0] for r in self.rows]
            max_axes = max((len(p) for p in parsed), default=0)
            if max_axes > 0:
                mat = np.full((len(parsed), max_axes), np.nan)
                for idx, p in enumerate(parsed):
                    mat[idx, :len(p)] = p
                fig = plt.figure(f'Joy Axes ({col})')
                for a in range(max_axes):
                    plt.plot(t[:len(mat)], mat[:, a], label=f'axis_{a}')
                plt.xlabel('Time (s)')
                plt.ylabel('Normalized Axis')
                plt.legend(loc='best')
                plt.tight_layout()
                if save:
                    self.save_figure(fig, f'{col}_axes.png')

        # 3. Plot 3D pose trajectories from ee_pose and target_frame columns
        ee_pose_cols = [
            c for c in self.headers if c.endswith('ee_pose') or c.endswith('target_frame')
        ]
        for col in ee_pose_cols:
            poses = [self._parse_pose_cell(r.get(col, '')) for r in self.rows]
            valid = [p for p in poses if p is not None]
            if not valid:
                continue
            pose_arr = np.array(valid, dtype=np.float64)
            step = max(1, len(pose_arr) // 200)
            pose_arr = pose_arr[::step]
            positions = pose_arr[:, :3]
            quats = pose_arr[:, 3:]

            fig = plt.figure(f'End-Effector Trajectory ({col})')
            ax = fig.add_subplot(projection='3d')
            pos_line = ax.plot([], [], [], color='black')[0]
            axis_lines = [ax.plot([], [], [], color=c)[0] for c in ('red', 'green', 'blue')]

            margin = 0.05
            ax.set_xlim(positions[:, 0].min() - margin, positions[:, 0].max() + margin)
            ax.set_ylim(positions[:, 1].min() - margin, positions[:, 1].max() + margin)
            ax.set_zlim(positions[:, 2].min() - margin, positions[:, 2].max() + margin)
            ax.set_xlabel('X (m)')
            ax.set_ylabel('Y (m)')
            ax.set_zlabel('Z (m)')

            norms = np.linalg.norm(quats, axis=1)
            valid_quats = norms > 1e-9
            rot_mats = np.repeat(np.eye(3)[None, :, :], len(quats), axis=0)
            if np.any(valid_quats):
                rot_mats[valid_quats] = R.from_quat(quats[valid_quats]).as_matrix()

            def update_frame(
                frame_idx,
                pos_line=pos_line,
                axis_lines=axis_lines,
                positions=positions,
                rot_mats=rot_mats,
            ):
                i = max(1, frame_idx + 1)
                pos_line.set_data(positions[:i, 0], positions[:i, 1])
                pos_line.set_3d_properties(positions[:i, 2])
                origin = positions[i - 1]
                scale = 0.05
                for axis_idx, line in enumerate(axis_lines):
                    end = origin + rot_mats[i - 1, :, axis_idx] * scale
                    seg = np.vstack([origin, end])
                    line.set_data(seg[:, 0], seg[:, 1])
                    line.set_3d_properties(seg[:, 2])
                return [pos_line, *axis_lines]

            ani = animation.FuncAnimation(fig, update_frame, frames=len(positions), interval=50, repeat=False)
            animations.append(ani)
            if save:
                self.save_animation(ani, f'{col}.mp4')

        if show:
            plt.show()
        else:
            plt.close('all')

    def save_figure(self, fig: plt.Figure, out_name: str) -> None:
        os.makedirs(self.out_dir, exist_ok=True)
        out_path = os.path.join(self.out_dir, out_name)
        fig.savefig(out_path, dpi=150)
        print(f'Saved plot to {out_path}')

    def save_animation(self, ani: animation.FuncAnimation, out_name: str = 'trajectory.mp4') -> None:
        os.makedirs(self.out_dir, exist_ok=True)
        out_path = os.path.join(self.out_dir, out_name)
        writer = animation.FFMpegWriter(fps=10)
        ani.save(out_path, writer=writer)
        print(f'Saved animation to {out_path}')


def main() -> None:
    parser = argparse.ArgumentParser(description='Analyze and plot Morpheus2 CSV recordings.')
    parser.add_argument('filename', help='Path to recorded CSV file')
    parser.add_argument('--save', action='store_true', help='Save plots (PNG) and 3D animation (MP4)')
    parser.add_argument('--no-show', action='store_true', help='Skip interactive matplotlib window')
    default_out_dir = (
        '/root/ros2_ws/data/analysis'
        if os.path.isdir('/root/ros2_ws')
        else os.path.expanduser('~/morpheus_analysis')
    )
    parser.add_argument(
        '--out-dir',
        default=default_out_dir,
        help='Output directory for saved animations',
    )
    args = parser.parse_args()

    analysis = Analysis(args.filename, out_dir=args.out_dir)
    analysis.plot(save=args.save, show=not args.no_show)


if __name__ == '__main__':
    main()
