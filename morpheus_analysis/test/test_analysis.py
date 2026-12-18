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
import subprocess
import tempfile

os.environ.setdefault('MPLBACKEND', 'Agg')

from ament_index_python.packages import get_package_prefix

SCRIPTS_DIR = os.path.join(os.path.dirname(os.path.dirname(__file__)), 'scripts')


def _load_analysis_module():
    spec = importlib.util.spec_from_file_location('analysis', os.path.join(SCRIPTS_DIR, 'analysis.py'))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _write_sample_csv(path):
    with open(path, 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow([
            'timestamp',
            'ur5e_joint_states',
            'ur5e_joy',
            'ur5e_collision_torques',
            'ur5e_ee_pose',
            'ur5e_collision_nearest_distance',
        ])
        writer.writerow([
            '100.0000',
            'pos:[0.0000;-1.5700]|eff:[0.0000;0.1000]',
            'axes:[0.1000;-0.2000]|btns:[0;1]',
            'pos:[]|eff:[0.5000;-1.2000]',
            '0.1000;0.2000;0.3000;0.0000;0.0000;0.0000;1.0000',
            '0.1200',
        ])
        writer.writerow([
            '100.0500',
            'pos:[0.0500;-1.5000]|eff:[0.0000;0.2000]',
            'axes:[0.2000;-0.1000]|btns:[0;0]',
            'pos:[]|eff:[0.3000;-0.8000]',
            '0.1200;0.2100;0.3100;0.0000;0.0000;0.0000;1.0000',
            '0.0900',
        ])
        writer.writerow([
            '100.1000',
            'pos:[0.1000;-1.4500]|eff:[0.0000;0.3000]',
            'axes:[0.0000;0.0000]|btns:[0;0]',
            'pos:[]|eff:[0.1000;-0.4000]',
            '0.1400;0.2200;0.3200;0.0000;0.0000;0.0000;1.0000',
            '0.0700',
        ])


def test_python_analysis_reads_and_plots_headlessly():
    analysis_mod = _load_analysis_module()
    with tempfile.TemporaryDirectory() as tmpdir:
        csv_path = os.path.join(tmpdir, 'sample.csv')
        _write_sample_csv(csv_path)

        analyzer = analysis_mod.Analysis(csv_path, out_dir=tmpdir)
        assert len(analyzer.rows) == 3
        assert len(analyzer.timestamps) == 3
        assert abs(analyzer.timestamps[-1] - 0.1) < 1e-6
        _, eff = analyzer._parse_joint_state_cell(analyzer.rows[0]['ur5e_collision_torques'])
        assert eff == [0.5, -1.2]
        axes, btns = analyzer._parse_joy_cell(analyzer.rows[0]['ur5e_joy'])
        assert axes == [0.1, -0.2]
        assert btns == [0, 1]
        analyzer.plot(save=False, show=False)


def test_cpp_analysis_node_generates_summary():
    pkg_prefix = get_package_prefix('morpheus_analysis')
    exe_path = os.path.join(pkg_prefix, 'lib', 'morpheus_analysis', 'morpheus_analysis')
    assert os.path.isfile(exe_path), f'Executable not found at {exe_path}'

    with tempfile.TemporaryDirectory() as tmpdir:
        csv_path = os.path.join(tmpdir, 'trial_01.csv')
        _write_sample_csv(csv_path)

        res = subprocess.run([exe_path, csv_path], capture_output=True, text=True, check=True)
        assert res.returncode == 0

        out_csv = os.path.join(tmpdir, 'analyze_trial_01.csv')
        assert os.path.isfile(out_csv)
        with open(out_csv, 'r', newline='') as f:
            content = f.read()
        assert 'row_count,3' in content
        assert 'column_count,6' in content
        assert 'ur5e_ee_pose,3' in content
