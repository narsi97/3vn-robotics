# Copyright 2026 3VN Systems
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.


"""
compare_moves: the numbers in the report are the numbers in the files.

Synthetic recordings with a known lag and a known offset, so each figure
the report prints can be checked against what was put in.
"""

import math

import pytest
from threevn_control import compare_moves as cm


def _recording(tmp_path, name, lag=0.0, offset=0.0, step=0.01, seconds=6.0):
    """One joint following a sine `lag` seconds late and `offset` rad off."""
    path = tmp_path / f'{name}.csv'
    lines = ['# same_move recording', f'# backend: {name}', '# date: today',
             '# result: 0 ok', 't,ref_a,ref_still,meas_a,meas_still']
    for i in range(int(round(seconds / step)) + 1):
        t = i * step
        ref = 0.5 * math.sin(t)
        meas = 0.5 * math.sin(t - lag) + offset
        lines.append(f'{t:.4f},{ref:.6f},0.2,{meas:.6f},0.2')
    path.write_text('\n'.join(lines) + '\n')
    return path


def test_a_recording_reads_back_with_its_meta_and_columns(tmp_path):
    rec = cm.read_recording(_recording(tmp_path, 'mock'))
    assert rec['meta']['backend'] == 'mock' and rec['joints'] == ['a', 'still']
    assert len(rec['t']) == 601 and rec['ref']['still'][0] == 0.2


def test_a_file_that_is_not_a_recording_is_refused(tmp_path):
    bad = tmp_path / 'bad.csv'
    bad.write_text('x,y\n1,2\n')
    with pytest.raises(ValueError, match='not a same_move recording'):
        cm.read_recording(bad)
    mismatched = tmp_path / 'mismatched.csv'
    mismatched.write_text('t,ref_a,meas_b\n0,1,1\n')
    with pytest.raises(ValueError, match='different joints'):
        cm.read_recording(mismatched)


def test_interpolation_is_linear_and_says_none_outside():
    assert cm.interpolate([0.0, 1.0], [0.0, 2.0], 0.25) == pytest.approx(0.5)
    assert cm.interpolate([0.0, 1.0], [0.0, 2.0], 1.5) is None


def test_a_known_lag_is_found(tmp_path):
    """60 ms late is reported as 60 ms, to the 2 ms step."""
    rec = cm.read_recording(_recording(tmp_path, 'late', lag=0.06))
    stats = cm.joint_stats(rec, 'a')
    assert stats['lag'] == pytest.approx(0.06, abs=cm.LAG_STEP)
    assert stats['rms'] > 0.01


def test_an_exact_follower_has_no_error_and_no_lag(tmp_path):
    rec = cm.read_recording(_recording(tmp_path, 'exact'))
    stats = cm.joint_stats(rec, 'a')
    assert stats['lag'] == 0.0 and stats['rms'] < 1e-5 and stats['settle'] < 1e-5


def test_a_joint_that_does_not_move_has_no_lag_to_find(tmp_path):
    rec = cm.read_recording(_recording(tmp_path, 'still'))
    assert cm.joint_stats(rec, 'still')['lag'] is None


def test_an_offset_is_its_own_size_everywhere(tmp_path):
    """0.01 rad off throughout: RMS and worst are both 0.01."""
    rec = cm.read_recording(_recording(tmp_path, 'off', offset=0.01))
    stats = cm.joint_stats(rec, 'a')
    assert stats['rms'] == pytest.approx(0.01, abs=1e-5)
    assert stats['worst'] == pytest.approx(0.01, abs=1e-5)


def test_apart_compares_the_two_measurements(tmp_path):
    a = cm.read_recording(_recording(tmp_path, 'a'))
    b = cm.read_recording(_recording(tmp_path, 'b', offset=0.02))
    apart = cm.between(a, b, 'a')
    assert apart['rms'] == pytest.approx(0.02, abs=1e-5)


def test_the_report_names_both_and_every_shared_joint(tmp_path):
    out = tmp_path / 'report.md'
    assert cm.main([str(_recording(tmp_path, 'mock')),
                    str(_recording(tmp_path, 'real', lag=0.05)),
                    '--out', str(out)]) == 0
    report = out.read_text()
    assert report.startswith('# The same move: mock and real')
    assert '| a |' in report and '| still |' in report
    assert '50 ms' in report
    assert 'never more than' in report
