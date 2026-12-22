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
The same move's plan: what it sends, before anything is sent.

The move is the course's evidence that one application drives every
backend, so it has to be a move every backend can make: inside every
limit with a margin, inside the real setup's range, slow, and clear of
the table. These run with no robot and no rclpy. The kinematics half
needs the SO-101's description and skips without it.
"""

import math
import types
import xml.etree.ElementTree as ET

import pytest
from threevn_control import same_move as sm

#: The real SO-101's folded rest (so101_follower.yaml, hardware.feetech.resting).
REST = [0.0, -1.827, 1.569, 1.341, 1.582]

#: Wide limits, so a test fails on the thing it is about and no other.
WIDE = [(-3.0, 3.0)] * 5


def test_the_move_starts_and_ends_at_start_and_at_rest():
    """Every joint leaves START from rest and comes back to it at rest."""
    points = sm.move_points()
    for t, q, v in (points[0], points[-1]):
        assert q == pytest.approx(list(sm.START), abs=1e-9)
        assert v == pytest.approx([0.0] * 5, abs=1e-9)
    assert points[-1][0] == pytest.approx(sm.MOVE_SECONDS)


def test_every_joint_moves_and_none_faster_than_the_peak():
    """A joint that does not move compares nothing; one too fast meets the cap."""
    points = sm.move_points()
    for j in range(5):
        travel = max(q[j] for _, q, _ in points) - min(q[j] for _, q, _ in points)
        assert travel > 0.1, f'joint {j} hardly moves'
    assert max(max(abs(s) for s in v) for _, _, v in points) <= sm.PEAK_SPEED
    # Well under the real hardware's 0.5 rad/s cap, so the cap shapes nothing.
    assert sm.PEAK_SPEED < 0.5


def test_the_velocities_are_the_positions_derivative():
    """What is sent as a velocity is how fast the position actually changes."""
    for t in (0.7, 3.1, 8.9):
        q0, _ = sm.move_point(t - 1e-5)
        q1, _ = sm.move_point(t + 1e-5)
        _, v = sm.move_point(t)
        assert v == pytest.approx([(b - a) / 2e-5 for a, b in zip(q0, q1)], abs=1e-6)


def test_the_check_passes_the_move_and_catches_a_joint_too_near_its_limit():
    """The check is the move's gate; it must be able to say no."""
    assert sm.check(sm.move_points(), WIDE) == []
    tight = list(WIDE)
    tight[1] = (-0.65, 3.0)      # START's lift is -0.6: inside the 0.05 margin
    problems = sm.check(sm.move_points(), tight)
    assert problems and 'joint 1' in problems[0]


def test_the_check_catches_the_setups_range_speed_and_the_table():
    """Each of the other three things the check is for, failing alone."""
    setup = [None, None, None, None, (-0.1, 0.1)]        # roll goes to 0.6
    assert any('this setup allows' in p for p in sm.check(sm.move_points(), WIDE, setup))
    fast = [(0.0, [0.0] * 5, [0.0, sm.PEAK_SPEED * 2, 0.0, 0.0, 0.0])]
    assert any('rad/s' in p for p in sm.check(fast, WIDE))
    assert any('over the table' in p
               for p in sm.check(sm.move_points(), WIDE, height=lambda q: 0.006))


def test_an_approach_may_start_inside_the_margin_but_not_go_deeper():
    """
    An arm resting inside its lift's margin may leave it, not go further.

    The real lift rested 0.02 inside it with the stock gripper (2026-12-09).
    Without `origin` the approach from such a rest would be refused; with
    it, a point deeper than the rest still is.
    """
    limits = list(WIDE)
    limits[1] = (REST[1] - 0.03, 3.0)          # the rest 0.02 inside the 0.05 margin
    legs = sm.approach_legs(REST)
    assert sm.check(legs[0], limits) != []
    for leg in legs:
        assert sm.check(leg, limits, origin=REST) == []
    deeper = [(0.0, [0.0, REST[1] - 0.02, 1.0, 1.0, 1.0], [0.0] * 5)]
    assert sm.check(deeper, limits, origin=REST) != []


def test_an_approach_may_start_near_the_table_but_not_go_nearer():
    """
    Folded with the wrist camera mount on, the jaw rests 14 mm over the table.

    Under the floor, an approach from there is allowed by `origin`; a point
    lower than where it started still is not.
    """
    def height(q):                 # a stand-in: the lift alone sets the height
        return 0.014 + 0.1 * (q[1] - REST[1])
    legs = sm.approach_legs(REST)
    assert sm.check(legs[0], WIDE, height=height) != []
    for leg in legs:
        assert sm.check(leg, WIDE, height=height, origin=REST) == []
    lower = [(0.0, [0.0, REST[1] - 0.05, 1.0, 1.0, 1.0], [0.0] * 5)]
    assert sm.check(lower, WIDE, height=height, origin=REST) != []


def test_from_the_rest_the_elbow_moves_alone_first():
    """The tuck: the forearm swings up before the shoulder lifts anything."""
    tuck, rise = sm.approach_legs(REST)
    for _, q, _ in tuck:
        assert [q[0], q[1], q[3], q[4]] == pytest.approx([REST[0], REST[1], REST[3], REST[4]])
    assert tuck[-1][1][2] == pytest.approx(sm.TUCK_ELBOW)
    assert rise[-1][1] == pytest.approx(list(sm.START))
    for leg in (tuck, rise):
        assert leg[0][2] == pytest.approx([0.0] * 5, abs=1e-9)
        assert leg[-1][2] == pytest.approx([0.0] * 5, abs=1e-9)
        assert max(max(abs(s) for s in v) for _, _, v in leg) <= sm.APPROACH_SPEED + 1e-9


def test_from_zero_there_is_one_leg_and_none_from_start():
    """A simulated arm starts at zero, and from START there is nothing to do."""
    assert len(sm.approach_legs([0.0] * 5)) == 1
    assert sm.approach_legs(list(sm.START)) == []
    assert sm.return_legs(list(sm.START)) == []


def test_the_way_back_ends_just_above_the_rest_not_on_it():
    """Nothing is driven onto its stop; a stopped stack lets it settle there."""
    legs = sm.return_legs(REST)
    assert legs[0][0][1] == pytest.approx(list(sm.START))
    end = legs[-1][-1][1]
    assert end[1] == pytest.approx(sm.FOLD_ABOVE[1]) and end[1] > REST[1]
    assert end[2] <= REST[2] and end[3] <= REST[3]
    # The approach reversed: the shoulder comes down with the elbow
    # tucked, and the elbow unfolds last.
    assert legs[0][-1][1][2] == pytest.approx(sm.TUCK_ELBOW)
    assert legs[-1][0][1][1] == pytest.approx(end[1])


def test_the_setup_range_is_read_from_the_description():
    """min_rad/max_rad on a joint's params, or None where there are none."""
    xml = ('<robot><ros2_control name="a" type="system"><hardware/>'
           '<joint name="a"><param name="min_rad">-1.2</param>'
           '<param name="max_rad">1.3</param></joint>'
           '<joint name="b"><param name="id">2</param></joint></ros2_control>'
           '<joint name="a" type="revolute"/></robot>')
    robot = types.SimpleNamespace(_description=xml)
    assert sm._setup_range(robot, ['a', 'b']) == [(-1.2, 1.3), None]


def test_a_recording_has_its_backend_and_columns(tmp_path):
    """The file compare_moves reads: a commented header, then t, ref_*, meas_*."""
    path = sm.write_recording(tmp_path, 'mock', ['a', 'b'],
                              [(0.0, 1.0, 2.0, 1.1, 2.1)], 0, 'ok')
    assert path.name.startswith('mock-') and path.suffix == '.csv'
    lines = path.read_text().splitlines()
    assert '# backend: mock' in lines
    assert 't,ref_a,ref_b,meas_a,meas_b' in lines


def test_check_mode_sends_nothing(capsys):
    """--check prints the plan and needs no robot."""
    assert sm.main(['--backend', 'mock', '--check']) == 0
    assert 'peak' in capsys.readouterr().out


# -- against the real arm's description ---------------------------------

def _so101(target):
    from threevn_robot_description import describe as describing
    cfg = describing.load_profile('so101_follower')
    if not (describing.vendor_root() / cfg['description']['urdf']).exists():
        pytest.skip('the SO-101 description has not been fetched; run `make so101-fetch`')
    urdf = describing.describe('so101_follower', target=target)
    root = ET.fromstring(urdf)
    joints = cfg['arm']['joints']
    limits = []
    for name in joints:
        limit = root.find(f"joint[@name='{name}']/limit")
        limits.append((float(limit.get('lower')), float(limit.get('upper'))))
    return urdf, joints, limits, cfg['arm']['tool_frame']


@pytest.mark.parametrize('target,here', [
    ('gz', [0.0] * 5),
    ('feetech', REST),
])
def test_the_whole_plan_passes_on_the_so101(target, here):
    """
    The plan the arm will be sent passes the same check same_move makes.

    On gz from zero, where the simulated arm starts; on the real arm's
    description from its folded rest, with the clamp's range and the
    height of every joint of the arm over the table.
    """
    from threevn_control.kinematics import forward_kinematics, parent_map
    urdf, joints, limits, tool = _so101(target)
    setup = sm._setup_range(types.SimpleNamespace(_description=urdf), joints)
    if target == 'feetech':
        assert setup[0] is not None, 'the clamp should narrow the pan'
    parents = parent_map(urdf)
    links = sm._arm_links(parents, tool)

    def height(q):
        frames = dict(zip(joints, q))
        return min(forward_kinematics(parents, frames, target=link)[2, 3] for link in links)

    problems = sm.check(sm.move_points(), limits, setup, height)
    for leg in sm.approach_legs(here) + sm.return_legs(here):
        problems += sm.check(leg, limits, setup, height, origin=here)
    assert problems == []
    lowest = min(height(q) for _, q, _ in sm.move_points())
    assert lowest > 0.05, f'the move passes {lowest * 1000:.0f} mm over the table'
    assert not math.isnan(lowest)
