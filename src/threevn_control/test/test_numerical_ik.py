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
Tests for the numerical inverse kinematics.

The load-bearing test is again the ROUND TRIP: choose joint angles
inside the limits, compute where they put the tool with
forward_kinematics -- independent, and checked against KDL -- then ask
the solver for that point and push its answer back through the same
forward kinematics. Points made that way are reachable by construction,
so a refusal is a solver bug, never a hard target.

Run on every arm profile that can be described. The SO-101's
description is fetched rather than committed, so its cases skip with
the command that fetches it; the 3VN Arm 1 always runs, and there the
numerical solver is also held to the closed form.
"""

import math

import numpy as np
import pytest
from threevn_control.kinematics import (
    arm_geometry,
    Chain,
    forward_kinematics,
    inverse_kinematics,
    parent_map,
    solve,
    Unreachable,
)
from threevn_robot_description import describe as describing

#: The solver's default tolerance, which the round trip is held to.
TOLERANCE_M = 1e-5

#: Round trips per profile. Enough to cover the joint space, few enough
#: for the fast suite: each solve takes a few milliseconds.
SAMPLES = 20


def _profiles():
    """Return every single-arm profile, skipped if not fetched."""
    found = []
    for path in sorted((describing.share() / 'config').glob('*.yaml')):
        cfg = describing.load_profile(path)
        if 'arm' not in cfg:
            continue
        marks = []
        if cfg['meta']['kind'] in describing.VENDOR_KINDS and not (
                describing.vendor_root() / cfg['description']['urdf']).exists():
            marks.append(pytest.mark.skip(
                reason=f'{path.stem}: description not fetched; run '
                       f'`{cfg["description"].get("fetch", "its fetch script")}`'))
        found.append(pytest.param(path, id=path.stem, marks=marks))
    return found


@pytest.fixture(scope='module', params=_profiles())
def arm(request):
    """Return (facts, chain) for one profile."""
    facts = describing.robot_facts(request.param)
    return facts, Chain(facts['urdf'], target=facts['tool_frame'],
                        base=facts['base_frame'])


def _inside(chain, rng):
    """Return joint angles well inside every limit: 10% in from each end."""
    span = chain.upper - chain.lower
    return chain.lower + span * (0.1 + 0.8 * rng.random(len(chain.joints)))


def test_chain_agrees_with_forward_kinematics(arm):
    """The solver's own FK is forward_kinematics(), to rounding."""
    facts, chain = arm
    parents = parent_map(facts['urdf'])
    rng = np.random.default_rng(1)
    for _ in range(10):
        q = _inside(chain, rng)
        expected = forward_kinematics(parents, dict(zip(chain.joints, q)),
                                      target=facts['tool_frame'],
                                      base=facts['base_frame'])
        assert np.allclose(chain.pose(q), expected, atol=1e-12)


def test_round_trip_position(arm):
    """Every reachable point asked for is a point the arm then reaches."""
    facts, chain = arm
    parents = parent_map(facts['urdf'])
    rng = np.random.default_rng(0)
    for _ in range(SAMPLES):
        goal = chain.pose(_inside(chain, rng))[:3, 3]
        answer = solve(facts['urdf'], goal, chain=chain)
        landed = forward_kinematics(parents, answer, target=facts['tool_frame'],
                                    base=facts['base_frame'])[:3, 3]
        assert np.linalg.norm(landed - goal) <= TOLERANCE_M, goal


def test_round_trip_with_pointing(arm):
    """Position and the jaw's direction together: five constraints."""
    facts, chain = arm
    rng = np.random.default_rng(2)
    for _ in range(SAMPLES):
        pose = chain.pose(_inside(chain, rng))
        answer = solve(facts['urdf'], pose[:3, 3], pointing=pose[:3, 2],
                       chain=chain)
        got = chain.pose([answer[n] for n in chain.joints])
        assert np.linalg.norm(got[:3, 3] - pose[:3, 3]) <= TOLERANCE_M
        assert math.degrees(math.acos(min(1.0, got[:3, 2] @ pose[:3, 2]))) < 0.5


def test_every_answer_is_inside_the_limits(arm):
    """An answer outside the limits would be refused by the controller."""
    facts, chain = arm
    rng = np.random.default_rng(3)
    for _ in range(10):
        answer = solve(facts['urdf'], chain.pose(_inside(chain, rng))[:3, 3],
                       chain=chain)
        for name, value in answer.items():
            lower, upper = facts['limits'][name]
            assert lower <= value <= upper, name


def test_the_answer_is_the_one_nearest_the_seed(arm):
    """
    Of the many answers, the one nearest where the arm already is.

    A five-joint arm reaching a point has a family of solutions. Asked
    for the point a named pose puts the tool at, seeded from that pose,
    the solver must return the pose itself -- not some other member of
    the family that would swing the arm somewhere new to get there.
    """
    facts, chain = arm
    for name, positions in facts['poses'].items():
        seed = dict(zip(facts['arm_joints'], positions))
        q = [seed.get(n, 0.0) for n in chain.joints]
        answer = solve(facts['urdf'], chain.pose(q)[:3, 3], chain=chain, seed=seed)
        moved = max(abs(answer[n] - seed.get(n, 0.0)) for n in chain.joints)
        assert moved < 1e-6, f'{name}: moved {moved:.4f} rad to reach where it was'


def test_out_of_reach_says_so_without_iterating(arm):
    """Past the links laid end to end, the answer is a proof, with numbers."""
    facts, chain = arm
    with pytest.raises(Unreachable, match=r'reaches at most \d+ mm'):
        solve(facts['urdf'], (2.0, 0.0, 0.2), chain=chain)


def test_a_miss_is_refused_not_returned(arm):
    """
    The stopping rule: an answer short of tolerance is never returned.

    One iteration cannot converge from the zero pose to a point far
    from it. The solver must raise, with how close it got -- not hand
    back the nearest pose it found as if it were the answer.
    """
    facts, chain = arm
    rng = np.random.default_rng(4)
    goal = chain.pose(_inside(chain, rng))[:3, 3]
    with pytest.raises(Unreachable, match=r'closest was [\d.]+ mm'):
        solve(facts['urdf'], goal, chain=chain, max_iterations=1, restarts=())


def test_the_closed_form_refuses_the_so101():
    """
    The SO-101's first result: the closed form will not run on it.

    It needs four driven joints; this arm has five. A closed form
    applied anyway would return wrong angles; the guard refuses, with
    the reason, and that refusal is why the numerical solver exists.
    """
    path = describing.share() / 'config' / 'so101_follower.yaml'
    cfg = describing.load_profile(path)
    if not (describing.vendor_root() / cfg['description']['urdf']).exists():
        pytest.skip(f'so101_follower: description not fetched; run '
                    f'`{cfg["description"].get("fetch", "its fetch script")}`')
    facts = describing.robot_facts(path)
    with pytest.raises(Unreachable, match='exactly 4 driven joints'):
        arm_geometry(facts['urdf'], target=facts['tool_frame'],
                     base=facts['base_frame'])


def test_agrees_with_the_closed_form_where_both_apply():
    """
    On the 3VN Arm 1, both solvers: the same point, the same pitch.

    The closed form is exact, so where it has an answer the numerical
    solver, given the same position and jaw direction, must land the
    tool in the same place.
    """
    facts = describing.robot_facts(describing.share() / 'config' / 'threevn_arm_v1.yaml')
    urdf, tool, base = facts['urdf'], 'grasp_frame', 'base_link'
    geom = arm_geometry(urdf, target=tool, base=base)
    chain = Chain(urdf, target=tool, base=base)
    pitch = math.radians(90)
    checked = 0
    for x in (0.10, 0.13, 0.16, 0.19, 0.22):
        for z in (0.06, 0.10, 0.14, 0.18, 0.22, 0.26):
            try:
                exact = inverse_kinematics(urdf, (x, 0.05, z), pitch=pitch,
                                           geometry=geom, target=tool, base=base)
            except Unreachable:
                continue
            pose = chain.pose([exact[n] for n in chain.joints])
            answer = solve(urdf, pose[:3, 3], pointing=pose[:3, 2], chain=chain)
            got = chain.pose([answer[n] for n in chain.joints])
            assert np.linalg.norm(got[:3, 3] - np.array((x, 0.05, z))) <= TOLERANCE_M
            checked += 1
    assert checked >= 5, f'only {checked} points both solvers could check'
