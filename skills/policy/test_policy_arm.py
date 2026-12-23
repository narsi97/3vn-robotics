#!/usr/bin/env python3
# Copyright 2026 3VN Systems
# SPDX-License-Identifier: Apache-2.0
"""
policy_arm.py against the simulated arm of test_pick_place (six STS3215s
served packet by packet, a clock that runs only while the script waits),
a fake camera, a fake model and a fake dataset.

    .venv-policy/bin/python -I skills/policy/test_policy_arm.py
    POLICY_SMOKE=1 .venv-policy/bin/python -I skills/policy/test_policy_arm.py   also LeRobot for real

With POLICY_SMOKE=1 the last test runs LeRobot itself, in a temporary
folder: it writes a small dataset through policy_arm, trains ACT on it for
a few steps with the same command `make policy-train` runs, and loads the
checkpoint with policy_arm's Model. About a minute on an M1.

CI runs the suite without LeRobot installed (the policy job in
.github/workflows/ci.yml): there the one other test that imports it is
skipped too.

Nothing here opens a serial port or a camera, or writes to datasets/.
"""

import importlib.util
import io
import json
import math
import os
import pathlib
import shutil
import sys
import tempfile
import types
import unittest
from unittest import mock

import numpy as np
import yaml

HERE = pathlib.Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parents[1] / 'arm')]
import pick_place as pp  # noqa: E402
import policy_arm as pa  # noqa: E402
import so101_bus as sb  # noqa: E402
import test_keep_clear as tkc  # noqa: E402
import test_pick_place as tpp  # noqa: E402

NAMES = tpp.NAMES
COUNT = tpp.COUNT
HAVE_LEROBOT = importlib.util.find_spec('lerobot') is not None


class FakeCamera:
    """A camera giving a picture each time it is asked (its count is its rate), or none new if stalled."""

    def __init__(self, shade=0, stalled=False):
        self.frame = np.full((pa.HEIGHT, pa.WIDTH, 3), shade, np.uint8)
        self.closed, self.count, self.stalled = False, 0, stalled

    def get(self, timeout=5.0):
        if not self.stalled:
            self.count += 1
        return self.frame

    def save(self, path):
        pathlib.Path(path).write_bytes(b'jpg')

    def close(self):
        self.closed = True


class FakeModel:
    """Always wants the same pose, in degrees, and reads `cameras`."""

    type = 'fake'

    def __init__(self, want_deg, cameras=('front',)):
        self.want = np.asarray(want_deg, np.float32)
        self.cameras = list(cameras)
        self.calls, self.resets, self.seen = 0, 0, set()

    def reset(self):
        self.resets += 1

    def act(self, state, frames, task):
        self.calls += 1
        assert state.shape == (6,) and set(frames) == set(self.cameras), frames.keys()
        for cam, frame in frames.items():
            assert frame.shape == (pa.HEIGHT, pa.WIDTH, 3)
            self.seen.add((cam, int(frame[0, 0, 0])))
        return self.want


class FakeDataset:
    def __init__(self):
        self.frames, self.episodes, self.finalized = [], [], False
        self.meta = types.SimpleNamespace(total_episodes=0)

    def add_frame(self, frame):
        self.frames.append(frame)

    def save_episode(self):
        self.episodes.append(self.frames)
        self.frames = []
        self.meta.total_episodes += 1

    def finalize(self):
        self.finalized = True


class Rig(tpp.Rig):
    """test_pick_place's rig, plus policy_arm's clock, folders and camera."""

    def __init__(self, test, **kw):
        super().__init__(test, **kw)
        data = self.root / 'datasets/policy'
        data.mkdir(parents=True)
        self.data = data
        self.cameras = {}              # camera number -> FakeCamera, as the script opens them
        for target, name, value in (
                (pa, 'time', self.clock), (pa, 'DATASETS', data), (pa, 'RUNS', data / 'runs'),
                (pa, 'USER_LIMITS', data / 'limits.yaml'), (pa, 'ROOT', self.root),
                (pa.LatestFrame, 'open', classmethod(lambda cls, index: self.open_camera(index)))):
            patcher = mock.patch.object(target, name, value)
            patcher.start()
            test.addCleanup(patcher.stop)

    def open_camera(self, index):
        """Camera n's picture is shaded n, so a test can tell which camera a frame came from."""
        return self.cameras.setdefault(index, FakeCamera(shade=index))

    @property
    def camera(self):
        return self.open_camera(0)

    def args(self, **kw):
        base = dict(name='t', task='touch the cube', camera=0, wrist_camera=None, cameras=None,
                    fps=pa.FPS, seconds=4.0, model=None, policy='act', steps=None, batch=8,
                    device='cpu', speed=pa.SPEED, floor_mm=pa.FLOOR_MM, ensemble=None)
        base.update(kw)
        return types.SimpleNamespace(**base)


class Units(unittest.TestCase):

    def test_degrees_round_trip_in_the_profile_order(self):
        q = {n: 0.1 * k - 0.2 for k, n in enumerate(NAMES)}
        back = pa.from_deg(pa.to_deg(q, NAMES), NAMES)
        for n in NAMES:
            self.assertAlmostEqual(back[n], q[n], places=5)
        self.assertEqual(pa.feature_names(NAMES)[0], 'shoulder_pan.pos')

    def test_the_action_is_where_the_hand_had_the_arm_next(self):
        rows = [(np.full(6, k, np.float32), {'front': f'img{k}'}) for k in range(4)]
        frames = pa.episode_frames(rows, 'task')
        self.assertEqual([f[pa.ACTION][0] for f in frames], [1, 2, 3, 3])
        self.assertEqual([f[pa.STATE][0] for f in frames], [0, 1, 2, 3])
        self.assertEqual({f['task'] for f in frames}, {'task'})
        self.assertEqual(frames[2][pa.IMAGE], 'img2')


def moving_hand(rig, stops):
    """enter_pressed for mode_record: the person moves the limp arm a little each frame."""
    def hand():
        rig.bus.hand({1: rig.bus.positions()[1] + 2})
        return next(stops)
    return hand


class Recording(unittest.TestCase):

    def test_an_episode_keeps_the_rate_and_stops_on_enter(self):
        clock = tpp.Clock()
        presses = iter([False] * 59 + [True])
        k = [0]

        def state():                    # the hand swings the base 59 deg
            k[0] += 1
            return np.array([k[0], 0, 0, 0, 0, 0], dtype=np.float32)
        rows, report = pa.record_episode(state, lambda: 'f', lambda: next(presses),
                                         fps=30, seconds=10, clock=clock)
        self.assertEqual(report['frames'], 60)
        self.assertAlmostEqual(report['rate'], 30, delta=0.01)
        self.assertIsNone(pa.episode_problem(report, 30))

    def test_an_empty_episode_is_thrown_away_on_enter(self):
        starts, keeps = iter(['', 'q']), iter([''])
        rig = Rig(self, answers=[(r'Enter to start', lambda _p: next(starts)),
                                 (r'Enter throws it away', lambda _p: next(keeps))])
        ds = FakeDataset()
        stops = iter([False] * 39 + [True])
        with mock.patch.object(pa, 'open_dataset', lambda *a: ds), \
                mock.patch.object(pa, 'enter_pressed', lambda: next(stops)):
            pa.mode_record(rig.arm, rig.args())
        self.assertEqual(ds.episodes, [], 'Enter kept an episode where the arm never moved')
        self.assertIn('no joint moved', rig.text())

    def test_an_episode_where_the_arm_never_moved_is_empty(self):
        # 2026-12-12: three stacking demos were kept with no motion at all
        # (Enter pressed twice at the start, then Enter again to keep).
        clock = tpp.Clock()
        presses = iter([False] * 103 + [True])
        _, report = pa.record_episode(lambda: np.full(6, 12.0), lambda: 'f', lambda: next(presses),
                                      fps=30, seconds=10, clock=clock)
        self.assertEqual(report['moved'], 0.0)
        self.assertIn('no joint moved', pa.episode_problem(report, 30))

    def test_an_episode_stops_by_itself_at_its_length(self):
        clock = tpp.Clock()
        rows, report = pa.record_episode(lambda: np.zeros(6), lambda: 'f', lambda: False,
                                         fps=30, seconds=2, clock=clock)
        self.assertEqual(report['frames'], 60)

    def test_a_stalled_frame_is_reported(self):
        clock = tpp.Clock()
        k = [0]

        def state():
            k[0] += 1
            if k[0] == 20:
                clock.advance(0.2)          # the bus stalled
            return np.full(6, float(k[0]))
        _, report = pa.record_episode(state, lambda: 'f', lambda: False, fps=30, seconds=2, clock=clock)
        self.assertIn('gap', pa.episode_problem(report, 30))

    def test_record_leaves_the_arm_limp_and_writes_the_dataset(self):
        starts, keeps = iter(['', '', 'q']), iter(['', 'r'])
        rig = Rig(self, answers=[(r'Enter to start', lambda _p: next(starts)),
                                 (r'keeps it', lambda _p: next(keeps))])
        ds = FakeDataset()
        stops = iter([False] * 44 + [True] + [False] * 29 + [True])
        moved = []

        def hand():                               # the person moves the limp arm a little each frame
            pos = rig.bus.positions()
            rig.bus.hand({1: pos[1] + 2})
            moved.append(1)
            return next(stops)
        with mock.patch.object(pa, 'open_dataset', lambda *a: ds), \
                mock.patch.object(pa, 'enter_pressed', hand):
            pa.mode_record(rig.arm, rig.args())
        self.assertEqual(len(ds.episodes), 1, 'kept one episode, threw one away')
        ep = ds.episodes[0]
        self.assertEqual(len(ep), 45)
        pan = [f[pa.STATE][0] for f in ep]
        self.assertGreater(pan[-1] - pan[0], math.degrees(40 * COUNT), 'the hand moved the pan')
        self.assertTrue(np.allclose(ep[0][pa.ACTION], ep[1][pa.STATE]))
        self.assertTrue(ds.finalized and rig.camera.closed)
        self.assertEqual(rig.bus.goals, [], 'record sent goals to the arm')
        self.assertFalse(any(any(v.values()) for _, v in rig.bus.torques), 'record turned torque on')

    def test_record_releases_a_holding_arm_only_after_asking(self):
        rig = Rig(self, answers=[(r'release torque', 'no')])
        rig.arm.arm_on()
        with self.assertRaises(RuntimeError):
            pa.mode_record(rig.arm, rig.args())
        self.assertEqual(rig.bus.torque(), {i: 1 for i in range(1, 7)}, 'it went limp without a yes')


class Limits(unittest.TestCase):

    def test_the_clamp_and_your_limits_narrow_the_pan(self):
        rig = Rig(self)
        stops = rig.arm.profile['fitted']['clamp']['measured']['stops']['shoulder_pan']
        limits = pa.joint_limits(rig.arm, rig.arm.profile, {})
        lo, hi, why = limits['shoulder_pan']
        self.assertAlmostEqual(lo, stops[0] + pp.SETUP_MARGIN)
        self.assertAlmostEqual(hi, stops[1] - pp.SETUP_MARGIN)
        self.assertEqual(why, 'clamp stop')
        (rig.data / 'limits.yaml').write_text('shoulder_pan: [79.3, -70]\n')
        mine = pa.joint_limits(rig.arm, rig.arm.profile, pa.read_user_limits())
        self.assertAlmostEqual(mine['shoulder_pan'][0], math.radians(-70))
        self.assertAlmostEqual(mine['shoulder_pan'][1], min(hi, math.radians(79.3)))
        self.assertEqual(mine['shoulder_pan'][2], 'yours / clamp stop')
        self.assertEqual(mine['elbow_flex'], limits['elbow_flex'])

    def test_limits_that_leave_no_room_or_name_no_joint_are_refused(self):
        rig = Rig(self)
        with self.assertRaises(ValueError):
            pa.joint_limits(rig.arm, rig.arm.profile, {'shoulder_pan': (2.0, 2.1)})
        with self.assertRaises(ValueError):
            pa.joint_limits(rig.arm, rig.arm.profile, {'shoulder': (0, 1)})


class Running(unittest.TestCase):

    def far_pose(self, rig):
        """A pose the model 'wants': pan well past the clamp, everything else moved too."""
        q = rig.arm.positions()
        want = dict(q, shoulder_pan=q['shoulder_pan'] + 2.5, elbow_flex=q['elbow_flex'] - 0.6)
        return pa.to_deg(want, NAMES)

    def test_watch_never_sends_anything(self):
        rig = Rig(self)
        model = FakeModel(self.far_pose(rig))
        with mock.patch.object(pa, 'Model', lambda path, device, **kw: model):
            args = rig.args(model=str(rig.root))
            pa.mode_watch(rig.arm, args)
        self.assertGreater(model.calls, 100)
        kinds = {p[4] for _, p in rig.bus.packets}
        self.assertLessEqual(kinds, {tpp.si.READ, sb.SYNC_READ}, 'watch sent something other than reads')

    def test_run_needs_go(self):
        rig = Rig(self, answers=[(r'Type go', 'no')])
        model = FakeModel(self.far_pose(rig))
        with mock.patch.object(pa, 'Model', lambda path, device, **kw: model), self.assertRaises(KeyboardInterrupt):
            pa.mode_run(rig.arm, rig.args(model=str(rig.root)))
        self.assertEqual(rig.bus.goals, [])
        self.assertEqual(model.calls, 0)

    def test_a_slow_first_prediction_does_not_stop_the_run(self):
        # 2026-12-13: on the M1 the model's first prediction took 0.7 to 1.1 s
        # (the GPU warming up), over the loop's LATE_STOP; later ones, 20 ms.
        rig = Rig(self, answers=[(r'Type go', 'go')])
        model = FakeModel(pa.to_deg(rig.arm.positions(), NAMES))
        fast = model.act

        def act(*a):
            if model.calls == 0:
                rig.clock.advance(sb.LATE_STOP + 0.3)   # the fake clock: as if it took that long
            return fast(*a)
        model.act = act
        with mock.patch.object(pa, 'Model', lambda path, device, **kw: model):
            pa.mode_run(rig.arm, rig.args(model=str(rig.root), seconds=1.0))
        self.assertGreater(len(rig.bus.goals), 20, 'the run stopped before it started')

    def test_ensemble_reaches_the_model(self):
        rig = Rig(self)
        model, made = FakeModel(pa.to_deg(rig.arm.positions(), NAMES)), []

        def make(path, device, ensemble=None):
            made.append(ensemble)
            return model
        with mock.patch.object(pa, 'Model', make):
            pa.mode_watch(rig.arm, rig.args(model=str(rig.root), ensemble=pa.ENSEMBLE))
            pa.mode_watch(rig.arm, rig.args(model=str(rig.root)))
        self.assertEqual(made, [pa.ENSEMBLE, None])
        self.assertIn('plans blended every frame', rig.text())

    def test_run_refuses_a_speed_over_the_cap(self):
        rig = Rig(self)
        with self.assertRaises(SystemExit):
            pa.mode_run(rig.arm, rig.args(speed=0.6))

    def test_run_keeps_the_speed_cap_and_the_limits(self):
        rig = Rig(self, answers=[(r'Type go', 'go')])
        model = FakeModel(self.far_pose(rig))
        args = rig.args(model=str(rig.root), seconds=12.0)
        with mock.patch.object(pa, 'Model', lambda path, device, **kw: model):
            pa.mode_run(rig.arm, args)
        goals = rig.bus.goals
        self.assertGreater(len(goals), 300)
        worst, sid, _ = tpp.goal_steps(goals)
        cap = args.speed / args.fps / COUNT + 1
        self.assertLessEqual(worst, cap, f'servo {sid} stepped {worst} counts in one tick (cap {cap:.1f})')
        self.assertLessEqual(tpp.window_speed(goals), args.speed * 1.05)
        limits = pa.joint_limits(rig.arm, rig.arm.profile, {})
        lo, hi, _ = limits['shoulder_pan']
        pans = [tpp.rad(1, g[1]) for _, g in goals]
        self.assertLessEqual(max(pans), hi + COUNT)
        self.assertAlmostEqual(max(pans), hi, delta=0.01, msg='the pan did not reach the clamp limit')
        self.assertEqual(rig.bus.torque(), {i: 1 for i in range(1, 7)}, 'left holding after the run')

    def test_the_jaw_is_never_sent_below_the_floor(self):
        rig = Rig(self, answers=[(r'Type go', 'go')])
        arm = rig.arm
        pick = arm.plan_pinch((0.25, 0.0, 0.010), math.radians(90), None)
        arm.arm_on()
        arm.move(arm.tuck(arm.positions()), clip=False)
        arm.move(pick['hover'])
        deep = dict(arm.goal, **pick['hover'])
        deep['shoulder_lift'] += 0.8                  # down through the table
        model = FakeModel(pa.to_deg(deep, NAMES))
        args = rig.args(model=str(rig.root), seconds=6.0)
        limits = pa.joint_limits(arm, arm.profile, {})
        driver = pa.Driver(arm, limits, args.speed, args.floor_mm / 1000, args.fps, live=True)
        floor = args.floor_mm / 1000
        for _ in range(int(args.seconds * args.fps)):
            before = arm.tool_at(driver.goal)[2]
            goal = driver.tick(pa.from_deg(model.act(np.zeros(6), {'front': rig.camera.get()}, ''), NAMES))
            after = arm.tool_at(goal)[2]
            self.assertTrue(after >= floor or after >= before,
                            f'sent the jaw down to {after * 1000:.1f} mm, below the floor')
        self.assertGreater(driver.floored, 0)
        self.assertGreaterEqual(arm.tool_at(driver.goal)[2], args.floor_mm / 1000 - 0.002)

    @unittest.skipUnless(tkc.HAVE, 'needs the fetched meshes (make so101-fetch)')
    def test_the_wrist_camera_is_held_clear_of_the_shoulder(self):
        """From rest, a model rolling the wrist to -90 deg is held short of the camera meeting the shoulder."""
        rig = Rig(self)
        arm = rig.arm
        clear = pa.keep_clear_rule(arm.profile)
        self.assertIsNotNone(clear, 'the profile fits the wrist camera, which keeps clear')
        limits = pa.joint_limits(arm, arm.profile, {})
        driver = pa.Driver(arm, limits, 0.5, -1.0, 30, live=False, clear=clear)
        rest = dict(zip(arm.arm_joints, arm.profile['poses']['rest']), gripper=driver.goal['gripper'])
        driver.goal, driver.goal_hits = dict(rest), clear.hits(rest)
        want = dict(rest, wrist_roll=math.radians(-90))
        for _ in range(120):
            goal = driver.tick(want)
            self.assertEqual(clear.touching(goal), {}, f'sent the camera into the arm at {goal}')
        self.assertGreater(driver.kept_clear, 0)
        self.assertEqual(list(driver.near), ['shoulder_link'])
        self.assertLess(goal['wrist_roll'], math.radians(-40), 'held far short of the shoulder')

    def test_a_blocked_joint_holds_the_arm(self):
        rig = Rig(self, answers=[(r'Type go', 'go')])
        model = FakeModel(self.far_pose(rig))
        pan = rig.bus.servos[1]
        pan.hi = pan.pos + 40                     # something in the way, 3.5 deg on
        with mock.patch.object(pa, 'Model', lambda path, device, **kw: model), \
                self.assertRaises(RuntimeError) as ctx:
            pa.mode_run(rig.arm, rig.args(model=str(rig.root), seconds=12.0, speed=0.5))
        self.assertIn('behind its goal', str(ctx.exception))
        held = rig.bus.goals[-1][1]
        self.assertLessEqual(abs(held[1] - pan.hi), 2, 'the hold is not where the pan stopped')


class WristCamera(unittest.TestCase):
    """A second camera on the wrist: recorded beside the front one, read by a model that wants it."""

    def test_a_dataset_has_one_video_per_camera(self):
        feats = pa.features(NAMES, ['front', 'wrist'])
        self.assertEqual(pa.recorded_cameras(feats), ['front', 'wrist'])
        self.assertEqual(feats[pa.IMAGE]['dtype'], 'video')
        self.assertEqual(feats['observation.images.wrist']['shape'], (pa.HEIGHT, pa.WIDTH, 3))
        self.assertEqual(pa.recorded_cameras(pa.features(NAMES)), ['front'])
        with self.assertRaises(ValueError):
            pa.features(NAMES, ['top'])
        with self.assertRaises(RuntimeError):
            pa.recorded_cameras({'observation.images.top': {}})

    def test_each_frame_keeps_both_pictures(self):
        rows = [(np.full(6, k, np.float32), {'front': f'f{k}', 'wrist': f'w{k}'}) for k in range(3)]
        frames = pa.episode_frames(rows, 'task')
        self.assertEqual([f[pa.IMAGE] for f in frames], ['f0', 'f1', 'f2'])
        self.assertEqual([f['observation.images.wrist'] for f in frames], ['w0', 'w1', 'w2'])

    def test_which_cameras_open(self):
        rig = Rig(self)
        self.assertEqual(pa.camera_sources(rig.args()), {'front': 0})
        self.assertEqual(pa.camera_sources(rig.args(wrist_camera=1)), {'front': 0, 'wrist': 1})
        with self.assertRaises(SystemExit):
            pa.camera_sources(rig.args(wrist_camera=0))          # one camera can't be both
        with self.assertRaises(SystemExit) as ctx:
            pa.camera_sources(rig.args(), wanted=['front', 'wrist'])
        self.assertIn('WRIST_CAMERA', str(ctx.exception))
        self.assertEqual(pa.camera_sources(rig.args(wrist_camera=1), wanted=['front']), {'front': 0})
        self.assertIn('not opening it', rig.text())

    def test_record_with_a_wrist_camera(self):
        starts, keeps = iter(['', 'q']), iter([''])
        rig = Rig(self, answers=[(r'Enter to start', lambda _p: next(starts)),
                                 (r'keeps it', lambda _p: next(keeps))])
        ds, opened = FakeDataset(), []
        stops = iter([False] * 39 + [True])

        def open_dataset(name, names, fps, cameras, zeros):
            opened.append(list(cameras))
            self.assertEqual(zeros, pa.profile_zeros(rig.arm.cal, NAMES))
            return ds
        with mock.patch.object(pa, 'open_dataset', open_dataset), \
                mock.patch.object(pa, 'enter_pressed', moving_hand(rig, stops)):
            pa.mode_record(rig.arm, rig.args(wrist_camera=2))
        self.assertEqual(opened, [['front', 'wrist']])
        ep = ds.episodes[0]
        self.assertEqual(len(ep), 40)
        self.assertEqual(int(ep[0][pa.IMAGE][0, 0, 0]), 0, 'the front picture is camera 0')
        self.assertEqual(int(ep[0]['observation.images.wrist'][0, 0, 0]), 2, 'the wrist picture is camera 2')
        self.assertTrue(rig.cameras[0].closed and rig.cameras[2].closed)
        self.assertIn('fingers are not in its picture', rig.text())
        self.assertNotIn('WARN', rig.text())
        self.assertEqual(rig.bus.goals, [], 'record sent goals to the arm')

    def test_a_camera_that_stops_giving_pictures_is_reported(self):
        starts, keeps = iter(['', 'q']), iter(['r'])
        rig = Rig(self, answers=[(r'Enter to start', lambda _p: next(starts)),
                                 (r'keeps it', lambda _p: next(keeps))])
        rig.cameras[2] = FakeCamera(shade=2, stalled=True)
        stops = iter([False] * 39 + [True])
        with mock.patch.object(pa, 'open_dataset', lambda *a: FakeDataset()), \
                mock.patch.object(pa, 'enter_pressed', moving_hand(rig, stops)):
            pa.mode_record(rig.arm, rig.args(wrist_camera=2))
        self.assertIn('WARN  the wrist camera gave 0.0 pictures a second', rig.text())

    def test_the_model_decides_the_cameras_of_a_watch(self):
        rig = Rig(self)
        model = FakeModel(pa.to_deg(rig.arm.positions(), NAMES), cameras=['front', 'wrist'])
        with mock.patch.object(pa, 'Model', lambda path, device, **kw: model):
            pa.mode_watch(rig.arm, rig.args(model=str(rig.root), wrist_camera=1))
        self.assertEqual({cam for cam, _ in model.seen}, {'front', 'wrist'})
        self.assertEqual(model.seen, {('front', 0), ('wrist', 1)})
        self.assertTrue(all(c.closed for c in rig.cameras.values()))

    def test_a_wrist_model_without_a_wrist_camera_opens_nothing(self):
        rig = Rig(self)
        model = FakeModel(pa.to_deg(rig.arm.positions(), NAMES), cameras=['front', 'wrist'])
        with mock.patch.object(pa, 'Model', lambda path, device, **kw: model), self.assertRaises(SystemExit):
            pa.mode_watch(rig.arm, rig.args(model=str(rig.root)))
        self.assertEqual(rig.cameras, {})
        self.assertEqual(model.calls, 0)

    def test_a_front_only_copy_names_its_cameras(self):
        rig = Rig(self)
        info = {'total_episodes': 3, 'features': pa.features(NAMES, ['front', 'wrist'])}
        (rig.data / 'cube/meta').mkdir(parents=True)
        (rig.data / 'cube/meta/info.json').write_text(__import__('json').dumps(info, default=list))
        self.assertEqual(pa.dataset_cameras('cube'), ['front', 'wrist'])
        self.assertEqual(pa.camera_subset('cube', ['front', 'wrist']), 'cube', 'nothing to drop')
        with self.assertRaises(SystemExit):
            pa.camera_subset('cube', ['top'])
        # A copy that is up to date is used as it is, without LeRobot.
        info['features'] = pa.features(NAMES, ['front'])
        (rig.data / 'cube-front/meta').mkdir(parents=True)
        (rig.data / 'cube-front/meta/info.json').write_text(__import__('json').dumps(info, default=list))
        self.assertEqual(pa.camera_subset('cube', ['front']), 'cube-front')

    def test_runs_of_a_front_only_copy_are_not_the_dataset_s_own(self):
        tmp = pathlib.Path(tempfile.mkdtemp())
        self.addCleanup(shutil.rmtree, tmp, True)
        with mock.patch.object(pa, 'RUNS', tmp):
            for k, run in enumerate(('cube-act-1', 'cube-front-act-2')):
                p = tmp / run / 'checkpoints/last/pretrained_model'
                p.mkdir(parents=True)
                os.utime(p, (1000 + k, 1000 + k))
            self.assertEqual(pa.latest_model('cube').parent.parent.parent.name, 'cube-act-1')
            self.assertEqual(pa.latest_model('cube-front').parent.parent.parent.name, 'cube-front-act-2')
            self.assertEqual(pa.latest_model().parent.parent.parent.name, 'cube-front-act-2')


class BrowserEpisodes(unittest.TestCase):
    """The browser lab's Arm panel writes episodes to a folder; import makes them a dataset."""

    def setUp(self):
        self.tmp = pathlib.Path(tempfile.mkdtemp())
        self.addCleanup(shutil.rmtree, self.tmp)
        profile = sb.load_profile()
        self.names = list(profile['arm']['joints']) + [profile['gripper']['joint']]
        self.cal = profile['joints']
        for name, value in (('DATASETS', self.tmp), ('INCOMING', self.tmp / 'incoming'), ('_log', None)):
            patcher = mock.patch.object(pa, name, value)
            patcher.start()
            self.addCleanup(patcher.stop)
        self.ds = FakeDataset()
        self.opened = []
        # The degrees go in through the profile's zeros, and the dataset is told so.
        patcher = mock.patch.object(pa, 'open_dataset',
                                    lambda name, names, fps, cams, zeros: self.opened.append(
                                        (name, list(cams))) or self.zeros.append(zeros) or self.ds)
        self.zeros = []
        patcher.start()
        self.addCleanup(patcher.stop)

    def episode(self, name='ep', samples=5, cameras=('front',), size=(640, 480), finished=True,
                fmt=None, **meta):
        """An episode folder as the page writes it: counts, pictures, episode.json last."""
        from PIL import Image
        path = self.tmp / 'incoming/teleop' / f'episode-{name}'
        path.mkdir(parents=True)
        zero = [self.cal[n]['zero_count'] for n in self.names]
        rows = [['t'] + [f'{n}.state' for n in self.names] + [f'{n}.goal' for n in self.names]]
        for i in range(samples):
            state = [z + 10 * i for z in zero]
            goal = [z + 10 * i + 5 for z in zero]
            rows.append([f'{i / 30:.4f}'] + [str(c) for c in state + goal])
        (path / 'samples.csv').write_text('\n'.join(','.join(r) for r in rows) + '\n')
        fmt = fmt or pa.TELEOP_FORMAT
        frame_bytes = {}
        for cam in cameras:
            pics = []
            for i in range(samples):
                buf = io.BytesIO()
                Image.new('RGB', size, (i, 0, 0)).save(buf, 'JPEG')
                pics.append(buf.getvalue())
            if fmt == '3vn-teleop/1':
                (path / cam).mkdir()
                for i, pic in enumerate(pics):
                    (path / cam / f'{i:06d}.jpg').write_bytes(pic)
            else:
                (path / f'{cam}.jpgs').write_bytes(b''.join(pics))
                frame_bytes[cam] = [len(p) for p in pics]
        if finished:
            body = dict(format=fmt, frame_bytes=frame_bytes, profile='so101_follower', task='move the blocks', fps=30,
                        width=320, height=240, joints=self.names, ids=[self.cal[n]['id'] for n in self.names],
                        cameras=list(cameras), samples=samples, seconds=(samples - 1) / 30)
            body.update(meta)
            (path / 'episode.json').write_text(json.dumps(body))
        return path

    def run_import(self, **kw):
        args = types.SimpleNamespace(name='teleop', source=None, task='', fps=pa.FPS)
        args.__dict__.update(kw)
        return pa.mode_import(args)

    def test_counts_become_the_profile_s_degrees_and_the_goal_is_the_action(self):
        path = self.episode()
        self.run_import()
        self.assertEqual(self.opened, [('teleop', ['front'])])
        self.assertEqual(self.zeros, [pa.profile_zeros(self.cal, self.names)])
        self.assertEqual(len(self.ds.episodes), 1)
        frames = self.ds.episodes[0]
        self.assertEqual(len(frames), 5)
        step = math.degrees(10 * sb.RAD_PER_COUNT)
        for k, n in enumerate(self.names):
            d = self.cal[n]['direction']
            self.assertAlmostEqual(float(frames[0][pa.STATE][k]), 0.0, places=4)
            self.assertAlmostEqual(float(frames[2][pa.STATE][k]), d * 2 * step, places=3)
            self.assertAlmostEqual(float(frames[2][pa.ACTION][k]), d * 2.5 * step, places=3)
        image = frames[3][pa.image_key('front')]
        self.assertEqual(image.shape, (pa.HEIGHT, pa.WIDTH, 3), 'pictures are made 320 x 240')
        self.assertEqual(frames[0]['task'], 'move the blocks')
        self.assertTrue((path / pa.IMPORTED).exists() and self.ds.finalized)

    def test_an_episode_is_imported_once(self):
        self.episode()
        self.run_import()
        self.run_import()
        self.assertEqual(len(self.ds.episodes), 1)

    def test_a_half_written_episode_waits(self):
        self.episode(name='a')
        self.episode(name='b', finished=False)
        self.run_import()
        self.assertEqual(len(self.ds.episodes), 1)

    def test_both_cameras_go_in(self):
        self.episode(cameras=('front', 'wrist'))
        self.run_import()
        self.assertEqual(self.opened, [('teleop', ['front', 'wrist'])])
        self.assertIn(pa.image_key('wrist'), self.ds.episodes[0][0])

    def test_episodes_with_different_cameras_are_refused_before_anything_is_written(self):
        self.episode(name='a')
        self.episode(name='b', cameras=('front', 'wrist'))
        with self.assertRaises(SystemExit):
            self.run_import()
        self.assertEqual(self.opened, [])

    def test_another_robot_s_episode_is_refused(self):
        self.episode(joints=['a', 'b'])
        with self.assertRaises(ValueError):
            self.run_import()
        self.assertEqual(self.opened, [])

    def test_times_that_go_backwards_are_refused(self):
        path = self.episode()
        rows = (path / 'samples.csv').read_text().splitlines()
        rows[3] = '0.0001' + rows[3][rows[3].index(','):]
        (path / 'samples.csv').write_text('\n'.join(rows) + '\n')
        with self.assertRaises(ValueError):
            self.run_import()

    def test_uneven_samples_are_put_on_a_steady_clock(self):
        self.assertEqual(pa.on_the_clock([0.0, 1 / 30, 2 / 30], 30), [0, 1, 2])
        # 75 ms apart: each used about twice, nothing skipped, 0.3 s long.
        picks = pa.on_the_clock([0.0, 0.075, 0.15, 0.225, 0.3], 30)
        self.assertEqual(len(picks), 10)
        self.assertEqual(sorted(set(picks)), [0, 1, 2, 3, 4])
        # Crowded samples are skipped, not played as extra time.
        self.assertEqual(pa.on_the_clock([0.0, 0.01, 0.02, 0.0333], 30), [0, 3])

    def test_a_missing_picture_is_refused(self):
        path = self.episode(fmt='3vn-teleop/1')
        (path / 'front/000004.jpg').unlink()
        with self.assertRaises(ValueError):
            self.run_import()
        self.assertFalse((path / pa.IMPORTED).exists())

    def test_a_cut_short_pictures_file_is_refused(self):
        path = self.episode()
        data = (path / 'front.jpgs').read_bytes()
        (path / 'front.jpgs').write_bytes(data[:-100])
        with self.assertRaises(ValueError):
            self.run_import()
        self.assertFalse((path / pa.IMPORTED).exists())

    def test_episodes_written_as_a_folder_of_pictures_still_import(self):
        self.episode('old', fmt='3vn-teleop/1')
        self.episode('new')
        self.assertEqual(self.run_import(), 0)


class Training(unittest.TestCase):

    def test_act_trains_on_the_mac_with_nothing_pushed(self):
        cmd, out = pa.train_command('cube', 'act', steps=20000, batch=8, device='mps')
        self.assertTrue(cmd[0].endswith('.venv-policy/bin/lerobot-train'))
        for flag in ('--policy.type=act', '--policy.device=mps', '--policy.push_to_hub=false',
                     '--dataset.repo_id=local/cube', '--steps=20000', '--batch_size=8'):
            self.assertIn(flag, cmd)
        self.assertIn(f'--dataset.root={pa.DATASETS / "cube"}', cmd)
        self.assertTrue(str(out).startswith(str(pa.RUNS / 'cube-act-')))
        self.assertIn('--num_workers=0', cmd, 'dataloader workers hung training on macOS')

    def test_the_cloud_command_has_no_paths_of_this_mac(self):
        cmd, _ = pa.train_command('cube', 'act', device='cuda', out='outputs/cube-act', here=False)
        self.assertEqual(cmd[0], 'lerobot-train')
        self.assertIn('--dataset.root=datasets/policy/cube', cmd)
        self.assertFalse(any(str(pa.ROOT) in c for c in cmd))
        self.assertNotIn('--num_workers=0', cmd)

    def test_train_on_a_gpu_only_prints_what_to_run_there(self):
        rig = Rig(self)
        (rig.data / 'cube/meta').mkdir(parents=True)
        (rig.data / 'cube/meta/info.json').write_text('{}')
        with mock.patch.object(pa.subprocess, 'call') as call, \
                mock.patch.object(pa, 'best_device', return_value='mps'):
            pa.mode_train(rig.args(name='cube', policy='smolvla', device='mps'))
            pa.mode_train(rig.args(name='cube', policy='act', device='cuda'))
        call.assert_not_called()
        self.assertIn('--policy.path=lerobot/smolvla_base', rig.text())
        self.assertIn('--policy.type=act', rig.text())

    def test_train_on_the_mac_runs_lerobot_overnight_sized(self):
        rig = Rig(self)
        (rig.data / 'cube/meta').mkdir(parents=True)
        (rig.data / 'cube/meta/info.json').write_text('{}')
        with mock.patch.object(pa.subprocess, 'call', return_value=0) as call, \
                mock.patch.object(pa, 'best_device', return_value='mps'):
            pa.mode_train(rig.args(name='cube', device='mps'))
        cmd = call.call_args[0][0]
        self.assertIn(f'--steps={pa.MAC_STEPS}', cmd)
        self.assertIn('--policy.device=mps', cmd)

    def test_on_an_nvidia_machine_act_and_smolvla_train_right_here(self):
        rig = Rig(self)
        (rig.data / 'cube/meta').mkdir(parents=True)
        (rig.data / 'cube/meta/info.json').write_text('{}')
        for policy in ('act', 'smolvla'):
            with mock.patch.object(pa.subprocess, 'call', return_value=0) as call, \
                    mock.patch.object(pa, 'best_device', return_value='cuda'):
                pa.mode_train(rig.args(name='cube', policy=policy, device=None))
            cmd = call.call_args[0][0]
            self.assertIn('--policy.device=cuda', cmd, policy)
            self.assertIn(f'--steps={pa.GPU_STEPS}', cmd, policy)

    def test_the_device_is_this_machines_best(self):
        def torch(cuda, mps):
            return types.SimpleNamespace(
                cuda=types.SimpleNamespace(is_available=lambda: cuda),
                backends=types.SimpleNamespace(mps=types.SimpleNamespace(is_available=lambda: mps)))
        for cuda, mps, want in ((True, False, 'cuda'), (False, True, 'mps'), (False, False, 'cpu')):
            with mock.patch.dict(sys.modules, {'torch': torch(cuda, mps)}):
                self.assertEqual(pa.best_device(), want)
        with mock.patch.dict(sys.modules, {'torch': None}):
            self.assertEqual(pa.best_device(), 'cpu', 'no torch: the CPU')

    def test_smolvla_starts_from_the_pretrained_base(self):
        cmd, _ = pa.train_command('cube', 'smolvla', device='cuda')
        self.assertIn('--policy.path=lerobot/smolvla_base', cmd)
        self.assertNotIn('--policy.type=act', cmd)
        with self.assertRaises(ValueError):
            pa.train_command('cube', 'pi0')

    def test_the_newest_checkpoint_of_the_dataset_is_used(self):
        tmp = pathlib.Path(tempfile.mkdtemp())
        self.addCleanup(shutil.rmtree, tmp, True)
        with mock.patch.object(pa, 'RUNS', tmp):
            self.assertIsNone(pa.latest_model('cube'))
            for k, run in enumerate(('cube-act-1', 'other-act-2', 'cube-act-3')):
                p = tmp / run / 'checkpoints/last/pretrained_model'
                p.mkdir(parents=True)
                os.utime(p, (1000 + k, 1000 + k))
            self.assertEqual(pa.latest_model('cube').parent.parent.parent.name, 'cube-act-3')


class Zeros(unittest.TestCase):
    """
    Degrees are counts through the zeros in use when they were written: the
    real arm's wrist_roll zero went 2089 -> 1105 on 2026-12-16 (measured by
    the wrist camera), which put every demonstration before it 86.5 deg out.
    """

    SHIFT = math.degrees((2089 - 1105) * sb.RAD_PER_COUNT)       # 86.484375

    def profile(self):
        return pa.profile_zeros(sb.load_profile()['joints'], NAMES)

    def dataset(self, rig, name='demo', zeros=None):
        """A dataset as LeRobot 0.4 writes one: frames, per-episode and whole statistics."""
        import pyarrow
        import pyarrow.parquet as pq
        root = rig.data / name
        (root / 'data/chunk-000').mkdir(parents=True)
        (root / 'meta/episodes/chunk-000').mkdir(parents=True)
        feature = {'dtype': 'float32', 'shape': [6], 'names': [f'{n}.pos' for n in NAMES]}
        (root / 'meta/info.json').write_text(json.dumps(
            {'codebase_version': 'v3.0', 'fps': 30, 'total_episodes': 2,
             'features': {pa.STATE: feature, pa.ACTION: feature}}))
        state = np.arange(10 * 6, dtype=np.float32).reshape(10, 6)
        vec = lambda a: pyarrow.FixedSizeListArray.from_arrays(  # noqa: E731
            pyarrow.array(a.ravel(), type=pyarrow.float32()), 6)
        pq.write_table(pyarrow.table({pa.STATE: vec(state), pa.ACTION: vec(state + 1),
                                      'episode_index': np.repeat([0, 1], 5)}),
                       root / 'data/chunk-000/file-000.parquet')
        lists = lambda rows: pyarrow.array([list(map(float, r)) for r in rows],  # noqa: E731
                                           type=pyarrow.list_(pyarrow.float64()))
        episodes = {'episode_index': [0, 1]}
        for key, values in ((pa.STATE, state), (pa.ACTION, state + 1)):
            for stat, f in (('min', np.min), ('mean', np.mean), ('std', np.std)):
                episodes[f'stats/{key}/{stat}'] = lists([f(values[:5], 0), f(values[5:], 0)])
            episodes[f'stats/{key}/count'] = lists([[5], [5]])
        pq.write_table(pyarrow.table(episodes), root / 'meta/episodes/chunk-000/file-000.parquet')
        (root / 'meta/stats.json').write_text(json.dumps(
            {key: {'min': v.min(0).tolist(), 'q50': np.median(v, 0).tolist(),
                   'std': v.std(0).tolist(), 'count': [10]}
             for key, v in ((pa.STATE, state), (pa.ACTION, state + 1))}))
        if zeros:
            pa.write_zeros(root / 'meta' / pa.ZEROS, zeros)
        return root, state

    def test_rezero_shifts_the_moved_zero_s_joint_and_nothing_else(self):
        import pyarrow.parquet as pq
        rig = Rig(self)
        root, state = self.dataset(rig)
        roll = NAMES.index('wrist_roll')
        with self.assertRaises(SystemExit):                     # it must be told the old zeros
            pa.mode_rezero(rig.args(name='demo', recorded=None))
        pa.mode_rezero(rig.args(name='demo', recorded='wrist_roll=2089'))
        table = pq.read_table(root / 'data/chunk-000/file-000.parquet')
        got = np.stack(table.column(pa.STATE).to_pylist())
        want = state.copy()
        want[:, roll] += self.SHIFT
        np.testing.assert_allclose(got, want, atol=1e-4)
        np.testing.assert_allclose(np.stack(table.column(pa.ACTION).to_pylist()), want + 1, atol=1e-4)
        episodes = pq.read_table(root / 'meta/episodes/chunk-000/file-000.parquet').to_pydict()
        self.assertAlmostEqual(episodes[f'stats/{pa.STATE}/min'][1][roll], 30 + roll + self.SHIFT, 4)
        self.assertAlmostEqual(episodes[f'stats/{pa.STATE}/std'][1][roll], np.std(state[5:, roll]), 6)
        self.assertEqual(episodes[f'stats/{pa.STATE}/count'], [[5], [5]])
        stats = json.loads((root / 'meta/stats.json').read_text())
        self.assertAlmostEqual(stats[pa.ACTION]['q50'][roll], np.median(state[:, roll]) + 1 + self.SHIFT, 4)
        self.assertAlmostEqual(stats[pa.STATE]['min'][0], 0.0)
        self.assertAlmostEqual(stats[pa.STATE]['std'][roll], state[:, roll].std(), 6)
        self.assertEqual(pa.read_zeros(root / 'meta' / pa.ZEROS), self.profile())
        backups = list((rig.data / '.before-rezero').glob('demo-*'))
        self.assertEqual(len(backups), 1)
        before = pq.read_table(backups[0] / 'data/chunk-000/file-000.parquet')
        np.testing.assert_allclose(np.stack(before.column(pa.STATE).to_pylist()), state)
        pa.mode_rezero(rig.args(name='demo', recorded=None))   # through the profile's now: no change
        np.testing.assert_allclose(np.stack(pq.read_table(root / 'data/chunk-000/file-000.parquet')
                                            .column(pa.STATE).to_pylist()), want, atol=1e-4)

    # open_dataset imports LeRobot before it reads the zeros.
    @unittest.skipUnless(HAVE_LEROBOT, 'needs LeRobot (make policy-setup)')
    def test_a_dataset_through_other_zeros_is_not_added_to_or_trained_on(self):
        rig = Rig(self)
        old = dict(self.profile(), wrist_roll=[2089, 1])
        self.dataset(rig, 'old', zeros=old)
        self.dataset(rig, 'unsaid')
        with self.assertRaisesRegex(RuntimeError, 'other servo zeros'):
            pa.open_dataset('old', NAMES, zeros=self.profile())
        with self.assertRaisesRegex(RuntimeError, 'does not say'):
            pa.open_dataset('unsaid', NAMES, zeros=self.profile())
        with mock.patch.object(pa.subprocess, 'call') as call, \
                mock.patch.object(pa, 'best_device', return_value='mps'), \
                self.assertRaisesRegex(SystemExit, 'other servo zeros'):
            pa.mode_train(rig.args(name='old', device='mps'))
        call.assert_not_called()

    def test_a_model_says_its_zeros_and_one_through_others_is_not_run(self):
        rig = Rig(self)
        self.dataset(rig, 'cube', zeros=self.profile())
        out = rig.data / 'runs/cube-act-x'

        def train(cmd):                         # LeRobot leaves a checkpoint
            (out / 'checkpoints/last/pretrained_model').mkdir(parents=True)
            return 0
        with mock.patch.object(pa.subprocess, 'call', side_effect=train), \
                mock.patch.object(pa, 'best_device', return_value='mps'), \
                mock.patch.object(pa, 'train_command', return_value=(['lerobot-train'], out)):
            pa.mode_train(rig.args(name='cube', device='mps'))
        model = out / 'checkpoints/last/pretrained_model'
        self.assertEqual(pa.read_zeros(model / pa.ZEROS), self.profile())
        cal = sb.load_profile()['joints']
        with mock.patch.object(pa, 'Model', lambda path, device, **kw: FakeModel(np.zeros(6))):
            pa.load_model(rig.args(model=str(model), device='cpu'), cal)
            pa.write_zeros(model / pa.ZEROS, dict(self.profile(), wrist_roll=[2089, 1]))
            with self.assertRaisesRegex(SystemExit, 'wrist_roll 2089 there, 1105 in the profile'):
                pa.load_model(rig.args(model=str(model), device='cpu'), cal)


@unittest.skipUnless(os.environ.get('POLICY_SMOKE'), 'POLICY_SMOKE=1 runs LeRobot for real')
class LeRobotSmoke(unittest.TestCase):
    """The whole software chain with LeRobot itself: dataset, training, loading, acting."""

    def test_record_train_load_act(self):
        import subprocess
        tmp = pathlib.Path(tempfile.mkdtemp(prefix='policy_smoke_'))
        self.addCleanup(shutil.rmtree, tmp, True)
        with mock.patch.object(pa, 'DATASETS', tmp), mock.patch.object(pa, 'RUNS', tmp / 'runs'):
            ds = pa.open_dataset('smoke', NAMES)
            rng = np.random.default_rng(0)
            for _ in range(2):
                rows = [(rng.normal(0, 20, 6).astype(np.float32),
                         {'front': rng.integers(0, 255, (pa.HEIGHT, pa.WIDTH, 3), dtype=np.uint8)})
                        for _ in range(40)]
                for frame in pa.episode_frames(rows, 'touch the cube'):
                    ds.add_frame(frame)
                ds.save_episode()
            ds.finalize()
            again = pa.open_dataset('smoke', NAMES)      # carried on, not recreated
            self.assertEqual(again.meta.total_episodes, 2)
            again.finalize()
            self.assertEqual(pa.dataset_task('smoke'), 'touch the cube')
            device = 'mps' if __import__('torch').backends.mps.is_available() else 'cpu'
            cmd, out = pa.train_command('smoke', 'act', steps=4, batch=2, device=device)
            cmd += ['--log_freq=1', '--policy.chunk_size=10',
                    '--policy.n_action_steps=10']
            done = subprocess.run(cmd, capture_output=True, text=True)
            self.assertEqual(done.returncode, 0, done.stdout[-3000:] + done.stderr[-3000:])
            path = pa.latest_model('smoke')
            self.assertIsNotNone(path, f'no checkpoint under {out}')
            model = pa.Model(path, device)
            model.reset()
            action = model.act(np.zeros(6, np.float32), {'front': np.zeros((pa.HEIGHT, pa.WIDTH, 3), np.uint8)},
                               'touch the cube')
            self.assertEqual(action.shape, (6,))
            self.assertTrue(np.all(np.isfinite(action)))

    def test_two_cameras_record_train_load_act_and_a_front_only_copy(self):
        import subprocess
        tmp = pathlib.Path(tempfile.mkdtemp(prefix='policy_smoke2_'))
        self.addCleanup(shutil.rmtree, tmp, True)
        both = ['front', 'wrist']
        with mock.patch.object(pa, 'DATASETS', tmp), mock.patch.object(pa, 'RUNS', tmp / 'runs'):
            ds = pa.open_dataset('two', NAMES, cameras=both)
            rng = np.random.default_rng(1)
            for _ in range(2):
                rows = [(rng.normal(0, 20, 6).astype(np.float32),
                         {c: rng.integers(0, 255, (pa.HEIGHT, pa.WIDTH, 3), dtype=np.uint8) for c in both})
                        for _ in range(40)]
                for frame in pa.episode_frames(rows, 'touch the cube'):
                    ds.add_frame(frame)
                ds.save_episode()
            ds.finalize()
            with self.assertRaises(RuntimeError) as ctx:          # carried on without the wrist camera
                pa.open_dataset('two', NAMES)
            self.assertIn('WRIST_CAMERA', str(ctx.exception))
            self.assertEqual(pa.dataset_cameras('two'), both)
            front = pa.camera_subset('two', ['front'])
            self.assertEqual(front, 'two-front')
            self.assertEqual(pa.dataset_cameras(front), ['front'])
            self.assertEqual(pa.episode_count(front), 2)
            device = 'mps' if __import__('torch').backends.mps.is_available() else 'cpu'
            for name, cams in (('two', both), (front, ['front'])):
                cmd, out = pa.train_command(name, 'act', steps=4, batch=2, device=device)
                cmd += ['--log_freq=1', '--policy.chunk_size=10', '--policy.n_action_steps=10']
                done = subprocess.run(cmd, capture_output=True, text=True)
                self.assertEqual(done.returncode, 0, done.stdout[-3000:] + done.stderr[-3000:])
                model = pa.Model(pa.latest_model(name), device)
                self.assertEqual(model.cameras, cams)
                model.reset()
                frames = {c: np.zeros((pa.HEIGHT, pa.WIDTH, 3), np.uint8) for c in cams}
                action = model.act(np.zeros(6, np.float32), frames, 'touch the cube')
                self.assertEqual(action.shape, (6,))
                self.assertTrue(np.all(np.isfinite(action)))


if __name__ == '__main__':
    unittest.main(verbosity=1)
