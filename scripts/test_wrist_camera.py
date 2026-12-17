#!/usr/bin/env python3
# Copyright 2026 3VN Systems
# SPDX-License-Identifier: Apache-2.0
"""
The wrist camera's hand-eye solve, with no camera and no arm.

A camera is put on the mount a few millimetres and degrees from where
the profile assumes it; the board lies on the table in front of the
arm; arm poses are drawn at random and kept when the whole board is in
the picture. Each kept pose's corners are drawn through a lens with
distortion, plus noise, and solve() must find the camera it was given.

    make wrist-cam-test               (needs OpenCV: runs in .venv-host)
"""
import math
import pathlib
import shutil
import sys
import tempfile
import unittest

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import wrist_camera as wc  # noqa: E402

K = np.array([[470.0, 0, 322.0], [0, 470.0, 236.0], [0, 0, 1]])
D = np.array([-0.28, 0.09, 0.0004, -0.0003, 0.0])
W, H = 640, 480
PATTERN, SQUARE_MM = (9, 6), 25.0


def truth(arm):
    """The camera the test hides: 4 mm and 3 deg from the profile's guess."""
    assumed = arm.camera_on_link(arm.part['camera'])
    nudge = wc.matrix([0.03, -0.035, 0.02], [0.002, -0.003, 0.0025])
    return assumed @ nudge


BOARD = wc.matrix([0.0, 0.0, math.radians(80)], [0.28, -0.08, 0.0])


def poses(arm, x, n, seed=1, noise=0.2, roll_only=False, pattern=PATTERN):
    rng = np.random.default_rng(seed)
    points = wc.board_points(pattern, SQUARE_MM)
    out_poses, out_corners, out_q = [], [], []
    centre = {'shoulder_pan': 0.0, 'shoulder_lift': 0.0, 'elbow_flex': 0.3,
              'wrist_flex': 1.2, 'wrist_roll': 0.0}
    spread = {'shoulder_pan': 0.5, 'shoulder_lift': 0.5, 'elbow_flex': 0.5,
              'wrist_flex': 0.5, 'wrist_roll': 1.5}
    tries = 0
    while len(out_poses) < n and tries < 20000:
        tries += 1
        if roll_only and out_q:
            q = dict(out_q[0], wrist_roll=float(rng.uniform(-1.5, 1.5)))
        else:
            q = {j: float(rng.uniform(c - spread[j], c + spread[j])) for j, c in centre.items()}
        pose = arm.link_pose(q)
        cam_board = np.linalg.inv(pose @ x) @ BOARD
        depth = (cam_board[:3, :3] @ points.T).T + cam_board[:3, 3]
        if depth[:, 2].min() < 0.08:
            continue
        px = wc.project(points, cam_board, K, D)
        if px[:, 0].min() < 15 or px[:, 1].min() < 15 or px[:, 0].max() > W - 15 \
                or px[:, 1].max() > H - 15:
            continue
        out_poses.append(pose)
        out_corners.append(px + rng.normal(0, noise, px.shape))
        out_q.append(q)
    return out_poses, out_corners, out_q


class Solve(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.arm = wc.Arm(wc.load_profile())
        cls.x = truth(cls.arm)
        cls.points = wc.board_points(PATTERN, SQUARE_MM)

    def test_finds_the_hidden_camera(self):
        link_poses, corners, _ = poses(self.arm, self.x, 15)
        self.assertEqual(len(link_poses), 15, 'the test drew too few poses that see the board')
        x, b, report = wc.solve(link_poses, corners, self.points, K, D)
        self.assertLess(np.linalg.norm(x[:3, 3] - self.x[:3, 3]) * 1000, 1.0)
        self.assertLess(wc.angle_deg(self.x[:3, :3].T @ x[:3, :3]), 0.3)
        self.assertLess(np.linalg.norm(b[:3, 3] - BOARD[:3, 3]) * 1000, 1.0)
        self.assertLess(report['rms_px'], 0.4)
        self.assertLess(report['board_tilt_deg'], 0.5)
        self.assertEqual(report['dropped'], [])

    def test_a_pose_read_while_moving_is_dropped(self):
        link_poses, corners, q = poses(self.arm, self.x, 15, seed=2)
        bad = dict(q[4], elbow_flex=q[4]['elbow_flex'] + math.radians(4))
        link_poses[4] = self.arm.link_pose(bad)
        x, _, report = wc.solve(link_poses, corners, self.points, K, D)
        self.assertEqual(report['dropped'], [4])
        self.assertLess(np.linalg.norm(x[:3, 3] - self.x[:3, 3]) * 1000, 1.0)

    def test_turning_about_one_axis_is_refused(self):
        link_poses, corners, _ = poses(self.arm, self.x, 12, seed=3, roll_only=True)
        if len(link_poses) < wc.MIN_POSES:
            self.skipTest('rolling alone kept the board in view too rarely')
        with self.assertRaisesRegex(ValueError, 'about any other'):
            wc.solve(link_poses, corners, self.points, K, D)

    def test_a_chess_board_read_from_any_corner(self):
        # 7 x 7 inner corners (a chess board's 8 x 8 squares): the corner
        # finder may number them from any of four corners. Each pose's
        # corners are renumbered at random, as it might; align() must put
        # them back in one order, or the board seems to spin.
        pattern = (7, 7)
        points = wc.board_points(pattern, SQUARE_MM)
        link_poses, corners, _ = poses(self.arm, self.x, 15, seed=5, pattern=pattern)
        rng = np.random.default_rng(9)
        perms = wc.orderings(pattern)
        self.assertEqual(len(perms), 4)
        shuffled = [c[perms[rng.integers(4)]] for c in corners]
        x, _, report = wc.solve(link_poses, shuffled, points, K, D, pattern=pattern)
        self.assertLess(np.linalg.norm(x[:3, 3] - self.x[:3, 3]) * 1000, 1.0)
        self.assertLess(report['rms_px'], 0.4)
        self.assertLess(max(report['turn_mismatch_deg'].values()), 0.5)

    def test_a_wrist_roll_read_a_quarter_turn_off_is_named(self):
        # The real arm, 2026-12-16: wrist_roll's zero_count (2089, set by
        # eye) was 86.6 deg out, so the camera seemed 87 deg round the
        # wrist from the profile's, and numbering the chess board by the
        # profile's camera failed. Numbered by turns it solves, and
        # roll_off names the turn about the roll axis.
        pattern = (7, 7)
        points = wc.board_points(pattern, SQUARE_MM)
        off = math.radians(86.6)
        link_poses, corners, q = poses(self.arm, self.x, 15, seed=6, pattern=pattern)
        read = [self.arm.link_pose(dict(qq, wrist_roll=qq['wrist_roll'] - off)) for qq in q]
        rng = np.random.default_rng(10)
        perms = wc.orderings(pattern)
        shuffled = [c[perms[rng.integers(4)]] for c in corners]
        x, _, report = wc.solve(read, shuffled, points, K, D, pattern=pattern)
        self.assertLess(report['rms_px'], 0.4)
        assumed = self.arm.camera_on_link(self.arm.part['camera'])
        twist, swing = wc.roll_off(self.arm, x, assumed)
        # The hidden camera is itself 3 deg from the profile's (truth()).
        self.assertAlmostEqual(twist, 86.6, delta=3.5)
        self.assertLess(swing, 4.0)
        twist_true, _ = wc.roll_off(self.arm, x, self.x)
        self.assertAlmostEqual(twist_true, 86.6, delta=0.3)

    def test_a_long_board_can_be_read_backwards(self):
        # The folded half of the chess board: 3 x 7 inner corners, the same turned 180 deg.
        self.assertEqual(len(wc.orderings((3, 7))), 2)
        self.assertEqual(len(wc.orderings((9, 6))), 2)

    def test_too_few_poses_is_refused(self):
        link_poses, corners, _ = poses(self.arm, self.x, 5, seed=4)
        with self.assertRaisesRegex(ValueError, 'at least'):
            wc.solve(link_poses, corners, self.points, K, D)

    def test_the_profile_block_round_trips(self):
        block = self.arm.camera_block(self.arm.camera_on_link(self.arm.part['camera']))
        for key in ('at_mm', 'look', 'up'):
            np.testing.assert_allclose(block[key], self.arm.part['camera'][key], atol=1e-3)

    def test_write_keeps_the_rest_of_the_profile(self):
        folder = pathlib.Path(tempfile.mkdtemp())
        try:
            copy = folder / 'profile.yaml'
            shutil.copy(wc.PROFILE, copy)
            before = copy.read_text()
            real, wc.PROFILE = wc.PROFILE, copy
            try:
                wc.write_profile({'at_mm': [1.5, 66, 7.25], 'look': [0, -0.4, 0.9165],
                                  'up': [0, 0.9165, 0.4]}, 77.4, 'datasets/calibration/x.yaml')
                profile = wc.load_profile()
            finally:
                wc.PROFILE = real
            cam = profile['fitted']['wrist_cam']['camera']
            self.assertEqual(cam['at_mm'], [1.5, 66, 7.25])
            self.assertEqual(cam['hfov_deg'], 77.4)
            self.assertEqual(cam['provenance'], 'measured')
            after = copy.read_text()
            self.assertEqual(len(before.splitlines()), len(after.splitlines()))
            changed = [a for a, b in zip(before.splitlines(), after.splitlines()) if a != b]
            self.assertEqual(len(changed), 5)
        finally:
            shutil.rmtree(folder)


class SolveCommand(unittest.TestCase):
    """`solve` on a saved session, as make wrist-cam-solve runs it."""

    def test_a_roll_zero_a_quarter_turn_out_is_named_and_not_written(self):
        # Counts as the real servos gave them, with wrist_roll's true zero
        # 985 counts (86.6 deg) from the profile's: the solve reads angles
        # from the counts through the profile, names the zero the camera
        # implies, and will not write a camera with the wrong zero in it.
        import contextlib  # noqa: PLC0415
        import io  # noqa: PLC0415
        import types  # noqa: PLC0415
        import yaml  # noqa: PLC0415
        profile = wc.load_profile()
        arm = wc.Arm(profile)
        pattern = (7, 7)
        _, corners, qs = poses(arm, truth(arm), 14, seed=7, pattern=pattern)
        cal = profile['joints']
        true_zero = dict({n: cal[n]['zero_count'] for n in cal},
                         wrist_roll=cal['wrist_roll']['zero_count'] - 985)
        folder = pathlib.Path(tempfile.mkdtemp())
        try:
            session = folder / 'session'
            session.mkdir()
            doc = {'when': 'test', 'pattern': list(pattern), 'square_mm': SQUARE_MM,
                   'lens': 'lens.yaml', 'port': '/dev/x',
                   'zeros': {n: cal[n]['zero_count'] for n in cal},
                   'poses': [{'image': f'pose-{i:03d}.png', 'q': {},
                              'counts': {n: int(round(true_zero[n] + cal[n]['direction']
                                                      * q.get(n, 0.0) / wc.RAD_PER_COUNT))
                                         for n in cal},
                              'corners': c.tolist()} for i, (q, c) in enumerate(zip(qs, corners))]}
            (session / 'poses.yaml').write_text(yaml.safe_dump(doc))
            copy = folder / 'profile.yaml'
            shutil.copy(wc.PROFILE, copy)
            before = copy.read_text()
            real = (wc.load_lens, wc.PROFILE)
            wc.load_lens = lambda path: (types.SimpleNamespace(width=W, height=H), K, D)
            wc.PROFILE = copy
            out = io.StringIO()
            try:
                with contextlib.redirect_stdout(out):
                    code = wc.cmd_solve(types.SimpleNamespace(
                        session=str(session), lens=None, out=str(folder / 'record.yaml'),
                        write=True))
            finally:
                wc.load_lens, wc.PROFILE = real
            text = out.getvalue()
            self.assertEqual(code, 1, text)
            self.assertEqual(copy.read_text(), before)
            implied = yaml.safe_load((folder / 'record.yaml').read_text())['roll_off']
            # truth() puts the camera 3 deg from the profile's; about 1 of
            # it is about the roll axis, 11 counts or so.
            self.assertLess(abs(implied['zero_count']['implied'] - true_zero['wrist_roll']), 40)
            self.assertIn(f"zero_count would be {implied['zero_count']['implied']}", text)
        finally:
            shutil.rmtree(folder)


class Capture(unittest.TestCase):
    """The capture loop with a fake arm and camera: the limp arm held still at
    a few poses, the board's corners where the hidden camera would see them."""

    def test_each_pose_is_on_disk_as_soon_as_it_is_saved(self):
        # 2026-12-16: the first real session saved 27 pictures and no
        # poses.yaml. It was ended some way that runs no clean-up (window
        # closed, program quit), and the file was written only at the end.
        # Here the disk is read inside the loop, before any clean-up: what a
        # closed window would leave.
        import types  # noqa: PLC0415
        arm = wc.Arm(wc.load_profile())
        _, corners, qs = poses(arm, truth(arm), 4, seed=5)
        hold = 30                                  # 1.5 s still at each pose
        names = list(qs[0]) + ['gripper']
        clock, tick, on_disk = [0.0], [0], []
        folder = pathlib.Path(tempfile.mkdtemp())

        def now_index():
            return min(tick[0] // hold, len(qs) - 1)

        class Bus:
            def __init__(self, port):
                self.names = names

            def torque_state(self):
                return {n: 0 for n in names}

            def positions(self):
                return dict(qs[now_index()], gripper=0.0)

            def counts(self):
                return {n: 2048 for n in names}

        class Camera:
            def read(self):
                found = list(folder.glob('*/poses.yaml'))
                on_disk.append(len(wc.yaml.safe_load(found[0].read_text())['poses'])
                               if found else 0)
                clock[0] += 0.05
                tick[0] += 1
                if tick[0] > hold * len(qs):
                    return False, None
                return True, np.zeros((H, W, 3), np.uint8)

            def release(self):
                pass

        real = dict(bus=sys.modules.get('so101_bus'), time=wc.time, lens=wc.load_lens,
                    sessions=wc.SESSIONS, open=wc.camera_host.open_camera,
                    find=wc.camera_host.find_corners, edge=wc.camera_host.edge_width,
                    show=wc.cv2.imshow, key=wc.cv2.waitKey, close=wc.cv2.destroyAllWindows)
        sys.modules['so101_bus'] = types.SimpleNamespace(Bus=Bus, find_port=lambda: '/dev/x')
        wc.time = types.SimpleNamespace(monotonic=lambda: clock[0], strftime=wc.time.strftime)
        wc.load_lens = lambda path: (types.SimpleNamespace(width=W, height=H), K, D)
        wc.SESSIONS = folder
        wc.camera_host.open_camera = lambda *a, **k: Camera()
        wc.camera_host.find_corners = lambda frame, pattern: \
            corners[now_index()].astype(np.float32).reshape(-1, 1, 2)
        wc.camera_host.edge_width = lambda *a: 2.0
        wc.cv2.imshow = lambda *a: None
        wc.cv2.waitKey = lambda *a: -1
        wc.cv2.destroyAllWindows = lambda: None
        try:
            args = types.SimpleNamespace(camera='0', port=None, cols=PATTERN[0],
                                         rows=PATTERN[1], square_mm=SQUARE_MM,
                                         lens=str(wc.LENS), auto=True)
            wc.cmd_capture(args)
        finally:
            if real['bus'] is None:
                del sys.modules['so101_bus']
            else:
                sys.modules['so101_bus'] = real['bus']
            wc.time, wc.load_lens, wc.SESSIONS = real['time'], real['lens'], real['sessions']
            wc.camera_host.open_camera = real['open']
            wc.camera_host.find_corners, wc.camera_host.edge_width = real['find'], real['edge']
            wc.cv2.imshow, wc.cv2.waitKey = real['show'], real['key']
            wc.cv2.destroyAllWindows = real['close']
            shutil.rmtree(folder)
        self.assertEqual(on_disk[-1], len(qs))     # all four, before any clean-up ran
        self.assertEqual(sorted(set(on_disk)), list(range(len(qs) + 1)))


if __name__ == '__main__':
    unittest.main(verbosity=2)
