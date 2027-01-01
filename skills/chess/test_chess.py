#!/usr/bin/env python3
# Copyright 2026 3VN Systems
# SPDX-License-Identifier: Apache-2.0
"""
The scripted chess mover (chess_board.py, chess_mover.py), offline: no
arm, no camera, nothing written to datasets/.

    .venv-host/bin/python -I skills/chess/test_chess.py
    VERBOSE=1 .venv-host/bin/python -I skills/chess/test_chess.py   prints what the mover says

* the board: squares from a board pose and which side white sits on; a
  picture of the board drawn from a known camera, found by camera_host's
  finder and solved back to the board within a millimetre, shots whose
  corners were numbered from different corners agreeing, the colours
  saying whether a1 came out dark;
* the position: captures, castling, en passant, promotion, and what is
  refused;
* reach and planning, on the profile's own kinematics: grips straight
  down near the arm, leaning farther out, refused out of reach; the
  piece put down on the square's centre; the arm resting over the board,
  a refused square, a neighbour in the jaws' way, all refused;
* a whole move on arm/fake_arm.py's simulated bus (as
  test_gain_test.py drives it), the jaw stopped by a piece between the
  jaws, from the folded rest back to it.
"""

import contextlib
import io
import json
import math
import os
import pathlib
import re
import shutil
import sys
import tempfile
import types
import unittest
from unittest import mock

import cv2
import numpy as np
import yaml

HERE = pathlib.Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parents[1] / 'arm'), str(HERE.parents[1] / 'vision')]
import board_find as bf  # noqa: E402
import chess_board as cb  # noqa: E402
import chess_mover as cm  # noqa: E402
import fake_arm as fa  # noqa: E402
import landings as ld  # noqa: E402
import pick_place as pp  # noqa: E402
import servo_ids as si  # noqa: E402
import so101_bus as sb  # noqa: E402
import test_gain_test as tg  # noqa: E402  (Clock and Link over a FakeArm)
import wrist_camera as wc  # noqa: E402

VERBOSE = bool(os.environ.get('VERBOSE'))

#: A small set for 1 inch squares, as a test's own numbers (not the user's).
PIECES = {
    'what': 'a test set', 'provenance': 'assumed', 'board_thickness_mm': 12,
    'pieces': {
        'pawn': {'height_mm': 26, 'base_mm': 16, 'body_mm': 11, 'grip_height_mm': 21, 'grip_width_mm': 9},
        'rook': {'height_mm': 30, 'base_mm': 17, 'body_mm': 13, 'grip_height_mm': 22, 'grip_width_mm': 12},
        'knight': {'height_mm': 35, 'base_mm': 17, 'body_mm': 13, 'grip_height_mm': 22, 'grip_width_mm': 11},
        'bishop': {'height_mm': 40, 'base_mm': 17, 'body_mm': 12, 'grip_height_mm': 24, 'grip_width_mm': 10},
        'queen': {'height_mm': 46, 'base_mm': 18, 'body_mm': 12, 'grip_height_mm': 28, 'grip_width_mm': 10},
        'king': {'height_mm': 50, 'base_mm': 18, 'body_mm': 12, 'grip_height_mm': 30, 'grip_width_mm': 11},
    }}
#: The board in front of the arm, its middle 215 mm out from the pan axis, rank 1 nearest.
BOARD_AT = '215,0,0'
#: The arm folded at its rest (2026-12-17) turned 69 deg to the side, away from the board.
PAN_ASIDE = 1.2
#: The 12-17 rest's counts, the pan turned aside: what the servos read there.
REST_COUNTS = {1: 2032 + int(round(PAN_ASIDE / fa.RAD_PER_COUNT)), 2: 897, 3: 3060, 4: 2935,
               5: 2136, 6: 2085}


def pieces():
    out = yaml.safe_load(yaml.safe_dump(PIECES))
    for p in out['pieces'].values():
        p.setdefault('base_height_mm', cb.BASE_HEIGHT_MM)
    return cm.grip_pieces(out)


_PLANNER = None


def planner():
    """One offline planner for every test (about 3 s to build: the mount's mesh)."""
    global _PLANNER
    if _PLANNER is None:
        _PLANNER = cm.Planner()
    return _PLANNER


def quiet(test):
    said = []

    def keep(text=''):
        said.append(text)
        if VERBOSE:
            print(text, flush=True)
    for target in (cm, pp, sb):
        patcher = mock.patch.object(target, 'say', keep)
        patcher.start()
        test.addCleanup(patcher.stop)
    return said


def rest(pan=PAN_ASIDE):
    return dict(cm.REST, shoulder_pan=pan)


# ------------------------------------------------------------ a picture of the board

K = np.array([[600.0, 0, 320], [0, 600.0, 240], [0, 0, 1]])
D = np.zeros(5)


def look_at(eye, target, up=(1.0, 0.0, 0.0)):
    """A camera at `eye` looking at `target`, OpenCV's axes (z out, y down the picture), 4 x 4."""
    z = np.asarray(target, float) - eye
    z /= np.linalg.norm(z)
    x = np.cross(z, up)
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    m = np.eye(4)
    m[:3, 0], m[:3, 1], m[:3, 2], m[:3, 3] = x, y, z, eye
    return m


_RAYS = {}


def _rays(k, d, size, over):
    """Each picture point's ray in the camera frame (z 1), `over` x `over` points a pixel."""
    key = (np.asarray(k, float).tobytes(), np.asarray(d, float).tobytes(), size, over)
    if key not in _RAYS:
        w, h = size
        u, v = np.meshgrid((np.arange(w * over) + 0.5) / over - 0.5, (np.arange(h * over) + 0.5) / over - 0.5)
        xy = cv2.undistortPoints(np.c_[u.ravel(), v.ravel()].reshape(-1, 1, 2), k, d).reshape(-1, 2)
        _RAYS[key] = np.c_[xy, np.ones(len(xy))]
    return _RAYS[key]


def draw_board(camera_in_base, corner0, truth, light=205, dark=70, wood=60, inlay=215, k=K, d=D,
               size=(640, 480), over=2, balls=(), pawns=()):
    """
    The user's board as the camera sees it: the wood border, the light
    inlay strip, the 64 squares, a1 dark as `truth` (a Board) names them.
    `corner0` is the board frame (the first inner corner, x along a row
    of corners, y along a column) in the base frame. Each pixel is the
    mean of `over` x `over` rays traced from the camera to the board's top
    (so a board partly under or behind the camera, close by, comes out
    right too). `balls`: (centre, radius m, shade) standing over it.
    `pawns`: (middle at the board's top, sizes, colour BGR), each whole:
    foot, stem and ball; one in the jaws with how it is turned too (3 x 3).
    Returns a BGR picture.
    """
    s = cb.SQUARE
    lo, hi = -s, 7 * s
    dirs = _rays(k, d, size, over) @ camera_in_base[:3, :3].T
    origin, normal, at = camera_in_base[:3, 3], corner0[:3, 2], corner0[:3, 3]
    with np.errstate(divide='ignore', invalid='ignore'):
        t = ((at - origin) @ normal) / (dirs @ normal)
    hit = origin + np.where(t > 0, t, np.nan)[:, None] * dirs
    u, v = ((hit - at) @ corner0[:3, :2]).T
    shades = np.empty((8, 8))
    for i in range(8):
        for j in range(8):
            middle = corner0[:3, :3] @ np.array([lo + (i + 0.5) * s, lo + (j + 0.5) * s, 0.0]) + corner0[:3, 3]
            f, r, _ = truth.local(middle)
            shades[i, j] = dark if cb.dark(cb.square_name(round(f), round(r))) else light
    image = np.full(len(u), 150.0)
    with np.errstate(invalid='ignore'):
        for grow, shade in ((cm.BORDER, wood), (0.2 * 0.0254, inlay)):
            image[(u > lo - grow) & (u < hi + grow) & (v > lo - grow) & (v < hi + grow)] = shade
        on = (u > lo) & (u < hi) & (v > lo) & (v < hi)
    i = np.floor((u[on] - lo) / s).astype(int).clip(0, 7)
    j = np.floor((v[on] - lo) / s).astype(int).clip(0, 7)
    image[on] = shades[i, j]
    near = np.where(t > 0, t, np.inf)
    for centre, radius, shade in balls:
        oc = origin - np.asarray(centre, float)
        a, b, c = np.einsum('ij,ij->i', dirs, dirs), 2 * dirs @ oc, oc @ oc - radius ** 2
        with np.errstate(invalid='ignore'):
            tb = (-b - np.sqrt(b * b - 4 * a * c)) / (2 * a)
        hit_ball = (b * b - 4 * a * c >= 0) & (tb > 0) & (tb < near)
        image[hit_ball] = shade
        near = np.where(hit_ball, tb, near)
    w, h = size
    noise = np.random.default_rng(3).normal(0, 2.0, (h, w)).astype(np.float32)
    if not pawns:
        image = cv2.resize(image.reshape(h * over, w * over).astype(np.float32), (w, h), interpolation=cv2.INTER_AREA)
        return cv2.cvtColor(np.clip(image + noise, 0, 255).astype(np.uint8), cv2.COLOR_GRAY2BGR)
    colour = np.repeat(image[:, None], 3, 1)
    for middle, sizes, bgr, *turned in pawns:
        foot, ball = sizes['base_mm'] / 2000, sizes['body_mm'] / 2000
        top = sizes['height_mm'] / 1000 - ball
        turned = np.asarray(turned[0] if turned else np.eye(3), float)
        to = np.asarray(middle, float) + turned @ (0.0, 0.0, sizes['height_mm'] / 2000) - origin
        far, reach = np.linalg.norm(to), sizes['height_mm'] / 2000 + foot
        toward = dirs @ to / (np.linalg.norm(dirs, axis=1) * far)
        rays = np.flatnonzero(toward > (math.sqrt(1 - (reach / far) ** 2) if far > reach else 0.0))
        for radius, low, high in ((foot, 0.0, 0.0035), (0.62 * foot, 0.0035, 0.007), (0.55 * ball, 0.007, top),
                                  (ball, top, None)):
            t, facing = _hits((origin - np.asarray(middle, float)) @ turned, dirs[rays] @ turned, radius, low, high)
            seen = t < near[rays]
            colour[rays[seen]] = np.asarray(bgr, float) * (0.5 + 0.5 * facing[seen])[:, None]    # darker round its edge
            near[rays[seen]] = t[seen]
    image = cv2.resize(colour.reshape(h * over, w * over, 3).astype(np.float32), (w, h), interpolation=cv2.INTER_AREA)
    return np.clip(image + noise[..., None], 0, 255).astype(np.uint8)


def _hits(eye, dirs, radius, low, high):
    """
    Where rays from `eye` first hit an upright cylinder round the origin from `low` to `high`, or, `high`
    None, a ball with its middle `low` up: how far along each (inf: not at all), and how square on.
    """
    oc = eye - (0.0, 0.0, low)
    dim = 3 if high is None else 2
    a, b = np.einsum('ij,ij->i', dirs[:, :dim], dirs[:, :dim]), 2 * dirs[:, :dim] @ oc[:dim]
    c = oc[:dim] @ oc[:dim] - radius ** 2
    with np.errstate(invalid='ignore', divide='ignore'):
        t = (-b - np.sqrt(b * b - 4 * a * c)) / (2 * a)
        t = np.where(np.isfinite(t) & (t > 0), t, np.inf)
        far = np.where(np.isfinite(t), t, 0.0)
        normal = (oc[:dim] + far[:, None] * dirs[:, :dim]) / radius
        facing = np.abs((normal * dirs[:, :dim]).sum(1)) / np.linalg.norm(dirs, axis=1)
        if high is None:
            return t, facing
        z = oc[2] + far * dirs[:, 2]
        t = np.where((z >= 0) & (z <= high - low), t, np.inf)
        lid = (high - low - oc[2]) / dirs[:, 2]
        on = lid > 0
        at = oc[:2] + np.where(on, lid, 0.0)[:, None] * dirs[:, :2]
        on &= (at ** 2).sum(1) <= radius ** 2
        flat = np.abs(dirs[:, 2]) / np.linalg.norm(dirs, axis=1)
    return np.where(on & (lid < t), lid, t), np.where(on & (lid < t), flat, facing)


def corner0_at(centre, turn_deg):
    """The board frame with the board's middle at `centre` (base frame, m), turned about up."""
    a = math.radians(turn_deg)
    m = np.eye(4)
    m[:3, 0] = (math.cos(a), math.sin(a), 0.0)
    m[:3, 1] = (-math.sin(a), math.cos(a), 0.0)
    m[:3, 2] = (0.0, 0.0, 1.0)
    m[:3, 3] = np.asarray(centre, float) - 3 * cb.SQUARE * (m[:3, 0] + m[:3, 1])
    return m


def board_frame(board):
    """draw_board's board frame (the first inner corner, x along the files) for a level Board."""
    m = np.eye(4)
    m[:3, 0], m[:3, 1], m[:3, 2] = board.file_axis, board.rank_axis, board.up
    m[:3, 3] = board.point(0.5, 0.5)
    return m


#: The starting position's squares.
START_SQUARES = [f + r for r in '1278' for f in 'abcdefgh']


def with_pieces(image, board, camera, squares, k=K, d=D, seed=1):
    """Pieces standing on `squares` as the camera sees them: a disc for the base, a thick line up 40 mm."""
    rng = np.random.default_rng(seed)
    out = image.copy()
    for n in squares:
        px, _ = bf.to_pixels(np.array([board.centre_of(n), board.centre_of(n, 0.04)]), camera, k, d)
        g = int(rng.integers(40, 220))
        cv2.line(out, tuple(int(v) for v in px[0]), tuple(int(v) for v in px[1]), (g, g, g), 18)
        cv2.circle(out, tuple(int(v) for v in px[0]), 12, (g, g, g), -1)
    return out


class StubArm:
    """wrist_camera.Arm's link_pose for shots whose 'q' is the gripper link's pose itself."""

    @staticmethod
    def link_pose(q):
        return q


# ------------------------------------------------------------ the board

class Squares(unittest.TestCase):

    def test_white_near_puts_rank_1_nearest_and_a_on_whites_left(self):
        board = cb.orient(corner0_at((0.25, 0.0, 0.014), 0), 'near', (0.04, 0.0))
        a1, h1, a8 = (board.centre_of(n) for n in ('a1', 'h1', 'a8'))
        self.assertLess(a1[0], a8[0], 'rank 8 is farther from the arm than rank 1')
        # White sits between the arm and the board, facing +x: its left is +y.
        self.assertGreater(a1[1], h1[1])
        self.assertAlmostEqual(np.linalg.norm(h1 - a1), 7 * cb.SQUARE, places=9)
        self.assertAlmostEqual(a1[2], 0.014, places=9)

    def test_each_side_and_each_numbering_of_the_corners_gives_the_same_squares(self):
        centre = np.array((0.25, 0.03, 0.014))
        want = None
        for turn in (0, 90, 180, 270):
            board = cb.orient(corner0_at(centre, turn), 'far', (0.04, 0.0))
            got = np.array([board.centre_of(n) for n in cb.all_squares()])
            if want is None:
                want = got
            np.testing.assert_allclose(got, want, atol=1e-9)
        far = cb.orient(corner0_at(centre, 0), 'far', (0.04, 0.0))
        left = cb.orient(corner0_at(centre, 0), 'left', (0.04, 0.0))
        self.assertGreater(far.centre_of('a1')[0], far.centre_of('a8')[0])
        self.assertGreater(left.centre_of('a1')[1], left.centre_of('a8')[1])

    def test_a_point_maps_back_to_its_square_and_offset(self):
        board = cb.orient(corner0_at((0.25, 0.0, 0.0), 30), 'near', (0.04, 0.0))
        p = board.centre_of('e4') + 0.003 * board.file_axis - 0.002 * board.rank_axis
        along_files, along_ranks = board.offset_mm('e4', p)
        self.assertAlmostEqual(along_files, 3.0, places=6)
        self.assertAlmostEqual(along_ranks, -2.0, places=6)
        self.assertTrue(cb.dark('a1') and cb.dark('h8') and not cb.dark('h1'))

    def test_a_board_record_round_trips(self):
        board = cb.orient(corner0_at((0.25, 0.01, 0.012), 12), 'near', (0.04, 0.0))
        again = cb.Board.from_record({'board': board.as_record()})
        np.testing.assert_allclose(again.centre_of('g7'), board.centre_of('g7'), atol=1e-4)

    def test_an_assumed_board_is_the_measured_one_not_its_mirror(self):
        # White far: a1 on the arm's right (-y), h1 on its left, as orient puts it.
        measured = cb.orient(corner0_at((0.29, -0.02, 0.025), 180), 'far', cm.pan_axis()[:2])
        ax = cm.pan_axis() * 1000
        assumed = cm.board_at(f'{290 - ax[0]},{-20 - ax[1]},180,25')
        for sq in ('a1', 'h1', 'd8', 'e8'):
            np.testing.assert_allclose(assumed.centre_of(sq), measured.centre_of(sq), atol=1e-6, err_msg=sq)
        self.assertLess(assumed.centre_of('a1')[1], assumed.centre_of('h1')[1])

    def test_a_tilted_measurement_is_laid_flat_at_the_known_height(self):
        frame = corner0_at((0.29, -0.019, 0.019), 184)
        c, s = math.cos(math.radians(4)), math.sin(math.radians(4))
        frame[:3, :3] = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]]) @ frame[:3, :3]
        tipped = cb.orient(frame, 'far', cm.pan_axis()[:2])
        tmp = pathlib.Path(tempfile.mkdtemp(prefix='test_chess_'))
        self.addCleanup(shutil.rmtree, tmp, True)
        (tmp / 'b.yaml').write_text(yaml.safe_dump({'board': tipped.as_record(), 'fit': {'apart_mm': [9.0]}}))
        quiet(self)
        board, _, _ = cm.load_board(tmp / 'b.yaml', {'board_thickness_mm': 25})
        self.assertAlmostEqual(board.tilt_deg(), 0.0, places=6)
        for sq in ('a1', 'h8'):
            self.assertAlmostEqual(board.centre_of(sq)[2], 0.025 + cm.ARM_LOW, places=6)
            np.testing.assert_allclose(board.centre_of(sq)[:2], tipped.centre_of(sq)[:2], atol=0.002)
        (tmp / 'm.yaml').write_text(yaml.safe_dump({'board': tipped.as_record(), 'surface_mm': 'measured'}))
        board, _, _ = cm.load_board(tmp / 'm.yaml', {'board_thickness_mm': 25})
        self.assertAlmostEqual(board.tilt_deg(), tipped.tilt_deg(), places=2)   # the record rounds


    def test_a_board_seen_by_the_wrong_camera_is_not_believed(self):
        flat = cb.orient(corner0_at((0.25, 0.01, 0.012), 12), 'near', (0.04, 0.0))
        self.assertEqual(cm.board_doubts(flat, [3.0, 4.1, 2.2]), [])
        # 2026-12-21: the real board, the limp arm held by hand: used, its scatter said.
        self.assertEqual(cm.board_doubts(flat, [17.2, 8.5, 8.7]), [])
        self.assertAlmostEqual(cm.mean_spread_mm([17.2, 8.5, 8.7]), 8.6, delta=0.1)
        # 2026-12-21: the room camera's picture through the wrist's joints.
        frame = corner0_at((0.201, -0.023, -0.650), 0)
        c, s = math.cos(math.radians(49)), math.sin(math.radians(49))
        frame[:3, :3] = np.array([[1, 0, 0], [0, c, -s], [0, s, c]]) @ frame[:3, :3]
        tipped = cb.orient(frame, 'near', (0.04, 0.0))
        doubts = '; '.join(cm.board_doubts(tipped, [66.5, 22.8, 47.3]))
        for words in ('592 mm below the arm', 'tilted 49 deg', '66 mm apart'):
            self.assertIn(words, doubts)
        tmp = pathlib.Path(tempfile.mkdtemp(prefix='test_chess_'))
        self.addCleanup(shutil.rmtree, tmp, True)
        (tmp / 'bad.yaml').write_text(yaml.safe_dump(
            {'board': tipped.as_record(), 'fit': {'apart_mm': [66.5, 22.8, 47.3]}}))
        with self.assertRaisesRegex(ValueError, 'not a believable board'):
            cm.load_board(tmp / 'bad.yaml')


class Picture(unittest.TestCase):

    def setUp(self):
        self.centre = np.array((0.25, 0.02, 0.014))
        self.corner0 = corner0_at(self.centre, 7)

    def shot(self, eye, cam):
        camera = look_at(np.asarray(eye, float), self.centre)
        image = draw_board(camera, self.corner0, cb.orient(self.corner0, 'near', (0.04, 0.0)))
        import camera_host  # noqa: PLC0415
        corners = camera_host.find_corners(image, cb.PATTERN)
        self.assertIsNotNone(corners, 'the finder did not find the drawn board')
        # The gripper link's pose that puts the camera there, for the given link -> camera.
        return image, {'q': camera @ np.linalg.inv(cam), 'corners': corners.reshape(-1, 2)}

    def test_a_drawn_board_is_found_and_solved_within_a_millimetre(self):
        cam = np.eye(4)
        cam[:3, 3] = (0.01, -0.06, 0.02)
        shots, images = [], []
        for eye in ((0.20, 0.0, 0.33), (0.24, 0.06, 0.32), (0.18, -0.05, 0.30)):
            image, shot = self.shot(eye, cam)
            shots.append(shot)
            images.append(image)
        # One shot numbered from another corner: the finder may start anywhere.
        perm = wc.orderings(cb.PATTERN)[2]
        shots[1]['corners'] = shots[1]['corners'][perm]
        board, mean, _, report = cm.board_from_shots(wc, StubArm(), cam, shots, K, D, 'near', (0.04, 0.0))
        truth = cb.orient(self.corner0, 'near', (0.04, 0.0))
        for n in ('a1', 'h1', 'e4', 'h8'):
            err = np.linalg.norm(board.centre_of(n) - truth.centre_of(n)) * 1000
            self.assertLess(err, 1.0, f'{n} {err:.2f} mm off')
        self.assertLess(max(report['apart_mm']), 1.0)
        self.assertLess(max(report['apart_deg']), 0.3)
        dark, light = cm.colour_check(wc, images[0], shots[0]['q'] @ cam, board, K, D)
        self.assertLess(dark, light - 50, 'a1 comes out dark when white sits where it does')
        wrong = cb.orient(mean, 'left', (0.04, 0.0))
        dark, light = cm.colour_check(wc, images[0], shots[0]['q'] @ cam, wrong, K, D)
        self.assertGreater(dark, light, 'white said to sit a quarter round: a1 comes out light')

    def test_a_click_on_a_piece_top_comes_back_as_its_offset(self):
        board = cb.orient(self.corner0, 'near', (0.04, 0.0))
        camera = look_at(np.array((0.22, 0.03, 0.30)), self.centre)
        top = board.centre_of('e4', 0.026) + 0.004 * board.file_axis + 0.0015 * board.rank_axis
        into = np.linalg.inv(camera)
        px, _ = cv2.projectPoints((into[:3, :3] @ top + into[:3, 3]).reshape(1, 3), np.zeros(3),
                                  np.zeros(3), K, D)
        u, v = px.reshape(2)
        at = ld.pixel_on_plane(u, v, K, D, camera, board.centre_of('e4', 0.026), board.up)
        a, b = board.offset_mm('e4', at)
        self.assertAlmostEqual(a, 4.0, places=3)
        self.assertAlmostEqual(b, 1.5, places=3)


class FindAgain(unittest.TestCase):
    """The board found again in a picture, near where it was (skills/chess/board_find.py)."""

    def setUp(self):
        self.centre = np.array((0.25, 0.02, 0.025))
        self.corner0 = corner0_at(self.centre, 7)
        self.truth = cb.orient(self.corner0, 'near', (0.04, 0.0))
        self.camera = look_at(np.array((0.17, 0.01, 0.29)), self.centre)
        self.empty = draw_board(self.camera, self.corner0, self.truth)
        self.full = with_pieces(self.empty, self.truth, self.camera, START_SQUARES)

    def off_mm(self, board):
        return max(np.linalg.norm(board.centre_of(n) - self.truth.centre_of(n)) for n in cb.all_squares()) * 1000

    def nudged(self, dx, dy, turn_deg):
        """Where the board was, before a hand slid it (dx, dy) m and turned it `turn_deg`."""
        return bf.slid(bf.slid(self.truth, -dx, -dy, 0.0), 0.0, 0.0, math.radians(-turn_deg))

    def test_a_board_nudged_under_the_starting_position_is_found_again(self):
        # The drawing puts its squares' edges about two thirds of a pixel right and down.
        for dx, dy, turn in ((0.006, -0.004, 1.5), (-0.009, 0.007, -3.0)):
            found = bf.find(self.full, self.nudged(dx, dy, turn), self.camera, K, D)
            self.assertIn('the pieces left in view', found['how'])
            self.assertGreaterEqual(found['corners'], 30)
            self.assertLess(self.off_mm(found['board']), 0.7)

    def test_a_board_moved_just_past_the_near_search_is_followed_when_further_is_allowed(self):
        was = self.nudged(0.0145, 0.0, 0.0)
        with self.assertRaisesRegex(bf.NotFound, 'measure it again'):
            bf.find(self.full, was, self.camera, K, D)
        found = bf.find(self.full, was, self.camera, K, D, wide=cm.LOOK_WIDE, grid=True)
        self.assertLess(self.off_mm(found['board']), 0.7)

    def test_a_board_seen_a_little_warped_is_found_the_same_whichever_corners_show(self):
        # 2026-12-23: the arm's joints put the camera a little off, so a flat board comes out up to
        # 4 mm from one only slid and turned: refused just over 1.2 mm, 6 looks in 48.
        tipped = self.camera.copy()
        a = math.radians(1.2)
        tipped[:3, :3] = self.camera[:3, :3] @ np.array([[1, 0, 0], [0, math.cos(a), -math.sin(a)],
                                                         [0, math.sin(a), math.cos(a)]])
        with self.assertRaisesRegex(bf.NotFound, 'do not fit one board'):
            bf.find(self.full, self.truth, tipped, K, D, rms_max=0.0004)
        whole = bf.find(self.empty, self.truth, tipped, K, D, grid=True)
        some = bf.find(self.full, self.truth, tipped, K, D, grid=True)
        self.assertIn('the pieces left in view', some['how'])
        self.assertLess(cm.furthest_mm(whole['board'], some['board']), 0.7)
        # A first look that saw only some corners: the warp of the others filled in from them.
        full = bf.filled(some['offsets'], some['board'])
        self.assertFalse(np.isnan(full).any())
        self.assertLess(np.linalg.norm(full - whole['offsets'], axis=1).max() * 1000, 1.0)

    def test_corners_that_are_not_the_board_s_are_left_out_of_the_one_grid(self):
        px, _ = bf.to_pixels(bf.grid_points(self.truth), self.camera, K, D)
        which = list(range(0, 49, 2))
        seen = px[which].copy()
        seen[[3, 9, 15]] += (7.0, -5.0)
        keep, full = bf.one_grid(seen, K, D, which)
        self.assertEqual(sorted(np.flatnonzero(~keep).tolist()), [3, 9, 15])
        self.assertLess(np.linalg.norm(full - px, axis=1).max(), 0.1)
        self.assertIsNone(bf.one_grid(px[:21], K, D, range(21)), 'three rows say too little of the rest')

    def test_an_empty_board_is_found_from_its_whole_grid_wherever_it_is(self):
        found = bf.find(self.empty, self.nudged(0.02, -0.01, 2.0), self.camera, K, D)
        self.assertTrue(found['how'].startswith('the whole grid (49'))
        self.assertLess(self.off_mm(found['board']), 0.7)

    def test_a_board_moved_too_far_under_the_pieces_is_refused(self):
        with self.assertRaisesRegex(bf.NotFound, 'moved more than 12 mm'):
            bf.find(self.full, self.nudged(0.02, 0.0, 0.0), self.camera, K, D)
        along = self.truth.file_axis * cb.SQUARE      # a whole square: never taken for its neighbour
        with self.assertRaisesRegex(bf.NotFound, 'measure it again'):
            bf.find(self.full, self.nudged(along[0], along[1], 0.0), self.camera, K, D)

    def test_a_board_moved_a_square_under_the_pieces_is_told_from_its_look_alikes_by_its_edge(self):
        # 2026-12-21 16:37: moved 23 mm by hand. A square along a side the shades are the other
        # way round, one along a diagonal the same: the board's own edge tells which it is.
        along = self.truth.file_axis * cb.SQUARE
        for dx, dy, turn in ((0.007, 0.022, 0.8), (along[0], along[1], 0.0), (-0.02, -0.02, -1.5)):
            found = bf.find(self.full, self.nudged(dx, dy, turn), self.camera, K, D, wide=cm.LOOK_WIDE)
            self.assertIn('up to 35 mm off', found['how'])
            self.assertLess(self.off_mm(found['board']), 0.7, (dx, dy, turn))

    def test_a_picture_without_the_board_is_refused(self):
        noise = np.random.default_rng(2).integers(100, 140, self.empty.shape).astype(np.uint8)
        with self.assertRaisesRegex(bf.NotFound, 'no board in the picture'):
            bf.find(noise, self.truth, self.camera, K, D)

    def grid_a_square_off(self):
        """The finder's grid with the light strip along rank 8's edge taken for a row of corners."""
        pts = np.array([self.truth.point(i + 0.5, j + 0.5) for j in range(1, 8) for i in range(7)])
        px, _ = bf.to_pixels(pts, self.camera, K, D)
        return px.astype(np.float32).reshape(-1, 1, 2)

    def test_a_grid_named_a_square_off_is_named_again(self):
        # 2026-12-21: 2 of 5 real shots so; their board 25 mm off, the shots' mean 10 mm.
        import camera_host  # noqa: PLC0415
        with mock.patch.object(camera_host, 'find_corners', lambda *a, **k: self.grid_a_square_off()):
            found = bf.find(self.empty, self.truth, self.camera, K, D)
        self.assertEqual(found['how'], 'the whole grid (42 of 49 corners)')
        self.assertLess(self.off_mm(found['board']), 0.7)

    def test_a_shot_whose_grid_is_a_square_off_is_left_out_of_the_board(self):
        cam = np.eye(4)
        cam[:3, 3] = (0.01, -0.06, 0.02)
        shots, images = [], []
        import camera_host  # noqa: PLC0415
        for n, eye in enumerate(((0.20, 0.0, 0.33), (0.24, 0.06, 0.32), (0.18, -0.05, 0.30))):
            camera = look_at(np.asarray(eye, float), self.centre)
            image = draw_board(camera, self.corner0, self.truth)
            corners = camera_host.find_corners(image, cb.PATTERN).reshape(7, 7, 2)
            if n == 1:      # one row along, the last one past the squares, on the strip
                corners = np.concatenate([corners[1:], corners[-1:] * 2 - corners[-2:-1]])
            shots.append({'q': camera @ np.linalg.inv(cam), 'corners': corners.reshape(-1, 2)})
            images.append(image)
        self.assertEqual(cm.shifted_shots(wc, StubArm(), cam, shots, images, K, D, 'near', (0.04, 0.0)), [1])


def board_of(trial):
    """The board a real run planned on: as it was measured, moved as the look over the whole of it found it moved."""
    measured, _, _ = cm.load_board(cb.RECORDS / trial['board'], cm.load_pieces(), plan=False)
    return cm.as_seen(measured, trial['board_seen']['state'])


class CloseOver(unittest.TestCase):
    """The board found with the camera close over one square (board_find.find_close): few corners in view."""

    @classmethod
    def setUpClass(cls):
        _, cls.k, cls.d = wc.load_lens()
        centre = (0.26, 0.0, 0.025)
        cls.truth = cb.orient(corner0_at(centre, 92.4), 'far', (0.04, 0.0))
        cls.was = cb.orient(corner0_at(centre, 90), 'far', (0.04, 0.0))      # as the look from high up has it turned

    def over(self, square, pieces=(), up=0.115, eye=(-0.035, 0.0), to=(0.02, 0.0)):
        """(the camera `up` m over `square`, what it sees): the wood's grain, a piece on each of `pieces`."""
        at = self.truth.centre_of(square)
        camera = look_at(at + (*eye, up), at + (*to, 0.0))
        image = draw_board(camera, board_frame(self.truth), self.truth, light=190, dark=105, k=self.k, d=self.d)
        return camera, with_pieces(self.grained(image, camera), self.truth, camera, pieces, self.k, self.d)

    def grained(self, image, camera, level=8, lines=60):
        """Fine lines along every square, its own for each, about `level` grey levels: the wood's grain."""
        h, w = image.shape[:2]
        u, v = np.meshgrid(np.arange(w, dtype=float), np.arange(h, dtype=float))
        at = bf.on_table(np.c_[u.ravel(), v.ravel()], camera, self.k, self.d, self.truth.centre[2]) - self.truth.centre
        f, r = (at @ axis / self.truth.square + 4 for axis in (self.truth.file_axis, self.truth.rank_axis))
        on = (f >= 0) & (f < 8) & (r >= 0) & (r < 8)
        grain = np.random.default_rng(0).normal(0, level, (64, lines))
        add = np.zeros(h * w, np.float32)
        add[on] = grain[(f[on].astype(int) * 8 + r[on].astype(int)), (r[on] % 1 * lines).astype(int)]
        return np.clip(image + cv2.GaussianBlur(add.reshape(h, w), (3, 3), 0)[..., None], 0, 255).astype(np.uint8)

    def near(self, square, dx=0.0, dy=0.0):
        """Where the board is looked for: `square` dx, dy (m) from where it is, and not turned as it is."""
        to = self.truth.centre_of(square) - self.was.centre_of(square)
        return bf.slid(self.was, to[0] + dx, to[1] + dy, 0.0)

    def find(self, image, camera, square, dx=0.0, dy=0.0):
        found = bf.find_close(image, self.near(square, dx, dy), camera, self.k, self.d, cm.NEAR_RMS, cm.NEAR_CORNERS,
                              cm.NEAR_SLIDE_MAX)
        return found, float(np.linalg.norm(found['board'].centre_of(square) - self.truth.centre_of(square))) * 1000

    def test_it_is_found_from_9_mm_off_and_turned(self):
        camera, image = self.over('e7', ('e7', 'f7', 'd8'))
        for dx, dy in ((0.0, 0.0), (0.009, 0.0), (-0.006, 0.006), (0.0, -0.009)):
            found, off = self.find(image, camera, 'e7', dx, dy)
            self.assertLess(off, 0.3, (dx, dy))
            self.assertAlmostEqual(found['turned_deg'], 2.4, delta=0.2)

    def test_with_the_shades_a_few_mm_off_no_mark_beside_a_corner_passes_for_it(self):
        # 2026-12-27, over e7: the shades put the board some mm off, and marks on the wood beside the corners,
        # which fit one another, were taken for them: the square 4 to 7 mm off, four moves the same way.
        camera, image = self.over('e7', ('e7', 'f7', 'd8'))
        corners, _ = bf.to_pixels(bf.grid_points(self.truth), camera, self.k, self.d)
        shades = bf.by_shades
        for dx, dy in ((0.005, 0.0), (-0.004, 0.004), (0.0, -0.006)):
            seen = bf.corners_near(bf._grey(image), self.near('e7', dx, dy), camera, self.k, self.d, 80.0,
                                   corners_min=4, away=bf.MEET_AT)
            for n, at in seen:
                self.assertLess(np.linalg.norm(at - corners[n]), 2.0, f'corner {n} is not where the four squares meet')

            def off_by(*args, dx=dx, dy=dy, **how):
                _, contrast, worst, _ = shades(*args, **how)
                return (dx, dy, 0.0), contrast, worst, False
            with mock.patch.object(bf, 'by_shades', off_by):
                self.assertLess(self.find(image, camera, 'e7')[1], 0.3, (dx, dy))

    def test_a_corner_no_line_leads_to_is_not_taken_for_seen_where_it_was_looked_for(self):
        # OpenCV gives a corner it cannot settle on back as it went in.
        camera, image = self.over('e7')
        with mock.patch.object(bf.cv2, 'cornerSubPix', lambda grey, at, *a: at):
            self.assertEqual(bf.corners_near(bf._grey(image), self.near('e7'), camera, self.k, self.d, 80.0,
                                             corners_min=4, away=bf.MEET_AT), [])

    def test_looked_for_a_square_off_along_a_side_it_is_refused(self):
        # A square off along a diagonal looks the same close up: the look over the whole board tells that.
        camera, image = self.over('g8', ('g8', 'f7'))
        self.assertLess(self.find(image, camera, 'g8', 0.004, -0.005)[1], 0.3)
        for axis in (self.truth.file_axis, -self.truth.file_axis, self.truth.rank_axis, -self.truth.rank_axis):
            with self.assertRaisesRegex(bf.NotFound, 'whole square|only 0 of'):
                self.find(image, camera, 'g8', *(self.truth.square * axis)[:2])

    def test_by_the_corner_at_h8_it_is_found_with_fewer_squares_in_view(self):
        # The camera where it was on 2026-12-31: 6 squares of each shade in view down at g8, 5 of each over h8.
        for square, up, eye, to in (('g8', 0.117, (0.053, -0.010), (0.010, 0.003)),
                                    ('h8', 0.135, (-0.002, -0.065), (0.0, 0.006))):
            camera, image = self.over(square, (square, 'h7'), up, eye, to)
            with mock.patch.object(bf, 'CLOSE_SQUARES', (8,)):
                with self.assertRaisesRegex(bf.NotFound, 'moved by about a whole square', msg=square):
                    self.find(image, camera, square, -0.006, 0.003)
            for dx, dy in ((0.004, -0.005), (-0.006, 0.003)):
                self.assertLess(self.find(image, camera, square, dx, dy)[1], 0.3, (square, dx, dy))
            for axis in (self.truth.file_axis, -self.truth.file_axis, self.truth.rank_axis, -self.truth.rank_axis):
                with self.assertRaises(bf.NotFound, msg=square):
                    self.find(image, camera, square, *(self.truth.square * axis)[:2])

    def test_the_real_looks_at_g8_of_2026_12_31_find_it(self):
        # Five of the seven had not, and a knight was gripped there 3 mm off its middle, hung aslant and fell.
        eye, places = cm.WristCamera(0), {'over': [], 'down': []}
        for at, which, names in (('210818', 'pick', '0 down'), ('211013', 'place', '0 1 down'),
                                 ('212204', 'pick', '0 down')):
            path = cm.TRIALS / f'chess-2026-12-31_{at}.yaml'
            trial = yaml.safe_load(path.read_text()) if path.exists() else {}
            folder = cm.OUT / pathlib.Path((trial.get('board_seen') or {}).get('picture', 'none/here')).parent.name
            if not (folder / f'0-{which}-g8-0-raw.png').exists():
                self.skipTest('the real looks at g8 are not in this checkout')
            board, aimed = board_of(trial), np.append(trial['steps'][0]['aim'][which]['aimed_mm'], 0) / 1000
            for name in names.split():
                look = folder / f'0-{which}-g8-{name}-raw.png'
                q = yaml.safe_load(look.with_suffix('.yaml').read_text())['joints_rad']
                found = bf.find_close(cv2.imread(str(look)), cm.translated(board, aimed), eye.camera_in_base(q), eye.k,
                                      eye.d, cm.NEAR_RMS, cm.NEAR_CORNERS, cm.NEAR_SLIDE_MAX)
                places['down' if name == 'down' else 'over'].append(
                    (found['board'].centre_of('g8') - board.centre_of('g8')) * 1000)
        for name, seen in places.items():
            self.assertLess(np.linalg.norm(seen - np.mean(seen, axis=0), axis=1).max(), 1.5, (name, seen))

    #: What was past rank 1 as the king was let go on d3, 2026-12-28 11:08, grey levels: the frame, but for one on the
    #: gripper's white finger (c), two on its black one (e, f) and one on the king (d); the board's contrast 54.
    ON_THE_GRIPPER = (79, 90, 112, 57, 11, 53, 100, None)

    def test_the_gripper_or_a_piece_over_the_board_s_edge_does_not_pass_for_squares_and_squares_are_told(self):
        def past(measure, side, shades):
            means = np.full((4, 8), np.nan)
            means[side] = [np.nan if v is None else v for v in shades]
            with mock.patch.object(bf, '_shades', lambda *a, **k: means.reshape(1, 32)):
                return measure(None, self.truth, None, None, None)
        # The frame, in real looks: by the middles of the shades these are squares, or nearly. The last two were past
        # the h file: past the a file, where light and dark are the other way round, they may as well be.
        for side, contrast, shades, middles in (
                (0, 54, self.ON_THE_GRIPPER, 0.6),
                (0, 54, (None, *self.ON_THE_GRIPPER[1:]), 0.8),             # the camera a little aside
                (2, 52, (None, 73, 70, 92, 161, 131, 129, 64), 0.9),        # over e4, 12-27 20:49
                (2, 40, (None, 38, 41, 13, 67, 69, 78, None), 0.7)):        # over g5, 12-23 20:23
            self.assertAlmostEqual(past(bf.edge_contrast, side, shades) / contrast, middles, delta=0.05)
            self.assertLess(past(bf.edge_apart, side, shades), 0, shades)
        # Squares: the board named a square or two off in real looks, the gripper over one or two of them.
        for side, contrast, shades in ((1, 46, (53, 116, 51, 90, 32, 55, None, None)),
                                       (3, 44, (None, 31, 14, 88, 28, 115, 59, None)),
                                       (3, 45, (None, None, 8, 146, 84, 134, 18, 90)),
                                       (2, 47, (None, None, 81, 52, 84, 37, 92, 56))):
            self.assertGreater(past(bf.edge_apart, side, shades), bf.CLOSE_EDGE_MAX * contrast, shades)
        # The light falling off along them by more than they differ by, they are squares; the bare frame is not.
        squares = np.array([150, 95] * 4) - 60.0 * np.arange(8)
        self.assertAlmostEqual(past(bf.edge_apart, 0, squares), 55)
        self.assertAlmostEqual(past(bf.edge_apart, 0, 90 - 60.0 * np.arange(8)), 0)
        # Too few to tell, or hardly any of one shade.
        self.assertTrue(math.isnan(past(bf.edge_apart, 0, (150, 95, 150, 95, None, None, None, None))))
        self.assertTrue(math.isnan(past(bf.edge_apart, 0, (150, 95, 150, None, 150, None, 150, None))))

    def test_with_the_gripper_over_the_edge_the_board_is_found(self):
        camera, image = self.over('d3')
        px, _ = bf.to_pixels([self.truth.point(f, -1) for f in range(7)], camera, self.k, self.d)
        # The frame as light at the one end as at the other: 0.8 of the board's contrast by the middles of the shades.
        for (u, v), shade in zip(px, (self.ON_THE_GRIPPER[6], *self.ON_THE_GRIPPER[1:7])):
            self.assertTrue(0 <= u < 640 and 0 <= v < 480)
            cv2.circle(image, (int(round(u)), int(round(v))), 30, (int(shade * 85 / 54),) * 3, -1)
        self.assertLess(self.find(image, camera, 'd3', 0.003, -0.004)[1], 0.3)

    def test_looked_for_where_only_the_edge_tells_it_is_a_square_or_two_off_it_is_refused(self):
        # Along a diagonal, or two along a side, the squares' shades are the same.
        camera, image = self.over('d4', up=0.16)
        self.assertLess(self.find(image, camera, 'd4', 0.004, 0.003)[1], 0.3)
        for files, ranks in ((1, 1), (-1, 1), (1, -1), (0, 2)):
            aside = self.truth.square * (files * self.truth.file_axis + ranks * self.truth.rank_axis)
            with self.assertRaisesRegex(bf.NotFound, 'the squares go on past where the board\'s edge should be',
                                        msg=(files, ranks)):
                self.find(image, camera, 'd4', *aside[:2])

    def test_with_four_corners_left_in_view_it_is_not_found_and_with_six_it_is(self):
        camera, image = self.over('e7')
        corners, _ = bf.to_pixels(bf.grid_points(self.truth), camera, self.k, self.d)
        middle = [bf.INNER.index(corner) for corner in ((3, 3), (4, 3), (3, 4), (4, 4), (3, 5), (4, 5))]
        for left, found in ((4, False), (6, True)):
            hidden = image.copy()
            for n, (x, y) in enumerate(corners):
                if n not in middle[:left] and abs(x) < 2000 and abs(y) < 2000:
                    cv2.circle(hidden, (int(x), int(y)), 16, (150, 150, 150), -1)
            if found:
                self.assertLess(self.find(hidden, camera, 'e7', 0.004, 0.003)[1], 0.7)
            else:
                with self.assertRaisesRegex(bf.NotFound, 'only 4 of the board\'s corners'):
                    self.find(hidden, camera, 'e7', 0.004, 0.003)

    def test_the_picture_kept_of_a_look_that_failed_is_the_one_the_board_was_not_found_in(self):
        # 2026-12-28, d3: the first of two failed, and the second was kept, in which the board is found.
        camera, image = self.over('e7')
        blank = np.full_like(image, 128)
        out = pathlib.Path(tempfile.mkdtemp(prefix='test_chess_look_'))
        self.addCleanup(shutil.rmtree, out, True)
        for n, pictures in enumerate(((blank, image), (image, blank))):
            shots = [(picture, {'gripper': at / 10}) for at, picture in enumerate(pictures)]
            eye = types.SimpleNamespace(k=self.k, d=self.d, camera_in_base=lambda q: camera,
                                        pictures=lambda arm, least, shots=shots: shots)
            seen, why, path = cm.near_look(None, eye, cm.planning(self.near('e7')), 'e7', out, f'look{n}')
            self.assertIsNone(seen)
            self.assertIn('no board in the picture', why)
            np.testing.assert_array_equal(cv2.imread(str(out / f'look{n}-raw.png')), blank)
            np.testing.assert_array_equal(cv2.imread(str(path)), blank)
            self.assertEqual(yaml.safe_load((out / f'look{n}-raw.yaml').read_text()),
                             {'joints_rad': {'gripper': n / 10}, 'why_not': why})

    def test_it_is_looked_for_where_the_look_before_found_it_first_then_where_the_arm_goes_by(self):
        camera, image = self.over('e7')
        out = pathlib.Path(tempfile.mkdtemp(prefix='test_chess_look_'))
        self.addCleanup(shutil.rmtree, out, True)
        eye = types.SimpleNamespace(k=self.k, d=self.d, camera_in_base=lambda q: camera,
                                    pictures=lambda arm, least: [(image, {'gripper': 0.0})])
        aimed, last, find, tried = self.near('e7', 0.004, 0.0), self.near('e7', 0.0, 0.002), bf.find_close, []

        def found_from(here, window_wanted):
            def look(image, prior, cib, k, d, rms, corners, window):
                tried.append(('last' if np.allclose(prior.centre, last.centre) else 'aimed', window))
                if tried[-1] != (here, window_wanted):
                    raise bf.NotFound(f'not near the one {tried[-1][0]}')
                return find(image, prior, cib, k, d, rms, corners, window)
            tried.clear()
            with mock.patch.object(bf, 'find_close', look):
                return cm.near_look(None, eye, cm.planning(aimed), 'e7', out, 'look', windows=(0.01, 0.015),
                                    last=cm.planning(last))
        seen, _, _ = found_from('last', 0.01)
        self.assertEqual(tried, [('last', 0.01)])
        self.assertLess(np.linalg.norm(cm.lowered(seen).centre_of('e7') - self.truth.centre_of('e7')) * 1000, 0.5)
        self.assertIsNotNone(found_from('aimed', 0.015)[0])
        self.assertEqual(tried, [('last', 0.01), ('last', 0.015), ('aimed', 0.01), ('aimed', 0.015)])
        self.assertEqual(found_from('nowhere', 0)[:2], (None, 'not near the one aimed'))

    def test_the_second_real_look_over_a6_of_2026_12_31_is_found_from_the_first(self):
        # Aimed by the looks before, it was looked for turned as the look over the whole board had it, 3 deg from how
        # the first had it: "the squares go on past where the board's edge should be: it has moved by whole squares".
        folder, path = cm.OUT / 'look-move-2026-12-31_180116', cm.TRIALS / 'chess-2026-12-31_180111.yaml'
        if not (folder / '0-place-a6-1-raw.png').exists() or not path.exists():
            self.skipTest('the real looks over a6 are not in this checkout')
        trial = yaml.safe_load(path.read_text())
        aim, board = trial['steps'][0]['aim']['place'], board_of(trial)
        out = pathlib.Path(tempfile.mkdtemp(prefix='test_chess_look_'))
        self.addCleanup(shutil.rmtree, out, True)

        def look(n, shift, last=None):
            image = cv2.imread(str(folder / f'0-place-a6-{n}-raw.png'))
            q = yaml.safe_load((folder / f'0-place-a6-{n}-raw.yaml').read_text())['joints_rad']
            aimed = cm.translated(cm.planning(board), np.append(shift, 0) / 1000)
            with mock.patch.object(cm.WristCamera, 'pictures', lambda *a, **k: [(image, q)]):
                return cm.near_look(None, cm.WristCamera(0), aimed, 'a6', out, 'look', last=last)
        first, found, _ = look(0, aim['aimed_mm'])
        self.assertIsNotNone(first, found)
        went = np.array(aim['hover_mm']) + aim['expect_mm']
        self.assertIn('the squares go on past', look(1, went)[1])
        second, found, _ = look(1, went, first)
        self.assertIsNotNone(second, found)
        self.assertLess(np.linalg.norm(second.centre_of('a6') - first.centre_of('a6')) * 1000, 1.0)

    def test_the_five_real_looks_over_e7_of_2026_12_27_agree(self):
        # Then four of them had the square 4 to 7 mm off, and the two pictures of the fifth 3 mm apart.
        looks = [cm.OUT / f'look-move-2026-12-27_{t}/0-pick-e7-0-raw.png' for t in
                 ('120857', '182857', '190049', '190453', '191937')]
        looks = [p for p in looks if p.exists()]
        if len(looks) < 3:
            self.skipTest('the real looks over e7 are not in this checkout')
        eye, at = cm.WristCamera(0), []
        for path in looks:
            stamp = path.parent.name.removeprefix('look-move-')
            trial = max((t for t in cm.TRIALS.glob('chess-*.yaml') if t.stem.removeprefix('chess-') <= stamp),
                        key=lambda t: t.stem)
            trial = yaml.safe_load(trial.read_text())
            board = cb.Board.from_record(trial['board_seen']['state']['last'])
            planned = np.array(trial['steps'][0]['aim']['pick']['at_mm']) / 1000
            q = yaml.safe_load(path.with_suffix('.yaml').read_text())['joints_rad']
            prior = cm.translated(board, np.append(planned - board.centre_of('e7')[:2], 0.0))
            found = bf.find_close(cv2.imread(str(path)), prior, eye.camera_in_base(q), eye.k, eye.d, cm.NEAR_RMS,
                                  cm.NEAR_CORNERS, cm.NEAR_SLIDE_MAX)
            at.append((found['board'].centre_of('e7')[:2] - planned) * 1000)
        self.assertLess(np.linalg.norm(np.array(at) - np.mean(at, axis=0), axis=1).max(), 1.5, at)


class Foot(unittest.TestCase):
    """Where a dark king stands on its square, by its foot and the board's corners round it (board_find.find_foot)."""

    DARK_WOOD = (32, 40, 78)            # BGR

    @classmethod
    def setUpClass(cls):
        cls.warm = wc.Arm(wc.load_profile())
        cls.model, cls.k, cls.d = wc.load_lens()
        cls.truth, cls.sizes = cm.board_at('240,0,0,12'), pieces()['pieces']['king']

    def over(self, square, *off):
        """(the camera, what it sees) the arm over `square`, a king stood on it, or no king, that far (mm) off."""
        flat = cm.planning(self.truth)
        g = cm.plan_grip_at(planner(), flat, flat.centre_of(square), flat.up, self.sizes, [], 0.05, held=False)
        camera = self.warm.link_pose(dict(g['hover'], gripper=g['jaw'])) @ cm.camera_on_link(self.warm)
        stands = []
        if off:
            middle = self.truth.centre_of(square)
            middle += (off[0] * self.truth.file_axis + off[1] * self.truth.rank_axis) / 1000
            stands = [(middle, self.sizes, self.DARK_WOOD)]
        return camera, draw_board(camera, board_frame(self.truth), self.truth, k=self.k, d=self.d,
                                  size=(self.model.width, self.model.height), pawns=stands)

    def foot(self, image, camera, square):
        found = bf.find_close(image, self.truth, camera, self.k, self.d, cm.NEAR_RMS, cm.NEAR_CORNERS,
                              cm.NEAR_SLIDE_MAX)
        return bf.find_foot(image, found, square, self.sizes, camera, self.k, self.d)

    def test_it_is_found_where_it_stands_the_camera_a_little_off_where_the_joints_have_it(self):
        # The arm's joints have the camera some mm and up to 3 deg off: with the corners round the king seen in the
        # same picture that does not matter (by the joints alone, it comes out up to 1.6 mm aside here).
        for square, off, shift, turn in (('e7', (4.0, 1.0), (0, 0, 0), (0.0, -3.0)),
                                         ('g5', (1.0, -4.0), (3, 0, -4), (2.0, 2.0)),
                                         ('g5', (1.0, -4.0), (0, 0, -5), (0.0, 0.0)),
                                         ('d6', (0.0, 0.0), (0, 0, 0), (-3.0, 0.0))):
            camera, image = self.over(square, *off)
            by_joints = camera.copy()
            by_joints[:3, 3] += np.array(shift) / 1000
            by_joints[:3, :3] = camera[:3, :3] @ cv2.Rodrigues(np.radians([*turn, 0.0]))[0]
            found = self.foot(image, by_joints, square)
            self.assertLess(math.dist(found['off_mm'], off), 0.8, (square, off, found['off_mm']))
            self.assertAlmostEqual(found['across_mm'], self.sizes['base_mm'], delta=1.5)

    def test_no_king_on_the_square_or_one_too_far_off_it_is_not_taken_for_seen(self):
        camera, image = self.over('e7')
        with self.assertRaisesRegex(bf.NotFound, 'nothing on e7 looks enough like its foot'):
            self.foot(image, camera, 'e7')
        camera, image = self.over('e7', 9.0, 2.0)
        with self.assertRaisesRegex(bf.NotFound, 'mm from the middle of e7|nothing on e7'):
            self.foot(image, camera, 'e7')

    def test_a_foot_that_looks_nearly_as_much_like_one_a_few_mm_aside_is_there_but_not_surely_where(self):
        # 2026-12-28 01:06, e3: 1.70 where its groove was taken for its edge, and 1.53 3 mm from there.
        camera, image = self.over('e7', 0.0, 0.0)
        at = np.array([0.002, -0.001])

        def seen(across, along):
            def score(_feet, tries):
                off = np.abs(tries[:, :2] - at) * 1000
                return 1.7 - across * off[:, 0] - along * off[:, 1]
            with mock.patch.object(bf._Feet, 'score', score):
                return self.foot(image, camera, 'e7')
        found = seen(0.12, 0.12)
        there = (at @ self.truth.file_axis[:2] * 1000, at @ self.truth.rank_axis[:2] * 1000)
        np.testing.assert_allclose(found['off_mm'], there, atol=0.3)
        self.assertAlmostEqual(found['score'] - found['next'], 0.36, delta=0.03)
        for across, along in ((0.05, 0.05), (0.3, 0.05), (0.05, 0.3)):     # every way, or one way only
            with self.assertRaisesRegex(bf.Unsure, 'does not stand out on e7: 3 mm aside or more'):
                seen(across, along)

    def test_a_foot_that_hardly_shows_or_too_far_off_is_there_but_not_gone_by_and_with_less_nothing_is(self):
        # From over it the real king scored 1.66 at the least, an empty square 1.34 at the most (12-23 to 12-28).
        camera, image = self.over('e7', 0.0, 0.0)

        def seen(top, at=0.0):
            with mock.patch.object(bf._Feet, 'score',
                                   lambda _f, tries: top - 200 * np.hypot(tries[:, 0] - at, tries[:, 1])):
                return self.foot(image, camera, 'e7')
        self.assertEqual(seen(1.55)['off_mm'], [0.0, 0.0])
        self.assertAlmostEqual(math.hypot(*seen(1.55, 0.007)['off_mm']), 7.0, delta=0.1)
        with self.assertRaisesRegex(bf.TooFar, 'it looks to stand 9 mm from the middle of e7'):
            seen(1.55, 0.009)
        with self.assertRaisesRegex(bf.Unsure, r'its foot hardly shows on e7 \(1.45, 1.5 wanted\)'):
            seen(1.45)
        with self.assertRaisesRegex(bf.NotFound, 'nothing on e7 looks enough like its foot') as nothing:
            seen(1.35)
        self.assertNotIsInstance(nothing.exception, (bf.Unsure, bf.TooFar))

    def test_the_real_king_is_found_where_it_stood_and_not_where_it_did_not(self):
        # By eye, in the same pictures. At 12:07 the position had it on f7, and it stood on another square. On e3
        # its foot hardly shows: said to be there, and not where (2.6 mm wrong, it closed the jaws beside it).
        stood = {'2026-12-27_120714': ('f7', None), '2026-12-27_191937': ('e7', (3.2, 1.2)),
                 '2026-12-27_204457': ('g6', (-4.8, 1.7)), '2026-12-27_204924': ('f5', (-0.4, 0.2)),
                 '2026-12-27_210531': ('e4', (4.2, 0.5)), '2026-12-28_010618': ('e3', 'unsure')}
        looks = {at: cm.OUT / f'look-move-{at}/0-pick-{square}-0-raw.png' for at, (square, _) in stood.items()}
        looks = {at: path for at, path in looks.items() if path.exists()}
        if len(looks) < 3:
            self.skipTest('the real looks over the king are not in this checkout')
        eye, sizes = cm.WristCamera(0), cb.piece_sizes(cm.load_pieces(), 'k')
        near = cm.NearLooks(eye, None, None, None)
        for at, path in looks.items():
            square, off = stood[at]
            trial = max((t for t in cm.TRIALS.glob('chess-*.yaml') if t.stem.removeprefix('chess-') <= at),
                        key=lambda t: t.stem)
            trial = yaml.safe_load(trial.read_text())
            board = cb.Board.from_record(trial['board_seen']['state']['last'])
            planned = np.array(trial['steps'][0]['aim']['pick']['at_mm']) / 1000
            prior = cm.translated(board, np.append(planned - board.centre_of(square)[:2], 0.0))
            image, q = cv2.imread(str(path)), yaml.safe_load(path.with_suffix('.yaml').read_text())['joints_rad']
            found = bf.find_close(image, prior, eye.camera_in_base(q), eye.k, eye.d, cm.NEAR_RMS, cm.NEAR_CORNERS,
                                  cm.NEAR_SLIDE_MAX)
            got = cm.stands_at(eye, [(found, image, eye.camera_in_base(q))], square, sizes,
                               near.clear_of_fingers(q['gripper']))
            if off is None:
                self.assertIn('nothing on f7 looks enough like its foot', got['not_found'])
                self.assertNotIn('unsure', got)
            elif off == 'unsure':
                self.assertTrue(got.get('unsure'), (at, got))
            else:
                self.assertLess(math.dist(got['off_mm'], off), 1.5, (at, got))


class Held(unittest.TestCase):
    """Where the foot of a dark piece in the jaws is over a square, by the picture (board_find.find_held)."""

    @classmethod
    def setUpClass(cls):
        Foot.setUpClass.__func__(cls)
        cls.pieces = pieces()

    def held(self, letter, square, which, along=0.0, leans=0.0, toward=0.0, shown=True):
        """
        The arm over `square` ('hover') or down at it ('pinch') with a piece in its jaws: `along` mm aside along the
        fingers, its foot swung out by `leans` deg `toward` (deg in the table) from hanging straight. Keeps the camera,
        the picture, the hand and the grip point; returns where its foot is, mm from the square's middle.
        """
        arm, flat, sizes = planner(), cm.planning(self.truth), cb.piece_sizes(self.pieces, letter)
        g = cm.plan_grip_at(arm, flat, flat.centre_of(square), flat.up, sizes, [], cm.MIN_RISE, held=True)
        arm.use_grip(cm.grip_offset(sizes, True))
        pose = arm.pose(g[which])
        grip, lever = arm.pinch_at(g[which]), sizes['grip_height_mm'] / 1000 + cm.ARM_LOW
        axis = np.array([-math.sin(math.radians(toward)), math.cos(math.radians(toward)), 0.0])
        turned = cv2.Rodrigues(-axis * math.radians(leans))[0]
        foot = grip - lever * turned[:, 2] + pose[:3, 1] * (1, 1, 0) * along / 1000
        camera = self.warm.link_pose(dict(g[which], gripper=0.2)) @ cm.camera_on_link(self.warm)
        # Rounded under, as the real ones are: its rim a little narrower than its base, and that far up.
        shows = dict(sizes, base_mm=sizes['base_mm'] * np.mean(cm.HELD_SHARES[letter]))
        rim = foot + bf.HELD_UP * turned[:, 2]
        image = draw_board(camera, board_frame(self.truth), self.truth, k=self.k, d=self.d,
                           size=(self.model.width, self.model.height),
                           pawns=[(rim, shows, Foot.DARK_WOOD, turned)] if shown else ())
        self.now = {'camera': camera, 'image': image, 'grip': grip, 'lever': lever, 'sizes': sizes, 'letter': letter,
                    'square': square, 'hang': foot - grip}
        return np.array(self.truth.offset_mm(square, foot))

    def find(self, hang=None, off=np.eye(4)):
        """The foot by the last picture, the arm's joints having the camera and the hand `off` (4 x 4) from there."""
        now = self.now
        camera, grip = off @ now['camera'], off[:3, :3] @ now['grip'] + off[:3, 3]
        found = bf.find_close(now['image'], self.truth, camera, self.k, self.d, cm.NEAR_RMS, cm.NEAR_CORNERS,
                              cm.NEAR_SLIDE_MAX)
        return bf.find_held(now['image'], found, now['square'], now['sizes'], cm.HELD_SHARES[now['letter']], grip,
                            now['lever'], camera, self.k, self.d, hang=hang)

    def test_its_foot_is_found_hanging_straight_aside_or_aslant_over_the_square_and_down_at_it(self):
        for letter, square, which, along, leans, toward in (
                ('p', 'e5', 'hover', 0.0, 0.0, 0.0), ('p', 'e5', 'hover', 4.0, 0.0, 0.0),
                ('p', 'e5', 'pinch', -3.0, 0.0, 0.0), ('p', 'd6', 'hover', 0.0, 10.0, 0.0),
                ('p', 'd6', 'pinch', 2.0, 8.0, 180.0), ('k', 'd6', 'hover', 3.0, 0.0, 0.0),
                ('k', 'e5', 'pinch', -2.0, 6.0, 90.0)):
            at = self.held(letter, square, which, along, leans, toward)
            got = self.find()
            case = (letter, square, which, along, leans, toward, got['off_mm'], at)
            self.assertLess(math.dist(got['off_mm'], at), 1.2, case)
            self.assertLess(np.linalg.norm(got['hang'] - self.now['hang']) * 1000, 1.5, case)

    def test_the_hand_a_little_off_where_the_joints_have_it_does_not_matter(self):
        at = self.held('p', 'e5', 'pinch', 3.0)
        off = np.eye(4)
        off[:3, :3] = cv2.Rodrigues(np.radians([1.0, -1.0, 0.5]))[0]
        off[:3, 3] = self.now['grip'] - off[:3, :3] @ self.now['grip'] + (0.003, -0.002, 0.002)
        self.assertLess(math.dist(self.find(off=off)['off_mm'], at), 1.2)

    def test_an_empty_jaw_has_no_foot_and_one_seen_before_is_looked_for_near_there(self):
        self.held('p', 'e5', 'hover', shown=False)
        with self.assertRaisesRegex(bf.NotFound, 'its foot hardly shows'):
            self.find()
        at = self.held('p', 'e5', 'pinch', 4.0)
        self.assertLess(math.dist(self.find(hang=self.now['hang'])['off_mm'], at), 1.0)
        aside = self.now['hang'] + 0.011 * self.truth.file_axis
        try:
            far = math.dist(self.find(hang=aside)['off_mm'], at + (11.0, 0.0))
        except bf.NotFound:
            far = 0.0
        self.assertLessEqual(far, bf.HELD_TURNED * 1000 + 0.8, 'no further from where it hung than it turns on the way')

    def test_not_surely_where_it_is_not_gone_by_and_less_will_do_where_it_hung_before(self):
        self.held('p', 'e5', 'hover')

        def seen(top, fall, hang=None):
            def score(held, tries, expected, _against):
                return top - fall * np.linalg.norm(tries[:, :2] - expected, axis=1) * 1000
            with mock.patch.object(bf._Held, 'score', score):
                return self.find(hang)
        self.assertEqual(seen(1.6, 0.2)['score'], 1.6)
        with self.assertRaisesRegex(bf.NotFound, r'its foot hardly shows \(1.40, 1.5 wanted\)'):
            seen(1.4, 0.2)
        with self.assertRaisesRegex(bf.Unsure, 'its foot does not stand out: 3 mm aside or more'):
            seen(1.6, 0.14)
        self.assertEqual(seen(1.4, 0.14, self.now['hang'])['score'], 1.4)

    def test_the_real_ones_landed_where_their_foot_was_seen_not_where_the_jaws_were(self):
        # Clicked from straight above (g6, c2), or seen from above before the next move, which pushed none of them
        # that far aside. The jaws were 3.7 to 9.1 mm from there.
        landed = {'2026-12-31_175610': ('p', 'g6', 1, (2.7, -7.8)), '2026-12-27_193317': ('p', 'c2', 0, (5.3, -8.4)),
                  '2026-12-27_204924': ('k', 'e4', 1, (4.8, -1.1)), '2026-12-31_164513': ('k', 'd7', 1, (3.7, 1.0)),
                  '2026-12-31_164917': ('k', 'c6', 1, (3.5, -0.5))}
        looks = {at: cm.OUT / f'look-move-{at}' for at in landed}
        looks = {at: folder for at, folder in looks.items() if folder.is_dir()}
        if len(looks) < 3:
            self.skipTest('the real looks down at where pieces were put are not in this checkout')
        arm, eye = planner(), cm.WristCamera(0)
        near = cm.NearLooks(eye, None, None, None)
        for at, folder in looks.items():
            letter, square, n, stood = landed[at]
            trial = max((t for t in cm.TRIALS.glob('chess-*.yaml') if t.stem.removeprefix('chess-') <= at),
                        key=lambda t: t.stem)
            trial = yaml.safe_load(trial.read_text())
            board, aim = board_of(trial), trial['steps'][0]['aim']['place']
            there = (np.array(aim['at_mm']) + aim['shift_mm']) / 1000
            prior = cm.translated(board, np.append(there - board.centre_of(square)[:2], 0.0))
            sizes, hang, got = cb.piece_sizes(cm.load_pieces(), letter), None, None
            for name in ('0', f'down{n or ""}'):
                path = folder / f'0-place-{square}-{name}-raw.png'
                image, q = cv2.imread(str(path)), yaml.safe_load(path.with_suffix('.yaml').read_text())['joints_rad']
                cib = eye.camera_in_base(q)
                found = bf.find_close(image, prior, cib, eye.k, eye.d, cm.NEAR_RMS, cm.NEAR_GRIP_CORNERS,
                                      cm.NEAR_SLIDE_MAX)
                got = cm.hangs_at(arm, eye, [(found, image, cib)], [q], square, sizes, cm.HELD_SHARES[letter],
                                  near.clear_of_fingers(q['gripper']), hang)
                hang = got.get('hang', hang)
            jaw = found['board'].offset_mm(square, arm.pinch_at(q))
            self.assertLess(math.dist(got['off_mm'], stood), 3.0, (at, got['off_mm']))
            self.assertLess(math.dist(got['off_mm'], stood), math.dist(jaw, stood) - 2.0, (at, got['off_mm'], jaw))


# ------------------------------------------------------------ the position

class Position(unittest.TestCase):

    def test_fen_round_trips(self):
        for fen in (cb.START, 'r3k2r/pppppppp/8/8/8/8/PPPPPPPP/R3K2R', '8/8/8/3p4/4P3/8/8/8'):
            self.assertEqual(cb.to_fen(cb.parse_fen(fen + ' w KQkq - 0 1')), fen)

    def test_a_quiet_move_is_one_step(self):
        out, after = cb.steps(cb.parse_fen(cb.START), 'e2e4')
        self.assertEqual(out, [('e2', 'e4', 'P')])
        self.assertEqual(after['e4'], 'P')
        self.assertNotIn('e2', after)

    def test_a_capture_takes_the_piece_off_first(self):
        out, after = cb.steps(cb.parse_fen('8/8/8/3p4/4P3/8/8/8'), 'e4d5')
        self.assertEqual(out, [('d5', cb.CAPTURED, 'p'), ('e4', 'd5', 'P')])
        self.assertEqual(after, {'d5': 'P'})

    def test_castling_is_the_kings_move_then_the_rooks(self):
        position = cb.parse_fen('r3k2r/pppppppp/8/8/8/8/PPPPPPPP/R3K2R')
        out, after = cb.steps(position, 'e1g1')
        self.assertEqual(out, [('e1', 'g1', 'K'), ('h1', 'f1', 'R')])
        out, after = cb.steps(position, 'e8c8')
        self.assertEqual(out, [('e8', 'c8', 'k'), ('a8', 'd8', 'r')])
        self.assertEqual(after['d8'], 'r')

    def test_en_passant_takes_the_pawn_beside(self):
        out, after = cb.steps(cb.parse_fen('8/8/8/3pP3/8/8/8/8'), 'e5d6')
        self.assertEqual(out, [('d5', cb.CAPTURED, 'p'), ('e5', 'd6', 'P')])
        self.assertEqual(after, {'d6': 'P'})

    def test_promotion_changes_the_piece_in_the_position(self):
        _, after = cb.steps(cb.parse_fen('8/4P3/8/8/8/8/8/8'), 'e7e8q')
        self.assertEqual(after, {'e8': 'Q'})

    def test_what_is_refused(self):
        start = cb.parse_fen(cb.START)
        for move in ('e3e4', 'e1e2', 'e2', 'e2e2', 'z2e4', 'e2e4k'):
            with self.assertRaises(ValueError, msg=move):
                cb.steps(start, move)
        with self.assertRaises(ValueError):
            cb.parse_fen('rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP')

    def test_the_pieces_file_needs_every_size(self):
        tmp = pathlib.Path(tempfile.mkdtemp(prefix='test_chess_'))
        self.addCleanup(shutil.rmtree, tmp, True)
        bad = pieces()
        del bad['pieces']['rook']['grip_width_mm']
        (tmp / 'p.yaml').write_text(yaml.safe_dump(bad))
        with self.assertRaises(ValueError):
            cb.load_pieces(tmp / 'p.yaml')
        good = pieces()
        del good['pieces']['rook']['body_mm']
        (tmp / 'p.yaml').write_text(yaml.safe_dump(good))
        loaded = cb.load_pieces(tmp / 'p.yaml')
        self.assertEqual(loaded['pieces']['rook']['body_mm'], loaded['pieces']['rook']['base_mm'])
        good['pieces']['knight']['close_along'] = 'diagonal'
        (tmp / 'p.yaml').write_text(yaml.safe_dump(good))
        with self.assertRaisesRegex(ValueError, 'close_along'):
            cb.load_pieces(tmp / 'p.yaml')

    def test_the_measured_set_loads(self):
        loaded = cb.load_pieces()
        self.assertEqual(loaded['provenance'], 'measured')
        self.assertEqual(loaded['pieces']['knight']['close_along'], 'rank')


# ------------------------------------------------------------ reach and planning

class Jaws(unittest.TestCase):

    def test_the_jaws_touch_at_this_arms_zero_and_open_about_1_3_mm_a_degree(self):
        arm = planner()
        self.assertAlmostEqual(arm.jaws.gap(0.0), 0.0, delta=0.0005)
        slope = (arm.jaws.gap(math.radians(20)) - arm.jaws.gap(math.radians(10))) / 10
        self.assertAlmostEqual(slope * 1000, 1.27, delta=0.15)
        for gap in (0.01, 0.02, 0.03):
            self.assertAlmostEqual(arm.jaws.gap(arm.jaws.angle_for(gap)), gap, delta=0.0005)

    def test_the_grip_point_is_half_the_width_from_the_fixed_jaw(self):
        s = pieces()['pieces']['pawn']
        x, _, z = cm.grip_offset(s, held=True)
        self.assertAlmostEqual(x, -0.0045)
        self.assertAlmostEqual(cm.grip_offset(s, held=False)[0], -0.0045 - cm.GAP_FIXED)
        low = dict(s, grip_height_mm=16)
        _, _, z_low = cm.grip_offset(low, held=False)
        self.assertGreater(z_low, z, 'a low grip moves the grip point toward the fingertips')
        # The fingertips stay over the piece's base (8 mm here), not just over the board.
        self.assertAlmostEqual(0.016 - (cm.TIP_Z - z_low), cm.tip_floor(s))
        self.assertAlmostEqual(cm.tip_floor(s), 0.008 + cm.BASE_CLEAR)
        with self.assertRaises(cm.kin.Unreachable):
            cm.grip_offset(dict(s, grip_height_mm=12), held=False)

    def test_the_open_jaws_come_down_with_the_piece_midway_between_them(self):
        # 2026-12-27: until then the fixed one came down 3 mm from it and the moving one 8, and in three of
        # thirteen real picks of the king that went down as planned the fixed one came down on it, and pushed it.
        arm, board, real = planner(), cm.planning(cm.board_at(BOARD_AT)), cm.load_pieces()['pieces']
        for name, square in (('king', 'e5'), ('pawn', 'd4'), ('queen', 'f6'), ('rook', 'c5')):
            s = real[name]
            g = cm.plan_grip_at(arm, board, board.centre_of(square), board.up, s, [], 0.05, held=False)
            middle = board.centre_of(square) + board.up * s['grip_height_mm'] / 1000
            x, _, z = (np.linalg.inv(arm.pose(g['pinch'])) @ np.append(middle, 1.0))[:3]
            half = s['grip_width_mm'] / 2000
            fixed = cm.FIXED_FACE - x - half
            self.assertAlmostEqual(fixed, cm.GAP_FIXED, delta=0.0003, msg=name)
            self.assertAlmostEqual(arm.jaws.gap(g['jaw'], z) - 2 * half - fixed, fixed, delta=0.0005, msg=name)

    def test_a_grip_at_the_base_is_held_higher_above_it(self):
        # 2026-12-21: the real pawn, held 10 mm up over its 10 mm base rim, was gripped by
        # the base: the fingertips came down onto the board.
        real = cm.load_pieces()['pieces']
        pawn = real['pawn']
        self.assertEqual(pawn['given_grip_mm'], [10, 7])
        self.assertGreaterEqual(pawn['grip_height_mm'], 10 + (cm.BASE_CLEAR + cm.TIP_HOLD) * 1000)
        self.assertEqual(pawn['grip_width_mm'], pawn['body_mm'], 'held by its widest part above the base')
        tips = pawn['grip_height_mm'] / 1000 - (cm.TIP_Z - cm.grip_offset(pawn, True)[2])
        self.assertGreaterEqual(tips, 0.010 + cm.BASE_CLEAR - 1e-9)
        self.assertEqual(real['knight']['grip_width_mm'], 5, 'across the head, as given')
        self.assertNotIn('given_grip_mm', real['rook'], 'held at its crown, as given')


class Reach(unittest.TestCase):

    def setUp(self):
        quiet(self)

    def test_near_squares_straight_down_far_ones_lean_too_far_ones_refused(self):
        arm = planner()
        board = cm.board_at(BOARD_AT)
        r = {n: cm.reach_square(arm, board, pieces(), n) for n in ('e2', 'd4', 'e8')}
        self.assertEqual(r['e2']['high']['tilt_deg'], 0)
        self.assertEqual(r['d4']['low']['tilt_deg'], 0)
        self.assertIn('diagonal toward h8', r['d4']['low']['lines'])
        self.assertGreater(r['e8']['high'].get('tilt_deg', 99), 0)
        far = cm.board_at('420,0,0')
        out = cm.reach_square(arm, far, pieces(), 'e8')
        self.assertIn('refused', out['low'])

    def test_a_grip_leaves_room_to_be_moved_where_the_jaw_need_lean_little_more_for_it(self):
        # What the camera sees moves a grip by some mm. Near the arm's base the wrist meets its own stop: there the
        # jaw could follow only sideways, or not at all.
        arm, board, sizes = planner(), cm.planning(cm.board_at(BOARD_AT)), cb.piece_sizes(pieces(), 'p')

        def grips(square):
            at = board.centre_of(square) + board.up * sizes['grip_height_mm'] / 1000
            found, _ = arm.plan_grips(at, [cm.line_direction(board, (1, 0))], cm.grip_offset(sizes, False), cm.MIN_RISE)
            return [(g['tilt'], g['edge']) for g in found[0]]
        self.assertEqual(grips('e4'), [(0, False)])
        self.assertEqual(grips('e6'), [(5, False), (2.5, True)])
        with mock.patch.object(cm, 'REACH_LEAN', 0):
            self.assertEqual(grips('e6'), [(2.5, True)])

        def taken():
            g = cm.plan_grip_at(arm, board, board.centre_of('e6'), board.up, sizes, [], cm.MIN_RISE, held=False)
            return g['tilt'], g['edge']
        self.assertEqual(taken(), (5, False))

        def touches(q, _jaw):
            return 'shoulder' if arm.pose(q)[2, 2] > -math.cos(math.radians(4)) else None
        # The one at the edge is there for where the other will not do.
        with mock.patch.object(arm, 'mount_touches', touches):
            self.assertEqual(taken(), (2.5, True))


class Plans(unittest.TestCase):

    def setUp(self):
        self.said = quiet(self)
        self.arm = planner()
        self.board = cm.board_at(BOARD_AT)

    def plan(self, move, fen=cb.START, q0=None, reach=None):
        return cm.plan_move(self.arm, self.board, pieces(), cb.parse_fen(fen), move,
                            q0 or rest(), reach)

    def test_e2e4_puts_the_pawn_on_the_centre_of_e4(self):
        plan = self.plan('e2e4')
        (step,) = plan['steps']
        s = step['sizes']
        self.assertEqual(step['pick']['tilt'], 0)
        self.assertEqual(step['place']['tilt'], 0)
        for key, square, held, extra in (('pick', 'e2', False, 0.0), ('place', 'e4', True, cm.DROP)):
            pose = self.arm.pose(step[key]['pinch'])
            grip = pose[:3, 3] + pose[:3, :3] @ np.array(cm.grip_offset(s, held))
            want = self.board.centre_of(square, s['grip_height_mm'] / 1000 + extra)
            self.assertLess(np.linalg.norm(grip - want), 0.001, f'{key}: the grip point is off {square}')
        # Held, the pawn sits on the fixed jaw: where it is let go is where it was put.
        pose = self.arm.pose(step['place']['pinch'])
        piece = pose[:3, 3] + pose[:3, :3] @ np.array(cm.grip_offset(s, True))
        along_files, along_ranks = self.board.offset_mm('e4', piece)
        self.assertLess(math.hypot(along_files, along_ranks), 1.0)
        self.assertGreaterEqual(step['clear_m'], cm.CLEAR_MIN)
        self.assertEqual(plan['after'], cb.steps(cb.parse_fen(cb.START), 'e2e4')[1])

    def test_a_knight_jumps_and_castling_is_two_steps(self):
        self.assertEqual(len(self.plan('g1f3')['steps']), 1)
        plan = self.plan('e1g1', 'r3k2r/pppppppp/8/8/8/8/PPPPPPPP/R3K2R')
        # The rook first: lifted over the king on g1 the arm has to lean into it, and it would hang 10 deg aslant.
        self.assertEqual([(p['from'], p['to']) for p in plan['steps']], [('h1', 'f1'), ('e1', 'g1')])
        self.assertLessEqual(max(p['aslant'] for p in plan['steps']), cm.ASLANT_KEEP)

    def test_castling_goes_king_first_unless_the_rook_first_hangs_straighter_or_is_the_only_way(self):
        king, rook = ('e1', 'g1', 'K'), ('h1', 'f1', 'R')
        for first, second, goes in ((0.02, None, 'K'), (0.16, 0.01, 'R'), (0.16, 0.2, 'K'), (0.16, 'no way', 'K'),
                                    ('no way', 0.2, 'R'), ('no way', 'no way', None)):
            def steps(_arm, _board, _pieces, _position, moves, *_, first=first, second=second):
                lean = first if moves[0] == king else second
                self.assertIsNotNone(lean, 'not planned the other way without need')
                if isinstance(lean, str):
                    raise cm.PlanError(f'{moves[0][2]}: {lean}')
                return [{'aslant': lean if m[2] == 'R' else 0.0, 'from': m[0], 'to': m[1], 'piece': m[2],
                         'place': {'jaw': 0.3}} for m in moves], 'there'
            with mock.patch.object(cm, 'plan_steps', steps), mock.patch.object(cm, 'way_back'), \
                    mock.patch.object(cm, 'missed_leg'):
                def go(plan={'tuck': None, 'park': dict(cm.PARK, gripper=0.0)}):
                    return cm.steps_and_back(self.arm, self.board, pieces(), {}, [king, rook], {}, None, plan, 'here')
                if goes is None:
                    with self.assertRaisesRegex(cm.PlanError, 'K: no way; the rook first: R: no way'):
                        go()
                else:
                    self.assertEqual(go()[0]['piece'], goes, (first, second))

    def test_all_the_pieces_at_once_are_as_far_as_one_at_a_time(self):
        board, position = self.board, cb.parse_fen(cb.START)
        standing = [cm.Block(board, 0.02), *cm.obstacles(board, pieces(), position)]
        sizes, plane = pieces()['pieces']['pawn'], (board.centre, board.up)
        plan = self.plan('e2e4')
        for q, held in ((plan['steps'][0]['pick']['pinch'], None), (plan['steps'][0]['place']['hover'], sizes)):
            together = self.arm.clearance(q, 0.4, plane, standing, held)
            self.assertEqual([w for _, w in together], ['the board', "the board's edge", *(o[4] for o in standing[1:])])
            for (gap, _), one in zip(together[1:], standing):
                self.assertAlmostEqual(gap, self.arm.clearance(q, 0.4, plane, [one], held)[1][0], places=9)
            # ... and as far as the piece nearest the jaws is by hand: across its axis, and over its top.
            points = np.vstack([self.arm.gripper_points(q, 0.4)]
                               + ([] if held is None else [self.arm.held_points(q, held, board.up)]))
            gap, n = min((g, i) for i, (g, _) in enumerate(together[2:], 1))
            centre, radius, low, high, _ = standing[n]
            up = (points - centre) @ board.up
            beside = np.linalg.norm(points - centre - np.outer(up, board.up), axis=1) - radius
            out = np.maximum(np.maximum(up - high, low - up), 0.0)
            by_hand = np.where(out > 0, np.hypot(np.maximum(beside, 0.0), out), beside).min()
            self.assertAlmostEqual(gap, float(by_hand), places=9)

    def test_a_capture_puts_the_piece_off_the_board_first(self):
        plan = self.plan('e4d5', '8/8/8/3p4/4P3/8/8/8')
        first, second = plan['steps']
        self.assertEqual((first['from'], first['to']), ('d5', cb.CAPTURED))
        point, _ = first['plane']
        f, r, _ = self.board.local(point)
        self.assertTrue(f < -0.5 or f > 7.5 or r < -0.5 or r > 7.5, 'the spot is off the board')
        self.assertEqual((second['from'], second['to']), ('e4', 'd5'))

    def test_a_knight_facing_along_the_file_is_held_across_its_head(self):
        thin = pieces()
        thin['pieces']['knight'].update(grip_width_mm=5, close_along='rank')
        plan = cm.plan_move(self.arm, self.board, thin, cb.parse_fen('8/8/8/8/8/8/8/6N1'), 'g1f3', rest())
        (step,) = plan['steps']
        for key in ('pick', 'place'):
            line = step[key]['line']
            off = abs(pp.wrap(cm.line_angle(line) - cm.line_angle((1, 0))))
            self.assertLessEqual(min(off, math.pi - off), cm.CLOSE_TURN + 1e-9,
                                 f'{key}: closing {cm.line_name(line)}')

    def test_a_thick_board_is_a_block_the_gripper_keeps_clear_of(self):
        block = cm.Block(self.board, 0.025)
        edge = self.board.centre + self.board.rank_axis * (4 * self.board.square + cm.BORDER)
        self.assertAlmostEqual(block.gap(np.array([edge + 0.01 * self.board.rank_axis
                                                   - 0.01 * self.board.up])), 0.01)
        self.assertAlmostEqual(block.gap(np.array([edge - 0.004 * self.board.rank_axis
                                                   - 0.01 * self.board.up])), -0.004)
        self.assertAlmostEqual(block.gap(np.array([self.board.centre + 0.02 * self.board.up])), 0.02)
        thick = pieces()
        thick['board_thickness_mm'] = 25
        raised = cm.board_at(BOARD_AT + ',25')
        self.assertAlmostEqual(raised.centre[2], 0.025)
        plan = cm.plan_move(self.arm, raised, thick, cb.parse_fen('8/8/8/3p4/4P3/8/8/8'), 'e4d5', rest())
        first = plan['steps'][0]
        point, _ = first['plane']
        self.assertAlmostEqual(float((point - raised.centre) @ raised.up), -0.025, msg='put down on the table')
        q = first['place']['pinch']
        gap = cm.Block(raised, 0.025).gap(self.arm.gripper_points(q, first['place']['jaw']))
        self.assertGreaterEqual(gap, cm.CLEAR_MIN)

    def test_a_fold_facing_the_board_turns_itself_aside_first(self):
        plan = self.plan('e2e4', q0=rest(pan=0.0))
        turned = plan['turned']
        self.assertIsNotNone(turned)
        self.assertGreater(abs(turned['shoulder_pan']), 0.5)
        for n in ('shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper'):
            self.assertEqual(turned[n], plan['start'][n], f'{n}: only the pan turns')
        self.assertEqual(plan['tuck']['shoulder_pan'], turned['shoulder_pan'])
        self.assertIsNone(self.plan('e2e4', q0=rest())['turned'], 'already aside: no turn')

    def test_a_turn_that_swings_the_jaw_over_the_board_is_refused(self):
        arm, board = self.arm, cm.board_at(BOARD_AT)
        start = rest(pan=-1.2)
        with self.assertRaisesRegex(sb.PlanError, 'swing low over the board'):
            arm.turn_aside_leg(start, dict(start, shoulder_pan=1.2), board)

    def test_a_fold_facing_the_board_turns_the_way_its_jaw_does_not_swing_over_it(self):
        # The pan as the range test of 2026-12-22 13:34 kept it (-78.8..+78.7 before): turning
        # left, a fold facing the test board meets that end at -73, nearer than +75 to the right,
        # and was turned that way, its jaw swinging low over the board.
        arm, board, n = self.arm, cm.board_at(BOARD_AT), 'shoulder_pan'
        saved = arm.lower[n], arm.upper[n]

        def restore():
            arm.lower[n], arm.upper[n] = saved
        self.addCleanup(restore)
        arm.lower[n], arm.upper[n] = math.radians(-75.9), math.radians(78.5)
        q0 = rest(pan=0.0)
        with self.assertRaisesRegex(sb.PlanError, 'swing low over the board'):
            arm.turn_aside_leg(q0, dict(q0, shoulder_pan=arm.lower[n] + 0.05), board)
        pan, words = cm.turn_to_leave(arm, board, q0, extra=math.radians(10))
        self.assertGreater(pan, 0.5, words)
        arm.turn_aside_leg(q0, dict(q0, shoulder_pan=pan), board)

    def test_a_fold_facing_the_board_is_told_which_way_to_turn(self):
        arm, board = self.arm, cm.board_at(BOARD_AT)
        for start in (0.3, -0.3):
            q0 = rest(pan=start)
            pan, words = cm.turn_to_leave(arm, board, q0)
            self.assertGreater(abs(pan - start), 0.2)
            # A bigger pan swings the jaw toward -y: clockwise, seen from above.
            self.assertLess(arm.tool_at(dict(q0, shoulder_pan=start + 0.1))[1], arm.tool_at(q0)[1])
            self.assertEqual('anticlockwise' in words, pan < start, words)
            q = dict(q0, shoulder_pan=pan)
            arm.exit_leg(q, arm.tuck(q), board)      # clear of the board there

    def test_a_square_the_reach_map_refused_is_refused(self):
        with self.assertRaisesRegex(sb.PlanError, 'reach check'):
            self.plan('e2e4', reach={'refused': ['e4']})

    def test_fat_neighbours_leave_the_jaws_no_room(self):
        fat = pieces()
        fat['pieces']['pawn'].update(base_mm=24, body_mm=24)
        with self.assertRaises(sb.PlanError) as caught:
            cm.plan_move(self.arm, self.board, fat, cb.parse_fen(cb.START), 'e2e4', rest())
        self.assertIn('pawn on', str(caught.exception))


class CarryTurn(unittest.TestCase):
    """The wrist kept to the roll it really turns now, and a piece carried without half a turn of it."""

    # Where the looks of 2026-12-22 found the board measured at 21:36 (25 mm from there), as the
    # chess app's trials kept it: c7c6 at 00:29 and d7d6 at 11:31, both stopped on the carry.
    LOOKS = {'c7c6': ((0.26109, 0.00241), (0.02481, 0.99969), '4k3/pppppppp/8/8/4P3/8/PPPP1PPP/4K3', 191),
             'd7d6': ((0.26052, 0.00257), (0.02254, 0.99975), '4k3/pp1ppppp/2p5/8/3PP3/8/PPP2PPP/4K3', 184)}

    def setUp(self):
        self.said = quiet(self)
        self.arm = planner()
        self.pieces = cm.load_pieces()
        # As the plans had it on 2026-12-22 before the range test re-measured the roll, whatever
        # range map datasets/calibration names now.
        n, arm = 'wrist_roll', self.arm
        saved = arm.lower[n], arm.upper[n]
        arm.lower[n], arm.upper[n] = (max(arm.urdf_lower[n], math.radians(cm.ROLL_SAFE_DEG[0])),
                                      min(arm.urdf_upper[n], math.radians(cm.ROLL_SAFE_DEG[1])))

        def restore():
            arm.lower[n], arm.upper[n] = saved
        self.addCleanup(restore)

    def look(self, move):
        (x, y), (fx, fy), fen, stopped = self.LOOKS[move]
        board = cb.Board(np.array([x, y, 0.025]), np.array([fx, fy, 0.0]), np.array([-fy, fx, 0.0]),
                         np.array([0.0, 0.0, 1.0]), 0.0254)
        return cm.planning(board), cb.parse_fen(fen), stopped

    def free_wrist(self):
        """The wrist free to the range test's -94..+247 deg again, as the plans had it on 2026-12-22."""
        n, arm = 'wrist_roll', self.arm
        saved = arm.lower[n], arm.upper[n]
        arm.lower[n], arm.upper[n] = arm.urdf_lower[n], arm.urdf_upper[n]

        def restore():
            arm.lower[n], arm.upper[n] = saved
        self.addCleanup(restore)

    def test_the_wrist_limit_drops_only_the_lines_that_need_the_wrist_past_it(self):
        # The board measured 2026-12-21 21:36: a knight on h6-h8, held across its head, closes
        # along the rank toward a with the wrist at about +60 deg, toward h at about +240. Each
        # lean's grips start from a solve that may come out with the wrist anywhere: kept to
        # ROLL_SAFE_DEG, that solve lost the line toward a too, and the reach check refused them.
        path = cb.RECORDS / 'chess-board-2026-12-21_213657.yaml'
        if not path.exists():
            self.skipTest(f'{path.name} is not here')
        board, _, _ = cm.load_board(path, self.pieces)
        knight = self.pieces['pieces']['knight']

        def lines(square):
            g = cm.plan_grip_at(self.arm, board, board.centre_of(square), board.up, knight, [], 0.05,
                                held=False, every=True)
            return {cm.line_name(o['line']): math.degrees(o['pinch']['wrist_roll']) for o in g['options']}
        squares = ('h6', 'h7', 'h8')
        kept = {sq: lines(sq) for sq in squares}
        self.free_wrist()
        for sq in squares:
            free = lines(sq)
            inside = {k: r for k, r in free.items() if cm.ROLL_SAFE_DEG[0] <= r <= cm.ROLL_SAFE_DEG[1]}
            self.assertTrue(inside, f'{sq}: {free}')
            self.assertEqual(set(kept[sq]), set(inside), f'{sq}: {kept[sq]} kept, {free} free')
            for k, r in inside.items():
                self.assertAlmostEqual(kept[sq][k], r, delta=3, msg=f'{sq} {k}')

    def test_plans_keep_the_wrist_to_the_roll_it_turns_now_unless_a_newer_range_map_measured_it(self):
        arm = self.arm
        saved = dict(arm.lower), dict(arm.upper), dict(arm.setup_limits)

        def restore():
            arm.lower, arm.upper, arm.setup_limits = saved
        self.addCleanup(restore)
        capped = math.radians(cm.ROLL_SAFE_DEG[1])
        free_to_end = {'kind': 'free', 'rad': 4.35, 'note': 'end of range'}
        # The range test of 2026-12-22 13:34, the camera's cable taped loose: held at +170.6 deg.
        held = {'kind': 'cable', 'rad': 2.978, 'count': 3046, 'note': 'end of range'}
        for high, date, upper, source in (
                (held, '2026-12-22', 2.978 - sb.SETUP_MARGIN, 'range-test.yaml'),
                (free_to_end, '2026-12-23', arm.urdf_upper['wrist_roll'], None),
                # Not measured since the wrist camera: no range map, one from before the camera,
                # an end kept from an older map, a sweep that went weak or met the servo's own limit.
                (None, None, capped, cm.ROLL_SAFE_SOURCE),
                (free_to_end, '2026-12-10', capped, cm.ROLL_SAFE_SOURCE),
                (dict(held, carried_from='range-old.yaml'), '2026-12-23', capped, cm.ROLL_SAFE_SOURCE),
                ({'kind': 'weak', 'rad': 2.0}, '2026-12-23', capped, cm.ROLL_SAFE_SOURCE),
                ({'kind': 'free', 'rad': 2.5, 'note': 'servo limit'}, '2026-12-23', capped, cm.ROLL_SAFE_SOURCE)):
            arm.lower, arm.upper = dict(arm.urdf_lower), dict(arm.urdf_upper)
            found = ((None, None) if high is None else
                     (pathlib.Path('range-test.yaml'), {'date': date, 'found': {'wrist_roll': {'high': high}}}))
            with mock.patch.object(sb, 'latest_range_map', return_value=found):
                arm.setup_limits = arm._apply_range_map()
            self.assertAlmostEqual(arm.upper['wrist_roll'], upper, msg=f'{high}, {date}')
            self.assertEqual(arm.setup_limits.get('wrist_roll', (None, None, None))[2], source, f'{high}, {date}')
            if source == cm.ROLL_SAFE_SOURCE:
                self.assertGreaterEqual(math.degrees(arm.lower['wrist_roll']), cm.ROLL_SAFE_DEG[0] - 1e-9)
                with self.assertRaises(cm.kin.Unreachable) as caught:
                    arm._check_margin(dict(rest(), wrist_roll=math.radians(184)))
                self.assertIn('+184 deg, past the', str(caught.exception))

    def test_c7c6_and_d7d6_of_2026_12_22_carry_the_pawn_turning_the_wrist_under_a_quarter_turn(self):
        arm = self.arm
        for move in self.LOOKS:
            board, position, stopped = self.look(move)
            plan = cm.plan_move(arm, board, self.pieces, position, move, rest())
            (p,) = plan['steps']
            rolls = [math.degrees(p[w][g]['wrist_roll']) for w in ('pick', 'place') for g in ('hover', 'pinch')]
            self.assertTrue(all(cm.ROLL_SAFE_DEG[0] <= r <= cm.ROLL_SAFE_DEG[1] for r in rolls), (move, rolls))
            turn = abs(p['place']['hover']['wrist_roll'] - p['pick']['hover']['wrist_roll'])
            self.assertLessEqual(turn, cm.CARRY_TURN, (move, rolls))
            self.assertAlmostEqual(p['place']['turn'], turn)

    @mock.patch.object(cm, 'REACH_LEAN', 0)            # the grips of that evening: the least lean, room to move or not
    def test_with_the_wrist_free_the_place_is_still_chosen_by_how_far_the_wrist_turns(self):
        # As the app planned them: the pick's line the other way at the place (more room for the
        # jaws), the wrist turned half a turn to +191 and +184 deg, where it stopped at +171.
        self.free_wrist()
        gaps = mock.patch.object(cm, 'GAPS', (cm.GAP_BEFORE,))       # the fixed jaw 3 mm from the pawn, as then
        gaps.start()
        self.addCleanup(gaps.stop)
        arm = self.arm
        for move in self.LOOKS:
            board, position, stopped = self.look(move)
            (a, b, letter), = cb.steps(position, move)[0]
            occupied = {sq: v for sq, v in position.items() if sq != a}
            sizes = cb.piece_sizes(self.pieces, letter)
            rise = cm.carry_rise(board, self.pieces, occupied, board.centre_of(a), board.centre_of(b), sizes)
            p = cm.plan_step(arm, board, self.pieces, occupied, a, b, letter, None, rise)
            point = board.centre_of(b)
            lines = [tuple(p['pick']['line'])] + [ln for ln in cm.lines_for(sizes) if list(ln) != p['pick']['line']]
            by_room = cm.plan_grip_at(arm, board, point, board.up, sizes, cm.obstacles(board, self.pieces, occupied, b),
                                      rise, held=True, lines=lines, table=(point, board.up))
            self.assertAlmostEqual(math.degrees(by_room['hover']['wrist_roll']), stopped, delta=2, msg=move)
            self.assertEqual([-v for v in by_room['line']], p['pick']['line'], move)
            self.assertLessEqual(p['place']['turn'], cm.CARRY_TURN, move)


class Crowded(unittest.TestCase):
    """Moves of the evening of 2026-12-23 with little room round them, the board where the look before each found it."""

    BOARDS = {'e4e3': ((0.25227, 0.00728), (0.03104, 0.99952), '8/p1p4p/8/3P2P1/3Pk3/1P3p2/P7/4K3'),       # 12-27
              'e6e7': ((0.26299, 0.00892), (0.02056, 0.99979), '8/p1p3p1/1p1pkp1p/4pPP1/4P2P/3PK3/PPP5/8'),
              'e7e5': ((0.26313, 0.00878), (0.02171, 0.99976), '4k3/pppppppp/8/8/4P3/8/PPPP1PPP/4K3'),
              'd7d6': ((0.26344, 0.00851), (0.01865, 0.99983), '8/p1pp1ppp/1p2k3/4p1P1/4P2P/3P4/PPP1KP2/8'),
              'f7f5': ((0.26358, 0.00907), (0.02172, 0.99976), '8/p1p2pp1/1p1pk2p/4p1P1/4PP1P/3PK3/PPP5/8'),
              'f7f6': ((0.26358, 0.00907), (0.02172, 0.99976), '8/p1p2pp1/1p1pk2p/4p1P1/4PP1P/3PK3/PPP5/8'),
              # Not one of them: back onto its first row, between two queens and three pawns.
              'd6b8 shut': ((0.26358, 0.00907), (0.02172, 0.99976), 'q1q5/ppp5/3b4/8/8/8/8/4K3')}

    def setUp(self):
        self.said, self.arm, self.pieces = quiet(self), planner(), cm.load_pieces()

    def plan(self, move):
        """The move planned from over the board, where the arm waits."""
        (x, y), (fx, fy), fen = self.BOARDS[move]
        board = cm.planning(cb.Board(np.array([x, y, 0.025]), np.array([fx, fy, 0.0]), np.array([-fy, fx, 0.0]),
                                     np.array([0.0, 0.0, 1.0]), 0.0254))
        start = dict({n: 0.0 for n in self.arm.names}, **cm.PARK)
        look = cm.look_pose(board, start)
        return cm.plan_move(self.arm, board, self.pieces, cb.parse_fen(fen), move.split()[0],
                            dict(look, **{self.arm.gripper: start[self.arm.gripper]}), look=look)

    def test_f7f5_is_carried_lower_where_the_jaws_have_room_to_go_down_beside_the_others(self):
        # 2026-12-23 20:09: "cannot put the pawn down on f5", tried only lifted 65 mm and more.
        step, = self.plan('f7f5')['steps']
        self.assertLess(step['rise_mm'], 65)
        self.assertGreaterEqual(step['rise_mm'], cm.MIN_RISE * 1000)
        self.assertGreater(step['clear_m'], cm.CLEAR_MIN)

    def test_a_piece_hangs_as_upright_as_it_stood_where_there_are_grips_for_it(self):
        # Until 2026-12-31 the jaw leaned 0 or at once 10 deg: gripped upright, let go leaning, the pawns of these moves
        # hung 10 deg aslant and landed up to 9 mm off. f7f6, the king beside it, was refused with no line in.
        for move in ('e7e5', 'd7d6', 'f7f5', 'f7f6'):
            step, = self.plan(move)['steps']
            self.assertLessEqual(step['aslant'], cm.ASLANT_KEEP, move)
            self.assertAlmostEqual(step['aslant'], cm.aslant(self.arm, step['pick'], step['place']), places=9)
            a, b = (self.arm.pose(step[w]['pinch'])[:3, :3] for w in ('pick', 'place'))
            up = b @ a.T @ (0.0, 0.0, 1.0)                 # upright in the jaws at the pick: how it is turned there
            self.assertAlmostEqual(math.acos(min(1.0, up[2])), step['aslant'], delta=1e-6, msg=move)
            self.assertGreaterEqual(min(step['pick']['clear_m'], step['place']['clear_m']), cm.CLEAR_MIN, move)
            self.assertLessEqual(step['place']['turn'], cm.CARRY_TURN, move)
            self.assertNotIn('instead', step)

    def test_one_that_must_hang_aslant_is_let_go_higher_and_said_to(self):
        # 2026-12-27 21:05, the king from e4 to e3 between the pawns: one way in.
        step, = self.plan('e4e3')['steps']
        self.assertGreater(step['aslant'], cm.ASLANT_KEEP)
        self.assertRegex('\n'.join(self.said), r'e3: jaw .* deg, .*the piece \d+ deg aslant')
        sizes, board = step['sizes'], cm.cb.Board(*(np.array(v, float) for v in (
            (0.25227, 0.00728, 0.025), (0.03104, 0.99952, 0.0), (-0.99952, 0.03104, 0.0), (0, 0, 1))), 0.0254)
        self.arm.use_grip(cm.grip_offset(sizes, True))
        high = float((self.arm.pinch_at(step['place']['pinch']) - cm.planning(board).centre_of('e3')) @ board.up)
        up = high - sizes['grip_height_mm'] / 1000 - cm.DROP
        lift = cm.aslant_lift(sizes, step['aslant'])
        self.assertTrue(abs(up - lift) < 0.0006 or abs(up) < 0.0006, (up, lift))

    def test_how_much_higher_one_hanging_aslant_is_let_go(self):
        sizes = self.pieces['pieces']['pawn']
        half, high = sizes['base_mm'] / 2000, sizes['grip_height_mm'] / 1000
        for deg in (3, 10, 25):
            lean = math.radians(deg)
            # Its foot hangs on the grip, turned about it: the low edge, against the level foot's.
            low = high - high * math.cos(lean) - half * math.sin(lean)
            self.assertAlmostEqual(cm.aslant_lift(sizes, lean), max(0.0, -low), places=9)
        self.assertEqual(cm.aslant_lift(sizes, 0.0), 0.0)

    def test_a_way_that_is_not_clear_held_upright_is_gone_aslant_as_before(self):
        check, tried = cm.check_step, []

        def refuse_level(arm, board, pieces, occupied, p, here, tuck, board_b=None):
            tried.append(round(math.degrees(p['aslant']), 1))
            if p.get('instead') is not None:
                raise cm.PlanError('the way is not clear')
            return check(arm, board, pieces, occupied, p, here, tuck, board_b)
        with mock.patch.object(cm, 'check_step', refuse_level):
            step, = self.plan('f7f5')['steps']
        self.assertEqual(len(tried), 2, tried)
        self.assertLess(tried[0], tried[1])
        self.assertEqual(round(math.degrees(step['aslant']), 1), tried[1])

    def test_a_square_with_no_line_in_is_refused_naming_what_is_in_the_way(self):
        with self.assertRaisesRegex(cm.MoveRefused, 'cannot put the bishop down on b8.*mm from the queen on c8'):
            self.plan('d6b8 shut')

    def test_a_grip_is_aimed_though_the_square_it_goes_to_is_not_yet(self):
        # 2026-12-23 19:57: the aim of the pick was dropped, "over d6 -> down: the gripper or the piece it holds
        # comes 1 mm from the king on e6": the king moved along with d7 and the place on d6 not. The jaw came
        # down 7 mm off the pawn; the picture had c7 and d7 both off by as much, the same way: the arm.
        plan = self.plan('d7d6')
        guess = {'looks': 12, 'shift': np.array([0.001, -0.0078, 0.0]), 'expect': np.zeros(3), 'landings': 0,
                 'down_expect': None}
        near = cm.NearLooks(None, self.pieces, None, types.SimpleNamespace(guess=lambda _which, _at: guess))
        self.arm.positions = lambda: plan['look']
        self.addCleanup(self.arm.__dict__.pop, 'positions')
        p = near.aim(self.arm, plan, 0, plan['steps'][0])
        for which in ('pick', 'place'):
            self.assertNotIn('not_aimed', p['aim'][which])
            moved = p[f'board_{which}'].centre - plan['board'].centre
            np.testing.assert_allclose(moved, guess['shift'], atol=1e-9)

    @mock.patch.object(cm, 'REACH_LEAN', 0)            # the grips of that evening: the least lean, room to move or not
    def test_a_correction_takes_the_pieces_beside_it_along_and_one_still_in_the_way_is_gone_round(self):
        # 2026-12-23 19:47: the pawn on e7 seen 4.7 mm off, and the king on e8, taken to stand where the board had
        # it, in the way of going over it: the jaw went down where it was, all the same, and closed beside it.
        plan = self.plan('e7e5')
        board, first = plan['board'], plan['steps'][0]
        near = cm.NearLooks(None, self.pieces, None)

        def bring(toward_h, toward_8):
            seen, plan['steps'][0] = {}, first
            needed = (toward_h * board.file_axis + toward_8 * board.rank_axis) / 1000
            p, left = near.bring(self.arm, plan, 0, dict(first), needed, seen)
            at = []
            for one in (first, p):
                self.arm.use_grip(cm.step_grip(one, 'pick'))
                at.append(self.arm.pinch_at(one['pick']['pinch']))
            went = at[1] - at[0]
            self.assertAlmostEqual(np.linalg.norm(cm.flat(needed - went, board.up)), left, delta=0.0004)
            return p, left * 1000, seen
        p, left, seen = bring(-3.2, 4.3)
        self.assertEqual((left, seen), (0.0, {'moved_mm': 5.4}))
        self.assertIs(plan['steps'][0], p, 'the step as the arm goes on with it')
        along = (p['board_pick'].centre - board.centre) @ np.c_[board.file_axis, board.rank_axis] * 1000
        np.testing.assert_allclose(along, cm.SHARED * np.array([-3.2, 4.3]), atol=1e-3)
        # Nearer the king, which is over there too: as before, the fixed jaw nearer the pawn, between the two.
        p, left, seen = bring(-6, 8)
        self.assertEqual((left, seen), (0.0, {'moved_mm': 10.0}))
        self.assertEqual(p['pick']['line'], first['pick']['line'])
        self.assertLess(p['pick']['gap'], first['pick']['gap'])
        p, left, seen = bring(8, 10)
        self.assertIn('king on e8', seen['not_planned'])
        self.assertEqual((left, seen['line']), (0.0, list(p['pick']['line'])))
        self.assertNotEqual(list(p['pick']['line']), list(first['pick']['line']))
        p, left, seen = bring(0, 12)
        self.assertIn('king on e8', seen['not_planned'])
        self.assertAlmostEqual(left, 12 * (1 - cm.GRIP_PART), places=3)
        self.assertEqual(p['pick']['line'], first['pick']['line'])
        self.assertAlmostEqual(cm.furthest_mm(p['board_pick'], board), cm.SHARED * cm.SHARED_MOST * 1000, places=3)
        p, left, seen = bring(-6, 16)
        self.assertAlmostEqual(left, math.hypot(6, 16), places=3)
        self.assertIs(plan['steps'][0], first, 'nothing moved')
        self.assertGreater(left, cm.PIECE_LEFT * 1000, 'too far to go down with')

    def test_with_a_pawn_beside_the_king_the_fixed_jaw_comes_down_between_the_two_as_far_from_both(self):
        # 2026-12-27 21:05 the king on e4, a pawn on d4: one way in, and room for the fixed jaw only 3 mm from each.
        # 12-23 20:17 the king on e6: 5.5 mm from midway between the jaws the grip leaned a hair more than it may.
        for move, gaps in (('e4e3', (0.003, 0.0045)), ('e6e7', (0.005, 0.0056))):
            p, = self.plan(move)['steps']
            self.assertTrue(gaps[0] <= p['pick']['gap'] <= gaps[1], (move, p['pick']['gap']))
            self.assertGreaterEqual(p['pick']['clear_m'], cm.CLEAR_MIN, move)
            self.assertLess(abs(p['pick']['gap'] - min(p['pick']['clear_m'], cm.GAP_FIXED)), 0.0008, move)

    @mock.patch.object(cm, 'REACH_LEAN', 0)            # the grips of that evening: the least lean, room to move or not
    def test_an_aim_with_no_room_for_all_of_it_is_taken_part_of_the_way_not_dropped(self):
        plan = self.plan('e7e5')
        board, first = plan['board'], plan['steps'][0]
        self.arm.positions = lambda: plan['look']
        self.addCleanup(self.arm.__dict__.pop, 'positions')

        def aimed(toward_h, toward_8):
            """The step aimed that far aside (mm), as the pieces' places by the looks before have it."""
            plan['steps'][0] = first
            shift = (toward_h * board.file_axis + toward_8 * board.rank_axis) / 1000
            guess = {'looks': 9, 'shift': shift, 'expect': np.zeros(3), 'landings': 0, 'down_expect': None}
            near = cm.NearLooks(None, self.pieces, None, types.SimpleNamespace(guess=lambda _w, _a: dict(guess)))
            clear = cm.NearLooks.onto

            def onto(looks, arm, plan, k, p, needed, there, here=None):
                if np.linalg.norm(needed) > 0.005:          # no way down that far aside, whatever the line
                    raise cm.PlanError('over e7 -> down: the gripper comes 1 mm from the king on e8')
                return clear(looks, arm, plan, k, p, needed, there, here)
            with mock.patch.object(cm.NearLooks, 'onto', onto), \
                    mock.patch.object(cm, 'another_line', side_effect=cm.PlanError('no other line')):
                return near.aim(self.arm, plan, 0, dict(first))['aim']['pick'], shift
        entry, shift = aimed(3.0, -6.0)
        self.assertIn('king on e8', entry['aimed_part'])
        self.assertNotIn('not_aimed', entry)
        np.testing.assert_allclose(entry['shift'], cm.GRIP_PART * shift, atol=1e-9)
        entry, _ = aimed(8.0, -8.0)
        self.assertIn('king on e8', entry['not_aimed'])
        np.testing.assert_allclose(entry['shift'], np.zeros(3), atol=1e-9)

    def test_a_pawn_pushed_by_a_missed_grip_is_followed_alone_the_pieces_beside_it_left_where_they_were(self):
        plan = self.plan('e7e5')
        board, first = plan['board'], plan['steps'][0]
        near, heads = cm.NearLooks(None, self.pieces, None), []
        near.head = lambda *_: ({'centre': heads[-1]}, None, {'found': True})

        def over(p, n, toward_h, toward_8):
            """The pawn seen from over it, its head this far (mm) from where the jaws would close."""
            self.arm.use_grip(cm.step_grip(p, 'pick'))
            heads.append(self.arm.pinch_at(p['pick']['pinch'])
                         + (toward_h * board.file_axis + toward_8 * board.rank_axis) / 1000)
            p, seen = near.piece_over(self.arm, plan, 0, p, n)
            self.assertIn('moved_mm', seen)
            return p
        p = over(dict(first), 0, -3.2, 4.3)
        beside = p['board_pick']
        self.assertGreater(cm.furthest_mm(beside, board), 2.0, 'the arm was off, by them too')
        p = over(p, 1, 3, -4)
        self.assertEqual(cm.furthest_mm(p['board_pick'], beside), 0.0, 'missed, and only it was pushed')
        near.known = False                     # not seen before the grip missed it: the arm may be off yet
        self.assertGreater(cm.furthest_mm(over(p, 1, 3, 3)['board_pick'], beside), 1.0)


class TallPieces(unittest.TestCase):
    """The king and the queen stand far over where they are gripped: the open jaws clear their tops."""

    def setUp(self):
        self.said = quiet(self)
        self.arm = planner()
        self.pieces = cm.load_pieces()

    def test_kd8_of_2026_12_22_lets_go_of_the_king_and_lifts_clear_of_its_top(self):
        # Stockfish's Kd8 at 11:49 (the chess app's trial 114926), on the board measured 12-21
        # 21:36: refused, the way back to the upright rest starting 0.5 mm over the king's top.
        path = cb.RECORDS / 'chess-board-2026-12-21_213657.yaml'
        if not path.exists():
            self.skipTest(f'{path.name} is not here')
        board, _, _ = cm.load_board(path, self.pieces)
        position = cb.parse_fen('4k3/pp2pppp/2pp4/8/2PPP3/8/PP3PPP/4K3')
        (p,) = cm.plan_move(self.arm, board, self.pieces, position, 'e8d8', rest())['steps']
        self.assertGreater(p['rise_mm'], round(cm.MIN_RISE * 1000))
        for which, square in (('pick', 'e8'), ('place', 'd8')):
            gaps = self.arm.clearance(p[which]['hover'], p[which]['jaw'], (board.centre, board.up),
                                      cm.obstacles(board, self.pieces, {square: 'k'}))
            self.assertGreaterEqual(min(g for g, w in gaps if w != 'the board'), cm.CLEAR_MIN, which)
        # A pawn stands 5 mm over where it is gripped: lifted the least, as before.
        (pawn,) = cm.plan_move(self.arm, board, self.pieces, position, 'a7a6', rest())['steps']
        self.assertEqual(pawn['rise_mm'], round(cm.MIN_RISE * 1000))


# ------------------------------------------------------------ a move on the simulated bus

class FakeRig:
    """chess_mover.ChessArm on fake_arm.FakeArm, a clock that runs while the code waits."""

    def __init__(self, test, positions=REST_COUNTS):
        self.clock = tg.Clock()
        self.fake = fa.FakeArm(positions=dict(positions), clock=self.clock.monotonic, log=lambda *_: None)
        self.said = quiet(test)
        self.answers, self.asked = [], []
        tmp = pathlib.Path(tempfile.mkdtemp(prefix='test_chess_'))
        test.addCleanup(shutil.rmtree, tmp, True)
        for target, name, value in (
                (sb, 'time', self.clock), (cm, 'time', self.clock),
                (si, 'Link', lambda port: tg.Link(self.fake, self.clock)),
                (sb, 'port_users', lambda port: []),
                (sb, 'CALIBRATION', tmp / 'calibration'), (sb, '_log', None)):
            patcher = mock.patch.object(target, name, value)
            patcher.start()
            test.addCleanup(patcher.stop)
        for target in (pp, sb):
            patcher = mock.patch.object(target, 'input', self.reply, create=True)
            patcher.start()
            test.addCleanup(patcher.stop)
        stops = mock.patch.dict(fa.STOPS, {})
        stops.start()
        test.addCleanup(stops.stop)
        self.arm = cm.ChessArm('/dev/cu.usbmodemTEST')

    def reply(self, prompt=''):
        self.asked.append(prompt)
        for pattern, answer in self.answers:
            if pattern in prompt:
                return answer(prompt) if callable(answer) else answer
        return ''


class WristFingers(unittest.TestCase):
    """The camera placed by the fingers in its own pictures (skills/chess/wrist_fingers.py)."""

    JAW = 0.27

    def test_the_fingers_shift_is_found_from_pictures_with_them_on_other_pixels(self):
        import wrist_fingers as wf
        fingers = wf.Fingers(self.JAW)
        shift = np.array([0.005, -0.002, 0.0])
        fixed, moving = fingers.render('fixed', shift), fingers.render('moving', shift)
        rng = np.random.default_rng(7)
        pictures = []
        for _ in range(8):
            p = cv2.GaussianBlur(rng.integers(0, 255, (480, 640, 3)).astype(np.uint8), (5, 5), 0)
            p[fixed > 0] = (30, 30, 30)
            p[moving > 0] = (230, 230, 230)
            pictures.append(p)
        found = wf.measure(pictures, self.JAW)
        self.assertLess(abs(found['shift_mm'][0] - 5.0), 0.6, found)
        self.assertLess(abs(found['shift_mm'][1] + 2.0), 0.6, found)
        self.assertGreater(found['overlap']['shifted'], 0.9)
        self.assertLess(found['overlap']['as_recorded'], found['overlap']['shifted'])
        self.assertLess(abs(found['moving_finger']['shift_mm'][0] - 5.0), 0.6, found)

    def test_the_mover_sees_the_gripper_moved_by_the_newest_record_for_its_camera(self):
        import wrist_camera as wc
        warm = wc.Arm(wc.load_profile())
        camera = {k: warm.part['camera'][k] for k in ('at_mm', 'look', 'up')}
        q = dict(cm.PARK, shoulder_pan=0.3, gripper=0.2)
        tip = warm.link_pose(q) @ np.array([0.0, -0.09, 0.0, 1.0])     # a point riding on the gripper
        as_recorded = np.linalg.inv(warm.link_pose(q) @ warm.camera_on_link(warm.part['camera'])) @ tip
        with tempfile.TemporaryDirectory() as folder:
            folder = pathlib.Path(folder)
            old = dict(camera, at_mm=[0.0, 60.0, 10.0])
            (folder / 'wrist-fingers-2026-12-20_100000.yaml').write_text(
                yaml.safe_dump({'camera': old, 'shift_mm': [1.0, 1.0, 0.0]}))
            said = quiet(self)
            self.assertTrue(np.allclose(cm.camera_on_link(warm, folder),
                                        warm.camera_on_link(warm.part['camera'])),
                            'a record for another camera placement is not used')
            self.assertTrue(any('another wrist camera record' in s for s in said))
            (folder / 'wrist-fingers-2026-12-21_100000.yaml').write_text(
                yaml.safe_dump({'camera': camera, 'shift_mm': [7.6, -3.4, 0.0]}))
            seen = np.linalg.inv(warm.link_pose(q) @ cm.camera_on_link(warm, folder)) @ tip
        self.assertTrue(np.allclose((seen - as_recorded)[:3] * 1000, [7.6, -3.4, 0.0], atol=1e-6))


class CameraOpen(unittest.TestCase):

    def test_a_camera_that_gives_no_first_picture_is_opened_again(self):
        import camera_host
        tries = []

        def open_camera(source, width, height, autofocus):
            tries.append(source)
            if len(tries) < 3:
                raise RuntimeError(f'camera {source} opened but gave no picture')
            return 'the camera'
        model = types.SimpleNamespace(width=640, height=480)
        said = quiet(self)
        with mock.patch.object(camera_host, 'open_camera', open_camera), \
                mock.patch.object(cm.time, 'sleep', lambda _s: None):
            self.assertEqual(cm.open_look_camera('0', model), 'the camera')
        self.assertEqual(len(tries), 3)
        self.assertEqual(sum('opening it again' in s for s in said), 2)

    def test_a_camera_that_does_not_open_is_not_tried_again(self):
        import camera_host
        tries = []

        def open_camera(source, width, height, autofocus):
            tries.append(source)
            raise RuntimeError(f'camera {source} did not open')
        model = types.SimpleNamespace(width=640, height=480)
        quiet(self)
        with mock.patch.object(camera_host, 'open_camera', open_camera):
            with self.assertRaises(RuntimeError):
                cm.open_look_camera('0', model)
        self.assertEqual(len(tries), 1)

    def test_a_camera_that_stops_giving_pictures_is_opened_again(self):
        # 2026-12-23, twice in an evening: the move stopped there, the arm over the board.
        opened, good, sleep = [], [True, False, True], mock.patch.object(cm.time, 'sleep', lambda _s: None)

        def open_camera(number, _model):
            opened.append(number)
            return types.SimpleNamespace(read=lambda: (good.pop(0) if good else True, 'a picture'),
                                         release=lambda: None)
        said = quiet(self)
        eye = cm.WristCamera(0)
        with mock.patch.object(cm, 'open_look_camera', open_camera), mock.patch.object(cm, 'LOOK_WARMUP', 0), sleep:
            self.assertEqual([eye._read(), eye._read()], ['a picture'] * 2)
            self.assertEqual(len(opened), 2)
            self.assertEqual(sum('opening it again' in s for s in said), 1)
            good[:] = [False] * 9
            with self.assertRaisesRegex(RuntimeError, 'gave no picture'):
                eye._read()

    def test_a_picture_waits_for_the_arm_to_be_still(self):
        clock, swings = [0.0], [0.03, 0.02, 0.012, 0.006, 0.003]

        class Swaying:
            def positions(self):
                at = int(clock[0] / 0.1)
                return {'elbow_flex': (-1) ** at * swings[at] if at < len(swings) else 0.0}

        def sleep(s):
            clock[0] += s
        with mock.patch.object(cm.time, 'sleep', sleep), mock.patch.object(cm.time, 'monotonic', lambda: clock[0]):
            self.assertEqual(cm.still(Swaying())['elbow_flex'], 0.0)
            self.assertAlmostEqual(clock[0], 0.5 + cm.STILL_S, delta=0.11)
            clock[0], swings[:] = 0.0, [0.03] * 200         # never still: it does not wait for ever
            cm.still(Swaying())
            self.assertAlmostEqual(clock[0], cm.STILL_MOST_S, delta=0.11)
            clock[0], swings[:] = 0.0, []
            cm.still(Swaying(), least=1.0)
            self.assertAlmostEqual(clock[0], 1.0, delta=0.06)


def set_up(board, position, sizes, light, dark):
    """The pieces of `position` on `board`, as draw_board's balls: each around its body's middle."""
    balls = []
    for name, letter in position.items():
        h = cb.piece_sizes(sizes, letter)['height_mm'] / 1000
        balls.append((board.centre_of(name, 0.6 * h), 0.2 * h, light if letter.isupper() else dark))
    return balls


def lamp(image, board, camera, toward, brighter, k=K, d=D):
    """The picture lit `brighter` times as much at the board's `toward` end (a square name) as at its other."""
    other = {'1': '8', '8': '1'}[toward[1]]
    px, _ = bf.to_pixels(np.array([board.centre_of('d' + toward[1]), board.centre_of('d' + other)]), camera, k, d)
    to, fro = px[0], px[1]
    h, w = image.shape[:2]
    v, u = np.mgrid[0:h, 0:w]
    along = ((u - fro[0]) * (to[0] - fro[0]) + (v - fro[1]) * (to[1] - fro[1])) / np.sum((to - fro) ** 2)
    gain = 1 + (brighter - 1) * np.clip(along, 0, 1)
    return np.clip(image * gain[..., None], 0, 255).astype(np.uint8)


class WhichCameraWhichSide(unittest.TestCase):
    """make chess-board with no WRIST_CAMERA and no WHITE: both from the pictures."""

    CENTRE = np.array((0.25, 0.02, 0.025))
    EYES = ((0.20, 0.0, 0.33), (0.24, 0.06, 0.32), (0.18, -0.05, 0.30))
    PIECES_EYE = (0.19, 0.01, 0.34)

    def setUp(self):
        self.corner0 = corner0_at(self.CENTRE, 7)
        self.pan = cm.pan_axis()[:2]
        self.near = cb.orient(self.corner0, 'near', self.pan)
        self.boards = {'near': self.near, 'far': cm.half_turned(self.near)}
        self.camera = look_at(np.array(self.PIECES_EYE), self.CENTRE)
        self.start = cb.parse_fen(cb.START)
        self.sizes = pieces()

    def test_the_lighter_army_is_white_whatever_the_set_s_shades(self):
        for white in ('near', 'far'):
            truth = self.boards[white]
            for light, dark in ((225, 40), (175, 105), (120, 30)):
                image = draw_board(self.camera, self.corner0, truth,
                                   balls=set_up(truth, self.start, self.sizes, light, dark))
                side, seen = cm.white_by_pieces(image, self.camera, self.boards, self.start, self.sizes, K, D)
                self.assertEqual(side, white, (light, dark, seen))
                self.assertGreaterEqual(min(seen[white]['white_pieces'], seen[white]['black_pieces']),
                                        cm.PIECES_SEEN_MIN + 1, seen)
                self.assertGreater(seen[white]['lighter_by'], 0.3, seen)

    def test_a_lamp_brighter_on_black_s_end_does_not_make_black_white(self):
        # Close shades, black's end lit a third more: read plain, black's pieces would come out
        # about as light as white's (the light squares kept short of white, as the camera's own
        # exposure keeps them).
        truth = self.boards['far']
        image = draw_board(self.camera, self.corner0, truth, light=180,
                           balls=set_up(truth, self.start, self.sizes, 165, 115))
        image = lamp(image, truth, self.camera, 'a8', 1.35)
        side, seen = cm.white_by_pieces(image, self.camera, self.boards, self.start, self.sizes, K, D)
        self.assertEqual(side, 'far', seen)

    def test_an_empty_board_or_one_shade_for_both_armies_says_nothing(self):
        empty = draw_board(self.camera, self.corner0, self.near)
        side, seen = cm.white_by_pieces(empty, self.camera, self.boards, self.start, self.sizes, K, D)
        self.assertIsNone(side, seen)
        self.assertLess(max(s['white_pieces'] + s['black_pieces'] for s in seen.values()), 4, seen)
        same = draw_board(self.camera, self.corner0, self.near,
                          balls=set_up(self.near, self.start, self.sizes, 140, 140))
        side, seen = cm.white_by_pieces(same, self.camera, self.boards, self.start, self.sizes, K, D)
        self.assertIsNone(side, seen)

    def test_the_squares_shades_say_which_two_sides_white_may_sit_on(self):
        import camera_host  # noqa: PLC0415
        cam = np.eye(4)
        cam[:3, 3] = (0.01, -0.06, 0.02)
        for white, pair in (('far', ('near', 'far')), ('left', ('left', 'right'))):
            truth = cb.orient(self.corner0, white, self.pan)
            shots, images = [], []
            for eye in self.EYES:
                camera = look_at(np.array(eye), self.CENTRE)
                image = draw_board(camera, self.corner0, truth)
                shots.append({'q': camera @ np.linalg.inv(cam),
                              'corners': camera_host.find_corners(image, cb.PATTERN).reshape(-1, 2)})
                images.append(image)
            self.assertEqual(cm.side_pair(wc, StubArm(), cam, shots, images, K, D, self.pan), pair)

    def test_the_wrist_camera_is_the_one_that_shows_its_fingers(self):
        warm = wc.Arm(wc.load_profile())
        model = types.SimpleNamespace(width=640, height=480)
        masks = cm.finger_masks(warm, 0.05)
        room = np.random.default_rng(5).integers(90, 150, (480, 640, 3)).astype(np.uint8)
        room[400:] = 40                                 # the Mac's camera: the room, a dark table at the bottom
        wrist = room.copy()
        wrist[masks['fixed']] = 18
        wrist[masks['moving']] = 125
        cameras = {0: room, 1: 'does not open', 2: wrist}
        quiet(self)
        with mock.patch.object(cm, 'probe_camera', lambda n, _m: cameras.get(n, 'does not open')):
            number, seen = cm.find_wrist_camera(warm, model, 0.05)
            self.assertEqual(number, 2, seen)
            self.assertFalse(seen[0]['wrist'])
            self.assertEqual(seen[1], 'does not open')
            number, seen = cm.find_wrist_camera(warm, model, 0.05, first='2')
            self.assertEqual((number, list(seen)), (2, [2]), 'the last board\'s camera first: no other opened')
            cameras[2] = room
            number, seen = cm.find_wrist_camera(warm, model, 0.05, first='2')
            self.assertIsNone(number)
            self.assertEqual(sorted(seen), [0, 1, 2, 3])
            # The board's command: none shows them, the arm is lifted into the light, Enter, it does.
            servos = types.SimpleNamespace(positions=lambda: {'gripper': 0.05})
            answers = []

            def lift(prompt):
                answers.append(prompt)
                cameras[2] = wrist
                return ''
            with mock.patch.object(pp, 'ask', lift):
                number, seen = cm.wrist_camera_number(servos, warm, model)
            self.assertEqual((number, len(answers)), (2, 1))
            cameras[2] = room
            with mock.patch.object(pp, 'ask', lambda _prompt: 'q'):
                with self.assertRaisesRegex(RuntimeError, 'WRIST_CAMERA='):
                    cm.wrist_camera_number(servos, warm, model)
            # The jaw left wide open (21:32, 95 deg): the white finger is out of view, so it asks
            # for the jaw closed, not blaming the cameras.
            cameras[2] = wrist
            jaw = {'gripper': math.radians(95)}
            servos = types.SimpleNamespace(positions=lambda: dict(jaw))
            asked = []

            def close(prompt):
                asked.append(prompt)
                jaw['gripper'] = 0.05
                return ''
            with mock.patch.object(pp, 'ask', close):
                number, _ = cm.wrist_camera_number(servos, warm, model)
            self.assertEqual(number, 2)
            self.assertEqual(len(asked), 1)
            self.assertIn('The jaw is open 95 deg', asked[0])


class BoardShotsCamera(unittest.TestCase):

    def test_the_board_s_shots_open_the_camera_found_after_a_pause_and_retry_a_missing_picture(self):
        # 2026-12-21 19:55: camera 0 found by its fingers, then opened again at once: no first picture.
        servos = types.SimpleNamespace(torque_state=lambda: {'gripper': False}, positions=lambda: {'gripper': 0.05},
                                       counts=lambda: {}, link=types.SimpleNamespace(close=lambda: None))
        opened, slept = [], []

        def open_look(camera, model):
            opened.append(camera)
            return types.SimpleNamespace(release=lambda: None)
        tmp = pathlib.Path(tempfile.mkdtemp(prefix='test_chess_shots_'))
        self.addCleanup(shutil.rmtree, tmp, True)
        quiet(self)
        args = types.SimpleNamespace(port=None, camera=None, what='board')
        with mock.patch.object(cm.bus, 'Bus', lambda _port: servos), \
                mock.patch.object(cm.bus, 'find_port', lambda: 'the port'), \
                mock.patch.object(cm, 'wrist_camera_number', lambda _s, _w, _m: (2, {2: 'the fingers'})), \
                mock.patch.object(cm, 'open_look_camera', open_look), \
                mock.patch.object(cm.time, 'sleep', slept.append), mock.patch.object(cm, 'OUT', tmp), \
                mock.patch.object(cm, 'close_windows', lambda title=None: None):
            shots = cm.capture_shots(wc, args, 0, 'no shots wanted')[0]
        self.assertEqual((shots, opened, args.camera, slept), ([], ['2'], '2', [cm.CAMERA_PAUSE_S]))
        self.assertEqual(args.cameras_tried, {2: 'the fingers'})


class BoardWithoutWhite(unittest.TestCase):
    """cmd_board end to end, the shots drawn: white's side from the pieces, else the last board, else asked."""

    CENTRE = np.array((0.25, 0.02, 0.025))
    _drawn = {}

    def setUp(self):
        self.said = quiet(self)
        tmp = pathlib.Path(tempfile.mkdtemp(prefix='test_chess_board_'))
        self.addCleanup(shutil.rmtree, tmp, True)
        (tmp / 'calibration').mkdir()
        (tmp / 'chess').mkdir()
        for target, name, value in ((cm, 'ROOT', tmp), (cm, 'OUT', tmp / 'chess'), (cb, 'RECORDS', tmp / 'calibration'),
                                    (cb, 'BOARD_LATEST', tmp / 'calibration/chess-board-latest.txt'),
                                    (wc, 'LENS', tmp / 'lens.yaml'), (cm, 'capture_shots', self.capture),
                                    (cm, 'finger_masks', lambda _warm, _jaw: {
                                        w: np.zeros((480, 640), bool) for w in ('fixed', 'moving')})):
            patcher = mock.patch.object(target, name, value)
            patcher.start()
            self.addCleanup(patcher.stop)
        raw = yaml.safe_load(yaml.safe_dump(PIECES))
        self.pieces_path = tmp / 'pieces.yaml'
        self.pieces_path.write_text(yaml.safe_dump(raw))
        self.tmp, self.poses, self.pieces_shot, self.grid_off = tmp, [], True, None
        self.cam = np.eye(4)
        self.cam[:3, 3] = (0.01, -0.06, 0.02)
        self.corner0 = corner0_at(self.CENTRE, 7)
        self.truth = cb.orient(self.corner0, 'far', cm.pan_axis()[:2])
        arm = types.SimpleNamespace(profile={'calibration': {'record': 'test'}, 'joints': {}},
                                    part={'camera': {'at_mm': [0.0, 0.0, 0.0]}},
                                    link_pose=lambda q: self.poses[int(q['shot'])])
        self.arm = arm

    def picture(self, eye, with_pieces):
        key = (eye, with_pieces)
        if key not in self._drawn:
            camera = look_at(np.array(eye), self.CENTRE)
            balls = set_up(self.truth, cb.parse_fen(cb.START), pieces(), 200, 60) if with_pieces else ()
            self._drawn[key] = camera, draw_board(camera, self.corner0, self.truth, balls=balls)
        return self._drawn[key]

    def capture(self, _wc, _args, count, _prompt, folder=None, prefix='shot'):
        import camera_host  # noqa: PLC0415
        folder = folder or self.tmp / 'chess/board-2026-12-21_200000'
        folder.mkdir(parents=True, exist_ok=True)
        if prefix == 'pieces' and not self.pieces_shot:
            return [], None, K, D, self.arm, self.cam, folder
        eyes = WhichCameraWhichSide.EYES if prefix == 'shot' else (WhichCameraWhichSide.PIECES_EYE,)
        shots = []
        for n, eye in enumerate(eyes[:count]):
            camera, image = self.picture(eye, prefix == 'pieces')
            self.poses.append(camera @ np.linalg.inv(self.cam))
            cv2.imwrite(str(folder / f'{prefix}-{n}.png'), image)
            corners = camera_host.find_corners(image, cb.PATTERN)
            if prefix == 'shot' and self.grid_off:
                corners = GridNamedRight.grid_px(self.corner0, camera, *self.grid_off)
            shots.append({'image': f'{prefix}-{n}.png', 'q': {'shot': float(len(self.poses) - 1), 'gripper': 0.05},
                          'counts': {}, 'corners': None if corners is None else corners.reshape(-1, 2).tolist()})
        return shots, None, K, D, self.arm, self.cam, folder

    def run_board(self):
        args = types.SimpleNamespace(shots=3, white=None, fen=None, camera='0', pieces=str(self.pieces_path),
                                     surface=None, port=None, board=None)
        code = cm.cmd_board(args)
        record = (yaml.safe_load((cb.RECORDS / cb.BOARD_LATEST.read_text().strip()).read_text())
                  if cb.BOARD_LATEST.exists() else None)
        return code, record

    def a1_off_mm(self, record):
        return np.linalg.norm(cb.Board.from_record(record).centre_of('a1') - self.truth.centre_of('a1')) * 1000

    def test_white_far_is_found_from_the_pieces(self):
        (cb.RECORDS / 'chess-board-old.yaml').write_text(yaml.safe_dump({'white_sits': 'near', 'camera': '0'}))
        cb.BOARD_LATEST.write_text('chess-board-old.yaml\n')
        code, record = self.run_board()
        self.assertEqual(code, 0, self.said[-5:])
        self.assertEqual(record['white_sits'], 'far')
        self.assertEqual(record['white_by'], 'the pieces: the lighter army is white')
        self.assertTrue(any('the last board had white near' in s for s in self.said), 'a turned board is said')
        self.assertGreater(record['white_seen']['sides']['far']['lighter_by'], 0.3)
        self.assertLess(self.a1_off_mm(record), 1.5)

    def test_no_pieces_shot_keeps_the_last_board_s_side(self):
        (cb.RECORDS / 'chess-board-old.yaml').write_text(yaml.safe_dump({'white_sits': 'far', 'camera': '0'}))
        cb.BOARD_LATEST.write_text('chess-board-old.yaml\n')
        self.pieces_shot = False
        code, record = self.run_board()
        self.assertEqual(code, 0, self.said[-5:])
        self.assertEqual((record['white_sits'], record['white_by']),
                         ('far', 'the last board (the pieces did not say)'))
        self.assertLess(self.a1_off_mm(record), 1.5)

    def test_with_nothing_to_go_by_white_s_side_is_asked(self):
        self.pieces_shot = False
        asked = []
        with mock.patch.object(pp, 'ask', lambda prompt: asked.append(prompt) or ('left', '', 'far')[len(asked) - 1]):
            code, record = self.run_board()
        self.assertEqual(code, 0, self.said[-5:])
        self.assertEqual(len(asked), 3, 'left is not one of the two the squares allow, nor is nothing: asked again')
        self.assertTrue(any('with white left the dark corners would be far-left and near-right' in s
                            for s in self.said), self.said[-8:])
        self.assertEqual((record['white_sits'], record['white_by']), ('far', 'typed'))
        self.assertLess(self.a1_off_mm(record), 1.5)

    def test_a_board_turned_a_quarter_since_the_last_one_is_said_and_a_stop_keeps_the_shots(self):
        # 2026-12-21 20:05: the last board had white far; this one's squares say left or right.
        (cb.RECORDS / 'chess-board-old.yaml').write_text(yaml.safe_dump({'white_sits': 'left', 'camera': '0'}))
        cb.BOARD_LATEST.write_text('chess-board-old.yaml\n')
        self.pieces_shot = False
        with mock.patch.object(pp, 'ask', lambda _prompt: 'q'):
            code, _ = self.run_board()
        self.assertEqual(code, 1)
        self.assertTrue(any('this board is turned a quarter from that' in s for s in self.said), self.said[-8:])
        self.assertEqual(cb.BOARD_LATEST.read_text().strip(), 'chess-board-old.yaml', 'not made the latest')
        kept = yaml.safe_load((cb.RECORDS / 'chess-board-2026-12-21_200000.yaml').read_text())
        self.assertEqual((kept['white_sits'], kept['not_used']), (None, ['white\'s side not known']))
        self.assertEqual(len(kept['shots']), 3)


    def test_a_last_board_marked_not_used_is_not_gone_by(self):
        # 2026-12-21 20:57: the 20:35 board (white typed left on squares named one off) was
        # marked not to be used, yet its side was compared with: "turned a quarter" said wrongly.
        (cb.RECORDS / 'chess-board-old.yaml').write_text(yaml.safe_dump(
            {'white_sits': 'left', 'camera': '0', 'not_used': ['its squares named one off']}))
        cb.BOARD_LATEST.write_text('chess-board-old.yaml\n')
        code, record = self.run_board()
        self.assertEqual(code, 0, self.said[-5:])
        self.assertFalse(any('turned a quarter' in s or 'the last board had' in s for s in self.said), self.said[-8:])
        self.assertEqual(record['white_sits'], 'far')

    def test_every_shot_a_square_off_still_gives_the_board_and_white_s_side(self):
        # 2026-12-21 20:26 and 20:35: the finder took the board's edge for a row of corners in all
        # five shots: the squares then put white left or right, the middle a square out.
        self.grid_off = (0, -1)
        code, record = self.run_board()
        self.assertEqual(code, 0, self.said[-5:])
        self.assertEqual(record['white_sits'], 'far')
        self.assertEqual([s.get('grid_moved') for s in record['shots']], [[0, 1]] * 3)
        self.assertLess(self.a1_off_mm(record), 1.5)


class GridNamedRight(unittest.TestCase):
    """The finder's grid of corners a square off, the board's edge taken for a row of them, named right again."""

    CENTRE = np.array((0.25, -0.012, 0.02))
    EYE = (0.17, 0.0, 0.30)
    WIDE = np.array([-0.32, 0.12, 0.0, 0.0, -0.02])      # a wide lens's barrel, as the wrist camera's

    @staticmethod
    def grid_px(corner0, camera, di, dj, k=K, d=D):
        """The 7 x 7 corners' pixels, the grid's lines moved (di, dj) squares: (0, -1) puts its first row on the board's edge."""
        s = cb.SQUARE
        pts = np.array([corner0[:3, :3] @ np.array([(i + di) * s, (j + dj) * s, 0.0]) + corner0[:3, 3]
                        for j in range(7) for i in range(7)])
        into = np.linalg.inv(camera)
        px, _ = cv2.projectPoints(pts @ into[:3, :3].T + into[:3, 3], np.zeros(3), np.zeros(3), k, d)
        return px.reshape(-1, 2)

    def picture(self, d=D, fingers=False):
        corner0 = corner0_at(self.CENTRE, 4)
        truth = cb.orient(corner0, 'far', cm.pan_axis()[:2])
        camera = look_at(np.array(self.EYE), self.CENTRE)
        image = draw_board(camera, corner0, truth, k=K, d=d)
        keep_out = np.zeros(image.shape[:2], bool)
        if fingers:
            # the gripper's two fingers up from the picture's bottom: a white one and a black one
            keep_out = np.zeros(image.shape[:2], bool)
            for x0, x1, shade in ((170, 330, 225), (390, 530, 15)):
                image[360:, x0:x1] = shade
                keep_out[345:, x0 - 8:x1 + 8] = True
        return corner0, camera, image, keep_out

    def test_where_the_fingers_are_not_known_both_signs_are_asked_for(self):
        corner0, camera, image, _ = self.picture()
        found = self.grid_px(corner0, camera, -1, 0)          # the frame past it out of the picture
        _, moved, rows = cm.grid_named_right(image, found, K, D, None)
        self.assertEqual(moved, (0, 0), rows)
        found = self.grid_px(corner0, camera, 0, -1)          # both signs seen
        _, moved, rows = cm.grid_named_right(image, found, K, D, None)
        self.assertEqual(moved, (0, 1), rows)

    def check(self, d=D, fingers=False):
        corner0, camera, image, keep_out = self.picture(d, fingers)
        right = self.grid_px(corner0, camera, 0, 0, d=d)
        for off in ((0, 0), (0, -1), (0, 1), (-1, 0), (1, 0), (1, -1)):
            with self.subTest(off=off, distorted=bool(np.any(d)), fingers=fingers):
                found = self.grid_px(corner0, camera, *off, d=d)
                corners, moved, rows = cm.grid_named_right(image, found, K, d, keep_out)
                self.assertEqual(moved, (-off[0], -off[1]), rows)
                self.assertLess(float(np.max(np.linalg.norm(corners - right, axis=1))), 0.5)

    def test_a_grid_a_square_off_any_way_is_named_right_and_a_right_one_kept(self):
        self.check()

    def test_through_a_wide_lens(self):
        self.check(d=self.WIDE)

    def test_with_the_fingers_over_the_near_row(self):
        self.check(fingers=True)

    def test_the_real_shots_of_20_35_are_moved_and_those_of_15_39_kept(self):
        import wrist_camera as wc  # noqa: PLC0415
        import camera_host  # noqa: PLC0415
        shots = {'board-2026-12-21_203553': (0, 1), 'board-2026-12-21_153951': (0, 0)}
        here = [f for f in shots if (cm.OUT / f / 'shot-0.png').exists()]
        if not here:
            self.skipTest('the real shots are not in this checkout')
        _, k, d = wc.load_lens()
        for folder in here:
            image = cv2.imread(str(cm.OUT / folder / 'shot-0.png'))
            found = camera_host.find_corners(image, cb.PATTERN).reshape(-1, 2)
            _, moved, rows = cm.grid_named_right(image, found, k, d)
            self.assertEqual(moved, shots[folder], (folder, rows))

class BallTops(unittest.TestCase):

    def test_a_pawn_held_by_its_head_is_held_at_the_head_s_middle_not_below_it(self):
        # The user's pawn (datasets/calibration/chess-pieces.yaml): measured to be held at its neck,
        # 10 mm up, which the fingertips cannot reach over its 10 mm base.
        raw = {'pieces': {'pawn': {'height_mm': 25, 'base_mm': 15, 'base_height_mm': 10, 'body_mm': 10,
                                   'grip_height_mm': 10, 'grip_width_mm': 7},
                          'rook': {'height_mm': 25, 'base_mm': 15, 'base_height_mm': 10, 'body_mm': 11.5,
                                   'grip_height_mm': 10, 'grip_width_mm': 11}}}
        held = cm.grip_pieces(raw)['pieces']
        self.assertEqual(held['pawn']['grip_height_mm'], 20.0, 'the head\'s middle, 25 - 10 / 2')
        self.assertEqual(held['pawn']['grip_width_mm'], 10)
        self.assertEqual(held['rook']['grip_height_mm'], 18.0, 'no ball on top: as low as the fingertips go')
        # The fingertips still clear of the base.
        z = cm.grip_offset(held['pawn'], False)[2]
        tips = held['pawn']['grip_height_mm'] / 1000 - (cm.TIP_Z - z)
        self.assertGreaterEqual(tips, cm.tip_floor(held['pawn']) - 1e-6)


class PawnSeen(unittest.TestCase):
    """A pawn found by itself in a picture from close over it (board_find.find_pawn)."""

    def setUp(self):
        self.corner0 = corner0_at(np.array((0.25, 0.02, 0.025)), 7)
        self.truth = cb.orient(self.corner0, 'near', (0.04, 0.0))
        self.sizes = cb.piece_sizes(pieces(), 'p')

    def look(self, square, off=None, light=1.0):
        """The camera, its picture, and where the pawn stands: `off` (mm, toward h and 8) the square's middle."""
        middle = self.truth.centre_of(square)
        camera, at = look_at(np.array((middle[0] - 0.05, middle[1], 0.16)), middle), None
        if off is not None:
            at = middle + (off[0] * self.truth.file_axis + off[1] * self.truth.rank_axis) / 1000
        image = draw_board(camera, self.corner0, self.truth,
                           pawns=[] if at is None else [(at, self.sizes, (55, 60, 75))])
        return camera, np.clip(image * light, 0, 255).astype(np.uint8), at

    def find(self, square, camera, image):
        return bf.find_pawn(image, self.truth, square, self.sizes, True, camera, K, D)

    def test_a_dark_pawn_is_found_where_it_stands_on_a_dark_square_too_and_none_on_an_empty_one(self):
        for square in ('d4', 'e4'):
            for light in (1.0, 0.25):
                camera, image, at = self.look(square, (5, -4), light)
                found = self.find(square, camera, image)
                self.assertLess(np.linalg.norm((found['centre'] - at)[:2]) * 1000, 0.6)
                self.assertNotIn('outline', found, 'sure of it by itself')
                camera, image, _ = self.look(square, light=light)
                with self.assertRaisesRegex(bf.NotFound, 'looks enough like it'):
                    self.find(square, camera, image)

    def test_not_sure_of_a_pawn_it_counts_only_where_its_whole_outline_is_seen_too(self):
        # 2026-12-23 20:23: on f6, dark on dark in the gripper's shadow, the right place was not believed.
        camera, image, at = self.look('d4', (5, -4))
        there = (at - self.truth.centre_of('d4'))[:2]
        with mock.patch.object(bf, 'PAWN_SURE', 2.0):
            found = self.find('d4', camera, image)
            self.assertLess(np.linalg.norm((found['centre'] - at)[:2]) * 1000, 0.6)
            self.assertGreaterEqual(found['outline'], bf.OUTLINE_MIN)
            for place, share in ((there + (0.008, 0.0), 0.95), (there, bf.OUTLINE_MIN - 0.05)):
                with mock.patch.object(bf, '_by_outline', lambda *_: (place, share)), \
                        self.assertRaisesRegex(bf.NotFound, 'of its outline'):
                    self.find('d4', camera, image)
            camera, image, _ = self.look('d4')
            with self.assertRaises(bf.NotFound):
                self.find('d4', camera, image)


class FakeMove(unittest.TestCase):

    def test_e2e4_from_the_folded_rest_to_the_upright_one_the_pawn_let_go_over_e4(self):
        rig = FakeRig(self)
        arm, board = rig.arm, cm.board_at(BOARD_AT)
        sizes = pieces()['pieces']['pawn']
        held = rig.arm.jaws.angle_for(sizes['grip_width_mm'] / 1000, cm.grip_offset(sizes, True)[2])
        held_count = int(round(sb.count_of(arm.cal['gripper'], held)))
        let_go = []

        def close(_prompt):
            fa.STOPS[6] = (held_count, None)      # the pawn between the jaws
            return ''

        def put_down(_prompt):
            let_go.append(True)
            return ''
        rig.answers = [('Type go', 'go'), ('Close the jaw', close), ('Put it down', put_down)]
        q0 = cm.check_start(arm)
        plan = cm.plan_move(arm, board, pieces(), cb.parse_fen(cb.START), 'e2e4', q0)
        seen = {}
        opened_at = []
        move = arm.move

        def watch(target, *a, **kw):
            out = move(target, *a, **kw)
            if let_go and 'gripper' in target and target['gripper'] > held + 0.05 and not opened_at:
                opened_at.append(arm.positions())
            return out
        with mock.patch.object(arm, 'move', watch):
            cm.run_move(arm, plan, types.SimpleNamespace(step=True), seen)
        self.assertIn('back_at_rest', seen)
        self.assertEqual(seen['steps'][0]['placed'], True)
        self.assertAlmostEqual(seen['steps'][0]['jaw_closed_deg'], math.degrees(held), delta=1.0)
        # Held lightly: the goal just past the pawn, not fully closed (2026-12-21's overload).
        hold = seen['steps'][0]['jaw_hold']
        self.assertLessEqual(hold['load'], cm.HOLD_LOAD_WARN)
        self.assertLessEqual(hold['squeeze_deg'], math.degrees(cm.SQUEEZE))
        # Where the pawn was let go: the fixed jaw's grip point, as the servos read it.
        q = opened_at[0]
        pose = arm.pose(q)
        piece = pose[:3, 3] + pose[:3, :3] @ np.array(cm.grip_offset(sizes, True))
        off = math.hypot(*board.offset_mm('e4', piece))
        self.assertLess(off, 6.0, f'let go {off:.1f} mm from e4\'s centre (the fake\'s sag)')
        self.assertFalse(plan['parked'])
        back = arm.positions()
        for n, v in cm.PARK.items():
            self.assertAlmostEqual(back[n], v, delta=0.1, msg=n)
        self.assertTrue(cm.at_park(back))
        self.assertTrue(arm.armed, 'still holding: limp it would fall')

    def test_a_fold_bent_past_what_a_servo_is_set_to_comes_back_inside_it_and_goes(self):
        # 2026-12-23: seven moves refused, "wrist_flex would go to count 3175 (then 3211), outside the
        # 881..3162 its servo is set to". A hand folds the arm harder than its motors do.
        for count, past in ((3175, 1.3), (3211, 4.5)):
            rig = FakeRig(self, positions={**REST_COUNTS, 4: count})
            rig.answers = [('Type go', 'go')]
            arm, board = rig.arm, cm.board_at(BOARD_AT)
            q0 = cm.check_start(arm)
            plan = cm.plan_start(arm, board, pieces(), {}, q0)
            self.assertIn(f'wrist_flex is {past} deg past where its motor goes', '\n'.join(rig.said))
            cm.run_move(arm, dict(plan, steps=[], position={}), types.SimpleNamespace(step=False), {})
            self.assertTrue(cm.at_park(arm.positions()), 'up at the upright rest')
        # One further off than a fold gets is something else: refused as before.
        rig = FakeRig(self, positions={**REST_COUNTS, 4: 3300})
        with self.assertRaisesRegex(cm.PlanError, 'wrist_flex would go to count 3300'):
            cm.plan_start(rig.arm, cm.board_at(BOARD_AT), pieces(), {}, cm.check_start(rig.arm))

    def test_a_missed_grip_goes_up_to_the_upright_rest_and_says_so(self):
        rig = FakeRig(self)
        rig.answers = [('Type go', 'go')]
        q0 = cm.check_start(rig.arm)
        plan = cm.plan_move(rig.arm, cm.board_at(BOARD_AT), pieces(), cb.parse_fen(cb.START), 'e2e4', q0)
        with self.assertRaisesRegex(RuntimeError, 'nothing in the jaw'):
            cm.run_move(rig.arm, plan, types.SimpleNamespace(step=False), {})
        self.assertTrue(cm.at_park(rig.arm.positions()), 'back up at the upright rest')

    def test_from_the_upright_rest_straight_over_the_board_and_back(self):
        rig = FakeRig(self)
        arm, board = rig.arm, cm.board_at(BOARD_AT)
        for n, v in cm.PARK.items():
            rig.fake.servos[arm.cal[n]['id']].pos = float(sb.count_of(arm.cal[n], v))
        rig.answers = [('Type go', 'go')]
        sizes = pieces()['pieces']['pawn']
        held = arm.jaws.angle_for(sizes['grip_width_mm'] / 1000, cm.grip_offset(sizes, True)[2])
        fa.STOPS[6] = (int(round(sb.count_of(arm.cal['gripper'], held))), None)  # the pawn in the jaws
        q0 = cm.check_start(arm)
        self.assertTrue(cm.at_park(q0))
        plan = cm.plan_move(arm, board, pieces(), cb.parse_fen(cb.START), 'e2e4', q0)
        self.assertTrue(plan['parked'])
        labels = []
        move = arm.move

        def watch(target, *a, **kw):
            labels.append(kw.get('label'))
            return move(target, *a, **kw)
        with mock.patch.object(arm, 'move', watch):
            cm.run_move(arm, plan, types.SimpleNamespace(step=False), {})
        self.assertNotIn('up and back, out of the fold', labels)
        self.assertEqual(labels[-1], 'to the upright rest')
        self.assertTrue(cm.at_park(arm.positions()))

    def test_a_fold_facing_the_board_turns_aside_before_it_rises(self):
        rig = FakeRig(self)
        arm = rig.arm
        rig.fake.servos[arm.cal['shoulder_pan']['id']].pos = float(sb.count_of(arm.cal['shoulder_pan'], 0.0))
        rig.answers = [('Type go', 'go')]
        q0 = cm.check_start(arm)
        plan = cm.plan_move(arm, cm.board_at(BOARD_AT), pieces(), cb.parse_fen('8/8/8/8/8/8/4P3/8 w - - 0 1'),
                            'e2e4', q0)
        labels = []
        move = arm.move

        def watch(target, *a, **kw):
            labels.append(kw.get('label'))
            return move(target, *a, **kw)
        sizes = pieces()['pieces']['pawn']
        held = arm.jaws.angle_for(sizes['grip_width_mm'] / 1000, cm.grip_offset(sizes, True)[2])
        fa.STOPS[6] = (int(round(sb.count_of(arm.cal['gripper'], held))), None)
        with mock.patch.object(arm, 'move', watch):
            cm.run_move(arm, plan, types.SimpleNamespace(step=False), {})
        self.assertEqual(labels[:2], ['turn aside, still folded', 'up and back, out of the fold'])
        self.assertTrue(cm.at_park(arm.positions()))

    def test_rest_lets_the_arm_down_into_a_hand(self):
        rig = FakeRig(self)
        for n, v in cm.PARK.items():
            rig.fake.servos[rig.arm.cal[n]['id']].pos = float(sb.count_of(rig.arm.cal[n], v))
        asked = []
        rig.answers = [('release torque', lambda prompt: asked.append(prompt) or '')]
        self.assertEqual(cm.cmd_rest(types.SimpleNamespace(port='/dev/cu.usbmodemTEST')), 0)
        self.assertEqual(len(asked), 1, 'asked once, to hold the arm up first')
        self.assertTrue(any('fold it down by hand' in s for s in rig.said))

    def test_a_fold_with_the_jaw_twisted_is_still_the_fold(self):
        q = dict(cm.REST, shoulder_pan=1.18, gripper=0.0)
        self.assertTrue(cm.at_rest(dict(q, wrist_roll=q['wrist_roll'] + 0.52)))   # 2026-12-21: 30 deg
        self.assertFalse(cm.at_rest(dict(q, elbow_flex=1.18)))

    def test_an_arm_left_part_folded_is_planned_from_where_it_is(self):
        # 2026-12-21: the elbow at 71 deg, the wrist at its stop, the camera mount on the arm.
        away = dict(REST_COUNTS)
        away[3] -= 220
        rig = FakeRig(self, away)
        q0 = cm.check_start(rig.arm)
        self.assertFalse(cm.at_rest(q0))
        self.assertTrue(any('every leg is checked from where it is' in s for s in rig.said))
        plan = cm.plan_move(rig.arm, cm.board_at(BOARD_AT), pieces(), cb.parse_fen('8/8/8/8/8/8/4P3/8 w - - 0 1'),
                            'e2e4', q0)
        self.assertEqual(plan['start']['elbow_flex'], q0['elbow_flex'])
        self.assertIn('Fold it by hand', cm.fold_advice(rig.arm, q0))
        self.assertEqual(cm.fold_advice(rig.arm, dict(cm.REST, shoulder_pan=1.2, gripper=0.0)), '')

class FakeCamera:
    """
    The wrist camera over a drawn board: wherever the fake arm's joints put it, the real lens;
    `error` (4 x 4, base frame, or a function of the joints giving one) is how far the arm
    really is from where its joints say. `pawns`: Pawns, or None.
    """

    def __init__(self, rig, board, error=None, pawns=None):
        self.rig, self.board, self.pawns = rig, board, pawns
        self.error = error
        self.last = (None, None)      # the picture last drawn, and of what: the arm still, it is the same again
        self.warm = wc.Arm(wc.load_profile())
        self.model, self.k, self.d = wc.load_lens()
        self.cam = cm.camera_on_link(self.warm)      # the camera where the mover has it

    def error_at(self, q):
        if self.error is None:
            return np.eye(4)
        return self.error(q) if callable(self.error) else self.error

    def read(self):
        q = self.rig.arm.positions()
        camera = self.error_at(q) @ self.warm.link_pose(q) @ self.cam
        pawns = [] if self.pawns is None else self.pawns.seen()
        of = (camera.tobytes(), [(tuple(m), bgr, np.array(turned).tobytes()) for m, _, bgr, *turned in pawns])
        if self.last[0] != of:
            self.last = of, draw_board(camera, board_frame(self.board), self.board, k=self.k, d=self.d,
                                       size=(self.model.width, self.model.height), pawns=pawns)
        return True, self.last[1].copy()

    def release(self):
        pass


def error_now(error, q):
    """The arm's error (4 x 4, base frame) at the joints q: none, one, or a function of the joints."""
    return np.eye(4) if error is None else error(q) if callable(error) else error


class Pawns:
    """
    Pawns (or others, all of one `kind`) standing on the drawn board, in a LookFirst test: the pretend
    camera sees them whole, and the pretend jaw holds one only where the real one does, the arm's error
    and all: its head (another's body) no further than HOLDS along the fingers from where it is held
    best, and between the jaws. Closed on nothing, the jaw goes all the way; a head it only caught the
    side of is pushed on, `push` mm. One it holds is let go under the jaw and not seen there; with `hangs`
    (mm), as the real ones: it turns with the hand from where it stood, that far along the fingers from where
    it was gripped, is seen so, and lands where its foot is.
    """
    HOLDS = 0.0036               # m: held -1.2 to +3.5 mm along the fingers in the real ones, missed at -3.9, +4.8
    COLOUR = {True: (32, 40, 78), False: (92, 138, 196)}      # BGR: a dark one, a light one

    def __init__(self, test, dark=(), kind='pawn', hangs=None, **at):
        self.test, self.sizes, self.hangs = test, pieces()['pieces'][kind], hangs
        # Where the jaws hold one, and how far along the fingers best: a pawn by the ball on its top.
        up = self.sizes['height_mm'] - self.sizes['body_mm'] / 2 if kind == 'pawn' else self.sizes['grip_height_mm']
        self.up, self.along = np.array([0.0, 0.0, up / 1000]), cm.GRIP_ALONG if kind == 'pawn' else 0.0
        self.men = [{'middle': test.middle_of(square, *off), 'dark': square in dark, 'held': False, 'down': False}
                    for square, off in at.items()]
        self.closed = []         # each time the jaw closed: how far the nearest one was, mm along the fingers, and
        #                          across them, from midway between the open jaws
        self.push, self.falls = 5.0, False
        self.refuse = 0          # so many times the jaw closes and holds nothing, wherever the pawn is
        self.lose = []           # 'lift' or 'carry': where the jaw loses what it holds, one a grip
        arm = test.rig.arm
        held = arm.jaws.angle_for(self.sizes['grip_width_mm'] / 1000, cm.grip_offset(self.sizes, True)[2])
        self.stop, self.moves = (int(round(sb.count_of(arm.cal['gripper'], held))), None), 0
        self.width = arm.to_rad(arm.gripper, self.stop[0])                        # the jaw's angle, one in it
        fa.STOPS.pop(6, None)
        moved = cm.ChessArm.move

        def move(arm, target, *a, **kw):
            jaw = target.get(arm.gripper)
            if jaw is not None and jaw < arm.goal[arm.gripper] - 1e-6 and self.held() is None:
                self.close(arm)
            elif jaw is None and self.held() is not None:
                self.moves += 1
                if self.lose and self.lose[0] == ('lift' if self.moves == 1 else 'carry'):
                    self.lost(self.lose.pop(0))
            opened = jaw is not None and jaw > self.width + 0.02
            out = moved(arm, target, *a, **kw)
            if opened and self.held() is not None:
                self.open(arm)
            return out
        patcher = mock.patch.object(cm.ChessArm, 'move', move)
        patcher.start()
        test.addCleanup(patcher.stop)

    def held(self):
        return next((m for m in self.men if m['held']), None)

    def seen(self):
        standing = [(m['middle'], self.sizes, self.COLOUR[m['dark']]) for m in self.men if not (m['held'] or m['down'])]
        man = self.held()
        if man is None or self.hangs is None:
            return standing
        at = self.hanging(self.test.rig.arm)
        return [*standing, (at[:3, 3], self.sizes, self.COLOUR[man['dark']], at[:3, :3])]

    def hanging(self, arm):
        """Where the one in the jaws is now (4 x 4, its foot and which way it is up): turned with the hand."""
        return self.jaw(arm, True)[0] @ self.held()['in_hand']

    def jaw(self, arm, held):
        """The jaw as it really is: its pose, and its grip point."""
        q = arm.positions()
        pose = error_now(self.test.error, q) @ arm.pose(q)
        return pose, pose[:3, 3] + pose[:3, :3] @ np.array(cm.grip_offset(self.sizes, held))

    def close(self, arm):
        pose, grip = self.jaw(arm, False)
        best = None
        for m in self.men:
            off = m['middle'] + self.up - grip
            off[2] = 0.0                         # planned cm.ARM_LOW high, as the real arm, hanging that low, needs
            across, along, _ = pose[:3, :3].T @ off
            if not m['down'] and (best is None or abs(along) < abs(best[1])):
                best = (across, along, m)
        self.moves = 0
        if best is None:
            return
        across, along, m = best
        if np.linalg.norm(m['middle'] + self.up - grip) > 0.02:
            return                               # closed up high, on the way to where it waits
        self.closed.append((round(along * 1000, 1), round(across * 1000, 1)))
        if abs(along - self.along) <= self.HOLDS and abs(across) <= cm.GAP_FIXED and not self.refuse:
            m['held'] = True
            stands = np.eye(4)
            slid = cm.grip_offset(self.sizes, True)[0] - cm.grip_offset(self.sizes, False)[0] - across
            stands[:3, 3] = m['middle'] + pose[:3, 0] * (1, 1, 0) * slid       # by the jaw closing, onto the fixed one
            m['in_hand'] = np.linalg.inv(pose) @ stands
            m['in_hand'][1, 3] += (self.hangs or 0.0) / 1000
            fa.STOPS[6] = self.stop
            return
        self.refuse = max(0, self.refuse - 1)
        if abs(along) < 0.010 and abs(across) <= 0.009:
            m['down'] = self.falls
            m['middle'] = m['middle'] + pose[:3, 1] * (1, 1, 0) * math.copysign(self.push / 1000, along)

    def lost(self, where):
        m = self.held()
        m['held'], m['down'] = False, where == 'carry'
        fa.STOPS.pop(6, None)

    def open(self, arm):
        """Let go: standing under where the jaw really is."""
        m, (_, grip) = self.held(), self.jaw(arm, True)
        x, y = grip[:2] if self.hangs is None else self.hanging(arm)[:2, 3]
        m['middle'] = np.array([x, y, self.test.truth.centre[2]])
        m['held'] = False
        fa.STOPS.pop(6, None)


def sticking(stuck, short):
    """
    fake_arm.FakeArm._step for joints that stick, as this arm's do (2026-12-23): one standing still moves only
    once it is sent `stuck` deg from where it is, and one moving stops `short` deg before where it is
    sent ({servo: deg} each); WITH_WEIGHT of both the way the arm's own weight pulls it (WEIGHT).
    """
    going = {}

    def step(self, h):
        alpha, deg = 1 - math.exp(-h / self.TAU), math.radians(1) / fa.RAD_PER_COUNT
        for s in self.servos.values():
            if not s.torque:
                s.speed = s.load = 0.0
                continue
            off = s.goal() + WEIGHT.get(s.sid, 0) * 16 / (s.table[fa.REG_P] or 1) - s.pos
            share = (WITH_WEIGHT if off * WEIGHT.get(s.sid, 0) > 0 else 1.0) * deg
            before = short.get(s.sid, 0) * share
            if going.get(s.sid):
                going[s.sid] = abs(off) > before + 0.5
            else:
                going[s.sid] = abs(off) > stuck.get(s.sid, 0) * share
            on = off - math.copysign(before, off) if going[s.sid] else 0.0
            low, high = fa.STOPS.get(s.sid, (None, None))
            new = s.pos + max(-self.VMAX * h, min(self.VMAX * h, on * alpha))
            if low is not None and new < low:
                new = max(low, min(s.pos, new)) if s.pos >= low else s.pos
            if high is not None and new > high:
                new = min(high, max(s.pos, new)) if s.pos <= high else s.pos
            s.speed, s.pos = (new - s.pos) / h, new
            limit = s.word(fa.REG_TORQUE_LIMIT)
            s.load = max(-limit, min(limit, self.LOAD_PER_COUNT * (s.goal() - s.pos)))
    return step


#: Servo: deg. The shoulder lift lagged 1.0, 1.5, 2.0, 2.5, 3.5 deg behind goals sent on and on before it moved
#: (2026-12-23). Over the 48 tries of that evening the worst joint ended 2.5 deg short of a move up (nearly always
#: the elbow), at most 3.1, and 0.8 of one down, at most 2.4 (the lift).
STUCK, SHORT = {1: 1.5, 2: 3.0, 3: 2.6, 4: 1.2, 5: 1.0}, {1: 0.6, 2: 2.0, 3: 2.0, 4: 0.5, 5: 0.7}
WEIGHT, WITH_WEIGHT = {2: 12, 3: 10}, 0.35     # counts the arm, reaching out over the board, pulls each joint by


class AimLearned(unittest.TestCase):
    """The arm's aim, learned from where its camera's looks found it needs its grip."""

    AXIS = np.array([0.0388, 0.0])

    def sample(self, at, pinch=None, hover=None, which='place', board='a.yaml', landed=None):
        return {'which': which, 'at': np.asarray(at, float), 'board': board,
                'pinch': None if pinch is None else np.asarray(pinch, float) / 1000,
                'hover': None if hover is None else np.asarray(hover, float) / 1000,
                'landed': None if landed is None else np.asarray(landed, float) / 1000}

    def test_the_same_square_again_is_aimed_by_what_its_looks_found(self):
        at = self.AXIS + (0.200, -0.070)
        aim = cm.Aim([self.sample(at, (3, -12), (6, -6)) for _ in range(3)], self.AXIS, 'a.yaml')
        guess = aim.guess('place', at)
        weight = sum(0.5 ** (n / cm.AIM_HALF) for n in range(3))
        np.testing.assert_allclose(guess['shift'][:2] * 1000, np.array([3, -12]) * weight / (weight + cm.AIM_PRIOR),
                                   atol=0.05)
        # The look over it expects the hover to see 6.7 mm less than the pinch needs, as the looks
        # that saw both found (shrunk by as much: the hover's own shift is not made up).
        np.testing.assert_allclose(guess['expect'][:2] * 1000, np.array([-3, -6]) * weight / (weight + cm.AIM_PRIOR),
                                   atol=0.05)
        self.assertIsNone(guess['down_expect'])                         # no landing measured there
        self.assertEqual(guess['looks'], 3)
        self.assertIsNone(aim.guess('pick', at))                       # no pick seen there

    def test_one_look_that_saw_the_hover_and_the_pinch_the_same_expects_no_difference(self):
        at = self.AXIS + (0.200, 0.0)
        guess = cm.Aim([self.sample(at, (0, -8), (0, -8))], self.AXIS).guess('place', at)
        self.assertLess(float(np.linalg.norm(guess['expect'])), 1e-9)

    def test_where_the_pieces_landed_moves_where_the_jaw_lets_go_and_the_look_down_expects_it(self):
        # Down there the camera saw the square's middle 10 mm aside of the plan, both times; the
        # pieces landed 2 mm off it each time, the way 12 mm aside would have put them centred.
        at = self.AXIS + (0.200, 0.0)
        samples = [self.sample(at, (0, -10), (0, -10), landed=(2, -12)) for _ in range(2)]
        weight = 1 + 0.5 ** (1 / cm.AIM_HALF)
        guess = cm.Aim(samples, self.AXIS).guess('place', at)
        np.testing.assert_allclose(guess['shift'][:2] * 1000, np.array([2, -12]) * weight / (weight + cm.AIM_PRIOR),
                                   atol=0.01)
        landed = np.array([2, -2]) * weight / (weight + cm.LANDED_PRIOR)          # learned more slowly
        np.testing.assert_allclose(guess['down_expect'][:2] * 1000, landed, atol=0.01)
        np.testing.assert_allclose(guess['expect'][:2] * 1000, landed, atol=0.01)   # the hover saw what the pinch did
        self.assertEqual(guess['landings'], 2)
        # --no-landings: the wrist camera's looks alone, as before.
        alone = cm.Aim(samples, self.AXIS, landings=False).guess('place', at)
        np.testing.assert_allclose(alone['shift'][:2] * 1000, np.array([0, -10]) * weight / (weight + cm.AIM_PRIOR),
                                   atol=0.01)
        self.assertIsNone(alone['down_expect'])
        self.assertEqual(alone['landings'], 0)
        # Picks have no landing: never aimed by one.
        self.assertIsNone(cm.Aim([dict(s, which='pick') for s in samples], self.AXIS).guess('pick', at)['down_expect'])

    def test_a_landing_without_a_look_down_aims_the_place_but_says_nothing_of_the_look_down(self):
        # 23:00: the look down at b5 saw no corners, the laptop camera saw where the pawn landed.
        at = self.AXIS + (0.200, 0.0)
        guess = cm.Aim([self.sample(at, None, (0, -9), landed=(1, -14))], self.AXIS).guess('place', at)
        np.testing.assert_allclose(guess['shift'][:2] * 1000, np.array([1, -14]) / (1 + cm.AIM_PRIOR), atol=0.01)
        self.assertIsNone(guess['down_expect'])

    def test_a_landing_is_where_the_looks_after_found_it_its_wrong_looks_left_out(self):
        trial = {'landed': [
            {'square': 'b5', 'offset_mm': {'files': 1.2, 'ranks': 54.1}, 'not_the_landing': 'the pawn put back'},
            {'square': 'b5', 'offset_mm': {'files': -7.0, 'ranks': -1.0}, 'remeasured': {'offset_mm': {'files': -0.9,
                                                                                                    'ranks': -2.0}}},
            {'square': 'b5', 'offset_mm': {'files': -1.7, 'ranks': 1.4}},
            {'square': 'b5', 'offset_mm': {'files': 55.6, 'ranks': 49.5}},       # another piece
            {'square': 'e4', 'offset_mm': {'files': 3.0, 'ranks': 0.0}}]}
        np.testing.assert_allclose(cm.landed_offset(trial, 'b5'), (-1.3, -0.3), atol=1e-9)
        self.assertIsNone(cm.landed_offset(trial, 'c5'))

    def places(self, **step):
        """The one place learned from a trial of a7a6 on a board facing the arm, its step as given."""
        folder = pathlib.Path(tempfile.mkdtemp(prefix='test_chess_landed_'))
        self.addCleanup(shutil.rmtree, folder, True)
        board = cb.Board((0.25, 0, 0.03), (0, -1, 0), (1, 0, 0), (0, 0, 1))
        (folder / 'board.yaml').write_text(yaml.safe_dump({'board': board.as_record()}))
        (folder / 'chess-2026-12-31_200000.yaml').write_text(yaml.safe_dump({
            'board': 'board.yaml', 'outcome': 'done',
            'landed': [{'square': 'a6', 'offset_mm': {'files': -5.0, 'ranks': 2.0}}],
            'steps': [{'from': 'a7', 'to': 'a6', 'placed': True, **step}]}))
        with mock.patch.object(cb, 'RECORDS', folder):
            return [s for s in cm.aim_samples(folder) if s['which'] == 'place']

    def test_a_landing_teaches_where_a_piece_hanging_straight_would_have_needed_the_grip(self):
        # Let go (1, -8) aside of the plan, its foot seen (-2, 4) from under the jaws, and it stood 5 mm toward a
        # (+y here) and 2 toward 8 (+x). Hanging straight it would have stood (-2, 4) less far: (4, 1) off.
        aim = {'at_mm': [300.0, 80.0], 'shift_mm': [1.0, -8.0], 'pinch_mm': [0.5, -7.0]}
        (place,) = self.places(aim={'place': {**aim, 'hang_mm': [-2.0, 4.0]}})
        np.testing.assert_allclose(place['landed'] * 1000, (1 - 2 - 2, -8 + 4 - 5), atol=1e-6)
        self.assertFalse(place['by_hand'])
        # Nobody saw how it hung: it says nothing of the arm.
        (place,) = self.places(aim={'place': aim})
        self.assertIsNone(place['landed'])
        np.testing.assert_allclose(place['pinch'] * 1000, (0.5, -7.0))

    def test_where_a_hand_put_it_down_is_learned_less_how_it_hung(self):
        aim = {'at_mm': [300.0, 80.0], 'shift_mm': [1.0, -8.0], 'pinch_mm': [0.5, -7.0]}
        for hang, learned in ((None, (1.0, -8.0)), ([-2.0, 4.0], (-1.0, -4.0))):
            kept = aim if hang is None else {**aim, 'hang_mm': hang}
            with mock.patch.object(cm, 'landed_offset', return_value=None):
                (place,) = self.places(aim={'place': kept}, by_hand={'place': {'moves': [['h', 2.0]]}})
            self.assertTrue(place['by_hand'])
            np.testing.assert_allclose(place['landed'] * 1000, learned, atol=1e-6, err_msg=str(hang))

    def test_the_real_landings_of_before_it_saw_how_a_piece_hung_teach_nothing(self):
        record = 'chess-board-2026-12-21_213657.yaml'
        trials = [cm.TRIALS / f'chess-2026-12-21_{t}.yaml' for t in ('215721', '230011')]
        if not (cb.RECORDS / record).exists() or not all(t.exists() for t in trials):
            self.skipTest('the real trials of 21:57 and 23:00 are not in this checkout')
        places = {s['trial']: s for s in cm.aim_samples() if s['which'] == 'place'}
        self.assertEqual([places[t.stem]['landed'] for t in trials], [None, None])
        self.assertIsNone(places['chess-2026-12-21_230011']['pinch'])         # the look down saw no corners
        self.assertIsNotNone(places['chess-2026-12-21_230011']['hover'], 'its looks teach all the same')

    def test_a_shift_across_the_reach_turns_with_the_arm_round_its_pan_axis(self):
        aim = cm.Aim([self.sample(self.AXIS + (0.200, 0.0), (0, -10))], self.AXIS)
        turn = math.radians(15)
        at = self.AXIS + 0.200 * np.array([math.cos(turn), math.sin(turn)])
        shift = aim.guess('place', at)['shift'][:2]
        out = np.array([math.cos(turn), math.sin(turn)])
        self.assertAlmostEqual(float(shift @ out), 0.0, places=6)        # still across the reach, turned
        w = math.exp(-0.5 * (0.200 * turn / cm.AIM_SIGMA_ARC) ** 2)
        self.assertAlmostEqual(float(shift @ np.array([-out[1], out[0]])) * 1000, -10 * w / (w + cm.AIM_PRIOR),
                               places=3)

    def test_far_from_any_look_it_is_not_aimed_and_a_wild_look_is_held_to_the_most(self):
        aim = cm.Aim([self.sample(self.AXIS + (0.200, 0.0), (0, -40))], self.AXIS)
        self.assertIsNone(aim.guess('place', self.AXIS + (0.320, 0.0)))
        self.assertAlmostEqual(float(np.linalg.norm(aim.guess('place', self.AXIS + (0.200, 0.0))['shift'])),
                               cm.AIM_MAX, places=9)

    def test_looks_on_another_board_measure_count_less(self):
        at = self.AXIS + (0.200, -0.070)
        samples = [self.sample(at, (0, -10), board='a.yaml'), self.sample(at, (0, -4), board='b.yaml')]
        on_a = cm.Aim(samples, self.AXIS, 'a.yaml').guess('place', at)['shift'][1] * 1000
        on_b = cm.Aim(samples, self.AXIS, 'b.yaml').guess('place', at)['shift'][1] * 1000
        self.assertLess(on_a, -7.5)
        self.assertGreater(on_b, -6.5)

    def test_the_looks_kept_before_aim_are_read_as_the_shifts_they_found(self):
        board = cb.Board((0.25, 0, 0.03), (1, 0, 0), (0, 1, 0), (0, 0, 1))
        step = {'near_place': {'tries': [{'jaw_off_mm': [5.6, 6.4]}, {'jaw_off_mm': [3.4, -2.4]}]},
                'down_place': {'tries': [{'jaw_off_mm': [5.6, -1.3], 'nudge_mm': [4.7]}, {'jaw_off_mm': [0.5, 0.1]}]},
                'near_pick': {'piece': {'found': True, 'jaw_off_mm': [9.7, 1.3], 'moved_mm': 9.8}},
                'down_pick': {'piece': {'found': True, 'jaw_off_mm': [1.0, 1.5]}}}
        hover, pinch = cm.looks_needed(step, 'place', board)
        np.testing.assert_allclose(hover * 1000, (-5.6, -6.4), atol=1e-9)    # the first look over it
        np.testing.assert_allclose(pinch * 1000, (-11.2, -5.1), atol=1e-9)   # moved for it, then the first down
        hover, pinch = cm.looks_needed(step, 'pick', board)
        np.testing.assert_allclose(hover * 1000, (-9.7, -1.3), atol=1e-9)
        np.testing.assert_allclose(pinch * 1000, (-10.7, -2.8), atol=1e-9)

    def test_looks_judged_again_are_learned_in_place_of_what_the_trials_say(self):
        # 2026-12-27 19:19: over e7 the board's corners were mistaken, and down there the jaw's place was.
        folder = pathlib.Path(tempfile.mkdtemp(prefix='test_chess_again_'))
        self.addCleanup(shutil.rmtree, folder, True)
        aim = {'pick': {'at_mm': [190.4, 24.1], 'shift_mm': [3.0, -8.2],
                        'hover_mm': [1.4, -13.2], 'pinch_mm': [-5.7, 8.7]},
               'place': {'at_mm': [190.9, 49.5], 'shift_mm': [4.2, -6.4],
                         'hover_mm': [2.1, -8.1], 'pinch_mm': [2.1, -5.2]}}
        (folder / 'chess-2026-12-27_191935.yaml').write_text(yaml.safe_dump(
            {'outcome': 'done', 'steps': [{'from': 'e7', 'to': 'f7', 'aim': aim}]}))

        def read():
            return {s['which']: s for s in cm.aim_samples(folder)}
        np.testing.assert_allclose(read()['pick']['pinch'] * 1000, (-5.7, 8.7))
        (folder / cm.LOOKS_AGAIN).write_text(yaml.safe_dump({'looks': {'chess-2026-12-27_191935': {0: {
            'pick': {'hover_mm': [2.7, -6.6], 'pinch_mm': [2.2, -6.0]}, 'place': {'pinch_mm': None}}}}}))
        again = read()
        np.testing.assert_allclose(again['pick']['hover'] * 1000, (2.7, -6.6))
        np.testing.assert_allclose(again['pick']['pinch'] * 1000, (2.2, -6.0))
        self.assertIsNone(again['place']['pinch'], 'the board not found in its picture now: left out')
        np.testing.assert_allclose(again['place']['hover'] * 1000, (2.1, -8.1), err_msg='not judged again: its own')

    def test_down_at_b5_at_23_00_the_board_is_found_where_the_aim_put_it(self):
        # The first aimed b7b5: down at b5 the camera found none of the board's corners and let go
        # unchecked: looked for up to 21 mm away, a board 20 mm off fit the squares' shades a little better.
        trial_path = cm.TRIALS / 'chess-2026-12-21_230011.yaml'
        folder = cm.OUT / 'look-move-2026-12-21_230013'
        if not trial_path.exists() or not (folder / '0-place-b5-down-raw.png').exists():
            self.skipTest('the 23:00 move\'s trial and pictures are not in this checkout')
        trial = yaml.safe_load(trial_path.read_text())
        measured, _, _ = cm.load_board(cb.RECORDS / trial['board'], cm.load_pieces(), plan=False)
        planned = cm.planning(cm.as_seen(measured, trial['board_seen']['state']))
        aimed = cm.translated(planned, np.array(trial['steps'][0]['aim']['place']['shift_mm'] + [0.0]) / 1000)
        image = cv2.imread(str(folder / '0-place-b5-down-raw.png'))
        q = yaml.safe_load((folder / '0-place-b5-down-raw.yaml').read_text())['joints_rad']

        class Eye(cm.WristCamera):
            def pictures(self, arm, count=cm.LOOK_FRAMES, least=0.0):
                return [(image, q)] * count

        eye, out = Eye(0), pathlib.Path(tempfile.mkdtemp(dir=cm.OUT))
        try:
            looks = [cm.near_look(None, eye, aimed, 'b5', out, 'down', corners_min=cm.NEAR_GRIP_CORNERS, windows=w)
                     for w in ((cm.NEAR_SLIDE_MAX,), (cm.DOWN_SLIDE_MAX, cm.NEAR_SLIDE_MAX))]
        finally:
            shutil.rmtree(out, ignore_errors=True)
        for seen, found, _ in looks:
            self.assertIsNotNone(seen, found)
            self.assertLess(np.linalg.norm(seen.centre_of('b5') - aimed.centre_of('b5')) * 1000, 3.0)

    def test_the_real_looks_of_21_42_and_21_57_aim_the_next_b7b5_so_the_looks_over_it_move_nothing(self):
        record = 'chess-board-2026-12-21_213657.yaml'
        trials = [cm.TRIALS / f'chess-2026-12-21_{t}.yaml' for t in ('214211', '215721')]
        if not (cb.RECORDS / record).exists() or not all(t.exists() for t in trials):
            self.skipTest('the real trials of 21:42 and 21:57 are not in this checkout')
        board = cb.Board.from_record(yaml.safe_load((cb.RECORDS / record).read_text()))
        samples = [s for s in cm.aim_samples() if s['trial'] <= 'chess-2026-12-21_215721']
        aim = cm.Aim(samples, board=record)
        for which, square in (('pick', 'b7'), ('place', 'b5')):
            guess = aim.guess(which, board.centre_of(square)[:2])
            for trial in trials:
                step = yaml.safe_load(trial.read_text())['steps'][0]
                hover, pinch = cm.looks_needed(step, which, board)
                # Down at it, what the pinch needed less the aim: a few mm, not 10 to 12.
                self.assertLess(np.linalg.norm(pinch - guess['shift'][:2]) * 1000, 3.0, (which, trial.name))
                # Over it, what the hover sees beyond what the aim expects: under what moves the grip.
                seen = hover - guess['shift'][:2] + guess['expect'][:2]
                keep = 0.005 if which == 'pick' else cm.NEAR_KEEP_AIMED
                self.assertLess(np.linalg.norm(seen), keep, (which, trial.name))

    def test_at_23_56_the_look_over_b5_moved_the_grip_4_mm_the_wrong_way_for_the_look_down(self):
        # 2026-12-21 23:56, b7b5 aimed: over b5 the look saw the jaw 4.0 mm from where the aim
        # expected it and moved the grip for it; down there the camera then saw it 5.2 mm from
        # where pieces had landed centred. Not moved, 1.9: now under NEAR_KEEP_AIMED it is not.
        path = cm.TRIALS / 'chess-2026-12-21_235648.yaml'
        if not path.exists():
            self.skipTest('the real trial of 23:56 is not in this checkout')
        step = yaml.safe_load(path.read_text())['steps'][0]
        aim = {k: np.array(v) for k, v in step['aim']['place'].items() if k.endswith('_mm')}
        over = step['near_place']['tries'][0]['aim_off_mm']
        self.assertAlmostEqual(over, np.linalg.norm(aim['hover_mm'] + aim['expect_mm'] - aim['aimed_mm']), delta=0.1)
        self.assertLess(over, cm.NEAR_KEEP_AIMED * 1000)
        self.assertGreater(over, cm.NEAR_KEEP * 1000)
        moved = aim['hover_mm'] + aim['expect_mm']
        down = step['down_place']['tries'][0]['aim_off_mm']
        self.assertAlmostEqual(down, np.linalg.norm(aim['pinch_mm'] - moved + aim['down_expect_mm']), delta=0.2)
        stayed = np.linalg.norm(aim['pinch_mm'] - aim['aimed_mm'] + aim['down_expect_mm'])
        self.assertAlmostEqual(stayed, 1.9, delta=0.1)
        self.assertGreater(down, 2.5 * stayed)


class LookClickSquare(unittest.TestCase):
    """The landing look names the square a click is on when it is not the one looked at
    (21:48: b5 empty in the picture, a pawn on b7 clicked: 54 mm, two squares toward 8)."""

    def test_a_click_two_squares_off_is_on_that_square_and_one_near_the_centre_is_not(self):
        board = cm.board_at(BOARD_AT)
        self.assertEqual(ld.square_off_to(board, 'b5', 1.2, 54.1), 'b7')
        self.assertIsNone(ld.square_off_to(board, 'b5', 3.0, -0.6))
        self.assertIsNone(ld.square_off_to(board, 'b5', 12.0, 0.0))     # on the line's near side
        self.assertEqual(ld.square_off_to(board, 'b5', 14.0, 0.0), 'c5')
        self.assertEqual(ld.square_off_to(board, 'b5', 0.0, -26.0), 'b4')
        self.assertEqual(ld.square_off_to(board, 'a1', -26.0, 0.0), 'off the board')

    def test_held_close_the_real_look_of_22_00_is_measured_against_the_corners_in_view(self):
        """Not all of the grid in view: the joints alone said 7.1 mm, the 23 corners in view 2 mm."""
        import wrist_camera as wc  # noqa: PLC0415
        record = cm.ROOT / 'datasets/calibration/chess-board-2026-12-21_213657.yaml'
        shot = cm.OUT / 'look-2026-12-21_220056' / 'shot-0.png'
        if not (record.exists() and shot.exists()):
            self.skipTest('the real look of 22:00 is not in this checkout')
        # The joints as the log gave them, to the degree.
        q = {n: math.radians(v) for n, v in (('shoulder_pan', 18), ('shoulder_lift', -7), ('elbow_flex', -23),
                                             ('wrist_flex', 99), ('wrist_roll', 101), ('gripper', 0))}
        warm = wc.Arm(wc.load_profile())
        model, k, d = wc.load_lens()
        folder = pathlib.Path(tempfile.mkdtemp(dir=cm.OUT))
        trials = pathlib.Path(tempfile.mkdtemp(dir=cm.OUT))   # the look names it from the checkout's root
        try:
            shutil.copy(shot, folder / 'shot-0.png')
            (trials / 'chess-2099-01-01_000000.yaml').write_text(yaml.safe_dump(
                {'outcome': 'done', 'steps': [{'piece': 'pawn', 'from': 'b7', 'to': 'b5'}]}))
            shots = ([{'image': 'shot-0.png', 'q': q, 'corners': None}], model, k, d, warm,
                     cm.camera_on_link(warm), folder)
            args = types.SimpleNamespace(square='b5', piece='pawn', board=str(record), pieces=None,
                                         fen='8/8/8/1p6/8/8/8/8 w - - 0 1', camera='0', port=None,
                                         by_hand=True, no_window=False)
            shown = []

            class CloseUp(ld.CloseUp):
                def __init__(self, *a):
                    super().__init__(*a)
                    shown.append(self)
            with mock.patch.object(cm, 'capture_shots', return_value=shots), \
                    mock.patch.object(ld, 'CloseUp', CloseUp), \
                    mock.patch.object(cm, 'click_point', lambda *_: tuple(shown[0].to((378, 268)))), \
                    mock.patch.object(cm, 'load_seen', return_value=None), \
                    mock.patch.object(cm, 'TRIALS', trials), \
                    mock.patch.object(cm, 'say', lambda *a, **k: None):
                cm.cmd_look(args)
            landed = yaml.safe_load((trials / 'chess-2099-01-01_000000.yaml').read_text())['landed'][-1]
        finally:
            shutil.rmtree(folder, ignore_errors=True)
            shutil.rmtree(trials, ignore_errors=True)
        self.assertIn('the board from', landed['camera_from'])
        self.assertEqual(landed['clicked_px'], [378.0, 268.0])
        self.assertLess(landed['off_centre_mm'], 4.0, landed)

    def test_the_enlarged_picture_and_the_whole_one_agree_on_every_pixel(self):
        image = np.zeros((480, 640, 3), np.uint8)
        for at in ((325, 215), (30, 460)):              # in the middle, and by a corner of the picture
            image[at[1], at[0]] = 255
            shown = ld.CloseUp(image, (at[0] + 7.3, at[1] - 12.8))
            self.assertEqual(shown.image.shape, (600, 600, 3))
            v, u = np.nonzero(shown.image[:, :, 0] > 100)
            np.testing.assert_allclose(shown.to(at), (u.mean(), v.mean()), atol=0.01)
            np.testing.assert_allclose(shown.back(shown.to(at)), at, atol=1e-9)


class OnTheBoard(unittest.TestCase):
    """A move that looks: the fake arm, a drawn board, its own folders."""
    WAIT = 'upright'             # where a move ends unless it says so

    def setUp(self):
        self.rig = FakeRig(self)
        tmp = pathlib.Path(tempfile.mkdtemp(prefix='test_chess_look_'))
        self.addCleanup(shutil.rmtree, tmp, True)
        (tmp / 'calibration').mkdir()
        for target, name, value in ((cm, 'OUT', tmp / 'chess'), (cm, 'SEEN', tmp / 'chess/board-seen.yaml'),
                                    (cm, 'POSITION', tmp / 'chess/position.txt'), (cm, 'TRIALS', tmp / 'trials'),
                                    (cb, 'RECORDS', tmp / 'calibration')):
            patcher = mock.patch.object(target, name, value)
            patcher.start()
            self.addCleanup(patcher.stop)
        (tmp / 'chess').mkdir()
        raw = yaml.safe_load(yaml.safe_dump(PIECES))
        for piece in raw['pieces'].values():
            piece.setdefault('base_height_mm', cb.BASE_HEIGHT_MM)
        self.pieces_path = tmp / 'pieces.yaml'
        self.pieces_path.write_text(yaml.safe_dump(raw))
        # Measured where the look pose sees all of it, its top the test set's board thickness up.
        self.measured = cm.board_at('240,0,0,12')
        self.board_path = tmp / 'calibration/chess-board-test.yaml'
        self.board_path.write_text(yaml.safe_dump({
            'board': self.measured.as_record(), 'white_sits': 'near', 'camera': '0',
            'fit': {'apart_mm': [1.0]}, 'surface_mm': 12.0}))
        reach = tmp / 'calibration/chess-reach-test.yaml'
        reach.write_text(yaml.safe_dump({'board': cm.plain_path(self.board_path), 'refused': []}))
        (tmp / 'calibration/chess-reach-latest.txt').write_text(reach.name + '\n')
        self.truth = self.measured
        self.cameras, self.error, self.pawns = [], None, None

        def camera(number, model):
            self.cameras.append(number)
            return FakeCamera(self.rig, self.truth, self.error, self.pawns)
        patcher = mock.patch.object(cm, 'open_look_camera', camera)
        patcher.start()
        self.addCleanup(patcher.stop)
        sizes = pieces()['pieces']['pawn']
        held = self.rig.arm.jaws.angle_for(sizes['grip_width_mm'] / 1000, cm.grip_offset(sizes, True)[2])
        fa.STOPS[6] = (int(round(sb.count_of(self.rig.arm.cal['gripper'], held))), None)   # the pawn in the jaws
        self.rig.answers = [('Type go', 'go')]

    def move(self, move, fen, code=0, **switches):
        args = types.SimpleNamespace(pieces=str(self.pieces_path), board=str(self.board_path), fen=fen,
                                     move=move, port='/dev/cu.usbmodemTEST', camera=None, no_look=False,
                                     **{'wait': self.WAIT, 'step': False, 'plan_only': False,
                                        'measure': False,        # a few seconds a move here: the tests of it ask for it
                                        **switches})
        self.assertEqual(cm.cmd_move(args), code, '\n'.join(self.rig.said[-8:]))
        return yaml.safe_load(sorted(cm.TRIALS.glob('chess-*.yaml'))[-1].read_text())

    def middle_of(self, square, h_mm=0.0, r8_mm=0.0):
        """A point on the board's top, off `square`'s middle by mm toward h and toward 8."""
        middle = self.truth.centre_of(square) + (h_mm * self.truth.file_axis + r8_mm * self.truth.rank_axis) / 1000
        middle[2] = self.truth.centre[2]
        return middle

    def assertWaiting(self):
        """The arm is over the board, held there, and nobody was asked to let it go."""
        self.assertTrue(cm.at_look(self.rig.arm.positions()), 'up over the board, where it waits')
        self.assertTrue(all(self.rig.arm.torque_state().values()), 'held there')
        self.assertFalse([p for p in self.rig.asked if 'release torque' in p], 'not asked to let it go')
        self.assertTrue(any('waits over the board' in s for s in self.rig.said[-3:]), self.rig.said[-3:])


class LookFromAbove(OnTheBoard):
    """Where a piece landed: the arm goes over it by itself, takes a picture, goes back; its middle is clicked."""
    FEN = '8/8/8/8/4P3/8/8/8 b - - 0 1'

    def setUp(self):
        super().setUp()
        self.trial('000000')
        self.rig.answers = [('Type go', 'go'), ('Click the middle', self.click)]
        self.error, self.shown = np.eye(4), []
        shown = self.shown

        class CloseUp(ld.CloseUp):
            def __init__(self, *a):
                super().__init__(*a)
                shown.append(self)
        patcher = mock.patch.object(ld, 'CloseUp', CloseUp)
        patcher.start()
        self.addCleanup(patcher.stop)

    def trial(self, at, a='e2', b='e4', piece='pawn', outcome='done', before='8/8/8/8/8/8/4P3/8 w - - 0 1'):
        cm.TRIALS.mkdir(parents=True, exist_ok=True)
        path = cm.TRIALS / f'chess-2099-01-01_{at}.yaml'
        path.write_text(yaml.safe_dump({'move': a + b, 'outcome': outcome, 'position_before': before,
                                        'steps': [{'piece': piece, 'from': a, 'to': b, 'placed': outcome == 'done'}]}))
        return path

    def landed(self, at='000000'):
        return yaml.safe_load((cm.TRIALS / f'chess-2099-01-01_{at}.yaml').read_text()).get('landed') or []

    def click(self, prompt):
        """The middle of the first pawn's head where it really is in the picture the question names, by its colour too."""
        path, wide = re.search(r' in (.+\.png), (\d+) px wide', prompt).groups()
        taken = yaml.safe_load((cm.ROOT / path).with_name('above-raw.yaml').read_text())
        u, v = self.head_at(taken['joints_rad'])
        image = cv2.imread(str(cm.ROOT / path)).astype(int)
        pawn = image[:, :, 2] - image[:, :, 0] > 30
        for du, dv in ((0, 0), (0.3, 0), (-0.3, 0), (0, 0.3), (0, -0.3)):
            self.assertTrue(pawn[round(v + dv * int(wide)), round(u + du * int(wide))], 'on its head, and as wide')
        return f'{u:.1f} {v:.1f}'

    def head_at(self, q):
        """The first pawn's head in the enlarged picture taken at joints `q`, px."""
        eye, sizes = FakeCamera(self.rig, self.truth), self.pawns.sizes
        head = self.pawns.men[0]['middle'] + (0.0, 0.0, (sizes['height_mm'] - sizes['body_mm'] / 2) / 1000)
        px, _ = bf.to_pixels([head], self.error @ eye.warm.link_pose(q) @ eye.cam, eye.k, eye.d)
        return self.shown[-1].to(px[0])

    def look(self, square='e4', code=0, **switches):
        args = types.SimpleNamespace(**{**dict(
            square=square, piece=None, fen=self.FEN, pieces=str(self.pieces_path), board=str(self.board_path),
            port='/dev/cu.usbmodemTEST', camera=None, by_hand=False, no_window=True, wait='board'), **switches})
        self.assertEqual(cm.cmd_look(args), code, '\n'.join(self.rig.said[-8:]))

    def test_the_arm_goes_over_the_piece_and_back_and_the_click_says_how_far_off_it_stands(self):
        self.error[:] = self.askew('e4')
        self.pawns = Pawns(self, e4=(3.0, -2.0), d5=(0.0, 0.0))
        self.look()
        self.assertWaiting()
        (entry,) = self.landed()
        self.assertAlmostEqual(entry['offset_mm']['files'], 3.0, delta=0.4)
        self.assertAlmostEqual(entry['offset_mm']['ranks'], -2.0, delta=0.4)
        self.assertIn('straight above', entry['camera_from'])
        self.assertTrue((cm.ROOT / entry['picture']).exists())
        self.assertEqual([p.split()[1] for p in self.rig.asked], ['Type', 'Click'], 'no hand asked for')
        # Measured again from where it waits: beside the first, and nothing else in the trial changed.
        self.look()
        self.assertWaiting()
        self.assertTrue(any('over the board already' in s for s in self.rig.said))
        self.assertEqual(len(self.landed()), 2)

    def askew(self, square):
        """The arm's own error, as the real one's: its camera turned 3.3 deg over `square`, and 7 mm aside."""
        out, at = np.eye(4), self.middle_of(square)
        out[:3, :3] = cv2.Rodrigues(math.radians(3.3) * np.array([0.6, -0.8, 0.0]))[0]
        out[:3, 3] = at - out[:3, :3] @ at + (-0.006, 0.004, 0.002)
        return out

    def test_a_king_s_top_far_over_the_board_is_seen_over_its_foot_all_the_same(self):
        # By the joints' tilt its top would come out 2 mm aside.
        self.trial('000500', 'e5', 'e4', piece='king', before='8/8/8/4k3/8/8/8/8 b - - 0 1')
        self.error[:] = self.askew('e4')
        self.pawns = Pawns(self, e4=(-2.0, 1.0))
        self.pawns.sizes = pieces()['pieces']['king']
        self.look(fen='8/8/8/8/4k3/8/8/8 w - - 0 1')
        (entry,) = self.landed('000500')
        self.assertAlmostEqual(entry['offset_mm']['files'], -2.0, delta=0.4)
        self.assertAlmostEqual(entry['offset_mm']['ranks'], 1.0, delta=0.4)

    def test_every_square_is_seen_from_straight_above_with_corners_to_measure_by(self):
        arm, eye, board = self.rig.arm, cm.WristCamera('0'), cm.planning(self.measured)
        look = cm.look_pose(self.measured, arm.positions())
        for square in ('a1', 'h1', 'a8', 'd8', 'h8', 'd4'):
            q = cm.plan_above(arm, eye, board, pieces(), cb.parse_fen(self.FEN), square, look)['q']
            camera, point = eye.camera_in_base(q), board.centre_of(square)
            self.assertLess(np.linalg.norm((camera[:3, 3] - point)[:2]) * 1000, 0.2, square)
            px, front = bf.to_pixels(np.vstack([point, bf.grid_points(self.measured)]), camera, eye.k, eye.d)
            self.assertTrue(front[0] and 280 < px[0][0] < 370 and 95 < px[0][1] < 325, (square, px[0]))
            seen = front & (px > 0).all(axis=1) & (px < (640, 480)).all(axis=1)
            self.assertGreaterEqual(int(seen[1:].sum()), cm.NEAR_CORNERS, square)

    def test_with_no_room_over_the_square_it_says_so_and_stays_where_it_is(self):
        before = self.rig.arm.positions()
        for name, how in (('pawn', {}), ('king', {'piece': 'king', 'fen': '8/8/8/8/8/8/8/8 b - - 0 1'})):
            with mock.patch.object(cm, 'ABOVE_ROOM', 0.5):
                self.look(code=1, **how)            # a piece only named is kept clear of too
            self.assertTrue(any(re.search(r'STOPPED: the camera cannot go straight above e4: the gripper comes \d+ mm '
                                          rf'from the {name} on e4', s) for s in self.rig.said), self.rig.said[-4:])
        with self.assertRaisesRegex(RuntimeError, 'which piece is on e5'):
            self.look('e5')
        self.assertEqual((self.rig.asked, self.rig.arm.positions()), ([], before))

    def test_the_board_not_found_from_there_or_no_picture_is_said_from_where_it_waits(self):
        for why, words in (('moved', 'was not measured: '), ('dead', 'was not measured: the wrist camera gave no picture')):
            if why == 'moved':
                self.truth = bf.slid(self.measured, 0.020, 0.0, 0.0)     # nearly a square: more than a nudge
            else:
                patcher = mock.patch.object(cm.WristCamera, '_read', side_effect=RuntimeError(words.split(': ')[1]))
                patcher.start()
                self.addCleanup(patcher.stop)
            self.look(code=1)
            self.assertTrue(any('STOPPED: the piece on e4 ' + words in s for s in self.rig.said[-3:]), self.rig.said[-3:])
            self.assertWaiting()
        self.assertEqual((self.landed(), [p for p in self.rig.asked if 'Click' in p]), ([], []))

    def test_stop_on_the_way_holds_the_arm_and_measures_nothing(self):
        move = cm.ChessArm.move

        def stopped(arm, target, *a, **kw):
            if 'camera straight above' in kw.get('label', ''):
                raise KeyboardInterrupt
            return move(arm, target, *a, **kw)
        self.rig.answers.append(('release torque', 'keep'))
        with mock.patch.object(cm.ChessArm, 'move', stopped):
            self.look(code=1)
        self.assertTrue(all(self.rig.arm.torque_state().values()), 'held there')
        self.assertIn('release torque', self.rig.asked[-1])
        self.assertEqual(self.landed(), [])

    def test_a_skip_a_slip_and_a_click_on_another_piece(self):
        self.pawns = Pawns(self, e4=(0.0, 0.0))
        answers = iter(['pawn', '700 10', ''])
        self.rig.answers = [('Type go', 'go'), ('Click the middle', lambda _: next(answers))]
        self.look(wait='upright')
        self.assertIsNone(next(answers, None), 'asked again after what is no pixel of the picture')
        self.assertTrue(cm.at_park(self.rig.arm.positions()), 'where the switch says it waits')
        self.assertEqual(self.landed(), [])
        # 60 px of the enlarged picture from its left edge: on the square beside it.
        self.rig.answers[1] = ('Click the middle', '60 300')
        self.look()
        self.assertIn('Is that the piece the move put on e4?', self.rig.asked[-1])
        self.assertEqual(self.landed(), [], 'not said to be it: not kept')
        self.rig.answers.append(('Is that the piece', 'y'))
        self.look()
        self.assertGreater(self.landed()[0]['off_centre_mm'], 13)

    def test_held_by_hand_the_arm_stays_limp_and_the_window_is_clicked(self):
        self.pawns = Pawns(self, e4=(-2.0, 1.5))
        record = yaml.safe_load(self.board_path.read_text())
        frame = board_frame(self.measured)
        self.board_path.write_text(yaml.safe_dump({**record, 'corner0_in_base': frame.tolist()}))
        q = cm.look_pose(self.measured, self.rig.arm.positions())
        eye, seen = FakeCamera(self.rig, self.truth, None, self.pawns), []
        corners, _ = bf.to_pixels(wc.board_points(cb.PATTERN, cb.SQUARE * 1000) @ frame[:3, :3].T + frame[:3, 3],
                                  eye.warm.link_pose(q) @ eye.cam, eye.k, eye.d)

        def held(_wc, args, *_):
            folder = cm.OUT / f'look-held-{len(seen)}'
            folder.mkdir(parents=True)
            with mock.patch.object(self.rig.arm, 'positions', lambda: q):
                cv2.imwrite(str(folder / 'shot-0.png'), eye.read()[1])
            seen.append(args.square)
            return ([{'image': 'shot-0.png', 'q': q, 'corners': corners.tolist() if len(seen) == 1 else None}],
                    eye.model, eye.k, eye.d, eye.warm, eye.cam, folder)
        with mock.patch.object(cm, 'capture_shots', held), \
                mock.patch.object(cm, 'click_point', lambda *_: tuple(self.head_at(q))):
            self.look(by_hand=True, no_window=False)     # all of the board's corners in view
            self.look(by_hand=True, no_window=False)     # not all: the board found from those that are
        self.assertEqual((self.rig.asked, any(self.rig.arm.torque_state().values())), ([], False))
        for entry, words in zip(self.landed(), ('corners in the picture', 'the board from'), strict=True):
            self.assertIn(words, entry['camera_from'])
            self.assertAlmostEqual(entry['offset_mm']['files'], -2.0, delta=0.4)
            self.assertAlmostEqual(entry['offset_mm']['ranks'], 1.5, delta=0.4)

    def test_a_landing_goes_to_the_move_that_put_the_piece_there(self):
        there = '8/8/8/8/4P3/8/8/8 w - - 0 1'
        name = lambda: (cm.move_that_put('e4', 'pawn')[0] or pathlib.Path('none')).stem[-6:]     # noqa: E731
        self.trial('000100', 'h7', 'h6', before='8/7p/8/8/4P3/8/8/8 b - - 0 1')
        self.trial('000200', 'e4', 'e5', outcome='stopped by the person at the arm', before=there)
        self.assertEqual(name(), '000000', 'past another move, and a try that came to nothing')
        self.trial('000300', 'd3', 'e4', before='8/8/8/8/4p3/3P4/8/8 w - - 0 1')
        self.assertEqual(name(), '000300', 'the newest that put one there')
        self.trial('000400', 'a7', 'a6', before='8/p7/8/8/8/8/4P3/8 b - - 0 1')
        self.assertEqual(name(), 'none', 'a later move had no pawn there: another game\'s, or put there by hand')


class PictureOnTheWayBack(OnTheBoard):
    """After every piece it puts on a square the arm takes a picture from straight above it; the click comes later."""
    WAIT = 'board'
    FEN = '8/8/8/8/8/8/4P3/8 w - - 0 1'

    def move(self, move, fen, code=0, **switches):
        return super().move(move, fen, code, **{'measure': True, **switches})

    def off(self, x, y):
        """The arm, x and y mm beside where its joints have it."""
        self.error = np.eye(4)
        self.error[:3, 3] = (x / 1000, y / 1000, 0.0)

    def pictures(self, trial):
        return [cm.ROOT / s['landing']['picture'] for s in trial['steps'] if 'picture' in s.get('landing', {})]

    def waiting(self):
        return [picture.resolve() for picture in ld.waiting(cm.OUT)]

    def camera_at(self, picture):
        """Where the camera really was at a picture (its pose, base frame), and its lens."""
        q = yaml.safe_load(picture.with_name(picture.name.replace(ld.ASKED, '-raw.yaml')).read_text())['joints_rad']
        eye = FakeCamera(self.rig, self.truth)
        return error_now(self.error, q) @ eye.warm.link_pose(q) @ eye.cam, eye.k, eye.d

    def click(self, picture, man):
        """Where what is to be clicked of `man` (Pawns.men) really is in the picture."""
        asked = ld.read(picture)
        px, _ = bf.to_pixels([man['middle'] + (0.0, 0.0, asked['up_mm'] / 1000)], *self.camera_at(picture))
        return ld.enlarged(px[0], asked['corner_px'])

    def stands(self, man, square):
        """(toward h, toward 8) mm: how far off `square`'s middle it really stands."""
        return self.truth.offset_mm(square, man['middle'])

    def test_the_picture_is_taken_in_the_same_run_and_the_click_worked_out_after_it_says_where_the_pawn_stands(self):
        self.off(-7.0, 4.0)
        self.pawns = Pawns(self, e2=(0.0, 0.0))
        trial = self.move('e2e4', self.FEN)
        self.assertEqual(trial['outcome'], 'done')
        self.assertWaiting()
        self.assertEqual([p.split()[1] for p in self.rig.asked], ['Type'], 'the go, and nothing more')
        picture, = self.pictures(trial)
        self.assertEqual(picture.name, '0-landed-e4-click.png')
        # The camera was over the piece, not where the joints had it: it goes by what the arm saw there on its way.
        aside = (self.camera_at(picture)[0][:3, 3] - self.middle_of('e4'))[:2] * 1000
        self.assertLess(np.linalg.norm(aside), 3.0, '8 mm as planned')
        self.assertNotIn('landed', trial)
        # No arm and no camera now, only what is kept beside the picture.
        man, = self.pawns.men
        landed = ld.answer(picture, cm.TRIALS, self.click(picture, man))
        for got, really in zip((landed['offset_mm']['files'], landed['offset_mm']['ranks']), self.stands(man, 'e4')):
            self.assertAlmostEqual(got, really, delta=0.3)
        kept = yaml.safe_load(sorted(cm.TRIALS.glob('chess-*.yaml'))[-1].read_text())
        self.assertEqual(kept.pop('landed'), [landed])
        self.assertEqual(kept, trial, 'and nothing else of it is changed')
        self.assertEqual(set(landed), {'square', 'piece_height_mm', 'camera_from', 'corners_rms_mm', 'picture',
                                       'clicked_px', 'offset_mm', 'off_centre_mm'}, 'as chess-look writes it')
        self.assertTrue((cm.ROOT / landed['picture']).exists())
        np.testing.assert_allclose(cm.landed_offset(dict(kept, landed=[landed]), 'e4'), self.stands(man, 'e4'), atol=0.3)
        # Another click in the same picture is the first one put right.
        again = ld.answer(picture, cm.TRIALS, self.click(picture, man) + (20.0, 0.0))
        kept = yaml.safe_load(sorted(cm.TRIALS.glob('chess-*.yaml'))[-1].read_text())
        self.assertEqual(kept['landed'], [again])
        self.assertNotEqual(again['offset_mm'], landed['offset_mm'])

    def test_clicked_while_the_arm_still_moves_it_is_in_the_trial_once_that_is_written(self):
        self.pawns = Pawns(self, e2=(0.0, 0.0))
        answered, move = [], cm.ChessArm.move

        def clicked_on_the_way(arm, target, *a, **kw):
            if 'the wait over the board' in kw.get('label', ''):
                picture, = cm.OUT.glob(f'look-move-*/*{ld.ASKED}')
                answered.append(ld.answer(picture, cm.TRIALS, self.click(picture, self.pawns.men[0])))
                self.assertFalse(list(cm.TRIALS.glob('chess-*.yaml')), 'the trial is written at the end')
            return move(arm, target, *a, **kw)
        with mock.patch.object(cm.ChessArm, 'move', clicked_on_the_way):
            trial = self.move('e2e4', self.FEN)
        self.assertEqual((trial['outcome'], trial['landed']), ('done', answered))
        self.assertEqual(self.waiting(), [])

    def test_castling_has_two(self):
        # Where the arm can castle at all: with the board on the table and a little aside of it.
        self.measured = self.truth = cm.board_at('230,-60,177')
        self.board_path.write_text(yaml.safe_dump({
            **yaml.safe_load(self.board_path.read_text()), 'board': self.measured.as_record()}))
        trial = self.move('e8c8', 'r3k3/8/8/8/8/8/8/8 b q - 0 1')
        pictures = self.pictures(trial)
        self.assertEqual([p.name for p in pictures], ['0-landed-d8-click.png', '1-landed-c8-click.png'])
        self.assertEqual([ld.read(p)['where'] for p in pictures], ['round top', 'top'])
        self.assertEqual(self.waiting(), [p.resolve() for p in reversed(pictures)], 'the newest first')

    def test_of_a_capture_only_the_piece_that_stays_on_the_board(self):
        trial = self.move('e4d5', '8/8/8/3p4/4P3/8/8/8 w - - 0 1')
        self.assertEqual(['landing' in s for s in trial['steps']], [False, True])
        self.assertEqual([p.name for p in self.pictures(trial)], ['1-landed-d5-click.png'])
        self.assertEqual(sum('camera straight above' in s and 'move over' in s for s in self.rig.said), 1)

    def test_a_knight_is_clicked_by_its_foot_which_its_head_is_not_over(self):
        self.pawns = Pawns(self, kind='knight', g1=(0.0, 0.0))
        picture, = self.pictures(self.move('g1f3', '8/8/8/8/8/8/8/6N1 w - - 0 1'))
        asked, man = ld.read(picture), self.pawns.men[0]
        self.assertEqual((asked['where'], asked['up_mm'], len(asked['rings'])), ('round foot', 2.0, 1))
        landed = ld.answer(picture, cm.TRIALS, self.click(picture, man))
        for got, really in zip((landed['offset_mm']['files'], landed['offset_mm']['ranks']), self.stands(man, 'f3')):
            self.assertAlmostEqual(got, really, delta=0.3)

    def test_a_picture_that_fails_is_said_in_a_line_and_the_move_is_made_all_the_same(self):
        near, read = cm.near_look, cm.WristCamera._read
        for move, fen, why in (('e2e4', self.FEN, 'the wrist camera gave no picture'),
                               ('d2d3', '8/8/8/8/8/8/3P4/8 w - - 0 1', 'no board in the picture')):
            def dark(eye, move=move):
                if move == 'e2e4':
                    raise RuntimeError('the wrist camera gave no picture')
                return read(eye) * 0

            def there(arm, eye, board, square, folder, name, *a, **kw):
                with mock.patch.object(cm.WristCamera, '_read', dark if 'landed' in name else read):
                    return near(arm, eye, board, square, folder, name, *a, **kw)
            with mock.patch.object(cm, 'near_look', there):
                trial = self.move(move, fen)
            self.assertEqual(trial['outcome'], 'done')
            self.assertWaiting()
            self.assertIn(why, trial['steps'][0]['landing']['not_taken'])
            self.assertEqual(sum(f'no picture of where the pawn landed on {move[2:]}: ' in s for s in self.rig.said), 1)
        self.assertEqual(self.waiting(), [])
        self.assertTrue(any('make chess-look SQUARE=e4' in s for s in self.rig.said), 'how to measure it then')

    def test_with_no_clear_way_there_it_says_so_before_the_go_and_goes_back_as_it_always_did(self):
        said_at_go = []
        self.rig.answers = [('Type go', lambda _prompt: said_at_go.extend(self.rig.said) or 'go')]
        with mock.patch.object(cm, 'ABOVE_ROOM', 0.5):
            trial = self.move('e2e4', self.FEN)
        self.assertTrue(any(re.search(r'no picture of where the pawn lands on e4: .* mm from the pawn on e4', s)
                            for s in said_at_go), said_at_go[-5:])
        self.assertIn('mm from the pawn on e4', trial['steps'][0]['landing']['not_taken'])
        self.assertEqual((trial['outcome'], trial['plan'][0]['targets'].get('above')), ('done', None))
        self.assertFalse([s for s in self.rig.said if 'move over e4, the camera straight above' in s])
        # Switched off, it is not even planned.
        said = len(self.rig.said)
        trial = self.move('e2e4', self.FEN, measure=False)
        self.assertNotIn('landing', trial['steps'][0])
        self.assertFalse([s for s in self.rig.said[said:] if 'picture of where' in s])

    def test_stop_and_a_fault_of_the_arm_work_there_as_on_any_leg_and_the_piece_is_down(self):
        move, self.rig.answers = cm.ChessArm.move, [('Type go', 'go'), ('release torque', 'keep')]
        for what, outcome in ((KeyboardInterrupt(), 'stopped by the person at the arm'),
                              (RuntimeError('the supply is low'), 'stopped: the supply is low')):
            def halted(arm, target, *a, what=what, **kw):
                if 'camera straight above' in kw.get('label', ''):
                    move(arm, target, *a, **kw)
                    raise what
                return move(arm, target, *a, **kw)
            with mock.patch.object(cm.ChessArm, 'move', halted):
                trial = self.move('e2e4', self.FEN, code=1)
            self.assertEqual((trial['outcome'], trial['steps'][0]['placed']), (outcome, True))
            self.assertNotIn('landing', trial['steps'][0])
            self.assertTrue(all(self.rig.arm.torque_state().values()), 'held there')
            self.assertIn('release torque', self.rig.asked[-1])
            # The next move starts from up there.
            self.assertEqual(self.move('e4e5', '8/8/8/8/4P3/8/8/8 w - - 0 1', measure=False)['outcome'], 'done')

    def test_a_click_on_another_square_is_asked_about_a_skip_is_kept_and_what_is_no_picture_is_refused(self):
        picture, = self.pictures(self.move('e2e4', self.FEN))
        on_e5 = ld.click_at(ld.read(picture), (2.0, 20.0))
        landed = ld.answer(picture, cm.TRIALS, on_e5)
        self.assertEqual((landed['on'], 'answer' in ld.read(picture)), ('e5', False), 'nothing kept yet')
        for clicked in ((700.0, 10.0), (math.nan, 3.0), (1.0,)):
            with self.assertRaisesRegex(ValueError, 'not a place in the picture'):
                ld.answer(picture, cm.TRIALS, clicked)
        self.assertEqual(self.waiting(), [picture])
        self.assertIsNone(ld.answer(picture, cm.TRIALS))
        self.assertEqual((ld.read(picture)['answer'], self.waiting()), ({'skipped': True}, []))
        landed = ld.answer(picture, cm.TRIALS, on_e5, anyway=True)          # skipped, and clicked later all the same
        self.assertAlmostEqual(landed['offset_mm']['ranks'], 20.0, delta=0.1)
        self.assertEqual(ld.read(picture)['answer'], landed)
        self.assertIsNone(ld.answer(picture, cm.TRIALS))
        self.assertEqual(ld.read(picture)['answer'], landed, 'a skip does not take a click away')
        for none in (picture.with_name('0-landed-e4-raw.png'), picture.with_name('1-landed-e4-click.png')):
            with self.assertRaisesRegex(ValueError, 'no picture of a landing'):
                ld.read(none)


class LookFirst(OnTheBoard):
    """chess-move looks for the board before it moves (the fake arm, a drawn board)."""

    def test_the_first_look_is_the_board_as_measured_a_later_one_follows_it_when_moved(self):
        first = self.move('e2e4', '8/8/8/8/8/8/4P3/8 w - - 0 1')
        self.assertEqual(self.cameras, ['0'], 'the camera the board was measured with')
        self.assertTrue(first['board_seen']['first_look'])
        self.assertGreaterEqual(first['board_seen']['corners'], 42)
        self.assertNotIn('plan_after_look', first)
        self.assertTrue(cm.SEEN.exists())
        # A hand slides the board 5 mm and 4 mm and turns it a degree; the pawn goes with it.
        self.truth = bf.slid(self.measured, 0.005, -0.004, math.radians(1.0))
        planned = []
        again = cm.plan_from_look

        def spy(*a, **kw):
            planned.append(again(*a, **kw))
            return planned[-1]
        with mock.patch.object(cm, 'plan_from_look', spy):
            second = self.move('e4e5', '8/8/8/8/4P3/8/8/8 w - - 0 1')
        seen = second['board_seen']
        self.assertFalse(seen['first_look'])
        moved = cm.furthest_mm(self.truth, self.measured)
        self.assertAlmostEqual(seen['since_measured_mm'], moved, delta=0.7)
        self.assertIn('plan_after_look', second)
        # The pawn is gripped where it is now: as a plan made on the board as moved has it.
        sizes = pieces()['pieces']['pawn']

        def grip_centre(plan):
            pose = self.rig.arm.pose(plan['steps'][0]['pick']['pinch'])
            return pose[:3, 3] + pose[:3, :3] @ np.array(cm.grip_offset(sizes, True))
        on_truth = cm.plan_from_look(self.rig.arm, cm.planning(self.truth), pieces(), planned[0])
        got, want = grip_centre(planned[0]), grip_centre(on_truth)
        self.assertLess(np.linalg.norm(got - want) * 1000, 0.8)
        self.assertGreater(np.linalg.norm(got[:2] - self.measured.centre_of('e4')[:2]) * 1000, moved - 4)

    def test_the_looks_judged_again_from_their_pictures_say_what_the_arm_needed(self):
        import relearn  # noqa: PLC0415
        self.error = np.eye(4)
        self.error[:3, 3] = (-0.007, 0.004, 0.0)
        self.move('e2e4', '8/8/8/8/8/8/4P3/8 w - - 0 1')
        (path,) = cm.TRIALS.glob('chess-*.yaml')
        trial = yaml.safe_load(path.read_text())
        step = trial['steps'][0]
        right = {w: {n: step['aim'][w][n] for n in ('hover_mm', 'pinch_mm')} for w in ('pick', 'place')}
        self.assertGreater(math.hypot(*right['place']['hover_mm']), 6.0)

        # As a finder before had them: the place's off by 4 and 3 mm, the board not found down at the pick.
        for name, look in (('hover_mm', 'near_place'), ('pinch_mm', 'down_place')):
            x, y = step['aim']['place'][name]
            step['aim']['place'][name] = [x + 4.0, y - 3.0]
            (h, r), off = step[look]['tries'][0]['jaw_off_mm'], np.array([4.0, -3.0])
            step[look]['tries'][0]['jaw_off_mm'] = [h - float(off @ self.truth.file_axis[:2]),
                                                    r - float(off @ self.truth.rank_axis[:2])]
        step['aim']['pick'].pop('pinch_mm')
        look = step['down_pick']['tries'][0]
        step['down_pick']['tries'] = [{'not_found': 'only 4 of the board\'s corners', 'picture': look['picture'],
                                       'gap_mm': look['gap_mm']}]
        path.write_text(yaml.safe_dump(trial))
        said = io.StringIO()
        with mock.patch.object(cm, 'load_pieces', lambda *a: pieces()), contextlib.redirect_stdout(said):
            self.assertEqual(relearn.main(['--trials', str(cm.TRIALS)]), 0)
        self.assertIn('4 readings of looks at the board judged again: 2 were more than 2 mm off, 1 are new',
                      said.getvalue())
        for sample in cm.aim_samples():
            for name in ('hover', 'pinch'):
                np.testing.assert_allclose(sample[name] * 1000, right[sample['which']][f'{name}_mm'], atol=0.6)
        self.assertEqual(yaml.safe_load(path.read_text()), trial, 'the trial itself stays as it was')

        # A picture without the board says nothing any more; one that is gone leaves the trial's own.
        raw = pathlib.Path(step['near_place']['tries'][0]['picture'].replace('.png', '-raw.png'))
        for at in step['near_place']['tries']:
            cv2.imwrite(at['picture'].replace('.png', '-raw.png'), np.full_like(cv2.imread(str(raw)), 128))
        pathlib.Path(look['picture'].replace('.png', '-raw.png')).unlink()
        looks = relearn.relearn(cm.TRIALS, cm.WristCamera(0), cm.Planner(), pieces(), say=lambda *_: None)[path.stem][0]
        self.assertIsNone(looks['place']['hover_mm'])
        self.assertNotIn('pinch_mm', looks['pick'])
        self.assertIn('pinch_mm', looks['place'])

    def test_low_over_the_board_the_arm_aims_off_and_the_close_look_puts_the_jaw_on_the_square(self):
        # The arm 7 mm shorter and 4 mm to one side of where its joints say, everywhere. The look
        # from high up takes that for where the board is; over the square, close by, it shows.
        self.error = np.eye(4)
        self.error[:3, 3] = (-0.007, 0.004, 0.0)
        trial = self.move('e2e4', '8/8/8/8/8/8/4P3/8 w - - 0 1')
        self.assertEqual(trial['outcome'], 'done')
        done, planned = trial['steps'][0], trial['plan'][0]['targets']
        sizes = pieces()['pieces']['pawn']
        arm = self.rig.arm
        for which, target, held in (('pick', 'pick', False), ('place', 'place', True)):
            tries = done[f'near_{which}']['tries']
            self.assertAlmostEqual(math.hypot(*tries[0]['jaw_off_mm']), 8.1, delta=1.0)
            # Looked at again from over where it moved to; or, over it out of reach, down a little
            # sideways, nothing new to see from where it is.
            self.assertTrue(math.hypot(*tries[-1]['jaw_off_mm']) < 1.0 or tries[-1].get('slant'), tries)
            down = done[f'down_{which}']['tries']
            self.assertLess(math.hypot(*down[0]['jaw_off_mm']), 1.5)
            nudged = done['down_pick']['piece']['nudge_mm'] if which == 'pick' else done['nudge_place_mm']
            self.assertLessEqual(nudged[-1], cm.NUDGE_MM)
            # Where the jaw really was: the arm's error and all, against a perfect arm's plan.
            arm.use_grip(cm.grip_offset(sizes, held))
            really = (self.error @ np.append(arm.pinch_at(done[f'reached_{which}']), 1.0))[:3]
            self.assertLess(np.linalg.norm(really - arm.pinch_at(planned[target])) * 1000, 1.5, which)

    def test_a_second_move_is_aimed_where_the_first_one_s_looks_found_and_the_looks_over_it_move_nothing(self):
        # The arm 7 mm shorter and 4 mm to one side, as above. The first move's looks find it
        # and its trial keeps it; the second is aimed by them: over each square the camera
        # sees what it expected, and the grip goes down where the first had to be moved to.
        self.error = np.eye(4)
        self.error[:3, 3] = (-0.007, 0.004, 0.0)
        first = self.move('e2e4', '8/8/8/8/8/8/4P3/8 w - - 0 1')
        second = self.move('e2e4', '8/8/8/8/8/8/4P3/8 w - - 0 1')
        self.assertEqual(second['outcome'], 'done')
        done, planned = second['steps'][0], second['plan'][0]['targets']
        sizes = pieces()['pieces']['pawn']
        arm = self.rig.arm
        for which, held in (('pick', False), ('place', True)):
            kept = first['steps'][0]['aim'][which]
            self.assertAlmostEqual(math.hypot(*kept['hover_mm']), 8.1, delta=1.5, msg=kept)
            self.assertAlmostEqual(math.hypot(*kept['pinch_mm']), 8.1, delta=1.5, msg=kept)
            aimed = done['aim'][which]
            self.assertIn('aimed_mm', aimed, (aimed, [s for s in self.rig.said if 'aim' in s]))
            self.assertGreater(math.hypot(*aimed['aimed_mm']), 5.5, aimed)     # 87% of one look's 8 mm
            tries = done[f'near_{which}']['tries']
            self.assertEqual(len(tries), 1, tries)                               # looked, not moved
            self.assertLess(tries[0]['aim_off_mm'], cm.NEAR_KEEP * 1000)
            arm.use_grip(cm.grip_offset(sizes, held))
            really = (self.error @ np.append(arm.pinch_at(done[f'reached_{which}']), 1.0))[:3]
            self.assertLess(np.linalg.norm(really - arm.pinch_at(planned[which])) * 1000, 1.5, which)

    def test_where_a_piece_landed_moves_where_the_next_lets_go_and_each_extra_switches_off(self):
        # The arm 8 mm off as above. The first move's looks put the pawn where the camera sees
        # e4's middle; the laptop camera then says it landed 6 mm off, the way the arm was (the
        # jaw letting go short). The second lets go half that the other way (one landing
        # learned), the look down there expecting it. The third, no close looks, no landings, no
        # laptop camera: aimed by the looks before alone, it still goes down on the square.
        import side_camera
        self.error = np.eye(4)
        self.error[:3, 3] = (-0.007, 0.004, 0.0)
        fen = '8/8/8/8/8/8/4P3/8 w - - 0 1'
        self.move('e2e4', fen)
        path = sorted(cm.TRIALS.glob('chess-*.yaml'))[-1]
        trial = yaml.safe_load(path.read_text())
        off = np.append(0.006 * np.array([0.007, -0.004]) / math.hypot(0.007, -0.004), 0.0)
        trial['landed'] = [{'square': 'e4', 'piece': 'pawn', 'off_centre_mm': 6.0,
                            'offset_mm': {'files': round(float(off @ self.measured.file_axis) * 1000, 2),
                                          'ranks': round(float(off @ self.measured.rank_axis) * 1000, 2)},
                            'camera_from': 'the laptop camera (the test says)'}]
        # Seen to hang straight under the jaws (the pretend camera draws none in them): else nothing is learned.
        trial['steps'][0]['aim']['place']['hang_mm'] = [0.0, 0.0]
        path.write_text(yaml.safe_dump(trial, sort_keys=False))
        second = self.move('e2e4', fen)
        sizes, arm = pieces()['pieces']['pawn'], self.rig.arm
        done, planned = second['steps'][0], second['plan'][0]['targets']
        aim = done['aim']['place']
        self.assertEqual(aim.get('landings'), 1, aim)
        self.assertIn('down_expect_mm', aim)
        self.assertIn('aim_off_mm', done['down_place']['tries'][0])
        arm.use_grip(cm.grip_offset(sizes, True))
        really = (self.error @ np.append(arm.pinch_at(done['reached_place']), 1.0))[:3]
        aside = really - arm.pinch_at(planned['place'])
        self.assertLess(np.linalg.norm(aside + off / 2) * 1000, 1.5, aside * 1000)    # half of it, the other way
        self.assertGreater(np.linalg.norm(aside) * 1000, 1.5)
        with mock.patch.object(side_camera.Watch, 'start', side_effect=AssertionError('the laptop camera used')):
            third = self.move('e2e4', fen, close_looks=False, side_camera=False, landings=False)
        said = '\n'.join(self.rig.said)
        self.assertIn('no close looks over and down at each square (--no-close-looks)', said)
        self.assertIn('the laptop camera not used (--no-side-camera)', said)
        self.assertIn('(not from where pieces landed: --no-landings)', said)
        done, planned = third['steps'][0], third['plan'][0]['targets']
        self.assertEqual(third['outcome'], 'done')
        self.assertFalse({'near_pick', 'down_pick', 'near_place', 'down_place'} & set(done), done.keys())
        for which, held in (('pick', False), ('place', True)):
            self.assertGreater(math.hypot(*done['aim'][which]['aimed_mm']), 6.5, done['aim'][which])
            self.assertNotIn('down_expect_mm', done['aim'][which])
            arm.use_grip(cm.grip_offset(sizes, held))
            really = (self.error @ np.append(arm.pinch_at(done[f'reached_{which}']), 1.0))[:3]
            self.assertLess(np.linalg.norm(really - arm.pinch_at(planned[which])) * 1000, 1.5, which)

    def test_aimed_the_look_over_a_square_moves_the_grip_only_when_it_is_clearly_off(self):
        # The arm 8 mm off as above; the first move's looks find it and aim the next. Then from
        # the hover down the arm is further off, the look from high up none the wiser: over
        # the pawn 2.5 mm, over e4 4 mm from where the aim expected. Over the pawn the grip is moved
        # for it. Over e4 it is left for the look down there, which moves the grip for it (2026-12-21
        # 23:56: the look over b5 moved 4.0 mm for it, and down there the camera saw it 5.2 mm
        # off, 1.9 had it not moved). Then, aimed by the first move alone, 4.5 mm over e2, no
        # pawn to look at: down at a pick that look does not move the grip, so the look over it
        # does; and 7.5 over e4.
        arm, top, e3 = self.rig.arm, self.measured.centre[2], self.measured.centre_of('e3')
        extra = {'pick': np.zeros(3), 'place': np.zeros(3)}

        def error(q):
            e, tool = np.eye(4), arm.tool_at(q)
            e[:3, 3] = (-0.007, 0.004, 0.0)
            if tool[2] - top < 0.1:                       # the hover is 55 mm up, the look 160
                e[:3, 3] += extra['pick' if (tool - e3) @ self.measured.rank_axis < 0 else 'place']
            return e
        self.error = error
        self.pawns = Pawns(self, e2=(0.0, 0.0))
        middle = self.pawns.men[0]['middle'].copy()
        sizes, fen = pieces()['pieces']['pawn'], '8/8/8/8/8/8/4P3/8 w - - 0 1'
        self.move('e2e4', fen)

        def really(done, which):
            arm.use_grip(cm.grip_offset(sizes, which == 'place'))
            q = done[f'reached_{which}']
            return (error(q) @ np.append(arm.pinch_at(q), 1.0))[:3]
        extra['pick'][:], extra['place'][:] = (0.0, -0.0025, 0.0), (0.0, -0.0045, 0.0)
        self.pawns.men[0]['middle'] = middle.copy()                                  # put back on e2
        heard = len(self.rig.said)
        second = self.move('e2e4', fen)
        said = '\n'.join(self.rig.said[heard:])
        self.assertIn('left for the look down there', said)
        done, planned = second['steps'][0], second['plan'][0]['targets']
        over, down = done['near_pick']['piece'], done['down_pick']['piece']
        self.assertGreater(over['aim_off_mm'], cm.PIECE_KEEP * 1000)
        self.assertIn('moved_mm', over)
        self.assertNotIn('moved_mm', down)
        self.assertLessEqual(down['off_mm'], 1.0, 'where the jaws hold it best')
        self.assertLess(np.linalg.norm((really(done, 'pick') - middle)[:2]) * 1000, 2.5)
        tries = done['near_place']['tries']
        self.assertEqual(len(tries), 1, tries)                                       # looked, not moved
        self.assertTrue(cm.NEAR_KEEP * 1000 < tries[0]['aim_off_mm'] < cm.NEAR_KEEP_AIMED * 1000, tries)
        down = done['down_place']['tries']
        self.assertEqual(len(down), 2, down)                                         # moved down there
        self.assertLess(np.linalg.norm(really(done, 'place') - arm.pinch_at(planned['place'])) * 1000, 1.0)
        sorted(cm.TRIALS.glob('chess-*.yaml'))[-1].unlink()                          # aimed by the first alone
        fa.STOPS[6], self.pawns = self.pawns.stop, None                              # one the camera does not see
        extra['pick'][:], extra['place'][:] = (0.0, -0.0045, 0.0), (0.0, -0.008, 0.0)
        third = self.move('e2e4', fen)
        done, planned = third['steps'][0], third['plan'][0]['targets']
        for which, keep in (('pick', cm.NEAR_KEEP), ('place', cm.NEAR_KEEP_AIMED)):
            tries = done[f'near_{which}']['tries']
            self.assertGreater(tries[0]['aim_off_mm'], keep * 1000, (which, tries))
            self.assertTrue(len(tries) == 2 or tries[0].get('slant'), (which, tries))   # moved over it
            self.assertLess(np.linalg.norm(really(done, which) - arm.pinch_at(planned[which])) * 1000, 1.5, which)

    def test_down_where_it_lets_go_the_camera_puts_the_piece_on_the_square_where_the_look_over_it_could_not(self):
        # 2026-12-21: the close look over the square left the jaw 1.6-3.6 mm off; down there
        # the camera saw 2.9-3.3. Here the arm is 3 mm and 3 mm from where its joints say as
        # far down as the piece, and right where they say from 45 mm over the board up. Down
        # at the pick it only looks (too unsteady there to move the open jaws by, 17:08).
        arm, top = self.rig.arm, self.measured.centre[2]

        def error(q):
            e = np.eye(4)
            e[:3, 3] = np.array([-0.003, 0.003, 0.0]) * float(np.clip((0.045 - (arm.tool_at(q)[2] - top)) / 0.02,
                                                                      0.0, 1.0))
            return e
        self.error = error
        trial = self.move('e2e4', '8/8/8/8/8/8/4P3/8 w - - 0 1')
        self.assertEqual(trial['outcome'], 'done')
        done, planned = trial['steps'][0], trial['plan'][0]['targets']
        sizes = pieces()['pieces']['pawn']
        for which, target, held in (('pick', 'pick', False), ('place', 'place', True)):
            self.assertLess(math.hypot(*done[f'near_{which}']['tries'][0]['jaw_off_mm']), 1.0,
                            'over the square the arm is where its joints say')
            down = done[f'down_{which}']['tries']
            self.assertAlmostEqual(math.hypot(*down[0]['jaw_off_mm']), 4.2, delta=1.0)
            arm.use_grip(cm.grip_offset(sizes, held))
            q = done[f'reached_{which}']
            really = np.linalg.norm((error(q) @ np.append(arm.pinch_at(q), 1.0))[:3]
                                    - arm.pinch_at(planned[target])) * 1000
            if which == 'pick':
                self.assertEqual(len(down), 1, 'down at the pick it only looks')
                self.assertAlmostEqual(really, 4.2, delta=1.0)
            else:
                self.assertEqual(len(down), 2, 'moved by what it saw, and looked again')
                self.assertLess(math.hypot(*down[-1]['jaw_off_mm']), 1.0)
                self.assertLess(really, 1.2)

    def put_by_its_foot(self, hangs=4.0, **patches):
        """e7e5, the dark pawn `hangs` mm aside in the jaws: (the trial's step, how far off e5 it landed, mm)."""
        self.pawns = Pawns(self, dark=('e7',), hangs=hangs, e7=(0.0, 0.0))
        with contextlib.ExitStack() as patched:
            for name, value in patches.items():
                patched.enter_context(mock.patch.object(cm, name, value))
            trial = self.move('e7e5', '8/4p3/8/8/8/8/8/8 b - - 0 1')
        self.assertEqual(trial['outcome'], 'done')
        off = (self.pawns.men[0]['middle'] - self.middle_of('e5')) * 1000
        return trial['steps'][0], math.hypot(off @ self.truth.file_axis, off @ self.truth.rank_axis)

    def test_a_dark_pawn_hanging_aside_in_the_jaws_is_put_down_with_its_foot_on_the_middle(self):
        # 2026-12-31: the jaw within 2 mm of g6 and a6 by the camera, and the pawns 8 and 9 mm off. They land
        # where their foot hangs, and the camera sees it there.
        step, off = self.put_by_its_foot()
        self.assertLess(off, 1.5)
        over, down = step['near_place']['tries'][-1], step['down_place']['tries']
        self.assertAlmostEqual(math.hypot(*over['held']['off_mm']), 4.0, delta=1.5)
        self.assertAlmostEqual(over['foot_moved_mm'], 4.0, delta=1.5, msg='the grip as far the other way, in the air')
        self.assertLess(math.hypot(*down[-1]['held']['off_mm']), 1.5)
        self.assertGreater(math.hypot(*down[-1]['jaw_off_mm']), 2.5, 'the jaw aside, for the foot to be right')
        aim = step['aim']['place']
        self.assertAlmostEqual(math.hypot(*aim['hang_mm']), 4.0, delta=1.5)
        self.assertRegex('\n'.join(self.rig.said),
                         r'the pawn hangs \d\.\d mm aside in the jaws, .*: the grip goes as far')
        # Not looked for: as it was until then.
        step, off = self.put_by_its_foot(HELD_SHARES={})
        self.assertAlmostEqual(off, 4.0, delta=1.2)
        self.assertNotIn('held', step['near_place']['tries'][-1])
        self.assertNotIn('hang_mm', step['aim']['place'])

    def test_hanging_too_far_aslant_it_is_not_moved_for_in_the_air_but_down_there_by_its_foot(self):
        # Its low edge meets the board first and turns it in the jaws: only what is seen down there counts.
        step, off = self.put_by_its_foot(HANG_STAYS=-1.0)
        over, down = step['near_place']['tries'][-1], step['down_place']['tries']
        self.assertIn('hang_mm', over['held'])
        self.assertNotIn('foot_moved_mm', over)
        self.assertEqual(len(down), 2, 'moved down there by its foot, and looked at again')
        self.assertGreater(math.hypot(*down[0]['held']['off_mm']), 2.5)
        self.assertLess(off, 1.5)

    def test_its_foot_not_seen_down_there_it_goes_by_how_it_hung_over_the_square_if_it_stays_so(self):
        find = bf.find_held

        def over_only(*seen):
            if seen[-1] is not None:                 # how it hung before, if known: down at the square
                raise bf.NotFound('its foot hardly shows (1.00, 1.3 wanted)')
            return find(*seen)
        with mock.patch.object(bf, 'find_held', over_only):
            step, off = self.put_by_its_foot()
            held = step['down_place']['tries'][-1]['held']
            self.assertIn('hardly shows', held['not_found'])
            self.assertLess(math.hypot(*held['off_mm']), 1.5)
            self.assertLess(off, 1.5)
            self.assertIn('if it hangs as over the square', '\n'.join(self.rig.said))
            self.assertNotIn('it goes by the jaws', '\n'.join(self.rig.said))
            # Aslant it may have turned on the board: nothing is known then, and the jaw is gone by.
            step, off = self.put_by_its_foot(HANG_STAYS=-1.0)
        self.assertIn("the camera does not see the pawn's foot in the jaws (its foot hardly shows (1.00, 1.3 wanted)): "
                      'it goes by the jaws', '\n'.join(self.rig.said))
        held = step['down_place']['tries'][-1]['held']
        self.assertNotIn('off_mm', held)
        self.assertNotIn('hang_mm', step['aim']['place'])
        self.assertAlmostEqual(off, 4.0, delta=1.5)

    def test_a_pawn_set_down_off_its_square_is_gripped_where_it_is_by_its_head(self):
        # The arm 7 mm and 4 mm from where its joints say (as low over the board on 2026-12-21),
        # the pawn 3 mm toward h and 2 mm toward 8 of e2's middle: the grip goes onto the pawn.
        self.error = np.eye(4)
        self.error[:3, 3] = (-0.007, 0.004, 0.0)
        self.pawns = Pawns(self, e2=(3.0, 2.0))
        middle = self.pawns.men[0]['middle'].copy()
        trial = self.move('e2e4', '8/8/8/8/8/8/4P3/8 w - - 0 1')
        self.assertEqual(trial['outcome'], 'done')
        done = trial['steps'][0]
        over, down = done['near_pick']['piece'], done['down_pick']['piece']
        self.assertEqual(len(self.pawns.closed), 1, 'closed on it once')
        self.assertTrue(over['found'], over)
        # Seen from the arm as its joints have it: the arm's error the other way, and the pawn's.
        err = self.error[:3, 3] * 1000
        want = (float(err @ self.truth.file_axis) - 3.0, float(err @ self.truth.rank_axis) - 2.0)
        self.assertLess(math.dist(over['jaw_off_mm'], want), 1.0, (over, want))
        self.assertIn('moved_mm', over)
        self.assertTrue(down['found'], down)
        self.assertLessEqual(down['off_mm'], 1.0, down)
        self.assertNotIn('moved_mm', down)
        # Where the jaw really closed, against the pawn's middle, in the board's plane: the head
        # midway between the open jaws, GRIP_ALONG along the fingers from the grip point.
        arm = self.rig.arm
        pose = arm.pose(done['reached_pick'])
        arm.use_grip(cm.grip_offset(pieces()['pieces']['pawn'], False))
        really = (self.error @ np.append(arm.pinch_at(done['reached_pick']), 1.0))[:3] - middle
        really += pose[:3, :3] @ (0.0, cm.GRIP_ALONG, 0.0)
        self.assertLess(np.linalg.norm(really[:2]) * 1000, 1.0)
        # And over e4 the board's correction moved the grip, nothing more: no move for any look
        # turns a joint far (the grip planned again there took another line, 4 rad).
        self.assertNotIn('not_planned', done['near_place']['tries'][0])
        moves = [ln for ln in self.rig.said if any(w in ln for w in ('where the camera sees it:', 'the pawn on'))
                 and ' rad in ' in ln]
        self.assertTrue(moves)
        self.assertTrue(all(float(ln.rsplit(': ', 1)[1].split(' rad')[0]) < 0.2 for ln in moves), moves)

    def test_it_waits_over_the_board_and_the_next_move_starts_from_there(self):
        first = self.move('e2e4', '8/8/8/8/8/8/4P3/8 w - - 0 1', wait='board')
        arm = self.rig.arm
        self.assertEqual(first['outcome'], 'done')
        self.assertTrue(cm.at_look(arm.positions()), 'over the board, where it looks from')
        self.assertTrue(any(arm.torque_state().values()), 'holding itself')
        self.assertTrue(any('The arm waits over the board, holding itself' in s for s in self.rig.said))
        self.assertNotIn('waits', first)
        labels, move = [], cm.ChessArm.move

        def watch(arm_, target, *a, **kw):
            labels.append(kw.get('label'))
            return move(arm_, target, *a, **kw)
        del self.rig.said[:]
        with mock.patch.object(cm.ChessArm, 'move', watch):
            second = self.move('e4e5', '8/8/8/8/4P3/8/8/8 w - - 0 1', wait='board')
        self.assertEqual(second['outcome'], 'done')
        self.assertLess(second['cycle_s'], first['cycle_s'], 'no way out of a rest')
        self.assertNotIn('up and back, out of the fold', labels)
        self.assertNotIn('to the upright rest', labels)
        self.assertEqual(labels[-1], 'to the wait over the board')
        self.assertTrue(cm.at_look(arm.positions()))

    def test_a_missed_grip_waits_over_the_board_and_is_not_asked_to_let_go_there(self):
        fa.STOPS.pop(6)                 # nothing between the jaws
        args = types.SimpleNamespace(pieces=str(self.pieces_path), board=str(self.board_path),
                                     fen='8/8/8/8/8/8/4P3/8 w - - 0 1', move='e2e4',
                                     port='/dev/cu.usbmodemTEST', camera=None, plan_only=False,
                                     step=False, no_look=False, wait='board')
        asked = []
        self.rig.answers.append(('release torque', lambda prompt: asked.append(prompt) or ''))
        self.assertEqual(cm.cmd_move(args), 1)
        self.assertEqual(asked, [], 'limp there, it would fall on the pieces')
        self.assertTrue(cm.at_look(self.rig.arm.positions()))
        self.assertTrue(any(self.rig.arm.torque_state().values()))

    def test_a_board_not_found_at_first_is_looked_for_again(self):
        import board_find  # noqa: PLC0415
        find, calls = board_find.find, []

        def dim(*a, **kw):
            if kw.get('grid'):
                calls.append(1)
                if len(calls) <= misses:
                    raise board_find.NotFound('too dark')
            return find(*a, **kw)
        misses = 1
        with mock.patch.object(board_find, 'find', dim):
            trial = self.move('e2e4', '8/8/8/8/8/8/4P3/8 w - - 0 1', wait='board')
            self.assertEqual(trial['outcome'], 'done')
            self.assertTrue(any('too dark: looking again' in s for s in self.rig.said))
            kept = list((cm.OUT).glob('look-move-*/not-found.yaml'))
            self.assertEqual(len(kept), 1)
            self.assertIn('shoulder_lift', yaml.safe_load(kept[0].read_text())['joints_rad'])
            misses, calls[:] = 99, []
            args = types.SimpleNamespace(pieces=str(self.pieces_path), board=str(self.board_path),
                                         fen='8/8/8/8/4P3/8/8/8 w - - 0 1', move='e4e5',
                                         port='/dev/cu.usbmodemTEST', camera=None, plan_only=False,
                                         step=False, no_look=False, wait='board')
            self.assertEqual(cm.cmd_move(args), 1)
            self.assertEqual(len(calls), cm.LOOK_TRIES)

    def jaws_seen(self):
        """How wide the jaw is, rad, in each picture of the look over the whole board from here on."""
        look, jaws = cm.look_at_board, []

        def watch(arm, *a, **kw):
            jaws.append(arm.positions()['gripper'])
            return look(arm, *a, **kw)
        patcher = mock.patch.object(cm, 'look_at_board', watch)
        patcher.start()
        self.addCleanup(patcher.stop)
        return jaws

    def test_the_empty_jaw_is_wide_open_for_the_look_only(self):
        # Folded, and then from where it waits; nothing between the jaws: the grip misses, and it waits again.
        fa.STOPS.pop(6)
        jaws, wide, move = self.jaws_seen(), [], cm.ChessArm.move

        def watch(arm, target, *a, **kw):
            before = arm.positions()
            out = move(arm, target, *a, **kw)
            if max(before['gripper'], arm.positions()['gripper']) > cm.WAIT_JAW + 0.05:
                wide.append((cm.at_look(before), cm.at_look(arm.positions()), kw.get('label')))
            return out
        with mock.patch.object(cm.ChessArm, 'move', watch):
            for _ in range(2):
                self.move('e2e4', '8/8/8/8/8/8/4P3/8 w - - 0 1', code=1, wait='board')
                self.assertAlmostEqual(jaws[-1], cm.LOOK_JAW, delta=0.05)
                self.assertLess(self.rig.arm.positions()['gripper'], cm.WAIT_JAW + 0.05)
        self.assertEqual(len(jaws), 2)
        self.assertEqual(len(wide), 4, wide)            # opened and closed, twice
        self.assertTrue(all(a and b for a, b, _ in wide), f'only up at the look: {wide}')

    def test_a_board_not_found_with_the_jaw_wide_leaves_it_no_wider_than_it_waits(self):
        import board_find  # noqa: PLC0415
        fa.STOPS.pop(6)
        jaws = self.jaws_seen()
        with mock.patch.object(board_find, 'find', side_effect=board_find.NotFound('too dark')):
            for wait in ('board', 'upright'):
                self.move('e2e4', '8/8/8/8/8/8/4P3/8 w - - 0 1', code=1, wait=wait)
                self.assertLess(self.rig.arm.positions()['gripper'], cm.WAIT_JAW + 0.05, wait)
        self.assertEqual([round(j, 1) for j in jaws], [cm.LOOK_JAW] * 2)
        self.assertTrue(cm.at_park(self.rig.arm.positions()))

    def test_with_something_in_the_jaw_or_no_room_it_stays_shut_for_the_look(self):
        jaws = self.jaws_seen()
        with mock.patch.object(cm.ChessArm, 'jaw_blocked', lambda _arm: True):
            self.move('e2e4', '8/8/8/8/8/8/4P3/8 w - - 0 1', wait='board')
        self.assertTrue(any('something is in the jaw' in s for s in self.rig.said))
        with mock.patch.object(cm, 'look_jaw', lambda *_a: None):
            self.move('e4e5', '8/8/8/8/4P3/8/8/8 w - - 0 1', wait='board')
        self.assertEqual(len(jaws), 2)
        self.assertLess(max(jaws), cm.WAIT_JAW + 0.05)

    def test_stopped_with_the_jaw_wide_the_next_wait_is_not_as_wide(self):
        arm = self.rig.arm
        q = dict(arm.positions(), gripper=cm.LOOK_JAW)
        for pose in (cm.look_pose(self.measured, q), cm.park_pose(arm, self.measured, q)):
            self.assertEqual(pose['gripper'], cm.WAIT_JAW)
        look = cm.look_pose(self.measured, arm.positions())
        up = cm.park_pose(arm, self.measured, arm.positions())
        full = cb.parse_fen(cb.START)
        self.assertEqual(cm.look_jaw(arm, cm.planning(self.measured), pieces(), full, look, up), cm.LOOK_JAW)
        with mock.patch.object(arm, 'too_close', lambda gaps: (0.001, 'a piece')):
            self.assertIsNone(cm.look_jaw(arm, cm.planning(self.measured), pieces(), full, look, up))

    def test_rest_takes_a_waiting_arm_off_the_board_before_it_lets_go(self):
        self.move('e2e4', '8/8/8/8/8/8/4P3/8 w - - 0 1', wait='board')
        where = []
        self.rig.answers = [('Type go', 'go'),
                            ('release torque', lambda _p: where.append(self.rig.arm.positions()) or '')]
        self.assertEqual(cm.cmd_rest(types.SimpleNamespace(port='/dev/cu.usbmodemTEST')), 0)
        self.assertEqual(len(where), 1)
        self.assertTrue(cm.at_park(where[0]), 'upright, clear of the board, when it asks')

    def test_each_captured_piece_goes_beside_the_ones_before_not_onto_them(self):
        # 2026-12-25: every captured pawn was put down on the same spot, onto the one before.
        first = self.move('e4d5', '8/8/8/3p4/4P1p1/7P/8/8 w - - 0 1', wait='board')
        second = self.move('h3g4', '8/8/8/3P4/6p1/7P/8/8 w - - 0 1', wait='board')
        a, b = (np.array(t['steps'][0]['put_off_mm']) for t in (first, second))
        self.assertGreaterEqual(np.linalg.norm(a - b), cm.CAPTURE_APART * 1000 - 0.2)
        self.assertAlmostEqual(a[2], b[2], delta=0.2, msg='both on the table')
        self.assertNotIn('put_off_mm', second['steps'][1], 'the pawn that captures stays on the board')
        self.assertTrue(any('1 captured before in this game' in s for s in self.rig.said))

    def test_the_captured_pieces_of_this_game_are_read_from_its_trials(self):
        first = (np.array([0.2, -0.19, 0.006]), np.array([0.0, 0.0, 1.0]))
        cm.TRIALS.mkdir(exist_ok=True)

        def trial(n, fen, **step):
            (cm.TRIALS / f'chess-2026-12-25_00000{n}.yaml').write_text(yaml.safe_dump({
                'position_before': fen, 'steps': [{'piece': 'pawn', 'to': 'off the board', **step}]}))
        trial(1, '8/8/8/8/8/8/8/K6k', placed=True)                          # the game before: fewer pieces
        trial(2, '8/pppp4/8/8/8/8/PPPP4/K6k', placed=True)                  # before the spot was kept
        trial(3, '8/ppp5/8/8/8/8/PPPP4/K6k', put_off_mm=[245.0, -190.0, 6.0])   # stopped on the way down
        trial(4, '8/ppp5/8/8/8/8/PPPP4/K6k')                                # a missed grip: nothing there
        got = cm.put_off_before(cb.parse_fen('8/pp6/8/8/8/8/PPPP4/K6k'), first)
        self.assertEqual([[round(float(v) * 1000) for v in p] for p, _, _ in got], [[200, -190, 6], [245, -190, 6]])

    def test_a_whole_games_captured_pieces_have_spots_apart_and_a_full_table_says_so(self):
        arm, board, p = self.rig.arm, cm.planning(self.measured), cm.load_pieces(str(self.pieces_path))
        first = cm.choose_capture_spot(arm, board, p)[0]
        p['put_off'] = []
        for _ in range(8):
            spot = cm.free_spots(arm, board, p, first)[0]
            for other, _, _ in p['put_off']:
                self.assertGreaterEqual(np.linalg.norm(spot[0] - other), cm.CAPTURE_APART - 1e-6)
            f, r, _ = board.local(spot[0])
            self.assertTrue(min(f, r) < -0.5 or max(f, r) > 7.5, 'off the board')
            p['put_off'].append((*spot, 'p'))
        with mock.patch.object(cm, 'plan_grip_at', side_effect=cm.kin.Unreachable('full')):
            self.assertIs(cm.free_spots(arm, board, p, first)[0], first)
        self.assertTrue(any('no free spot left' in s for s in self.rig.said))

    def test_a_spot_the_move_cannot_use_gives_way_to_the_next_any_other_refusal_is_final(self):
        tried = []

        def plan(spot, words=f'cannot put the pawn down on {cm.OFF_SPOT}: no room'):
            tried.append(spot)
            if spot == 1:
                raise cm.MoveRefused(words)
            return spot
        self.assertEqual(cm.on_a_spot([1, 2, 3], plan), 2)
        with self.assertRaisesRegex(cm.MoveRefused, 'on e4'):
            cm.on_a_spot([1, 2], lambda spot: plan(spot, 'cannot pick the pawn on e4'))
        self.assertEqual(tried, [1, 2, 1])

    def test_a_square_too_crowded_for_the_jaws_and_the_next_move_is_made_instead(self):
        # As 2026-12-23 20:09, when f7f5 found no way in between the pawns on e5 and g5.
        fen = '8/8/4k3/4p1P1/4PP2/8/4P2P/8 w - - 0 1'
        refuse, plan_move = [], cm.plan_move

        def crowded(arm, board, pieces_, position, move, *a, **kw):
            if move == 'e2e3':
                refuse.append(move)
                raise cm.MoveRefused('cannot put the pawn down on e3: no room')
            return plan_move(arm, board, pieces_, position, move, *a, **kw)
        # With as many squares wanted in view as until 2026-12-31, the board is not known low over h3 (see the end).
        with mock.patch.object(cm, 'plan_move', crowded), mock.patch.object(bf, 'CLOSE_SQUARES', (8,)):
            trial = self.move('e2e3', fen, wait='board', instead=['h2h3'])
        self.assertEqual(refuse, ['e2e3'])
        self.assertEqual((trial['asked'], trial['move'], trial['outcome']), ('e2e3', 'h2h3', 'done'))
        self.assertIn('no room', trial['refused']['e2e3'])
        self.assertIn('P', cb.parse_fen(trial['position_after'])['h3'])
        self.assertTrue(any(s.strip() == 'INSTEAD of e2e3: h2h3' for s in self.rig.said))
        # Where too few squares are in view to know the board by, that is said, and the pawn is put down (the
        # search crashed there, the pawn still in the jaw).
        self.assertIn('not_found', trial['steps'][0]['down_place']['tries'][0])

    def test_a_bad_start_is_not_taken_for_a_bad_move(self):
        tried = []

        def start(_arm, _board, _pieces, _position, move, *_a, **_kw):
            tried.append(move)
            raise cm.PlanError('out of the rest: the jaw would pass low over the board')
        args = types.SimpleNamespace(pieces=str(self.pieces_path), board=str(self.board_path),
                                     fen='8/8/8/8/8/8/4P2P/8 w - - 0 1', move='e2e4', instead=['h2h3'],
                                     port='/dev/cu.usbmodemTEST', camera=None, plan_only=False,
                                     step=False, no_look=False)
        with mock.patch.object(cm, 'plan_move', start):
            self.assertEqual(cm.cmd_move(args), 1)
        self.assertEqual(tried, ['e2e4'])


class HandedOut(OnTheBoard):
    """The plan in plan.json, which the lab plays before the arm moves (chess_mover.hand_out)."""
    WAIT = 'board'
    AS_PLANNED = {'close_looks': False, 'aim': False}      # nothing on the way moves a grip

    def plan(self):
        return json.loads((cm.OUT / 'plan.json').read_text())

    @staticmethod
    def off_the_way(q, a, b):
        """How far pose q is from the straight way a -> b: rad, in the arm joint furthest off."""
        a, b, q = (np.array([p[n] for n in cm.LOOK] + [p['shoulder_pan']]) for p in (a, b, q))
        s = np.clip((q - a) @ (b - a) / max((b - a) @ (b - a), 1e-12), 0.0, 1.0)
        return np.abs(q - a - s * (b - a)).max()

    def test_before_the_go_it_has_every_leg_the_arm_is_then_sent_along(self):
        at_go, sent = [], []
        self.rig.answers = [('Type go', lambda _prompt: at_go.append(self.plan()) or 'go')]
        move, clock = cm.ChessArm.move, self.rig.clock.monotonic

        def watch(arm, target, *a, **kw):
            began = clock()
            reached = move(arm, target, *a, **kw)
            sent.append((dict(arm.goal), clock() - began))
            return reached
        with mock.patch.object(cm.ChessArm, 'move', watch):
            trial = self.move('e4d5', '8/8/8/3p4/4P1p1/7P/8/8 w - - 0 1', measure=True, **self.AS_PLANNED)
        plan, = at_go
        self.assertEqual([leg['say'] for leg in plan['legs'] if 'straight above' in leg['say']],
                         ['The camera straight above the pawn, for a picture of where it landed'], 'none off the board')
        self.assertEqual((plan['move'], plan['after_look']), ('e4d5', False))
        self.assertEqual(plan['position'], {'d5': 'p', 'e4': 'P', 'g4': 'p', 'h3': 'P'})
        # Each leg in its turn, as fast as planned; the small pushes between them are the arm's own. 0.07 rad:
        # what a joint lacked of its goal is sent on with it, LACK_MOST at most.
        arm, n, before = self.rig.arm, 0, plan['start']
        for leg in plan['legs']:
            jaw = None                                   # as it was, or on the piece it holds
            if leg['to']['gripper'] != before['gripper']:
                jaw = arm.closed_rad if 'grip' in leg else leg['to']['gripper'] - arm.jaws.zero
            i = next((i for i, (goal, _) in enumerate(sent) if i >= n
                      and self.off_the_way(goal, leg['to'], leg['to']) < 0.07
                      and (jaw is None or abs(goal['gripper'] - jaw) < 0.01)), None)
            self.assertIsNotNone(i, f'never sent: {leg}')
            if i == n and not {'grip', 'let_go'} & set(leg):   # (it is sent to close all the way, and comes back from there)
                self.assertAlmostEqual(sent[i][1], leg['s'] + plan['settle_s'], delta=0.15, msg=leg['say'])
            n, before = i + 1, leg['to']
        self.assertEqual(n, len(sent), 'the last leg is the last move')
        ways = list(zip([plan['start']] + [leg['to'] for leg in plan['legs']], [leg['to'] for leg in plan['legs']]))
        for goal, _ in sent:
            self.assertLess(min(self.off_the_way(goal, a, b) for a, b in ways), 0.07, 'a move that is not in the plan')
        self.assertEqual([(s['piece'], s['from'], s['to']) for s in plan['steps']],
                         [('p', 'd5', None), ('P', 'e4', 'd5')])
        # Drawn so, each piece is gripped where it stands and let go where it goes, on the real board's
        # height, though the plan has the board ARM_LOW up; and the one taken stands on the table.
        board = cb.Board.from_record(plan)
        self.assertAlmostEqual(board.centre[2], 0.012, places=5)
        for k, step in enumerate(plan['steps']):
            for does, gap, stands in (('grip', step['gap'], board.centre_of(step['from'])),
                                      ('let_go', 0.0, np.array(step['stands']) + [0, 0, cm.DROP])):
                leg = next(leg for leg in plan['legs'] if leg.get(does) == k)
                pose = arm.pose(leg['to'])
                grip = pose[:3, 3] + pose[:3, :3] @ (np.array(step['held']) - [gap, 0, 0])
                self.assertLess(np.linalg.norm(grip - [0, 0, step['foot']] - stands), 0.0015, (step['from'], does))
        self.assertAlmostEqual(plan['steps'][0]['stands'][2], 0.0, places=4)
        np.testing.assert_allclose(plan['steps'][1]['stands'], board.centre_of('d5'), atol=1e-5)
        # The next one has the piece this one took beside the board.
        put = np.array(trial['steps'][0]['put_off_mm']) / 1000 - [0, 0, cm.ARM_LOW]
        self.move('h3g4', '8/8/8/3P4/6p1/7P/8/8 w - - 0 1', plan_only=True, **self.AS_PLANNED)
        off, = self.plan()['off']
        self.assertEqual(off['piece'], 'p')
        np.testing.assert_allclose(off['stands'], put, atol=2e-4)

    def test_it_is_made_again_where_the_look_finds_the_board_moved(self):
        self.move('e2e4', '8/8/8/8/8/8/4P3/8 w - - 0 1', **self.AS_PLANNED)
        self.assertFalse(self.plan()['after_look'], 'the board where it was')
        self.truth = bf.slid(self.measured, 0.005, -0.004, math.radians(1.0))
        self.move('e4e5', '8/8/8/8/4P3/8/8/8 w - - 0 1', **self.AS_PLANNED)
        plan = self.plan()
        self.assertTrue(plan['after_look'])
        self.assertLess(cm.furthest_mm(cb.Board.from_record(plan), self.truth), 1.0)

    def test_a_move_that_is_not_made_leaves_none_and_one_that_cannot_be_written_stops_no_move(self):
        fen = '8/8/8/8/8/8/4P3/8 w - - 0 1'
        self.move('e2e4', fen, plan_only=True)
        self.assertEqual(self.plan()['move'], 'e2e4')

        def refused(*_a, **_kw):
            raise cm.MoveRefused('no room')
        with mock.patch.object(cm, 'plan_move', refused):
            self.move('e2e3', fen, code=1)
        self.assertFalse((cm.OUT / 'plan.json').exists(), 'the plan of the move before')
        (cm.OUT / 'plan.json/in the way').mkdir(parents=True)
        self.move('e2e4', fen, plan_only=True)
        self.assertTrue(any('no plan for the lab' in s for s in self.rig.said))


class OntoTheKing(OnTheBoard):
    """
    The jaws brought down round a king where it stands on its square, midway between them. 2026-12-27: sent to
    the square's middle, the fixed jaw came down on it, or the person at the arm moved it aside by hand.
    """

    WAIT = 'board'
    FEN = '8/4k3/8/8/8/8/8/8 b - - 0 1'

    def king(self, toward_h, toward_8):
        """A king on e7, so far (mm) off its middle, and the arm 8 mm off as over the real board."""
        self.error = np.eye(4)
        self.error[:3, 3] = (-0.007, 0.004, 0.0)
        self.pawns = Pawns(self, kind='king', dark=('e7',), e7=(toward_h, toward_8))

    def test_a_king_off_its_square_s_middle_is_midway_between_the_jaws_as_they_come_down(self):
        self.king(4.0, 1.5)
        trial = self.move('e7e6', self.FEN)
        self.assertEqual(trial['outcome'], 'done')
        step, plan = trial['steps'][0], trial['plan'][0]
        seen = step['near_pick']['tries'][0]
        self.assertLess(math.dist(seen['stands']['off_mm'], (4.0, 1.5)), 1.0, seen)
        self.assertNotIn('rim', seen['stands'])
        ((along, across),) = self.pawns.closed
        self.assertLess(max(abs(along), abs(across)), 1.5, 'mm from midway between the open jaws')
        self.assertEqual((plan['gap_mm'], step['down_pick']['tries'][0]['gap_mm']), (5.5, 5.5))
        # Levelled over it before it goes down: the jaws are round it already 15 mm over the grip.
        self.assertLessEqual(step['level_pick_mm'][-1], cm.HAND_KEEP_MM)
        # That far it stood off its square, the arm did not: the next picks there are aimed by the arm's part alone.
        (pick,) = [s for s in cm.aim_samples() if s['which'] == 'pick']
        np.testing.assert_allclose(pick['pinch'] * 1000, -self.error[:2, 3] * 1000, atol=1.2)
        self.assertLess(np.linalg.norm((self.pawns.men[0]['middle'] - self.middle_of('e6'))[:2]) * 1000, 2.0)

    def test_moved_by_hand_down_at_it_the_king_s_own_way_off_its_square_is_not_learned_as_the_arm_s(self):
        self.king(4.0, 1.5)
        self.rig.answers.append(('[by hand:', (lambda left: lambda prompt: left.pop(0) if left else '')(['h 1'])))
        trial = self.move('e7e6', self.FEN, correct=True)
        self.assertEqual(trial['outcome'], 'done')
        path = sorted(cm.TRIALS.glob('chess-*.yaml'))[-1]
        trial['steps'][0]['aim']['pick'].pop('pinch_mm')             # the camera saw nothing down there
        path.write_text(yaml.safe_dump(trial))
        (pick,) = [s for s in cm.aim_samples() if s['which'] == 'pick']
        self.assertTrue(pick['by_hand'])
        # Where the hand left it, less where the king stood: the arm's 8 mm, and the hand's 1 toward h.
        want = -self.error[:2, 3] * 1000 + self.truth.file_axis[:2]
        np.testing.assert_allclose(pick['landed'] * 1000, want, atol=1.5)

    def test_a_king_missed_is_looked_for_again_where_it_was_pushed_and_gripped(self):
        # 2026-12-28 01:06, e3: the jaw closing beside it pushed it 4 mm, and closed on nothing where it had been.
        self.king(1.0, -1.0)
        self.pawns.refuse = 1
        trial = self.move('e7e6', self.FEN)
        self.assertEqual(trial['outcome'], 'done')
        step = trial['steps'][0]
        (again,), before = step['again'], step['near_pick']['tries'][0]
        (look,) = again['near_pick']['tries']
        self.assertGreater(math.dist(look['stands']['off_mm'], before['stands']['off_mm']), 4.0, 'it was pushed 5 mm')
        self.assertGreater(look['moved_mm'], 4.0)
        self.assertNotEqual(look['picture'], before['picture'], 'the first look keeps its own')
        self.assertIn('jaw_hold', again)
        self.assertEqual(len(self.pawns.closed), 2)
        self.assertLess(max(abs(v) for v in self.pawns.closed[1]), 1.5, 'mm from midway between the open jaws')
        # Of the arm it learns the arm's own error, as before, and none of the push.
        (pick,) = [s for s in cm.aim_samples() if s['which'] == 'pick']
        np.testing.assert_allclose(pick['pinch'] * 1000, -self.error[:2, 3] * 1000, atol=1.2)
        self.assertWaiting()

    def test_a_king_knocked_over_is_not_gone_after_and_the_arm_waits_over_the_board(self):
        self.king(0.0, 0.0)
        self.pawns.refuse, self.pawns.falls = 1, True
        trial = self.move('e7e6', self.FEN, code=1)
        self.assertIn('missed the king on e7', trial['outcome'])
        self.assertIn('Did it fall over?', trial['outcome'])
        self.assertEqual(len(self.pawns.closed), 1)
        self.assertWaiting()

    def seen_unsurely(self):
        """The camera sees the king there, but not surely where: as on e3, 2026-12-28 01:06."""
        patcher = mock.patch.object(cm, 'stands_at', lambda *_a, **_kw: {'not_found': 'as on e3', 'unsure': True})
        patcher.start()
        self.addCleanup(patcher.stop)

    def test_a_king_not_seen_surely_is_gone_down_to_on_the_middle_and_missed_as_the_board_says_down_there(self):
        self.king(0.0, 0.0)
        self.seen_unsurely()
        arm, top = self.rig.arm, self.measured.centre[2]

        def error(q):
            """Off by 4.5 mm along the fingers, only low over the board: what the look from above does not see."""
            e = np.eye(4)
            low = float(np.clip((0.075 - (arm.tool_at(q)[2] - top)) / 0.02, 0.0, 1.0))
            way = arm.pose(q)[:3, 1] * (1, 1, 0)
            e[:3, 3] = 0.0045 * low * way / np.linalg.norm(way)
            return e
        self.error, self.pawns.push = error, 0.0
        trial = self.move('e7e6', self.FEN)
        self.assertEqual(trial['outcome'], 'done', self.pawns.closed)
        step = trial['steps'][0]
        self.assertEqual(step['near_pick']['tries'][0]['stands'], {'not_found': 'as on e3', 'unsure': True})
        self.assertNotIn('piece_mm', step['aim']['pick'])
        first, second = self.pawns.closed
        self.assertGreater(abs(first[0]), 3.6, 'missed')
        self.assertLess(abs(second[0]), 2.0)
        self.assertAlmostEqual(step['again'][0]['near_pick']['by_the_board_mm'], 4.5, delta=1.2)

    def by_hand_down_there(self, *moves):
        left = list(moves)
        self.rig.answers.append(('[by hand:', lambda prompt: left.pop(0) if left and 'about to close' in prompt else ''))

    def test_missed_where_a_hand_put_it_the_king_is_gone_to_where_it_is_seen_or_else_there_again(self):
        self.king(0.0, 0.0)
        self.pawns.refuse, self.pawns.push = 1, 0.0
        self.by_hand_down_there('h 3')
        self.assertEqual(self.move('e7e6', self.FEN, correct=True)['outcome'], 'done')
        first, second = self.pawns.closed
        self.assertGreater(max(abs(v) for v in first), 1.8)
        self.assertLess(max(abs(v) for v in second), 1.2, 'seen: midway between the jaws')

    def test_missed_where_a_hand_put_it_and_not_seen_surely_the_king_is_gone_down_to_there_again(self):
        self.king(0.0, 0.0)
        self.seen_unsurely()
        self.pawns.refuse, self.pawns.push = 1, 0.0
        self.by_hand_down_there('h 3')
        self.assertEqual(self.move('e7e6', self.FEN, correct=True)['outcome'], 'done')
        first, second = self.pawns.closed
        self.assertGreater(max(abs(v) for v in first), 1.8)
        np.testing.assert_allclose(second, first, atol=1.0)

    def test_a_king_there_is_no_way_down_round_is_told_in_the_question_and_not_gone_down_on_unasked(self):
        def blocked(_looks, _arm, _plan, _k, p, *_a, **_kw):
            return p, None, 'over e7 -> down: the gripper comes 1 mm from the pawn on d7'
        self.king(0.0, 0.0)
        with mock.patch.object(cm.NearLooks, 'moved', blocked):
            trial = self.move('e7e6', self.FEN, code=1)
            self.assertEqual(self.pawns.closed, [])
            self.assertIn('cannot bring the jaws down round the king on e7: it stands 8 mm from where they would '
                          'close, and over e7 -> down: the gripper comes 1 mm from the pawn on d7', trial['outcome'])
            self.assertWaiting()
            self.rig.answers.append(('[by hand:', 'stop'))
            self.assertEqual(self.move('e7e6', self.FEN, code=1, step=True)['outcome'],
                             'stopped by the person at the arm')
        self.assertEqual(self.pawns.closed, [])
        over = [p for p in self.rig.asked if 'about to go down' in p]
        self.assertEqual(len(over), 1)
        self.assertIn('The jaw is 8 mm off the king on e7 (over e7 -> down: the gripper comes 1 mm from the pawn on '
                      'd7), about to go down', over[0])


class OverAPiece(unittest.TestCase):
    """What a look from over a piece moves, the board found in it as the test says, and no arm."""

    BOARD = ((0.26313, 0.00878), (0.02171, 0.99976))         # as the look before found it, 2026-12-23
    KING = 'rnbq1bnr/ppppk1pp/8/4p3/4P3/8/PPPP1PPP/RNBQKBNR'

    def setUp(self):
        self.said, self.arm, self.pieces = quiet(self), planner(), cm.load_pieces()
        (x, y), (fx, fy) = self.BOARD
        self.board = cm.planning(cb.Board(np.array([x, y, 0.025]), np.array([fx, fy, 0.0]), np.array([-fy, fx, 0.0]),
                                          np.array([0.0, 0.0, 1.0]), 0.0254))
        for target, name, value in ((cm, 'be_over', lambda *a, **k: None),
                                    (cm.NearLooks, 'clear_of_fingers', lambda *a: None)):
            patcher = mock.patch.object(target, name, value)
            patcher.start()
            self.addCleanup(patcher.stop)

    PLANS = {}

    def plan(self, move, fen=KING):
        """The move planned, as nothing has been looked at yet (each planned once)."""
        if (move, fen) not in self.PLANS:
            look = cm.look_pose(self.board, dict({n: 0.0 for n in self.arm.names}, **cm.PARK))
            self.PLANS[move, fen] = cm.plan_move(self.arm, self.board, self.pieces, cb.parse_fen(fen), move, dict(look),
                                                 look=look)
        plan = self.PLANS[move, fen]
        return dict(plan, steps=[dict(p) for p in plan['steps']])

    def off(self, toward_h, toward_8):
        """mm on the board, as metres in the base frame."""
        return (toward_h * self.board.file_axis + toward_8 * self.board.rank_axis) / 1000

    def look(self, plan, arm_off, stands, asked=False):
        """
        over() at the plan's pick: the camera has the board `arm_off` (mm) from where the arm has it, the piece
        `stands` (mm, or why it is not seen) off its square's middle. Returns (the step, its looks, the NearLooks).
        """
        near = cm.NearLooks(types.SimpleNamespace(), self.pieces, None, cm.Aim([]))
        near.asking = asked
        found = {'how': 'as the test says', 'rms_mm': 0.2,
                 'stands': {'not_found': stands} if isinstance(stands, str) else {'off_mm': list(stands), 'score': 2.0}}
        seen = cm.translated(self.board, self.off(*arm_off))
        p = near.aim(self.arm, plan, 0, plan['steps'][0])
        with mock.patch.object(cm, 'near_look', lambda *a, **k: (seen, dict(found), pathlib.Path('over.png'))):
            p, got = near.over(self.arm, plan, 0, p, 'pick')
        return p, got['tries'], near

    def went(self, plan, p):
        """How far the grip went from where the plan had it, mm toward h, toward 8."""
        at = []
        for one in (plan, p):
            self.arm.use_grip(cm.step_grip(one, 'pick'))
            at.append(self.arm.pinch_at(one['pick']['pinch']))
        off = (at[1] - at[0]) * 1000
        return float(off @ self.board.file_axis), float(off @ self.board.rank_axis)

    def test_the_grip_goes_onto_the_king_and_the_pieces_beside_it_stay_where_the_board_has_them(self):
        plan = self.plan('e7e6')
        first = plan['steps'][0]
        p, tries, _ = self.look(plan, (-2.0, 3.0), (3.0, 1.0))
        np.testing.assert_allclose(self.went(first, p), (1.0, 4.0), atol=0.4)
        self.assertEqual(tries[0]['stands'], {'off_mm': [3.0, 1.0], 'score': 2.0})
        # The arm is off by the board's 3.6 mm, for d7 and d8 as for e7. The king's own 3.2 mm are not theirs.
        beside = p['board_pick'].centre - self.board.centre
        np.testing.assert_allclose(beside, self.off(-2.0, 3.0), atol=1e-6)
        np.testing.assert_allclose(p['aim']['pick']['piece'], self.off(3.0, 1.0), atol=1e-9)
        np.testing.assert_allclose(cm.aim_record(p['aim'])['pick']['piece_mm'], self.off(3.0, 1.0)[:2] * 1000,
                                   atol=0.06)
        self.assertEqual(tries[1]['aim_off_mm'], 0.0, 'looked at again from over it: nothing left to move')

    def test_a_piece_seen_near_enough_midway_is_left_and_one_not_seen_is_taken_to_be_on_its_square_s_middle(self):
        plan = self.plan('e7e6')
        first = plan['steps'][0]
        p, tries, _ = self.look(plan, (0.0, 0.0), (1.0, 0.5))
        self.assertEqual((len(tries), 'moved_mm' in tries[0]), (1, False), 'under PIECE_KEEP')
        p, tries, _ = self.look(plan, (-3.0, 2.0), 'nothing on e7 looks enough like its foot (0.9, 1.5 wanted)')
        np.testing.assert_allclose(self.went(first, p), (-3.0, 2.0), atol=0.4)
        self.assertNotIn('piece', p['aim']['pick'])
        self.assertTrue(any('taken to be its middle' in s for s in self.said))

    def test_other_pieces_than_the_king_are_only_recorded_there_are_no_pictures_to_try_it_on(self):
        plan = self.plan('d6d5', '4k3/8/3q4/8/8/8/8/4K3')
        first = plan['steps'][0]
        p, tries, _ = self.look(plan, (0.0, 0.0), (4.0, 0.0))
        self.assertEqual(tries[0]['stands']['off_mm'], [4.0, 0.0])
        np.testing.assert_allclose(self.went(first, p), (0.0, 0.0), atol=0.05)
        self.assertNotIn('piece', p['aim']['pick'])

    def test_each_look_at_a_square_goes_on_from_where_the_one_before_found_the_board_turned_as_it_was(self):
        for which, square in (('pick', 'e7'), ('place', 'e6')):
            plan, looks = self.plan('e7e6'), []
            near = cm.NearLooks(types.SimpleNamespace(), self.pieces, None, cm.Aim([]))
            p = near.aim(self.arm, plan, 0, plan['steps'][0])
            turned = cv2.Rodrigues(np.array([0.0, 0.0, math.radians(3)]))[0]

            def look(_arm, _eye, _board, at, _folder, name, *_, last=None, board=self.board, square=square, **how):
                self.assertEqual(at, square)
                # Turned 3 deg about that square, and 6 mm aside: where the arm is brought to by the first look.
                middle = board.centre_of(square) + self.off(6.0, 0.0)
                seen = cb.Board(middle + turned @ (board.centre - board.centre_of(square)), turned @ board.file_axis,
                                turned @ board.rank_axis, board.up, board.square)
                looks.append((name, last, seen))
                return seen, {'how': 'as the test says', 'rms_mm': 0.2}, pathlib.Path('look.png')

            def there(plan=plan, which=which):
                return dict(plan['steps'][0][which]['pinch'], gripper=0.2)          # where the look before had it go
            with (mock.patch.object(cm, 'near_look', look), mock.patch.object(cm, 'nudge', lambda *a, **k: 0.0),
                  mock.patch.object(self.arm, 'positions', there)):
                p, _ = near.over(self.arm, plan, 0, p, which)
                near.board_down(self.arm, plan, 0, p, which)
            self.assertEqual([name for name, _, _ in looks],
                             [f'0-{which}-{square}-0', f'0-{which}-{square}-1', f'0-{which}-{square}-down'])
            self.assertIsNone(looks[0][1])
            for (_, _, before), (name, last, _) in zip(looks, looks[1:]):
                self.assertIs(last, before, name)
            self.assertIs(plan['steps'][0][f'seen_{which}'], looks[-1][2], 'for the picture of where it landed too')

    def test_with_no_way_to_move_it_the_pieces_beside_it_are_still_where_the_camera_saw_them(self):
        plan = self.plan('e7e6')
        with mock.patch.object(cm.NearLooks, 'moved', lambda _l, _a, _p, _k, p, *a, **k: (p, None, 'no way')):
            p, _, near = self.look(plan, (-2.0, 1.0), (4.0, 0.0), asked=True)
            np.testing.assert_allclose(p['board_pick'].centre - self.board.centre, self.off(-2.0, 1.0), atol=1e-6)
            self.assertIsNone(near.short, 'under PIECE_LEFT: it goes down')
            _, _, near = self.look(self.plan('e7e6'), (-4.0, 1.0), (-4.0, 1.0), asked=True)
            self.assertEqual(near.short, '8 mm off the king on e7 (no way)')
            with self.assertRaisesRegex(cm.EmptyJaw, 'the king on e7: it stands 8 mm from where they would close'):
                self.look(self.plan('e7e6'), (-4.0, 1.0), (-4.0, 1.0))
            # Close enough to the king, but a pawn is found where the jaws come down.
            with mock.patch.object(cm, 'room_round', return_value={'clear_m': 0.0, 'clear_of': 'd7', 'gaps': []}):
                with self.assertRaisesRegex(cm.EmptyJaw, 'the king on e7: they would come down on a piece beside it'):
                    self.look(self.plan('e7e6'), (-2.0, 1.0), (0.0, 0.0))

    def test_the_arm_off_one_way_and_the_king_the_other_it_is_planned_round_the_pieces_beside_it_again(self):
        # Then the jaws are over the king as they are, but the pieces beside it are not where they were planned round.
        plan = self.plan('e7e6')
        p, tries, _ = self.look(plan, (-3.0, -1.0), (3.0, 1.0))
        self.assertLess(tries[0]['aim_off_mm'], 0.2)
        self.assertEqual(len(tries), 2)
        np.testing.assert_allclose(p['board_pick'].centre - self.board.centre, self.off(-3.0, -1.0), atol=1e-6)
        # With no way to plan it so, gone down to as it is unless they would come down on one of them.
        with mock.patch.object(cm.NearLooks, 'moved', lambda _l, _a, _p, _k, p, *a, **k: (p, None, 'too near d7')):
            for clear_m, short in ((0.003, None), (0.0, 'over the king on e7, but would come down on a piece beside '
                                                       'it (too near d7)')):
                with mock.patch.object(cm, 'room_round', return_value={'clear_m': clear_m}):
                    _, _, near = self.look(self.plan('e7e6'), (-3.0, -1.0), (3.0, 1.0), asked=True)
                self.assertEqual(near.short, short)

    def again(self, plan, p, near, arm_off, stands):
        """after_miss() from there, the camera over it having the board `arm_off` and the king `stands` as look() does."""
        found = {'how': 'as the test says', 'rms_mm': 0.2,
                 'stands': dict(stands) if isinstance(stands, dict) else {'off_mm': list(stands), 'score': 2.0}}
        seen = cm.translated(self.board, self.off(*arm_off))
        with mock.patch.object(cm, 'near_look', lambda *a, **k: (seen, dict(found), pathlib.Path('again.png'))):
            return near.after_miss(self.arm, plan, 0, p, 1)

    def test_missed_the_grip_goes_onto_the_king_where_it_stands_now_the_arm_off_as_seen_down_there(self):
        # What the look down there saw the arm off by there, more than over it; what was learned before of that, and
        # of where hands put the jaw right near there; and how much further than from above it goes for the arm.
        learned = (1.0, 0.5), (0.5, 1.5)
        for more, before, gone_by in (((2.0, -1.0), None, (2.0, -1.0)),
                                      ((2.0, -1.0), learned, (2.5, 0.5)),
                                      (None, None, (0.0, 0.0)),            # the board not seen down there
                                      (None, learned, (1.0, 0.5)),
                                      ((9.0, 0.0), None, (0.0, 0.0))):     # hardly to be believed
            plan = self.plan('e7e6')
            first = plan['steps'][0]
            p, _, near = self.look(plan, (-2.0, 3.0), (3.0, 1.0))
            aim = p['aim']['pick']
            if more is not None:
                aim['pinch'] = aim['hover'] + self.off(*more)
            if before is not None:
                aim['expect'], aim['down_expect'] = (self.off(*v) for v in before)
            p, got = self.again(plan, p, near, (-2.0, 3.0), (-1.0, 2.0))
            arm = np.array((-2.0, 3.0)) + gone_by
            np.testing.assert_allclose(self.went(first, p), arm + (-1.0, 2.0), atol=0.4, err_msg=str(more))
            # The jaw pushed the king, and not the pieces beside it.
            np.testing.assert_allclose(p['board_pick'].centre - self.board.centre, self.off(*arm), atol=1e-4)
            np.testing.assert_allclose(aim['piece'], self.off(-1.0, 2.0), atol=1e-9)
            self.assertIs(plan['steps'][0], p)
            self.assertIn('moved_mm', got['tries'][0])

    def test_missed_and_not_seen_there_any_more_it_stops_but_not_for_a_king_it_never_saw(self):
        gone = {'not_found': 'nothing on e7 looks enough like its foot (0.4, 1.5 wanted)'}
        plan = self.plan('e7e6')
        p, _, near = self.look(plan, (0.0, 0.0), (0.0, 0.0))
        with self.assertRaisesRegex(cm.EmptyJaw, 'missed the king on e7: nothing in the jaw, and the camera does not '
                                                 'see it standing there any more. Did it fall over'):
            self.again(plan, p, near, (0.0, 0.0), gone)
        plan = self.plan('e7e6')
        p, _, near = self.look(plan, (0.0, 0.0), gone['not_found'])
        self.assertIs(self.again(plan, p, near, (0.0, 0.0), gone)[0], p, 'down there again, as it was')

    def test_missed_and_pushed_too_far_off_its_square_it_stops_and_says_that_it_did_not_fall(self):
        far = {'not_found': 'it looks to stand 9 mm from the middle of e7', 'too_far': True}
        for before in ((0.0, 0.0), 'nothing on e7 looks enough like its foot (0.9, 1.5 wanted)'):
            plan = self.plan('e7e6')
            p, _, near = self.look(plan, (0.0, 0.0), before)
            with self.assertRaisesRegex(cm.EmptyJaw, 'missed the king on e7: nothing in the jaw, and it looks to stand '
                                                     '9 mm from the middle of e7 now$'):
                self.again(plan, p, near, (0.0, 0.0), far)

    def test_missed_and_no_way_down_to_where_the_king_stands_now_it_is_not_gone_down_to(self):
        plan = self.plan('e7e6')
        p, _, near = self.look(plan, (0.0, 0.0), (0.0, 0.0))
        with mock.patch.object(cm.NearLooks, 'moved', lambda _l, _a, _p, _k, p, *a, **k: (p, None, 'no way')):
            with self.assertRaisesRegex(cm.EmptyJaw, 'the king on e7: it stands 6 mm from where they would close, '
                                                     'and no way'):
                self.again(plan, p, near, (0.0, 0.0), (6.0, 0.0))

    def test_two_pictures_that_put_it_apart_are_not_gone_by(self):
        feet = [{'off_mm': [1.0, 1.0], 'score': 2.0}, {'off_mm': [1.4, 1.2], 'score': 2.1}, {'off_mm': [4.0, 1.0]}]
        eye = types.SimpleNamespace(k=None, d=None)

        def seen(*which):
            with mock.patch.object(bf, 'find_foot', side_effect=[feet[n] for n in which]):
                return cm.stands_at(eye, [(None, None, None)] * len(which), 'e7', {}, None)
        self.assertEqual(seen(0, 1)['off_mm'], [1.2, 1.1])
        self.assertIn('3.0 mm apart', seen(0, 2)['not_found'])
        self.assertTrue(seen(0, 2)['unsure'], 'it is there')
        feet += [bf.Unsure('not surely where'), bf.TooFar('9 mm off'), bf.NotFound('nothing there')]
        self.assertEqual(seen(0, 3), {'not_found': 'not surely where', 'unsure': True})
        self.assertEqual(seen(4), {'not_found': '9 mm off', 'too_far': True})
        self.assertEqual(seen(5), {'not_found': 'nothing there'})
        self.assertEqual([cm.foot_there(seen(n)) for n in (0, 3, 4, 5)], [True, True, True, False])

    def test_over_a_tall_piece_the_jaw_is_seen_over_where_it_will_close(self):
        # Up there the arm is aside of its joints by another amount than down at the piece (12-27: up to 6 mm).
        plan = self.plan('e7e6')
        p, up = plan['steps'][0], self.board.up
        p['aim'] = {'pick': {'shift': np.zeros(3), 'expect': self.off(1.0, -3.0), 'down_expect': None}}
        new = cm.seen_over(self.arm, plan, 0, p)
        moved = self.arm.tool_at(new['pick']['hover']) - self.arm.tool_at(p['pick']['hover'])
        np.testing.assert_allclose(cm.flat(moved, up), -self.off(1.0, -3.0), atol=3e-4)
        self.assertEqual(new['pick']['pinch'], p['pick']['pinch'])
        self.assertIs(plan['steps'][0], new)
        for far in (None, self.off(0.2, 0.0), self.off(5.0, 5.0)):     # not known, nothing much, too much to be that
            p['aim']['pick']['expect'] = far
            self.assertIs(cm.seen_over(self.arm, plan, 0, p), p)
        real = self.pieces['pieces']
        self.assertEqual({n for n in real if cm.tall(real[n])}, {'king', 'queen', 'bishop', 'knight'})


class Gripping(OnTheBoard):
    """A pawn gripped: corrected, looked at again, missed and tried again, lost (the real misses of 2026-12-23)."""

    WAIT = 'board'
    FEN = '8/8/8/8/8/8/4P3/8 w - - 0 1'

    def stick(self):
        patcher = mock.patch.object(fa.FakeArm, '_step', sticking(STUCK, SHORT))
        patcher.start()
        self.addCleanup(patcher.stop)

    def test_joints_that_stick_end_where_they_were_sent_by_coming_down_not_by_being_sent_on(self):
        self.stick()
        arm, board = self.rig.arm, cm.planning(self.truth)
        plan = cm.plan_move(arm, board, pieces(), cb.parse_fen(self.FEN), 'e2e4', cm.check_start(arm))
        p = plan['steps'][0]
        arm.use_grip(cm.grip_offset(p['sizes'], False))
        hover, pinch = p['pick']['hover'], p['pick']['pinch']

        def off():
            return float(np.linalg.norm(arm.pinch_at(arm.positions()) - arm.pinch_at(pinch))) * 1000
        arm.arm_on()
        arm.move(plan['tuck'], clip=False)
        arm.move({arm.gripper: p['pick']['jaw']})
        arm.move(hover)
        arm.move(pinch, careful=True)
        self.assertGreater(off(), 2.0, 'as before: short of where it was sent')
        arm.move(hover)
        cm.be_over(arm, hover, cm.way_over(arm, plan, 0, p, 'pick'), 'over e2')
        self.assertLess(abs(arm.positions()['shoulder_pan'] - hover['shoulder_pan']), cm.PAN_KEEP * 1.5)
        lack = cm.come_down(arm, hover, pinch)
        self.assertGreater(max(abs(v) for v in lack.values()), 0.5)
        self.assertLess(off(), 1.5, 'come down, sent on by what the joints lacked')

    def test_a_pawn_off_its_square_is_gripped_the_first_time_though_the_joints_stick(self):
        self.stick()
        self.error = np.eye(4)
        self.error[:3, 3] = (-0.007, 0.004, 0.0)
        self.pawns = Pawns(self, e2=(3.0, 2.0))
        trial = self.move('e2e4', self.FEN)
        self.assertEqual(trial['outcome'], 'done')
        self.assertNotIn('again', trial['steps'][0], (self.pawns.closed, trial['steps'][0].get('again')))
        ((along, _across),) = self.pawns.closed
        self.assertLess(abs(along - cm.GRIP_ALONG * 1000), cm.GRIP_KEEP * 1000)
        # Set down on its square, if up to 5 mm off its middle: moved a little for the look down there, joints that
        # stick go too far (this pretend arm, a dozen ways off: 0.4 to 5.3 mm, however the pawn was gripped).
        self.assertLess(np.linalg.norm((self.pawns.men[0]['middle'] - self.middle_of('e4'))[:2]), cb.SQUARE / 4)
        self.assertWaiting()

    def by_hand(self, *steps, above=()):
        """
        Answers at the arm: `above` over the piece, then each of `steps` the first time it asks
        down at the pick, then the place.
        """
        over = list(above)
        left = [list(s) for s in steps]

        def reply(prompt):
            if 'about to go down' in prompt:
                return over.pop(0) if over else ''
            if left and left[0]:
                return left[0].pop(0)
            if left:
                left.pop(0)
            return ''
        self.rig.answers.append(('[by hand:', reply))

    def landed(self, square):
        man = next(m for m in self.pawns.men if not m['held'])
        off = (man['middle'] - self.middle_of(square))[:2] * 1000
        return float(off @ self.truth.file_axis[:2]), float(off @ self.truth.rank_axis[:2])

    def test_a_piece_moved_by_hand_lands_there_and_the_next_ones_near_are_aimed_there(self):
        self.pawns = Pawns(self, e2=(0.0, 0.0))
        self.by_hand([], ['h 2', 'h 2'])
        trial = self.move('e2e4', self.FEN, correct=True)
        self.assertEqual(trial['outcome'], 'done')
        kept = trial['steps'][0]['by_hand']
        self.assertEqual((kept['pick']['moves'], kept['place']['moves']), ([], [['h', 2.0], ['h', 2.0]]))
        self.assertAlmostEqual(self.landed('e4')[0], 4.0, delta=1.5)
        (sample,) = [s for s in cm.aim_samples() if s['by_hand']]
        self.assertEqual(sample['which'], 'place')
        # Not asked now: it goes there by itself as far as one hand's 4 mm a square away count, the camera's look down
        # not undoing it.
        self.rig.answers.pop()
        after = self.move('e4e5', '8/8/8/8/4P3/8/8/8 w - - 0 1')
        self.assertEqual(after['outcome'], 'done')
        self.assertNotIn('by_hand', after['steps'][0])
        share = after['steps'][0]['aim']['place']['down_share']
        self.assertAlmostEqual(share, 0.41, delta=0.05)
        self.assertAlmostEqual(self.landed('e5')[0], 4.0 * share, delta=cm.DOWN_KEEP * 1000)
        self.assertLess(abs(self.landed('e5')[1]), cm.DOWN_KEEP * 1000)

    def test_a_grip_moved_by_hand_is_learned_too_and_a_move_into_the_board_refused(self):
        self.pawns = Pawns(self, e2=(0.0, 0.0))
        self.by_hand(['down 5', 'down 5', 'up 5', '8 1.5'])
        trial = self.move('e2e4', self.FEN, correct=True)
        self.assertEqual(trial['outcome'], 'done')
        kept = trial['steps'][0]['by_hand']['pick']
        self.assertTrue(any('not moved 5 mm down' in s for s in self.rig.said))
        self.assertEqual((kept['moves'], kept['held']), ([['down', 5.0], ['up', 5.0], ['8', 1.5]], True))
        toward_8 = float(np.array(kept['moved_mm'])[:2] @ self.truth.rank_axis[:2])
        self.assertAlmostEqual(toward_8, 1.5, delta=1.0)
        (sample,) = [s for s in cm.aim_samples() if s['by_hand']]
        self.assertEqual(sample['which'], 'pick')
        # The jaws close on a piece as well 4 mm off either way: where a person leaves them says little of the arm.
        share = {w: cm.Aim([dict(sample, which=w)]).guess(w, sample['at'])['down_share'] for w in ('pick', 'place')}
        self.assertAlmostEqual(share['pick'], 0.2, delta=0.01)
        self.assertAlmostEqual(share['place'], 0.5, delta=0.01, msg='where a piece is let go is where it stands')

    def test_lined_up_by_hand_from_above_it_goes_straight_down_and_learns_it_once_it_holds(self):
        self.stick()                      # up there the jaw hangs short of where it was sent
        self.pawns = Pawns(self, e2=(0.0, 0.0))
        arm, over = self.rig.arm, []
        real = cm.come_down

        def down(arm, hover, pinch, straight=False):
            at = arm.pinch_at(arm.positions())
            lack = real(arm, hover, pinch, straight)
            over.append((straight, float(np.linalg.norm((arm.pinch_at(arm.positions()) - at)[:2])) * 1000))
            return lack
        self.by_hand(['h 0.5'], above=['h 1', '8 1', 'up 1'])
        with mock.patch.object(cm, 'come_down', down):
            trial = self.move('e2e4', self.FEN, step=True)      # the setting off: over a piece it asks all the same
        self.assertEqual(trial['outcome'], 'done')
        hands = trial['steps'][0]['by_hand']
        self.assertEqual((hands['above']['moves'], hands['above']['held']), ([['h', 1.0], ['8', 1.0]], True))
        self.assertIn('pick', hands, 'moved from above, it asks once more before the jaw closes')
        self.assertNotIn('place', hands)
        self.assertTrue(any('is not a way to move it' in s for s in self.rig.said), 'sideways only, up there')
        self.assertTrue(over[0][0])
        self.assertLess(over[0][1], 2.0, 'down under where it was left')
        (sample,) = [s for s in cm.aim_samples() if s['by_hand']]
        self.assertEqual((sample['which'], sample['above']), ('pick', False))

    def test_lined_up_from_above_what_the_camera_sees_down_there_is_learned_and_one_too_far_is_refused(self):
        self.pawns = Pawns(self, e2=(0.0, 0.0))
        self.by_hand(above=['h 1', 'h 5', 'h 5', 'h 5', 'a 5', 'a 5'])
        trial = self.move('e2e4', self.FEN, step=True)
        self.assertEqual(trial['outcome'], 'done')
        self.assertTrue(any('more than 15 mm' in s for s in self.rig.said)
                        or any('not moved 5 mm toward h' in s for s in self.rig.said))
        self.assertTrue(trial['steps'][0]['by_hand']['above']['held'])
        # 2026-12-27, the first two: 7.6 and 13 mm from where the camera, down there, saw the piece.
        (pick,) = [s for s in cm.aim_samples() if s['which'] == 'pick']
        self.assertFalse(pick['by_hand'])
        self.assertIsNotNone(pick['pinch'])
        # The camera saw nothing down there: by hand is all there is, and counts as little as one down there.
        path = sorted(cm.TRIALS.glob('chess-*.yaml'))[-1]
        trial['steps'][0]['aim']['pick'].pop('pinch_mm')
        path.write_text(yaml.safe_dump(trial))
        (sample,) = [s for s in cm.aim_samples() if s['by_hand']]
        self.assertTrue(sample['above'])
        at = np.array(trial['steps'][0]['aim']['pick']['shift_mm']) / 1000
        np.testing.assert_allclose(sample['landed'], at, atol=1e-9)
        self.assertAlmostEqual(cm.Aim([dict(sample, pinch=at)]).guess('pick', sample['at'])['down_share'], 0.2,
                               delta=0.01)

    def test_lined_up_from_above_the_look_down_there_sees_the_jaw_where_it_is(self):
        # 2026-12-27 19:19, the king on e7 (looked at by the board): put 14 mm toward h by hand, the look down there
        # was said to have the jaw 8 mm toward a, and the next aims near there were learned so.
        self.by_hand(above=['h 5', 'h 4'])
        trial = self.move('e2e3', '8/8/8/8/8/8/4K3/8 w - - 0 1', step=True)
        self.assertEqual(trial['outcome'], 'done')
        step = trial['steps'][0]
        toward_h, toward_8 = step['down_pick']['tries'][0]['jaw_off_mm']
        self.assertAlmostEqual(toward_h, 9.0, delta=2.5)
        self.assertAlmostEqual(toward_8, 0.0, delta=2.5)
        self.assertLess(math.hypot(*step['aim']['pick']['pinch_mm']), 2.5, 'the arm needs its grip nowhere else')

    def test_missed_after_a_correction_by_hand_it_goes_down_where_the_hand_put_it(self):
        # What the board said down there, before the hand moved it, is not moved for again.
        self.off_lower_down(5.0, 0.0)
        self.by_hand(['1 4'])
        closed, stop, real = [], fa.STOPS.pop(6), cm.ChessArm.gripper_to       # nothing in the jaw the first time

        def close(arm, *a, **kw):
            closed.append(arm.pinch_at(arm.positions()))
            if len(closed) > 1:
                fa.STOPS[6] = stop
            return real(arm, *a, **kw)
        with mock.patch.object(cm.ChessArm, 'gripper_to', close):
            trial = self.move('e2e3', '8/8/8/8/8/8/4K3/8 w - - 0 1', correct=True)
        self.assertEqual(trial['outcome'], 'done')
        self.assertEqual(len(closed), 2)
        self.assertGreater(math.hypot(*trial['steps'][0]['down_pick']['tries'][0]['jaw_off_mm']), 2.5)
        self.assertLess(np.linalg.norm((closed[1] - closed[0])[:2]) * 1000, 1.5)

    def test_nothing_moved_from_above_changes_nothing(self):
        self.pawns = Pawns(self, e2=(0.0, 0.0))
        self.by_hand()
        trial = self.move('e2e4', self.FEN, step=True)
        self.assertEqual(trial['outcome'], 'done')
        self.assertEqual(list(trial['steps'][0]['by_hand']), ['above'])
        self.assertFalse([s for s in cm.aim_samples() if s['by_hand']])

    def test_stop_at_a_correction_stops_the_move_holding_the_arm(self):
        self.pawns = Pawns(self, e2=(0.0, 0.0))
        self.by_hand(['stop'])
        trial = self.move('e2e4', self.FEN, code=1, correct=True)
        self.assertEqual(trial['outcome'], 'stopped by the person at the arm')

    def off_lower_down(self, x, y):
        """The arm off by x, y mm only from the hover down: what the look over the pawn does not see."""
        arm, top = self.rig.arm, self.measured.centre[2]

        def error(q):
            e = np.eye(4)
            low = float(np.clip((0.045 - (arm.tool_at(q)[2] - top)) / 0.02, 0.0, 1.0))
            e[:3, 3] = np.array([x, y, 0.0]) / 1000 * low
            return e
        self.error = error

    def test_down_there_and_off_it_goes_up_over_and_down_again_then_closes(self):
        self.off_lower_down(-3.0, -3.0)
        self.pawns = Pawns(self, e2=(0.0, 0.0))
        trial = self.move('e2e4', self.FEN)
        self.assertEqual(trial['outcome'], 'done')
        done = trial['steps'][0]
        first, (second,) = done['down_pick']['piece'], done['again']
        self.assertGreater(first['off_mm'], cm.GRIP_KEEP * 1000)
        self.assertIn('moved_mm', first)
        self.assertLessEqual(second['down_pick']['piece']['off_mm'], 1.0)
        self.assertEqual(len(self.pawns.closed), 1, 'not closed until it was round the pawn')
        self.assertNotIn('jaw_hold', done)
        self.assertIn('jaw_hold', second)

    def test_a_correction_that_goes_past_is_taken_back_between_the_two(self):
        # 2026-12-23 20:39, h6: 2.2 mm wanted became 7.3, and the jaw closed beside the pawn.
        self.off_lower_down(-3.0, -3.0)          # along the fingers, the jaws closing toward h8
        self.pawns = Pawns(self, e2=(0.0, 0.0))
        onto, asked = cm.NearLooks.onto, []

        def past(looks, arm, plan, k, p, needed, board, here=None):
            asked.append(needed)
            return onto(looks, arm, plan, k, p, needed * (2.4 if len(asked) == 1 else 1.0), board, here)
        with mock.patch.object(cm.NearLooks, 'onto', past):
            trial = self.move('e2e4', self.FEN)
        self.assertEqual(trial['outcome'], 'done')
        offs = [t['down_pick']['piece']['off_mm'] for t in (trial['steps'][0], *trial['steps'][0]['again'])]
        self.assertGreater(offs[1], offs[0], 'the first correction made it worse')
        self.assertTrue(any('back between the two' in s for s in self.rig.said))
        self.assertLessEqual(offs[-1], cm.GRIP_KEEP * 1000)
        self.assertEqual(len(self.pawns.closed), 1)

    def test_a_pawn_missed_is_looked_for_again_where_it_was_pushed_and_gripped(self):
        self.pawns = Pawns(self, e2=(0.0, 0.0))
        self.pawns.refuse = 1
        trial = self.move('e2e4', self.FEN)
        self.assertEqual(trial['outcome'], 'done')
        (again,) = trial['steps'][0]['again']
        self.assertGreater(again['near_pick']['piece']['moved_mm'], 3.0, 'it was pushed 5 mm')
        self.assertIn('jaw_hold', again)
        self.assertEqual(len(self.pawns.closed), 2)
        self.assertWaiting()

    def test_a_move_stopped_low_over_the_board_and_kept_holding_there_is_tried_again_from_there(self):
        # 2026-12-23 19:58: stopped with the jaw open round d7 and kept holding, then twice refused: "out of the
        # rest: the jaw would pass low over the board. Fold the arm to its rest".
        fen = '8/8/8/8/8/8/3PPP2/8 w - - 0 1'
        self.pawns = Pawns(self, d2=(0.0, 0.0), e2=(0.0, 0.0), f2=(0.0, 0.0))
        self.rig.answers = [('Type go', 'go'), ('Close the jaw', 'stop'), ('release torque', 'keep')]
        trial = self.move('e2e4', fen, code=1, step=True)
        self.assertEqual(trial['outcome'], 'stopped by the person at the arm')
        arm, top = self.rig.arm, self.measured.centre[2]
        there = arm.positions()
        self.assertTrue(all(arm.torque_state().values()))
        self.assertLess(arm.tool_at(there)[2] - top, 0.03, 'low over e2')
        self.rig.answers, heard = [('Type go', 'go')], len(self.rig.said)
        self.rig.asked.clear()
        trial = self.move('e2e4', fen)
        self.assertEqual((trial['outcome'], self.pawns.men[1]['held']), ('done', False))
        self.assertLess(np.linalg.norm((self.pawns.men[1]['middle'] - self.middle_of('e4'))[:2]) * 1000, 4.0)
        moves = [s for s in self.rig.said[heard:] if s.strip().startswith('move ')]
        self.assertIn('straight up, off the board', moves[0])
        self.assertWaiting()
        # The jaws as they were, only higher, over the heads of the pawns round them.
        board = cm.planning(self.measured)
        up = cm.straight_up(arm, board, pieces(), cb.parse_fen(fen), there, arm.positions())
        for q in up:
            self.assertEqual((q['shoulder_pan'], q['wrist_roll']), (there['shoulder_pan'], there['wrist_roll']))
            self.assertLess(np.linalg.norm((arm.tool_at(q) - arm.tool_at(there))[:2]), 0.0005)
        low = [arm.clearance(q, there['gripper'], (board.centre, board.up), [])[0][0] for q in (there, up[-1])]
        tall = pieces()['pieces']['pawn']['height_mm'] / 1000
        self.assertLess(low[0], tall)
        self.assertGreaterEqual(low[1], tall + cm.CLEAR_MIN)

    def test_held_low_over_the_board_with_the_pawn_in_the_jaw_or_limp_there_it_is_not_tried_again(self):
        self.pawns = Pawns(self, e2=(0.0, 0.0))
        self.rig.answers = [('Type go', 'go'), ('Lift it', 'stop'), ('release torque', 'keep')]
        self.move('e2e4', self.FEN, code=1, step=True)
        self.assertIsNotNone(self.pawns.held())
        self.rig.answers = [('Type go', 'go')]
        trial = self.move('e2e4', self.FEN, code=1)
        self.assertIn('something is in the jaw', trial['outcome'])
        # Limp there, a fold turned aside by its pan would go through the pieces beside it.
        self.rig.arm.torque(False)
        trial = self.move('e2e4', '8/8/8/8/8/8/2PPPP2/8 w - - 0 1', code=1)
        self.assertRegex(trial['outcome'], 'mm from the pawn on .*Fold it by hand')

    def test_a_pawn_knocked_over_is_not_gone_after_and_the_arm_waits_over_the_board(self):
        self.pawns = Pawns(self, e2=(0.0, 0.0))
        self.pawns.refuse, self.pawns.falls = 1, True
        trial = self.move('e2e4', self.FEN, code=1)
        self.assertIn('missed the pawn on e2', trial['outcome'])
        self.assertIn('Did it fall over?', trial['outcome'])
        self.assertEqual(trial['steps'][0]['stage'], 'gripping the pawn on e2')
        self.assertEqual(len(self.pawns.closed), 1)
        self.assertWaiting()

    def test_a_pawn_that_slips_out_as_it_is_lifted_is_gripped_again(self):
        self.pawns = Pawns(self, e2=(0.0, 0.0))
        self.pawns.lose = ['lift']
        trial = self.move('e2e4', self.FEN)
        self.assertEqual(trial['outcome'], 'done')
        self.assertTrue(trial['steps'][0]['slipped'])
        self.assertEqual(len(self.pawns.closed), 2)

    def test_a_pawn_lost_on_the_way_is_said_and_the_empty_jaw_does_not_put_it_down(self):
        self.pawns = Pawns(self, e2=(0.0, 0.0))
        self.pawns.lose = ['carry']
        trial = self.move('e2e4', self.FEN, code=1)
        self.assertEqual(trial['outcome'], 'stopped: lost the pawn on the way from e2 to e4: the jaw is empty')
        self.assertTrue(trial['steps'][0]['dropped'])
        self.assertNotIn('placed', trial['steps'][0])
        self.assertWaiting()

    def test_a_capture_that_stopped_goes_on_with_the_pawn_it_had_not_moved(self):
        # 2026-12-23 20:23 and 22:01: the pawn taken put off the board, the one taking it missed;
        # tried again, the arm went to lift the one already gone.
        fen = '8/8/8/3p4/4P3/8/8/8 w - - 0 1'
        self.pawns = Pawns(self, dark=('d5',), d5=(0.0, 0.0), e4=(0.0, 0.0))
        gone, standing = self.pawns.men

        def put_off(_prompt=''):
            return ''
        self.rig.answers = [('Type go', 'go'), ('is that spot clear', put_off)]
        close = self.pawns.close

        def closing(arm):
            self.pawns.refuse, self.pawns.falls = int(len(self.pawns.closed) == 1), len(self.pawns.closed) == 1
            close(arm)
        with mock.patch.object(self.pawns, 'close', closing):
            first = self.move('e4d5', fen, code=1)
            self.assertIn('missed the pawn on e4', first['outcome'])
            self.assertEqual([bool(s.get('placed')) for s in first['steps']], [True, False])
            self.assertWaiting()
            # Set up again by hand, and on with it: the first try's plan would lift d5's pawn again.
            standing.update(down=False, middle=self.middle_of('e4'))
            # The pawn put down beside the board stands there: every way of the second try keeps clear of it.
            put_at = np.array(first['steps'][0]['put_off_mm'])
            self.assertLess(np.linalg.norm(put_at[:2] - gone['middle'][:2] * 1000), cm.CAPTURE_OFF * 1000)
            ways, keeps_clear = [], cm.ChessArm.leg_clearance

            def way(arm, name, qa, qb, jaw, plane, others, holding=None):
                ways.append((name, [round(float(np.linalg.norm(at[:2] * 1000 - put_at[:2]))) for at, *_, what in others
                                    if what == 'the captured pawn put down before']))
                return keeps_clear(arm, name, qa, qb, jaw, plane, others, holding)
            with mock.patch.object(cm.ChessArm, 'leg_clearance', way), \
                    mock.patch.object(cm, 'free_spots', side_effect=AssertionError('it needs no spot')):
                second = self.move('e4d5', fen, done=('d5',))
            self.assertGreater(len(ways), 5)
            # ('down' and 'up' alone are a grip's gap being chosen, among the pieces near it: in_and_out.)
            self.assertEqual([name for name, beside in ways if beside != [0] and name not in ('down', 'up')], [])
        self.assertEqual(second['done_before'], ['d5'])
        self.assertEqual([(s['from'], s['to']) for s in second['steps']], [('e4', 'd5')])
        self.assertEqual(second['position_after'], '8/8/8/3P4/8/8/8/8')
        self.assertGreater(np.linalg.norm((gone['middle'] - self.truth.centre)[:2]), 4 * cb.SQUARE, 'off the board')
        with self.assertRaisesRegex(cm.PlanError, 'moves no piece from a1'):
            cm.steps_left(cb.parse_fen(fen), 'e4d5', ('a1',))
        with self.assertRaisesRegex(cm.PlanError, 'has been moved already'):
            cm.steps_left(cb.parse_fen(fen), 'e4d5', ('d5', 'e4'))


if __name__ == '__main__':
    unittest.main(verbosity=2)
