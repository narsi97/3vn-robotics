#!/usr/bin/env python3
# Copyright 2026 3VN Systems
# SPDX-License-Identifier: Apache-2.0
"""
The laptop camera beside the chess board (side_camera.py), offline: no
camera, no arm. Pictures are drawn by tracing rays through a known lens
from a camera standing beside the board, as a laptop would: the board,
its inlay and frame, its side, the table, and pieces as turned shapes,
lit from one side; each picture with its own noise and exposure.

    .venv-host/bin/python -I skills/chess/test_side_camera.py

* placing: the camera found where it stands from the empty board, with
  the measured lens or with one fitted to the picture alone; the corners
  numbered from another corner, the same answer; white named a quarter
  turn off, refused by the colours;
* the board followed with pieces on it, slid and turned by a hand;
* landings: a pawn put down off centre measured to well under a
  millimetre; drawn as a real pawn (a ball on a neck, not two
  cylinders); a dark pawn on a dark square; the board nudged between the
  two pictures; a capture, against the empty board; a piece in front;
  nothing put down, said; far off, said;
* the records: Watch through a move, the trial's `landed`, and
  chess_mover.py move with the laptop camera placed (its fake arm).
"""

import math
import pathlib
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
import side_camera as sc  # noqa: E402

#: A laptop camera's lens at a test's size: 960 x 540, about 61 deg across, a little barrel.
K = np.array([[820.0, 0, 478.0], [0, 820.0, 272.0], [0, 0, 1]])
D = np.array([0.04, -0.09, 0.0, 0.0, 0.0])
SIZE = (960, 540)
LENS = {'k': K, 'd': D, 'size': SIZE, 'from': 'a test lens', 'provenance': 'measured'}

#: Colours (BGR): the wood, light and dark; the inlay strip; the frame; its side; the table.
LIGHT, DARK = (150, 188, 214), (52, 80, 118)
INLAY, FRAME, SIDE, TABLE = (178, 206, 228), (38, 62, 96), (28, 46, 72), (112, 116, 121)
WHITE_PIECE, BLACK_PIECE = (172, 204, 226), (34, 42, 58)

#: The pieces' sizes the measuring goes by (as datasets/calibration/chess-pieces.yaml has them).
PIECES = {'board_thickness_mm': 25, 'pieces': {
    'pawn': {'height_mm': 25, 'base_mm': 15, 'base_height_mm': 10, 'body_mm': 10, 'grip_height_mm': 10,
             'grip_width_mm': 7},
    'rook': {'height_mm': 25, 'base_mm': 15, 'base_height_mm': 10, 'body_mm': 11.5, 'grip_height_mm': 21,
             'grip_width_mm': 11},
    'knight': {'height_mm': 30, 'base_mm': 15, 'base_height_mm': 10, 'body_mm': 15, 'grip_height_mm': 10,
               'grip_width_mm': 5},
    'bishop': {'height_mm': 35, 'base_mm': 15, 'base_height_mm': 10, 'body_mm': 10, 'grip_height_mm': 10,
               'grip_width_mm': 10},
    'queen': {'height_mm': 50, 'base_mm': 20, 'base_height_mm': 10, 'body_mm': 10, 'grip_height_mm': 10,
              'grip_width_mm': 10},
    'king': {'height_mm': 45, 'base_mm': 20, 'base_height_mm': 10, 'body_mm': 10, 'grip_height_mm': 12,
             'grip_width_mm': 10}}}

#: A turned wooden pawn, as the lathe made it: (radius, bottom, top) mm, and its ball (radius, middle).
REAL_PAWN = ([(7.5, 0, 4), (6.0, 4, 6), (4.3, 6, 15), (6.0, 15, 17)], (5.0, 20.5))


def look_at(eye, target, up=(0.0, 0.0, 1.0)):
    """A camera at `eye` looking at `target`, OpenCV's axes (z out, y down the picture), 4 x 4."""
    z = np.asarray(target, float) - eye
    z /= np.linalg.norm(z)
    x = np.cross(z, up)
    x /= np.linalg.norm(x)
    m = np.eye(4)
    m[:3, 0], m[:3, 1], m[:3, 2], m[:3, 3] = x, np.cross(z, x), z, eye
    return m


_RAYS = {}


def rays(k, d, size, over):
    key = (k.tobytes(), d.tobytes(), size, over)
    if key not in _RAYS:
        w, h = size
        u, v = np.meshgrid((np.arange(w * over) + 0.5) / over - 0.5, (np.arange(h * over) + 0.5) / over - 0.5)
        xy = cv2.undistortPoints(np.c_[u.ravel(), v.ravel()].reshape(-1, 1, 2), k, d).reshape(-1, 2)
        _RAYS[key] = np.c_[xy, np.ones(len(xy))]
    return _RAYS[key]


class Piece:
    """A piece to draw: where its foot stands (world, m), its shape, its colour."""

    def __init__(self, foot, sizes=None, colour=WHITE_PIECE, real=None):
        self.foot = np.asarray(foot, float)
        self.colour = colour
        if real is not None:
            self.cylinders = [(r / 1000, z0 / 1000, z1 / 1000) for r, z0, z1 in real[0]]
            self.ball = (real[1][0] / 1000, real[1][1] / 1000)
        else:
            self.cylinders = sc.parts(sizes)
            self.ball = None

    def top(self):
        return max([z1 for _, _, z1 in self.cylinders] + ([self.ball[0] + self.ball[1]] if self.ball else []))

    def widest(self):
        return max([r for r, _, _ in self.cylinders] + ([self.ball[0]] if self.ball else []))


def render(camera, board, pieces=(), k=K, d=D, size=SIZE, over=2, gain=1.0, seed=3, shadow=None,
           thickness=0.025):
    """
    The scene as the camera (camera_in_world, 4 x 4) sees it: the level `board` (a cb.Board,
    world frame), its frame and side, the table under it, `pieces` (Piece) standing on it, lit
    from the left and above. `shadow`: (centre on the board, radius m, darkness) a soft dark patch.
    """
    s = cb.SQUARE
    half, inlay, frame = 4 * s, 0.2 * 0.0254, 0.0254
    dirs = rays(k, d, size, over) @ camera[:3, :3].T
    o = camera[:3, 3]
    top_z = board.centre[2]
    image = np.empty((len(dirs), 3), np.float32)
    image[:] = TABLE
    with np.errstate(divide='ignore', invalid='ignore'):
        t = (top_z - o[2]) / dirs[:, 2]
        t2 = (top_z - thickness - o[2]) / dirs[:, 2]
    hit, hit2 = o + t[:, None] * dirs, o + t2[:, None] * dirs
    u, v = (hit - board.centre) @ board.file_axis, (hit - board.centre) @ board.rank_axis
    u2, v2 = (hit2 - board.centre) @ board.file_axis, (hit2 - board.centre) @ board.rank_axis
    edge = half + inlay + frame
    top = (t > 0) & (np.abs(u) < edge) & (np.abs(v) < edge)
    side = ~top & (t2 > 0) & (np.abs(u2) < edge) & (np.abs(v2) < edge)
    image[side] = SIDE
    image[top] = FRAME
    strip = top & (np.abs(u) < half + inlay) & (np.abs(v) < half + inlay)
    image[strip] = INLAY
    on = top & (np.abs(u) < half) & (np.abs(v) < half)
    i = np.floor(u[on] / s + 4).astype(int).clip(0, 7)
    j = np.floor(v[on] / s + 4).astype(int).clip(0, 7)
    image[on] = np.where(((i + j) % 2 == 0)[:, None], DARK, LIGHT)
    if shadow is not None:
        centre, radius, dark = shadow
        r = np.linalg.norm(hit[top] - centre, axis=1)
        image[top] *= (1 - dark * np.clip(1.5 - r / radius, 0, 1))[:, None]
    depth = np.where(top, t, np.where(side, t2, np.inf))
    light = np.array([-0.6, -0.3, 0.75])
    light /= np.linalg.norm(light)
    w, h = size
    for p in pieces:
        r0 = p.widest()
        corners = np.array([p.foot + board.up * z + board.file_axis * a * r0 + board.rank_axis * b * r0
                            for z in (0, p.top()) for a in (-1, 1) for b in (-1, 1)])
        px, _ = sc.project(corners, camera, k, d)
        x0, y0 = np.floor(px.min(axis=0) - 3).astype(int)
        x1, y1 = np.ceil(px.max(axis=0) + 3).astype(int)
        x0, y0, x1, y1 = max(x0, 0) * over, max(y0, 0) * over, min(x1, w) * over, min(y1, h) * over
        if x1 <= x0 or y1 <= y0:
            continue
        rows = np.arange(y0, y1)[:, None] * (w * over) + np.arange(x0, x1)[None]
        idx = rows.ravel()
        dd = dirs[idx]
        best = depth[idx].copy()
        shade = np.zeros(len(idx), np.float32)
        oc = o - p.foot
        for r, z0, z1 in p.cylinders:
            a = dd[:, 0] ** 2 + dd[:, 1] ** 2
            b = 2 * (oc[0] * dd[:, 0] + oc[1] * dd[:, 1])
            c = oc[0] ** 2 + oc[1] ** 2 - r * r
            disc = b * b - 4 * a * c
            with np.errstate(invalid='ignore', divide='ignore'):
                ts = (-b - np.sqrt(disc)) / (2 * a)
                z = oc[2] + ts * dd[:, 2]
                ok = (disc >= 0) & (ts > 0) & (z >= z0) & (z <= z1) & (ts < best)
                normal = (oc[:2] + ts[:, None] * dd[:, :2]) / r
            lit = 0.5 + 0.5 * np.clip(normal @ light[:2], 0, 1)
            best = np.where(ok, ts, best)
            shade = np.where(ok, lit, shade)
            with np.errstate(invalid='ignore', divide='ignore'):
                tc = (z1 - oc[2]) / dd[:, 2]
                rc = np.hypot(oc[0] + tc * dd[:, 0], oc[1] + tc * dd[:, 1])
            ok = (tc > 0) & (rc <= r) & (tc < best)
            best = np.where(ok, tc, best)
            shade = np.where(ok, 0.95, shade)
        if p.ball is not None:
            rb, zb = p.ball
            cc = oc - np.array([0, 0, zb])
            b = 2 * dd @ cc
            a = np.sum(dd * dd, axis=1)
            disc = b * b - 4 * a * (cc @ cc - rb * rb)
            with np.errstate(invalid='ignore'):
                tb = (-b - np.sqrt(disc)) / (2 * a)
            ok = (disc >= 0) & (tb > 0) & (tb < best)
            normal = (cc + tb[:, None] * dd) / rb
            lit = 0.5 + 0.5 * np.clip(np.nan_to_num(normal) @ light, 0, 1)
            best = np.where(ok, tb, best)
            shade = np.where(ok, lit, shade)
        mine = best < depth[idx]
        depth[idx[mine]] = best[mine]
        image[idx[mine]] = np.asarray(p.colour, np.float32) * shade[mine, None]
    image = image.reshape(h * over, w * over, 3)
    image = cv2.resize(image, (w, h), interpolation=cv2.INTER_AREA) * gain
    noisy = image + np.random.default_rng(seed).normal(0, 2.0, image.shape)
    return np.clip(noisy, 0, 255).astype(np.uint8)


# ------------------------------------------------------------ the scene

def world_board(centre=(0.30, 0.02, 0.025), turn_deg=4.0):
    a = math.radians(turn_deg)
    rank = np.array([-math.cos(a), -math.sin(a), 0.0])       # rank 8 toward the arm, as the user's
    up = np.array([0.0, 0.0, 1.0])
    return cb.Board(np.asarray(centre, float), np.cross(rank, up), rank, up)


def beside(board, toward_h=0.40, toward_8=-0.14, over=0.26):
    """
    A laptop's camera beside the board, past the h file and a little toward white (about 20 deg
    round), looking down at its middle: as side_camera.py's advice has it.
    """
    eye = board.centre + toward_h * board.file_axis + toward_8 * board.rank_axis + over * board.up
    return look_at(eye, board.centre - 0.03 * board.file_axis)


def in_board(board, camera_in_world):
    """The camera in the board's own frame (its middle, x toward h, y toward 8, z up)."""
    t = np.eye(4)
    t[:3, 0], t[:3, 1], t[:3, 2], t[:3, 3] = board.file_axis, board.rank_axis, board.up, board.centre
    return np.linalg.inv(t) @ camera_in_world


def sizes(name):
    return PIECES['pieces'][name]


def standing(board, position, moved=None, colour_of=None, real_pawns=False):
    """Pieces drawn where `position` has them, each on its square's middle unless `moved` says (mm off)."""
    out = []
    for sq, letter in position.items():
        f_mm, r_mm = (moved or {}).get(sq, (0.0, 0.0))
        foot = board.centre_of(sq) + f_mm / 1000 * board.file_axis + r_mm / 1000 * board.rank_axis
        colour = WHITE_PIECE if letter.isupper() else BLACK_PIECE
        name = cb.NAMES[letter.lower()]
        real = REAL_PAWN if real_pawns and name == 'pawn' else None
        out.append(Piece(foot, sizes(name), colour, real))
    return out


def quiet(test):
    said = []
    patcher = mock.patch.object(sc, '_talk', said.append)
    patcher.start()
    test.addCleanup(patcher.stop)
    return said


class Scene(unittest.TestCase):
    """A board in the world, the laptop camera beside it, placed from the empty board."""

    def setUp(self):
        self.said = quiet(self)
        self.board = world_board()
        self.camera = beside(self.board)
        self.empty = render(self.camera, self.board, seed=11)
        self.record = sc.place(self.empty, 'left', LENS)
        self.placement = sc.Placement(self.record)

    def picture(self, position, board=None, seed=1, gain=1.0, **kw):
        board = board or self.board
        return render(self.camera, board, standing(board, position, **kw), seed=seed, gain=gain)

    def landing(self, before_fen, after_fen, before, after, squares=None):
        tmp = pathlib.Path(tempfile.mkdtemp(prefix='test_side_'))
        self.addCleanup(shutil.rmtree, tmp, True)
        return sc.measure_move(before, after, self.placement, cb.parse_fen(before_fen), cb.parse_fen(after_fen),
                               PIECES, tmp, 'before.png', squares)


# ------------------------------------------------------------ placing

class Placing(Scene):

    def test_the_camera_is_found_where_it_stands(self):
        truth = in_board(self.board, self.camera)
        got = np.array(self.record['camera_in_board'])
        self.assertLess(np.linalg.norm(got[:3, 3] - truth[:3, 3]) * 1000, 1.5, (got[:3, 3], truth[:3, 3]))
        turn = math.degrees(np.arccos(np.clip((np.trace(got[:3, :3].T @ truth[:3, :3]) - 1) / 2, -1, 1)))
        self.assertLess(turn, 0.2)
        self.assertLess(self.record['fit']['rms_px'], 0.3)
        self.assertEqual(self.record['fit']['corners'], 49)
        self.assertNotIn('named_again', self.record['fit'])
        a1, _ = sc.project(self.board.centre_of('a1'), self.camera, K, D)
        self.assertLess(np.linalg.norm(np.array(self.record['a1_in_picture']) - a1), 1.0)
        self.assertGreater(self.record['contrast'], sc.CONTRAST_MIN)
        c = self.record['camera_mm']
        self.assertAlmostEqual(c['looking_down_deg'], math.degrees(math.atan2(0.26, math.hypot(0.40, 0.14))), 1)
        self.assertLess(c['round_from_a_side_deg'], 25)
        self.assertEqual(sc.where_in_picture(self.record['a1_in_picture'], SIZE), 'upper left')

    def test_white_named_a_quarter_turn_off_is_refused_by_the_colours(self):
        for wrong in ('near', 'far'):
            with self.assertRaisesRegex(sc.NotFound, 'a1 comes out a light square: white sits left or right'):
                sc.place(self.empty, wrong, LENS)

    def test_corners_numbered_from_another_corner_give_the_same_place(self):
        corners = sc.find_corners(self.empty)
        for turn in (1, 2, 3):
            other = np.rot90(corners.reshape(7, 7, 2), turn).reshape(-1, 2)
            with mock.patch.object(sc, 'find_corners', lambda _image, c=other: c):
                again = sc.place(self.empty, 'left', LENS)
            self.assertTrue(np.allclose(again['camera_in_board'], self.record['camera_in_board'], atol=2e-4),
                            turn)

    def a_square_over(self, files, ranks):
        """
        The corners as the finder gives them when it takes the board's edge strip for a row
        of corners (the wrist camera, 2026-12-21): each a square over (files toward h, ranks
        toward 8), the row past the last real one on the strip, in the finder's own order.
        """
        corners = sc.find_corners(self.empty)
        cam = np.array(self.record['camera_in_board'])
        xy = bf.on_table(corners, cam, K, D, 0.0)[:, :2] + cb.SQUARE * np.array([files, ranks])
        px, _ = sc.project(np.c_[xy, np.zeros(len(xy))], cam, K, D)
        return px

    def test_a_grid_the_finder_named_a_square_off_is_named_again(self):
        # One square off along one side flips every square's colour (white would then be refused,
        # or taken a quarter turn off); off along both it does not, and was taken 36 mm off.
        want = np.array(self.record['camera_in_board'])
        for files, ranks in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (-1, 1)):
            over = self.a_square_over(files, ranks)
            with mock.patch.object(sc, 'find_corners', lambda _image, c=over: c):
                again = sc.place(self.empty, 'left', LENS)
            got = np.array(again['camera_in_board'])
            self.assertLess(np.linalg.norm(got[:3, 3] - want[:3, 3]) * 1000, 1.5, (files, ranks))
            turn = math.degrees(np.arccos(np.clip((np.trace(got[:3, :3].T @ want[:3, :3]) - 1) / 2, -1, 1)))
            self.assertLess(turn, 0.2, (files, ranks))
            note = again['fit']['named_again']
            for side, off, there in (('h', files, 1), ('a', files, -1), ('8', ranks, 1), ('1', ranks, -1)):
                self.assertEqual(f'the {side} side' in note, off == there, (files, ranks, note))
            self.assertEqual(again['fit']['corners'], (7 - abs(files)) * (7 - abs(ranks)), (files, ranks))

    def test_without_a_measured_lens_one_is_fitted_to_the_picture_alone(self):
        flat = render(self.camera, self.board, d=np.zeros(5), seed=11)
        record = sc.place(flat, 'left', None)
        self.assertEqual(record['lens']['provenance'], 'one view')
        f = record['lens']['k'][0]
        self.assertLess(abs(f - K[0, 0]) / K[0, 0], 0.02, f)
        truth = in_board(self.board, self.camera)
        got = np.array(record['camera_in_board'])
        self.assertLess(np.linalg.norm(got[:3, 3] - truth[:3, 3]) * 1000, 6.0)

    def test_a_board_not_empty_is_not_placed(self):
        busy = self.picture(cb.parse_fen(cb.START))
        with self.assertRaisesRegex(sc.NotFound, 'is the board empty'):
            sc.place(busy, 'left', LENS)

    def test_a_picture_of_another_size_than_the_lens_is_refused(self):
        with self.assertRaisesRegex(sc.NotFound, 'the lens was measured at'):
            sc.place(cv2.resize(self.empty, (640, 360)), 'left', LENS)


# ------------------------------------------------------------ the board followed

class Following(Scene):

    def test_the_board_slid_and_turned_with_pieces_on_is_followed(self):
        moved = bf.slid(self.board, 0.006, -0.004, math.radians(1.0))
        picture = self.picture(cb.parse_fen('4k3/pppppppp/8/8/8/8/PPPPPPPP/4K3'), board=moved)
        found, result = sc.locate(picture, self.placement)
        t = in_board(self.board, np.eye(4))
        truth = cb.Board((t @ np.append(moved.centre, 1))[:3], t[:3, :3] @ moved.file_axis,
                         t[:3, :3] @ moved.rank_axis, t[:3, :3] @ moved.up)
        self.assertLess(sc.furthest(found, truth) * 1000, 1.0, result['how'])

    def test_a_board_turned_too_far_is_refused_in_plain_words(self):
        moved = bf.slid(self.board, 0.0, 0.0, math.radians(25))
        picture = self.picture({}, board=moved)
        with self.assertRaises(sc.NotFound) as caught:
            sc.locate(picture, self.placement)
        self.assertIn('make side-place', str(caught.exception))
        self.assertNotIn('chess-board', str(caught.exception))

    def test_a_board_far_from_its_placement_is_said(self):
        # With pieces on, a board slid by whole squares can look like itself (2026-12-21, drawn: 3 cm
        # one way taken for 2 cm the other, two squares off): how far it is from where the camera was
        # placed is always said, and past MOVED_WARN with what to do.
        moved = bf.slid(self.board, -0.02, 0.0, 0.0)
        fen = '4k3/pppppppp/8/8/8/8/PPPPPPPP/4K3'
        before, after = self.picture(cb.parse_fen(fen), board=moved), self.picture(cb.parse_fen(fen), board=moved)
        tmp = pathlib.Path(tempfile.mkdtemp(prefix='test_side_'))
        self.addCleanup(shutil.rmtree, tmp, True)
        sc.measure_move(before, after, self.placement, cb.parse_fen(fen), cb.parse_fen(fen), PIECES, tmp, 'b')
        self.assertTrue(any('WARN  the board is 20 mm from where' in s for s in self.said), self.said)


# ------------------------------------------------------------ landings

#: Pawns and kings, as the chess app sets up by default.
BEFORE = '4k3/pppppppp/8/8/8/8/PPPPPPPP/4K3'
AFTER_B5 = '4k3/p1pppppp/8/1p6/8/8/PPPPPPPP/4K3'


class Landing(Scene):

    def check(self, got, want, within, what=''):
        o = got['offset_mm']
        self.assertLess(math.hypot(o['files'] - want[0], o['ranks'] - want[1]), within, (what, got))

    def test_a_pawn_put_down_off_centre_is_measured(self):
        before = self.picture(cb.parse_fen(BEFORE), seed=1)
        after = self.picture(cb.parse_fen(AFTER_B5), seed=2, gain=1.06, moved={'b5': (3.0, -2.0)})
        got = self.landing(BEFORE, AFTER_B5, before, after)
        self.assertEqual([g['square'] for g in got], ['b5'])
        self.check(got[0], (3.0, -2.0), 0.6)
        self.assertIn('laptop camera', got[0]['camera_from'])
        self.assertGreater(got[0]['fit']['filled'], 0.6)
        self.assertEqual(got[0]['fit']['depth_from'], 'the front of its base')
        self.assertGreater(got[0]['fit']['explained'], 0.8)
        self.assertNotIn('doubts', got[0])
        self.assertAlmostEqual(got[0]['fit']['gain'][1], 1.06, delta=0.02)

    def test_a_real_pawn_not_two_cylinders(self):
        before = self.picture(cb.parse_fen(BEFORE), seed=1, real_pawns=True)
        for want in ((-4.0, 2.5), (0.0, 0.0), (5.5, 4.0)):
            after = self.picture(cb.parse_fen(AFTER_B5), seed=2, moved={'b5': want}, real_pawns=True)
            self.check(self.landing(BEFORE, AFTER_B5, before, after)[0], want, 0.6, want)

    def test_a_dark_pawn_on_a_dark_square(self):
        before_fen, after_fen = '4k3/pppppppp/8/8/8/8/8/4K3', '4k3/pp1ppppp/8/2p5/8/8/8/4K3'
        self.assertTrue(cb.dark('c5'))
        before = self.picture(cb.parse_fen(before_fen), seed=1)
        after = self.picture(cb.parse_fen(after_fen), seed=2, moved={'c5': (-2.0, 3.0)})
        self.check(self.landing(before_fen, after_fen, before, after)[0], (-2.0, 3.0), 0.8)

    def test_the_board_nudged_between_the_two_pictures(self):
        nudged = bf.slid(self.board, -0.002, 0.0015, math.radians(0.4))
        before = self.picture(cb.parse_fen(BEFORE), seed=1)
        after = self.picture(cb.parse_fen(AFTER_B5), board=nudged, seed=2, moved={'b5': (1.5, 2.0)})
        self.check(self.landing(BEFORE, AFTER_B5, before, after)[0], (1.5, 2.0), 0.8)

    def test_a_capture_is_measured_against_the_empty_board(self):
        before_fen, after_fen = '4k3/8/8/2p5/1P6/8/8/4K3', '4k3/8/8/2P5/8/8/8/4K3'
        before = self.picture(cb.parse_fen(before_fen), seed=1)
        after = self.picture(cb.parse_fen(after_fen), seed=2, gain=0.95, moved={'c5': (2.0, 1.0)})
        self.placement.empty_picture = lambda: self.empty
        got = self.landing(before_fen, after_fen, before, after)
        self.assertEqual([g['square'] for g in got], ['c5'])
        self.assertIn('the empty board', got[0]['compared_with'])
        self.check(got[0], (2.0, 1.0), 1.0)

    def test_castling_seen_from_the_side_is_said_to_be_hidden_not_guessed(self):
        # The four squares in a row: each piece put down stands behind another that moved.
        before_fen, after_fen = '4k3/8/8/8/8/8/8/4K2R', '4k3/8/8/8/8/8/8/5RK1'
        before = self.picture(cb.parse_fen(before_fen), seed=1)
        after = self.picture(cb.parse_fen(after_fen), seed=2, moved={'g1': (1.0, -1.5), 'f1': (-2.0, 0.5)})
        got = {g['square']: g for g in self.landing(before_fen, after_fen, before, after)}
        self.assertEqual(sorted(got), ['f1', 'g1'])
        for square in ('f1', 'g1'):
            self.assertIn('hidden from the laptop camera', got[square]['not_measured'])

    def test_a_piece_in_front_hides_part_of_it(self):
        # From past the h file, a pawn on c5 stands between the camera and b5: its top hides the
        # lower part of the pawn put down there, its base's front among it.
        before_fen, after_fen = '8/1p6/8/2P5/8/8/8/8', '8/8/8/1pP5/8/8/8/8'
        before = self.picture(cb.parse_fen(before_fen), seed=1)
        after = self.picture(cb.parse_fen(after_fen), seed=2, moved={'b5': (2.0, -1.0)})
        got = self.landing(before_fen, after_fen, before, after)[0]
        self.assertLess(got['fit']['visible'], 0.9, got)
        self.check(got, (2.0, -1.0), 1.5)

    def test_a_piece_hidden_behind_others_that_moved_is_not_measured(self):
        # Straight along rank 1 from past the h file, castled: the rook on f1 is behind the king.
        camera = beside(self.board, toward_8=-0.02)
        self.camera = camera
        self.placement = sc.Placement(sc.place(render(camera, self.board, seed=11), 'left', LENS))
        before_fen, after_fen = '4k3/8/8/8/8/8/8/4K2R', '4k3/8/8/8/8/8/8/5RK1'
        before, after = self.picture(cb.parse_fen(before_fen), seed=1), self.picture(cb.parse_fen(after_fen), seed=2)
        got = {g['square']: g for g in self.landing(before_fen, after_fen, before, after)}
        self.assertIn('hidden from the laptop camera', got['f1']['not_measured'])

    def test_nothing_put_down_is_said(self):
        before = self.picture(cb.parse_fen(BEFORE), seed=1)
        after = self.picture(cb.parse_fen(BEFORE), seed=2)
        got = self.landing(BEFORE, AFTER_B5, before, after)
        self.assertIn('not_measured', got[0])
        self.assertTrue(any('b5' in s and 'WARN' in s for s in self.said), self.said[-3:])
        self.assertRegex(got[0]['not_measured'], 'no piece seen on b5|nothing changed on b5')

    def test_far_off_is_said(self):
        before = self.picture(cb.parse_fen(BEFORE), seed=1)
        after = self.picture(cb.parse_fen(AFTER_B5), seed=2, moved={'b5': (0.0, 15.5)})
        got = self.landing(BEFORE, AFTER_B5, before, after)[0]
        self.assertTrue(got['fit']['at_edge'], got)
        self.assertTrue(any('edge' in w for w in got['doubts']))

    def test_a_shadow_beside_it_moves_the_answer_little(self):
        before = self.picture(cb.parse_fen(BEFORE), seed=1)
        foot = self.board.centre_of('b5') + 0.002 * self.board.file_axis
        after = render(self.camera, self.board,
                       standing(self.board, cb.parse_fen(AFTER_B5), moved={'b5': (2.0, 0.0)}), seed=2,
                       shadow=(foot + 0.008 * self.board.file_axis + 0.004 * self.board.rank_axis, 0.009, 0.35))
        self.check(self.landing(BEFORE, AFTER_B5, before, after)[0], (2.0, 0.0), 1.5)


# ------------------------------------------------------------ the records

class Records(unittest.TestCase):

    def setUp(self):
        self.said = quiet(self)
        tmp = pathlib.Path(tempfile.mkdtemp(prefix='test_side_records_'))
        self.addCleanup(shutil.rmtree, tmp, True)
        (tmp / 'calibration').mkdir()
        (tmp / 'trials').mkdir()
        for target, name, value in ((sc, 'OUT', tmp / 'chess'), (sc, 'TRIALS', tmp / 'trials'),
                                    (sc, 'POSITION', tmp / 'chess/position.txt'),
                                    (sc, 'ROOT', tmp), (cb, 'RECORDS', tmp / 'calibration'),
                                    (sc, 'LENS', tmp / 'no-lens.yaml')):
            patcher = mock.patch.object(target, name, value)
            patcher.start()
            self.addCleanup(patcher.stop)
        self.tmp = tmp
        self.board = world_board()
        self.camera = beside(self.board)

    def place(self, number='1'):
        empty = render(self.camera, self.board, seed=11)
        record = sc.place(empty, 'left', LENS, number)
        return sc.save_place(record, empty)

    def trial(self, outcome='done', to='b5', side=None):
        record = {'move': 'b7b5', 'position_before': BEFORE, 'position_after': AFTER_B5, 'outcome': outcome,
                  'steps': [{'piece': 'pawn', 'from': 'b7', 'to': to}]}
        if side:
            record['side_camera'] = side
        path = self.tmp / 'trials/chess-2026-12-21_190000.yaml'
        path.write_text(yaml.safe_dump(record, sort_keys=False))
        return path

    def fake_camera(self, pictures, opened=None):
        def camera(number, size):
            if opened is not None:
                opened.append((number, size))
            return types.SimpleNamespace(still=lambda count=sc.AVERAGE: pictures.pop(0), close=lambda: None,
                                         frame=lambda: pictures[0])
        return mock.patch.object(sc, 'open_camera', camera)

    def test_placed_saved_and_loaded_again(self):
        path, folder = self.place()
        self.assertEqual((self.tmp / 'calibration/side-camera-latest.txt').read_text().strip(), path.name)
        self.assertTrue((folder / 'empty.png').exists())
        placement = sc.load_place()
        self.assertEqual(placement.camera, '1')
        self.assertEqual(placement.size, SIZE)
        self.assertIsNotNone(placement.empty_picture())
        self.assertTrue(np.allclose(placement.k, K, atol=1e-3))

    def test_not_placed_no_watch_and_no_word(self):
        self.assertIsNone(sc.Watch.start(self.tmp / 'chess/look-move-x'))
        self.assertEqual(self.said, [])

    def test_placed_as_the_wrist_cameras_number_is_refused(self):
        self.place('0')
        self.assertIsNone(sc.Watch.start(self.tmp / 'chess/look-move-x', wrist_camera='0'))
        self.assertTrue(any('the wrist camera' in s for s in self.said))

    def test_the_watch_measures_the_move_and_the_trial_gets_it(self):
        self.place()
        before = render(self.camera, self.board, standing(self.board, cb.parse_fen(BEFORE)), seed=1)
        after = render(self.camera, self.board,
                       standing(self.board, cb.parse_fen(AFTER_B5), moved={'b5': (-2.5, 1.5)}), seed=2)
        opened = []
        with self.fake_camera([before, after], opened):
            watch = sc.Watch.start(self.tmp / 'chess/look-move-x', wrist_camera='0', talk=self.said.append)
            self.assertEqual(opened, [('1', SIZE)])
            landed = watch.landed(cb.parse_fen(BEFORE), cb.parse_fen(AFTER_B5),
                                  PIECES)
        self.assertEqual(len(landed), 1)
        o = landed[0]['offset_mm']
        self.assertLess(math.hypot(o['files'] + 2.5, o['ranks'] - 1.5), 0.6, landed)
        self.assertTrue((self.tmp / 'chess/look-move-x/side-before.png').exists())
        self.assertTrue((self.tmp / 'chess/look-move-x/side-b5-close.png').exists())
        self.assertEqual(watch.record()['before'], 'chess/look-move-x/side-before.png')
        self.assertTrue(any('the pawn on b5 is' in s for s in self.said))

    def test_the_watch_never_stops_the_move(self):
        self.place()
        with self.fake_camera([np.zeros((540, 960, 3), np.uint8)] * 2):
            watch = sc.Watch.start(self.tmp / 'chess/look-move-x', talk=self.said.append)
            self.assertEqual(watch.landed(cb.parse_fen(BEFORE), cb.parse_fen(AFTER_B5), PIECES), [])
        self.assertTrue(any('landings not measured' in s for s in self.said))

    def test_into_the_trial_only_for_a_finished_move_that_put_a_piece_there(self):
        result = {'square': 'b5', 'offset_mm': {'files': 1.0, 'ranks': 0.0}}
        path = self.trial(outcome='stopped: a test')
        self.assertIsNone(sc.add_to_trial(result))
        path = self.trial(to='b6')
        self.assertIsNone(sc.add_to_trial(result))
        path = self.trial()
        self.assertEqual(sc.add_to_trial(result), path)
        self.assertEqual(yaml.safe_load(path.read_text())['landed'], [result])

    def test_side_look_compares_with_the_picture_from_before_the_move(self):
        self.place()
        before = render(self.camera, self.board, standing(self.board, cb.parse_fen(BEFORE)), seed=1)
        after = render(self.camera, self.board,
                       standing(self.board, cb.parse_fen(AFTER_B5), moved={'b5': (1.0, -3.0)}), seed=2)
        (self.tmp / 'chess/look-move-x').mkdir(parents=True)
        cv2.imwrite(str(self.tmp / 'chess/look-move-x/side-before.png'), before)
        path = self.trial(side={'placement': 'x', 'camera': '1', 'before': 'chess/look-move-x/side-before.png'})
        pieces_path = self.tmp / 'pieces.yaml'
        pieces_path.write_text(yaml.safe_dump(PIECES))
        args = types.SimpleNamespace(place=None, pieces=str(pieces_path), square='b5', piece=None, fen=None,
                                     camera=None, before=None, no_window=True)
        with self.fake_camera([after]):
            self.assertEqual(sc.cmd_look(args), 0, self.said[-5:])
        landed = yaml.safe_load(path.read_text())['landed']
        self.assertEqual(landed[0]['compared_with'], 'chess/look-move-x/side-before.png')
        o = landed[0]['offset_mm']
        self.assertLess(math.hypot(o['files'] - 1.0, o['ranks'] + 3.0), 0.6, landed)

    def test_side_look_with_no_picture_before_uses_the_empty_board(self):
        self.place()
        after = render(self.camera, self.board,
                       standing(self.board, cb.parse_fen(AFTER_B5), moved={'b5': (-1.0, 2.0)}), seed=2, gain=1.04)
        path = self.trial()
        pieces_path = self.tmp / 'pieces.yaml'
        pieces_path.write_text(yaml.safe_dump(PIECES))
        args = types.SimpleNamespace(place=None, pieces=str(pieces_path), square='b5', piece=None, fen=None,
                                     camera=None, before=None, no_window=True)
        with self.fake_camera([after]):
            self.assertEqual(sc.cmd_look(args), 0, self.said[-5:])
        landed = yaml.safe_load(path.read_text())['landed'][0]
        self.assertIn('the empty board', landed['compared_with'])
        o = landed['offset_mm']
        self.assertLess(math.hypot(o['files'] + 1.0, o['ranks'] - 2.0), 1.0, landed)


# ------------------------------------------------------------ chess_mover.py move, the laptop camera placed

class MoverWatch(unittest.TestCase):
    """chess_mover.py move on its fake arm (test_chess's), the laptop camera placed beside the board."""

    def setUp(self):
        import test_chess as tc  # noqa: PLC0415  (the fake arm and wrist camera: slow to build)
        self.tc = tc
        tc.LookFirst.setUp(self)
        patcher = mock.patch.object(sc, 'OUT', tc.cm.OUT)
        patcher.start()
        self.addCleanup(patcher.stop)

    move = property(lambda self: self.tc.LookFirst.move.__get__(self))
    WAIT = property(lambda self: self.tc.LookFirst.WAIT)

    def test_the_move_measures_where_its_pawn_landed(self):
        board = self.truth
        camera = beside(board)
        empty = render(camera, board, seed=11)
        sc.save_place(sc.place(empty, 'left', LENS, '1'), empty)
        pawn = cb.load_pieces(self.pieces_path)['pieces']['pawn']
        before = render(camera, board, [Piece(board.centre_of('e2'), pawn)], seed=1)
        foot = board.centre_of('e4') + 0.002 * board.file_axis - 0.001 * board.rank_axis
        after = render(camera, board, [Piece(foot, pawn)], seed=2, gain=1.03)
        pictures, opened = [before, after], []

        def camera_opened(number, size):
            opened.append(number)
            return types.SimpleNamespace(still=lambda count=sc.AVERAGE: pictures.pop(0), close=lambda: None)
        with mock.patch.object(sc, 'open_camera', camera_opened):
            trial = self.move('e2e4', '8/8/8/8/8/8/4P3/8 w - - 0 1')
        self.assertEqual(opened, ['1'])
        self.assertEqual(trial['outcome'], 'done')
        self.assertTrue(trial['side_camera']['before'].endswith('side-before.png'))
        self.assertEqual(len(trial['landed']), 1)
        landed = trial['landed'][0]
        self.assertEqual(landed['square'], 'e4')
        self.assertIn('laptop camera', landed['camera_from'])
        o = landed['offset_mm']
        self.assertLess(math.hypot(o['files'] - 2.0, o['ranks'] + 1.0), 0.8, landed)
        self.assertFalse(any('make chess-look' in s for s in self.rig.said))

    def test_not_placed_the_move_goes_as_before(self):
        trial = self.move('e2e4', '8/8/8/8/8/8/4P3/8 w - - 0 1')
        self.assertNotIn('side_camera', trial)
        self.assertNotIn('landed', trial)
        self.assertTrue(any('make chess-look SQUARE=e4' in s for s in self.rig.said))


if __name__ == '__main__':
    unittest.main(verbosity=2)
