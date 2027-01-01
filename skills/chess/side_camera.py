#!/usr/bin/env python3
# Copyright 2026 3VN Systems
# SPDX-License-Identifier: Apache-2.0
"""
The laptop's own camera, set fixed beside the chess board, watching it
for the SO-101 chess mover (skills/chess/chess_mover.py): where a piece
landed on its square after a move, with no one holding the arm.

    make side-cam-lens-capture      its lens: the EMPTY board held in front of it (Terminal)
    make side-cam-lens              -> src/threevn_robot_description/config/mac_side_camera.yaml
    make side-place WHITE=left      where the camera stands against the EMPTY board (Terminal)
    make side-check                 is the board still where it was (Terminal)
    make side-look SQUARE=b5        where the piece on b5 landed, into the newest chess trial
    make side-test                  offline tests: no camera, no arm

Once the camera is placed, `make chess-move` takes a picture with it
before the arm moves and one after it is back at its rest, and measures
every piece it put down by itself (chess_mover.cmd_move, Watch here).

Where to put the laptop
-----------------------
Beside the board, past the a file or the h file (not behind the arm,
which stands past rank 8), turned about 20 deg toward white's end,
about 40 cm from the board's middle, raised so the camera is 25 to 30 cm
over the board (books under the laptop) and looking down at it, all of
the board and its frame in the picture. From there a pawn's push along
its file is seen side by side, the square it left beside the one it went
to; looking down more, pieces hide less of each other. A piece put down
behind another that moved in the same move (castling, seen along rank 1)
is said to be hidden, not guessed. If the Mac has Center Stage, it must
be off: it moves the picture by itself.

Where the board is, with pieces on it
-------------------------------------
The camera does not move, so where it stands against the board is
measured once, on the EMPTY board, from all 49 places where four squares
meet (`place`), and kept until the camera or the board is moved: the
one-off placement. Every later picture checks it: the board is looked
for near that place by board_find, as the wrist camera's looks do. With
pieces on, that is the light and dark squares beside them and the
corners left in view, so a board nudged by a hand or by the arm (up to
WIDE away) is followed, and one that moved further is refused.

Why not the others: from a low view at the side the pieces hide most
corners, and the few left cannot be named on their own (which corner is
which); the placement names them. The board's edge and frame, from the
side, is a line or two, cut short by the pieces on the nearest rows: it
says less than the squares do.

Its limit: with pieces on, a board slid by about two squares looks like
itself (drawn, 2026-12-21: slid 3 cm one way, found 2 cm the other).
How far the board is from where the camera was placed is said every
time, and past MOVED_WARN, to place the camera again on the empty board.

Where a piece landed
--------------------
Two pictures from the fixed camera: one with the square still empty
(before the arm moved; for a capture, the empty board's from the
placement), one with the piece on it. What changed between them, near
the square, is the piece: each pixel's change against the strongest
change near it, so an edge counts at its half-way point whether the
piece stands out strongly there or hardly. Each piece type is two
upright cylinders, its base and its body, the sizes in
datasets/calibration/chess-pieces.yaml; stood at every place up to
SEARCH from the square's middle, a millimetre apart and then a quarter,
the outline it would have in the picture is drawn, and the one covering
the most of what changed is where it stands. That says well where it
stands across the camera's view; toward and away from the camera only as
well as two cylinders describe the piece (a real pawn flares, and has a
ball for a head). So that is then taken from the front of its base, where
it meets the board: its bottom rim, base_mm across, moved toward and
away from the camera until it sits on the edge of what changed. What
another moved piece changed is left out; a piece standing in front of it
hides part of it, which is said. The pictures are matched in brightness
first (the camera sets its own exposure), and a board slid between them
is slid back. The answer is in mm toward h and toward 8 from the
square's middle, on the board as found in the second picture, as
`chess_mover.py look` gives it.

Drawn pictures (test_side_camera.py): within 0.6 mm, the piece drawn
as the two cylinders or as a real pawn; with a soft shadow beside it,
within 1.5 mm. Not yet tried on the real camera.

The lens
--------
Measured like the wrist camera's (camera_host.py capture and calibrate,
the chess board's own 7 x 7 inner corners, --free-board for the wooden
board). Without it, `place` fits a plain lens (no distortion, the
picture's middle) to the placement picture alone, and says so.
"""

import argparse
import datetime
import math
import pathlib
import sys
import time
import warnings

import cv2
import numpy as np
import yaml

HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path[:0] = [str(HERE), str(ROOT / 'vision')]
import board_find as bf  # noqa: E402
import chess_board as cb  # noqa: E402

LENS = ROOT / 'src/threevn_robot_description/config/mac_side_camera.yaml'
OUT = ROOT / 'datasets/chess'                  # pictures and the session log: not in git
LOG_PATH = OUT / 'session.log'
POSITION = OUT / 'position.txt'
TRIALS = ROOT / 'datasets/trials'
NAME = 'side-camera'                           # its records: datasets/calibration/side-camera-*.yaml
CAMERA_FROM = 'the laptop camera, fixed beside the board'

SIZE = (1280, 720)       # the FaceTime HD camera's widest picture at this size: its whole view
WARMUP = 15              # pictures thrown away while the camera sets its exposure
SETTLE_S = 0.5
FLUSH = 5                # pictures the camera held while things moved, thrown away
AVERAGE = 4              # pictures averaged into one still: less noise
STEADY_S = 2.0           # placing: the board found this long, still, and it is taken
STEADY_PX = 1.5
ONE_VIEW_HFOV = 65.0     # deg: the first guess of a lens fitted to the placement picture alone
PLACE_RMS_WARN = 1.0     # px
CONTRAST_MIN = 25.0      # grey levels, the light squares over the dark ones
AXIS_WARN_DEG = 30.0     # the camera this far round from a side of the board: left and right unclear
OFF_BY_ONE = 0.4         # of the squares' own contrast: the rows past a side say the grid is a square off
WIDE = 0.05              # m: a board moved up to this far is followed
SEARCH = 0.016           # m from the square's middle a piece is looked for: short of the next square's
COARSE = 0.001           # m between the places tried first
FINE = 0.00025           # m, then, about the best
FINE_SPAN = 0.00125
PLATEAU = 0.98           # of the best: the places that fit about as well, averaged
RING = 32                # points round each rim
OCCLUDE_GROW = 0.003     # m: a piece standing in front may be this far off its square's middle
CHANGED_GROW = 0.008     # m: another piece moved, its place left out this much wider
DIFF_MIN = 15.0          # colour distance (0-441): less is not a change
WARP_MIN = 0.0003        # m: a board slid more between the pictures, and the first is slid back
FOUND_MIN = 0.2          # of the piece's outline in view that changed: less, and no piece is there
FILLED_WARN = 0.45
VISIBLE_WARN = 0.4
EXPLAINED_WARN = 0.6
EDGE_WARN = 0.0015       # m from the edge of what was searched
HIDDEN_MAX = 0.75        # of a piece's outline hidden, at its square's middle: not measured from here
FOOT_SPAN = 0.006        # m toward and away from the camera the front of the base is looked for
FOOT_STEP = 0.0001
FOOT_ARC_DEG = 70.0      # the front of the base's bottom rim: this far each way from facing the camera
FOOT_PROBE_PX = 1.5      # inside and outside the rim, the change looked at
FOOT_MIN = 0.3           # how clearly the base must stand out against the board in front of it
FOOT_USED_MIN = 0.5      # of the rim's points in view
MOVED_WARN = 0.010       # m: the board further than this from where the camera was placed, and it is said


class NotFound(RuntimeError):
    """The board, or the piece, is not where it should be in the picture."""


_log = None
_talk = None     # while chess_mover drives a Watch: its own say, so it goes into its session log


def say(text=''):
    if _talk is not None:
        _talk(text)
        return
    print(text, flush=True)
    if _log:
        _log.write(text + '\n')
        _log.flush()


def stamp():
    return datetime.datetime.now().strftime('%Y-%m-%d_%H%M%S')


def rel(path):
    path = pathlib.Path(path)
    return str(path.relative_to(ROOT)) if path.is_relative_to(ROOT) else str(path)


def records():
    return cb.RECORDS


# ------------------------------------------------------------ the lens

def load_lens(path=LENS):
    """The measured lens: {'k', 'd', 'size', 'from', 'provenance'}, or None if there is none yet."""
    path = pathlib.Path(path)
    if not path.exists():
        return None
    sys.path.insert(0, str(ROOT / 'src/threevn_perception'))
    from threevn_perception import camera_model  # noqa: PLC0415
    model = camera_model.load(path)
    return {'k': np.array(model.k, float).reshape(3, 3), 'd': np.array(model.d, float),
            'size': (model.width, model.height), 'from': rel(path), 'provenance': model.provenance}


def corner_points():
    """The 49 inner corners in the finder's order, the board's own frame (first corner, m)."""
    cols, rows = cb.PATTERN
    pts = np.zeros((cols * rows, 3))
    pts[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * cb.SQUARE
    return pts


def find_corners(image):
    import camera_host  # noqa: PLC0415
    found = camera_host.find_corners(image, cb.PATTERN)
    return None if found is None else found.reshape(-1, 2).astype(float)


def lens_from_one_view(corners, size, hfov_deg=ONE_VIEW_HFOV):
    """
    A plain lens from one picture of the board: the focal length only, the middle of the
    picture its centre, no distortion. One board seen at a slant pins the focal length
    down; the distortion it cannot. Returns (k, d, rms px).
    """
    w, h = size
    f = w / 2 / math.tan(math.radians(hfov_deg) / 2)
    k0 = np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1]])
    flags = (cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_PRINCIPAL_POINT | cv2.CALIB_FIX_ASPECT_RATIO
             | cv2.CALIB_ZERO_TANGENT_DIST | cv2.CALIB_FIX_K1 | cv2.CALIB_FIX_K2 | cv2.CALIB_FIX_K3)
    rms, k, d, _, _ = cv2.calibrateCamera([corner_points().astype(np.float32)],
                                          [corners.reshape(-1, 1, 2).astype(np.float32)],
                                          (w, h), k0, np.zeros(5), flags=flags)
    return k, np.zeros(5), float(rms)


# ------------------------------------------------------------ where the camera stands

def pose_of(corners, k, d, pts=None):
    """
    The board's first corner frame in the camera's (4 x 4), and the fit's error, px rms.
    `pts`: the corners' places in that frame (corner_points() when all 49 are given).
    """
    pts = corner_points() if pts is None else pts
    ok, rvec, tvec = cv2.solvePnP(pts, corners.reshape(-1, 1, 2), k, d, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        raise NotFound('the board\'s corners do not fit a board')
    m = np.eye(4)
    m[:3, :3], m[:3, 3] = cv2.Rodrigues(rvec)[0], tvec.ravel()
    px, _ = cv2.projectPoints(pts, rvec, tvec, k, d)
    rms = float(np.sqrt(np.mean(np.sum((px.reshape(-1, 2) - corners) ** 2, axis=1))))
    return m, rms


def orient(corner0_in_camera, white):
    """
    The board's own frame (its middle, x toward h, y toward 8, z up) in the camera's, from
    the corner frame and where white sits as the camera sees it: near (the board's side
    nearest the camera), far, left or right. Returns (4 x 4, how many degrees the camera
    is round from straight in front of the board's nearest side).
    """
    if white not in cb.SIDES:
        raise ValueError(f'white sits {", ".join(cb.SIDES)} as the laptop camera sees it, not {white!r}')
    m = np.asarray(corner0_in_camera, float)
    bx, by, bz, o = m[:3, 0], m[:3, 1], m[:3, 2], m[:3, 3]
    up = bz if float(bz @ -o) > 0 else -bz          # toward the camera
    centre = o + (cb.PATTERN[0] - 1) / 2 * cb.SQUARE * bx + (cb.PATTERN[1] - 1) / 2 * cb.SQUARE * by
    out = centre - float(centre @ up) * up           # from the camera out over the board, level
    out /= np.linalg.norm(out)
    left = np.cross(up, out)
    toward_white = {'near': -out, 'far': out, 'left': left, 'right': -left}[white]
    rank = cb.snap(-toward_white, (bx, by))
    file = np.cross(rank, up)
    side = cb.snap(out, (bx, by))
    round_deg = math.degrees(math.acos(max(-1.0, min(1.0, float(out @ side)))))
    t = np.eye(4)
    t[:3, 0], t[:3, 1], t[:3, 2], t[:3, 3] = file, rank, up, centre
    return t, round_deg


def table_board():
    """The board as it was placed, in its own frame: the frame every placement record uses."""
    return cb.Board(np.zeros(3), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


def square_contrast(image, board, camera_in_board, k, d):
    """The light squares' median grey over the dark ones', a1 dark as `board` names them."""
    grey = (image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)).astype(np.float32)
    spots = [(f + a, r + b) for r in range(8) for f in range(8)
             for a, b in ((0, 0), (-.3, -.3), (.3, -.3), (-.3, .3), (.3, .3))]
    pts = np.array([board.point(f, r) for f, r in spots])
    px, front = bf.to_pixels(pts, camera_in_board, k, d)
    v = bf.sample(grey, px, front).reshape(64, 5)
    with warnings.catch_warnings():
        warnings.simplefilter('ignore', RuntimeWarning)
        means = np.nanmedian(v, axis=1)
    dark = np.array([cb.dark(cb.square_name(f, r)) for r in range(8) for f in range(8)])
    return float(np.nanmedian(means[~dark]) - np.nanmedian(means[dark]))


def like_squares(grey, board, camera_in_board, k, d, axis, index):
    """
    How much a row of would-be squares looks like squares named as `board` names them:
    the median grey of those named light less that of those named dark. `axis` 0: the
    row of squares `index` along the files (a file, -1 the frame past a), 1: along the
    ranks. NaN when it is out of the picture.
    """
    cells = [(index, n) if axis == 0 else (n, index) for n in range(8)]
    spots = [(f + a, r + b) for f, r in cells for a, b in ((0, 0), (-.3, -.3), (.3, -.3), (-.3, .3), (.3, .3))]
    px, front = bf.to_pixels(np.array([board.point(f, r) for f, r in spots]), camera_in_board, k, d)
    v = bf.sample(grey, px, front).reshape(8, 5)
    dark = np.array([(f + r) % 2 == 0 for f, r in cells])
    with warnings.catch_warnings():
        warnings.simplefilter('ignore', RuntimeWarning)
        means = np.nanmedian(v, axis=1)
        return float(np.nanmedian(means[~dark]) - np.nanmedian(means[dark]))


def named_off(image, board, camera_in_board, k, d):
    """
    Whether the corner finder named the grid a square off (2026-12-21, the wrist camera:
    it can take the board's light edge strip for a row of corners). A grid named right
    has one row of squares past each side, then the frame; named a square off, it has
    the frame just past one side and two rows of squares past the other. Returns
    (files, ranks): where the real squares start, in squares from where they are named
    (0 right, +1 one further toward h or 8, -1 toward a or 1). NotFound if unclear.
    """
    grey = (image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)).astype(np.float32)
    out = []
    for axis in (0, 1):
        def like(i):
            return like_squares(grey, board, camera_in_board, k, d, axis, i)
        with warnings.catch_warnings():
            warnings.simplefilter('ignore', RuntimeWarning)
            inner = float(np.nanmedian([like(i) for i in range(1, 7)]))
        if not abs(inner) >= CONTRAST_MIN:
            out.append(0)               # too little contrast to tell: the colour check says so
            continue

        def squares(i):                 # 1 like the squares, 0 like none; 0.5 out of the picture
            v = like(i) / inner
            return 0.5 if math.isnan(v) else v
        on = squares(8) - squares(0)    # squares past the h (8) side, the frame at the a (1) side
        back = squares(-1) - squares(7)
        if on > OFF_BY_ONE and back > OFF_BY_ONE:
            raise NotFound('the board\'s edges are unclear past its squares: is the whole board in the '
                           'picture, its frame too, and nothing lying beside it?')
        out.append(1 if on > OFF_BY_ONE else -1 if back > OFF_BY_ONE else 0)
    return tuple(out)


def where_in_picture(px, size):
    w, h = size
    across = 'left' if px[0] < w / 2 else 'right'
    down = 'lower' if px[1] > h / 2 else 'upper'
    return f'{down} {across}'


def place(image, white, lens=None, camera='1'):
    """
    The camera against the EMPTY board in one picture: the placement record (a dict),
    or NotFound saying why. `lens` as load_lens gives it; None fits one to this picture.
    """
    h, w = image.shape[:2]
    corners = find_corners(image)
    if corners is None:
        raise NotFound('not all 49 places where four squares meet were found: is the board empty, '
                       'all of it in the picture, and lit evenly?')
    if lens is None:
        k, d, one_rms = lens_from_one_view(corners, (w, h))
        lens_record = {'from': 'this picture alone (no lens measured: make side-cam-lens)',
                       'provenance': 'one view', 'one_view_rms_px': round(one_rms, 3)}
    else:
        if tuple(lens['size']) != (w, h):
            raise NotFound(f'the picture is {w} x {h}, the lens was measured at {lens["size"][0]} x '
                           f'{lens["size"][1]}: the same size, or the lens again')
        k, d = lens['k'], lens['d']
        lens_record = {'from': lens['from'], 'provenance': lens['provenance']}
    corner0, rms = pose_of(corners, k, d)
    to_board, round_deg = orient(corner0, white)
    camera_in_board = np.linalg.inv(to_board)
    board = table_board()
    files, ranks = named_off(image, board, camera_in_board, k, d)
    named = None
    if files or ranks:
        # The finder took the edge strip for a row of corners: that row left out, the rest fitted
        # again, the names moved one square away from it.
        xy = bf.on_table(corners, camera_in_board, k, d, 0.0)[:, :2] / cb.SQUARE
        keep = np.ones(len(corners), bool)
        if files:
            keep &= np.abs(xy[:, 0] + 3 * files) > 0.5
        if ranks:
            keep &= np.abs(xy[:, 1] + 3 * ranks) > 0.5
        corners = corners[keep]
        corner0, rms = pose_of(corners, k, d, corner_points()[keep])
        to_board, round_deg = orient(corner0, white)
        to_board[:3, 3] += cb.SQUARE * (files * to_board[:3, 0] + ranks * to_board[:3, 1])
        camera_in_board = np.linalg.inv(to_board)
        if named_off(image, board, camera_in_board, k, d) != (0, 0):
            raise NotFound('the corners found do not line up with the board\'s squares, even a square over: '
                           'is the whole board in the picture, its frame too?')
        sides = [f'the {"a" if files > 0 else "h"} side' if files else '',
                 f'the {"1" if ranks > 0 else "8"} side' if ranks else '']
        named = ('the corner finder took the board\'s edge strip on ' + ' and '.join(x for x in sides if x)
                 + ' for a row of corners: that row left out, the squares named again a square over')
    contrast = square_contrast(image, board, camera_in_board, k, d)
    if contrast < -CONTRAST_MIN:
        others = {'near': 'left or right', 'far': 'left or right', 'left': 'near or far',
                  'right': 'near or far'}[white]
        raise NotFound(f'with white sitting {white}, a1 comes out a light square: white sits {others} '
                       'as the laptop camera sees it (near: the board\'s side nearest the camera)')
    if contrast < CONTRAST_MIN:
        raise NotFound(f'the light and dark squares differ by only {contrast:.0f} grey levels: more light?')
    seen = bf.on_table(corners, camera_in_board, k, d, 0.0)[:, :2]
    grid = bf.grid_points(board)[:, :2]
    offsets = np.zeros((len(bf.INNER), 2))
    for p in seen:
        n = int(np.argmin(np.linalg.norm(grid - p, axis=1)))
        offsets[n] = p - grid[n]
    eye = camera_in_board[:3, 3]
    a1, _ = bf.to_pixels([board.centre_of('a1')], camera_in_board, k, d)
    record = {
        'what': 'where the laptop camera stands against the chess board (skills/chess/side_camera.py place)',
        'date': datetime.date.today().isoformat(),
        'taken': datetime.datetime.now().isoformat(timespec='seconds'),
        'provenance': 'measured',
        'camera': str(camera),
        'size': [int(w), int(h)],
        'lens': dict(lens_record, k=[round(float(v), 4) for v in np.asarray(k).ravel()],
                     d=[round(float(v), 6) for v in np.asarray(d).ravel()[:5]]),
        'white_sits': f'{white} (as the laptop camera sees it)',
        'frame': 'the board as placed: its middle, x toward h, y toward 8, z up, m',
        'camera_in_board': [[round(float(v), 6) for v in row] for row in camera_in_board],
        'camera_mm': {'toward_h': round(float(eye[0]) * 1000, 1), 'toward_8': round(float(eye[1]) * 1000, 1),
                      'over_the_board': round(float(eye[2]) * 1000, 1),
                      'from_the_middle': round(float(np.linalg.norm(eye[:2])) * 1000, 1),
                      'looking_down_deg': round(math.degrees(math.atan2(eye[2], np.linalg.norm(eye[:2]))), 1),
                      'round_from_a_side_deg': round(round_deg, 1)},
        'fit': dict({'corners': len(corners), 'rms_px': round(rms, 3),
                     'offsets_mm_median': round(float(np.median(np.linalg.norm(offsets, axis=1))) * 1000, 2)},
                    **({'named_again': named} if named else {})),
        'contrast': round(contrast, 1),
        'a1_in_picture': [round(float(v), 1) for v in a1[0]],
        'offsets_mm': [[round(float(v) * 1000, 3) for v in o] for o in offsets],
    }
    return record


class Placement:
    """A placement record, loaded: the camera's place against the board as placed, its lens."""

    def __init__(self, record, path=None):
        self.record, self.path = record, path
        self.cam = np.array(record['camera_in_board'], float)
        self.k = np.array(record['lens']['k'], float).reshape(3, 3)
        self.d = np.array(record['lens']['d'], float)
        self.size = tuple(record['size'])
        self.camera = str(record['camera'])
        self.offsets = np.array(record['offsets_mm'], float) / 1000
        self.board = table_board()

    @property
    def name(self):
        return self.path.name if self.path else 'the placement'

    def empty_picture(self):
        path = self.record.get('picture')
        if not path or not (ROOT / path).exists():
            return None
        return cv2.imread(str(ROOT / path))


def load_place(path=None, folder=None):
    """
    The newest placement in `folder` (default datasets/calibration), or `path`;
    FileNotFoundError when the camera was never placed.
    """
    if path is None:
        folder = pathlib.Path(folder) if folder is not None else records()
        latest = folder / f'{NAME}-latest.txt'
        if not latest.exists():
            raise FileNotFoundError('the laptop camera is not placed yet: make side-place WHITE=... '
                                    'with the board empty')
        path = folder / latest.read_text().strip()
    path = pathlib.Path(path)
    placement = Placement(yaml.safe_load(path.read_text()), path)
    lens = load_lens()
    if lens is not None and placement.record['lens'].get('provenance') == 'one view':
        say(f'  note: {placement.name} was placed before the lens was measured: place it again '
            '(make side-place) to use the measured lens')
    elif lens is not None and not np.allclose(lens['k'], placement.k, atol=0.05):
        say(f'  WARN  the lens was measured again after {placement.name}: place the camera again '
            '(make side-place)')
    return placement


def save_place(record, picture):
    """The record into datasets/calibration (and the latest pointer), the picture beside the others."""
    when = stamp()
    folder = OUT / f'side-place-{when}'
    folder.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(folder / 'empty.png'), picture)
    record['picture'] = rel(folder / 'empty.png')
    path = records() / f'{NAME}-{when}.yaml'
    path.write_text(yaml.safe_dump(record, sort_keys=False))
    (records() / f'{NAME}-latest.txt').write_text(path.name + '\n')
    return path, folder


def locate(image, placement):
    """
    The board found in a picture, near where it was placed: (Board, board_find's result).
    NotFound, in plain words, when it is not near there.
    """
    try:
        found = bf.find(image, placement.board, placement.cam, placement.k, placement.d, placement.offsets,
                        wide=WIDE)
    except bf.NotFound as exc:
        text = str(exc).replace('(make chess-board)', '(make side-place, the board empty)')
        text = text.replace('(is it the wrist camera?)', f'(is camera {placement.camera} the laptop camera?)')
        text = text.replace('measure it again', 'place the laptop camera again')
        raise NotFound(f'the board: {text}') from exc
    return found['board'], found


# ------------------------------------------------------------ a piece, as the camera sees it

def parts(sizes, grow=0.0):
    """A piece's two upright cylinders: (radius, bottom, top), m."""
    base_top = sizes.get('base_height_mm', cb.BASE_HEIGHT_MM) / 1000
    return [(sizes['base_mm'] / 2000 + grow, 0.0, base_top),
            (sizes.get('body_mm', sizes['base_mm']) / 2000 + grow, base_top, sizes['height_mm'] / 1000 + grow)]


def rims(board, at, sizes, grow=0.0):
    """The rims of a piece's cylinders, standing at each of `at` (n x 3): (n, cylinders, 2 * RING, 3)."""
    t = np.linspace(0, 2 * math.pi, RING, endpoint=False)
    ring = np.cos(t)[:, None] * board.file_axis + np.sin(t)[:, None] * board.rank_axis
    shapes = np.stack([np.concatenate([r * ring + z0 * board.up, r * ring + z1 * board.up])
                       for r, z0, z1 in parts(sizes, grow)])
    return np.asarray(at, float).reshape(-1, 1, 1, 3) + shapes[None]


def project(points, camera_in_board, k, d):
    """Points (..., 3) -> pixels (..., 2) and whether each is in front of the camera."""
    shape = points.shape[:-1]
    into = np.linalg.inv(camera_in_board)
    pc = points.reshape(-1, 3) @ into[:3, :3].T + into[:3, 3]
    px, _ = cv2.projectPoints(pc.reshape(-1, 1, 3), np.zeros(3), np.zeros(3), k, d)
    return px.reshape(*shape, 2), (pc[:, 2] > 0.02).reshape(shape)


def fill(mask, polys, origin, value=255):
    """Each polygon's hull, filled into `mask` (uint8) at a sixteenth of a pixel, its edge smooth."""
    for poly in polys:
        hull = cv2.convexHull(np.round((np.asarray(poly) - origin) * 16).astype(np.int32))
        cv2.fillConvexPoly(mask, hull, value, cv2.LINE_AA, shift=4)
    return mask


def outline(shape, polys, origin):
    return fill(np.zeros(shape, np.uint8), polys, origin).astype(np.float32) / 255


def warp_onto(picture, board_from, board_to, placement):
    """`picture`, taken with the board at `board_from`, as it would look with it at `board_to`."""
    a, _ = bf.to_pixels(bf.grid_points(board_from), placement.cam, placement.k, placement.d)
    b, _ = bf.to_pixels(bf.grid_points(board_to), placement.cam, placement.k, placement.d)
    h, _ = cv2.findHomography(a, b)
    return cv2.warpPerspective(picture, h, (picture.shape[1], picture.shape[0]), borderMode=cv2.BORDER_REPLICATE)


def furthest(a, b):
    """How far apart two boards are at their furthest square, m."""
    return max(float(np.linalg.norm(a.centre_of(n) - b.centre_of(n))) for n in ('a1', 'a8', 'h1', 'h8'))


def measure(before, after, placement, board, square, sizes, others=(), changed=(), board_before=None):
    """
    Where the piece on `square` stands, from a picture with the square empty (`before`) and
    one with the piece on it (`after`), both from the placed camera; `board` is the board as
    found in `after`, `board_before` in `before` (None: the same). `others`: (square, sizes)
    of the pieces that stood still; `changed`: (square, sizes) of the other pieces that moved
    (as they stood before or after), left out. Returns a dict, or raises NotFound.
    """
    k, d, cam = placement.k, placement.d, placement.cam
    if board_before is not None and furthest(board_before, board) > WARP_MIN:
        before = warp_onto(before, board_before, board, placement)
    middle = board.centre_of(square)
    n = int(round(SEARCH / COARSE))
    steps = np.arange(-n, n + 1) * COARSE
    grid = np.array([(a, b) for b in steps for a in steps])
    at = middle + grid[:, :1] * board.file_axis + grid[:, 1:] * board.rank_axis
    px, front = project(rims(board, at, sizes), cam, k, d)
    if not front.all():
        raise NotFound(f'{square} is behind the camera')
    h, w = after.shape[:2]
    lo, hi = px.reshape(-1, 2).min(axis=0), px.reshape(-1, 2).max(axis=0)
    pad = np.maximum(40, 0.5 * (hi - lo))
    x0, y0 = np.floor(np.maximum(lo - pad, 0)).astype(int)
    x1, y1 = np.ceil(np.minimum(hi + pad, (w, h))).astype(int)
    if (lo < 0).any() or hi[0] > w or hi[1] > h:
        raise NotFound(f'the piece on {square} is not all in the picture')
    origin, shape = np.array([x0, y0], float), (y1 - y0, x1 - x0)
    # Where the piece may be (any place tried), what else moved (left out), what stands in front.
    could = fill(np.zeros(shape, np.uint8), px.reshape(-1, 2 * RING, 2), origin)
    could = cv2.dilate(could, np.ones((7, 7), np.uint8)) > 0
    eye = cam[:3, 3]
    out = np.zeros(shape, np.uint8)
    for sq, s in changed:
        polys, ok = project(rims(board, [board.centre_of(sq)], s, CHANGED_GROW), cam, k, d)
        if ok.all():
            fill(out, polys[0], origin)
    hidden = np.zeros(shape, np.uint8)
    far = float(np.linalg.norm(middle + board.up * sizes['height_mm'] / 2000 - eye))
    for sq, s in others:
        c = board.centre_of(sq)
        if np.linalg.norm(c + board.up * s['height_mm'] / 2000 - eye) < far:
            polys, ok = project(rims(board, [c], s, OCCLUDE_GROW), cam, k, d)
            if ok.all():
                fill(hidden, polys[0], origin)
    seen = (out == 0) & (hidden == 0)
    # What changed: the first picture's brightness matched to the second's where nothing should have.
    b = before[y0:y1, x0:x1].astype(np.float32)
    a = after[y0:y1, x0:x1].astype(np.float32)
    quiet = ~could & (out == 0)
    gain = np.ones(3, np.float32)
    if quiet.sum() > 200:
        gain = np.clip(np.median(a[quiet], axis=0) / np.maximum(np.median(b[quiet], axis=0), 1.0), 0.6, 1.6)
    diff = cv2.GaussianBlur(np.linalg.norm(a - b * gain, axis=2), (0, 0), 0.5)
    level = float(np.median(diff[quiet])) if quiet.sum() > 200 else 0.0
    threshold = max(DIFF_MIN, 4.0 * level)
    # Each pixel against the strongest change near it: half of it is half the piece, whatever the
    # contrast. A plain threshold spreads a light piece past its edge against a dark square and
    # stops short of it against a light one, and the fit leans toward the dark side (2026-12-21:
    # 1 mm, drawn pictures).
    strongest = cv2.dilate(diff, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7)))
    with np.errstate(invalid='ignore', divide='ignore'):
        share = np.where(strongest >= threshold, diff / strongest, 0.0)
    change = np.clip((share - 0.25) / 0.5, 0.0, 1.0) * seen

    def score(polys):
        s = outline(shape, polys, origin)
        return float(np.sum(s * change)), s

    at_middle = outline(shape, project(rims(board, [middle], sizes), cam, k, d)[0][0], origin)
    if float(np.sum(at_middle * seen)) < (1 - HIDDEN_MAX) * float(at_middle.sum()):
        raise NotFound(f'{square} is hidden from the laptop camera by other pieces that moved or stand in '
                       'front of it: not measured from this side')
    coarse = np.array([score(px[i])[0] for i in range(len(grid))])
    best = int(np.argmax(coarse))
    near = grid[best]
    m = int(round(FINE_SPAN / FINE))
    fine_steps = np.arange(-m, m + 1) * FINE
    fine = np.array([(near[0] + a, near[1] + b) for b in fine_steps for a in fine_steps])
    at_fine = middle + fine[:, :1] * board.file_axis + fine[:, 1:] * board.rank_axis
    fine_px, _ = project(rims(board, at_fine, sizes), cam, k, d)
    scores = np.array([score(fine_px[i])[0] for i in range(len(fine))])
    top = float(scores.max())
    if top <= 0:
        raise NotFound(f'nothing changed on {square} between the two pictures: no piece put there?')
    weight = np.maximum(scores - PLATEAU * top, 0.0)
    if weight.sum() <= 0:
        weight = (scores >= top).astype(float)
    got = (fine * weight[:, None]).sum(axis=0) / weight.sum()
    foot = middle + got[0] * board.file_axis + got[1] * board.rank_axis
    # Toward and away from the camera, the outline's height in the picture says where it stands only
    # as well as two cylinders describe the piece (a real pawn flares and has a ball for a head:
    # 3 mm off, drawn). The front of its base, where it meets the board, does not depend on that.
    nearer, clear, used = foot_edge(change, seen, board, foot, sizes, cam, k, d, origin)
    depth_from = 'its outline'
    if clear >= FOOT_MIN and used >= FOOT_USED_MIN:
        foot = nearer
        got = [float((foot - middle) @ board.file_axis), float((foot - middle) @ board.rank_axis)]
        depth_from = 'the front of its base'
    final, _ = project(rims(board, [foot], sizes), cam, k, d)
    covered, s = score(final[0])
    whole = float(s.sum())
    in_view = float(np.sum(s * seen))
    nearby = float(np.sum(change * could))
    fit = {'filled': round(covered / max(in_view, 1e-9), 2),
           'visible': round(in_view / max(whole, 1e-9), 2),
           'explained': round(covered / max(nearby, 1e-9), 2),
           'at_edge': bool(np.max(np.abs(got)) > SEARCH - EDGE_WARN),
           'depth_from': depth_from, 'base_edge': round(clear, 2),
           'gain': [round(float(g), 3) for g in gain], 'threshold': round(threshold, 1)}
    if fit['filled'] < FOUND_MIN:
        raise NotFound(f'no piece seen on {square}: only {fit["filled"]:.0%} of where it would be changed')
    files, ranks = board.offset_mm(square, foot)
    return {'square': square, 'foot': foot, 'offset_mm': {'files': round(files, 1), 'ranks': round(ranks, 1)},
            'off_centre_mm': round(math.hypot(files, ranks), 1), 'fit': fit,
            'box': (x0, y0, x1, y1), 'change': change, 'outline': final[0]}


def foot_edge(change, seen, board, foot, sizes, cam, k, d, origin):
    """
    The piece moved toward or away from the camera until the front of its base's bottom rim
    sits on the edge of what changed: inside it changed, just outside (the board in front)
    not. Returns (the foot there, how clearly: 0 to 1, the share of the rim's points in view).
    """
    eye = cam[:3, 3]
    toward = eye - foot
    toward -= float(toward @ board.up) * board.up
    toward /= np.linalg.norm(toward)
    side = np.cross(board.up, toward)
    turn = np.radians(np.linspace(-FOOT_ARC_DEG, FOOT_ARC_DEG, 15))
    out = np.cos(turn)[:, None] * toward + np.sin(turn)[:, None] * side            # (A, 3)
    r = sizes['base_mm'] / 2000
    shifts = np.arange(-FOOT_SPAN, FOOT_SPAN + FOOT_STEP / 2, FOOT_STEP)
    feet = foot[None] - shifts[:, None] * toward                                    # away from it: +
    rim = feet[:, None] + r * out[None]
    pts = np.stack([rim, rim + 0.001 * out[None]])                                  # (2, S, A, 3)
    px, _ = project(pts, cam, k, d)
    q, q2 = px[0] - origin, px[1] - origin
    step = q2 - q
    step /= np.maximum(np.linalg.norm(step, axis=-1, keepdims=True), 1e-9)
    inside, outside = q - FOOT_PROBE_PX * step, q + FOOT_PROBE_PX * step

    def at(points, image):
        m = points.reshape(-1, 2).astype(np.float32)
        v = cv2.remap(image.astype(np.float32), m[:, 0].reshape(1, -1), m[:, 1].reshape(1, -1),
                      cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=-1.0)
        return v.reshape(points.shape[:-1])

    c_in, c_out = at(inside, change), at(outside, change)
    ok = (at(q, seen.astype(np.float32)) > 0.5) & (c_in >= 0) & (c_out >= 0)
    edge = np.where(ok, c_in - c_out, 0.0).sum(axis=1) / np.maximum(ok.sum(axis=1), 1)
    best = float(edge.max())
    weight = np.maximum(edge - 0.9 * best, 0.0)
    if best <= 0 or weight.sum() <= 0:
        return foot, 0.0, 0.0
    shift = float((shifts * weight).sum() / weight.sum())
    i = int(np.argmin(np.abs(shifts - shift)))
    return foot - shift * toward, best, float(ok[i].mean())


def doubts(fit):
    """What the fit's numbers say about how far to trust it, in words."""
    out = []
    if fit['at_edge']:
        out.append(f'it came out at the edge of the {SEARCH * 1000:.0f} mm looked over: it may be '
                   'further off, or fallen over')
    if fit['visible'] < VISIBLE_WARN:
        out.append(f'only {fit["visible"]:.0%} of it is in view: pieces in front hide it from here')
    if fit['filled'] < FILLED_WARN:
        out.append(f'only {fit["filled"]:.0%} of its outline changed: it looks much like what is behind it')
    if fit.get('depth_from') == 'its outline':
        out.append('the front of its base does not stand out against the board: how far toward or away '
                   'from the camera it stands is from its outline, which the pieces file gives only roughly')
    if fit['explained'] < EXPLAINED_WARN:
        out.append(f'it explains only {fit["explained"]:.0%} of what changed near it: the arm, a hand, '
                   'a shadow or another piece in the picture?')
    return out


def draw(after, board, placement, square, result=None):
    """The picture marked: the board's squares (thin), the square (green), the piece found (yellow)."""
    k, d, cam = placement.k, placement.d, placement.cam
    out = after.copy()
    lines = []
    for i in range(9):
        lines.append((board.point(i - 0.5, -0.5), board.point(i - 0.5, 7.5)))
        lines.append((board.point(-0.5, i - 0.5), board.point(7.5, i - 0.5)))
    for a, b in lines:
        px, ok = bf.to_pixels(np.linspace(a, b, 20), cam, k, d)
        if ok.all():
            cv2.polylines(out, [np.round(px * 4).astype(np.int32)], False, (160, 160, 160), 1, cv2.LINE_AA, 2)
    f, r = cb.parse_square(square)
    corners = [board.point(f + a, r + b) for a, b in ((-.5, -.5), (.5, -.5), (.5, .5), (-.5, .5))]
    px, _ = bf.to_pixels(np.array(corners + [board.centre_of(square)]), cam, k, d)
    cv2.polylines(out, [np.round(px[:4] * 4).astype(np.int32)], True, (0, 220, 0), 1, cv2.LINE_AA, 2)
    cv2.drawMarker(out, tuple(int(v) for v in px[4]), (0, 220, 0), cv2.MARKER_CROSS, 12, 1)
    if result is not None:
        for poly in result['outline']:
            hull = cv2.convexHull(np.round(poly * 4).astype(np.int32))
            cv2.polylines(out, [hull], True, (0, 230, 255), 1, cv2.LINE_AA, 2)
        foot, _ = bf.to_pixels([result['foot']], cam, k, d)
        cv2.circle(out, tuple(int(v) for v in foot[0]), 3, (0, 0, 255), -1, cv2.LINE_AA)
        o = result['offset_mm']
        cv2.putText(out, f'{square}: {o["files"]:+.1f} mm toward h, {o["ranks"]:+.1f} toward 8',
                    (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 230, 255), 2, cv2.LINE_AA)
    return out


def close_up(marked, box, scale=3):
    x0, y0, x1, y1 = box
    return cv2.resize(marked[y0:y1, x0:x1], None, fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST)


# ------------------------------------------------------------ the position and the trials

def landed_squares(before, after):
    """The squares a move put a piece on: each that holds another piece than before (castling: two)."""
    return sorted(sq for sq, letter in after.items() if before.get(sq) != letter)


def pieces_around(before, after, square, pieces):
    """(others, changed) for measure(): the pieces that stood still, and the other places that changed."""
    others = [(sq, cb.piece_sizes(pieces, letter)) for sq, letter in after.items()
              if sq != square and before.get(sq) == letter]
    changed = [(sq, cb.piece_sizes(pieces, letter)) for sq, letter in after.items()
               if sq != square and before.get(sq) != letter]
    changed += [(sq, cb.piece_sizes(pieces, letter)) for sq, letter in before.items()
                if sq != square and after.get(sq) != letter]
    return others, changed


def newest_trial():
    last = sorted(TRIALS.glob('chess-*.yaml'))
    if not last:
        return None, None
    return last[-1], yaml.safe_load(last[-1].read_text())


def add_to_trial(result, path=None, trial=None):
    """Into the newest chess trial's `landed`, as chess_mover.py look does: if it is done, and moved there."""
    if path is None:
        path, trial = newest_trial()
    if path is None:
        say('  no chess trial to add it to')
        return None
    if trial.get('outcome') != 'done':
        say(f'  not added to {rel(path)}: that move did not finish ({trial.get("outcome")})')
        return None
    put = [s.get('to') for s in trial.get('steps') or trial.get('plan') or []]
    if put and result['square'] not in put:
        say(f'  not added to {rel(path)}: that move put nothing on {result["square"]} '
            f'({", ".join(str(p) for p in put)})')
        return None
    import landings  # noqa: PLC0415
    landings.add(path, OUT, result)        # into the trial as it is by now: a click may have come into it since
    say(f'  added to {rel(path)}')
    return path


# ------------------------------------------------------------ the camera

class Camera:
    """The laptop camera, opened at its size, giving stills (a few pictures averaged)."""

    def __init__(self, number, size):
        import camera_host  # noqa: PLC0415
        self.number = str(number)
        self.cap = camera_host.open_camera(camera_host.camera_source(number), size[0], size[1], autofocus=False)
        for _ in range(WARMUP):
            self.cap.read()

    def frame(self):
        ok, frame = self.cap.read()
        if not ok:
            raise RuntimeError(f'the laptop camera (camera {self.number}) gave no picture')
        return frame

    def still(self, count=AVERAGE):
        time.sleep(SETTLE_S)
        for _ in range(FLUSH):
            self.cap.read()
        frames = [self.frame().astype(np.float32) for _ in range(count)]
        return np.clip(np.mean(frames, axis=0) + 0.5, 0, 255).astype(np.uint8)

    def close(self):
        if self.cap is not None:
            self.cap.release()
            self.cap = None


def open_camera(number, size):
    return Camera(number, size)


def result_record(result, placement, found, reference, sizes, piece, folder):
    """What goes into the trial: as chess_mover.py look's, the camera named."""
    out = {'square': result['square'], 'piece': piece, 'piece_height_mm': sizes['height_mm'],
           'camera_from': f'{CAMERA_FROM} (camera {placement.camera}, {placement.name})',
           'offset_mm': result['offset_mm'], 'off_centre_mm': result['off_centre_mm'],
           'fit': result['fit'], 'compared_with': reference,
           'picture': rel(folder / f'side-{result["square"]}-marked.png')}
    if found is not None:
        out['board'] = {'how': found['how'], 'since_placed_mm': round(furthest(found['board'], placement.board)
                                                                      * 1000, 1)}
    worries = doubts(result['fit'])
    if piece == 'knight':
        worries.append('a knight\'s head is not round: across the camera\'s view this may be a few mm off')
    if found is not None and furthest(found['board'], placement.board) > MOVED_WARN:
        worries.append('the board is far from where the camera was placed: if it was not moved that far, '
                       'the squares are named wrong (make side-place again, the board empty)')
    if worries:
        out['doubts'] = worries
    return out


def measure_and_save(before, after, placement, board, found, square, sizes, piece, others, changed,
                     board_before, reference, folder):
    """measure(), its pictures saved in `folder`, said, and its trial record returned."""
    folder.mkdir(parents=True, exist_ok=True)
    result = measure(before, after, placement, board, square, sizes, others, changed, board_before)
    marked = draw(after, board, placement, square, result)
    cv2.imwrite(str(folder / f'side-{square}-marked.png'), marked)
    cv2.imwrite(str(folder / f'side-{square}-close.png'), close_up(marked, result['box']))
    cv2.imwrite(str(folder / f'side-{square}-change.png'), (result['change'] * 255).astype(np.uint8))
    out = result_record(result, placement, found, reference, sizes, piece, folder)
    o = out['offset_mm']
    say(f'  the {piece} on {square} is {out["off_centre_mm"]:.1f} mm from the centre: '
        f'{o["files"]:+.1f} toward h, {o["ranks"]:+.1f} toward 8 (the laptop camera)')
    for worry in out.get('doubts', []):
        say(f'  WARN  {worry}')
    say(f'  pictures: {rel(folder / f"side-{square}-close.png")} (close), side-{square}-marked.png')
    return out


class Watch:
    """
    The laptop camera through one chess move, for chess_mover.py move: a still before the arm
    moves, one after it is back at its rest, each piece it put down measured. It never stops
    the move: what goes wrong is said, and that measurement left out.
    """

    def __init__(self, placement, camera, folder, before, talk):
        self.placement, self.camera, self.folder, self.before, self.say = placement, camera, folder, before, talk

    @classmethod
    def start(cls, folder, wrist_camera=None, talk=say, records_in=None):
        """
        Placed (in `records_in`: the folder of the board record the move uses, so a test's move
        never finds the real one), and the camera opens: a Watch, its first still taken. Else None.
        """
        try:
            placement = load_place(folder=records_in)
        except FileNotFoundError:
            return None
        except Exception as exc:  # noqa: BLE001
            talk(f'  WARN  the laptop camera\'s placement: {exc}; landings not measured')
            return None
        if wrist_camera is not None and str(wrist_camera) == placement.camera:
            talk(f'  WARN  the laptop camera was placed as camera {placement.camera}, the wrist camera\'s '
                 'number: landings not measured. make camera-list, then make side-place again')
            return None
        try:
            camera = open_camera(placement.camera, placement.size)
            before = camera.still()
        except Exception as exc:  # noqa: BLE001
            talk(f'  WARN  the laptop camera (camera {placement.camera}): {exc}; landings not measured')
            return None
        folder.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(folder / 'side-before.png'), before)
        talk(f'  the laptop camera\'s picture before the move: {rel(folder / "side-before.png")}')
        return cls(placement, camera, folder, before, talk)

    def record(self):
        return {'placement': self.placement.name, 'camera': self.placement.camera,
                'before': rel(self.folder / 'side-before.png')}

    def landed(self, position_before, position_after, pieces):
        """Each square the move put a piece on, measured: a list for the trial's `landed`."""
        global _talk  # noqa: PLW0603
        _talk = self.say
        try:
            after = self.camera.still()
            cv2.imwrite(str(self.folder / 'side-after.png'), after)
            return measure_move(self.before, after, self.placement, position_before, position_after,
                                pieces, self.folder, rel(self.folder / 'side-before.png'))
        except Exception as exc:  # noqa: BLE001
            say(f'  WARN  the laptop camera: {exc}; landings not measured')
            return []
        finally:
            _talk = None

    def close(self):
        self.camera.close()


def measure_move(before, after, placement, position_before, position_after, pieces, folder, reference,
                 squares=None):
    """Every square the move put a piece on (or `squares`), measured: a list of trial records."""
    board, found = locate(after, placement)
    since = furthest(board, placement.board) * 1000
    say(f'  the board in the laptop camera\'s picture ({found["how"]}): {since:.1f} mm from where it was '
        'placed')
    if since > MOVED_WARN * 1000:
        say(f'  WARN  the board is {since:.0f} mm from where the laptop camera was placed against it. If it '
            'was not moved that far, the squares are named wrong: make side-place again, the board empty')
    board_before, empty = None, None
    try:
        board_before, _ = locate(before, placement)
    except NotFound as exc:
        say(f'  WARN  the picture before: {exc}; the board taken to be where it is now')
    out = []
    for square in squares or landed_squares(position_before, position_after):
        letter = position_after.get(square)
        if letter is None:
            say(f'  {square}: no piece there in the position: not measured')
            continue
        sizes = cb.piece_sizes(pieces, letter)
        piece = cb.NAMES[letter.lower()]
        others, changed = pieces_around(position_before, position_after, square, pieces)
        ref, ref_board, ref_name = before, board_before, reference
        if position_before.get(square):
            # A capture: the square was not empty before. The empty board's own picture instead.
            if empty is None:
                empty = placement.empty_picture()
            if empty is None:
                say(f'  {square}: a piece stood there before, and the empty board\'s picture is gone: '
                    'not measured')
                continue
            ref, ref_board = empty, placement.board
            ref_name = f'{placement.record.get("picture")} (the empty board: a capture)'
            say(f'  {square}: a capture, compared with the empty board\'s picture from the placement '
                '(the light may have changed since)')
        try:
            out.append(measure_and_save(ref, after, placement, board, found, square, sizes, piece, others,
                                        changed, ref_board, ref_name, folder))
        except NotFound as exc:
            say(f'  WARN  {square}: {exc}')
            out.append({'square': square, 'piece': piece, 'camera_from': CAMERA_FROM,
                        'not_measured': str(exc)})
    return out


# ------------------------------------------------------------ the commands

def show(picture, title, wait_s=60):
    """A picture in a window until a key, or `wait_s`."""
    h, w = picture.shape[:2]
    scale = min(1.0, 1200 / w)
    cv2.imshow(title, cv2.resize(picture, None, fx=scale, fy=scale) if scale < 1 else picture)
    cv2.waitKey(int(wait_s * 1000))
    cv2.destroyAllWindows()


def cmd_place(args):
    lens = load_lens()
    size = tuple(lens['size']) if lens else (args.width, args.height)
    if lens is None:
        say('  no measured lens yet (make side-cam-lens-capture, then make side-cam-lens): one is fitted '
            'to this picture alone. Fine to start; measure the lens for the best answers.')
    say(f'\n  PLACE. The laptop camera {args.camera} fixed where it will stay, the board EMPTY, all of it in '
        'view. If this Mac has Center Stage, turn it off (Control Centre, Video Effects): it moves the '
        'picture by itself.')
    say('  The picture is taken once the board has been found, still, for '
        f'{STEADY_S:g} s (or SPACE). Q stops.')
    camera = open_camera(args.camera, size)
    try:
        held, since = None, time.monotonic()
        while True:
            frame = camera.frame()
            corners = find_corners(frame)
            now = time.monotonic()
            if corners is None or held is None or np.max(np.linalg.norm(corners - held, axis=1)) > STEADY_PX:
                since = now
            held = corners
            view = frame.copy()
            if corners is not None:
                cv2.drawChessboardCorners(view, cb.PATTERN, corners.reshape(-1, 1, 2).astype(np.float32), True)
                text = f'board found: hold still... {max(0.0, STEADY_S - (now - since)):.1f} s'
            else:
                text = 'not all 49 corners found: the board empty, all of it in view, lit evenly'
            cv2.putText(view, text, (12, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 230, 255), 2, cv2.LINE_AA)
            if not args.no_window:
                h, w = view.shape[:2]
                scale = min(1.0, 1200 / w)
                cv2.imshow('laptop camera: the empty board (SPACE takes it, Q stops)',
                           cv2.resize(view, None, fx=scale, fy=scale) if scale < 1 else view)
                key = cv2.waitKey(30) & 0xFF
            else:
                key = -1
            if key in (ord('q'), 27):
                say('  stopped: nothing saved')
                return 1
            if corners is not None and (now - since >= STEADY_S or key == ord(' ')):
                break
        still = camera.still(2 * AVERAGE)
    finally:
        camera.close()
        if not args.no_window:
            cv2.destroyAllWindows()
    record = place(still, args.white, lens, args.camera)
    path, folder = save_place(record, still)
    board = table_board()
    p = Placement(record, path)
    marked = draw(still, board, p, 'a1')
    for n in cb.all_squares():
        px, _ = bf.to_pixels([board.centre_of(n)], p.cam, p.k, p.d)
        cv2.putText(marked, n, tuple(int(v) - 8 for v in px[0]), cv2.FONT_HERSHEY_SIMPLEX, 0.35,
                    (0, 0, 255), 1, cv2.LINE_AA)
    cv2.imwrite(str(folder / 'marked.png'), marked)
    c = record['camera_mm']
    say(f'\n  placed: the camera {c["from_the_middle"]:.0f} mm from the board\'s middle, '
        f'{c["over_the_board"]:.0f} mm over it, looking down {c["looking_down_deg"]:.0f} deg; '
        f'{record["fit"]["corners"]} corners, {record["fit"]["rms_px"]:.2f} px rms')
    say(f'  a1 is the dark corner square at the {where_in_picture(record["a1_in_picture"], p.size)} of the '
        f'picture: check the names in {rel(folder / "marked.png")}')
    if record['fit'].get('named_again'):
        say(f'  note: {record["fit"]["named_again"]}')
    if record['fit']['rms_px'] > PLACE_RMS_WARN:
        say('  WARN  the corners fit the board loosely: measure the lens (make side-cam-lens)')
    if c['round_from_a_side_deg'] > AXIS_WARN_DEG:
        say(f'  WARN  the camera is {c["round_from_a_side_deg"]:.0f} deg round from facing a side of the '
            'board: check a1 in the picture')
    if c['looking_down_deg'] < 20:
        say(f'  note: it looks down only {c["looking_down_deg"]:.0f} deg: higher, and pieces hide less '
            'of each other')
    say(f'  saved {rel(path)}')
    if not args.no_window:
        show(marked, 'placed: the squares as named (any key closes)')
    return 0


def cmd_check(args):
    placement = load_place(args.place)
    camera = open_camera(args.camera or placement.camera, placement.size)
    try:
        picture = camera.still()
    finally:
        camera.close()
    folder = OUT / f'side-check-{stamp()}'
    folder.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(folder / 'seen.png'), picture)
    board, found = locate(picture, placement)
    since = furthest(board, placement.board) * 1000
    marked = draw(picture, board, placement, 'a1')
    cv2.imwrite(str(folder / 'marked.png'), marked)
    say(f'  the board found ({found["how"]}, {found["rms_mm"]:.1f} mm rms): {since:.1f} mm from where it '
        f'was placed (along the files {found["along_mm"]["files"]:+.1f}, the ranks '
        f'{found["along_mm"]["ranks"]:+.1f} mm, turned {found["turned_deg"]:+.1f} deg)')
    say(f'  picture: {rel(folder / "marked.png")}')
    if not args.no_window:
        show(marked, 'the board where it was found (any key closes)')
    return 0


def read_position(args, trial):
    if args.fen:
        return cb.parse_fen(args.fen)
    if POSITION.exists():
        return cb.parse_fen(POSITION.read_text())
    if trial and trial.get('position_after'):
        return cb.parse_fen(trial['position_after'])
    raise ValueError('no position (datasets/chess/position.txt): give FEN=...')


def cmd_look(args):
    placement = load_place(args.place)
    pieces = cb.load_pieces(args.pieces or cb.PIECES)
    path, trial = newest_trial()
    after_position = read_position(args, trial)
    square = args.square.lower()
    cb.parse_square(square)
    if args.piece:
        letter = next(k for k, v in cb.NAMES.items() if v == args.piece)
        after_position = dict(after_position)
        if after_position.get(square, '').lower() != letter:
            after_position[square] = letter
    if square not in after_position:
        raise ValueError(f'which piece is on {square}? Give PIECE=pawn (or another)')
    side = (trial or {}).get('side_camera') or {}
    before, reference, before_position = None, None, None
    if args.before:
        before, reference = cv2.imread(args.before), args.before
    elif trial and trial.get('outcome') == 'done' and side.get('before') and (ROOT / side['before']).exists():
        before, reference = cv2.imread(str(ROOT / side['before'])), side['before']
        before_position = cb.parse_fen(trial['position_before'])
    if before is None:
        before = placement.empty_picture()
        reference = f'{placement.record.get("picture")} (the empty board, from the placement)'
        if before is None:
            raise FileNotFoundError('no picture to compare with: the newest move had no laptop camera '
                                    'picture before it, and the empty board\'s from the placement is gone')
        say('  no laptop camera picture from before the newest move: compared with the empty board\'s, '
            'from the placement (the light may have changed since; pieces in front of it hide it)')
        before_position = {}
    if before_position is None:
        before_position = {sq: v for sq, v in after_position.items() if sq != square}
    camera = open_camera(args.camera or placement.camera, placement.size)
    try:
        after = camera.still()
    finally:
        camera.close()
    folder = OUT / f'side-look-{stamp()}'
    folder.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(folder / 'side-after.png'), after)
    results = measure_move(before, after, placement, before_position, after_position, pieces, folder,
                           reference, squares=[square])
    if not results or 'not_measured' in results[0]:
        return 1
    add_to_trial(results[0], path, trial)
    if not args.no_window:
        show(cv2.imread(str(folder / f'side-{square}-close.png')), f'{square}: the piece found (any key closes)')
    return 0


def main(argv=None):
    global _log  # noqa: PLW0603
    p = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    sub = p.add_subparsers(dest='command', required=True)
    for name, helptext in (('place', 'where the laptop camera stands against the EMPTY board'),
                           ('check', 'is the board still where the camera was placed against it'),
                           ('look', 'where the piece on a square landed')):
        s = sub.add_parser(name, help=helptext)
        s.add_argument('--camera', help='the laptop camera\'s number (make camera-list)'
                                        + ('; default 1' if name == 'place' else '; default: the placement\'s'))
        s.add_argument('--no-window', action='store_true')
        if name == 'place':
            s.add_argument('--white', required=True, choices=cb.SIDES,
                           help='where white sits as the laptop camera sees it: near is the board\'s side '
                                'nearest the camera, left and right as in its picture')
            s.add_argument('--width', type=int, default=SIZE[0], help='with no measured lens')
            s.add_argument('--height', type=int, default=SIZE[1])
        else:
            s.add_argument('--place', help='a side-camera-*.yaml (default: the latest)')
        if name == 'look':
            s.add_argument('square')
            s.add_argument('--piece', choices=list(cb.NAMES.values()))
            s.add_argument('--fen', help='the position now (default datasets/chess/position.txt)')
            s.add_argument('--pieces', help='the piece sizes (default datasets/calibration/chess-pieces.yaml)')
            s.add_argument('--before', help='a picture from the laptop camera with the square empty')
    args = p.parse_args(argv)
    if args.command == 'place' and args.camera is None:
        args.camera = '1'
    OUT.mkdir(parents=True, exist_ok=True)
    _log = LOG_PATH.open('a', buffering=1)
    say(f'\n===== {stamp()}  side_camera {args.command}')
    try:
        return {'place': cmd_place, 'check': cmd_check, 'look': cmd_look}[args.command](args)
    except (FileNotFoundError, ValueError, RuntimeError) as exc:
        say(f'  {exc}')
        return 1


if __name__ == '__main__':
    sys.exit(main())
