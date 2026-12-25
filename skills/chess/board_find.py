#!/usr/bin/env python3
# Copyright 2026 3VN Systems
# SPDX-License-Identifier: Apache-2.0
"""
The chess board found again in one picture from the wrist camera, near
where it was last.

Between moves a hand may nudge the board (2026-12-21: moved a few mm to
put the pawn under the jaw, and the pawn went down 12.7 mm off b5's
centre). Before each move the arm holds still where the wrist camera
sees the whole board, and this finds the board again, slid and turned
on the table, its top kept at the height it was measured at.

With all 49 places where four squares meet in view (an empty board, or
one with few pieces), those are the board wherever it is, up to
WHOLE_SLIDE_MAX away: each is matched to the corner of the board as it
was that is nearest it once their middles agree, and the board slid and
turned to fit them (3. below). With pieces hiding some of them:

 1. the squares' shades: the board slid and turned by every amount up
    to a little more than SLIDE_MAX and TURN_MAX, the one whose light
    squares come out lightest against its dark ones. Each square is
    looked at beside its middle, toward its corners, where a piece's
    base is not; medians, so the pieces that hide squares do not count;
 2. the places where four squares meet, each found to a fraction of a
    pixel near where that board puts it, kept only where its four
    squares really are light and dark crosswise (a piece in front of a
    corner hides that pattern, and the corner is dropped);
 3. those corners, where their rays meet the board's top, fitted to the
    board slid and turned: a straight least-squares fit, the worst
    corner dropped while any is more than OUTLIER from it.

It looks only a little way from where the board was last, so a square
is never taken for its neighbour; a board moved further is refused, to
be measured again (make chess-board). The camera's place comes from
the arm's joints, so their small error is in the answer: the same pose
every time, the same error.
"""

import math
import warnings

import cv2
import numpy as np

import chess_board as cb

SLIDE_MAX = 0.012        # m the board may have moved, pieces hiding corners: more is refused
WHOLE_SLIDE_MAX = 0.05   # m it may have moved, all 49 corners in view
WHOLE_TURN_MAX = math.radians(9)   # more, and an outer corner is nearer its neighbour's old place
TURN_MAX = math.radians(5)
SEARCH_PAST = 0.006      # m searched past SLIDE_MAX, so a board moved further is seen to be
TURN_PAST = math.radians(3)
SLIDE_STEP = 0.0015      # m between the boards tried first
TURN_STEP = math.radians(1)
SAMPLE_AT = 0.36         # squares from a square's middle toward each corner: beside a piece's base
CONTRAST_MIN = 25.0      # grey levels, the light squares over the dark ones
EDGE_SAMPLE_AT = 0.2     # the would-be squares past the board's edge: inside its frame
EDGE_CONTRAST_MAX = 0.5  # of the board's contrast: squares past the edge mean it moved by whole squares
SADDLE_AT = 0.25         # squares from a corner, crosswise, its four squares are looked at
SADDLE_MIN = 0.35        # of the board's contrast, every corner's four squares must show
CORNERS_MIN = 12
#: Further than the tracking looks (`wide`, from the look over the whole board): the shades
#: tried coarsely first, each top apart then checked at the board's edge, then finely.
WIDE_STEP = 0.003
WIDE_TURN_STEP = math.radians(2)
WIDE_PLATEAU = 0.85
WIDE_KEEP = 0.8
OUTLIER = 0.002          # m: a corner this far from the fit is dropped
FIT_RMS_MAX = 0.0012     # m
#: The corners held to one flat board first, wherever the camera really is (find's `grid`):
#: 2026-12-23, over a game, 25-31 of 31-37 corners were within 2 pixels of one flat grid while
#: the arm's joints put them 1-4 mm from a board only slid and turned. Dropping the worst of
#: those threw away up to half of the right ones; which were left moved the board by 1-2 mm
#: from look to look, and 6 looks in 48 were refused just over FIT_RMS_MAX.
GRID_PX = 2.0            # pixels: a corner further than this from the one flat grid is dropped
GRID_SHARE = 0.6         # of the corners found, at least, must be on it
GRID_SPAN = 4            # files and ranks of corners it must cover: past them it is only guessed
GRID_RMS_MAX = 0.005     # m: how far the arm's joints may put that grid from the board


class NotFound(RuntimeError):
    """The board is not in the picture, or not near where it was."""


# ------------------------------------------------------------ the camera's geometry

def to_pixels(points, camera_in_base, k, d):
    """Base-frame points (N x 3) -> (pixels N x 2, whether each is in front of the camera)."""
    into = np.linalg.inv(camera_in_base)
    pc = np.asarray(points, float).reshape(-1, 3) @ into[:3, :3].T + into[:3, 3]
    front = pc[:, 2] > 0.02
    px, _ = cv2.projectPoints(pc, np.zeros(3), np.zeros(3), k, d)
    return px.reshape(-1, 2), front


def on_table(px, camera_in_base, k, d, height):
    """Pixels -> where their rays meet the level plane `height` m up, base frame (N x 3)."""
    rays = cv2.undistortPoints(np.asarray(px, np.float64).reshape(-1, 1, 2), k, d).reshape(-1, 2)
    dirs = np.c_[rays, np.ones(len(rays))] @ camera_in_base[:3, :3].T
    origin = camera_in_base[:3, 3]
    t = (height - origin[2]) / dirs[:, 2]
    return origin + t[:, None] * dirs


def slid(board, dx, dy, turn):
    """The board slid (dx, dy) m along the base's x and y and turned `turn` rad about its middle."""
    c, s = math.cos(turn), math.sin(turn)
    r = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    return cb.Board(board.centre + np.array([dx, dy, 0.0]), r @ board.file_axis, r @ board.rank_axis,
                    board.up, board.square)


def level(board):
    if abs(float(board.up[2]) - 1.0) > 1e-6:
        raise ValueError('the board must be laid flat (level) to be found again')


def sample(grey, px, front):
    """Grey levels at pixels (bilinear); NaN outside the picture or behind the camera."""
    m = np.asarray(px, np.float32).reshape(-1, 2)
    n = len(m)
    width = 1024                       # remap's maps are pictures: under 32767 a side
    m = np.concatenate([m, np.full((-n % width, 2), -10.0, np.float32)]).reshape(-1, width, 2)
    v = cv2.remap(grey, m[..., 0], m[..., 1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT,
                  borderValue=-1.0).reshape(-1)[:n].astype(float)
    v[(v < 0) | ~np.asarray(front)] = np.nan
    return v


# ------------------------------------------------------------ 1. the squares' shades

def _square_points(spots, at):
    """(file, rank) of `at` squares toward each corner of each spot: (len(spots) * 4, 2)."""
    out = [(f + a * at, r + b * at) for f, r in spots for a in (-1, 1) for b in (-1, 1)]
    return np.array(out, float)


SQUARES = [(f, r) for r in range(8) for f in range(8)]
DARK = np.array([cb.dark(cb.square_name(f, r)) for f, r in SQUARES])
#: The would-be squares one past each edge: the board's frame, not squares.
EDGE = ([(f, -1) for f in range(8)] + [(f, 8) for f in range(8)]
        + [(-1, r) for r in range(8)] + [(8, r) for r in range(8)])
EDGE_DARK = np.array([(f + r) % 2 == 0 for f, r in EDGE])


def warp_at(fr, offsets):
    """
    The camera's warp (m, base x and y) at points given as (file, rank) from a1's centre:
    the 49 corners' offsets, between them bilinear, past the outer ones the nearest's.
    """
    if offsets is None:
        return np.zeros((len(fr), 2))
    grid = np.nan_to_num(np.asarray(offsets, float)).reshape(7, 7, 2)     # [rank j][file i]
    g = np.clip(np.asarray(fr, float) - 0.5, 0.0, 6.0)
    i0 = np.minimum(np.floor(g).astype(int), 5)
    a = g - i0
    fi, rj, fa, ra = i0[:, 0], i0[:, 1], a[:, :1], a[:, 1:]
    return ((1 - fa) * (1 - ra) * grid[rj, fi] + fa * (1 - ra) * grid[rj, fi + 1]
            + (1 - fa) * ra * grid[rj + 1, fi] + fa * ra * grid[rj + 1, fi + 1])


def _shades(grey, boards_xy, board, spots, at, camera_in_base, k, d, offsets=None):
    """
    Each spot's mean grey level on each board tried: (len(trials), len(spots)), NaN where
    fewer than two of its four points are in the picture. boards_xy: (trials, 3) of dx, dy, turn.
    """
    fr = _square_points(spots, at)
    warp = warp_at(fr, offsets)
    local = (fr - 3.5) * board.square                           # (P, 2): along the files, ranks
    f2, r2 = board.file_axis[:2], board.rank_axis[:2]
    out = []
    for dx, dy, turn in boards_xy:
        c, s = math.cos(turn), math.sin(turn)
        rot = np.array([[c, -s], [s, c]])
        xy = (board.centre[:2] + np.array([dx, dy]) + (local[:, :1] * (rot @ f2) + local[:, 1:] * (rot @ r2))
              + warp)
        out.append(np.c_[xy, np.full(len(xy), board.centre[2])])
    pts = np.concatenate(out)
    px, front = to_pixels(pts, camera_in_base, k, d)
    v = sample(grey, px, front).reshape(len(boards_xy), len(spots), 4)
    seen = np.sum(~np.isnan(v), axis=2)
    with warnings.catch_warnings():
        warnings.simplefilter('ignore', RuntimeWarning)
        means = np.nanmean(v, axis=2)
    means[seen < 2] = np.nan
    return means


def _contrast(means, dark):
    """Light squares' median over the dark ones', for each board tried (NaN: too few seen)."""
    with warnings.catch_warnings():
        warnings.simplefilter('ignore', RuntimeWarning)
        light = np.nanmedian(np.where(dark, np.nan, means), axis=1)
        darks = np.nanmedian(np.where(dark, means, np.nan), axis=1)
    least = min(8, max(3, dark.shape[-1] // 8))
    enough = ((np.sum(~np.isnan(means) & dark, axis=1) >= least)
              & (np.sum(~np.isnan(means) & ~dark, axis=1) >= least))
    out = light - darks
    out[~enough] = np.nan
    return out


PLATEAU = 0.97          # of the best contrast: the boards that fit about as well as the best


def _island(good, start):
    """The cells of a 3-d grid of booleans joined to `start` through good neighbours (a flood fill)."""
    seen = np.zeros_like(good)
    todo = [start]
    seen[start] = True
    while todo:
        cell = todo.pop()
        for axis in range(3):
            for step in (-1, 1):
                nxt = list(cell)
                nxt[axis] += step
                nxt = tuple(nxt)
                if 0 <= nxt[axis] < good.shape[axis] and good[nxt] and not seen[nxt]:
                    seen[nxt] = True
                    todo.append(nxt)
    return seen


def _best(grey, board, trials, camera_in_base, k, d, offsets=None, shape=None, radius=None):
    """
    The middle of the boards tried that fit about as well as the best, the best contrast,
    the worst (the most negative: dark and light the wrong way round, a board slid by one
    square), and whether any of those that fit as well is at the edge of what was tried
    (the board may then be further). Each square is looked at well inside it, so the
    board slid a few mm fits as well as the true one: a flat top, whose middle is the true
    board. The board one square along a diagonal has the same shades: of the tops apart,
    the one whose middle is the least slide. With `radius`, slides only up to that far are
    tried, a disc (a square's corners would reach a diagonal neighbour's top sooner).
    """
    score = _contrast(_shades(grey, trials, board, SQUARES, SAMPLE_AT, camera_in_base, k, d, offsets), DARK)
    slide = np.hypot(trials[:, 0], trials[:, 1])
    if radius is not None:
        score = np.where(slide <= radius + 1e-9, score, np.nan)
    if np.all(np.isnan(score)):
        raise NotFound('the board is not in the picture')
    top = float(np.nanmax(score))
    good = np.nan_to_num(score, nan=-1e9) >= PLATEAU * top
    if shape is not None:
        grid, left, tops = good.reshape(shape), good.reshape(shape).copy(), []
        while left.any():
            island = _island(grid, np.unravel_index(int(np.argmax(left)), shape))
            left &= ~island
            tops.append(island.reshape(-1))
        good = min(tops, key=lambda top_: float(np.hypot(*trials[top_, :2].mean(axis=0))))
    near = trials[good]
    lo, hi = trials.min(axis=0), trials.max(axis=0)
    tried = hi > lo         # a turn not tried is no edge
    edge = bool(np.any((np.isclose(near, lo) | np.isclose(near, hi))[:, tried]))
    if radius is not None:
        edge = edge or bool(np.any(slide[good] > radius - SLIDE_STEP / 2))
    return near.mean(axis=0), top, float(np.nanmin(score)), edge


def _grid(span, step, turn_span, turn_step, around=(0.0, 0.0, 0.0)):
    """The slides and turns to try, (n, 3), and their grid's shape."""
    n = int(round(span / step))
    m = int(round(turn_span / turn_step))
    ax = np.arange(-n, n + 1) * step
    turns = np.arange(-m, m + 1) * turn_step
    g = np.array(np.meshgrid(ax, ax, turns, indexing='ij')).reshape(3, -1).T
    return g + np.asarray(around), (len(ax), len(ax), len(turns))


def by_shades(grey, board, camera_in_base, k, d, offsets=None, slide_max=SLIDE_MAX, turns=True):
    """
    (dx, dy, turn), contrast, worst, at the edge: the slide and turn whose squares' shades
    fit best, to a few mm. Without `turns`, slides only: seen close by, a few squares
    turned about the board's middle look much like the same squares slid.
    """
    trials, shape = _grid(slide_max + SEARCH_PAST, SLIDE_STEP, (TURN_MAX + TURN_PAST) if turns else 0.0,
                          TURN_STEP)
    return _best(grey, board, trials, camera_in_base, k, d, offsets, shape, radius=slide_max + SEARCH_PAST)


def wide_shades(grey, board, camera_in_base, k, d, offsets, wide):
    """
    The board further off than the tracking looks, up to `wide`: ((dx, dy, turn), contrast)
    or None. Tried coarsely first; every top apart (WIDE_PLATEAU: coarsely, the true board's
    may come out a little under a look-alike's) then finely about its middle. The board one
    square along a diagonal, or two along a side, shows the same shades, but squares past
    its edge where the frame should be: of the fine fits as good as WIDE_KEEP of the best,
    the nearest whose edge shows none.
    """
    trials, shape = _grid(wide + SEARCH_PAST, WIDE_STEP, TURN_MAX + TURN_PAST, WIDE_TURN_STEP)
    score = _contrast(_shades(grey, trials, board, SQUARES, SAMPLE_AT, camera_in_base, k, d, offsets), DARK)
    score = np.where(np.hypot(trials[:, 0], trials[:, 1]) <= wide + SEARCH_PAST, score, np.nan)
    if np.all(np.isnan(score)) or np.nanmax(score) < CONTRAST_MIN:
        return None
    good = (np.nan_to_num(score, nan=-1e9) >= WIDE_PLATEAU * float(np.nanmax(score))).reshape(shape)
    left, fits = good.copy(), []
    while left.any():
        island = _island(good, np.unravel_index(int(np.argmax(left)), shape))
        left &= ~island
        middle = trials[island.reshape(-1)].mean(axis=0)
        fine, fine_shape = _grid(WIDE_STEP * 2, SLIDE_STEP, WIDE_TURN_STEP * 2, TURN_STEP, around=middle)
        best, contrast, _, _ = _best(grey, board, fine, camera_in_base, k, d, offsets, fine_shape)
        edge = edge_contrast(grey, slid(board, *best), camera_in_base, k, d, offsets)
        fits.append((best, contrast, edge))
    top = max(c for _, c, _ in fits)
    fair = [(b, c) for b, c, e in fits
            if c >= WIDE_KEEP * top and (math.isnan(e) or e <= EDGE_CONTRAST_MAX * c)]
    if not fair:
        return None
    return min(fair, key=lambda f: float(np.hypot(f[0][0], f[0][1])))


def edge_contrast(grey, board, camera_in_base, k, d, offsets=None):
    """
    How checkered the frame just past the board's edge looks, the most of its four sides
    (NaN where too little of a side is seen): a board slid by whole squares shows squares
    past one side.
    """
    means = _shades(grey, np.zeros((1, 3)), board, EDGE, EDGE_SAMPLE_AT, camera_in_base, k, d, offsets)[0]
    sides = [_contrast(means[None, s:s + 8], EDGE_DARK[s:s + 8])[0] for s in range(0, 32, 8)]
    return float(np.nanmax(sides)) if not np.all(np.isnan(sides)) else math.nan


# ------------------------------------------------------------ 2. the corners

INNER = [(i, j) for j in range(7) for i in range(7)]


def grid_points(board, offsets=None):
    """
    The 49 inner corners on the board's top, base frame (49 x 3), in INNER's order, each
    moved by its offset (49 x 2, m along the base's x and y) where one is given.
    """
    out = np.array([board.point(i + 0.5, j + 0.5) for i, j in INNER])
    if offsets is not None:
        out[:, :2] += np.nan_to_num(np.asarray(offsets, float))
    return out


def saddle(soft, at, board, camera_in_base, k, d):
    """
    A corner's four squares, at `at` (base frame, on the board's top): (separation, sign).
    sign -1: the squares below-left and above-right of it (along the files and ranks) are
    the darker pair, +1 the lighter, 0 neither (not a corner where four squares meet);
    separation: the darker pair's lightest from the lighter pair's darkest, grey levels.
    """
    f, r = board.file_axis * board.square * SADDLE_AT, board.rank_axis * board.square * SADDLE_AT
    quads = np.array([at - f - r, at + f + r, at + f - r, at - f + r])   # (-,-) (+,+) (+,-) (-,+)
    qpx, qfront = to_pixels(quads, camera_in_base, k, d)
    v = sample(soft, qpx, qfront)
    if np.isnan(v).any():
        return math.nan, 0
    same, cross = v[:2], v[2:]
    if same.min() > cross.max():
        return float(same.min() - cross.max()), 1
    if cross.min() > same.max():
        return float(cross.min() - same.max()), -1
    return float(max(same.min() - cross.max(), cross.min() - same.max())), 0


def expected_sign(n):
    """The sign a corner has where the board is as named: the square below-left of (i, j) is (i, j), a1 dark."""
    i, j = INNER[n]
    return -1 if (i + j) % 2 == 0 else 1


def corners_near(grey, board, camera_in_base, k, d, contrast, offsets=None, corners_min=CORNERS_MIN):
    """
    The inner corners found near where `board` (and the offsets) put them, each kept only
    where its four squares show light and dark crosswise: [(n, pixel)], n its place in INNER
    (corner (i, j) is between files i and i+1, ranks j and j+1).
    """
    top = board.centre[2]
    places = grid_points(board, offsets)
    predicted, front = to_pixels(places, camera_in_base, k, d)
    # A square's size in the picture at each corner, from a point one square along the files.
    along, _ = to_pixels(places + board.file_axis * board.square, camera_in_base, k, d)
    square_px = np.linalg.norm(along - predicted, axis=1)
    h, w = grey.shape
    win = int(np.clip(0.2 * np.nanmin(np.where(front, square_px, np.nan)), 3, 12))
    inside = (front & (predicted[:, 0] > win + 2) & (predicted[:, 1] > win + 2)
              & (predicted[:, 0] < w - win - 3) & (predicted[:, 1] < h - win - 3))
    if inside.sum() < corners_min:
        raise NotFound(f'only {int(inside.sum())} of the board\'s 49 corners are in the picture')
    pts = predicted[inside].astype(np.float32).reshape(-1, 1, 2)
    refined = cv2.cornerSubPix(grey, pts.copy(), (win, win), (-1, -1),
                               (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_COUNT, 40, 0.01)).reshape(-1, 2)
    soft = cv2.GaussianBlur(grey, (5, 5), 0)
    out = []
    for n, p0, p, size in zip(np.flatnonzero(inside), predicted[inside], refined, square_px[inside]):
        if np.linalg.norm(p - p0) > 0.35 * size:
            continue
        at = on_table(p.reshape(1, 2), camera_in_base, k, d, top)[0]
        separation, sign = saddle(soft, at, board, camera_in_base, k, d)
        if sign != expected_sign(n) or separation < SADDLE_MIN * contrast:
            continue
        out.append((int(n), p))
    return out


# ------------------------------------------------------------ 3. the fit

def fit_slide(model_xy, seen_xy, centre_xy):
    """
    The slide (dx, dy) and turn about `centre_xy` that best carry the model's corners onto
    those seen (least squares): seen ~ R (model - c) + c + slide.
    """
    a = model_xy - centre_xy
    b = seen_xy - centre_xy
    am, bm = a.mean(axis=0), b.mean(axis=0)
    a0, b0 = a - am, b - bm
    turn = math.atan2(float(np.sum(a0[:, 0] * b0[:, 1] - a0[:, 1] * b0[:, 0])),
                      float(np.sum(a0[:, 0] * b0[:, 0] + a0[:, 1] * b0[:, 1])))
    c, s = math.cos(turn), math.sin(turn)
    rot = np.array([[c, -s], [s, c]])
    slide = bm - rot @ am
    residual = np.linalg.norm(a @ rot.T + slide - b, axis=1)
    return float(slide[0]), float(slide[1]), turn, residual


WHOLE_MIN = 42           # corners of a whole grid that must be real ones, its labels checked


def whole_grid(image, board, camera_in_base, k, d, offsets=None):
    """
    All 49 corners at once: (which, their pixels) or None when they are not all in view;
    `which` gives each corner's place in INNER, matched to the corner of `board` (and the
    offsets) nearest it once their middles are put together, then checked by its squares'
    shades: the finder may take the light strip along the board's edge for a row of
    corners (2026-12-21: 2 of 5 shots), the whole grid then named a square off. Its
    corners then show the wrong shades, and the row that is not corners none: the names
    are moved one square, away from that row, and it is dropped.
    """
    import camera_host  # noqa: PLC0415
    corners = camera_host.find_corners(image, cb.PATTERN)
    if corners is None:
        return None
    px = corners.reshape(-1, 2).astype(float)
    seen = on_table(px, camera_in_base, k, d, board.centre[2])[:, :2]
    model = grid_points(board, offsets)[:, :2]
    moved = seen - seen.mean(axis=0) + model.mean(axis=0)
    dist = np.linalg.norm(moved[:, None] - model[None], axis=2)
    which = dist.argmin(axis=1)
    if len(set(which.tolist())) != len(INNER) or dist[np.arange(len(which)), which].max() > 0.45 * board.square:
        raise NotFound(f'the board is turned more than about {math.degrees(WHOLE_TURN_MAX):.0f} deg '
                       'from where it was: measure it again (make chess-board)')
    grey = (image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)).astype(np.float32)
    soft = cv2.GaussianBlur(grey, (5, 5), 0)
    at = on_table(px, camera_in_base, k, d, board.centre[2])
    tests = [saddle(soft, a, board, camera_in_base, k, d) for a in at]
    seps = np.array([s for s, g in tests if g != 0 and not math.isnan(s)])
    if len(seps) < WHOLE_MIN:
        return None
    floor = SADDLE_MIN * float(np.median(seps))
    real = np.array([g != 0 and s >= floor for s, g in tests])
    signs = np.array([g for _, g in tests])
    expect = np.array([expected_sign(int(w)) for w in which])
    agree, against = int(np.sum(real & (signs == expect))), int(np.sum(real & (signs == -expect)))
    ij = np.array([INNER[int(w)] for w in which])
    if against > agree:
        # Named a square off: the shift that pushes off the grid the corners that are not real.
        def pushed_off(shift):
            moved = ij + shift
            off = (moved < 0).any(axis=1) | (moved > 6).any(axis=1)
            return int(np.sum(off & ~real)) - int(np.sum(off & real))
        shift = max(((1, 0), (-1, 0), (0, 1), (0, -1)), key=pushed_off)
        ij = ij + np.array(shift)
        on = ~((ij < 0).any(axis=1) | (ij > 6).any(axis=1))
        which = ij[:, 1] * 7 + ij[:, 0]
        keep = on & real
    else:
        keep = real & (signs == expect)
    if keep.sum() < WHOLE_MIN:
        return None
    return [int(w) for w in which[keep]], px[keep]


def fit_corners(board, found, camera_in_base, k, d, offsets=None, drop=True, corners_min=CORNERS_MIN):
    """
    The board slid and turned to fit the corners found ([(n, pixel)]): (dx, dy, turn,
    residuals m, kept mask). With `drop`, the corner furthest from the fit is dropped
    while it is more than OUTLIER from it.
    """
    top = board.centre[2]
    seen = on_table(np.array([p for _, p in found]), camera_in_base, k, d, top)[:, :2]
    if offsets is not None:
        seen = seen - np.nan_to_num(np.asarray(offsets, float))[[n for n, _ in found]]
    model = grid_points(board)[[n for n, _ in found], :2]
    keep = np.ones(len(found), bool)
    while True:
        dx, dy, turn, residual = fit_slide(model[keep], seen[keep], board.centre[:2])
        worst = int(np.argmax(residual))
        if not drop or residual[worst] <= OUTLIER or keep.sum() <= corners_min:
            break
        keep[np.flatnonzero(keep)[worst]] = False
    return dx, dy, turn, residual, keep, seen


def one_grid(px, k, d, which):
    """
    The corners at `px` (pixels), `which` their places in INNER, held to one flat grid seen
    through the lens, wherever the camera is: (kept mask, where all 49 of its corners are,
    pixels), or None if too few are on one, or they cover too little of the board.
    """
    ij = np.array(INNER, float)
    at = ij[list(which)]
    flat = cv2.undistortPoints(np.asarray(px, np.float64).reshape(-1, 1, 2), k, d, P=k).reshape(-1, 2)
    if len(flat) < CORNERS_MIN:
        return None
    cv2.setRNGSeed(1)                  # the same picture, the same answer
    hom, on = cv2.findHomography(at, flat, cv2.RANSAC, GRID_PX, maxIters=4000, confidence=0.999)
    if hom is None:
        return None
    keep = on.ravel().astype(bool)
    if (keep.sum() < max(CORNERS_MIN, GRID_SHARE * len(flat))
            or min(len(set(at[keep, 0])), len(set(at[keep, 1]))) < GRID_SPAN):
        return None
    hom, _ = cv2.findHomography(at[keep], flat[keep])
    full = cv2.perspectiveTransform(ij[None], hom)[0]
    rays = np.c_[(full - (k[0, 2], k[1, 2])) / (k[0, 0], k[1, 1]), np.ones(len(ij))]
    back, _ = cv2.projectPoints(rays, np.zeros(3), np.zeros(3), k, d)
    return keep, back.reshape(-1, 2)


def filled(offsets, board):
    """
    The offsets (49 x 2) with those of the corners not seen that time filled in, from the ones
    that were: the camera a little off sees one flat grid as another (a homography). Left
    empty they would count as 0, some corners then moved by the warp and the rest not.
    """
    offsets = np.asarray(offsets, float)
    known = ~np.isnan(offsets).any(axis=1)
    ij = np.array(INNER)[known]
    if known.sum() < CORNERS_MIN or min(len(set(ij[:, 0])), len(set(ij[:, 1]))) < GRID_SPAN:
        return offsets
    at = (grid_points(board)[:, :2] - board.centre[:2]) * 1000
    hom, _ = cv2.findHomography(at[known], at[known] + offsets[known] * 1000)
    return (cv2.perspectiveTransform(at[None], hom)[0] - at) / 1000


def fit_grid(board, found, camera_in_base, k, d, offsets=None):
    """
    As fit_corners, the corners held to one flat grid (one_grid) and the board slid and turned
    to fit all 49 of its corners, those the pieces hide too: which are hidden does not matter.
    None where they are not enough for it.
    """
    grid = one_grid([p for _, p in found], k, d, [n for n, _ in found])
    if grid is None:
        return None
    keep, px = grid
    seen = on_table(px, camera_in_base, k, d, board.centre[2])[:, :2]
    if offsets is not None:
        seen = seen - np.nan_to_num(np.asarray(offsets, float))
    dx, dy, turn, residual = fit_slide(grid_points(board)[:, :2], seen, board.centre[:2])
    return dx, dy, turn, residual, keep


def find(image, board, camera_in_base, k, d, offsets=None, rms_max=FIT_RMS_MAX, corners_min=CORNERS_MIN,
         slide_max=SLIDE_MAX, turns=True, wide=None, grid=False):
    """
    The board found again near `board` (its top, laid flat) in a picture taken from
    `camera_in_base`. `offsets` (49 x 2, m) are how far the camera saw each corner from
    the board's own grid the first time it looked from this pose: through the arm's
    joints the grid comes out a little warped (2026-12-21: 3 mm on the average, the
    same from the same pose), and with them a slide is told from that warp.
    Returns {'board', 'how', 'slid_mm', 'along_mm', 'turned_deg', 'corners', 'rms_mm',
    'contrast', 'pixels', 'offsets'} ('offsets': each corner's, found against the board
    found, NaN where not seen) or raises NotFound saying why. Close over one square
    fewer corners are in view: `corners_min` and `slide_max` say how few will do, and
    how far it may have gone; without `turns`, the squares' shades are tried slid only
    (the corners then say how it is turned). With `wide`, a board not found within
    `slide_max` is looked for up to `wide` away (wide_shades). With `grid`, the corners are
    held to one flat grid first (fit_grid), and `rms_max` is GRID_RMS_MAX where they are.
    """
    level(board)
    if grid and offsets is not None:
        offsets = filled(offsets, board)
    whole = whole_grid(image, board, camera_in_base, k, d, offsets)
    if whole is not None:
        which, px = whole
        found = sorted(zip(which, px))
        # The whole grid is one finding: none of its corners is dropped.
        fit = fit_grid(board, found, camera_in_base, k, d, offsets) if grid else None
        if fit is not None:
            dx, dy, turn, residual, keep = fit
            rms_max = max(rms_max, GRID_RMS_MAX)
        else:
            dx, dy, turn, residual, keep, _ = fit_corners(board, found, camera_in_base, k, d, offsets, drop=False)
        rms = float(np.sqrt(np.mean(residual ** 2)))
        if rms > rms_max:
            raise NotFound(f'the board\'s {len(found)} corners do not fit one board: {rms * 1000:.1f} mm apart')
        if math.hypot(dx, dy) > WHOLE_SLIDE_MAX or abs(turn) > WHOLE_TURN_MAX:
            raise NotFound(f'the board is {math.hypot(dx, dy) * 1000:.0f} mm, {math.degrees(turn):.0f} deg '
                           'from where it was: measure it again (make chess-board)')
        return _result(board, dx, dy, turn, rms, None, found, keep, camera_in_base, k, d,
                       f'the whole grid ({len(found)} of 49 corners)')
    grey = (image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)).astype(np.float32)
    (dx, dy, turn), contrast, worst, at_edge = by_shades(grey, board, camera_in_base, k, d, offsets, slide_max,
                                                         turns)
    how = 'the pieces left in view'
    if wide:
        edge = math.nan if at_edge or contrast < CONTRAST_MIN else edge_contrast(
            grey, slid(board, dx, dy, turn), camera_in_base, k, d, offsets)
        if at_edge or contrast < CONTRAST_MIN or (not math.isnan(edge) and edge > EDGE_CONTRAST_MAX * contrast):
            further = wide_shades(grey, board, camera_in_base, k, d, offsets, wide)
            if further is not None:
                (dx, dy, turn), contrast = further
                at_edge, slide_max = False, wide
                how = f'the pieces left in view, the board looked for up to {wide * 1000:.0f} mm off'
    if contrast < CONTRAST_MIN and -worst >= CONTRAST_MIN:
        raise NotFound('the board has moved by about a whole square (its light squares are where '
                       'the dark ones were): measure it again (make chess-board)')
    if contrast < CONTRAST_MIN:
        raise NotFound(f'no board in the picture: its light and dark squares differ by only '
                       f'{contrast:.0f} grey levels (is it the wrist camera?)')
    if at_edge:
        raise NotFound(f'the board has moved more than {slide_max * 1000:.0f} mm or '
                       f'{math.degrees(TURN_MAX):.0f} deg from where it was: measure it again '
                       '(make chess-board)')
    near = slid(board, dx, dy, turn)
    edge = edge_contrast(grey, near, camera_in_base, k, d, offsets)
    if not math.isnan(edge) and edge > EDGE_CONTRAST_MAX * contrast:
        raise NotFound('the squares go on past where the board\'s edge should be: it has moved by '
                       'whole squares. Measure it again (make chess-board)')
    found = corners_near(grey, near, camera_in_base, k, d, contrast, offsets, corners_min)
    if len(found) < corners_min:
        raise NotFound(f'only {len(found)} of the board\'s corners could be seen clearly '
                       f'(at least {corners_min} wanted): pieces in the way, or the light')
    fit = fit_grid(board, found, camera_in_base, k, d, offsets) if grid else None
    if fit is not None:
        dx, dy, turn, residual, keep = fit
        rms_max = max(rms_max, GRID_RMS_MAX)
    else:
        dx, dy, turn, residual, keep, _ = fit_corners(board, found, camera_in_base, k, d, offsets,
                                                      corners_min=corners_min)
    rms = float(np.sqrt(np.mean(residual ** 2)))
    if keep.sum() < corners_min or rms > rms_max:
        raise NotFound(f'the corners seen do not fit one board: {rms * 1000:.1f} mm apart '
                       f'over {int(keep.sum())} corners')
    # Found by the shades a little past slide_max, its edge where it should be: as good as wide's.
    if math.hypot(dx, dy) > max(slide_max, wide or 0.0) or abs(turn) > TURN_MAX:
        raise NotFound(f'the board has moved {math.hypot(dx, dy) * 1000:.0f} mm, '
                       f'{math.degrees(turn):.1f} deg: measure it again (make chess-board)')
    return _result(board, dx, dy, turn, rms, contrast, found, keep, camera_in_base, k, d,
                   f'{int(keep.sum())} corners {how}')


def _result(board, dx, dy, turn, rms, contrast, found, keep, camera_in_base, k, d, how):
    out = slid(board, dx, dy, turn)
    move = np.array([dx, dy, 0.0])
    used = [found[n] for n in np.flatnonzero(keep)]
    # Each corner seen against the board found: the warp the camera sees from here.
    offsets = np.full((len(INNER), 2), np.nan)
    if used:
        seen = on_table(np.array([p for _, p in used]), camera_in_base, k, d, board.centre[2])[:, :2]
        offsets[[n for n, _ in used]] = seen - grid_points(out)[[n for n, _ in used], :2]
    return {'board': out,
            'how': how,
            'slid_mm': [round(dx * 1000, 2), round(dy * 1000, 2)],
            'along_mm': {'files': round(float(move @ board.file_axis) * 1000, 2),
                         'ranks': round(float(move @ board.rank_axis) * 1000, 2)},
            'turned_deg': round(math.degrees(turn), 2),
            'corners': len(used),
            'rms_mm': round(rms * 1000, 2),
            'contrast': None if contrast is None else round(contrast, 1),
            'pixels': [[float(v) for v in p] for _, p in used],
            'offsets': offsets}


#: A round piece top (a pawn's head) looked for this far from where it would be, standing mid-square:
#: past the arm's own aim (7-11 mm, 2026-12-21) and a piece set down a little off, short of the
#: next square's (25.4 mm away).
HEAD_SEARCH = 0.016
HEAD_SIZES = (0.7, 1.35)    # the circle's radius, of the head's own, as the camera would see it
HEAD_CIRCLE = 0.8           # how round (HoughCircles' HOUGH_GRADIENT_ALT param2)


def find_head(image, centre, radius, camera_in_base, k, d, search=HEAD_SEARCH):
    """
    A piece's round top, a ball of `radius` m, where `centre` (base frame) would be if the piece
    stood mid-square. Returns {'centre': its centre (base frame, on the level of `centre`),
    'circle': (x, y, r) pixels, 'off_mm': how far from `centre`} or raises NotFound.

    In the picture the round outlines near there (the head, the collar under it, nearer the
    board, smaller): the one whose size is nearest the head's, as far from the camera as
    `centre` is, and whose middle, taken back to that level, is within `search`. A circle's
    middle is a ball's to well under a millimetre this close.
    """
    grey = image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    centre = np.asarray(centre, float)
    near = float(np.linalg.norm(centre - camera_in_base[:3, 3]))
    r_px = k[0, 0] * radius / near
    turns = np.linspace(0, 2 * math.pi, 12, endpoint=False)
    ring = centre + search * np.c_[np.cos(turns), np.sin(turns), np.zeros(12)]
    px, front = to_pixels(np.vstack([centre, ring]), camera_in_base, k, d)
    if not front.all():
        raise NotFound('where the piece should be is behind the camera')
    h, w = grey.shape[:2]
    x0, y0 = np.floor(px.min(axis=0) - 1.5 * r_px).astype(int)
    x1, y1 = np.ceil(px.max(axis=0) + 1.5 * r_px).astype(int)
    x0, y0, x1, y1 = max(x0, 0), max(y0, 0), min(x1, w), min(y1, h)
    if x1 - x0 < 2 * r_px or y1 - y0 < 2 * r_px:
        raise NotFound('where the piece should be is out of the picture')
    roi = cv2.medianBlur(np.ascontiguousarray(grey[y0:y1, x0:x1]), 5)
    circles = cv2.HoughCircles(roi, cv2.HOUGH_GRADIENT_ALT, dp=1.5, minDist=max(r_px * 0.5, 5),
                               param1=150, param2=HEAD_CIRCLE, minRadius=int(HEAD_SIZES[0] * r_px),
                               maxRadius=int(math.ceil(HEAD_SIZES[1] * r_px)))
    best = None
    for x, y, r in ([] if circles is None else circles[0]):
        x, y = x + x0, y + y0
        at = on_table([[x, y]], camera_in_base, k, d, centre[2])[0]
        off = float(np.linalg.norm((at - centre)[:2]))
        if off > search:
            continue
        if best is None or abs(r - r_px) < abs(best['circle'][2] - r_px):
            best = {'centre': at, 'circle': (float(x), float(y), float(r)), 'off_mm': round(off * 1000, 1),
                    'r_px_expected': round(float(r_px), 1)}
    if best is None:
        raise NotFound(f'no round top {radius * 2000:.0f} mm across within {search * 1000:.0f} mm of the '
                       'square\'s middle (a piece there? the light?)')
    return best


def draw(image, found, camera_in_base, k, d, offsets=None):
    """The picture: the corners used (green circles), where the found board puts them (red)."""
    out = image.copy() if image.ndim == 3 else cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
    for u, v in found['pixels']:
        cv2.circle(out, (int(round(u)), int(round(v))), 5, (0, 255, 0), 1, cv2.LINE_AA)
    px, front = to_pixels(grid_points(found['board'], offsets), camera_in_base, k, d)
    for (u, v), ok in zip(px, front):
        if ok:
            cv2.drawMarker(out, (int(round(u)), int(round(v))), (0, 0, 255), cv2.MARKER_CROSS, 8, 1)
    return out
