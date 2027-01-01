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

Close over one square (`close`: the looks before the jaws go down, and
down there) few squares are in view, and their shades put the board only
to within a few mm. So between 1. and 2. the board is put where the most
corners in view have their four squares meeting right at them, of every
slide and turn near it (by_corners); and a corner is kept only where its
four squares meet AT it, not somewhere near.

A dark king in such a picture is found by its foot (find_foot): how far off
its square's middle it stands, so that the jaws come down round the king,
not round the square. The camera is then placed by the corners round it in
that picture alone, not by the arm's joints. Where the foot does not stand out
from its square, it is said to be there, but not where (Unsure).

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
#: Close over one square, a corner's four squares are looked at this near it instead (2 mm). Looked at
#: SADDLE_AT away (6 mm) a point on the wood's grain or a shadow's edge 2 to 6 mm beside a corner passed for
#: it; several such, off the same way, fit one another. 2026-12-27, over e7: 8 to 15 of them, 0.8 to 1.3 mm
#: rms, the square 4 to 7 mm off toward a in four looks of five, and the jaw brought beside the king. The 113
#: saved looks from 2026-12-21 to 12-27 whose corners are certain, each from 2 starts up to 9 mm off: of 226,
#: 191 found, 109 of them more than 1 mm off, up to 5.9 mm; so near it 224, 2 more than 1 mm off, up to 1.5.
MEET_AT = 0.08
MEET_SEARCH_AT = 0.10    # the same, looking for the board: a little further out, so a step past it still shows
MEET_TURN = math.radians(4)    # the turns tried: from how the look over the whole board saw it, 0.6 to 3.2 deg
CLOSE_FIRST = 4          # corners enough the first time over, to look for the rest from
#: To tell light from dark by, this many squares of each must be in view; fewer only where so many show no board.
#: Near h8 there are fewer: 2026-12-31, over g8 and down at it 6 to 8 of each. With 8 wanted only places a square off
#: counted, the board was not found, and a knight was gripped off its middle and fell as it was put down. Of the 515
#: saved looks (2026-12-21 to 12-31) 475 are found with 8, 490 so. Named a square off along a side, no board is taken.
CLOSE_SQUARES = (8, 5)
#: Past the board's edge only a few would-be squares are in view from so close, and the middles of their shades go
#: with what hides two or three of them: there the darkest light one is held against the lightest dark one
#: (edge_apart). 2026-12-28, the king held over d3: of the seven in view one lay on the gripper's white finger, two
#: on its black one, one on the king. By the middles those were squares: the board was said to have moved, and the king
#: was let go 5 mm off. In 274 saved looks (2026-12-21 to 12-28), the frame's shades taken either way round, the right
#: board comes to 0.25 at most (0.89 by the middles, 0.7 the limit then); named a square or two off it is told from
#: that 297 times, 209 by the middles.
CLOSE_EDGE_MAX = 0.4     # of the board's contrast
CLOSE_EDGE_SEEN = 5      # of a side's eight, two of each shade among them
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


class Unsure(NotFound):
    """A piece's foot is there, but not surely where (find_foot)."""


class TooFar(NotFound):
    """A piece's foot is there, but further from its square's middle than is gone by (find_foot)."""


# ------------------------------------------------------------ the camera's geometry

def to_pixels(points, camera_in_base, k, d):
    """Base-frame points (N x 3) -> (pixels N x 2, whether each is in front of the camera)."""
    into = np.linalg.inv(camera_in_base)
    pc = np.asarray(points, float).reshape(-1, 3) @ into[:3, :3].T + into[:3, 3]
    front = pc[:, 2] > 0.02
    # cv2.projectPoints, but the derivatives it always works out too: five times as fast, a fifth of
    # the memory, the same pixels (to 1e-12). A look for the board asks for hundreds of thousands.
    k1, k2, p1, p2, k3, k4, k5, k6 = np.r_[np.ravel(d), np.zeros(8 - np.size(d))]
    z = np.where(pc[:, 2] != 0, pc[:, 2], 1.0)
    x, y = pc[:, 0] / z, pc[:, 1] / z
    rr, xy = x * x + y * y, 2 * x * y
    out = (1 + rr * (k1 + rr * (k2 + rr * k3))) / (1 + rr * (k4 + rr * (k5 + rr * k6)))
    return np.c_[k[0, 0] * (x * out + p1 * xy + p2 * (rr + 2 * x * x)) + k[0, 2],
                 k[1, 1] * (y * out + p1 * (rr + 2 * y * y) + p2 * xy) + k[1, 2]], front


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


def _levels(grey, boards_xy, board, fr, camera_in_base, k, d, offsets=None):
    """
    The grey level at each point `fr`, (file, rank), of each board tried: (len(boards_xy), len(fr)), NaN
    out of the picture. boards_xy: (trials, 3) of dx, dy, turn.
    """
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
    px, front = to_pixels(np.concatenate(out), camera_in_base, k, d)
    return sample(grey, px, front).reshape(len(boards_xy), len(fr))


def _shades(grey, boards_xy, board, spots, at, camera_in_base, k, d, offsets=None):
    """
    Each spot's mean grey level on each board tried: (len(boards_xy), len(spots)), NaN where
    fewer than two of its four points are in the picture.
    """
    v = _levels(grey, boards_xy, board, _square_points(spots, at), camera_in_base, k, d, offsets)
    v = v.reshape(len(boards_xy), len(spots), 4)
    seen = np.sum(~np.isnan(v), axis=2)
    with warnings.catch_warnings():
        warnings.simplefilter('ignore', RuntimeWarning)
        means = np.nanmean(v, axis=2)
    means[seen < 2] = np.nan
    return means


def _contrast(means, dark, least=None):
    """Light squares' median over the dark ones', for each board tried (NaN: fewer than `least` of either seen)."""
    with warnings.catch_warnings():
        warnings.simplefilter('ignore', RuntimeWarning)
        light = np.nanmedian(np.where(dark, np.nan, means), axis=1)
        darks = np.nanmedian(np.where(dark, means, np.nan), axis=1)
    least = min(8, max(3, dark.shape[-1] // 8)) if least is None else least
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


def _best(grey, board, trials, camera_in_base, k, d, offsets=None, shape=None, radius=None, least=None):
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
    score = _contrast(_shades(grey, trials, board, SQUARES, SAMPLE_AT, camera_in_base, k, d, offsets), DARK, least)
    slide = np.hypot(trials[:, 0], trials[:, 1])
    if radius is not None:
        score = np.where(slide <= radius + 1e-9, score, np.nan)
    if np.all(np.isnan(score)):
        raise NotFound('the board is not in the picture')
    top = float(np.nanmax(score))
    # As good as the best also where no board tried fits at all, its best contrast under nothing: a close
    # look whose few squares are hidden behind the piece in the jaw.
    good = np.nan_to_num(score, nan=-1e9) >= top - (1 - PLATEAU) * abs(top)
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


def by_shades(grey, board, camera_in_base, k, d, offsets=None, slide_max=SLIDE_MAX, turns=True, least=None):
    """
    (dx, dy, turn), contrast, worst, at the edge: the slide and turn whose squares' shades
    fit best, to a few mm. Without `turns`, slides only: seen close by, a few squares
    turned about the board's middle look much like the same squares slid.
    """
    trials, shape = _grid(slide_max + SEARCH_PAST, SLIDE_STEP, (TURN_MAX + TURN_PAST) if turns else 0.0,
                          TURN_STEP)
    return _best(grey, board, trials, camera_in_base, k, d, offsets, shape, slide_max + SEARCH_PAST, least)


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


def edge_apart(grey, board, camera_in_base, k, d):
    """
    As edge_contrast, the camera close over one square: how far the darkest of a side's would-be light squares is over
    the lightest of its dark ones, the most of the four sides (under 0: not apart; NaN where fewer than
    CLOSE_EDGE_SEEN of every side are seen). Where squares go on they are apart all along a side; a finger of the
    gripper or a piece over some of the frame does not set all the light ones over all the dark. The light's steady
    fall along a side is taken out first, as those two apart have it (of one shade on any board): over a few squares
    it is more than squares differ by. And each side is taken with its first and last, and without the one or the
    other: of a board a square off along a diagonal one of those is past the end of the squares there are.
    """
    means = _shades(grey, np.zeros((1, 3)), board, EDGE, EDGE_SAMPLE_AT, camera_in_base, k, d)[0]
    out = []
    for shades, dark in zip(means.reshape(4, 8), EDGE_DARK.reshape(4, 8)):
        for part in (slice(0, 8), slice(1, 8), slice(0, 7)):
            side, black = shades[part], dark[part]
            seen = ~np.isnan(side)
            if seen.sum() < CLOSE_EDGE_SEEN or min((seen & black).sum(), (seen & ~black).sum()) < 2:
                continue
            level = side - np.nanmedian(side[2:] - side[:-2]) / 2 * np.arange(len(side))
            out.append(float(np.nanmin(level[~black]) - np.nanmax(level[black])))
    return max(out, default=math.nan)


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


def saddle(soft, at, board, camera_in_base, k, d, away=SADDLE_AT):
    """
    A corner's four squares, at `at` (base frame, on the board's top), looked at `away` squares
    from it, crosswise: (separation, sign). sign -1: the squares below-left and above-right of it
    (along the files and ranks) are the darker pair, +1 the lighter, 0 neither (not a corner where
    four squares meet); separation: the darker pair's lightest from the lighter pair's darkest,
    grey levels.
    """
    f, r = board.file_axis * board.square * away, board.rank_axis * board.square * away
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


def _softened(grey):
    """The picture as the squares round a corner are looked at in: a little blurred, the wood's grain less."""
    return cv2.GaussianBlur(grey, (5, 5), 0)


def by_corners(grey, board, camera_in_base, k, d, contrast, slide_max):
    """
    Close over a square: (dx, dy, turn), of the slides within `slide_max` and the turns within MEET_TURN
    the one that has the most corners in view with their four squares meeting at them, each counting by
    how clearly (saddle's separation, `contrast` at most). A corner behind a piece or a finger
    counts nothing, for or against.
    """
    trials, _ = _grid(slide_max, SLIDE_STEP, MEET_TURN, TURN_STEP)
    trials = trials[np.hypot(trials[:, 0], trials[:, 1]) <= slide_max + 1e-9]
    at = np.array([(i + 0.5 + a * MEET_SEARCH_AT, j + 0.5 + b * MEET_SEARCH_AT)
                   for i, j in INNER for a, b in ((-1, -1), (1, 1), (1, -1), (-1, 1))])     # as saddle's four
    v = _levels(_softened(grey), trials, board, at, camera_in_base, k, d).reshape(len(trials), len(INNER), 4)
    same, cross = v[..., :2], v[..., 2:]
    lighter = np.array([expected_sign(n) > 0 for n in range(len(INNER))])
    apart = np.where(lighter, same.min(-1) - cross.max(-1), cross.min(-1) - same.max(-1))
    return trials[int(np.argmax(np.clip(np.nan_to_num(apart), 0.0, contrast).sum(axis=1)))]


def corners_near(grey, board, camera_in_base, k, d, contrast, offsets=None, corners_min=CORNERS_MIN,
                 away=SADDLE_AT):
    """
    The inner corners found near where `board` (and the offsets) put them, each kept only
    where its four squares, `away` from it, show light and dark crosswise: [(n, pixel)], n its
    place in INNER (corner (i, j) is between files i and i+1, ranks j and j+1).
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
    guess = predicted[inside].astype(np.float32)
    refined = cv2.cornerSubPix(grey, guess.copy().reshape(-1, 1, 2), (win, win), (-1, -1),
                               (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_COUNT, 40, 0.01)).reshape(-1, 2)
    soft = _softened(grey)
    out = []
    for n, p0, p, size in zip(np.flatnonzero(inside), guess, refined, square_px[inside]):
        # One it cannot settle on within its window OpenCV gives back as it went in: the guess itself, not
        # a corner seen. Such ones all agree, on the guess: of the corners of the close looks more than 2 mm
        # off (2026-12-21 to 12-27) they were 54%, of those less than 0.5 mm off 5%.
        if np.array_equal(p, p0) or np.linalg.norm(p - p0) > 0.35 * size:
            continue
        at = on_table(p.reshape(1, 2), camera_in_base, k, d, top)[0]
        separation, sign = saddle(soft, at, board, camera_in_base, k, d, away)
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
         slide_max=SLIDE_MAX, wide=None, grid=False):
    """
    The board found again near `board` (its top, laid flat) in a picture taken from
    `camera_in_base`. `offsets` (49 x 2, m) are how far the camera saw each corner from
    the board's own grid the first time it looked from this pose: through the arm's
    joints the grid comes out a little warped (2026-12-21: 3 mm on the average, the
    same from the same pose), and with them a slide is told from that warp.
    Returns {'board', 'how', 'slid_mm', 'along_mm', 'turned_deg', 'corners', 'rms_mm',
    'contrast', 'pixels', 'offsets'} ('offsets': each corner's, found against the board
    found, NaN where not seen) or raises NotFound saying why. With `wide`, a board not found
    within `slide_max` is looked for up to `wide` away (wide_shades). With `grid`, the corners are
    held to one flat grid first (fit_grid), and `rms_max` is GRID_RMS_MAX where they are.
    The camera close over one square, few of the others in view: find_close.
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
    grey = _grey(image)
    (dx, dy, turn), contrast, worst, at_edge = by_shades(grey, board, camera_in_base, k, d, offsets, slide_max)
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
    _board_there(contrast, worst)
    if at_edge:
        raise NotFound(f'the board has moved more than {slide_max * 1000:.0f} mm or '
                       f'{math.degrees(TURN_MAX):.0f} deg from where it was: measure it again '
                       '(make chess-board)')
    near = slid(board, dx, dy, turn)
    _edge_there(edge_contrast(grey, near, camera_in_base, k, d, offsets), EDGE_CONTRAST_MAX * contrast)
    found = corners_near(grey, near, camera_in_base, k, d, contrast, offsets, corners_min)
    _enough(found, corners_min, corners_min)
    fit = fit_grid(board, found, camera_in_base, k, d, offsets) if grid else None
    if fit is not None:
        dx, dy, turn, residual, keep = fit
        rms_max = max(rms_max, GRID_RMS_MAX)
    else:
        dx, dy, turn, residual, keep, _ = fit_corners(board, found, camera_in_base, k, d, offsets,
                                                      corners_min=corners_min)
    # Found by the shades a little past slide_max, its edge where it should be: as good as wide's.
    rms = _one_board(dx, dy, turn, residual, keep, corners_min, rms_max, max(slide_max, wide or 0.0))
    return _result(board, dx, dy, turn, rms, contrast, found, keep, camera_in_base, k, d,
                   f'{int(keep.sum())} corners {how}')


def find_close(image, board, camera_in_base, k, d, rms_max, corners_min, slide_max):
    """
    The board found again near `board`, no more than `slide_max` from it, the camera close over one of
    its squares: find's answer, or NotFound. The board is put first where the corners in view say
    (by_corners); then each corner is found and the board fitted to them, twice, the second time from
    where the first put it: a corner is looked for a pixel or two from its place, not on the grain
    beside it, and kept only where its four squares meet at it (MEET_AT). A board a square off along a
    diagonal (36 mm) looks the same from so close: the look over the whole board gives a `board` far
    nearer than that, and `slide_max` keeps to it.
    """
    level(board)
    grey = _grey(image)
    contrast = _close_contrast(grey, board, camera_in_base, k, d, slide_max)
    dx, dy, turn = by_corners(grey, board, camera_in_base, k, d, contrast, slide_max)
    for least in (min(CLOSE_FIRST, corners_min), corners_min):
        found = corners_near(grey, slid(board, dx, dy, turn), camera_in_base, k, d, contrast, None, least, MEET_AT)
        _enough(found, least, corners_min)
        dx, dy, turn, residual, keep, _ = fit_corners(board, found, camera_in_base, k, d, corners_min=least)
    rms = _one_board(dx, dy, turn, residual, keep, corners_min, rms_max, slide_max)
    _edge_there(edge_apart(grey, slid(board, dx, dy, turn), camera_in_base, k, d), CLOSE_EDGE_MAX * contrast)
    return _result(board, dx, dy, turn, rms, contrast, found, keep, camera_in_base, k, d,
                   f'{int(keep.sum())} corners the pieces left in view')


def _grey(image):
    return (image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)).astype(np.float32)


def _board_there(contrast, worst):
    """NotFound where the squares' shades (by_shades) show no board, or one a whole square off."""
    if contrast < CONTRAST_MIN and -worst >= CONTRAST_MIN:
        raise NotFound('the board has moved by about a whole square (its light squares are where '
                       'the dark ones were): measure it again (make chess-board)')
    if contrast < CONTRAST_MIN:
        raise NotFound(f'no board in the picture: its light and dark squares differ by only '
                       f'{contrast:.0f} grey levels (is it the wrist camera?)')


def _close_contrast(grey, board, camera_in_base, k, d, slide_max):
    """The light squares' shade over the dark ones', the camera close over one; NotFound where they show no board."""
    for squares in CLOSE_SQUARES:
        try:
            _, contrast, worst, _ = by_shades(grey, board, camera_in_base, k, d, None, slide_max, False, squares)
            _board_there(contrast, worst)
            return contrast
        except NotFound as e:
            why = e
    raise why


def _edge_there(edge, most):
    """NotFound where squares go on past the board's edge: `edge` (edge_contrast, edge_apart) more than `most`."""
    if not math.isnan(edge) and edge > most:
        raise NotFound('the squares go on past where the board\'s edge should be: it has moved by '
                       'whole squares. Measure it again (make chess-board)')


def _enough(found, least, wanted):
    if len(found) < least:
        raise NotFound(f'only {len(found)} of the board\'s corners could be seen clearly '
                       f'(at least {wanted} wanted): pieces in the way, or the light')


def _one_board(dx, dy, turn, residual, keep, corners_min, rms_max, slide_max):
    """How well the corners kept fit the board, rms m; NotFound where they do not, or it is too far off."""
    rms = float(np.sqrt(np.mean(residual ** 2)))
    if keep.sum() < corners_min or rms > rms_max:
        raise NotFound(f'the corners seen do not fit one board: {rms * 1000:.1f} mm apart '
                       f'over {int(keep.sum())} corners')
    if math.hypot(dx, dy) > slide_max or abs(turn) > TURN_MAX:
        raise NotFound(f'the board has moved {math.hypot(dx, dy) * 1000:.0f} mm, '
                       f'{math.degrees(turn):.1f} deg: measure it again (make chess-board)')
    return rms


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
            'inner': [int(n) for n, _ in used],
            'offsets': offsets}


# ------------------------------------------------------------ a piece, by its own outline

#: A piece with a ball on top (a pawn) looked for this far from where it would be, standing
#: mid-square: past the arm's own aim (7-11 mm, 2026-12-21) and a piece set down a little off,
#: short of the next square's (25.4 mm away).
HEAD_SEARCH = 0.016
#: The camera also puts the board a few mm higher or lower than it is (the arm's joints): tried.
PIECE_HEIGHTS = (-0.003, 0.001, 0.005)
PIECE_STEP = 0.0016         # m between the places tried first
PIECE_FOOT_UP = 0.0015      # m: the foot's rim, up from the board
PIECE_NEAR = 0.042          # m: the squares this near say how light and how red the board is here
#: The cues a pawn is judged by (_Pawns.cues), weighed: the ball's rim on edges in brightness,
#: in redness; the foot's far half the same; the wood between them; the foot's wood, the ball's,
#: over what is just past them; and how near mid-square it is; then what they must come to.
PAWN_WEIGHTS = (7.54, 2.93, 5.15, 2.12, 0.94, 1.63, 0.83, 3.48)
PAWN_BIAS = -12.19
EDGE_FULL = 2.5             # an edge this many times what is usual round it counts in full
#: Sure of a pawn at PAWN_SURE, of 1. Less so (a dark one on a dark square, in the gripper's shadow; or
#: nothing there), it is looked for in a second way, by its whole outline (_by_outline), and both must
#: put it in the same place. In the saved pictures of 2026-12-21 to 12-23 that finds all 50 pawns being
#: picked, and takes 2 of 233 empty squares for a pawn; the first way alone, 49 and 22.
PAWN_SURE = 0.6
PAWN_AGREE = 0.003          # m
#: A pawn's outline by its sizes: (height, a share of the foot's then of the whole; radius, a share of the
#: foot's or the ball's): its foot, the waist, the collar. By the user's set. The ball is over them.
PAWN_FOOT = ((0.0, 1.0), (0.2, 1.0), (0.4, 0.987), (0.6, 0.88), (0.8, 0.69), (1.0, 0.52))
PAWN_COLLAR = ((0.5, 0.98), (0.56, 0.86))
OUTLINE_EDGE_PX = 3.0       # the shades compared this far inside and outside the outline
OUTLINE_EDGE = 0.22         # a difference this big, of the light there, is an edge all right
OUTLINE_BALL = 1.6          # the ball's part of the outline, against the rest: it stands clearest
OUTLINE_MIN = 0.78          # the share of the outline that must be on edges


def _edge_maps(image, red):
    """Each pixel's gradient, over what is usual round it: of the brightness, of how red it is."""
    grey = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if image.ndim == 3 else image
    out = []
    for m, blur, floor in ((grey, 1.3, 1.0), (red, 1.0, 0.004)):
        m = cv2.GaussianBlur(m.astype(np.float32), (0, 0), blur)
        gx, gy = cv2.Sobel(m, cv2.CV_32F, 1, 0, ksize=3) / 8, cv2.Sobel(m, cv2.CV_32F, 0, 1, ksize=3) / 8
        usual = cv2.GaussianBlur(np.hypot(gx, gy), (0, 0), 18) + floor
        out.append(np.dstack([gx / usual, gy / usual]))
    return out


def _wood(image, near, dark):
    """
    How well each pixel goes with a piece, 0 to 1, and how red it is, 0 (the squares) to 1 (the
    pieces' varnish). Judged by the pixels `near` (the board's squares close by, the fingers left
    out). A dark piece is told by not being light wood, more so if red; a light one, as dark in
    the gripper's shadow as the dark squares (2026-12-23), by being red.
    """
    grey = cv2.GaussianBlur(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if image.ndim == 3 else image, (0, 0), 2.0)
    v = grey[near]
    split, _ = cv2.threshold(v.reshape(-1, 1).copy(), 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    low = float(np.median(v[v <= split]))
    high = float(np.median(v[v > split])) if np.any(v > split) else low
    light = (grey.astype(np.float32) - low) / max(high - low, 10.0)      # 0 the dark squares, 1 the light
    red = np.zeros(grey.shape, np.float32)
    if image.ndim == 3:
        soft = cv2.GaussianBlur(cv2.medianBlur(image, 5), (0, 0), 2.0).astype(np.float32) + 4.0
        red = np.log(soft[..., 2] / soft[..., 0])
        usual, most = np.percentile(red[near], (55, 97))
        red = np.clip((red - usual) / max(most - usual, 0.08), 0.0, 1.0).astype(np.float32)
    if dark:
        return (1.0 - np.clip((light - 0.25) / 0.5, 0, 1)) * (0.55 + 0.45 * red), red
    return (1.0 - np.clip((light - 0.6) / 0.5, 0, 1)) * (0.1 + 0.9 * np.clip(1.3 * red, 0, 1)), red


def _ball_rim(centres, radius, eye, n):
    """The rims of balls as seen from `eye`: (balls, n, 3)."""
    to = centres - eye
    far = np.linalg.norm(to, axis=1, keepdims=True)
    to = to / far
    a = np.cross(to, [0.0, 0.0, 1.0])
    a /= np.linalg.norm(a, axis=1, keepdims=True)
    b = np.cross(to, a)
    t = np.linspace(0, 2 * math.pi, n, endpoint=False)
    rim = radius * np.sqrt(1.0 - (radius / far) ** 2)
    return ((centres - to * radius ** 2 / far)[:, None]
            + rim[:, None] * (np.cos(t)[None, :, None] * a[:, None] + np.sin(t)[None, :, None] * b[:, None]))


class _Pawns:
    """How well a pawn standing at each of many places fits a picture."""

    def __init__(self, image, near, keep, dark, foot, ball, ball_up, camera_in_base, k, d):
        self.wood, red = _wood(image, near, dark)
        self.edges = _edge_maps(image, red)
        self.keep, self.foot, self.ball, self.ball_up = keep, foot, ball, ball_up
        self.pose, self.k, self.d = camera_in_base, k, d

    def pixels(self, points):
        px, _ = to_pixels(points.reshape(-1, 3), self.pose, self.k, self.d)
        return px.reshape(*points.shape[:-1], 2)

    def _at(self, px):
        h, w = self.keep.shape
        u, v = np.round(px[..., 0]).astype(int), np.round(px[..., 1]).astype(int)
        inside = (u > 1) & (u < w - 2) & (v > 1) & (v < h - 2)
        u, v = np.clip(u, 0, w - 1), np.clip(v, 0, h - 1)
        return u, v, inside & self.keep[v, u]

    def along(self, px, part):
        """
        The edges along outlines (N, n, 2), `part` of each, in brightness and in redness: 0 to 1
        each; what is hidden is none.
        """
        tangent = np.roll(px, -1, 1) - np.roll(px, 1, 1)
        normal = np.stack([tangent[..., 1], -tangent[..., 0]], -1)
        normal /= np.linalg.norm(normal, axis=-1, keepdims=True) + 1e-9
        u, v, seen = self._at(px)
        seen &= part
        count = np.maximum(part.sum(1), 1)
        return [np.where(seen, np.minimum(np.abs((m[v, u] * normal).sum(-1)), EDGE_FULL), 0).sum(1)
                / (EDGE_FULL * count) for m in self.edges]

    def inside(self, px, part):
        """The mean of how well the pixels there go with the piece, over those seen."""
        u, v, seen = self._at(px)
        seen &= part
        return np.where(seen, self.wood[v, u], 0).sum(1) / np.maximum(seen.sum(1), 1)

    def cues(self, feet, n=40):
        """
        For a pawn whose foot's middle is at each of `feet` (N, 3): the cues it is judged by
        (N, 7), its ball's rim (N, n, 2 pixels), and which way each point of the rim looks (1
        away from the foot, -1 toward it).
        """
        t = np.linspace(0, 2 * math.pi, n, endpoint=False)
        unit = np.stack([np.cos(t), np.sin(t), 0 * t], -1)[None]
        up = np.array([0.0, 0.0, 1.0])
        rim = self.pixels(feet[:, None] + unit * self.foot + up * PIECE_FOOT_UP)
        middle = rim.mean(1, keepdims=True)
        lean = self.pixels((feet + up * (self.ball_up + self.ball))[:, None]) - middle
        lean /= np.linalg.norm(lean, axis=-1, keepdims=True) + 1e-9

        def toward(px, around):
            out = px - around
            return (out / (np.linalg.norm(out, axis=-1, keepdims=True) + 1e-9) * lean).sum(-1)
        far = toward(rim, middle) < 0.1              # the foot's far half: the pawn leans over the rest
        foot = self.along(rim, far)
        foot_wood = self.inside(self.pixels(feet[:, None] + unit * self.foot * 0.72 + up * PIECE_FOOT_UP), far)
        foot_past = self.inside(self.pixels(feet[:, None] + unit * self.foot * 1.32), far)
        tops = feet + up * self.ball_up
        ball = self.pixels(_ball_rim(tops, self.ball, self.pose[:3, 3], n))
        centre = ball.mean(1, keepdims=True)
        way = toward(ball, centre)
        round_ = way > -0.35                         # the ball but for where its neck is
        head = self.along(ball, round_)
        all_ = np.ones(way.shape, bool)
        head_wood = self.inside(centre + (ball - centre) * 0.6, all_)
        head_past = self.inside(centre + (ball - centre) * 1.4, way > 0.3)
        body = []
        for z in np.linspace(0.004, self.ball_up, 7):
            m = feet + up * z
            side = np.cross(m - self.pose[:3, 3], up)
            side *= 0.5 * self.ball / np.linalg.norm(side, axis=1, keepdims=True)
            px = self.pixels(np.stack([m - side, m, m + side], 1))
            u, v, seen = self._at(px)
            body.append(np.where(seen, self.wood[v, u], 0).mean(1))
        body = np.mean(body, axis=0)
        return np.stack([*head, *foot, body, foot_wood - foot_past, head_wood - head_past], 1), ball, way

    def score(self, feet, off, n=40):
        """
        How much like a pawn it looks at each of `feet`, 0 to 1, each `off` (0 mid-square, 1 as
        far as is looked) from where it should be; its ball's rim; and way (cues).
        """
        cues, ball, way = self.cues(feet, n)
        told = np.c_[cues, 1.0 - off ** 2] @ PAWN_WEIGHTS + PAWN_BIAS
        return 1.0 / (1.0 + np.exp(-told)), ball, way

    def round_top(self, ball, way):
        """A ball's rim moved a few pixels, and a little larger or smaller, to fit its edges best: (x, y, r)."""
        centre = ball.mean(0)
        spokes = ball - centre
        shifts = np.arange(-6.0, 6.1, 1.0)
        best = (-1.0, centre, 1.0)
        for step in (1.0, 0.25):
            around, about = best[1], best[2]
            g = np.array(np.meshgrid(shifts * step, shifts * step, (0.92, 0.96, 1.0, 1.04, 1.08) if step == 1.0
                                     else (about - 0.02, about, about + 0.02), indexing='ij')).reshape(3, -1).T
            px = around + g[:, None, :2] + spokes[None] * g[:, None, 2:]
            grey, red = self.along(px, np.repeat((way > -0.35)[None], len(g), 0))
            fit = 0.7 * grey + 0.3 * red
            if step == 1.0:      # as good an edge a little further off is the collar's, not the ball's
                fit = fit * (1.0 - 0.012 * np.hypot(g[:, 0], g[:, 1]))
            n = int(np.argmax(fit))
            best = (float(fit[n]), around + g[n, :2], float(g[n, 2]))
        r = float(np.mean(np.linalg.norm(spokes, axis=1))) * best[2]
        return float(best[1][0]), float(best[1][1]), r


def pawn_outline(foot, sizes, camera_in_base, k, d):
    """
    A pawn standing at `foot` (base frame) as the camera sees its outline: (points on it, each on the
    level of the part it belongs to, base frame; the way out of it there, pixels; whether it is the ball's).
    """
    base, base_h = sizes['base_mm'] / 2000, sizes['base_height_mm'] / 1000
    ball, height = sizes['body_mm'] / 2000, sizes['height_mm'] / 1000
    rings = [(z * base_h, r * base) for z, r in PAWN_FOOT] + [(z * height, r * ball) for z, r in PAWN_COLLAR]
    around = np.linspace(0, 2 * math.pi, 40, endpoint=False)
    circle = np.c_[np.cos(around), np.sin(around), np.zeros(len(around))]
    up = np.array([0.0, 0.0, 1.0])
    shapes = [to_pixels(foot + z * up + r * circle, camera_in_base, k, d) for z, r in rings]
    middle = foot + (height - ball) * up
    at, front = to_pixels(middle, camera_in_base, k, d)
    r_px = k[0, 0] * ball / float(np.linalg.norm(middle - camera_in_base[:3, 3]))
    shapes.append((at + r_px * circle[:, :2], front))
    if not all(ok.all() for _, ok in shapes):
        raise NotFound('where the piece should be is behind the camera')
    # Drawn four times as large on a canvas of its own, what shows of it is its outline.
    low = np.floor(np.min([px.min(axis=0) for px, _ in shapes], axis=0)) - 4
    size = np.ceil(np.max([px.max(axis=0) for px, _ in shapes], axis=0) - low) + 4
    if size.max() > 2000:
        raise NotFound('the piece would be too near the camera to see whole')
    scale = 4
    part = np.full((int(size[1]) * scale, int(size[0]) * scale), 255, np.uint8)
    for n, (px, _) in enumerate(shapes):
        cv2.fillPoly(part, [np.round((px - low) * scale).astype(np.int32)], n)
    outlines, _ = cv2.findContours((part != 255).astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    line = max(outlines, key=len)[:, 0]
    parts = part[line[:, 1], line[:, 0]]
    line = line.astype(float)
    way = np.roll(line, -4 * scale, axis=0) - np.roll(line, 4 * scale, axis=0)
    out = np.c_[way[:, 1], -way[:, 0]]
    out /= np.linalg.norm(out, axis=1)[:, None] + 1e-9
    if float(np.sum(out * (line - line.mean(axis=0)))) < 0:
        out = -out
    line, parts, out = line[::scale], parts[::scale], out[::scale]
    levels = [z for z, _ in rings] + [height - ball]
    points = np.zeros((len(line), 3))
    for n in np.unique(parts):
        on = parts == n
        points[on] = on_table(line[on] / scale + low, camera_in_base, k, d, foot[2] + levels[n])
    return points, out, parts == len(rings)


def _by_outline(image, foot, sizes, camera_in_base, k, d, search):
    """
    The pawn near `foot` (base frame, on the board's top) by its whole outline, slid over the picture
    to where the most of it lies on edges, each weighed against the light round it: (how far from
    `foot`, x and y, m; the share of the outline on edges there).
    """
    points, out, ball = pawn_outline(foot, sizes, camera_in_base, k, d)
    weights = np.where(ball, OUTLINE_BALL, 1.0)
    colours = image if image.ndim == 3 else image[:, :, None]
    soft = cv2.GaussianBlur(colours, (5, 5), 0).astype(np.float32).reshape(colours.shape)
    light = cv2.GaussianBlur(soft.mean(axis=2), (0, 0), 25) + 12
    layers = [soft[:, :, n] / light for n in range(soft.shape[2])]

    def shares(slides):
        at = (points[None] + np.c_[slides, np.zeros(len(slides))][:, None]).reshape(-1, 3)
        px, front = to_pixels(at, camera_in_base, k, d)
        way = np.tile(out, (len(slides), 1)) * OUTLINE_EDGE_PX
        edge = np.fmax.reduce([np.abs(sample(la, px + way, front) - sample(la, px - way, front)) for la in layers])
        # Out of the picture: neither for nor against.
        found = np.where(np.isnan(edge), 0.25, np.minimum(edge / OUTLINE_EDGE, 1.0)).reshape(len(slides), -1)
        return found @ weights / weights.sum()
    steps = np.arange(-search, search + 1e-6, 0.001)
    slides = np.array([(x, y) for x in steps for y in steps if math.hypot(x, y) <= search])
    best = slides[int(shares(slides).argmax())]
    fine = np.arange(-0.001, 0.00101, 0.00025)
    slides = np.array([best + (x, y) for x in fine for y in fine])
    share = shares(slides)
    return slides[int(share.argmax())], float(share.max())


def find_pawn(image, board, square, sizes, dark, camera_in_base, k, d, keep=None, search=HEAD_SEARCH):
    """
    The pawn on `square`, itself: `board` where it is taken to be (its top, laid flat), `sizes`
    the piece's (chess_board.piece_sizes), `dark` one of the dark side's. `keep`: the pixels
    to go by, a picture of booleans (the gripper's fingers left out), all if None. Returns
    {'centre': its head's (base frame, on the level it has standing there), 'circle': (x, y, r)
    pixels, 'off_mm': how far from where it would be mid-square, 'score', 'r_px_expected', and, if it
    was not sure by itself, 'outline': the share of its outline seen in the same place} or raises
    NotFound.

    A pawn is tried at each place near there: the rim of the ball on its top, all but where its
    neck is, and the far half of its foot must lie on edges, in brightness or in how red the
    picture is (the pieces' varnish is redder than either of the board's woods, and than the
    fingers), and what is between them must look like the piece's wood. 2026-12-23: the head
    alone, by its circle (Hough), was not found or was taken for a finger's edge or the pawn's
    collar in 8 of 28 pictures; the grips went wrong with it.
    """
    level(board)
    h, w = image.shape[:2]
    keep = np.ones((h, w), bool) if keep is None else keep
    foot, ball = sizes['base_mm'] / 2000, sizes['body_mm'] / 2000
    ball_up = sizes['height_mm'] / 1000 - ball
    base = np.asarray(board.centre_of(square), float)
    expected = base + [0.0, 0.0, ball_up]
    turns = np.linspace(0, 2 * math.pi, 24, endpoint=False)
    ring = np.c_[np.cos(turns), np.sin(turns), 0 * turns]
    _, front = to_pixels(np.vstack([base + ring * search, expected + ring * search]), camera_in_base, k, d)
    if not front.all():
        raise NotFound('where the piece should be is behind the camera')
    middle, _ = to_pixels(np.vstack([base, expected]), camera_in_base, k, d)
    if (middle < 0).any() or (middle >= (w, h)).any():
        raise NotFound('where the piece should be is out of the picture')
    # The board's squares close by, seen: what is light, what is dark and what is red, here.
    corners = np.array([board.point(f, r) for f, r in ((-0.5, -0.5), (7.5, -0.5), (7.5, 7.5), (-0.5, 7.5))])
    near = np.zeros((h, w), np.uint8)
    close, front = to_pixels(base + ring * PIECE_NEAR, camera_in_base, k, d)
    edge = np.array([corners[n] + (corners[(n + 1) % 4] - corners[n]) * f for n in range(4)
                     for f in np.linspace(0, 1, 16, endpoint=False)])
    on, on_front = to_pixels(edge, camera_in_base, k, d)
    cv2.fillPoly(near, [np.round(close[front]).astype(np.int32)], 1)
    if on_front.all():
        squares = np.zeros((h, w), np.uint8)
        cv2.fillPoly(squares, [np.round(np.clip(on, -4000, 4000)).astype(np.int32)], 1)
        near &= squares
    near = near.astype(bool) & keep
    if near.sum() < 400:
        raise NotFound('too little of the board round the piece is in the picture')
    pawns = _Pawns(image, near, keep, dark, foot, ball, ball_up, camera_in_base, k, d)

    def fits(steps, n):
        return pawns.score(base + steps, np.hypot(steps[:, 0], steps[:, 1]) / search, n)
    ax = np.arange(-math.floor(search / PIECE_STEP), math.floor(search / PIECE_STEP) + 1) * PIECE_STEP
    grid = np.array(np.meshgrid(ax, ax, PIECE_HEIGHTS, indexing='ij')).reshape(3, -1).T
    grid = grid[np.hypot(grid[:, 0], grid[:, 1]) <= search]
    coarse, _, _ = fits(grid, 24)
    starts = []
    for n in np.argsort(coarse)[::-1][:500]:
        if all(np.hypot(*(grid[n, :2] - s[:2])) > 0.004 for s in starts):
            starts.append(grid[n])
        if len(starts) == 4:
            break
    best = None
    for at in starts:
        step = PIECE_STEP / 2
        for _ in range(3):
            s = np.arange(-2, 3) * step
            near_by = at + np.array(np.meshgrid(s, s, np.arange(-1, 2) * step * 2.5, indexing='ij')).reshape(3, -1).T
            near_by[:, 2] = np.clip(near_by[:, 2], -0.006, 0.008)
            fit, rim, way = fits(near_by, 40)
            n = int(np.argmax(fit))
            at, step = near_by[n], step / 2
        if best is None or fit[n] > best[0]:
            best = (float(fit[n]), rim[n], way[n])
    score, rim, way = best
    x, y, r = pawns.round_top(rim, way)
    centre = on_table([[x, y]], camera_in_base, k, d, expected[2])[0]
    off = (centre - expected)[:2]
    found = {'centre': centre, 'circle': (x, y, r), 'score': round(score, 2),
             'off_mm': round(float(np.linalg.norm(off)) * 1000, 1),
             'r_px_expected': round(float(np.mean(np.linalg.norm(rim - rim.mean(0), axis=1))), 1)}
    if score < PAWN_SURE:
        there, share = _by_outline(image, base, sizes, camera_in_base, k, d, search)
        apart = float(np.linalg.norm(off - there))
        if share < OUTLINE_MIN or apart > PAWN_AGREE:
            raise NotFound(f'nothing within {search * 1000:.0f} mm of the square\'s middle looks enough like it '
                           f'({score:.2f} of 1, {PAWN_SURE} wanted; {share:.0%} of its outline {apart * 1000:.0f} mm '
                           'from there): is it there? the light?')
        found['outline'] = round(share, 2)
    return found


# ------------------------------------------------------------ a piece, by its foot

#: A dark piece looked for by its foot (find_foot) no further than this from its square's middle, and
#: not believed further off than FOOT_MOST: past that it stands on two squares.
FOOT_SEARCH = 0.010
FOOT_MOST = 0.008           # m
FOOT_STEP = 0.001           # m between the places tried first
FOOT_UP = 0.002             # m: the rim looked for, up from the board
#: How wide its foot shows, of the widest its base is: rounded under, 17 mm of the king's 20.
FOOT_SHARES = (0.84, 0.88, 0.92, 0.96)
FOOT_NEAR = 0.045           # m: the board this near says how its light and its dark squares look here
#: The side of its foot toward the camera is the one its body does not lean over in the picture.
FOOT_OPEN = 0.25            # as a cosine: that half, and a little of the sides
#: What a foot is judged by: its wood inside that rim and the board outside it; the rim on edges in
#: brightness, in redness; its wood up from its middle; and, against it, how far off the square's middle.
FOOT_WEIGHTS = (1.3, 0.6, 0.5, 0.4, 0.25)
#: Under FOOT_THERE nothing stands there. From FOOT_SURE it is surely where it is found, if that is also FOOT_CLEAR
#: better than any place FOOT_APART or more away; else it is there, but not surely where. The saved pictures from
#: over the king, 2026-12-23 to 12-28: 1.66 at the least in all 26 with it there; 0.3 in the two where it was said
#: to stand and did not; 1.34 at the most on 173 empty squares round it. In 24 of the 26, 3 mm aside scores 0.35
#: less, or lower still. On e3 (12-28 01:06), 0.17 less: on that dark square the brown foot hardly shows, the groove
#: above it was taken for its edge, 2.6 mm from where it stood, and the jaws closed in front of it. Compared with
#: places over 4 mm away only, as until then, that had passed for sure. The other one, 0.22 less, is e7 on 12-23
#: 21:45: about 1.5 mm off, by eye.
FOOT_THERE = 1.4
FOOT_SURE = 1.5
FOOT_CLEAR = 0.3
FOOT_APART = 0.003          # m
#: How far the camera may be from where the arm's joints have it, for by_corners_alone.
CAMERA_OFF = 0.005          # m
CAMERA_TURNED = math.radians(1.5)
CORNER_PX = 0.7             # a corner is found to about this
CORNER_PX_MOST = 2.5        # one further than this from where the others put it is dropped


def by_corners_alone(found, square, camera_in_base, k, d):
    """
    Where the camera is over the board `found` close by (find_close), by its corners in the picture and
    the lens, the arm's joints only a guide (CAMERA_OFF): so that what stands on the board between those
    corners is seen where it stands on it. By the joints alone the king comes out up to 1.4 mm aside of that
    in the saved pictures, 0.5 mostly, and moves so much from one picture of it to the next (0.2 to 0.5 by this).
    """
    board = found['board']
    middle = np.asarray(board.centre_of(square), float)
    frame = np.eye(4)
    frame[:3, 0], frame[:3, 1], frame[:3, 2], frame[:3, 3] = board.file_axis, board.rank_axis, board.up, middle
    points = (grid_points(board)[found['inner']] - middle) @ frame[:3, :3]
    seen = np.asarray(found['pixels'], float)
    first = np.linalg.inv(camera_in_base) @ frame
    x0 = np.r_[cv2.Rodrigues(first[:3, :3])[0].ravel(), first[:3, 3]]
    loose = np.r_[np.full(3, CAMERA_TURNED), np.full(3, CAMERA_OFF)]
    x, keep = x0.copy(), np.ones(len(points), bool)
    for _ in range(12):
        px, slope = cv2.projectPoints(points, x[:3], x[3:], k, d)
        off = seen - px.reshape(-1, 2)
        far = np.linalg.norm(off, axis=1)
        a = np.vstack([slope[np.repeat(keep, 2), :6] / CORNER_PX, np.diag(1 / loose)])
        b = np.r_[off[keep].ravel() / CORNER_PX, (x0 - x) / loose]
        step = np.linalg.lstsq(a, b, rcond=None)[0]
        x = x + step
        worst = int(np.argmax(np.where(keep, far, 0)))
        if np.abs(step).max() < 1e-6:
            if far[worst] <= CORNER_PX_MOST or keep.sum() <= 5:
                break
            keep[worst] = False
    pose = np.eye(4)
    pose[:3, :3], pose[:3, 3] = cv2.Rodrigues(x[:3])[0], x[3:]
    return frame @ np.linalg.inv(pose)


def hand_by_corners(found, square, camera_in_base, k, d):
    """
    4 x 4: what is fixed to the hand, moved from where the arm's joints have it (base frame) to where it is over the
    board `found` close by, by the corners in its picture (by_corners_alone). The hand hangs up to 1.5 deg, and its
    grip point 2 mm, off what the joints say: of 22 put-downs that landed off their square's middle, 2026-12-22 to
    12-31, the piece stood 3.9 mm from where this has the grip point, and 4.5 from where the joints had it.
    """
    return by_corners_alone(found, square, camera_in_base, k, d) @ np.linalg.inv(camera_in_base)


def _unlike_board(image, board, near, camera_in_base, k, d):
    """
    How unlike the bare board under it each pixel `near` there is, the way a dark piece is, 0 to 1: against
    a light square darker, more so if redder; against a dark one, about as dark, redder (its varnish).
    """
    out = np.zeros(near.shape, np.float32)
    v, u = np.nonzero(near)
    at = on_table(np.c_[u, v].astype(float), camera_in_base, k, d, board.centre[2]) - board.point(0, 0)
    f, r = at @ board.file_axis / board.square + 0.5, at @ board.rank_axis / board.square + 0.5
    on = (f > 0) & (f < 8) & (r > 0) & (r < 8)
    dark = (np.floor(f) + np.floor(r)) % 2 == 0
    inside = (np.abs(f % 1 - 0.5) < 0.42) & (np.abs(r % 1 - 0.5) < 0.42)       # not the lines between them
    soft = cv2.GaussianBlur(cv2.medianBlur(image, 5), (0, 0), 1.5).astype(np.float32) + 4.0
    lit, red = np.log(soft.mean(2))[v, u], np.log(soft[..., 2] / soft[..., 0])[v, u]

    def usual(values, which, share, share_of_all):
        which = which & on & inside
        return np.percentile(values[which], share) if which.sum() > 50 else np.percentile(values, share_of_all)
    lit_light, lit_dark = usual(lit, ~dark, 65, 80), usual(lit, dark, 60, 40)
    red_dark = usual(red, dark, 35, 35)
    redder = np.clip((red - red_dark) / max(np.percentile(red, 97) - red_dark, 0.10) * 1.25 - 0.15, 0, 1)
    darker = np.clip((lit_light - lit) / max(lit_light - lit_dark, 0.25) - 0.35, 0, 1)
    darkest = np.clip((lit_dark - lit) / 0.7 - 0.15, 0, 1)
    out[v, u] = np.where(on & ~dark, np.clip(darker * (0.5 + 0.5 * redder) + 0.3 * redder, 0, 1),
                         np.clip(0.75 * redder + 0.45 * darkest, 0, 1))
    return out


class _Feet:
    """A round foot tried at places near a square's middle (find_foot)."""

    def __init__(self, image, board, square, height, keep, camera, k, d, about=None):
        self.board, self.height, self.keep, self.camera, self.k, self.d = board, height, keep, camera, k, d
        self.middle = np.asarray(board.centre_of(square), float)
        about = self.middle if about is None else about        # the squares round there: how the board looks here
        self.nadir = np.append(camera[:2, 3], self.middle[2])
        turns = np.linspace(0, 2 * math.pi, 48, endpoint=False)
        self.ring = np.c_[np.cos(turns), np.sin(turns), 0 * turns]
        round_it, front = to_pixels(about + self.ring * FOOT_NEAR, camera, k, d)
        near = np.zeros(image.shape[:2], np.uint8)
        cv2.fillPoly(near, [np.round(round_it[front]).astype(np.int32)], 1)
        near = near.astype(bool) & keep
        if near.sum() < 400:
            raise NotFound('too little of the board round the piece is in the picture')
        self.wood = _unlike_board(image, board, near, camera, k, d)
        self.shade, red = _wood(image, near, True)
        self.edges = _edge_maps(image, red)

    def _px(self, points):
        """Points (.., 3): their pixels (.., 2), and each one's nearest pixel, and whether that is one to go by."""
        px = to_pixels(points.reshape(-1, 3), self.camera, self.k, self.d)[0].reshape(*points.shape[:-1], 2)
        h, w = self.keep.shape
        at = np.round(np.nan_to_num(px, nan=-9.0, posinf=-9.0, neginf=-9.0)).astype(int)
        ok = (at[..., 0] > 0) & (at[..., 0] < w - 1) & (at[..., 1] > 0) & (at[..., 1] < h - 1)
        at = np.clip(at, 0, (w - 1, h - 1))
        return px, at, ok & self.keep[at[..., 1], at[..., 0]]

    def _wood_at(self, points, part):
        _, at, ok = self._px(points)
        ok = ok & part
        return np.where(ok, self.wood[at[..., 1], at[..., 0]], 0.0).sum(1) / np.maximum(ok.sum(1), 1)

    def score(self, tries):
        """How well a foot (x, y from the square's middle, radius; m) goes with the picture, each of `tries`."""
        feet = self.middle + np.c_[tries[:, :2], np.zeros(len(tries))]
        lean = feet - self.nadir
        lean /= np.maximum(np.linalg.norm(lean, axis=1, keepdims=True), 1e-9)
        clear = lean @ self.ring.T < FOOT_OPEN
        rim = feet[:, None] + self.ring * tries[:, None, 2:3]
        px, at, ok = self._px(rim + [0.0, 0.0, FOOT_UP])
        along = np.roll(px, -1, 1) - np.roll(px, 1, 1)
        out = np.stack([along[..., 1], -along[..., 0]], -1)
        out /= np.linalg.norm(out, axis=-1, keepdims=True) + 1e-9
        ok, count = ok & clear, np.maximum(clear.sum(1), 1)
        cues = [self._wood_at(feet[:, None] + self.ring * (0.80 * tries[:, None, 2:3]) + [0.0, 0.0, FOOT_UP], clear)
                - self._wood_at(feet[:, None] + self.ring * (1.22 * tries[:, None, 2:3]), clear)]
        for edges in self.edges:
            across = np.abs((edges[at[..., 1], at[..., 0]] * out).sum(-1))
            cues.append(np.where(ok, np.minimum(across, EDGE_FULL), 0.0).sum(1) / (EDGE_FULL * count))
        up = np.linspace(0.004, 0.6 * self.height, 8)
        body = feet[:, None] + np.c_[np.zeros((8, 2)), up]
        cues.append(self._wood_at(body, np.ones((len(tries), 8), bool)))
        cues.append(-(np.hypot(tries[:, 0], tries[:, 1]) / FOOT_SEARCH) ** 2)
        return np.array(FOOT_WEIGHTS) @ np.array(cues)


def find_foot(image, found, square, sizes, camera_in_base, k, d, keep=None):
    """
    Where a dark piece stands on `square`, by its foot, against the board `found` close by in the same
    picture (find_close): {'off_mm': (toward h, toward 8) from the square's middle, 'across_mm': how wide
    its foot shows, 'score', 'next': the best score FOOT_APART or more from there, 'rim': its foot's, in pixels}.
    Raises NotFound, nothing there looking enough like it; Unsure: it is there, but hardly shows, or looks nearly
    as much so a few mm aside; or TooFar: over FOOT_MOST from there. `keep`: the pixels to go by (the gripper's
    fingers left out), all if None. The arm's own error is not in it: the piece and the corners round it are in
    one picture (by_corners_alone).

    2026-12-27: the king stood 4 mm off e4's middle, and 5 mm off g6's; the jaws, sent to the square's middle,
    came down beside it, and three times that week the fixed one had pushed it 4 to 6 mm aside.
    """
    board, h_w = found['board'], image.shape[:2]
    keep = np.ones(h_w, bool) if keep is None else keep
    camera = by_corners_alone(found, square, camera_in_base, k, d)
    feet = _Feet(image, board, square, sizes['height_mm'] / 1000, keep, camera, k, d)
    ax = np.arange(-round(FOOT_SEARCH / FOOT_STEP), round(FOOT_SEARCH / FOOT_STEP) + 1) * FOOT_STEP
    wide = np.array(FOOT_SHARES) * sizes['base_mm'] / 2000
    tries = np.array(np.meshgrid(ax, ax, wide, indexing='ij')).reshape(3, -1).T
    tries = tries[np.hypot(tries[:, 0], tries[:, 1]) <= FOOT_SEARCH + 1e-9]
    scores = feet.score(tries)
    best = tries[int(np.argmax(scores))]
    for step in (FOOT_STEP / 2, FOOT_STEP / 4):
        s = np.arange(-2, 3) * step
        near = best + np.array(np.meshgrid(s, s, (-0.0003, 0.0, 0.0003), indexing='ij')).reshape(3, -1).T
        finer = feet.score(near)
        best, top = near[int(np.argmax(finer))], float(finer.max())
    # The best of the places FOOT_APART from there, every way round, and of those further off.
    aside = np.array([(*(best[:2] + FOOT_APART * way), r) for way in feet.ring[::3, :2] for r in wide])
    away = np.hypot(tries[:, 0] - best[0], tries[:, 1] - best[1]) >= FOOT_APART
    other = float(max(scores[away].max(), feet.score(aside).max()))
    at = np.append(best[:2], 0.0)
    off = [float(at @ board.file_axis) * 1000, float(at @ board.rank_axis) * 1000]
    if top < FOOT_THERE:
        raise NotFound(f'nothing on {square} looks enough like its foot ({top:.1f}, {FOOT_SURE} wanted)')
    if top < FOOT_SURE:
        raise Unsure(f'its foot hardly shows on {square} ({top:.2f}, {FOOT_SURE} wanted)')
    if top - other < FOOT_CLEAR:
        raise Unsure(f'its foot does not stand out on {square}: {FOOT_APART * 1000:.0f} mm aside or more it looks '
                     f'nearly as much like one ({other:.2f}, {top:.2f} at best)')
    if math.hypot(*off) > FOOT_MOST * 1000:
        raise TooFar(f'it looks to stand {math.hypot(*off):.0f} mm from the middle of {square}')
    rim, _ = to_pixels(feet.middle + at + feet.ring * best[2] + [0.0, 0.0, FOOT_UP], camera, k, d)
    return {'off_mm': [round(v, 1) for v in off], 'across_mm': round(float(best[2]) * 2000, 1), 'score': round(top, 2),
            'next': round(other, 2), 'rim': rim}


# ------------------------------------------------------------ a piece in the jaws, by its foot

#: A dark piece in the jaws, over its square or just above it, by its foot (find_held). Where the foot is from
#: under the jaws is not what the plans have: the piece turns with the hand from the pick on, and the jaws close
#: on it a few mm off their middle along the fingers. In the last picture before the jaws opened, 2026-12-22 to
#: 12-31, the 23 pieces whose landing is known for sure came down 2.4 mm from where their foot is found here, and 4.3
#: from where the jaws were; the 7 held within 3 deg of upright 1.8, and 3.5.
HELD_SEARCH = 0.012         # m round where it is expected
HELD_TURNED = 0.006         # m: ... once it was seen: it may turn in the jaws on the way down
HELD_EXPECT = (0.25, 0.010)    # against a place: this much at so many m from where it is expected, by the square of it
HELD_KNOWN = (0.5, 0.005)      # ... once it was seen
HELD_LEAN_MOST = 0.7        # as a sine: how far a piece in the jaws is taken to hang aslant
#: The rim of its foot looked for, up from its underside; and the dark groove turned into the wood over that rim:
#: how far up, how wide against the rim. Without it, in 9 of 64 pictures the groove was taken for the rim's edge, and
#: the piece came out 2 to 3 mm too far from the camera.
HELD_UP, HELD_GROOVE = 0.0015, (0.00375, 1.05)
HELD_FRONT = -0.5           # as a cosine: the side of the foot toward the camera, where both lines show
#: What it is judged by: as FOOT_WEIGHTS, the edges now by which way they go (the board lighter than the piece, and less
#: red: an edge the other way counts against it), then the dark lines of rim and groove.
HELD_WEIGHTS = (1.3, 0.6, 0.5, 0.4, 0.25, 0.35)
HELD_AGAINST = -1.5
HELD_LINE = (-1.0, 1.5)
HELD_IN_VIEW = 0.45         # of its rim's near side, at least this much not behind the fingers
#: Surely there from this score on, and this much better than any place FOOT_APART or more away; once it was seen over
#: the square, down at it, near where it hung then, less will do.
HELD_SURE, HELD_CLEAR = 1.5, 0.5
HELD_SURE_KNOWN, HELD_CLEAR_KNOWN = 1.3, 0.3


def _dark_lines(image):
    """How much darker each pixel is than what is beside it, over what edges are usual round it."""
    grey = (cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if image.ndim == 3 else image).astype(np.float32)
    soft = cv2.GaussianBlur(grey, (0, 0), 1.3)
    edges = np.hypot(cv2.Sobel(soft, cv2.CV_32F, 1, 0, ksize=3), cv2.Sobel(soft, cv2.CV_32F, 0, 1, ksize=3)) / 8
    return ((cv2.GaussianBlur(grey, (0, 0), 2.5) - cv2.GaussianBlur(grey, (0, 0), 1.0))
            / (cv2.GaussianBlur(edges, (0, 0), 18) + 1.0))


class _Held(_Feet):
    """A round foot hanging from the grip point, tried at places round where it is expected (find_held)."""

    def __init__(self, image, board, square, sizes, grip, lever, keep, camera, k, d):
        self.frame = np.column_stack([board.file_axis, board.rank_axis, board.up])
        self.grip = self.frame.T @ (grip - board.centre_of(square))       # over the board, from the square's middle
        self.lever, self.radius = lever, sizes['base_mm'] / 2000
        foot = grip - lever * board.up                                    # hanging straight, where it is in the picture
        super().__init__(image, board, square, sizes['height_mm'] / 1000, keep, camera, k, d,
                         about=_under(foot, camera[:3, 3], board))
        self.wood = (self.wood + self.shade) / 2         # unlike the board there, and like the pieces' wood
        self.lines = _dark_lines(image)

    def feet(self, at):
        """The feet `at` (x, y from the square's middle): their middles, and the way up each, hanging from the grip."""
        aside = self.grip[:2] - at
        lean = np.minimum(np.linalg.norm(aside, axis=1) / self.lever, HELD_LEAN_MOST)
        upright = np.sqrt(1 - lean ** 2)
        # Its low edge on the board, or over it by as much as the grip is high.
        low = np.maximum(self.grip[2] - self.lever * upright - self.radius * lean, 0.0)
        axes = np.c_[aside / self.lever, upright]
        return np.c_[at, low + self.radius * lean], axes / np.linalg.norm(axes, axis=1, keepdims=True)

    def rims(self, feet, axes, up, wide):
        """Rings round the feet's axes, `up` (m) from their undersides, `wide` of the base's radius: (n, turns, 3)."""
        e1 = np.cross(axes, [0.0, 1.0, 0.0])
        e1 /= np.linalg.norm(e1, axis=1, keepdims=True)
        e2 = np.cross(axes, e1)
        ring = self.ring[None, :, :1] * e1[:, None] + self.ring[None, :, 1:2] * e2[:, None]
        return feet[:, None] + axes[:, None] * up + ring * (self.radius * np.reshape(wide, (-1, 1, 1)))

    def seen(self, points):
        return self._px(self.middle + points @ self.frame.T)

    def _mean(self, values, points, part):
        _, at, ok = self.seen(points)
        ok = ok & part
        return np.where(ok, values[at[..., 1], at[..., 0]], 0.0).sum(1) / np.maximum(ok.sum(1), 1)

    def score(self, tries, expected, against):
        """How well a foot (x, y from the square's middle, m; how wide, a share of its base) goes with the picture."""
        at, wide = tries[:, :2], tries[:, 2]
        feet, axes = self.feet(at)
        rim = self.rims(feet, axes, HELD_UP, wide)
        px, pixel, ok = self.seen(rim)
        middle = px.mean(axis=1, keepdims=True)
        body = self.seen((feet + axes * 0.020)[:, None])[0] - middle
        out = px - middle
        body, out = (v / (np.linalg.norm(v, axis=-1, keepdims=True) + 1e-9) for v in (body, out))
        toward = (out * body).sum(-1)                         # 1: the way its body leans over it in the picture
        clear, front = toward < FOOT_OPEN, toward < HELD_FRONT
        cues = [self._mean(self.wood, self.rims(feet, axes, HELD_UP, 0.80 * wide), clear)
                - self._mean(self.wood, self.rims(feet, axes, 0.0, 1.10 * wide), clear)]
        count = np.maximum(clear.sum(1), 1)
        for edges, way in zip(self.edges, (1, -1)):           # the board outside is lighter; less red
            across = np.clip(way * (edges[pixel[..., 1], pixel[..., 0]] * out).sum(-1), HELD_AGAINST, EDGE_FULL)
            cues.append(np.where(ok & clear, across, 0.0).sum(1) / (EDGE_FULL * count))
        up = np.linspace(0.004, 0.018, 8)[None, :, None]
        cues.append(self._mean(self.wood, feet[:, None] + axes[:, None] * up, np.ones((len(at), 8), bool)))
        lines = np.clip(self.lines, *HELD_LINE)
        cues.append(self._mean(lines, rim, front))
        cues.append(self._mean(lines, self.rims(feet, axes, HELD_GROOVE[0], HELD_GROOVE[1] * wide), front))
        most, far = against
        return (np.array(HELD_WEIGHTS) @ np.array(cues) - np.where((ok & clear).sum(1) < HELD_IN_VIEW * count, 1.0, 0.0)
                - most * ((at - expected) ** 2).sum(1) / far ** 2)


def _under(point, eye, board):
    """Where the line of sight from `eye` past `point` meets the board."""
    way = point - eye
    fall = float(way @ board.up)
    return point if fall > -1e-6 else eye + way * (float((board.centre - eye) @ board.up) / fall)


def find_held(image, found, square, sizes, shares, grip, lever, camera_in_base, k, d, keep=None, hang=None):
    """
    Where the foot of the dark piece in the jaws is, against the board `found` close by in the same picture
    (find_close): {'off_mm': (toward h, toward 8) from the square's middle, 'hang': from the grip point to its
    foot (m, base frame), 'across_mm', 'score', 'next': the best score FOOT_APART or more from there, 'rim': its
    foot's, in pixels}. Raises NotFound, or Unsure: it looks nearly as much so a few mm aside.

    `shares`: how wide its foot shows, of its base. `grip`: where the joints have the grip point (base frame),
    `lever` (m) over its foot. `hang`: as found in an earlier picture of it in the same jaws: looked for near there.
    """
    board = found['board']
    keep = np.ones(image.shape[:2], bool) if keep is None else keep
    moved = hand_by_corners(found, square, camera_in_base, k, d)
    held = _Held(image, board, square, sizes, moved[:3, :3] @ grip + moved[:3, 3], lever, keep,
                 moved @ camera_in_base, k, d)
    expected, reach, against = held.grip[:2], HELD_SEARCH, HELD_EXPECT
    if hang is not None:
        expected = expected + (held.frame.T @ moved[:3, :3] @ hang)[:2]
        reach, against = HELD_TURNED, HELD_KNOWN
    steps = np.arange(-round(reach / FOOT_STEP), round(reach / FOOT_STEP) + 1) * FOOT_STEP
    tries = np.array(np.meshgrid(steps, steps, shares, indexing='ij')).reshape(3, -1).T
    tries = tries[np.hypot(tries[:, 0], tries[:, 1]) <= reach + 1e-9] + [*expected, 0.0]
    scores = held.score(tries, expected, against)
    best = tries[int(np.argmax(scores))]
    for step in (FOOT_STEP / 2, FOOT_STEP / 4):
        s = np.arange(-2, 3) * step
        near = np.array([(best[0] + x, best[1] + y, wide) for x in s for y in s for wide in shares])
        finer = held.score(near, expected, against)
        best, top = near[int(np.argmax(finer))], float(finer.max())
    aside = np.array([(*(best[:2] + FOOT_APART * way), wide) for way in held.ring[::3, :2] for wide in shares])
    away = np.hypot(tries[:, 0] - best[0], tries[:, 1] - best[1]) >= FOOT_APART - 1e-9
    other = float(max(scores[away].max(), held.score(aside, expected, against).max()))
    sure, clear = (HELD_SURE, HELD_CLEAR) if hang is None else (HELD_SURE_KNOWN, HELD_CLEAR_KNOWN)
    if top < sure:
        raise NotFound(f'its foot hardly shows ({top:.2f}, {sure} wanted)')
    if top - other < clear:
        raise Unsure(f'its foot does not stand out: {FOOT_APART * 1000:.0f} mm aside or more it looks nearly as '
                     f'much like one ({other:.2f}, {top:.2f} at best)')
    feet, axes = held.feet(best[None, :2])
    rim = held.seen(held.rims(feet, axes, HELD_UP, best[2]))[0][0]
    return {'off_mm': [round(float(v) * 1000, 1) for v in best[:2]],
            'hang': moved[:3, :3].T @ held.frame @ (feet[0] - held.grip),
            'across_mm': round(float(best[2]) * sizes['base_mm'], 1), 'score': round(top, 2), 'next': round(other, 2),
            'rim': rim}


def draw(image, found, camera_in_base, k, d, offsets=None):
    """The picture: the corners used (green circles), where the found board puts them (red), a piece's foot (yellow)."""
    out = image.copy() if image.ndim == 3 else cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
    for u, v in found['pixels']:
        cv2.circle(out, (int(round(u)), int(round(v))), 5, (0, 255, 0), 1, cv2.LINE_AA)
    px, front = to_pixels(grid_points(found['board'], offsets), camera_in_base, k, d)
    for (u, v), ok in zip(px, front):
        if ok:
            cv2.drawMarker(out, (int(round(u)), int(round(v))), (0, 0, 255), cv2.MARKER_CROSS, 8, 1)
    for foot in ('stands', 'held'):
        rim = (found.get(foot) or {}).get('rim')
        if rim is not None:
            cv2.polylines(out, [np.round(rim).astype(np.int32)], True, (0, 220, 255), 1, cv2.LINE_AA)
    return out
