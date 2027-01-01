#!/usr/bin/env python3
# Copyright 2026 3VN Systems
# SPDX-License-Identifier: Apache-2.0
"""
The chess board as the SO-101 sees it: where each square is, and what
stands on it. Geometry and bookkeeping only, no arm and no camera:
skills/chess/chess_mover.py drives the arm with it.

The board
---------
The user's wooden board: 8 x 8 squares of 25.4 mm (7 x 7 inner corners),
a 1 inch border and a 0.2 inch light inlay strip between the border and
the squares. One wrist-camera photo of it, the arm held still, gives the
board's pose in the arm's base frame (chess_mover.py `board`); from that
pose and which side white sits on, every square's centre.

The corner finder numbers a square grid's corners from any of its four
corners: the picture alone cannot say which edge is rank 1. Which side
white sits on, as seen from the arm, says it (`orient`), and the colours
check it: a1 is a dark square.

The pieces
----------
Each piece type's height, base and where the jaws hold it are the user's
measurements, kept as data (datasets/calibration/chess-pieces.yaml), not
constants here: height_mm, base_mm (the disc it stands on), body_mm (the
widest above the disc; the base's, if not given), base_height_mm (the
disc's, BASE_HEIGHT_MM if not given), grip_height_mm and grip_width_mm
(where the jaws squeeze it, and how wide it is there). And the board's
thickness, board_thickness_mm: the capture spot is on the table.

The position
------------
Only where the pieces stand (the first field of a FEN), not the rules.
A move is given as its two squares, e2e4. `steps` turns it into what the
arm does, one piece at a time: a capture first takes the captured piece
off the board, castling moves the king and then the rook, en passant
takes the pawn beside the square moved to.
"""

import math
import pathlib

import numpy as np
import yaml

ROOT = pathlib.Path(__file__).resolve().parents[2]
RECORDS = ROOT / 'datasets/calibration'
PIECES = RECORDS / 'chess-pieces.yaml'
BOARD_LATEST = RECORDS / 'chess-board-latest.txt'

SQUARE = 0.0254          # m: one square, 1 inch
PATTERN = (7, 7)         # inner corners
FILES = 'abcdefgh'
START = 'rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR'
NAMES = {'p': 'pawn', 'n': 'knight', 'b': 'bishop', 'r': 'rook', 'q': 'queen', 'k': 'king'}
#: Where white sits, as seen from the arm looking out over the board.
SIDES = ('near', 'far', 'left', 'right')
#: The spot a captured piece is put down on, off the board.
CAPTURED = 'off'
#: Spots on the table beside the board that the board's reset (board_reset.py) takes pieces from: their
#: name, as 'spot 3' -> (file, rank, height, by): squares from a1's centre, as `Board.local` has them, m
#: over the board's top, and who put the piece there, 'arm' or 'you'. In a position they stand beside the
#: squares, and FEN leaves them out.
SPOTS = {}
#: A piece's base, the wide disc it stands on, when the pieces file does not say.
BASE_HEIGHT_MM = 8


def plain_path(path):
    """A path as the records give it: from the repository's top if it is in it."""
    path = pathlib.Path(path).resolve()
    return str(path.relative_to(ROOT)) if path.is_relative_to(ROOT) else str(path)


# ------------------------------------------------------------ squares

def parse_square(name):
    """'e2' -> (4, 1): file and rank from 0."""
    name = str(name).strip().lower()
    if name in SPOTS:
        return SPOTS[name][:2]
    if len(name) != 2 or name[0] not in FILES or name[1] not in '12345678':
        raise ValueError(f'{name!r} is not a square (a1 to h8)')
    return FILES.index(name[0]), int(name[1]) - 1


def square_name(file, rank):
    return f'{FILES[file]}{rank + 1}'


def all_squares():
    return [square_name(f, r) for r in range(8) for f in range(8)]


def dark(name):
    """Whether a square is dark: a1 is."""
    f, r = parse_square(name)
    return (f + r) % 2 == 0


# ------------------------------------------------------------ the board in the arm's frame

class Board:
    """
    The board's top face in the arm's base frame: its centre (the middle
    of the 7 x 7 inner corners), the file axis (a toward h), the rank
    axis (1 toward 8) and up, all unit vectors; metres.
    """

    def __init__(self, centre, file_axis, rank_axis, up, square=SQUARE):
        self.centre = np.asarray(centre, float)
        self.file_axis = np.asarray(file_axis, float)
        self.rank_axis = np.asarray(rank_axis, float)
        self.up = np.asarray(up, float)
        self.square = float(square)

    def laid_flat(self, height):
        """The same board level, its top `height` m over the base's bottom; its middle and turn kept."""
        up = np.array([0.0, 0.0, 1.0])
        rank = np.array([self.rank_axis[0], self.rank_axis[1], 0.0])
        rank /= np.linalg.norm(rank)
        return Board(np.array([self.centre[0], self.centre[1], height]), np.cross(rank, up), rank, up,
                     self.square)

    @classmethod
    def from_record(cls, record):
        b = record['board']
        return cls(np.array(b['centre_mm']) / 1000, b['file_axis'], b['rank_axis'], b['up'],
                   b.get('square_mm', SQUARE * 1000) / 1000)

    def point(self, file, rank, height=0.0):
        """A point over the board: file and rank in squares from a1's centre, height in m."""
        return (self.centre + (file - 3.5) * self.square * self.file_axis
                + (rank - 3.5) * self.square * self.rank_axis + height * self.up)

    def centre_of(self, name, height=0.0):
        """A square's centre on the top face, or `height` above it; a spot's (SPOTS), on the table."""
        f, r = parse_square(name)
        if name in SPOTS:
            height += SPOTS[name][2]
        return self.point(f, r, height)

    def nearest_to(self, name):
        """A square's centre; for a spot beside the board, that of the square nearest to it."""
        f, r = (min(max(v, 0), 7) for v in parse_square(name))
        return self.point(f, r)

    def local(self, xyz):
        """A point in the base frame -> (file, rank, height): squares from a1's centre, m up."""
        d = np.asarray(xyz, float) - self.centre
        return (float(d @ self.file_axis) / self.square + 3.5,
                float(d @ self.rank_axis) / self.square + 3.5, float(d @ self.up))

    def offset_mm(self, name, xyz):
        """How far a point is from a square's centre: (along the files, along the ranks), mm."""
        f, r, _ = self.local(xyz)
        f0, r0 = parse_square(name)
        return (f - f0) * self.square * 1000, (r - r0) * self.square * 1000

    def as_record(self):
        return {'centre_mm': [round(float(v) * 1000, 2) for v in self.centre],
                'file_axis': [round(float(v), 5) for v in self.file_axis],
                'rank_axis': [round(float(v), 5) for v in self.rank_axis],
                'up': [round(float(v), 5) for v in self.up],
                'square_mm': round(self.square * 1000, 2)}

    def squares_mm(self):
        """{'a1': [x, y, z] mm, ...}: every square's centre on the top face."""
        return {n: [round(float(v) * 1000, 1) for v in self.centre_of(n)] for n in all_squares()}

    def tilt_deg(self):
        return math.degrees(math.acos(max(-1.0, min(1.0, float(self.up[2])))))


def snap(direction, axes):
    """The one of `axes` (and their opposites) nearest `direction`."""
    options = [s * np.asarray(a, float) for a in axes for s in (1, -1)]
    return max(options, key=lambda a: float(a @ direction))


def orient(base_to_board, white, pan_axis_xy, square=SQUARE):
    """
    The chess board from solvePnP's board frame and which side white sits on.

    `base_to_board` is the 4 x 4 of the board frame in the base frame:
    origin on the first inner corner, x along the corner rows, y along the
    columns, both in metres of the board's top face. `white` is one of
    SIDES, seen from the arm looking out over the board; `pan_axis_xy`
    is where the arm's pan axis meets the table.
    """
    if white not in SIDES:
        raise ValueError(f'white must sit {", ".join(SIDES)} (as seen from the arm), not {white!r}')
    m = np.asarray(base_to_board, float)
    bx, by, bz = m[:3, 0], m[:3, 1], m[:3, 2]
    up = bz if bz[2] >= 0 else -bz
    centre = m[:3, 3] + (PATTERN[0] - 1) / 2 * square * bx + (PATTERN[1] - 1) / 2 * square * by
    out = centre[:2] - np.asarray(pan_axis_xy, float)[:2]
    out = np.array([out[0], out[1], 0.0]) / max(np.linalg.norm(out), 1e-9)
    left = np.cross((0.0, 0.0, 1.0), out)
    toward_white = {'near': -out, 'far': out, 'left': left, 'right': -left}[white]
    rank_axis = snap(-toward_white, (bx, by))
    # Facing up the ranks from white's side, the files run a to h to the right.
    file_axis = np.cross(rank_axis, up)
    file_axis /= np.linalg.norm(file_axis)
    return Board(centre, file_axis, rank_axis, up, square)


# ------------------------------------------------------------ the pieces

def load_pieces(path=PIECES):
    path = pathlib.Path(path)
    if not path.exists():
        raise FileNotFoundError(
            f'no piece sizes yet: {path.relative_to(ROOT) if path.is_relative_to(ROOT) else path}. '
            'Each piece type needs its height, base and grip height and width, measured.')
    record = yaml.safe_load(path.read_text())
    pieces = record.get('pieces') or {}
    missing = [n for n in NAMES.values() if n not in pieces]
    if missing:
        raise ValueError(f'{path.name} has no sizes for {", ".join(missing)}')
    for name, p in pieces.items():
        for key in ('height_mm', 'base_mm', 'grip_height_mm', 'grip_width_mm'):
            if not isinstance(p.get(key), (int, float)) or p[key] <= 0:
                raise ValueError(f'{path.name}: {name} needs {key}, a size in mm')
        p.setdefault('base_height_mm', BASE_HEIGHT_MM)
        p.setdefault('body_mm', p['base_mm'])
        if p.get('close_along') not in (None, 'rank', 'file'):
            raise ValueError(f'{path.name}: {name}: close_along is rank or file (the board line the '
                             'jaws must close along), not {p["close_along"]!r}')
        if p['grip_height_mm'] >= p['height_mm']:
            raise ValueError(f'{path.name}: {name} is held at {p["grip_height_mm"]} mm, '
                             f'above its top ({p["height_mm"]} mm)')
    return record


def piece_sizes(pieces, letter):
    """The sizes of the piece a FEN letter stands for."""
    return pieces['pieces'][NAMES[letter.lower()]]


# ------------------------------------------------------------ the position

def parse_fen(fen):
    """The placement field of a FEN (the rest, if given, is ignored) -> {square: letter}."""
    field = fen.strip().split()[0] if fen.strip() else ''
    rows = field.split('/')
    if len(rows) != 8:
        raise ValueError(f'{fen!r}: a FEN placement has 8 ranks separated by /')
    out = {}
    for i, row in enumerate(rows):
        rank, file = 7 - i, 0
        for ch in row:
            if ch.isdigit():
                file += int(ch)
            elif ch.lower() in NAMES:
                if file > 7:
                    break
                out[square_name(file, rank)] = ch
                file += 1
            else:
                raise ValueError(f'{fen!r}: {ch!r} is not a piece')
        if file != 8:
            raise ValueError(f'{fen!r}: rank {rank + 1} has {file} squares, not 8')
    return out


def to_fen(position):
    rows = []
    for rank in range(7, -1, -1):
        row, empty = '', 0
        for file in range(8):
            ch = position.get(square_name(file, rank))
            if ch:
                row += (str(empty) if empty else '') + ch
                empty = 0
            else:
                empty += 1
        rows.append(row + (str(empty) if empty else ''))
    return '/'.join(rows)


def parse_move(text):
    """'e2e4', 'e2-e4' or 'e7e8q' -> (from, to, promotion letter or None)."""
    t = str(text).strip().lower().replace('-', '').replace(' ', '')
    if len(t) not in (4, 5):
        raise ValueError(f'{text!r}: give a move as its two squares, e.g. e2e4')
    a, b = t[:2], t[2:4]
    parse_square(a)
    parse_square(b)
    promo = t[4] if len(t) == 5 else None
    if promo is not None and promo not in 'qrbn':
        raise ValueError(f'{text!r}: a pawn becomes q, r, b or n')
    if a == b:
        raise ValueError(f'{text!r}: the piece has to go somewhere else')
    return a, b, promo


def white_piece(letter):
    return letter.isupper()


class Carry(str):
    """
    One piece taken from a square, or a spot beside the board (SPOTS), to a free square: what the board's
    reset makes of moves, no rule of chess in it. As a text, its name: 'e4-e2', 'spot 3-d1'.
    """

    def __new__(cls, a, b):
        new = super().__new__(cls, f'{a}-{b}')
        new.a, new.b = a, b
        return new

    def steps(self, position):
        if position.get(self.a) is None:
            raise ValueError(f'{self}: no piece on {self.a}')
        if position.get(self.b) is not None:
            raise ValueError(f'{self}: a piece stands on {self.b}')
        parse_square(self.b)
        after = dict(position)
        letter = after.pop(self.a)
        after[self.b] = letter
        return [(self.a, self.b, letter)], after


def steps(position, move):
    """
    What the arm does for a move, one piece at a time: [(from, to, letter)],
    `to` CAPTURED for a piece taken off the board. Also the position after.
    Checks only what the arm needs: a piece on the from-square, not one of
    its own colour on the to-square.
    """
    if isinstance(move, Carry):
        return move.steps(position)
    a, b, promo = parse_move(move)
    piece = position.get(a)
    if piece is None:
        raise ValueError(f'{move}: no piece on {a}')
    target = position.get(b)
    if target is not None and white_piece(target) == white_piece(piece):
        raise ValueError(f'{move}: {b} has a piece of the same colour on it')
    out, after = [], dict(position)
    fa, ra = parse_square(a)
    fb, rb = parse_square(b)
    if target is not None:
        out.append((b, CAPTURED, target))
        del after[b]
    if piece.lower() == 'p' and fa != fb and target is None:
        # En passant: the pawn taken stands beside the square moved to.
        beside = square_name(fb, ra)
        taken = position.get(beside)
        if taken is None or taken.lower() != 'p' or white_piece(taken) == white_piece(piece):
            raise ValueError(f'{move}: a pawn moving sideways takes something, and {b} is empty')
        out.append((beside, CAPTURED, taken))
        del after[beside]
    out.append((a, b, piece))
    del after[a]
    after[b] = piece
    if piece.lower() == 'k' and abs(fb - fa) == 2:
        rook_from = square_name(7 if fb > fa else 0, ra)
        rook_to = square_name((fa + fb) // 2, ra)
        rook = position.get(rook_from)
        if rook is None or rook.lower() != 'r':
            raise ValueError(f'{move}: castling, but no rook on {rook_from}')
        if position.get(rook_to) is not None:
            raise ValueError(f'{move}: castling, but {rook_to} is taken')
        out.append((rook_from, rook_to, rook))
        del after[rook_from]
        after[rook_to] = rook
    if promo:
        if piece.lower() != 'p' or rb not in (0, 7):
            raise ValueError(f'{move}: only a pawn on the last rank is promoted')
        after[b] = promo.upper() if white_piece(piece) else promo
    return out, after


def neighbours(position, name, reach=2):
    """The pieces within `reach` squares (both ways) of a square, not on it: {square: letter}."""
    f0, r0 = parse_square(name)
    return {sq: p for sq, p in position.items()
            if sq != name and max(abs(parse_square(sq)[0] - f0), abs(parse_square(sq)[1] - r0)) <= reach}
