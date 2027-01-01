# Copyright 2026 3VN Systems
# SPDX-License-Identifier: Apache-2.0
"""
The real board and its pieces, for the browser lab to draw, and the arm's
planned move, for it to play (lab/board.js).

Where the board is: measured by the wrist camera (chess-board-*.yaml), laid
flat on the arm's table, and moved as the looks since found it moved, which
is the board the mover plans on. What stands on it: the game's position,
each piece at the middle of its square; the camera does not say which piece
is where, nor how far off its middle it stands. Beside the board: the
pieces the arm took, where it put them. Everything is in the arm's base
frame, in metres, the frame the lab draws the arm in.

The planned move comes from the mover itself, which hands its plan out
before it asks to go (chess_mover.hand_out). With one, the board and the
pieces are the ones it was planned on.

Reads the records only: no arm, no camera.
"""

import functools
import json
import time

import chess_board as cb
import setup_flow as sf

NOT_MEASURED = 'The board has not been measured yet.'


def read_whole(path, tries=3):
    """A record the mover may be writing just now: read again when it is empty or cut off. None: it stays so."""
    for n in range(tries):
        record = sf.read_yaml(path)
        if record:
            return record
        if n < tries - 1:
            time.sleep(0.03)
    return None


def handed_out(paths, since):
    """The plan a mover started at `since` (time.time()) has handed out, or None."""
    path = paths.out / 'plan.json'
    try:
        return json.loads(path.read_text()) if path.stat().st_mtime >= since else None
    except (OSError, ValueError):
        return None


@functools.lru_cache(maxsize=128)
def put_off(trial):
    """The piece a move of the arm took and put beside the board, by its trial: as a plan has them ('off')."""
    import chess_mover as cm  # noqa: PLC0415
    record = sf.read_yaml(trial) or {}
    try:
        before = cb.parse_fen(record['position_before'])
        return [{'piece': before[step['from']],
                 'stands': [v / 1000 - low for v, low in zip(step['put_off_mm'], (0, 0, cm.ARM_LOW))]}
                for step in record['steps'] if step.get('put_off_mm')]
    except (KeyError, TypeError, ValueError):
        return []


def numbers(v):
    return [round(float(x), 6) for x in v]


def scene(paths, board_path, position, plan=None, beside=()):
    """
    {'board', 'pieces', 'seen', 'look_q', 'plan'} as JSON has them, or {'problem': why there is nothing to
    draw}. `position`: {square: FEN letter}; `beside`: the pieces taken (put_off); `plan` (handed_out): the
    board and the pieces are the plan's own, and so are those beside it, where it knows of any.
    """
    import chess_mover as cm  # noqa: PLC0415  (OpenCV: only once the lab asks)
    if board_path is None:
        return {'problem': NOT_MEASURED}
    record = read_whole(board_path)
    if record is None:
        return {'problem': f'{board_path.name} could not be read.'}
    if record.get('not_used'):
        return {'problem': f'{board_path.name} is not to be used: measure the board again.'}
    try:
        sizes = cb.load_pieces(paths.pieces)
        thickness = float(sizes['board_thickness_mm']) / 1000
        surface = record.get('surface_mm', sizes['board_thickness_mm'])
        board = cb.Board.from_record(record)
        if surface != 'measured':
            board = board.laid_flat(float(surface) / 1000)
        state = read_whole(paths.seen) if paths.seen.exists() else None
        if paths.seen.exists() and state is None:
            return {'problem': 'Where the last look found the board could not be read.'}
        if state and state.get('measured') != board_path.name:
            state = None            # looks at a board measured before this one
        board = cb.Board.from_record(plan) if plan else cm.as_seen(board, state)
    except (OSError, ValueError, KeyError, TypeError) as exc:
        return {'problem': f'The board or the piece sizes could not be read: {exc}'}
    last = (state or {}).get('last') or {}
    stand = [(square, letter, board.centre_of(square))
             for square, letter in sorted((plan['position'] if plan else position).items())]
    stand += [(piece.get('square'), piece['piece'], piece['stands'] if 'stands' in piece
               else board.point(piece['file'], piece['rank'], -thickness))        # a reset's spot on the table
              for piece in (plan or {}).get('off') or beside]
    return {
        'board': {'centre': numbers(board.centre), 'file_axis': numbers(board.file_axis),
                  'rank_axis': numbers(board.rank_axis), 'up': numbers(board.up), 'square': board.square,
                  'border': cm.BORDER, 'thickness': thickness},
        'pieces': [{'square': square, 'letter': letter, 'at': numbers(at),
                    'height': s['height_mm'] / 1000, 'base': s['base_mm'] / 1000,
                    'base_height': s['base_height_mm'] / 1000, 'body': s['body_mm'] / 1000,
                    'grip': s['grip_width_mm'] / 1000}
                   for square, letter, at in stand
                   for s in [cb.piece_sizes(sizes, letter)]],
        'seen': {'by_look': bool(last), 'at': str(last.get('at') or record.get('date') or ''),
                 'how': last.get('how'), 'rms_mm': last.get('rms_mm')},
        'look_q': {k: float(v) for k, v in ((state or {}).get('look_q') or {}).items()},
        'plan': {k: v for k, v in plan.items() if k not in ('board', 'position', 'off')} if plan else None,
    }
