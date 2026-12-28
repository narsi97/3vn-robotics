#!/usr/bin/env python3
# Copyright 2026 3VN Systems
# SPDX-License-Identifier: Apache-2.0
"""
The close looks at the chess board kept in the trials, judged again from their pictures.

Each move aims its grips by what the looks of the moves before it found the arm needed
(chess_mover.Aim, from datasets/trials/chess-<time>.yaml). Until 2026-12-27 the finder, close over
one square, often took marks beside the board's corners for its corners: over e7 the square came out
4 to 7 mm off toward a in four looks of five, and the aim learned it. Every look's picture was
kept, and the joints it was taken at, so each can be judged again by the finder as it is now
(board_find.find_close): where the look over the square had it ('hover_mm') and what the grip needed
down at it ('pinch_mm'), as the trial's own 'aim' has them. They go to datasets/trials/looks-again.yaml,
which chess_mover.aim_samples takes in place of the trials' own readings; one in whose picture the
board is not found now is left out. The trials stay as they were written, and without that file the
arm goes by them.

    python3 skills/chess/relearn.py [--dry-run]        (make chess-relearn)

Only the looks at the board are judged again: a pawn looked at itself was found by its own outline
(board_find.find_pawn). A trial from before its 'aim' was kept, or whose pictures are gone, stays as it
is. Offline: it reads saved pictures and never opens the camera or moves the arm.
"""

import argparse
import datetime
import pathlib
import sys

import cv2
import numpy as np
import yaml

HERE = pathlib.Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parents[1] / 'arm'), str(HERE.parents[1] / 'vision')]
import board_find as bf  # noqa: E402
import chess_board as cb  # noqa: E402
import chess_mover as cm  # noqa: E402

LETTERS = {name: letter for letter, name in cb.NAMES.items()}
TOLD_MM = 2.0             # a reading that moved by more than this is told


def seen_again(look, board, square, at, eye):
    """
    The board in a look's picture, looked for with `square`'s middle near `at` (base x, y, m), and the
    joints the picture was taken at. (None, None) if the picture is not kept, (None, joints) if the
    board is not found in it. `board`: how it lay, as the camera sees it.
    """
    raw = cm.ROOT / str(look.get('picture')).replace('.png', '-raw.png')
    if not (raw.exists() and raw.with_suffix('.yaml').exists()):
        return None, None
    q = yaml.safe_load(raw.with_suffix('.yaml').read_text())['joints_rad']
    prior = cm.translated(board, np.append(at - board.centre_of(square)[:2], 0.0))
    try:
        return bf.find_close(cv2.imread(str(raw)), prior, eye.camera_in_base(q), eye.k, eye.d, cm.NEAR_RMS,
                             cm.NEAR_CORNERS, cm.NEAR_SLIDE_MAX)['board'], q
    except bf.NotFound:
        return None, q


def judged_again(step, which, board, eye, arm, pieces):
    """
    What `step`'s looks at the board needed of the grip, by the finder as it is now, over the square it
    picks from ('pick') or puts down on ('place') and down at it: {'hover_mm', 'pinch_mm'} as its
    'aim' has them, None where the board is not found, neither where the look was not at the board or
    its picture is gone. `board`: where the move's look over the whole board had it.
    """
    aim, square = step['aim'][which], step['from'] if which == 'pick' else step['to']
    at, out = np.array(aim['at_mm'], float) / 1000, {}
    aimed = np.array(aim.get('aimed_mm') or (0.0, 0.0), float) / 1000

    over = step.get(f'near_{which}') or {}
    if not (over.get('piece') or {}).get('found'):
        for look in over.get('tries') or []:
            seen, q = seen_again(look, board, square, at + aimed, eye)
            if q is None:
                continue
            out['hover_mm'] = None if seen is None else mm(seen.centre_of(square)[:2] - at)
            if seen is not None:
                break

    if ((step.get(f'down_{which}') or {}).get('piece') or {}).get('found'):
        return out
    times = [step, *(step.get('again') or [])] if which == 'pick' else [step]
    downs = [((log.get(f'down_{which}') or {}).get('tries') or [{}])[0] for log in times]
    look = next((t for t in downs if 'jaw_off_mm' in t), None)
    if look is not None and aim.get('pinch_mm'):
        # What the trial's reading and the jaw it saw leave: how far aside of its plan the grip was then.
        h, r = np.array(look['jaw_off_mm'], float) / 1000
        shift = np.array(aim['pinch_mm'], float) / 1000 + h * board.file_axis[:2] + r * board.rank_axis[:2]
    elif len(downs) == 1 and downs[0]:
        # The board not found down there, so not moved by that look: where it ended, less what a hand moved it.
        look = downs[0]
        hand = ((step.get('by_hand') or {}).get(which) or {}).get('moved_mm') or (0.0, 0.0)
        shift = (np.array(aim['shift_mm'], float) - np.array(hand[:2], float)) / 1000
    else:
        return out
    # Put over the piece where it stood on its square, not over the square's middle: that is not the arm's error.
    stood = np.array(aim.get('piece_mm') or (0.0, 0.0), float) / 1000
    seen, q = seen_again(look, board, square, at + shift - stood, eye)
    if q is not None:
        # The grip point as it was planned then: until 2026-12-27 the fixed jaw came down nearer the piece.
        gap = look.get('gap_mm', cm.GAP_BEFORE * 1000) / 1000
        arm.use_grip(cm.grip_offset(cb.piece_sizes(pieces, LETTERS[step['piece']]), which == 'place', gap))
        out['pinch_mm'] = None if seen is None else mm(shift + (seen.centre_of(square) - arm.pinch_at(q))[:2])
    return out


def mm(v):
    return [round(float(x) * 1000, 1) for x in v]


def relearn(folder, eye, arm, pieces, say=print):
    """The looks at the board in the trials of `folder`, judged again: {trial: {step: {which: ...}}}."""
    out, count, moved, found, lost = {}, 0, 0, 0, 0
    for path in sorted(folder.glob('chess-*.yaml')):
        trial = yaml.safe_load(path.read_text()) or {}
        state = (trial.get('board_seen') or {}).get('state')
        for k, step in enumerate(trial.get('steps') or []):
            for which, aim in (step.get('aim') or {}).items():
                if not state or step.get('piece') not in LETTERS:
                    continue
                again = judged_again(step, which, cb.Board.from_record(state['last']), eye, arm, pieces)
                if not again:
                    continue
                out.setdefault(path.stem, {}).setdefault(k, {})[which] = again
                for name, now in again.items():
                    was, count = aim.get(name), count + 1
                    if was is None or now is None:
                        found, lost = found + (now is not None), lost + (was is not None and now is None)
                        continue
                    off = float(np.hypot(*(np.array(now) - np.array(was))))
                    if off > TOLD_MM:
                        moved += 1
                        say(f'  {path.stem.removeprefix("chess-")}  {"over" if name == "hover_mm" else "down at"} '
                            f'{step["from"] if which == "pick" else step["to"]} ({which}): '
                            f'{off:.1f} mm from what it said')
    say(f'  {count} readings of looks at the board judged again: {moved} were more than {TOLD_MM:.0f} mm off, '
        f'{found} are new (the board was not found then), {lost} left out (it is not found now)')
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--trials', type=pathlib.Path, default=cm.TRIALS, help='the folder the trials are in')
    ap.add_argument('--dry-run', action='store_true', help='say what was found, write nothing')
    args = ap.parse_args(argv)
    looks = relearn(args.trials, cm.WristCamera(0), cm.Planner(), cm.load_pieces())
    if args.dry_run or not looks:
        return 0
    path = args.trials / cm.LOOKS_AGAIN
    path.write_text(yaml.safe_dump({
        'what': 'the looks at the board in the chess trials beside this, judged again from their pictures '
                '(skills/chess/relearn.py): chess_mover.py takes these in place of the readings in their "aim"',
        'date': datetime.date.today().isoformat(),
        'looks': looks}, sort_keys=False))
    print(f'  saved {cm.plain_path(path)}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
