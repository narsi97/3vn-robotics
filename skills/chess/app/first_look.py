#!/usr/bin/env python3
# Copyright 2026 3VN Systems
# SPDX-License-Identifier: Apache-2.0
"""
The setup's last step: the arm comes up to where the wrist camera sees
the whole board, finds it, and goes to the upright rest, moving no piece.

It is a move with no pieces, built from chess_mover's own parts and run
by its own run_move: the same legs out of the rest and up to the look
that every move plans and checks (plan_move's, the leg from the look to
the upright rest being the one a move takes when the board is not
found), the same questions before torque goes on, the same look
(look_at_board) and the same file of where the looks found the board
(datasets/chess/board-seen.yaml). The first look after the board was
measured is the reference later moves are compared with; a later one
says how far the board has moved.

    .venv-host/bin/python -I scripts/chess_app/first_look.py [--fen FEN]

Writes datasets/chess/look-first-<time>/seen.png and look.yaml.
"""

import argparse
import datetime
import math
import pathlib
import sys
import types

import yaml

HERE = pathlib.Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent), str(HERE.parents[2] / 'arm'), str(HERE.parents[2] / 'vision')]
import chess_board as cb  # noqa: E402
import chess_mover as cm  # noqa: E402
import pick_place as pp  # noqa: E402
import so101_bus as bus  # noqa: E402
from so101_bus import PlanError, say  # noqa: E402


def plan_look(arm, board, pieces, position, q0, look):
    """
    The legs of a look on its own, checked as plan_move checks a move's: out of the
    folded rest (turned aside first if it faces the board), up to the look, and from
    the look to the upright rest. Returns a plan run_move takes, with no steps.
    """
    start = {n: q0[n] for n in arm.names}
    parked = cm.at_park(q0)
    turned = None
    if not parked:
        try:
            arm.exit_leg(start, arm.tuck(start), board)
        except PlanError:
            aside = cm.turn_to_leave(arm, board, start, extra=math.radians(10))
            if aside is None:
                raise
            turned = dict(start, shoulder_pan=aside[0])
            arm.turn_aside_leg(start, turned, board)
            say(f'  ok  the fold faces the board: the arm turns itself aside first, still folded, '
                f'{math.degrees(start["shoulder_pan"]):+.0f} -> {math.degrees(aside[0]):+.0f} deg, '
                f'{aside[1]}')
    out_of = turned or start
    tuck = arm.tuck(dict(start, **cm.REST) if parked else out_of)
    park = cm.park_pose(arm, board, start)
    say('\n  checking every leg:')
    if parked:
        here = start
        say('  ok  starting from the upright rest')
    else:
        arm.exit_leg(out_of, tuck, board)
        arm.keep_clear_leg('rest -> tuck (up and back)', out_of, tuck, start[arm.gripper])
        say('  ok  out of the folded rest, beside the board')
        here = tuck
    jaw = start[arm.gripper]
    for name, a, b in (('up to look at the board', here, look),
                       ('from the look to the upright rest', look, park)):
        arm.check_leg(name, a, b, 'transit')
        arm.keep_clear_leg(name, a, b, jaw)
        arm.leg_clearance(name, a, b, jaw, (board.centre, board.up), cm.obstacles(board, pieces, position))
    say('  ok  up to where the wrist camera sees the whole board, and from there to the upright rest')
    return {'move': None, 'steps': [], 'start': start, 'parked': parked, 'turned': turned,
            'tuck': tuck, 'park': park, 'after': position, 'look': look}


def cmd_look(args):
    pieces = cm.load_pieces(args.pieces)
    measured, board_record, board_path = cm.load_board(args.board, pieces, plan=False)
    state = cm.load_seen(board_path)
    board = cm.planning(cm.as_seen(measured, state))
    camera = args.camera or str(board_record.get('camera', '1'))
    position = cb.parse_fen(args.fen) if args.fen else cm.read_position(
        types.SimpleNamespace(fen=None))[0]
    say(f'  board {board_path.name}; the pieces as {cb.to_fen(position)}; camera {camera}')
    port = args.port or bus.find_port()
    arm = cm.ChessArm(port)
    say(f'  arm on {port}')
    bus.say_setup_limits(arm)
    folder = cm.OUT / f'look-first-{cm.stamp()}'
    result = {'what': 'a look at the board from the arm, no piece moved (scripts/chess_app/first_look.py)',
              'board': board_path.name, 'started': datetime.datetime.now().isoformat(timespec='seconds'),
              'outcome': None}
    seen, eye = {}, None
    try:
        q0 = cm.check_start(arm)
        look_q = cm.look_pose(measured, q0)
        if state and any(abs(state['look_q'].get(n, math.inf) - look_q[n]) > 0.01
                         for n in ('shoulder_pan', *cm.LOOK)):
            say('  the look is from another pose than the last ones: it is taken as the first again')
            state = None
            board = cm.planning(measured)
        try:
            plan = plan_look(arm, board, pieces, position, q0, look_q)
        except PlanError as exc:
            raise PlanError(f'{exc}.{cm.fold_advice(arm, q0)}') from exc
        eye = cm.WristCamera(camera)     # opened at its first picture, as the mover's move does

        def look(arm_, plan_):
            nonlocal state
            import cv2  # noqa: PLC0415
            before = cm.as_seen(measured, state)
            new, found, picture, first = cm.look_at_board(arm_, eye, measured, board_path, state, look_q)
            folder.mkdir(parents=True, exist_ok=True)
            cv2.imwrite(str(folder / 'seen.png'), picture)
            cm.SEEN.write_text(yaml.safe_dump(new, sort_keys=False))
            state = new
            now = cm.as_seen(measured, state)
            result.update(first_look=first, how=found['how'], corners=found['corners'],
                          rms_mm=found['rms_mm'], moved_mm=round(cm.furthest_mm(now, before), 1),
                          since_measured_mm=round(cm.furthest_mm(now, measured), 1),
                          picture=cm.plain_path(folder / 'seen.png'))
            if first:
                say(f'  the first look since the board was measured ({found["how"]}): the board is taken '
                    'to be where it was measured; later looks say how far it has moved since')
            else:
                say(f'  the board found again ({found["how"]}, {found["rms_mm"]:.1f} mm rms): '
                    f'{result["moved_mm"]:.1f} mm from the last look, {result["since_measured_mm"]:.1f} mm '
                    'from where it was measured')
            return plan_
        if plan['turned']:
            pp.wait('The arm turns itself aside first, still folded, its jaw low over the table: '
                    'is the table clear beside it on that side?')
        say('\n  Hand on the power switch. ' + (
            'From the upright rest the arm comes up over the board to look.' if plan['parked'] else
            'The arm comes up out of its fold first, then up over the board to look.'))
        cm.run_move(arm, plan, types.SimpleNamespace(step=False), seen, look=look)
        result['outcome'] = 'done'
        say('\n  looked; the arm holds itself at the upright rest. To let it down: Rest')
    except KeyboardInterrupt:
        arm.hold()
        result['outcome'] = 'stopped by the person at the arm'
        say('\n  stopped')
    except Exception as exc:  # noqa: BLE001
        arm.hold()
        result['outcome'] = f'stopped: {exc}'
        say(f'\n  STOPPED: {exc}')
    finally:
        if eye is not None:
            eye.close()
        if 'moving_since' in seen and 'back_at_rest' in seen:
            result['cycle_s'] = round(seen['back_at_rest'] - seen['moving_since'], 1)
        result['ended'] = datetime.datetime.now().isoformat(timespec='seconds')
        folder.mkdir(parents=True, exist_ok=True)
        (folder / 'look.yaml').write_text(yaml.safe_dump(result, sort_keys=False))
        say(f'  saved {cm.plain_path(folder / "look.yaml")}')
        try:
            if result['outcome'] != 'done':
                arm.release()
        finally:
            arm.link.close()
    return 0 if result['outcome'] == 'done' else 1


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    p.add_argument('--board', help='a chess-board-*.yaml (default: the latest)')
    p.add_argument('--pieces', help='the piece sizes (default: datasets/calibration/chess-pieces.yaml)')
    p.add_argument('--port', help='the servo board (default: the only one plugged in)')
    p.add_argument('--camera', help='the wrist camera\'s number (default: the one the board was measured with)')
    p.add_argument('--fen', help='the pieces on the board now (default: the last position saved)')
    args = p.parse_args(argv)
    cm.OUT.mkdir(parents=True, exist_ok=True)
    bus._log = cm.LOG_PATH.open('a', buffering=1)
    say(f'\n===== {cm.stamp()}  chess_app first look')
    try:
        return cmd_look(args)
    except (FileNotFoundError, ValueError, RuntimeError) as exc:
        say(f'  {exc}')
        return 1


if __name__ == '__main__':
    sys.exit(main())
