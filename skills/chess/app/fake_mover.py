#!/usr/bin/env python3
# Copyright 2026 3VN Systems
# SPDX-License-Identifier: Apache-2.0
"""
chess_mover on the fakes, for the app's tests and its demo: no arm, no
camera. The same program and the same questions at its input; under it,
skills/chess/test_chess.py's FakeRig (the simulated servo bus, a clock that
runs while the code waits) and FakeCamera (a board drawn through the
real lens model, wherever the fake arm's joints put the camera).

    fake_mover.py --world DIR [--pace S] -- board --white far ...
    fake_mover.py --world DIR -- first-look ...
    fake_mover.py --world DIR -- reset carry d4-d2 ...      (board_reset.py)
    fake_mover.py --world DIR --lab -- move d7d5 ...

DIR is a pretend datasets/ folder (calibration/, trials/, chess/) inside
the repository, with world.yaml: where the board truly stands, and where
the fake arm was left by the last run (its joints and torque), so one
run starts where the last ended. The hand-held step (board) finds the
arm held over the board, as a hand would hold it; measuring a landing
(look) finds the pieces of its --fen drawn there, each a little off its
square's middle (Standing), and so does a move each piece it has put down.

--lab: a move for the arm drawn in the 3D lab, in step with it (LabRig), in
a folder whose board is measured already (lab_world). One that is stopped,
or cannot be finished, is not made at all: the arm stays where it was, and
the record has no piece moved.
"""

import argparse
import atexit
import builtins
import itertools
import json
import math
import pathlib
import shutil
import sys
import time

import yaml

HERE = pathlib.Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent), str(HERE.parents[2] / 'arm'),
                str(HERE.parents[2] / 'vision')]
import camera_host  # noqa: E402
import chess_board as cb  # noqa: E402
import chess_mover as cm  # noqa: E402
import cv2  # noqa: E402
import fake_arm as fa  # noqa: E402
import jobs  # noqa: E402
import pick_place as pp  # noqa: E402
import so101_bus as sb  # noqa: E402
import test_chess as tc  # noqa: E402

PORT = '/dev/cu.usbmodemFAKE'
#: The pretend world: the board where the user's stands (chess-board-2026-12-21_153951.yaml:
#: its middle 250 mm out from the pan axis and 12 mm to the right, white on the far side), its
#: top 25 mm up; the user's piece sizes (datasets/calibration/chess-pieces.yaml).
WORLD = {'board_at': '250,-12,177,25', 'white': 'far'}
REAL_PIECES = cm.ROOT / 'datasets/calibration/chess-pieces.yaml'
#: The lab's board, and the reach map made for it: the user's own, measured on 2026-12-21. 56 of its squares are
#: in reach, both rows of black's pieces among them.
LAB_BOARD, LAB_REACH = 'chess-board-2026-12-21_213657.yaml', 'chess-reach-2026-12-21_213843.yaml'


class Cleanups:
    """What FakeRig's patches want undone (a TestCase's addCleanup), done at exit."""

    def __init__(self):
        self.todo = []
        atexit.register(self.run)

    def addCleanup(self, fn, *args):  # noqa: N802  (unittest's name)
        self.todo.append((fn, args))

    def run(self):
        while self.todo:
            fn, args = self.todo.pop()
            try:
                fn(*args)
            except Exception:  # noqa: BLE001, S110
                pass


class Standing:
    """Where the pieces of a position stand on the drawn board: all OFF mm from their squares' middles."""
    OFF = {'files': 2.0, 'ranks': -1.5}

    def __init__(self, board, pieces, position):
        self.board, self.pieces, self.men = board, pieces['pieces'], []
        for square, letter in position.items():
            self.put(square, letter)

    def put(self, square, letter):
        off = (self.board.file_axis * self.OFF['files'] + self.board.rank_axis * self.OFF['ranks']) / 1000
        self.men.append((self.board.centre_of(square) + off, self.pieces[cb.NAMES[letter.lower()]],
                         tc.Pawns.COLOUR[letter.islower()]))

    def seen(self):
        return self.men

    def put_down(self, put_down):
        """chess_mover.put_down, its piece drawn on its square from then on."""
        def done(arm, plan, k, p, *args):
            p = put_down(arm, plan, k, p, *args)
            if p['to'] != cb.CAPTURED:
                self.put(p['to'], p['piece'])
            return p
        return done


class PipedRig(tc.FakeRig):
    """FakeRig whose questions are answered at the program's input, as at the Terminal."""

    def reply(self, prompt=''):
        return builtins.input(prompt)


class LabRig(PipedRig):
    """
    PipedRig for the arm drawn in the lab (--lab). No one stands at it, so its questions are answered here, all
    but the go. The go also says how many times as fast as the real arm ('go 2'), and from then on this arm keeps
    in step with the drawn one, which plays the plan by the clock (lab/board.js): a motion to where the plan's
    next leg goes ends when that leg does, and the small pushes in between, which no leg has, take no time.
    """
    ANSWERS = {'confirm': '', 'release': 'keep'}
    LEFT_OUT = 'power switch', 'power plug'         # words for a hand there is none of

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.legs = []                  # still to come: each leg, the pose before it, when it ends (s into the plan)
        self.times = self.began = self.now = None
        self.at = 0.0
        sleep = self.clock.sleep

        def in_step(seconds):
            sleep(seconds)
            if self.now:
                self.until(self.now())
        self.clock.sleep = in_step

    def reply(self, prompt=''):
        kind = jobs.classify(prompt)[0]
        if kind in self.ANSWERS:
            print(f'{prompt.strip()} (answered for you in the lab)')
            return self.ANSWERS[kind]
        answer = super().reply(prompt)
        if kind == 'go' and answer.startswith('go '):
            answer, times = answer.split()
            plan = json.loads((cm.OUT / 'plan.json').read_text())
            ends = itertools.accumulate(leg['s'] + plan['settle_s'] for leg in plan['legs'])
            self.legs = list(zip(plan['legs'], [plan['start'], *(leg['to'] for leg in plan['legs'])], ends))
            self.times, self.began = float(times), time.monotonic()
        return answer

    def words(self, say):
        return lambda text='': None if any(w in text for w in self.LEFT_OUT) else say(text)

    def until(self, s):
        time.sleep(max(0.0, self.began + s / self.times - time.monotonic()))

    def is_next(self, arm, target):
        """Whether a motion to `target` is the plan's next leg."""
        if not self.legs:
            return False
        leg, before, _ = self.legs[0]
        goal, to = {**arm.goal, **target}, leg['to']
        if to[arm.gripper] != before[arm.gripper]:      # onto a piece it is sent to close all the way
            jaw = arm.closed_rad if 'grip' in leg else to[arm.gripper] - arm.jaws.zero
            if abs(goal[arm.gripper] - jaw) > 0.01:
                return False
        return all(abs(goal[n] - to[n]) < 0.07 for n in arm.arm_joints)     # what a joint lacks is sent on with it

    def moving(self, move):
        """ChessArm.move, in step."""
        def moved(arm, target, *args, **kwargs):
            if not self.is_next(arm, target):
                return move(arm, target, *args, **kwargs)
            start, began, end = self.at, self.clock.t, self.legs.pop(0)[2]
            self.now = lambda: min(end, start + self.clock.t - began)
            try:
                reached = move(arm, target, *args, **kwargs)
            finally:
                self.now = None
            self.at = end
            self.until(end)
            return reached
        return moved


def make_world(world, pieces=None):
    """A fresh pretend datasets/ folder: the user's piece sizes, the arm folded at its rest."""
    world = pathlib.Path(world)
    for sub in ('calibration', 'trials', 'chess'):
        (world / sub).mkdir(parents=True, exist_ok=True)
    (world / 'calibration/chess-pieces.yaml').write_text(pieces or REAL_PIECES.read_text())
    state = dict(WORLD, servos={sid: {'pos': float(c), 'torque': 0, 'goal': int(c)}
                                for sid, c in tc.REST_COUNTS.items()})
    (world / 'world.yaml').write_text(yaml.safe_dump(state, sort_keys=False))
    return world


def lab_world(world):
    """
    The lab's own pretend datasets/ folder: its board is measured and mapped already (LAB_BOARD, LAB_REACH), so a
    game can start at once. Those records are written afresh each time; the games, and the arm where its last move
    left it, stay.
    """
    world, records = pathlib.Path(world), REAL_PIECES.parent
    new = not (world / 'world.yaml').exists()
    if new:
        make_world(world)
    mine = world / 'calibration'
    shutil.copyfile(REAL_PIECES, mine / REAL_PIECES.name)
    shutil.copyfile(records / LAB_BOARD, mine / LAB_BOARD)
    reach = yaml.safe_load((records / LAB_REACH).read_text())
    (mine / LAB_REACH).write_text(yaml.safe_dump(dict(reach, board=cm.plain_path(mine / LAB_BOARD)), sort_keys=False))
    (mine / 'chess-board-latest.txt').write_text(LAB_BOARD + '\n')
    (mine / 'chess-reach-latest.txt').write_text(LAB_REACH + '\n')
    if new:
        arm = cm.Planner()
        state = yaml.safe_load((world / 'world.yaml').read_text())
        thick = cb.load_pieces(REAL_PIECES)['board_thickness_mm'] / 1000
        board = cb.Board.from_record(yaml.safe_load((records / LAB_BOARD).read_text())).laid_flat(thick)
        x, y = 1000 * (board.centre[:2] - cm.pan_axis()[:2])
        turn = math.degrees(math.atan2(board.rank_axis[1], board.rank_axis[0]))
        state.update(board_at=f'{x:.2f},{y:.2f},{turn:.3f},{1000 * board.centre[2]:.1f}',
                     drawn=drawn(arm, {int(sid): s['pos'] for sid, s in state['servos'].items()}))
        (world / 'world.yaml').write_text(yaml.safe_dump(state, sort_keys=False))
    return world


def drawn(arm, counts):
    """The pose of servos at `counts` ({id: count}), as the lab draws it (chess_mover.drawn)."""
    return cm.drawn(arm, {n: sb.rad_of(cal, counts[cal['id']]) for n, cal in arm.cal.items()})


def not_made(trials):
    """In the lab, a move that was not finished: its record has no piece moved, or the next one would count with it."""
    for path in trials:
        trial = yaml.safe_load(path.read_text())
        trial.pop('steps', None)
        if trial.get('outcome') == 'stopped by the person at the arm':
            trial['outcome'] = jobs.BACK
        path.write_text(yaml.safe_dump(trial, sort_keys=False))


def use_world(world):
    """chess_mover's and chess_board's folders pointed at the pretend one."""
    world = pathlib.Path(world).resolve()
    cm.OUT = world / 'chess'
    cm.LOG_PATH = cm.OUT / 'session.log'
    cm.SEEN = cm.OUT / 'board-seen.yaml'
    cm.POSITION = cm.OUT / 'position.txt'
    cm.TRIALS = world / 'trials'
    cb.RECORDS = world / 'calibration'
    cb.BOARD_LATEST = cb.RECORDS / 'chess-board-latest.txt'
    cb.PIECES = cb.RECORDS / 'chess-pieces.yaml'


def set_joints(rig, q):
    for n, v in q.items():
        if n in rig.arm.cal:
            rig.fake.servos[rig.arm.cal[n]['id']].pos = float(sb.count_of(rig.arm.cal[n], v))


def run(world, argv, pace=0.0, lab=False):
    world = pathlib.Path(world).resolve()
    state = yaml.safe_load((world / 'world.yaml').read_text())
    use_world(world)
    cleanups = Cleanups()
    say = {m: m.say for m in (cm, pp, sb)}
    positions = {int(sid): s['pos'] for sid, s in state['servos'].items()}
    rig = (LabRig if lab else PipedRig)(cleanups, positions=positions)
    for module, real in say.items():          # FakeRig keeps quiet; the page wants every word
        module.say = rig.words(real) if lab else real
    for sid, s in state['servos'].items():
        servo = rig.fake.servos[int(sid)]
        servo.word(fa.REG_GOAL, int(s.get('goal', s['pos'])))
        servo.table[fa.REG_TORQUE] = int(s.get('torque', 0))
    truth = cm.board_at(state['board_at'])
    pieces = cb.load_pieces(cb.PIECES)
    pawn = cm.grip_pieces(pieces)['pieces']['pawn']
    held = rig.arm.jaws.angle_for(pawn['grip_width_mm'] / 1000, cm.grip_offset(pawn, True)[2])
    fa.STOPS[6] = (int(round(sb.count_of(rig.arm.cal['gripper'], held))), None)   # a piece between the jaws

    standing = Standing(truth, pieces, cb.parse_fen(argv[argv.index('--fen') + 1]) if argv[:1] == ['look'] else {})
    cm.put_down = standing.put_down(cm.put_down)

    def camera(*_args, **_kwargs):
        return tc.FakeCamera(rig, truth, pawns=standing)
    cm.open_look_camera = camera
    camera_host.open_camera = camera
    sb.find_port = lambda: PORT
    for name in ('imshow', 'destroyAllWindows', 'destroyWindow', 'namedWindow', 'setMouseCallback'):
        setattr(cv2, name, lambda *a, **k: None)
    cv2.waitKey = lambda *a, **k: -1
    if pace > 0:
        move = cm.ChessArm.move

        def paced(self, *a, **k):
            time.sleep(pace)                          # real time, so the page can follow it
            return move(self, *a, **k)
        cm.ChessArm.move = paced
    if lab:
        cm.ChessArm.move = rig.moving(cm.ChessArm.move)
    trials = set(cm.TRIALS.glob('*.yaml'))
    code = None
    command = argv[0] if argv else ''
    if command == 'board':
        torque_on = any(s.table[fa.REG_TORQUE] for s in rig.fake.servos.values())
        if not torque_on:
            # The hand holds the limp arm up over the board, the camera looking down at it.
            set_joints(rig, cm.look_pose(truth, rig.arm.positions()))
    try:
        if command == 'first-look':
            import first_look  # noqa: PLC0415
            code = first_look.main(argv[1:])
        elif command == 'reset':
            import board_reset  # noqa: PLC0415
            code = board_reset.main(argv[1:])
        else:
            code = cm.main(argv)
    finally:
        if command == 'board' and not any(s.table[fa.REG_TORQUE] for s in rig.fake.servos.values()):
            # The hand folds the limp arm back down to its rest, turned aside, as after a real one.
            for sid, count in tc.REST_COUNTS.items():
                rig.fake.servos[sid].pos = float(count)
        state['servos'] = {sid: {'pos': round(s.pos, 2), 'torque': int(s.table[fa.REG_TORQUE]),
                                 'goal': int(s.word(fa.REG_GOAL))}
                           for sid, s in rig.fake.servos.items()}
        if lab and code != 0:
            not_made(set(cm.TRIALS.glob('*.yaml')) - trials)
        else:
            if lab:
                state['drawn'] = drawn(rig.arm, {sid: s.pos for sid, s in rig.fake.servos.items()})
            (world / 'world.yaml').write_text(yaml.safe_dump(state, sort_keys=False))
    if lab and code == 0 and rig.legs:      # a leg no motion was found for: the run still ends with the drawn arm
        rig.until(rig.legs[-1][2])
    return code


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    rest = []
    if '--' in argv:
        i = argv.index('--')
        argv, rest = argv[:i], argv[i + 1:]
    p = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    p.add_argument('--world', required=True)
    p.add_argument('--pace', type=float, default=0.0, help='real seconds before each move of the arm')
    p.add_argument('--new', action='store_true', help='make the world afresh first')
    p.add_argument('--lab', action='store_true', help='for the arm drawn in the lab: in step with it, and only the '
                                                      'go is asked')
    args = p.parse_args(argv)
    world = pathlib.Path(args.world)
    if args.new and world.exists():
        shutil.rmtree(world)
    if not (world / 'world.yaml').exists():
        (lab_world if args.lab else make_world)(world)
    if not rest:
        return 0
    return run(world, rest, args.pace, args.lab)


if __name__ == '__main__':
    sys.exit(main())
