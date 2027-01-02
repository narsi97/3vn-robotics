#!/usr/bin/env python3
# Copyright 2026 3VN Systems
# SPDX-License-Identifier: Apache-2.0
"""
Reset the board: after a game the arm puts the pieces back where they
start, the ones still on the board and the ones taken, which stand on the
table beside it. It works out first what it can do and what it leaves to
you, and then makes one carry at a time with chess_mover's own move: the
same checks of every leg, the same looks, questions and Stop.

    board_reset.py plan --fen FEN [--goal FEN] [--beside JSON]      offline: nothing moves
    board_reset.py carry FROM-TO [--or FROM-TO,...] --fen FEN ...   one carry, on the arm

The chess app (app/server.py) runs both. `plan` writes OUT/reset-plan.json.

Which piece goes where
----------------------
Pieces of a kind are the same to it: a pawn on d4 may become the one on
any square of its row. Each piece not at home needs one carry, and one on
a square that another needs steps aside onto a free square first. A piece
at home stays there.

In which order
--------------
The jaws go down round a piece and open again beside its neighbours, so a
full row leaves them no room. Fewer neighbours are never in the way more:
so the order is found backwards (`last_first`), from the whole board. A
square that can be put down on with all the others standing may come last;
taken off, it makes room for the next. Where none can, one piece is left
to you, the one whose place frees the most.
Every carry is then planned in full from the position it will meet, and
one that is refused waits until the others have made room. If none does, it
helps (`help`): a piece not at home that stands in the way steps aside
first, or the piece itself goes by way of a free square, where the arm takes
hold of it anew, leaning as its place needs it to.

Too close together
------------------
Two tall pieces side by side can leave the jaws no way down round either,
whatever else is taken away first (2026-12-31: the king on g1 and the rook
on f1). Nothing the arm does undoes that, and the pieces round them stay
blocked too. Those few are named first (`knots`), for you to put on their
squares before the arm starts.

Beside the board
----------------
What the arm took, it put down itself: its trials say where
(`put_off_mm`), and the spot is carried along with the board when that was
seen to move. What you took stands nobody knows where, so the plan names a
free spot within reach for each, and only the ones you say stand there
are picked up. The jaw then stops over each, and asks you whether it is right.
"""

import argparse
import datetime
import json
import math
import pathlib
import re
import sys
import time
import types

import numpy as np
import yaml

HERE = pathlib.Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parents[1] / 'arm'), str(HERE.parents[1] / 'vision')]
import chess_board as cb  # noqa: E402
import chess_mover as cm  # noqa: E402
import pick_place as pp  # noqa: E402
import so101_bus as bus  # noqa: E402
from so101_bus import PlanError, say  # noqa: E402

kin = cm.kin

#: How a reset's trials are named: no moves of a game, so nothing that counts or learns from those reads them.
RECORDS = 'reset'
PLAN = 'reset-plan.json'
#: The lift a grip is first asked about with; a carry's own comes out of the plan.
RISE = 0.035
#: Spots for the pieces you took: so far from the board's wooden edge, on the sides of the a and the h file,
#: level with every other row, then a second line further out.
SPOT_OUT = cm.CAPTURE_OUT
SPOT_LINES = (0.0, 0.05)
#: A piece the arm took is where it put it unless the board has since been seen to move more than this (m): then it
#: may be the arm that was moved, or the board alone, and the piece is yours to say.
SPOT_MOVED_MAX = 0.005
#: Squares a piece may step aside onto: no piece starts there.
ASIDE_RANKS = '3456'
#: The most pieces you are asked to move before the arm starts.
KNOTS_MAX = 6
#: How many carries `help` may plan in full, in all: each takes 2 to 5 s, and a place may be past all help.
HELP_TRIES = 30
UNKNOWN = 'no such piece is known to stand on the board or on a spot beside it'
STANDS_THERE = 'stands there, and the arm cannot take it away'
#: What the arm needs for a carry, s, beyond its own motion (planning, the looks' programs starting): measured on the
#: games of 2026-12-31, 82 s from one start to the end against 62 s of motion, without the waits for an answer.
CARRY_S = 82


def goal_of(fen=None):
    """{square: letter} of the position a game starts from."""
    return cb.parse_fen(fen or cb.START)


def counted(letters):
    out = {}
    for letter in letters:
        out[letter] = out.get(letter, 0) + 1
    return out


def missing(position, goal, beside=()):
    """
    The pieces of `goal` that stand neither on the board nor among `beside` (letters), and those on the board
    that `goal` has no use for (a promoted pawn's second queen): ([letters], [letters]).
    """
    have, want = counted([*position.values(), *beside]), counted(goal.values())
    return ([letter for letter in want for _ in range(want[letter] - have.get(letter, 0))],
            [letter for letter in have for _ in range(have[letter] - want.get(letter, 0))])


# ------------------------------------------------------------------ beside the board

def name_spots(beside, thickness):
    """`beside` ([{'spot', 'file', 'rank', 'by'}]) known to the board as squares are (cb.SPOTS), and no others."""
    cb.SPOTS.clear()
    for s in beside:
        cb.SPOTS[s['spot']] = (float(s['file']), float(s['rank']), -thickness, s.get('by', 'you'))


def put_by_arm(trials, position, goal, measured):
    """
    The captured pieces that the arm put beside the board in the game that ended in `position`, from its
    trials: [{'spot', 'letter', 'file', 'rank', 'by': 'arm'}], where they are to the board; at most as many
    of a kind as the board lacks. As chess_mover.put_off_before reads them: back from the newest, until a
    position with fewer pieces than a later one, which is of the game before. Left out: a piece the record does
    not say was let go there, and one put down when the board lay elsewhere than now (SPOT_MOVED_MAX). `measured`:
    the board as it was measured, and where the last look found it (chess_mover.load_seen), or None.
    """
    board, state = measured
    now = cm.as_seen(board, state)
    lacks, _ = missing(position, goal)
    count, out = len(position), []
    for path in sorted(pathlib.Path(trials).glob('chess-*.yaml'), reverse=True):
        try:
            trial = yaml.safe_load(path.read_text()) or {}
            stood = cb.parse_fen(trial['position_before'])
        except (OSError, KeyError, TypeError, AttributeError, ValueError, yaml.YAMLError):
            continue
        if len(stood) < count:
            break
        count = len(stood)
        for step in trial.get('steps') or []:
            letter = stood.get(step.get('from'))
            if step.get('to') != 'off the board' or not step.get('put_off_mm') or letter not in lacks:
                continue
            lacks.remove(letter)            # that piece it is, whether or not its place is still known
            seen = (trial.get('board_seen') or {}).get('state')
            then = cm.as_seen(board, seen if seen and seen.get('measured') == trial.get('board') else None)
            if not step.get('placed') or cm.furthest_mm(then, now) > SPOT_MOVED_MAX * 1000:
                continue
            f, r, _ = cm.planning(then).local(np.array(step['put_off_mm'], float) / 1000)
            out.append({'letter': letter, 'file': round(f, 3), 'rank': round(r, 3), 'by': 'arm'})
    return [dict(s, spot=f'spot {n + 1}') for n, s in enumerate(reversed(out))]


def free_places(beside, square=cb.SQUARE):
    """Where a piece you took may be set down: (file, rank), nearest the board first, clear of `beside`."""
    out = 0.5 + (cm.BORDER + SPOT_OUT) / square
    for line in SPOT_LINES:
        for rank in (7, 5, 3, 1):
            for file in (-out - line / square, 7 + out + line / square):
                if all(math.hypot(file - s['file'], rank - s['rank']) * square >= cm.CAPTURE_APART for s in beside):
                    yield round(file, 3), rank


def spot_words(spot):
    """Where a spot is, for whoever sets a piece there with a ruler: from the wooden edge, level with a row."""
    edge = 0.5 + cm.BORDER / cb.SQUARE
    side = 'a' if spot['file'] < 0 else 'h'
    out = (-spot['file'] if side == 'a' else spot['file'] - 7) - edge
    return (f'{out * cb.SQUARE * 1000:.0f} mm from the board\'s edge, on the {side} side, '
            f'level with row {round(spot["rank"] + 1, 1):g}')


# ------------------------------------------------------------------ the plan

def last_first(targets, standing, can_put):
    """
    The order to put the pieces of `targets` ({square: letter}) down in, those of `standing` there
    throughout: ([square], first to last, {square: why it is left out}). Found backwards (see the top);
    `can_put(square, letter, others)` says None, or why not.
    """
    left, order, out = dict(targets), [], {}
    while left:
        def others(square, without=None):
            return {**standing, **{s: v for s, v in left.items() if s not in (square, without)}}
        why = {}
        for square, letter in left.items():
            why[square] = can_put(square, letter, others(square))
            if why[square] is None:
                break
        else:
            # The one that frees the most of the others; else the first.
            def frees(gone):
                return sum(can_put(s, v, others(s, gone)) is None for s, v in left.items() if s != gone)
            gone = max(left, key=frees)
            out[gone] = why[gone]
            del left[gone]
            continue
        order.append(square)
        del left[square]
    return order[::-1], out


class Planner(cm.Planner):
    """
    chess_mover's, which solves each grip once: what stands beside a square says nothing of the arm's poses over it,
    and a reset asks for the same ones again and again.
    """

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.solved = {}

    def plan_grips(self, target, directions, offset, rise, seed=None, tilts=cm.GRIP_TILTS):
        key = (*np.round(np.concatenate([np.ravel(target), np.ravel(offset), directions, [rise]]), 9), tuple(tilts),
               None if seed is None else tuple(sorted((n, float(v)) for n, v in seed.items())))
        if key not in self.solved:
            self.solved[key] = super().plan_grips(target, directions, offset, rise, seed, tilts)
        self.use_grip(offset)
        found, last = self.solved[key]
        return {i: [dict(g, pinch=dict(g['pinch']), hover=dict(g['hover'])) for g in grips]
                for i, grips in found.items()}, last


class Reset:
    """
    The carries that bring `position` (squares and spots: letters) to `goal`, each planned in full. `say_so`
    hears each as it is found; `measured`: the board as it was measured, which the arm's wait over it goes by.
    """

    def __init__(self, arm, board, pieces, position, goal, say_so=lambda text: None, measured=None):
        self.arm, self.board, self.pieces, self.goal, self.say_so = arm, board, pieces, goal, say_so
        self.now = dict(position)
        self.asked, self.tried, self.poses, self.helped = {}, {}, {}, 0
        here = {n: 0.0 for n in arm.names}
        here.update(cm.look_pose(measured or board, dict(here, gripper=cm.WAIT_JAW)))
        self.way = {'tuck': arm.tuck(dict(here, **cm.REST)), 'park': here, 'wait': here, 'start': here}

    # -- a grip on its own: the arm's poses solved once a square, its neighbours looked at each time
    def alone(self, square, letter, held):
        """The grips for `letter` on `square` with no other piece near (plan_grip_at's options), or why none."""
        kind = square, letter.lower(), held
        if kind not in self.poses:
            (point, up), side = cm.ground(self.board, self.pieces, square)
            rise = RISE - self.board.local(self.board.centre_of(square))[2]
            try:
                self.poses[kind] = cm.plan_grip_at(
                    self.arm, self.board, self.board.centre_of(square), up, cb.piece_sizes(self.pieces, letter), side,
                    rise, held=held, table=(point, up), every=True)['options']
            except kin.Unreachable as exc:
                self.poses[kind] = str(exc)
        return self.poses[kind]

    def grip(self, square, letter, others, held):
        """None if the jaws have room to put `letter` down on `square` (`held`), or to pick it up; else why not."""
        near = cb.neighbours(others, square)
        key = (square, letter.lower(), held, tuple(sorted((s, v.lower()) for s, v in near.items())))
        if key in self.asked:
            return self.asked[key]
        grips = self.alone(square, letter, held)
        if isinstance(grips, str):
            why = grips
        else:
            plane, side = cm.ground(self.board, self.pieces, square)
            standing = cm.obstacles(self.board, self.pieces, near, square) + side
            tight = [self.arm.too_close(self.arm.clearance(g['pinch'], g['jaw'], plane, standing)) for g in grips]
            why = None
            if all(tight):
                gap, what = max(tight)
                why = f'the gripper {gap * 1000:+.0f} mm from {what}'
                # One grip a line was kept, the best with nothing near: here another may do, leaning otherwise, and
                # jaws that pick may go down nearer the piece than midway (chess_mover.grips_at, settled).
                why = self.squeezed(square, letter, standing, plane, held)
        self.asked[key] = why
        return why

    def squeezed(self, square, letter, standing, plane, held):
        """None if `letter` can be picked up (`held`: put down) on `square`, chess_mover trying all it has; else why not."""
        rise = RISE - self.board.local(self.board.centre_of(square))[2]
        try:
            cm.plan_grip_at(self.arm, self.board, self.board.centre_of(square), plane[1],
                            cb.piece_sizes(self.pieces, letter), standing, rise, held=held, table=plane)
        except kin.Unreachable as exc:
            return str(exc)
        return None

    def can_put(self, square, letter, others):
        return self.grip(square, letter, others, held=True)

    def can_pick(self, square):
        return self.grip(square, self.now[square], {s: v for s, v in self.now.items() if s != square}, held=False)

    # -- a whole carry, as chess_mover plans it
    def carry(self, a, b):
        """None if the arm can carry what stands on `a` to `b` as the pieces stand now, else why not."""
        key = (a, b, cb.to_fen(self.now), tuple(s for s in self.now if s in cb.SPOTS))
        if key not in self.tried:
            letter = self.now[a]
            why = self.can_pick(a) or self.can_put(b, letter, {s: v for s, v in self.now.items() if s != a})
            if why is None:
                moves, after = cb.Carry(a, b).steps(self.now)
                was = [(m, m.say) for m in (cm, pp, bus)]
                for m, _ in was:
                    m.say = lambda *_: None
                try:
                    cm.steps_and_back(self.arm, self.board, self.pieces, self.now, moves, after, None, self.way,
                                      self.way['park'])
                except (PlanError, kin.Unreachable) as exc:
                    why = str(exc)
                finally:
                    for m, said in was:
                        m.say = said
            self.tried[key] = why
        return self.tried[key]

    def do(self, a, b, aside=False, quiet=False):
        letter = self.now.pop(a)
        self.now[b] = letter
        self.carries.append({'from': a, 'to': b, 'letter': letter, 'aside': aside})
        if not quiet:
            self.tell(self.carries[-1])

    def tell(self, carry):
        self.say_so(f'  {self.carries.index(carry) + 1}. the {cb.NAMES[carry["letter"].lower()]} from {carry["from"]} '
                    f'to {carry["to"]}' + (', for now' if carry['aside'] else ''))

    def home(self, square):
        return self.goal.get(square) is not None and self.now.get(square) == self.goal[square]

    def loose(self, letter=None):
        """Where pieces not at home stand: on other pieces' squares first, then on the board, then beside it."""
        out = [s for s, v in self.now.items() if not self.home(s) and letter in (None, v)]
        return sorted(out, key=lambda s: (s in cb.SPOTS, s not in self.goal, s))

    def bring(self, square):
        """A piece for the free `square`, if one can be carried there now: whether it was."""
        for a in self.loose(self.goal[square]):
            why = self.carry(a, square)
            if why is None:
                self.do(a, square)
                return True
            self.why[square] = f'{self.what(a)}: {why}'
        return False

    def step_aside(self, square, whose=None, tries=6, quiet=False):
        """What stands on `square` put on a free square, for `whose` (default: its own). Whether it was."""
        free, whose = self.free(), whose or square
        f0, r0 = cb.parse_square(square)

        def rank(s):
            f, r = cb.parse_square(s)
            return len(cb.neighbours(self.now, s, 1)), math.hypot(f - f0, r - r0)
        for b in sorted(free, key=rank)[:tries]:
            why = self.carry(square, b)
            if why is None:
                self.do(square, b, aside=True, quiet=quiet)
                return True
            self.why[whose] = f'{self.what(square)} cannot make room: {why}'
        return False

    def clear(self, squares):
        """What stands on `squares` and is not at home there steps aside; where it cannot, a piece beside it first."""
        squares, moved = list(squares), set()
        while True:
            squares = [s for s in squares if s in self.now and not self.home(s) and not self.step_aside(s)]
            beside = [n for s in squares for n in cb.neighbours(self.now, s, 1) if n not in cb.SPOTS
                      and n not in squares and n not in moved and not self.home(n)]
            if not any(self.step_aside(n) for n in beside if not moved.add(n)):
                return

    def knots(self):
        """
        What you have to move before the arm can go on: [{'from', 'to', 'letter'}], made in `now`. Every piece
        not at home that can be picked up is thought away, again and again; of those that are left the one that
        frees the most, standing on its square, is yours, until none is left.
        """
        out = []
        while len(out) < KNOTS_MAX:
            board = {s: v for s, v in self.now.items() if s not in cb.SPOTS}

            def stuck(here):
                here, free = dict(here), True
                while free:
                    free = [s for s in here if not self.home(s)
                            and self.grip(s, here[s], {o: v for o, v in here.items() if o != s}, held=False) is None]
                    for s in free:
                        del here[s]
                return [s for s in here if not self.home(s)]
            left = stuck(board)
            if not left:
                break

            ways = []
            for at in left:
                homes = [s for s, v in self.goal.items() if v == self.now[at] and s not in self.now]
                for to in homes or self.stops(at)[:1]:
                    rest = {**{s: v for s, v in board.items() if s != at}, to: self.now[at]}
                    ways.append((len(stuck(rest)), at, to))
            if not ways:
                break
            _, first, to = min(ways)
            letter = self.now.pop(first)
            self.now[to] = letter
            out.append({'from': first, 'to': to, 'letter': letter})
            self.say_so(f'  yours, before the arm starts: the {cb.NAMES[letter.lower()]} from {first} to {to}')
        return out

    def help(self, square):
        """
        A piece brought to `square` in two carries where one alone is refused: what stands in the way goes
        aside first, or the piece goes by way of a free square. Whether it was; if not, nothing has changed.
        """
        if square in self.now:
            return self.step_aside(square)
        for a in self.loose(self.goal[square])[:3]:
            near = {**cb.neighbours(self.now, square, 1), **(cb.neighbours(self.now, a, 1) if a in self.now else {})}
            in_way = [s for s in near if s not in cb.SPOTS and s != a and not self.home(s)]
            for first, to in [(s, None) for s in in_way] + [(a, b) for b in self.stops(square)]:
                if self.helped >= HELP_TRIES:
                    return False
                was, made, why = dict(self.now), len(self.carries), self.why.get(square)
                self.helped += 1
                if to is None:
                    there = self.step_aside(first, square, tries=2, quiet=True)
                elif self.carry(a, to) is None:
                    there = self.do(a, to, aside=True, quiet=True) or True
                else:
                    there = False
                if there and self.carry(to or a, square) is None:
                    for carry in self.carries[made:]:
                        self.tell(carry)
                    self.do(to or a, square)
                    return True
                self.now = was
                del self.carries[made:]
                if why:
                    self.why[square] = why
        return False

    def free(self):
        """The free squares no piece starts on."""
        return [f + r for r in ASIDE_RANKS for f in cb.FILES if f + r not in self.now and f + r not in self.goal]

    def stops(self, square):
        """Free squares on the way to `square`: near it, and with no piece beside them."""
        f0, r0 = cb.parse_square(square)
        open_ones = [s for s in self.free() if not cb.neighbours(self.now, s, 1)] or self.free()
        return sorted(open_ones, key=lambda s: math.hypot(cb.parse_square(s)[0] - f0, cb.parse_square(s)[1] - r0))[:2]

    def what(self, at):
        return f'the {"white" if self.now[at].isupper() else "black"} {cb.NAMES[self.now[at].lower()]} from {at}'

    def plan(self, clear=()):
        """
        `clear`: squares whose pieces step aside before all else, while there is room round them. Returns
        {'carries': [{'from', 'to', 'letter', 'aside'}], 'left': [{'square', 'letter', 'why'}] (each place in
        the starting position that is yours to fill), 'loose': [{'at', 'letter'}] (the pieces to do it with,
        or to take off the board)}.
        """
        self.carries, self.why = [], {}
        standing = {s: v for s, v in self.goal.items() if self.home(s)}
        have = counted([self.now[s] for s in self.loose()])
        targets, left = {}, {}
        for square, letter in sorted(self.goal.items(), key=lambda t: self.hard(t[0])):
            if square in standing:
                continue
            alone = self.can_put(square, letter, {})
            if alone is not None:
                left[square] = f'out of the arm\'s reach ({alone})'
            elif have.get(letter, 0) < 1:
                left[square] = UNKNOWN
            else:
                targets[square] = letter
        order, crowded = last_first(targets, standing, self.can_put)
        again = list(crowded)
        todo = list(order)
        self.clear(clear)
        while todo:
            if any(self._one(todo, square) for square in list(todo)):
                continue
            # Nothing goes any more as the pieces stand: the first is helped, or left for later, or for you.
            if self.help(todo[0]):
                continue            # it is home, or its place is free now
            again.append(todo.pop(0))
        # Now that the rest stands, those again, for as long as one goes.
        progress = True
        while progress:
            progress = False
            for square in list(again):
                if self.home(square) or (square not in self.now and self.bring(square)) or self.help(square):
                    progress = True
                    if self.home(square):
                        again.remove(square)
        for square in again:
            left[square] = self.reason(square, crowded)
        loose = [{'at': s, 'letter': self.now[s]} for s in self.loose()]
        return {'carries': self.carries, 'loose': loose,
                'left': [{'square': s, 'letter': self.goal[s], 'why': left[s]}
                         for s in self.goal if s in left and not self.home(s)]}

    def _one(self, todo, square):
        """A carry for `square`, one of `todo`, if its turn has come: whether there was one."""
        f, r = cb.parse_square(square)
        if self.home(square):                    # helped there
            todo.remove(square)
            return True
        for before in todo[:todo.index(square)]:
            bf, br = cb.parse_square(before)
            if max(abs(bf - f), abs(br - r)) <= 2:
                return False                     # one near it that has to be there first
        if square in self.now:
            return self.step_aside(square)
        if self.bring(square):
            todo.remove(square)
            return True
        return False

    @staticmethod
    def hard(square):
        """For trying the squares in turn: the rows in the middle last, the edge near h and a last in a row."""
        f, r = cb.parse_square(square)
        return -abs(r - 3.5), -abs(f - 3.5)

    def reason(self, square, crowded):
        if not any(self.now[s] == self.goal[square] for s in self.loose()):
            return UNKNOWN
        if square in self.now:
            return f'{self.what(square)} {STANDS_THERE}'
        why = self.why.get(square) or crowded.get(square) or 'no way to it'
        return why


def short(why):
    """A planner's refusal as one plain reason, for the page; the whole of it stays in the plan."""
    for words, plain in ((r'out of the arm\'s reach', 'it is out of the arm\'s reach'),
                         (r'no such piece', 'the arm does not know where such a piece stands'),
                         (r'stands there', 'another piece stands there that the arm cannot take away'),
                         (r'missed|slipped|lost the', 'the arm could not get hold of it'),
                         (r'no solution found', 'the arm cannot lift it there'),
                         (r'mm from the', 'no room for the jaws beside the other pieces'),
                         (r'camera mount', 'the camera on the wrist would touch the arm'),
                         (r'off upright', 'the jaws would have to lean over too far')):
        if re.search(words, why):
            return plain
    return 'the arm found no safe way'


def suggest(reset, letters, beside, spots_from):
    """
    A spot beside the board for each of `letters` (pieces you took) that the arm can pick up there, in
    turn: [{'spot', 'letter', 'file', 'rank', 'by': 'you'}]. Those with none are left out.
    """
    out, places = [], list(free_places(beside))
    for letter in letters:
        for file, rank in places:
            spot = {'spot': f'spot {spots_from + len(out)}', 'letter': letter, 'file': file, 'rank': rank, 'by': 'you'}
            name_spots([*beside, *out, spot], reset.pieces.get('board_thickness_mm', 0) / 1000)
            reset.now = {**{s: v for s, v in reset.now.items() if s not in cb.SPOTS},
                         **{s['spot']: s['letter'] for s in [*beside, *out, spot]}}
            for known in (reset.asked, reset.poses):              # of the place tried before, by the same name
                for key in [k for k in known if k[0] == spot['spot']]:
                    del known[key]
            if reset.can_pick(spot['spot']) is None:
                out.append(spot)
                places.remove((file, rank))
                break
    name_spots([*beside, *out], reset.pieces.get('board_thickness_mm', 0) / 1000)
    return out


def work_out(arm, board, pieces, position, goal, beside, offer=True, say_so=say, measured=None):
    """
    The whole plan, as `plan` writes it: Reset.plan's, 'beside' the pieces beside the board it counts on, with
    the spots offered for the ones you took (`offer`), and 'yours' the letters no spot was found for, or whose
    spot would be of no use: those go straight to their squares, by hand.
    """
    thickness = pieces.get('board_thickness_mm', 0) / 1000
    name_spots(beside, thickness)
    lacks, extra = missing(position, goal, [s['letter'] for s in beside])
    reset = Reset(arm, board, pieces, whole(position, beside), goal, measured=measured)
    offered = []
    if offer and lacks:
        numbers = [int(s['spot'].split()[-1]) for s in beside]
        offered = suggest(reset, lacks, beside, max(numbers, default=0) + 1)
    run = Reset(arm, board, pieces, whole(position, [*beside, *offered]), goal, say_so, measured)
    run.asked, run.poses = reset.asked, reset.poses
    first = run.knots()
    plan = best(run, say_so)
    used = {c['from'] for c in plan['carries']}
    useless = [s['spot'] for s in offered if s['spot'] not in used]
    if useless:
        # You would set them down for nothing: they go straight to their squares. The carries stay as they are,
        # with a few pieces less to keep clear of.
        say_so(f'  {len(useless)} of the pieces you took are better put back by hand')
        plan['loose'] = [p for p in plan['loose'] if p['at'] not in useless]
    everything = [*beside, *(s for s in offered if s['spot'] not in useless)]
    name_spots(everything, thickness)
    for entry in plan['left']:
        entry['short'] = short(entry['why'])
    at_home = sum(position.get(s) == v for s, v in goal.items())
    return dict(plan, first=first, beside=everything, extra=extra,
                yours=missing(position, goal, [s['letter'] for s in everything])[0],
                at_home=at_home, by_arm=sum(not c['aside'] for c in plan['carries']), pieces=len(goal),
                seconds=CARRY_S * len(plan['carries']))


def best(run, say_so):
    """
    Reset.plan; and where a piece was left on another's square, as by its turn there was no room round it any more,
    once more with such pieces out of the way first: the plan that leaves you fewer places to fill.
    """
    start = dict(run.now)
    plan = run.plan()
    clear = [e['square'] for e in plan['left'] if STANDS_THERE in e['why']]
    if not clear:
        return plan
    say_so(f'  once more, with {" and ".join(clear)} cleared first')
    other = Reset(run.arm, run.board, run.pieces, start, run.goal, say_so)
    other.way, other.asked, other.poses, other.tried = run.way, run.asked, run.poses, run.tried
    second = other.plan(clear)
    return second if len(second['left']) < len(plan['left']) else plan


def whole(position, beside):
    """A position with the pieces beside the board in it, by their spots."""
    return {**position, **{s['spot']: s['letter'] for s in beside}}


# ------------------------------------------------------------------ the commands

def cmd_plan(args):
    pieces = cm.load_pieces(args.pieces)
    measured, _, board_path = cm.load_board(args.board, pieces, plan=False)
    state = cm.load_seen(board_path)
    position, goal = cb.parse_fen(args.fen), goal_of(args.goal)
    began = time.monotonic()
    beside = args.beside
    if beside is None:
        beside = put_by_arm(cm.TRIALS, position, goal, (measured, state))
    say(f'  working out how the arm puts the pieces back, from {cb.to_fen(position)}')
    say(f'  {len(beside)} pieces known to stand beside the board')
    plan = work_out(Planner(), cm.planning(cm.as_seen(measured, state)), pieces, position, goal, beside,
                    offer=args.offer, measured=measured)
    for spot in plan['beside']:
        spot['words'] = spot_words(spot)
    plan.update(position=cb.to_fen(position), goal=cb.to_fen(goal), board=board_path.name,
                at=datetime.datetime.now().isoformat(timespec='seconds'), took_s=round(time.monotonic() - began, 1))
    cm.OUT.mkdir(parents=True, exist_ok=True)
    part = (cm.OUT / PLAN).with_suffix('.part')
    part.write_text(json.dumps(plan, indent=1))
    part.replace(cm.OUT / PLAN)
    say(f'\n  {plan["pieces"]} pieces: {plan["at_home"]} stand where they start, the arm brings {plan["by_arm"]} '
        f'in {len(plan["carries"])} carries (about {plan["seconds"] / 60:.0f} min), {len(plan["left"])} are yours')
    for c in plan['first']:
        say(f'  first, by hand: the {words(c["letter"])} from {c["from"]} to {c["to"]}')
    for spot in plan['beside']:
        if spot['by'] == 'you':
            say(f'  set the {words(spot["letter"])} on {spot["spot"]}: {spot_words(spot)}')
    for entry in plan['left']:
        say(f'  yours: the {words(entry["letter"])} on {entry["square"]}: {entry["short"]}')
    say(f'  worked out in {plan["took_s"]:.0f} s; nothing moved')
    return 0


def words(letter):
    return f'{"white" if letter.isupper() else "black"} {cb.NAMES[letter.lower()]}'


def cmd_carry(args):
    """One carry, by chess_mover's own move: what it asks, checks, looks at and writes down is a move's."""
    pieces = cm.load_pieces(args.pieces)
    name_spots(args.beside or [], pieces.get('board_thickness_mm', 0) / 1000)
    position = whole(cb.parse_fen(args.fen), args.beside or [])
    first, *others = (cb.Carry(*c.split('-', 1)) for c in (args.carry, *args.instead))
    first.steps(position)
    args.move, args.instead = first, others
    args.position, args.records, args.done = position, RECORDS, ()
    args.also = {'what': f'a carry of a board reset by the SO-101, no move of a game (skills/chess/board_reset.py '
                         f'carry {first})', 'reset': True, 'move': str(first), 'beside': args.beside or []}
    return cm.cmd_move(args)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    sub = p.add_subparsers(dest='command', required=True)
    for name, helptext in (('plan', 'what the arm can put back, and what is yours (offline)'),
                           ('carry', 'one piece carried, on the arm')):
        s = sub.add_parser(name, help=helptext)
        s.add_argument('--board', help='a chess-board-*.yaml (default: the latest)')
        s.add_argument('--pieces', help='the piece sizes (default: the ones measured)')
        s.add_argument('--fen', required=True, help='the pieces on the board now')
        s.add_argument('--beside', type=json.loads,
                       help='the pieces beside the board, as JSON: [{"spot", "letter", "file", "rank", "by"}] '
                            '(default, planning: those the arm put there, from its trials)')
    plan, carry = sub.choices['plan'], sub.choices['carry']
    plan.add_argument('--goal', help='the position to come to (default: the start of a game)')
    plan.add_argument('--offer', action=argparse.BooleanOptionalAction, default=True,
                      help='spots for the pieces you took (default on)')
    carry.add_argument('carry', help='e.g. d4-d2, or "spot 3-d1"')
    carry.add_argument('--or', dest='instead', type=lambda t: [c for c in t.split(',') if c], default=[],
                       help='carries to make instead, in order, if the arm cannot make that one')
    carry.add_argument('--port')
    carry.add_argument('--camera')
    carry.add_argument('--wait', choices=('board', 'upright'), default='board')
    carry.add_argument('--plan-only', action='store_true')
    carry.add_argument('--correct', action='store_true')
    carry.add_argument('--no-look', action='store_true')
    for option in ('step', 'close-looks', 'aim', 'landings'):
        carry.add_argument(f'--{option}', action=argparse.BooleanOptionalAction, default=True)
    # A reset's landings teach the arm nothing (RECORDS), and each picture to measure one in takes time.
    carry.add_argument('--measure', action=argparse.BooleanOptionalAction, default=False,
                       help='after the carry, a picture of the piece to click where it landed in (default off)')
    # The laptop's camera says where a move's piece landed, by the squares before and after: no such thing here.
    carry.set_defaults(side_camera=False)
    carry.add_argument('--no-side-camera', action='store_false', dest='side_camera', help=argparse.SUPPRESS)
    args = p.parse_args(argv)
    try:
        cb.parse_fen(args.fen)
    except ValueError as exc:
        p.error(str(exc))
    cm.OUT.mkdir(parents=True, exist_ok=True)
    bus._log = cm.LOG_PATH.open('a', buffering=1)
    say(f'\n===== {cm.stamp()}  board_reset {args.command}')
    try:
        return {'plan': cmd_plan, 'carry': cmd_carry}[args.command](args)
    except (FileNotFoundError, ValueError, RuntimeError) as exc:
        say(f'  {exc}')
        return 1


if __name__ == '__main__':
    sys.exit(main())
