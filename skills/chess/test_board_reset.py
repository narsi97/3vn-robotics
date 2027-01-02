#!/usr/bin/env python3
# Copyright 2026 3VN Systems
# SPDX-License-Identifier: Apache-2.0
"""
Offline tests of the board's reset (board_reset.py): which piece goes
where, in which order, what is left to the person, and the grips at a spot
on the table. No arm, no camera.

    make chess-test        (test_chess.py, then these)
"""

import pathlib
import sys
import tempfile
import unittest
from unittest import mock

import numpy as np
import yaml

HERE = pathlib.Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parents[1] / 'arm'), str(HERE.parents[1] / 'vision')]
import board_reset as br  # noqa: E402
import chess_board as cb  # noqa: E402
import chess_mover as cm  # noqa: E402

PIECES = HERE.parents[1] / 'datasets/calibration/chess-pieces.yaml'
BOARD = '250,-12,177,25'


class WhatGoesWhere(unittest.TestCase):

    def tearDown(self):
        cb.SPOTS.clear()

    def test_what_is_missing_and_what_is_one_too_many(self):
        goal = br.goal_of()
        position = {**goal, 'd5': 'Q'}
        del position['a2'], position['b8']
        lacks, extra = br.missing(position, goal)
        self.assertEqual((sorted(lacks), extra), (['P', 'n'], ['Q']))
        self.assertEqual(br.missing(position, goal, ['P', 'n']), ([], ['Q']))
        self.assertEqual(br.missing(goal, goal), ([], []))

    def test_a_carry_is_one_piece_to_a_free_square_and_no_move_of_chess(self):
        br.name_spots([{'spot': 'spot 1', 'file': -4.3, 'rank': 5, 'by': 'arm'}], 0.025)
        position = {'spot 1': 'N', 'a1': 'R', 'e4': 'P'}
        steps, after = cb.steps(position, cb.Carry('spot 1', 'b1'))
        self.assertEqual(steps, [('spot 1', 'b1', 'N')])
        self.assertEqual(after, {'b1': 'N', 'a1': 'R', 'e4': 'P'})
        self.assertEqual(cb.to_fen(position).split()[0], '8/8/8/8/4P3/8/8/R7', 'FEN has no word for a spot')
        for wrong in (cb.Carry('e4', 'a1'), cb.Carry('d4', 'd5')):
            with self.assertRaises(ValueError):
                cb.steps(position, wrong)

    def test_the_order_leaves_each_piece_its_room(self):
        # A row of three whose jaws need a free square beside them, toward a or toward h.
        def can_put(square, _letter, others):
            f = cb.FILES.index(square[0])
            beside = [cb.FILES[n] + square[1] for n in (f - 1, f + 1) if 0 <= n < 8]
            return None if any(s not in others for s in beside) else 'no room'
        targets = {s: 'P' for s in ('b2', 'c2', 'd2')}
        order, out = br.last_first(targets, {}, can_put)
        self.assertEqual((sorted(order), out), (sorted(targets), {}))
        standing = {}
        for square in order:
            self.assertIsNone(can_put(square, 'P', standing))
            standing[square] = 'P'
        order, out = br.last_first(targets, {'a2': 'P', 'e2': 'P'}, can_put)
        self.assertEqual((len(order), len(out)), (2, 1), 'between two that stand, one of them is left out')

    def test_where_a_spot_is_in_words(self):
        for file, rank in br.free_places([]):
            words = br.spot_words({'file': file, 'rank': rank})
            self.assertRegex(words, r'^(45|95) mm from the board\'s edge, on the [ah] side, level with row [2468]$')
        taken = [{'file': f, 'rank': r} for f, r in list(br.free_places([]))[:3]]
        self.assertFalse({(s['file'], s['rank']) for s in taken} & set(br.free_places(taken)))


class WhatTheArmPutBeside(unittest.TestCase):
    """The captured pieces, read back from the trials of the game's moves."""

    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.trials = pathlib.Path(folder.name)
        self.board = cm.board_at(BOARD)

    def trial(self, stamp, before, move, off=None, **step):
        steps = [{'from': move[2:], 'to': 'off the board', 'placed': True,
                  'put_off_mm': [round(float(1000 * v), 1) for v in off], **step}] if off is not None else []
        (self.trials / f'chess-{stamp}.yaml').write_text(yaml.safe_dump(
            {'position_before': before, 'move': move, 'steps': steps}))

    def test_of_this_game_only_and_only_those_it_let_go_there(self):
        spots = [cm.planning(self.board).point(-4.3, r, -0.025) for r in (6, 4, 2)]
        self.trial('2026-01-01_100000', '4k3/8/8/3p4/4P3/8/8/4K3', 'd5e4', spots[0])          # the game before
        self.trial('2026-01-02_100000', '3qk3/8/8/3p4/4P3/5N2/8/R3K3', 'd5e4', spots[0])
        self.trial('2026-01-02_100500', '3qk3/8/8/8/4p3/5N2/8/R3K3', 'e4f3', spots[1])
        self.trial('2026-01-02_101000', '3qk3/8/8/8/8/5p2/8/R3K3', 'd8a1', spots[2], placed=False)
        position = cb.parse_fen('4k3/8/8/8/8/5p2/8/q3K3')
        found = br.put_by_arm(self.trials, position, br.goal_of(), (self.board, None))
        self.assertEqual([(s['letter'], s['spot'], s['by']) for s in found],
                         [('P', 'spot 1', 'arm'), ('N', 'spot 2', 'arm')])
        for s, rank in zip(found, (6, 4)):
            self.assertAlmostEqual(s['rank'], rank, places=2)
            self.assertAlmostEqual(s['file'], -4.3, places=2)

    def test_not_where_it_put_them_when_the_board_lay_elsewhere_then(self):
        self.trial('2026-01-02_100000', '4k3/8/8/3p4/4P3/8/8/4K3', 'd5e4',
                   cm.planning(self.board).point(-4.3, 6, -0.025))
        position, moved = cb.parse_fen('4k3/8/8/8/4p3/8/8/4K3'), cm.board_at('262,-12,177,25')
        then = br.cm.as_seen
        with mock.patch.object(cm, 'as_seen', lambda board, state: moved if state else then(board, None)):
            self.assertEqual(br.put_by_arm(self.trials, position, br.goal_of(), (self.board, {'last': 1})), [])


class Planned(unittest.TestCase):
    """Carries worked out in full by the mover's own planner, on a board as the real one lies."""

    @classmethod
    def setUpClass(cls):
        cls.arm, cls.pieces = cm.Planner(), cm.load_pieces(PIECES)
        cls.measured = cm.board_at(BOARD)
        cls.board = cm.planning(cls.measured)

    def tearDown(self):
        cb.SPOTS.clear()

    def plan(self, fen, goal, beside=(), offer=False):
        said = []
        plan = br.work_out(self.arm, self.board, self.pieces, cb.parse_fen(fen), cb.parse_fen(goal), list(beside),
                           offer, said.append, self.measured)
        self.replay(plan, cb.parse_fen(fen), cb.parse_fen(goal))
        return plan

    def replay(self, plan, position, goal):
        """The carries made one after another: each from where a piece stands to where none does."""
        here = br.whole(position, plan['beside'])
        for c in plan['first']:
            self.assertEqual(here.pop(c['from']), c['letter'])
            here[c['to']] = c['letter']
        for c in plan['carries']:
            self.assertEqual(here.get(c['from']), c['letter'], c)
            self.assertNotIn(c['to'], here, c)
            here[c['to']] = here.pop(c['from'])
        left = {e['square'] for e in plan['left']}
        for square, letter in goal.items():
            self.assertEqual(here.get(square) == letter, square not in left, square)
        self.assertTrue(all(e['why'] and e['short'] for e in plan['left']), 'each with its reason')

    def test_pieces_at_home_stay_and_any_pawn_will_do_for_a_square(self):
        plan = self.plan('4k3/8/8/3p4/4P3/8/8/8', '4k3/3p4/8/8/8/8/4P3/8')
        self.assertEqual({(c['from'], c['to'], c['aside']) for c in plan['carries']},
                         {('d5', 'd7', False), ('e4', 'e2', False)})
        self.assertEqual((plan['at_home'], plan['by_arm'], plan['left']), (1, 2, []))

    def test_two_on_each_others_squares_one_steps_aside_first(self):
        plan = self.plan('8/3P4/8/8/8/8/3p4/8', '8/3p4/8/8/8/8/3P4/8')
        self.assertEqual((len(plan['carries']), plan['left']), (3, []))
        self.assertEqual([c['aside'] for c in plan['carries']], [True, False, False])

    def test_a_promoted_queen_is_one_too_many_and_a_pawn_is_missing(self):
        plan = self.plan('3q4/8/8/8/4q3/8/8/8', '3q4/4p3/8/8/8/8/8/8')
        self.assertEqual((plan['carries'], plan['extra'], plan['yours']), ([], ['q'], ['p']))
        self.assertEqual([(e['square'], e['short']) for e in plan['left']],
                         [('e7', 'the arm does not know where such a piece stands')])

    def test_from_the_table_beside_the_board_and_clear_of_its_side(self):
        arms = {'spot': 'spot 1', 'letter': 'P', 'file': -4.34, 'rank': 5.0, 'by': 'arm'}
        plan = self.plan('8/8/8/8/8/8/8/8', '8/4p3/8/8/8/8/5P2/8', [arms], offer=True)
        self.assertEqual({(c['from'], c['to']) for c in plan['carries']}, {('spot 1', 'f2'), ('spot 2', 'e7')})
        yours = plan['beside'][1]
        self.assertEqual((yours['letter'], yours['by']), ('p', 'you'))
        # The gripper goes down to the table there, and not through the board's side.
        for spot in plan['beside']:
            self.assertAlmostEqual(self.board.local(self.board.centre_of(spot['spot']))[2], -0.025, places=4)
        br.name_spots([dict(arms, file=-0.5 - cm.BORDER / cb.SQUARE - 0.1)], 0.025)
        run = br.Reset(self.arm, self.board, self.pieces, {'spot 1': 'P'}, {}, measured=self.measured)
        self.assertIsNotNone(run.can_pick('spot 1'), 'against the board\'s edge the jaws have no way down')

    def test_a_spot_out_of_reach_is_passed_over_for_the_next(self):
        run = br.Reset(self.arm, self.board, self.pieces, {}, {}, measured=self.measured)
        places = [(-4.34, -9.0), (-4.34, 5.0)]
        with mock.patch.object(br, 'free_places', lambda beside: places):
            out = br.suggest(run, ['P'], [], 1)
        self.assertEqual([(s['spot'], s['rank']) for s in out], [('spot 1', 5.0)])

    def test_a_piece_in_the_way_steps_aside_for_another(self):
        # The king's place is free, but the rook beside it, on its way home too, leaves the jaws no room.
        run = br.Reset(self.arm, self.board, self.pieces, {'g1': 'K', 'f1': 'R'}, {'e1': 'K', 'h1': 'R'},
                       measured=self.measured)
        refused = lambda a, b: 'no room' if {'f1', 'g1'} <= set(run.now) else None        # noqa: E731
        with mock.patch.object(run, 'carry', refused), mock.patch.object(run, 'can_put', lambda *a: None):
            run.carry = lambda a, b: 'no room' if {a, b} & {'e1', 'h1'} and {'f1', 'g1'} <= set(run.now) else None
            plan = run.plan()
        self.assertEqual(plan['left'], [])
        self.assertEqual([c['aside'] for c in plan['carries']], [True, False, False])

    def test_left_on_anothers_square_it_is_planned_again_with_that_cleared_first(self):
        # By its turn the queen on d7 had pawns round it (2027-01-01): it and all behind it were left.
        stuck = {'carries': [], 'left': [{'square': 'd7', 'why': f'the queen {br.STANDS_THERE}'},
                                         {'square': 'd1', 'why': 'no room'}]}
        less, more = ({'carries': [1], 'left': [{'square': s, 'why': 'no room'} for s in left]}
                      for left in (['d1'], ['d1', 'e1']))
        for second, taken in ((less, less), (more, stuck)):
            run = br.Reset(self.arm, self.board, self.pieces, {'d7': 'Q'}, {'d1': 'Q'}, measured=self.measured)
            with mock.patch.object(br.Reset, 'plan', side_effect=[stuck, second]) as plan:
                self.assertIs(br.best(run, lambda _: None), taken)
            self.assertEqual(plan.call_args_list, [mock.call(), mock.call(['d7'])])
        run = br.Reset(self.arm, self.board, self.pieces, {'d4': 'Q'}, {'d1': 'Q'}, measured=self.measured)
        run.carry = lambda a, b: None
        run.can_put = lambda *a: None
        self.assertEqual([c['aside'] for c in run.plan(['d4'])['carries']], [True, False])

    def test_two_too_close_together_one_is_yours_to_move_first(self):
        # The king on g1 and the rook on f1 leave the jaws no way down round either (2026-12-31).
        plan = self.plan('8/8/8/8/8/8/8/5RK1', '8/8/8/8/8/8/8/4K2R')
        self.assertTrue(plan['first'])
        self.assertEqual((len(plan['first']) + len(plan['carries']), plan['left']), (2, []))
        alone = self.plan('8/8/8/8/8/8/8/5R2', '8/8/8/8/8/5R2/8/8')
        self.assertEqual((alone['first'], len(alone['carries'])), ([], 1))

    def test_what_cannot_be_helped_changes_nothing(self):
        run = br.Reset(self.arm, self.board, self.pieces, {'g1': 'K', 'f1': 'R'}, {'e1': 'K'}, measured=self.measured)
        run.carry = lambda a, b: 'no' if b == 'e1' else None
        run.can_put = lambda *a: None
        plan = run.plan()
        self.assertEqual((plan['carries'], run.now), ([], {'g1': 'K', 'f1': 'R'}))
        self.assertEqual([e['square'] for e in plan['left']], ['e1'])


class NoMoveOfAGame(unittest.TestCase):

    def test_a_carry_is_written_down_apart_from_the_games_moves(self):
        with mock.patch.object(cm, 'cmd_move', return_value=0) as move:
            beside = '[{"spot": "spot 3", "letter": "N", "file": 10.4, "rank": 7, "by": "you"}]'
            with tempfile.TemporaryDirectory() as folder, mock.patch.multiple(
                    cm, OUT=pathlib.Path(folder), LOG_PATH=pathlib.Path(folder) / 'session.log'), \
                    mock.patch.object(br, 'say'), mock.patch.object(br.bus, '_log', None):
                self.assertEqual(br.main(['carry', 'spot 3-b1', '--or', 'e4-e2,d4-d2', '--fen', '8/8/8/8/3PP3/8/8/8',
                                          '--beside', beside, '--pieces', str(PIECES), '--no-step']), 0)
                br.bus._log.close()
        args = move.call_args[0][0]
        self.addCleanup(cb.SPOTS.clear)
        self.assertEqual((args.records, str(args.move), [str(m) for m in args.instead], args.step),
                         ('reset', 'spot 3-b1', ['e4-e2', 'd4-d2'], False))
        self.assertEqual(args.position, {'d4': 'P', 'e4': 'P', 'spot 3': 'N'})
        self.assertTrue(args.also['reset'])
        self.assertFalse(args.side_camera)
        np.testing.assert_allclose(cb.parse_square('spot 3'), (10.4, 7))


if __name__ == '__main__':
    unittest.main(verbosity=2)
