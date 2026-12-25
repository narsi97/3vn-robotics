#!/usr/bin/env python3
# Copyright 2026 3VN Systems
# SPDX-License-Identifier: Apache-2.0
"""
by_hand.py: small corrections by the person at the arm. No arm, no camera.

    .venv-host/bin/python -I arm/test_by_hand.py
"""

import pathlib
import sys
import unittest

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import by_hand as bh  # noqa: E402

WAYS = {'a': (0, -1, 0), 'h': (0, 1, 0), '1': (1, 0, 0), '8': (-1, 0, 0), 'up': (0, 0, 1), 'down': (0, 0, -1)}


class Correct(unittest.TestCase):

    def run_with(self, answers, refuse=()):
        self.asked, self.said, self.moved = [], [], []
        answers = iter(answers)

        def ask(prompt):
            self.asked.append(prompt)
            return next(answers)

        def go(step):
            if len(self.moved) in refuse:
                self.moved.append(None)
                raise bh.Refused('a pawn in the way')
            self.moved.append(np.round(step * 1000, 3).tolist())
        return bh.correct('Round the pawn on e4', WAYS, go, ask, self.said.append)

    def test_it_moves_as_answered_until_it_is_right(self):
        done = self.run_with(['h 1', '8 2', 'h', 'down 0.5', ''])
        self.assertEqual(self.moved, [[0, 1, 0], [-2, 0, 0], [0, 1, 0], [0, 0, -0.5]])
        self.assertEqual(done, {'moves': [['h', 1.0], ['8', 2.0], ['h', 1.0], ['down', 0.5]],
                                'asked_mm': [-2.0, 2.0, -0.5]})

    def test_right_at_once_is_kept_as_no_moves(self):
        self.assertEqual(self.run_with(['']), {'moves': [], 'asked_mm': [0.0, 0.0, 0.0]})

    def test_what_is_not_a_small_move_moves_nothing_and_asks_again(self):
        done = self.run_with(['h 6', 'x 1', '81', 'h -1', 'h nan', 'h 0.1', 'h1.5', ''])
        self.assertEqual(self.moved, [[0, 1.5, 0]])
        self.assertEqual(done['moves'], [['h', 1.5]])
        self.assertEqual(len(self.asked), 8)

    def test_no_further_than_a_small_correction_in_all(self):
        done = self.run_with(['h 5', 'h 5', 'h 5', 'h 1', 'a 1', ''])
        self.assertEqual(len(self.moved), 4)
        self.assertEqual(done['asked_mm'], [0.0, 14.0, 0.0])
        self.assertTrue(any('more than 15 mm' in s for s in self.said))

    def test_a_refused_move_is_not_counted(self):
        done = self.run_with(['h 1', 'h 1', ''], refuse=(0,))
        self.assertEqual(done['moves'], [['h', 1.0]])
        self.assertTrue(any('a pawn in the way' in s for s in self.said))

    def test_stop_stops(self):
        for word in ('stop', 'q'):
            with self.assertRaises(KeyboardInterrupt):
                self.run_with([word])

    def test_a_page_finds_the_ways_in_the_question(self):
        self.run_with([''])
        self.assertEqual(bh.PAD.search(self.asked[0]).group(1).split(), list(WAYS))


if __name__ == '__main__':
    unittest.main(verbosity=2)
