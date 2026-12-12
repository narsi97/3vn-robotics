#!/usr/bin/env python3
# Copyright 2026 3VN Systems
# SPDX-License-Identifier: Apache-2.0
"""
pick_place.py trials, the measured run, fully offline: test_pick_place's
simulated bus and clock, a synthetic camera frame, scripted answers and
keypresses, and a temporary datasets/.

    .venv-host/bin/python -I scripts/test_trials.py

Nothing here opens a serial port or a camera, or writes to datasets/.
"""

import math
import pathlib
import sys
import types
import unittest
from unittest import mock

import cv2
import numpy as np
import yaml

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import pick_place as pp  # noqa: E402
import test_pick_place as t  # noqa: E402

SPOTS = [(0.17, -0.12), (0.17, 0.12), (0.29, -0.12), (0.29, 0.12), (0.23, 0.0)]
PICK = (0.24, 0.04)          # m: where the object is put for every trial
PLACE = (0.20, 0.13)


def args(n):
    return types.SimpleNamespace(camera=0, no_window=True, spots=5, teach=None, step=True, n=n)


class StubCamera:
    """A black frame every time; the object is where find_object (patched) says."""

    cv2 = cv2

    def frame(self, average=1):
        return np.zeros((480, 640, 3), np.uint8)

    def annotate(self, frame, *a, **kw):
        return frame

    def show(self, image, path=None):
        pass


def series(test, outcomes, jaw_holds, extra=()):
    """
    A rig, a synthetic teach and a person at the arm: before trial k they put
    the object down (the jaw closes on it if jaw_holds[k-1]), type go, and
    then press outcomes[k-1]. `extra` answers come first.
    """
    rig = t.Rig(test)
    taught = pp_teach(rig)
    trial = {'k': 0}

    def placed(_prompt):
        trial['k'] += 1
        holds = jaw_holds[min(trial['k'], len(jaw_holds)) - 1]
        rig.bus.servos[6].lo = t.count(6, 0.25) if holds else None
        return ''

    def outcome(_prompt):
        return outcomes[trial['k'] - 1]

    rig.answers = list(extra) + [
        (r'Take the object off the table for a moment', ''),
        (r'Put the object in the taught area', placed),
        (r'Type go', 'go'),
        (r'how did it go', outcome),
        (r'Support the arm', ''),
    ]
    patcher = mock.patch.object(pp, 'terminal', lambda: False)
    patcher.start()
    test.addCleanup(patcher.stop)
    patcher = mock.patch.object(pp, 'find_object', lambda *a: (PICK[0] * 1000, PICK[1] * 1000))
    patcher.start()
    test.addCleanup(patcher.stop)
    return rig, taught


def pp_teach(rig):
    return t.synthetic_teach(rig.arm, SPOTS, PLACE)


def saved(rig):
    files = sorted((rig.root / 'datasets/trials').glob('*.yaml'))
    assert len(files) == 1, files
    return yaml.safe_load(files[0].read_text())


class Numbers(unittest.TestCase):

    def test_wilson_interval(self):
        self.assertEqual(pp.wilson(17, 20), [0.64, 0.948])
        self.assertEqual(pp.wilson(20, 20)[1], 1.0)
        self.assertEqual(pp.wilson(0, 5)[0], 0.0)
        self.assertIsNone(pp.wilson(0, 0))
        lo, hi = pp.wilson(1, 2)
        self.assertAlmostEqual((lo + hi) / 2, 0.5, places=3)

    def test_summary_counts_cycles_of_successes_only(self):
        trials = [{'outcome': 'success', 'cycle_s': 40.0}, {'outcome': 'success', 'cycle_s': 44.0},
                  {'outcome': 'success', 'cycle_s': 50.0}, {'outcome': 'missed grasp', 'cycle_s': 20.0},
                  {'outcome': 'dropped', 'cycle_s': 45.0}, {'outcome': None}]
        s = pp.summarize(trials)
        self.assertEqual((s['attempts'], s['successes'], s['unrecorded']), (5, 3, 1))
        self.assertEqual(s['success_rate'], 0.6)
        self.assertEqual(s['median_cycle_s'], 44.0)
        self.assertEqual(s['cycle_s_range'], [40.0, 50.0])
        self.assertEqual(s['failures'], {'missed grasp': 1, 'dropped': 1, 'wrong place': 0,
                                         'aborted': 0})

    def test_an_empty_series(self):
        s = pp.summarize([])
        self.assertEqual(s['attempts'], 0)
        self.assertIsNone(s['success_rate'])
        self.assertIsNone(s['median_cycle_s'])


class Keypress(unittest.TestCase):

    def setUp(self):
        self.answers = []
        for target, name, value in ((pp, 'terminal', lambda: False),
                                    (pp, 'input', self.input), (pp, 'say', lambda text='': None)):
            patcher = mock.patch.object(target, name, value, create=True)
            patcher.start()
            self.addCleanup(patcher.stop)

    def input(self, _prompt=''):
        answer = self.answers.pop(0)
        if answer is EOFError:
            raise EOFError
        return answer

    def test_enter_takes_the_suggestion(self):
        self.answers = ['']
        self.assertEqual(pp.keypress('how?', 'smdwa', 'm'), 'm')

    def test_one_key_and_case_does_not_matter(self):
        self.answers = ['W']
        self.assertEqual(pp.keypress('how?', 'smdwa', 's'), 'w')

    def test_a_key_not_offered_is_asked_again(self):
        self.answers = ['x', '', 'd']
        self.assertEqual(pp.keypress('how?', 'smdwa'), 'd')

    def test_end_of_input_stops(self):
        self.answers = [EOFError]
        with self.assertRaises(KeyboardInterrupt):
            pp.keypress('how?', 'smdwa', 's')


class Series(unittest.TestCase):

    def test_three_trials_each_measured_and_kept(self):
        rig, taught = series(self, outcomes=['s', '', 'w'], jaw_holds=[True, False, True])
        record = pp.mode_trials(rig.arm, args(3), StubCamera(), taught)
        self.assertEqual(saved(rig), record)
        self.assertEqual(record['provenance'], 'measured')
        self.assertEqual(record['speed_cap_rad_s'], pp.SPEED)
        trials = record['trials']
        self.assertEqual([x['outcome'] for x in trials], ['success', 'missed grasp', 'wrong place'])
        self.assertEqual([x['suggested'] for x in trials], ['success', 'missed grasp', 'success'])
        self.assertIn('missed', trials[1]['error'])
        mm = [round(PICK[0] * 1000, 1), round(PICK[1] * 1000, 1)]
        for x in trials:
            self.assertEqual(x['object_pixel'], mm)             # the synthetic teach: a pixel is a mm
            self.assertEqual(x['object_table_mm'], mm)
            self.assertGreater(x['cycle_s'], 5)          # it came back to rest every time
            self.assertEqual(set(x['targets']), {'rest', 'tuck', 'over_object', 'pick',
                                                 'over_place', 'place'})
            self.assertEqual(x['lowest_supply_v'], 5.3)
            self.assertEqual(x['supply_at_arming_v'], 5.3)
        self.assertTrue(trials[0]['held'])
        self.assertFalse(trials[1]['held'])
        self.assertLess(trials[1]['cycle_s'], trials[0]['cycle_s'], 'a miss skips the carry')
        s = record['summary']
        self.assertEqual((s['attempts'], s['successes']), (3, 1))
        self.assertEqual(s['median_cycle_s'], trials[0]['cycle_s'])
        self.assertEqual(s['failures']['missed grasp'], 1)
        self.assertEqual(s['failures']['wrong place'], 1)
        self.assertIn('TRIALS: 1 of 3 succeeded, 33%', rig.text())
        self.assertTrue(rig.arm.release())               # main()'s finally
        self.assertEqual(rig.bus.torque(), {i: 0 for i in range(1, 7)})

    def test_no_step_prompts_in_the_cycle(self):
        rig, taught = series(self, outcomes=['s'], jaw_holds=[True])
        a = args(1)
        pp.mode_trials(rig.arm, a, StubCamera(), taught)
        self.assertFalse(a.step)
        self.assertFalse([p for p in rig.prompts if 'Enter goes on' in p])

    def test_the_lowest_supply_of_the_attempt_is_kept(self):
        rig, taught = series(self, outcomes=['s'], jaw_holds=[True])
        reads = {'n': 0}
        serve = rig.bus._serve

        def dip(sid, instr, params):
            if instr == t.sb.SYNC_READ and rig.arm.armed:
                reads['n'] += 1
                if reads['n'] == 40:              # one low reading mid-move: noise, not a stop
                    for s in rig.bus.servos.values():
                        s.volts = 47
                    reply = serve(sid, instr, params)
                    for s in rig.bus.servos.values():
                        s.volts = 53
                    return reply
            return serve(sid, instr, params)
        rig.bus._serve = dip
        record = pp.mode_trials(rig.arm, args(1), StubCamera(), taught)
        self.assertEqual(record['trials'][0]['lowest_supply_v'], 4.7)
        self.assertEqual(record['trials'][0]['outcome'], 'success')

    def test_declining_go_is_an_aborted_trial_and_q_stops(self):
        rig, taught = series(self, outcomes=['', ''], jaw_holds=[True],
                             extra=[(r'Type go', 'no'), (r'c goes on', 'q')])
        record = pp.mode_trials(rig.arm, args(5), StubCamera(), taught)
        self.assertEqual(len(record['trials']), 1)
        x = record['trials'][0]
        self.assertEqual((x['outcome'], x['suggested']), ('aborted', 'aborted'))
        self.assertNotIn('cycle_s', x)                   # nothing moved
        self.assertEqual(rig.bus.goals, [])
        self.assertEqual(saved(rig)['summary']['failures']['aborted'], 1)

    def test_q_before_the_object_is_put_down_is_not_an_attempt(self):
        rig, taught = series(self, outcomes=['s'], jaw_holds=[True],
                             extra=[(r'Take the object off the table for a moment', 'q')])
        record = pp.mode_trials(rig.arm, args(3), StubCamera(), taught)
        self.assertEqual(record['trials'], [])
        self.assertEqual(saved(rig)['summary']['attempts'], 0)

    def test_a_stop_mid_move_is_kept_and_q_ends_the_series(self):
        """The lift is blocked on the way over the object: held there, recorded, then stopped."""
        rig, taught = series(self, outcomes=[''], jaw_holds=[True],
                             extra=[(r'f folds it back', 'q')])
        rig.bus.servos[2].hi = rig.bus.counts()[2] + 200    # 18 deg forward, something is in the way
        record = pp.mode_trials(rig.arm, args(3), StubCamera(), taught)
        self.assertEqual(len(record['trials']), 1)
        x = record['trials'][0]
        self.assertEqual((x['outcome'], x['suggested']), ('aborted', 'aborted'))
        self.assertIn('behind its goal', x['error'])
        self.assertNotIn('cycle_s', x)
        self.assertGreater(x['stopped_after_s'], 0)
        self.assertTrue(rig.arm.holding)
        self.assertIn('f folds it back', ' '.join(rig.prompts))

    def test_an_answer_never_given_is_unrecorded_not_a_failure(self):
        rig, taught = series(self, outcomes=['s'], jaw_holds=[True],
                             extra=[(r'how did it go', KeyboardInterrupt)])
        with self.assertRaises(KeyboardInterrupt):
            pp.mode_trials(rig.arm, args(2), StubCamera(), taught)
        record = saved(rig)
        self.assertEqual(len(record['trials']), 1)
        self.assertIsNone(record['trials'][0]['outcome'])
        self.assertGreater(record['trials'][0]['cycle_s'], 5)     # the measurement is kept
        self.assertEqual((record['summary']['attempts'], record['summary']['unrecorded']), (0, 1))


class OnTheBench(unittest.TestCase):
    """Teach on the synthetic camera, then two measured trials with the part in the jaw."""

    SPOTS = t.EndToEnd.SPOTS
    PICK = t.EndToEnd.PICK
    PLACE = t.EndToEnd.PLACE

    def test_two_trials_from_the_camera(self):
        bench, rig, log = t.EndToEnd.bench(self, seed=12)
        rig.answers.insert(0, (r'how did it go', ''))
        patcher = mock.patch.object(pp, 'terminal', lambda: False)
        patcher.start()
        self.addCleanup(patcher.stop)
        cam = bench.camera()
        pp.mode_teach(rig.arm, t.ARGS, cam)
        a = types.SimpleNamespace(**vars(t.ARGS), n=2)
        record = pp.mode_trials(rig.arm, a, cam)
        self.assertEqual(record['teach'], (rig.out / 'teach-latest.txt').read_text().strip())
        self.assertEqual([x['outcome'] for x in record['trials']], ['success', 'success'])
        truth = bench.to_pixel(self.PICK)
        for x in record['trials']:
            self.assertLess(math.dist(x['object_pixel'], truth), 3, x['object_pixel'])
            self.assertLess(math.dist(x['object_table_mm'], np.array(self.PICK) * 1000), 10,
                            x['object_table_mm'])
            self.assertTrue(x['held'])
        place = np.array(bench.part) * 1000
        self.assertLess(math.dist(place, record['place_table_mm']), 15)
        self.assertEqual(record['summary']['successes'], 2)
        self.assertTrue(rig.arm.release())


if __name__ == '__main__':
    unittest.main()
