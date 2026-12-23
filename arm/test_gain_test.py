#!/usr/bin/env python3
# Copyright 2026 3VN Systems
# SPDX-License-Identifier: Apache-2.0
"""
gain_test.py against fake_arm.py's FakeArm in-process, on a clock that runs
only while the code waits. No serial port is opened and nothing is written
to datasets/.

    .venv-host/bin/python -I scripts/test_gain_test.py

What has to hold before it is run on the real arm: it refuses an open
EEPROM lock and a gain out of range without writing or moving; it moves
only after an empty Enter; the gains it found are back on every way out,
a stop part way included; and a stop leaves the arm held where it is, not
folded by a program that has just seen something go wrong.
"""

import pathlib
import shutil
import sys
import tempfile
import unittest
from unittest import mock

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import fake_arm as fa  # noqa: E402
import gain_test as gt  # noqa: E402
import servo_ids as si  # noqa: E402
import so101_bus as sb  # noqa: E402


class Clock:
    """time, for so101_bus and gain_test: it moves only when they wait."""

    def __init__(self):
        self.t = 1000.0

    def monotonic(self):
        return self.t

    def time(self):
        return self.t

    def sleep(self, seconds):
        self.t += max(0.0, seconds)


class Link:
    """servo_ids.Link over a FakeArm: a request, then the host listens `wait`."""

    def __init__(self, arm, clock):
        self.arm, self.clock = arm, clock
        self.serial, self.sock = self, None

    def transact(self, packet, wait=0.03):
        reply = self.arm.exchange(packet)
        self.clock.t += wait
        return reply

    def write(self, packet):
        self.arm.exchange(packet)
        return len(packet)

    def close(self):
        pass


class Rig:
    def __init__(self, test):
        self.clock = Clock()
        self.logged, self.said = [], []
        self.fake = fa.FakeArm(clock=self.clock.monotonic, log=self.logged.append)
        tmp = pathlib.Path(tempfile.mkdtemp(prefix='test_gain_test_'))
        test.addCleanup(shutil.rmtree, tmp, True)
        for target, name, value in (
                (sb, 'time', self.clock), (gt, 'time', self.clock),
                (si, 'Link', lambda port: Link(self.fake, self.clock)),
                (sb, 'port_users', lambda port: []), (sb, 'say', self.said.append),
                (sb, 'CALIBRATION', tmp / 'datasets/calibration'), (sb, '_log', None)):
            patcher = mock.patch.object(target, name, value)
            patcher.start()
            test.addCleanup(patcher.stop)
        self.releases = []
        patcher = mock.patch.object(sb, 'input', self._release, create=True)
        patcher.start()
        test.addCleanup(patcher.stop)
        self.arm = sb.Bus('/dev/cu.usbmodemTEST')

    def _release(self, prompt=''):
        self.releases.append(prompt)
        return ''

    def p(self, sid):
        return self.fake.servos[sid].table[fa.REG_P]

    def torque_ever_on(self):
        return any(on for _, _, on, _ in self.fake.torque_log)


class Refuses(unittest.TestCase):
    def test_an_open_eeprom_lock_writes_nothing_and_moves_nothing(self):
        r = Rig(self)
        r.fake.servos[3].table[fa.REG_LOCK] = 0
        with self.assertRaises(SystemExit) as stop:
            gt.run(r.arm, ['shoulder_lift', 'elbow_flex'], [16, 32], ask=lambda p: '')
        self.assertIn('lock is open', str(stop.exception))
        self.assertEqual((r.p(2), r.p(3)), (16, 16))
        self.assertFalse(r.torque_ever_on())

    def test_a_gain_out_of_range_is_refused(self):
        r = Rig(self)
        with self.assertRaises(SystemExit) as stop:
            gt.run(r.arm, ['shoulder_lift'], [16, 200], ask=lambda p: '')
        self.assertIn('P 200', str(stop.exception))
        self.assertFalse(r.torque_ever_on())

    def test_anything_but_an_empty_enter_starts_nothing(self):
        r = Rig(self)
        with self.assertRaises(SystemExit):
            gt.run(r.arm, ['shoulder_lift', 'elbow_flex'], [32], ask=lambda p: 'no')
        self.assertFalse(r.torque_ever_on())
        self.assertEqual((r.p(2), r.p(3)), (16, 16))


class Runs(unittest.TestCase):
    def test_a_full_run_measures_each_gain_and_puts_the_gains_back(self):
        r = Rig(self)
        record = gt.run(r.arm, ['shoulder_lift', 'elbow_flex'], [16, 32], ask=lambda p: '')
        self.assertEqual([(x['p'], x['at']) for x in record['results']],
                         [(16, 'raised'), (16, 'start'), (32, 'raised'), (32, 'start')])
        self.assertEqual((r.p(2), r.p(3)), (16, 16))
        # Only P, only on the joints named, and every write RAM only (the lock shut).
        gain_writes = [line for line in r.logged if 'register 21' in line]
        self.assertTrue(gain_writes)
        self.assertTrue(all('RAM only' in line for line in gain_writes))
        self.assertFalse(any('shoulder_pan' in line or 'wrist' in line for line in gain_writes))
        self.assertFalse(any('!! EEPROM' in line for line in r.logged))
        # The fake's sag scales with 16 / P: the stiffer servo holds closer.
        by = {(x['p'], x['at']): x['joints'] for x in record['results']}
        for joint in ('shoulder_lift', 'elbow_flex'):
            self.assertLess(abs(by[(32, 'raised')][joint]['error_deg']),
                            abs(by[(16, 'raised')][joint]['error_deg']))
        # It ends folded just above the rest, holding, and the release is asked.
        q = r.arm.positions()
        self.assertLess(q['shoulder_lift'], gt.FOLDED_LIFT)
        self.assertGreater(q['elbow_flex'], 0.9)

    def test_a_stop_part_way_puts_the_gains_back_and_leaves_the_arm_held(self):
        r = Rig(self)
        calls = []
        real = gt.hold_and_read

        def failing(arm, goal, seconds=gt.HOLD):
            calls.append(goal)
            if len(calls) == 3:          # P 32, at RAISED
                raise RuntimeError('elbow_flex fell 15 deg behind its goal holding')
            return real(arm, goal, seconds)

        with mock.patch.object(gt, 'hold_and_read', failing):
            with self.assertRaises(RuntimeError):
                gt.run(r.arm, ['shoulder_lift', 'elbow_flex'], [16, 32], ask=lambda p: '')
        self.assertEqual((r.p(2), r.p(3)), (16, 16))
        # Not folded: still up where the stop happened, torque on.
        q = r.arm.positions()
        self.assertGreater(q['shoulder_lift'], -1.0)
        self.assertTrue(all(r.arm.torque_state().values()))


class Summary(unittest.TestCase):
    def test_settled_readings_only_and_load_averaged(self):
        goal = {'elbow_flex': 0.5}

        def state(count, load):
            return {'elbow_flex': {'count': count, 'load': load}}

        samples = [(0.2, state(100, 0.9)), (1.2, state(10, 0.2)), (2.0, state(20, 0.4))]
        out = gt.summarise(samples, goal, ['elbow_flex'], lambda n, c: 0.5 + c * 0.001)
        self.assertAlmostEqual(out['elbow_flex']['error_deg'], 0.86, places=2)   # mean 0.015 rad
        self.assertAlmostEqual(out['elbow_flex']['spread_deg'], 0.57, places=2)
        self.assertAlmostEqual(out['elbow_flex']['load'], 0.3)


class FakeGains(unittest.TestCase):
    def test_a_gain_written_with_the_lock_open_is_logged_as_eeprom(self):
        logged = []
        arm = fa.FakeArm(clock=lambda: 0.0, log=logged.append)
        arm.servos[2].table[fa.REG_LOCK] = 0
        packet = [2, 4, 0x03, fa.REG_P, 32]
        arm.exchange(bytes([0xFF, 0xFF, *packet, fa.checksum(packet)]))
        self.assertEqual(arm.servos[2].table[fa.REG_P], 32)
        self.assertIn('stays after power-off', logged[-1])


if __name__ == '__main__':
    unittest.main()
