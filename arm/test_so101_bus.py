#!/usr/bin/env python3
# Copyright 2026 3VN Systems
# SPDX-License-Identifier: Apache-2.0
"""
so101_bus.py on its own, against test_pick_place's simulated bus: six
STS3215s checked packet by packet, on a clock that runs only while the
code waits. No serial port is opened and nothing is written to datasets/.

    .venv-host/bin/python -I arm/test_so101_bus.py

What pick_place, arm_range and policy_arm do with the bus has its own
tests (test_pick_place.py, test_arm_range.py, test_policy_arm.py); these
are the layer they share: the calibration, reads and read-back writes,
the goal stream's rate and speed cap, and the stops.
"""

import math
import pathlib
import shutil
import sys
import tempfile
import types
import unittest
from unittest import mock

import yaml

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import servo_ids as si  # noqa: E402
import servo_limits  # noqa: E402
import so101_bus as sb  # noqa: E402
import test_pick_place as t  # noqa: E402

COUNT = t.COUNT


def rig(test, **kw):
    """test_pick_place's rig, with so101_bus.Bus (no planning on top) as the arm."""
    r = t.Rig(test, make_arm=False, **kw)
    r.arm = sb.Bus('/dev/cu.usbmodemTEST')
    return r


def lose_replies(r, count, instr=si.READ):
    """The next `count` requests of kind `instr` go unanswered: a reply lost on the bus."""
    serve, lost = r.bus._serve, []

    def lossy(sid, kind, params):
        reply = serve(sid, kind, params)
        if kind == instr and len(lost) < count:
            lost.append(sid)
            return b''
        return reply
    r.bus._serve = lossy
    return lost


class Calibration(unittest.TestCase):

    def test_counts_and_radians_round_trip_through_each_joint(self):
        r = rig(self)
        for n in r.arm.names:
            for rad in (-1.2, 0.0, 0.7):
                self.assertAlmostEqual(r.arm.to_rad(n, r.arm.to_count(n, rad)), rad,
                                       delta=COUNT / 2 + 1e-12)

    def test_a_reversed_servo_counts_the_other_way(self):
        cal = {'zero_count': 2000, 'direction': -1}
        self.assertEqual(sb.count_of(cal, 0.0), 2000)
        self.assertLess(sb.count_of(cal, 0.5), 2000)
        self.assertAlmostEqual(sb.rad_of(cal, sb.count_of(cal, 0.5)), 0.5, delta=COUNT)

    def test_a_goal_outside_one_turn_is_refused_not_wrapped(self):
        r = rig(self)
        with self.assertRaises(RuntimeError):
            r.arm.to_count('shoulder_pan', 4.0)

    def _profile(self, edit):
        profile = yaml.safe_load(sb.PROFILE.read_text())
        edit(profile)
        tmp = tempfile.mkdtemp(prefix='test_so101_bus_')
        self.addCleanup(shutil.rmtree, tmp, True)
        out = pathlib.Path(tmp) / 'profile.yaml'
        out.write_text(yaml.safe_dump(profile))
        return out

    def test_an_assumed_calibration_is_refused(self):
        path = self._profile(lambda p: p['calibration'].update(provenance='assumed'))
        with self.assertRaises(SystemExit) as ctx:
            sb.load_profile(path)
        self.assertIn('not measured', str(ctx.exception.code))

    def test_two_joints_on_one_servo_id_are_refused(self):
        path = self._profile(lambda p: p['joints']['elbow_flex'].update(id=2))
        with self.assertRaises(SystemExit) as ctx:
            sb.load_profile(path)
        self.assertIn('two joints one servo id', str(ctx.exception.code))

    def test_a_zero_outside_the_encoder_is_refused(self):
        path = self._profile(lambda p: p['joints']['gripper'].update(zero_count=5000))
        with self.assertRaises(SystemExit) as ctx:
            sb.load_profile(path)
        self.assertIn('gripper', str(ctx.exception.code))

    def test_the_wrist_roll_turns_over_the_profile_s_range_not_the_description_s(self):
        # This arm's gripper sits a quarter turn round on the roll's horn:
        # through its zero the roll turns -97..+263 deg, and the hand-guided
        # demonstrations held it at up to 213, past the description's +163.
        lo, hi = sb.load_profile()['joints']['wrist_roll']['range_rad']
        r = t.Rig(self)
        arm = r.arm
        self.assertAlmostEqual(arm.lower['wrist_roll'], lo + sb.MARGIN, places=5)
        self.assertAlmostEqual(arm.upper['wrist_roll'], hi - sb.MARGIN, places=5)
        self.assertGreater(arm.upper['wrist_roll'], math.radians(213))
        k = arm.chain.joints.index('wrist_roll')
        for chain in (arm.chain, arm.pinch_chain):        # both solvers search it
            self.assertAlmostEqual(chain.lower[k], lo, places=5)
            self.assertAlmostEqual(chain.upper[k], hi, places=5)
        for n in arm.names:                               # every end a plan may reach is a count
            for rad in (arm.lower[n], arm.upper[n]):
                self.assertTrue(0 <= arm.to_count(n, rad) < sb.COUNTS)

    def test_without_a_range_a_joint_keeps_the_description_s_inside_its_servo(self):
        raw = sb.kin.joint_limits(sb.URDF.read_text())
        cal = {'shoulder_pan': {'zero_count': 3500, 'direction': 1}}   # +110 deg would be count 4752
        limits = sb.kin.joint_limits(sb.arm_urdf(sb.URDF.read_text(), cal))
        self.assertAlmostEqual(limits['shoulder_pan'][0], raw['shoulder_pan'][0], places=5)
        self.assertAlmostEqual(limits['shoulder_pan'][1], sb.rad_of(cal['shoulder_pan'], 4095), places=5)
        self.assertEqual(limits['elbow_flex'], raw['elbow_flex'], 'no calibration: left as it is')

    def test_a_range_past_the_servo_is_refused(self):
        path = self._profile(lambda p: p['joints']['wrist_roll'].update(range_rad=[-2.0, 4.3633]))
        with self.assertRaises(SystemExit) as ctx:
            sb.load_profile(path)
        self.assertIn('past its servo', str(ctx.exception.code))


class Reads(unittest.TestCase):

    def test_a_lost_reply_is_read_again(self):
        r = rig(self)
        lost = lose_replies(r, 2)
        self.assertEqual(r.arm.read(4, sb.REG_TORQUE, 1), 0)
        self.assertEqual(lost, [4, 4])

    def test_three_lost_replies_raise(self):
        r = rig(self)
        lose_replies(r, 3)
        with self.assertRaises(RuntimeError) as ctx:
            r.arm.read(4, sb.REG_TORQUE, 1)
        self.assertIn('servo 4 did not answer', str(ctx.exception))

    def test_one_sync_read_gives_every_state(self):
        r = rig(self)
        r.bus.servos[3].volts, r.bus.servos[5].temp = 49, 41
        before = len(r.bus.packets)
        states = r.arm.states()
        self.assertEqual(len(r.bus.packets) - before, 1, 'more than one packet for six servos')
        self.assertEqual({n: s['count'] for n, s in states.items()},
                         {n: t.REST[t.ID[n]] for n in t.NAMES})
        self.assertEqual(states['elbow_flex']['volts'], 4.9)
        self.assertEqual(states['wrist_roll']['temp'], 41)
        self.assertEqual(r.arm.lowest_volts, 4.9)

    def test_a_servo_that_misses_the_sync_read_is_read_alone(self):
        r = rig(self)
        r.bus.deaf = {6}
        states = r.arm.states()
        self.assertEqual(states['gripper']['count'], t.REST[6])
        alone = [p for _, p in r.bus.packets if p[4] == si.READ]
        self.assertEqual({p[2] for p in alone}, {6})

    def test_a_reading_past_one_turn_is_refused(self):
        r = rig(self)
        r.bus.servos[2].reading = 0x8000 | 12          # bit 15 set: the sign bit
        with self.assertRaises(RuntimeError) as ctx:
            r.arm.states()
        self.assertIn('refusing to move on that', str(ctx.exception))


class Writes(unittest.TestCase):

    def test_a_torque_limit_is_written_then_read_back(self):
        r = rig(self)
        r.arm.set_torque_limit('elbow_flex', 350)
        self.assertEqual(r.bus.servos[3].limit, 350)
        packets = [p for _, p in r.bus.packets if p[4] in (si.WRITE, si.READ)]
        self.assertEqual([p[4] for p in packets], [si.WRITE, si.READ])
        self.assertEqual(packets[0], sb.word(3, sb.REG_TORQUE_LIMIT, 350))

    def test_a_lost_read_back_writes_again(self):
        r = rig(self)
        lose_replies(r, 1)
        r.arm.set_torque_limit('elbow_flex', 350)
        writes = [p for _, p in r.bus.packets if p[4] == si.WRITE]
        self.assertEqual(len(writes), 2)

    def test_a_torque_limit_that_never_reads_back_raises(self):
        r = rig(self)
        lose_replies(r, 3)
        with self.assertRaises(RuntimeError) as ctx:
            r.arm.set_torque_limit('elbow_flex', 350)
        self.assertIn('did not take a torque limit of 350', str(ctx.exception))

    def test_arming_writes_the_profiles_gain_and_leaves_the_others(self):
        # The servos hold LeRobot's P 16; the profile asks 32 for the lift
        # and the elbow, written with the EEPROM lock shut, before torque.
        r = rig(self)
        r.arm.arm_on()
        self.assertEqual({i: s.p for i, s in r.bus.servos.items()},
                         {1: 16, 2: 32, 3: 32, 4: 16, 5: 16, 6: 16})
        gain = [t for t, _, address, _ in r.bus.writes if address == sb.REG_P]
        self.assertTrue(gain)
        self.assertLess(max(gain), min(t for t, _ in r.bus.torques))
        self.assertTrue(any('P 16 -> 32' in line for line in r.said))

    def test_a_gain_already_set_is_not_written_again(self):
        r = rig(self)
        r.bus.servos[2].p = r.bus.servos[3].p = 32
        r.arm.arm_on()
        self.assertFalse([w for w in r.bus.writes if w[2] == sb.REG_P])

    def test_an_open_eeprom_lock_refuses_before_any_torque(self):
        r = rig(self)
        r.bus.servos[3].lock = 0
        with self.assertRaises(RuntimeError) as ctx:
            r.arm.arm_on()
        self.assertIn('EEPROM lock open', str(ctx.exception))
        self.assertEqual(r.bus.servos[3].p, 16)
        self.assertFalse(any(any(v.values()) for _, v in r.bus.torques))

    def test_goals_are_one_sync_write_for_all_six(self):
        r = rig(self)
        q = r.arm.positions()
        r.arm.send(q)
        self.assertEqual(len(r.bus.goals), 1)
        self.assertEqual(r.bus.goals[0][1], {t.ID[n]: t.REST[t.ID[n]] for n in t.NAMES})
        self.assertEqual({p[2] for _, p in r.bus.packets if p[4] == sb.SYNC_WRITE}, {sb.BROADCAST})


class ServoLimits(unittest.TestCase):
    """check_servo_limits: a goal the servo's own EEPROM limits would clamp is refused."""

    def test_a_pose_past_a_stored_limit_is_refused_before_anything_moves(self):
        r = rig(self)
        lo, hi = 1500, 2600
        r.arm._stored = {n: (lo, hi) for n in r.arm.names}
        r.arm.check_servo_limits('inside', {'elbow_flex': r.arm.to_rad('elbow_flex', 2000)})
        with self.assertRaises(sb.PlanError) as ctx:
            r.arm.check_servo_limits('past', {'elbow_flex': r.arm.to_rad('elbow_flex', 2700)})
        self.assertIn('count 2700, outside the 1500..2600', str(ctx.exception))
        self.assertEqual(r.bus.goals, [])

    def test_the_limits_are_read_from_the_servos_once(self):
        r = rig(self)
        r.arm.stored_limits()
        reads = len(r.bus.packets)
        r.arm.check_servo_limits('again', r.arm.positions())
        self.assertEqual(len([p for _, p in r.bus.packets[reads:] if p[4] == si.READ]), 0)


class Motion(unittest.TestCase):

    def test_goals_stream_at_the_rate_and_never_past_the_speed_cap(self):
        r = rig(self)
        r.arm.arm_on()
        q = r.arm.positions()
        t0 = r.clock.now
        start = len(r.bus.goals)
        r.arm.move({'elbow_flex': q['elbow_flex'] - 1.0}, clip=False, label='elbow')
        goals = r.bus.goals[start:]
        elapsed = goals[-1][0] - t0
        self.assertAlmostEqual(len(goals) / elapsed, sb.RATE, delta=1.0)
        _worst, sid, fastest = t.goal_steps(goals)
        rounding = COUNT * sb.RATE * 1.01       # a count of rounding in one packet
        self.assertLessEqual(fastest, sb.SPEED + rounding, f'servo {sid} goals at {fastest:.3f} rad/s')
        self.assertGreater(fastest, sb.SPEED * 0.9, 'the move is far slower than the cap: a bad test')

    def test_a_slower_speed_is_kept_to(self):
        r = rig(self)
        r.arm.arm_on()
        q = r.arm.positions()
        start = len(r.bus.goals)
        r.arm.move({'elbow_flex': q['elbow_flex'] - 0.6}, speed=0.2, clip=False)
        self.assertLessEqual(t.goal_steps(r.bus.goals[start:])[2], 0.2 + COUNT * sb.RATE * 1.01)

    def test_one_low_supply_reading_is_noise(self):
        r = rig(self)
        r.arm.arm_on()
        serve, dipped = r.bus._serve, []

        def dip(sid, instr, params):
            if instr == sb.SYNC_READ and len(r.bus.goals) >= 10 and not dipped:
                dipped.append(True)
                for s in r.bus.servos.values():
                    s.volts = 40
                reply = serve(sid, instr, params)
                for s in r.bus.servos.values():
                    s.volts = 53
                return reply
            return serve(sid, instr, params)
        r.bus._serve = dip
        q = r.arm.positions()
        r.arm.move({'elbow_flex': q['elbow_flex'] - 0.5}, clip=False)
        self.assertTrue(dipped)
        self.assertEqual(r.arm.lowest_volts, 4.0)

    def test_two_low_supply_readings_in_a_row_hold_the_arm(self):
        r = rig(self)
        r.arm.arm_on()
        serve = r.bus._serve

        def sag(sid, instr, params):
            if instr == sb.SYNC_READ and len(r.bus.goals) >= 10:
                for s in r.bus.servos.values():
                    s.volts = 40                     # 4.0 V, below 85% of 5.3 V
            return serve(sid, instr, params)
        r.bus._serve = sag
        q = r.arm.positions()
        with self.assertRaises(RuntimeError) as ctx:
            r.arm.move({'elbow_flex': q['elbow_flex'] - 1.0}, clip=False)
        self.assertIn('supply sagged to 4.0 V', str(ctx.exception))
        self.assertIn('mid-move. Holding where it is', str(ctx.exception))
        self.assertTrue(r.arm.holding)
        low = [p for when, p in r.bus.packets if p[4] == sb.SYNC_READ and when >= r.bus.goals[9][0]]
        self.assertGreaterEqual(len(low), 2, 'it stopped on the first low reading')

    def after_the_move(self, volts, also=None):
        """
        A move whose readings from the last goal on show these volts, one each (then 5.3 V):
        (rig, the error that stopped it or None, how many readings came after the last goal).
        `also(servos)` is done at the first of them.
        """
        r = rig(self)
        r.arm.arm_on()
        q = r.arm.positions()
        target = q['elbow_flex'] - 0.5
        serve, seen = r.bus._serve, []

        def dip(sid, instr, params):
            if instr == sb.SYNC_READ and r.arm.armed and r.arm.goal['elbow_flex'] == target:
                if also and not seen:
                    also(r.bus.servos)
                low = volts[len(seen)] if len(seen) < len(volts) else 5.3
                seen.append(low)
                for s in r.bus.servos.values():
                    s.volts = round(low * 10)
            return serve(sid, instr, params)
        r.bus._serve = dip
        error = None
        # An odd number of goals: the last one is not read on the way, so the first
        # reading here is the one just after the move.
        speed = 1.5 * 0.5 * sb.RATE / 38.5             # 39 goals
        try:
            r.arm.move({'elbow_flex': target}, speed=speed, clip=False)
        except RuntimeError as exc:
            error = str(exc)
        return r, error, len(seen)

    def test_one_low_reading_just_after_a_move_is_read_again(self):
        r, error, readings = self.after_the_move([4.1])
        self.assertIsNone(error)
        self.assertEqual(readings, 2)
        self.assertFalse(r.arm.holding)
        self.assertIn('supply 4.1 V just after the move, 5.3 V on reading it again', r.text())
        self.assertIn('supply down to 4.1 V', r.text(), 'the dip is not in the log')

    def test_a_supply_still_low_just_after_a_move_holds_the_arm(self):
        r, error, readings = self.after_the_move([4.1, 4.2])
        self.assertIn('supply sagged to 4.2 V', error)
        self.assertEqual(readings, 2, 'it waited for more than two')
        self.assertTrue(r.arm.holding)

    def test_low_at_the_end_of_the_way_and_just_after_is_two_in_a_row(self):
        r = rig(self)
        r.arm.arm_on()
        states = r.arm.states()
        real, reads = r.arm.states, []

        def low(*args):
            got = real(*args)
            reads.append(None)
            if r.arm.goal['elbow_flex'] == target:
                for s in got.values():
                    s['volts'] = 4.1
            return got
        target = r.arm.to_rad('elbow_flex', states['elbow_flex']['count']) - 0.4
        r.arm.states = low
        steps = 40                                     # even: the last goal is read on the way too
        with self.assertRaises(RuntimeError) as ctx:
            r.arm.move({'elbow_flex': target}, speed=1.5 * 0.4 * sb.RATE / (steps - 0.5), clip=False)
        self.assertIn('supply sagged to 4.1 V', str(ctx.exception))
        self.assertEqual(len(reads), steps // 2 + 1, 'read again after two low ones')
        self.assertTrue(r.arm.holding)

    def test_a_servo_s_trouble_just_after_a_move_is_not_read_again(self):
        def hot(servos):
            servos[4].temp = 65
        r, error, readings = self.after_the_move([4.1], also=hot)
        self.assertIsNotNone(error)
        self.assertEqual(readings, 1)
        self.assertTrue(r.arm.holding)
        r, error, readings = self.after_the_move([5.3], also=hot)
        self.assertIn('a servo is at 65 C', error)
        self.assertEqual(readings, 1)

    def test_a_new_error_flag_holds_but_one_set_at_arming_does_not(self):
        r = rig(self)
        r.arm.arm_on()
        r.arm.error0 = {'wrist_roll': 0x20}
        states = r.arm.states()
        states['wrist_roll']['error'] = 0x20
        self.assertFalse(r.arm.servo_trouble(states))
        states['elbow_flex']['error'] = 0x08
        self.assertTrue(r.arm.servo_trouble(states))
        with self.assertRaises(RuntimeError) as ctx:
            sb.Watch(r.arm).check(states, r.arm.goal)
        self.assertIn('servo error flags', str(ctx.exception))
        self.assertTrue(r.arm.holding)

    def test_no_move_with_torque_off(self):
        r = rig(self)
        with self.assertRaises(RuntimeError):
            r.arm.move({'elbow_flex': 0.0})
        self.assertEqual(r.bus.goals, [])


class Port(unittest.TestCase):

    @staticmethod
    def dev(*names):
        return mock.patch.object(sb.servo_ids, 'find_ports',
                                 return_value=[f'/dev/{n}' for n in names])

    def test_find_port_takes_the_only_one(self):
        for name in ('cu.usbmodem1', 'ttyACM0', 'COM3'):
            with self.dev(name):
                self.assertEqual(sb.find_port(), f'/dev/{name}')

    def test_find_port_refuses_none_or_two(self):
        for names in ((), ('cu.usbmodem1', 'cu.usbmodem2')):
            with self.dev(*names), \
                    self.assertRaises(SystemExit) as ctx:
                sb.find_port()
            self.assertIn('Is the arm plugged in', str(ctx.exception.code))


class EepromBus(t.FakeBus):
    """The fake bus, with each servo's position limits and EEPROM lock (registers 9, 11, 55)."""

    def __init__(self, *a, **kw):
        super().__init__(*a, **kw)
        for s in self.servos.values():
            s.min, s.max, s.lock = 1000, 3000, 1

    def _store(self, s, address, data):
        value = int.from_bytes(data, 'little')
        if address == si.REG_LOCK:
            s.lock = value
        elif address in (sb.REG_MIN_LIMIT, sb.REG_MAX_LIMIT):
            if s.lock:
                return                            # a locked EEPROM ignores the write
            setattr(s, 'min' if address == sb.REG_MIN_LIMIT else 'max', value)
        else:
            super()._store(s, address, data)

    def _registers(self, s):
        r = super()._registers(s)
        r[9:11], r[11:13] = s.min.to_bytes(2, 'little'), s.max.to_bytes(2, 'little')
        r[si.REG_LOCK] = s.lock
        return r


class WidenLimits(unittest.TestCase):
    """servo_limits.py on the module's reads and read-back writes."""

    def setUp(self):
        self.clock = t.Clock()
        self.bus = EepromBus(self.clock)
        self.joints = yaml.safe_load(sb.PROFILE.read_text())['joints']
        self.enterContext(mock.patch('builtins.print'))

    def test_widen_only_ever_widens(self):
        now = servo_limits.current(self.bus, self.joints)
        new = servo_limits.wanted(self.joints, now)
        for n, v in new.items():
            self.assertLessEqual(v['min'], now[n]['min'])
            self.assertGreaterEqual(v['max'], now[n]['max'])
            folded = sb.count_of(self.joints[n], sb.FOLDED[n])
            self.assertLessEqual(v['min'], folded)
            self.assertGreaterEqual(v['max'], folded)

    def test_put_unlocks_writes_reads_back_and_locks(self):
        limits = {'elbow_flex': {'id': 3, 'min': 900, 'max': 3150}}
        servo_limits.put(self.bus, limits)
        s = self.bus.servos[3]
        self.assertEqual((s.min, s.max, s.lock), (900, 3150, 1))
        self.assertEqual({i: (x.min, x.max) for i, x in self.bus.servos.items() if i != 3},
                         {i: (1000, 3000) for i in self.bus.servos if i != 3})

    def test_put_refuses_with_torque_on(self):
        self.bus.servos[3].torque = 1
        with self.assertRaises(SystemExit) as ctx:
            servo_limits.put(self.bus, {'elbow_flex': {'id': 3, 'min': 900, 'max': 3150}})
        self.assertIn('Torque is on', str(ctx.exception.code))
        self.assertEqual((self.bus.servos[3].min, self.bus.servos[3].max), (1000, 3000))

    def test_widen_saves_the_limits_it_found_as_measured(self):
        root = pathlib.Path(tempfile.mkdtemp())
        self.addCleanup(shutil.rmtree, root)
        found = servo_limits.current(self.bus, self.joints)
        with mock.patch.object(servo_limits.si, "Link", lambda port: self.bus), \
                mock.patch.object(servo_limits, "ROOT", root), \
                mock.patch.object(sb, "CALIBRATION", root / "datasets/calibration"):
            servo_limits.main(["widen", "/dev/cu.usbmodemTEST"])
        [path] = (root / "datasets/calibration").glob("servo-limits-before-*.yaml")
        saved = yaml.safe_load(path.read_text())
        self.assertEqual(saved["provenance"], "measured")
        self.assertEqual(saved["limits"], found)


if __name__ == '__main__':
    unittest.main()
