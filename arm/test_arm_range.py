#!/usr/bin/env python3
# Copyright 2026 3VN Systems
# SPDX-License-Identifier: Apache-2.0
"""
scripts/arm_range.py against the packet-level fake bus of test_pick_place.

    .venv-host/bin/python -I scripts/test_arm_range.py

Hidden stops are obstacles on a simulated servo (counts it cannot pass);
the test checks that the sweep finds them where they are, stops pushing,
backs off, restores full torque, and never plans the arm near the table.
"""

import math
import pathlib
import sys
import unittest

import numpy as np
import yaml

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import arm_range as ar  # noqa: E402
import servo_ids as si  # noqa: E402
import pick_place as pp  # noqa: E402
import so101_bus as sb  # noqa: E402
import test_pick_place as t  # noqa: E402

LIMITS = {'shoulder_pan': (761, 3472), 'shoulder_lift': (862, 3246), 'elbow_flex': (915, 3159),
          'wrist_flex': (881, 3162), 'wrist_roll': (0, 4095), 'gripper': (1912, 3204)}


def rig(test, answers=((r'Type go', 'go'), (r'Support the arm', ''), (r'wrist roll turns', ''))):
    r = t.Rig(test, answers=list(answers))
    r.arm._stored = dict(LIMITS)
    # arm_range keeps time with its own `time`: the simulated clock too, or a
    # busy machine looks like a paused sweep.
    patcher = t.mock.patch.object(ar, 'time', r.clock)
    patcher.start()
    test.addCleanup(patcher.stop)
    return r


def record(r):
    """The map range-latest.txt names: the one pick_place goes by."""
    marker = r.root / 'datasets/calibration/range-latest.txt'
    if not marker.exists():
        return None
    return yaml.safe_load((marker.parent / marker.read_text().strip()).read_text())


class Sweep(unittest.TestCase):

    def test_no_stops_in_range_maps_every_joint_free(self):
        r = rig(self, answers=((r'Type go', 'go'), (r'Support the arm', ''), (r'wrist roll turns', '')))
        ar.run(r.arm, None)
        rec = record(r)
        self.assertEqual(rec['provenance'], 'measured')
        self.assertEqual(rec['problems'], [])
        for joint, ends in rec['found'].items():
            for side, e in ends.items():
                self.assertIn(e['kind'], ('free', 'table'), f'{joint} {side}: {e}')
        self.assertEqual(rec['found']['shoulder_lift']['high']['kind'], 'table')
        # Full torque back on every joint, the jaw at its 50%.
        for i, s in r.bus.servos.items():
            self.assertEqual(s.limit, 500 if i == 6 else 1000, f'servo {i}')
        # Every goal sent kept the whole arm near the base, and no nearer the
        # table than the folded rest it set out from: with the wrist camera
        # mount on, the rest has its jaw 14 mm up (2026-12-17).
        arm = r.arm
        floor = ar.lowest(arm, ar.bus.FOLDED) - 0.001
        self.assertGreater(floor, 0.0)
        for _, goal in r.bus.goals:
            q = {n: arm.to_rad(n, goal[arm.cal[n]['id']]) for n in arm.names}
            self.assertGreater(min(p[2] for p in ar.points(arm, q)), floor)
            self.assertLessEqual(max(arm.reach_of(p) for p in ar.points(arm, q)), ar.REACH_MAX)
        # Ends above the rest, holding.
        for n in arm.arm_joints:
            self.assertAlmostEqual(arm.goal[n], ar.PARK[n], delta=0.01, msg=n)

    def test_a_hidden_stop_is_found_backed_off_and_reported(self):
        r = rig(self)
        arm = r.arm
        stop = arm.to_count('wrist_flex', -1.20)      # a stop well inside the software range
        r.bus.servos[4].lo = stop
        closed = 2030                                 # the jaws touch 16 counts below the zero
        r.bus.servos[6].lo = closed
        ar.run(arm, None)
        rec = record(r)
        found = rec['found']['wrist_flex']['low']
        self.assertEqual(found['kind'], 'stop')
        self.assertAlmostEqual(found['count'], stop, delta=25)     # about 2 deg
        self.assertTrue(any('wrist_flex low: it stops at' in p for p in rec['problems']), rec['problems'])
        low = rec['found']['gripper']['low']
        self.assertEqual(low['kind'], 'stop')
        self.assertAlmostEqual(low['count'], closed, delta=25)
        self.assertIn('gripper closes at count', r.text())
        # It never kept pushing into the stop: no goal more than CONFIRM past it
        # once found, and the rest of the joints were still tested.
        over = stop - min(g[4] for _, g in r.bus.goals)
        self.assertLess(over * pp.RAD_PER_COUNT, ar.SEEK_LAG + ar.CONFIRM + 0.02)
        self.assertIn('shoulder_lift', rec['found'])

    def test_another_joint_falling_behind_stops_everything(self):
        r = rig(self)
        arm = r.arm
        real = ar.seek

        def blocked_seek(a, joint, target):  # noqa: ANN001
            if joint == 'wrist_roll':
                s = r.bus.servos[3]                    # the elbow pushed off its goal
                s.pos += 0.3 / pp.RAD_PER_COUNT
                s.lo = s.hi = s.pos
            return real(a, joint, target)
        ar.seek = blocked_seek
        self.addCleanup(setattr, ar, 'seek', real)
        with self.assertRaises(RuntimeError) as ctx:
            ar.run(arm, None)
        self.assertIn('elbow_flex fell', str(ctx.exception))
        self.assertTrue(arm.armed)                     # holding, not limp
        self.assertEqual(r.bus.servos[5].limit, 1000)  # the tested joint's torque restored

    def test_nothing_moves_without_go(self):
        r = rig(self, answers=[(r'Type go', 'no')])
        with self.assertRaises(KeyboardInterrupt):
            ar.run(r.arm, None)
        self.assertEqual(r.bus.goals, [])

    def test_every_planned_sweep_keeps_off_the_table(self):
        r = rig(self)
        arm = r.arm
        for joint, pose, signs in ar.PLAN:
            self.assertIsNone(ar.problem(arm, pose), joint)
            for sign in signs:
                target, _ = ar.plan_sweep(arm, joint, pose, sign)
                lo, hi = sorted((pose[joint], target))
                for x in np.linspace(lo, hi, 50):
                    self.assertIsNone(ar.problem(arm, dict(pose, **{joint: float(x)})),
                                      f'{joint} at {x:+.2f}')
                self.assertLessEqual(target, arm.upper[joint] + pp.MARGIN + ar.BEYOND + 1e-9)
                self.assertGreaterEqual(target, arm.lower[joint] - pp.MARGIN - ar.BEYOND - 1e-9)


class Review(unittest.TestCase):
    """Cases from the review of 2026-12-10."""

    def test_weak_at_low_torque_is_not_called_a_stop_and_says_untested(self):
        r = rig(self)
        arm = r.arm
        soft = arm.to_count('wrist_flex', -0.8)
        s4 = r.bus.servos[4]

        def world(bus):              # something that gives under the confirming push, not at 35%
            if s4.limit <= ar.TORQUE['wrist_flex'] and s4.pos < soft:
                s4.pos = soft
        r.bus.world = world
        rec = ar.run(arm, None)
        self.assertEqual(rec['found']['wrist_flex']['low']['kind'], 'weak')
        self.assertTrue(any('wrist_flex low: weak' in u for u in rec['untested']), rec['untested'])
        self.assertNotIn('no stop inside', r.text())

    def test_the_gripper_closing_at_its_zero_is_not_a_problem(self):
        r = rig(self)
        r.bus.servos[6].lo = r.arm.cal['gripper']['zero_count'] - 3
        rec = ar.run(r.arm, None)
        self.assertEqual(rec['found']['gripper']['low']['kind'], 'stop')
        self.assertEqual(rec['problems'], [])

    def test_ctrl_c_against_a_stop_leaves_no_goal_past_it(self):
        r = rig(self)
        arm = r.arm
        stop = arm.to_count('wrist_flex', -1.0)
        s4 = r.bus.servos[4]
        s4.lo = stop
        pressed = []

        def world(bus):
            if s4.limit < 600 and s4.goal < stop - 40 and not pressed:
                pressed.append(True)
                raise KeyboardInterrupt
        r.bus.world = world
        with self.assertRaises(KeyboardInterrupt):
            ar.run(arm, None)
        self.assertTrue(pressed)
        self.assertEqual(s4.limit, 1000)
        self.assertLessEqual(abs(s4.goal - s4.pos), 3, 'the goal was left past the stop')

    def test_wrist_roll_held_by_its_cable_is_not_pushed(self):
        r = rig(self)
        arm = r.arm
        tight = arm.to_count('wrist_roll', -1.5)
        r.bus.servos[5].lo = tight
        rec = ar.run(arm, None)
        low = rec['found']['wrist_roll']['low']
        self.assertEqual(low['kind'], 'cable')
        deepest = min(g[5] for _, g in r.bus.goals)
        self.assertLess((tight - deepest) * pp.RAD_PER_COUNT, ar.ROLL_LAG + 0.03,
                        'the roll was pushed past where the cable held it')
        self.assertTrue(any('wrist_roll low' in p for p in rec['problems']))


class Supply(unittest.TestCase):

    def spikes(self, r, count):
        """The supply reads 4.1 V on `count` sync reads in a row, once, mid-pan."""
        serve, seen = r.bus._serve, []

        def low(sid, instr, params):
            panning = r.bus.servos[1].limit < 600
            if instr == sb.SYNC_READ and panning and len(seen) < count:
                seen.append(True)
                for sv in r.bus.servos.values():
                    sv.volts = 41
                reply = serve(sid, instr, params)
                for sv in r.bus.servos.values():
                    sv.volts = 53
                return reply
            return serve(sid, instr, params)
        r.bus._serve = low

    def test_one_low_reading_does_not_stop_the_test(self):
        r = rig(self)
        self.spikes(r, 1)
        rec = ar.run(r.arm, None)
        self.assertIn('shoulder_lift', rec['found'])

    def test_two_low_readings_stop_it_and_the_partial_map_is_saved(self):
        r = rig(self)
        self.spikes(r, 2)
        ar.FOUND.clear()
        with self.assertRaises(RuntimeError) as ctx:
            ar.run(r.arm, None)
        self.assertIn('supply down to 4.1 V', str(ctx.exception))
        self.assertIn('gripper', ar.FOUND)



class Afresh(unittest.TestCase):

    def test_the_test_looks_past_an_earlier_maps_stop(self):
        """A map says the base stops at -1.0; the clamp is gone: the sweep goes to the URDF end."""
        r = rig(self)
        arm = r.arm
        arm.lower['shoulder_pan'] = -1.0 + pp.MARGIN
        arm.setup_limits = {'shoulder_pan': (arm.lower['shoulder_pan'], arm.upper['shoulder_pan'],
                                             'range-old.yaml')}
        rec = ar.run(arm, None)
        low = rec['found']['shoulder_pan']['low']
        self.assertEqual(low['kind'], 'free')
        self.assertLess(low['rad'], arm.urdf_lower['shoulder_pan'] - pp.MARGIN + 0.01)



def full_map(r, pan_low=-1.756):
    """A complete earlier map with the clamp stopping the base at `pan_low`, made the latest."""
    arm = r.arm
    cal = sb.CALIBRATION
    cal.mkdir(parents=True, exist_ok=True)
    found = {n: {'low': {'kind': 'free', 'rad': arm.urdf_lower[n]},
                 'high': {'kind': 'free', 'rad': arm.urdf_upper[n]}} for n in arm.names}
    found['shoulder_pan']['low'] = {'kind': 'stop', 'rad': pan_low,
                                    'count': arm.to_count('shoulder_pan', pan_low)}
    (cal / 'range-old.yaml').write_text(yaml.safe_dump({
        'calibration': arm.profile['calibration']['record'],
        'zeros': {n: [arm.cal[n]['zero_count'], arm.cal[n]['direction']] for n in arm.names},
        'found': found}))
    (cal / 'range-latest.txt').write_text('range-old.yaml\n')


class Review2(unittest.TestCase):
    """Cases from the review of the range map, 2026-12-10."""

    def test_a_rerun_stopped_part_way_keeps_the_clamp(self):
        r = rig(self, answers=((r'Type go', 'go'), (r'Support the arm', ''), (r'wrist roll turns', '')))
        full_map(r)
        s1 = r.bus.servos[1]

        pressed = []

        def world(bus):              # Ctrl-C as the base sweeps toward the clamp
            if s1.limit < 600 and s1.goal < r.arm.to_count('shoulder_pan', -0.3) and not pressed:
                pressed.append(True)
                raise KeyboardInterrupt
        r.bus.world = world
        main_arm = r.arm
        with t.mock.patch.object(pp, 'Arm', lambda port: main_arm):
            ar.main(['/dev/cu.usbmodemTEST'])
        self.assertTrue(pressed)
        rec = record(r)
        self.assertNotEqual(rec, None)
        pan = rec['found']['shoulder_pan']['low']
        self.assertEqual(pan['kind'], 'stop')
        self.assertEqual(pan['carried_from'], 'range-old.yaml')
        self.assertNotIn('carried_from', rec['found']['gripper']['low'])   # measured again
        latest = (sb.CALIBRATION / 'range-latest.txt').read_text().strip()
        self.assertNotEqual(latest, 'range-old.yaml')
        r.bus.world = None
        again = pp.Arm('/dev/cu.usbmodemTEST')
        self.assertAlmostEqual(again.lower['shoulder_pan'], -1.756 + pp.SETUP_MARGIN, delta=0.002)
        self.assertIn('kept from range-old.yaml', r.text())

    def test_a_servo_that_restarts_mid_sweep_stops_the_test(self):
        r = rig(self)
        s4 = r.bus.servos[4]

        def world(bus):              # wrist flex browns out half way: its limit back to 1000
            if s4.limit == ar.TORQUE['wrist_flex'] and s4.pos < r.arm.to_count('wrist_flex', 0.5):
                s4.limit = 1000
                for sv in r.bus.servos.values():
                    sv.volts = 41
            else:
                for sv in r.bus.servos.values():
                    sv.volts = 53
        r.bus.world = world
        with self.assertRaises(RuntimeError) as ctx:
            ar.run(r.arm, None)
        self.assertIn('restarted', str(ctx.exception))
        self.assertNotIn('wrist_flex', ar.FOUND)

    def test_each_end_says_how_low_the_supply_went(self):
        r = rig(self)
        rec = ar.run(r.arm, None)
        e = rec['found']['shoulder_pan']['low']
        self.assertEqual(e['lowest_supply_v'], 5.3)
        self.assertIn(e['lowest_supply_servo'], r.arm.names)
        self.assertEqual(len(rec['zeros']), 6)

    def test_found_is_cleared_before_anything_can_stop(self):
        r = rig(self, answers=[(r'Type go', 'no')])
        ar.FOUND['gripper'] = {'low': {'kind': 'stop', 'rad': 0.0}}
        with self.assertRaises(KeyboardInterrupt):
            ar.run(r.arm, None)
        self.assertEqual(ar.FOUND, {})


class MapSanity(unittest.TestCase):

    def arm_with(self, r, found, zeros=True):
        arm = r.arm
        cal = sb.CALIBRATION
        cal.mkdir(parents=True, exist_ok=True)
        rec = {'calibration': arm.profile['calibration']['record'], 'found': found}
        if zeros:
            rec['zeros'] = {n: [arm.cal[n]['zero_count'], arm.cal[n]['direction']] for n in arm.names}
        (cal / 'range-x.yaml').write_text(yaml.safe_dump(rec))
        (cal / 'range-latest.txt').write_text('range-x.yaml\n')
        return pp.Arm('/dev/cu.usbmodemTEST')

    def test_ends_that_leave_no_room_are_not_used(self):
        r = rig(self)
        arm = self.arm_with(r, {'wrist_roll': {'low': {'kind': 'cable', 'rad': 1.14},
                                               'high': {'kind': 'cable', 'rad': 1.12}}})
        self.assertEqual(arm.setup_limits, {})
        self.assertAlmostEqual(arm.lower['wrist_roll'], arm.urdf_lower['wrist_roll'])
        self.assertIn('leaves wrist_roll no room', r.text())

    def test_a_stop_that_leaves_out_the_rest_is_warned_of(self):
        r = rig(self)
        # A stop short of where the arm rests: the map and the rest disagree.
        arm = self.arm_with(r, {'elbow_flex': {'high': {'kind': 'stop',
                                                        'rad': sb.FOLDED['elbow_flex'] - 0.05}}})
        self.assertIn('elbow_flex', arm.setup_limits)
        self.assertIn('leaves out the folded rest', r.text())

    def test_the_rest_lying_on_a_stop_the_map_found_is_not_warned_of(self):
        r = rig(self)
        # 2026-12-17: folded, the elbow rests on the stop the range test found
        # (count 3060 against 3068), inside the margin a move keeps from it.
        arm = self.arm_with(r, {'elbow_flex': {'high': {'kind': 'stop',
                                                        'rad': sb.FOLDED['elbow_flex'] + 0.012}}})
        self.assertIn('elbow_flex', arm.setup_limits)
        self.assertNotIn('leaves out', r.text())

    def test_a_map_from_another_zero_is_not_used(self):
        r = rig(self)
        zero = r.arm.cal['shoulder_pan']['zero_count']
        r.arm.cal['shoulder_pan']['zero_count'] = zero + 80     # re-zeroed since the map
        try:
            arm = self.arm_with(r, {'shoulder_pan': {'low': {'kind': 'stop', 'rad': -1.0}}})
        finally:
            r.arm.cal['shoulder_pan']['zero_count'] = zero
        self.assertEqual(arm.setup_limits, {})
        self.assertIn('another zero for shoulder_pan', r.text())

    def test_a_refusal_at_a_setup_limit_says_so(self):
        r = rig(self)
        arm = self.arm_with(r, {'shoulder_pan': {'low': {'kind': 'stop', 'rad': -1.733}}})
        with self.assertRaises(pp.kin.Unreachable) as ctx:
            arm._check_margin({'shoulder_pan': -1.75})
        self.assertIn('this setup allows', str(ctx.exception))



class Review3(unittest.TestCase):
    """Cases from the second review of the range map, 2026-12-10."""

    def rerun(self, r, world=None, forget=()):
        full_map(r)
        r.bus.world = world
        main_arm = r.arm
        argv = ['/dev/cu.usbmodemTEST'] + [f'--forget={f}' for f in forget]
        with t.mock.patch.object(pp, 'Arm', lambda port: main_arm):
            ar.main(argv)
        r.bus.world = None
        return record(r), pp.Arm('/dev/cu.usbmodemTEST')

    def test_going_weak_short_of_the_clamp_keeps_the_clamp(self):
        r = rig(self)
        s1 = r.bus.servos[1]
        drag = r.arm.to_count('shoulder_pan', -1.2)

        def world(bus):              # the base drags at -1.2 under the sweep, gives under the push
            if s1.limit <= ar.TORQUE['shoulder_pan'] and s1.pos < drag:
                s1.pos = drag
        rec, again = self.rerun(r, world)
        pan = rec['found']['shoulder_pan']['low']
        self.assertEqual(pan['kind'], 'stop')
        self.assertEqual(pan['this_run']['kind'], 'weak')
        self.assertAlmostEqual(again.lower['shoulder_pan'], -1.756 + pp.SETUP_MARGIN, delta=0.002)
        self.assertIn('kept the stop at -1.756', r.text())

    def test_sweeping_past_the_old_stop_drops_it(self):
        r = rig(self)
        rec, again = self.rerun(r)                  # no clamp on the bus: free to the end
        self.assertEqual(rec['found']['shoulder_pan']['low']['kind'], 'free')
        self.assertNotIn('shoulder_pan', again.setup_limits)
        self.assertIn('is gone: this run went past it', r.text())

    def test_a_nearer_stop_replaces_the_old_one(self):
        r = rig(self)
        r.bus.servos[1].lo = r.arm.to_count('shoulder_pan', -1.40)   # the clamp moved closer
        rec, again = self.rerun(r)
        pan = rec['found']['shoulder_pan']['low']
        self.assertEqual(pan['kind'], 'stop')
        self.assertNotIn('carried_from', pan)
        self.assertAlmostEqual(again.lower['shoulder_pan'], pan['rad'] + pp.SETUP_MARGIN, delta=0.002)

    def test_forget_drops_a_kept_end(self):
        r = rig(self)
        s1 = r.bus.servos[1]
        drag = r.arm.to_count('shoulder_pan', -1.2)

        def world(bus):              # weak at -1.2: the old stop would be kept, but forget it
            if s1.limit <= ar.TORQUE['shoulder_pan'] and s1.pos < drag:
                s1.pos = drag
        rec, again = self.rerun(r, world, forget=['shoulder_pan:low'])
        self.assertEqual(rec['found']['shoulder_pan']['low']['kind'], 'weak')
        self.assertNotIn('shoulder_pan', again.setup_limits)
        self.assertIn('forgotten (--forget)', r.text())

    def test_a_servo_limit_short_of_the_old_stop_keeps_it_and_says_untested(self):
        r = rig(self)
        lo, hi = r.arm._stored['shoulder_pan']
        r.arm._stored['shoulder_pan'] = (r.arm.to_count('shoulder_pan', -1.5), hi)
        rec, again = self.rerun(r)
        pan = rec['found']['shoulder_pan']['low']
        self.assertEqual(pan['kind'], 'stop')
        self.assertEqual(pan['this_run']['note'], 'servo limit')
        self.assertTrue(any('stored limit ends the sweep' in u for u in rec['untested']), rec['untested'])

    def test_a_restart_with_no_low_reading_is_caught_at_once(self):
        r = rig(self)
        s4 = r.bus.servos[4]
        at = r.arm.to_count('wrist_flex', -0.5)

        def world(bus):
            if s4.limit == ar.TORQUE['wrist_flex'] and s4.pos < at:
                s4.limit = 1000                      # restarted between two readings
        r.bus.world = world
        with self.assertRaises(RuntimeError) as ctx:
            ar.run(r.arm, None)
        self.assertIn('restarted', str(ctx.exception))
        deepest = min(g[4] for _, g in r.bus.goals)
        self.assertLess((at - deepest) * pp.RAD_PER_COUNT, 0.05, 'it went on sweeping at full strength')

    def test_the_confirming_push_is_gentler_than_full(self):
        r = rig(self)
        s1 = r.bus.servos[1]
        stop = r.arm.to_count('shoulder_pan', -1.733)
        s1.lo = stop
        seen = set()

        def world(bus):
            if s1.goal < stop - 10:
                seen.add(s1.limit)
        r.bus.world = world
        rec = ar.run(r.arm, None)
        self.assertEqual(rec['found']['shoulder_pan']['low']['kind'], 'stop')
        self.assertLessEqual(max(seen), ar.CONFIRM_TORQUE['shoulder_pan'])

    def test_the_supply_sagging_through_the_push_stops_it(self):
        r = rig(self)
        s4 = r.bus.servos[4]
        s4.lo = r.arm.to_count('wrist_flex', -1.0)

        def world(bus):
            pushing = s4.limit == ar.CONFIRM_TORQUE['wrist_flex']
            for sv in r.bus.servos.values():
                sv.volts = 41 if pushing else 53
        r.bus.world = world
        with self.assertRaises(RuntimeError) as ctx:
            ar.run(r.arm, None)
        self.assertIn('supply down to 4.1 V', str(ctx.exception))
        self.assertEqual(s4.limit, 1000)



class Review4(unittest.TestCase):
    """Cases from the third review, 2026-12-10."""

    rerun = Review3.rerun

    def test_a_clamp_giving_a_little_under_the_push_is_kept(self):
        r = rig(self)
        s1 = r.bus.servos[1]
        clamp = r.arm.to_count('shoulder_pan', -1.756)

        def world(bus):              # holds at the sweep's torque, gives under the push
            if s1.limit <= ar.TORQUE['shoulder_pan'] and s1.pos < clamp:
                s1.pos = clamp
        rec, again = self.rerun(r, world)
        pan = rec['found']['shoulder_pan']['low']
        self.assertEqual(pan['kind'], 'stop')
        self.assertEqual(pan['this_run']['kind'], 'weak')
        self.assertIn('shoulder_pan', again.setup_limits)

    def test_a_servo_limit_right_at_the_old_stop_keeps_it(self):
        r = rig(self)
        _, hi = r.arm._stored['shoulder_pan']
        r.arm._stored['shoulder_pan'] = (r.arm.to_count('shoulder_pan', -1.756), hi)
        rec, again = self.rerun(r)
        self.assertEqual(rec['found']['shoulder_pan']['low']['kind'], 'stop')
        self.assertIn('shoulder_pan', again.setup_limits)
        self.assertNotIn('is gone', r.text())

    def test_an_end_not_swept_drops_an_older_runs_this_run(self):
        r = rig(self)
        full_map(r)
        old = yaml.safe_load((sb.CALIBRATION / 'range-old.yaml').read_text())
        old['found']['shoulder_pan']['low']['this_run'] = {'kind': 'weak', 'rad': -1.2}
        (sb.CALIBRATION / 'range-old.yaml').write_text(yaml.safe_dump(old))
        carried, _, _ = ar.carried_over(r.arm, {'gripper': {}})
        self.assertNotIn('this_run', carried['shoulder_pan']['low'])

    def test_a_misspelt_forget_stops_before_anything_moves(self):
        r = rig(self)
        main_arm = r.arm
        with t.mock.patch.object(pp, 'Arm', lambda port: main_arm):
            with self.assertRaises(SystemExit) as ctx:
                ar.main(['/dev/cu.usbmodemTEST', '--forget', 'shoulder_pan:lo'])
        self.assertIn('not an end', str(ctx.exception))
        self.assertEqual(r.bus.goals, [])

    def test_forget_is_not_used_when_the_test_stops_before_that_end(self):
        r = rig(self)
        pressed = []

        s6 = r.bus.servos[6]

        def world(bus):              # Ctrl-C in the gripper's opening sweep, before the base
            if s6.limit < 500 and s6.goal > r.arm.to_count('gripper', 1.0) and not pressed:
                pressed.append(True)
                raise KeyboardInterrupt
        rec, again = self.rerun(r, world, forget=['shoulder_pan:low'])
        self.assertEqual(rec['found']['shoulder_pan']['low']['kind'], 'stop')
        self.assertIn('shoulder_pan', again.setup_limits)
        self.assertIn('--forget not used', r.text())

    def test_a_servo_dropping_off_the_bus_in_the_push_leaves_no_goal_past_the_clamp(self):
        r = rig(self)
        s1 = r.bus.servos[1]
        clamp = r.arm.to_count('shoulder_pan', -1.733)
        s1.lo = clamp
        serve = r.bus._serve

        def flaky(sid, instr, params):     # the elbow stops answering during the push
            pushing = s1.limit == ar.CONFIRM_TORQUE['shoulder_pan'] or getattr(r, 'gone', False)
            if pushing and instr in (si.READ, sb.SYNC_READ, si.PING):
                r.gone = True
                if instr == sb.SYNC_READ:
                    ids = [i for i in params[2:] if i != 3]
                    return serve(sid, instr, bytes(params[:2]) + bytes(ids)) if ids else b''
                if sid == 3:
                    return b''
            return serve(sid, instr, params)
        r.bus._serve = flaky
        main_arm = r.arm
        with t.mock.patch.object(pp, 'Arm', lambda port: main_arm):
            ar.main(['/dev/cu.usbmodemTEST'])
        self.assertTrue(getattr(r, 'gone', False))
        past = (s1.pos - s1.goal) * pp.RAD_PER_COUNT    # the base goes down in counts toward the clamp
        self.assertLess(past, 0.02, f'goal {s1.goal} past the base at {s1.pos} (limit {s1.limit})')



class Review5(unittest.TestCase):
    """Cases from the fourth review, 2026-12-10."""

    rerun = Review3.rerun

    def lose_pan_states(self, r, drop_goals):
        """Once the push is on, servo 1 stops answering state reads, and goal writes to it
        are lost too (`drop_goals`: the 'first' one, or 'all')."""
        s1 = r.bus.servos[1]
        serve = r.bus._serve
        r.dropped = 0

        def flaky(sid, instr, params):
            if s1.limit == ar.CONFIRM_TORQUE['shoulder_pan'] and s1.goal < s1.lo - 10:
                r.gone = True                     # the push is on: its goal is past the clamp
            if getattr(r, 'gone', False):
                params = bytes(params)
                if instr == sb.SYNC_READ:
                    ids = [i for i in params[2:] if i != 1]
                    return serve(sid, instr, params[:2] + bytes(ids)) if ids else b''
                if instr == si.READ and sid == 1 and params[1] == sb.STATE_BYTES:
                    return b''
                if instr == sb.SYNC_WRITE and params[0] == sb.REG_GOAL and \
                        (drop_goals == 'all' or r.dropped == 0):
                    size, body = params[1], params[2:]
                    kept = b''.join(body[k:k + 1 + size] for k in range(0, len(body), 1 + size)
                                    if body[k] != 1)
                    r.dropped += 1
                    return serve(sid, instr, params[:2] + kept)
            return serve(sid, instr, params)
        r.bus._serve = flaky
        s1.lo = r.arm.to_count('shoulder_pan', -1.733)
        main_arm = r.arm
        with t.mock.patch.object(pp, 'Arm', lambda port: main_arm):
            ar.main(['/dev/cu.usbmodemTEST'])
        self.assertTrue(r.gone)
        return s1

    def test_a_lost_goal_write_is_written_again_before_full_torque(self):
        r = rig(self)
        s1 = self.lose_pan_states(r, 'first')
        self.assertLess((s1.pos - s1.goal) * pp.RAD_PER_COUNT, 0.02,
                        f'goal {s1.goal} past the base at {s1.pos} (limit {s1.limit})')

    def test_a_goal_that_will_not_come_back_gets_no_full_torque(self):
        r = rig(self)
        s1 = self.lose_pan_states(r, 'all')
        self.assertEqual(s1.limit, ar.CONFIRM_TORQUE['shoulder_pan'])
        self.assertIn('left at its test torque', r.text())

    def test_a_sweep_held_by_the_clamp_just_short_of_its_goal_keeps_the_stop(self):
        r = rig(self)
        arm = r.arm
        old = arm.to_rad('shoulder_pan', arm.to_count('shoulder_pan', -1.756))
        full_map(r, pan_low=old)
        clamp = arm.to_count('shoulder_pan', old) - 1              # one count past the old reading
        r.bus.servos[1].lo = clamp
        aim = arm.to_count('shoulder_pan', arm.to_rad('shoulder_pan', clamp) - 0.015)
        _, hi = arm._stored['shoulder_pan']
        arm._stored['shoulder_pan'] = (aim - 5, hi)                 # end_of_range aims 5 counts in
        r.bus.world = None
        main_arm = r.arm
        with t.mock.patch.object(pp, 'Arm', lambda port: main_arm):
            ar.main(['/dev/cu.usbmodemTEST'])
        rec = record(r)
        self.assertEqual(rec['found']['shoulder_pan']['low']['kind'], 'stop')
        self.assertIn('shoulder_pan', pp.Arm('/dev/cu.usbmodemTEST').setup_limits)

    def test_arming_restores_a_test_torque_left_behind(self):
        r = rig(self)
        r.bus.servos[2].limit = 500
        pp.arm_with_go(r.arm, pp.show_state(r.arm))
        self.assertEqual(r.bus.servos[2].limit, 1000)
        self.assertIn('torque limit was 500', r.text())

    def left_pressing(self, r):
        """A range test cut off mid-sweep: the base held at 350 against the clamp, goal 30 counts past."""
        s1 = r.bus.servos[1]
        here = int(round(s1.pos))
        s1.lo = here
        s1.torque, s1.limit, s1.goal = 1, 350, here - 30
        return s1

    def test_arming_brings_a_pressing_goal_back_before_full_torque(self):
        r = rig(self)
        s1 = self.left_pressing(r)
        seen = []

        def world(bus):              # never full torque while the goal is past the clamp
            if s1.limit == 1000 and s1.goal < s1.lo - 2:
                seen.append((s1.goal, s1.lo))
        r.bus.world = world
        pp.arm_with_go(r.arm, pp.show_state(r.arm))
        self.assertEqual(s1.limit, 1000)
        self.assertLessEqual(abs(s1.goal - s1.lo), 2)
        self.assertEqual(seen, [])

    def test_arming_leaves_the_torque_low_if_the_goal_will_not_come_back(self):
        r = rig(self)
        s1 = self.left_pressing(r)
        serve = r.bus._serve

        def lossy(sid, instr, params):          # goal writes never reach servo 1
            params = bytes(params)
            if instr == sb.SYNC_WRITE and params[0] == sb.REG_GOAL:
                size, body = params[1], params[2:]
                params = params[:2] + b''.join(body[k:k + 1 + size]
                                               for k in range(0, len(body), 1 + size) if body[k] != 1)
            return serve(sid, instr, params)
        r.bus._serve = lossy
        pp.arm_with_go(r.arm, pp.show_state(r.arm))
        self.assertEqual(s1.limit, 350)
        self.assertIn('stays at torque limit 350', r.text())



class Rezero(unittest.TestCase):

    def test_a_map_follows_a_new_zero_through_its_counts(self):
        """2026-12-10: pan zero 2200 -> 2032; the clamp stays at count 1070."""
        r = rig(self)
        full_map(r, pan_low=r.arm.to_rad('shoulder_pan', 1070))
        rec = yaml.safe_load((sb.CALIBRATION / 'range-old.yaml').read_text())
        rec.pop('zeros')                                   # like the real map: none stored
        rec['found']['shoulder_pan']['low']['rad'] = -9.0  # an angle from another zero: ignored
        for sides in rec['found'].values():
            for e in sides.values():
                e.setdefault('count', 2000)
        rec['found']['shoulder_pan']['high']['count'] = 4000
        (sb.CALIBRATION / 'range-old.yaml').write_text(yaml.safe_dump(rec))
        arm = pp.Arm('/dev/cu.usbmodemTEST')
        self.assertAlmostEqual(arm.to_count('shoulder_pan', arm.lower['shoulder_pan'] - pp.SETUP_MARGIN),
                               1070, delta=1)


if __name__ == '__main__':
    unittest.main()
