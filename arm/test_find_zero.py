#!/usr/bin/env python3
"""
find_zero.py against an arm simulated in memory: positions the test sets,
as a hand would, and servos that answer READ and refuse to be written.
"""

import math
import pathlib
import sys
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
sys.path.insert(1, str(pathlib.Path(__file__).resolve().parents[1] / 'lab'))  # build_lab
import find_zero as fz  # noqa: E402
import servo_ids as si  # noqa: E402

PROFILE_TEXT = fz.PROFILE.read_text()


class HandArm:
    """Six limp servos. `pose` is what the hand holds them at; every READ
    answers from it. Any WRITE fails the test: this tool only reads."""

    def __init__(self, positions, torque=0):
        self.pose = dict(positions)
        self.torque = {i: torque for i in positions}

    def transact(self, packet, wait=0.0):
        servo_id, instr, params = packet[2], packet[4], packet[5:-1]
        if instr == si.WRITE:
            raise AssertionError(f'find_zero wrote to servo {servo_id}')
        if servo_id not in self.pose or instr != si.READ:
            return b''
        address, size = params[0], params[1]
        if address == si.REG_POSITION:
            data = self.pose[servo_id].to_bytes(2, 'little')
        elif address == si.REG_TORQUE:
            data = bytes([self.torque[servo_id]])
        else:
            data = bytes(size)
        body = [servo_id, len(data) + 2, 0, *data]
        return bytes([0xFF, 0xFF, *body, (~sum(body)) & 0xFF])


NAMES = fz.joint_ids(PROFILE_TEXT)
REST = {1: 2285, 2: 884, 3: 3061, 4: 2879, 5: 625, 6: 2055}   # the real arm, 2026-12-08


def scripted(arm, zero, turned):
    """An `ask` that poses the arm as each prompt asks: zero, then each
    joint turned in turn (and put back, so the next reads alone)."""
    order = iter([('zero', None)] + [('turn', i) for _, i in NAMES])

    def ask(_prompt):
        step, i = next(order)
        arm.pose = dict(zero)
        if step == 'turn':
            arm.pose[i] = turned[i]
    return ask


class Session(unittest.TestCase):

    def test_reads_zeros_and_directions(self):
        zero = dict(REST)
        turned = {1: 2285 + 340, 2: 884 - 340, 3: 3061 + 300, 4: 2879 - 200,
                  5: 625 + 400, 6: 2055 + 500}
        arm = HandArm(zero)
        zeros, directions, moved, _ = fz.session(arm, NAMES, {}, ask=scripted(arm, zero, turned),
                                                 say=lambda *_: None)
        self.assertEqual(zeros, {n: REST[i] for n, i in NAMES})
        self.assertEqual([directions[n] for n, _ in NAMES], [1, -1, 1, -1, 1, 1])
        self.assertEqual(moved['gripper'], 2555)

    def test_a_turn_across_the_wrap_reads_the_short_way(self):
        zero = {**REST, 5: 4000}
        turned = {i: v + 300 for i, v in zero.items()}
        turned[5] = 200                                     # 4000 -> 4095 -> 200: +296
        arm = HandArm(zero)
        _, directions, _, _ = fz.session(arm, NAMES, {}, ask=scripted(arm, zero, turned),
                                         say=lambda *_: None)
        self.assertEqual(directions['wrist_roll'], 1)

    def test_refuses_an_arm_with_torque_on(self):
        arm = HandArm(REST, torque=1)
        with self.assertRaisesRegex(RuntimeError, 'torque is on'):
            fz.session(arm, NAMES, {}, ask=lambda _: None, say=lambda *_: None)


class Arithmetic(unittest.TestCase):

    def test_wrap_delta(self):
        self.assertEqual(fz.wrap_delta(200, 4000), 296)
        self.assertEqual(fz.wrap_delta(4000, 200), -296)
        self.assertEqual(fz.wrap_delta(2100, 2000), 100)

    def test_range_inside_the_encoder_is_fine(self):
        self.assertIsNone(fz.range_problem(2048, 1, -1.91986, 1.91986))

    def test_range_across_the_wrap_is_reported(self):
        # The real shoulder_lift reads 884 at rest; were that its zero,
        # -100 degrees would need about -254 counts.
        why = fz.range_problem(884, 1, -math.radians(100), math.radians(100))
        self.assertIn('below 0', why)
        self.assertIsNone(fz.range_problem(884, -1, -math.radians(60), 0.0))


class Profile(unittest.TestCase):

    def test_follower_ids_are_the_six(self):
        self.assertEqual([i for _, i in NAMES], [1, 2, 3, 4, 5, 6])
        self.assertEqual([i for _, i in fz.joint_ids(PROFILE_TEXT, leader=True)],
                         [1, 2, 3, 4, 5, 6])

    def test_follower_update_changes_only_its_twelve_numbers(self):
        results = {n: (REST[i], -1 if i % 2 else 1) for n, i in NAMES}
        new = fz.update_profile(PROFILE_TEXT, results, '2026-12-08')
        self.assertEqual(fz.joint_ids(new), NAMES)
        # Whatever follows direction (the lift's p_gain) is kept.
        self.assertIn('shoulder_lift: {servo: sts3215, id: 2, zero_count: 884, direction: 1, '
                      'p_gain: 32}  # measured 2026-12-08', new)
        self.assertEqual(fz.leader_block(new), fz.leader_block(PROFILE_TEXT))
        joint_lines = [line for line in new.splitlines() if 'zero_count' in line]
        old_lines = [line for line in PROFILE_TEXT.splitlines() if 'zero_count' in line]
        self.assertEqual(sum(a != b for a, b in zip(old_lines, joint_lines)), 6)

    def test_a_whole_follower_marks_its_calibration_block(self):
        assumed = PROFILE_TEXT.replace(
            fz.yaml_block(PROFILE_TEXT, 'calibration'),
            'calibration:\n  provenance: assumed\n')
        results = {n: (REST[i], 1) for n, i in NAMES}
        new = fz.update_profile(assumed, results, '2026-12-09',
                                record='datasets/calibration/x.yaml')
        self.assertEqual(fz.yaml_block(new, 'calibration'),
                         'calibration:\n  provenance: measured\n  date: 2026-12-09\n'
                         '  record: datasets/calibration/x.yaml\n')
        self.assertIn('\nsensors:\n', new)                    # the next block survives
        part = fz.update_profile(assumed, {'gripper': (2046, 1)}, '2026-12-09')
        self.assertIn('calibration:\n  provenance: assumed\n', part)

    def test_the_next_blocks_header_comment_survives(self):
        text = ('joints:\n  a: {servo: s, id: 1, zero_count: 2048, direction: 1}\n\n'
                'calibration:\n  provenance: assumed\n\n'
                '# The camera, which follows.\nsensors:\n  camera: {}\n')
        new = fz.update_profile(text, {'a': (2100, -1)}, '2026-12-09')
        self.assertIn('calibration:\n  provenance: measured\n  date: 2026-12-09\n', new)
        self.assertIn('\n# The camera, which follows.\nsensors:\n', new)

    def test_leader_update_leaves_the_follower_alone(self):
        names = fz.joint_ids(PROFILE_TEXT, leader=True)
        new = fz.update_profile(PROFILE_TEXT, {n: (1000 + i, 1) for n, i in names},
                                '2026-12-08', leader=True)
        self.assertIn('    gripper:       {id: 6, zero_count: 1006, direction: 1}', new)
        self.assertIn('  provenance: measured  # 2026-12-08, find-zero', fz.leader_block(new))
        follower = [line for line in PROFILE_TEXT.splitlines() if '{servo:' in line]
        self.assertEqual([line for line in new.splitlines() if '{servo:' in line], follower)
        self.assertEqual(fz.yaml_block(new, 'calibration'),
                         fz.yaml_block(PROFILE_TEXT, 'calibration'))


class LabReadsIt(unittest.TestCase):
    """What find-zero writes is what the lab offers: measured only when the
    profile's calibration: block says so, exactly."""

    def setUp(self):
        import yaml  # noqa: PLC0415
        import build_lab  # noqa: PLC0415
        self.yaml, self.lab = yaml, build_lab

    def marker(self, text):
        return self.lab.profile_calibration(self.yaml.safe_load(text))

    def test_the_real_profile_is_offered_with_its_date(self):
        self.assertEqual(self.marker(PROFILE_TEXT),
                         {'provenance': 'measured', 'date': '2026-12-08'})

    def test_anything_but_measured_is_not_offered(self):
        block = fz.yaml_block(PROFILE_TEXT, 'calibration')
        for replacement in ('calibration:\n  provenance: assumed\n',
                            'calibration:\n  provenance: Measured\n',
                            'calibration: measured\n', ''):
            self.assertIsNone(self.marker(PROFILE_TEXT.replace(block, replacement)), replacement)

    def test_what_find_zero_writes_the_lab_offers(self):
        assumed = PROFILE_TEXT.replace(fz.yaml_block(PROFILE_TEXT, 'calibration'),
                                       'calibration:\n  provenance: assumed\n')
        new = fz.update_profile(assumed, {n: (REST[i], 1) for n, i in NAMES}, '2027-01-02')
        self.assertEqual(self.marker(new), {'provenance': 'measured', 'date': '2027-01-02'})


if __name__ == '__main__':
    unittest.main(verbosity=1)
