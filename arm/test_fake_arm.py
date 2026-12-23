#!/usr/bin/env python3
"""
fake_arm.py, packet by packet, on a clock the test turns.

The rehearsal is only as good as the fake is like the arm: these check
the things the real servos were seen to do (PR #39) and the ones the
plugin is tested against -- a goal write powers a limp servo, goals stop
at the EEPROM limits, the folded lift sits on its stop, EEPROM is never
written -- and that its summary says JUMP when there was one.
"""

import pathlib
import sys
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import fake_arm as fa  # noqa: E402


def packet(sid, instr, *params):
    body = [sid, len(params) + 2, instr, *params]
    return bytes([0xFF, 0xFF, *body, fa.checksum(body)])


def replies(data):
    """[(id, error, payload)] from a run of status packets."""
    out, i = [], 0
    while i + 4 <= len(data):
        assert data[i:i + 2] == b'\xff\xff', data[i:]
        sid, length, error = data[i + 2], data[i + 3], data[i + 4]
        out.append((sid, error, data[i + 5:i + 3 + length]))
        assert fa.checksum(data[i + 2:i + 3 + length]) == data[i + 3 + length]
        i += 4 + length
    return out


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


class FakeArmTest(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.logged = []
        self.arm = fa.FakeArm(clock=self.clock, log=self.logged.append)

    def run_for(self, seconds):
        self.clock.t += seconds
        self.arm.advance()

    def position(self, sid):
        (_, _, data), = replies(self.arm.exchange(packet(sid, fa.INSTR_READ, fa.REG_POSITION, 2)))
        return data[0] | (data[1] << 8)

    def write_goal(self, sid, count):
        return self.arm.exchange(packet(sid, fa.INSTR_WRITE, fa.REG_GOAL,
                                        count & 0xFF, count >> 8))

    def test_it_starts_folded_limp_and_answers_a_ping(self):
        self.assertEqual(replies(self.arm.exchange(packet(1, fa.INSTR_PING))), [(1, 0, b'')])
        for sid, count in fa.FOLDED.items():
            self.assertEqual(self.position(sid), count)
            self.assertEqual(self.arm.servos[sid].torque, 0)

    def test_a_sync_read_answers_every_servo_in_order(self):
        got = replies(self.arm.exchange(packet(fa.BROADCAST, fa.INSTR_SYNC_READ,
                                               fa.REG_POSITION, 8, 1, 2, 3, 4, 5, 6)))
        self.assertEqual([sid for sid, _, _ in got], [1, 2, 3, 4, 5, 6])
        self.assertTrue(all(len(data) == 8 for _, _, data in got))

    def test_the_eeprom_limits_read_back_as_the_real_arms(self):
        (_, _, data), = replies(self.arm.exchange(packet(2, fa.INSTR_READ, fa.REG_MIN, 4)))
        self.assertEqual((data[0] | data[1] << 8, data[2] | data[3] << 8), fa.LIMITS[2])

    def test_writing_a_goal_powers_a_limp_servo_and_it_moves(self):
        self.write_goal(1, 2400)
        self.assertEqual(self.arm.servos[1].torque, 1)
        self.run_for(2.0)
        self.assertAlmostEqual(self.position(1), 2400, delta=2)

    def test_a_goal_past_the_eeprom_limit_stops_at_it(self):
        self.write_goal(1, 100)
        self.run_for(3.0)
        self.assertAlmostEqual(self.position(1), fa.LIMITS[1][0], delta=2)

    def test_the_folded_lift_stays_on_its_stop_held_where_it_is(self):
        """Holding the rest: the sag pushes into the stop, and the stop wins."""
        self.write_goal(2, fa.FOLDED[2])
        self.run_for(1.0)
        self.assertEqual(self.position(2), fa.FOLDED[2])

    def test_the_eeprom_is_never_written(self):
        self.arm.exchange(packet(1, fa.INSTR_WRITE, fa.REG_MIN, 0, 0))
        self.assertEqual(self.arm.servos[1].word(fa.REG_MIN), fa.LIMITS[1][0])
        self.assertTrue(any('EEPROM' in line for line in self.logged))

    def test_torque_on_where_the_shaft_is_is_no_jump(self):
        for sid, count in fa.FOLDED.items():
            self.write_goal(sid, count)
        self.assertTrue(self.arm.summary()[0].startswith('NO JUMP'))

    def test_torque_on_at_a_stale_goal_is_a_jump(self):
        """The STS3215 keeps its last goal; enabling torque alone goes there."""
        self.arm.exchange(packet(3, fa.INSTR_WRITE, fa.REG_TORQUE, 1))
        self.assertTrue(self.arm.summary()[0].startswith('A JUMP'), self.arm.summary())

    def test_dropped_replies_are_counted_and_the_rest_answered(self):
        arm = fa.FakeArm(clock=self.clock, log=self.logged.append, drop=0.5, seed=3)
        answered = sum(len(replies(arm.exchange(packet(1, fa.INSTR_PING)))) for _ in range(200))
        self.assertEqual(answered + arm.dropped, 200)
        self.assertTrue(50 < arm.dropped < 150)

    def test_the_voltage_flag_is_in_every_reply(self):
        arm = fa.FakeArm(clock=self.clock, log=self.logged.append, flag=0x01)
        self.assertEqual(replies(arm.exchange(packet(4, fa.INSTR_PING)))[0][1], 0x01)

    def test_a_dip_lowers_the_supply_for_its_window_only(self):
        self.arm.dip = fa.parse_dip('1:0.5:4.0')
        volts = []
        for _ in range(4):
            self.run_for(0.5)
            volts.append(self.arm.servos[1].table[fa.REG_VOLTS])
        self.assertEqual(volts, [50, 40, 50, 50])

    def test_a_packet_split_across_reads_is_still_one_packet(self):
        whole = packet(5, fa.INSTR_PING)
        self.assertEqual(self.arm.exchange(whole[:3]), b'')
        self.assertEqual(len(replies(self.arm.exchange(whole[3:]))), 1)

    def test_a_corrupt_packet_gets_no_reply(self):
        bad = bytearray(packet(5, fa.INSTR_PING))
        bad[-1] ^= 0xFF
        self.assertEqual(self.arm.exchange(bytes(bad)), b'')


if __name__ == '__main__':
    unittest.main()
