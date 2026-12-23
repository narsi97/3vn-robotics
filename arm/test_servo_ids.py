#!/usr/bin/env python3
"""
servo_ids.py against a bus simulated in memory, including the case that
stops a new arm: several servos still at the factory id, all answering.
"""

import pathlib
import sys
import tempfile
import unittest
from unittest import mock

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import servo_ids as si  # noqa: E402


class FakeBus:
    """Servos as register tables. Every servo whose id matches answers;
    two or more at once are OR'd together on the wire, as a collision is."""

    def __init__(self, *ids):
        self.servos = []
        for i in ids:
            t = bytearray(70)
            t[si.REG_ID], t[si.REG_LOCK], t[si.REG_VOLTAGE], t[si.REG_TEMPERATURE] = i, 1, 120, 30
            t[si.REG_POSITION], t[si.REG_POSITION + 1] = 0x00, 0x08
            self.servos.append(t)
        self.writes = []

    def transact(self, packet, wait=0.0):
        servo_id, instr, params = packet[2], packet[4], packet[5:-1]
        answers = []
        for t in self.servos:
            if t[si.REG_ID] != servo_id:
                continue
            data = b''
            if instr == si.READ:
                data = bytes(t[params[0]:params[0] + params[1]])
            elif instr == si.WRITE:
                self.writes.append((servo_id, params[0], params[1]))
                if params[0] != si.REG_ID or t[si.REG_LOCK] == 0:
                    t[params[0]] = params[1]
            # A real STS3215 answers an id write from its NEW id. Each
            # servo's position differs a little, so collided replies garble.
            body = [t[si.REG_ID], len(data) + 2, 0, *data]
            answers.append(bytes([0xFF, 0xFF, *body, (~sum(body)) & 0xFF]))
            t[si.REG_POSITION] = (t[si.REG_POSITION] + 37) & 0xFF
        if len(answers) <= 1:
            return answers[0] if answers else b''
        # Overlapping on one wire: bits merge and bytes drop.
        out = bytearray()
        for k in range(max(map(len, answers))):
            b = 0
            for a in answers:
                b |= a[k] if k < len(a) else 0
            out.append(b)
        return bytes(out[1:])


class Parse(unittest.TestCase):
    def test_clean_reply(self):
        replies, noise = si.parse(bytes.fromhex('ffff010400eb010e'))
        self.assertEqual(replies, [(1, 0, bytes([0xEB, 0x01]))])
        self.assertEqual(noise, 0)

    def test_garbled_replies_from_a_real_arm_are_noise(self):
        # What six factory-fresh servos sent back to a ping at id 1.
        # The last looks whole but its checksum is wrong.
        for hexed in ('ff4020fc', '2010fc', 'feff010200fc', '40107d0338ff', 'ffff010400eb01b4'):
            replies, noise = si.parse(bytes.fromhex(hexed))
            self.assertTrue(noise, hexed)


class Renumber(unittest.TestCase):
    def test_factory_arm_reads_as_a_collision(self):
        heard = si.scan(FakeBus(1, 1, 1, 1, 1, 1))
        self.assertEqual(heard, {1: 'collision'})

    def test_refuses_to_write_with_more_than_one_servo(self):
        for bus in (FakeBus(1, 1), FakeBus(1, 2)):
            ok, msg = si.renumber(bus, 3)
            self.assertFalse(ok)
            self.assertIn('More than one', msg)
            self.assertEqual(bus.writes, [])

    def test_renumbers_one_servo_and_locks_it(self):
        bus = FakeBus(1)
        ok, msg = si.renumber(bus, 4)
        self.assertTrue(ok, msg)
        self.assertEqual(bus.servos[0][si.REG_ID], 4)
        self.assertEqual(bus.servos[0][si.REG_LOCK], 1)
        self.assertEqual(si.scan(bus), {4: 'clean'})
        # Never torque on, never a goal.
        self.assertNotIn((1, si.REG_TORQUE, 1), bus.writes)
        self.assertFalse(any(w[1] == 42 for w in bus.writes))

    def test_already_numbered_writes_nothing(self):
        bus = FakeBus(1)
        ok, _ = si.renumber(bus, 1)
        self.assertTrue(ok)
        self.assertEqual(bus.writes, [])

    def test_nothing_plugged_in(self):
        ok, msg = si.renumber(FakeBus(), 2)
        self.assertFalse(ok)
        self.assertIn('No servo', msg)

    def test_profile_joints_are_ids_one_to_six(self):
        self.assertEqual([i for _, i in si.joints()], [1, 2, 3, 4, 5, 6])

    def test_whole_arm_after_setup(self):
        bus = FakeBus(1)
        for _, servo_id in si.joints():
            one = FakeBus(1)
            self.assertTrue(si.renumber(one, servo_id)[0])
            bus.servos.append(one.servos[0])
        bus.servos.pop(0)
        self.assertEqual(si.scan(bus), {i: 'clean' for i in range(1, 7)})
        self.assertIn('12.0 V', si.health(bus, 3))


class FindingThePort(unittest.TestCase):
    """The board is found by its name on a Mac and on Linux, and through
    pyserial where there is no /dev (Windows)."""

    def dev(self, *names):
        d = pathlib.Path(tempfile.mkdtemp(prefix='dev_'))
        for n in names:
            (d / n).touch()
        return d

    def test_mac_and_linux_names_are_found_and_nothing_else(self):
        for name in ('cu.usbmodem5A7A', 'ttyACM0', 'ttyUSB0'):
            d = self.dev(name, 'ttyS0', 'tty.Bluetooth')
            self.assertEqual(si.find_ports(d), [str(d / name)], name)

    def test_without_a_dev_match_pyserial_lists_usb_ports(self):
        usb = mock.Mock(device='COM3', vid=0x1A86)
        builtin = mock.Mock(device='COM1', vid=None)
        fake = mock.Mock(comports=lambda: [builtin, usb])
        with mock.patch.dict(sys.modules, {'serial': mock.Mock(), 'serial.tools': mock.Mock(list_ports=fake),
                                           'serial.tools.list_ports': fake}):
            self.assertEqual(si.find_ports(self.dev()), ['COM3'])

    def test_the_port_given_wins_and_two_boards_are_refused(self):
        self.assertEqual(si.the_port('COM7'), 'COM7')
        with mock.patch.object(si, 'find_ports', return_value=['/dev/ttyACM0', '/dev/ttyACM1']), \
                self.assertRaises(SystemExit) as ctx:
            si.the_port()
        self.assertIn('ttyACM1', str(ctx.exception))
        with mock.patch.object(si, 'find_ports', return_value=['/dev/ttyACM0']):
            self.assertEqual(si.the_port(), '/dev/ttyACM0')


if __name__ == '__main__':
    unittest.main()
