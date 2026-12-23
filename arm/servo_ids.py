#!/usr/bin/env python3
# Copyright 2026 3VN Systems
# SPDX-License-Identifier: Apache-2.0
"""
Give an SO-101's servos their bus ids, one servo at a time.

Every STS3215 leaves the factory as id 1. Chained together, six of them
all answer to id 1 at once and their replies collide: the bus reads as
noise at id 1 and silence everywhere else, and nothing can calibrate or
drive the arm. Each servo has to be renumbered while it is ALONE on the
bus, so this tool asks for one servo at a time and refuses to write if
it can hear more than one.

    python3 scripts/servo_ids.py scan  PORT        # who answers, and cleanly?
    python3 scripts/servo_ids.py setup PORT        # walk through ids 1..6
    python3 scripts/servo_ids.py set   PORT NEW_ID # renumber the one servo present
    python3 scripts/servo_ids.py check PORT        # all six: position, volts, temp

PORT is a serial device (/dev/cu.usbmodem... on a Mac, /dev/ttyACM0 on
Linux, COM3 on Windows) or tcp:HOST:PORT for the simulated bus (`make
fake-bus`). Left out, the only board plugged in is used. Needs pyserial
for a serial device.

What it writes: torque off, the EEPROM lock open, the new id, the lock
shut again. Nothing else. It never enables torque or sends a goal, so no
servo moves.
"""

import argparse
import pathlib
import re
import socket
import sys
import time

BAUD = 1_000_000
PROFILE = (pathlib.Path(__file__).resolve().parent.parent /
           'src/threevn_robot_description/config/so101_follower.yaml')

PING, READ, WRITE = 0x01, 0x02, 0x03
REG_ID, REG_TORQUE, REG_LOCK = 5, 40, 55
REG_POSITION, REG_VOLTAGE, REG_TEMPERATURE = 56, 62, 63
MAX_ID = 253


#: Where a USB servo board appears under /dev: macOS names it cu.usbmodem*,
#: Linux ttyACM* (CDC boards like the Waveshare one) or ttyUSB* (CH340 ones).
PORT_PATTERNS = ('cu.usbmodem*', 'ttyACM*', 'ttyUSB*')


def find_ports(dev=pathlib.Path('/dev')):
    """
    Every serial device that could be the servo board, on any OS. /dev on
    macOS and Linux; where there is no /dev (Windows) or nothing matched,
    pyserial's list of USB ports (COM3 and the like), if it is installed.
    """
    found = sorted(str(p) for pattern in PORT_PATTERNS for p in dev.glob(pattern))
    if found:
        return found
    try:
        from serial.tools import list_ports  # noqa: PLC0415
    except ImportError:
        return []
    return sorted(p.device for p in list_ports.comports() if p.vid is not None)


def the_port(port=None, hint=''):
    """`port` if given, else the one board plugged in; exits if none or several."""
    if port:
        return port
    found = find_ports()
    if len(found) != 1:
        sys.exit(f'Give the serial port: found {found or "none"}.{hint}')
    return found[0]


def encode(servo_id, instruction, params=()):
    body = [servo_id, len(params) + 2, instruction, *params]
    return bytes([0xFF, 0xFF, *body, (~sum(body)) & 0xFF])


def parse(data):
    """The replies in `data`, as [(id, error, params)], plus how many bytes
    were noise: anything that is not a whole packet with a good checksum.
    Two servos answering at once leave noise; one alone leaves none."""
    replies, noise, i = [], 0, 0
    while i < len(data):
        if data[i] != 0xFF or i + 1 >= len(data) or data[i + 1] != 0xFF:
            noise += 1
            i += 1
            continue
        if i + 4 > len(data):
            noise += len(data) - i
            break
        if data[i + 2] == 0xFF:          # a third FF: the header starts one later
            noise += 1
            i += 1
            continue
        length = data[i + 3]
        end = i + 4 + length
        packet = data[i:end]
        if length < 2 or end > len(data) or (~sum(packet[2:-1])) & 0xFF != packet[-1]:
            noise += 2
            i += 2
            continue
        replies.append((packet[2], packet[4], bytes(packet[5:-1])))
        i = end
    return replies, noise


class Link:
    """A serial port or a TCP socket: write a request, collect what comes back."""

    def __init__(self, port):
        if port.startswith('tcp:'):
            _, host, tcp_port = port.split(':')
            self.sock = socket.create_connection((host, int(tcp_port)), timeout=2)
            self.sock.settimeout(0.005)
            self.serial = None
        else:
            try:
                import serial  # noqa: PLC0415
            except ImportError:
                sys.exit('This needs pyserial: python3 -m pip install pyserial')
            self.serial = serial.Serial(port, BAUD, timeout=0)
            self.sock = None

    def _read(self):
        if self.serial:
            return self.serial.read(512)
        try:
            return self.sock.recv(512)
        except (socket.timeout, BlockingIOError):
            return b''

    def transact(self, packet, wait=0.03):
        """Send one packet; return everything heard for `wait` seconds after."""
        while self._read():
            pass                          # drop anything left over
        (self.serial.write if self.serial else self.sock.sendall)(packet)
        data, end = b'', time.monotonic() + wait
        while time.monotonic() < end:
            data += self._read()
            time.sleep(0.001)
        return data

    def close(self):
        (self.serial or self.sock).close()


def joints():
    """[(name, id)] from the profile, in its order."""
    text = PROFILE.read_text()
    found = re.findall(r'^  (\w+):\s*\{servo: \w+, id: (\d+),', text, re.M)
    return [(n, int(i)) for n, i in found]


def ask(link, servo_id, tries=3):
    """'clean' if every ping got exactly one good reply from servo_id,
    'collision' if any came back as noise, else 'silent'."""
    clean = 0
    for _ in range(tries):
        replies, noise = parse(link.transact(encode(servo_id, PING)))
        if noise or len(replies) > 1:
            return 'collision'
        if replies and replies[0][0] == servo_id:
            clean += 1
    return 'clean' if clean == tries else ('silent' if clean == 0 else 'collision')


def read(link, servo_id, address, size):
    replies, noise = parse(link.transact(encode(servo_id, READ, (address, size))))
    if noise or len(replies) != 1 or replies[0][0] != servo_id or len(replies[0][2]) != size:
        return None
    return int.from_bytes(replies[0][2], 'little')


def write(link, servo_id, address, value):
    replies, noise = parse(link.transact(encode(servo_id, WRITE, (address, value))))
    return not noise and len(replies) == 1 and replies[0][0] == servo_id and replies[0][1] == 0


def scan(link, quick=False):
    """{id: 'clean' | 'collision'} for every id that answers at all."""
    heard = {}
    for servo_id in range(1, MAX_ID + 1):
        replies, noise = parse(link.transact(encode(servo_id, PING), wait=0.01))
        if replies or noise:
            heard[servo_id] = ask(link, servo_id)
            if quick and len(heard) > 1:
                break
    return heard


def health(link, servo_id):
    pos = read(link, servo_id, REG_POSITION, 2)
    volts = read(link, servo_id, REG_VOLTAGE, 1)
    temp = read(link, servo_id, REG_TEMPERATURE, 1)
    return (f'position {pos if pos is not None else "?"}, '
            f'{volts / 10 if volts is not None else "?"} V, '
            f'{temp if temp is not None else "?"} °C')


def renumber(link, new_id):
    """Give the one servo on the bus `new_id`. Returns (ok, message)."""
    heard = scan(link)
    if not heard:
        return False, 'No servo answers. Is it plugged in, and the board powered?'
    if len(heard) > 1 or 'collision' in heard.values():
        return False, (f'More than one servo is on the bus (heard {describe(heard)}). '
                       'Unplug all but one and try again.')
    old = next(iter(heard))
    if old == new_id:
        return True, f'Already id {new_id}: {health(link, new_id)}.'
    if not (write(link, old, REG_TORQUE, 0) and write(link, old, REG_LOCK, 0)):
        return False, f'The servo at id {old} did not accept the write.'
    # Its reply to this one may come from either id, depending on when it
    # renumbers itself, so the reply is not the test: the pings below are.
    link.transact(encode(old, WRITE, (REG_ID, new_id)))
    time.sleep(0.05)
    write(link, new_id, REG_LOCK, 1)
    if ask(link, new_id) != 'clean' or ask(link, old) != 'silent':
        return False, f'Wrote id {new_id}, but it does not answer there. Power-cycle and scan.'
    return True, f'id {old} -> {new_id}: {health(link, new_id)}.'


def describe(heard):
    return ', '.join(f'{i}{"" if s == "clean" else " (garbled: several servos share it)"}'
                     for i, s in heard.items()) or 'nothing'


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    p.add_argument('command', choices=['scan', 'setup', 'set', 'check'])
    p.add_argument('port', nargs='?', help='default: the only board plugged in')
    p.add_argument('new_id', nargs='?', type=int)
    a = p.parse_args(argv)
    a.port = the_port(a.port)
    link = Link(a.port)
    try:
        if a.command == 'scan':
            print('Answering:', describe(scan(link)))
        elif a.command == 'set':
            if not a.new_id or not 1 <= a.new_id <= MAX_ID:
                p.error('set needs a NEW_ID from 1 to 253')
            ok, msg = renumber(link, a.new_id)
            print(msg)
            return 0 if ok else 1
        elif a.command == 'check':
            bad = 0
            for name, servo_id in joints():
                state = ask(link, servo_id)
                print(f'  {name:14} id {servo_id}  {state:9} '
                      f'{health(link, servo_id) if state == "clean" else ""}')
                bad += state != 'clean'
            print('All six answer.' if not bad else f'{bad} servo(s) need attention.')
            return 1 if bad else 0
        else:  # setup
            print('Each servo is numbered alone. Keep the board powered; plug in\n'
                  'ONE servo cable at a time, as asked. Ctrl-C stops.\n')
            for name, servo_id in joints():
                while True:
                    input(f'Plug in ONLY the {name} servo (it becomes id {servo_id}), then press Enter. ')
                    ok, msg = renumber(link, servo_id)
                    print('  ' + msg)
                    if ok:
                        break
                print(f'  Now unplug {name}.\n')
            print('Done. Chain all six together again, then run:\n'
                  f'  python3 scripts/servo_ids.py check {a.port}')
        return 0
    finally:
        link.close()


if __name__ == '__main__':
    sys.exit(main())
