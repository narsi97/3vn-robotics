#!/usr/bin/env python3
# Copyright 2026 3VN Systems
# SPDX-License-Identifier: Apache-2.0
"""
The real SO-101's servo bus, simulated on the Mac, behind a serial port.

The rehearsal for the first real `make robot`. The real run is

    arm  --USB-->  /dev/cu.usbmodem...  <--  make serial-relay  <--tcp 6560--  container

and this takes the arm's place and nothing else's: it opens a
pseudo-terminal, a serial device in /dev like the USB adapter's, and
answers the servo protocol on it. The relay opens that device exactly as
it opens the real one, and the container reaches it through
host.docker.internal:6560 exactly as it will reach the arm. Every piece
of the real path runs except the six servos.

    python3 scripts/fake_arm.py                 # prints the device to relay
    make fake-arm                               # the same, in this repo's venv

It is not `make fake-bus`. That one runs in the container, on the far
side of no relay, and is a factory-fresh arm: every servo at 2048, no
limits. This one is THIS arm, as the first sessions measured it
(December 2026, PR #39):

  * it starts folded at its rest, the counts the real servos read there,
    with the shoulder lift past the description's limit, on its own stop
  * each servo keeps the EEPROM position limits scripts/servo_limits.py
    wrote, and clamps every goal to them
  * writing a goal powers a limp servo, as the STS3215 does
  * the lift and elbow sag a little below their goal under gravity, and
    the lift and the wrist stop where the real ones rest on their stops
  * each servo's position gains are LeRobot's (P 16, D 32, I 0), the
    EEPROM lock is shut, and a gain written with it shut lasts until
    power-off (RAM only); the sag scales with 16 / P, so a higher P
    holds closer to the goal
  * a reply goes missing now and then (--drop), the supply can dip
    (--dip), a servo can carry the 5 V supply's voltage flag (--flag)

Stdlib only: no ROS, no pyserial. It writes nothing anywhere but the
terminal, and it never touches a real serial port.

When it stops (Ctrl-C) it prints what it saw: whether torque ever came on
with a goal away from where the servo was (a jump), the fastest any goal
moved, and how many replies it dropped.
"""

import argparse
import math
import os
import random
import select
import signal
import sys
import time
import tty

INSTR_PING, INSTR_READ, INSTR_WRITE = 0x01, 0x02, 0x03
INSTR_SYNC_READ, INSTR_SYNC_WRITE = 0x82, 0x83
BROADCAST = 0xFE

REG_ID, REG_MIN, REG_MAX, REG_MODE = 5, 9, 11, 33
REG_TORQUE, REG_GOAL, REG_SPEED, REG_TORQUE_LIMIT = 40, 42, 46, 48
REG_POSITION, REG_PRESENT_SPEED, REG_LOAD, REG_VOLTS, REG_TEMP = 56, 58, 60, 62, 63
# Position gains (EEPROM area) and the EEPROM lock. As the real servos
# read on 2026-12-12: LeRobot's so_follower configure() values.
REG_P, REG_D, REG_I, REG_LOCK = 21, 22, 23, 55
GAINS = {REG_P: 16, REG_D: 32, REG_I: 0}

COUNTS = 4096
RAD_PER_COUNT = 2 * math.pi / COUNTS

# The arm folded at its rest, limp, as its servos read it on 2026-12-17
# with the wrist camera mount on (scripts/so101_bus.py FOLDED; the pan
# straight ahead, where the fold turns it): the lift and the elbow sit on
# their own stops.
FOLDED = {1: 2032, 2: 897, 3: 3060, 4: 2935, 5: 2136, 6: 2085}
# Registers 9 and 11 as scripts/servo_limits.py left them (the range map
# of 2026-12-10 records them).
LIMITS = {1: (761, 3472), 2: (862, 3246), 3: (915, 3159), 4: (881, 3162),
          5: (0, 4095), 6: (1912, 3204)}
NAMES = {1: 'shoulder_pan', 2: 'shoulder_lift', 3: 'elbow_flex', 4: 'wrist_flex',
         5: 'wrist_roll', 6: 'gripper'}
# Counts below its goal that gravity holds a joint at, by joint, at P 16.
# Its sign is the way the arm folds. provenance: estimated, a few
# degrees, which is what the Mac's bus code allowed for (`sag` in its
# tests). Scaled by 16 / P: a stiffer servo is held off its goal less.
SAG = {2: -12, 3: 10}
# Physical stops, counts: where the arm's own parts stop a joint, torque
# or not. Folded, the lift and the elbow rest on theirs, which is why the
# rest reads what it does. (low, high); None is no stop this side.
STOPS = {2: (FOLDED[2], None), 3: (None, FOLDED[3])}


def checksum(body):
    return (~sum(body)) & 0xFF


def status(sid, error=0, data=b''):
    body = [sid, len(data) + 2, error, *data]
    return bytes([0xFF, 0xFF, *body, checksum(body)])


class Servo:
    def __init__(self, sid, position, limits):
        self.sid = sid
        self.pos = float(position)
        self.speed = 0.0
        self.load = 0.0
        self.table = bytearray(72)
        self.table[REG_ID] = sid
        self.word(REG_MIN, limits[0])
        self.word(REG_MAX, limits[1])
        self.word(REG_GOAL, 2048)        # stale: not where the shaft is
        self.word(REG_TORQUE_LIMIT, 1000)
        for address, value in GAINS.items():
            self.table[address] = value
        self.table[REG_LOCK] = 1
        self.table[REG_VOLTS] = 50
        self.table[REG_TEMP] = 27
        self.error = 0

    def word(self, address, value=None):
        if value is None:
            return self.table[address] | (self.table[address + 1] << 8)
        self.table[address:address + 2] = int(value).to_bytes(2, 'little')
        return value

    @property
    def torque(self):
        return self.table[REG_TORQUE]

    def goal(self):
        lo, hi = self.word(REG_MIN), self.word(REG_MAX)
        return min(max(self.word(REG_GOAL), lo), hi)

    def registers(self):
        self.word(REG_POSITION, min(COUNTS - 1, max(0, int(round(self.pos)))))
        speed = min(0x7FFF, int(round(abs(self.speed))))
        self.word(REG_PRESENT_SPEED, speed | (0x8000 if self.speed < 0 else 0))
        load = min(1000, int(round(abs(self.load))))
        self.word(REG_LOAD, load | (0x400 if self.load < 0 else 0))
        return self.table


class FakeArm:
    """Six STS3215s on one wire, answering packets, with a little physics."""

    VMAX = 2000.0          # counts/s: about 3 rad/s, the servo's own top speed here
    TAU = 0.05             # s: how quickly it closes on its goal
    LOAD_PER_COUNT = 8.0   # of 1000, per count it is held off its goal
    WINDOW = 0.2           # s over which the fastest goal is measured

    def __init__(self, positions=None, limits=None, drop=0.0, flag=0, seed=1,
                 clock=time.monotonic, log=print):
        positions = positions or FOLDED
        limits = limits or LIMITS
        self.servos = {i: Servo(i, positions[i], limits[i]) for i in positions}
        for s in self.servos.values():
            s.error = flag
        self.drop = drop
        self.random = random.Random(seed)
        self.clock, self.log = clock, log
        self.now = clock()
        self.started = self.now
        self.buffer = bytearray()
        self.dip = None              # (start, end, volts * 10)
        self.volts = 50
        # What the summary reports.
        self.replies = self.dropped = self.packets = 0
        self.worst_jump = (0.0, None)      # counts between goal and shaft at torque on
        self.fastest_goal = (0.0, None)    # counts/s a goal moved between two writes
        self.last_goal = {}                # sid -> [(time, count)] of recent goals written
        self.torque_log = []

    # -- time
    def advance(self):
        now = self.clock()
        h = now - self.now
        while h > 1e-9:
            step = min(h, 0.002)
            self._step(step)
            h -= step
        self.now = now
        volts = self.volts
        if self.dip and self.dip[0] <= now - self.started < self.dip[1]:
            volts = self.dip[2]
        for s in self.servos.values():
            s.table[REG_VOLTS] = volts

    def _step(self, h):
        alpha = 1 - math.exp(-h / self.TAU)
        for s in self.servos.values():
            if not s.torque:
                s.speed = s.load = 0.0
                continue
            p = s.table[REG_P] or 1
            target = s.goal() + SAG.get(s.sid, 0) * 16 / p
            move = max(-self.VMAX * h, min(self.VMAX * h, (target - s.pos) * alpha))
            low, high = STOPS.get(s.sid, (None, None))
            new = s.pos + move
            if low is not None and new < low:
                new = max(low, min(s.pos, new)) if s.pos >= low else s.pos
            if high is not None and new > high:
                new = min(high, max(s.pos, new)) if s.pos <= high else s.pos
            move = new - s.pos
            s.pos = new
            s.speed = move / h
            limit = s.word(REG_TORQUE_LIMIT)
            s.load = max(-limit, min(limit, self.LOAD_PER_COUNT * (s.goal() - s.pos)))

    # -- the wire
    def exchange(self, data):
        """Bytes from the host in; whatever the servos reply, out."""
        self.advance()
        self.buffer.extend(data)
        out = bytearray()
        for sid, instr, params in self._packets():
            self.packets += 1
            out += self._serve(sid, instr, params)
        return bytes(out)

    def _packets(self):
        b = self.buffer
        while True:
            start = b.find(b'\xff\xff')
            if start < 0:
                del b[:max(0, len(b) - 1)]
                return
            del b[:start]
            if len(b) >= 3 and b[2] == 0xFF:
                del b[:1]
                continue
            if len(b) < 4:
                return
            total = 4 + b[3]
            if b[3] < 2:
                del b[:1]
                continue
            if len(b) < total:
                return
            packet = bytes(b[:total])
            if checksum(packet[2:-1]) != packet[-1]:
                del b[:1]
                continue
            del b[:total]
            yield packet[2], packet[4], packet[5:-1]

    def _reply(self, s, data=b''):
        if self.drop and self.random.random() < self.drop:
            self.dropped += 1
            return b''
        self.replies += 1
        return status(s.sid, s.error, data)

    def _serve(self, sid, instr, params):
        if instr == INSTR_PING:
            s = self.servos.get(sid)
            return self._reply(s) if s else b''
        if instr == INSTR_READ and len(params) == 2:
            s = self.servos.get(sid)
            if not s:
                return b''
            address, size = params
            return self._reply(s, bytes(s.registers()[address:address + size]))
        if instr == INSTR_WRITE and params:
            targets = (list(self.servos.values()) if sid == BROADCAST
                       else [self.servos[sid]] if sid in self.servos else [])
            for s in targets:
                self._store(s, params[0], bytes(params[1:]))
            return self._reply(self.servos[sid]) if sid in self.servos else b''
        if instr == INSTR_SYNC_READ and len(params) >= 2:
            address, size = params[0], params[1]
            return b''.join(self._reply(self.servos[i], bytes(
                self.servos[i].registers()[address:address + size]))
                for i in params[2:] if i in self.servos)
        if instr == INSTR_SYNC_WRITE and len(params) >= 2:
            address, size = params[0], params[1]
            rows = params[2:]
            for k in range(0, len(rows) - size, size + 1):
                if rows[k] in self.servos:
                    self._store(self.servos[rows[k]], address, bytes(rows[k + 1:k + 1 + size]))
            return b''
        return b''

    def _store(self, s, address, data):
        was = s.torque
        if address in GAINS and len(data) == 1:
            s.table[address] = data[0]
            kept = 'EEPROM: it stays after power-off' if not s.table[REG_LOCK] else \
                'RAM only, gone at power-off'
            self.log(f'  servo {s.sid} {NAMES[s.sid]:13s} register {address} = {data[0]} ({kept})')
            return
        if address < 40:
            self.log(f'  !! EEPROM write to servo {s.sid}, register {address}: the real arm\'s '
                     'limits and id are not this program\'s to change')
            return
        s.table[address:address + len(data)] = data
        if address <= REG_GOAL < address + len(data):
            # Over at least a fifth of a second: two writes that arrive in
            # one TCP segment are not a goal moving infinitely fast.
            goal = s.word(REG_GOAL)
            history = self.last_goal.setdefault(s.sid, [])
            history.append((self.now, goal))
            while len(history) > 2 and self.now - history[1][0] >= self.WINDOW:
                history.pop(0)
            then, before = history[0]
            if self.now - then >= self.WINDOW:
                rate = abs(goal - before) / (self.now - then)
                if rate > self.fastest_goal[0]:
                    self.fastest_goal = (rate, s.sid)
            s.table[REG_TORQUE] = 1          # a goal write powers the servo
        if s.torque != was:
            gap = abs(s.goal() - s.pos)
            self.torque_log.append((self.now - self.started, s.sid, s.torque, gap))
            self.log(f'  {self.now - self.started:7.2f} s  servo {s.sid} {NAMES[s.sid]:13s} '
                     f'torque {"ON " if s.torque else "off"} at count {s.pos:6.0f}'
                     + (f', goal {s.goal()} ({gap:.0f} counts away)' if s.torque else ''))
            if s.torque and gap > self.worst_jump[0]:
                self.worst_jump = (gap, s.sid)

    # -- what it saw
    def summary(self):
        lines = []
        gap, sid = self.worst_jump
        on = [t for t in self.torque_log if t[2]]
        if not on:
            lines.append('torque never came on')
        else:
            word = 'NO JUMP' if gap <= 3 else 'A JUMP'
            lines.append(f'{word}: the largest gap between goal and shaft when torque came on '
                         f'was {gap:.0f} counts ({gap * RAD_PER_COUNT:.3f} rad)'
                         + (f', servo {sid}' if sid and gap > 0 else ''))
        rate, sid = self.fastest_goal
        lines.append(f'fastest goal: {rate * RAD_PER_COUNT:.2f} rad/s'
                     + (f' (servo {sid}, {NAMES[sid]})' if sid else ''))
        lines.append(f'{self.packets} packets in, {self.replies} replies out, '
                     f'{self.dropped} dropped on purpose')
        limp = [i for i, s in self.servos.items() if not s.torque]
        lines.append('torque now: ' + ('off on all six' if len(limp) == 6 else
                                       f'ON on {sorted(set(self.servos) - set(limp))}'))
        return lines


def parse_dip(text):
    """'AT:FOR:VOLTS' seconds, seconds, volts."""
    at, length, volts = (float(x) for x in text.split(':'))
    return (at, at + length, int(round(volts * 10)))


def serve(arm, master, stop):
    while not stop():
        ready, _, _ = select.select([master], [], [], 0.005)
        if not ready:
            arm.advance()
            continue
        try:
            data = os.read(master, 4096)
        except OSError:
            continue        # nobody has the device open: EIO on a macOS pty
        reply = arm.exchange(data)
        if reply:
            os.write(master, reply)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    p.add_argument('--drop', type=float, default=0.01,
                   help='share of replies that go missing (default 0.01)')
    p.add_argument('--dip', type=parse_dip, metavar='AT:FOR:VOLTS',
                   help='the supply dips to VOLTS for FOR seconds, AT seconds after start')
    p.add_argument('--flag', action='store_true',
                   help='every reply carries the input-voltage flag (0x01), as a 7.4 V servo on '
                        '5 V may')
    p.add_argument('--weak', type=int, metavar='ID',
                   help='leave this servo at a 35%% torque limit, as a range test stopped part '
                        'way does')
    p.add_argument('--seed', type=int, default=1)
    a = p.parse_args(argv)
    sys.stdout.reconfigure(line_buffering=True)

    arm = FakeArm(drop=a.drop, flag=0x01 if a.flag else 0, seed=a.seed)
    arm.dip = a.dip
    if a.weak:
        arm.servos[a.weak].word(REG_TORQUE_LIMIT, 350)
    master, slave = os.openpty()
    tty.setraw(master)
    tty.setraw(slave)
    device = os.ttyname(slave)
    here = os.path.dirname(os.path.abspath(__file__))
    relay = os.path.join(here, 'serial_relay.py')
    print(f'  fake SO-101 on {device}: six servos, folded at rest, torque off')
    print(f'  replies dropped: {a.drop:.0%}' + (f'; supply dip {a.dip}' if a.dip else ''))
    print('  in a second terminal, the relay, as for the real arm (a pty has no line speed,')
    print('  so it is opened at 115200; the bytes are the same):')
    print(f'      make serial-relay PORT={device} ARGS="--baud 115200"')
    print(f'      (or: python3 {relay} {device} --baud 115200)')
    print('  then in a third:  make robot TRANSPORT=tcp ENDPOINT=host.docker.internal:6560')
    print('  Ctrl-C stops this and prints what it saw.')

    stopping = []
    signal.signal(signal.SIGINT, lambda *_: stopping.append(1))
    signal.signal(signal.SIGTERM, lambda *_: stopping.append(1))
    try:
        serve(arm, master, lambda: bool(stopping))
    finally:
        print()
        for line in arm.summary():
            print(f'  {line}')
        os.close(master)
        os.close(slave)
    return 0


if __name__ == '__main__':
    sys.exit(main())
