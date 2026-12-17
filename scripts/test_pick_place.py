#!/usr/bin/env python3
# Copyright 2026 3VN Systems
# SPDX-License-Identifier: Apache-2.0
"""
pick_place.py against an arm and a camera simulated in memory.

The bus is simulated packet by packet: six STS3215s that check every
header, length and checksum, answer READ, WRITE and SYNC_READ, take
SYNC_WRITE goals and torque, follow their goal only while torque is on,
sag a few counts under gravity, and stop at obstacles with their load
climbing. The clock runs only while the script waits, so the script's
own RATE and SPEED apply and a minute of motion takes a second. The
camera draws a black table, a white part where a hidden homography puts
it, and the white arm outside the work area; the hand that holds the
limp arm in teach is the script's own inverse kinematics, on the hidden
truth.

    .venv-host/bin/python -I scripts/test_pick_place.py
    VERBOSE=1 .venv-host/bin/python -I scripts/test_pick_place.py   prints what the script says

Nothing here opens a serial port or a camera, or writes to datasets/.
"""

import math
import os
import pathlib
import re
import shutil
import sys
import tempfile
import types
import unittest
from unittest import mock

import cv2
import numpy as np
import yaml

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import pick_place as pp  # noqa: E402
import servo_ids as si  # noqa: E402
import so101_bus as sb  # noqa: E402

VERBOSE = bool(os.environ.get('VERBOSE'))
COUNT = 2 * math.pi / 4096
NAMES = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper']
ID = {n: i for i, n in enumerate(NAMES, 1)}
#: The real arm folded at its rest, limp (2026-12-09); the jaw at its zero, the roll at
#: count 2089, its zero until 2026-12-16 (+86.5 deg through the measured 1105).
REST = {1: 1966, 2: 885, 3: 2904, 4: 3014, 5: 2089, 6: 2046}

# The harness's own reading of the profile and the URDF: the physics below
# does not go through the code under test.
PROFILE = yaml.safe_load(pp.PROFILE.read_text())
CAL = {PROFILE['joints'][n]['id']: (PROFILE['joints'][n]['zero_count'],
                                    PROFILE['joints'][n]['direction']) for n in NAMES}
CHAIN = pp.kin.Chain(pp.URDF.read_text(), target=PROFILE['arm']['tool_frame'],
                     base=PROFILE['arm']['base_frame'])
ARGS = types.SimpleNamespace(camera=0, no_window=True, spots=5, teach=None, step=True)
CAMERA = pp.Camera           # the real class, for when a test has patched pp.Camera out


def rad(sid, count):
    zero, direction = CAL[sid]
    return direction * (count - zero) * COUNT


def count(sid, angle):
    zero, direction = CAL[sid]
    return zero + direction * angle / COUNT


def counts_of(q):
    """{id: count} for joint angles {name: rad}."""
    return {ID[n]: int(round(count(ID[n], a))) for n, a in q.items()}


def tool(pos):
    """The tool frame (the fixed jaw's tip) for servo positions {id: count}."""
    return CHAIN.pose([rad(i, pos[i]) for i in range(1, 6)])


def pinch(pos):
    t = tool(pos)
    return t[:3, 3] + t[:3, :3] @ pp.PINCH


# ------------------------------------------------------------ the fakes

class Clock:
    """Stands in for the time module inside pick_place: time passes only when the script waits."""

    def __init__(self):
        self.now = 1000.0
        self.bus = None

    def monotonic(self):
        return self.now

    def sleep(self, seconds):
        self.advance(seconds)

    def advance(self, seconds):
        if seconds <= 0:
            return
        if self.bus is None:
            self.now += seconds
        else:
            self.bus.advance(seconds)


class Servo:
    def __init__(self, sid, position):
        self.sid = sid
        self.pos = float(position)   # where it is, counts
        self.goal = 2048             # stale: torque on without a goal written first jumps here
        self.torque = 0
        self.limit = 1000            # torque limit, of 1000
        self.volts, self.temp = 53, 25
        self.speed = self.load = 0.0
        self.lo = self.hi = None     # an obstacle: counts this joint cannot pass
        self.reading = None          # if set, what register 56 reports instead of the position
        self.sag = 0.0               # counts gravity adds to where it settles (signed)
        self.p, self.lock = 16, 1    # position P gain (LeRobot's) and the EEPROM lock, shut


class FakeBus:
    """
    Six STS3215s on one wire, in place of servo_ids.Link, at the packet level.

    READ, WRITE, SYNC_READ and SYNC_WRITE are served from each servo's
    state, every packet checked. With torque off a servo stays where the
    hand left it, whatever its goal; with torque on it closes on its goal
    (first order, time constant `tau`, at most VMAX), offset by `sag`
    counts of gravity on the lift and the elbow the way that lowers the
    jaw, and stops at an obstacle with its load climbing with the error.
    """

    TAU = 0.05            # s
    VMAX = 2000.0         # counts/s: about 3 rad/s
    STEP = 0.005          # s per physics step
    LOAD_PER_COUNT = 8.0  # of 1000 per count of error: 95% at about 0.18 rad

    def __init__(self, clock, positions=None, sag=0, tau=TAU):
        self.clock = clock
        clock.bus = self
        self.servos = {i: Servo(i, c) for i, c in (positions or REST).items()}
        self.sag, self.tau = sag, tau
        self.serial, self.sock = self, None   # pick_place sync-writes with link.serial.write
        self.packets = []      # (time, packet): everything sent
        self.goals = []        # (time, {id: goal}) per goal sync write
        self.torques = []      # (time, {id: 0|1}) per torque sync write
        self.writes = []       # (time, id, address, value) per WRITE
        self.floor = None      # m: the jaw tip cannot be pushed below this
        self.world = None      # called after every physics step
        self.deaf = set()      # ids that miss sync reads
        self.closed = False
        self._update_sag()

    # -- the wire
    def _unpack(self, packet):
        p = bytes(packet)
        if len(p) < 6 or p[:2] != b'\xff\xff':
            raise AssertionError(f'not a packet: {p.hex()}')
        if p[3] != len(p) - 4:
            raise AssertionError(f'length byte {p[3]} in a {len(p)}-byte packet: {p.hex()}')
        if (~sum(p[2:-1])) & 0xFF != p[-1]:
            raise AssertionError(f'bad checksum: {p.hex()}')
        self.packets.append((self.clock.now, p))
        return p[2], p[4], p[5:-1]

    def write(self, packet):
        """link.serial.write: no reply is read (a broadcast gets none)."""
        if self.closed:
            raise AssertionError('write after close')
        sid, instr, params = self._unpack(packet)
        self._serve(sid, instr, params)
        return len(packet)

    def transact(self, packet, wait=0.03):
        if self.closed:
            raise AssertionError('transact after close')
        sid, instr, params = self._unpack(packet)
        reply = self._serve(sid, instr, params)   # the state when the request arrives
        self.clock.advance(wait)                   # the host listens this long
        return reply

    def close(self):
        self.closed = True

    @staticmethod
    def _status(sid, data=b''):
        body = [sid, len(data) + 2, 0, *data]
        return bytes([0xFF, 0xFF, *body, (~sum(body)) & 0xFF])

    def _serve(self, sid, instr, params):
        if instr == si.PING:
            return self._status(sid) if sid in self.servos else b''
        if instr == si.READ:
            if len(params) != 2:
                raise AssertionError(f'READ with {len(params)} parameters')
            s = self.servos.get(sid)
            return self._status(sid, self._registers(s)[params[0]:params[0] + params[1]]) if s else b''
        if instr == si.WRITE:
            address, data = params[0], bytes(params[1:])
            targets = (list(self.servos.values()) if sid == sb.BROADCAST
                       else [self.servos[sid]] if sid in self.servos else [])
            for s in targets:
                self._store(s, address, data)
                self.writes.append((self.clock.now, s.sid, address, int.from_bytes(data, 'little')))
            return self._status(sid) if sid in self.servos else b''
        if instr == sb.SYNC_READ:
            if sid != sb.BROADCAST:
                raise AssertionError('SYNC_READ not broadcast')
            address, size = params[0], params[1]
            return b''.join(self._status(i, self._registers(self.servos[i])[address:address + size])
                            for i in params[2:] if i in self.servos and i not in self.deaf)
        if instr == sb.SYNC_WRITE:
            if sid != sb.BROADCAST:
                raise AssertionError('SYNC_WRITE not broadcast')
            address, size, rows = params[0], params[1], bytes(params[2:])
            if size < 1 or len(rows) % (size + 1):
                raise AssertionError(f'SYNC_WRITE rows of {len(rows)} bytes for {size}-byte values')
            values = {}
            for k in range(0, len(rows), size + 1):
                i, data = rows[k], rows[k + 1:k + 1 + size]
                if i in self.servos:
                    self._store(self.servos[i], address, data)
                    values[i] = int.from_bytes(data, 'little')
            if address == sb.REG_GOAL:
                self.goals.append((self.clock.now, values))
            elif address == sb.REG_TORQUE:
                self.torques.append((self.clock.now, values))
            self._update_sag()
            return b''
        raise AssertionError(f'unexpected instruction {instr:#x}')

    def _store(self, s, address, data):
        value = int.from_bytes(data, 'little')
        if address == sb.REG_P and len(data) == 1 and s.lock == 1:
            s.p = value                  # the lock shut: RAM, until power-off
            return
        if address < 40:
            raise AssertionError(f'servo {s.sid}: write to EEPROM register {address}')
        if address == sb.REG_TORQUE and len(data) == 1:
            if value not in (0, 1):
                raise AssertionError(f'servo {s.sid}: torque enable {value} (128 recentres it)')
            s.torque = value
        elif address == sb.REG_GOAL and len(data) == 2:
            if value >= 4096:
                raise AssertionError(f'servo {s.sid}: goal {value} is outside one turn')
            s.goal = value
        elif address == sb.REG_TORQUE_LIMIT and len(data) == 2:
            if value > 1000:
                raise AssertionError(f'servo {s.sid}: torque limit {value}')
            s.limit = value
        else:
            raise AssertionError(f'servo {s.sid}: unexpected write of {len(data)} bytes at {address}')

    def _registers(self, s):
        r = bytearray(72)
        r[sb.REG_TORQUE] = s.torque
        r[sb.REG_P], r[sb.REG_LOCK] = s.p, s.lock
        r[42:44] = s.goal.to_bytes(2, 'little')
        r[48:50] = s.limit.to_bytes(2, 'little')
        position = s.reading if s.reading is not None else min(4095, max(0, int(round(s.pos))))
        r[56:58] = position.to_bytes(2, 'little')
        speed = min(0x7FFF, int(round(abs(s.speed))))
        r[58:60] = (speed | (0x8000 if s.speed < 0 else 0)).to_bytes(2, 'little')
        load = min(1000, int(round(abs(s.load))))
        r[60:62] = (load | (0x400 if s.load < 0 else 0)).to_bytes(2, 'little')   # bit 10: direction
        r[62], r[63] = s.volts, s.temp
        return r

    # -- the physics
    def _update_sag(self):
        """Gravity droops the lift and the elbow `sag` counts, the way that lowers the jaw."""
        for s in self.servos.values():
            s.sag = 0.0
        if not self.sag:
            return
        where = {i: (s.goal if s.torque else s.pos) for i, s in self.servos.items()}
        z = tool(where)[2, 3]
        for i in (2, 3):
            bumped = dict(where)
            bumped[i] += 10
            self.servos[i].sag = -self.sag if tool(bumped)[2, 3] > z else self.sag

    def advance(self, seconds):
        while seconds > 1e-12:
            h = min(self.STEP, seconds)
            self._step(h)
            self.clock.now += h
            seconds -= h
            if self.world:
                self.world(self)

    def _step(self, h):
        alpha = 1 - math.exp(-h / self.tau)
        before = {i: s.pos for i, s in self.servos.items()}
        for s in self.servos.values():
            if not s.torque:
                continue
            move = (s.goal + s.sag - s.pos) * alpha
            move = max(-self.VMAX * h, min(self.VMAX * h, move))
            new = s.pos + move
            if s.hi is not None and move > 0 and new > s.hi:
                new = max(s.pos, s.hi)
            if s.lo is not None and move < 0 and new < s.lo:
                new = min(s.pos, s.lo)
            s.pos = new
        if self.floor is not None:
            z = tool(self.positions())[2, 3]
            if z < self.floor and z < tool(before)[2, 3]:
                for i in range(1, 6):          # resting on it: the arm does not go lower
                    self.servos[i].pos = before[i]
        for i, s in self.servos.items():
            if s.torque:
                s.speed = (s.pos - before[i]) / h
                s.load = max(-s.limit, min(s.limit, self.LOAD_PER_COUNT * (s.goal - s.pos)))
            else:
                s.speed = s.load = 0.0

    # -- for the tests
    def positions(self):
        return {i: s.pos for i, s in self.servos.items()}

    def counts(self):
        return {i: int(round(s.pos)) for i, s in self.servos.items()}

    def torque(self):
        return {i: s.torque for i, s in self.servos.items()}

    def hand(self, positions):
        """A hand moves the limp arm: refused for a servo holding with torque on."""
        for i, c in positions.items():
            if self.servos[i].torque:
                raise AssertionError(f'a hand moved servo {i} with its torque on')
            self.servos[i].pos = float(c)
        self._update_sag()


class Rig:
    """pick_place wired to a FakeBus, a Clock, scripted answers and a temporary datasets/."""

    def __init__(self, test, positions=None, sag=0, tau=FakeBus.TAU, answers=(), busy=None,
                 make_arm=True):
        self.clock = Clock()
        self.bus = FakeBus(self.clock, positions, sag=sag, tau=tau)
        self.said, self.prompts, self.opened = [], [], []
        self.answers = list(answers)
        tmp = pathlib.Path(tempfile.mkdtemp(prefix='test_pick_place_'))
        test.addCleanup(shutil.rmtree, tmp, True)
        self.root, self.out = tmp, tmp / 'datasets/pick_place'
        for target, name, value in (
                (pp, 'time', self.clock), (sb, 'time', self.clock), (si, 'Link', self._link),
                (sb, 'port_users', lambda port: list(busy or [])), (pp, 'say', self._say),
                (sb, 'say', self._say),
                (pp, 'ROOT', tmp), (pp, 'OUT', self.out), (pp, 'LOG_PATH', self.out / 'session.log'),
                (sb, 'CALIBRATION', tmp / 'datasets/calibration'), (sb, '_log', None)):
            patcher = mock.patch.object(target, name, value)
            patcher.start()
            test.addCleanup(patcher.stop)
        for target in (pp, sb):
            patcher = mock.patch.object(target, 'input', self._input, create=True)
            patcher.start()
            test.addCleanup(patcher.stop)
        self.arm = pp.Arm('/dev/cu.usbmodemTEST') if make_arm else None

    def _link(self, port):
        self.opened.append(port)
        return self.bus

    def _say(self, text=''):
        """pick_place.say, captured: it still goes to the session log as the real one does."""
        self.said.append(text)
        sb.log(text)
        if VERBOSE:
            print(text, flush=True)

    def _input(self, prompt=''):
        self.prompts.append(prompt)
        for pattern, reply in self.answers:
            if re.search(pattern, prompt):
                if isinstance(reply, type) and issubclass(reply, BaseException):
                    raise reply
                if callable(reply):
                    reply = reply(prompt)
                if VERBOSE:
                    print(f'{prompt}{reply}', flush=True)
                return reply
        raise AssertionError(f'no scripted answer for the prompt {prompt!r}')

    def text(self):
        return '\n'.join(self.said)


def goal_steps(goals):
    """(largest per-packet step in counts, its servo id, the fastest rad/s) over a goal log."""
    worst, worst_id, fastest = 0, None, 0.0
    for (t0, a), (t1, b) in zip(goals, goals[1:]):
        for i in b:
            if i in a:
                step = abs(b[i] - a[i])
                if step > worst:
                    worst, worst_id = step, i
                if t1 > t0:
                    fastest = max(fastest, step * COUNT / (t1 - t0))
    return worst, worst_id, fastest


def window_speed(goals, window=0.2):
    """The fastest any goal moved over `window` seconds of the log, rad/s."""
    fastest, j = 0.0, 0
    for i, (t0, a) in enumerate(goals):
        j = max(j, i + 1)
        while j < len(goals) and goals[j][0] - t0 < window:
            j += 1
        if j == len(goals):
            break
        t1, b = goals[j]
        fastest = max(fastest, max(abs(b[k] - a[k]) for k in b if k in a) * COUNT / (t1 - t0))
    return fastest


# ------------------------------------------------------------ the bench

class Bench:
    """
    The hidden truth of a pick: a black table, a white part on it, and a
    laptop camera looking at it from the side, which the script only ever
    sees through its pictures. Also the hand that holds the limp arm.
    """

    SIZE = (0.050, 0.025)      # m: the part's long side (along x) and short side
    HEIGHT = 0.012             # m
    PINCH_Z = 0.008            # m: the middle of the pinch, where a hand holds the jaws
    # The jaws close along y, across the part's short side, the fixed jaw on
    # the -y side: through the wrist roll's measured zero (1105, 2026-12-16)
    # the roll cannot put it on the +y side at the spots in +y (it would be
    # at the servo's own end), and teach wants one side for every spot.
    CLOSING = -math.pi / 2
    GRIP = 0.25                # rad: where the jaw stops, closed on the part
    JAW_OPEN = 1.2             # rad: how far the hand opens the jaw around it
    TABLE, PART, ARM = 24, 232, 214
    ARM_PX = np.array([[18, 150], [96, 128], [118, 300], [60, 352], [22, 330]], np.int32)

    #: Where the camera is and what it looks at, in the arm's base frame (m).
    HIGH_BESIDE = ((0.23, -0.40, 0.38), (0.23, 0.02, 0.0))     # 40 cm to the side, 38 cm up
    LAPTOP_BESIDE = ((0.23, -0.50, 0.25), (0.23, 0.0, 0.0))    # a laptop on the table, 50 cm to the side

    def __init__(self, seed=11, camera=HIGH_BESIDE, hand_error=0.0):
        self.rng = np.random.default_rng(seed)
        self.part = None           # (x, y) of the part on the table; None when off it or held
        self.held = False
        self.grasped_at = self.released_at = None
        self.tip_floor = 0.0       # while held: the jaw tip height at which the part touches down
        self.spot = None
        self.hand_error = hand_error   # m: how far off centre a hand holds the jaws, at most
        k = np.array([[560.0, 0, 320], [0, 560.0, 240], [0, 0, 1]])
        eye, look = np.array(camera[0]), np.array(camera[1])
        z = (look - eye) / np.linalg.norm(look - eye)
        x = np.cross(z, (0.0, 0.0, 1.0))
        x /= np.linalg.norm(x)
        r = np.array([x, np.cross(z, x), z])
        # Pixels of points on the part's top face (z = HEIGHT), from their table x, y.
        self.H = k @ np.column_stack([r[:, 0], r[:, 1], r @ (np.array([0, 0, self.HEIGHT]) - eye)])

    def to_pixel(self, xy):
        p = self.H @ np.array([xy[0], xy[1], 1.0])
        return p[:2] / p[2]

    def corners(self, xy):
        (cx, cy), (a, b) = xy, (self.SIZE[0] / 2, self.SIZE[1] / 2)
        return [(cx - a, cy - b), (cx + a, cy - b), (cx + a, cy + b), (cx - a, cy + b)]

    # -- the camera: a pp.Camera whose capture is this bench
    def camera(self):
        cam = CAMERA.__new__(CAMERA)
        cam.cv2, cam.capture, cam.window = cv2, self, False
        return cam

    def grab(self):
        return True

    def read(self):
        image = np.full((480, 640, 3), self.TABLE, np.uint8)
        cv2.fillPoly(image, [self.ARM_PX], (self.ARM,) * 3, lineType=cv2.LINE_AA)
        if self.part is not None:
            px = np.array([self.to_pixel(c) for c in self.corners(self.part)])
            cv2.fillConvexPoly(image, np.round(px * 16).astype(np.int32), (self.PART,) * 3,
                               lineType=cv2.LINE_AA, shift=4)
        noisy = image.astype(np.float32) + self.rng.normal(0, 2.0, image.shape)
        return True, np.clip(noisy, 0, 255).astype(np.uint8)

    # -- the hand
    def fold(self, rig, jaw=0.0):
        """The arm put back at its folded rest by hand (the jaw as given)."""
        rest = dict(REST)
        rest[6] = int(round(count(6, jaw)))
        rig.bus.hand(rest)

    def hold(self, rig, xy, z, jaw=JAW_OPEN):
        """The limp arm held pointing down, the pinch at (x, y, z), jaws across the part."""
        dx, dy, dz = self.rng.uniform(-1, 1, 3) * self.hand_error
        q = dict(rig.arm.plan_pinch((xy[0] + dx, xy[1] + dy, z + dz / 2), self.CLOSING, None)['pinch'])
        q['gripper'] = jaw
        rig.bus.hand(counts_of(q))
        return q

    # -- the part in the world, every physics step
    def physics(self, bus):
        s6 = bus.servos[6]
        jaw = rad(6, s6.pos)
        here = bus.positions()
        tip = tool(here)[:3, 3]
        if self.held:
            bus.floor = self.tip_floor
            if jaw > self.GRIP + 0.1:                 # opened: the part is down
                p = pinch(here)
                self.part, self.held, self.released_at = (p[0], p[1]), False, p.copy()
                s6.lo = None
            return
        if self.part is None:
            bus.floor = 0.0
            return
        # The fixed jaw lands on the part if it comes down over it.
        (cx, cy), (a, b) = self.part, (self.SIZE[0] / 2 + 0.002, self.SIZE[1] / 2 + 0.002)
        bus.floor = self.HEIGHT if abs(tip[0] - cx) <= a and abs(tip[1] - cy) <= b else 0.0
        if s6.goal >= s6.pos:                          # not closing
            s6.lo = None
            return
        p = pinch(here)
        off_long, off_short = abs(p[0] - cx), abs(p[1] - cy)
        around = (off_short <= 0.010 and off_long <= self.SIZE[0] / 2 - 0.005
                  and p[2] <= self.HEIGHT)
        if around and jaw > self.GRIP:
            s6.lo = count(6, self.GRIP)
        if s6.lo is not None and s6.pos <= s6.lo + 0.5:
            self.held, self.part, self.grasped_at = True, None, p.copy()
            self.tip_floor = tip[2]                    # the part's bottom is level with the table


# ------------------------------------------------------------ the tests

class TorqueOn(unittest.TestCase):

    def test_torque_on_holds_where_the_arm_is(self):
        rig = Rig(self)
        before = rig.bus.counts()
        rig.arm.arm_on()
        rig.clock.advance(2.0)
        after = rig.bus.counts()
        for i in before:
            self.assertLessEqual(abs(after[i] - before[i]), 1,
                                 f'servo {i} went {before[i]} -> {after[i]} at torque on')
        on = [t for t, values in rig.bus.torques if any(values.values())]
        self.assertTrue(on, 'torque never went on')
        written = [g for t, g in rig.bus.goals if t <= on[0]]
        self.assertTrue(written, 'no goal written before torque on')
        self.assertEqual(written[-1], before, 'the goals written before torque on are not the present')
        self.assertEqual(rig.bus.torque(), {i: 1 for i in range(1, 7)})
        self.assertEqual(rig.bus.servos[6].limit, pp.GRIP_TORQUE)
        self.assertEqual({s.limit for i, s in rig.bus.servos.items() if i != 6}, {1000})

    def test_check_writes_nothing(self):
        rig = Rig(self)
        pp.mode_check(rig.arm, ARGS)
        kinds = {p[4] for _, p in rig.bus.packets}
        self.assertLessEqual(kinds, {si.READ, sb.SYNC_READ}, 'check sent something other than reads')


class Speed(unittest.TestCase):

    def test_every_goal_step_stays_under_the_speed_cap(self):
        rig = Rig(self)
        arm = rig.arm
        q0 = arm.positions()
        pick = arm.plan_pinch((0.25, 0.0, 0.010), math.radians(90), None)
        arm.arm_on()
        arm.move(arm.tuck(q0), clip=False, label='tuck')            # 1.7 rad on the elbow
        arm.move({arm.gripper: arm.open_rad}, label='open')
        arm.move(pick['hover'], label='hover')                      # 2 rad on the lift
        arm.move(pick['pinch'], speed=pp.SPEED / 2, careful=True, label='down')
        arm.move(pick['hover'], speed=pp.SPEED / 2, label='up')
        arm.move(arm.tuck(q0), clip=False, label='tuck')
        arm.move(q0, clip=False, label='rest')
        worst, sid, fastest = goal_steps(rig.bus.goals)
        cap = pp.SPEED / sb.RATE / COUNT + 1          # counts per packet, plus a count of rounding
        self.assertLessEqual(worst, cap, f'servo {sid} goal stepped {worst} counts in one packet '
                                         f'(cap {cap:.1f})')
        self.assertLessEqual(fastest, pp.SPEED + COUNT * sb.RATE * 1.01,
                             f'goals streamed at {fastest:.3f} rad/s')


    def test_a_stall_on_the_bus_is_not_made_up_for_with_a_burst(self):
        """One read held up 0.3 s mid-move (USB, the OS): the move resumes at its pace, no faster."""
        rig = Rig(self)
        arm = rig.arm
        q0 = arm.positions()
        arm.arm_on()
        stalled = []
        serve = rig.bus._serve

        def slow(sid, instr, params):
            if instr == sb.SYNC_READ and not stalled and len(rig.bus.goals) >= 60:
                stalled.append(rig.clock.now)
                rig.clock.advance(0.3)
            return serve(sid, instr, params)
        rig.bus._serve = slow
        arm.move(arm.tuck(q0), clip=False, label='tuck')            # 1.7 rad on the elbow, 5.2 s
        self.assertTrue(stalled)
        fastest = window_speed(rig.bus.goals, 0.2)
        self.assertLessEqual(fastest, pp.SPEED * 1.15,
                             f'after the stall the goals ran at {fastest:.2f} rad/s over 0.2 s '
                             f'(cap {pp.SPEED} rad/s)')

    def test_a_paused_move_stops_instead_of_carrying_on(self):
        """Ctrl-Z, then fg two seconds later: the move holds and raises, it does not resume."""
        rig = Rig(self)
        arm = rig.arm
        q0 = arm.positions()
        arm.arm_on()
        serve, paused = rig.bus._serve, []

        def pause(sid, instr, params):
            if instr == sb.SYNC_READ and not paused and len(rig.bus.goals) >= 30:
                paused.append(True)
                rig.clock.advance(2.0)
            return serve(sid, instr, params)
        rig.bus._serve = pause
        with self.assertRaises(RuntimeError) as ctx:
            arm.move(arm.tuck(q0), clip=False, label='tuck')
        self.assertIn('stalled', str(ctx.exception))
        sent = len(rig.bus.goals)
        rig.clock.advance(1.0)
        self.assertEqual(len(rig.bus.goals), sent)

    def test_taking_over_a_holding_arm_keeps_its_goals(self):
        """The lab left torque on, each servo holding 12 counts below its goal: no extra sag."""
        rig = Rig(self)
        for s in rig.bus.servos.values():
            s.torque, s.goal = 1, int(round(s.pos)) + 12
        goals = {i: s.goal for i, s in rig.bus.servos.items()}
        rig.arm.arm_on()
        self.assertEqual(rig.bus.goals[0][1], goals)


class Creep(unittest.TestCase):

    def test_no_downward_creep_over_ten_round_trips_under_sag(self):
        rig = Rig(self, sag=5)
        arm = rig.arm
        q0 = arm.positions()
        tuck = arm.tuck(q0)
        hover = arm.plan_pinch((0.22, 0.05, 0.010), math.radians(90), None)['hover']
        arm.arm_on()
        arm.move(tuck, clip=False)
        first, goal_first = rig.bus.counts(), dict(rig.bus.goals[-1][1])
        for _ in range(10):
            arm.move(hover)
            arm.move(tuck, clip=False)
        last = rig.bus.counts()
        self.assertEqual(rig.bus.goals[-1][1], goal_first, 'the goals drifted')
        for i in first:
            self.assertLessEqual(abs(last[i] - first[i]), 1,
                                 f'servo {i} crept {first[i]} -> {last[i]}')
        self.assertGreaterEqual(abs(last[3] - goal_first[3]), 4, 'the sag is not being simulated')


class Stops(unittest.TestCase):

    def test_a_blocked_joint_mid_move_holds_and_raises(self):
        rig = Rig(self)
        arm = rig.arm
        q0 = arm.positions()
        arm.arm_on()
        arm.move(arm.tuck(q0), clip=False)
        pan = rig.bus.servos[1]
        pan.hi = pan.pos + 40                                # 3.5 deg on, something is in the way
        sent = len(rig.bus.goals)
        with self.assertRaises(RuntimeError) as ctx:
            arm.move({'shoulder_pan': q0['shoulder_pan'] + 1.0}, label='blocked')
        self.assertIn('behind its goal', str(ctx.exception))
        self.assertGreater(len(rig.bus.goals), sent)
        held = rig.bus.goals[-1][1]
        self.assertLessEqual(abs(held[1] - pan.hi), 1, 'the hold is not where the pan stopped')
        rig.clock.advance(1.0)
        later = rig.bus.counts()
        for i in held:
            self.assertLessEqual(abs(later[i] - held[i]), 2, f'servo {i} kept moving after the hold')
        self.assertEqual(rig.bus.torque(), {i: 1 for i in range(1, 7)})
        self.assertLess(abs(pan.load), 50, 'still pushing on the obstacle after the hold')

    def test_landing_on_something_on_the_way_down_stops(self):
        rig = Rig(self)
        arm = rig.arm
        q0 = arm.positions()
        pick = arm.plan_pinch((0.24, 0.0, 0.010), math.radians(90), None)
        arm.arm_on()
        arm.move(arm.tuck(q0), clip=False)
        arm.move(pick['hover'])
        rig.bus.floor = arm.tool_at(pick['pinch'])[2] + 0.025   # something 25 mm above the bottom
        with self.assertRaises(RuntimeError) as ctx:
            arm.move(pick['pinch'], speed=pp.SPEED / 2, label='down', careful=True)
        self.assertIn('higher than sent', str(ctx.exception))
        held = rig.bus.goals[-1][1]
        rig.clock.advance(1.0)
        later = rig.bus.counts()
        for i in held:
            self.assertLessEqual(abs(later[i] - held[i]), 2, f'servo {i} kept pushing after the hold')

    def test_a_clean_descent_with_a_slower_servo_does_not_stop(self):
        """A servo lagging its goal by 0.1 s is not resting on anything."""
        rig = Rig(self, tau=0.10)
        arm = rig.arm
        q0 = arm.positions()
        pick = arm.plan_pinch((0.24, 0.0, 0.010), math.radians(90), None)
        arm.arm_on()
        arm.move(arm.tuck(q0), clip=False)
        arm.move(pick['hover'])
        arm.move(pick['pinch'], speed=pp.SPEED / 2, label='down', careful=True)

    def test_a_joint_working_downward_is_not_a_stall(self):
        """Bit 10 of the load is its direction: 10% pushing down reads as 10%, not 102%."""
        rig = Rig(self)
        arm = rig.arm
        q0 = arm.positions()
        arm.arm_on()
        arm.move(arm.tuck(q0), clip=False)
        for s in rig.bus.servos.values():
            s.sag = 0.0
        rig.bus.sag = 0
        elbow = rig.bus.servos[3]
        orig = rig.bus._step

        def step(h):
            orig(h)
            elbow.load = -100.0                           # 10%, the other way
        rig.bus._step = step
        arm.move({'elbow_flex': -0.6}, label='elbow')


class Readings(unittest.TestCase):

    def test_a_reading_with_bit_15_refuses_to_switch_on(self):
        rig = Rig(self)
        rig.bus.servos[3].reading = 0x8000 | 12
        with self.assertRaises(RuntimeError) as ctx:
            rig.arm.arm_on()
        self.assertIn('refusing to move', str(ctx.exception))
        self.assertFalse(any(any(v.values()) for _, v in rig.bus.torques), 'torque went on')
        self.assertEqual(rig.bus.goals, [])

    def test_a_reading_with_bit_15_mid_move_stops_sending(self):
        rig = Rig(self)
        arm = rig.arm
        q0 = arm.positions()
        arm.arm_on()
        fired = []

        def world(bus):
            if not fired and len(bus.goals) > 20:
                bus.servos[2].reading = 0x8000 | 7
                fired.append(len(bus.goals))
        rig.bus.world = world
        with self.assertRaises(RuntimeError) as ctx:
            arm.move(arm.tuck(q0), clip=False)
        self.assertIn('refusing to move', str(ctx.exception))
        self.assertLessEqual(len(rig.bus.goals) - fired[0], 2, 'kept streaming goals on a bad reading')
        sent = len(rig.bus.goals)
        arm.hold()                                     # what main() does next
        self.assertEqual(len(rig.bus.goals), sent, 'held on a bad reading')
        last = rig.bus.goals[-1][1]
        rig.clock.advance(1.0)
        for i, c in rig.bus.counts().items():
            self.assertLessEqual(abs(c - last[i]), 2)

    def test_a_servo_missing_the_sync_read_is_read_alone(self):
        rig = Rig(self)
        rig.bus.deaf = {4}
        q = rig.arm.positions()
        self.assertAlmostEqual(q['wrist_flex'], rad(4, REST[4]), places=6)


class Release(unittest.TestCase):

    def test_enter_turns_torque_off(self):
        rig = Rig(self, answers=[(r'Support the arm', '')])
        rig.arm.arm_on()
        self.assertTrue(rig.arm.release())
        self.assertEqual(rig.bus.torque(), {i: 0 for i in range(1, 7)})
        self.assertFalse(rig.arm.armed)

    def test_ctrl_c_leaves_it_holding(self):
        for stop in (KeyboardInterrupt, EOFError):
            with self.subTest(stop=stop.__name__):
                rig = Rig(self, answers=[(r'Support the arm', stop)])
                rig.arm.arm_on()
                sent = len(rig.bus.goals)
                self.assertFalse(rig.arm.release())
                self.assertEqual(rig.bus.torque(), {i: 1 for i in range(1, 7)})
                self.assertEqual(len(rig.bus.goals), sent + 1, 'it did not hold before asking')
                self.assertTrue(rig.arm.release())     # main()'s finally: no second prompt
                self.assertEqual(rig.bus.torque(), {i: 1 for i in range(1, 7)})
                self.assertEqual(sum('Support the arm' in p for p in rig.prompts), 1)


    def test_typing_q_at_the_release_prompt_leaves_it_holding(self):
        """Every other prompt of the session says q quits: q here is not a yes to going limp."""
        rig = Rig(self, answers=[(r'Support the arm', 'q')])
        rig.arm.arm_on()
        rig.arm.release()
        self.assertEqual(rig.bus.torque(), {i: 1 for i in range(1, 7)},
                         "typing q at 'press Enter to release torque' switched the torque off")


class Port(unittest.TestCase):

    def test_refuses_a_port_another_program_has_open(self):
        rig = Rig(self, busy=['Google Chrome Helper (pid 4242)'], make_arm=False)
        with self.assertRaises(SystemExit) as ctx:
            pp.Arm('/dev/cu.usbmodemTEST')
        self.assertIn('Google Chrome Helper', str(ctx.exception.code))
        self.assertEqual(rig.opened, [], 'the port was opened anyway')


def synthetic_teach(arm, spots, place_xy, grasp_z=0.008, closing=Bench.CLOSING):
    """A teach record as mode_teach writes it, from held poses the IK makes (jaws as Bench's)."""
    record = {'homography_pixel_to_xy': [[1e-3, 0, 0], [0, 1e-3, 0], [0, 0, 1]],  # pixel = mm
              'jaw_deg': math.degrees(closing), 'grasp_z': grasp_z, 'spots': [],
              'camera': {'index': 0}, 'rest_joints': arm.positions(),
              'work_area_px': [[0, -500], [500, -500], [500, 500], [0, 500]],
              'work_area_margin_px': 30, 'object_area_px': 1000}
    for xy in spots:
        q = dict(arm.plan_pinch((xy[0], xy[1], grasp_z), closing, None)['pinch'])
        q['gripper'] = 1.2
        record['spots'].append({'pinch_xyz': [xy[0], xy[1], grasp_z], 'joints': q})
    place = [place_xy[0], place_xy[1], grasp_z + pp.DROP]
    q = dict(arm.plan_pinch(place, closing, None)['pinch'])
    q['gripper'] = 1.2
    record.update(place_xyz=place, place_joints=q)
    return record


class Plans(unittest.TestCase):

    GRID = [(x, y) for x in (0.16, 0.23, 0.30) for y in (-0.14, 0.0, 0.14)]

    def test_every_leg_passes_over_the_work_area_from_the_folded_rest(self):
        rig = Rig(self, answers=[(r'green outline', ''), (r'Type go', 'not yet'),
                                 (r'Take the object off|Put the object in the taught area', '')])
        taught = synthetic_teach(rig.arm, [(0.17, -0.12), (0.17, 0.12), (0.29, -0.12),
                                           (0.29, 0.12), (0.23, 0.0)], (0.20, 0.13))
        camera = types.SimpleNamespace(cv2=cv2, frame=lambda average=1: np.zeros((480, 640, 3), np.uint8))
        failed = []
        for xy in self.GRID:
            rig.said.clear()
            with mock.patch.object(pp, 'find_object', lambda *a, xy=xy: (xy[0] * 1000, xy[1] * 1000)):
                try:
                    pp.mode_run(rig.arm, ARGS, camera, taught)
                except KeyboardInterrupt:     # 'not yet' at the go: everything was planned
                    legs = [s for s in rig.said if s.startswith('  ok  ')]
                    if len(legs) != 7:
                        failed.append(f'{xy}: {len(legs)} legs ok')
                except (pp.PlanError, RuntimeError) as exc:
                    failed.append(f'{xy}: {exc}')
            self.assertFalse(any(rig.bus.torque().values()), 'torque went on')
        self.assertEqual(failed, [])


class Wiggle(unittest.TestCase):

    def test_wiggle_comes_back_to_where_it_started(self):
        rig = Rig(self, answers=[(r'Type go', 'go')])
        start = rig.bus.counts()
        pp.mode_wiggle(rig.arm, ARGS)
        rig.clock.advance(0.5)
        end = rig.bus.counts()
        for i in start:
            self.assertLessEqual(abs(end[i] - start[i]), 2, f'servo {i}: {start[i]} -> {end[i]}')
        # Each joint went 0.15 rad and only that joint moved meanwhile.
        for i in start:
            reach = max(abs(g[i] - start[i]) for _, g in rig.bus.goals)
            self.assertAlmostEqual(reach * COUNT, 0.15, delta=2 * COUNT, msg=f'servo {i}')


class EndToEnd(unittest.TestCase):
    """teach then run, on the bench: the part where the hidden truth put it."""

    SPOTS = [(0.17, -0.09), (0.18, 0.10), (0.29, -0.10), (0.28, 0.09), (0.23, 0.01)]
    PICK = (0.245, 0.045)
    PLACE = (0.19, -0.05)

    def bench(self, after_teach='fold', spots=None, **kwargs):
        """
        A bench, a rig and a person who does what each prompt says. Between
        teach and the run (`after_teach`) the arm is folded back to its rest
        ('fold'), folded with the jaw still open ('fold-open'), or let go
        where teach last had it held, settling onto the table ('leave').
        """
        bench = Bench(**kwargs)
        rig = Rig(self, sag=3)
        log = {'outline_px': [], 'attempts': {}}
        spots = spots or self.SPOTS

        def put(prompt):
            k = int(re.search(r'spot (\d+)', prompt).group(1))
            log['attempts'][k] = log['attempts'].get(k, 0) + 1
            if log['attempts'][k] > 3:
                said = [s.strip() for s in rig.said if 'not found' in s or 'Nothing differs' in s]
                raise AssertionError(f'teach did not find the part on spot {k} {spots[k - 1]} in 3 '
                                     f'tries: {said[-1] if said else "?"}')
            bench.spot = k
            bench.fold(rig)
            bench.part = spots[k - 1]
            log['holds'] = 0
            return ''

        def outline(_prompt):
            seen = [s for s in rig.said if 'object at pixel' in s][-1]
            u, v = (float(n) for n in re.search(r'\(([-\d.]+), ([-\d.]+)\)', seen).groups())
            log['outline_px'].append(float(np.hypot(*(np.array([u, v]) - bench.to_pixel(bench.part)))))
            return ''

        def hold_spot(_prompt):
            # Teach asks again for a hold it turns down, and this hand holds
            # the same way every time: give up rather than ask forever.
            log['holds'] = log.get('holds', 0) + 1
            if log['holds'] > 3:
                said = [s.strip() for s in rig.said if 'Not that one' in s]
                raise AssertionError(f'teach turned down every hold of spot {bench.spot}: '
                                     f'{said[-1] if said else "?"}')
            bench.hold(rig, spots[bench.spot - 1], bench.PINCH_Z)
            return ''

        def hold_place(_prompt):
            bench.hold(rig, self.PLACE, 0.03)
            log['place_true'] = pinch(rig.bus.positions())[:2]
            return ''

        def fold_after_teach(_prompt):
            if after_teach == 'fold':
                bench.fold(rig)
            elif after_teach == 'fold-open':
                bench.fold(rig, jaw=Bench.JAW_OPEN)
            elif log.get('left_on_table'):     # asked again: this time folded
                log['asked_to_fold'] = True
                bench.fold(rig)
            else:      # let go where it was held over the place spot: it settles on the table
                q = dict(rig.arm.plan_pinch((*log['place_true'], 0.006), bench.CLOSING, None)['pinch'])
                q['gripper'] = Bench.JAW_OPEN
                rig.bus.hand(counts_of(q))
                log['left_on_table'] = True
            return ''

        def fold_for_run(_prompt):
            log['asked_to_fold'] = True
            bench.fold(rig)
            return ''

        def clear(_prompt):
            bench.part = None
            return ''

        def ready(_prompt):
            bench.part = self.PICK
            return ''

        def close(_prompt):
            log['pinch_at_close'] = pinch(rig.bus.positions())
            return ''

        def missed(_prompt):
            log['missed'] = True
            return 'n'

        rig.answers = [
            (r'Spot \d+ of \d+\. Fold the arm', lambda p: (bench.fold(rig), clear(p))[-1]),
            (r'Put the object on spot', put),
            (r'Is the green outline on the object\? \(type n', outline),
            (r'Now hold the gripper pointing straight DOWN', hold_spot),
            (r'Keep this spot', ''),
            (r'Next: hold the gripper', hold_place),
            (r'Now fold the arm back to its rest|Fold it right back', fold_after_teach),
            (r'Fold it back to its rest as in teach', fold_for_run),
            (r'Take the object off the table for a moment', clear),
            (r'Put the object in the taught area', ready),
            (r'Wiggle each joint first', ''),
            (r'Is the green outline on the object\? \[Enter goes on', ''),
            (r'Type go', 'go'),
            (r'Close the jaw', close),
            (r'It may have missed', missed),
            (r'Go over the object|Down to it|Lift it|Carry it|Put it down', ''),
            (r'Support the arm', ''),
        ]
        rig.bus.world = bench.physics
        return bench, rig, log

    def teach_then_run(self, bench, rig, log, after_teach='fold'):
        cam = bench.camera()
        taught = pp.mode_teach(rig.arm, ARGS, cam)
        self.assertTrue((rig.out / 'teach-latest.txt').exists())
        pp.mode_run(rig.arm, ARGS, cam, taught)
        self.assertTrue(rig.arm.release())               # main()'s finally
        return taught

    def check_pick(self, bench, rig, log):
        self.assertTrue(all(e < 3 for e in log['outline_px']),
                        f'the outline missed the part by {log["outline_px"]} px')
        self.assertNotIn('missed', log, 'the jaw closed on nothing')
        self.assertIn('pinch_at_close', log, 'never got to closing the jaw')
        miss = np.linalg.norm(log['pinch_at_close'][:2] - np.array(self.PICK)) * 1000
        log['pinch_miss_mm'] = miss
        self.assertLess(miss, 10, f'the pinch landed {miss:.1f} mm from the part')
        self.assertIsNotNone(bench.grasped_at, 'the jaw never closed on the part')
        self.assertIsNotNone(bench.released_at, 'the part was never let go')
        place_miss = np.linalg.norm(np.array(bench.part) - log['place_true']) * 1000
        log['place_miss_mm'] = place_miss
        self.assertLess(place_miss, 10, f'the part was let go {bench.released_at[2] * 1000:.0f} mm up '
                                        f'and is {place_miss:.0f} mm from the place spot')
        self.assertIn('pick and place done', rig.text())
        self.assertEqual(rig.bus.torque(), {i: 0 for i in range(1, 7)})
        if VERBOSE:
            print({k: round(float(v), 1) for k, v in log.items() if k.endswith('_mm')})

    def test_teach_then_run(self):
        bench, rig, log = self.bench()
        taught = self.teach_then_run(bench, rig, log)
        self.assertLess(max(taught['fit_residual_mm']), 3, taught['fit_residual_mm'])
        self.check_pick(bench, rig, log)

    def test_teach_then_run_with_an_unsteady_hand(self):
        """The hand holds the jaws up to 4 mm off the part's centre on each spot."""
        bench, rig, log = self.bench(seed=3, hand_error=0.004)
        self.teach_then_run(bench, rig, log)
        self.check_pick(bench, rig, log)

    def test_teach_with_a_laptop_camera_beside_the_arm(self):
        """A laptop on the table 50 cm to the side, its camera 25 cm up; spots spread as asked."""
        spots = [(0.17, -0.12), (0.17, 0.12), (0.30, -0.12), (0.30, 0.12), (0.235, 0.0)]
        bench, rig, log = self.bench(spots=spots, camera=Bench.LAPTOP_BESIDE)
        self.teach_then_run(bench, rig, log)
        self.check_pick(bench, rig, log)

    def test_session_with_the_jaw_left_open_at_rest(self):
        """The whole guided session; the jaw left open after teach (nobody said to close it)."""
        bench, rig, log = self.bench(after_teach='fold-open', seed=5)
        with mock.patch.object(pp, 'Camera', lambda index, window: bench.camera()):
            pp.mode_session(rig.arm, ARGS)
        self.assertTrue(rig.arm.release())
        self.check_pick(bench, rig, log)

    def test_session_where_the_person_lets_go_of_the_arm_after_teach(self):
        """
        Asked to fold the arm back after teach, the person lets it go where it
        was held instead; it settles on the table. The run asks again.
        """
        bench, rig, log = self.bench(after_teach='leave', seed=6)
        with mock.patch.object(pp, 'Camera', lambda index, window: bench.camera()):
            try:
                pp.mode_session(rig.arm, ARGS)
            except pp.PlanError as exc:
                self.fail(f'the run refused to start from where teach left the arm: {exc}')
        self.assertTrue(log.get('left_on_table') and log.get('asked_to_fold'),
                        'nobody asked again to fold the arm back')
        self.assertTrue(rig.arm.release())
        self.check_pick(bench, rig, log)

    def test_a_missed_pick_comes_back_to_rest_and_stops(self):
        """The part is moved after the camera saw it: the jaw closes on nothing."""
        bench, rig, log = self.bench(seed=9)
        cam = bench.camera()
        taught = pp.mode_teach(rig.arm, ARGS, cam)

        def moved(_prompt):
            bench.part = (self.PICK[0] + 0.06, self.PICK[1])
            return ''
        rig.answers.insert(0, (r'Is the green outline on the object\? \[Enter goes on', moved))
        with self.assertRaises(RuntimeError) as ctx:
            pp.mode_run(rig.arm, ARGS, cam, taught)
        self.assertIn('missed', str(ctx.exception))
        self.assertTrue(log.get('missed'))
        end = rig.bus.counts()
        for i in range(1, 7):
            self.assertLessEqual(abs(end[i] - REST[i]), 6, f'servo {i} did not come back to rest')
        self.assertTrue(rig.arm.release())
        self.assertEqual(rig.bus.torque(), {i: 0 for i in range(1, 7)})

    def test_main_holds_on_a_brownout_then_releases_on_enter(self):
        """make pick-place CMD=run --no-step, the supply sagging during the carry."""
        bench, rig, log = self.bench(seed=10)
        pp.mode_teach(rig.arm, ARGS, bench.camera())
        physics = bench.physics

        def world(bus):
            physics(bus)
            if bench.held:
                for s in bus.servos.values():
                    s.volts = 42                       # 4.2 V: below 85% of 5.3 V
        rig.bus.world = world
        with mock.patch.object(pp, 'Camera', lambda index, window: bench.camera()):
            pp.main(['run', '/dev/cu.usbmodemTEST', '--no-step'])
        sb._log.close()
        text = rig.text()
        self.assertIn('STOPPED: supply sagged', text)
        self.assertIn('torque off', text)
        self.assertEqual(rig.bus.torque(), {i: 0 for i in range(1, 7)})
        self.assertTrue(rig.bus.closed)
        self.assertIn('STOPPED', (rig.out / 'session.log').read_text())

    def test_carry_by_the_tuck_keeps_the_part(self):
        """When the straight carry fails its check the part goes by the tuck, and stays in the jaw."""
        bench, rig, log = self.bench(after_teach='fold-open', seed=8)
        real = pp.Arm.check_leg

        def check_leg(arm, name, qa, qb, rule):
            if name == 'object -> over the place':
                raise pp.PlanError(f'{name}: (forced by the test)')
            return real(arm, name, qa, qb, rule)
        with mock.patch.object(pp.Arm, 'check_leg', check_leg):
            self.teach_then_run(bench, rig, log)
        self.assertIn('going by the tuck', rig.text())
        self.check_pick(bench, rig, log)


class Fixes(unittest.TestCase):
    """Behaviour added after the review of 2026-12-09."""

    def test_the_jaw_is_never_turned_half_round_from_teach(self):
        rig = Rig(self)
        arm = rig.arm
        for direction in (math.pi / 2, -math.pi / 2, 0.0, math.pi):
            for xy in [(x, y) for x in (0.17, 0.23, 0.29) for y in (-0.12, 0.0, 0.12)]:
                try:
                    p = arm.plan_pinch((*xy, 0.008), direction, None, max_misalign=pp.MAX_MISALIGN)
                except pp.kin.Unreachable:
                    continue
                off = abs(pp.wrap(arm.jaw_direction(p['pinch']) - direction))
                self.assertLess(off, pp.MAX_MISALIGN + 1e-6, f'{xy} {math.degrees(direction):.0f}')

    def test_torque_stays_off_if_the_arm_moved_after_planning(self):
        rig = Rig(self, answers=[(r'Type go', 'go')])
        q0 = rig.arm.positions()
        moved = dict(REST)
        moved[3] += 60                      # the elbow pushed about 5 deg by a hand
        rig.bus.hand(moved)
        with self.assertRaises(RuntimeError) as ctx:
            pp.arm_with_go(rig.arm, q0)
        self.assertIn('moved since it was planned', str(ctx.exception))
        self.assertEqual(rig.bus.goals, [])
        self.assertFalse(any(rig.bus.torque().values()))

    def test_wiggle_fails_on_a_joint_that_does_not_move(self):
        rig = Rig(self, answers=[(r'Type go', 'go')])
        s = rig.bus.servos[3]
        s.lo, s.hi = s.pos - 1, s.pos + 1   # the elbow cannot move
        with self.assertRaises(RuntimeError) as ctx:
            pp.mode_wiggle(rig.arm, ARGS)
        self.assertIn('elbow_flex', str(ctx.exception))

    def test_anything_but_enter_at_a_step_stops(self):
        rig = Rig(self, answers=[(r'Go on', 'n')])
        with self.assertRaises(KeyboardInterrupt):
            pp.go_on('Go on')


class Fold(unittest.TestCase):
    """make pick-place-terminal CMD=fold, from where the lab left the arm on 2026-12-09."""

    HELD = {'shoulder_pan': -1.706, 'shoulder_lift': -0.310, 'elbow_flex': 0.114,
            'wrist_flex': 0.403, 'wrist_roll': -0.236, 'gripper': 0.0}

    def held_rig(self, answers):
        rig = Rig(self, answers=answers)
        counts = {rig.arm.cal[n]['id']: rig.arm.to_count(n, self.HELD[n]) for n in rig.arm.names}
        rig.bus.hand(counts)
        return rig

    def test_fold_from_the_side_rises_first_and_ends_above_its_rest(self):
        rig = self.held_rig([(r'Type go', 'go')])
        arm = rig.arm
        z0 = arm.tool_at(self.HELD)[2]
        lowest_before_over = math.inf
        pp.mode_fold(arm, ARGS)
        for _, goal in rig.bus.goals:
            q = {n: arm.to_rad(n, goal[arm.cal[n]['id']]) for n in arm.names}
            tool = arm.tool_at(q)
            frames = arm.chain._origins(np.array(arm.arm_q(q)))
            self.assertGreater(min(f[2, 3] for f in frames[2:-1]), pp.FLOOR)
            if arm.reach_of(tool) > pp.FOLD_REACH:      # still out to the side: only rising
                lowest_before_over = min(lowest_before_over, tool[2])
        self.assertGreaterEqual(lowest_before_over, z0 - 0.005)
        rig.clock.advance(0.5)
        here = arm.positions()
        for n in arm.arm_joints:
            self.assertAlmostEqual(here[n], pp.FOLD_ABOVE[n], delta=0.05, msg=n)
        self.assertLessEqual(window_speed(rig.bus.goals), pp.FOLD_SPEED * 1.6)

    def test_fold_asks_before_moving(self):
        rig = self.held_rig([(r'Type go', 'no')])
        with self.assertRaises(KeyboardInterrupt):
            pp.mode_fold(rig.arm, ARGS)
        self.assertEqual(rig.bus.goals, [])


class ServoLimits(unittest.TestCase):

    def test_a_target_past_a_servo_limit_is_refused_before_anything_moves(self):
        """2026-12-09: the wrist's stored max was count 2324; the fold sent it to 3020."""
        rig = Rig(self, answers=[(r'Type go', 'go')])
        rig.arm._stored = {n: (0, 4095) for n in rig.arm.names}
        rig.arm._stored['wrist_flex'] = (881, 2324)
        counts = {rig.arm.cal[n]['id']: rig.arm.to_count(n, Fold.HELD[n]) for n in rig.arm.names}
        rig.bus.hand(counts)
        with self.assertRaises(pp.PlanError) as ctx:
            pp.mode_fold(rig.arm, ARGS)
        self.assertIn('wrist_flex would go to count', str(ctx.exception))
        self.assertEqual(rig.bus.goals, [])


class SetupLimits(unittest.TestCase):

    def test_a_stop_in_the_range_map_narrows_the_range(self):
        """2026-12-10: the base stopped at -1.756 rad (the table clamp, or its own end)."""
        rig = Rig(self, make_arm=False)
        cal = rig.root / 'datasets/calibration'
        cal.mkdir(parents=True)
        profile = yaml.safe_load(pp.PROFILE.read_text())
        (cal / 'range-x.yaml').write_text(yaml.safe_dump({
            'calibration': profile['calibration']['record'],
            'found': {'shoulder_pan': {'low': {'kind': 'stop', 'rad': -1.756}},
                      'gripper': {'low': {'kind': 'stop', 'rad': -0.009}},
                      'wrist_flex': {'low': {'kind': 'weak', 'rad': -0.5}}}}))
        (cal / 'range-latest.txt').write_text('range-x.yaml\n')
        patcher = mock.patch.object(sb, 'CALIBRATION', cal)
        patcher.start()
        self.addCleanup(patcher.stop)
        arm = pp.Arm('/dev/cu.usbmodemTEST')
        self.assertAlmostEqual(arm.lower['shoulder_pan'], -1.756 + pp.SETUP_MARGIN)
        self.assertEqual(set(arm.setup_limits), {'shoulder_pan'})   # the jaw closing and 'weak' do not
        with self.assertRaises(pp.kin.Unreachable):
            arm._check_margin({'shoulder_pan': -1.75})

    def test_a_map_from_another_calibration_is_ignored(self):
        rig = Rig(self, make_arm=False)
        cal = rig.root / 'datasets/calibration'
        cal.mkdir(parents=True)
        (cal / 'range-x.yaml').write_text(yaml.safe_dump({
            'calibration': 'datasets/calibration/someone-else.yaml',
            'found': {'shoulder_pan': {'low': {'kind': 'stop', 'rad': -1.0}}}}))
        (cal / 'range-latest.txt').write_text('range-x.yaml\n')
        patcher = mock.patch.object(sb, 'CALIBRATION', cal)
        patcher.start()
        self.addCleanup(patcher.stop)
        arm = pp.Arm('/dev/cu.usbmodemTEST')
        self.assertEqual(arm.setup_limits, {})


if __name__ == '__main__':
    unittest.main()
