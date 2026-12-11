#!/usr/bin/env python3
# Copyright 2026 3VN Systems
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Pick an object the laptop camera sees and put it down somewhere else,
with the real SO-101, from the Mac, no container.

    make pick-place CMD=check              read-only: joints, tool, supply, bus
    make pick-place-terminal CMD=session   all of it, guided: wiggle, teach, pick
    make pick-place-terminal CMD=view      camera only: frame the bench
    make pick-place-terminal CMD=wiggle    first motion: each joint 0.15 rad and back
    make pick-place-terminal CMD=teach     map camera pixels to table positions
    make pick-place-terminal CMD=run       find the object, pick it, place it
    make pick-place-terminal CMD=fold      fold the arm back to just above its rest
    make pick-place-terminal CMD=release   torque off, once you hold the arm

The camera modes run in Terminal.app: on macOS only an app the user has
given camera permission can open the camera, and Claude's shell is not
one. Everything printed also goes to datasets/pick_place/session.log, so
a session can be followed from another shell.

How a pixel becomes a place on the table
----------------------------------------
The laptop camera looks at the bench from the side, at an angle nobody
measured. Instead of solving the camera's pose, `teach` asks the arm: the
object goes on a spot, the camera finds it, then you hold the limp arm
with the object between its open jaws and the encoders say where the
pinch is. Six spots give a homography from pixels to the table plane in
the arm's own base frame, plus the pinch height, and its error is printed
in millimetres. The pinch, not the tool frame: the tool frame is the
fixed jaw's tip, which sits beside the object, on the side your hand put
it. Which side is kept too: the run brings the fixed jaw down where yours
was, never turned half round onto the object.

The object is learnt from the first spot: the difference from the empty
table picks it out. After that it is found by its colour or, for a white
or black object, by its brightness, where the picture changed from the
empty table and inside the area the spots covered: the arm is in the
picture too, and is often white.

How it moves
------------
Every leg of the pick is planned and checked before torque goes on. From
the folded rest the elbow alone lifts the jaw up and back over the base
(the tuck), so the first move never sweeps the work area; from there the
jaw comes down onto a point above the object. Each leg is sampled through
the kinematics and refused if the jaw would dip below its ends, drift
sideways while low, or a joint come near the table.

What it will not do
-------------------
* Move faster than 0.5 rad/s, or past the URDF's limits less a margin. A
  late bus read slows a move down; it never makes it up in a burst.
* Move at all before you type `go`, or if the arm moved since it was planned.
* Keep pushing: a joint that falls behind its moving goal, stalls at full
  load, or (going down) a jaw that ends up higher than sent, stops the arm
  where it is. So does a sagging supply or a servo raising an error flag.
* Go limp by itself: on any error the arm holds, torque on, until you
  support it and press Enter on an empty line. Anything else, or Ctrl-C,
  leaves it holding.
* Share the bus: it refuses a port another program has open (the lab's
  Real arm panel) and holds the port exclusively while it runs.
"""

import argparse
import datetime
import importlib.util
import math
import os
import pathlib
import subprocess
import sys
import time

import numpy as np
import yaml

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / 'scripts'))
import servo_ids  # noqa: E402  (encode, parse, Link, read)


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


# Loaded by path: the package's __init__ is fine, but its siblings pull in
# rclpy, and this runs on the Mac with no ROS.
kin = _load('kinematics', ROOT / 'src/threevn_control/threevn_control/kinematics.py')

PROFILE = ROOT / 'src/threevn_robot_description/config/so101_follower.yaml'
CALIBRATION = ROOT / 'datasets/calibration'
URDF = ROOT / 'vendor/so101/so101.urdf'
OUT = ROOT / 'datasets/pick_place'
LOG_PATH = OUT / 'session.log'

# STS3215 registers (RAM only: nothing here writes the EEPROM).
REG_MIN_LIMIT, REG_MAX_LIMIT = 9, 11   # EEPROM: the servo clamps every goal to these
REG_MODE = 33
REG_TORQUE, REG_GOAL, REG_TORQUE_LIMIT = 40, 42, 48
REG_POSITION = 56
# One read per servo per tick, 48..63: torque limit 2 (a servo that restarted
# has its EEPROM's back), 50..55 unused here, then from 56 position 2, speed 2,
# load 2, voltage 1, temperature 1. Checked on the real servos 2026-12-10.
STATE_FROM = 48
STATE_BYTES = 16
SYNC_READ, SYNC_WRITE, BROADCAST = 0x82, 0x83, 0xFE
# Status error bits that mean stop: angle sensor, overheat, overcurrent,
# overload. (0x01 is input voltage, which a 7.4 V servo on 5 V may raise all
# the time; the supply has its own check.)
ERROR_BITS = 0x2E
COUNTS = 4096
RAD_PER_COUNT = 2 * math.pi / COUNTS

SPEED = 0.5          # rad/s at the fastest point of a move: the lab panel's cap
RATE = 25            # goals per second while moving
MARGIN = 0.05        # rad kept clear of each URDF limit by planned moves
TRACK_LIMIT = 0.25   # rad a joint may lag its moving goal before the arm stops
SETTLE_LIMIT = 0.2   # rad a joint may end short of its goal
# Going down to a pinch or a place, the jaw is near the table and the object,
# and a few degrees short already means it is pressing on something.
CAREFUL_TRACK, CAREFUL_SETTLE = 0.12, 0.10
# And the plainest sign of landing on something: the jaw tip higher than it
# was sent. Gravity only ever pulls it lower.
CAREFUL_RISE = 0.008     # m
LOAD_STOP, LOAD_FOR = 0.95, 0.5   # share of full load, for this many seconds: stalled
MOVED_SINCE_PLAN = 0.05  # rad: an arm that moved more than this since planning is re-planned
HOVER = 0.05         # m above the pinch: where the jaw opens, and how high it carries
DROP = 0.005         # m above the pick height that the jaw lets go at the place spot
GRIP_TORQUE = 500    # of 1000: the jaw squeezes, it does not crush (LeRobot uses the same)
HELD_MIN = 0.03      # rad: a jaw that stops wider than this has something in it
TILTS = (0, 10, 20, 30, 45)   # deg the jaw may lean out from straight down
MAX_MISALIGN = math.radians(20)   # the jaw line may turn this far from teach's, no more
TUCK_ELBOW = -0.4    # rad: from the folded rest, the elbow alone lifts the jaw up and back
LOW_JAW = 0.08       # m: below this, the jaw must not swing out on the way up
FLOOR = 0.02         # m: no joint of the arm lower than this over the table on a planned leg
SAMPLES = 40         # points per leg when checking it
SETUP_MARGIN = 0.10  # rad kept clear of a stop the range test found (a clamp is plastic;
                     # a move can run a few degrees past its goal before it settles)
RISE_FLOOR = 0.20    # m: leaving the rest, the jaw never lower than this or where it started
REST_TOLERANCE = 0.15    # rad: how far from teach's folded rest a run may start
CAMERA_SHIFT_PX = 4      # the picture may move this much between teach and run
# From the fixed jaw's tip (the tool frame) to the middle of the pinch, in the
# tool frame: across toward the moving jaw, and a little back up the jaw. The
# same numbers as scripts/verify_so101_grasp.py, which measured them on the sim.
PINCH = np.array((-0.0195, 0.0, -0.0055))
POINT_DOWN = np.array((0.0, 0.0, -1.0))
# The arm folded at rest, limp, as read on 2026-12-09 (the lift and the wrist
# sit on their own stops there). `fold` stops short of it at FOLD_ABOVE, every
# joint a little off its stop, and lets it settle the rest of the way limp.
FOLDED = {'shoulder_pan': -0.046, 'shoulder_lift': -1.850, 'elbow_flex': 1.198,
          'wrist_flex': 1.591, 'wrist_roll': 1.127, 'gripper': 0.0}
FOLD_ABOVE = dict(FOLDED, shoulder_lift=-1.69, elbow_flex=1.05, wrist_flex=1.56)
# Pulled in over the base on the way: the elbow at +0.2, not the pick's tuck
# (-0.4), so the forearm leans forward. Torque lost up there, it falls toward
# its rest in front, not out behind the base.
FOLD_ELBOW = 0.2
FOLD_SPEED = 0.3     # rad/s: slower than a pick
FOLD_REACH = 0.15    # m: once over the base, no part of the arm farther from the pan axis
LATE_STOP = 0.5      # s: a move this far behind its schedule (paused, Ctrl-Z) stops

_log = None


def say(text=''):
    print(text, flush=True)
    if _log:
        _log.write(text + '\n')
        _log.flush()


def ask(prompt):
    """One line from the person at the arm. End of input reads as 'q'."""
    try:
        answer = input(f'\n>>> {prompt} ').strip().lower()
    except EOFError:
        answer = 'q'
    if _log:
        _log.write(f'\n>>> {prompt} [answered {answer!r}]\n')
        _log.flush()
    return answer


def wait(prompt):
    """Block on Enter; 'q' quits. Returns what was typed (teach uses 'n' to redo)."""
    answer = ask(f'{prompt} [Enter; q quits]')
    if answer == 'q':
        raise KeyboardInterrupt
    return answer


def go_on(prompt):
    """A step of the pick: Enter goes on, anything else stops there."""
    if ask(f'{prompt} [Enter goes on; anything else stops]') not in ('', 'y', 'yes'):
        raise KeyboardInterrupt


def range_map_misfit(record, profile, cal):
    """Why a range map does not fit the calibration in use, or None."""
    if record.get('calibration') != profile['calibration']['record']:
        return 'it was made with another calibration'
    zeros = record.get('zeros')
    if zeros is not None:            # None: no zeros, or every end re-read from its count
        for n, c in cal.items():
            z = zeros.get(n)
            if z is None or [int(z[0]), int(z[1])] != [int(c['zero_count']), int(c['direction'])]:
                return f'it was made with another zero for {n}'
    return None


def latest_range_map(profile, cal):
    """(path, record) of the range map pick_place goes by, or (path or None, None)."""
    marker = CALIBRATION / 'range-latest.txt'
    if not marker.exists():
        return None, None
    path = CALIBRATION / marker.read_text().strip()
    if not path.exists():
        say(f'  WARN  range-latest.txt names {path.name}, which is not there: no range map used')
        return None, None
    try:
        record = yaml.safe_load(path.read_text()) or {}
    except yaml.YAMLError as exc:
        say(f'  WARN  could not read the range map {path.name}: {exc}')
        return path, None
    # Each end's raw count is what the servo read; its angle depends on the
    # zero in use. Angles are worked out again from the counts with today's
    # zeros, so a re-zeroed joint (pan 2200 -> 2032 on 2026-12-10) keeps its
    # stops where they physically are.
    ends = [e for ends in (record.get('found') or {}).values() for e in (ends or {}).values()]
    if ends and all('count' in e for e in ends) and record.get('calibration') == \
            profile['calibration']['record']:
        record = dict(record, zeros=None)
        for joint, sides in (record.get('found') or {}).items():
            c = cal.get(joint)
            for e in (sides or {}).values():
                if c:
                    e['rad'] = c['direction'] * (int(e['count']) - c['zero_count']) * RAD_PER_COUNT
    misfit = range_map_misfit(record, profile, cal)
    if misfit:
        say(f'  (the range map {path.name} is not used: {misfit})')
        return path, None
    return path, record


def say_setup_limits(arm):
    for n, (lo, hi, source) in arm.setup_limits.items():
        say(f'  setup limit: {n} kept to {lo:+.2f}..{hi:+.2f} rad (a stop in {source})')


def wrap(angle):
    """An angle as the nearest in [-pi, pi)."""
    return (angle + math.pi) % (2 * math.pi) - math.pi


def mean_direction(angles):
    """The mean of directions (radians), and their spread."""
    z = np.mean(np.exp(1j * np.asarray(angles, dtype=float)))
    r = min(max(abs(z), 1e-9), 1.0)
    return float(np.angle(z)), math.sqrt(-2 * math.log(r))


def port_users(port):
    """Other programs holding the serial port open, as 'name (pid n)'; None if unknown."""
    try:
        out = subprocess.run(['lsof', '-Fpc', port], capture_output=True, text=True,
                             timeout=5).stdout
    except (OSError, subprocess.SubprocessError):
        return None
    users, pid = [], None
    for line in out.splitlines():
        if line.startswith('p'):
            pid = int(line[1:])
        elif line.startswith('c') and pid != os.getpid():
            users.append(f'{line[1:]} (pid {pid})')
    return users


class PlanError(RuntimeError):
    """A leg of the pick failed its check before anything moved."""


# --------------------------------------------------------------- the arm

class Arm:
    """Six STS3215s on one bus, in radians through the profile's calibration."""

    def __init__(self, port):
        profile = yaml.safe_load(PROFILE.read_text())
        if profile.get('calibration', {}).get('provenance') != 'measured':
            sys.exit('The profile calibration is not measured; calibrate first '
                     '(the lab real-arm panel, or make find-zero).')
        self.profile = profile
        self.arm_joints = profile['arm']['joints']
        self.gripper = profile['gripper']['joint']
        self.names = self.arm_joints + [self.gripper]
        self.cal = profile['joints']
        self.ids = [self.cal[n]['id'] for n in self.names]
        for n in self.names:
            c = self.cal[n]
            if c.get('direction') not in (1, -1) or not 0 <= int(c.get('zero_count', -1)) < COUNTS:
                sys.exit(f'The profile calibration of {n} is not usable: {c}')
        if len(set(self.ids)) != len(self.ids):
            sys.exit(f'The profile gives two joints one servo id: {self.ids}')
        self.tool = profile['arm']['tool_frame']
        self.base = profile['arm']['base_frame']
        self.urdf = URDF.read_text()
        self.chain = kin.Chain(self.urdf, target=self.tool, base=self.base)
        if list(self.chain.joints) != list(self.arm_joints):
            sys.exit(f'The URDF chain {self.chain.joints} is not the profile arm {self.arm_joints}')
        # The middle of the pinch as a frame of its own, so the solver puts it,
        # not the jaw tip, where it is asked. Same orientation as the tool frame.
        self.pinch_parents = kin.parent_map(self.urdf)
        self.pinch_parents['pinch_point'] = {
            'name': 'pinch_point_joint', 'parent': self.tool, 'type': 'fixed',
            'origin': {'xyz': [float(v) for v in PINCH], 'rpy': [0.0, 0.0, 0.0]},
            'axis': [0.0, 0.0, 1.0]}
        self.pinch_chain = kin.Chain(self.pinch_parents, target='pinch_point', base=self.base)
        self.pinch_chain.lower = self.chain.lower.copy()
        self.pinch_chain.upper = self.chain.upper.copy()
        limits = kin.joint_limits(self.urdf)
        self.lower = {n: limits[n][0] + MARGIN for n in self.names}
        self.upper = {n: limits[n][1] - MARGIN for n in self.names}
        self.urdf_lower, self.urdf_upper = dict(self.lower), dict(self.upper)
        self.setup_limits = self._apply_range_map()
        self.open_rad = profile['gripper']['open']
        self.closed_rad = profile['gripper']['closed']
        self.watch = profile['servos']['sts3215']['watch']
        busy = port_users(port)
        if busy is None:
            say(f'  WARN  could not check whether another program has {port} open (lsof failed)')
        elif busy:
            sys.exit(f'{port} is open in {", ".join(busy)}: probably the lab\'s Real arm panel. '
                     'Click Disconnect there first; two programs on one servo bus garble '
                     'each other.')
        self.link = servo_ids.Link(port)
        if getattr(self.link, 'serial', None) is not None and hasattr(self.link.serial, 'fd'):
            # Exclusive: nobody else (the lab, a second run) can open the bus while this runs.
            import fcntl  # noqa: PLC0415
            import termios  # noqa: PLC0415
            try:
                fcntl.ioctl(self.link.serial.fd, termios.TIOCEXCL)
            except OSError as exc:
                say(f'  WARN  could not take the port exclusively: {exc}')
        self.armed = False
        self.holding = False
        self._stored = None    # the servos' own position limits, counts, read once
        self.goal = None       # radians last sent, per joint: moves start here
        self.volts0 = None
        self.error0 = {}       # status error bits already set at arming, per joint

    def _apply_range_map(self):
        """
        Narrow the range to what this setup allows: a stop the range test
        (scripts/arm_range.py) found inside the URDF range, a table clamp
        in the way of the base, say, is kept SETUP_MARGIN clear of. Only a
        map made with the calibration in use counts. Returns what was narrowed.
        """
        path, record = latest_range_map(self.profile, self.cal)
        if record is None:
            return {}
        narrowed = {}
        for n, ends in (record.get('found') or {}).items():
            if n not in self.names:
                continue
            lo, hi = self.lower[n], self.upper[n]
            for side, e in ends.items():
                if e.get('kind') not in ('stop', 'cable'):
                    continue
                if n == self.gripper and side == 'low':
                    continue                  # the jaws closing: the gripper's zero, not a limit
                if side == 'low':
                    lo = max(lo, e['rad'] + SETUP_MARGIN)
                elif side == 'high':
                    hi = min(hi, e['rad'] - SETUP_MARGIN)
            if (lo, hi) == (self.lower[n], self.upper[n]):
                continue
            if lo >= hi:
                say(f'  WARN  the range map {path.name} leaves {n} no room ({lo:+.2f}..{hi:+.2f} '
                    'rad): not used for it. Run the range test again.')
                continue
            for what, pose in (('the folded rest', FOLDED), ('just above it', FOLD_ABOVE)):
                if not lo <= pose[n] <= hi:
                    say(f'  WARN  the range map {path.name} keeps {n} to {lo:+.2f}..{hi:+.2f} rad, '
                        f'which leaves out {what} ({pose[n]:+.2f})')
            self.lower[n], self.upper[n] = lo, hi
            narrowed[n] = (lo, hi, path.name)
        return narrowed

    # -- conversions
    def to_count(self, name, rad):
        c = self.cal[name]
        count = int(round(c['zero_count'] + c['direction'] * rad / RAD_PER_COUNT))
        if not 0 <= count < COUNTS:
            raise RuntimeError(f'{name} at {rad:+.2f} rad is count {count}, outside the servo')
        return count

    def to_rad(self, name, count):
        c = self.cal[name]
        return c['direction'] * (count - c['zero_count']) * RAD_PER_COUNT

    # -- bus
    def read(self, sid, address, size, tries=3):
        for _ in range(tries):
            value = servo_ids.read(self.link, sid, address, size)
            if value is not None:
                return value
        raise RuntimeError(f'servo {sid} did not answer a read of register {address}')

    def read_raw(self, sid, address, size, tries=3):
        """(status error byte, raw bytes) of one read: a read that keeps the error flags."""
        packet = servo_ids.encode(sid, servo_ids.READ, (address, size))
        for _ in range(tries):
            replies, noise = servo_ids.parse(self.link.transact(packet))
            if not noise and len(replies) == 1 and replies[0][0] == sid and len(replies[0][2]) == size:
                return replies[0][1], bytes(replies[0][2])
        raise RuntimeError(f'servo {sid} did not answer a read of register {address}')

    def sync_states(self):
        """One sync read of registers 48..63: {id: (error, raw bytes)} for the servos that answered."""
        packet = servo_ids.encode(BROADCAST, SYNC_READ, [STATE_FROM, STATE_BYTES, *self.ids])
        replies, _noise = servo_ids.parse(self.link.transact(packet, wait=0.015))
        return {sid: (error, params) for sid, error, params in replies
                if sid in self.ids and len(params) == STATE_BYTES}

    def states(self):
        """
        Every servo's position, load, voltage, temperature, torque limit and
        error flags: registers 48..63 in one sync read, one-by-one reads for
        any that missed.
        """
        got = {}
        for _ in range(2):
            got.update(self.sync_states())
            if len(got) == len(self.ids):
                break
        states = {}
        for n in self.names:
            sid = self.cal[n]['id']
            error, raw = got.get(sid, (0, None))
            if raw is None:
                error, raw = self.read_raw(sid, STATE_FROM, STATE_BYTES)
            limit = int.from_bytes(raw[0:2], 'little')
            raw = raw[REG_POSITION - STATE_FROM:]
            count = int.from_bytes(raw[0:2], 'little')
            # Bit 15 is a sign bit on this servo: a reading with it set, or
            # past one turn, is not a place this arm can be. Never move on it.
            if not 0 <= count < COUNTS:
                raise RuntimeError(f'{n} (servo {sid}) reports position {count}, outside '
                                   f'0..{COUNTS - 1}: refusing to move on that')
            load = int.from_bytes(raw[4:6], 'little') & 0x3FF     # bit 10 is the direction
            states[n] = {'count': count, 'load': load / 1000, 'volts': raw[6] / 10,
                         'temp': raw[7], 'error': error, 'limit': limit}
        return states

    def counts(self):
        return {n: s['count'] for n, s in self.states().items()}

    def stored_limits(self):
        """{joint: (min, max)} counts each servo clamps its goals to (EEPROM 9, 11)."""
        if self._stored is None:
            self._stored = {n: (self.read(self.cal[n]['id'], REG_MIN_LIMIT, 2),
                                self.read(self.cal[n]['id'], REG_MAX_LIMIT, 2)) for n in self.names}
        return self._stored

    def check_servo_limits(self, name, q):
        """Refuse a pose a servo would not go to: it clamps the goal and the move stalls."""
        for n in self.names:
            if n not in q:
                continue
            lo, hi = self.stored_limits()[n]
            if hi == 0:            # nothing stored (a simulated bus)
                continue
            count = self.to_count(n, q[n])
            if not lo <= count <= hi:
                raise PlanError(f'{name}: {n} would go to count {count}, outside the {lo}..{hi} its '
                                'servo is set to (python3 scripts/servo_limits.py show)')

    def positions(self):
        return {n: self.to_rad(n, c) for n, c in self.counts().items()}

    def _sync_write(self, address, size, rows):
        params = [address, size]
        for sid, value in rows:
            params += [sid] + list(int(value).to_bytes(size, 'little'))
        packet = servo_ids.encode(BROADCAST, SYNC_WRITE, params)
        (self.link.serial.write if self.link.serial else self.link.sock.sendall)(packet)

    def send_counts(self, counts):
        self._sync_write(REG_GOAL, 2, [(self.cal[n]['id'], c) for n, c in counts.items()])

    def send(self, q):
        self.send_counts({n: self.to_count(n, q[n]) for n in self.names})

    def torque(self, on):
        self._sync_write(REG_TORQUE, 1, [(sid, int(on)) for sid in self.ids])
        time.sleep(0.05)
        self.armed = on

    def torque_state(self):
        return {n: self.read(self.cal[n]['id'], REG_TORQUE, 1) for n in self.names}

    def health(self, states=None):
        """(volts, hottest C); raises on a sagging supply, a hot servo, or a new error flag."""
        states = states or self.states()
        volts = min(s['volts'] for s in states.values())
        hottest = max(s['temp'] for s in states.values())
        if self.volts0 and volts < self.volts0 * (1 - self.watch['supply_sag']):
            raise RuntimeError(f'supply sagged to {volts:.1f} V from {self.volts0:.1f} V')
        if hottest >= self.watch['temperature_c']:
            raise RuntimeError(f'a servo is at {hottest} C')
        flagged = {n: s['error'] for n, s in states.items()
                   if s['error'] & ERROR_BITS & ~self.error0.get(n, 0)}
        if flagged:
            raise RuntimeError(f'servo error flags {flagged} (0x02 angle sensor, 0x04 overheat, '
                               '0x08 overcurrent, 0x20 overload)')
        return volts, hottest

    # -- motion
    def arm_on(self, expect=None):
        """
        Torque on where the arm already is: goals = present first, so nothing jumps.
        With `expect` (the pose the plan was made from), refuse if the arm has
        moved since: the plan's first leg was checked from there.
        """
        states = self.states()
        counts = {n: s['count'] for n, s in states.items()}
        if expect is not None:
            moved = {n: abs(self.to_rad(n, counts[n]) - expect[n]) for n in self.names}
            worst = max(moved, key=moved.get)
            if moved[worst] > MOVED_SINCE_PLAN:
                raise RuntimeError(f'the arm moved since it was planned ({worst} by '
                                   f'{math.degrees(moved[worst]):.0f} deg): fold it back to '
                                   'its rest and run again')
        modes = {n: self.read(self.cal[n]['id'], REG_MODE, 1) for n in self.names}
        if any(modes.values()):
            raise RuntimeError(f'servos not in position mode (register 33): {modes}')
        flagged = {n: s['error'] for n, s in states.items() if s['error'] & ERROR_BITS}
        if flagged:
            raise RuntimeError(f'servo error flags before arming: {flagged}')
        self.error0 = {n: s['error'] for n, s in states.items()}
        self.volts0, _ = self.health(states)
        # A joint below full torque was left by a range test that stopped part
        # way: its held goal may be past what it pressed on. It gets the goal
        # where it is, read back, before full torque (after torque on, below).
        lowered = {n: states[n]['limit'] for n in self.arm_joints if states[n]['limit'] != 1000}
        # Torque already on (the lab left it holding): keep the goals it holds
        # by, so the arm does not sag a further gravity error when this takes over.
        if any(self.torque_state().values()):
            for n in self.names:
                if n in lowered:
                    continue
                held = self.read(self.cal[n]['id'], REG_GOAL, 2)
                if held < COUNTS and abs(held - counts[n]) * RAD_PER_COUNT < 0.05:
                    counts[n] = held
        # From here on the arm counts as armed: any stop goes through hold and
        # the release prompt. (A goal write turns STS torque on by itself.)
        self.goal = {n: self.to_rad(n, c) for n, c in counts.items()}
        self.armed, self.holding = True, False
        self.send_counts(counts)
        time.sleep(0.05)
        self.torque(True)
        torque = self.torque_state()
        if not all(torque.values()):
            off = [n for n, t in torque.items() if not t]
            raise RuntimeError(f'torque did not come on for {off}')
        # The jaw squeezes with half the servo's torque (RAM: back to full at power-off).
        sid = self.cal[self.gripper]['id']
        lo, hi = GRIP_TORQUE & 0xFF, GRIP_TORQUE >> 8
        self.link.transact(servo_ids.encode(sid, servo_ids.WRITE, (REG_TORQUE_LIMIT, lo, hi)))
        if self.read(sid, REG_TORQUE_LIMIT, 2) != GRIP_TORQUE:
            raise RuntimeError('the jaw did not take its 50% torque limit')
        # Full torque back for a joint a range test left lowered, but only once
        # that servo says its goal is where it is (a goal write is a broadcast
        # nobody answers).
        for n, limit in lowered.items():
            sid = self.cal[n]['id']
            back = False
            for _ in range(3):
                got = servo_ids.read(self.link, sid, REG_GOAL, 2)
                if got is not None and abs(got - counts[n]) <= 2:
                    back = True
                    break
                self.send_counts(counts)
            if not back:
                say(f'  WARN  {n} stays at torque limit {limit}: its goal could not be confirmed '
                    'where it is')
                continue
            self.link.transact(servo_ids.encode(sid, servo_ids.WRITE, (REG_TORQUE_LIMIT, 1000 & 0xFF,
                                                                     1000 >> 8)))
            if self.read(sid, REG_TORQUE_LIMIT, 2) != 1000:
                raise RuntimeError(f'{n} did not take its full torque limit')
            say(f'  {n}: its torque limit was {limit} (a range test stopped part way?); '
                'set back to full')

    def hold(self, states=None):
        """
        Stop where it is, torque on: every arm joint's goal becomes where it
        is, so nothing keeps pushing on what it ran into. The jaw keeps its
        goal, and so its squeeze on anything it holds. Once per stop (a
        second call would only snap the goals to a sagging reading again).
        Does nothing to a limp arm.
        """
        if not self.armed or self.holding or self.goal is None:
            return
        try:
            counts = {n: s['count'] for n, s in (states or self.states()).items()}
        except Exception as exc:  # noqa: BLE001
            say(f'  (hold: {exc})')
            return
        goal = dict(self.goal)
        for n in self.arm_joints:
            goal[n] = self.to_rad(n, counts[n])
        try:
            self.send(goal)
        except Exception as exc:  # noqa: BLE001
            say(f'  (hold: {exc})')
            return
        self.goal = goal
        self.holding = True

    def clip(self, name, rad):
        return min(max(rad, self.lower[name]), self.upper[name])

    def move(self, target, speed=None, label='', clip=True, careful=False):
        """
        Drive the joints named in `target` (the others keep their goal) along a
        straight line in joint space, from the goals last sent.

        From the last goals, not from where the encoders say: under gravity a
        joint sits a little below its goal, and starting each move from the
        reading would let the arm creep down a little more every move.
        `clip=False` is for going back to a pose the arm has measurably been in.
        `careful` is for going down near the table: tighter limits, and a
        stall stops it sooner.
        """
        if not self.armed:
            raise RuntimeError('torque is off')
        speed = speed or SPEED
        self.holding = False
        start = dict(self.goal)
        goal = dict(start)
        for n, rad in target.items():
            goal[n] = self.clip(n, rad) if clip else float(rad)
        span = max(abs(goal[n] - start[n]) for n in self.names)
        duration = max(1.5 * span / speed, 0.4)   # smoothstep peaks at 1.5x its mean speed
        steps = max(1, math.ceil(duration * RATE))
        track, settle = (CAREFUL_TRACK, CAREFUL_SETTLE) if careful else (TRACK_LIMIT, SETTLE_LIMIT)
        say(f'  move {label}: {span:.2f} rad in {duration:.1f} s')
        t0 = time.monotonic()
        loaded_since, peak_lag, peak_load, low_volts, sagging = {}, 0.0, 0.0, math.inf, 0
        for k in range(1, steps + 1):
            s = k / steps
            s = s * s * (3 - 2 * s)                 # ease in and out
            cmd = {n: start[n] + s * (goal[n] - start[n]) for n in self.names}
            self.send(cmd)
            self.goal = cmd
            if k % 2 == 0:
                states = self.states()
                now = time.monotonic()
                for n in self.arm_joints:           # the jaw is meant to push on what it holds
                    lag = abs(self.to_rad(n, states[n]['count']) - cmd[n])
                    peak_lag = max(peak_lag, lag)
                    peak_load = max(peak_load, states[n]['load'])
                    if lag > track:
                        self.hold(states)
                        raise RuntimeError(f'{n} fell {math.degrees(lag):.0f} deg behind its goal '
                                           'mid-move: blocked or overloaded. Holding where it is.')
                    if states[n]['load'] >= LOAD_STOP:
                        loaded_since.setdefault(n, now)
                        if now - loaded_since[n] >= LOAD_FOR:
                            self.hold(states)
                            raise RuntimeError(f'{n} at {states[n]["load"]:.0%} load for '
                                               f'{LOAD_FOR} s: stalled. Holding where it is.')
                    else:
                        loaded_since.pop(n, None)
                volts = min(st['volts'] for st in states.values())
                low_volts = min(low_volts, volts)
                # One low reading can be noise; two in a row is the supply.
                sagging = sagging + 1 if volts < self.volts0 * (1 - self.watch['supply_sag']) else 0
                try:
                    if sagging >= 2 or any(st['temp'] >= self.watch['temperature_c']
                                           or st['error'] & ERROR_BITS & ~self.error0.get(n, 0)
                                           for n, st in states.items()):
                        self.health(states)
                        if sagging >= 2:
                            raise RuntimeError(f'supply down to {volts:.1f} V from '
                                               f'{self.volts0:.1f} V')
                except RuntimeError as exc:
                    self.hold(states)
                    raise RuntimeError(f'{exc}, mid-move. Holding where it is.') from exc
                if careful:
                    q = {n: self.to_rad(n, st['count']) for n, st in states.items()}
                    rise = self.tool_at(q)[2] - self.tool_at(cmd)[2]
                    if rise > CAREFUL_RISE:
                        self.hold(states)
                        raise RuntimeError(f'the jaw is {rise * 1000:.0f} mm higher than sent: '
                                           'resting on something. Holding where it is.')
            delay = t0 + k / RATE - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            elif delay < -LATE_STOP:
                self.hold()
                raise RuntimeError(f'the move stalled for {-delay:.1f} s (paused?). Holding where '
                                   'it is; to stop, use Ctrl-C, not Ctrl-Z.')
            else:
                t0 -= delay      # late: push the rest of the move back, never compress it
        time.sleep(0.3)
        states = self.states()
        reached = {n: self.to_rad(n, st['count']) for n, st in states.items()}
        worst = max(self.arm_joints, key=lambda n: abs(reached[n] - goal[n]))
        error = abs(reached[worst] - goal[worst])
        if error > settle:
            self.hold(states)
            raise RuntimeError(f'{worst} stopped {math.degrees(error):.0f} deg short: '
                               'blocked, overloaded, or calibration is off')
        if careful:
            rise = self.tool_at(reached)[2] - self.tool_at(goal)[2]
            if rise > CAREFUL_RISE:
                self.hold(states)
                raise RuntimeError(f'the jaw stopped {rise * 1000:.0f} mm above where it was sent: '
                                   'resting on something. Holding where it is.')
        try:
            volts, hottest = self.health(states)
        except RuntimeError:
            self.hold(states)
            raise
        say(f'    reached: worst {worst} {math.degrees(error):.1f} deg off; on the way lag '
            f'{math.degrees(peak_lag):.1f} deg, load {peak_load:.0%}, supply down to '
            f'{min(low_volts, volts):.1f} V; {hottest} C')
        return reached

    def gripper_to(self, rad, label):
        return self.move({self.gripper: rad}, label=label)[self.gripper]

    def release(self):
        """
        Ask before going limp: a limp arm falls, and the jaw lets go of
        anything in it. Only an empty Enter releases; anything else, Ctrl-C or
        end of input leaves it holding (False).
        """
        if not self.armed:
            return True
        self.hold()
        prompt = ('Support the arm with a hand (the jaw lets go of anything it holds), then '
                  'press Enter on an empty line to release torque; anything else keeps it holding.')
        try:
            answer = input(f'\n>>> {prompt} ').strip().lower()
        except (KeyboardInterrupt, EOFError):
            answer = None
        if _log:
            _log.write(f'\n>>> {prompt} [answered {answer!r}]\n')
            _log.flush()
        if answer != '':
            say('\n  Left holding, torque ON. Release later with: '
                'make pick-place-terminal CMD=release')
            self.armed = False      # nothing more from this run; the servos keep holding
            return False
        self.torque(False)
        try:
            still = [n for n, t in self.torque_state().items() if t]
        except Exception as exc:  # noqa: BLE001  (a servo off the bus: send it again, say so)
            self.torque(False)
            say(f'  WARN  could not read the torque back ({exc}); sent off again')
            still = []
        if still:
            self.torque(False)
            say(f'  WARN  torque stayed on for {still}; sent off again')
        say('  torque off')
        return True

    # -- kinematics
    def arm_q(self, q):
        return [q[n] for n in self.arm_joints]

    def pose(self, q):
        return self.chain.pose(self.arm_q(q))

    def tool_at(self, q):
        return self.pose(q)[:3, 3]

    def pinch_at(self, q):
        pose = self.pose(q)
        return pose[:3, 3] + pose[:3, :3] @ PINCH

    def jaw_direction(self, q):
        """Which way the jaws close, in the table: the angle of the tool frame's x axis."""
        x = self.pose(q)[:3, 0]
        return math.atan2(x[1], x[0])

    def jaw_tilt(self, q):
        """Degrees the jaw leans from pointing straight down."""
        return math.degrees(math.acos(max(-1.0, min(1.0, -self.pose(q)[2, 2]))))

    def reach_of(self, xyz):
        """Horizontal distance from the pan axis."""
        return math.hypot(xyz[0] - self.chain.first_joint[0], xyz[1] - self.chain.first_joint[1])

    def pointing(self, xyz, tilt):
        """Straight down, leaned out from the pan axis by `tilt` degrees."""
        dx = xyz[0] - self.chain.first_joint[0]
        dy = xyz[1] - self.chain.first_joint[1]
        radial = np.array([dx, dy, 0.0]) / max(math.hypot(dx, dy), 1e-6)
        t = math.radians(tilt)
        return tuple(math.sin(t) * radial + math.cos(t) * POINT_DOWN)

    def _check_margin(self, q):
        for n, rad in q.items():
            if self.lower[n] <= rad <= self.upper[n]:
                continue
            if n in self.setup_limits and self.urdf_lower[n] <= rad <= self.urdf_upper[n]:
                raise kin.Unreachable(
                    f'{n} would be at {rad:.2f} rad, outside the {self.lower[n]:+.2f}..'
                    f'{self.upper[n]:+.2f} this setup allows (a stop the range test found, '
                    f'{self.setup_limits[n][2]}, kept {SETUP_MARGIN} rad clear of)')
            raise kin.Unreachable(f'{n} would be at {rad:.2f} rad, inside the '
                                  f'{MARGIN} rad margin of its limit')
        return q

    def _seed(self, seed):
        return {n: seed[n] for n in self.arm_joints} if seed else None

    def solve(self, xyz, seed, pointing):
        """Joint angles putting the jaw tip (the tool frame) at `xyz`, pointing as given."""
        # Half a millimetre and a degree and a half: far finer than the arm
        # repeats, and loose enough that the solver does not refuse a pose it
        # missed by a tenth of a millimetre.
        q = kin.solve(self.urdf, tuple(float(v) for v in xyz), pointing=pointing,
                      target=self.tool, base=self.base, seed=self._seed(seed),
                      tolerance=5e-4, angle_tolerance=math.radians(1.5), chain=self.chain)
        return self._check_margin(q)

    def solve_pinch(self, centre, seed, pointing):
        """Joint angles putting the middle of the pinch, not the jaw tip, at `centre`."""
        q = kin.solve(self.pinch_parents, tuple(float(v) for v in centre), pointing=pointing,
                      target='pinch_point', base=self.base, seed=self._seed(seed),
                      tolerance=5e-4, angle_tolerance=math.radians(1.5), chain=self.pinch_chain)
        self._check_margin(q)
        miss = np.linalg.norm(self.pinch_at(q) - np.asarray(centre, dtype=float))
        if miss > 0.001:
            raise kin.Unreachable(f'the pinch ends {miss * 1000:.1f} mm from its target')
        return q

    def misalign(self, q, direction):
        return 0.0 if direction is None else abs(wrap(self.jaw_direction(q) - direction))

    def align(self, q, centre, pointing, direction):
        """Roll the wrist, re-solving, until the jaws close along `direction` (same side)."""
        best = q
        for _ in range(5):
            error = wrap(direction - self.jaw_direction(q))
            if abs(error) < math.radians(2):
                break
            turned = dict(q)
            turned['wrist_roll'] = q['wrist_roll'] + 0.05
            rate = wrap(self.jaw_direction(turned) - self.jaw_direction(q)) / 0.05
            if abs(rate) < 0.3:      # rolling hardly turns the jaws in the table
                break
            seed = dict(q)
            seed['wrist_roll'] = self.clip('wrist_roll', q['wrist_roll'] + error / rate)
            try:
                q = self.solve_pinch(centre, seed, pointing)
            except kin.Unreachable:
                break
            if self.misalign(q, direction) < self.misalign(best, direction):
                best = q
        return best

    def plan_pinch(self, centre, direction=None, seed=None, max_misalign=None):
        """
        A pinch at `centre` and the hover point HOVER above it, with one jaw
        direction for both, so the jaw goes straight down and up.

        Tilts are tried from straight down; at each, the solve starts from the
        seed and from wrist rolls spread over the roll's range, and with
        `direction` (radians in the table, which way the jaws close, the fixed
        jaw's side included) the wrist is rolled to match it. The first tilt
        with a match within 20 deg wins. With `max_misalign`, nothing worse is
        accepted. Returns a dict.
        """
        centre = np.asarray(centre, dtype=float)
        rolls = np.linspace(self.lower['wrist_roll'], self.upper['wrist_roll'], 6)
        found, last = [], None
        for tilt in TILTS:
            pointing = self.pointing(centre, tilt)
            try:
                first = self.solve_pinch(centre, seed, pointing)
            except kin.Unreachable as exc:
                last = exc
                continue
            # Other wrist rolls, each started from that answer with only the
            # roll changed: from anywhere farther the solver's own restarts
            # take over and all land on the same roll.
            seeds = [first] + [dict(first, wrist_roll=float(r)) for r in rolls]
            options = []
            for start in seeds:
                try:
                    q = start if start is first else self.solve_pinch(centre, start, pointing)
                except kin.Unreachable as exc:
                    last = exc
                    continue
                if direction is not None:
                    q = self.align(q, centre, pointing, direction)
                try:
                    hover = self.solve(self.tool_at(q) + (0.0, 0.0, HOVER), q, pointing)
                except kin.Unreachable as exc:
                    last = exc
                    continue
                if abs(hover['wrist_roll'] - q['wrist_roll']) > 0.5:
                    continue                  # the wrist would spin on the way down
                options.append({'tilt': tilt, 'pinch': q, 'hover': hover,
                                'misalign': self.misalign(q, direction)})
                if options[-1]['misalign'] <= math.radians(5):
                    break
            found += options
            good = [o for o in options if o['misalign'] <= MAX_MISALIGN]
            if good:
                return min(good, key=lambda o: o['misalign'])
        if not found:
            raise kin.Unreachable(f'no pinch from above with the jaw tilted up to {TILTS[-1]} deg'
                                  + (f': {last}' if last else ''))
        best = min(found, key=lambda o: (o['misalign'], o['tilt']))
        if max_misalign is not None and best['misalign'] > max_misalign:
            raise kin.Unreachable(f'the best jaw line is {math.degrees(best["misalign"]):.0f} deg '
                                  'off the taught one')
        return best

    def tuck(self, start):
        """
        The start pose with only the elbow turned to TUCK_ELBOW (the jaw keeps
        whatever goal it has: it may be holding the part).

        Measured on this arm's folded rest (2026-12-09): that lifts the jaw up
        and back over the base, to about 310 mm high, never more than 10 mm
        farther out than it starts. The leg check proves it for the pose the
        arm is actually in before anything moves.
        """
        tucked = {n: start[n] for n in self.arm_joints}
        tucked['elbow_flex'] = TUCK_ELBOW
        return tucked

    def sweep(self, qa, qb):
        """
        Along the joint-space line qa -> qb: lowest jaw tip, lowest joint, how
        far out the jaw reaches while it is low (under LOW_JAW), and how far it
        drifts sideways from the straight line between its ends.
        """
        a, b = np.array(self.arm_q(qa)), np.array(self.arm_q(qb))
        pa, pb = self.tool_at(qa)[:2], self.tool_at(qb)[:2]
        seg = pb - pa
        low_tool = low_joint = math.inf
        far_low = drift = 0.0
        for s in np.linspace(0.0, 1.0, SAMPLES):
            frames = self.chain._origins(a + s * (b - a))
            tool = frames[-1][:3, 3]
            low_tool = min(low_tool, tool[2])
            low_joint = min(low_joint, min(f[2, 3] for f in frames[2:-1]))
            if tool[2] < LOW_JAW:
                far_low = max(far_low, self.reach_of(tool))
            t = 0.0 if not seg.any() else float(np.clip(np.dot(tool[:2] - pa, seg) / np.dot(seg, seg), 0, 1))
            drift = max(drift, float(np.linalg.norm(tool[:2] - (pa + t * seg))))
        return low_tool, low_joint, far_low, drift

    def check_leg(self, name, qa, qb, rule):
        """
        Refuse a leg before it is driven. Rules:
          rise      out of the rest: the jaw never lower than it starts (or
                    20 cm, if it starts higher than that), and
                    while it is low, never more than 15 mm farther out
          transit   the jaw never more than 10 mm below the lower end
          vertical  down or up to a pinch: never below the lower end, and no
                    more than 10 mm sideways
        """
        self.check_servo_limits(name, qb)
        low_tool, low_joint, far_low, drift = self.sweep(qa, qb)
        za, zb = self.tool_at(qa)[2], self.tool_at(qb)[2]
        problems = []
        if low_joint < FLOOR:
            problems.append(f'a joint passes {low_joint * 1000:.0f} mm over the table')
        if rule == 'rise':
            # Out of a low rest the jaw must only rise; from high up it may
            # come down, but not below 20 cm.
            if low_tool < min(za, RISE_FLOOR) - 0.005:
                problems.append(f'the jaw dips to {low_tool * 1000:.0f} mm, below '
                                f'{min(za, RISE_FLOOR) * 1000:.0f} mm')
            out = far_low - self.reach_of(self.tool_at(qa))
            if out > 0.015:
                problems.append(f'the jaw swings {out * 1000:.0f} mm farther out while it is low')
        elif rule == 'transit':
            if low_tool < min(za, zb) - 0.01:
                problems.append(f'the jaw dips to {low_tool * 1000:.0f} mm on the way')
        elif rule == 'vertical':
            if low_tool < min(za, zb) - 0.005:
                problems.append(f'the jaw dips to {low_tool * 1000:.0f} mm, below the pinch')
            if drift > 0.01:
                problems.append(f'the jaw drifts {drift * 1000:.0f} mm sideways')
        if problems:
            raise PlanError(f'{name}: ' + '; '.join(problems))
        say(f'  ok  {name:28s} jaw never below {low_tool * 1000:4.0f} mm')


# ------------------------------------------------------------ the camera

class Camera:
    def __init__(self, index, window):
        import cv2  # noqa: PLC0415
        camera_host = _load('camera_host', ROOT / 'scripts/camera_host.py')
        self.cv2 = cv2
        try:
            self.capture = camera_host.open_camera(index, 640, 480, autofocus=True)
        except RuntimeError as exc:
            raise RuntimeError(f'{exc} If the lab\'s Real camera panel or another app has the '
                               'camera, click Stop there and try again.') from exc
        self.window = window
        for _ in range(10):          # auto exposure settles
            self.capture.read()

    def frame(self, average=1):
        for _ in range(4):           # drop what is buffered
            self.capture.grab()
        frames = []
        for _ in range(average):
            ok, f = self.capture.read()
            if not ok:
                raise RuntimeError('the camera stopped giving pictures')
            frames.append(f.astype(np.float32))
        return (sum(frames) / len(frames)).astype(np.uint8)

    def show(self, image, path=None):
        if path:
            self.cv2.imwrite(str(path), image)
        if self.window:
            self.cv2.imshow('pick-place', image)
            self.cv2.waitKey(300)

    def blobs(self, mask, min_area=150):
        """
        Outlines of the solid shapes in a mask, largest first. Holes are filled
        before the noise is opened away, so a thin-walled hollow part stays one
        shape instead of being eroded to nothing.
        """
        cv2 = self.cv2
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        outer, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        filled = np.zeros_like(mask)
        cv2.drawContours(filled, outer, -1, 255, -1)
        filled = cv2.morphologyEx(filled, cv2.MORPH_OPEN, kernel)
        contours, _ = cv2.findContours(filled, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        contours = [c for c in contours if cv2.contourArea(c) >= min_area]
        return sorted(contours, key=cv2.contourArea, reverse=True)

    def centre(self, contour):
        m = self.cv2.moments(contour)
        return (m['m10'] / m['m00'], m['m01'] / m['m00'])

    def area(self, contour):
        return float(self.cv2.contourArea(contour))

    def grey(self, image):
        return self.cv2.cvtColor(image, self.cv2.COLOR_BGR2GRAY)

    def difference(self, empty, frame, threshold=30):
        """Where the picture differs from the empty table (blurred: for finding)."""
        cv2 = self.cv2
        a = cv2.GaussianBlur(self.grey(empty), (7, 7), 0)
        b = cv2.GaussianBlur(self.grey(frame), (7, 7), 0)
        _, mask = cv2.threshold(cv2.absdiff(a, b), threshold, 255, cv2.THRESH_BINARY)
        return mask

    def changed_pixels(self, empty, frame, threshold=30):
        """Pixel by pixel, unblurred: the object's own pixels, not the table through its middle."""
        raw = self.cv2.absdiff(self.grey(empty), self.grey(frame))
        return ((raw > threshold) * 255).astype(np.uint8)

    def learn_look(self, frame, contour, empty, changed):
        """
        How to find the object again: by hue if it is coloured, else by being
        brighter (white) or darker (black) than the table around it. Only its
        pixels that changed from the empty table count, so a hollow part does
        not learn the table seen through its middle.
        """
        cv2 = self.cv2
        inside = np.zeros(frame.shape[:2], np.uint8)
        cv2.drawContours(inside, [contour], -1, 255, -1)
        core = cv2.erode(inside, np.ones((3, 3), np.uint8)) & changed
        if np.count_nonzero(core) < 30:
            core = inside & changed
        ring = (cv2.dilate(inside, np.ones((31, 31), np.uint8))
                & ~cv2.dilate(inside, np.ones((11, 11), np.uint8)))
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        obj = hsv[core > 0]
        table = cv2.cvtColor(empty, cv2.COLOR_BGR2HSV)[ring > 0]
        if len(obj) < 30 or len(table) < 30:
            raise RuntimeError('too little of the object or the table around it to learn from')
        obj_s, obj_v = np.median(obj[:, 1]), np.median(obj[:, 2])
        table_s, table_v = np.median(table[:, 1]), np.median(table[:, 2])
        if obj_s >= 80 and obj_s > table_s + 40:
            saturated = obj[obj[:, 1] > 60]
            hue = saturated[:, 0].astype(int)
            mid = int(np.median(hue))
            offset = ((hue - mid + 90) % 180) - 90
            return {'kind': 'colour', 'hue': mid,
                    'hue_spread': int(max(8, min(20, 2.5 * np.std(offset)))),
                    'sat_min': int(max(60, np.percentile(saturated[:, 1], 10) * 0.7)),
                    'val_min': int(max(40, np.percentile(saturated[:, 2], 10) * 0.6))}
        sat_max = int(min(255, max(70, np.percentile(obj[:, 1], 90) + 30)))
        if obj_v > table_v + 40:
            return {'kind': 'bright', 'sat_max': sat_max,
                    'val_min': int((np.percentile(obj[:, 2], 25) + table_v) / 2)}
        if obj_v < table_v - 40:
            return {'kind': 'dark', 'sat_max': sat_max,
                    'val_max': int((np.percentile(obj[:, 2], 75) + table_v) / 2)}
        raise RuntimeError(f'the object (brightness {obj_v:.0f}, colour {obj_s:.0f}) does not stand '
                           f'out from the table ({table_v:.0f}, {table_s:.0f}): use an object of a '
                           'strong colour, or white on a dark table')

    def look_mask(self, frame, look):
        hsv = self.cv2.cvtColor(frame, self.cv2.COLOR_BGR2HSV)
        h, s, v = hsv[:, :, 0].astype(int), hsv[:, :, 1], hsv[:, :, 2]
        if look['kind'] == 'colour':
            near = np.abs(((h - look['hue'] + 90) % 180) - 90) <= look['hue_spread']
            mask = near & (s >= look['sat_min']) & (v >= look['val_min'])
        elif look['kind'] == 'bright':
            mask = (v >= look['val_min']) & (s <= look['sat_max'])
        else:
            mask = (v <= look['val_max']) & (s <= look['sat_max'])
        return mask.astype(np.uint8) * 255

    def inside(self, hull, point, margin=0.0):
        """Signed pixels of `point` inside the taught spots' outline (negative: outside)."""
        return self.cv2.pointPolygonTest(np.array(hull, np.float32),
                                         (float(point[0]), float(point[1])), True) + margin

    def choose(self, contours, area_hint, unique=False):
        """
        The blob nearest the taught size, within a factor of three; and the
        rest. With `unique`, None when a second blob fits nearly as well: two
        object-like things, and no telling which.
        """
        if not contours:
            return None, []
        if not area_hint:
            return contours[0], contours[1:]
        fits = [c for c in contours if 1 / 3 <= self.area(c) / area_hint <= 3]
        if not fits:
            return None, contours
        fits.sort(key=lambda c: abs(math.log(self.area(c) / area_hint)))
        best = fits[0]
        if unique and len(fits) > 1 and (abs(math.log(self.area(fits[1]) / area_hint))
                                         - abs(math.log(self.area(best) / area_hint))) < math.log(1.5):
            return None, contours
        return best, [c for c in contours if c is not best]

    def shift(self, before, after):
        """(pixels, response): how far the whole picture moved between two frames."""
        cv2 = self.cv2
        a, b = (np.float32(self.grey(x)) for x in (before, after))
        window = cv2.createHanningWindow(a.shape[::-1], cv2.CV_32F)
        (dx, dy), response = cv2.phaseCorrelate(a, b, window)
        return math.hypot(dx, dy), response

    def annotate(self, frame, contour, text, others=(), hull=None):
        cv2 = self.cv2
        image = frame.copy()
        if hull is not None:
            cv2.polylines(image, [np.array(hull, np.int32)], True, (0, 200, 255), 1)
        for other in others:
            cv2.drawContours(image, [other], -1, (0, 0, 255), 1)
        if contour is not None:
            cv2.drawContours(image, [contour], -1, (0, 255, 0), 2)
            u, v = self.centre(contour)
            cv2.drawMarker(image, (int(u), int(v)), (0, 0, 255), cv2.MARKER_CROSS, 20, 2)
        cv2.putText(image, text, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
        return image


def describe_look(look):
    if look['kind'] == 'colour':
        return f'by colour: hue {look["hue"]} +/- {look["hue_spread"]}'
    if look['kind'] == 'bright':
        return f'as brighter than the table: brightness >= {look["val_min"]}'
    return f'as darker than the table: brightness <= {look["val_max"]}'


# ------------------------------------------------------------- the modes

def stamp():
    return datetime.datetime.now().strftime('%Y-%m-%d_%H%M%S')


def camera_index(args, taught=None):
    if args.camera is not None:
        return args.camera
    if taught and 'camera' in taught:
        return taught['camera']['index']
    return 0


def show_state(arm):
    q = arm.positions()
    for n in arm.names:
        say(f'  {n:14s} {q[n]:+.3f} rad  {math.degrees(q[n]):+7.1f} deg')
    x, y, z = arm.tool_at(q)
    say(f'  jaw tip ({arm.tool}) at x {x * 1000:+.0f}  y {y * 1000:+.0f}  z {z * 1000:+.0f} mm '
        f'in {arm.base}')
    return q


def mode_check(arm, _args):
    t0 = time.monotonic()
    got = arm.sync_states()
    ms = (time.monotonic() - t0) * 1000
    say(f'  bus: one sync read answered by {len(got)} of 6 servos in {ms:.0f} ms'
        + ('' if len(got) == 6 else '  WARN  the rest fall back to slow one-by-one reads'))
    states = arm.states()
    volts, hottest = arm.health(states)
    torque = arm.torque_state()
    modes = {n: arm.read(arm.cal[n]['id'], REG_MODE, 1) for n in arm.names}
    flags = {n: s['error'] for n, s in states.items() if s['error']}
    say(f'  supply {volts:.1f} V, hottest servo {hottest} C, '
        f'torque on: {sum(torque.values())} of 6, '
        f'position mode: {"all" if not any(modes.values()) else modes}, '
        f'error flags: {flags or "none"}')
    say(f'  calibration: {arm.profile["calibration"]["record"]}')
    say('  servo limits: ' + ', '.join(f'{n} {lo}..{hi}' for n, (lo, hi) in arm.stored_limits().items()))
    show_state(arm)


def arm_with_go(arm, expect=None):
    say('\n  The arm will hold where it is, then move at most 0.5 rad/s.')
    say('  Keep the space around it clear and a hand near its power plug.')
    say('  Ctrl-C stops it where it is.')
    if ask('Type go to switch torque on:') != 'go':
        raise KeyboardInterrupt
    arm.arm_on(expect)
    say('  torque on, holding')


def mode_wiggle(arm, _args):
    """Each joint 0.15 rad toward the middle of its range and back, and proven to have moved."""
    q0 = show_state(arm)
    arm_with_go(arm, q0)
    start = dict(arm.goal)
    for n in arm.names:
        middle = (arm.lower[n] + arm.upper[n]) / 2
        step = 0.15 if middle >= start[n] else -0.15
        arm.check_servo_limits(n, {n: start[n] + step})
        say(f'\n  {n}: {step:+.2f} rad (toward the middle of its range), then back')
        out = arm.move({n: start[n] + step}, label=n)
        if abs(out[n] - start[n]) < 0.10:
            arm.hold()
            raise RuntimeError(f'{n} did not move: {math.degrees(abs(out[n] - start[n])):.0f} '
                               'of the 9 deg it was sent')
        back = arm.move({n: start[n]}, label='back', clip=False)
        if abs(back[n] - start[n]) > 0.08:
            arm.hold()
            raise RuntimeError(f'{n} did not come back: {math.degrees(abs(back[n] - start[n])):.0f} '
                               'deg off where it started')
    say('\n  wiggle done: every joint moved and came back')


def latest_teach():
    marker = OUT / 'teach-latest.txt'
    if not marker.exists():
        return None
    path = OUT / marker.read_text().strip()
    return path if path.exists() else None


def hold_problem(arm, q, pinch):
    """Why a hand-held pose will not do as a teach spot, or None."""
    tilt = arm.jaw_tilt(q)
    if tilt > 35:
        return f'the jaw leans {tilt:.0f} deg from straight down (35 at most)'
    if not -0.01 <= pinch[2] <= 0.06:
        return f'the pinch is {pinch[2] * 1000:.0f} mm above the table (it should be low, 0-60 mm)'
    return None


def mode_teach(arm, args, camera=None):
    if any(arm.torque_state().values()):
        say('\n  Teach needs the arm limp: you move it by hand.')
        arm.armed = True
        if not arm.release():
            raise KeyboardInterrupt
    camera = camera or Camera(camera_index(args), not args.no_window)
    cv2 = camera.cv2
    images = OUT / 'images'
    images.mkdir(parents=True, exist_ok=True)
    name = stamp()
    say('\n  TEACH. The arm stays limp: you move it by hand.')

    look, spots, area_hint, first_empty = None, [], None, None
    while len(spots) < args.spots:
        k = len(spots) + 1
        # A fresh empty picture each spot: the hand-folded arm never rests
        # quite the same way twice, and the difference must not see it.
        wait(f'Spot {k} of {args.spots}. Fold the arm to its rest, out of the way, and take the '
             'object off the table. Hands out of the picture')
        empty = camera.frame(average=5)
        if first_empty is None:
            first_empty = empty
            cv2.imwrite(str(images / f'{name}-empty.png'), empty)
        say('  Spread the spots over where you will pick from (about 18-30 cm in front of the '
            'arm, up to 15 cm either side), not in a line. Turn the object the same way each time.')
        wait(f'Put the object on spot {k}; arm folded away, hands out of the picture')
        frame = camera.frame(average=3)
        changed = camera.difference(empty, frame)
        if look is None:
            found = camera.blobs(changed)
            if not found:
                say('  Nothing differs from the empty table. Try again.')
                continue
            try:
                look = camera.learn_look(frame, found[0], empty, camera.changed_pixels(empty, frame))
            except RuntimeError as exc:
                say(f'  {exc}')
                continue
            say(f'  learnt the object {describe_look(look)}')
        # Every spot, the first included, measured the way the run will see it.
        mask = camera.look_mask(frame, look) & cv2.dilate(changed, np.ones((9, 9), np.uint8))
        contour, others = camera.choose(camera.blobs(mask), None)
        if contour is None:
            say('  The object is not found here. Move it a little, keep hands out, try again.')
            if not spots:
                look = None
            continue
        u, v = camera.centre(contour)
        area = camera.area(contour)
        camera.show(camera.annotate(frame, contour, f'spot {k}: ({u:.0f}, {v:.0f})', others),
                    images / f'{name}-spot{k}.jpg')
        say(f'  object at pixel ({u:.0f}, {v:.0f}), {area:.0f} px')
        if wait('Is the green outline on the object? (type n to redo this spot)') == 'n':
            if not spots:
                look = None
            continue
        side = (' with the fixed jaw on the same side as before' if spots else
                '; remember which side the fixed jaw is on, and keep it there for every spot')
        while True:
            wait('Now hold the gripper pointing straight DOWN, the object between its open jaws, '
                 f'low, as if about to pinch it{side}, then')
            q = arm.positions()
            pinch = arm.pinch_at(q)
            direction = arm.jaw_direction(q)
            problem = hold_problem(arm, q, pinch)
            if problem is None and spots:
                taught, _ = mean_direction([math.radians(s['jaw_deg']) for s in spots])
                if abs(wrap(direction - taught)) > math.pi / 2:
                    problem = 'the wrist is turned the other way round from the other spots'
            if problem:
                say(f'  Not that one: {problem}. Hold it again.')
                continue
            say(f'  pinch at x {pinch[0] * 1000:+.0f}  y {pinch[1] * 1000:+.0f}  '
                f'z {pinch[2] * 1000:+.0f} mm, jaw leaning {arm.jaw_tilt(q):.0f} deg, '
                f'closing toward {math.degrees(direction):.0f} deg')
            if ask('Keep this spot? [Y/n]') == 'n':
                continue
            break
        try:
            plan = arm.plan_pinch(pinch, direction, q, max_misalign=MAX_MISALIGN)
            say(f'  the arm can do this one itself: jaw {plan["tilt"]} deg from straight down, '
                f'{math.degrees(plan["misalign"]):.0f} deg off your wrist turn')
        except kin.Unreachable as exc:
            say(f'  NOTE: the arm cannot plan a pinch here by itself ({exc}). The spot still '
                'counts for the camera fit; picks near it will be refused.')
        spots.append({'pixel': [round(u, 1), round(v, 1)], 'area_px': round(area),
                      'pinch_xyz': [round(float(c), 4) for c in pinch],
                      'jaw_deg': round(math.degrees(direction), 1),
                      'joints': {n: round(q[n], 4) for n in arm.names}})
        area_hint = float(np.median([s['area_px'] for s in spots]))

    direction, spread = mean_direction([math.radians(s['jaw_deg']) for s in spots])
    grasp_z = float(np.mean([s['pinch_xyz'][2] for s in spots]))
    say(f'\n  jaws closed toward {math.degrees(direction):.0f} deg on average, '
        f'spread {math.degrees(spread):.0f} deg')

    while True:
        wait('Next: hold the gripper pointing down over the spot where the object should be '
             'put DOWN (anywhere it can reach, clear of where it is picked), then')
        q_place = arm.positions()
        place = arm.pinch_at(q_place)
        place[2] = grasp_z + DROP           # let go just above the height it was picked at
        try:
            plan = arm.plan_pinch(place, direction, q_place)
        except kin.Unreachable:
            try:
                plan = arm.plan_pinch(place, None, q_place)
            except kin.Unreachable as exc:
                say(f'  The arm cannot put it down there by itself ({exc}). Try a spot nearer '
                    'the middle of the work area.')
                continue
        if plan['tilt'] > 10:
            say(f'  The jaw would lean {plan["tilt"]} deg there, and the part would tip on the way '
                'down. Try a spot nearer the middle of the work area.')
            continue
        say(f'  place at x {place[0] * 1000:+.0f}  y {place[1] * 1000:+.0f} mm: '
            f'jaw {plan["tilt"]} deg from straight down')
        break

    prompt = ('Now fold the arm back to its rest, as at the start, supporting it (do not let it '
              'drop), then let go of it')
    while True:
        wait(prompt)
        rest = arm.positions()
        try:       # every run starts with this leg, from this pose
            arm.check_leg('rest -> tuck (up and back)', rest, arm.tuck(rest), 'rise')
            break
        except PlanError as exc:
            say(f'  That is not the folded rest: {exc}.')
            prompt = ('Fold it right back, as it was before teach: upper arm back, forearm down '
                      'beside it, jaw closed; then let go')

    pix = np.array([s['pixel'] for s in spots], np.float32)
    xy = np.array([s['pinch_xyz'][:2] for s in spots], np.float32)
    H, _ = cv2.findHomography(pix, xy, 0)
    if H is None:
        raise RuntimeError('the spots do not make a usable fit: spread them out, not in a line')
    mapped = cv2.perspectiveTransform(pix.reshape(-1, 1, 2), H).reshape(-1, 2)
    residual = np.linalg.norm(mapped - xy, axis=1) * 1000
    say(f'\n  camera fit: {", ".join(f"{r:.1f}" for r in residual)} mm per spot '
        '(4 spots fit exactly; from 5 on this is the fit\'s error)')
    if len(spots) > 4 and residual.max() > 15:
        say('  WARN  more than 15 mm off somewhere: a spot was misread, or the camera moved. '
            'Consider teaching again.')
    say(f'  pinch height {grasp_z * 1000:.0f} mm, spread '
        f'{np.ptp([s["pinch_xyz"][2] for s in spots]) * 1000:.0f} mm')
    hull = cv2.convexHull(pix.astype(np.int32)).reshape(-1, 2).tolist()
    if cv2.contourArea(np.array(hull, np.int32)) < 4 * area_hint:
        raise RuntimeError('the spots cover too small an area of the picture: spread them out')

    record = {
        'date': datetime.date.today().isoformat(),
        'method': 'scripts/pick_place.py teach: object on a spot, camera finds it, the limp '
                  'arm is held with the object in its jaws and the encoders give the pinch',
        'provenance': 'measured',
        'camera': {'index': camera_index(args), 'width': 640, 'height': 480,
                   'empty': f'images/{name}-empty.png'},
        'calibration': arm.profile['calibration']['record'],
        'tool_frame': arm.tool, 'base_frame': arm.base,
        'pinch_offset_tool_frame': [float(v) for v in PINCH],
        'look': look,
        'object_area_px': round(area_hint),
        'spots': spots,
        'homography_pixel_to_xy': [[round(float(v), 9) for v in row] for row in H],
        'fit_residual_mm': [round(float(r), 1) for r in residual],
        'grasp_z': round(grasp_z, 4),
        'jaw_deg': round(math.degrees(direction), 1),
        'jaw_spread_deg': round(math.degrees(spread), 1),
        'work_area_px': hull,
        'work_area_margin_px': int(max(30, math.sqrt(area_hint))),
        'place_xyz': [round(float(c), 4) for c in place],
        'place_joints': {n: round(q_place[n], 4) for n in arm.names},
        'rest_joints': {n: round(rest[n], 4) for n in arm.names},
    }
    OUT.mkdir(parents=True, exist_ok=True)
    path = OUT / f'teach-{name}.yaml'
    path.write_text(yaml.safe_dump(record, sort_keys=False))
    (OUT / 'teach-latest.txt').write_text(path.name + '\n')
    say(f'\n  saved {path.relative_to(ROOT)}')
    return record


def find_object(camera, taught, images, label, empty):
    """(u, v) of the object: like the object, changed from `empty`, and in the work area."""
    cv2 = camera.cv2
    frame = camera.frame(average=3)
    hull = taught['work_area_px']
    margin = taught['work_area_margin_px']
    changed = cv2.dilate(camera.difference(empty, frame), np.ones((9, 9), np.uint8))
    candidates = [c for c in camera.blobs(camera.look_mask(frame, taught['look']) & changed)
                  if camera.inside(hull, camera.centre(c), margin) >= 0]
    contour, others = camera.choose(candidates, taught['object_area_px'], unique=True)
    text = 'object' if contour is not None else (
        'two object-like things: which?' if candidates else 'object not found in the work area')
    camera.show(camera.annotate(frame, contour, text, others, hull), images / f'{label}.jpg')
    where = (images / f'{label}.jpg').relative_to(ROOT)
    if contour is None:
        raise RuntimeError(f'{text} (the yellow outline is the taught area): see {where}')
    u, v = camera.centre(contour)
    if camera.inside(hull, (u, v)) < -10:
        raise RuntimeError('the object is outside the taught spots (the yellow outline): move '
                           f'it inside, or teach a spot there. See {where}')
    return u, v


def mode_run(arm, args, camera=None, taught=None):
    if taught is None:
        path = OUT / args.teach if args.teach else latest_teach()
        if not path or not path.exists():
            raise RuntimeError('no teach yet: run teach first (or session)')
        taught = yaml.safe_load(path.read_text())
        say(f'  using {path.name}')
    if 'jaw_deg' not in taught or 'rest_joints' not in taught:
        raise RuntimeError('that teach is from an older version of this script: teach again')
    camera = camera or Camera(camera_index(args, taught), not args.no_window)
    cv2 = camera.cv2
    images = OUT / 'images'
    images.mkdir(parents=True, exist_ok=True)
    name = stamp()
    H = np.array(taught['homography_pixel_to_xy'])
    direction = math.radians(taught['jaw_deg'])
    step = go_on if args.step else (lambda _text: None)

    say('\n  RUN. Where the arm is now (it comes back here at the end):')
    q0 = show_state(arm)
    for _ in range(3):
        off = {n: abs(q0[n] - taught['rest_joints'][n]) for n in arm.arm_joints}
        worst = max(off, key=off.get)
        if off[worst] <= REST_TOLERANCE:
            break
        say(f'  The arm is not at its folded rest from teach ({worst} '
            f'{math.degrees(off[worst]):.0f} deg away).')
        wait('Fold it back to its rest as in teach, supporting it, then let go')
        q0 = show_state(arm)
    else:
        raise RuntimeError('the arm is not at its folded rest: fold it back and run again')

    # 1. See: an empty picture now, the arm at rest, so its white parts and
    # anything else that does not move cancel out of the difference.
    wait('Take the object off the table for a moment. Arm at rest, hands out of the picture')
    empty = camera.frame(average=5)
    reference = cv2.imread(str(OUT / taught['camera']['empty'])) if taught['camera'].get('empty') else None
    if reference is not None:
        moved, response = camera.shift(reference, empty)
        say(f'  the picture moved {moved:.1f} px since teach (match {response:.2f})')
        if moved > CAMERA_SHIFT_PX:
            raise RuntimeError('the camera (or the table) moved since teach: teach again')
    wait('Put the object in the taught area, turned as in teach; hands out of the picture')
    u, v = find_object(camera, taught, images, f'{name}-seen', empty)
    x, y = cv2.perspectiveTransform(np.array([[[u, v]]], np.float32), H)[0, 0]
    centre = (float(x), float(y), taught['grasp_z'])
    say(f'\n  object at pixel ({u:.0f}, {v:.0f}) -> x {x * 1000:+.0f}  y {y * 1000:+.0f} mm, '
        f'pinch height {centre[2] * 1000:.0f} mm')
    if args.step:
        go_on('Is the green outline on the object?')

    # 2. Plan every leg before anything moves.
    nearest = min(taught['spots'], key=lambda s: math.dist(s['pinch_xyz'][:2], centre[:2]))
    try:
        pick = arm.plan_pinch(centre, direction, nearest['joints'], max_misalign=MAX_MISALIGN)
    except kin.Unreachable as exc:
        raise RuntimeError(f'cannot pick it there: {exc}') from exc
    place_xyz = np.array(taught['place_xyz'], dtype=float)
    for _ in range(2):
        try:
            place = arm.plan_pinch(place_xyz, direction, taught['place_joints'])
        except kin.Unreachable:
            place = arm.plan_pinch(place_xyz, None, taught['place_joints'])
        # The part leans in the jaw by the change of tilt between pick and
        # place: let go higher by how far its end (up to 30 mm from the
        # pinch) dips, so it is set down, not pushed into the table.
        lean = abs(place['tilt'] - pick['tilt'])
        lift = 0.030 * math.sin(math.radians(lean))
        if place_xyz[2] >= taught['place_xyz'][2] + lift - 1e-4:
            break
        place_xyz[2] = taught['place_xyz'][2] + lift
    if lean > 30:
        raise RuntimeError(f'the jaw would lean {pick["tilt"]} deg at the pick and {place["tilt"]} '
                           'at the place, and the part would tip: put the object nearer the place '
                           'spot, or teach a place nearer the middle')
    if lift > 0:
        say(f'  the jaw leans {lean} deg differently at the place: letting go '
            f'{lift * 1000:.0f} mm higher')
    tuck = arm.tuck(q0)
    say(f'  pick: jaw {pick["tilt"]} deg from straight down, '
        f'{math.degrees(pick["misalign"]):.0f} deg off the taught jaw line')
    say(f'  place: jaw {place["tilt"]} deg from straight down')
    say('\n  checking every leg:')
    try:
        arm.check_leg('rest -> tuck (up and back)', q0, tuck, 'rise')
    except PlanError as exc:
        raise PlanError(f'{exc}. Fold the arm to its rest by hand (jaw closed) and run '
                        'again') from exc
    arm.check_leg('tuck -> over the object', tuck, pick['hover'], 'transit')
    arm.check_leg('over the object -> down', pick['hover'], pick['pinch'], 'vertical')
    arm.check_leg('over the object -> tuck', pick['hover'], tuck, 'transit')
    try:
        arm.check_leg('object -> over the place', pick['hover'], place['hover'], 'transit')
        carry = [(place['hover'], 'over the place spot', True)]
    except PlanError as exc:
        say(f'  ({exc}; going by the tuck instead)')
        arm.check_leg('tuck -> over the place', tuck, place['hover'], 'transit')
        carry = [(tuck, 'up by the tuck', False), (place['hover'], 'over the place spot', True)]
    arm.check_leg('over the place -> down', place['hover'], place['pinch'], 'vertical')
    arm.check_leg('over the place -> tuck', place['hover'], tuck, 'transit')

    # 3. Go, from exactly the pose all that was checked from.
    arm_with_go(arm, q0)
    open_jaw = {arm.gripper: arm.open_rad}
    arm.move(tuck, label='up and back, out of the way', clip=False)
    arm.move(open_jaw, label='open the jaw')
    step('Go over the object')
    arm.move(pick['hover'], label='over the object')
    step('Down to it')
    arm.move(pick['pinch'], speed=SPEED / 2, label='down', careful=True)
    step('Close the jaw')
    jaw = arm.gripper_to(arm.closed_rad, 'close')
    held = jaw > arm.closed_rad + HELD_MIN
    say(f'  jaw stopped at {math.degrees(jaw):+.1f} deg: '
        f'{"something is in it" if held else "closed (almost) all the way"}')
    if not held:
        lift = False
        if args.step:
            answer = ask('It may have missed. Lift anyway? [y/N; q stops]')
            if answer == 'q':
                raise KeyboardInterrupt
            lift = answer.startswith('y')
        if not lift:
            arm.move(open_jaw, label='open again')
            arm.move(pick['hover'], speed=SPEED / 2, label='up')
            arm.move(tuck, label='up and back', clip=False)
            arm.move(q0, label='back to rest', clip=False)
            raise RuntimeError('missed: nothing in the jaw. Check the outline and the camera fit, '
                               'or teach again')
    step('Lift it')
    arm.move(pick['hover'], speed=SPEED / 2, label='up')
    step('Carry it to the place spot')
    for target, label, clip in carry:
        arm.move(target, label=label, clip=clip)
    step('Put it down')
    arm.move(place['pinch'], speed=SPEED / 2, label='down', careful=True)
    arm.move(open_jaw, label='let go')
    arm.move(place['hover'], speed=SPEED / 2, label='up')
    arm.move(tuck, label='up and back', clip=False)
    arm.move(q0, label='back to rest', clip=False)
    frame = camera.frame(average=3)
    camera.show(camera.annotate(frame, None, 'done', hull=taught['work_area_px']),
                images / f'{name}-done.jpg')
    say(f'\n  pick and place done (picture: {(images / f"{name}-done.jpg").relative_to(ROOT)})')


def mode_session(arm, args):
    """Check, wiggle, teach (or reuse the last), pick: one guided session."""
    mode_check(arm, args)
    if ask('Wiggle each joint first? Recommended the first time. [Y/n]') != 'n':
        mode_wiggle(arm, args)
        if not arm.release():
            return
    taught = None
    last = latest_teach()
    if last and ask(f'Use the last teach, {last.name}? Only if the camera, table and arm have '
                    'not moved since. [y/N]') == 'y':
        taught = yaml.safe_load(last.read_text())
    camera = Camera(camera_index(args, taught), not args.no_window)
    if taught is None:
        taught = mode_teach(arm, args, camera)
    mode_run(arm, args, camera, taught)


def leg_reach(arm, qa, qb):
    """The farthest any joint of the arm, or the jaw tip, gets from the pan axis along qa -> qb."""
    a, b = np.array(arm.arm_q(qa)), np.array(arm.arm_q(qb))
    return max(max(arm.reach_of(f[:3, 3]) for f in arm.chain._origins(a + s * (b - a))[2:])
               for s in np.linspace(0.0, 1.0, SAMPLES))


def mode_fold(arm, _args):
    """
    From wherever the arm is held, back to just above its folded rest: the
    jaw up and in over the base first (it only rises), the base turned to
    the front with the arm pulled in, then down to FOLD_ABOVE. The release
    prompt after it lets the arm settle onto its rest, limp, under your hand.
    """
    q0 = show_state(arm)
    off = max(abs(q0[n] - FOLDED[n]) for n in arm.arm_joints)
    if off < REST_TOLERANCE:
        say('  already folded at its rest')
        return
    up = {n: q0[n] for n in arm.arm_joints}
    up.update(shoulder_lift=FOLD_ABOVE['shoulder_lift'], elbow_flex=FOLD_ELBOW,
              wrist_flex=FOLD_ABOVE['wrist_flex'], wrist_roll=FOLD_ABOVE['wrist_roll'])
    turned = dict(up, shoulder_pan=FOLDED['shoulder_pan'])
    above = {n: FOLD_ABOVE[n] for n in arm.arm_joints}
    say('\n  checking every leg:')
    try:
        arm.check_leg('up and in over the base', q0, up, 'rise')
    except PlanError as exc:
        raise PlanError(f'{exc}. From this pose, fold it by hand instead') from exc
    arm.check_leg('turn to the front', up, turned, 'transit')
    arm.check_leg('down to just above its rest', turned, above, 'transit')
    for name, qa, qb in (('turn to the front', up, turned), ('down', turned, above)):
        reach = leg_reach(arm, qa, qb)
        if reach > FOLD_REACH:
            raise PlanError(f'{name}: the jaw would reach {reach * 1000:.0f} mm out')
    say(f'  ok  the whole arm stays within {FOLD_REACH * 1000:.0f} mm of the base once over it')
    say('\n  Clear about 20 cm all round the base, behind it too, up to 35 cm high: hands, '
        'laptop, cables. If it stops partway, put a hand under the forearm before you let '
        'it go limp. To stop it, Ctrl-C (not Ctrl-Z).')
    arm_with_go(arm, q0)
    arm.move(up, speed=FOLD_SPEED, label='up and in over the base')
    arm.move(turned, speed=FOLD_SPEED, label='turn to the front')
    arm.move(above, speed=FOLD_SPEED, label='down to just above its rest')
    say('\n  holding just above its rest. Release it under your hand and it settles '
        'onto its rest.')


def mode_release(arm, _args):
    torque = arm.torque_state()
    if not any(torque.values()):
        say('  torque is already off on all six')
        return
    arm.armed = True
    arm.goal = arm.positions()
    arm.release()


def mode_view(args):
    """
    Camera only, no arm: a live picture for framing the bench.

    Every two seconds the frame is also written to images/view-latest.jpg,
    so someone else (Claude, in its own shell) can look at it too. The
    brightness line is for the lighting: the finder wants the object
    neither in shadow nor washed out.
    """
    camera = Camera(camera_index(args), window=True)
    cv2 = camera.cv2
    images = OUT / 'images'
    images.mkdir(parents=True, exist_ok=True)
    say('  live view: s saves a snapshot, q (in the picture window) quits')
    last = 0.0
    while True:
        frame = camera.frame()
        grey = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        dark = float(np.mean(grey < 25)) * 100
        bright = float(np.mean(grey > 235)) * 100
        image = frame.copy()
        h, w = grey.shape
        for k in (1, 2):              # thirds, to place the work area
            cv2.line(image, (w * k // 3, 0), (w * k // 3, h), (90, 90, 90), 1)
            cv2.line(image, (0, h * k // 3), (w, h * k // 3), (90, 90, 90), 1)
        text = (f'brightness {grey.mean():.0f}/255  too dark {dark:.0f}%  '
                f'washed out {bright:.0f}%')
        cv2.putText(image, text, (10, h - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2)
        cv2.imshow('pick-place', image)
        now = time.monotonic()
        if now - last > 2:
            cv2.imwrite(str(images / 'view-latest.jpg'), image)
            last = now
        key = cv2.waitKey(30) & 0xFF
        if key == ord('s'):
            path = images / f'view-{stamp()}.jpg'
            cv2.imwrite(str(path), image)
            say(f'  saved {path.relative_to(ROOT)}')
        elif key == ord('q'):
            break
    cv2.destroyAllWindows()


MODES = {'check': mode_check, 'wiggle': mode_wiggle, 'teach': mode_teach, 'run': mode_run,
         'session': mode_session, 'fold': mode_fold, 'release': mode_release, 'view': None}


def main(argv=None):
    global _log
    p = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    p.add_argument('mode', choices=MODES)
    p.add_argument('port', nargs='?', help='serial port (default: the only /dev/cu.usbmodem*)')
    p.add_argument('--camera', type=int, default=None,
                   help='camera number (default: the one teach used, else 0)')
    p.add_argument('--spots', type=int, default=6)
    p.add_argument('--teach', help='teach file in datasets/pick_place (default: the latest)')
    p.add_argument('--step', action=argparse.BooleanOptionalAction, default=True,
                   help='ask before each phase of the pick (default on)')
    p.add_argument('--no-window', action='store_true')
    args = p.parse_args(argv)
    if args.spots < 4:
        sys.exit('--spots must be at least 4 (5 or more to measure the fit)')

    OUT.mkdir(parents=True, exist_ok=True)
    _log = LOG_PATH.open('a')
    say(f'\n===== {stamp()}  pick_place {args.mode}')

    if args.mode == 'view':
        try:
            mode_view(args)
        except KeyboardInterrupt:
            pass
        return

    port = args.port
    if not port:
        found = sorted(pathlib.Path('/dev').glob('cu.usbmodem*'))
        if len(found) != 1:
            sys.exit(f'Give the serial port: found {[str(f) for f in found] or "none"}. '
                     'Is the arm plugged in and powered?')
        port = str(found[0])

    arm = Arm(port)
    say(f'  arm on {port}')
    say_setup_limits(arm)
    try:
        MODES[args.mode](arm, args)
    except KeyboardInterrupt:
        say('\n  stopped')
        arm.hold()
    except Exception as exc:  # noqa: BLE001
        say(f'\n  STOPPED: {exc}')
        arm.hold()
    finally:
        try:
            arm.release()
        finally:
            arm.link.close()
            say(f'===== end {args.mode}')


if __name__ == '__main__':
    main()
