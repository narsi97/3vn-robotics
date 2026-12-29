#!/usr/bin/env python3
# Copyright 2026 3VN Systems
# SPDX-License-Identifier: Apache-2.0
"""
The real SO-101's servo bus, from the Mac: the one place the arm's own
scripts talk to its six Feetech STS3215s. No ROS, no LeRobot driver.

    import so101_bus as bus
    arm = bus.Bus(port)            # pick_place.Arm adds the planning on top

Used by arm/pick_place.py, arm_range.py, policy_arm.py and
servo_limits.py. The wire itself (packets, checksums, a serial port or a
TCP socket) is arm/servo_ids.py; this module is everything above it
that those four share:

* the profile's calibration, counts <-> radians, refused unless measured
* the STS3215 registers used, sync reads of every servo's state in one
  packet, sync-written goals, reads retried, writes read back
* motion: goals at RATE (25 a second), never faster than SPEED (0.5
  rad/s), from the last goals sent, watched on every other tick
* the stops: a joint lagging its goal or stalled, two low supply
  readings in a row (on the way or just after a move), a hot servo or a
  new error flag hold the arm where it is, torque on; a goal outside a
  servo's own EEPROM limits is refused before anything moves
  (check_servo_limits)
* the range map: the stops the range test found narrow each joint's range
* the session log every arm script writes, and the release prompt

What it never does: write a servo's EEPROM (only servo_limits.py does,
and says so; the profile's p_gain is written only with the EEPROM lock
shut, so it lasts until power-off), move before the caller has asked the person at the arm,
or go limp without an empty Enter from them.

The records it reads (datasets/calibration/) are described in
docs/so101.md, "What the real arm leaves behind".
"""

import importlib.util
import math
import os
import pathlib
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

import yaml

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / 'arm'))
import servo_ids  # noqa: E402  (encode, parse, Link, read, write: the wire)


def load(name, path):
    """A module from a file, without its package (whose siblings import rclpy)."""
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


kin = load('kinematics', ROOT / 'src/threevn_control/threevn_control/kinematics.py')

PROFILE = ROOT / 'src/threevn_robot_description/config/so101_follower.yaml'
CALIBRATION = ROOT / 'datasets/calibration'
URDF = ROOT / 'vendor/so101/so101.urdf'

# STS3215 registers. Nothing in this module writes the EEPROM (below 40).
REG_MIN_LIMIT, REG_MAX_LIMIT = 9, 11   # EEPROM: the servo clamps every goal to these
REG_MODE = 33
# The position P gain (EEPROM area) and the EEPROM lock: with the lock
# shut (1), a gain written lasts until power-off. Read on the real servos
# 2026-12-12 (arm/gain_test.py): P 16, LeRobot's, lock 1.
REG_P, REG_LOCK = 21, 55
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
GRIP_TORQUE = 500    # of 1000: the jaw squeezes, it does not crush (LeRobot uses the same)
SETUP_MARGIN = 0.10  # rad kept clear of a stop the range test found (a clamp is plastic;
                     # a move can run a few degrees past its goal before it settles)
LATE_STOP = 0.5      # s: a move this far behind its schedule (paused, Ctrl-Z) stops
# The arm folded at rest, limp, with the wrist camera mount on, as read on
# 2026-12-17 (datasets/calibration/rest-2026-12-17.yaml): the lift and the
# elbow sit on their own stops, and the mount stays 3.8 mm off the shoulder
# in the lab's model. The rest read on 2026-12-09 with the stock gripper
# (elbow 1.198, wrist 1.591, roll 2.636 through today's zero) puts the mount
# into the shoulder at any roll. The arm rests at any pan; the fold turns it
# straight ahead. pick_place's fold stops short of the rest at FOLD_ABOVE,
# every joint a little off its stop, and lets it settle limp: the mount is
# 7.4 mm clear there and on the way down.
FOLDED = {'shoulder_pan': 0.0, 'shoulder_lift': -1.827, 'elbow_flex': 1.569,
          'wrist_flex': 1.341, 'wrist_roll': 1.582, 'gripper': 0.060}
FOLD_ABOVE = dict(FOLDED, shoulder_lift=-1.69, elbow_flex=1.42, wrist_flex=1.31)


# ------------------------------------------------------------ the session log

_log = None      # an open file: every arm script sets it to its own session.log


def log(text):
    if _log:
        _log.write(text + '\n')
        _log.flush()


def say(text=''):
    print(text, flush=True)
    log(text)


# ------------------------------------------------------------ the wire, a step up

def count_of(cal, rad):
    """The servo count for `rad` through one joint's calibration {zero_count, direction}."""
    return int(round(cal['zero_count'] + cal['direction'] * rad / RAD_PER_COUNT))


def rad_of(cal, count):
    return cal['direction'] * (count - cal['zero_count']) * RAD_PER_COUNT


def servo_turn(cal):
    """(lowest, highest) radians one joint's servo can be at: counts 0..4095 through its zero."""
    return tuple(sorted((rad_of(cal, 0), rad_of(cal, COUNTS - 1))))


def arm_urdf(text, cal):
    """
    The description `text` with each joint's limits as THIS arm turns it:
    the profile's `range_rad` where it gives one, and never past the
    servo's one turn through its zero. Upstream's description is upstream's
    arm: through the wrist roll's measured zero (1105, 2026-12-16) the
    roll turns -97..+263 deg, and the description's -157 is past the servo.
    Everything that plans reads its limits from this: both solvers, the
    margins, servo_limits.
    """
    root = ET.fromstring(text)
    for joint in root.iter('joint'):
        c, limit = cal.get(joint.get('name')), joint.find('limit')
        if c is None or limit is None or limit.get('lower') is None:
            continue
        lo, hi = c.get('range_rad') or (float(limit.get('lower')), float(limit.get('upper')))
        ends = servo_turn(c)
        limit.set('lower', f'{max(float(lo), ends[0]):.6f}')
        limit.set('upper', f'{min(float(hi), ends[1]):.6f}')
    return ET.tostring(root, encoding='unicode')


def word(sid, address, value):
    """A WRITE of a two-byte register, low byte first."""
    return servo_ids.encode(sid, servo_ids.WRITE, (address, value & 0xFF, value >> 8))


def read(link, sid, address, size, tries=3):
    """A register's value; a read that goes unanswered is tried again, then raises."""
    for _ in range(tries):
        value = servo_ids.read(link, sid, address, size)
        if value is not None:
            return value
    raise RuntimeError(f'servo {sid} did not answer a read of register {address}')


def write_confirmed(link, sid, address, size, value, send, tries=3):
    """
    `send()` a write, then read the register back, up to `tries` times: a
    reply now and then is lost on the bus, and a write is only done when
    the servo says it holds the value. True if it does.
    """
    for _ in range(tries):
        send()
        if servo_ids.read(link, sid, address, size) == value:
            return True
    return False


def find_port():
    """The one servo board plugged in, on any OS (servo_ids.find_ports); exits if
    there are none or several."""
    return servo_ids.the_port(None, ' Is the arm plugged in and powered?')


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


# ------------------------------------------------------------ the range map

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
    """(path, record) of the range map in use (range-latest.txt), or (path or None, None)."""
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
                    e['rad'] = rad_of(c, int(e['count']))
    misfit = range_map_misfit(record, profile, cal)
    if misfit:
        say(f'  (the range map {path.name} is not used: {misfit})')
        return path, None
    return path, record


def say_setup_limits(arm):
    for n, (lo, hi, source) in arm.setup_limits.items():
        say(f'  setup limit: {n} kept to {lo:+.2f}..{hi:+.2f} rad (a stop in {source})')


# ------------------------------------------------------------ the profile

def load_profile(path=None):
    """The follower's profile, refused unless its calibration is measured and usable."""
    profile = yaml.safe_load((path or PROFILE).read_text())
    if profile.get('calibration', {}).get('provenance') != 'measured':
        sys.exit('The profile calibration is not measured; calibrate first '
                 '(the lab real-arm panel, or make find-zero).')
    names = profile['arm']['joints'] + [profile['gripper']['joint']]
    cal = profile['joints']
    for n in names:
        c = cal[n]
        if c.get('direction') not in (1, -1) or not 0 <= int(c.get('zero_count', -1)) < COUNTS:
            sys.exit(f'The profile calibration of {n} is not usable: {c}')
        if 'range_rad' in c:
            lo, hi = (float(v) for v in c['range_rad'])
            ends = servo_turn(c)
            if not (ends[0] - RAD_PER_COUNT <= lo < hi <= ends[1] + RAD_PER_COUNT):
                sys.exit(f'The profile gives {n} the range {lo:+.4f}..{hi:+.4f} rad, past its servo: '
                         f'counts 0..{COUNTS - 1} through zero {c["zero_count"]} are '
                         f'{ends[0]:+.4f}..{ends[1]:+.4f}. A new zero needs a new range.')
    ids = [cal[n]['id'] for n in names]
    if len(set(ids)) != len(ids):
        sys.exit(f'The profile gives two joints one servo id: {ids}')
    return profile


class PlanError(RuntimeError):
    """A move, or a leg of one, failed its check before anything moved."""


# ------------------------------------------------------------ what every tick checks

class Watch:
    """
    The checks on each reading while torque drives the arm toward goals:
    a joint lagging its goal by more than `track`, a joint at full load
    for LOAD_FOR seconds, two low supply readings in a row (one can be
    noise on the bus), a hot servo or a new error flag. Each holds the
    arm where it is, torque on, and raises. Keeps the worst it has seen.
    """

    def __init__(self, arm, track=TRACK_LIMIT):
        self.arm, self.track = arm, track
        self.loaded_since, self.sagging = {}, 0
        self.peak_lag = self.peak_load = 0.0
        self.low_volts, self.low_servo = math.inf, None

    def supply(self, states):
        """(lowest volts now, low twice in a row): the supply's own check."""
        arm = self.arm
        lowest = min(states, key=lambda n: states[n]['volts'])
        volts = states[lowest]['volts']
        if volts < self.low_volts:
            self.low_volts, self.low_servo = volts, lowest
        self.sagging = self.sagging + 1 if volts < arm.volts0 * (1 - arm.watch['supply_sag']) else 0
        return volts, self.sagging >= 2

    def check(self, states, goal, during=''):
        """Every check on one reading, against the goals just sent; `during` names the stop."""
        arm, now = self.arm, time.monotonic()
        for n in arm.arm_joints:           # the jaw is meant to push on what it holds
            lag = abs(arm.to_rad(n, states[n]['count']) - goal[n])
            self.peak_lag = max(self.peak_lag, lag)
            self.peak_load = max(self.peak_load, states[n]['load'])
            if lag > self.track:
                arm.hold(states)
                raise RuntimeError(f'{n} fell {math.degrees(lag):.0f} deg behind its goal'
                                   f'{" " + during if during else ""}: blocked or overloaded. '
                                   'Holding where it is.')
            if states[n]['load'] >= LOAD_STOP:
                self.loaded_since.setdefault(n, now)
                if now - self.loaded_since[n] >= LOAD_FOR:
                    arm.hold(states)
                    raise RuntimeError(f'{n} at {states[n]["load"]:.0%} load for '
                                       f'{LOAD_FOR} s: stalled. Holding where it is.')
            else:
                self.loaded_since.pop(n, None)
        volts, sagging = self.supply(states)
        try:
            if sagging or arm.servo_trouble(states):
                arm.health(states)
                if sagging:
                    raise RuntimeError(f'supply down to {volts:.1f} V from {arm.volts0:.1f} V')
        except RuntimeError as exc:
            arm.hold(states)
            raise RuntimeError(f'{exc}{", " + during if during else ""}. '
                               'Holding where it is.') from exc


# ------------------------------------------------------------ the arm on its bus

class Bus:
    """
    Six STS3215s on one bus, in radians through the profile's calibration,
    with every stop above. Forward kinematics only (the jaw's height is a
    check on careful moves); planning is pick_place.Arm's.
    """

    def __init__(self, port):
        profile = load_profile()
        self.profile = profile
        self.arm_joints = profile['arm']['joints']
        self.gripper = profile['gripper']['joint']
        self.names = self.arm_joints + [self.gripper]
        self.cal = profile['joints']
        self.ids = [self.cal[n]['id'] for n in self.names]
        self.tool = profile['arm']['tool_frame']
        self.base = profile['arm']['base_frame']
        self.urdf = arm_urdf(URDF.read_text(), self.cal)
        self.chain = kin.Chain(self.urdf, target=self.tool, base=self.base)
        if list(self.chain.joints) != list(self.arm_joints):
            sys.exit(f'The URDF chain {self.chain.joints} is not the profile arm {self.arm_joints}')
        self._kinematics()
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
        self.lowest_volts = math.inf   # the lowest supply any read has seen: reset it to watch a span

    def _kinematics(self):
        """More frames for a subclass to set up, before the port is opened."""

    def _apply_range_map(self):
        """
        Narrow the range to what this setup allows: a stop the range test
        (arm/arm_range.py) found inside the URDF range, a table clamp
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
            # The rest lies limp ON its stops (the elbow on the one the range
            # test found), so it may be anywhere up to a stop itself; the
            # pose just above it is driven to, and keeps the margin.
            for what, pose, give in (('the folded rest', FOLDED, SETUP_MARGIN),
                                     ('just above it', FOLD_ABOVE, 0.0)):
                if not lo - give <= pose[n] <= hi + give:
                    say(f'  WARN  the range map {path.name} keeps {n} to {lo:+.2f}..{hi:+.2f} rad, '
                        f'which leaves out {what} ({pose[n]:+.2f})')
            self.lower[n], self.upper[n] = lo, hi
            narrowed[n] = (lo, hi, path.name)
        return narrowed

    # -- conversions
    def to_count(self, name, rad):
        count = count_of(self.cal[name], rad)
        if not 0 <= count < COUNTS:
            raise RuntimeError(f'{name} at {rad:+.2f} rad is count {count}, outside the servo')
        return count

    def to_rad(self, name, count):
        return rad_of(self.cal[name], count)

    # -- reads
    def read(self, sid, address, size, tries=3):
        return read(self.link, sid, address, size, tries)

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
        self.lowest_volts = min(self.lowest_volts, min(s['volts'] for s in states.values()))
        return states

    def counts(self):
        return {n: s['count'] for n, s in self.states().items()}

    def positions(self):
        return {n: self.to_rad(n, c) for n, c in self.counts().items()}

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
                                'servo is set to (python3 arm/servo_limits.py show)')

    def torque_state(self):
        return {n: self.read(self.cal[n]['id'], REG_TORQUE, 1) for n in self.names}

    def servo_trouble(self, states):
        """A servo at the temperature limit, or with an error flag it did not have at arming."""
        return any(s['temp'] >= self.watch['temperature_c']
                   or s['error'] & ERROR_BITS & ~self.error0.get(n, 0)
                   for n, s in states.items())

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

    # -- writes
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

    def set_torque_limit(self, joint, value):
        """A joint's torque limit (RAM: back to the EEPROM's at power-off), read back."""
        sid = self.cal[joint]['id']
        packet = word(sid, REG_TORQUE_LIMIT, value)
        if not write_confirmed(self.link, sid, REG_TORQUE_LIMIT, 2, value,
                               lambda: self.link.transact(packet)):
            raise RuntimeError(f'{joint} did not take a torque limit of {value}')

    def set_gains(self):
        """
        Each joint's p_gain from the profile, written with its EEPROM lock
        shut (RAM: the servo's own comes back at power-off) and read back.
        Something else (LeRobot's configure) may have changed it since the
        last start. A joint with no p_gain keeps the servo's own.
        """
        for n in self.names:
            want = self.cal[n].get('p_gain')
            if not want:
                continue
            sid = self.cal[n]['id']
            lock, was = self.read(sid, REG_LOCK, 1), self.read(sid, REG_P, 1)
            if lock != 1:
                raise RuntimeError(f'{n} (servo {sid}) has its EEPROM lock open (register 55 = '
                                   f'{lock}): a gain written now would stay after power-off. '
                                   'Power the servos off and on, then start again.')
            if was == want:
                continue
            if not write_confirmed(self.link, sid, REG_P, 1, want,
                                   lambda: servo_ids.write(self.link, sid, REG_P, want)):
                raise RuntimeError(f'{n} (servo {sid}) did not take P {want}')
            say(f'  {n}: P {was} -> {want} (the profile\'s; until power-off)')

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
        self.set_gains()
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
        self.link.transact(word(sid, REG_TORQUE_LIMIT, GRIP_TORQUE))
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
            self.link.transact(word(sid, REG_TORQUE_LIMIT, 1000))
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
        watch = Watch(self, track)
        for k in range(1, steps + 1):
            s = k / steps
            s = s * s * (3 - 2 * s)                 # ease in and out
            cmd = {n: start[n] + s * (goal[n] - start[n]) for n in self.names}
            self.send(cmd)
            self.goal = cmd
            if k % 2 == 0:
                states = self.states()
                watch.check(states, cmd, during='mid-move')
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
            # The supply's own rule, as on the way: low twice in a row stops the arm, the last
            # reading on the way counted. Seven of the eight stops for the supply up to
            # 2026-12-28 were one reading here. A servo's trouble waits for nothing.
            first, _ = watch.supply(states)
            if watch.sagging == 1 and not self.servo_trouble(states):
                time.sleep(2 / RATE)            # as far apart as the readings on the way
                states = self.states()
                again, sagging = watch.supply(states)
                if not sagging:
                    say(f'    supply {first:.1f} V just after the move, {again:.1f} V on reading it '
                        'again: a short dip, going on')
            volts, hottest = self.health(states)
        except RuntimeError:
            self.hold(states)
            raise
        say(f'    reached: worst {worst} {math.degrees(error):.1f} deg off; on the way lag '
            f'{math.degrees(watch.peak_lag):.1f} deg, load {watch.peak_load:.0%}, supply down to '
            f'{min(watch.low_volts, volts):.1f} V; {hottest} C')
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
        log(f'\n>>> {prompt} [answered {answer!r}]')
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

    # -- forward kinematics
    def arm_q(self, q):
        return [q[n] for n in self.arm_joints]

    def pose(self, q):
        return self.chain.pose(self.arm_q(q))

    def tool_at(self, q):
        return self.pose(q)[:3, 3]

    def reach_of(self, xyz):
        """Horizontal distance from the pan axis."""
        return math.hypot(xyz[0] - self.chain.first_joint[0], xyz[1] - self.chain.first_joint[1])
