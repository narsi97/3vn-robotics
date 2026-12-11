#!/usr/bin/env python3
# Copyright 2026 3VN Systems
# SPDX-License-Identifier: Apache-2.0
"""
Find where each joint of the real SO-101 really stops: a gentle, powered
range test, one joint at a time.

    make arm-range-terminal          the test, guided, in Terminal
    make arm-range                   the same, in this shell

What it measures
----------------
Every joint is driven slowly from a safe pose toward each end of the range
the software may use (the URDF's, which the servos' stored limits now
match), with its own torque turned down. If it meets something on the way,
it falls behind its moving goal: that is a stop. The arm stops pushing at
once, settles at full torque, checks with a push harder than the test's
own that it is a real stop and not weakness, and backs off. A joint that
gets all the way is free over the whole range.

Out of that comes a range map, joint by joint and end by end:
  stop     a hard stop at this angle (the gripper's closed stop is its zero)
  free     no stop before the end of the software range
  table    the sweep was cut short where the arm would near the table
  weak     it fell behind at low torque but moved on at full: not a stop,
           and the range beyond it was not tested
  overrun  it ran ahead of its goal (gravity stronger than the test torque)
  cable    wrist roll only: it has no hard stop, so anything that holds it
           back is the gripper's cable, and it is not pushed on
A stop inside the range the software uses is printed as a problem, so the
limits or the calibration get fixed before a pick runs into it. The map is
saved in datasets/calibration/range-<date>.yaml. Nothing is written to the
servos' EEPROM or to the profile: that is a separate step.

Safety
------
* Every sweep is checked through the kinematics just before it runs, from
  the pose the arm is really in: no joint of the arm (or the jaw tip)
  within 6 cm of the table, nor farther than 28 cm from the base. A sweep
  that would is cut short there.
* Torque goes on only after `go`, from wherever the arm is (folded first,
  by pick_place's fold, if it is not at its rest).
* The joint under test is limited to 15-50% of its torque; the others hold
  at full. Any other joint falling behind, the joint under test running
  ahead, a sagging supply or a servo error flag stops everything, holding.
* Ctrl-C stops it where it is, the goal snapped to where the joint is
  before full torque comes back. At the end, or on any stop, it holds until
  you support the arm and press Enter on an empty line.
"""

import argparse
import datetime
import math
import pathlib
import sys
import time

import numpy as np
import yaml

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / 'scripts'))
import pick_place as pp  # noqa: E402
import servo_ids as si  # noqa: E402


def say(text=''):
    pp.say(text)


CLEAR = 0.06         # m: no joint of the arm, nor the jaw tip, nearer the table than this
                     # (the jaw and gripper bodies hang about 1 cm below those points)
REACH_MAX = 0.28     # m: nor farther than this from the pan axis
SEEK_LAG = 0.07      # rad behind the moving goal: it has met something
FREE_LAG = 0.02      # rad: at the sweep's end and this close to its goal, the sweep was free
CONFIRM = 0.12       # rad past where it settled: a push harder than the test's own
SETTLE = 0.3         # s at full torque before the confirming push, and for the push
BACKOFF = 0.05       # rad: away from a stop once found
RAMP = 0.3           # s to reach seek speed
STEP = 0.02          # rad: how finely a sweep is checked through the kinematics
OTHERS_LAG = 0.15    # rad: a joint not under test falling this far behind stops everything
ZERO_SLACK = 30      # counts: a gripper closing this near its zero is just its zero
# Torque limit (of 1000) and speed (rad/s) for the joint under test.
TORQUE = {'shoulder_pan': 350, 'shoulder_lift': 500, 'elbow_flex': 500,
          'wrist_flex': 350, 'wrist_roll': 150, 'gripper': 300}
SPEED = {'shoulder_pan': 0.25, 'shoulder_lift': 0.15, 'elbow_flex': 0.15,
         'wrist_flex': 0.15, 'wrist_roll': 0.20, 'gripper': 0.20}
# Wrist roll has no hard stop: what holds it back is the gripper's cable. It
# stops at the first sign of load, with a tighter lag, and is never pushed.
ROLL_LOAD, ROLL_LAG = 0.12, 0.05
FULL = {'gripper': pp.GRIP_TORQUE}      # everything else: 1000
# The confirming push: harder than the sweep's own torque, so a joint only
# weak at that torque moves on, but well short of full: what it pushes
# against may be a plastic clamp. The gravity joints need the most.
CONFIRM_TORQUE = {'shoulder_pan': 500, 'shoulder_lift': 800, 'elbow_flex': 800,
                  'wrist_flex': 550, 'gripper': 450}

FOUND = {}                              # the map so far, kept if the test stops part way
PARK = dict(pp.FOLD_ABOVE)              # just above the folded rest
# The fold's pose over the base: forearm up, leaning forward, compact.
COMPACT = dict(pp.FOLD_ABOVE, elbow_flex=pp.FOLD_ELBOW)
# The same with the wrist straight: the elbow can fold all the way without
# bringing the jaw down to the table.
STRAIGHT = dict(COMPACT, wrist_flex=0.0)
BEYOND = 0.03        # rad: a sweep aims this far past the URDF's limit, no farther
# (joint, pose it is tested from, directions). The jaw opens high, clear of
# the table and base. The lift from PARK: backward it folds toward its rest
# stop; forward the table bound ends it long before a stop.
PLAN = [('gripper', COMPACT, (-1, 1)), ('shoulder_pan', COMPACT, (-1, 1)),
        ('wrist_roll', COMPACT, (-1, 1)), ('wrist_flex', COMPACT, (-1, 1)),
        ('elbow_flex', COMPACT, (-1,)), ('elbow_flex', STRAIGHT, (1,)),
        ('shoulder_lift', PARK, (-1, 1))]


# ------------------------------------------------------------ geometry

def points(arm, q):
    """Every joint of the arm from the elbow out, and the jaw tip, in the base frame."""
    return [f[:3, 3] for f in arm.chain._origins(np.array(arm.arm_q(q)))[2:]]


def problem(arm, q):
    """Why the arm may not be in pose q, or None."""
    for p in points(arm, q):
        if p[2] < CLEAR:
            return f'a joint {p[2] * 1000:.0f} mm over the table'
        if arm.reach_of(p) > REACH_MAX:
            return f'a joint {arm.reach_of(p) * 1000:.0f} mm from the base'
    return None


def path_problem(arm, qa, qb):
    """The first problem along the joint-space line qa -> qb, or None."""
    a, b = np.array(arm.arm_q(qa)), np.array(arm.arm_q(qb))
    for s in np.linspace(0.0, 1.0, pp.SAMPLES):
        q = dict(zip(arm.arm_joints, a + s * (b - a)))
        why = problem(arm, q)
        if why:
            return why
    return None


def end_of_range(arm, joint, sign):
    """
    (where the sweep aims, why): the software range's end, or just inside the
    servo's stored limit when that comes first ('servo limit': past it is
    not tested, the servo will not go there).
    """
    c = arm.cal[joint]
    lo, hi = arm.stored_limits()[joint]
    if hi == 0:                      # a simulated bus stores none: the URDF's limits
        lo = arm.to_count(joint, arm.lower[joint] - pp.MARGIN)
        hi = arm.to_count(joint, arm.upper[joint] + pp.MARGIN)
    ends = sorted(arm.to_rad(joint, x) for x in (lo + 5 * c['direction'], hi - 5 * c['direction']))
    if sign > 0:
        if ends[1] < arm.upper[joint]:
            return ends[1], 'servo limit'
        return min(ends[1], arm.upper[joint] + pp.MARGIN + BEYOND), 'end of range'
    if ends[0] > arm.lower[joint]:
        return ends[0], 'servo limit'
    return max(ends[0], arm.lower[joint] - pp.MARGIN - BEYOND), 'end of range'


def plan_sweep(arm, joint, pose, sign):
    """(target rad, why it ends there): the end of range, or where the table bound cuts it."""
    end, reason = end_of_range(arm, joint, sign)
    if joint == arm.gripper:
        return end, reason
    here = pose[joint]
    last = here
    for x in np.arange(here, end, sign * STEP).tolist() + [end]:
        why = problem(arm, dict(pose, **{joint: x}))
        if why:
            return last, f'cut short: {why}'
        last = x
    return end, reason


# ------------------------------------------------------------ the bus

def set_torque_limit(arm, joint, value):
    sid = arm.cal[joint]['id']
    packet = si.encode(sid, si.WRITE, (pp.REG_TORQUE_LIMIT, value & 0xFF, value >> 8))
    for _ in range(3):
        arm.link.transact(packet)
        if si.read(arm.link, sid, pp.REG_TORQUE_LIMIT, 2) == value:
            return
    raise RuntimeError(f'{joint} did not take a torque limit of {value}')


def full_torque(arm, joint):
    set_torque_limit(arm, joint, FULL.get(joint, 1000))


def check_limits(states, limits):
    """
    A servo that browns out restarts with its torque limit back at its
    EEPROM's Max_Torque_Limit (register 16; 1000 on most joints here): the
    joint under test would then push at full strength. Every state read
    carries the torque limit, so this is checked on every tick. `limits`
    maps joints to the torque limit they should have.
    """
    for n, want in limits.items():
        if states[n]['limit'] != want:
            raise RuntimeError(f'{n} has a torque limit of {states[n]["limit"]}, not {want}: the '
                               'servo restarted, most likely from the supply dipping. Holding '
                               'where it is.')


def check_states(arm, states):
    if any(st['temp'] >= arm.watch['temperature_c'] or
           st['error'] & pp.ERROR_BITS & ~arm.error0.get(n, 0) for n, st in states.items()):
        arm.health(states)


class Watch:
    """What every tick checks while a joint is tested: the other joints, the supply, the servos."""

    def __init__(self, arm, joint):
        self.arm, self.joint = arm, joint
        self.sagging = 0
        self.low_volts, self.low_servo = math.inf, None
        self.last_q = {}       # the last good reading: where the joint is, without asking again

    def tick(self, limits):
        arm, joint = self.arm, self.joint
        states = arm.states()
        q = {n: arm.to_rad(n, st['count']) for n, st in states.items()}
        self.last_q = q
        for n in arm.arm_joints:
            if n != joint and abs(q[n] - arm.goal[n]) > OTHERS_LAG:
                raise RuntimeError(f'{n} fell {math.degrees(abs(q[n] - arm.goal[n])):.0f} deg '
                                   f'behind while {joint} was tested. Holding where it is.')
        lowest = min(states, key=lambda n: states[n]['volts'])
        volts = states[lowest]['volts']
        if volts < self.low_volts:
            self.low_volts, self.low_servo = volts, lowest
        # One low reading can be noise on the bus; two in a row is the supply.
        # A dip that restarted a servo shows in its torque limit, every tick.
        self.sagging = self.sagging + 1 if volts < arm.volts0 * (1 - arm.watch['supply_sag']) else 0
        if self.sagging >= 2:
            raise RuntimeError(f'supply down to {volts:.1f} V from {arm.volts0:.1f} V while '
                               f'{joint} was at {q[joint]:+.2f} rad. Holding where it is.')
        check_limits(states, limits)
        check_states(arm, states)
        return states, q

    def hold_for(self, seconds, limits):
        """Wait `seconds`, still checking every tick. Returns the last positions."""
        t0 = time.monotonic()
        q = None
        while True:
            _, q = self.tick(limits)
            if time.monotonic() - t0 >= seconds:
                return q
            time.sleep(1 / pp.RATE)


def goal_at(arm, joint, rad):
    goal = dict(arm.goal)
    goal[joint] = rad
    arm.send(goal)
    arm.goal = goal


def goal_back(arm, joint, rad, tries=3):
    """
    Bring the joint's goal back to `rad` (where it is) and read it back from
    that servo: a goal is a broadcast write nobody answers, and only a goal
    known to be back may have full torque behind it. True if it holds it.
    """
    sid = arm.cal[joint]['id']
    want = arm.to_count(joint, rad)
    for _ in range(tries):
        goal_at(arm, joint, rad)
        got = si.read(arm.link, sid, pp.REG_GOAL, 2)
        if got is not None and abs(got - want) <= 2:
            return True
    return False


# ------------------------------------------------------------ one sweep

def seek(arm, joint, target):
    """
    Drive `joint` toward `target` at low torque. Returns (kind, rad, supply),
    kind one of stop, free, weak, overrun, cable; supply the lowest reading on
    the way and the servo that gave it. The other joints hold their goals at
    full torque throughout.
    """
    start = arm.goal[joint]
    sign = 1.0 if target > start else -1.0
    distance = abs(target - start)
    speed = SPEED[joint]
    roll = joint == 'wrist_roll'
    lag_limit = ROLL_LAG if roll else SEEK_LAG
    say(f'  {joint} {"up" if sign > 0 else "down"} toward {target:+.2f} rad '
        f'({distance:.2f} rad at {speed} rad/s, torque {TORQUE[joint] / 10:.0f}%)')
    def limits(this):
        out = {n: FULL.get(n, 1000) for n in (joint, arm.gripper)}
        out[joint] = this
        return out

    watch = Watch(arm, joint)
    kind = at = None
    # Whether the goal is at or behind where the joint is: only then may full
    # torque come back. While it sweeps or pushes, the goal is ahead of it.
    safe = True
    try:
        set_torque_limit(arm, joint, TORQUE[joint])
        t0 = time.monotonic()
        k = 0
        loaded = 0
        while True:
            k += 1
            t = k / pp.RATE
            travelled = speed * (t - RAMP / 2) if t > RAMP else speed * t * t / (2 * RAMP)
            cmd = start + sign * min(max(travelled, 0.0), distance)
            safe = False
            goal_at(arm, joint, cmd)
            states, q = watch.tick(limits(TORQUE[joint]))
            lag = sign * (cmd - q[joint])
            if -lag > SEEK_LAG or sign * (q[joint] - target) > 0.02:
                kind, at = 'overrun', q[joint]
                break
            if roll:
                loaded = loaded + 1 if states[joint]['load'] >= ROLL_LOAD else 0
                if loaded >= 3 or lag > lag_limit:
                    kind, at = 'cable', q[joint]
                    break
            elif lag > lag_limit:
                kind, at = 'stop', q[joint]
                break
            if travelled >= distance and lag < FREE_LAG:
                kind, at = 'free', q[joint]
                break
            if travelled >= distance + speed * 1.0:   # a second at the end and still behind
                kind, at = ('cable' if roll else 'stop'), q[joint]
                break
            delay = t0 + t - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            elif delay < -pp.LATE_STOP:
                raise RuntimeError('the sweep stalled (paused?). Holding where it is.')
            else:
                t0 -= delay
        if kind == 'free':
            at = min(max(at, min(start, target)), max(start, target))
        safe = goal_back(arm, joint, q[joint])    # stop pushing: the goal where it is
        if not safe:
            raise RuntimeError(f'{joint} did not take its goal back. Holding where it is.')
        full_torque(arm, joint)
        if kind == 'stop':
            # Settle at full torque, the goal where it is (gravity's droop is
            # measured out), then push harder than the sweep did, but well
            # short of full: a real stop does not give; a joint that was only
            # weak at the sweep's torque moves on.
            settled = watch.hold_for(SETTLE, limits(FULL.get(joint, 1000)))[joint]
            set_torque_limit(arm, joint, CONFIRM_TORQUE[joint])
            safe = False
            goal_at(arm, joint, settled + sign * CONFIRM)
            pushed = watch.hold_for(SETTLE, limits(CONFIRM_TORQUE[joint]))[joint]
            safe = goal_back(arm, joint, pushed)
            if not safe:
                raise RuntimeError(f'{joint} did not take its goal back. Holding where it is.')
            if sign * (pushed - settled) > CONFIRM / 2:
                kind = 'weak'
            at = settled
    except BaseException:
        # Before full torque comes back, the goal goes to where the joint was
        # last read: never left past whatever it ran into. No fresh read (the
        # bus may be what failed); a goal is a broadcast write, no reply needed.
        if not safe:
            try:
                safe = goal_back(arm, joint, watch.last_q.get(joint, start))
            except BaseException:  # noqa: BLE001  (a second Ctrl-C too)
                pass
        raise
    finally:
        if safe:
            full_torque(arm, joint)
        else:
            arm._goal_unsafe = joint
            say(f'  {joint} left at its test torque: its goal could not be brought back to '
                'where it is')
    if kind in ('stop', 'cable', 'weak'):
        arm.move({joint: at - sign * BACKOFF}, label='back off', clip=False)
    say(f'    {kind} at {at:+.3f} rad (count {arm.to_count(joint, at)}); supply down to '
        f'{watch.low_volts:.1f} V on the way ({watch.low_servo})')
    return kind, at, (round(watch.low_volts, 1), watch.low_servo)


# ------------------------------------------------------------ the test

def go_to(arm, pose, label):
    target = {n: pose[n] for n in arm.arm_joints}
    why = path_problem(arm, arm.goal, target)
    if why:
        raise pp.PlanError(f'{label}: {why}')
    arm.move(target, speed=pp.FOLD_SPEED, label=label, clip=False)


def run(arm, args):
    FOUND.clear()             # before anything can stop: a stop now saves nothing stale
    arm._range_reported = False
    # Measure afresh over the whole URDF range: a stop an earlier map found
    # (a clamp since moved, say) must not keep the test from looking past it.
    if arm.setup_limits:
        say('  measuring afresh: ignoring the setup limits of the last map ('
            + ', '.join(arm.setup_limits) + ')')
        arm.lower, arm.upper = dict(arm.urdf_lower), dict(arm.urdf_upper)
    q0 = pp.show_state(arm)
    volts, hottest = arm.health()
    say(f'  supply {volts:.1f} V, hottest servo {hottest} C')
    say('  servo limits: ' + ', '.join(f'{n} {lo}..{hi}' for n, (lo, hi) in arm.stored_limits().items()))

    # 1. Plan every sweep before anything moves (each is planned again from
    # the pose the arm is really in, just before it runs).
    say('\n  the plan:')
    for joint, pose, signs in PLAN:
        if problem(arm, pose):
            raise pp.PlanError(f'the test pose for {joint}: {problem(arm, pose)}')
        for sign in signs:
            target, why = plan_sweep(arm, joint, pose, sign)
            say(f'    {joint:14s} {"down" if sign < 0 else "up  "} from {pose[joint]:+.2f} to '
                f'{target:+.2f} rad  ({why})')
    for (_, pose_a, _), (_, pose_b, _) in zip(PLAN, PLAN[1:]):
        why = path_problem(arm, pose_a, pose_b)
        if why:
            raise pp.PlanError(f'between test poses: {why}')

    say('\n  Clear about 30 cm all round the base, behind it too (the elbow test reaches about '
        '23 cm behind it), up to 40 cm high: hands, laptop, cables, the controller board. The '
        'arm moves slowly; a joint that meets something stops and backs off. Ctrl-C stops it all.')
    folded = max(abs(q0[n] - pp.FOLDED[n]) for n in arm.arm_joints) < pp.REST_TOLERANCE
    if folded:
        pp.arm_with_go(arm, q0)
    else:
        say('  The arm is not at its rest: it is folded there first.')
        pp.mode_fold(arm, args)
        if not arm.armed:
            raise RuntimeError('the fold did not leave the arm holding')

    # Stops found so far: no later pose may put a joint past one (it would
    # only run into it again), so every pose is kept BACKOFF short of them.
    allowed = {n: [-math.inf, math.inf] for n in arm.names}

    def fit(pose):
        return {n: min(max(v, allowed[n][0] + BACKOFF), allowed[n][1] - BACKOFF)
                for n, v in pose.items()}

    go_to(arm, fit(PARK), 'to the test pose')

    # 2. Sweep. `found` is the module's, so a stop part way still saves what was found.
    found = FOUND
    pose_now = PARK
    for joint, pose, signs in PLAN:
        for sign in signs:
            here = fit(pose)
            if pose is not pose_now:
                go_to(arm, here, 'to the next test pose')
                pose_now = pose
            else:
                arm.move({joint: here[joint]}, speed=pp.FOLD_SPEED,
                         label=f'{joint} to its test angle', clip=False)
            target, why = plan_sweep(arm, joint, here, sign)
            side = 'low' if sign < 0 else 'high'
            if sign * (target - here[joint]) <= 0:
                say(f'  {joint} {side}: nothing left to sweep ({why})')
                continue
            if joint == 'wrist_roll' and sign < 0:
                pp.wait('Next the wrist roll turns each way. Watch the cable from the wrist to the '
                        'gripper servo; Ctrl-C if it pulls tight. Ready')
            kind, at, (low_volts, low_servo) = seek(arm, joint, target)
            if kind == 'free' and why.startswith('cut short'):
                kind = 'table'
            if kind in ('stop', 'cable'):
                allowed[joint][0 if sign < 0 else 1] = at
            found.setdefault(joint, {})[side] = {
                'kind': kind, 'rad': round(at, 4), 'count': arm.to_count(joint, at),
                'target_rad': round(target, 4), 'from_pose': {n: round(v, 3) for n, v in here.items()},
                'note': why, 'lowest_supply_v': low_volts, 'lowest_supply_servo': low_servo}
            if kind == 'overrun':
                raise RuntimeError(f'{joint} ran ahead of its goal at {at:+.2f} rad: gravity is '
                                   'stronger than the test torque there. Holding where it is.')
            arm.move({joint: fit(pose)[joint]}, speed=pp.FOLD_SPEED, label=f'{joint} back',
                     clip=False)
    go_to(arm, fit(PARK), 'back above the rest')

    # 3. The map.
    arm._range_reported = True
    return report(arm, found, getattr(args, 'forget', None))


def carried_over(arm, found, forget=(), complete=True):
    """
    What the map pick_place goes by now has that this run does not replace,
    as ({joint: {side: end}}, file, [what was said]). An earlier stop stands
    until a run reaches it: one stopped part way, or going weak, overrunning
    or cut short by the table before it, must not make pick_place forget the
    clamp. A new stop replaces it (nearer or farther: the clamp moved), and
    so does a sweep that ran unblocked past it ('free' or 'table'); 'weak'
    and 'overrun' only say something was there. `forget` names ends
    ('joint:side', or 'all') to drop all the same: on a run that stopped
    part way, only ends it measured again.
    """
    path, previous = pp.latest_range_map(arm.profile, arm.cal)
    if previous is None:
        return {}, None, []
    forget = set(forget or ())
    carried, notes = {}, []
    for joint, ends in (previous.get('found') or {}).items():
        for side, e in (ends or {}).items():
            new = found.get(joint, {}).get(side)
            if 'all' in forget or f'{joint}:{side}' in forget:
                if complete or new is not None:
                    notes.append(f'{joint} {side}: the {e["kind"]} at {e["rad"]:+.3f} from '
                                 f'{path.name} forgotten (--forget)')
                    continue
                notes.append(f'{joint} {side}: --forget not used, the test stopped before '
                             'measuring it')
            source = e.get('carried_from', path.name)
            kept = {k: v for k, v in e.items() if k != 'this_run'}
            if new is None:
                carried.setdefault(joint, {})[side] = dict(kept, carried_from=source)
                continue
            if e['kind'] not in ('stop', 'cable') or new['kind'] in ('stop', 'cable'):
                continue
            sign = -1 if side == 'low' else 1
            # 'free' allows the joint FREE_LAG short of its goal: a sweep held by
            # the clamp can read 'free' that close to it. Past it by more, it is gone.
            if (new['kind'] in ('free', 'table') and
                    sign * (new['rad'] - e['rad']) > FREE_LAG + 2 * pp.RAD_PER_COUNT):
                notes.append(f'{joint} {side}: the {e["kind"]} at {e["rad"]:+.3f} from {source} is '
                             f'gone: this run went past it ({new["kind"]} at {new["rad"]:+.3f})')
                continue
            carried.setdefault(joint, {})[side] = dict(
                kept, carried_from=source,
                this_run={k: new[k] for k in ('kind', 'rad', 'count', 'note') if k in new})
            notes.append(f'{joint} {side}: kept the {e["kind"]} at {e["rad"]:+.3f} from {source}: '
                         f'this run did not get past it ({new["kind"]} at {new["rad"]:+.3f})')
    return carried, path.name, notes


def report(arm, found, forget=None, complete=True):
    found = {j: dict(ends) for j, ends in found.items()}
    carried, source, notes = carried_over(arm, found, forget, complete)
    for joint, ends in carried.items():
        found.setdefault(joint, {}).update(ends)
    say('\n  RANGE MAP (rad; the software uses the URDF range less its margin):')
    problems, untested = [], []
    for joint, ends in found.items():
        used = (arm.lower[joint], arm.upper[joint])
        line = []
        for side in ('low', 'high'):
            e = ends.get(side)
            if not e:
                continue
            line.append(f'{side} {e["kind"]} {e["rad"]:+.3f}' +
                        (' (from the last map)' if 'carried_from' in e else ''))
            inside = used[0] < e['rad'] < used[1]
            zero_check = (joint == arm.gripper and side == 'low' and
                          abs(e['count'] - arm.cal[joint]['zero_count']) <= ZERO_SLACK)
            if e['kind'] in ('stop', 'cable') and inside and not zero_check:
                what = 'the cable holds it' if e['kind'] == 'cable' else 'it stops'
                problems.append(f'{joint} {side}: {what} at {e["rad"]:+.3f} rad, inside the '
                                f'{used[0]:+.2f}..{used[1]:+.2f} the software may use')
            probe = e.get('this_run', e)       # an earlier stop kept: what this run found
            if probe['kind'] in ('weak', 'overrun'):
                untested.append(f'{joint} {side}: {probe["kind"]} at {probe["rad"]:+.3f} rad; the '
                                'range beyond was not tested')
            if probe['kind'] == 'free' and probe.get('note') == 'servo limit':
                untested.append(f'{joint} {side}: the servo\'s stored limit ends the sweep at '
                                f'{probe["rad"]:+.3f} rad; beyond it was not tested')
        say(f'    {joint:14s} uses {used[0]:+.2f}..{used[1]:+.2f}   ' + '   '.join(line))
    closed = found.get(arm.gripper, {}).get('low')
    if closed and closed['kind'] == 'stop':
        zero = arm.cal[arm.gripper]['zero_count']
        say(f'\n  gripper closes at count {closed["count"]}; the profile has its zero at {zero} '
            f'({closed["count"] - zero:+d} counts)')
    elbow_high = found.get('elbow_flex', {}).get('high')
    if elbow_high and elbow_high['kind'] == 'stop':
        say('  (the elbow folding up may stop on the forearm meeting the shoulder bracket: a '
            'contact of two parts, not the elbow servo\'s own end)')
    unmeasured = [f'{j} {side}' for j, ends in carried.items() for side, e in ends.items()
                  if 'this_run' not in e]
    if unmeasured:
        say(f'  not measured this time, kept from {source}: ' + ', '.join(unmeasured))
    for n in notes:
        say(f'  {n}')
    if carried:
        say('  (to drop a kept end: scripts/arm_range.py --forget joint:side, or make '
            'arm-range-terminal ARGS="--forget shoulder_pan:low")')
    for p in problems:
        say(f'  PROBLEM: {p}')
    for u in untested:
        say(f'  NOT TESTED: {u}')
    if not problems and not untested:
        say('\n  no stop inside the range the software uses')
    record = {
        'date': datetime.date.today().isoformat(),
        'method': 'scripts/arm_range.py: each joint driven slowly at reduced torque toward each '
                  'end of its software range; a stop is where it fell behind, confirmed by a '
                  'push at full torque harder than the test\'s own',
        'calibration': arm.profile['calibration']['record'],
        'zeros': {n: [int(arm.cal[n]['zero_count']), int(arm.cal[n]['direction'])] for n in arm.names},
        'servo_limits': {n: list(v) for n, v in arm.stored_limits().items()},
        'software_range_rad': {n: [round(arm.lower[n], 4), round(arm.upper[n], 4)] for n in found},
        'found': found,
        'problems': problems,
        'untested': untested,
    }
    out = pp.CALIBRATION
    out.mkdir(parents=True, exist_ok=True)
    path = out / f'range-{datetime.datetime.now():%Y-%m-%d_%H%M%S}.yaml'
    path.write_text(yaml.safe_dump(record, sort_keys=False))
    # pick_place narrows its ranges to the latest map's stops.
    (out / 'range-latest.txt').write_text(path.name + '\n')
    say(f'\n  saved {path}')
    return record


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    p.add_argument('port', nargs='?')
    p.add_argument('--forget', action='append', default=[], metavar='JOINT:SIDE',
                   help='drop an end the last map found (e.g. shoulder_pan:low, or all) '
                        'instead of keeping it when this run does not reach it')
    args = p.parse_args(argv)
    pp.OUT.mkdir(parents=True, exist_ok=True)
    pp._log = pp.LOG_PATH.open('a')
    say(f'\n===== {pp.stamp()}  arm_range')
    port = args.port
    if not port:
        found = sorted(pathlib.Path('/dev').glob('cu.usbmodem*'))
        if len(found) != 1:
            sys.exit(f'Give the serial port: found {[str(f) for f in found] or "none"}')
        port = str(found[0])
    arm = pp.Arm(port)
    say(f'  arm on {port}')
    names = {f'{n}:{side}' for n in arm.names for side in ('low', 'high')} | {'all'}
    wrong = [f for f in args.forget if f not in names]
    if wrong:
        arm.link.close()
        sys.exit(f'--forget {", ".join(wrong)}: not an end; give joint:low or joint:high '
                 f'(joints: {", ".join(arm.names)}), or all')
    try:
        run(arm, args)
    except KeyboardInterrupt:
        say('\n  stopped')
        arm.hold()
    except Exception as exc:  # noqa: BLE001
        say(f'\n  STOPPED: {exc}')
        arm.hold()
    finally:
        if FOUND and not getattr(arm, '_range_reported', False):
            try:
                say('\n  The test stopped part way. What it found so far:')
                report(arm, FOUND, args.forget, complete=False)
            except KeyboardInterrupt:
                say('  (saving the partial map was interrupted)')
            except Exception as exc:  # noqa: BLE001
                say(f'  (could not save the partial map: {exc})')
        try:
            unsafe = getattr(arm, '_goal_unsafe', None)
            if unsafe and arm.armed:
                sid = arm.cal[unsafe]['id']
                goal = si.read(arm.link, sid, pp.REG_GOAL, 2)
                here = si.read(arm.link, sid, pp.REG_POSITION, 2)
                if goal is not None and here is not None and abs(goal - here) <= 3:
                    arm._goal_unsafe = unsafe = None          # hold() brought it back
                else:
                    say(f'  {unsafe} is left at its test torque: its goal may be past where it '
                        'is, and full torque there would push on whatever stopped it')
            if arm.armed:
                for n in arm.names:
                    if n == unsafe:
                        continue
                    try:
                        full_torque(arm, n)
                    except Exception as exc:  # noqa: BLE001
                        say(f'  (torque limit of {n}: {exc})')
            arm.release()
        finally:
            arm.link.close()
            say('===== end arm_range')


if __name__ == '__main__':
    main()
