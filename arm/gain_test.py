#!/usr/bin/env python3
# Copyright 2026 3VN Systems
# SPDX-License-Identifier: Apache-2.0
"""
Does the servos' P gain decide where the shoulder and elbow stop?

On the first ROS runs (2026-12-12, datasets/same_move/real-*.csv) the
shoulder lift froze at -0.738 rad and the elbow at +0.664 on the part of
the move that raises the jaw, while the plan went on to -0.80 / +0.55 and
came back; they moved again only when the plan crossed back over them.
Not a software clamp, not the table, not the servos' overload protection.
What the servos hold is LeRobot's so_follower configure(): P 16, D 32,
I 0, where the factory P is 32.

This runs the same raise with each P asked for, on the joints asked for,
and measures where each joint settles and how hard it pushes:

    python3 scripts/gain_test.py [PORT]                       # P 16, then 32
    python3 scripts/gain_test.py [PORT] --p 16,24,32 --joints shoulder_lift,elbow_flex

From a folded rest: the elbow tucks, the arm rises to START (same_move's,
which the real arm has reached through ROS), then for each P: up to RAISED
and held HOLD seconds, back to START and held. Then the gains it found are
written back, and the arm folds to just above its rest and asks before
going limp.

What it writes: register 21 (P) of the joints named, nothing else. It
refuses to start unless each of those servos has its EEPROM lock shut
(register 55 = 1), so a gain written lasts only until power-off; it
writes the gains it found back anyway, before anything else, on every
way out, and reads them back. It never opens the lock.

It moves through scripts/so101_bus.py: 0.25 rad/s here, every stop there
(lag, stall, supply, heat, error flags) holds the arm where it is.

It leaves datasets/calibration/gain-test-<date>_<time>.yaml: the gains as
found, and per P and per position, each joint's settled error and load.
"""

import argparse
import datetime
import math
import pathlib
import sys
import time

import yaml

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import so101_bus as bus  # noqa: E402
import servo_ids as si  # noqa: E402

ROOT = bus.ROOT
REG_P, REG_D, REG_I = 21, 22, 23
REG_LOCK = si.REG_LOCK

#: same_move's START, which the real arm has reached through ROS twice.
START = {'shoulder_pan': 0.0, 'shoulder_lift': -0.60, 'elbow_flex': 0.80,
         'wrist_flex': 0.50, 'wrist_roll': 0.0}
#: Where the plan went when the shoulder and elbow froze: jaw about 45 mm
#: higher than where they stopped, every joint frame well over the table.
RAISED = dict(START, shoulder_lift=-0.80, elbow_flex=0.55)
#: The elbow alone first from a folded rest (same_move, pick_place TUCK_ELBOW).
TUCK_ELBOW = -0.4
FOLDED_LIFT = -1.3
SPEED = 0.25          # rad/s, the approach speed the ROS runs used
HOLD = 3.0            # s held at each position
SETTLED_AFTER = 1.0   # s into the hold before a reading counts as settled
SAMPLE = 0.1          # s between readings while holding
DEFAULT_JOINTS = ('shoulder_lift', 'elbow_flex')
DEFAULT_P = (16, 32)
P_RANGE = (1, 64)     # refused outside this: not a gain anyone has run this arm on


def gains(arm, names):
    """{joint: {'p', 'd', 'i', 'lock'}} as the servos hold them now."""
    out = {}
    for n in names:
        sid = arm.cal[n]['id']
        out[n] = {'p': arm.read(sid, REG_P, 1), 'd': arm.read(sid, REG_D, 1),
                  'i': arm.read(sid, REG_I, 1), 'lock': arm.read(sid, REG_LOCK, 1)}
    return out


def set_p(arm, joint, value):
    """One joint's P, written and read back; the lock stays as it is."""
    sid = arm.cal[joint]['id']
    if not bus.write_confirmed(arm.link, sid, REG_P, 1, value,
                               lambda: si.write(arm.link, sid, REG_P, value)):
        raise RuntimeError(f'{joint} (servo {sid}) did not take P {value}')


def restore(arm, found, joints):
    """The P each joint had, back, read back. Returns the ones that did not take."""
    failed = []
    for n in joints:
        try:
            set_p(arm, n, found[n]['p'])
        except Exception as exc:  # noqa: BLE001  (try every joint, report all)
            failed.append(f'{n}: {exc}')
    return failed


def refusals(found, joints, ps):
    """Why not to start, as sentences; empty to go."""
    out = []
    for n in joints:
        if found[n]['lock'] != 1:
            out.append(f'{n}: its EEPROM lock is open (register 55 = {found[n]["lock"]}), so a '
                       'gain written now would stay after power-off')
        if found[n]['p'] is None:
            out.append(f'{n}: its P did not read back')
    for p in ps:
        if not P_RANGE[0] <= p <= P_RANGE[1]:
            out.append(f'P {p} is outside {P_RANGE[0]}..{P_RANGE[1]}')
    return out


def summarise(samples, goal, joints, arm_rad):
    """
    {joint: {'error_deg', 'spread_deg', 'load'}} from readings taken while
    holding at `goal`: the settled error (reading minus goal, mean of the
    settled readings), how much it moved while settled, and the mean load.
    `arm_rad(joint, count)` turns a count into radians.
    """
    settled = [s for t, s in samples if t >= SETTLED_AFTER] or [s for _, s in samples]
    out = {}
    for n in joints:
        errors = [arm_rad(n, s[n]['count']) - goal[n] for s in settled]
        out[n] = {'error_deg': round(math.degrees(sum(errors) / len(errors)), 2),
                  'spread_deg': round(math.degrees(max(errors) - min(errors)), 2),
                  'load': round(sum(s[n]['load'] for s in settled) / len(settled), 3)}
    return out


def hold_and_read(arm, goal, seconds=HOLD):
    """Readings [(t, states)] while the arm holds `goal`, every check of the bus on each."""
    watch = bus.Watch(arm)
    samples, t0 = [], time.monotonic()
    while True:
        t = time.monotonic() - t0
        if t > seconds:
            return samples
        states = arm.states()
        watch.check(states, arm.goal, during='holding')
        samples.append((t, states))
        time.sleep(SAMPLE)


def table(results, joints):
    lines = [f'  {"P":>3}  {"at":7}' + ''.join(f'  {n + " error":>20}  {"load":>5}' for n in joints)]
    for r in results:
        cells = ''.join(f'  {r["joints"][n]["error_deg"]:+17.1f} deg  {r["joints"][n]["load"]:5.0%}'
                        for n in joints)
        lines.append(f'  {r["p"]:>3}  {r["at"]:7}{cells}')
    return '\n'.join(lines)


def run(arm, joints, ps, ask=input):
    """The test on an open Bus. Returns the record written."""
    found = gains(arm, arm.names)
    bus.say('  gains as found (P, D, I; EEPROM lock):')
    for n, g in found.items():
        bus.say(f'    {n:14s} P {g["p"]}, D {g["d"]}, I {g["i"]}; lock {g["lock"]}')
    why = refusals(found, joints, ps)
    if why:
        raise SystemExit('Nothing written, nothing moved:\n  ' + '\n  '.join(why))
    for name, pose in (('START', START), ('RAISED', RAISED)):
        for n, rad in pose.items():
            if abs(arm.clip(n, rad) - rad) > 1e-6:
                raise SystemExit(f'{name}: {n} {rad:+.2f} rad is outside this setup\'s range '
                                 f'{arm.lower[n]:+.2f}..{arm.upper[n]:+.2f}: nothing moved')
        arm.check_servo_limits(name, pose)

    here = arm.positions()
    bus.say(f'\n  It will: {"tuck the elbow, " if here["shoulder_lift"] < FOLDED_LIFT else ""}'
            f'rise to START, then for P {", ".join(map(str, ps))} on {", ".join(joints)}: up to '
            f'RAISED and hold {HOLD:.0f} s, back to START and hold. Then the gains back, the arm '
            'folded to just above its rest, and a question before it goes limp.')
    answer = ask('\n>>> Arm folded at rest, power on, a hand near the switch? Enter on an empty '
                 'line to start; anything else stops. ').strip()
    bus.log(f'>>> start? [answered {answer!r}]')
    if answer != '':
        raise SystemExit('Not started: nothing written, nothing moved.')

    results = []
    changed = False
    try:
        arm.arm_on(expect=here)
        if here['shoulder_lift'] < FOLDED_LIFT:
            arm.move({'elbow_flex': TUCK_ELBOW}, speed=SPEED, label='tuck the elbow')
        arm.move(START, speed=SPEED, label='to START')
        for p in ps:
            for n in joints:
                set_p(arm, n, p)
            changed = True
            bus.say(f'\n  P {p} on {", ".join(joints)} (read back)')
            for at, goal in (('raised', RAISED), ('start', START)):
                arm.move(goal, speed=SPEED, label=f'P {p}: to {at.upper()}')
                summary = summarise(hold_and_read(arm, goal), goal, joints, arm.to_rad)
                results.append({'p': p, 'at': at, 'joints': summary})
                bus.say('    held: ' + ', '.join(
                    f'{n} {s["error_deg"]:+.1f} deg off (spread {s["spread_deg"]:.1f}), '
                    f'load {s["load"]:.0%}' for n, s in summary.items()))
    finally:
        failed = restore(arm, found, joints) if changed else []
        if failed:
            bus.say('  WARN  the gains found could not all be written back (they return at '
                    'power-off, the lock being shut): ' + '; '.join(failed))
        elif changed:
            bus.say('  gains back as found: ' + ', '.join(
                f'{n} P {found[n]["p"]}' for n in joints))

    # The roll turns to the rest's on the way down: folding the elbow at
    # START's roll (0) brings the wrist camera mount within a millimetre of
    # the shoulder, and at the rest's it stays 7 mm clear.
    arm.move(dict(START, shoulder_lift=bus.FOLD_ABOVE['shoulder_lift'], elbow_flex=TUCK_ELBOW,
                  wrist_flex=bus.FOLD_ABOVE['wrist_flex'], wrist_roll=bus.FOLD_ABOVE['wrist_roll']),
             speed=SPEED, label='down, elbow tucked')
    arm.move({'elbow_flex': bus.FOLD_ABOVE['elbow_flex']}, speed=SPEED, label='fold the elbow')
    bus.say('\n' + table(results, joints))
    return {'date': datetime.date.today().isoformat(),
            'provenance': 'measured',
            'what': 'scripts/gain_test.py: each joint\'s settled error (reading minus goal, '
                    'degrees) and mean load (share of full) after holding each pose '
                    f'{HOLD:.0f} s, per P on {", ".join(joints)}. RAISED is where the ROS runs '
                    'of 2026-12-12 froze.',
            'poses': {'start': START, 'raised': RAISED},
            'gains_found': found,
            'supply_low_v': arm.lowest_volts,
            'results': results}


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    p.add_argument('port', nargs='?')
    p.add_argument('--p', default=','.join(map(str, DEFAULT_P)),
                   help='P gains to try, in order (default 16,32)')
    p.add_argument('--joints', default=','.join(DEFAULT_JOINTS),
                   help='joints whose P is changed (default shoulder_lift,elbow_flex)')
    a = p.parse_args(argv)
    ps = [int(x) for x in a.p.split(',') if x.strip()]
    port = a.port or bus.find_port()
    if not port:
        sys.exit('No servo board found: plug it in, or name the port.')
    stamp = f'{datetime.datetime.now():%Y-%m-%d_%H%M%S}'
    bus.CALIBRATION.mkdir(parents=True, exist_ok=True)
    bus._log = (bus.CALIBRATION / f'gain-test-{stamp}.log').open('w')
    arm = bus.Bus(port)
    joints = [j.strip() for j in a.joints.split(',') if j.strip()]
    unknown = [j for j in joints if j not in arm.arm_joints]
    if unknown:
        sys.exit(f'Not arm joints: {unknown}. Choose from {arm.arm_joints}.')
    record = None
    try:
        record = run(arm, joints, ps)
    except RuntimeError as exc:
        bus.say(f'\n  STOPPED: {exc}')
    finally:
        arm.release()
        if record:
            path = bus.CALIBRATION / f'gain-test-{stamp}.yaml'
            path.write_text(yaml.safe_dump(record, sort_keys=False))
            bus.say(f'  -> {path.relative_to(ROOT)}')


if __name__ == '__main__':
    main()
