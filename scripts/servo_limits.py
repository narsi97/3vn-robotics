#!/usr/bin/env python3
# Copyright 2026 3VN Systems
# SPDX-License-Identifier: Apache-2.0
"""
The position limits each STS3215 keeps in its own EEPROM, and widening them.

A servo clamps every goal to its Min/Max_Position_Limit (registers 9 and
11). Calibration tools such as LeRobot's record a range and write it there;
on this arm that range left out the folded rest and the jaw pointing down,
so the wrist simply refused to move past +0.40 rad (found 2026-12-09, the
first software fold).

    python3 scripts/servo_limits.py show    [PORT]
    python3 scripts/servo_limits.py widen   [PORT]   # saves the old ones first
    python3 scripts/servo_limits.py restore [PORT] FILE

`widen` only ever widens: each joint's range becomes the union of what it
was, the URDF's limits and the measured folded rest, in counts through the
profile's calibration. What it writes, per servo, torque off on all six
first: the EEPROM lock open, the two limits, the lock shut. Nothing else;
nothing moves. Software still keeps planned moves inside the URDF limits
less a margin (scripts/pick_place.py).
"""

import argparse
import datetime
import importlib.util
import math
import pathlib
import sys

import yaml

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / 'scripts'))
import servo_ids as si  # noqa: E402

REG_MIN, REG_MAX = 9, 11
OUT = ROOT / 'datasets/calibration'
PROFILE = ROOT / 'src/threevn_robot_description/config/so101_follower.yaml'
URDF = ROOT / 'vendor/so101/so101.urdf'
# The arm folded at rest, limp, read 2026-12-09 (scripts/pick_place.py FOLDED).
FOLDED = {'shoulder_pan': -0.046, 'shoulder_lift': -1.850, 'elbow_flex': 1.198,
          'wrist_flex': 1.591, 'wrist_roll': 1.127, 'gripper': 0.0}
SLACK = 20           # counts beyond the URDF limit and the rest, about 1.8 deg


def kinematics():
    spec = importlib.util.spec_from_file_location(
        'kinematics', ROOT / 'src/threevn_control/threevn_control/kinematics.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def read(link, sid, address, size):
    for _ in range(3):
        value = si.read(link, sid, address, size)
        if value is not None:
            return value
    raise RuntimeError(f'servo {sid} did not answer a read of register {address}')


def write2(link, sid, address, value):
    packet = si.encode(sid, si.WRITE, (address, value & 0xFF, value >> 8))
    replies, noise = si.parse(link.transact(packet))
    return not noise and len(replies) == 1 and replies[0][0] == sid and replies[0][1] == 0


def current(link, joints):
    return {n: {'id': c['id'], 'min': read(link, c['id'], REG_MIN, 2),
                'max': read(link, c['id'], REG_MAX, 2)} for n, c in joints.items()}


def wanted(joints, now):
    limits = kinematics().joint_limits(URDF.read_text())
    out = {}
    for n, c in joints.items():
        def count(rad):
            return int(round(c['zero_count'] + c['direction'] * rad / (2 * math.pi / 4096)))
        ends = [count(limits[n][0]), count(limits[n][1]), count(FOLDED[n])]
        lo = max(0, min(min(ends) - SLACK, now[n]['min']))
        hi = min(4095, max(max(ends) + SLACK, now[n]['max']))
        out[n] = {'id': c['id'], 'min': lo, 'max': hi}
    return out


def put(link, limits):
    torque = {n: read(link, v['id'], si.REG_TORQUE, 1) for n, v in limits.items()}
    if any(torque.values()):
        sys.exit(f'Torque is on for {[n for n, t in torque.items() if t]}: release the arm first '
                 '(make pick-place-terminal CMD=release). Nothing written.')
    def until(sid, address, size, value, send):
        """Write, read back, up to three times: a reply now and then is lost on the bus."""
        for _ in range(3):
            send()
            if si.read(link, sid, address, size) == value:
                return True
        return False

    for n, v in limits.items():
        sid = v['id']
        ok = until(sid, si.REG_LOCK, 1, 0, lambda: si.write(link, sid, si.REG_LOCK, 0))
        ok = ok and until(sid, REG_MIN, 2, v['min'], lambda: write2(link, sid, REG_MIN, v['min']))
        ok = ok and until(sid, REG_MAX, 2, v['max'], lambda: write2(link, sid, REG_MAX, v['max']))
        locked = until(sid, si.REG_LOCK, 1, 1, lambda: si.write(link, sid, si.REG_LOCK, 1))
        got = (read(link, sid, REG_MIN, 2), read(link, sid, REG_MAX, 2))
        if not (ok and locked):
            sys.exit(f'{n} (servo {sid}): wrote {v["min"]}..{v["max"]}, reads back {got[0]}..{got[1]}'
                     f'{"" if locked else ", and the EEPROM lock did not shut"}. Stopped there.')
        print(f'  {n:14s} servo {sid}: now {got[0]}..{got[1]}')


def show(name, limits, joints):
    print(f'  {name}:')
    for n, v in limits.items():
        c = joints[n]
        rad = [c['direction'] * (x - c['zero_count']) * 2 * math.pi / 4096 for x in (v['min'], v['max'])]
        print(f'    {n:14s} servo {v["id"]}: {v["min"]:4d}..{v["max"]:4d}  '
              f'({min(rad):+.2f} .. {max(rad):+.2f} rad)')


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    p.add_argument('mode', choices=('show', 'widen', 'restore'))
    p.add_argument('port', nargs='?')
    p.add_argument('file', nargs='?')
    args = p.parse_args(argv)
    if args.mode == 'restore' and args.port and not args.file and args.port.endswith('.yaml'):
        args.port, args.file = None, args.port
    port = args.port
    if not port:
        found = sorted(pathlib.Path('/dev').glob('cu.usbmodem*'))
        if len(found) != 1:
            sys.exit(f'Give the serial port: found {[str(f) for f in found] or "none"}')
        port = str(found[0])
    joints = yaml.safe_load(PROFILE.read_text())['joints']
    link = si.Link(port)
    try:
        now = current(link, joints)
        show('stored in the servos now', now, joints)
        if args.mode == 'show':
            return
        if args.mode == 'restore':
            if not args.file:
                sys.exit('restore needs the saved file')
            saved = yaml.safe_load(pathlib.Path(args.file).read_text())['limits']
            put(link, saved)
            return
        new = wanted(joints, now)
        if new == now:
            print('  already as wide as wanted: nothing written')
            return
        OUT.mkdir(parents=True, exist_ok=True)
        path = OUT / f'servo-limits-before-{datetime.datetime.now():%Y-%m-%d_%H%M%S}.yaml'
        path.write_text(yaml.safe_dump({
            'date': datetime.date.today().isoformat(),
            'what': 'Min/Max_Position_Limit (registers 9, 11) as found, before '
                    'scripts/servo_limits.py widen. Put back with: '
                    f'python3 scripts/servo_limits.py restore {path.relative_to(ROOT)}',
            'limits': now}, sort_keys=False))
        print(f'  saved the limits as they are now to {path.relative_to(ROOT)} (an earlier '
              'file, if any, has the original ones)')
        show('to write', new, joints)
        put(link, {n: v for n, v in new.items() if v != now[n]})
    finally:
        link.close()


if __name__ == '__main__':
    main()
