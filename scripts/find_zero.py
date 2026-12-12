#!/usr/bin/env python3
# Copyright 2026 3VN Systems
# SPDX-License-Identifier: Apache-2.0
"""
Measure an assembled SO-101's joint zeros and directions, by hand.

The profile's `joints:` block says, for each joint, which encoder count
the servo reads when the joint is at the URDF's zero (`zero_count`) and
whether the servo turns the way the joint's axis does (`direction`).
Both are facts about one assembled arm: which tooth each horn went on,
which way round each servo sits. Until they are measured they are 2048
and +1, a perfectly centred arm, and commanding a real arm with them
moves it somewhere else.

This only READS. It never enables torque, never sends a goal, and
refuses to run if any servo has torque on: you move the limp arm by
hand, and it reads where each servo is.

    python3 scripts/find_zero.py                    # the follower, first /dev/cu.usbmodem*
    python3 scripts/find_zero.py PORT --write       # and put the result in the profile
    python3 scripts/find_zero.py PORT --leader      # the leader arm's own numbers

Two steps:
  1. Pose the arm at zero, as the course lab draws it with every joint at
     0: upper arm vertical, forearm and gripper level and pointing
     forward, jaws touching. Every servo's count there is its zero_count.
  2. Joint by joint, turn it about 30 degrees the way the lab's `+`
     button turns it (the jaw: open it). Whether the count went up or
     down is its direction.

It also checks that each joint's whole range, from the URDF's limits,
stays inside the encoder's 0..4095 counts from that zero. A joint whose
range crosses the wrap would jump by a full turn in software; the fix is
mechanical (the horn a tooth or two round), so it is reported, not
hidden.

A record of the session, the raw readings included, is written to
datasets/calibration/ with provenance: measured.
"""

import argparse
import datetime
import math
import pathlib
import re
import sys
import time

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import servo_ids as si  # noqa: E402

ROOT = pathlib.Path(__file__).resolve().parent.parent
PROFILE = ROOT / 'src/threevn_robot_description/config/so101_follower.yaml'
URDF = ROOT / 'vendor/so101/so101.urdf'
RECORDS = ROOT / 'datasets/calibration'
COUNTS = 4096                    # per revolution, the STS3215's 12-bit encoder
MIN_TURN = 150                   # counts: about 13 degrees, to read a direction
MAX_SPREAD = 4                   # counts between readings of a joint held still
READINGS = 5


def wrap_delta(after, before):
    """The signed change from `before` to `after`, the short way round."""
    d = (after - before) % COUNTS
    return d - COUNTS if d > COUNTS // 2 else d


def range_problem(zero, direction, lower, upper):
    """None if the joint's range [lower, upper] rad stays inside 0..4095
    counts from `zero`; otherwise a sentence saying by how much it does not."""
    ends = [zero + direction * r * COUNTS / (2 * math.pi) for r in (lower, upper)]
    low, high = min(ends), max(ends)
    if low < 0:
        return f'its range reaches {low:.0f} counts, {-low:.0f} below 0'
    if high > COUNTS - 1:
        return f'its range reaches {high:.0f} counts, {high - (COUNTS - 1):.0f} above 4095'
    return None


def urdf_limits(path=URDF):
    """{joint: (lower, upper)} for every revolute joint, or {} without the file."""
    try:
        text = pathlib.Path(path).read_text()
    except OSError:
        return {}
    found = {}
    for m in re.finditer(r'<joint name="(\w+)" type="revolute">(.*?)</joint>', text, re.S):
        lim = re.search(r'lower="([-\d.eE]+)"\s+upper="([-\d.eE]+)"', m.group(2))
        if lim:
            found[m.group(1)] = (float(lim.group(1)), float(lim.group(2)))
    return found


def joint_ids(text, leader=False):
    """[(name, id)] from the follower's `joints:` block or the leader's."""
    block = leader_block(text) if leader else text
    pattern = (r'^    (\w+):\s*\{id: (\d+),' if leader
               else r'^  (\w+):\s*\{servo: \w+, id: (\d+),')
    return [(n, int(i)) for n, i in re.findall(pattern, block, re.M)]


def leader_block(text):
    m = re.search(r'^leader:\n(.*?)(?=^\S)', text, re.M | re.S)
    if not m:
        raise ValueError('the profile has no leader: block')
    return m.group(1)


# A top-level block: its key, then indented lines, and blank lines inside
# it. Not column-0 comments: those introduce the NEXT block.
BLOCK = r'^{}:\n(?:[ ].*\n|\n(?=[ ]))*'


def yaml_block(text, name):
    """A top-level block's text, from `name:` to the next top-level key."""
    m = re.search(BLOCK.format(name), text, re.M)
    return m.group(0) if m else ''


def update_profile(text, results, today, leader=False, record=None):
    """The profile text with each joint's zero_count and direction replaced
    by `results` {name: (zero, direction)}, marked measured on `today`.

    For the follower, its `calibration:` block (which tools read; the
    line comments are for people) says measured, the date and `record`,
    and is added if the profile has none. Only when all its joints are in
    `results`: half an arm measured is not a measured arm."""
    if leader:
        start = text.index('\nleader:\n') + 1
        end = start + len('leader:\n') + len(leader_block(text))
        head, block, tail = text[:start], text[start:end], text[end:]
        block = re.sub(r'^(  provenance:) \w+.*$', rf'\1 measured  # {today}, find-zero',
                       block, count=1, flags=re.M)
    else:
        head, block, tail = '', text, ''
    for name, (zero, direction) in results.items():
        # Whatever follows direction in the braces (the gripper's
        # torque_limit) is the joint's, not the calibration's: kept.
        pattern = (rf'^(    {name}:\s*\{{id: \d+, )zero_count: -?\d+, direction: -?\d+'
                   rf'([^}}]*)\}}.*$'
                   if leader else
                   rf'^(  {name}:\s*\{{servo: \w+, id: \d+, )zero_count: -?\d+, '
                   rf'direction: -?\d+([^}}]*)\}}.*$')
        note = '' if leader else f'  # measured {today}'
        replacement = rf'\g<1>zero_count: {zero}, direction: {direction}\g<2>}}' + note
        block, n = re.subn(pattern, replacement, block, count=1, flags=re.M)
        if n != 1:
            raise ValueError(f'could not find {name} in the profile to update')
    if not leader and set(results) >= {n for n, _ in joint_ids(text)}:
        lines = ['calibration:', '  provenance: measured', f'  date: {today}']
        if record:
            lines.append(f'  record: {record}')
        new = '\n'.join(lines) + '\n'
        block, n = re.subn(BLOCK.format('calibration'), new, block, count=1, flags=re.M)
        if n == 0:
            block = block.rstrip('\n') + '\n\n' + new
    return head + block + tail


def read_still(link, servo_id, readings=READINGS):
    """The position of a servo held still, or (None, reason)."""
    values = []
    for _ in range(readings):
        v = si.read(link, servo_id, si.REG_POSITION, 2)
        if v is None:
            return None, 'did not answer'
        values.append(v)
        time.sleep(0.02)
    spread = max(wrap_delta(v, values[0]) for v in values) - \
        min(wrap_delta(v, values[0]) for v in values)
    if spread > MAX_SPREAD:
        return None, f'moved while being read ({spread} counts); hold it still'
    return values[len(values) // 2], None


def torque_on(link, ids):
    """The ids that have torque enabled (or do not answer the question)."""
    return [i for i in ids if si.read(link, i, si.REG_TORQUE, 1) != 0]


def record_text(arm, port, today, zeros, directions, moved, problems):
    lines = [f'# find-zero session, {today}. Raw readings from the servos, by hand.',
             f'arm: {arm}', f'date: {today}', f'port: {port}', 'provenance: measured',
             'joints:']
    for name in zeros:
        lines.append(f'  {name}: {{zero_count: {zeros[name]}, direction: {directions[name]}, '
                     f'turned_to: {moved[name]}}}')
    lines.append('range_problems:' + ('' if problems else ' []'))
    for name, why in problems.items():
        lines.append(f'  {name}: "{why}"')
    return '\n'.join(lines) + '\n'


def session(link, names, limits, ask=input, say=print):
    """Run the two steps. Returns (zeros, directions, moved, problems)."""
    ids = [i for _, i in names]
    hot = torque_on(link, ids)
    if hot:
        raise RuntimeError(
            f'torque is on (or unreadable) for id(s) {", ".join(map(str, hot))}: the arm '
            f'cannot be moved by hand. Power the servo board off and on again (servos start '
            f'limp), then run this again. This tool never writes to a servo.')

    say('\nStep 1. Pose the arm at zero, as the lab draws it with every joint at 0:\n'
        '  upper arm vertical, forearm and gripper level and pointing forward,\n'
        '  jaws touching. Hold it there.')
    while True:
        ask('  Press Enter when it is posed. ')
        zeros, bad = {}, []
        for name, i in names:
            value, why = read_still(link, i)
            if why:
                bad.append(f'{name}: {why}')
            else:
                zeros[name] = value
        if not bad:
            break
        say('  ' + '; '.join(bad) + '. Again.')
    say('  zero counts: ' + ', '.join(f'{n} {zeros[n]}' for n, _ in names))

    say('\nStep 2. One joint at a time, turn it about 30 degrees the way the lab\'s\n'
        '  "+" button turns it (Lab, Joints panel). For the gripper: open the jaw.\n'
        '  Leave the others where they are.')
    directions, moved = {}, {}
    for name, i in names:
        while True:
            ask(f'  {name}: turn it, hold it, press Enter. ')
            value, why = read_still(link, i)
            if why:
                say(f'    {why}. Again.')
                continue
            d = wrap_delta(value, zeros[name])
            if abs(d) < MIN_TURN:
                say(f'    it moved {d:+d} counts; turn it further (at least {MIN_TURN}). Again.')
                continue
            directions[name], moved[name] = (1 if d > 0 else -1), value
            say(f'    {d:+d} counts -> direction {directions[name]:+d}')
            break

    problems = {}
    for name, _ in names:
        if name in limits:
            why = range_problem(zeros[name], directions[name], *limits[name])
            if why:
                problems[name] = why
    return zeros, directions, moved, problems


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    p.add_argument('port', nargs='?', help='serial device or tcp:HOST:PORT; '
                   'default the first /dev/cu.usbmodem*')
    p.add_argument('--leader', action='store_true', help="the leader arm's block, not the "
                   "follower's")
    p.add_argument('--write', action='store_true', help='put the result in the profile')
    a = p.parse_args(argv)
    port = a.port or next(iter(sorted(pathlib.Path('/dev').glob('cu.usbmodem*'))), None)
    if not port:
        print('  FAIL  no serial device found. Is the servo board plugged in and powered?')
        return 1
    port = str(port)
    text = PROFILE.read_text()
    names = joint_ids(text, leader=a.leader)
    arm = 'leader' if a.leader else 'follower'
    limits = urdf_limits()
    if not limits:
        print(f'  note  {URDF.relative_to(ROOT)} not found (make so101-fetch): '
              f'ranges will not be checked')
    link = si.Link(port)
    try:
        zeros, directions, moved, problems = session(link, names, limits)
    except RuntimeError as error:
        print(f'  FAIL  {error}')
        return 1
    except KeyboardInterrupt:
        print('\n  stopped; nothing written.')
        return 1
    finally:
        link.close()

    today = datetime.date.today().isoformat()
    print(f'\nThe {arm}\'s calibration, measured {today}:')
    for name, i in names:
        print(f'  {name + ":":15} {{id: {i}, zero_count: {zeros[name]}, '
              f'direction: {directions[name]}}}')
    for name, why in problems.items():
        print(f'  WARN  {name}: {why}. Its horn is off centre by about that much: '
              f'move it a tooth or two round, or the joint will jump a full turn near '
              f'that end.')
    RECORDS.mkdir(parents=True, exist_ok=True)
    record = RECORDS / f'so101-{arm}-{today}.yaml'
    record.write_text(record_text(arm, port, today, zeros, directions, moved, problems))
    print(f'\n  record: {record.relative_to(ROOT)}')
    if a.write:
        PROFILE.write_text(update_profile(PROFILE.read_text(),
                                          {n: (zeros[n], directions[n]) for n, _ in names},
                                          today, leader=a.leader,
                                          record=str(record.relative_to(ROOT))))
        print(f'  written to {PROFILE.relative_to(ROOT)}. Rebuild (make build) before '
              f'make robot reads it.')
    else:
        print('  not written to the profile: run again with --write, or copy the lines above.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
