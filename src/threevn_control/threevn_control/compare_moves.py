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
Set two recordings of the same move side by side, and say how they differ.

    ros2 run threevn_control compare_moves A.csv B.csv [--out report.md]
    make same-move-compare A=... B=...

Each recording (same_move) holds, per joint, what the controller
commanded and what the joint measured, on one time base: the move's own
clock, zero when it starts. For each recording and each joint this
reports

  * tracking error: measured minus commanded, RMS and worst, in degrees
  * lag: how far behind the command the joint runs, in milliseconds,
    the time shift that best lines the measurement up with the command
  * settle: how far from the end pose the joint was when the move ended

and between the two recordings, how far apart the two MEASURED motions
were (RMS, degrees): the question the course asks, whether the same
application did the same thing on two different machines.

Stdlib only, so it runs anywhere a recording can be copied to.
"""

import argparse
import math
import pathlib
import sys

#: Lags tried, seconds: 0 to 400 ms in 2 ms steps.
LAG_STEP = 0.002
LAG_MAX = 0.4


def read_recording(path):
    """Return {'meta': {...}, 'joints': [...], 't': [...], 'ref': {j: [...]}, 'meas': {...}}."""
    meta, header, rows = {}, None, []
    for line in pathlib.Path(path).read_text().splitlines():
        if line.startswith('#'):
            key, _, value = line[1:].strip().partition(':')
            if value:
                meta[key.strip()] = value.strip()
            continue
        if not line.strip():
            continue
        if header is None:
            header = line.split(',')
            continue
        rows.append([float(x) for x in line.split(',')])
    if header is None or header[0] != 't':
        raise ValueError(f'{path}: not a same_move recording (no t,ref_...,meas_... header)')
    joints = [h[4:] for h in header if h.startswith('ref_')]
    if [h[5:] for h in header if h.startswith('meas_')] != joints:
        raise ValueError(f'{path}: its ref_ and meas_ columns name different joints')
    rows.sort(key=lambda r: r[0])
    out = {'meta': meta, 'joints': joints, 't': [r[0] for r in rows], 'ref': {}, 'meas': {}}
    for j, name in enumerate(joints):
        out['ref'][name] = [r[1 + j] for r in rows]
        out['meas'][name] = [r[1 + len(joints) + j] for r in rows]
    out['meta'].setdefault('backend', pathlib.Path(path).stem)
    return out


def interpolate(ts, ys, t):
    """Linear interpolation of samples (ts ascending) at t; None outside them."""
    if not ts or t < ts[0] or t > ts[-1]:
        return None
    lo, hi = 0, len(ts) - 1
    while hi - lo > 1:
        mid = (lo + hi) // 2
        if ts[mid] <= t:
            lo = mid
        else:
            hi = mid
    if ts[hi] == ts[lo]:
        return ys[lo]
    s = (t - ts[lo]) / (ts[hi] - ts[lo])
    return ys[lo] + s * (ys[hi] - ys[lo])


def _rms(values):
    return math.sqrt(sum(v * v for v in values) / len(values)) if values else float('nan')


def joint_stats(rec, joint, start=0.0, end=None):
    """Tracking error, lag and settle for one joint of one recording."""
    ts, ref, meas = rec['t'], rec['ref'][joint], rec['meas'][joint]
    end = ts[-1] if end is None else end
    inside = [i for i, t in enumerate(ts) if start <= t <= end]
    errors = [meas[i] - ref[i] for i in inside]
    # Lag: the shift that makes the measurement best match the command
    # it is following. A joint that does not move has no lag to find.
    moved = max(ref[i] for i in inside) - min(ref[i] for i in inside) if inside else 0.0
    lag = None
    if moved > 0.01:
        best = None
        steps = int(round(LAG_MAX / LAG_STEP))
        for k in range(steps + 1):
            shift = k * LAG_STEP
            diffs = []
            for i in inside:
                r = interpolate(ts, ref, ts[i] - shift)
                if r is not None:
                    diffs.append(meas[i] - r)
            if len(diffs) < len(inside) / 2:
                break
            score = _rms(diffs)
            if best is None or score < best[0] - 1e-12:
                best = (score, shift)
        lag = best[1] if best else None
    final = ref[inside[-1]] if inside else float('nan')
    settle = abs(meas[-1] - final) if inside else float('nan')
    return {'rms': _rms(errors), 'worst': max((abs(e) for e in errors), default=float('nan')),
            'lag': lag, 'settle': settle, 'moved': moved}


def between(a, b, joint, start=0.0, end=None):
    """RMS and worst difference between two recordings' measured motions."""
    end = min(a['t'][-1], b['t'][-1]) if end is None else end
    diffs = []
    t = start
    while t <= end + 1e-9:
        x = interpolate(a['t'], a['meas'][joint], t)
        y = interpolate(b['t'], b['meas'][joint], t)
        if x is not None and y is not None:
            diffs.append(x - y)
        t += 0.02
    return {'rms': _rms(diffs), 'worst': max((abs(d) for d in diffs), default=float('nan'))}


def compare(a, b, move_seconds=None):
    """Return the report as markdown text."""
    joints = [j for j in a['joints'] if j in b['joints']]
    if not joints:
        raise ValueError('the two recordings share no joint')
    end = move_seconds
    if end is None:
        end = min(a['t'][-1], b['t'][-1])
    name_a, name_b = a['meta']['backend'], b['meta']['backend']
    deg = math.degrees
    lines = [f'# The same move: {name_a} and {name_b}', '',
             f'- {name_a}: {a["meta"].get("date", "?")}, {len(a["t"])} samples, '
             f'controller result {a["meta"].get("result", "?")}',
             f'- {name_b}: {b["meta"].get("date", "?")}, {len(b["t"])} samples, '
             f'controller result {b["meta"].get("result", "?")}',
             f'- compared from 0 to {end:.1f} s of the move', '',
             'Tracking error is measured minus commanded, within one recording. Lag is the '
             'time shift that best lines the measurement up with the command. Apart is how far '
             'the two measured motions were from each other.', '',
             f'| joint | {name_a} RMS | {name_a} worst | {name_a} lag | '
             f'{name_b} RMS | {name_b} worst | {name_b} lag | apart RMS | apart worst |',
             '|---|---:|---:|---:|---:|---:|---:|---:|---:|']
    worst_apart = 0.0
    for j in joints:
        sa, sb = joint_stats(a, j, 0.0, end), joint_stats(b, j, 0.0, end)
        ab = between(a, b, j, 0.0, end)
        worst_apart = max(worst_apart, ab['worst'])

        def lag(s):
            return '-' if s['lag'] is None else f'{s["lag"] * 1000:.0f} ms'
        lines.append(
            f'| {j} | {deg(sa["rms"]):.2f}° | {deg(sa["worst"]):.2f}° | {lag(sa)} | '
            f'{deg(sb["rms"]):.2f}° | {deg(sb["worst"]):.2f}° | {lag(sb)} | '
            f'{deg(ab["rms"]):.2f}° | {deg(ab["worst"]):.2f}° |')
    lines += ['', f'The two arms were never more than {deg(worst_apart):.1f}° apart on any '
              'joint.', '']
    return '\n'.join(lines)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    p.add_argument('a', help='a same_move recording (CSV)')
    p.add_argument('b', help='another, of the same move on another backend')
    p.add_argument('--out', help='write the report here as well as printing it')
    p.add_argument('--seconds', type=float, help='compare only the first SECONDS of the move')
    args = p.parse_args(argv)
    report = compare(read_recording(args.a), read_recording(args.b), args.seconds)
    print(report)
    if args.out:
        pathlib.Path(args.out).write_text(report)
        print(f'  -> {args.out}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
