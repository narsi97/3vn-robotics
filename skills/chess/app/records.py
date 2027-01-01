# Copyright 2026 3VN Systems
# SPDX-License-Identifier: Apache-2.0
"""
The trial records chess_mover writes for every move (datasets/trials/chess-*.yaml), as the
Records page lists them: each move's plan, what happened, how long it took, where it landed.
This is the showcase's "measure" part: every number comes from a record the arm wrote.
"""

import math
import pathlib
import sys

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from setup_flow import plain_outcome, read_yaml, when  # noqa: E402

#: How landings.py names a picture to click in, and the same with the click.
ASKED, MARKED = '-click.png', '-marked.png'


def finite(value):
    return value if isinstance(value, (int, float)) and math.isfinite(value) else None


def carry_turn(step):
    """
    How far the wrist turns carrying the piece, deg: the mover's own figure, or, in a record
    from before it kept one (2026-12-22), from the wrist's roll over the two squares.
    """
    if isinstance(step.get('carry_turn_deg'), (int, float)):
        return step['carry_turn_deg']
    targets = step.get('targets') or {}
    try:
        a, b = targets['over_from']['wrist_roll'], targets['over_to']['wrist_roll']
        return round(abs(math.degrees(b - a)), 1)
    except (KeyError, TypeError):
        return None


def step(s):
    """One piece moved, or not: the jaw as its last time down at it left it, and how many times it went down."""
    tries = [s, *(s.get('again') or [])]
    last = next((t for t in reversed(tries) if 'jaw_closed_deg' in t), s)
    return {'piece': s.get('piece'), 'from': s.get('from'), 'to': s.get('to'), 'tries': len(tries),
            'jaw_closed_deg': last.get('jaw_closed_deg'), 'jaw_expected_deg': last.get('jaw_expected_deg'),
            'hold_load': (last.get('jaw_hold') or {}).get('load'), 'placed': bool(s.get('placed')),
            'stage': None if s.get('placed') else s.get('stage')}


def to_click(paths, s, landed):
    """The picture the arm took of this piece where it put it, if it is here and nobody has clicked it yet."""
    picture = (s.get('landing') or {}).get('picture')
    if not paths.url(picture) or any(ld.get('picture') == picture.replace(ASKED, MARKED) for ld in landed):
        return None
    return picture


def one(paths, path):
    r = read_yaml(path)
    if r is None:
        return None
    outcome = r.get('outcome')
    seen = r.get('board_seen') or {}
    plan = r.get('plan_after_look') or r.get('plan') or []
    landed = r.get('landed') or []
    return {
        'file': path.name, 'path': paths.plain(path), 'when': when(path.name) or r.get('started'),
        'move': r.get('move'), 'board': r.get('board'),
        'position_before': r.get('position_before'), 'position_after': r.get('position_after'),
        'outcome': outcome, 'done': outcome == 'done',
        'outcome_words': plain_outcome(outcome) if outcome else 'planned only, nothing moved',
        'planned_only': outcome is None,
        'cycle_s': r.get('cycle_s'), 'stopped_after_s': r.get('stopped_after_s'),
        'plan': [{'piece': p.get('piece'), 'from': p.get('from'), 'to': p.get('to'),
                  'pick_tilt_deg': p.get('pick_tilt_deg'), 'place_tilt_deg': p.get('place_tilt_deg'),
                  'line': p.get('line'), 'place_line': p.get('place_line'),
                  'carry_turn_deg': carry_turn(p), 'clear_mm': finite(p.get('clear_mm')),
                  'jaw_open_deg': p.get('jaw_open_deg')} for p in plan],
        'replanned': 'plan_after_look' in r,
        'done_before': r.get('done_before') or [],
        'steps': [dict(step(s), to_click=to_click(paths, s, landed)) for s in r.get('steps') or []],
        'look': {'how': seen.get('how'), 'first': seen.get('first_look'), 'corners': seen.get('corners'),
                 'rms_mm': seen.get('rms_mm'), 'moved_mm': seen.get('moved_mm'),
                 'since_measured_mm': seen.get('since_measured_mm'),
                 'url': paths.url(seen.get('picture'))} if seen else None,
        'landed': [{'square': ld.get('square'), 'off_centre_mm': ld.get('off_centre_mm'),
                    'offset_mm': ld.get('offset_mm'), 'by': ld.get('measured_by') or ld.get('camera_from'),
                    'url': paths.url(ld.get('picture'))} for ld in landed],
        'note': r.get('note'),
    }


def listing(paths):
    """Every chess trial, newest first, and the numbers over them all."""
    out = []
    for path in sorted(paths.trials.glob('chess-*.yaml'), reverse=True):
        item = one(paths, path)
        if item:
            out.append(item)
    tried = [t for t in out if not t['planned_only']]
    done = [t for t in tried if t['done']]
    cycles = [t['cycle_s'] for t in done if isinstance(t['cycle_s'], (int, float))]
    landings = [ld['off_centre_mm'] for t in out for ld in t['landed']
                if isinstance(ld.get('off_centre_mm'), (int, float))]
    summary = {
        'records': len(out), 'tried': len(tried), 'done': len(done),
        'stopped': len(tried) - len(done),
        'cycle_s_mean': round(sum(cycles) / len(cycles), 1) if cycles else None,
        'cycle_s_best': min(cycles) if cycles else None,
        'landings': len(landings),
        'landing_mm_mean': round(sum(landings) / len(landings), 1) if landings else None,
        'landing_mm_worst': max(landings) if landings else None,
        'landing_mm_needed': 4.0,
    }
    return {'trials': out, 'summary': summary}
