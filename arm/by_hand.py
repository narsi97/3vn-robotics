# Copyright 2026 3VN Systems
# SPDX-License-Identifier: Apache-2.0
"""
Tiny corrections by the person at the arm, for any skill: the arm stops where it is about to
grip or let go, and the person moves it a millimetre or a few, one way at a time, until it is
right. What they did is the truth a skill can learn from: where the arm should have gone.

The skill says what is asked, which ways there are (named, in its own terms: toward h on a
chess board, toward the box's lid in a kit) and how to make one small move, planned and checked
by its own rules. This part asks, keeps each move and their sum small, and keeps what was done.

    done = correct('The jaw is round the pawn on e4', {'h': toward_h, 'a': -toward_h}, go)

A page answers as the keyboard does: PAD finds the ways in the question's words, and a button
sends "h 1" (toward h, 1 mm). Nothing here talks to the servos.
"""

import re

import numpy as np
import pick_place as pp

#: The most one answer moves the arm, and all of them together from where it stopped (mm). More
#: than that is no small correction: the board, the camera or the plan is wrong.
STEP_MOST = 5.0
TOTAL_MOST = 15.0
STEP_LEAST = 0.5
#: In a question's words, the ways to move.
PAD = re.compile(r'\[by hand: ([^;\]]+), then mm;')
STOPS = ('stop', 'q', 'no', 'n')


class Refused(RuntimeError):
    """This small move cannot be made; the arm has not moved. Another may do."""


def parse(answer, ways):
    """'h 1.5' (or 'h1.5', or 'h' for 1 mm) -> ('h', 1.5). Raises ValueError, saying why."""
    text = answer.strip().lower()
    for way in sorted(ways, key=len, reverse=True):
        if text.startswith(way):
            rest = text[len(way):].strip().removesuffix('mm').strip()
            # A way may be a digit (toward 8): "8 1" is 1 mm toward it, "81" could be anything.
            if rest and way[-1].isdigit() and not text[len(way)].isspace():
                break
            try:
                mm = float(rest) if rest else 1.0
            except ValueError:
                break
            if not STEP_LEAST <= mm <= STEP_MOST:
                raise ValueError(f'{STEP_LEAST:g} to {STEP_MOST:g} mm at a time')
            return way, mm
    raise ValueError(f'{answer!r} is not a way to move it: {", ".join(ways)}, '
                     f'then how many mm, e.g. "{next(iter(ways))} 1"')


def correct(what, ways, go, ask=pp.ask, say=print):
    """
    Ask whether the arm is right where it is, and move it as answered until it is.
    `ways`: {name: unit vector in the base frame}. `go(vector, m)` makes one small move, or raises
    Refused, the arm still where it was. Returns {'moves': [[way, mm], ...], 'asked_mm': their sum,
    [x, y, z] in the base frame}. A stop raises KeyboardInterrupt, as at every other question.
    """
    ways = {str(k).lower(): np.asarray(v, float) for k, v in ways.items()}
    total, moves = np.zeros(3), []
    while True:
        answer = ask(f'{what}. Is it right? [by hand: {" ".join(ways)}, then mm; Enter: it is right; stop]')
        if answer.strip() in ('', 'y', 'yes', 'ok'):
            return {'moves': moves, 'asked_mm': [round(float(v), 2) for v in total]}
        if answer.strip() in STOPS:
            raise KeyboardInterrupt
        try:
            way, mm = parse(answer, ways)
        except ValueError as exc:
            say(f'  {exc}')
            continue
        step = ways[way] * mm
        if np.linalg.norm(total + step) > TOTAL_MOST:
            say(f'  not moved: that is more than {TOTAL_MOST:g} mm from where it stopped. Stop here, and look for '
                'what is wrong')
            continue
        to = way if way in ('up', 'down') else f'toward {way}'
        try:
            go(step / 1000)
        except Refused as exc:
            say(f'  not moved {mm:g} mm {to}: {exc}')
            continue
        total = total + step
        moves.append([way, mm])
        say(f'  moved by hand {mm:g} mm {to}: {np.linalg.norm(total):.1f} mm from where it stopped')
