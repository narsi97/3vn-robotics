# Copyright 2026 3VN Systems
# SPDX-License-Identifier: Apache-2.0
"""
Who chooses the arm's moves. Each opponent takes the position (a FEN)
and the moves the arm can make today, and gives one of them.

* Stockfish, a free chess engine, if it is installed (on a Mac:
  `brew install stockfish`). Its strength is a level, 0 (weakest) to 20.
* Random legal moves, when Stockfish is not there.
* Lichess, later: a friend plays from lichess.org and the arm makes the
  friend's moves on the real board. It plugs in here as another
  Opponent; `LichessOpponent` says what it needs.
"""

import pathlib
import random
import shutil
import subprocess
import threading
import time

#: Where Homebrew puts it, in case the app's PATH leaves it out.
STOCKFISH_PLACES = ('/opt/homebrew/bin/stockfish', '/usr/local/bin/stockfish', '/usr/games/stockfish')
INSTALL_HINT = ('Stockfish is not installed, so the arm plays random legal moves. To install it on '
                'this Mac: brew install stockfish (Homebrew, from brew.sh), then restart the app.')


#: Moves kept ready in case the arm cannot make the chosen one (a square too crowded for its
#: jaws, which only planning the move tells), and the engine's think for each: a second in all.
INSTEAD = 6
INSTEAD_MS = 150


def find_stockfish():
    found = shutil.which('stockfish')
    if found:
        return found
    for place in STOCKFISH_PLACES:
        if pathlib.Path(place).exists():
            return place
    return None


class Opponent:
    """Chooses the arm's move: `choose(fen, allowed)` -> (move, how it was chosen)."""

    name = 'opponent'

    def choose(self, fen, allowed):
        raise NotImplementedError

    def next_best(self, fen, allowed, first, count=INSTEAD):
        """Up to `count` moves to make instead of `first`, best first, if the arm turns out unable to."""
        left, out = [m for m in allowed if m != first], []
        while left and len(out) < count:
            out.append(self.quick_choice(fen, left))
            left.remove(out[-1])
        return out

    def quick_choice(self, fen, allowed):
        return self.choose(fen, allowed)[0]

    def close(self):
        pass

    def describe(self):
        return self.name


class RandomOpponent(Opponent):
    name = 'random legal moves'

    def __init__(self, seed=None):
        self.random = random.Random(seed)

    def choose(self, fen, allowed):
        if not allowed:
            raise ValueError('no move to choose from')
        return self.random.choice(sorted(allowed)), 'a random legal move'


class StockfishOpponent(Opponent):
    """Stockfish over UCI, one process kept for the game."""

    name = 'Stockfish'

    def __init__(self, path, level=3, think_ms=600):
        self.path, self.level, self.think_ms = path, int(level), int(think_ms)
        self.lock = threading.Lock()
        self.proc = None

    def _start(self):
        self.proc = subprocess.Popen([self.path], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                     stderr=subprocess.DEVNULL, text=True, bufsize=1)
        self._send('uci')
        self._until('uciok')
        self._send(f'setoption name Skill Level value {max(0, min(20, self.level))}')
        self._send('isready')
        self._until('readyok')

    def _send(self, line):
        self.proc.stdin.write(line + '\n')
        self.proc.stdin.flush()

    def _until(self, word, timeout=15.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            line = self.proc.stdout.readline()
            if not line:
                raise RuntimeError('Stockfish stopped answering')
            if line.startswith(word):
                return line.strip()
        raise RuntimeError(f'Stockfish did not say {word} in {timeout:.0f} s')

    def quick_choice(self, fen, allowed):
        return self.choose(fen, allowed, min(self.think_ms, INSTEAD_MS))[0]

    def choose(self, fen, allowed, think_ms=None):
        if not allowed:
            raise ValueError('no move to choose from')
        think_ms = think_ms or self.think_ms
        with self.lock:
            if self.proc is None or self.proc.poll() is not None:
                self._start()
            self._send('ucinewgame')
            self._send(f'position fen {fen}')
            # searchmoves: only the moves the arm can make today are looked at.
            self._send(f'go movetime {think_ms} searchmoves {" ".join(sorted(allowed))}')
            line = self._until('bestmove', timeout=think_ms / 1000 + 15)
        move = line.split()[1]
        if move not in allowed:
            return random.choice(sorted(allowed)), f'Stockfish gave {move}, not one the arm can make: random'
        return move, f'Stockfish, level {self.level}'

    def describe(self):
        return f'Stockfish level {self.level}'

    def close(self):
        if self.proc and self.proc.poll() is None:
            try:
                self._send('quit')
                self.proc.wait(timeout=2)
            except (OSError, subprocess.TimeoutExpired):
                self.proc.kill()
                self.proc.wait()
        if self.proc:
            for pipe in (self.proc.stdin, self.proc.stdout):
                try:
                    pipe.close()
                except OSError:
                    pass


class LichessOpponent(Opponent):
    """
    Not built yet: the seam for a friend on lichess.org.

    What it needs: a Lichess account for the arm and a personal API token
    with the board:play scope, kept in a file outside git; the Board API
    streams the game (the friend's moves arrive as events) and takes the
    arm's side's moves. Here `choose` would wait for the friend's next move
    from the stream instead of thinking, and the app would post the human's
    clicks as the arm's side's moves.
    """

    name = 'Lichess'

    def choose(self, fen, allowed):
        raise NotImplementedError('Lichess play is not built yet')


def make_opponent(kind, level=3, seed=None, stockfish=None):
    """(opponent, a sentence for the page): Stockfish if asked and installed, else random moves."""
    if kind == 'stockfish':
        path = stockfish or find_stockfish()
        if path:
            return StockfishOpponent(path, level), f'Stockfish at {path}'
        return RandomOpponent(seed), INSTALL_HINT
    if kind == 'lichess':
        return RandomOpponent(seed), 'Lichess play is not built yet: the arm plays random legal moves.'
    return RandomOpponent(seed), 'The arm plays random legal moves.'
