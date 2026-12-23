# Copyright 2026 3VN Systems
# SPDX-License-Identifier: Apache-2.0
"""
The rules of chess for the chess app: a position from a FEN, its legal
moves, a move made, its name in the move list (SAN), and whether the game
is over. No arm and no camera: skills/chess/chess_board.py has the board as the
arm sees it, this has the game.

Moves are written as their two squares, as chess_mover takes them: e2e4,
e7e8q for a promotion, e1g1 for castling (the king's move).
"""

FILES = 'abcdefgh'
START = 'rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR w KQkq - 0 1'
NAMES = {'p': 'pawn', 'n': 'knight', 'b': 'bishop', 'r': 'rook', 'q': 'queen', 'k': 'king'}

KNIGHT = ((1, 2), (2, 1), (2, -1), (1, -2), (-1, -2), (-2, -1), (-2, 1), (-1, 2))
KING = ((1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1))
ROOK_LINES = ((1, 0), (-1, 0), (0, 1), (0, -1))
BISHOP_LINES = ((1, 1), (1, -1), (-1, 1), (-1, -1))


def square(index):
    return f'{FILES[index % 8]}{index // 8 + 1}'


def index_of(name):
    name = str(name).strip().lower()
    if len(name) != 2 or name[0] not in FILES or name[1] not in '12345678':
        raise ValueError(f'{name!r} is not a square (a1 to h8)')
    return FILES.index(name[0]) + 8 * (int(name[1]) - 1)


def colour(letter):
    return 'w' if letter.isupper() else 'b'


def other(side):
    return 'b' if side == 'w' else 'w'


def start_fen(pieces=('p', 'n', 'b', 'r', 'q', 'k')):
    """The starting position with only some piece types on it (the kings always)."""
    keep = set(pieces) | {'k'}
    rows = START.split()[0].split('/')
    out = []
    for row in rows:
        expanded = ''.join('.' * int(c) if c.isdigit() else (c if c.lower() in keep else '.') for c in row)
        out.append(_compress(expanded))
    castling = ''
    if 'r' in keep:
        castling = 'KQkq'
    return f'{"/".join(out)} w {castling or "-"} - 0 1'


def _compress(row):
    out, empty = '', 0
    for c in row:
        if c == '.':
            empty += 1
            continue
        if empty:
            out += str(empty)
            empty = 0
        out += c
    return out + (str(empty) if empty else '')


class Position:
    """One position: the 64 squares (index 0 is a1, 7 h1, 63 h8), whose turn, castling, en passant."""

    def __init__(self, fen=START):
        parts = fen.strip().split()
        if not parts:
            raise ValueError('an empty FEN')
        rows = parts[0].split('/')
        if len(rows) != 8:
            raise ValueError(f'{fen!r}: a FEN placement has 8 ranks separated by /')
        self.board = [None] * 64
        for i, row in enumerate(rows):
            rank, file = 7 - i, 0
            for ch in row:
                if ch.isdigit():
                    file += int(ch)
                elif ch.lower() in NAMES:
                    if file > 7:
                        raise ValueError(f'{fen!r}: rank {rank + 1} has more than 8 squares')
                    self.board[rank * 8 + file] = ch
                    file += 1
                else:
                    raise ValueError(f'{fen!r}: {ch!r} is not a piece')
            if file != 8:
                raise ValueError(f'{fen!r}: rank {rank + 1} has {file} squares, not 8')
        self.turn = parts[1] if len(parts) > 1 else 'w'
        if self.turn not in ('w', 'b'):
            raise ValueError(f'{fen!r}: the side to move is w or b')
        self.castling = parts[2] if len(parts) > 2 and parts[2] != '-' else ''
        self.ep = index_of(parts[3]) if len(parts) > 3 and parts[3] != '-' else None
        self.halfmove = int(parts[4]) if len(parts) > 4 else 0
        self.fullmove = int(parts[5]) if len(parts) > 5 else 1
        for side, king in (('w', 'K'), ('b', 'k')):
            if self.board.count(king) != 1:
                raise ValueError(f'{fen!r}: {"white" if side == "w" else "black"} needs one king')

    def copy(self):
        new = Position.__new__(Position)
        new.board = list(self.board)
        new.turn, new.castling, new.ep = self.turn, self.castling, self.ep
        new.halfmove, new.fullmove = self.halfmove, self.fullmove
        return new

    def fen(self):
        rows = []
        for rank in range(7, -1, -1):
            rows.append(_compress(''.join(self.board[rank * 8 + f] or '.' for f in range(8))))
        ep = square(self.ep) if self.ep is not None else '-'
        return f'{"/".join(rows)} {self.turn} {self.castling or "-"} {ep} {self.halfmove} {self.fullmove}'

    def placement(self):
        return self.fen().split()[0]

    def key(self):
        """What makes two positions the same for a repetition: not the move counters."""
        return ' '.join(self.fen().split()[:4])

    def pieces(self):
        """{square name: letter}"""
        return {square(i): p for i, p in enumerate(self.board) if p}

    # -- attacks
    def attacked(self, index, by):
        """Whether side `by` attacks the square at `index`."""
        f, r = index % 8, index // 8
        pawn = 'P' if by == 'w' else 'p'
        back = -1 if by == 'w' else 1           # a white pawn attacks from the rank below
        for df in (-1, 1):
            ff, rr = f + df, r + back
            if 0 <= ff < 8 and 0 <= rr < 8 and self.board[rr * 8 + ff] == pawn:
                return True
        knight, king = ('N', 'K') if by == 'w' else ('n', 'k')
        for steps, piece in ((KNIGHT, knight), (KING, king)):
            for df, dr in steps:
                ff, rr = f + df, r + dr
                if 0 <= ff < 8 and 0 <= rr < 8 and self.board[rr * 8 + ff] == piece:
                    return True
        straight = ('R', 'Q') if by == 'w' else ('r', 'q')
        diagonal = ('B', 'Q') if by == 'w' else ('b', 'q')
        for lines, sliders in ((ROOK_LINES, straight), (BISHOP_LINES, diagonal)):
            for df, dr in lines:
                ff, rr = f + df, r + dr
                while 0 <= ff < 8 and 0 <= rr < 8:
                    p = self.board[rr * 8 + ff]
                    if p:
                        if p in sliders:
                            return True
                        break
                    ff, rr = ff + df, rr + dr
        return False

    def king(self, side):
        return self.board.index('K' if side == 'w' else 'k')

    def in_check(self, side=None):
        side = side or self.turn
        return self.attacked(self.king(side), other(side))

    # -- moves
    def pseudo_moves(self):
        side = self.turn
        out = []
        for i, p in enumerate(self.board):
            if not p or colour(p) != side:
                continue
            f, r = i % 8, i // 8
            kind = p.lower()
            if kind == 'p':
                ahead = 1 if side == 'w' else -1
                start_rank, last_rank = (1, 7) if side == 'w' else (6, 0)
                one = i + 8 * ahead
                if 0 <= one < 64 and not self.board[one]:
                    self._pawn_to(out, i, one, last_rank)
                    two = one + 8 * ahead
                    if r == start_rank and not self.board[two]:
                        out.append(square(i) + square(two))
                for df in (-1, 1):
                    ff, rr = f + df, r + ahead
                    if not (0 <= ff < 8 and 0 <= rr < 8):
                        continue
                    t = rr * 8 + ff
                    target = self.board[t]
                    if (target and colour(target) != side) or t == self.ep:
                        self._pawn_to(out, i, t, last_rank)
            elif kind in ('n', 'k'):
                for df, dr in (KNIGHT if kind == 'n' else KING):
                    ff, rr = f + df, r + dr
                    if 0 <= ff < 8 and 0 <= rr < 8:
                        target = self.board[rr * 8 + ff]
                        if not target or colour(target) != side:
                            out.append(square(i) + square(rr * 8 + ff))
                if kind == 'k':
                    out.extend(self._castles(i))
            else:
                lines = {'r': ROOK_LINES, 'b': BISHOP_LINES, 'q': ROOK_LINES + BISHOP_LINES}[kind]
                for df, dr in lines:
                    ff, rr = f + df, r + dr
                    while 0 <= ff < 8 and 0 <= rr < 8:
                        target = self.board[rr * 8 + ff]
                        if target and colour(target) == side:
                            break
                        out.append(square(i) + square(rr * 8 + ff))
                        if target:
                            break
                        ff, rr = ff + df, rr + dr
        return out

    @staticmethod
    def _pawn_to(out, a, b, last_rank):
        if b // 8 == last_rank:
            out.extend(square(a) + square(b) + promo for promo in 'qrbn')
        else:
            out.append(square(a) + square(b))

    def _castles(self, king_at):
        side = self.turn
        home = 4 if side == 'w' else 60
        if king_at != home or self.in_check(side):
            return []
        out = []
        enemy = other(side)
        rook = 'R' if side == 'w' else 'r'
        for flag, rook_at, between, crosses in (('K', home + 3, (home + 1, home + 2), (home + 1, home + 2)),
                                                 ('Q', home - 4, (home - 1, home - 2, home - 3),
                                                  (home - 1, home - 2))):
            flag = flag if side == 'w' else flag.lower()
            if flag not in self.castling or self.board[rook_at] != rook:
                continue
            if any(self.board[s] for s in between):
                continue
            if any(self.attacked(s, enemy) for s in crosses):
                continue
            out.append(square(home) + square(crosses[-1]))
        return out

    def play(self, move):
        """The position after `move` (two squares, a promotion letter last), not checked for legality."""
        a, b = index_of(move[:2]), index_of(move[2:4])
        promo = move[4:5].lower() or None
        new = self.copy()
        piece = new.board[a]
        if piece is None:
            raise ValueError(f'{move}: no piece on {move[:2]}')
        side = colour(piece)
        captured = new.board[b]
        if piece.lower() == 'p' and b == self.ep and captured is None and a % 8 != b % 8:
            behind = b - 8 if side == 'w' else b + 8
            captured = new.board[behind]
            new.board[behind] = None
        new.board[b] = (promo.upper() if side == 'w' else promo) if promo else piece
        new.board[a] = None
        if piece.lower() == 'k' and abs(b - a) == 2:
            rook_from, rook_to = (a + 3, a + 1) if b > a else (a - 4, a - 1)
            new.board[rook_to], new.board[rook_from] = new.board[rook_from], None
        # Castling rights: a king or rook that moves, a rook taken on its square.
        lost = set()
        for i in (a, b):
            lost |= set({4: 'KQ', 60: 'kq', 0: 'Q', 7: 'K', 56: 'q', 63: 'k'}.get(i, ''))
        new.castling = ''.join(c for c in self.castling if c not in lost)
        new.ep = None
        if piece.lower() == 'p' and abs(b - a) == 16:
            new.ep = (a + b) // 2
        new.halfmove = 0 if piece.lower() == 'p' or captured else self.halfmove + 1
        if side == 'b':
            new.fullmove += 1
        new.turn = other(side)
        return new

    def legal_moves(self):
        side = self.turn
        return [m for m in self.pseudo_moves() if not self.play(m).in_check(side)]

    def is_legal(self, move):
        return move in self.legal_moves()

    # -- names
    def san(self, move):
        """The move's name as a move list writes it: Nf3, exd5, O-O, e8=Q+."""
        a, b = index_of(move[:2]), index_of(move[2:4])
        piece = self.board[a]
        kind = piece.lower()
        after = self.play(move)
        if kind == 'k' and abs(b - a) == 2:
            text = 'O-O' if b > a else 'O-O-O'
        else:
            capture = self.board[b] is not None or (kind == 'p' and a % 8 != b % 8)
            if kind == 'p':
                text = (FILES[a % 8] + 'x' if capture else '') + square(b)
                if len(move) == 5:
                    text += '=' + move[4].upper()
            else:
                rivals = [m for m in self.legal_moves() if m[2:4] == move[2:4] and m[:2] != move[:2]
                          and self.board[index_of(m[:2])] == piece]
                hint = ''
                if rivals:
                    same_file = any(m[0] == move[0] for m in rivals)
                    same_rank = any(m[1] == move[1] for m in rivals)
                    hint = move[0] if not same_file else move[1] if not same_rank else move[:2]
                text = kind.upper() + hint + ('x' if capture else '') + square(b)
        if after.in_check():
            text += '#' if not after.legal_moves() else '+'
        return text

    def move_from_san(self, text):
        """A legal move named in SAN (as a move list writes it), or ValueError."""
        want = text.strip().rstrip('+#!?')
        for m in self.legal_moves():
            if self.san(m).rstrip('+#') == want:
                return m
        raise ValueError(f'{text!r} is not a legal move here')

    def insufficient(self):
        """Neither side can mate: kings alone, or a king and one bishop or knight against a king."""
        rest = [p for p in self.board if p and p.lower() != 'k']
        return not rest or (len(rest) == 1 and rest[0].lower() in ('b', 'n'))


class Game:
    """A game from a starting FEN, move by move, with who made each move."""

    def __init__(self, start=START):
        self.start = start
        self.positions = [Position(start)]
        self.moves = []        # [{'uci', 'san', 'by', ...}]

    @property
    def position(self):
        return self.positions[-1]

    def push(self, move, by, **extra):
        move = move.strip().lower()
        if move not in self.position.legal_moves():
            raise ValueError(f'{move} is not a legal move in this position')
        entry = {'uci': move, 'san': self.position.san(move), 'by': by, **extra}
        self.positions.append(self.position.play(move))
        self.moves.append(entry)
        return entry

    def undo(self):
        if not self.moves:
            raise ValueError('no move to take back')
        self.positions.pop()
        return self.moves.pop()

    def status(self):
        """None while it goes on; else (result, why): '1-0', '0-1' or '1/2-1/2'."""
        p = self.position
        if not p.legal_moves():
            if p.in_check():
                return ('0-1' if p.turn == 'w' else '1-0'), 'checkmate'
            return '1/2-1/2', 'stalemate'
        if p.insufficient():
            return '1/2-1/2', 'neither side has enough pieces left to mate'
        if p.halfmove >= 100:
            return '1/2-1/2', 'fifty moves without a capture or a pawn move'
        keys = [q.key() for q in self.positions]
        if keys.count(keys[-1]) >= 3:
            return '1/2-1/2', 'the same position three times'
        return None

    def as_record(self):
        return {'start': self.start, 'moves': self.moves}

    @classmethod
    def from_record(cls, record):
        game = cls(record.get('start', START))
        for m in record.get('moves', []):
            extra = {k: v for k, v in m.items() if k not in ('uci', 'san', 'by')}
            game.push(m['uci'], m.get('by', 'unknown'), **extra)
        return game


def touched_squares(position, move):
    """Every square the arm works on for a move: from, to, a pawn taken en passant, castling's rook."""
    a, b = index_of(move[:2]), index_of(move[2:4])
    out = [square(a), square(b)]
    piece = position.board[a]
    if piece and piece.lower() == 'p' and a % 8 != b % 8 and position.board[b] is None:
        out.append(square(b - 8 if colour(piece) == 'w' else b + 8))
    if piece and piece.lower() == 'k' and abs(b - a) == 2:
        out += [square(a + 3), square(a + 1)] if b > a else [square(a - 4), square(a - 1)]
    return out


def arm_can_make(position, move, kinds=None, refused=()):
    """
    Why the arm cannot make `move` today, or None: a piece type it is not set to
    move (`kinds`: letters), or a square the reach map refused.
    """
    piece = position.board[index_of(move[:2])]
    if piece is None:
        return f'no piece on {move[:2]}'
    if kinds is not None and piece.lower() not in kinds:
        return f'the arm is not set to move a {NAMES[piece.lower()]}'
    if kinds is not None and len(move) == 5 and move[4] not in kinds:
        return f'it makes a {NAMES[move[4]]}, which the arm is not set to move'
    target = position.board[index_of(move[2:4])]
    if kinds is not None and target is not None and target.lower() not in kinds:
        return f'it takes a {NAMES[target.lower()]}, which the arm is not set to move'
    bad = [s for s in touched_squares(position, move) if s in set(refused)]
    if bad:
        return f'{", ".join(bad)} {"is" if len(bad) == 1 else "are"} out of the arm\'s reach'
    return None
