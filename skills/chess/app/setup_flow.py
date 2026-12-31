# Copyright 2026 3VN Systems
# SPDX-License-Identifier: Apache-2.0
"""
The setup, step by step, as the page shows it: what each step has
already (read from the records chess_mover wrote), whether it is done,
and, when a run fails, what went wrong in plain words.

    1 camera       the wrist camera's live picture, its number
    2 board        where the board is: five hand-held shots of the empty board
    3 reach        which squares the arm can work
    4 pieces       the piece sizes (datasets/calibration/chess-pieces.yaml)
    5 place        the position to set up
    6 look         the arm's first look at the board, pieces on it
"""

import datetime
import functools
import pathlib
import re
import subprocess
import sys
import tempfile

import yaml

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import chess_board as cb  # noqa: E402

STAMP = re.compile(r'(\d{4}-\d{2}-\d{2})_(\d{2})(\d{2})(\d{2})')


class Paths:
    """Where chess_mover keeps its records: the repository's datasets/, or a pretend one."""

    def __init__(self, root, data=None):
        self.root = pathlib.Path(root).resolve()
        self.data = pathlib.Path(data).resolve() if data else self.root / 'datasets'
        self.records = self.data / 'calibration'
        self.trials = self.data / 'trials'
        self.out = self.data / 'chess'
        self.pieces = self.records / 'chess-pieces.yaml'
        self.log = self.out / 'session.log'
        self.seen = self.out / 'board-seen.yaml'

    def plain(self, path):
        """As chess_mover writes a path into a record: from the repository's top."""
        path = pathlib.Path(path).resolve()
        return str(path.relative_to(self.root)) if path.is_relative_to(self.root) else str(path)

    def url(self, recorded):
        """The page's address for a picture a record names, or None if it is not on this computer."""
        if not recorded:
            return None
        path = pathlib.Path(recorded)
        path = path if path.is_absolute() else self.root / path
        if not path.exists():
            return None
        return '/files/' + self.plain(path)


def when(name):
    """'chess-board-2026-12-21_153951.yaml' -> '2026-12-21 15:39'."""
    m = STAMP.search(str(name))
    return f'{m.group(1)} {m.group(2)}:{m.group(3)}' if m else None


def changed_at(path):
    """
    When a file's contents last changed: its last commit, if the file is as git has it (a
    checkout or a merge writes files anew, and their date then says nothing), else its date.
    """
    path = pathlib.Path(path)
    now = path.stat()
    try:
        committed = _committed_at(path, now.st_mtime_ns, now.st_size)
    except (OSError, ValueError, subprocess.SubprocessError):
        committed = None
    return committed or datetime.datetime.fromtimestamp(now.st_mtime)


@functools.lru_cache(maxsize=8)
def _committed_at(path, mtime_ns, size):       # asked again once either is another
    """When git last had a commit of the file, or None: it has none, or the file is not as in it."""
    def git(*args):
        return subprocess.run(['git', *args], cwd=path.parent, capture_output=True, text=True, timeout=5)
    if git('diff', '--quiet', 'HEAD', '--', path.name).returncode != 0:
        return None
    out = git('log', '-1', '--format=%ct', '--', path.name).stdout.strip()
    return datetime.datetime.fromtimestamp(int(out)) if out else None


def stamp_time(name):
    m = STAMP.search(str(name))
    if not m:
        return None
    return datetime.datetime.strptime(m.group(0), '%Y-%m-%d_%H%M%S')


def latest(records, marker):
    path = records / marker
    if not path.exists():
        return None
    found = records / path.read_text().strip()
    return found if found.exists() else None


def read_yaml(path):
    """
    A record, or None if it cannot be read. Kept until its file changes: the page asks how things stand more
    than once a second, and reading the reach map alone takes 0.15 s. All who ask share it: change nothing in it.
    """
    path = pathlib.Path(path)
    try:
        now = path.stat()
        return _read_yaml(path, now.st_mtime_ns, now.st_size)
    except (OSError, yaml.YAMLError):
        return None


@functools.lru_cache(maxsize=8)
def _read_yaml(path, mtime_ns, size):          # read again once either is another
    return yaml.safe_load(path.read_text()) or {}


# ------------------------------------------------------------------ the steps

def camera_step(settings, board, check):
    number = settings.get('camera')
    board_camera = (board or {}).get('camera')
    out = {'id': 'camera', 'title': 'Camera check',
           'number': (check or {}).get('number') or (number if number is not None else
                                                      (board_camera if board_camera is not None else '0')),
           'board_camera': board_camera, 'check': check}
    if check and check.get('ok'):
        out.update(state='done', summary=f'Camera {check["number"]} gives a picture '
                                         f'({check.get("size", "")}). Is it the wrist camera\'s view?')
    elif check:
        out.update(state='fail', summary=check.get('error', 'the camera did not open'))
    else:
        out.update(state='todo', summary='Open the camera to see its live picture and check it is the '
                                         'wrist camera (on this Mac: 0 is the wrist camera, 1 the FaceTime one).')
    return out


def board_step(paths):
    out = {'id': 'board', 'title': 'Measure the board'}
    path = latest(paths.records, 'chess-board-latest.txt')
    newest = max(paths.records.glob('chess-board-*.yaml'), default=None,
                 key=lambda p: p.name)
    rejected = None
    if newest is not None and newest != path:
        record = read_yaml(newest) or {}
        if record.get('not_used'):
            rejected = {'file': newest.name, 'when': when(newest.name), 'why': record['not_used'],
                        'shots': shots(paths, record.get('shots', [])),
                        'left_out': shots(paths, record.get('shots_a_square_off', []))}
    out['rejected'] = rejected
    if path is None:
        out.update(state='todo', record=None,
                   summary='Not measured yet. Take every piece off the board; the arm must be limp '
                           '(press Rest first if it holds itself up).')
        if rejected:
            out.update(state='fail', summary='The last measurement was not used: ' + '; '.join(rejected['why']))
        return out
    record = read_yaml(path) or {}
    fit = record.get('fit') or {}
    colours = fit.get('colours') or {}
    centre = (record.get('board') or {}).get('centre_mm') or [0, 0, 0]
    out['record'] = {
        'file': path.name, 'path': paths.plain(path), 'when': when(path.name),
        'white_sits': record.get('white_sits'), 'camera': record.get('camera'),
        'white_by': record.get('white_by'), 'camera_by': record.get('camera_by'),
        'known_to_mm': record.get('mean_known_to_mm'), 'tilt_deg': record.get('tilt_deg'),
        'apart_mm': fit.get('apart_mm'), 'a1_dark': colours.get('a1_dark'),
        'centre_mm': [round(float(v)) for v in centre[:2]],
        'shots': shots(paths, record.get('shots', [])),
        'left_out': shots(paths, record.get('shots_a_square_off', [])),
    }
    summary = (f'Measured {out["record"]["when"]}: white on the {record.get("white_sits")} side, '
               f'{len(out["record"]["shots"])} shots used')
    if out['record']['left_out']:
        summary += f', {len(out["record"]["left_out"])} left out (their grid came out a square off)'
    summary += f'; known to about {record.get("mean_known_to_mm")} mm.'
    state = 'done'
    if colours.get('a1_dark') is False:
        state, summary = 'fail', summary + ' a1 came out light: white is not on the side given, or the ' \
                                           'board is turned a quarter. Measure again.'
    if rejected and stamp_time(rejected['file']) and stamp_time(path.name) \
            and stamp_time(rejected['file']) > stamp_time(path.name):
        state = 'warn'
        summary += ' The last try was not used: ' + '; '.join(rejected['why'])
    out.update(state=state, summary=summary)
    return out


def shots(paths, listed):
    return [{'image': s.get('image'), 'url': paths.url(s.get('image'))} for s in listed or []]


def reach_step(paths, board_path=None):
    out = {'id': 'reach', 'title': 'Reach map'}
    board_path = board_path or latest(paths.records, 'chess-board-latest.txt')
    path = latest(paths.records, 'chess-reach-latest.txt')
    if path is None:
        out.update(state='todo', record=None, refused=[],
                   summary='No reach map yet: it works out which squares the arm can grip on '
                           '(a few minutes, nothing moves).')
        return out
    record = read_yaml(path) or {}
    refused = record.get('refused') or []
    tilt = {}
    for name, r in (record.get('squares') or {}).items():
        r = r or {}
        if any('refused' in (r.get(k) or {}) for k in ('low', 'high')):
            tilt[name] = 'x'
            continue
        only = [k for k, v in r.items() if k not in ('low', 'high') and 'refused' in (v or {})]
        # The mover refuses any piece on such a square: shown with the piece that is the reason.
        tilt[name] = ' '.join(k[0].upper() if k != 'knight' else 'N' for k in only) if only \
            else (r.get('high') or {}).get('tilt_deg')
    out['record'] = {'file': path.name, 'when': when(path.name), 'board': record.get('board'),
                     'capture_spot_mm': record.get('capture_spot_mm'), 'tilt': tilt}
    out['refused'] = refused
    words = (f'{len(refused)} square{"s" if len(refused) != 1 else ""} out of reach: {", ".join(refused)}.'
             if refused else 'Every square is in reach.')
    if not record.get('capture_spot_mm'):
        words += ' No spot off the board for captured pieces is in reach: captures will be refused.'
    if board_path is None:
        out.update(state='warn', summary=words + ' Measure the board first: this map is for an older one.')
    elif record.get('board') != paths.plain(board_path):
        out.update(state='fail', summary=f'This map is for another board measurement ({record.get("board")}), '
                                         'not the one in use: run the reach map again.')
    else:
        pieces_changed = paths.pieces.exists() and stamp_time(path.name) and \
            changed_at(paths.pieces) > stamp_time(path.name)
        if pieces_changed:
            out.update(state='warn', summary=words + ' The piece sizes changed since: run the reach map again.')
        else:
            out.update(state='done', summary=words)
    return out


PIECE_KEYS = ('height_mm', 'base_mm', 'base_height_mm', 'body_mm', 'grip_height_mm', 'grip_width_mm')


def pieces_step(paths):
    out = {'id': 'pieces', 'title': 'Piece sizes', 'file': paths.plain(paths.pieces)}
    if not paths.pieces.exists():
        out.update(state='todo', text='', table=[], summary='No piece sizes yet.')
        return out
    text = paths.pieces.read_text()
    out['text'] = text
    try:
        record = cb.load_pieces(paths.pieces)
    except (ValueError, FileNotFoundError, yaml.YAMLError) as exc:
        out.update(state='fail', table=[], summary=f'The pieces file does not load: {exc}')
        return out
    out['table'] = [dict({'piece': name}, **{k: p.get(k) for k in PIECE_KEYS},
                         close_along=p.get('close_along'))
                    for name, p in record['pieces'].items()]
    out['board_thickness_mm'] = record.get('board_thickness_mm')
    out.update(state='done', summary=f'{len(out["table"])} piece types measured '
                                     f'({record.get("provenance", "?")}); board {record.get("board_thickness_mm")} mm thick.')
    return out


def check_pieces_text(text):
    """None if `text` is a pieces file chess_mover will load, else why not, in words."""
    try:
        yaml.safe_load(text)
    except yaml.YAMLError as exc:
        mark = getattr(exc, 'problem_mark', None)
        where = f' (line {mark.line + 1})' if mark else ''
        return f'It is not valid YAML{where}: {getattr(exc, "problem", exc)}'
    with tempfile.TemporaryDirectory() as tmp:
        path = pathlib.Path(tmp) / 'chess-pieces.yaml'
        path.write_text(text)
        try:
            cb.load_pieces(path)
        except (ValueError, FileNotFoundError, TypeError, AttributeError) as exc:
            return str(exc).replace('chess-pieces.yaml: ', '').replace('chess-pieces.yaml ', 'The file ')
    return None


def place_step(game_state, refused):
    board = game_state['board']
    refused = set(refused or [])
    arm_side = game_state['arm_side']
    mine = {sq: p for sq, p in board.items() if (p.isupper()) == (arm_side == 'w')}
    stuck = sorted(sq for sq in mine if sq in refused)
    warn = []
    if stuck:
        warn.append(f'The arm\'s pieces on {", ".join(stuck)} are out of its reach: it cannot move them.')
    knights = [sq for sq, p in mine.items() if p.lower() == 'n' and sq in ('b1', 'g1', 'b8', 'g8')]
    if knights:
        warn.append('Knights on their starting squares cannot be gripped yet: their neighbours leave the '
                    'fingers no room (narrower fingertips are needed).')
    out = {'id': 'place', 'title': 'Place the pieces', 'fen': game_state['fen'], 'warnings': warn,
           'summary': f'Set up the pieces as shown: {len(board)} pieces. White sits on the '
                      f'{game_state.get("white_sits") or "?"} side, seen from the arm.'}
    out['state'] = 'warn' if warn else 'done'
    return out


def look_step(paths, board_path=None):
    out = {'id': 'look', 'title': 'First look'}
    board_path = board_path or latest(paths.records, 'chess-board-latest.txt')
    seen = read_yaml(paths.seen) if paths.seen.exists() else None
    last = None
    for folder in sorted(paths.out.glob('look-first-*'), reverse=True):
        record = read_yaml(folder / 'look.yaml')
        if record:
            last = dict(record, file=paths.plain(folder / 'look.yaml'), url=paths.url(record.get('picture')),
                        when=when(folder.name))
            break
    out['last'] = last
    if board_path is None:
        out.update(state='todo', summary='Measure the board first.')
        return out
    if seen and seen.get('measured') == pathlib.Path(board_path).name:
        ref = (seen.get('reference') or {}).get('at', '?')
        lst = (seen.get('last') or {}).get('at', '?')
        out['seen'] = {'reference_at': ref, 'last_at': lst, 'how': (seen.get('last') or {}).get('how')}
        out.update(state='done', summary=f'The arm has looked at this board: first {ref.replace("T", " ")}, '
                                         f'last {lst.replace("T", " ")}. Every move looks again first.')
    else:
        out.update(state='todo', summary='The arm has not looked at this board yet. With the pieces set up, '
                                         'it comes up over the board, finds it, and waits there. '
                                         'That look is what later moves are compared with.')
    if last and last.get('outcome') not in (None, 'done'):
        out.update(state='fail' if out['state'] != 'done' else 'warn',
                   summary=out['summary'] + ' The last look did not finish: ' + plain_outcome(last['outcome']))
    return out


# ------------------------------------------------------------------ what went wrong

#: (a pattern in what the mover wrote, what to say). The first that matches is said.
PLAIN = (
    (r'Give the serial port: found none', 'The servo board is not found: is the arm\'s USB cable plugged into '
                                           'this Mac, and its power on?'),
    (r'Give the serial port: found \[', 'More than one serial device is plugged in, and the app cannot tell '
                                         'which is the arm: unplug the others.'),
    (r'torque is on for', 'The arm is holding itself up (its motors are on). Measuring needs it limp: press '
                          'Rest, hold the arm, and let it down into your hand first.'),
    (r'macOS may be asking for camera permission', 'macOS is asking whether the Terminal may use the camera: '
                                                    'click Allow.'),
    (r'camera (\S+) did not open', 'Camera {0} did not open. On a Mac, the Terminal window running the app needs '
                                   'camera permission (System Settings, Privacy & Security, Camera). Or it is '
                                   'another number: try the camera check again.'),
    (r'camera (\S+) gives (\d+ x \d+), not (\d+ x \d+)', 'Camera {0} gives a {1} picture, not the {2} the wrist '
                                                        'camera\'s lens was measured at: probably the wrong camera '
                                                        '(the FaceTime one?). Pick the other number.'),
    (r'camera (\S+) opened but gave no picture', 'Camera {0} opened but gave no picture: unplug the wrist '
                                                 'camera and plug it in again.'),
    (r'the camera stopped giving pictures|the wrist camera gave no picture',
     'The camera stopped giving pictures: is its cable in?'),
    (r'no shot taken', 'No shot was taken: the camera never saw all 49 inner corners while the arm was still. '
                       'Hold it higher, so the whole board is in view, and still for a second each time.'),
    (r'NOT to be used: (.*?)\. (That is not|Hold the arm)', 'The measurement was not used: {0}. Check the camera '
                                                            'number, hold the arm still a moment longer for each '
                                                            'shot, and measure again.'),
    (r'a1 comes out LIGHT', 'a1 came out light: white is not on the side you picked, or the board is turned a '
                            'quarter. From white\'s side the corner square on the right is light. Check, then '
                            'measure again.'),
    (r'no board yet', 'The board has not been measured yet: do the "Measure the board" step first.'),
    (r'is not a believable board', 'The board measurement in use does not hold up: measure the board again.'),
    (r'no reach map yet', 'There is no reach map yet: do the "Reach map" step first.'),
    (r'the reach map is for', 'The reach map is for an older board measurement: run the reach map again.'),
    (r'no piece sizes yet|has no sizes for|needs \w+, a size in mm', 'The piece sizes are missing or '
                                                                     'incomplete: fix the "Piece sizes" step.'),
    (r'(\w\d) failed the reach check', '{0} is out of the arm\'s reach where the board stands now.'),
    (r'the board was not found from the look', 'From its look pose, the camera could not find the board: was it '
                                               'moved far, or is something covering it? The picture is below.'),
    (r'the look\'s pictures put the board', 'The arm was not still during the look: the two pictures disagree. '
                                            'Try again.'),
    (r'missed the (\w+) on (\w\d).*does not see it standing', 'The jaw missed the {0} on {1}, and the camera does not '
                                                             'see it standing there any more. If it fell over, stand '
                                                             'it up in the middle of {1}.'),
    (r'missed the (\w+) on (\w\d).*\((\d+) tries\)', 'The arm went down {2} times at the {0} on {1} and could not get '
                                                     'hold of it. Put it in the middle of {1}.'),
    (r'missed the (\w+) on (\w\d)', 'The jaw closed on nothing: it was not round the {0} on {1}. Put it in the middle '
                                    'of {1}.'),
    (r'cannot bring the jaws down round the (\w+) on (\w\d): they would come down on a piece beside it',
     'Going down round the {0} on {1}, the jaws would come down on a piece beside it. Put them in the middle of their '
     'squares.'),
    (r'cannot bring the jaws down round the (\w+) on (\w\d): it stands (\d+) mm', 'The {0} on {1} stands {2} mm from '
                                                                               'where the jaws can go down round it. '
                                                                               'Put it in the middle of {1}.'),
    (r'lost the (\w+) on the way from (\w\d) (to \w\d|off the board):', 'The {0} from {1} fell out of the jaw on its '
                                                                       'way {2}. Stand it back up on {1}.'),
    (r'cannot pick the (\w+) on (\w\d)', 'The jaws have no way down round the {0} on {1}: the pieces beside it are too '
                                         'near, or the arm cannot reach round them.'),
    (r'cannot put the (\w+) down on (\w\d)', 'The jaws have no room to put the {0} down on {1}: the pieces beside it '
                                             'are too near, or the arm cannot reach round them.'),
    (r'something is in the jaw', 'Something is in the jaw. Press Rest, hold the arm and a hand under the jaw, and let '
                                 'it go; then fold the arm beside the board and try again.'),
    (r'straight up, off the board', 'The arm cannot go up from where it stopped without touching a piece. Press Rest, '
                                    'hold it, let it go, and fold it beside the board; then try again.'),
    (r'out of the rest: the jaw would pass low|turning aside: ', 'The arm lies limp over the board, and coming up it '
                                                                 'would sweep the pieces. Fold it beside the board '
                                                                 'with a hand, its jaw low by the table, then try '
                                                                 'again.'),
    (r'the arm moved since it was planned', 'The arm was moved by hand after the plan was made: let it settle, '
                                            'then try again.'),
    # so101_bus: a joint left behind its goal (no servo error): the arm holds where it stopped.
    (r'(\w+) fell (\d+) deg behind its goal', 'The {0} joint fell {1} deg behind where it was sent: something '
                                              'blocked it, or the move asked too much of it. The arm holds where it '
                                              'stopped. Do not switch its power off while it holds itself up.'),
    # so101_bus: a joint ended a move short of its goal (no servo error): the arm holds there too.
    (r'(\w+) stopped (\d+) deg short', 'The {0} joint stopped {1} deg short of where it was sent: something '
                                         'blocked it, or the move asked too much of it. The arm holds where it '
                                         'stopped. Do not switch its power off while it holds itself up.'),
    (r'servo error flags|overload|0x20', 'A servo reports an error (often an overload). Let the arm down into your '
                                         'hand first (Rest), then power it off and on, and try again.'),
    (r'stopped by the person at the arm', 'Stopped: you pressed Stop or answered no. The arm held where it was.'),
    (r'no spot off the board', 'There is no spot beside the board the arm can put a captured piece on.'),
    (r'comes (-?\d+) mm from (.+?)(?:\.|$)', 'No safe way was found: the gripper would come {0} mm from {1}.'),
    (r'no solution found', 'The arm cannot reach that grip: out of reach, or past a joint\'s limit.'),
    (r'no piece on (\w\d)', 'The app and the board disagree: there is no piece on {0} in the position sent.'),
    (r'Traceback \(most recent call last\)', 'The program stopped with an error: its last lines are below.'),
)


def plain(text):
    """The first plain-words reading of something the mover said, or None."""
    for pattern, words in PLAIN:
        m = re.search(pattern, text or '')
        if m:
            return words.format(*m.groups())
    return None


def plain_outcome(outcome):
    if outcome in (None, 'done'):
        return 'done'
    return plain(outcome) or outcome.removeprefix('stopped: ')


#: What the mover says once it has switched the motors on: stopped after that, the arm holds.
HOLDS = re.compile(r'torque on, holding|Left holding, torque ON|still holding')


def without_ctrl_c(lines):
    """
    The output less every traceback that ends in KeyboardInterrupt: what Stop (Ctrl-C) leaves in
    a run that does not catch it, such as the reach map. It says where the run was, not what went
    wrong. A traceback of anything else stays, whether it came before the Stop or after.
    """
    kept, start = [], None
    for line in lines:
        kept.append(line)
        if line.startswith('Traceback (most recent call last)'):
            start = len(kept) - 1
        elif start is not None and line.strip() and not line[0].isspace():      # its last line: the error
            if line.startswith('KeyboardInterrupt'):
                del kept[start:]
            start = None
    return kept


def explain(lines, returncode=0, stopped=False):
    """
    What a run's output says went wrong, in words, or None when it ended well. The last
    failure in it wins (the mover repeats an error as it stops). That you stopped it
    ('Stopped: ...') is said only when nothing had failed.
    """
    lines = lines or []
    kept = without_ctrl_c(lines)
    text = '\n'.join(kept)
    if returncode == 0 and 'STOPPED' not in text and 'Traceback' not in text:
        return None
    found = None
    by_you = stopped or len(kept) < len(lines)
    for line in kept:
        fault = re.match(r'\s*STOPPED: (.+)', line)
        found = plain(line) or (fault and fault.group(1)) or found
        by_you = by_you or line.strip() == 'stopped'            # the mover's word for Ctrl-C or a no
    if found is None and by_you:
        found = 'Stopped: you pressed Stop' + ('.' if stopped else ' or answered no.')
        if HOLDS.search(text):
            found += ' The arm held where it was.'
    if found is None:
        tail = [ln.strip() for ln in kept if ln.strip()][-1:]
        found = 'It did not finish' + (f': {tail[0]}' if tail else '.')
    return found
