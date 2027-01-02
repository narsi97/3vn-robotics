#!/usr/bin/env python3
# Copyright 2026 3VN Systems
# SPDX-License-Identifier: Apache-2.0
"""
The chess player app: a page on this Mac that sets up, plays and measures
the SO-101's chess, by running chess_mover (skills/chess/chess_mover.py) as the
Terminal would, its questions turned into buttons.

    make chess-app                  opens the page (the server runs in Terminal, for the camera)
    make chess-app FAKE=1           the same page on the fakes: no arm, no camera
    make chess-app LAB=1            the same page, the arm drawn in the 3D lab makes the moves

    .venv-host/bin/python -I skills/chess/app/server.py [--port 8754] [--fake WORLD] [--lab WORLD]

Each way the page says which arm it is connected to, and changes it (Arms).

Setup, Play and Records: see setup_flow.py, game.py and records.py. Only
this computer can reach it (127.0.0.1), and a page from anywhere else
cannot press its buttons.
"""

import argparse
import collections
import datetime
import fcntl
import http.server
import json
import os
import pathlib
import re
import signal
import socketserver
import sys
import threading
import time
import urllib.parse
import webbrowser

import yaml

HERE = pathlib.Path(__file__).resolve().parent
CHESS = HERE.parent          # skills/chess: the mover
ROOT = HERE.parents[2]
sys.path[:0] = [str(HERE), str(CHESS), str(ROOT / 'arm'), str(ROOT / 'vision')]
import camera as cam  # noqa: E402
import chess_board as cb  # noqa: E402
import engine  # noqa: E402
import game as chess  # noqa: E402
import jobs  # noqa: E402
import lab_board  # noqa: E402
import records  # noqa: E402
import reset_flow  # noqa: E402
import setup_flow as sf  # noqa: E402

STATIC = HERE / 'static'
#: The course site as `make site` leaves it: its Lab page draws this board (lab/board.js), at /lab.
SITE = ROOT / 'site'
LAB_PAGE = '/course/robotics-software-engineering/lab.html'
#: The lab's part in this app, as the checkout has it and as the built site does.
LAB_BOARD_JS = 'lab/board.js', 'robotics-software-engineering/lab/board.js'
#: As the site's own server sends (docker/nginx/headers.conf), but no serial port and no camera: the
#: mover has the real arm and the wrist camera, and the lab's own panels for them must not take them too.
SITE_HEADERS = {
    'Content-Security-Policy': "default-src 'self'; script-src 'self'; style-src 'self' 'unsafe-inline'; "
                               "img-src 'self' data: blob:; connect-src 'self'; font-src 'self'; object-src 'none'; "
                               "base-uri 'self'; form-action 'self'; frame-ancestors 'none'",
    'Permissions-Policy': 'serial=(), camera=(), microphone=(), usb=(), bluetooth=()',
}
DEFAULT_PORT = 8754
#: What the page sends by both of the app's names, so that nothing can hold it up (app.js, stop).
SENT_TWICE = '/api/stop', '/api/rest'
HEADER = 'X-Chess-App'
#: Which arm the page showed when its button was pressed: 'fake', 'lab' or 'real' (Handler._same_arm).
ARM_HEADER = 'X-Chess-Arm'
#: The pretend datasets/ folder, unless --fake names another, and the lab's, unless --lab does.
DEMO = ROOT / 'datasets/chess-app-demo'
LAB = ROOT / 'datasets/chess-app-lab'
#: Held by the one chess app connected to the real arm, whichever checkout it runs from.
REAL_LOCK = pathlib.Path(f'/tmp/3vn-chess-app-real-arm-{os.getuid()}.lock')
#: The arm holds itself up with its motors on.
HOLDING = ('held upright', 'waiting over the board', 'holding')

DEFAULTS = {
    'camera': None,             # the wrist camera's number; None: the board record's, else 0
    'white_sits': None,         # for measuring the board; None: the board record's, else far
    'shots': 5,
    'arm_side': 'b',            # the arm plays black: its pieces on the near side
    'opponent': 'stockfish',    # stockfish (random if not installed) | random | lichess (later)
    'level': 3,
    'kinds': ['p', 'k'],        # the pieces in the game: what the arm handles today
    'step': True,               # the mover asks before each phase of a move
    'correct': False,           # down at each square it asks, and you may move the arm a few mm
    'look': True,               # it looks for the board before each move
    'measure': True,            # on its way back from each piece it put down, a picture to click where it landed
    'wait': 'board',            # between moves the arm waits over the board | upright, clear of it
    'plan_only': False,         # plan and check the arm's moves, move nothing
    'times': 2,                 # the lab's arm moves so many times as fast as the real one
}


#: What the mover says when it leaves the arm holding itself over the board, or upright, and when it
#: could not make the move asked for and makes one of the others given (--instead).
WAITS_OVER = 'The arm waits over the board, holding itself'
WAITS_UPRIGHT = 'The arm holds itself at the upright rest'
INSTEAD = re.compile(r'^\s*INSTEAD of (\w+): (\w+)$')

#: A picture it took of a piece it put down, for you to click its middle in (chess_mover.Landings, landings.py); so
#: many of a game wait on the play page, the newest: the others are under Records.
PICTURE = re.compile(r'\s*the picture to measure where the \w+ landed on [a-h][1-8]: (.+-click\.png)$')
PICTURES_KEPT = 8

#: Where a captured piece goes, as the page and the trials say it.
OFF = 'off the board'
#: The picture of a look that did not find the board, as the mover's outcome names it.
UNSEEN = re.compile(r'the board was not found from the look.*\(the picture: ([^)]+)\)', re.S)

NOT_MEASURED = 'The board has not been measured yet: do "Measure the board" first.'


def now():
    return datetime.datetime.now().isoformat(timespec='seconds')


class App:
    """Everything the page sees and does; the HTTP handler only passes requests in."""

    auto_wait = jobs.AUTO_WAIT      # s the page says that the arm is about to move, before Auto lets it
    spots_sure = False              # a reset's pieces beside the board: you say which stand there

    def __init__(self, paths, python=sys.executable, fake_world=None, pace=0.0, opener=None,
                 stockfish=None, seed=None):
        self.paths = paths
        self.python = python
        self.fake_world = pathlib.Path(fake_world).resolve() if fake_world else None
        self.pace = pace
        self.stockfish = stockfish
        self.seed = seed
        self.runner = jobs.Runner()
        self.retired = False                       # another arm was chosen: nothing starts on this one
        self.runner.before_start += [self._not_retired, self._camera_off]
        self.auto = jobs.Auto(self.runner, self.answer, self.auto_wait)    # off as the app starts: not kept
        self.lock = threading.RLock()
        self.presses = collections.deque(maxlen=100)       # the presses of Stop and Rest taken (_first_of)
        self.pressing = threading.Lock()                   # its own: Stop waits for nothing that `lock` is held for
        self.paths.out.mkdir(parents=True, exist_ok=True)
        self.state_path = self.paths.out / 'app-state.json'
        saved = {}
        if self.state_path.exists():
            try:
                saved = json.loads(self.state_path.read_text())
            except ValueError:
                saved = {}
        self.settings = dict(DEFAULTS, **saved.get('settings', {}))
        self.arm = saved.get('arm', {'state': 'unknown', 'since': None, 'by': None})
        self.camera_check = saved.get('camera_check')
        self.last = saved.get('last')              # the last run's outcome, as the page says it
        self.pending = saved.get('pending')        # the arm's next move, chosen
        self.landings = saved.get('landings') or []    # pictures of pieces it put down, not clicked yet, newest first
        self.taken = set(self.landings)            # every picture ever in there
        self.asks = {}                             # what the page needs to ask for the click in each
        self.held = saved.get('held')              # a piece a stopped move left in the arm's jaw
        if 'held' not in saved:                    # a state saved before the app kept it
            self.held = self._held_from_trials()
        try:
            self.game = chess.Game.from_record(saved['game']) if saved.get('game') else self.new_game_obj()
        except (ValueError, KeyError):
            self.game = self.new_game_obj()
        self._made_from_trials()
        self.reset = reset_flow.ResetFlow(self, saved.get('reset'))
        self.reset.pick_up()
        self.preview = cam.Preview(opener or self._default_opener())
        self.opponent, self.opponent_note = self._make_opponent()
        self._names = None

    # -- the pretend world or the real one
    @property
    def fake(self):
        return self.fake_world is not None

    @property
    def mode(self):
        return 'fake' if self.fake else 'real'

    @property
    def mode_words(self):
        return 'pretend arm' if self.fake else 'real arm'

    def _default_opener(self):
        if self.fake:
            return cam.FakeOpener(self.world_board())
        return cam.real_opener

    def world_board(self):
        import chess_mover as cm  # noqa: PLC0415
        state = yaml.safe_load((self.fake_world / 'world.yaml').read_text())
        return cm.board_at(state['board_at'])

    #: The programs a run may be, and how fake_mover.py calls each.
    PROGRAMS = {'chess_mover': (CHESS / 'chess_mover.py', []), 'first_look': (HERE / 'first_look.py', ['first-look']),
                'board_reset': (CHESS / 'board_reset.py', ['reset'])}

    def mover_argv(self, args, program='chess_mover'):
        script, called = self.PROGRAMS[program]
        if self.fake:
            return [self.python, '-I', str(HERE / 'fake_mover.py'), '--world', str(self.fake_world),
                    '--pace', str(self.pace), '--', *called, *args]
        return [self.python, '-I', str(script), *args]

    def ports(self):
        if self.fake:
            return ['/dev/cu.usbmodemFAKE (pretend)']
        try:
            import servo_ids  # noqa: PLC0415
            return servo_ids.find_ports()
        except Exception:  # noqa: BLE001
            return []

    def camera_names(self):
        if self.fake:
            return ['pretend wrist camera (a board drawn through the real lens)']
        if self._names is None:
            self._names = cam.mac_camera_names()
        return self._names

    # -- saved between runs of the app
    def save(self):
        with self.lock:
            data = {'settings': self.settings, 'arm': self.arm, 'camera_check': self.camera_check,
                    'last': self.last, 'pending': self.pending, 'held': self.held,
                    'landings': self.landings, 'game': self.game.as_record(),
                    'reset': self.reset.state if hasattr(self, 'reset') else None}
            tmp = self.state_path.with_suffix('.tmp')
            tmp.write_text(json.dumps(data, indent=1))
            tmp.replace(self.state_path)

    def set_settings(self, changes):
        allowed = {'camera', 'white_sits', 'shots', 'arm_side', 'opponent', 'level', 'kinds', 'step',
                   'correct', 'look', 'measure', 'wait', 'plan_only', 'times'}
        bad = set(changes) - allowed
        if bad:
            raise ValueError(f'unknown settings: {", ".join(sorted(bad))}')
        if 'kinds' in changes:
            kinds = [k for k in changes['kinds'] if k in chess.NAMES]
            changes['kinds'] = sorted(set(kinds) | {'k'}, key='pnbrqk'.index)
        if 'white_sits' in changes and changes['white_sits'] not in (None, 'near', 'far', 'left', 'right'):
            raise ValueError('white sits near, far, left or right of the arm')
        if 'wait' in changes and changes['wait'] not in ('board', 'upright'):
            raise ValueError('the arm waits over the board or upright')
        if 'arm_side' in changes and changes['arm_side'] not in ('w', 'b'):
            raise ValueError('the arm plays w or b')
        if 'times' in changes and changes['times'] not in (1, 2, 4):
            raise ValueError('the lab\'s arm moves 1, 2 or 4 times as fast as the real one')
        if 'camera' in changes and changes['camera'] is not None:
            changes['camera'] = str(changes['camera']).strip()
            if not changes['camera'].isdigit():
                raise ValueError('a camera number is 0, 1, 2 ...')
        if 'shots' in changes:
            changes['shots'] = max(1, min(12, int(changes['shots'])))
        if 'level' in changes:
            changes['level'] = max(0, min(20, int(changes['level'])))
        with self.lock:
            self.settings.update(changes)
            if {'opponent', 'level'} & set(changes):
                self.opponent.close()
                self.opponent, self.opponent_note = self._make_opponent()
            self.save()

    def _make_opponent(self):
        return engine.make_opponent(self.settings['opponent'], self.settings['level'], self.seed, self.stockfish)

    # -- what the records say
    def board_path(self):
        return sf.latest(self.paths.records, 'chess-board-latest.txt')

    def board_record(self):
        path = self.board_path()
        return sf.read_yaml(path) if path else None

    def reach(self):
        return sf.reach_step(self.paths, self.board_path())

    def needs(self, reach=None):
        """
        The setup step play waits for, and why in words, or None: the board measured, and a reach map
        made for it. Without them the mover refuses every move, so the page asks before your first one.
        """
        if self.board_path() is None:
            return {'step': 'board', 'words': NOT_MEASURED}
        state = (reach or self.reach())['state']
        if state == 'todo':
            return {'step': 'reach', 'words': 'There is no reach map yet, so the arm does not know which squares it '
                                              'can reach. Working it out takes a few minutes, and nothing moves.'}
        if state == 'fail':
            return {'step': 'reach', 'words': 'The board was measured again since the reach map was made. Working it '
                                              'out again takes a few minutes, and nothing moves.'}
        return None

    def refused(self):
        """The squares out of the arm's reach; none while no map says so for the board in use."""
        reach = self.reach()
        return [] if self.needs(reach) else reach['refused']

    def white_sits(self):
        return self.settings.get('white_sits') or (self.board_record() or {}).get('white_sits') or 'far'

    def camera_number(self):
        if self.settings.get('camera') is not None:
            return str(self.settings['camera'])
        return str((self.board_record() or {}).get('camera', '0'))

    # -- leaving this arm for another
    def _not_retired(self, job):
        if self.retired:
            raise RuntimeError('The page was connected to another arm meanwhile: nothing was started.')

    def retire(self):
        """Nothing starts here from now on. Refused while a run is going."""
        with self.runner.lock:                     # as Runner.start takes it: no run slips in between
            if self.runner.busy():
                raise RuntimeError(f'{self.runner.job.title} is still running: wait for it, or press Stop, '
                                   'before you connect to another arm.')
            self.retired = True

    def leaving(self):
        """What to know before leaving the real arm for another, or None."""
        if self.fake or not (self.held or self.arm.get('state') in HOLDING):
            return None
        piece = f', the {self.held["piece"]} in its jaw' if self.held else ''
        return (f'The real arm was last left holding itself up{piece}. It stays so, and Rest will not let it '
                'down while the page is on another arm. Press Rest first, unless its power is off.')

    # -- the camera check
    def _camera_off(self, job):
        self.preview.close()

    def camera_open(self, number):
        if self.runner.busy():
            return {'ok': False, 'error': f'The camera is in use by {self.runner.job.title}: wait for it to end.'}
        ok, said = self.preview.open(number)
        check = {'number': str(number), 'ok': ok, 'at': now()}
        if ok:
            check['size'] = said
        else:
            check['error'] = sf.plain(said) or said
            check['detail'] = said
        with self.lock:
            self.camera_check = check
            if ok:
                self.settings['camera'] = str(number)
            self.save()
        return check

    # -- runs of the mover
    def start(self, name, args, title, program='chess_mover', meta=None, on_end=None):
        job = jobs.Job(name, self.mover_argv(args, program), cwd=str(ROOT), log_path=str(self.paths.log),
                       title=title, meta=meta)
        job.on_end.append(self._ended)
        if on_end:
            job.on_end.append(on_end)
        self.runner.start(job)
        with self.lock:
            self.last = None
            self.save()
        return job

    def _ended(self, job):
        out = job.output()
        text = '\n'.join(out)
        problem = sf.explain(out, job.returncode, job.stopped)
        arm = None
        for line in out:
            if 'torque on, holding' in line or 'Left holding, torque ON' in line or 'still holding' in line:
                arm = 'holding'
            elif line.strip() == 'torque off' or 'limp: fold it down by hand' in line:
                arm = 'limp'
        if job.name in ('move', 'first_look', 'reset') and job.returncode == 0 and 'planned only' not in text:
            arm = 'held upright'
        if any(WAITS_OVER in line for line in out):
            arm = 'waiting over the board'
        elif any(WAITS_UPRIGHT in line for line in out):
            arm = 'held upright'
        if job.name == 'board' and arm is None and 'torque is on' not in text:
            arm = 'limp'
        with self.lock:
            if arm:
                self.arm = {'state': arm, 'since': now(), 'by': job.title}
            if arm == 'limp':
                self.auto.switch(False)            # let down: it does not come up again unasked
                if self.held:
                    self._let_go(self.held)
            self.last = {'name': job.name, 'title': job.title, 'ok': problem is None, 'problem': problem,
                         'stopped': (problem or '').startswith('Stopped:'),     # by you: no fault to show
                         'returncode': job.returncode, 'at': now(), 'meta': job.meta}
            self.save()

    def run(self, kind, body=None):
        body = body or {}
        pieces = ['--pieces', str(self.paths.pieces)]
        if kind == 'board':
            # White's side: as you say, else the mover finds it from the pieces set up after the
            # empty board's shots (the lighter army is white); they are the game's, so say which.
            white = body.get('white') or None
            if white not in (None, 'near', 'far', 'left', 'right'):
                raise ValueError('white sits near, far, left or right of the arm, or leave it to the pieces')
            self.set_settings({'white_sits': white})
            args = ['board', *(['--white', white] if white else []), '--camera', self.camera_number(),
                    '--shots', str(self.settings['shots']), '--fen', self.game_start_placement(), *pieces]
            return self.start('board', args, 'Measuring the board')
        if kind == 'reach':
            return self.start('reach', ['reach', *pieces], 'Working out the reach map', on_end=self._reach_ended)
        if kind == 'first_look':
            self.reset.refuse('/api/game/first-look')
            self._need_board()
            args = [*pieces, '--fen', self.game.position.placement(), *self._camera_arg(),
                    '--wait', self.settings['wait']]
            return self.start('first_look', args, 'The arm\'s first look', program='first_look')
        if kind == 'rest':
            return self.start('rest', ['rest'], 'Letting the arm down')
        if kind == 'landing':
            return self.measure_landing(body.get('square'))
        raise ValueError(f'no such step: {kind}')

    def _camera_arg(self):
        chosen = self.settings.get('camera')
        board_camera = str((self.board_record() or {}).get('camera', ''))
        return ['--camera', str(chosen)] if chosen is not None and str(chosen) != board_camera else []

    def _need_board(self):
        if self.board_path() is None:
            raise ValueError(NOT_MEASURED)

    def _need_setup(self):
        needs = self.needs()
        if needs:
            raise ValueError(needs['words'])

    def _reach_ended(self, job):
        """A new map: the arm's next move, if the app chose it and it is out of reach now, is chosen again."""
        with self.lock:
            if job.returncode == 0 and self.arm_turn() and not self.held:
                pending = self.pending or {}
                if not pending.get('uci') or (pending.get('how') != 'chosen by you'
                                              and pending['uci'] in self.arm_moves()[1]):
                    self.choose_arm_move()
                    self.save()

    def _first_of(self, press):
        """
        A press of Stop, or of Rest during a run, is sent twice, so that nothing can hold it up (app.js, stop).
        True for the first to come: a second Ctrl-C would call off the question that the first one brought.
        """
        if press is None:
            return True
        with self.pressing:
            if press in self.presses:
                return False
            self.presses.append(press)
            return True

    def stop(self, press=None):
        """Stop also switches Auto off: what comes next is asked again."""
        if not self._first_of(press):
            return {'stopped': True}
        stopped = self.runner.stop()
        self.auto.switch(False)
        return {'stopped': stopped}

    def rest(self, press=None):
        """
        Rest: the arm let down. A run going is stopped first; it then asks before letting go, and one that
        ended without asking is followed by the letting down. Pressed again it changes nothing: a second
        Ctrl-C would call off the very question it is pressed for, and leave the arm holding. Auto goes off.
        """
        if not self._first_of(press):
            return {'stopped': True}
        self.auto.switch(False)
        job = self.runner.job
        if not self.runner.busy():
            self.run('rest')
            return {'started': 'rest'}
        if job.name == 'rest':
            return {'started': 'rest'}
        if self._rest_next not in job.on_end:
            job.on_end.append(self._rest_next)
        if not job.stopped or job.stop_late():
            job.stop()
        return {'stopped': True}

    def _rest_next(self, job):
        """After a run stopped for Rest: let the arm down, if it holds itself and was not asked about yet."""
        asked = any('release torque' in line for line in job.output())
        if not asked and self.arm.get('state') in HOLDING:
            self.run('rest')

    def answer(self, text, question_id=None):
        self.runner.answer(text, question_id)
        return {'ok': True}

    # -- the pieces file
    def save_pieces(self, text):
        problem = sf.check_pieces_text(text)
        if problem:
            raise ValueError(problem)
        if self.runner.busy():
            raise ValueError('A run is going: change the piece sizes when it has ended.')
        self.paths.pieces.write_text(text if text.endswith('\n') else text + '\n')
        return sf.pieces_step(self.paths)

    # -- the game
    def new_game_obj(self):
        kinds = self.settings['kinds'] if hasattr(self, 'settings') else DEFAULTS['kinds']
        return chess.Game(chess.start_fen(kinds))

    def new_game(self, body=None):
        body = body or {}
        if self.runner.busy():
            raise ValueError('A run is going: start a new game when it has ended.')
        self._refuse_while_held('a new game would leave it there')
        changes = {k: body[k] for k in ('kinds', 'arm_side') if k in body}
        if changes:
            self.set_settings(changes)
        with self.lock:
            self._keep_game()
            self.game = self.new_game_obj()
            self.pending = None
            self.last = None
            self.landings = []                     # of the game before: in Records
            self.choose_arm_move()
            self.save()
        return self.game_state()

    def _keep_game(self):
        """The game that ends here, written to games/ beside the arm's pictures: the app keeps only the one going on."""
        if self.game.moves:
            folder = self.paths.out / 'games'
            folder.mkdir(parents=True, exist_ok=True)
            status = self.game.status()
            (folder / f'{now().replace(":", "").replace("T", "_")}.json').write_text(json.dumps(
                {'ended': now(), 'status': status, 'final': self.game.position.fen(), 'game': self.game.as_record()},
                indent=1, default=str))

    def game_start_placement(self):
        """The pieces as the game starts, for the board's last shot (white's side from the pieces)."""
        return chess.start_fen(self.settings['kinds']).split()[0]

    def _held_from_trials(self):
        """Once, for a state saved before the app kept `held`: the newest try of the pending move gripped
        its piece, did not put it down, and left the arm holding (its arm state set as that try ended)."""
        move = (self.pending or {}).get('uci')
        if self.arm.get('state') != 'holding' or not move or not self.arm.get('since'):
            return None
        for path in sorted(self.paths.trials.glob('chess-*.yaml'), reverse=True):
            trial = sf.read_yaml(path) or {}
            if trial.get('move') != move or not trial.get('steps'):
                continue
            gripped = held_in_jaw(trial)
            try:
                gap = abs(time.mktime(time.strptime(str(trial.get('ended'))[:19], '%Y-%m-%dT%H:%M:%S'))
                          - time.mktime(time.strptime(self.arm['since'][:19], '%Y-%m-%dT%H:%M:%S')))
            except ValueError:
                return None
            if not gripped or gap > 60:
                return None
            return dict(gripped, move=move, since=trial.get('ended'), trial=self.paths.plain(path),
                        why=sf.plain_outcome(trial.get('outcome')) if trial.get('outcome') else 'it stopped')
        return None

    def _let_go(self, held):
        """The arm went limp with a piece in its jaw: it let go into your hand."""
        self.held = None
        if self.pending and self.pending.get('uci') == held['move']:
            more = [s for s in self.steps() if not s['done'] and s['from'] != held['from']]
            where = 'beside the board' if held['to'] == OFF else f'on {held["to"]}'
            self.pending['note'] = (
                f'The arm let go of the {held["piece"]} from {held["from"]} into your hand. '
                + (f'Put it {where}, press "It is done" beside it, then Try again: the arm goes on with the '
                   f'{more[0]["piece"]} on {more[0]["from"]}. ' if more else
                   f'Put it {where} and press "I made it by hand". ')
                + f'Or put it back on {held["from"]} and press Try again.')

    # -- a move of more than one piece, stopped part way
    def _made_from_trials(self):
        """
        As the app starts: what tries of the pending move did that it has not kept, closed before they ended
        or saved before it kept this at all. The page then says so, in case you put the piece back since.
        """
        pending = self.pending or {}
        if not pending.get('uci'):
            return
        since = pending.get('tried') or f'chess-{str(pending.get("at")).replace("T", "_").replace(":", "")}.yaml'
        made, tried = list(pending.get('done') or []), None
        for path in sorted(p for p in self.paths.trials.glob('chess-*.yaml') if p.name > since):
            trial = sf.read_yaml(path) or {}
            pending['tried'] = path.name
            if (trial.get('move'), trial.get('position_before')) == (pending['uci'], self.game.position.placement()):
                new = [a for a in made_steps(trial) if a not in made]
                made, tried = made + new, trial if new else tried
        if tried is None:
            return
        steps = self.steps()
        last = [s for s in steps if s['from'] in made][-1:]
        if not last:
            return
        s, at = last[0], str(tried.get('started'))[11:16]
        where = OFF if s['to'] == OFF else f'on {s["to"]}'
        if all(s['from'] in made for s in steps):
            pending['note'] = (f'The arm put the {s["piece"]} from {s["from"]} {where} at {at}, before the app was '
                               'closed. If it is still there, press "I made it by hand".')
        else:
            pending['done'] = made
            pending['note'] = (f'The arm put the {s["piece"]} from {s["from"]} {where} at {at}, and stopped after it. '
                               f'If you put it back on {s["from"]} since, press "I put it back".')

    def steps(self):
        """The pieces the arm moves for its pending move, in order: 'done' the ones moved already, by it or by you."""
        pending = self.pending or {}
        if not pending.get('uci'):
            return []
        try:
            moves, _ = cb.steps(cb.parse_fen(self.game.position.fen()), pending['uci'])
        except ValueError:
            return []
        return [{'piece': cb.NAMES[letter.lower()], 'from': a, 'to': OFF if b == cb.CAPTURED else b,
                 'done': a in (pending.get('done') or [])} for a, b, letter in moves]

    def mark_step(self, square, done):
        """You say that the piece from `square` is moved already, or that you put it back there."""
        with self.lock:
            if self.runner.busy():
                raise ValueError('The arm is busy: wait for it.')
            steps = self.steps()
            if not any(s['from'] == square for s in steps):
                raise ValueError(f'The arm\'s move moves no piece from {square}.')
            if done and all(s['done'] or s['from'] == square for s in steps):
                raise ValueError('That is the whole move: press "I made it by hand".')
            self._refuse_while_held('let it go first')
            moved = [s['from'] for s in steps if (done if s['from'] == square else s['done'])]
            self.pending.pop('done', None)
            self.pending.pop('note', None)
            if moved:
                self.pending['done'] = moved
            self.save()
        return self.game_state()

    def _refuse_half_made(self, doing):
        made = [s for s in self.steps() if s['done']]
        if made:
            s = made[0]
            raise ValueError(f'The arm\'s move {self.pending["san"]} is half made: the {s["piece"]} from {s["from"]} '
                             f'is {OFF if s["to"] == OFF else "on " + s["to"]}. {doing} Finish it first (Try again, '
                             f'or by hand), or put the {s["piece"]} back on {s["from"]} and press "I put it back".')

    def _refuse_while_held(self, doing):
        if self.held:
            h = self.held
            raise ValueError(f'The arm still holds the {h["piece"]} from {h["from"]} in its jaw: {doing}. Hold the '
                             f'arm and the {h["piece"]}, press "Let it go", then put the {h["piece"]} where it '
                             'belongs.')

    def held_clear(self):
        """You say the jaw is empty (let go some other way, e.g. from the Terminal)."""
        with self.lock:
            if self.runner.busy():
                raise ValueError('A run is going: wait for it.')
            if self.held:
                self._let_go(self.held)
            self.save()
        return self.game_state()

    def arm_turn(self):
        return self.game.position.turn == self.settings['arm_side'] and self.game.status() is None

    def arm_moves(self):
        """The legal moves the arm can make today, and why each other one is out."""
        pos = self.game.position
        kinds, refused = self.settings['kinds'], self.refused()
        ok, out = [], {}
        for m in pos.legal_moves():
            why = chess.arm_can_make(pos, m, kinds, refused)
            if why:
                out[m] = why
            else:
                ok.append(m)
        return ok, out

    def choose_arm_move(self):
        """The arm's next move from the opponent, kept as pending; None if the arm cannot move."""
        if not self.arm_turn():
            self.pending = None
            return None
        allowed, _ = self.arm_moves()
        if not allowed:
            self.pending = {'uci': None, 'why': 'None of the legal moves is one the arm can make today (its '
                                                'pieces, its reach). Make one for it by hand, then click it.'}
            return self.pending
        move, how = self.opponent.choose(self.game.position.fen(), allowed)
        self.pending = {'uci': move, 'san': self.game.position.san(move), 'how': how, 'at': now()}
        return self.pending

    def human_move(self, move):
        move = (move or '').strip().lower()
        with self.lock:
            if self.runner.busy():
                raise ValueError('The arm is busy: wait for it.')
            status = self.game.status()
            if status:
                raise ValueError(f'The game is over: {status[1]}.')
            pos = self.game.position
            if pos.turn == self.settings['arm_side']:
                raise ValueError('It is the arm\'s move.')
            if move not in pos.legal_moves():
                raise ValueError(f'{move} is not a legal move here.')
            self._need_setup()
            self.game.push(move, 'you')
            self.last = None
            self.choose_arm_move()
            self.save()
        if self.pending and self.pending.get('uci'):
            try:
                self.arm_go()
            except (ValueError, RuntimeError) as exc:
                # Your move stands; the arm's did not start, and the page says why.
                with self.lock:
                    self.last = {'name': 'move', 'title': 'The arm\'s move', 'ok': False,
                                 'problem': sf.plain(str(exc)) or str(exc), 'at': now(), 'meta': {}}
                    self.save()
        return self.game_state()

    def arm_go(self):
        """The arm makes its pending move: chess_mover's move, its questions on the page."""
        with self.lock:
            if not self.arm_turn():
                raise ValueError('It is not the arm\'s move.')
            self._refuse_while_held('a new try would go to pick it up again')
            if not self.pending or not self.pending.get('uci'):
                self.choose_arm_move()
            if not self.pending or not self.pending.get('uci'):
                raise ValueError(self.pending['why'] if self.pending else 'no move for the arm')
            if self.pending.get('cannot'):
                raise ValueError(f'The arm cannot make {self.pending["san"]}: {self.pending["cannot"]}. '
                                 'Make it by hand, or choose another.')
            self._need_setup()
            self.pending.pop('note', None)
            move = self.pending['uci']
            fen = self.game.position.fen()
            moved, instead = self.pending.get('done') or [], []
            if self.pending.get('how') != 'chosen by you' and not moved:
                # Yours is yours, and one half made is finished: no other in its place.
                instead = self.opponent.next_best(fen, self.arm_moves()[0], move)
        args = ['move', move, '--fen', fen, '--pieces', str(self.paths.pieces), *self._move_options()]
        if instead:
            args += ['--instead', ','.join(instead)]
        if moved:
            args += ['--done', ','.join(moved)]
        started = time.time()

        def done(job):
            self._arm_move_ended(job, move, fen, started)
        return self.start('move', args, f'The arm\'s move {self.pending["san"]}',
                          meta={'move': move, 'plan_only': '--plan-only' in args}, on_end=done)

    def _move_options(self):
        """What the settings add to a move's command."""
        s = self.settings
        return [*self._camera_arg(), '--wait', s['wait'], *([] if s['step'] else ['--no-step']),
                *(['--correct'] if s['correct'] else []), *([] if s['look'] else ['--no-look']),
                *([] if s['measure'] else ['--no-measure']), *(['--plan-only'] if s['plan_only'] else [])]

    def _follow_instead(self, job):
        """The mover found no way to make the move chosen and makes another: the page's move is that one."""
        with self.lock:
            for line in job.output():
                m = INSTEAD.match(line)
                if m and self.pending and self.pending.get('uci') == m.group(1):
                    asked, move = m.groups()
                    pos = self.game.position
                    self.pending = {'uci': move, 'san': pos.san(move), 'at': now(),
                                    'how': f'{self.pending["how"]}, instead of {pos.san(asked)}: '
                                           'no room there for the jaws'}
                    job.title = f'The arm\'s move {self.pending["san"]}'

    def _arm_move_ended(self, job, move, fen, started):
        trial = None
        for path in sorted(self.paths.trials.glob('chess-*.yaml'), reverse=True):
            if path.stat().st_mtime >= started - 1:
                record = sf.read_yaml(path) or {}
                if record.get('asked', record.get('move')) == move:
                    trial = (path, record)
                    break
        self._follow_instead(job)
        self._take_pictures(job)
        if trial:
            move = trial[1]['move']                 # one of the others, if it could not make that one
        with self.lock:
            outcome = trial[1].get('outcome') if trial else None
            result = {'move': move, 'trial': self.paths.plain(trial[0]) if trial else None,
                      'outcome': outcome, 'cycle_s': trial[1].get('cycle_s') if trial else None,
                      'look': None}
            if trial and trial[1].get('board_seen'):
                seen = trial[1]['board_seen']
                result['look'] = dict(seen, url=self.paths.url(seen.get('picture')))
            pending = self.pending if (self.pending or {}).get('uci') == move else {}
            if trial:
                pending['tried'] = trial[0].name
                pending.pop('stopped_at', None)
                made = made_steps(trial[1])
                if made:
                    pending['done'] = made
                at = (trial[1].get('steps') or [{}])[-1]
                if at.get('stage') and not at.get('placed'):
                    pending['stopped_at'] = {'from': at.get('from'), 'stage': at['stage'],
                                             'tries': 1 + len(at.get('again') or [])}
            whole = bool(pending) and bool(self.steps()) and all(s['done'] for s in self.steps())
            if whole and outcome != 'done':         # every piece moved, and stopped on the way back up
                result['after'] = sf.plain_outcome(outcome)
            if (outcome == 'done' or whole) and self.game.position.fen() == fen:
                entry = self.game.push(move, 'arm', trial=result['trial'], cycle_s=result['cycle_s'])
                result['san'] = entry['san']
                if len(move) == 5:
                    result['promotion'] = (f'The pawn on {move[2:4]} becomes a {chess.NAMES[move[4]]}: '
                                           'swap it by hand.')
                self.pending = None
                result['ok'] = True
            else:
                result['ok'] = False
                result['words'] = ('Planned and checked; nothing moved (plan only).'
                                   if outcome is None and job.returncode == 0
                                   else sf.plain_outcome(outcome) if outcome
                                   else sf.explain(job.output(), job.returncode, job.stopped))
                unseen = UNSEEN.search(outcome or '')
                if unseen:
                    result['unseen'] = self.paths.url(unseen.group(1))
                gripped = held_in_jaw(trial[1]) if trial else None
                if gripped:
                    held = dict(gripped, move=move, since=now(), trial=result['trial'], why=result['words'])
                    if self.arm.get('state') == 'holding':
                        self.held = held
                    else:
                        self._let_go(held)
            self.last = dict(self.last or {}, arm_move=result)
            self.save()

    def set_arm_move(self, move):
        """You choose the arm's next move: it makes it if it can, else it is yours to make by hand."""
        move = (move or '').strip().lower()
        with self.lock:
            if self.runner.busy():
                raise ValueError('The arm is busy: wait for it.')
            if not self.arm_turn():
                raise ValueError('It is not the arm\'s move.')
            if move not in self.game.position.legal_moves():
                raise ValueError(f'{move or "no move"} is not a legal move here.')
            kept = {}
            if move == (self.pending or {}).get('uci'):      # what is made of it already stays made
                kept = {k: self.pending[k] for k in ('done', 'stopped_at', 'tried') if k in self.pending}
            else:
                self._refuse_half_made('Another move cannot be made in its place.')
            _, cannot = self.arm_moves()
            self.pending = {'uci': move, 'san': self.game.position.san(move), 'how': 'chosen by you', 'at': now(),
                            **kept}
            if move in cannot:
                self.pending['cannot'] = cannot[move]
            self.last = None
            self.save()
        return self.game_state()

    def arm_by_hand(self, move=None):
        """The arm's move made by hand (the arm could not, or was not asked to)."""
        with self.lock:
            if self.runner.busy():
                raise ValueError('The arm is busy: wait for it.')
            if not self.arm_turn():
                raise ValueError('It is not the arm\'s move.')
            self._refuse_while_held('it cannot be on the board too')
            move = (move or (self.pending or {}).get('uci') or '').strip().lower()
            if move not in self.game.position.legal_moves():
                raise ValueError(f'{move or "no move"} is not a legal move here.')
            if move != (self.pending or {}).get('uci'):
                self._refuse_half_made('Another move cannot be made in its place.')
            self.game.push(move, 'hand (for the arm)')
            self.pending = None
            self.last = None
            self.save()
        return self.game_state()

    def undo(self):
        with self.lock:
            if self.runner.busy():
                raise ValueError('The arm is busy: wait for it.')
            if not self.game.moves:
                raise ValueError('No move to take back.')
            self._refuse_while_held('taking moves back would leave it there')
            self._refuse_half_made('Taking moves back would leave the pieces so.')
            taken = [self.game.undo()]
            if taken[0]['by'] != 'you' and self.game.moves and self.game.moves[-1]['by'] == 'you':
                taken.append(self.game.undo())
            self.pending = None
            self.last = None
            if self.arm_turn():
                self.choose_arm_move()
            self.save()
        state = self.game_state()
        state['taken_back'] = [m['san'] for m in taken]
        return state

    def measure_landing(self, square=None):
        """Where the arm's last piece landed: it takes a picture from above by itself, you click the piece in it."""
        arm_moves = [m for m in self.game.moves if m['by'] == 'arm']
        if square is None:
            if not arm_moves:
                raise ValueError('The arm has not moved a piece yet.')
            square = arm_moves[-1]['uci'][2:4]
        chess.index_of(square)
        there = self.game.position.pieces().get(square)
        if there is None or there.isupper() != (self.settings['arm_side'] == 'w'):
            raise ValueError(f'No piece of the arm\'s stands on {square} now: there is no landing to measure.')
        self._refuse_while_held('it cannot measure a landing with it')
        args = ['look', square, '--no-window', '--fen', self.game.position.placement(), '--pieces',
                str(self.paths.pieces), '--wait', self.settings['wait'], *self._camera_arg()]
        return self.start('look', args, f'Measuring the landing on {square}', meta={'square': square})

    # -- where the pieces landed: you click them in the pictures the moves took, when you like
    def _take_pictures(self, job):
        """The pictures a move has taken by now go to the page, also while it still runs."""
        new = [m.group(1) for m in map(PICTURE.match, job.output()) if m and m.group(1) not in self.taken]
        if new:
            with self.lock:
                for picture in new:
                    if picture not in self.taken:          # two pages may ask at once
                        self.taken.add(picture)
                        self.landings = [picture, *self.landings][:PICTURES_KEPT]
                self.save()

    def _landing_file(self, picture):
        path = (self.paths.root / str(picture)).resolve()
        if not path.is_relative_to(self.paths.out):        # (landings.read looks at the rest)
            raise ValueError('that is no picture of a landing')
        return path

    def landing(self, picture):
        """A picture of a piece the arm put down, as the page asks for the click in it (landings.ask)."""
        import landings  # noqa: PLC0415
        asked = landings.read(self._landing_file(picture))
        return {'picture': picture, 'url': self.paths.url(picture), 'offer': asked.get('offer'),
                **{k: asked[k] for k in ('piece', 'square', 'where', 'rings', 'move')}}

    def landings_to_click(self):
        for picture in self.landings:
            if picture not in self.asks:
                try:
                    self.asks[picture] = self.landing(picture)
                except ValueError:                         # its folder was cleared away
                    self.asks[picture] = None
        return [self.asks[picture] for picture in self.landings if self.asks[picture]]

    def click_landing(self, body):
        """
        Your answer to such a picture: the piece's middle in it, or that you skip it. Taken while the arm moves
        too. On another square than the move's ('on' in what it gives back) it is not kept, unless you say that
        it is the piece ('anyway').
        """
        import landings  # noqa: PLC0415
        picture, click = str(body.get('picture')), body.get('click')
        if body.get('skip') is not True and not (isinstance(click, list) and len(click) == 2 and all(
                isinstance(c, (int, float)) for c in click)):
            raise ValueError('click the piece in the picture first')
        try:
            landed = landings.answer(self._landing_file(picture), self.paths.trials,
                                     None if body.get('skip') is True else click, body.get('anyway') is True)
        except OSError as exc:
            raise RuntimeError(f'Your click could not be saved: {exc.strerror or exc}.') from exc
        if not (landed and 'on' in landed):
            with self.lock:
                self.landings = [p for p in self.landings if p != picture]
                self.save()
        return {'landed': landed}

    # -- what the page shows
    def arm_last(self):
        """The arm's last move in this game, with what its record says: the look, the landing."""
        moves = self.game.moves
        for i in range(len(moves) - 1, -1, -1):
            m = moves[i]
            if m['by'] != 'arm':
                continue
            path = self.paths.root / m['trial'] if m.get('trial') else None
            trial = records.one(self.paths, path) if path and path.exists() else None
            return {'uci': m['uci'], 'san': m['san'], 'ply': i, 'latest': i == len(moves) - 1,
                    'cycle_s': m.get('cycle_s'), 'trial': trial}
        return None

    def live_look(self):
        """The picture the running move's look just took, once it is written."""
        job = self.runner.job
        if not job or job.name not in ('move', 'reset') or not job.started or not job.running:
            return None
        found = [p for p in self.paths.out.glob('look-move-*/seen.png') if p.stat().st_mtime >= job.started - 1]
        if not found:
            return None
        newest = max(found, key=lambda p: p.stat().st_mtime)
        # The mover writes the picture, then board-seen.yaml: once that is newer, the picture is whole.
        if not self.paths.seen.exists() or self.paths.seen.stat().st_mtime < newest.stat().st_mtime:
            return None
        url = self.paths.url(newest)
        return f'{url}?v={newest.stat().st_mtime_ns}' if url else None

    def game_state(self):
        with self.lock:
            g, pos = self.game, self.game.position
            human = 'w' if self.settings['arm_side'] == 'b' else 'b'
            legal = {}
            if pos.turn == human or not self.runner.busy():
                for m in pos.legal_moves():
                    legal.setdefault(m[:2], []).append(m[2:])
            status = g.status()
            arm_ok, arm_not = self.arm_moves() if pos.turn == self.settings['arm_side'] else ([], {})
            last = g.moves[-1]['uci'] if g.moves else None
            reach = self.reach()
            needs = self.needs(reach)
            return {
                'fen': pos.fen(), 'placement': pos.placement(), 'board': pos.pieces(), 'turn': pos.turn,
                'arm_side': self.settings['arm_side'], 'human_side': human,
                'arm_turn': self.arm_turn(), 'held': self.held, 'legal': legal, 'in_check': pos.in_check() if not status else False,
                'status': {'result': status[0], 'why': status[1]} if status else None,
                'moves': g.moves, 'last_move': last, 'start': g.start, 'kinds': self.settings['kinds'],
                'needs': needs, 'refused': [] if needs else reach['refused'], 'pending': self.pending,
                'steps': self.steps(),
                'arm_can': len(arm_ok), 'arm_cannot': len(arm_not), 'white_sits': self.white_sits(),
                'opponent': self.opponent.describe(), 'opponent_note': self.opponent_note,
                'arm_last': self.arm_last(), 'stockfish': isinstance(self.opponent, engine.StockfishOpponent),
            }

    def setup_state(self):
        board_path = self.board_path()
        steps = [sf.camera_step(self.settings, self.board_record(), self.camera_check),
                 sf.board_step(self.paths), sf.reach_step(self.paths, board_path), sf.pieces_step(self.paths)]
        game = self.game_state()
        steps.append(sf.place_step(game, game['refused']))
        steps.append(sf.look_step(self.paths, board_path))
        steps[0]['names'] = self.camera_names()
        steps[0]['white_sits'] = self.white_sits()
        return {'steps': steps, 'game': {'board': game['board'], 'fen': game['fen'], 'refused': game['refused'],
                                         'arm_side': game['arm_side'], 'white_sits': game['white_sits']}}

    def job_state(self, page=True):
        """The run as the page shows it: its question, if Auto leaves it to you, with its picture's address there."""
        job = self.runner.job
        state = job.state() if job else None
        if state:
            state['question'] = self.auto.shown(job, state['question'], page)
        if state and state['question'] and 'picture' in state['question']:
            state['question'] = dict(state['question'], picture=self.paths.url(state['question']['picture']))
        return state

    def state(self, page=True):
        """Everything the page shows. `page`: whether it is the page that asks (jobs.Auto.shown)."""
        job = self.runner.job
        if job and self.runner.busy():
            if job.name == 'move':
                self._follow_instead(job)
                self._take_pictures(job)
            elif job.name == 'reset':
                self.reset.follow_instead(job)
        ports = self.ports()
        return {
            'mode': self.mode,
            'data': str(self.paths.data),
            'leaving': self.leaving(),
            'arm': dict(self.arm, port=ports[0] if len(ports) == 1 else None, ports=ports),
            'camera': dict(self.preview.state(), wrist=self.camera_number()),
            'job': self.job_state(page),
            'job_look': self.live_look(),
            'busy': self.runner.busy(),
            'auto': self.auto.on,
            'last': self.last,
            'landings': self.landings_to_click(),
            'settings': self.settings,
            'game': self.game_state(),
            'reset': self.reset.shown(),
        }

    def lab_plan(self):
        """
        The arm's move as its mover planned it, for the lab to play (lab_board.handed_out), with where it stands
        ('state'): 'asked', the arm waits for your go; 'going'; or 'only', planned and not to be made (plan
        only). None before it is planned, or before the arm asks for the go; and once it is over: the arm then
        stands elsewhere.
        """
        with self.lock:
            job, pending = self.runner.job, (self.pending or {}).get('uci')
        if job is None or job.name not in ('move', 'reset') or not job.started or job.stopped:
            return None
        asks = job.question is not None            # seen before the answers: the go takes the question away
        if job.meta.get('plan_only') and job.returncode in (None, 0):
            state = 'only'
        elif job.running:
            state = 'going' if job.went() else 'asked'
        else:
            return None
        plan = lab_board.handed_out(self.paths, job.started)
        if plan is None or (state == 'only' and plan['move'] != pending) or (state == 'asked' and not asks):
            return None
        return dict(plan, state=state)

    def lab_board(self):
        """The board, the pieces and the planned move as the lab draws them (lab_board.scene), and whose they are."""
        plan = self.lab_plan()
        with self.lock:
            position, held = dict(self.game.position.pieces()), self.held
            took = [m['trial'] for m in self.game.moves if m['by'] == 'arm' and 'x' in m['san'] and m.get('trial')]
            reset = self.reset.state and dict(self.reset.state)
        beside = [piece for trial in took for piece in lab_board.put_off(self.paths.root / trial)]
        if reset:
            position = dict(reset['position'])
            if reset['beside'] is not None:         # else still being worked out: as the game left them
                beside = [{'piece': s['letter'], 'square': s['spot'], 'file': s['file'], 'rank': s['rank']}
                          for s in reset['beside'] if s['there']]
        return dict(lab_board.scene(self.paths, self.board_path(), position, plan, beside), held=held,
                    mode=self.mode, busy=self.runner.busy())

    def lab_go(self, at):
        """The go, given in the lab for the plan drawn there: not for this arm."""
        raise ValueError(f'The go for the {self.mode_words} is given on the chess page, beside Stop.')

    def close(self):
        self.auto.switch(False)
        self.runner.shutdown()
        self.preview.close()
        self.opponent.close()


class LabApp(App):
    """
    The arm drawn in the 3D lab makes the moves (lab/board.js). The same mover plans each one and makes it on a
    pretend arm, and the drawn arm goes in step with that (fake_mover.LabRig). Nothing is real and no one stands
    at it, so its board is measured already (fake_mover.lab_world), it needs no setup and no rest, and the go is
    the one question asked. A move that is not finished is not made at all: the arm and the pieces are back
    where they were.
    """

    mode, mode_words = 'lab', 'arm in the lab'
    auto_wait = 0               # no one stands at it to be warned
    spots_sure = True           # no one stands at it: the pieces beside its board are drawn where the reset has them
    thinks = False              # you made your move, and the arm's is being chosen

    def ports(self):
        return ['the 3D lab']

    def mover_argv(self, args, program='chess_mover'):
        return [self.python, '-I', str(HERE / 'fake_mover.py'), '--world', str(self.fake_world), '--lab', '--',
                *self.PROGRAMS[program][1], *args]

    def _move_options(self):
        return ['--wait', self.settings['wait'], '--no-step', '--no-look', '--no-aim', '--no-side-camera']

    def start(self, name, *args, **kwargs):
        if name not in ('move', 'reset', 'reset_plan'):
            raise ValueError('The arm in the lab only makes its moves: it needs no setup, no measuring and no rest.')
        return super().start(name, *args, **kwargs)

    def human_move(self, move):
        self.thinks = True
        try:
            return super().human_move(move)
        finally:
            self.thinks = False

    def _made_from_trials(self):
        """The lab's pieces stand where the game has them, whatever a run that the app did not see end did."""

    def _ended(self, job):
        stood = self.arm
        super()._ended(job)
        if job.returncode:
            with self.lock:
                self.arm = stood
                if self.last['stopped']:
                    self.last['problem'] = jobs.BACK
                self.save()

    def _arm_move_ended(self, job, move, fen, started):
        super()._arm_move_ended(job, move, fen, started)
        with self.lock:
            result = self.last['arm_move']
            if result.get('promotion'):                 # drawn as what it became: no hand has to swap it
                result['promotion'] = result['promotion'].split(':')[0] + '.'
            self.save()

    def answer(self, text, question_id=None):
        """The go also says how fast (fake_mover.LabRig)."""
        return super().answer(f'go {self.settings["times"]}' if text == 'go' else text, question_id)

    def job_state(self, page=True):
        """The go in the lab's own words: it switches no motor on."""
        state = super().job_state(page)
        question = state and state['question']
        if question and question['kind'] == 'go':
            words = {'go': 'Make the move', 'no': 'Not now'}
            state['question'] = dict(question, kind='lab_go', text='The arm has its way worked out. Make the move?',
                                     buttons=[dict(b, label=words.get(b['answer'], b['label']))
                                              for b in question['buttons']])
        return state

    def lab_plan(self):
        """Once it goes, also since when ('went', time.time()), and how many times as fast as the real arm."""
        plan, job = super().lab_plan(), self.runner.job
        went = plan and job.went()
        if not went:
            return plan
        return dict(plan, state='going', went=went['at'], times=int(went['answer'].split()[1]))

    def lab_board(self):
        """Also whose turn it is, how fast the next move goes, and where the arm stands while it makes none."""
        with self.lock:
            over = self.game.status()
            works = self.thinks or (self.runner.busy() and not self.runner.job.stopped)
            turn = 'works' if works else 'over' if over else 'arm' if self.arm_turn() else 'you'
        stands = (sf.read_yaml(self.fake_world / 'world.yaml') or {}).get('drawn')
        return dict(super().lab_board(), turn=turn, over=over and f'Game over, {over[0]}: {over[1]}.',
                    times=self.settings['times'], arm_q=stands)

    def lab_go(self, at):
        """The go, given in the lab for the plan drawn there (its 'at')."""
        plan = self.lab_plan()
        question = self.runner.job.question if plan else None
        if not question or question['kind'] != 'go' or plan['at'] != at:
            raise ValueError('That move does not wait for a go any more.')
        return self.answer('go', question['id'])


def lab_app(world):
    """The lab's App on its folder `world`. RuntimeError: the site built here has no lab page that can draw its arm."""
    source, built = ROOT / LAB_BOARD_JS[0], SITE / LAB_BOARD_JS[1]
    if not built.is_file():
        raise RuntimeError('The lab is not built in this folder yet: run "make site" here first.')
    if built.read_bytes() != source.read_bytes():
        raise RuntimeError('The lab built in this folder is not this app\'s: run "make site" here again first.')
    import fake_mover  # noqa: PLC0415
    fake_mover.lab_world(world)
    return LabApp(sf.Paths(ROOT, world), fake_world=world)


# ------------------------------------------------------------------ which arm

class Arms:
    """
    The arm the page is connected to, the pretend one, the lab's or the real one, and the change from one
    to another. Each has its own App on its own datasets/ folder (game, board, trials), so nothing pretend
    gets into the real records. One chess app at a time has the real arm (REAL_LOCK).
    """

    def __init__(self, make, mode):
        self.make = make                           # {'fake': a function giving that App, 'lab': ..., 'real': ...}
        self.changing = threading.Lock()
        self.real = None                           # the open REAL_LOCK, while connected to the real arm
        self.app = self._open(mode)

    def _open(self, mode):
        if mode == 'real':
            self._take_real()
        try:
            return self.make[mode]()
        except BaseException:
            if mode == 'real':
                self._leave_real()
            raise

    def _take_real(self):
        lock = open(REAL_LOCK, 'a+')  # noqa: SIM115
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            lock.seek(0)
            who = lock.read().strip()
            lock.close()
            raise RuntimeError('Another chess app on this computer is connected to the real arm'
                               f'{f" ({who})" if who else ""}: close it, or set it to another arm, '
                               'first.') from None
        lock.truncate(0)
        lock.write(f'process {os.getpid()}, in {ROOT}')
        lock.flush()
        self.real = lock

    def _leave_real(self):
        if self.real:
            self.real.close()                      # and with it the lock
            self.real = None

    def connect(self, mode, anyway=False):
        if mode not in self.make:
            raise ValueError('the arm is fake, lab or real')
        with self.changing:
            old = self.app
            if old.mode == mode:
                return old
            if old.leaving() and not anyway:
                raise ValueError(old.leaving())
            old.retire()
            try:
                self.app = self._open(mode)
            except BaseException:
                old.retired = False
                raise
            old.close()
            if mode != 'real':
                self._leave_real()
            return self.app

    def close(self):
        self.app.close()
        self._leave_real()


# ------------------------------------------------------------------ HTTP

class Handler(http.server.BaseHTTPRequestHandler):
    arms = None
    port = DEFAULT_PORT
    server_version = 'chess-app'

    def log_message(self, fmt, *args):
        if os.environ.get('CHESS_APP_VERBOSE'):
            super().log_message(fmt, *args)

    # -- only this computer, only this page
    def _local(self):
        host = (self.headers.get('Host') or '').split(':')[0]
        return host in ('127.0.0.1', 'localhost')

    def _same_page(self, path):
        """
        The app's own page, by the header only it sends. Stop and Rest are taken without it too: they also come
        by the app's other name (app.js, stop), where a browser would first ask for leave to send the header.
        """
        page = self._page()
        if self.headers.get('Origin') and not page:
            return False
        return self.headers.get(HEADER) == '1' or (path in SENT_TWICE and page is not None)

    def _page(self):
        """The address of the page that asks, as its browser gives it, if it is this app's, else None."""
        origin = self.headers.get('Origin') or ''
        try:
            parsed = urllib.parse.urlparse(origin)
            return origin if parsed.hostname in ('127.0.0.1', 'localhost') and parsed.port == self.port else None
        except ValueError:
            return None

    def _same_arm(self, app, body):
        """
        A page left open while another window changed the arm must not move the real one with a button
        that still said pretend. A page that does not say (loaded before it could) only gets the pretend.
        """
        return (self.headers.get(ARM_HEADER) or body.get('arm') or 'fake') == app.mode

    def _send(self, code, body, kind='application/json', extra=None):
        data = body if isinstance(body, bytes) else json.dumps(body, default=str).encode()
        self.send_response(code)
        self.send_header('Content-Type', kind)
        self.send_header('Content-Length', str(len(data)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Content-Type-Options', 'nosniff')
        for k, v in (extra or {}).items():
            self.send_header(k, v)
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):  # noqa: N802
        if not self._local():
            return self._send(403, {'error': 'only this computer'})
        url = urllib.parse.urlparse(self.path)
        path = url.path
        app = self.arms.app
        try:
            if path in ('/', '/index.html'):
                return self._file(STATIC / 'index.html')
            if path.startswith('/static/'):
                return self._file(STATIC / path.removeprefix('/static/'), within=STATIC)
            if path.startswith('/files/'):
                return self._file(ROOT / urllib.parse.unquote(path.removeprefix('/files/')),
                                  within=app.paths.data, images=True)
            if path in ('/lab', '/lab/'):
                return self._lab()
            if path.startswith('/course/'):
                return self._file(SITE / urllib.parse.unquote(path.removeprefix('/course/')), within=SITE,
                                  extra=SITE_HEADERS)
            if path == '/api/lab/board':
                return self._send(200, app.lab_board())
            if path == '/api/state':
                return self._send(200, app.state(page=self.headers.get(HEADER) == '1'))
            if path == '/api/setup':
                return self._send(200, app.setup_state())
            if path == '/api/records':
                return self._send(200, records.listing(app.paths))
            if path == '/api/landing':
                try:
                    return self._send(200, app.landing(urllib.parse.parse_qs(url.query).get('picture', [''])[0]))
                except ValueError as exc:
                    return self._send(404, {'error': str(exc)})
            if path == '/api/camera/frame':
                frame = app.preview.frame()
                if frame is None:
                    return self._send(404, {'error': 'the camera is not open'})
                return self._send(200, frame, 'image/jpeg')
            if path == '/api/camera/stream':
                return self._stream()
            return self._send(404, {'error': 'no such page'})
        except (BrokenPipeError, ConnectionResetError):
            return None

    def _lab(self):
        if not (SITE / LAB_PAGE.removeprefix('/course/')).is_file():
            return self._send(404, 'The lab is not built in this folder yet. Run "make site" here, then load '
                                   'this page again.'.encode(), 'text/plain; charset=utf-8')
        self.send_response(302)
        self.send_header('Location', LAB_PAGE + '?board=real')
        self.send_header('Content-Length', '0')
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        return None

    def _file(self, path, within=None, images=False, extra=None):
        path = pathlib.Path(path).resolve()
        if within is not None and not path.is_relative_to(pathlib.Path(within).resolve()):
            return self._send(404, {'error': 'not here'})
        kinds = {'.html': 'text/html; charset=utf-8', '.js': 'text/javascript; charset=utf-8',
                 '.css': 'text/css; charset=utf-8', '.png': 'image/png', '.jpg': 'image/jpeg',
                 '.jpeg': 'image/jpeg', '.svg': 'image/svg+xml', '.json': 'application/json',
                 '.bin': 'application/octet-stream', '.webp': 'image/webp', '.woff2': 'font/woff2'}
        kind = kinds.get(path.suffix.lower())
        if kind is None or (images and not kind.startswith('image/')) or not path.is_file():
            return self._send(404, {'error': 'not here'})
        return self._send(200, path.read_bytes(), kind, extra)

    def _stream(self):
        boundary = 'frame'
        self.send_response(200)
        self.send_header('Content-Type', f'multipart/x-mixed-replace; boundary={boundary}')
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        preview = self.arms.app.preview
        try:
            while True:
                frame = preview.frame()
                if frame is None:
                    break
                self.wfile.write(f'--{boundary}\r\nContent-Type: image/jpeg\r\nContent-Length: {len(frame)}'
                                 '\r\n\r\n'.encode() + frame + b'\r\n')
                self.wfile.flush()
                time.sleep(0.1)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def do_POST(self):  # noqa: N802
        url = urllib.parse.urlparse(self.path)
        if not self._local() or not self._same_page(url.path):
            return self._send(403, {'error': 'only the chess app\'s own page may do that'})
        length = int(self.headers.get('Content-Length') or 0)
        try:
            body = json.loads(self.rfile.read(length) or b'{}') if length else {}
        except ValueError:
            return self._send(400, {'error': 'not JSON'})
        app = self.arms.app
        # So that the page can read the answer to what it sent by the app's other name.
        page = self._page() if url.path in SENT_TWICE else None
        extra = {'Access-Control-Allow-Origin': page} if page else None
        if url.path != '/api/stop' and not self._same_arm(app, body):       # Stop always gets through
            return self._send(409, {'error': f'This page is now connected to the {app.mode_words}: nothing was '
                                             'done. Look at it again, then press what you want.'}, extra=extra)
        routes = {
            '/api/reset/start': lambda: (app.reset.start(), app.state())[1],
            '/api/reset/spot': lambda: (app.reset.spot(body.get('spot'), body.get('there') is True), app.state())[1],
            '/api/reset/go': lambda: (app.reset.go(body.get('first') is True), app.state())[1],
            '/api/reset/where': lambda: (app.reset.where(body.get('at')), app.state())[1],
            '/api/reset/again': lambda: (app.reset.again(), app.state())[1],
            '/api/reset/end': lambda: (app.reset.end(), app.state())[1],
            '/api/reset/call-off': lambda: (app.reset.call_off(), app.state())[1],
            '/api/reset/finish': lambda: (app.reset.finish(), app.state())[1],
            '/api/connect': lambda: self.arms.connect(body.get('mode'), body.get('anyway') is True).state(),
            '/api/settings': lambda: (app.set_settings(body), app.state())[1],
            '/api/auto': lambda: (app.auto.switch(body.get('on') is True), app.state())[1],
            '/api/camera/open': lambda: app.camera_open(body.get('number', app.camera_number())),
            '/api/camera/close': lambda: (app.preview.close(), {'ok': True})[1],
            '/api/run': lambda: (app.run(body.get('kind'), body), app.state())[1],
            '/api/answer': lambda: app.answer(str(body.get('text', '')), body.get('id')),
            '/api/stop': lambda: app.stop(body.get('press')),
            '/api/rest': lambda: app.rest(body.get('press')),
            '/api/pieces': lambda: app.save_pieces(str(body.get('text', ''))),
            '/api/game/new': lambda: app.new_game(body),
            '/api/game/move': lambda: app.human_move(body.get('move')),
            '/api/game/arm/go': lambda: (app.arm_go(), app.game_state())[1],
            '/api/game/arm/by-hand': lambda: app.arm_by_hand(body.get('move')),
            '/api/game/arm/set': lambda: app.set_arm_move(body.get('move')),
            '/api/game/undo': app.undo,
            '/api/game/held/clear': app.held_clear,
            '/api/game/arm/step': lambda: app.mark_step(str(body.get('square', '')), bool(body.get('done'))),
            '/api/game/landing': lambda: (app.measure_landing(body.get('square')), app.state())[1],
            '/api/landing': lambda: app.click_landing(body),
            '/api/lab/go': lambda: app.lab_go(body.get('at')),
        }
        route = routes.get(url.path)
        if route is None:
            return self._send(404, {'error': 'no such action'})
        try:
            app.reset.refuse(url.path)
            return self._send(200, route(), extra=extra)
        except (ValueError, RuntimeError) as exc:
            return self._send(400, {'error': str(exc)}, extra=extra)


def held_in_jaw(trial):
    """{'piece', 'from', 'to'}: a piece the move gripped (its jaw closed on it) and did not put down or lose."""
    for step in trial.get('steps') or []:
        last = (step.get('again') or [step])[-1]        # its last time down at the piece
        if last.get('jaw_hold') and not (last.get('slipped') or step.get('dropped') or step.get('placed')):
            return {'piece': step.get('piece') or 'piece', 'from': step.get('from'), 'to': step.get('to')}
    return None


def made_steps(trial):
    """The squares whose pieces a stopped move, and the tries before that it went on from, moved already."""
    made = list(trial.get('done_before') or [])
    return made + [s['from'] for s in trial.get('steps') or [] if s.get('placed') and s.get('from') not in made]


class Server(socketserver.ThreadingMixIn, http.server.HTTPServer):
    daemon_threads = True
    allow_reuse_address = True
    request_queue_size = 64         # socketserver's 5 are soon full on a busy computer, and a Stop turned away


def serve(arms, port=DEFAULT_PORT, host='127.0.0.1'):
    """`arms`: Arms, or anything with the App in use as its `app`."""
    handler = type('BoundHandler', (Handler,), {'arms': arms, 'port': port})
    return Server((host, port), handler)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    p.add_argument('--port', type=int, default=int(os.environ.get('CHESS_APP_PORT', DEFAULT_PORT)))
    p.add_argument('--fake', metavar='WORLD', help='start on the fakes, in this pretend datasets/ folder '
                                                    '(inside the repository; made if missing)')
    p.add_argument('--lab', metavar='WORLD', help='start with the arm drawn in the 3D lab, its games in this '
                                                  'datasets/ folder (as for --fake)')
    p.add_argument('--new', action='store_true', help='with --fake or --lab: start that folder afresh')
    p.add_argument('--pace', type=float, default=0.4, help='with --fake: real seconds per arm motion')
    p.add_argument('--no-browser', action='store_true')
    args = p.parse_args(argv)
    world = ROOT / args.fake if args.fake else DEMO        # an absolute one stays as it is
    lab = ROOT / args.lab if args.lab else LAB
    for given in [w for w, arg in ((world, args.fake), (lab, args.lab)) if arg]:
        if not given.resolve().is_relative_to(ROOT):
            p.error('the pretend world has to be inside the repository (chess_mover writes paths from its top)')
        if args.new and (given / 'world.yaml').exists():
            import shutil  # noqa: PLC0415
            shutil.rmtree(given)

    def pretend():
        if not (world / 'world.yaml').exists():
            import fake_mover  # noqa: PLC0415
            fake_mover.make_world(world)
        return App(sf.Paths(ROOT, world), fake_world=world, pace=args.pace)
    try:
        arms = Arms({'fake': pretend, 'lab': lambda: lab_app(lab), 'real': lambda: App(sf.Paths(ROOT))},
                    'lab' if args.lab else 'fake' if args.fake else 'real')
    except RuntimeError as exc:
        print(f'  {exc}', file=sys.stderr)
        return 1
    server = serve(arms, args.port)
    url = f'http://127.0.0.1:{args.port}/'
    print(f'  the chess app: {url}' + f'  (connected to the {arms.app.mode_words}; the page can change it)', flush=True)
    print('  Ctrl-C here stops it (a run going is stopped first, the arm left holding).', flush=True)
    if not args.no_browser:
        threading.Timer(0.5, lambda: webbrowser.open(url)).start()

    def bye(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, bye)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        print('\n  closing: stopping any run first', flush=True)
        server.server_close()
        arms.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
