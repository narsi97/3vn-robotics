# Copyright 2026 3VN Systems
# SPDX-License-Identifier: Apache-2.0
"""
Reset the board, as the page drives it: after a game (or in the middle of
one, if you say so) the arm puts the pieces back where they start, one
carry after another (skills/chess/board_reset.py), and what it cannot do is
listed for you.

    planning   what the arm can do is worked out; nothing moves
    setup      you say which pieces stand on the spots beside the board
    going      a carry is made, and the next one follows
    paused     you, or something that needs you, stopped it: Go on
    done       what is left is yours; you say when the board stands

What stands where is kept here, not in the game: the game that was played
stays as it ended until you start the next one. After each carry its record
(datasets/trials/reset-*.yaml) says whether the piece arrived. Where a record
cannot say where a piece stands now, the page asks you, and nothing goes on
before you have said.
"""

import json
import re
import time

import chess_board as cb
import setup_flow as sf

#: A carry the arm could not plan, or missed, waits until the others are made, and is tried once more.
TRIES = 2
#: Carries the mover may make instead when it cannot plan the one asked for, each planned only if the one before is out.
OTHERS = 3
#: What the page lets through while the board is reset: everything else of the game would count on its position.
GAME_ROUTES = ('/api/game/held/clear',)
INSTEAD = re.compile(r'^\s*INSTEAD of (.+?): (.+)$')
#: The camera looked after a miss, and the piece stands: the reset goes on by itself.
NOT_STANDING = 'does not see it'
LINE = re.compile(r'^\s+(\d+)\. the (\w+) from (.+?) to ([a-h][1-8])')


def name(letter):
    return f'{"white" if letter.isupper() else "black"} {cb.NAMES[letter.lower()]}'


def place(at):
    """Where a piece stands, in a sentence: a square, or a spot beside the board."""
    return at if at.startswith('spot') else f'on {at}'


class ResetFlow:
    """One App's reset: `state` (None: there is none) is kept with the app's own, and every change saves it."""

    def __init__(self, app, state=None):
        self.app, self.state = app, state

    @property
    def on(self):
        return self.state is not None

    def refuse(self, path):
        """The game's buttons, and the first look, while the board is not the game's any more."""
        if self.on and path.startswith('/api/game/') and path not in GAME_ROUTES:
            raise ValueError('The board is being reset: finish that, or call it off, first.')

    def _idle(self, *stages):
        if not self.on or self.state['stage'] not in stages:
            raise ValueError('The reset does not stand there any more: look at the page again.')
        if self.app.runner.busy():
            raise ValueError('The arm is busy: wait for it.')

    def _stage(self, stage, note=None):
        self.state.update(stage=stage, note=note)
        self.app.save()

    # -- working it out
    def start(self):
        app = self.app
        with app.lock:
            if self.on:
                raise ValueError('The board is being reset already.')
            if app.runner.busy():
                raise ValueError('The arm is busy: wait for it.')
            app._need_setup()
            app._refuse_while_held('let it go first')
            app._refuse_half_made('The app would not know where its pieces stand.')
            if app.settings['plan_only']:
                raise ValueError('Plan only is on (Game settings), so the arm would move nothing. Switch it off first.')
            self.state = {'stage': 'planning', 'position': dict(app.game.position.pieces()), 'beside': None,
                          'made': [], 'began': time.time()}
        try:
            self._plan(offer=True)
        except BaseException:
            self.state = None
            app.save()
            raise

    def _plan(self, offer):
        app, st = self.app, self.state
        args = ['plan', '--fen', cb.to_fen(st['position']), '--goal', app.game_start_placement(),
                '--pieces', str(app.paths.pieces), *([] if offer else ['--no-offer'])]
        if st['beside'] is not None:
            args += ['--beside', json.dumps(st['beside'])]
        st.update(stage='planning', note=None)
        app.save()
        began = time.time()
        app.start('reset_plan', args, 'Working out the reset', program='board_reset',
                  on_end=lambda job: self._planned(job, began))

    def _planned(self, job, began):
        app, st = self.app, self.state
        path = app.paths.out / 'reset-plan.json'
        with app.lock:
            plan = None
            if job.returncode == 0 and path.exists() and path.stat().st_mtime >= began - 1:
                plan = json.loads(path.read_text())
            if plan is None:
                if st['made']:                       # planned again in the middle: what is left stays as it was
                    return self._stage('done', f'Working it out again came to nothing: {app.last["problem"]}')
                self.state = None
                return app.save()
            sure = app.spots_sure
            st.update(beside=[dict(s, there=sure or s['by'] == 'arm') for s in plan['beside']], todo=plan['carries'],
                      later=[], tries={}, each_s=plan['seconds'] / max(1, len(plan['carries'])),
                      **{k: plan[k] for k in ('first', 'left', 'extra', 'yours', 'pieces', 'at_home')})
            if not st['todo']:
                st['first'] = []
                return self._stage('done', 'There is nothing the arm can put back from here.')
            return self._stage('setup')

    # -- the spots
    def spot(self, spot, there):
        """You say whether a piece stands on `spot`."""
        with self.app.lock:
            self._idle('setup')
            found = [s for s in self.state['beside'] if s['spot'] == spot]
            if not found:
                raise ValueError(f'There is no {spot}.')
            found[0]['there'] = bool(there)
            self.app.save()

    def _without_empty_spots(self):
        """
        The carries from spots you left empty go, and their places are yours. The others stay as planned: a
        piece that is not there only leaves them more room.
        """
        st = self.state
        empty = {s['spot'] for s in st['beside'] if not s['there']}
        out = [c for c in st['todo'] if c['from'] in empty]
        gone = {c['to'] for c in out}
        follow = [c for c in st['todo'] if c not in out and c['from'] in gone]       # from a stop on its way
        st['todo'] = [c for c in st['todo'] if c not in out and c not in follow]
        st['left'] += [{'square': c['to'], 'letter': c['letter'], 'short': 'the piece is not on a spot', 'why': ''}
                       for c in [*out, *follow] if not c['aside']]
        st['beside'] = [s for s in st['beside'] if s['there']]

    # -- one carry after another
    def go(self, first_done=False):
        """`first_done`: you say that you moved the pieces standing too close together (board_reset, knots)."""
        app, st = self.app, self.state
        with app.lock:
            self._idle('setup', 'paused')
            app._need_setup()
            app._refuse_while_held('let it go first')
            if st.get('ask'):
                raise ValueError(f'Say first where the {name(st["ask"]["letter"])} stands now.')
            if app.settings['plan_only']:
                raise ValueError('Plan only is on (Game settings), so the arm would move nothing. Switch it off first.')
            if st['stage'] == 'setup' and st['first']:
                if not (first_done or app.spots_sure):
                    c = st['first'][0]
                    raise ValueError(f'Move the {name(c["letter"])} from {c["from"]} to {c["to"]} first, and tick it.')
                for c in st['first']:
                    self._moved(dict(c, aside=False), 'hand')
                st['first'] = []
            if st['stage'] == 'setup':
                self._without_empty_spots()
        self._next()

    def here(self):
        """{square or spot: letter} of everything that stands somewhere."""
        return {**self.state['position'], **{s['spot']: s['letter'] for s in self.state['beside']}}

    def _ready(self):
        """
        The carries that can be made as the pieces stand, in order. One after another whose place is near it waits
        for that one: the order has room for the jaws in it.
        """
        here, out, before = self.here(), [], []
        for c in self.state['todo']:
            f, r = cb.parse_square(c['to'])
            if c['from'] in here and c['to'] not in here and all(
                    max(abs(bf - f), abs(br - r)) > 2 for bf, br in before) and all(
                    c['from'] != b['to'] for b in self.state['todo'][:self.state['todo'].index(c)]):
                out.append(c)
            before.append((f, r))
        return out

    def _next(self):
        """The next carry started, or the end."""
        app, st = self.app, self.state
        with app.lock:
            ready = self._ready()
            while not ready and (st['todo'] or st['later']):
                if st['todo']:              # the first cannot go as the pieces stand: it waits for the others
                    self._put_off(st['todo'][0], 'another piece is in its way')
                if not st['todo'] and st['later']:
                    st['todo'], st['later'] = st['later'], []
                ready = self._ready()
            if not ready:
                return self._stage('done')
            first, *others = ready[:1 + OTHERS]
            args = ['carry', text(first), '--fen', cb.to_fen(st['position']), '--beside',
                    json.dumps([{k: s[k] for k in ('spot', 'letter', 'file', 'rank', 'by')} for s in st['beside']]),
                    '--pieces', str(app.paths.pieces), *app._move_options(), '--no-measure']
            if others:
                args += ['--or', ','.join(map(text, others))]
            began = time.time()
            st['now'] = dict(first, began=began)
            self._stage('going')
        try:
            app.start('reset', args, title(first), program='board_reset', meta={'carry': text(first)},
                      on_end=lambda job: self._carried(job, first, began))
        except (ValueError, RuntimeError) as exc:
            st.pop('now', None)
            self._stage('paused', str(exc))
        return None

    def _put_off(self, carry, why):
        """A carry that did not go: tried once more after the others, then its place is yours."""
        st, key = self.state, text(carry)
        st['todo'] = [c for c in st['todo'] if text(c) != key]
        st['tries'][key] = st['tries'].get(key, 0) + 1
        if st['tries'][key] < TRIES:
            st['later'].append(carry)
        elif not carry['aside']:
            st['left'].append({'square': carry['to'], 'letter': carry['letter'], 'short': why, 'why': why})

    def follow_instead(self, job):
        """The mover makes another of the carries given: the page's is that one."""
        for line in job.output():
            m = INSTEAD.match(line)
            now = (self.state or {}).get('now')
            if m and now and text(now) == m.group(1):
                other = [c for c in self.state['todo'] if text(c) == m.group(2)]
                if other:
                    self.state['now'] = dict(other[0], began=now['began'])
                    job.title = title(other[0])
                    job.meta['carry'] = text(other[0])

    def _trial(self, since):
        """The newest record of a carry begun since then, or None: (path, record)."""
        for path in sorted(self.app.paths.trials.glob('reset-*.yaml'), reverse=True):
            if path.stat().st_mtime >= since - 1:
                return path, sf.read_yaml(path) or {}
        return None

    def _carried(self, job, first, began):
        app, st = self.app, self.state
        with app.lock:
            trial = self._trial(began)
            st.pop('now', None)
            go_on = self._came_of(trial, first, job.stopped, job.output(), job.returncode)
        if go_on:
            self._next()

    def _came_of(self, trial, first, stopped, output=(), returncode=1):
        """What a carry came to, by its record: the pieces' places, and whether the next one may follow."""
        app, st = self.app, self.state
        record = trial[1] if trial else {}
        outcome = record.get('outcome')
        carry = next((c for c in st['todo'] if text(c) == record.get('move')), first)
        step = (record.get('steps') or [{}])[0]
        words = sf.plain_outcome(outcome) if outcome else sf.explain(list(output), returncode, stopped)
        refused = record.get('refused') or {}
        for c in [c for c in st['todo'] if text(c) in refused]:
            self._put_off(c, 'the arm found no safe way')
        if outcome == 'done' or step.get('placed'):
            self._moved(carry, 'arm', record.get('cycle_s'), app.paths.plain(trial[0]))
            if outcome == 'done' and not stopped:
                return True
            if outcome != 'done':
                words = f'The {name(carry["letter"])} stands on {carry["to"]}, and the arm stopped after that: {words}'
            self._stage('paused', words if outcome != 'done' else 'Stopped. Go on when you are ready.')
            return False
        last = (step.get('again') or [step])[-1]
        if last.get('jaw_hold') and not (last.get('slipped') or step.get('dropped')):
            if app.arm.get('state') == 'holding':
                app.held = {'piece': cb.NAMES[carry['letter'].lower()], 'from': carry['from'], 'to': carry['to'],
                            'move': text(carry), 'since': record.get('ended'), 'why': words}
            return self._ask(carry, words)
        if last.get('slipped') or step.get('dropped'):
            return self._ask(carry, words)
        if 'missed the' in str(outcome):
            if NOT_STANDING in outcome:
                return self._ask(carry, words)
            self._put_off(carry, 'the arm could not get hold of it')
            if carry['letter'].lower() == 'p' and not stopped:      # the camera looked, and it stands
                return True
            self._stage('paused', f'{words} See that the {name(carry["letter"])} still stands upright '
                                  f'{place(carry["from"])}; the arm tries it again after the others.')
            return False
        if refused and not record.get('plan') and not stopped:       # none of those asked for: nothing has moved
            return True
        self._stage('paused', words)
        return False

    def _moved(self, carry, by, cycle_s=None, trial=None):
        """`carry` is made, by the arm or by your hand."""
        st, key = self.state, text(carry)
        st['position'].pop(carry['from'], None)
        st['beside'] = [s for s in st['beside'] if s['spot'] != carry['from']]
        st['position'][carry['to']] = carry['letter']
        for part in ('todo', 'later'):
            st[part] = [c for c in st[part] if text(c) != key]
        st['made'].append({**{k: carry[k] for k in ('from', 'to', 'letter', 'aside')}, 'by': by, 'cycle_s': cycle_s,
                           'trial': trial, 'at': time.time()})

    # -- a piece that nobody knows the place of
    def _ask(self, carry, words):
        self.state['ask'] = {k: carry[k] for k in ('from', 'to', 'letter', 'aside')}
        self._stage('paused', words)
        return False

    def where(self, at):
        """You say where the piece in question stands now: 'to' its new place, 'from' its old one, or 'away'."""
        with self.app.lock:
            self._idle('paused')
            carry = self.state.get('ask')
            if not carry:
                raise ValueError('No piece is asked about.')
            self.app._refuse_while_held('let it go first')
            if at == 'to':
                self._moved(carry, 'hand')
            elif at == 'away':
                st = self.state
                st['position'].pop(carry['from'], None)
                st['beside'] = [s for s in st['beside'] if s['spot'] != carry['from']]
                # Where it was to go, now or after a stop on its way, is yours.
                for c in [c for c in [*st['todo'], *st['later']] if c['letter'] == carry['letter']
                          and c['from'] in (carry['from'], carry['to'])]:
                    st['tries'][text(c)] = TRIES
                    self._put_off(c, 'you have the piece')
                    st['later'] = [x for x in st['later'] if text(x) != text(c)]
            elif at != 'from':
                raise ValueError('The piece stands on its new place, its old one, or is away.')
            self.state.pop('ask')
            self._stage('paused', None)

    # -- the end
    def again(self):
        """What is left worked out once more, from where the pieces stand now."""
        with self.app.lock:
            self._idle('done', 'paused')
            self.app._refuse_while_held('let it go first')
            if self.state.get('ask'):
                raise ValueError('Say first where the piece stands now.')
        self._plan(offer=False)

    def end(self):
        """No more carries: the rest is yours."""
        with self.app.lock:
            self._idle('paused')
            st = self.state
            for c in [*st['todo'], *st['later']]:
                if not c['aside']:
                    st['left'].append({'square': c['to'], 'letter': c['letter'], 'why': '',
                                       'short': 'you ended it here'})
            st.update(todo=[], later=[])
            st.pop('ask', None)
            self._stage('done')

    def call_off(self):
        """No reset after all, while every piece still stands where the game left it."""
        with self.app.lock:
            if self.state and self.state['stage'] == 'planning':
                raise ValueError('It is being worked out: press Stop.')
            self._idle('setup', 'paused', 'done')
            if self.state['made'] or self.state.get('ask'):
                raise ValueError('The arm has moved pieces already, so the board is not the game\'s any more. Press '
                                 '"Leave the rest to me" instead.')
            self.state = None
            self.app.save()

    def finish(self):
        """You say that every piece stands where it starts: a new game."""
        with self.app.lock:
            self._idle('done')
            self.app._refuse_while_held('a new game would leave it there')
            state, self.state = self.state, None
            try:
                self.app.new_game()
            except BaseException:
                self.state = state
                raise

    # -- the app closed in the middle
    def pick_up(self):
        """As the app starts: what the carry that was going came to, by its record; if none says, you are asked."""
        st = self.state
        if not self.on or st['stage'] not in ('planning', 'going'):
            return
        if st['stage'] == 'planning':
            if st['made']:
                return self._stage('done')
            self.state = None
            return self.app.save()
        now = st.pop('now', None)
        if now is None:
            return self._stage('paused', 'The app was closed in between.')
        trial = self._trial(now['began'])
        self._came_of(trial, now, True) if trial else self._ask(now, 'The app was closed while the arm was at it.')
        return None

    # -- what the page shows
    def shown(self):
        if not self.on:
            return None
        st = self.state
        job = self.app.runner.job
        todo = [*st.get('todo', []), *st.get('later', [])]
        times = [m['cycle_s'] + 20 for m in st['made'] if m.get('cycle_s')]
        each = sum(times) / len(times) if len(times) >= 3 else st.get('each_s')
        out = {k: st.get(k) for k in ('stage', 'note', 'position', 'beside', 'made', 'left', 'extra', 'yours', 'pieces',
                                      'at_home', 'ask', 'now', 'first')}
        out.update(todo=todo, seconds=round(each * len(todo)) if each else None, goal=cb.parse_fen(
            self.app.game_start_placement()))
        if st.get('left'):
            out['left'] = [e for e in st['left'] if st['position'].get(e['square']) != e['letter']]
        out['loose'] = sorted(at for at, letter in st['position'].items() if out['goal'].get(at) != letter)
        if st['stage'] == 'planning' and job is not None and job.name == 'reset_plan':
            found = [m for m in map(LINE.match, job.output()) if m]
            out['found'] = int(found[-1].group(1)) if found else 0
        return out


def text(carry):
    return f'{carry["from"]}-{carry["to"]}'


def title(carry):
    return f'The {name(carry["letter"])} to {carry["to"]}'
