# Copyright 2026 3VN Systems
# SPDX-License-Identifier: Apache-2.0
"""
chess_mover run by the page: the same program as in the Terminal, its
questions answered by buttons instead of the keyboard.

The mover asks at the Terminal (pick_place.ask, wait, go_on, the release
in so101_bus): it writes '>>> question ' and waits for a line. Run with
its input and output as pipes, the question is the last thing it wrote,
with no line end after it; the page shows it with buttons, and a button
writes the answer as a line, as a key and Enter would. Nothing about the
questions changes: the same words, the same answers, the same refusals.

Stop is Ctrl-C: SIGINT, which the mover takes as the person at the arm
stopping it (it holds the arm where it is, saves the record, and asks
before letting the arm go limp). It works however the app was started
(HEAR_STOP). A run that has not taken it after STOP_LATE s is late, and
the page says so and what to do: cut the arm's power, or answer the
question the run still waits at. The app does not kill a late run: it
would then neither save its record nor ask before letting the arm go.

Only one program at a time: the servo board's port, and the camera, take
one user.
"""

import codecs
import os
import re
import signal
import subprocess
import sys
import threading
import time

PROMPT = re.compile(r'(?:^|\n)>>> (.*) $', re.S)
KEEP_LINES = 2000

#: The kinds of question, by their words, and the buttons each gets:
#: (label, what is typed, style). The words come from pick_place and so101_bus.
KINDS = (
    ('go', 'Type go to switch torque on',
     [('Switch torque on: the arm moves', 'go', 'primary'), ('Not now', 'no', 'quiet')]),
    ('release', 'release torque',
     [('I am holding it: let it go limp', '', 'primary'), ('Keep it holding', 'keep', 'quiet')]),
    # A small correction by hand (arm/by_hand.py): the page draws the ways to move from the question.
    ('by_hand', '[by hand:',
     [('It is right: go on', '', 'primary'), ('Stop here', 'stop', 'danger')]),
    ('step', '[Enter goes on; anything else stops]',
     [('Go on', '', 'primary'), ('Stop here', 'stop', 'danger')]),
    ('confirm', '[Enter; q quits]',
     [('Yes', '', 'primary'), ('No: stop', 'q', 'danger')]),
    # Measuring the board: the wrist camera found by its fingers, white's side by the pieces.
    ('jaw', 'its white finger is out of the wrist',
     [('I closed it: look again', '', 'primary'), ('Stop', 'q', 'danger')]),
    ('fingers', 'No camera showed the gripper\'s fingers',
     [('Look again', '', 'primary'), ('Stop', 'q', 'danger')]),
    ('white', 'Type here where white sits', None),       # its two sides, from the question
    # Measuring a landing: the piece's middle clicked in the picture the arm took, on the page (the pixel is
    # typed for you); a click on another square than the move's.
    ('click', 'Click the middle of the',
     [('Skip', '', 'quiet')]),
    ('landing', 'Is that the piece the move put on',
     [('Yes, that is the piece', 'y', 'primary'), ('No, another piece', '', 'quiet')]),
)

#: The ways a correction by hand may go, as by_hand.PAD has them.
PAD = re.compile(r'\s*\[by hand: ([^;\]]+), then mm;[^\]]*\]')
#: What to click, in which picture, how wide its top is there.
CLICK = re.compile(r'Click the middle of the (.+?) in (.+\.png), its top (\d+) px wide')
WHITE_PAIR = re.compile(r'seen from the arm: (\w+) or (\w+)')

#: Every run starts as these lines, which give Ctrl-C back its default and then become the mover (exec: the
#: same process). A child inherits Ctrl-C ignored or blocked, and Python then leaves it so: in an app started
#: as a script's background job (`server.py ... &`: the shell has it ignore Ctrl-C) Stop did nothing, and the
#: arm went on (2026-12-23). Here, not in the server, so it holds for whatever starts a run; and not by
#: preexec_fn, which can hang in a program with threads.
HEAR_STOP = '''\
import os, signal, sys
signal.signal(signal.SIGINT, signal.SIG_DFL)
signal.pthread_sigmask(signal.SIG_UNBLOCK, {signal.SIGINT})
os.execvp(sys.argv[1], sys.argv[1:])
'''
#: s: a run that has not taken a Stop by then is late. It takes well under one, a second or two if a camera is
#: just opening.
STOP_LATE = 3.0
#: What the mover writes once it has stopped, the arm holding where it is.
HAS_STOPPED = re.compile(r'\s*(stopped|STOPPED)\b')
#: The answers that stop a run or leave the arm holding.
STOP_ANSWERS = ('no', 'stop', 'q', 'keep')
#: The runs that never move the arm: late, they are no reason to cut its power (it may be holding itself up).
#: One that comes to move it has to leave this list.
NEVER_MOVE = ('board', 'reach', 'reset_plan')

#: What a move of the lab's arm comes to that you stop, or do not let it make.
BACK = 'Stopped: the arm and the pieces are back where they were.'

#: The kinds of question Auto answers for you, and with what: y where your button sends an empty line. The session log
#: tells the two apart by it, and no answer of Auto's can let the arm go limp: that takes an empty line. The other
#: kinds need your hands, your eyes or a click.
AUTO = {'go': 'go', 'confirm': 'y', 'step': 'y', 'by_hand': 'y'}
#: The jaw, or the piece in it, where the mover meant to bring it. Where it could not, it says so in this same question
#: ("6 mm off the pawn on e7", "but would come down on a piece beside it") and counts on you to say no.
IN_PLACE = re.compile(r'The (?:jaw is over the \w+ on|jaw is open round the \w+ on|\w+ is over) ([a-h][1-8]), '
                      r'about to (?:go down|close|be let go)\. Is it right\?')
#: What the mover says when a captured piece goes to the first spot again: whether you cleared it, it cannot know.
NO_SPOT = 'no free spot left beside the board'
#: s: how long the page says that the arm is about to move before Auto gives the go; and a page not heard from for
#: so long is gone, and Stop with it.
AUTO_WAIT = 3.0
PAGE_GONE = 3.0


def classify(text):
    """(kind, the question without its keyboard hint, buttons or None for a typed answer)."""
    for kind, words, buttons in KINDS:
        if words in text:
            shown = re.sub(r'\s*\[(Enter|anything|q quits)[^\]]*\]\s*$', '', text).strip()
            shown = shown.replace('Type go to switch torque on:', 'Switch torque on?')
            shown = re.sub(r',? then press Enter on an empty line to release torque; anything else keeps it '
                           r'holding\.?', '.', shown)
            shown = re.sub(r',? then Enter(?: to look again)? \(q stops\)$', '.', shown)
            shown = re.sub(r'\s*\(q stops\)$', '', shown)
            if kind == 'by_hand':
                shown = PAD.sub('', shown)
            if kind == 'white':
                pair = WHITE_PAIR.search(text)
                shown = 'The pieces did not say where white sits. Where does white sit, seen from the arm?'
                buttons = ([(f'White sits {side}', side, 'primary') for side in pair.groups()]
                           + [('Stop', 'q', 'danger')]) if pair else None
            if kind == 'landing':
                shown = shown.split('?')[0] + '?'
            if kind == 'click':
                shown = shown.split(' in ')[0] + '.'
            return kind, shown, buttons
    return 'other', text.strip(), None


def only_stops(question):
    """The question after a Stop: only its answers that stop (one without any: q, which the mover takes as stop)."""
    left = [b for b in question['buttons'] or [] if b['answer'] in STOP_ANSWERS]
    question = {k: v for k, v in question.items() if k not in ('pad', 'picture', 'wide')}
    return dict(question, buttons=left or [{'label': 'Stop', 'answer': 'q', 'style': 'danger'}])


def by_itself(job, question):
    """What Auto answers to `question`, asked by the run `job`, or None: it is left to you."""
    kind, asked = question['kind'], question['raw']
    if kind == 'by_hand':
        at = IN_PLACE.match(asked)
        if not at or job.moved_by_hand(at.group(1)):
            return None
    if kind == 'confirm':                       # is it clear? Any other yes would be to something it does not know
        spot = 'is that spot clear' in asked
        if not (spot or 'is the table clear' in asked) or (spot and any(NO_SPOT in line for line in job.output())):
            return None
    return AUTO.get(kind)


class Job:
    """One run of a program whose questions the page answers."""

    def __init__(self, name, argv, cwd, env=None, log_path=None, title=None, meta=None):
        self.name, self.argv, self.cwd = name, list(argv), cwd
        self.title = title or name
        self.meta = dict(meta or {})
        self.env = dict(os.environ if env is None else env, PYTHONUNBUFFERED='1')
        self.log_path = log_path
        self.log_start = 0
        self.lines = []
        self.partial = ''
        self.question = None
        self.asked = 0
        self.answers = []
        self.started = self.ended = None
        self.returncode = None
        self.stopped = False
        self.stop_at = None         # when Stop was pressed (monotonic), until the run has taken it
        self.proc = None
        self.lock = threading.Lock()
        self.done = threading.Event()
        self.on_end = []

    def start(self):
        if self.log_path is not None and os.path.exists(self.log_path):
            self.log_start = os.path.getsize(self.log_path)
        self.started = time.time()
        self.proc = subprocess.Popen([sys.executable, '-I', '-S', '-c', HEAR_STOP, *self.argv], cwd=self.cwd,
                                     env=self.env, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                     stderr=subprocess.STDOUT, bufsize=0)
        self.reader = threading.Thread(target=self._read, name=f'job-{self.name}', daemon=True)
        self.reader.start()
        return self

    def _read(self):
        decoder = codecs.getincrementaldecoder('utf-8')('replace')
        fd = self.proc.stdout.fileno()
        while True:
            try:
                chunk = os.read(fd, 4096)
            except OSError:
                chunk = b''
            if not chunk:
                break
            self._take(decoder.decode(chunk))
        self._take(decoder.decode(b'', final=True))
        self.proc.wait()
        with self.lock:
            if self.partial:
                self.lines.append(self.partial)
                self.partial = ''
            self.question = self.stop_at = None
            self.returncode = self.proc.returncode
            self.ended = time.time()
            for pipe in (self.proc.stdin, self.proc.stdout):
                try:
                    pipe.close()
                except OSError:
                    pass
        for hook in self.on_end:
            try:
                hook(self)
            except Exception as exc:  # noqa: BLE001
                with self.lock:
                    self.lines.append(f'  (the app, after the run: {exc})')
        self.done.set()

    def _take(self, text):
        if not text:
            return
        with self.lock:
            if self.question is not None or self.partial.startswith('>>> '):
                # A question left unanswered (Stop, or the end of input): it keeps its own line.
                self.lines.append(self.partial)
                self.partial = ''
            text = (self.partial + text).replace('\r\n', '\n')
            *whole, self.partial = text.split('\n')
            self.lines.extend(whole)
            del self.lines[:-KEEP_LINES]
            if any(HAS_STOPPED.match(line) for line in whole):
                self.stop_at = None
            m = PROMPT.match('\n' + self.partial) if self.partial.startswith('>>> ') else None
            if m:
                kind, shown, buttons = classify(m.group(1))
                if kind == 'release':           # it has stopped: it asks before letting go
                    self.stop_at = None
                self.asked += 1
                self.question = {'id': self.asked, 'kind': kind, 'text': shown, 'raw': m.group(1),
                                 'buttons': [{'label': b[0], 'answer': b[1], 'style': b[2]}
                                             for b in buttons] if buttons else None}
                pad = PAD.search(m.group(1)) if kind == 'by_hand' else None
                if pad:
                    self.question['pad'] = pad.group(1).split()
                click = CLICK.match(m.group(1))
                if click:
                    self.question.update(picture=click.group(2), wide=int(click.group(3)))
                if self.stop_at is not None:    # the run missed the Stop, and went on to this
                    self.question = only_stops(self.question)
            else:
                self.question = None

    # -- the page
    def answer(self, text, question_id=None):
        with self.lock:
            if (self.question is None or self._stopping() == 'sent' or self.proc is None
                    or self.proc.poll() is not None):
                raise RuntimeError('nothing is waiting for an answer')
            if question_id is not None and int(question_id) != self.question['id']:
                raise RuntimeError('that question has been answered already')
            self.answers.append({'question': self.question['raw'], 'answer': text, 'at': time.time()})
            self.question = None
            if self.stop_at is not None:        # an answer that stops it: it has as long again to do so
                self.stop_at = time.monotonic()
            self.lines.append(self.partial + text)
            self.partial = ''
            try:
                self.proc.stdin.write((text.replace('\n', ' ') + '\n').encode())
                self.proc.stdin.flush()
            except (OSError, ValueError) as exc:
                raise RuntimeError('the run ended before the answer reached it') from exc

    def went(self):
        """The answer that gave the go ({'question', 'answer', 'at'}), or None: not given yet."""
        return next((a for a in self.answers if a['answer'].split()[:1] == ['go']), None)

    def moved_by_hand(self, square):
        """Whether you moved the jaw a few mm at `square` in this run: if it is right there is then yours to say."""
        return any('[by hand:' in a['question'] and f' {square}' in a['question'] and a['answer'] not in ('', 'y')
                   for a in self.answers)

    def stop(self):
        """Ctrl-C, as at the Terminal: the mover holds the arm where it is and asks before letting go."""
        if self.proc is None or self.proc.poll() is not None:
            return False
        with self.lock:
            self.stopped = True
            if self.stop_at is None:            # pressed again, a late Stop is still as late
                self.stop_at = time.monotonic()
            if self.question is not None:
                # The question goes off the page at once: a late click on it must not answer the next
                # one (after a stop, whether to let the arm go limp). A run that missed the Stop still
                # waits at it, so once late it comes back: under a new number, with only what stops.
                self.asked += 1
                self.question = only_stops(dict(self.question, id=self.asked))
        self.proc.send_signal(signal.SIGINT)
        return True

    def _stopping(self):
        """
        A Stop the run has not taken yet: None if there is none; 'sent' while it has time to, no question
        shown; then late, by where the run stands, for the page's words: 'waiting' at a question, 'still'
        if it is one that never moves the arm, else 'moving' (it may be). Called with the lock held.
        """
        if self.stop_at is None or self.ended is not None:
            return None
        if time.monotonic() - self.stop_at < STOP_LATE:
            return 'sent'
        return 'waiting' if self.question is not None else 'still' if self.name in NEVER_MOVE else 'moving'

    def stop_late(self):
        with self.lock:
            return self._stopping() not in (None, 'sent')

    def kill(self):
        if self.proc is not None and self.proc.poll() is None:
            self.proc.kill()

    @property
    def running(self):
        """Until the app has noted what came of it (on_end), not only until the program is gone."""
        return self.proc is not None and not self.done.is_set()

    @property
    def ending(self):
        """Asked from one of its own on_end: the program is gone, and the run that follows it may start."""
        return self.proc is not None and self.proc.poll() is not None and threading.current_thread() is self.reader

    def log_lines(self, limit=400):
        """What the mover wrote to session.log since this run began (another program's lines too)."""
        if self.log_path is None or not os.path.exists(self.log_path):
            return []
        with open(self.log_path, 'rb') as f:
            f.seek(self.log_start)
            text = f.read().decode('utf-8', 'replace')
        return text.splitlines()[-limit:]

    def output(self):
        with self.lock:
            return list(self.lines) + ([self.partial] if self.partial else [])

    def state(self, with_output=True):
        with self.lock:
            stopping = self._stopping()
            out = {'name': self.name, 'title': self.title, 'meta': self.meta, 'running': self.running,
                   'question': None if stopping == 'sent' else self.question, 'returncode': self.returncode,
                   'stopped': self.stopped, 'stopping': stopping, 'started': self.started, 'ended': self.ended}
        if with_output:
            out['log'] = self.log_lines()
            out['output'] = self.output()[-300:]
        return out

    def wait(self, timeout=None):
        return self.done.wait(timeout)


class Runner:
    """At most one job at a time: the servo board's port and the camera take one user."""

    def __init__(self):
        self.job = None
        self.history = []
        self.lock = threading.Lock()
        self.before_start = []

    def busy(self):
        return self.job is not None and self.job.running

    def start(self, job):
        with self.lock:
            if self.busy() and not self.job.ending:
                raise RuntimeError(f'{self.job.title} is still running: wait for it, or press Stop')
            for hook in self.before_start:
                hook(job)
            if self.job is not None:
                self.history.append(self.job)
                del self.history[:-20]
            self.job = job
            job.start()
        return job

    def stop(self):
        return self.job.stop() if self.busy() else False

    def answer(self, text, question_id=None):
        if self.job is None:
            raise RuntimeError('nothing is running')
        self.job.answer(text, question_id)

    def shutdown(self, wait=5.0):
        """The app closing: a running mover is stopped as Ctrl-C would, then given time to hold."""
        job = self.job
        if job is not None and job.running:
            job.stop()
            time.sleep(0.5)
            try:
                # No one left to answer: the release question reads the end of input as
                # "keep holding", so the arm stays up rather than falling.
                job.proc.stdin.close()
            except OSError:
                pass
            if not job.wait(wait):
                job.kill()


class Auto:
    """
    Presses the arm's buttons for you while it is on (by_itself: which). The run is the same one, so switched off, its
    next question waits for you again. The go is given only `wait` s after the page was told that the arm is about to
    move, and only while the page is there: Stop is on it. With a `wait` of 0 it is given at once, page or no page: for
    an arm that is only drawn. A stopped run gets no more answers.
    """

    def __init__(self, runner, answer, wait=AUTO_WAIT):
        self.runner, self.answer, self.wait = runner, answer, wait
        self.mark = None            # while on, the thread that presses knows itself by it; None: off
        self.told = None            # the go the page was told of: 'go' (its run, its number), 'since' and last 'heard'

    @property
    def on(self):
        return self.mark is not None

    def switch(self, on):
        if on == self.on:
            return
        self.told = None
        self.mark = mark = object() if on else None
        if on:
            threading.Thread(target=self._press, args=(mark,), name='auto', daemon=True).start()

    def _press(self, mark):
        try:
            while self.mark is mark:
                time.sleep(0.05)
                job = self.runner.job
                question = job.question if job is not None and not job.stopped else None
                says = question and by_itself(job, question)
                if not says or (question['kind'] == 'go' and not self._may_go((job, question['id']))):
                    continue
                if self.mark is mark:
                    try:
                        self.answer(says, question['id'])
                    except RuntimeError:
                        pass        # answered on the page, or stopped, just before
        finally:
            if self.mark is mark:
                self.mark = None    # no one presses any more: the page has the questions again

    def _may_go(self, go):
        told, now = self.told, time.monotonic()
        return not self.wait or (told is not None and told['go'] == go and now - told['since'] >= self.wait
                                 and now - told['heard'] < PAGE_GONE)

    def shown(self, job, question, page=True):
        """
        `question` as the page gets it: None where Auto answers at once, and the go with the seconds until Auto gives
        it ('auto_s'), counted from when the page was first told of it, or was back. `page`: whether it is the page
        that asks, with Stop on it. Anyone else who reads the state is told the same, and counts for nothing.
        """
        if question is None or not self.on or job.stopped or by_itself(job, question) is None:
            return question
        if question['kind'] != 'go' or not self.wait:
            return None
        go, now, told = (job, question['id']), time.monotonic(), self.told
        if told is None or told['go'] != go or now - told['heard'] >= PAGE_GONE:
            told = {'go': go, 'since': now}
        if page:
            self.told = dict(told, heard=now)
        return dict(question, auto_s=round(max(0.0, self.wait - (now - told['since'])), 1))
