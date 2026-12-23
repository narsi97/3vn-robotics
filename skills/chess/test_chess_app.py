#!/usr/bin/env python3
# Copyright 2026 3VN Systems
# SPDX-License-Identifier: Apache-2.0
"""
The chess app (skills/chess/app/), offline: no arm, no camera.

    .venv-host/bin/python -I skills/chess/test_chess_app.py
    QUICK=1 .venv-host/bin/python -I skills/chess/test_chess_app.py   leaves out the runs on the fakes

* the rules: legal moves counted against the standard positions (perft),
  move names, the end of a game, the pieces the arm may move;
* the opponents: random moves, a pretend Stockfish speaking UCI, held to
  the moves the arm can make;
* chess_mover's questions read from its output and answered, Stop as
  Ctrl-C (a pretend mover that asks with pick_place's own words), however
  the app was started, and what the page is told when a run does not take it;
* the setup's steps from the records, and what a failure says, in words;
* the server: only this computer and the app's own page may press its
  buttons; the camera check; the pieces file checked before it is saved;
* on the fakes (skills/chess/app/fake_mover.py, test_chess.py's FakeRig
  and FakeCamera, the real chess_mover run as the page runs it): the board
  measured from hand-held shots, the arm's first look, then a turn: your
  move clicked, the arm's chosen, planned, its questions answered from the
  page, the board nudged by a hand before it, and the pawn gripped where
  the board is now.

Each run on the fakes writes a pretend datasets/ folder under datasets/
(git leaves datasets/ out) and removes it.
"""

import json
import math
import os
import pathlib
import re
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import textwrap
import threading
import time
import unittest
import urllib.error
import urllib.request
from unittest import mock

import numpy as np
import yaml

HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path[:0] = [str(HERE / 'app'), str(HERE), str(ROOT / 'arm'), str(ROOT / 'vision')]
import engine  # noqa: E402
import game as chess  # noqa: E402
import jobs  # noqa: E402
import records  # noqa: E402
import server  # noqa: E402
import setup_flow as sf  # noqa: E402

QUICK = bool(os.environ.get('QUICK'))
PYTHON = sys.executable


def perft(position, depth):
    if depth == 0:
        return 1
    return sum(perft(position.play(m), depth - 1) for m in position.legal_moves())


def scratch_world(test):
    """A pretend datasets/ folder inside the repository (chess_mover writes paths from its top)."""
    import fake_mover  # noqa: PLC0415
    folder = pathlib.Path(tempfile.mkdtemp(prefix='chess-app-test-', dir=ROOT / 'datasets'))
    test.addCleanup(shutil.rmtree, folder, True)
    fake_mover.make_world(folder)
    return folder


# ------------------------------------------------------------------ the rules

class Rules(unittest.TestCase):

    def test_legal_moves_count_as_the_standard_positions_say(self):
        for fen, depth, want in (
                (chess.START, 3, 8902),
                ('r3k2r/p1ppqpb1/bn2pnp1/3PN3/1p2P3/2N2Q1p/PPPBBPPP/R3K2R w KQkq - 0 1', 2, 2039),
                ('8/2p5/3p4/KP5r/1R3p1k/8/4P1P1/8 w - - 0 1', 3, 2812),
                ('r3k2r/Pppp1ppp/1b3nbN/nP6/BBP1P3/q4N2/Pp1P2PP/R2Q1RK1 w kq - 0 1', 2, 264),
                ('rnbq1k1r/pp1Pbppp/2p5/8/2B5/8/PPP1NnPP/RNBQK2R w KQ - 1 8', 2, 1486)):
            self.assertEqual(perft(chess.Position(fen), depth), want, fen)

    def test_moves_are_named_as_a_move_list_writes_them(self):
        p = chess.Position()
        self.assertEqual(p.san('g1f3'), 'Nf3')
        p = chess.Position('r3k2r/8/8/3p4/4P3/8/8/R3K2R w KQkq - 0 1')
        self.assertEqual(p.san('e4d5'), 'exd5')
        self.assertEqual(p.san('e1g1'), 'O-O')
        self.assertEqual(p.san('e1c1'), 'O-O-O')
        self.assertEqual(p.san('a1d1'), 'Rd1')          # the king stands between the other rook and d1
        p = chess.Position('6k1/8/8/8/8/8/4K3/R6R w - - 0 1')
        self.assertEqual(p.san('a1d1'), 'Rad1')         # here the other rook could go there too
        p = chess.Position('7k/4P3/8/8/8/8/8/K7 w - - 0 1')
        self.assertEqual(p.san('e7e8q'), 'e8=Q+')
        self.assertEqual(p.move_from_san('e8=Q'), 'e7e8q')

    def test_the_end_of_a_game(self):
        g = chess.Game()
        for m in ('f2f3', 'e7e5', 'g2g4', 'd8h4'):
            g.push(m, 'test')
        self.assertEqual(g.status(), ('0-1', 'checkmate'))
        self.assertEqual(g.moves[-1]['san'], 'Qh4#')
        stalemate = chess.Game('7k/5Q2/6K1/8/8/8/8/8 b - - 0 1')
        self.assertEqual(stalemate.status(), ('1/2-1/2', 'stalemate'))
        kings = chess.Game('8/8/4k3/8/8/4K3/8/8 w - - 0 1')
        self.assertEqual(kings.status()[0], '1/2-1/2')
        with self.assertRaises(ValueError):
            chess.Game().push('e2e5', 'test')

    def test_a_game_round_trips_and_takes_back(self):
        g = chess.Game(chess.start_fen('pk'))
        g.push('e2e4', 'you')
        g.push('e7e5', 'arm', trial='datasets/trials/chess-x.yaml')
        again = chess.Game.from_record(json.loads(json.dumps(g.as_record())))
        self.assertEqual(again.position.fen(), g.position.fen())
        self.assertEqual(again.moves[1]['trial'], 'datasets/trials/chess-x.yaml')
        self.assertEqual(again.undo()['uci'], 'e7e5')
        self.assertEqual(again.position.turn, 'b')

    def test_the_pieces_the_arm_handles_today(self):
        self.assertEqual(chess.start_fen('pk'), '4k3/pppppppp/8/8/8/8/PPPPPPPP/4K3 w - - 0 1')
        self.assertTrue(chess.start_fen('pnbrqk').startswith('rnbqkbnr/'))
        p = chess.Position('rnbqkbnr/pppppppp/8/8/4P3/8/PPPP1PPP/RNBQKBNR b KQkq - 0 1')
        self.assertIsNone(chess.arm_can_make(p, 'e7e5', 'pk', []))
        self.assertIn('knight', chess.arm_can_make(p, 'g8f6', 'pk', []))
        self.assertIn('a5', chess.arm_can_make(p, 'a7a5', 'pk', ['a5', 'h5']))
        castle = chess.Position('r3k2r/8/8/8/8/8/8/R3K2R b kq - 0 1')
        self.assertEqual(sorted(chess.touched_squares(castle, 'e8g8')), ['e8', 'f8', 'g8', 'h8'])
        ep = chess.Position('8/8/8/3pP3/8/8/8/K6k w - d6 0 1')
        self.assertIn('d5', chess.touched_squares(ep, 'e5d6'))


# ------------------------------------------------------------------ the opponents

PRETEND_STOCKFISH = textwrap.dedent('''\
    import sys
    for line in sys.stdin:
        words = line.split()
        if not words:
            continue
        if words[0] == 'uci':
            print('id name pretend'); print('uciok', flush=True)
        elif words[0] == 'isready':
            print('readyok', flush=True)
        elif words[0] == 'go':
            moves = words[words.index('searchmoves') + 1:] if 'searchmoves' in words else ['e2e4']
            print('info depth 1'); print('bestmove ' + moves[-1], flush=True)
        elif words[0] == 'quit':
            break
''')


class Opponents(unittest.TestCase):

    def test_random_moves_come_from_the_moves_allowed(self):
        o = engine.RandomOpponent(seed=1)
        for _ in range(20):
            move, how = o.choose(chess.START, ['e2e4', 'd2d4'])
            self.assertIn(move, ('e2e4', 'd2d4'))
        with self.assertRaises(ValueError):
            o.choose(chess.START, [])

    def test_without_stockfish_it_says_how_to_install_it_and_plays_random(self):
        from unittest import mock  # noqa: PLC0415
        with mock.patch.object(engine, 'find_stockfish', lambda: None):
            o, note = engine.make_opponent('stockfish', 3, seed=1)
        self.assertIsInstance(o, engine.RandomOpponent)
        self.assertIn('brew install stockfish', note)

    def test_stockfish_is_held_to_the_moves_the_arm_can_make(self):
        tmp = pathlib.Path(tempfile.mkdtemp(prefix='chess_app_uci_'))
        self.addCleanup(shutil.rmtree, tmp, True)
        script = tmp / 'stockfish'
        script.write_text(f'#!{PYTHON}\n' + PRETEND_STOCKFISH)
        script.chmod(0o755)
        o, note = engine.make_opponent('stockfish', 5, stockfish=str(script))
        self.addCleanup(o.close)
        self.assertIsInstance(o, engine.StockfishOpponent)
        move, how = o.choose(chess.START, ['d2d4', 'a2a3'])
        self.assertEqual(move, 'd2d4')       # the pretend engine answers the last of searchmoves, sorted
        self.assertIn('level 5', how)

    @unittest.skipUnless(engine.find_stockfish(), 'Stockfish is not installed (brew install stockfish)')
    def test_the_real_stockfish_plays_only_what_the_arm_can_make(self):
        mate = '6k1/5ppp/8/8/8/8/8/R5K1 w - - 0 1'    # Ra8 mates on the back rank
        o = engine.StockfishOpponent(engine.find_stockfish(), level=20, think_ms=300)
        self.addCleanup(o.close)
        self.assertEqual(o.choose(mate, ['a1a8', 'a1a2', 'g1f1'])[0], 'a1a8')
        move, how = o.choose(mate, ['a1a2', 'g1f1'])   # the mate out of the arm's reach: not played
        self.assertIn(move, ['a1a2', 'g1f1'])
        self.assertIn('level 20', how)


# ------------------------------------------------------------------ the mover's questions

PRETEND_MOVER = textwrap.dedent('''\
    import signal
    import sys
    import time
    sys.path.insert(0, {arm!r})
    import pick_place as pp
    import so101_bus as bus
    if {deaf}:
        signal.signal(signal.SIGINT, signal.SIG_IGN)      # Ctrl-C lost here, whatever the app does
    try:
        if pp.ask('Type go to switch torque on:') != 'go':
            raise KeyboardInterrupt
        print('  torque on, holding', flush=True)
        pp.wait('A piece will be put down off the board: is that spot clear?')
        pp.go_on('Go over the pawn on e7')
        print('  move over e7', flush=True)
        time.sleep({motion})
        pp.go_on('Down to it')
        print('  done', flush=True)
    except KeyboardInterrupt:
        print('  stopped', flush=True)
        time.sleep({closing})                             # its cameras closed, its record saved
        try:
            answer = input('\\n>>> Support the arm with a hand (the jaw lets go of anything it holds), then '
                           'press Enter on an empty line to release torque; anything else keeps it holding. ')
        except (KeyboardInterrupt, EOFError):
            answer = None
        print('  torque off' if answer == '' else '  Left holding, torque ON.', flush=True)
        sys.exit(1)
''')


class Questions(unittest.TestCase):

    def mover(self, name='move', deaf=False, motion=0.0, closing=0.0):
        tmp = pathlib.Path(tempfile.mkdtemp(prefix='chess_app_mover_'))
        self.addCleanup(shutil.rmtree, tmp, True)
        script = tmp / 'mover.py'
        script.write_text(PRETEND_MOVER.format(arm=str(ROOT / 'arm'), deaf=deaf, motion=motion, closing=closing))
        job = jobs.Job(name, [PYTHON, '-I', str(script)], cwd=str(ROOT), title='a pretend move')
        self.addCleanup(job.kill)
        return job.start()

    def question(self, job, timeout=20, after=0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            q = job.state(with_output=False)['question']
            if q and q['id'] > after:
                return q
            if job.done.is_set():
                self.fail('the run ended without asking: ' + '\n'.join(job.output()))
            time.sleep(0.02)
        self.fail('no question: ' + '\n'.join(job.output()))

    def into_the_motion(self, job):
        """Its questions answered up to the pretend arm moving. The last question's number."""
        n = 0
        for answer in ('go', '', ''):
            n = self.question(job, after=n)['id']
            job.answer(answer, n)
        self.until(job, lambda: '  move over e7' in job.output(), 'the arm never moved')
        return n

    def until(self, job, true, why, timeout=10):
        end = time.monotonic() + timeout
        while not true():
            if time.monotonic() > end:
                self.fail(f'{why}: {job.state(with_output=False)}\n' + '\n'.join(job.output()))
            time.sleep(0.02)

    def stopping(self, job):
        return job.state(with_output=False)['stopping']

    def test_the_movers_board_and_landing_questions_get_their_own_buttons(self):
        # As chess_mover asks them (its board: the camera by its fingers, white by the pieces; its look).
        asked = {
            'jaw': ("The jaw is open 95 deg: its white finger is out of the wrist camera's view. Close it by "
                    'hand until nearly shut, then Enter (q stops)', ['', 'q']),
            'fingers': ("No camera showed the gripper's fingers at the bottom of its picture. Lift the arm so "
                        'the fingers are in the light, the jaw nearly closed, then Enter to look again (q stops)',
                        ['', 'q']),
            'white': ('The pieces did not say. Type here where white sits, seen from the arm: left or right '
                      '(q stops)', ['left', 'right', 'q']),
            'landing': ('Is that the piece the move put on b5? y keeps it as where it landed; Enter or anything '
                        'else does not (a piece put back, or another one)', ['y', '']),
        }
        for want, (text, answers) in asked.items():
            kind, shown, buttons = jobs.classify(text)
            self.assertEqual(kind, want, text)
            self.assertEqual([b[1] for b in buttons], answers, text)
            self.assertNotIn('(q stops)', shown)
            self.assertNotIn('Enter', shown)

    def test_each_question_becomes_buttons_and_an_answer_goes_on(self):
        job = self.mover()
        q = self.question(job)
        self.assertEqual(q['kind'], 'go')
        self.assertEqual(q['text'], 'Switch torque on?')
        self.assertEqual(q['buttons'][0]['answer'], 'go')
        job.answer('go', q['id'])
        q = self.question(job)
        self.assertEqual(q['kind'], 'confirm')
        self.assertEqual(q['text'], 'A piece will be put down off the board: is that spot clear?')
        self.assertEqual([b['answer'] for b in q['buttons']], ['', 'q'])
        with self.assertRaises(RuntimeError):
            job.answer('', q['id'] - 1)             # an old question's button does nothing
        job.answer('', q['id'])
        q = self.question(job)
        self.assertEqual((q['kind'], q['text']), ('step', 'Go over the pawn on e7'))
        job.answer('', q['id'])
        q = self.question(job)
        job.answer('', q['id'])
        self.assertTrue(job.wait(20))
        self.assertEqual(job.returncode, 0)
        self.assertIn('  done', job.output())

    def test_stop_is_ctrl_c_and_the_arm_is_not_let_go_unasked(self):
        job = self.mover()
        q = self.question(job)
        job.answer('go', q['id'])
        q = self.question(job)
        self.assertTrue(job.stop())
        with self.assertRaises(RuntimeError):
            job.answer('', q['id'])              # the stopped question's Yes cannot answer the next one
        q = self.question(job, after=q['id'])
        self.assertEqual(q['kind'], 'release')
        self.assertIn('Support the arm with a hand', q['text'])
        self.assertEqual(q['buttons'][1]['answer'], 'keep')
        job.answer('keep', q['id'])
        self.assertTrue(job.wait(20))
        self.assertEqual(job.returncode, 1)
        self.assertIn('  Left holding, torque ON.', job.output())
        self.assertIn('Stopped', sf.explain(job.output(), job.returncode, job.stopped))

    def test_stop_works_in_an_app_that_was_started_deaf_to_ctrl_c(self):
        # A shell starts a script's background job (`server.py ... &`) with Ctrl-C ignored, and some
        # programs start theirs with signals blocked. A child inherits either: on 2026-12-23 Stop answered
        # "ok" in an app started so, and the (pretend) arm made 11 more motions.
        def ignored():
            return signal.signal, signal.SIGINT, signal.signal(signal.SIGINT, signal.SIG_IGN)

        def blocked():
            return signal.pthread_sigmask, signal.SIG_SETMASK, signal.pthread_sigmask(signal.SIG_BLOCK,
                                                                                       {signal.SIGINT})
        for start in (ignored, blocked):
            with self.subTest(start.__name__):
                undo, *was = start()
                try:
                    job = self.mover(motion=30)
                finally:
                    undo(*was)
                n = self.into_the_motion(job)
                self.assertTrue(job.stop())
                q = self.question(job, timeout=5, after=n)
                self.assertEqual(q['kind'], 'release', 'it stopped where it was, and asks before letting go')
                job.answer('keep', q['id'])
                self.assertTrue(job.wait(20))
                self.assertIn('  stopped', job.output())
                self.assertNotIn('  done', job.output())

    def test_a_run_that_goes_on_after_stop_is_not_shown_as_normal(self):
        job = self.mover(deaf=True, motion=2.0)
        with mock.patch.object(jobs, 'STOP_LATE', 0.5):
            n = self.into_the_motion(job)
            self.assertIsNone(self.stopping(job))
            job.stop()
            self.assertEqual(self.stopping(job), 'sent')
            self.until(job, lambda: self.stopping(job) != 'sent', 'the page was never told')
            self.assertEqual(self.stopping(job), 'moving', 'cut the power')
            job.stop()                             # pressed again and again: that must not hide it
            self.assertEqual(self.stopping(job), 'moving')
            # It comes to its next question: the arm waits there, and nothing on the page moves it on.
            q = self.question(job, after=n)
            self.assertEqual(self.stopping(job), 'waiting')
            self.assertEqual((q['kind'], q['text']), ('step', 'Down to it'))
            self.assertEqual([b['answer'] for b in q['buttons']], ['stop'])
            job.answer('stop', q['id'])
            q = self.question(job, after=q['id'])
            self.assertIsNone(self.stopping(job), 'it has stopped')
            self.assertEqual((q['kind'], [b['answer'] for b in q['buttons']]), ('release', ['', 'keep']))

    def test_a_question_comes_back_if_the_run_did_not_take_the_stop(self):
        # Stop takes the question off the page at once. A run that missed the Stop still waits at it: with
        # nothing left to answer it waited forever.
        job = self.mover(deaf=True)
        with mock.patch.object(jobs, 'STOP_LATE', 0.5):
            job.answer('go', self.question(job)['id'])
            asked = self.question(job, after=1)
            self.assertEqual([b['answer'] for b in asked['buttons']], ['', 'q'])
            job.stop()
            self.assertIsNone(job.state(with_output=False)['question'])
            back = self.question(job, after=asked['id'])
            self.assertEqual(self.stopping(job), 'waiting')
            self.assertEqual((back['kind'], back['text']), (asked['kind'], asked['text']))
            self.assertEqual([b['answer'] for b in back['buttons']], ['q'], 'only what stops it')
            with self.assertRaises(RuntimeError):
                job.answer('', asked['id'])        # a click on the question as it was: too late
            job.answer('q', back['id'])
            self.assertEqual(self.question(job, after=back['id'])['kind'], 'release')

    def test_a_stop_the_run_took_is_never_called_late(self):
        # Told to cut the power, the person would drop an arm that holds itself: not while a run that has
        # stopped closes its cameras, however long that takes.
        job = self.mover(motion=30, closing=2.5)
        with mock.patch.object(jobs, 'STOP_LATE', 1.0):
            n = self.into_the_motion(job)
            job.stop()
            told = set()
            self.until(job, lambda: told.add(self.stopping(job)) or job.state(with_output=False)['question'],
                       'it never asked')
            self.assertLessEqual(told, {'sent', None})
            self.assertEqual(self.question(job, after=n)['kind'], 'release')

    def test_a_run_that_never_moves_the_arm_is_no_reason_to_cut_its_power(self):
        job = self.mover(name='reach', deaf=True, motion=30)
        with mock.patch.object(jobs, 'STOP_LATE', 0.1):
            self.into_the_motion(job)
            job.stop()
            self.until(job, lambda: self.stopping(job) != 'sent', 'the page was never told')
            self.assertEqual(self.stopping(job), 'still')

    def test_after_a_stop_every_question_offers_only_what_stops(self):
        for asked, answers in (
                ('Type go to switch torque on:', ['no']),
                ('Down to it [Enter goes on; anything else stops]', ['stop']),
                ('Is that spot clear? [Enter; q quits]', ['q']),
                ('Support the arm with a hand, then press Enter on an empty line to release torque; anything '
                 'else keeps it holding.', ['keep']),
                ('No click. Measured by hand? Type how far it is off, or Enter to skip:', ['q']),
                ('Something the page has no buttons for', ['q'])):
            kind, _, buttons = jobs.classify(asked)
            left = jobs.only_stops({'kind': kind, 'buttons': [{'label': b[0], 'answer': b[1], 'style': b[2]}
                                                              for b in buttons] if buttons else None})
            self.assertEqual([b['answer'] for b in left['buttons']], answers, asked)

    def test_the_app_closing_leaves_the_arm_holding(self):
        runner = jobs.Runner()
        job = self.mover()
        runner.job = job
        q = self.question(job)
        job.answer('go', q['id'])
        self.question(job)
        runner.shutdown(wait=10)
        self.assertTrue(job.done.is_set())
        self.assertIn('  Left holding, torque ON.', job.output())


# ------------------------------------------------------------------ what a failure says

class FailureWords(unittest.TestCase):

    def test_what_the_mover_says_comes_out_in_plain_words(self):
        for said, words in (
                ('Give the serial port: found none. Is the arm plugged in and powered?', 'servo board is not found'),
                ('  torque is on for shoulder_pan, elbow_flex. This never moves the arm: release it first',
                 'press Rest'),
                ('  camera 0 did not open. On macOS, the terminal running this needs camera permission',
                 'needs camera permission'),
                ('camera 1 gives 1280 x 720, not 640 x 480. The calibration and the profile are for',
                 'wrong camera'),
                ('  no shot taken', 'never saw all 49 inner corners'),
                ('  wrote datasets/calibration/chess-board-x.yaml, NOT to be used: the shots put the board 9 mm '
                 'apart. Hold the arm still a moment longer', 'the shots put the board 9 mm apart'),
                ('  WARN  either white is not on the side given ... a1 comes out LIGHT', 'a1 came out light'),
                ('  no board yet: make chess-board WHITE=<side> first', 'Measure the board'),
                ('  the reach map is for datasets/a.yaml, not the board in use', 'run the reach map again'),
                ('  STOPPED: a1 failed the reach check: the arm cannot work there', 'a1 is out of the arm'),
                ('  STOPPED: the board was not found from the look: 12 corners', 'could not find the board'),
                ('  STOPPED: missed the pawn on e7: nothing in the jaw', 'the pawn on e7 was not where'),
                ('  STOPPED: over e4 -> down: the gripper comes 1 mm from the pawn on d5', '1 mm from the pawn on d5'),
                ('  STOPPED: servo error flags before arming: {"gripper": 32}', 'Rest), then power it off and on'),
                # A joint left behind is no servo error: the arm holds itself up, so never "power it off".
                ('  STOPPED: wrist_roll fell 15 deg behind its goal mid-move: blocked or overloaded. Holding where '
                 'it is.', 'Do not switch its power off'),
                ('  STOPPED: wrist_roll stopped 12 deg short: blocked, overloaded, or calibration is off',
                 'wrist_roll joint stopped 12 deg short')):
            got = sf.plain(said)
            self.assertIsNotNone(got, said)
            self.assertIn(words, got, said)

    def test_a_run_that_ended_well_says_nothing_and_one_that_crashed_says_so(self):
        self.assertIsNone(sf.explain(['  wrote x. Next: make chess-reach'], 0))
        crash = sf.explain(['Traceback (most recent call last):', '  File "x"', 'KeyError: 3'], 1)
        self.assertIn('stopped with an error', crash)
        last = sf.explain(['  something odd'], 1)
        self.assertIn('something odd', last)


# ------------------------------------------------------------------ the setup's steps from the records

class SetupSteps(unittest.TestCase):

    def setUp(self):
        self.data = pathlib.Path(tempfile.mkdtemp(prefix='chess-app-steps-', dir=ROOT / 'datasets'))
        self.addCleanup(shutil.rmtree, self.data, True)
        for sub in ('calibration', 'trials', 'chess'):
            (self.data / sub).mkdir()
        shutil.copy(ROOT / 'datasets/calibration/chess-pieces.yaml', self.data / 'calibration')
        self.paths = sf.Paths(ROOT, self.data)

    def board(self, stamp, **extra):
        record = {'white_sits': 'far', 'camera': '0', 'board': {'centre_mm': [289, -12, 25]},
                  'fit': {'apart_mm': [0.5, 0.6], 'colours': {'a1_dark': True}}, 'mean_known_to_mm': 0.4,
                  'tilt_deg': 1.2, 'shots': [{'image': 'datasets/chess/board-x/shot-0.png'}], **extra}
        path = self.data / f'calibration/chess-board-{stamp}.yaml'
        path.write_text(yaml.safe_dump(record))
        return path

    def test_nothing_measured_yet_says_what_to_do(self):
        step = sf.board_step(self.paths)
        self.assertEqual(step['state'], 'todo')
        self.assertIn('Take every piece off the board', step['summary'])
        self.assertEqual(sf.reach_step(self.paths)['state'], 'todo')
        self.assertIn('Measure the board first', sf.look_step(self.paths)['summary'])

    def test_a_measurement_shows_its_shots_and_the_ones_left_out(self):
        path = self.board('2026-12-21_150000', shots_a_square_off=[{'image': 'datasets/chess/board-x/shot-5.png'}])
        (self.data / 'calibration/chess-board-latest.txt').write_text(path.name)
        step = sf.board_step(self.paths)
        self.assertEqual(step['state'], 'done')
        self.assertEqual(len(step['record']['shots']), 1)
        self.assertEqual(len(step['record']['left_out']), 1)
        self.assertIn('1 left out', step['summary'])
        self.assertIsNone(step['record']['shots'][0]['url'], 'a picture not on this computer has no address')

    def test_a_try_not_used_says_why(self):
        good = self.board('2026-12-21_150000')
        (self.data / 'calibration/chess-board-latest.txt').write_text(good.name)
        self.board('2026-12-21_160000', not_used=['the shots put the board 9 mm apart'])
        step = sf.board_step(self.paths)
        self.assertEqual(step['state'], 'warn')
        self.assertIn('9 mm apart', step['summary'])
        self.assertIn('9 mm apart', step['rejected']['why'][0])

    def test_a_reach_map_for_another_board_is_refused(self):
        good = self.board('2026-12-21_150000')
        (self.data / 'calibration/chess-board-latest.txt').write_text(good.name)
        reach = self.data / 'calibration/chess-reach-2026-12-21_150100.yaml'
        reach.write_text(yaml.safe_dump({'board': 'datasets/calibration/chess-board-older.yaml',
                                         'refused': ['a1'], 'capture_spot_mm': [1, 2, 3]}))
        (self.data / 'calibration/chess-reach-latest.txt').write_text(reach.name)
        step = sf.reach_step(self.paths)
        self.assertEqual(step['state'], 'fail')
        self.assertIn('run the reach map again', step['summary'])
        reach.write_text(yaml.safe_dump({'board': self.paths.plain(good), 'refused': ['a1', 'h1'],
                                         'capture_spot_mm': None}))
        step = sf.reach_step(self.paths)
        self.assertIn('2 squares out of reach: a1, h1', step['summary'])
        self.assertIn('captures will be refused', step['summary'])

    def test_a_pieces_file_is_checked_before_it_is_saved(self):
        text = (ROOT / 'datasets/calibration/chess-pieces.yaml').read_text()
        self.assertIsNone(sf.check_pieces_text(text))
        self.assertIn('line', sf.check_pieces_text(text + '\n  bad: [\n'))
        no_king = text.replace('  king:', '  kong:')
        self.assertIn('king', sf.check_pieces_text(no_king))
        high = text.replace('king:   {height_mm: 45', 'king:   {height_mm: 11')
        self.assertIn('above its top', sf.check_pieces_text(high))
        step = sf.pieces_step(self.paths)
        self.assertEqual(step['state'], 'done')
        self.assertEqual({r['piece'] for r in step['table']}, set(chess.NAMES.values()))

    def test_place_warns_of_pieces_the_arm_cannot_move(self):
        state = {'board': chess.Position(chess.START).pieces(), 'arm_side': 'b', 'fen': chess.START,
                 'white_sits': 'far'}
        step = sf.place_step(state, ['a8', 'h7'])
        self.assertEqual(step['state'], 'warn')
        self.assertTrue(any('a8, h7' in w for w in step['warnings']))
        self.assertTrue(any('Knights' in w for w in step['warnings']))

    def test_the_records_page_counts_from_the_trials(self):
        for name, outcome, cycle, landed in (('chess-2026-12-21_130000.yaml', 'done', 60.0, 6.7),
                                             ('chess-2026-12-21_140000.yaml', 'stopped: missed the pawn on b7: '
                                                                              'nothing in the jaw', None, None),
                                             ('chess-2026-12-21_150000.yaml', None, None, None)):
            record = {'move': 'e7e5', 'outcome': outcome, 'plan': [{'piece': 'pawn', 'from': 'e7', 'to': 'e5',
                                                                     'clear_mm': float('inf')}]}
            if cycle:
                record['cycle_s'] = cycle
            if landed:
                record['landed'] = [{'square': 'e5', 'off_centre_mm': landed}]
            (self.data / 'trials' / name).write_text(yaml.safe_dump(record))
        out = records.listing(self.paths)
        sm = out['summary']
        self.assertEqual((sm['records'], sm['tried'], sm['done'], sm['stopped']), (3, 2, 1, 1))
        self.assertEqual((sm['cycle_s_mean'], sm['landing_mm_mean']), (60.0, 6.7))
        self.assertIsNone(out['trials'][2]['plan'][0]['clear_mm'], 'inf is no number for the page')
        self.assertIn('the pawn on b7 was not where', out['trials'][1]['outcome_words'])
        self.assertTrue(out['trials'][0]['planned_only'])

    def test_the_wrists_turn_on_the_carry_from_the_mover_or_from_its_rolls(self):
        # The mover keeps carry_turn_deg since 2026-12-22; c7c6 at 00:29 (14 -> 191 deg) came before.
        new = {'piece': 'pawn', 'from': 'd7', 'to': 'd6', 'line': 'along the file toward 8',
               'place_line': 'along the rank toward h', 'carry_turn_deg': 45.2}
        old = {'piece': 'pawn', 'from': 'c7', 'to': 'c6', 'line': 'along the file toward 8',
               'targets': {'over_from': {'wrist_roll': 0.2418}, 'over_to': {'wrist_roll': 3.3334}}}
        self.assertEqual(records.carry_turn(new), 45.2)
        self.assertEqual(records.carry_turn(old), 177.1)
        self.assertIsNone(records.carry_turn({'piece': 'pawn'}))
        (self.data / 'trials' / 'chess-2026-12-22_002940.yaml').write_text(yaml.safe_dump(
            {'move': 'c7c6', 'outcome': 'done', 'plan_after_look': [old], 'plan': [new]}))
        step = records.listing(self.paths)['trials'][0]['plan'][0]
        self.assertEqual((step['carry_turn_deg'], step['place_line']), (177.1, None), 'the plan after the look')


# ------------------------------------------------------------------ the server

class Server(unittest.TestCase):

    def setUp(self):
        world = scratch_world(self)
        import chess_mover as cm  # noqa: PLC0415
        self.app = server.App(sf.Paths(ROOT, world), fake_world=world,
                              opener=__import__('camera').FakeOpener(cm.board_at('250,-12,177,25')), seed=1)
        self.addCleanup(self.app.close)
        self.http = server.serve(self.app, 0)
        port = self.http.server_address[1]
        self.http.RequestHandlerClass.port = port
        threading.Thread(target=self.http.serve_forever, daemon=True).start()
        self.addCleanup(self.http.server_close)
        self.addCleanup(self.http.shutdown)
        self.base = f'http://127.0.0.1:{port}'

    def call(self, path, body=None, headers=None):
        req = urllib.request.Request(self.base + path, data=None if body is None else json.dumps(body).encode(),
                                     headers=headers if headers is not None else {'X-Chess-App': '1'},
                                     method='GET' if body is None else 'POST')
        try:
            with urllib.request.urlopen(req, timeout=20) as r:
                return r.status, r.read()
        except urllib.error.HTTPError as exc:
            return exc.code, exc.read()

    def test_only_the_apps_own_page_may_press_its_buttons(self):
        self.assertEqual(self.call('/api/stop', {}, headers={})[0], 403)
        self.assertEqual(self.call('/api/stop', {}, headers={'X-Chess-App': '1', 'Origin': 'http://evil.example'})[0], 403)
        self.assertEqual(self.call('/api/stop', {})[0], 200)
        req = urllib.request.Request(self.base + '/api/state', headers={'Host': 'evil.example'})
        with self.assertRaises(urllib.error.HTTPError) as caught:
            urllib.request.urlopen(req, timeout=10)
        self.assertEqual(caught.exception.code, 403)

    def test_files_only_from_the_records_and_only_pictures(self):
        self.assertEqual(self.call('/files/skills/chess/chess_mover.py')[0], 404)
        self.assertEqual(self.call('/files/datasets/../skills/chess/chess_mover.py')[0], 404)
        self.assertEqual(self.call('/files/datasets/calibration/chess-pieces.yaml')[0], 404)
        status, body = self.call('/')
        self.assertEqual(status, 200)
        self.assertIn(b'Chess with the arm', body)

    def test_the_page_brings_its_look_with_it(self):
        """The shared tokens and shell, served from here: it is used with no network."""
        page = self.call('/')[1].decode()
        sheets = re.findall(r'<link rel="stylesheet" href="([^"]+)">', page)
        self.assertEqual(sheets, ['/static/tokens.css', '/static/shell.css', '/static/style.css'])
        css = ''
        for sheet in sheets:
            status, body = self.call(sheet)
            self.assertEqual(status, 200, sheet)
            css += body.decode()
        self.assertNotRegex(page + css, r'https?://')
        used, defined = set(re.findall(r'var\((--[a-z0-9-]+)\)', css)), set(re.findall(r'(--[a-z0-9-]+):', css))
        self.assertEqual(used - defined, set())
        self.assertNotIn('data-look', page, 'light or dark is the system setting')

    def test_the_camera_check_says_what_is_wrong(self):
        status, body = self.call('/api/camera/open', {'number': '1'})
        check = json.loads(body)
        self.assertFalse(check['ok'])
        self.assertIn('wrong camera', check['error'])
        check = json.loads(self.call('/api/camera/open', {'number': '0'})[1])
        self.assertTrue(check['ok'], check)
        self.assertEqual(check['size'], '640 x 480')
        status, frame = self.call('/api/camera/frame')
        self.assertEqual((status, frame[:2]), (200, b'\xff\xd8'))
        steps = json.loads(self.call('/api/setup')[1])['steps']
        self.assertEqual(steps[0]['state'], 'done')

    @unittest.skipIf(QUICK, 'QUICK: the runs on the fakes are left out')
    def test_stop_in_an_app_a_script_started_in_the_background(self):
        # The whole of it: the server started by a shell as `server.py ... &`, the real chess_mover (on the
        # fakes) at its question, Stop pressed on the page.
        with socket.socket() as s:
            s.bind(('127.0.0.1', 0))
            port = s.getsockname()[1]
        shell = subprocess.Popen(['/bin/sh', '-c', '"$@" > /dev/null & echo $!; wait', 'sh', PYTHON, '-I',
                                  str(HERE / 'app/server.py'), '--fake', str(scratch_world(self)), '--port',
                                  str(port), '--no-browser'], stdout=subprocess.PIPE, text=True)
        self.addCleanup(shell.wait, 30)
        self.addCleanup(shell.stdout.close)
        self.addCleanup(os.kill, int(shell.stdout.readline()), signal.SIGTERM)
        self.base = f'http://127.0.0.1:{port}'

        def until(true, why):
            end = time.monotonic() + 20
            while time.monotonic() < end:
                try:
                    state = json.loads(self.call('/api/state')[1])
                except OSError:                    # not listening yet
                    state = None
                if state and true(state):
                    return state
                time.sleep(0.1)
            self.fail(f'{why}: {state and state["job"]}')
        self.assertEqual(until(lambda s: True, 'the app did not start')['mode'], 'fake')
        self.assertEqual(self.call('/api/run', {'kind': 'rest'})[0], 200)
        until(lambda s: s['job'] and s['job']['question'], 'Rest never asked')
        self.assertEqual(self.call('/api/stop', {})[0], 200)
        state = until(lambda s: not s['busy'], 'still running after Stop')
        self.assertEqual(state['arm']['state'], 'holding', 'and the arm was not let go')

    def test_the_page_says_when_a_stop_did_not_work(self):
        page, script = (self.call(p)[1].decode() for p in ('/', '/static/app.js'))
        self.assertIn('id="not-stopped"', page)
        words = script.split('const NOT_STOPPED = {')[1].split('\n};')[0]
        for stands in ('moving', 'waiting', 'still'):
            self.assertIn(f'\n  {stands}: [', words)
        self.assertIn('Switch the arm\\\'s power off now', words.split('moving: [')[1].split('],')[0])

    def test_a_bad_pieces_file_is_not_saved(self):
        before = self.app.paths.pieces.read_text()
        status, body = self.call('/api/pieces', {'text': before.replace('grip_width_mm: 7', 'grip_width_mm: -7')})
        self.assertEqual(status, 400)
        self.assertIn('pawn needs grip_width_mm', json.loads(body)['error'])
        self.assertEqual(self.app.paths.pieces.read_text(), before)
        status, _ = self.call('/api/pieces', {'text': before.replace('grip_width_mm: 7', 'grip_width_mm: 8')})
        self.assertEqual(status, 200)
        self.assertIn('grip_width_mm: 8', self.app.paths.pieces.read_text())

    def test_your_move_is_checked_and_the_arms_is_chosen_from_what_it_can_make(self):
        self.app.set_settings({'opponent': 'random', 'kinds': ['p', 'k']})
        self.app.new_game()
        status, body = self.call('/api/game/move', {'move': 'e2e5'})
        self.assertEqual(status, 400)
        self.assertIn('not a legal move', json.loads(body)['error'])
        state = self.app.human_move('e2e4')     # the board not measured: the arm's move cannot start
        self.assertIn('Measure the board', self.app.last['problem'])
        pending = self.app.pending
        self.assertIsNotNone(pending['uci'])
        piece = self.app.game.position.board[chess.index_of(pending['uci'][:2])]
        self.assertIn(piece, 'pk')
        self.assertTrue(state['arm_turn'])
        self.assertEqual(state['moves'][0]['san'], 'e4')

    def test_you_can_choose_the_arms_move_and_one_it_cannot_make_is_yours_by_hand(self):
        self.app.set_settings({'opponent': 'random', 'kinds': ['p', 'k']})
        self.app.new_game()
        self.app.human_move('e2e4')
        state = json.loads(self.call('/api/game/arm/set', {'move': 'b8c6'})[1])  # no knight in this game
        self.assertIn('not a legal move', state['error'])
        state = json.loads(self.call('/api/game/arm/set', {'move': 'c7c5'})[1])
        self.assertEqual(state['pending']['how'], 'chosen by you')
        self.assertNotIn('cannot', state['pending'])
        # A knight game: the arm is set to move pawns and kings only, so a knight move is refused.
        self.app.set_settings({'kinds': ['p', 'n', 'k']})
        self.app.new_game()
        self.app.human_move('e2e4')
        self.app.set_settings({'kinds': ['p', 'k']})
        state = self.app.set_arm_move('g8f6')
        self.assertIn('not set to move a knight', state['pending']['cannot'])
        status, body = self.call('/api/game/arm/go', {})
        self.assertEqual(status, 400)
        self.assertIn('Make it by hand', json.loads(body)['error'])
        self.assertIsNone(self.app.runner.job, 'nothing started')
        state = json.loads(self.call('/api/game/arm/by-hand', {'move': 'g8f6'})[1])
        self.assertEqual(state['moves'][-1]['by'], 'hand (for the arm)')
        self.assertIsNone(state['arm_last'], 'the arm itself has not moved')
        state = json.loads(self.call('/api/game/undo', {})[1])
        self.assertEqual([m['uci'] for m in state['moves']], [])

    def test_a_piece_left_in_the_jaw_is_let_go_before_anything_else(self):
        # 2026-12-22 00:29: the pawn gripped on c7, the carry to c6 stopped (the wrist fell behind), the arm left
        # holding it; Try again then planned a fresh pick on c7, from a pose it took for the folded rest.
        self.app.set_settings({'opponent': 'random', 'kinds': ['p', 'k']})
        self.app.new_game()
        self.app.human_move('e2e4')
        self.app.set_arm_move('c7c6')
        self.app.paths.trials.mkdir(parents=True, exist_ok=True)
        trial = self.app.paths.trials / f'chess-{time.strftime("%Y-%m-%d_%H%M%S")}.yaml'
        trial.write_text(yaml.safe_dump({
            'move': 'c7c6', 'started': '2026-12-22T00:29:40', 'ended': '2026-12-22T00:30:52',
            'outcome': 'stopped: wrist_roll fell 15 deg behind its goal mid-move: blocked or overloaded. '
                       'Holding where it is.',
            'steps': [{'piece': 'pawn', 'from': 'c7', 'to': 'c6', 'jaw_closed_deg': 5.9,
                       'jaw_hold': {'squeeze_deg': 4.0, 'load': 0.2}}]}))

        class Ended:                          # a move run as it ends: the release answered "keep"
            name, title, returncode, stopped, meta = 'move', 'The arm\'s move c6', 1, False, {}

            def __init__(self, lines):
                self.lines = lines

            def output(self):
                return self.lines
        started = time.time() - 60
        fen = self.app.game.position.fen()
        moved = Ended(['  STOPPED: wrist_roll fell 15 deg behind its goal mid-move', '  Left holding, torque ON.'])
        self.app._ended(moved)
        self.app._arm_move_ended(moved, 'c7c6', fen, started)
        state = json.loads(self.call('/api/state')[1])['game']
        self.assertEqual({k: state['held'][k] for k in ('piece', 'from', 'to')},
                         {'piece': 'pawn', 'from': 'c7', 'to': 'c6'})
        self.assertIn('Do not switch its power off', state['held']['why'])
        for path in ('/api/game/arm/go', '/api/game/arm/by-hand', '/api/game/undo', '/api/game/new'):
            status, body = self.call(path, {})
            self.assertEqual(status, 400, path)
            self.assertIn('still holds the pawn from c7', json.loads(body)['error'], path)
        self.assertIsNone(self.app.runner.job, 'nothing started')
        # A restarted app with a state saved before it kept this finds it from the try's record.
        self.app.held = None
        self.app.arm['since'] = '2026-12-22T00:30:53'
        self.assertEqual(self.app._held_from_trials()['from'], 'c7')
        self.app.arm['since'] = '2026-12-22T01:30:53'      # held since long after: not that try
        self.assertIsNone(self.app._held_from_trials())
        # Let go (Rest, "I am holding it"): the arm limp, the pawn in your hand, the move yours to finish.
        self.app._arm_move_ended(moved, 'c7c6', fen, started)
        self.assertIsNotNone(self.app.held)
        rest = Ended(['  torque off', '  limp: fold it down by hand'])
        rest.name, rest.returncode = 'rest', 0
        self.app._ended(rest)
        state = self.app.game_state()
        self.assertIsNone(state['held'])
        self.assertIn('let go of the pawn from c7 into your hand', state['pending']['note'])
        state = json.loads(self.call('/api/game/arm/by-hand', {'move': 'c7c6'})[1])
        self.assertEqual(state['moves'][-1]['by'], 'hand (for the arm)')
        # "The jaw is empty now": let go some other way.
        self.app.held = {'piece': 'pawn', 'from': 'd7', 'to': 'd6', 'move': 'd7d6'}
        state = json.loads(self.call('/api/game/held/clear', {})[1])
        self.assertIsNone(state['held'])


# ------------------------------------------------------------------ on the fakes, the real mover

def wait_for(test, app, answers, timeout=240):
    """Answer the run's questions as the page would, until it ends: {kind: answer}."""
    end = time.monotonic() + timeout
    asked = []
    while time.monotonic() < end:
        job = app.runner.job
        if job.done.is_set():
            return asked
        q = job.state(with_output=False)['question']
        if q:
            asked.append(q['kind'])
            if q['kind'] not in answers:
                test.fail(f'unexpected question {q}: ' + '\n'.join(job.output()[-20:]))
            app.answer(answers[q['kind']], q['id'])
        time.sleep(0.05)
    test.fail('the run did not end: ' + '\n'.join(app.runner.job.output()[-20:]))


@unittest.skipIf(QUICK, 'QUICK: the runs on the fakes are left out')
class OnTheFakes(unittest.TestCase):
    """The setup and a turn of play, the real chess_mover run on test_chess.py's fakes."""

    def test_setup_then_a_turn_the_pawn_gripped_where_the_board_is(self):
        import chess_mover as cm  # noqa: PLC0415
        world = scratch_world(self)
        app = server.App(sf.Paths(ROOT, world), fake_world=world, seed=3)
        self.addCleanup(app.close)
        app.set_settings({'opponent': 'random', 'kinds': ['p', 'k'], 'arm_side': 'b', 'step': True})

        # Measuring needs the arm limp: held up (torque on), it is refused in words.
        state = yaml.safe_load((world / 'world.yaml').read_text())
        for s in state['servos'].values():
            s['torque'] = 1
        (world / 'world.yaml').write_text(yaml.safe_dump(state))
        app.run('board', {'white': 'far'})
        wait_for(self, app, {})
        self.assertIn('press Rest', app.last['problem'])
        for s in state['servos'].values():
            s['torque'] = 0
        (world / 'world.yaml').write_text(yaml.safe_dump(state))

        # 2: the board, from five hand-held shots.
        app.run('board', {'white': 'far'})
        wait_for(self, app, {})
        self.assertTrue(app.last['ok'], app.last)
        steps = {s['id']: s for s in app.setup_state()['steps']}
        board = steps['board']
        self.assertEqual(board['state'], 'done', board['summary'])
        self.assertEqual(len(board['record']['shots']), 5)
        self.assertTrue(all(s['url'] for s in board['record']['shots']), 'each shot can be shown')
        self.assertEqual(app.arm['state'], 'limp')

        # 3: the reach map, as `reach` writes it for this board (the real one takes minutes).
        board_path = app.board_path()
        refused = ['a1', 'b1', 'c1', 'd1', 'e1', 'f1', 'g1', 'h1', 'a2', 'a3', 'a4', 'a5', 'h2', 'h3', 'h4', 'h5']
        # Named for now, as `reach` names it: newer than the pieces file and the board.
        reach = world / f'calibration/chess-reach-{time.strftime("%Y-%m-%d_%H%M%S")}.yaml'
        reach.write_text(yaml.safe_dump({'board': cm.plain_path(board_path), 'refused': refused,
                                         'capture_spot_mm': [229.0, -185.6, 6.0], 'squares': {}}))
        (world / 'calibration/chess-reach-latest.txt').write_text(reach.name + '\n')
        self.assertEqual(sf.reach_step(app.paths)['state'], 'done')

        # 5, 6: the pawns and kings set up; the arm's first look.
        app.new_game()
        app.run('first_look')
        asked = wait_for(self, app, {'go': 'go'})
        self.assertEqual(asked, ['go'])
        self.assertTrue(app.last['ok'], '\n'.join(app.runner.job.output()[-15:]))
        look = sf.look_step(app.paths)
        self.assertEqual(look['state'], 'done', look['summary'])
        self.assertTrue(look['last']['first_look'])
        self.assertTrue(look['last']['url'], 'the look\'s picture can be shown')
        self.assertEqual(app.arm['state'], 'held upright')

        # A hand nudges the board: 4 mm toward the arm's left, 3 mm away, after the first look.
        state = yaml.safe_load((world / 'world.yaml').read_text())
        state['board_at'] = '253,-8,177,25'
        (world / 'world.yaml').write_text(yaml.safe_dump(state))
        truth = cm.board_at(state['board_at'])

        # Play: your e4, then the arm's move, its questions answered from the page.
        app.human_move('e2e4')
        self.assertEqual(app.runner.job.name, 'move')
        move = app.pending['uci']
        asked = wait_for(self, app, {'go': 'go', 'step': '', 'confirm': ''})
        self.assertEqual(asked[0], 'go')
        self.assertIn('step', asked, 'asked before each phase')
        out = app.last['arm_move']
        self.assertTrue(out['ok'], f'{out}\n' + '\n'.join(app.runner.job.output()[-25:]))
        self.assertEqual(app.game.moves[-1]['uci'], move)
        self.assertEqual(app.game.moves[-1]['by'], 'arm')
        self.assertFalse(app.arm_turn())
        trial = yaml.safe_load((ROOT / out['trial']).read_text())
        self.assertEqual(trial['outcome'], 'done')
        self.assertFalse(trial['board_seen']['first_look'])
        self.assertGreater(trial['board_seen']['moved_mm'], 3.0, 'the look saw the nudge')
        self.assertIn('plan_after_look', trial, 'planned again on the board where it is')
        # Gripped where the board is now: the plan's pick, through the arm's own kinematics. Coming
        # down, the jaw open, the piece's centre is where the open grip point is (the fixed jaw a gap
        # off its side, chess_mover's GAP_FIXED); closing pushes it onto the fixed jaw.
        planner = cm.Planner()
        pieces = cm.load_pieces(app.paths.pieces)
        sizes = pieces['pieces'][trial['plan_after_look'][0]['piece']]
        q = trial['plan_after_look'][0]['targets']['pick']
        pose = planner.pose(dict(q, gripper=0.0))
        grip = pose[:3, 3] + pose[:3, :3] @ np.array(cm.grip_offset(sizes, False))
        here = math.hypot(*truth.offset_mm(move[:2], grip))
        measured = cm.board_at('250,-12,177,25')
        before = math.hypot(*measured.offset_mm(move[:2], grip))
        self.assertLess(here, 2.0, f'the grip {here:.1f} mm from {move[:2]} on the board as it is')
        self.assertGreater(before, 3.0, 'and not where it was measured')
        rec = records.listing(app.paths)
        self.assertEqual(rec['summary']['done'], 1)
        self.assertTrue(rec['trials'][0]['look']['url'])
        # The play page's card for the arm's move: its record, its look, a landing to measure.
        last = app.game_state()['arm_last']
        self.assertEqual((last['uci'], last['latest']), (move, True))
        self.assertTrue(last['trial']['done'])
        self.assertTrue(last['trial']['look']['url'].endswith('seen.png'))
        self.assertIsNone(app.live_look(), 'no move running')


if __name__ == '__main__':
    unittest.main(verbosity=2)
