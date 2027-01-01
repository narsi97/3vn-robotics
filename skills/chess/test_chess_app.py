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
* Auto: which of those questions the app answers for you, and that it says so
  first, keeps still without the page, and is over with Stop;
* the setup's steps from the records, and what a failure says, in words;
* the server: only this computer and the app's own page may press its
  buttons; the camera check; the pieces file checked before it is saved;
  play waits for the board and its reach map;
* the page: its own script (app.js), run in node on just enough of a
  browser, on the app's own state (left out where there is no node);
* the lab's script (lab/board.js), in node too: a plan the mover handed out
  is played with the arm's own timing, each piece in the jaw when it is held;
  its buttons press something in the app for the lab's own arm alone;
* on the fakes (skills/chess/app/fake_mover.py, test_chess.py's FakeRig
  and FakeCamera, the real chess_mover run as the page runs it): the board
  measured from hand-held shots, the arm's first look, then a turn: your
  move clicked, the arm's chosen, planned, its questions answered from the
  page, the board nudged by a hand before it, and the pawn gripped where
  the board is now;
* the same mover for the arm drawn in the lab (server.LabApp): a capture
  with the go as its one question, in the plan's own time, and one stopped
  part way, which leaves everything as it was.

Each run on the fakes writes a pretend datasets/ folder under datasets/
(git leaves datasets/ out) and removes it.
"""

import contextlib
import inspect
import io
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
import types
import unittest
import urllib.error
import urllib.request
from unittest import mock

import cv2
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
NODE = shutil.which('node')


def perft(position, depth):
    if depth == 0:
        return 1
    return sum(perft(position.play(m), depth - 1) for m in position.legal_moves())


def scratch_world(test, make='make_world'):
    """A pretend datasets/ folder inside the repository (chess_mover writes paths from its top)."""
    import fake_mover  # noqa: PLC0415
    folder = pathlib.Path(tempfile.mkdtemp(prefix='chess-app-test-', dir=ROOT / 'datasets'))
    test.addCleanup(shutil.rmtree, folder, True)
    getattr(fake_mover, make)(folder)
    return folder


def lab_world(test):
    """The lab's own: its board measured, its squares mapped (fake_mover.lab_world)."""
    return scratch_world(test, 'lab_world')


def board_record(data, stamp, latest=False, **extra):
    """A board as `chess_mover board` records it, in brief; `latest`: the one in use."""
    record = {'white_sits': 'far', 'camera': '0', 'board': {'centre_mm': [289, -12, 25]},
              'fit': {'apart_mm': [0.5, 0.6], 'colours': {'a1_dark': True}}, 'mean_known_to_mm': 0.4,
              'tilt_deg': 1.2, 'shots': [{'image': 'datasets/chess/board-x/shot-0.png'}], **extra}
    path = data / f'calibration/chess-board-{stamp}.yaml'
    path.write_text(yaml.safe_dump(record))
    if latest:
        (data / 'calibration/chess-board-latest.txt').write_text(path.name)
    return path


def reach_record(paths, board, refused=(), stamp='2027-01-01_000000'):
    """The reach map in use, as `chess_mover reach` records it, in brief (newer than the piece sizes)."""
    path = paths.records / f'chess-reach-{stamp}.yaml'
    path.write_text(yaml.safe_dump({'board': paths.plain(board), 'refused': list(refused),
                                    'capture_spot_mm': [229.0, -185.6, 6.0]}))
    (paths.records / 'chess-reach-latest.txt').write_text(path.name)
    return path


def landing_picture(app, square='d5', piece='pawn', stamp='2026-12-31_200001', offer_mm=None, move='d7d5'):
    """A picture a move took of a piece it put down, from straight above it, as chess_mover.Landings keeps it."""
    import chess_mover as cm  # noqa: PLC0415
    import landings  # noqa: PLC0415
    import wrist_camera  # noqa: PLC0415
    board, (_, k, d) = cm.board_at('250,-12,177,25'), wrist_camera.load_lens()
    camera = np.eye(4)
    camera[:3, :3] = np.c_[board.file_axis, -board.rank_axis, -board.up]
    camera[:3, 3] = board.centre_of(square, 0.175)
    folder = app.paths.out / f'look-move-{stamp}'
    folder.mkdir(exist_ok=True)
    view = {'image': np.full((480, 640, 3), 128, np.uint8), 'camera': camera, 'k': k, 'd': d, 'board': board}
    shown, asked = landings.ask(view, square, piece, cm.load_pieces(app.paths.pieces)['pieces'][piece])
    asked.update({'from': {'camera_from': 'the arm, from straight above', 'corners_rms_mm': 0.3},
                  'trial': f'chess-{stamp}.yaml', 'move': move})
    if offer_mm:
        asked['offer'] = {'at_px': [round(float(v), 1) for v in landings.click_at(asked, offer_mm)], 'by': 'head'}
    return app.paths.plain(landings.keep(folder, f'0-landed-{square}', shown, asked))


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

    def test_a_correction_by_hand_brings_the_ways_to_move_and_only_stops_after_a_stop(self):
        import by_hand  # noqa: PLC0415
        words = []
        with self.assertRaises(KeyboardInterrupt):
            by_hand.correct('The jaw is open round the pawn on e4', {'a': (0, -1, 0), 'up': (0, 0, 1)}, None,
                            lambda w: words.append(w) or 'stop')
        kind, shown, buttons = jobs.classify(words[0])
        self.assertEqual((kind, shown), ('by_hand', 'The jaw is open round the pawn on e4. Is it right?'))
        self.assertEqual([b[1] for b in buttons], ['', 'stop'])
        job = jobs.Job('move', [], None)
        job._take(f'\n>>> {words[0]} ')
        self.assertEqual(job.question['pad'], ['a', 'up'])
        late = jobs.only_stops(job.question)
        self.assertNotIn('pad', late)
        self.assertEqual([b['answer'] for b in late['buttons']], ['stop'])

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
            'click': (self.CLICK, ['']),
        }
        for want, (text, answers) in asked.items():
            kind, shown, buttons = jobs.classify(text)
            self.assertEqual(kind, want, text)
            self.assertEqual([b[1] for b in buttons], answers, text)
            self.assertNotIn('(q stops)', shown)
            self.assertNotIn('Enter', shown)

    CLICK = ('Click the middle of the round head of the pawn on e4 in datasets/chess/look-2027-01-01_120000/click.png, '
             '87 px wide: x y in its pixels, or Enter to skip:')

    def test_a_click_is_asked_for_with_its_picture_until_a_stop(self):
        job = jobs.Job('look', [], None)
        job._take(f'\n>>> {self.CLICK} ')
        asked = job.question
        self.assertEqual(asked['text'], 'Click the middle of the round head of the pawn on e4.')
        self.assertEqual((asked['picture'], asked['wide']), ('datasets/chess/look-2027-01-01_120000/click.png', 87))
        late = jobs.only_stops(asked)
        self.assertFalse({'picture', 'wide'} & set(late))
        self.assertEqual([b['answer'] for b in late['buttons']], ['q'])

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
        self.assertNotIn('look', jobs.NEVER_MOVE, 'measuring a landing, the arm goes over the piece')

    def test_after_a_stop_every_question_offers_only_what_stops(self):
        for asked, answers in (
                ('Type go to switch torque on:', ['no']),
                ('Down to it [Enter goes on; anything else stops]', ['stop']),
                ('Is that spot clear? [Enter; q quits]', ['q']),
                ('Support the arm with a hand, then press Enter on an empty line to release torque; anything '
                 'else keeps it holding.', ['keep']),
                (self.CLICK, ['q']),
                ('Something the page has no buttons for', ['q'])):
            kind, _, buttons = jobs.classify(asked)
            left = jobs.only_stops({'kind': kind, 'buttons': [{'label': b[0], 'answer': b[1], 'style': b[2]}
                                                              for b in buttons] if buttons else None})
            self.assertEqual([b['answer'] for b in left['buttons']], answers, asked)

    def auto(self, job, wait=0.5):
        """Auto switched on for the run `job`; and what the page then gets of its question each time it asks."""
        runner = jobs.Runner()
        runner.job = job
        auto = jobs.Auto(runner, runner.answer, wait)
        self.addCleanup(auto.switch, False)
        auto.switch(True)
        return auto, lambda: auto.shown(job, job.state(with_output=False)['question'])

    def test_auto_gives_the_go_once_the_page_has_said_so_and_answers_every_step_on_the_way(self):
        job = self.mover()
        _, page = self.auto(job)
        self.assertEqual(self.question(job)['kind'], 'go')
        time.sleep(1.0)
        self.assertEqual(job.answers, [], 'no page is open: no Stop, so no go')
        told, seen = time.time(), []
        while not job.wait(0.05):
            self.assertLess(time.time(), told + 20, job.output())
            seen.append(page())
        self.assertEqual(job.returncode, 0, job.output())
        self.assertEqual([a['answer'] for a in job.answers], ['go', 'y', 'y', 'y'])
        self.assertGreaterEqual(job.answers[0]['at'] - told, 0.45)
        shown = [q for q in seen if q]
        self.assertEqual({q['kind'] for q in shown}, {'go'}, 'nothing else was there to press')
        left = [q['auto_s'] for q in shown]
        self.assertEqual((left, left[0]), (sorted(left, reverse=True), 0.5), 'the seconds left, going down')

    def test_auto_keeps_still_while_the_page_is_gone_and_waits_as_long_again_once_it_is_back(self):
        job = self.mover()
        with mock.patch.object(jobs, 'PAGE_GONE', 0.3):
            _, page = self.auto(job)
            self.question(job)
            self.assertEqual(page()['auto_s'], 0.5)
            time.sleep(1.0)                                 # told once, then the page was closed
            self.assertEqual(job.answers, [])
            back = time.time()
            self.assertEqual(page()['auto_s'], 0.5)
            self.until(job, lambda: page() is None and job.answers, 'it never went')
            self.assertGreaterEqual(job.answers[0]['at'] - back, 0.45)

    def test_an_arm_that_is_only_drawn_is_given_its_go_at_once(self):
        self.assertEqual((server.App.auto_wait, server.LabApp.auto_wait), (3.0, 0))
        job = self.mover()
        _, page = self.auto(job, wait=server.LabApp.auto_wait)
        self.question(job)                                  # the go or one after it: it is given too soon to be sure of
        self.assertIsNone(page(), 'nothing to warn of')
        self.assertTrue(job.wait(10), 'the lab may be in front of the page, and the page not heard from')
        self.assertEqual([a['answer'] for a in job.answers], ['go', 'y', 'y', 'y'])

    def test_auto_that_cannot_answer_is_off_and_the_question_is_yours(self):
        job = self.mover()
        auto, page = self.auto(job, wait=0)
        auto.switch(False)
        auto.answer = mock.Mock(side_effect=ValueError('for this test'))
        with mock.patch.object(threading, 'excepthook'):
            auto.switch(True)
            self.until(job, lambda: auto.answer.called and not auto.on, 'it stayed on with no one to press')
        self.assertEqual(page()['kind'], 'go')

    def test_auto_switched_off_half_way_leaves_the_next_question_to_you_and_on_again_goes_on(self):
        job = self.mover(motion=1.0)
        auto, page = self.auto(job, wait=0.1)
        self.until(job, lambda: page() is None and '  move over e7' in job.output(), 'the arm never moved')
        auto.switch(False)
        asked = self.question(job)
        time.sleep(0.4)
        self.assertEqual(page(), asked, 'yours to answer')
        self.assertEqual(asked['text'], 'Down to it')
        auto.switch(True)
        self.assertTrue(job.wait(10))
        self.assertEqual(job.returncode, 0, job.output())

    def test_a_stopped_run_gets_no_more_answers_from_auto(self):
        # The second one missed the Ctrl-C, and comes to its next step.
        for deaf, motion, kind, left in ((False, 20, 'release', ['', 'keep']), (True, 1.0, 'step', ['stop'])):
            job = self.mover(deaf=deaf, motion=motion)
            _, page = self.auto(job, wait=0.1)
            self.until(job, lambda: page() is None and '  move over e7' in job.output(), 'the arm never moved')
            with mock.patch.object(jobs, 'STOP_LATE', 0.5):
                job.stop()
                self.until(job, page, 'it never asked')
                time.sleep(0.4)
                asked = page()
            self.assertEqual((asked['kind'], [b['answer'] for b in asked['buttons']]), (kind, left))
            self.assertEqual(len(job.answers), 3, 'the go, the spot clear, and over the pawn: before the Stop')

    def test_auto_leaves_to_you_what_the_arm_cannot_know(self):
        import by_hand  # noqa: PLC0415
        import chess_mover as cm  # noqa: PLC0415
        job = jobs.Job('move', [], None)

        def auto(words):
            job._take(f'\n>>> {words} ')
            said, job.question, job.partial = jobs.by_itself(job, job.question), None, ''
            return said

        def is_right(what):                                 # as the arm asks it
            words = []
            with self.assertRaises(KeyboardInterrupt):
                by_hand.correct(what, {'a': (0, -1, 0)}, None, lambda w: words.append(w) or 'stop')
            return words[0]
        self.assertEqual(auto(is_right('The jaw is over the pawn on e7, about to go down')), 'y')
        # The jaw could not be brought over the piece: the mover says so there, and counts on you to say no.
        near = types.SimpleNamespace(asking=True, short=None)
        with mock.patch.object(cm, 'say'):
            for left, beside in ((2 * cm.PIECE_LEFT, False), (0.0, True)):
                cm.NearLooks.left_off(near, {'piece': 'p', 'from': 'e7'}, left, 'no room there', beside)
                self.assertIsNone(auto(is_right(f'The jaw is {near.short}, about to go down')), near.short)
        # Moved by you a few mm: right is what you say, at that piece.
        job.answers.append({'question': is_right('The jaw is over the pawn on e7, about to go down'), 'answer': 'h 1'})
        self.assertIsNone(auto(is_right('The jaw is open round the pawn on e7, about to close')))
        self.assertEqual(auto(is_right('The jaw is open round the pawn on d4, about to close')), 'y')
        self.assertEqual(auto('Close the jaw [Enter goes on; anything else stops]'), 'y')
        # The spots for captured pieces all taken: whether you cleared the first, it cannot know.
        spot = 'A piece will be put down off the board: is that spot clear? [Enter; q quits]'
        self.assertEqual([auto(spot), auto(f'{cm.TURNS_FIRST} [Enter; q quits]')], ['y', 'y'])
        self.assertIsNone(auto('The rook goes from h8 to f8 by hand. Done? [Enter; q quits]'), 'one it does not know')
        self.assertIn(jobs.NO_SPOT, inspect.getsource(cm.free_spots))
        job._take(f'  WARN  {jobs.NO_SPOT} for a captured piece\n')
        self.assertIsNone(auto(spot))
        self.assertNotIn('', jobs.AUTO.values(), 'an empty line lets the arm go limp, if it is that that is asked')
        for words in ('Support the arm with a hand, then press Enter on an empty line to release torque; anything else '
                      'keeps it holding.', 'Click the middle of the pawn on e6 in datasets/x/click.png, its top 53 px wide: ',
                      'Is that the piece the move put on e6? y keeps it', 'The pieces did not say. Type here where white sits',
                      'Something it never asked before'):
            self.assertIsNone(auto(words), words)

    def test_a_run_is_over_only_once_the_app_has_noted_how_it_ended(self):
        # For a moment the page had the arm free and what it had done not known yet: a new try would not have
        # known the piece already off the board.
        runner, noting, noted = jobs.Runner(), threading.Event(), threading.Event()
        move, look, other = (jobs.Job(name, [PYTHON, '-I', '-c', 'pass'], cwd=str(ROOT), title=name)
                             for name in ('move', 'look', 'other'))

        def note(job):
            noting.set()
            noted.wait(20)
            runner.start(look)                      # what follows it may start from here, and nothing else
        move.on_end.append(note)
        self.addCleanup(noted.set)
        runner.start(move)
        self.assertTrue(noting.wait(20))
        self.assertIsNotNone(move.proc.poll(), 'the program is gone')
        self.assertTrue(runner.busy())
        self.assertTrue(move.state()['running'])
        with self.assertRaisesRegex(RuntimeError, 'move is still running'):
            runner.start(other)
        noted.set()
        self.assertTrue(move.wait(20))
        self.assertIs(runner.job, look)
        self.assertTrue(look.wait(20))
        self.assertFalse(runner.busy())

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
                ('  STOPPED: missed the pawn on e7: nothing in the jaw', 'not round the pawn on e7'),
                ('  STOPPED: missed the pawn on e5: nothing in the jaw (4 tries)',
                 'went down 4 times at the pawn on e5'),
                ('  STOPPED: missed the pawn on e5: nothing in the jaw (2 tries), and the camera does not see it '
                 'standing there any more. Did it fall over?', 'If it fell over, stand it up in the middle of e5'),
                ('  STOPPED: missed the king on e3: nothing in the jaw, and it looks to stand 9 mm from the middle of '
                 'e3 now', 'not round the king on e3. Put it in the middle of e3'),
                ('  STOPPED: cannot bring the jaws down round the pawn on e7: it stands 8 mm from where they would '
                 'close, and over e7 -> down: the gripper comes 3 mm from the king on e8',
                 'Put it in the middle of e7'),
                ('  STOPPED: cannot bring the jaws down round the king on e7: they would come down on a piece beside it, '
                 'and over e7 -> down: the gripper comes -2 mm from the pawn on d7', 'come down on a piece beside it'),
                ('  STOPPED: lost the pawn on the way from f4 off the board: the jaw is empty',
                 'fell out of the jaw on its way off the board. Stand it back up on f4'),
                ('  STOPPED: lost the pawn on the way from e5 to f4: the jaw is empty', 'on its way to f4. Stand it'),
                ('  STOPPED: something is in the jaw: a hand under it, then let it go first (make chess-rest). Fold '
                 'it by hand: the shoulder back', 'Press Rest, hold the arm and a hand under the jaw'),
                ('  STOPPED: straight up, off the board: the gripper comes 2 mm from the king on e6. Fold it by hand',
                 'without touching a piece'),
                ('  STOPPED: turning aside: the gripper comes 0 mm from the pawn on d2. Fold it by hand',
                 'Fold it beside'),
                ('  STOPPED: out of the rest: the jaw would pass low over the board. Fold the arm to its rest',
                 'Fold it beside the board'),
                ('  STOPPED: cannot put the pawn down on f5: along the file toward 1: the wrist cannot roll the jaws '
                 'onto that line at 30 deg', 'no room to put the pawn down on f5'),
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

    def test_a_stop_is_said_as_a_stop_and_hides_no_fault_that_came_first(self):
        # What Ctrl-C leaves in a run that does not catch it (the reach map, 2026-12-22): the page called it an
        # error. The line of spaces is a blank line of the source.
        ctrl_c = ['Traceback (most recent call last):', '  File "chess_mover.py", line 2498, in cmd_reach',
                  '    result[name] = reach_square(planner, board, pieces, name)', '    ', 'KeyboardInterrupt']
        crash = ['Traceback (most recent call last):', '  File "x"', 'KeyError: 3']
        during = ['', 'During handling of the above exception, another exception occurred:', '']
        missed = '  STOPPED: missed the pawn on e7: nothing in the jaw'
        held = ['  torque on, holding', '', '  stopped', '  Left holding, torque ON.']
        by_stop = 'Stopped: you pressed Stop.'
        for why, out, code, stopped, words in (
                ('the reach map', ['  8 of 64 squares', *ctrl_c], -2, True, by_stop),
                ('before it wrote anything', [], -2, True, by_stop),
                ('a move', held, 1, True, by_stop + ' The arm held where it was.'),
                ('Not now, asked to switch torque on', ['', '  stopped'], 1, False,
                 'Stopped: you pressed Stop or answered no.'),
                ('Ctrl-C in the Terminal', ctrl_c, -2, False, 'Stopped: you pressed Stop or answered no.'),
                ('it ended well all the same', ['  wrote x', 'Exception ignored in: <x>', *ctrl_c], 0, True, None)):
            self.assertEqual(sf.explain(out, code, stopped), words, why)
        for why, out, words in (
                ('a miss, then Stop', [missed, *ctrl_c], 'not round the pawn on e7'),
                ('a fault with no plain words, then Stop at the question it asks',
                 ['  STOPPED: the lens is fogged', '  Left holding, torque ON.'], 'the lens is fogged'),
                ('a crash Stop came on top of', [*crash, *during, *ctrl_c], 'stopped with an error'),
                ('a crash as it stopped', [*ctrl_c, *during, *crash], 'stopped with an error')):
            self.assertIn(words, sf.explain(out, 1, True), why)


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
        return board_record(self.data, stamp, **extra)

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
        self.assertIn('it was not round the pawn on b7', out['trials'][1]['outcome_words'])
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
        self.http = server.serve(self, 0)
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

    def measured(self, seen_on=None):
        """A board measured 3 mm high, then looked for: found 10 mm further off and turned 2 deg."""
        import chess_board as cb  # noqa: PLC0415
        import chess_mover as cm  # noqa: PLC0415
        board = cm.board_at('250,-12,177,25')
        high = cb.Board(board.centre + [0, 0, 0.003], board.file_axis, board.rank_axis, board.up)
        name = 'chess-board-2026-12-29_100000.yaml'
        records, seen = self.app.paths.records, self.app.paths.seen
        (records / name).write_text(yaml.safe_dump({'date': '2026-12-29', 'board': high.as_record()}))
        (records / 'chess-board-latest.txt').write_text(name + '\n')
        last = cm.board_at('260,-12,179,25')
        seen.parent.mkdir(exist_ok=True)
        seen.write_text(yaml.safe_dump({
            'measured': seen_on or name, 'look_q': {'shoulder_pan': 0.052},
            'reference': {'board': board.as_record(), 'at': '2026-12-29T10:01:00'},
            'last': {'board': last.as_record(), 'at': '2026-12-29T10:27:35', 'rms_mm': 0.96, 'how': '29 corners'}}))
        return board, last

    def test_the_lab_is_given_the_board_where_the_last_look_found_it(self):
        _, last = self.measured()
        status, body = self.call('/api/lab/board')
        self.assertEqual(status, 200)
        is_ = json.loads(body)
        self.assertEqual(is_['seen']['at'], '2026-12-29T10:27:35')
        self.assertEqual(is_['look_q'], {'shoulder_pan': 0.052})
        for got, want in zip(is_['board']['centre'], last.centre):
            self.assertAlmostEqual(got, want, places=4)
        placed = {p['square']: p for p in is_['pieces']}
        self.assertEqual({s: p['letter'] for s, p in placed.items()}, self.app.game.position.pieces())
        for square, p in placed.items():
            for got, want in zip(p['at'], last.centre_of(square)):
                self.assertAlmostEqual(got, want, places=4, msg=square)

    def test_looks_at_a_board_measured_before_do_not_move_the_one_in_the_lab(self):
        board, _ = self.measured(seen_on='chess-board-2026-12-21_213657.yaml')
        is_ = json.loads(self.call('/api/lab/board')[1])
        self.assertFalse(is_['seen']['by_look'])
        self.assertEqual(is_['look_q'], {})
        for got, want in zip(is_['board']['centre'], board.centre):
            self.assertAlmostEqual(got, want, places=4)     # 25 mm up: laid flat on the table

    def test_with_no_board_measured_the_lab_is_told_so(self):
        self.assertIn('not been measured', json.loads(self.call('/api/lab/board')[1])['problem'])

    def test_the_lab_is_given_the_arms_move_from_its_plan_until_it_is_over(self):
        _, last = self.measured()
        plan = {'at': '2026-12-30T14:00:00.000', 'move': 'd7d5', 'after_look': False, 'legs': [], 'steps': [],
                'board': dict(last.as_record(), centre_mm=[255.0, -12.0, 25.0]),
                'position': {'d7': 'p', 'e4': 'P'}, 'off': [{'piece': 'P', 'stands': [0.23, -0.18, 0.0]}]}
        path = self.app.paths.out / 'plan.json'

        def job(asks=True, **changes):
            self.app.runner.job = types.SimpleNamespace(**{
                'name': 'move', 'started': time.time() - 5, 'running': True, 'stopped': False, 'went': lambda: None,
                'meta': {}, 'returncode': None, **changes})
            self.app.runner.job.question = {'id': 1, 'kind': 'go'} if asks else None

        def lab():
            is_ = json.loads(self.call('/api/lab/board')[1])
            return is_['plan'] and is_['plan']['state'], is_
        self.addCleanup(setattr, self.app.runner, 'job', None)
        game = {square: letter for square, letter in self.app.game.position.pieces().items()}
        self.assertIsNone(lab()[0], 'no move')
        job()
        self.assertIsNone(lab()[0], 'not planned yet')
        path.write_text(json.dumps(plan))
        job(asks=False)
        self.assertIsNone(lab()[0], 'planned, but it does not ask for the go yet: there is nothing to answer')
        job()
        # As the plan has it: its board, its pieces, the one taken before beside the board.
        state, is_ = lab()
        self.assertEqual(state, 'asked')
        self.assertEqual({k: is_['plan'][k] for k in ('at', 'move', 'after_look', 'legs', 'steps')},
                         {k: plan[k] for k in ('at', 'move', 'after_look', 'legs', 'steps')})
        self.assertEqual(is_['board']['centre'], [0.255, -0.012, 0.025])
        self.assertEqual([(p['square'], p['letter']) for p in is_['pieces']], [('d7', 'p'), ('e4', 'P'), (None, 'P')])
        self.assertEqual(is_['pieces'][2]['at'], [0.23, -0.18, 0.0])
        job(went=lambda: {'answer': 'go', 'at': time.time()})
        self.assertEqual(lab()[0], 'going')
        self.app.runner.job.question = None
        self.assertEqual(lab()[0], 'going', 'the go takes the question away')
        # Over, called off, another run, an earlier move's: the board as the game and the last look have it.
        for why, changes in (('done', {'running': False, 'returncode': 0}), ('stopped', {'stopped': True}),
                             ('not a move', {'name': 'first_look'}), ('an earlier plan', {'started': time.time() + 5})):
            job(**changes)
            state, is_ = lab()
            self.assertIsNone(state, why)
            self.assertEqual({p['square']: p['letter'] for p in is_['pieces']}, game, why)
            self.assertAlmostEqual(is_['board']['centre'][0], last.centre[0], places=4, msg=why)
        # Planned only: from its questions on, and there until the arm is given another move.
        self.app.pending = {'uci': 'd7d5'}
        for changes in ({}, {'running': False, 'returncode': 0}):
            job(meta={'plan_only': True}, **changes)
            self.assertEqual(lab()[0], 'only')
        job(meta={'plan_only': True}, running=False, returncode=1)
        self.assertIsNone(lab()[0], 'it could not be planned')
        job(meta={'plan_only': True}, running=False, returncode=0)
        self.app.pending = {'uci': 'e7e5'}
        self.assertIsNone(lab()[0])
        job()
        path.write_text('{"at": "2026-12-30T14:0')
        self.assertIsNone(lab()[0], 'cut off')

    def test_the_lab_draws_what_the_arm_took_beside_the_board_until_the_move_is_undone(self):
        self.measured()
        trial = self.app.paths.trials / 'chess-2026-12-30_150000.yaml'
        trial.write_text(yaml.safe_dump({
            'position_before': '4k3/ppp2ppp/4p3/3P4/8/P7/1PPP1PPP/4K3', 'outcome': 'done', 'steps': [
                {'piece': 'pawn', 'from': 'd5', 'to': 'off the board', 'put_off_mm': [229.0, -185.6, 6.0], 'placed': True},
                {'piece': 'pawn', 'from': 'e6', 'to': 'd5', 'placed': True}]}))

        def beside():
            return [p for p in json.loads(self.call('/api/lab/board')[1])['pieces'] if p['square'] is None]
        for move, by, extra in (('e2e4', 'you', {}), ('d7d5', 'arm', {}), ('e4d5', 'you', {}), ('e7e6', 'arm', {}),
                                ('a2a3', 'you', {}), ('e6d5', 'arm', {'trial': self.app.paths.plain(trial)})):
            self.assertEqual(beside(), [], 'your own capture: where you put it, nobody knows')
            self.app.game.push(move, by, **extra)
        taken, = beside()
        self.assertEqual((taken['letter'], taken['at']), ('P', [0.229, -0.1856, 0.0]), 'white, standing on the table')
        self.app.game.undo()
        self.assertEqual(beside(), [])

    def test_the_lab_page_comes_from_the_built_site_and_cannot_take_the_arm_or_a_camera(self):
        with tempfile.TemporaryDirectory() as folder:
            site = pathlib.Path(folder).resolve() / 'site'
            self.addCleanup(setattr, server, 'SITE', server.SITE)
            server.SITE = site
            status, body = self.call('/lab')
            self.assertEqual(status, 404)
            self.assertIn(b'make site', body)
            page = site / 'robotics-software-engineering/lab.html'
            page.parent.mkdir(parents=True)
            page.write_text('the lab')
            (site.parent / 'secret.html').write_text('no')
            with urllib.request.urlopen(self.base + '/lab', timeout=10) as r:
                self.assertTrue(r.url.endswith('/lab.html?board=real'), r.url)
                self.assertEqual(r.read(), b'the lab')
                self.assertIn('serial=(), camera=()', r.headers['Permissions-Policy'])
                self.assertIn("script-src 'self'", r.headers['Content-Security-Policy'])
            self.assertEqual(self.call('/course/%2e%2e/secret.html')[0], 404)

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

    def test_a_press_sent_by_both_of_the_apps_names_counts_once(self):
        # As the page sends Stop, and Rest during a run (app.js, stop). A second Ctrl-C would call off the
        # question the first brought, whether to let the arm down.
        asks = ("import time\nprint('  torque on, holding', flush=True)\ntry:\n time.sleep(30)\nexcept KeyboardInterrupt:\n"
                " print('  stopped', flush=True)\n try:\n  input('\\n>>> Support the arm, then press Enter on an empty line "
                "to release torque; anything else keeps it holding. ')\n except KeyboardInterrupt:\n  print('  still holding')\n")
        names = [{'X-Chess-App': '1'}, {'Origin': self.base}]          # by the other name: no header of the app's own
        for path in ('/api/stop', '/api/rest'):
            for first, second in (names, names[::-1]):
                with self.subTest(path=path, first=first), mock.patch.object(
                        self.app, 'mover_argv', return_value=[sys.executable, '-I', '-c', asks]):
                    run = self.app.start('move', ['move'], 'The arm\'s move')
                    self.until(lambda: any('torque on' in line for line in run.output()), 'it never began')

                    def press(headers, n):
                        body = {'press': f'{path} {first} {n}', 'arm': 'fake'}
                        self.assertEqual(self.call(path, body, headers)[0], 200)
                    press(first, 1)
                    self.until(lambda: run.state()['question'], 'it never stopped')
                    asked = run.state()['question']
                    self.assertEqual(asked['kind'], 'release')
                    press(second, 1)
                    time.sleep(0.3)
                    self.assertEqual(run.state()['question'], asked, 'the same press: nothing more')
                    press(first, 2)
                    press(second, 2)
                    if path == '/api/stop':
                        self.assertTrue(run.wait(10), 'another press is another Stop')
                        self.assertIn('  still holding', run.output())
                    else:
                        time.sleep(0.3)
                        self.assertEqual(run.state()['question'], asked, 'Rest pressed again waits for its question')
                        run.answer('')
                        self.assertTrue(run.wait(10))
                        press(second, 2)
                        self.assertIs(self.app.runner.job, run, 'a copy that comes late lets nothing down again')

    def until(self, true, why, timeout=15):
        end = time.monotonic() + timeout
        while not true():
            self.assertLess(time.monotonic(), end, why)
            time.sleep(0.02)

    def test_only_stop_and_rest_are_taken_by_the_apps_other_name_and_only_from_its_own_page(self):
        port = self.http.server_address[1]
        own, other = f'http://127.0.0.1:{port}', f'http://localhost:{port}'
        with mock.patch.object(self.app, 'rest', side_effect=[{}, RuntimeError('nothing was started')]) as rest:
            for origin, path, arm, status in (
                    (own, '/api/stop', 'fake', 200), (other, '/api/stop', 'fake', 200), (other, '/api/rest', 'fake', 200),
                    (other, '/api/rest', 'fake', 400),                                           # refused, and why
                    (other, '/api/stop', 'real', 200), (other, '/api/rest', 'real', 409),        # a page of the other arm
                    (other, '/api/run', 'fake', 403), (f'http://localhost:{port + 1}', '/api/stop', 'fake', 403),
                    ('http://evil.example', '/api/rest', 'fake', 403), ('null', '/api/stop', 'fake', 403)):
                with self.subTest(origin=origin, path=path, arm=arm):
                    req = urllib.request.Request(self.base + path, data=json.dumps({'press': '1', 'arm': arm}).encode(),
                                                 headers={'Origin': origin})
                    try:
                        with urllib.request.urlopen(req, timeout=20) as r:
                            got, may_read = r.status, r.headers['Access-Control-Allow-Origin']
                    except urllib.error.HTTPError as exc:
                        got, may_read = exc.code, exc.headers['Access-Control-Allow-Origin']
                    self.assertEqual(got, status)
                    self.assertEqual(may_read, None if status == 403 else origin)
        self.assertEqual(rest.call_count, 2)

    def test_asked_again_how_things_stand_the_app_reads_no_record_and_starts_no_program(self):
        # The page asks more than once a second, and each answer took 0.25 s of processor (2026-12-31): the board's
        # record and the reach map read afresh, and git started twice.
        paths = self.app.paths
        board = board_record(paths.data, '2026-12-21_150000', latest=True)
        reach_record(paths, board, refused=['a1'])
        (paths.trials / 'chess-2026-12-21_150200.yaml').write_text(yaml.safe_dump({'move': 'd7d5', 'outcome': 'done'}))
        self.app.game.push('d2d4', 'you')
        self.app.game.push('d7d5', 'arm')
        self.app.game.moves[-1]['trial'] = paths.plain(paths.trials / 'chess-2026-12-21_150200.yaml')

        def state():
            status, body = self.call('/api/state')
            self.assertEqual(status, 200)
            return json.loads(body)['game']
        first = state()
        self.assertEqual((first['refused'], first['arm_last']['trial']['outcome']), (['a1'], 'done'))
        with mock.patch.object(sf.yaml, 'safe_load') as read, mock.patch.object(sf.subprocess, 'run') as started:
            for _ in range(3):
                self.assertEqual(state(), first)
        self.assertEqual((read.call_count, started.call_count), (0, 0))
        reach_record(paths, board, refused=['a1', 'h8'])
        self.assertEqual(state()['refused'], ['a1', 'h8'], 'one that changed is read again')

    def test_the_page_says_when_a_stop_did_not_work(self):
        page, script = (self.call(p)[1].decode() for p in ('/', '/static/app.js'))
        self.assertIn('id="not-stopped"', page)
        words = script.split('const NOT_STOPPED = {')[1].split('\n};')[0]
        for stands in ('moving', 'waiting', 'still'):
            self.assertIn(f'\n  {stands}: [', words)
        self.assertIn('Switch the arm\\\'s power off now', words.split('moving: [')[1].split('],')[0])

    def all_arms(self):
        """The server on Arms: the pretend one, the lab's, and a "real" one in a scratch folder. Nothing is run."""
        lock = tempfile.NamedTemporaryFile()  # noqa: SIM115
        self.addCleanup(lock.close)
        patch = mock.patch.object(server, 'REAL_LOCK', pathlib.Path(lock.name))
        patch.start()
        self.addCleanup(patch.stop)
        real, lab = sf.Paths(ROOT, scratch_world(self)), sf.Paths(ROOT, lab_world(self))
        fake = self.app
        make = {'fake': lambda: server.App(fake.paths, fake_world=fake.fake_world, seed=1),
                'lab': lambda: server.LabApp(lab, fake_world=lab.data, seed=1),
                'real': lambda: server.App(real, seed=1)}
        arms = server.Arms(make, 'fake')
        self.addCleanup(arms.close)
        self.http.RequestHandlerClass.arms = arms
        return arms, make

    def press(self, path, body, arm):
        status, said = self.call(path, body, {'X-Chess-App': '1', 'X-Chess-Arm': arm})
        return status, json.loads(said)

    def test_the_page_changes_between_the_pretend_arm_and_the_real_one(self):
        arms, make = self.all_arms()
        status, state = self.press('/api/connect', {'mode': 'real'}, 'fake')
        self.assertEqual((status, state['mode']), (200, 'real'))
        self.assertEqual(state['data'], str(arms.app.paths.data))
        self.assertNotEqual(arms.app.paths.data, self.app.paths.data, 'each has its own records')
        with self.assertRaisesRegex(RuntimeError, 'Another chess app'):
            server.Arms(make, 'real')
        # The real arm left up: said first, and left only if you mean it.
        arms.app.arm = {'state': 'waiting over the board', 'since': None, 'by': None}
        status, said = self.press('/api/connect', {'mode': 'fake'}, 'real')
        self.assertEqual((status, arms.app.mode), (400, 'real'))
        self.assertIn('Press Rest first', said['error'])
        status, state = self.press('/api/connect', {'mode': 'fake', 'anyway': True}, 'real')
        self.assertEqual((status, state['mode']), (200, 'fake'))
        server.Arms(make, 'real').close()           # the real arm is free again
        self.assertEqual(self.press('/api/connect', {'mode': 'other'}, 'fake')[0], 400)

    def test_each_of_the_three_arms_keeps_its_own_game(self):
        arms, _ = self.all_arms()
        opening = {'fake': 'e2e4', 'lab': 'd2d4', 'real': 'c2c4'}
        for mode in ('fake', 'lab', 'real'):
            arms.connect(mode)
            arms.app.game.push(opening[mode], 'you')
            arms.app.save()
        was = 'real'
        for mode in ('lab', 'fake', 'real', 'lab'):
            status, state = self.press('/api/connect', {'mode': mode}, was)
            self.assertEqual((status, state['mode']), (200, mode), state)
            self.assertEqual([m['uci'] for m in state['game']['moves']], [opening[mode]])
            self.assertEqual(json.loads(self.call('/api/lab/board')[1])['mode'], mode, 'the lab says whose board it is')
            was = mode

    def test_the_go_is_given_in_the_lab_to_the_arm_drawn_there_and_to_no_other(self):
        arms, _ = self.all_arms()
        for mode in ('fake', 'real'):
            arms.connect(mode)
            with mock.patch.object(arms.app, 'answer') as answer:
                self.assertEqual(self.press('/api/lab/go', {'at': 'now'}, 'lab')[0], 409, 'as the lab page presses it')
                status, said = self.press('/api/lab/go', {'at': 'now'}, mode)
                self.assertEqual(status, 400)
                self.assertIn('is given on the chess page, beside Stop', said['error'])
                answer.assert_not_called()
        app = arms.connect('lab')
        app.set_settings({'times': 4})
        question = {'id': 7, 'kind': 'go', 'text': 'Switch torque on?', 'buttons': [
            {'label': 'Switch torque on', 'answer': 'go', 'style': 'primary'},
            {'label': 'Not now', 'answer': 'no', 'style': 'quiet'}]}
        job = app.runner.job = mock.Mock(started=time.time() - 5, stopped=False, meta={}, question=question)
        self.addCleanup(setattr, app.runner, 'job', None)
        job.name, job.went.return_value, job.state.side_effect = 'move', None, lambda **_: {'question': question}
        hand_out(app, at='now')
        self.assertEqual(app.job_state()['question']['text'], 'The arm has its way worked out. Make the move?')
        self.assertEqual([b['label'] for b in app.job_state()['question']['buttons']], ['Make the move', 'Not now'])
        self.assertEqual(self.press('/api/lab/go', {'at': 'before'}, 'lab')[0], 400, 'a plan not drawn any more')
        job.answer.assert_not_called()
        self.assertEqual(self.press('/api/lab/go', {'at': 'now'}, 'lab')[0], 200)
        job.answer.assert_called_once_with('go 4', 7)
        job.question, job.went.return_value = None, {'answer': 'go 4', 'at': 12.5}
        plan = json.loads(self.call('/api/lab/board')[1])['plan']
        self.assertEqual((plan['state'], plan['went'], plan['times']), ('going', 12.5, 4))
        self.assertEqual(self.press('/api/lab/go', {'at': 'now'}, 'lab')[0], 400, 'given already')

    def test_the_arm_in_the_lab_makes_moves_and_nothing_else(self):
        app = self.all_arms()[0].connect('lab')
        for run in ('first_look', 'board', 'reach', 'rest'):
            status, said = self.press('/api/run', {'kind': run}, 'lab')
            self.assertEqual(status, 400, run)
            self.assertIn('it needs no setup, no measuring and no rest', said['error'])
        self.assertIsNone(app.runner.job)
        app.set_settings({'step': True, 'look': True, 'correct': True, 'plan_only': True, 'wait': 'upright'})
        self.assertEqual(app._move_options(),
                         ['--wait', 'upright', '--no-step', '--no-look', '--no-aim', '--no-side-camera'])
        self.assertEqual(self.press('/api/settings', {'times': 3}, 'lab')[0], 400)

    def test_the_lab_is_chosen_only_with_a_lab_page_here_that_can_draw_its_arm(self):
        with tempfile.TemporaryDirectory() as folder, mock.patch.object(server, 'SITE', pathlib.Path(folder)):
            world = scratch_world(self)
            with self.assertRaisesRegex(RuntimeError, 'not built in this folder yet: run "make site"'):
                server.lab_app(world)
            built = pathlib.Path(folder) / 'robotics-software-engineering/lab/board.js'
            built.parent.mkdir(parents=True)
            built.write_text('// from before it had an arm of its own')
            with self.assertRaisesRegex(RuntimeError, 'not this app\'s: run "make site"'):
                server.lab_app(world)
            shutil.copy(ROOT / 'lab/board.js', built)
            app = server.lab_app(world)
            self.addCleanup(app.close)
            self.assertEqual((app.mode, app.fake), ('lab', True))

    def test_in_the_lab_a_game_can_start_at_once(self):
        import chess_mover as cm  # noqa: PLC0415
        import fake_mover  # noqa: PLC0415
        world = lab_world(self)
        app = server.LabApp(sf.Paths(ROOT, world), fake_world=world, seed=1)
        self.addCleanup(app.close)
        self.assertIsNone(app.needs(), 'its board is measured, its squares are mapped')
        is_ = app.lab_board()
        self.assertEqual((is_['turn'], is_['plan'], len(is_['pieces'])), ('you', None, 18))
        self.assertAlmostEqual(is_['arm_q']['shoulder_pan'], 1.2, delta=0.05, msg='folded, turned aside')
        # The map it brings holds for the mover as it is now.
        arm, pieces = cm.Planner(), cm.load_pieces(app.paths.pieces)
        refused = app.game_state()['refused']
        with contextlib.redirect_stdout(io.StringIO()):
            board = cm.load_board(app.board_path(), pieces)[0]
            for square in ('a8', 'e4', 'h2'):
                found = cm.reach_square(arm, board, pieces, square)
                self.assertEqual(any('refused' in v for v in found.values()), square in refused, square)
        # Opened again, the folder keeps its game and where the arm stands, and has those records afresh.
        app.game.push('e2e4', 'you')
        app.save()
        state = yaml.safe_load((world / 'world.yaml').read_text())
        state['drawn']['shoulder_pan'] = 0.5
        (world / 'world.yaml').write_text(yaml.safe_dump(state))
        app.paths.pieces.write_text('changed')
        fake_mover.lab_world(world)
        again = server.LabApp(sf.Paths(ROOT, world), fake_world=world)
        self.addCleanup(again.close)
        self.assertEqual([m['uci'] for m in again.game.moves], ['e2e4'])
        self.assertEqual(again.lab_board()['arm_q']['shoulder_pan'], 0.5)
        self.assertIsNone(again.needs())

    def test_a_page_that_shows_the_pretend_arm_cannot_press_the_real_ones_buttons(self):
        arms, _ = self.all_arms()
        old = arms.app
        arms.connect('real')
        with mock.patch.object(arms.app, 'start') as start:
            self.assertEqual(self.press('/api/run', {'kind': 'rest'}, 'fake')[0], 409)
            self.assertEqual(self.call('/api/run', {'kind': 'rest'})[0], 409, 'a page that does not say')
            start.assert_not_called()
            self.assertEqual(self.press('/api/stop', {}, 'fake')[0], 200, 'Stop always gets through')
            self.assertEqual(self.press('/api/run', {'kind': 'rest'}, 'real')[0], 200)
            start.assert_called_once()
        with self.assertRaisesRegex(RuntimeError, 'other arm'):
            old.run('rest')                         # a press that was on its way as the arm changed
        self.assertIsNone(old.runner.job)

    def test_the_arm_does_not_change_while_a_run_is_going(self):
        arms, _ = self.all_arms()
        arms.app.runner.job = mock.Mock(running=True, title='A move')
        try:
            status, said = self.press('/api/connect', {'mode': 'real'}, 'fake')
        finally:
            arms.app.runner.job = None
        self.assertEqual((status, arms.app.mode, arms.app.retired), (400, 'fake', False))
        self.assertIn('A move is still running', said['error'])

    def test_a_bad_pieces_file_is_not_saved(self):
        before = self.app.paths.pieces.read_text()
        status, body = self.call('/api/pieces', {'text': before.replace('grip_width_mm: 7', 'grip_width_mm: -7')})
        self.assertEqual(status, 400)
        self.assertIn('pawn needs grip_width_mm', json.loads(body)['error'])
        self.assertEqual(self.app.paths.pieces.read_text(), before)
        status, _ = self.call('/api/pieces', {'text': before.replace('grip_width_mm: 7', 'grip_width_mm: 8')})
        self.assertEqual(status, 200)
        self.assertIn('grip_width_mm: 8', self.app.paths.pieces.read_text())

    def test_play_asks_for_the_board_and_its_reach_map_before_your_move(self):
        # 2026-12-22: with no reach map your move was taken, and the arm's first move then ended in an error.
        self.app.set_settings({'opponent': 'random', 'kinds': ['p', 'k']})
        self.app.new_game()
        paths = self.app.paths

        def asks(step, words):
            needs = json.loads(self.call('/api/state')[1])['game']['needs']
            self.assertEqual(needs['step'], step)
            self.assertIn(words, needs['words'])
            status, body = self.call('/api/game/move', {'move': 'e2e4'})
            self.assertEqual((status, json.loads(body)['error']), (400, needs['words']))
            self.assertEqual(self.app.game.moves, [], 'your move is not taken yet')
        asks('board', 'has not been measured')
        old = board_record(paths.data, '2026-12-21_150000', latest=True)
        asks('reach', 'no reach map yet')
        reach_record(paths, old, ['a1', 'h1'])
        self.assertIsNone(self.app.game_state()['needs'])
        self.assertEqual(self.app.game_state()['refused'], ['a1', 'h1'])
        # The board measured again, as after it was moved: the old map's squares are not this one's.
        board = board_record(paths.data, '2026-12-21_160000', latest=True)
        asks('reach', 'measured again since')
        self.assertEqual(self.app.game_state()['refused'], [])
        # The arm to move first: nothing started for it either, then its move is chosen by the new map.
        self.app.new_game({'arm_side': 'w'})
        status, body = self.call('/api/game/arm/go', {})
        self.assertEqual(status, 400)
        self.assertIn('measured again since', json.loads(body)['error'])
        self.assertIsNone(self.app.runner.job, 'nothing started')
        reach_record(paths, board, [f + r for f in 'abcdefgh' for r in '1234' if f + r not in ('e2', 'e4')])
        for waiting, how, held, then, why in (
                ('a2a3', 'at random', None, 'e2e4', 'the one pawn move in reach'),
                ('e2e4', 'at random', None, 'e2e4', 'in reach: it stays'),
                ('a2a3', 'chosen by you', None, 'a2a3', 'yours stays yours'),
                ('a2a3', 'at random', {'piece': 'pawn', 'from': 'a2', 'to': 'a3'}, 'a2a3', 'its pawn is in the jaw')):
            self.app.pending, self.app.held = {'uci': waiting, 'how': how}, held
            self.app._reach_ended(mock.Mock(returncode=0))
            self.assertEqual(self.app.pending['uci'], then, why)

    def test_your_move_is_checked_and_the_arms_is_chosen_from_what_it_can_make(self):
        reach_record(self.app.paths, board_record(self.app.paths.data, '2026-12-21_150000', latest=True))
        self.app.set_settings({'opponent': 'random', 'kinds': ['p', 'k']})
        self.app.new_game()
        status, body = self.call('/api/game/move', {'move': 'e2e5'})
        self.assertEqual(status, 400)
        self.assertIn('not a legal move', json.loads(body)['error'])
        with mock.patch.object(self.app, 'start', side_effect=RuntimeError('Letting the arm down is still running')):
            state = self.app.human_move('e2e4')     # yours stands, though the arm's cannot start
        self.assertIn('still running', self.app.last['problem'])
        pending = self.app.pending
        self.assertIsNotNone(pending['uci'])
        piece = self.app.game.position.board[chess.index_of(pending['uci'][:2])]
        self.assertIn(piece, 'pk')
        self.assertTrue(state['arm_turn'])
        self.assertEqual(state['moves'][0]['san'], 'e4')

    def your_move(self, move):
        """Your move made and the arm's turn come, its move not started (no board is measured here)."""
        self.app.game.push(move, 'you')
        self.app.choose_arm_move()

    def test_rest_pressed_again_does_not_call_off_the_question_it_waits_for(self):
        # 2026-12-25: five times Rest, then Rest or Stop again before its button came, and the arm still holding.
        # A run as the mover's rest: slow to reach the arm, then its question, called off by a Ctrl-C.
        rest = ("import time\ntime.sleep(1.5)\ntry:\n a = input('>>> Support the arm, then press Enter on an empty line "
                "to release torque; anything else keeps it holding. ')\nexcept KeyboardInterrupt:\n a = 'keep'\n"
                "print('  torque off' if a == '' else '  still holding')")
        move = ("import time\nprint('  torque on, holding', flush=True)\ntry:\n time.sleep(30)\n"
                "except KeyboardInterrupt:\n print('  STOPPED: stopped by the person at the arm')\n")
        asks = move + ' time.sleep(1)\n' + '\n'.join(' ' + line for line in rest.split('\n')[2:])
        script = {'rest': rest, 'move': move}

        def argv(args, first_look=False):
            ends = '\nraise SystemExit(1)' if args[0] == 'move' else ''      # a stopped move fails
            return [sys.executable, '-I', '-c', script[args[0]] + ends]

        def question():
            end = time.monotonic() + 15
            while time.monotonic() < end:
                job = self.app.runner.job
                q = job.state()['question']
                if q and q['kind'] == 'release':
                    return job, q
                time.sleep(0.02)
            self.fail('its question never came')

        def twice():
            for _ in range(3):
                self.assertEqual(self.call('/api/rest', {})[0], 200)
                time.sleep(0.2)
        with mock.patch.object(self.app, 'mover_argv', side_effect=argv):
            twice()
            job, q = question()
            self.call('/api/rest', {})                      # at the question itself
            time.sleep(0.3)
            self.assertEqual(self.app.runner.job.state()['question']['id'], q['id'])
            self.call('/api/answer', {'text': '', 'id': q['id']})
            self.assertTrue(job.wait(10))
            self.assertEqual(self.app.arm['state'], 'limp')
            for script['move'] in (move, asks):             # one that ends unasked, and one that asks
                run = self.app.start('move', ['move'], 'The arm\'s move')
                while not any('torque on' in line for line in run.output()):
                    time.sleep(0.02)
                twice()
                job, q = question()
                self.assertEqual(job.name, 'rest' if script['move'] is move else 'move')
                self.call('/api/answer', {'text': '', 'id': q['id']})
                self.assertTrue(job.wait(10))
                self.assertEqual(self.app.arm['state'], 'limp')
                time.sleep(0.3)
                self.assertFalse(self.app.runner.busy(), 'let down once, not asked again')

    def test_the_arm_is_given_other_moves_and_the_page_follows_the_one_it_makes(self):
        reach_record(self.app.paths, board_record(self.app.paths.data, '2026-12-21_150000', latest=True))
        self.app.set_settings({'opponent': 'random', 'kinds': ['p', 'k']})
        self.app.new_game()
        started = []
        with mock.patch.object(self.app, 'start', side_effect=lambda *a, **kw: started.append((a, kw))):
            self.app.human_move('e2e4')
            asked = self.app.pending['uci']
            args = started[0][0][1]
            self.assertEqual(args[args.index('--wait') + 1], 'board')
            others = args[args.index('--instead') + 1].split(',')
            self.assertEqual(len(set(others)), engine.INSTEAD)
            self.assertNotIn(asked, others)
            # One you chose is made or not: nothing in its place.
            self.app.set_arm_move('e7e5')
            self.app.arm_go()
            self.assertNotIn('--instead', started[1][0][1])
        self.app.pending = {'uci': asked, 'san': 'x', 'how': 'a random legal move'}
        fen, made = self.app.game.position.fen(), others[0]
        trial = self.app.paths.trials / 'chess-2026-12-23_200936.yaml'
        trial.parent.mkdir(parents=True, exist_ok=True)
        trial.write_text(yaml.safe_dump({'move': made, 'asked': asked, 'refused': {asked: 'no room'},
                                         'outcome': 'done', 'cycle_s': 60.0}))
        job = mock.Mock(title='The arm\'s move x', returncode=0, stopped=False)
        job.output.return_value = [f'  INSTEAD of {asked}: {made}']
        self.app._follow_instead(job)
        self.assertEqual(self.app.pending['uci'], made)
        self.assertIn('instead of', self.app.pending['how'])
        self.app._arm_move_ended(job, asked, fen, time.time() - 5)
        self.assertEqual((self.app.game.moves[-1]['uci'], self.app.game.moves[-1]['by']), (made, 'arm'))
        self.assertIsNone(self.app.pending)

    def test_an_arm_left_waiting_over_the_board_is_said_so_even_after_a_miss(self):
        for code in (0, 1):
            job = mock.Mock(title='The arm\'s move x', returncode=code, stopped=False, meta={})
            job.name = 'move'
            job.output.return_value = ['  torque on, holding', '  STOPPED: missed the pawn on e7: nothing in the jaw'
                                       if code else '', '  The arm waits over the board, holding itself, until']
            self.app._ended(job)
            self.assertEqual(self.app.arm['state'], 'waiting over the board')

    def test_auto_is_switched_on_by_the_page_and_off_by_stop_by_rest_and_when_the_arm_is_let_go(self):
        def on():
            status, state = self.press('/api/auto', {'on': True}, 'fake')
            self.assertEqual((status, state['auto']), (200, True))
        self.assertFalse(self.app.state()['auto'], 'off as the app starts')
        self.assertEqual(self.call('/api/auto', {'on': True}, headers={})[0], 403)
        self.assertEqual(self.press('/api/auto', {'on': True}, 'real')[0], 409, 'a page of the other arm')
        self.assertFalse(self.app.auto.on)
        for path, body in (('/api/auto', {'on': False}), ('/api/auto', {}), ('/api/stop', {}), ('/api/rest', {})):
            on()
            with mock.patch.object(self.app, 'run') as run:
                self.assertEqual(self.press(path, body, 'fake')[0], 200)
            self.assertFalse(self.app.auto.on, path)
            self.assertEqual(run.called, path == '/api/rest')
        for said, still in (('  The arm waits over the board, holding itself, until', True), ('  torque off', False)):
            on()
            job = mock.Mock(title='The arm\'s move x', returncode=0 if still else 1, stopped=False, meta={})
            job.name = 'move'
            job.output.return_value = ['  torque on, holding', said]
            self.app._ended(job)
            self.assertEqual(self.app.auto.on, still, said)
        on()
        self.app.save()
        again = server.App(self.app.paths, fake_world=self.app.fake_world, seed=1)
        self.addCleanup(again.close)
        self.assertFalse(again.auto.on, 'and not kept from one start to the next')
        arms, _ = self.all_arms()
        arms.app.auto.switch(True)
        was = arms.app
        self.assertFalse(self.press('/api/connect', {'mode': 'lab'}, 'fake')[1]['auto'], 'nor for another arm')
        self.assertFalse(was.auto.on)

    def test_only_the_page_itself_counts_as_open_for_auto(self):
        self.app.runner.job = job = jobs.Job('look', [], None)
        job._take('\n>>> Type go to switch torque on: ')
        with mock.patch.object(self.app.auto, 'mark', object()):        # on, with no one there who presses
            for asks, counts in (({}, False), ({'X-Chess-App': '1'}, True)):
                said = json.loads(self.call('/api/state', headers=asks)[1])
                self.assertEqual(said['job']['question']['auto_s'], 3.0, asks)
                self.assertEqual(self.app.auto.told is not None, counts, asks)

    def test_you_can_choose_the_arms_move_and_one_it_cannot_make_is_yours_by_hand(self):
        self.app.set_settings({'opponent': 'random', 'kinds': ['p', 'k']})
        self.app.new_game()
        self.your_move('e2e4')
        state = json.loads(self.call('/api/game/arm/set', {'move': 'b8c6'})[1])  # no knight in this game
        self.assertIn('not a legal move', state['error'])
        state = json.loads(self.call('/api/game/arm/set', {'move': 'c7c5'})[1])
        self.assertEqual(state['pending']['how'], 'chosen by you')
        self.assertNotIn('cannot', state['pending'])
        # A knight game: the arm is set to move pawns and kings only, so a knight move is refused.
        self.app.set_settings({'kinds': ['p', 'n', 'k']})
        self.app.new_game()
        self.your_move('e2e4')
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
        self.your_move('e2e4')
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
        # Gripped at the second try, or slipped out as it was lifted: what its last time down says.
        step = {'piece': 'pawn', 'from': 'c7', 'to': 'c6', 'jaw_closed_deg': 1.0,
                'again': [{'jaw_hold': {'load': 0.2}}]}
        self.assertEqual(server.held_in_jaw({'steps': [step]})['from'], 'c7')
        for changes in ({'again': [{'jaw_hold': {'load': 0.2}, 'slipped': 'as it was lifted'}]}, {'placed': True},
                        {'dropped': 'on the way'}):
            self.assertIsNone(server.held_in_jaw({'steps': [dict(step, **changes)]}), changes)
        # "The jaw is empty now": let go some other way.
        self.app.held = {'piece': 'pawn', 'from': 'd7', 'to': 'd6', 'move': 'd7d6'}
        state = json.loads(self.call('/api/game/held/clear', {})[1])
        self.assertIsNone(state['held'])


    def test_a_landing_is_measured_only_where_a_piece_of_the_arms_stands_and_its_jaw_is_empty(self):
        self.app.set_settings({'opponent': 'random', 'kinds': ['p', 'k'], 'wait': 'upright'})
        self.app.new_game()
        started = []
        with mock.patch.object(self.app, 'start', lambda *a, **k: started.append((a, k))):
            with self.assertRaisesRegex(ValueError, 'has not moved a piece yet'):
                self.app.measure_landing()
            for move, by in (('e2e4', 'you'), ('d7d5', 'arm')):
                self.app.game.push(move, by)
            self.app.held = {'piece': 'pawn', 'from': 'd7', 'to': 'd5', 'move': 'd7d5'}
            with self.assertRaisesRegex(ValueError, 'still holds the pawn'):
                self.app.measure_landing()
            self.app.held = None
            self.app.measure_landing()
            ((name, args, title), how), = started
            self.assertEqual((name, args[:3], title, how['meta']), (
                'look', ['look', 'd5', '--no-window'], 'Measuring the landing on d5', {'square': 'd5'}))
            self.assertEqual(args[args.index('--wait') + 1], 'upright', 'back to where the arm waits')
            self.assertIn('/3p4/4P3/', args[args.index('--fen') + 1])
            self.app.game.push('e4d5', 'you')
            for square in (None, 'd5', 'd7'):
                with self.assertRaisesRegex(ValueError, 'No piece of the arm\'s stands on d[57] now'):
                    self.app.measure_landing(square)
        self.assertEqual(len(started), 1)

    # -- where pieces landed, clicked when you like
    def landing(self, body):
        status, out = self.call('/api/landing', body)
        return status, json.loads(out)

    def waits(self):
        return [ld['picture'] for ld in json.loads(self.call('/api/state')[1])['landings']]

    def test_where_a_piece_landed_is_clicked_on_the_page_while_the_arm_still_moves(self):
        picture = landing_picture(self.app)
        job = jobs.Job('move', [PYTHON, '-c', 'import sys; print(sys.argv[1]); input(">>> What now? ")',
                                f'  the picture to measure where the pawn landed on d5: {picture}'], cwd=str(ROOT))
        self.app.runner.start(job)
        end = time.monotonic() + 20
        while not self.waits() and time.monotonic() < end:
            time.sleep(0.05)
        asked, = json.loads(self.call('/api/state')[1])['landings']
        self.assertEqual({k: asked[k] for k in ('picture', 'piece', 'square', 'where', 'offer')},
                         {'picture': picture, 'piece': 'pawn', 'square': 'd5', 'where': 'round head', 'offer': None})
        self.assertEqual(self.call(asked['url'])[0], 200)
        import landings as ld  # noqa: PLC0415
        click = ld.click_at(ld.read(ROOT / picture), (3.0, -4.0)).tolist()
        status, out = self.landing({'picture': picture, 'click': click})
        self.assertEqual((status, out['landed']['offset_mm']), (200, {'files': 3.0, 'ranks': -4.0}))
        self.assertTrue(job.running, 'the arm goes on meanwhile')
        self.assertEqual(self.waits(), [], 'and its words, read again, do not bring it back')
        # The move's record is written once it is over: the mover takes the click into it then.
        self.assertFalse(list(self.app.paths.trials.glob('*.yaml')))
        trial = self.app.paths.trials / 'chess-2026-12-31_200001.yaml'
        ld.save_trial(trial, {'move': 'd7d5', 'steps': [{'landing': {'picture': picture}}]}, self.app.paths.out,
                      (ROOT / picture).parent)
        self.assertEqual(yaml.safe_load(trial.read_text())['landed'], [out['landed']])
        job.answer('')
        self.assertTrue(job.wait(20))

    def test_a_click_on_another_square_is_kept_only_if_you_say_so_and_a_skip_is_left_in_the_records(self):
        import landings as ld  # noqa: PLC0415
        pictures = [landing_picture(self.app, stamp=f'2026-12-31_20000{n}') for n in (1, 2)]
        for n, picture in enumerate(pictures, 1):
            (self.app.paths.trials / f'chess-2026-12-31_20000{n}.yaml').write_text(yaml.safe_dump({
                'move': 'd7d5', 'outcome': 'done', 'steps': [{'piece': 'pawn', 'from': 'd7', 'to': 'd5', 'placed': True,
                                                              'landing': {'picture': picture}}]}))
        self.app.landings = list(reversed(pictures))

        def to_click():
            return [t['steps'][0]['to_click'] for t in records.listing(self.app.paths)['trials']]
        self.assertEqual((self.waits(), to_click()), (self.app.landings, self.app.landings))
        click = ld.click_at(ld.read(ROOT / pictures[0]), (0.0, 20.0)).tolist()
        status, out = self.landing({'picture': pictures[0], 'click': click})
        self.assertEqual((status, out['landed']['on'], len(self.waits())), (200, 'd6', 2), 'asked first')
        self.assertEqual(to_click(), self.app.landings)
        status, out = self.landing({'picture': pictures[0], 'click': click, 'anyway': True})
        self.assertEqual((status, out['landed']['offset_mm']['ranks']), (200, 20.0))
        self.assertEqual((self.waits(), to_click()), ([pictures[1]], [pictures[1], None]))
        self.assertEqual(self.landing({'picture': pictures[1], 'skip': True}), (200, {'landed': None}))
        self.assertEqual((self.waits(), to_click()), ([], [pictures[1], None]), 'off the page, and still in Records')
        status, asked = self.call(f'/api/landing?picture={pictures[1]}')
        self.assertEqual((status, json.loads(asked)['square']), (200, 'd5'))
        self.assertEqual(self.landing({'picture': pictures[1], 'click': [299.5, 299.5]})[0], 200)
        self.assertEqual(to_click(), [None, None])
        listed = records.listing(self.app.paths)
        self.assertEqual(listed['summary']['landings'], 2)
        self.assertTrue(listed['trials'][0]['landed'][0]['url'].endswith('/0-landed-d5-marked.png'))

    def test_only_a_picture_of_a_landing_is_clicked_and_only_in_the_picture(self):
        picture = landing_picture(self.app)
        outside = self.app.paths.plain(self.app.paths.trials / '0-landed-d5-click.png')
        for other in (outside, '../../etc/passwd', picture.replace('-click', '-other'), '', None):
            self.assertEqual(self.landing({'picture': other, 'click': [1, 1]})[0], 400, other)
            self.assertEqual(self.call(f'/api/landing?picture={other}')[0], 404, other)
        for click in (None, [1], ['1', '2'], [1, 2, 3], [700, 10], [-5, 10]):
            self.assertEqual(self.landing({'picture': picture, 'click': click})[0], 400, click)
        import landings as ld  # noqa: PLC0415
        self.assertNotIn('answer', ld.read(ROOT / picture))
        with mock.patch.object(ld, 'answer', side_effect=OSError(28, 'No space left on device')):
            status, out = self.landing({'picture': picture, 'skip': True})
        self.assertEqual((status, out['error']), (400, 'Your click could not be saved: No space left on device.'))

    def test_the_newest_pictures_of_a_game_wait_through_a_restart_and_a_new_game_starts_without(self):
        pictures = [landing_picture(self.app, stamp=f'2026-12-31_2000{n:02}') for n in range(server.PICTURES_KEPT + 2)]
        job = mock.Mock()
        job.output.return_value = [f'  the picture to measure where the pawn landed on d5: {p}' for p in pictures]
        self.app._take_pictures(job)
        newest = pictures[:-server.PICTURES_KEPT - 1:-1]
        self.assertEqual(self.waits(), newest)
        again = server.App(self.app.paths, fake_world=self.app.fake_world, seed=1)
        self.addCleanup(again.close)
        shutil.rmtree((ROOT / newest[0]).parent)                     # cleared away to make room
        self.assertEqual([ld['picture'] for ld in again.state()['landings']], newest[1:])
        self.app.new_game()
        self.app._take_pictures(job)
        self.assertEqual(self.waits(), [])

    # -- a capture stopped part way
    TAKES = '4k3/pppp1ppp/8/4p3/4PP2/8/PPPP2PP/4K3'

    def takes(self):
        """The game of 2026-12-23 22:00: the arm to take the pawn on f4 with the one on e5."""
        self.app.set_settings({'opponent': 'random', 'kinds': ['p', 'k']})
        self.app.new_game()
        for move in ('e2e4', 'e7e5', 'f2f4'):
            self.app.game.push(move, 'you')
        self.app.choose_arm_move()
        self.app.set_arm_move('e5f4')
        self.app.pending['how'] = 'at random'
        self.app.paths.trials.mkdir(parents=True, exist_ok=True)

    def tried(self, steps, outcome, stamp, before=(), code=1, ended=True):
        """A try of e5f4 as the mover kept it, `steps` [(from, to, placed or the stage it stopped at)]."""
        trial = self.app.paths.trials / f'chess-{stamp}.yaml'
        trial.write_text(yaml.safe_dump({
            'started': f'{stamp[:10]}T{stamp[11:13]}:{stamp[13:15]}:{stamp[15:]}', 'move': 'e5f4',
            'position_before': self.TAKES, 'outcome': outcome, 'done_before': list(before),
            'steps': [{'piece': 'pawn', 'from': a, 'to': b, **({'placed': True} if how is True else {'stage': how})}
                      for a, b, how in steps]}))
        if ended:
            job = mock.Mock(title='The arm\'s move exf4', returncode=code, stopped=False, meta={})
            job.name, job.output.return_value = 'move', ['  torque on, holding', f'  STOPPED: {outcome}']
            self.app._ended(job)
            self.app._arm_move_ended(job, 'e5f4', self.app.game.position.fen(), time.time() - 60)

    def goes(self):
        """The mover's words for the arm's try, as Try again would run it."""
        started = []
        with mock.patch.object(self.app, '_need_setup'), \
                mock.patch.object(self.app, 'start', side_effect=lambda *a, **kw: started.append(a)):
            self.app.arm_go()
        return started[0][1]

    def test_the_arm_takes_its_pictures_unless_you_switch_them_off(self):
        self.takes()
        self.assertNotIn('--no-measure', self.goes())
        self.assertEqual(self.call('/api/settings', {'measure': False})[0], 200)
        self.assertIn('--no-measure', self.goes())

    def test_try_again_goes_on_with_the_pawn_it_had_not_moved(self):
        # 2026-12-23 22:01: the pawn on f4 taken off, the one on e5 missed; Try again went to lift the one on f4.
        self.takes()
        reach_record(self.app.paths, board_record(self.app.paths.data, '2026-12-21_150000', latest=True))
        self.assertIn('--instead', self.goes(), 'nothing moved yet: another move would do')
        self.tried([('f4', 'off the board', True), ('e5', 'f4', 'gripping the pawn on e5')],
                   'stopped: missed the pawn on e5: nothing in the jaw (4 tries)', '2026-12-23_220130')
        state = json.loads(self.call('/api/state')[1])['game']
        self.assertEqual([(s['from'], s['to'], s['done']) for s in state['steps']],
                         [('f4', 'off the board', True), ('e5', 'f4', False)])
        self.assertEqual(state['pending']['stopped_at'],
                         {'from': 'e5', 'stage': 'gripping the pawn on e5', 'tries': 1})
        args = self.goes()
        self.assertEqual(args[args.index('--done') + 1], 'f4')
        self.assertEqual(args[args.index('--fen') + 1].split()[0], self.TAKES, 'the position before the move')
        self.assertNotIn('--instead', args, 'a move half made is finished')
        # Another miss: what the try before it did is kept.
        self.tried([('e5', 'f4', 'going down to e5')], 'stopped by the person at the arm', '2026-12-23_220346',
                   before=['f4'])
        self.assertEqual(self.app.pending['done'], ['f4'])
        self.assertEqual(self.app.pending['stopped_at']['stage'], 'going down to e5')
        # Nothing that would leave the pawn off the board unsaid.
        for path, body in (('/api/game/arm/set', {'move': 'd7d6'}), ('/api/game/arm/by-hand', {'move': 'd7d6'}),
                           ('/api/game/undo', {})):
            status, said = self.call(path, body)
            self.assertEqual(status, 400, path)
            self.assertIn('exf4 is half made: the pawn from f4 is off the board', json.loads(said)['error'])
        self.assertEqual(self.app.set_arm_move('e5f4')['pending']['done'], ['f4'], 'chosen again, it is as made')
        # Kept when the app is closed and started again.
        again = server.App(self.app.paths, fake_world=self.app.fake_world, seed=1)
        self.addCleanup(again.close)
        self.assertEqual([s['done'] for s in again.steps()], [True, False])
        # You put the pawn back: the arm takes it off again. Or you moved one yourself.
        state = json.loads(self.call('/api/game/arm/step', {'square': 'f4', 'done': False})[1])
        self.assertEqual([s['done'] for s in state['steps']], [False, False])
        self.assertNotIn('--done', self.goes())
        state = json.loads(self.call('/api/game/arm/step', {'square': 'f4', 'done': True})[1])
        self.assertEqual(state['pending']['done'], ['f4'])
        status, said = self.call('/api/game/arm/step', {'square': 'e5', 'done': True})
        self.assertEqual(status, 400)
        self.assertIn('I made it by hand', json.loads(said)['error'])
        self.assertEqual(self.call('/api/game/arm/step', {'square': 'a7', 'done': True})[0], 400)
        # The rest by hand.
        state = json.loads(self.call('/api/game/arm/by-hand', {'move': 'e5f4'})[1])
        self.assertEqual((state['moves'][-1]['san'], state['pending'], state['steps']), ('exf4', None, []))

    def test_a_move_whose_pieces_all_stand_is_made_though_the_arm_stopped_on_its_way_back(self):
        self.takes()
        self.tried([('f4', 'off the board', True), ('e5', 'f4', True)], 'stopped: elbow_flex fell 12 deg behind its '
                   'goal mid-move: blocked or overloaded. Holding where it is.', '2026-12-23_220130')
        self.assertEqual(self.app.game.moves[-1]['uci'], 'e5f4')
        self.assertEqual(self.app.game.moves[-1]['by'], 'arm')
        self.assertIsNone(self.app.pending)
        self.assertTrue(self.app.last['arm_move']['ok'])
        self.assertIn('elbow_flex joint fell 12 deg behind', self.app.last['arm_move']['after'])

    def test_what_tries_did_before_the_app_kept_it_is_found_as_it_starts(self):
        self.takes()
        self.app.pending['at'] = '2026-12-23T22:00:02'
        self.app.save()
        for stamp, steps in (('2026-12-23_215828', [('f4', 'off the board', True), ('e5', 'f4', True)]),  # before it
                             ('2026-12-23_220005', [('f4', 'off the board', 'gripping the pawn on f4')]),
                             ('2026-12-23_220130', [('f4', 'off the board', True), ('e5', 'f4', 'gripping')]),
                             ('2026-12-23_220346', [])):
            self.tried(steps, 'stopped', stamp, ended=False)
        again = server.App(self.app.paths, fake_world=self.app.fake_world, seed=1)
        self.addCleanup(again.close)
        self.assertEqual(again.pending['done'], ['f4'])
        self.assertIn('put the pawn from f4 off the board at 22:01', again.pending['note'])
        # You say you put it back: not found again the next time.
        again.mark_step('f4', False)
        third = server.App(self.app.paths, fake_world=self.app.fake_world, seed=1)
        self.addCleanup(third.close)
        self.assertNotIn('done', third.pending)


# ------------------------------------------------------------------ the page's own script

#: Just enough of a browser for a page's script: elements read from HTML, and the script's own time. No layout
#: and no style: what is on the page, and what a click or the Tab key gets to.
ELEMENTS = r'''
const fs = require('fs'), vm = require('vm');
class Element {
  constructor(tag, text = null) { Object.assign(this, { tag, text, kids: [], attrs: {}, on: {}, dataset: {}, style: {}, parent: null }); }
  get className() { return this.attrs.class || ''; }
  set className(v) { this.attrs.class = v; }
  get hidden() { return 'hidden' in this.attrs; }
  set hidden(v) { if (v) this.attrs.hidden = ''; else delete this.attrs.hidden; }
  get disabled() { return 'disabled' in this.attrs; }
  set disabled(v) { if (v) this.attrs.disabled = ''; else delete this.attrs.disabled; }
  get textContent() { return this.text ?? this.kids.map((k) => k.textContent).join(''); }
  set textContent(v) { this.replaceChildren(String(v)); }
  set innerHTML(html) { this.kids = []; read(html, this); }
  get classList() {
    const others = (name) => this.className.split(' ').filter((c) => c && c !== name);
    return { toggle: (name, on) => { this.className = [...others(name), ...(on ? [name] : [])].join(' '); } };
  }
  setAttribute(k, v) {
    this.attrs[k] = String(v);
    if (k.startsWith('data-')) this.dataset[k.slice(5).replace(/-(.)/g, (_, c) => c.toUpperCase())] = String(v);
  }
  removeAttribute(k) { delete this.attrs[k]; }
  append(...kids) {
    for (const kid of kids) {
      const k = kid instanceof Element ? kid : new Element('#text', String(kid));
      k.parent = this;
      this.kids.push(k);
    }
  }
  prepend(...kids) { this.kids.unshift(...kids); for (const k of kids) k.parent = this; }
  replaceChildren(...kids) {
    if (this !== document.activeElement && this.contains(document.activeElement)) document.activeElement = document.body;
    this.kids = [];
    this.append(...kids);
  }
  contains(node) { return !!node && (node === this || this.contains(node.parent)); }
  addEventListener(name, fn) { this.on[name] = fn; }
  focus() { document.activeElement = this; }
  click() { for (let n = this.disabled ? null : this; n; n = n.parent) if (n.on.click) n.on.click({ target: this }); }
  is(sel) {
    return sel.match(/\[[^\]]+\]|[#.]?[\w-]+/g).every((p) => (p[0] === '#' ? this.attrs.id === p.slice(1)
      : p[0] === '.' ? this.className.split(' ').includes(p.slice(1))
      : p[0] === '[' ? this.has(...p.slice(1, -1).split('=')) : this.tag === p));
  }
  has(attr, value = null) { return attr in this.attrs && (value === null || this.attrs[attr] === value.replace(/"/g, '')); }
  querySelectorAll(sel) {
    const [first, ...rest] = sel.split(' ');
    const found = this.kids.flatMap((k) => [...(k.is(first) ? [k] : []), ...k.querySelectorAll(first)]);
    return rest.length ? found.flatMap((f) => f.querySelectorAll(rest.join(' '))) : found;
  }
  querySelector(sel) { return this.querySelectorAll(sel)[0] || null; }
}
const document = new Element('#document');
document.createElement = (tag) => new Element(tag);
document.createTextNode = (text) => new Element('#text', text);
function read(html, at) {
  for (const [, close, tag, attrs, ends, text] of html.replace(/<!.*?>/gs, '')
    .matchAll(/<(\/?)([a-z0-9]+)((?:\s+[\w:-]+(?:="[^"]*")?)*)\s*(\/?)>|([^<]+)/gi)) {
    if (text !== undefined) at.append(text);
    else if (close) at = at.parent;
    else {
      const node = new Element(tag);
      for (const [, k, v] of attrs.matchAll(/([\w:-]+)(?:="([^"]*)")?/g)) node.setAttribute(k, v ?? '');
      at.append(node);
      if (!ends && !/^(meta|link|input|img|br)$/.test(tag)) at = node;
    }
  }
}
const posted = [];
const later = setImmediate;
const settle = async () => { for (let i = 0; i < 20; i += 1) await new Promise((r) => later(r)); };
const wrong = (err) => { console.error(err); process.exit(1); };
'''

#: app.js on it: index.html read into elements, the app's answers given to it, and at the end the value of
#: `look` written out.
BROWSER = ELEMENTS + r'''
const { folder, view, gives, look } = JSON.parse(fs.readFileSync(0, 'utf8'));
read(fs.readFileSync(`${folder}/index.html`, 'utf8'), document);
document.body = document.querySelector('body');
document.activeElement = document.body;
const tabStops = (root) => root.querySelectorAll('button').concat(root.querySelectorAll('a'))
  .filter((n) => !('disabled' in n.attrs));
Object.assign(globalThis, { document, posted, gives, tabStops, Node: Element, location: { hash: `#${view}` },
  window: { addEventListener() {}, confirm: () => true },
  fetch: async (path, how) => {
    if (how && how.method === 'POST') posted.push([path, JSON.parse(how.body)]);
    return { ok: true, json: async () => gives[path] || {} };
  } });
Object.assign(location, { hostname: '127.0.0.1', port: '8754' });
// Time stands still until a test passes some (pass): the page's timers, and what it asks for every 0.7 s.
let clock = Date.now();
const timers = new Set();
const timer = (fn, ms = 0, every = 0) => { const t = { fn, at: clock + ms, every }; timers.add(t); return t; };
Date.now = () => clock;
Object.assign(globalThis, { setInterval: (fn, ms) => timer(fn, ms, ms), setTimeout: timer, clearTimeout: (t) => timers.delete(t),
  pass: async (ms) => {
    const until = clock + ms;
    for (;;) {
      const [due] = [...timers].filter((t) => t.at <= until).sort((a, b) => a.at - b.at);
      if (!due) break;
      clock = due.at;
      if (due.every) due.at += due.every; else timers.delete(due);
      due.fn();
      await settle();
    }
    clock = until;
  } });
vm.runInThisContext(fs.readFileSync(`${folder}/app.js`, 'utf8'), { filename: 'app.js' });
globalThis.settle = settle;
settle().then(() => vm.runInThisContext(`(async () => { ${look} })()`)).then((v) => console.log(JSON.stringify(v)))
  .catch(wrong);
'''


@unittest.skipUnless(NODE, 'no node here to run the page\'s script')
class Page(unittest.TestCase):

    def setUp(self):
        world = scratch_world(self)
        self.app = server.App(sf.Paths(ROOT, world), fake_world=world, seed=1)
        self.addCleanup(self.app.close)
        self.app.set_settings({'opponent': 'random', 'kinds': ['p', 'k']})
        self.app.new_game()

    def page(self, view, look, answers=None, **changes):
        """
        What `look` (the body of an async function) returns, on the page as drawn from the app's own state, with
        `changes`; `answers`: what the app gives for other addresses.
        """
        gives = {'/api/state': dict(self.app.state(), **changes), '/api/setup': self.app.setup_state(), **(answers or {})}
        ran = subprocess.run([NODE, '-e', BROWSER], capture_output=True, text=True, timeout=60,
                             input=json.dumps({'folder': str(HERE / 'app/static'), 'view': view, 'gives': gives,
                                               'look': look}, default=str))
        self.assertEqual(ran.returncode, 0, ran.stderr)
        return json.loads(ran.stdout)

    def reset(self, stage, **changes):
        """The app's state with a reset at `stage`, as reset_flow.ResetFlow.shown gives it."""
        carry = {'from': 'e4', 'to': 'e2', 'letter': 'P', 'aside': False}
        return dict({'stage': stage, 'note': None, 'position': {'e4': 'P', 'e8': 'k', 'g1': 'K', 'd5': 'Q'}, 'made': [],
                     'beside': [{'spot': 'spot 1', 'letter': 'n', 'file': 10.4, 'rank': 7, 'by': 'you', 'there': False,
                                 'words': '45 mm from the board\'s edge'}], 'first': [],
                     'left': [{'square': 'b8', 'letter': 'n', 'short': 'no room for the jaws', 'why': '-4 mm'}],
                     'extra': ['Q'], 'yours': [], 'pieces': 32, 'at_home': 5, 'ask': None, 'now': None, 'todo': [carry],
                     'seconds': 600, 'goal': {}, 'loose': ['d5']}, **changes)

    def test_the_reset_shows_each_stage_and_its_buttons_post_what_they_say(self):
        look = '''const card = $('#turn-card');
                  const buttons = card.querySelectorAll('button').filter((b) => !b.disabled);
                  for (const b of buttons) { b.click(); await settle(); }
                  return [card.textContent, buttons.map((b) => b.textContent), posted];'''
        king = {'from': 'g1', 'to': 'e1', 'letter': 'K'}
        words, buttons, posted = self.page('play', look, reset=self.reset('setup'))
        self.assertIn('Black knight on spot 1', words)
        self.assertIn('The arm can put back 1 piece', words)
        self.assertIn('about 10 minutes', words)
        self.assertIn('26 are left to you at the end', words)
        self.assertEqual(buttons, ['Start the reset', 'No reset'])
        self.assertEqual([p[0] for p in posted], ['/api/reset/go', '/api/reset/call-off'])
        words, buttons, _ = self.page('play', look, reset=self.reset('setup', first=[king]))
        self.assertIn('White king from g1 to e1', words)
        self.assertEqual(buttons, ['No reset'], 'not before the king is moved')
        ask = {'from': 'e4', 'to': 'e2', 'letter': 'P', 'aside': False}
        words, buttons, posted = self.page('play', look, reset=self.reset('paused', ask=ask, note='It fell.'))
        self.assertIn('Where is the white pawn now?', words)
        self.assertEqual([p[1] for p in posted], [{'at': 'to'}, {'at': 'from'}, {'at': 'away'}])
        words, buttons, posted = self.page('play', look, reset=self.reset('done'))
        self.assertIn('take the white queen on d5 off the board', words)
        self.assertIn('b8: black knight', words)
        self.assertIn(['/api/reset/finish', {}], [p[:2] for p in posted])

    def test_the_page_says_which_arm_it_has_and_changes_it(self):
        look = '''const [strip, words, arms] = [$('#connection'), $('#connection-words'), ['fake', 'lab', 'real']];
                  const pressed = arms.map((m) => $(`#connect-${m}`).attrs['aria-pressed']);
                  const off = arms.map((m) => Boolean($(`#connect-${m}`).disabled));
                  %s
                  return [strip.dataset.mode, words.textContent, pressed, off, posted, document.title];'''
        for other in ('lab', 'real'):
            press = f"$('#connect-{other}').click(); await settle();"
            mode, words, pressed, off, posted, title = self.page('play', look % press)
            self.assertEqual((mode, pressed, off), ('fake', ['true', 'false', 'false'], [False] * 3))
            self.assertIn('Nothing real moves', words)
            self.assertTrue(title.startswith('Test · '), title)
            self.assertEqual(posted, [['/api/connect', {'mode': other, 'anyway': False}]])
        real = {'mode': 'real', 'arm': {'state': 'limp', 'port': '/dev/cu.usbmodem1', 'ports': ['/dev/cu.usbmodem1']}}
        mode, words, pressed, _, _, title = self.page('play', look % '', **real)
        self.assertEqual((mode, pressed), ('real', ['false', 'false', 'true']))
        self.assertIn('/dev/cu.usbmodem1: what you start here moves it', words)
        self.assertTrue(title.startswith('Real arm · '), title)
        job = {'name': 'reach', 'title': 'Working out the reach map', 'meta': {}, 'question': None, 'stopping': None,
               'stopped': False, 'started': 1.0, 'log': [], 'output': []}
        self.assertEqual(self.page('play', look % '', busy=True, job=job)[3], [False, True, True], 'not during a run')

    def test_in_the_lab_the_page_asks_for_no_setup_and_no_hand_at_the_arm(self):
        world = lab_world(self)
        self.app = server.LabApp(sf.Paths(ROOT, world), fake_world=world, seed=1)
        self.addCleanup(self.app.close)
        look = '''const others = ['nav [data-view="setup"]', '#btn-rest', '#chip-arm', '#chip-camera'];
                  return [$('#connection').dataset.mode, $('#connection-words').textContent,
                          others.map((sel) => $(sel).hidden), location.hash,
                          $('#turn-card').textContent, $('#settings').textContent];'''
        mode, words, hidden, view, turn, settings = self.page('setup', look)
        self.assertEqual((mode, hidden, view), ('lab', [True] * 4, '#play'))
        self.assertIn('the arm drawn in the 3D lab makes the moves. Nothing real moves', words)
        self.assertIn('Your move', turn)
        self.assertNotIn('on the real board', turn)
        self.assertIn('2 times as fast as the real arm', settings)
        for asks_for_a_hand in ('Ask before each phase', 'correct the arm', 'Look for the board', 'Plan only'):
            self.assertNotIn(asks_for_a_hand, settings)
        # A capture that was stopped: back where it was, so nothing to finish, only the same three ways on.
        for move, by in (('e2e4', 'you'), ('d7d5', 'arm'), ('a2a3', 'you')):
            self.app.game.push(move, by)
        self.app.pending = {'uci': 'd5e4', 'san': 'dxe4', 'how': 'chosen by you', 'at': 'now', 'tried': 'chess-x.yaml'}
        last = {'name': 'move', 'ok': False, 'stopped': True, 'problem': jobs.BACK, 'meta': {'move': 'd5e4'},
                'at': 'now', 'arm_move': {'move': 'd5e4', 'ok': False, 'words': jobs.BACK, 'trial': None, 'look': None}}
        look = '''const card = $('#turn-card');
                  return [card.textContent, card.querySelectorAll('button').map((b) => b.textContent)];'''
        words, ways = self.page('play', look, last=last)
        self.assertIn('dxe4', words)
        self.assertIn('back where they were', words)
        self.assertNotIn('off the board', words)
        self.assertEqual(ways, ['Try again', 'Make it without the arm', 'Choose another'])
        words, _ = self.page('play', look, last=dict(last, stopped=False, arm_move=dict(
            last['arm_move'], words='No safe way was found: the gripper would come -4 mm from the king on e1.')))
        self.assertIn('choose another, or make it without the arm', words)
        self.assertNotIn('by hand', words)
        # At the go: the way to the lab, where it can be given too.
        question = dict(id=1, kind='lab_go', text='Make the move?', buttons=[
            {'label': 'Make the move', 'answer': 'go', 'style': 'primary'},
            {'label': 'Not now', 'answer': 'no', 'style': 'quiet'}])
        job = {'name': 'move', 'title': 'The arm\'s move dxe4', 'meta': {'move': 'd5e4'}, 'question': question,
               'stopping': None, 'stopped': False, 'started': 1.0, 'log': [], 'output': []}
        look = '''const [buttons, links] = ['button', 'a'].map((tag) => $('#q-buttons').querySelectorAll(tag));
                  return [buttons.map((b) => b.textContent), links.map((a) => a.attrs.href)];'''
        self.assertEqual(self.page('play', look, busy=True, job=job), [['Make the move', 'Not now'], ['/lab']])
        late = dict(job, question=None, stopped=True, stopping='moving')
        look = "return [$('#not-stopped').hidden, $('#not-stopped').textContent];"
        hidden, words = self.page('play', look, busy=True, job=late)
        self.assertFalse(hidden)
        self.assertIn('Nothing real moves', words)
        self.assertNotIn('power', words)

    def test_the_run_card_and_the_header_say_the_same_in_the_same_colour(self):
        question = {'id': 1, 'kind': 'go', 'text': 'Switch torque on?', 'buttons': []}
        job = {'name': 'reach', 'title': 'Working out the reach map', 'meta': {}, 'question': None, 'stopping': None,
               'stopped': False, 'started': 1.0, 'log': [], 'output': []}
        ended = {'name': 'reach', 'title': job['title'], 'ok': False, 'stopped': False, 'problem': 'Out of reach.'}
        look = ('''const [head, card] = [$('#chip-run'), $('#run-state')];
                   return [head.dataset.tone, card.dataset.tone, card.textContent, $('.value', head).textContent,
                           $('#run-result').querySelectorAll('.problem').length];''')
        for changes, tone, words, problems in (
                ({'busy': True, 'job': job}, 'ok', 'running', 0),
                ({'busy': True, 'job': dict(job, question=question)}, 'warn', 'waiting for you', 0),
                ({'busy': True, 'job': dict(job, stopping='sent')}, 'warn', 'stopping…', 0),
                ({'busy': True, 'job': dict(job, stopping='still')}, 'bad', 'did not stop', 0),
                ({'busy': False, 'job': job, 'last': dict(ended, ok=True, problem=None)}, 'idle', 'done', 0),
                ({'busy': False, 'job': job, 'last': ended}, 'bad', 'did not finish', 1),
                ({'busy': False, 'job': job, 'last': dict(ended, stopped=True, problem='Stopped: you pressed Stop.')},
                 'idle', 'stopped', 0)):
            head, card, said, header, shown = self.page('setup', look, **changes)
            self.assertEqual((head, card, said, shown), (tone, tone, words, problems), words)
            self.assertEqual(header, job['title'] + ('' if words == 'running' else f': {words}'))

    def test_the_keyboard_reaches_every_setup_step_and_stays_on_the_one_chosen(self):
        steps, chosen, current, still = self.page('setup', '''
            const stops = tabStops($('#steps'));
            const steps = stops.map((b) => b.querySelector('strong').textContent);
            stops[2].focus();
            document.activeElement.click();                       // as Enter and Space do on a button
            const chosen = $('#step-detail').querySelector('h2').textContent;
            const current = tabStops($('#steps')).filter((b) => b.attrs['aria-current']).map((b) => b.textContent);
            renderSetup();                                        // drawn again, as when a run ends
            return [steps, chosen, current, document.activeElement.textContent];''')
        self.assertEqual(steps, [s['title'] for s in self.app.setup_state()['steps']])
        self.assertEqual(chosen, '3 · Reach map')
        self.assertEqual(len(current), 1)
        self.assertIn('Reach map', current[0])
        self.assertEqual(still, current[0], 'the next Tab goes on from there, not from the top of the page')

    def test_a_look_that_did_not_find_the_board_shows_its_own_picture_not_the_last_move_s(self):
        # 2026-12-24: e6 made, then d5 stopped at its look, and the page showed e6's picture as d5's.
        trials, out = self.app.paths.trials, self.app.paths.out
        trials.mkdir(parents=True, exist_ok=True)
        for name in ('look-move-1/seen.png', 'look-move-2/not-found.png'):
            (out / name).parent.mkdir(parents=True, exist_ok=True)
            (out / name).write_bytes(b'png')
        plain = self.app.paths.plain
        reach_record(self.app.paths, board_record(self.app.paths.data, '2026-12-21_150000', latest=True), [])

        def ends(move, stamp, **record):
            fen = self.app.game.position.fen()
            (trials / f'chess-2026-12-24_{stamp}.yaml').write_text(yaml.safe_dump(dict(record, move=move), width=70))
            self.app.last = {'name': 'move', 'title': move, 'ok': record['outcome'] == 'done', 'stopped': False}
            job = mock.Mock(output=lambda: [], returncode=0, stopped=False, title=move)
            self.app._arm_move_ended(job, move, fen, 0)
        self.app.arm_go = lambda: None          # the arm's runs are written here, not made
        self.app.human_move('e2e4')
        self.app.set_arm_move('e7e6')
        ends('e7e6', '234147', outcome='done', cycle_s=90.1,
             board_seen={'how': '20 corners', 'moved_mm': 11.6, 'picture': plain(out / 'look-move-1/seen.png')})
        self.app.human_move('d2d4')
        self.app.set_arm_move('d7d5')
        self.app.last = None
        ends('d7d5', '234433',
             outcome='stopped: the board was not found from the look: the corners seen do not fit one board: 1.2 mm '
                     f'apart over 21 corners (the picture: {plain(out / "look-move-2/not-found.png")})')
        self.assertEqual([m['san'] for m in self.app.game.moves], ['e4', 'e6', 'd4'], 'the move made is kept')
        card, arm, pictures = self.page('play', '''
            return [$('#turn-card').textContent, $('#arm-card').textContent,
                    $('#arm-card').querySelectorAll('img').map((i) => i.attrs.src)];''')
        self.assertEqual(len(pictures), 1)
        self.assertIn('look-move-2/not-found.png', pictures[0])
        self.assertIn('could not find the board', arm)
        self.assertNotIn('put it back on', card)

    def test_where_a_question_s_buttons_come_the_page_says_what_it_waits_for(self):
        question = {'id': 3, 'kind': 'step', 'text': 'Down to it',
                    'buttons': [{'label': 'Go on', 'answer': '', 'style': 'primary'}]}
        job = {'name': 'move', 'title': 'The arm\'s move d5', 'meta': {'move': 'd7d5'}, 'question': question,
               'stopping': None, 'stopped': False, 'started': 1.0, 'log': [], 'output': []}
        box = '''const box = $('#question');
                 const seen = () => [box.hidden, box.textContent, box.querySelectorAll('button')
                   .filter((b) => b.className === 'primary' && b.textContent === 'Go on').length,
                   $('.value', $('#chip-run')).textContent];
                 const rest = $('#btn-rest');'''
        press = box + '''const before = seen();
                 let took; const real = globalThis.fetch;
                 globalThis.fetch = (path, how) => (path === '/api/answer' ? new Promise((r) => { took = r; }) : real(path, how));
                 $('#q-buttons').querySelector('button').click();
                 await refresh();                                // the app, slow, still shows the question
                 const sent = seen();
                 took({ ok: false, statusText: 'no', json: async () => ({ error: 'the app did not take it' }) });
                 await settle();
                 return [before, sent, seen()];'''
        before, sent, back = self.page('play', press, busy=True, job=job)
        self.assertEqual((before[0], before[2]), (False, 1))
        self.assertIn('waiting for you', before[3])
        self.assertEqual((sent[0], sent[2]), (False, 0))
        self.assertIn('Sending your answer: Go on', sent[1])
        self.assertNotIn('waiting for you', sent[3])
        self.assertEqual(back, before, 'an answer not taken: the buttons come back')
        quiet = dict(job, question=None)
        for run, words in ((dict(quiet, name='rest'), 'Reaching the arm'),
                           (dict(quiet, name='rest', output=['>>> Type go to switch torque on: go']), 'goes up off the board'),
                           (dict(quiet, stopped=True, stopping='sent'), 'Stopping'),
                           (quiet, None),
                           (dict(quiet, name='rest', output=['>>> then release torque; ']), None)):
            hidden, said, rest = self.page('play', box + "return [box.hidden, box.textContent, 'disabled' in rest.attrs || !!rest.disabled];",
                                           busy=True, job=run)
            self.assertEqual(hidden, words is None, run)
            if words:
                self.assertIn(words, said)
            self.assertEqual(rest, run['name'] == 'rest')

    #: An app that has not answered yet, reached as a browser does: six requests at once to one address, and the
    #: others wait for one of those to end or be called off. `reached`: what got to the app, by address.
    SLOW = '''
        const reached = [], calledOff = [], under = {}, line = {};
        const next = (host) => { while (under[host] < 6 && line[host].length) line[host].shift()(); };
        globalThis.fetch = (path, how = {}) => new Promise((ok, no) => {
          const url = new URL(path, 'http://127.0.0.1:8754'), host = url.hostname;
          under[host] ??= 0; line[host] ??= [];
          let there = false;
          const ends = () => { if (there) under[host] -= 1; there = false; next(host); };
          const go = () => {
            there = true; under[host] += 1;
            reached.push({ host, path: url.pathname, body: how.body || '', headers: Object.keys(how.headers || {}),
              answers: (data) => { ends(); ok({ ok: true, json: async () => data }); },
              begins: () => ok({ ok: true, json: () => new Promise((_, cut) => {         // its body never ends
                how.signal.addEventListener('abort', () => cut(how.signal.reason)); }) }),
              refuses: (error) => { ends(); ok({ ok: false, json: async () => ({ error }) }); },
              breaks: () => { ends(); no(new TypeError('Failed to fetch')); } });
          };
          line[host].push(go);
          if (how.signal) how.signal.addEventListener('abort', () => {
            line[host] = line[host].filter((g) => g !== go);
            calledOff.push(url.pathname); ends(); no(how.signal.reason); });
          next(host);
        });
        const got = (path) => reached.filter((r) => r.path === path);'''

    def running(self, **more):
        """A move under way, as the state has it: the arm moving, no question."""
        return {'busy': True, 'job': dict({'name': 'move', 'title': 'The arm\'s move d5', 'meta': {'move': 'd7d5'},
                                           'question': None, 'stopping': None, 'stopped': False, 'started': 1.0,
                                           'log': [], 'output': []}, **more)}

    def test_a_stop_leaves_at_once_however_slowly_the_app_answers(self):
        # 2026-12-31, a busy Mac: the page asked for the state every 0.7 s whether or not the last answer had come,
        # six of those took every way to the app, and a Stop waited behind them until it was called off.
        for view in ('play', 'setup'):
            asked, stops = self.page(view, self.SLOW + '''
                await pass(30000);                             // half a minute without an answer
                const asked = [got('/api/state').length, calledOff.length];
                $('#btn-stop').click(); await settle();
                return [asked, got('/api/stop').length];''', **self.running())
            self.assertGreater(stops, 0, f'{view}: Stop never left the browser')
            self.assertEqual(asked, [1, 0], 'how things stand is asked once, and its answer waited for')

    def test_after_a_button_the_page_asks_afresh_and_drops_the_answer_from_before(self):
        off, asked, shown = self.page('play', self.SLOW + '''
            await pass(700);
            act('/api/game/undo', {}); await settle();
            got('/api/game/undo')[0].answers({}); await settle();
            const [before, after] = got('/api/state');
            after.answers({ ...ui.state, busy: false }); await settle();
            before.answers(ui.state); await settle();
            return [calledOff, got('/api/state').length, ui.state.busy];''', **self.running())
        self.assertEqual((off, asked, shown), (['/api/state'], 2, False))

    def test_an_answer_called_off_half_way_is_not_taken_for_an_empty_one(self):
        # An empty state would look like the other arm's, and the page would load itself again.
        self.assertEqual(self.page('play', self.SLOW + '''
            await pass(700);
            got('/api/state')[0].begins(); await settle();
            act('/api/game/undo', {}); await settle();
            got('/api/game/undo')[0].answers({}); await settle();
            return [calledOff, ui.state.mode, ui.closed, ui.error];''', **self.running()), [['/api/state'], 'fake', False, None])

    def test_a_stop_goes_round_whatever_else_takes_the_ways_to_the_app(self):
        # The lab loading in another tab takes them too, a hundred files of it: the browser counts them all together.
        stops, pressed = self.page('play', self.SLOW + '''
            under['127.0.0.1'] = 6; line['127.0.0.1'] = [];
            $('#btn-stop').click(); await settle();
            const stops = got('/api/stop');
            under['127.0.0.1'] = 0; next('127.0.0.1');         // and the lab is there
            return [stops, got('/api/stop').map((r) => JSON.parse(r.body).press)];''', **self.running())
        self.assertEqual([s['host'] for s in stops], ['localhost'], 'the app\'s other name: another address to a browser')
        self.assertEqual(stops[0]['headers'], [], 'as it is: anything more, and the browser asks for leave first')
        self.assertEqual(len(pressed), 2)
        self.assertEqual(len(set(pressed)), 1, 'both say they are one press')

    def test_a_stop_is_never_called_off_and_the_page_says_when_it_is_late(self):
        late, off, after = self.page('play', self.SLOW + '''
            const seen = () => !$('#not-stopped').hidden && $('#ns-what').textContent;
            $('#btn-stop').click(); await settle();
            const at = [seen()];
            await pass(2900); at.push(seen());
            await pass(200); at.push(seen());
            const off = calledOff.filter((p) => p === '/api/stop').length;
            got('/api/stop')[0].answers({ stopped: true }); await settle();
            at.push(seen());
            $('#btn-stop').click(); await settle();                 // and one that is answered in time
            got('/api/stop')[2].answers({ stopped: true });
            await pass(5000);
            return [at, off, seen()];''', **self.running())
        self.assertEqual(late[:2], [False, False])
        self.assertIn('switch its power off now', late[2])
        self.assertEqual(off, 0, 'it still has to arrive')
        self.assertFalse(late[3], 'and then it has')
        self.assertFalse(after)

    def test_the_page_says_when_what_it_shows_is_old_and_stop_can_be_pressed_then(self):
        look = self.SLOW + '''
            const seen = () => [$('.value', $('#chip-run')).textContent, $('#chip-run').dataset.tone,
              Boolean($('#btn-stop').disabled)];
            const at = [seen()];
            await pass(2500); at.push(seen());
            await pass(10000); at.push(seen());
            reached[reached.length - 1].answers(ui.state); await settle(); at.push(seen());
            return at;'''
        fresh, soon, old, again = self.page('play', look)      # nothing runs, as far as this page knows
        self.assertEqual((soon, fresh[2]), (fresh, True))
        self.assertRegex(old[0], r'no answer for 1\d s')
        self.assertEqual(old[1:], ['bad', False], 'a run may have started meanwhile')
        self.assertEqual(again, fresh)

    def test_an_app_that_is_closed_is_said_at_once_and_stop_can_be_pressed(self):
        # The app gone, its run may not be: a Stop that cannot arrive says to cut the arm's power.
        closed = '''globalThis.fetch = async () => { throw new TypeError('Failed to fetch'); };
                    await pass(700);
                    const seen = [$('.value', $('#chip-run')).textContent, Boolean($('#btn-stop').disabled)];
                    $('#btn-stop').click(); await settle();
                    return [...seen, $('#not-stopped').hidden, $('#ns-what').textContent];'''
        words, disabled, hidden, what = self.page('play', closed)
        self.assertEqual((words, disabled, hidden), ('the app is not answering', False, False))
        self.assertIn('switch its power off now', what)

    def test_rest_during_a_run_is_sent_twice_too_and_both_times_as_rest(self):
        # As a Stop, its second copy would call off the question that Rest waits for, if Rest is pressed again.
        sent, shown = self.page('play', self.SLOW + '''
            $('#btn-rest').click(); await settle();
            const sent = reached.filter((r) => r.path !== '/api/state').map((r) => [r.host, r.path, JSON.parse(r.body)]);
            got('/api/rest').find((r) => r.host === 'localhost').answers({ stopped: true });
            await pass(5000);
            return [sent, !$('#not-stopped').hidden];''', **self.running())
        self.assertEqual(sorted(s[:2] for s in sent), [['127.0.0.1', '/api/rest'], ['localhost', '/api/rest']])
        self.assertEqual(sent[0][2]['press'], sent[1][2]['press'], 'one press')
        self.assertEqual([s[2].get('arm') for s in sent if s[0] == 'localhost'], ['fake'], 'which arm the page shows')
        self.assertFalse(shown, 'it reached the app')

    def test_a_rest_the_app_refused_is_said_whichever_of_the_two_it_refused(self):
        # The other copy is then answered as if all were well: it only says that the press had come.
        for refused, taken in (('127.0.0.1', 'localhost'), ('localhost', '127.0.0.1')):
            with self.subTest(refused=refused):
                said, shown = self.page('play', self.SLOW + f'''
                    $('#btn-rest').click(); await settle();
                    const by = (host) => got('/api/rest').find((r) => r.host === host);
                    by('{refused}').refuses('nothing was started'); by('{taken}').answers({{ stopped: true }});
                    await settle();
                    return [ui.error, !$('#not-stopped').hidden];''', **self.running())
                self.assertEqual((said, shown), ('nothing was started', False))

    def test_one_way_to_the_app_that_fails_says_nothing_if_the_other_got_through(self):
        for path, button in (('/api/stop', '#btn-stop'), ('/api/rest', '#btn-rest')):
            with self.subTest(path=path):
                said, shown, both = self.page('play', self.SLOW + f'''
                    $('{button}').click(); await settle();
                    const by = (host) => got('{path}').find((r) => r.host === host);
                    by('localhost').breaks(); by('127.0.0.1').answers({{ stopped: true }}); await settle();
                    const one = [ui.error, !$('#not-stopped').hidden];
                    reached.length = 0; $('{button}').click(); await settle();
                    by('localhost').breaks(); by('127.0.0.1').breaks(); await settle();
                    return [...one, !$('#not-stopped').hidden];''', **self.running())
                self.assertEqual((said, shown), (None, False))
                self.assertTrue(both, 'neither got through')

    def test_the_setup_is_asked_for_once_at_a_time_too(self):
        asked = self.page('setup', self.SLOW + '''
            for (let i = 0; i < 40; i++) {                     // half a minute: the state comes, the setup does not
              await pass(700);
              for (const r of got('/api/state')) if (!r.done) { r.done = true; r.answers(ui.state); }
              await settle();
            }
            return [got('/api/state').length > 30, got('/api/setup').length];''', **self.running())
        self.assertEqual(asked, [True, 1])

    def test_before_the_go_a_planned_move_can_be_seen_in_the_lab(self):
        question = {'id': 1, 'kind': 'go', 'text': 'Switch torque on?',
                    'buttons': [{'label': 'Switch torque on', 'answer': 'go', 'style': 'primary'}]}
        job = {'name': 'move', 'title': 'The arm\'s move d5', 'meta': {'move': 'd7d5'}, 'question': question,
               'stopping': None, 'stopped': False, 'started': 1.0, 'log': [], 'output': []}
        look = '''const links = $('#q-buttons').querySelectorAll('a');
                  return [links.map((a) => [a.attrs.href, a.attrs.target]), $('#q-buttons').querySelectorAll('button').length];'''
        spot = dict(question, kind='confirm', text='A piece will be put down off the board: is that spot clear?')
        for asked in (question, spot):
            self.assertEqual(self.page('play', look, busy=True, job=dict(job, question=asked)), [[['/lab', 'chess-lab']], 1])
        for other in (dict(job, name='first_look'), dict(job, question=dict(question, kind='step'))):
            self.assertEqual(self.page('play', look, busy=True, job=other), [[], 1], 'nothing planned to show')

    def test_auto_is_a_switch_on_the_play_page_and_said_on_every_view_while_it_is_on(self):
        look = """const words = () => [$('#auto').checked, $('#auto-words').textContent, $('#chip-auto').hidden];
                  const was = words();
                  $('#auto').checked = !$('#auto').checked;
                  $('#auto').on.change({ target: $('#auto') });
                  await settle();
                  return [was, posted, $('#auto').checked, $('#settings').textContent];"""
        (on, words, unsaid), posted, _, settings = self.page('play', look)
        self.assertEqual((on, unsaid, posted), (False, True, [['/api/auto', {'on': True}]]))
        self.assertIn('asks before it moves, and at each step', words)
        self.assertNotIn('Auto is on', settings)
        for mode, tells in (('real', 'take your hand away, then click'), ('lab', 'without waiting for your go')):
            (on, words, unsaid), posted, still, settings = self.page('play', look, mode=mode, auto=True)
            self.assertEqual((on, unsaid, posted), (True, False, [['/api/auto', {'on': False}]]))
            self.assertIn(tells, words)
            self.assertIn('Stop', words, 'what ends it')
            self.assertTrue(still, 'as the app says it is, not as it was clicked')
            self.assertEqual('Auto is on' in settings, mode == 'real')
        self.assertFalse(self.page('setup', "return $('#chip-auto').hidden;", auto=True))
        # Without a page open Auto gives no go: the page says that it is one.
        asks = self.page('play', """const real = globalThis.fetch, asked = {};
                  globalThis.fetch = (path, how) => { asked[path] = how.headers; return real(path, how); };
                  await refresh();
                  return asked['/api/state'];""")
        self.assertEqual(asks, {'X-Chess-App': '1'})

    def test_before_autos_go_the_page_counts_down_with_stop_as_the_only_button(self):
        question = {'id': 1, 'kind': 'go', 'text': 'Switch torque on?', 'auto_s': 2.3,
                    'buttons': [{'label': 'Switch torque on', 'answer': 'go', 'style': 'primary'}]}
        look = """const seen = () => [$('#q-text').textContent, $('#q-buttons').querySelectorAll('button').map((b) => b.textContent),
                    $('.value', $('#chip-run')).textContent, $('#turn-card').textContent, $('#q-run').textContent,
                    $('#q-tag').textContent];
                  const first = seen();
                  gives.go(0.4); await refresh();
                  const then = seen();
                  $('#q-buttons').querySelector('button').click(); await settle();
                  const sent = posted.map(([path]) => path);
                  gives.go(null); await refresh();                      // Auto off: the question is yours again
                  return [first, then, sent, seen()];"""
        gives = "const gives = { go: (left) => { ui.next = structuredClone(ui.state); ui.next.auto = left !== null; " \
                "if (left === null) delete ui.next.job.question.auto_s; else ui.next.job.question.auto_s = left; } };" \
                "const real = globalThis.fetch; globalThis.fetch = async (path, how) => (path === '/api/state' && ui.next" \
                " ? { ok: true, json: async () => ui.next } : real(path, how));"
        first, then, sent, yours = self.page('play', gives + look, mode='real', auto=True, **self.running(question=question))
        self.assertEqual([first[0], then[0]], [f'Hands off the board: the arm moves in {n} s' for n in (3, 1)])
        self.assertEqual(first[1], ['Stop'])
        self.assertTrue(first[2].endswith(': about to move'), first[2])
        self.assertNotIn('waiting for you', first[3])
        self.assertEqual(sorted(sent), ['/api/stop', 'http://localhost:8754/api/stop'], 'as the header\'s Stop does')
        self.assertEqual(yours[:2], ['Switch torque on?', ['Switch torque on']])
        self.assertTrue(yours[2].endswith(': waiting for you'), yours[2])
        self.assertIn('It is waiting for you', yours[3])
        self.assertNotIn('Auto', yours[4])
        self.assertEqual([first[5], yours[5]], ['About to move', 'The arm asks'])
        # One that Auto leaves to you says so.
        left = self.page('play', "return $('#q-run').textContent;", auto=True,
                         **self.running(question={k: v for k, v in question.items() if k != 'auto_s'}))
        self.assertIn('Auto leaves this one to you', left)

    def test_an_arm_left_holding_is_offered_to_be_let_down(self):
        look = '''const card = $('#turn-card');
                  const b = card.querySelectorAll('button').find((n) => n.textContent === 'Let the arm down');
                  if (b) { b.click(); await settle(); }
                  return posted;'''
        self.assertEqual(self.page('play', look, arm={'state': 'holding'}), [['/api/rest', {}]])
        self.assertEqual(self.page('play', look, arm={'state': 'limp'}), [])

    def test_an_arm_left_holding_goes_on_from_there_unless_it_has_to_be_let_down_first(self):
        look = '''const card = $('#turn-card');
                  const b = card.querySelectorAll('button').find((n) => n.textContent === 'Let the arm down');
                  return [card.textContent, b.className];'''
        goes_on, first = ('It can start its next move from there', 'quiet'), ('before it moves again', 'primary')

        def says(wanted, last):
            said, button = self.page('play', look, arm={'state': 'holding'}, last=last)
            self.assertIn(wanted[0], said)
            self.assertNotIn((first if wanted is goes_on else goes_on)[0], said)
            self.assertEqual(button, wanted[1])
        says(first, None)                           # no board measured yet: that needs the arm limp
        reach_record(self.app.paths, board_record(self.app.paths.data, '2026-12-21_150000', latest=True))
        stopped = {'name': 'move', 'title': 'd5', 'ok': False, 'stopped': True, 'problem': 'Stopped: you pressed Stop.'}
        says(goes_on, None)
        says(goes_on, stopped)
        for why in ('straight up, off the board: the gripper comes 2 mm from the king on e8', 'servo error flags 0x20'):
            says(first, dict(stopped, problem=sf.plain(why)))
            says(first, dict(stopped, problem=None, arm_move={'move': 'd7d5', 'ok': False, 'words': sf.plain(why)}))

    def test_a_pieces_middle_is_clicked_in_the_picture_put_right_and_saved(self):
        self.app.game.push('e2e4', 'you')
        self.app.game.push('d7d5', 'arm')
        question = {'id': 4, 'kind': 'click', 'text': 'Click the middle of the pawn on d5.', 'wide': 90,
                    'buttons': [{'label': 'Skip', 'answer': '', 'style': 'quiet'}], 'picture': '/files/x/click.png'}
        job = {'name': 'look', 'title': 'Measuring the landing on d5', 'meta': {'square': 'd5'}, 'question': question,
               'stopping': None, 'stopped': False, 'started': 1.0, 'log': [], 'output': []}
        look = '''const on = $('#q-pad').querySelector('.click-on'), ring = on.querySelector('.ring');
                  const img = on.querySelector('img'), save = $('#q-buttons').querySelectorAll('button')[0];
                  Object.assign(img, { naturalWidth: 600, naturalHeight: 600,           // shown at half its size
                    getBoundingClientRect: () => ({ left: 100, top: 50, width: 300, height: 300 }) });
                  const before = [img.attrs.src, ring.hidden, save.disabled, $('#arm-card').textContent];
                  const key = (k) => on.on.keydown({ key: k, preventDefault() {} });
                  key('ArrowUp');                                                       // nothing clicked yet
                  on.on.click({ clientX: 130, clientY: 60 });
                  on.on.click({ clientX: 250.25, clientY: 199.75 });                    // another click moves it
                  key('ArrowLeft'); key('ArrowLeft'); key('ArrowDown'); key('Tab');
                  renderQuestion(ui.state);                                             // as every poll does
                  const same = $('#q-pad').querySelector('.click-on') === on;
                  const put = [ring.hidden, save.disabled, { ...ring.style }];
                  on.on.click({ clientX: 400, clientY: 50 });                           // the picture's corner
                  const edge = { ...ring.style };
                  on.on.click({ clientX: 250.25, clientY: 199.75 });
                  save.click();
                  await settle();
                  return [before, same, put, edge, posted, $('#q-buttons').querySelectorAll('button').length];'''
        before, same, put, edge, posted, left = self.page('play', look, busy=True, job=job)
        self.assertEqual(before[:3], ['/files/x/click.png', True, True], 'nothing to save before a click')
        self.assertIn('The arm goes over d5 by itself', before[3])
        self.assertTrue(same, 'the ring stays while the page is drawn again')
        self.assertEqual(put[:2], [False, False])
        for name, percent in (('left', (300.0 - 2 + 0.5) / 6), ('top', (299.0 + 1 + 0.5) / 6), ('width', 15)):
            self.assertAlmostEqual(float(put[2][name].rstrip('%')), percent, places=3)
        self.assertAlmostEqual(float(edge['left'].rstrip('%')), 599.5 / 6, places=3)
        self.assertEqual(posted, [['/api/answer', {'text': '300.0 299.0', 'id': 4}]])
        self.assertEqual(left, 0, 'sent once')

    # -- the pictures the moves took, clicked when you like
    #: The card with its picture as a browser has it, 600 px shown at half their size, and what stands on it.
    CARD = '''const card = $('#landing-card'), on = () => card.querySelector('.click-on');
              const shown = () => { const img = on().querySelector('img');
                Object.assign(img, { naturalWidth: 600, naturalHeight: 600,
                  getBoundingClientRect: () => ({ left: 0, top: 0, width: 300, height: 300 }) });
                if (img.on.load) img.on.load(); return img.attrs.src; };
              const buttons = () => card.querySelectorAll('button').map((b) => [b.textContent, b.disabled]);
              const press = async (words) => { card.querySelectorAll('button').find((b) => b.textContent === words).click(); await settle(); };
              const poll = async (landings) => { gives['/api/state'].landings = landings; await refresh(); };
              '''
    LANDED = {'square': 'd5', 'off_centre_mm': 8.3, 'offset_mm': {'files': 2.7, 'ranks': -7.8}}

    def asks(self, **given):
        """The page's own ask for a click, as server.App.landing gives it."""
        return self.app.landing(landing_picture(self.app, **given))

    def test_where_a_piece_landed_is_clicked_while_the_game_goes_on(self):
        first, second = self.asks(), self.asks(square='e5', stamp='2026-12-31_200002')
        job = {'name': 'move', 'title': 'The arm\'s move d5', 'meta': {'move': 'd7d5'}, 'question': None, 'stopping': None,
               'stopped': False, 'started': 1.0, 'log': [], 'output': []}
        look = self.CARD + '''
            const [d5] = ui.state.landings, e5 = JSON.parse(%s), out = [card.hidden, shown(), buttons(), card.textContent];
            const first = on();
            await poll([e5, d5]);                                           // another piece put down meanwhile
            out.push(on() === first);
            first.on.click({ clientX: 150.25, clientY: 100.25 });
            out.push(first.querySelectorAll('.ring').map((r) => [r.className, r.hidden, r.style.left, r.style.top, r.style.width]));
            await poll([e5, d5]);
            out.push(on() === first, buttons(), card.textContent.includes('1 more picture waits'));
            gives['/api/state'].landings = [e5];
            await press('Save: this is its middle');
            out.push(posted, shown(), card.textContent);
            await poll([]);
            out.push(card.hidden, buttons());
            return out;''' % json.dumps(json.dumps(second, default=str))
        hidden, src, buttons, text, stays, rings, kept, after, waits, posted, then, said, empty, last = self.page(
            'play', look, {'/api/landing': {'landed': self.LANDED}}, busy=True, job=job, landings=[first])
        self.assertEqual((hidden, src), (False, first['url']))
        self.assertEqual(buttons, [['Save: this is its middle', True], ['Skip', False]], 'nothing to save before a click')
        self.assertIn('The pawn on d5: click the middle of its round head.', text)
        (head, _, x, y, wide), (foot, _, u, v, across) = rings
        self.assertEqual((head, foot), ('ring', 'ring foot'))
        self.assertAlmostEqual(float(x.rstrip('%')), 100 * 300.5 / 600, places=3)
        self.assertAlmostEqual(float(y.rstrip('%')), 100 * 200.5 / 600, places=3)
        # The head, 20 mm up, is seen larger than it is, and further out than the foot under it.
        self.assertAlmostEqual(float(wide.rstrip('%')), 100 * first['rings'][0]['across_px'] / 600, places=3)
        self.assertGreater(float(across.rstrip('%')), float(wide.rstrip('%')))
        self.assertGreater(float(v.rstrip('%')), float(y.rstrip('%')))
        self.assertTrue(stays, 'the picture shown stays until it is answered: the next would come under your finger')
        self.assertTrue(kept, 'and its rings with it')
        self.assertEqual((after[0], waits), (['Save: this is its middle', False], True))
        path, sent = posted[-1]
        self.assertEqual((path, sent['picture']), ('/api/landing', first['picture']))
        self.assertEqual(sent['click'], [300.0, 200.0])
        self.assertEqual(then, second['url'], 'then the next one')
        self.assertIn('The pawn on d5: 8.3 mm from the middle (+2.7 toward h, -7.8 toward 8).', said)
        self.assertEqual((empty, last), (False, [['Click it again', False]]))

    def test_an_offered_middle_takes_one_press_and_a_click_on_another_square_is_asked_about_in_the_page(self):
        offered = self.asks(offer_mm=(2.0, -1.0))
        look = self.CARD + '''shown(); const out = [buttons(), card.textContent];
            await press('Yes, that is its middle'); out.push(posted); return out;'''
        buttons, text, posted = self.page('play', look, {'/api/landing': {'landed': self.LANDED}}, landings=[offered])
        self.assertEqual(buttons[0], ['Yes, that is its middle', False])
        self.assertIn('The ring is where its head was found.', text)
        self.assertEqual(posted, [['/api/landing', {'picture': offered['picture'], 'click': offered['offer']['at_px']}]])
        # No window over the page: the arm may be moving, and Stop has to stay in reach.
        look = self.CARD + '''shown(); window.confirm = () => wrong('a window over the page');
            const ring = card.querySelectorAll('span').find((n) => n.textContent.includes('was found'));
            const before = ring.textContent;
            on().on.click({ clientX: 150, clientY: 2 });
            const out = [buttons()[0], before, ring.textContent];
            await press('Save: this is its middle');
            out.push(card.querySelector('.warn-line').textContent, buttons()[0]);
            await press('Yes, that is the pawn');
            on().on.click({ clientX: 150, clientY: 150 });
            out.push(posted.map(([, sent]) => Boolean(sent.anyway)), card.querySelector('.warn-line').hidden, buttons()[0]);
            await press('Skip');
            out.push(posted[posted.length - 1][1], card.hidden);
            return out;'''
        there = dict(self.LANDED, on='d6', off_centre_mm=25.4)
        mine, before, after, asked, button, anyway, gone, again, skip, hidden = self.page(
            'play', look, {'/api/landing': {'landed': there}}, landings=[offered])
        self.assertEqual(mine, ['Save: this is its middle', False], 'your click, not what was offered')
        self.assertIn('where you clicked', after, 'the ring is not where the finder had it any more')
        self.assertLess(abs(len(before) - len(after)), 5, 'the buttons under it stay where they are')
        self.assertEqual(asked, 'That is on d6, 25 mm from the middle of d5. Is it the pawn the arm put down? If not, '
                                'click that one.')
        self.assertEqual((button[0], anyway), ('Yes, that is the pawn', [False, True]))
        self.assertEqual((gone, again[0]), (True, 'Save: this is its middle'))
        self.assertEqual(skip, {'picture': offered['picture'], 'skip': True})
        self.assertFalse(hidden, 'the app did not take the skip here: it still waits')

    def test_of_a_knight_the_foot_is_clicked(self):
        knight = self.asks(piece='knight', square='f6', move='g8f6')
        text, rings = self.page('play', self.CARD + 'return [card.textContent, card.querySelectorAll(".ring").length];',
                                landings=[knight])
        self.assertIn('The knight on f6: click the middle of its round foot. Not its head, which leans over one side.', text)
        self.assertEqual(rings, 1)

    def test_a_picture_not_clicked_yet_is_clicked_from_its_record(self):
        ld = self.asks()
        (self.app.paths.trials / 'chess-2026-12-31_200001.yaml').write_text(yaml.safe_dump({
            'move': 'd7d5', 'outcome': 'done', 'steps': [{'piece': 'pawn', 'from': 'd7', 'to': 'd5', 'placed': True,
                                                          'landing': {'picture': ld['picture']}}]}))
        look = '''const body = $('#records-body');
            const button = (words) => body.querySelectorAll('button').find((b) => b.textContent === words);
            const out = [body.querySelectorAll('tr')[0].textContent];
            button('Details').click(); button('Click it in the picture').click(); await settle();
            out.push(body.querySelector('.to-click').textContent);
            const on = body.querySelector('.click-on');
            Object.assign(on.querySelector('img'), { naturalWidth: 600, naturalHeight: 600,
              getBoundingClientRect: () => ({ left: 0, top: 0, width: 600, height: 600 }) });
            on.on.click({ clientX: 300.5, clientY: 300.5 });
            button('Save: this is its middle').click(); await settle();
            out.push(posted, body.querySelectorAll('tr')[1].hidden);                 // drawn again, still open
            return out;'''
        from urllib.parse import quote  # noqa: PLC0415
        row, asked, posted, hidden = self.page('records', look, {
            '/api/records': records.listing(self.app.paths), '/api/landing': {'landed': self.LANDED},
            f'/api/landing?picture={quote(ld["picture"], safe="")}': ld})
        self.assertIn('not clicked yet', row)
        self.assertIn('click the middle of its round head', asked)
        self.assertEqual(posted, [['/api/landing', {'picture': ld['picture'], 'click': [300, 300]}]])
        self.assertFalse(hidden)

    def test_a_landing_is_offered_while_the_piece_stands_there_and_says_why_it_was_not_measured(self):
        look = '''return [$('#arm-card').textContent, tabStops($('#arm-card')).map((b) => b.textContent)];'''
        done = {'done': True, 'landed': [], 'steps': [], 'look': None, 'cycle_s': 70, 'path': 'datasets/trials/x.yaml'}
        self.app.game.push('e2e4', 'you')
        self.app.game.push('d7d5', 'arm')
        missed = {'name': 'look', 'title': '', 'ok': False, 'stopped': False, 'meta': {'square': 'd5'},
                  'problem': 'the piece on d5 was not measured: the board was not found'}
        for reply, offered in ((None, True), ('h2h3', True), ('e4d5', False)):
            if reply == 'e4d5':
                self.app.game.undo()
            if reply:
                self.app.game.push(reply, 'you')
            state = self.app.game_state()
            state['arm_last'] = dict(state['arm_last'], trial=done)
            card, buttons = self.page('play', look, game=state, last=missed)
            self.assertEqual('Measure the landing on d5' in buttons, offered, reply)
            self.assertEqual(missed['problem'] in card, offered, reply)

    def test_the_play_page_asks_for_what_is_missing_and_never_says_0_squares(self):
        look = '''const card = $('#turn-card'), arm = $('#arm-card').textContent;
                  const open = $('#board-wrap').querySelectorAll('.clickable').length;
                  const button = tabStops(card)[0];
                  const said = [card.textContent, button ? button.textContent : null, arm, open];
                  if (button) button.click();
                  await settle();
                  return [...said, posted, location.hash, ui.step];'''
        card, button, arm, clickable, _, at, step = self.page('play', look)
        self.assertIn('has not been measured', card)
        self.assertEqual((button, at, step), ('Measure the board', '#setup', 'board'))
        self.assertIn('not worked out yet', arm)
        self.assertEqual(clickable, 0, 'your move waits')
        board = board_record(self.app.paths.data, '2026-12-21_150000', latest=True)
        card, button, arm, clickable, posted, at, _ = self.page('play', look)
        self.assertIn('no reach map yet', card)
        self.assertEqual((button, posted, at), ('Work out the reach map', [['/api/run', {'kind': 'reach'}]], '#play'))
        self.assertIn('not worked out yet', arm)
        self.assertEqual(clickable, 0)
        for refused, words in ((['a1', 'h1'], '2 squares are out of its reach (hatched).'),
                               (['a1'], '1 square is out of its reach (hatched).'),
                               ([], 'Every square is in its reach.')):
            reach_record(self.app.paths, board, refused)
            card, _, arm, clickable, *_ = self.page('play', look)
            self.assertIn('Your move', card)
            self.assertIn(words, arm)
            self.assertEqual(clickable, 64)

    def test_a_capture_stopped_part_way_shows_what_is_done_and_what_comes_next(self):
        reach_record(self.app.paths, board_record(self.app.paths.data, '2026-12-21_150000', latest=True))
        for move in ('e2e4', 'e7e5', 'f2f4'):
            self.app.game.push(move, 'you')
        self.app.pending = {'uci': 'e5f4', 'san': 'exf4', 'how': 'at random', 'at': '2026-12-23T22:00:02',
                            'done': ['f4'],
                            'stopped_at': {'from': 'e5', 'stage': 'gripping the pawn on e5', 'tries': 4}}
        self.app.last = {'name': 'move', 'ok': False, 'arm_move': {
            'move': 'e5f4', 'ok': False, 'words': 'The arm went down 4 times at the pawn on e5.'}}
        rows, buttons, card, off, posted = self.page('play', '''const card = $('#turn-card');
            const rows = card.querySelectorAll('li').map((li) => li.textContent);
            const buttons = card.querySelectorAll('button');
            const words = buttons.map((b) => b.textContent);
            const off = buttons.filter((b) => 'disabled' in b.attrs).map((b) => b.textContent);
            buttons.find((b) => b.textContent === 'I put it back').click();
            await settle();
            return [rows, words, card.textContent, off, posted];''')
        self.assertEqual(rows, ['Pawn f4 → off the board doneI put it back',
                                'Pawn e5 → f4 stopped while gripping the pawn on e5'])
        self.assertEqual(buttons, ['I put it back', 'Try again', 'I made it by hand', 'Choose another'])
        self.assertEqual(off, ['Choose another'], 'half made, it is finished or put back first')
        self.assertIn('Try again goes on with the pawn on e5: see that it stands in the middle', card)
        self.assertEqual(posted, [['/api/game/arm/step', {'square': 'f4', 'done': False}]])
        del self.app.pending['done']                   # nothing moved yet: either may be yours
        rows, buttons, card, off, _ = self.page('play', '''const card = $('#turn-card');
            return [card.querySelectorAll('li').map((li) => li.textContent),
                    card.querySelectorAll('button').map((b) => b.textContent), card.textContent, [], 0];''')
        self.assertEqual(buttons, ['It is done', 'It is done', 'Try again', 'I made it by hand', 'Choose another'])
        self.assertIn('Try again starts with the pawn on f4', card)

    def test_a_half_made_capture_stopped_at_its_next_look_has_the_pieces_left_as_they_are(self):
        # Not "nothing to put back": the captured pawn is off the board, and stays there.
        picture = self.app.paths.out / 'look-move-2/not-found.png'
        for folder in (self.app.paths.trials, picture.parent):
            folder.mkdir(parents=True, exist_ok=True)
        picture.write_bytes(b'png')
        reach_record(self.app.paths, board_record(self.app.paths.data, '2026-12-21_150000', latest=True))
        for move in ('e2e4', 'e7e5', 'f2f4'):
            self.app.game.push(move, 'you')
        self.app.pending = {'uci': 'e5f4', 'san': 'exf4', 'how': 'at random', 'at': '2026-12-24T23:44:33',
                            'done': ['f4'],
                            'stopped_at': {'from': 'e5', 'stage': 'gripping the pawn on e5', 'tries': 4}}
        self.app.last = {'name': 'move', 'title': 'exf4', 'ok': False, 'stopped': False}
        (self.app.paths.trials / 'chess-2026-12-24_234433.yaml').write_text(yaml.safe_dump({
            'move': 'e5f4', 'done_before': ['f4'],
            'outcome': 'stopped: the board was not found from the look: the corners seen do not fit one board '
                       f'(the picture: {self.app.paths.plain(picture)})'}))
        self.app._arm_move_ended(mock.Mock(output=lambda: [], returncode=0, stopped=False, title='exf4'), 'e5f4',
                                 self.app.game.position.fen(), 0)
        rows, card, pictures = self.page('play', '''const card = $('#turn-card');
            return [card.querySelectorAll('li').map((li) => li.textContent), card.textContent,
                    $('#arm-card').querySelectorAll('img').map((i) => i.attrs.src)];''')
        self.assertEqual(rows, ['Pawn f4 → off the board doneI put it back', 'Pawn e5 → f4'])
        self.assertIn('leave the pieces as they are. Try again goes on with the pawn on e5.', card)
        self.assertNotIn('nothing to put back', card)
        self.assertEqual(len(pictures), 1)
        self.assertIn('look-move-2/not-found.png', pictures[0])


# ------------------------------------------------------------------ on the fakes, the real mover

#: lab/board.js on a plan, at the times asked for: every joint, the leg it is on, and where each piece is.
PLAYED = '''
import fs from 'node:fs';
const { planAt, pieceAt, planSeconds } = await import(process.argv[1]);
const { plan, times } = JSON.parse(fs.readFileSync(0, 'utf8'));
console.log(JSON.stringify([planSeconds(plan), times.map((s) => {
  const at = planAt(plan, s);
  return [at.q, at.n, plan.steps.map((_, k) => pieceAt(plan, k, at))];
})]));
'''


#: lab/board.js as lab.js calls it, on ELEMENTS and nothing drawn: the panel, each time and pose the drawn arm
#: is put at (`driven`), what its buttons send (`posted`). `ask(is)` has it ask the app, which says `is`;
#: `pass(s)` lets time go by, a picture every 1/30 s.
LAB_PAGE = ELEMENTS + r'''
const { board, gives, look } = JSON.parse(fs.readFileSync(0, 'utf8'));
const thing = (own = {}) => new Proxy(function () {}, {          // any part of three.js: it takes everything
  get: (_, k) => (k in own ? own[k] : k === Symbol.toPrimitive ? () => 0 : thing()),
  set: (_, k, v) => { own[k] = v; return true; },
  apply: () => thing(),
  construct() {
    const children = [];
    return thing({ children, add: (kid) => children.push(kid), remove: (kid) => children.splice(children.indexOf(kid), 1) });
  },
});
const clock = { now: 1.8e9, frame: null, poll: null, is: null };
const driven = [], column = new Element('div');
const make = document.createElement;
document.createElement = (tag) => (tag === 'canvas' ? thing() : make(tag));
Date.now = () => 1000 * clock.now;
Object.defineProperty(globalThis, 'performance', { value: { now: () => 1000 * clock.now } });
Object.assign(globalThis, { document, matchMedia: () => ({ matches: false }),
  requestAnimationFrame(draw) { clock.frame = draw; }, cancelAnimationFrame() { clock.frame = null; },
  setTimeout(fn) { clock.poll = fn; }, clearTimeout() { clock.poll = null; },
  fetch: async (path, how = {}) => {
    if (how.method === 'POST') posted.push([path, JSON.parse(how.body), how.headers['X-Chess-Arm']]);
    return { ok: true, text: async () => JSON.stringify(clock.is), json: async () => ({}) };
  } });
const $ = (sel) => column.querySelector(sel);
const pass = (s) => { for (const end = clock.now + s; clock.now < end - 1e-6;) {
  clock.now += 1 / 30;
  const draw = clock.frame;
  clock.frame = null;
  if (draw) draw(1000 * clock.now);
} };
const ask = async (is) => { clock.is = is; if (clock.poll) clock.poll(); await settle(); };
import(board).then(async ({ realBoard, planAt }) => {
  clock.is = gives[0];
  realBoard({ THREE: thing(), base: thing(), tool: thing(), column, close() {}, changed() {}, seen() {}, pose() {},
              drive: (q, take) => { driven.push([clock.now, q, take]); return true; } });
  await settle();
  const has = { $, clock, driven, posted, pass, ask, settle, gives, planAt };
  const run = new Function(...Object.keys(has), `return (async () => { ${look} })()`);
  console.log(JSON.stringify(await run(...Object.values(has))));
}).catch(wrong);
'''


def hand_out(app, **changes):
    """A small plan in the app's folder, as chess_mover.hand_out writes one before the go: d7 to d5, five legs."""
    start = {'shoulder_pan': 1.2, 'gripper': 0.0}
    legs = [{'say': say, 's': 2.0, 'to': dict(start, shoulder_pan=pan, gripper=jaw), **does}
            for say, pan, jaw, does in (
                ('over d7', 0.4, 0.0, {}), ('gripping it', 0.4, -0.2, {'grip': 0}), ('to d5', 0.1, -0.2, {}),
                ('letting go', 0.1, 0.0, {'let_go': 0}), ('back up', 1.0, 0.0, {}))]
    plan = {'at': '2026-12-31T10:00:00.000', 'move': 'd7d5', 'after_look': False, 'start': start, 'legs': legs,
            'settle_s': 0.5, 'position': {'d7': 'p', 'd2': 'P'}, 'off': [],
            'steps': [{'piece': 'p', 'from': 'd7', 'to': 'd5', 'stands': [0.2, 0.0, 0.025], 'held': [0.01, 0.0, 0.0],
                       'gap': 0.004, 'foot': 0.02}],
            'board': yaml.safe_load(app.board_path().read_text())['board'], **changes}
    app.paths.out.mkdir(exist_ok=True)
    (app.paths.out / 'plan.json').write_text(json.dumps(plan))
    return plan


@unittest.skipUnless(NODE, 'no node here to run the lab\'s script')
class PlayedInTheLab(unittest.TestCase):

    def lab(self, look, gives):
        """What `look` (the body of an async function) returns on the lab page, the app first saying gives[0]."""
        with tempfile.TemporaryDirectory() as folder:
            script = pathlib.Path(folder) / 'board.mjs'
            shutil.copy(ROOT / 'lab/board.js', script)
            ran = subprocess.run([NODE, '-e', LAB_PAGE], capture_output=True, text=True, timeout=60,
                                 input=json.dumps({'board': script.as_uri(), 'gives': gives, 'look': look}))
        self.assertEqual(ran.returncode, 0, ran.stderr)
        return json.loads(ran.stdout)

    def at_a_move(self):
        """The lab's app and what it tells the lab: its move waiting for the go, going, and made."""
        world = lab_world(self)
        app = server.LabApp(sf.Paths(ROOT, world), fake_world=world, seed=1)
        self.addCleanup(app.close)
        self.addCleanup(setattr, app.runner, 'job', None)
        plan, told = hand_out(app), []
        for went, running in ((None, True), ({'answer': 'go 2', 'at': 0}, True), (None, False)):
            app.runner.job = mock.Mock(started=time.time() - 5, stopped=False, meta={}, returncode=None,
                                       running=running)
            app.runner.job.name, app.runner.job.went.return_value = 'move', went
            told.append(app.lab_board())
        self.assertEqual([is_['plan'] and is_['plan']['state'] for is_ in told], ['asked', 'going', None])
        return plan, told

    def test_the_drawn_arm_makes_its_move_by_the_clock_from_the_go_and_ends_where_the_app_says(self):
        plan, told = self.at_a_move()
        look = '''const [asked, going, over] = gives;
                  const [button, halt, says] = [$('[data-plan-play]'), $('[data-plan-stop]'), $('[data-plan-says]')];
                  const out = { asked: [button.textContent, button.disabled, halt.hidden, says.textContent] };
                  pass(3);
                  out.still = driven.every(([, q]) => q.shoulder_pan === asked.plan.start.shoulder_pan);
                  button.click(); button.click(); await settle();
                  out.go = posted.splice(0);
                  going.plan.went = clock.now;
                  pass(0.4);                                           // told so a little later: it catches up
                  await ask(going);
                  out.going = [button.textContent, button.disabled, halt.hidden, says.textContent];
                  out.behind = [];
                  while (clock.now < going.plan.went + 6) {
                    pass(0.5);
                    const goal = planAt(going.plan, 2 * (clock.now - going.plan.went)).q, is = driven.at(-1)[1];
                    out.behind.push(Math.max(...Object.keys(goal).map((n) => Math.abs(goal[n] - is[n]))));
                    if (out.behind.length === 6) await ask({ ...going, busy: false });      // asked again on its way
                  }
                  halt.click(); await settle();
                  out.stop = posted.splice(0);
                  out.end = driven.at(-1)[1];
                  await ask(over);
                  out.over = [driven.at(-1)[1], $('[data-plan]').hidden, $('[data-board-says]').textContent];
                  return out;'''
        out = self.lab(look, told)
        self.assertEqual(out['asked'], ['Make the move', False, True,
                                        'Pawn d7 to d5. The arm waits for your go. It takes 6 s.'])
        self.assertTrue(out['still'], 'it waits for the go')
        self.assertEqual(out['go'], [['/api/lab/go', {'at': plan['at']}, 'lab']], 'one go, for this plan, to this arm')
        self.assertEqual(out['going'], ['Making it…', True, False, 'Pawn d7 to d5. The arm is making it now.'])
        self.assertLess(max(out['behind'][3:]), 1e-6, 'level with the clock, twice as fast as the plan')
        self.assertEqual(out['stop'], [['/api/stop', {}, 'lab']])
        self.assertEqual(out['end'], plan['legs'][-1]['to'])
        self.assertEqual(out['over'], [told[2]['arm_q'], True, 'Your move, on the chess page.'])

    def test_a_lab_opened_half_way_through_a_move_goes_on_from_there(self):
        _, (_, going, _) = self.at_a_move()
        look = '''const going = gives[0];
                  going.plan.went = clock.now - 4;                     // 8 s into it
                  driven.length = 0;
                  await ask({ ...going, busy: false });
                  pass(1 / 30);
                  const goal = planAt(going.plan, 2 * (clock.now - going.plan.went)).q;
                  return Math.abs(goal.shoulder_pan - driven.at(-1)[1].shoulder_pan);'''
        self.assertLess(self.lab(look, [going]), 1e-6)

    def test_for_an_arm_that_is_not_the_labs_own_no_button_there_sends_anything(self):
        _, (asked, going, over) = self.at_a_move()
        look = '''const out = [], there = (n) => !n || (!n.hidden && there(n.parent));
                  for (const is of gives) {
                    await ask(is);
                    const pressed = $('section').querySelectorAll('button').filter(there);
                    for (const b of pressed) { b.click(); await settle(); pass(1); }
                    out.push([pressed.map((b) => b.textContent), posted.length]);
                  }
                  return out;'''
        for mode in ('real', 'fake'):
            asks, goes, ended = self.lab(look, [dict(is_, mode=mode) for is_ in (asked, going, over)])
            for buttons, sent in (asks, goes):
                self.assertEqual((buttons[2:5], sent), (['1×', '2×', '4×'], 0), mode)
                self.assertFalse({'Make the move', 'Stop'} & set(buttons), mode)
            self.assertEqual(ended[1], 0, mode)
        self.assertGreater(self.lab(look, [asked])[0][1], 0, 'and for its own they do')

    def test_a_plan_is_played_as_the_arm_would_make_it_each_piece_in_the_jaw_from_its_grip_on(self):
        import chess_board as cb  # noqa: PLC0415
        import chess_mover as cm  # noqa: PLC0415
        import fake_mover  # noqa: PLC0415
        arm, board = cm.Planner(), cm.planning(cm.board_at(fake_mover.WORLD['board_at']))
        look = cm.look_pose(board, dict(cm.REST, shoulder_pan=1.2))
        pieces = cm.load_pieces(fake_mover.REAL_PIECES)
        pieces['put_off'] = [(np.array([0.1, -0.25, cm.ARM_LOW]), board.up, 'p')]
        with mock.patch.object(cm, 'say'):
            plan = cm.plan_for_lab(arm, cm.plan_move(
                arm, board, pieces, cb.parse_fen('8/8/8/3p4/4P3/8/8/8 b - - 0 1'), 'd5e4', look, look=look, wait=look))
        self.assertEqual(plan['off'], [{'piece': 'P', 'stands': [0.1, -0.25, 0.0]}], 'taken before, white as it is')
        legs, still = plan['legs'], plan['settle_s']
        begins = np.cumsum([0.0] + [leg['s'] + still for leg in legs])
        with tempfile.TemporaryDirectory() as folder:
            script = pathlib.Path(folder) / 'board.mjs'
            shutil.copy(ROOT / 'lab/board.js', script)

            def play(times):
                ran = subprocess.run([NODE, '--input-type=module', '-e', PLAYED, script.as_uri()], capture_output=True,
                                     text=True, timeout=60, input=json.dumps({'plan': plan, 'times': list(times)}))
                self.assertEqual(ran.returncode, 0, ran.stderr)
                return json.loads(ran.stdout)
            total, starts = play(begins + 1e-6)          # just after, not on the line between two legs
            quarters = play([b + leg['s'] / 4 for b, leg in zip(begins, legs)])[1]
            halves = play([b + leg['s'] / 2 for b, leg in zip(begins, legs)])[1]
            before, after = play([-1.0, begins[-1] + 60])[1]
        self.assertAlmostEqual(total, begins[-1])
        poses = [plan['start']] + [leg['to'] for leg in legs]
        for at, pose, when in ((before, poses[0], 'before it'), (after, poses[-1], 'after it')):
            self.assertEqual(set(at[0]), set(pose))
            for joint in pose:
                self.assertAlmostEqual(at[0][joint], pose[joint], msg=f'{when}, still: {joint}')
        for n, (a, b) in enumerate(zip(poses, poses[1:])):
            self.assertEqual((starts[n][1], quarters[n][1]), (n, n))
            for joint in a:                 # a quarter of the way there in time: s*s*(3 - 2*s), as Bus.move
                self.assertAlmostEqual(starts[n][0][joint], a[joint], msg=(n, joint))
                self.assertAlmostEqual(quarters[n][0][joint], a[joint] + 0.15625 * (b[joint] - a[joint]), msg=(n, joint))
        # The pawn it takes goes off the board first, then its own goes there. The moving jaw meets each halfway
        # through closing, and pushes it onto the fixed one.
        self.assertEqual([(s['from'], s['to']) for s in plan['steps']], [('e4', None), ('d5', 'e4')])
        for k, step in enumerate(plan['steps']):
            grip, free = (next(n for n, leg in enumerate(legs) if leg.get(does) == k) for does in ('grip', 'let_go'))
            is_ = [at[2][k]['is'] for at in quarters]
            self.assertEqual(is_, ['before'] * grip + ['held'] * (free - grip) + ['after'] * (len(legs) - free))
            for at in (starts, halves):
                self.assertAlmostEqual(at[grip][2][k]['gap'], step['gap'])
            self.assertEqual({at[2][k]['gap'] for at in quarters[grip + 1:free]}, {0})


def wait_for(test, app, answers, timeout=240):
    """Answer the run's questions as the page would, until it ends: {kind: answer, or what gives one}."""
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
            answer = answers[q['kind']]
            app.answer(answer(q) if callable(answer) else answer, q['id'])
        time.sleep(0.05)
    test.fail('the run did not end: ' + '\n'.join(app.runner.job.output()[-20:]))


class ResetTheBoard(unittest.TestCase):
    """Reset the board as the page drives it (reset_flow.py), the arm's runs played by the test."""

    FINAL = '4k3/8/8/3p4/4P3/8/8/4K3 w - - 0 1'

    def setUp(self):
        import chess_mover as cm  # noqa: PLC0415
        world = scratch_world(self)
        self.app = server.App(sf.Paths(ROOT, world), fake_world=world, seed=1)
        self.addCleanup(self.app.close)
        reach_record(self.app.paths, board_record(world, '2027-01-01_000000', latest=True,
                                                  board=cm.board_at('250,-12,177,25').as_record()))
        self.app.game = server.chess.Game(self.FINAL)
        self.runs = []
        self.app.start = lambda name, args, title, program, meta=None, on_end=None: self.runs.append(
            (name, args, program, on_end))

    def planned(self, carries=(('d5', 'd7', 'p'), ('e4', 'e2', 'P')), beside=(), left=(), first=()):
        """The reset asked for, and what the planner made of it."""
        self.app.reset.start()
        name, args, program, ended = self.runs.pop()
        self.assertEqual((name, program, args[0]), ('reset_plan', 'board_reset', 'plan'))
        (self.app.paths.out / 'reset-plan.json').write_text(json.dumps({
            'carries': [{'from': a, 'to': b, 'letter': v, 'aside': False} for a, b, v in carries],
            'beside': [dict(b, words='45 mm from the board') for b in beside],
            'left': [{'square': sq, 'letter': v, 'short': 'no room', 'why': 'no room'} for sq, v in left],
            'first': list(first), 'extra': [], 'yours': [], 'pieces': 32, 'at_home': 2, 'seconds': 82 * len(carries)}))
        ended(self.job())
        return self.app.reset

    @staticmethod
    def job(returncode=0, stopped=False, output=()):
        return mock.Mock(returncode=returncode, stopped=stopped, output=lambda: list(output), meta={})

    def carried(self, outcome='done', stopped=False, step=None, **record):
        """The carry going ends so; what was asked of the mover."""
        name, args, program, ended = self.runs.pop()
        self.assertEqual((name, program, args[0]), ('reset', 'board_reset', 'carry'))
        self.records = getattr(self, 'records', 0) + 1
        path = self.app.paths.trials / f'reset-2027-01-01_{self.records:06d}.yaml'
        step = {'placed': outcome == 'done', 'jaw_hold': {'gap': 1}} if step is None else step
        path.write_text(yaml.safe_dump({'move': args[1], 'outcome': outcome, 'steps': [step], 'plan': {}, **record}))
        ended(self.job(0 if outcome == 'done' else 1, stopped))
        return args

    def test_it_carries_one_after_another_and_ends_with_a_new_game(self):
        reset = self.planned()
        shown = self.app.state()['reset']
        self.assertEqual((shown['stage'], shown['seconds'], len(shown['todo'])), ('setup', 164, 2))
        reset.go()
        args = self.carried(cycle_s=60)
        self.assertEqual(args[1:3], ['d5-d7', '--fen'])
        self.assertEqual(args[args.index('--or') + 1], 'e4-e2', 'if it cannot make that one')
        self.assertTrue(self.app.settings['measure'])
        self.assertIn('--no-measure', args, 'no picture to click after each of them')
        self.assertEqual(self.app.state()['reset']['position'], {'e8': 'k', 'd7': 'p', 'e4': 'P', 'e1': 'K'})
        self.carried(cycle_s=60)
        shown = self.app.state()['reset']
        self.assertEqual((shown['stage'], len(shown['made']), shown['loose'], self.runs), ('done', 2, [], []))
        self.assertEqual(self.app.game.position.pieces()['d5'], 'p', 'the game stays as it ended')
        reset.finish()
        self.assertIsNone(self.app.state()['reset'])
        self.assertEqual(self.app.game.position.placement(), self.app.game_start_placement())

    def test_the_games_own_buttons_wait_till_it_is_over(self):
        self.planned()
        for path in ('/api/game/move', '/api/game/undo', '/api/game/new', '/api/game/arm/go'):
            with self.assertRaisesRegex(ValueError, 'being reset'):
                self.app.reset.refuse(path)
        self.app.reset.refuse('/api/game/held/clear')
        self.app.reset.refuse('/api/rest')
        with self.assertRaisesRegex(ValueError, 'being reset'):
            self.app.run('first_look')
        self.app.reset.call_off()
        self.app.reset.refuse('/api/game/move')
        self.assertEqual(self.app.game.position.fen(), self.FINAL)

    def test_a_spot_left_empty_costs_only_its_own_carry(self):
        arm = {'spot': 'spot 1', 'letter': 'P', 'file': -4.3, 'rank': 5, 'by': 'arm'}
        you = {'spot': 'spot 2', 'letter': 'r', 'file': 10.4, 'rank': 7, 'by': 'you'}
        reset = self.planned([('spot 2', 'a8', 'r'), ('spot 1', 'd2', 'P'), ('e4', 'e2', 'P')], [arm, you])
        self.assertEqual([b['there'] for b in self.app.state()['reset']['beside']], [True, False], 'yours are not yet')
        reset.go()
        args = self.runs[-1][1]
        self.assertEqual(args[1], 'spot 1-d2')
        self.assertEqual([b['spot'] for b in json.loads(args[args.index('--beside') + 1])], ['spot 1'])
        self.assertEqual([e['square'] for e in self.app.state()['reset']['left']], ['a8'])
        self.carried()
        self.assertEqual(self.app.reset.state['beside'], [])

    def test_pieces_too_close_together_are_yours_to_move_before_it_starts(self):
        reset = self.planned([('d5', 'd7', 'p')], first=[{'from': 'e4', 'to': 'e2', 'letter': 'P'}])
        with self.assertRaisesRegex(ValueError, 'white pawn from e4 to e2 first'):
            reset.go()
        reset.go(first_done=True)
        self.assertIn('4P3/4K3', self.runs[-1][1][3], 'the mover hears where it stands now')
        self.assertEqual([m['by'] for m in self.app.state()['reset']['made']], ['hand'])

    def test_a_refused_carry_waits_and_the_rest_goes_on(self):
        reset = self.planned()
        reset.go()
        # It could not plan the first, and made the other one.
        self.carried(move='e4-e2', asked='d5-d7', refused={'d5-d7': 'no room'})
        self.assertEqual(self.runs[-1][1][1], 'd5-d7', 'tried again once the other stands')
        self.carried('stopped: no room', step={}, plan=None, refused={'d5-d7': 'no room'})
        shown = self.app.state()['reset']
        self.assertEqual((shown['stage'], [e['square'] for e in shown['left']]), ('done', ['d7']))
        reset.again()
        args = self.runs.pop()[1]
        self.assertEqual(args[:3], ['plan', '--fen', '4k3/8/8/3p4/8/8/4P3/4K3'], 'from where the pieces stand now')

    def test_a_missed_pawn_that_stands_is_tried_later_and_a_fallen_one_is_asked_about(self):
        reset = self.planned()
        reset.go()
        self.carried('stopped: missed the pawn on d5: nothing in the jaw (3 tries)', step={'from': 'd5'})
        self.assertEqual(self.runs[-1][1][1], 'e4-e2')
        self.carried('stopped: missed the pawn on e4: nothing in the jaw, and the camera does not see it standing there',
                     step={'from': 'e4'})
        shown = self.app.state()['reset']
        self.assertEqual((shown['stage'], shown['ask']['from'], self.runs), ('paused', 'e4', []))
        with self.assertRaisesRegex(ValueError, 'Say first where'):
            reset.go()
        reset.where('to')
        reset.go()
        self.assertEqual(self.runs[-1][1][1], 'd5-d7')
        self.assertIn('4P3/4K3', self.runs[-1][1][3])

    def test_a_missed_knight_waits_for_your_eyes(self):
        self.app.game = server.chess.Game('4k3/8/8/3n4/4P3/8/8/4K3 w - - 0 1')
        reset = self.planned([('d5', 'b8', 'n'), ('e4', 'e2', 'P')])
        reset.go()
        self.carried('stopped: missed the knight on d5: nothing in the jaw', step={'from': 'd5'})
        shown = self.app.state()['reset']
        self.assertEqual((shown['stage'], shown['ask']), ('paused', None))
        self.assertIn('still stands upright on d5', shown['note'])
        reset.go()
        self.assertEqual(self.runs[-1][1][1], 'e4-e2', 'the others first')

    def test_stop_pauses_and_a_piece_in_the_jaw_is_let_go_first(self):
        reset = self.planned()
        reset.go()
        self.app.arm['state'] = 'holding'
        self.carried('stopped by the person at the arm', stopped=True, step={'jaw_hold': {'gap': 1}, 'from': 'd5'})
        state = self.app.state()
        self.assertEqual((state['reset']['stage'], state['game']['held']['piece']), ('paused', 'pawn'))
        with self.assertRaisesRegex(ValueError, 'still holds the pawn'):
            reset.where('from')
        self.app.held_clear()
        reset.where('from')
        reset.go()
        self.assertEqual(self.runs[-1][1][1], 'd5-d7')
        self.carried('stopped by the person at the arm', stopped=True, step={'from': 'd5'})
        self.assertEqual((self.app.reset.state['stage'], self.app.reset.state.get('ask')), ('paused', None))
        reset.end()
        shown = self.app.state()['reset']
        self.assertEqual((shown['stage'], [e['square'] for e in shown['left']]), ('done', ['d7', 'e2']))

    def test_stopped_on_the_way_back_up_the_piece_stands_where_it_was_brought(self):
        reset = self.planned()
        reset.go()
        self.carried('stopped: the supply sags', step={'placed': True, 'jaw_hold': {'gap': 1}})
        self.assertEqual((self.app.reset.state['stage'], self.app.reset.state['position'].get('d7')), ('paused', 'p'))
        self.assertEqual(self.runs, [])

    def test_a_piece_you_took_away_leaves_its_square_to_you(self):
        reset = self.planned()
        reset.go()
        self.carried('stopped: lost the pawn on the way from d5 to d7: the jaw is empty', step={'dropped': True, 'jaw_hold': {'gap': 1}})
        reset.where('away')
        shown = self.app.state()['reset']
        self.assertEqual(([e['square'] for e in shown['left']], 'd5' in shown['position']), (['d7'], False))
        self.assertEqual([c['from'] for c in shown['todo']], ['e4'])

    def test_closed_in_the_middle_it_goes_by_the_record_or_asks(self):
        reset = self.planned()
        reset.go()
        args = self.runs[-1][1]
        saved = json.loads(self.app.state_path.read_text())
        for written, stands, asks in ((True, 'd7', None), (False, 'd5', 'd5')):
            path = self.app.paths.trials / 'reset-2027-01-02_000000.yaml'
            path.unlink(missing_ok=True)
            if written:
                path.write_text(yaml.safe_dump({'move': args[1], 'outcome': 'done', 'steps': [{'placed': True}]}))
            again = server.reset_flow.ResetFlow(self.app, json.loads(json.dumps(saved['reset'])))
            again.pick_up()
            self.assertEqual(again.state['stage'], 'paused')
            self.assertEqual(again.state['position'].get(stands), 'p')
            self.assertEqual((again.state.get('ask') or {}).get('from'), asks)

    def test_it_says_no_before_it_starts(self):
        self.app.set_settings({'plan_only': True})
        with self.assertRaisesRegex(ValueError, 'Plan only is on'):
            self.app.reset.start()
        self.app.set_settings({'plan_only': False})
        self.app.reset.start()
        self.runs.pop()[3](self.job(1))          # the planner came to nothing: as before
        self.assertIsNone(self.app.reset.state)

    def test_a_played_game_is_kept_when_the_next_begins(self):
        self.app.game.push('e4d5', 'you')
        self.app.new_game()
        kept = list((self.app.paths.out / 'games').glob('*.json'))
        self.assertEqual(len(kept), 1)
        self.assertEqual(json.loads(kept[0].read_text())['game']['moves'][0]['uci'], 'e4d5')
        self.app.new_game()
        self.assertEqual(len(list((self.app.paths.out / 'games').glob('*.json'))), 1, 'an empty one is no game')


@unittest.skipIf(QUICK, 'QUICK: the runs on the fakes are left out')
class ResetOnTheFakes(unittest.TestCase):
    """The whole of it with the real planner and mover: from the board, and from the table beside it."""

    def test_two_pieces_and_one_from_the_table_come_home(self):
        world = lab_world(self)                   # its board is measured and mapped already
        app = server.App(sf.Paths(ROOT, world), fake_world=world, seed=1)
        self.addCleanup(app.close)
        app.set_settings({'kinds': ['p', 'k'], 'step': False, 'look': False})
        everything = cb_pieces(app.game_start_placement())
        for square in ('c7', 'h7', 'a2'):
            del everything[square]
        import chess_board as cb  # noqa: PLC0415
        app.game = server.chess.Game(cb.to_fen({**everything, 'c5': 'p', 'h5': 'p'}).split()[0] + ' w - - 0 1')
        app.reset.start()
        wait_for(self, app, {})
        shown = app.state()['reset']
        self.assertEqual(shown['stage'], 'setup', app.last)
        self.assertEqual([(b['letter'], b['by'], b['there']) for b in shown['beside']], [('P', 'you', False)])
        app.reset.spot(shown['beside'][0]['spot'], True)
        app.reset.go()
        end = time.monotonic() + 300
        while app.reset.state['stage'] == 'going' and time.monotonic() < end:
            wait_for(self, app, {'go': 'go', 'by_hand': '', 'confirm': '', 'step': ''})
            time.sleep(0.1)
        shown = app.state()['reset']
        self.assertEqual((shown['stage'], shown['left'], shown['loose'], shown['beside']), ('done', [], [], []), shown['note'])
        records = [yaml.safe_load(p.read_text()) for p in sorted((world / 'trials').glob('*.yaml'))]
        self.assertEqual({r['outcome'] for r in records}, {'done'})
        self.assertFalse([s for r in records for s in r['steps'] if s.get('landing')] or app.state()['landings'])
        self.assertEqual(sorted(p.name[:6] for p in (world / 'trials').glob('*.yaml')), ['reset-'] * 3)
        app.reset.finish()
        self.assertEqual(app.game.position.placement(), app.game_start_placement())


def cb_pieces(fen):
    import chess_board as cb  # noqa: PLC0415
    return cb.parse_fen(fen)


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

        # 3: the reach map. Stopped while it works, it says so, and is no error.
        app.run('reach')
        end = time.monotonic() + 60
        while 'chess_mover reach' not in '\n'.join(app.runner.job.output()) and time.monotonic() < end:
            time.sleep(0.05)
        app.stop()
        wait_for(self, app, {})
        self.assertEqual((app.last['problem'], app.last['stopped']), ('Stopped: you pressed Stop.', True))
        self.assertEqual(sf.reach_step(app.paths)['state'], 'todo', 'no map from a run that was stopped')

        # As `reach` writes it for this board (the real one takes minutes).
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
        self.assertEqual(app.arm['state'], 'waiting over the board')

        # A hand nudges the board: 4 mm toward the arm's left, 3 mm away, after the first look.
        state = yaml.safe_load((world / 'world.yaml').read_text())
        state['board_at'] = '253,-8,177,25'
        (world / 'world.yaml').write_text(yaml.safe_dump(state))
        truth = cm.board_at(state['board_at'])

        # Play: your e4, then the arm's move, its questions answered from the page.
        app.human_move('e2e4')
        self.assertEqual(app.runner.job.name, 'move')
        move = app.pending['uci']
        in_lab = {}

        def seen(answer):
            def give(q):
                is_ = app.lab_board()
                in_lab.setdefault(q['kind'], (is_['plan'] and (is_['plan']['state'], is_['plan']['move'], is_['plan']['after_look']),
                                              is_['board']['centre']))
                return answer
            return give
        asked = wait_for(self, app, {'go': seen('go'), 'step': '', 'confirm': '', 'by_hand': seen('')})
        self.assertEqual(asked[0], 'go')
        # The lab has the move before the go, and, once the look found the board moved, as planned again there.
        self.assertEqual(in_lab['go'][0], ('asked', move, False))
        self.assertEqual(in_lab['by_hand'][0], ('going', move, True))
        off = [1000 * math.dist(centre[:2], truth.centre[:2]) for _, centre in (in_lab['go'], in_lab['by_hand'])]
        self.assertGreater(off[0], 3.0)
        self.assertLess(off[1], 1.5)
        self.assertIsNone(app.lab_board()['plan'], 'made')
        self.assertIn('by_hand', asked, 'over the piece it asks whether the jaw is lined up')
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

        def middle(picture):
            image = cv2.imread(str(ROOT / picture)).astype(int)
            _, parts, _, middles = cv2.connectedComponentsWithStats((image[:, :, 2] - image[:, :, 0] > 30).astype('uint8'))
            return middles[parts[300, 300]].tolist()

        # Where it landed, from the picture the arm took of it on its way back: it stands 2 mm toward h and 1.5
        # toward 1 (fake_mover.Standing).
        waits, = app.state()['landings']
        self.assertEqual((waits['square'], waits['move']), (move[2:4], move))
        app.click_landing({'picture': waits['picture'], 'click': middle(waits['picture'])})
        self.assertEqual(app.state()['landings'], [])
        landed, = app.game_state()['arm_last']['trial']['landed']
        self.assertAlmostEqual(landed['offset_mm']['files'], 2.0, delta=1.0)
        self.assertAlmostEqual(landed['offset_mm']['ranks'], -1.5, delta=1.0)

        # Measured once more: the arm goes over the piece by itself, and you click its middle in the picture.
        def click(q):
            url = app.state()['job']['question']['picture']
            self.assertRegex(url, r'^/files/.+/look-[^/]+/click\.png$')
            return '{:.1f} {:.1f}'.format(*middle(q['picture']))
        app.measure_landing()
        self.assertEqual(wait_for(self, app, {'go': 'go', 'click': click}), ['go', 'click'], 'no hand on the arm asked for')
        self.assertTrue(app.last['ok'], '\n'.join(app.runner.job.output()[-15:]))
        self.assertEqual(app.arm['state'], 'waiting over the board')
        first, landed = app.game_state()['arm_last']['trial']['landed']
        self.assertLess(math.dist(first['offset_mm'].values(), landed['offset_mm'].values()), 1.0)
        self.assertTrue(landed['url'].endswith('marked.png'))

    def test_with_auto_on_a_capture_is_made_from_your_move_on_with_nothing_to_press(self):
        world = lab_world(self)
        app = server.App(sf.Paths(ROOT, world), fake_world=world, seed=3)
        self.addCleanup(app.close)
        app.set_settings({'step': True, 'correct': True})       # every question the mover has
        for move, by in (('e2e4', 'you'), ('d7d5', 'arm')):
            app.game.push(move, by)
        app.auto.wait = 0.5
        app.auto.switch(True)
        with mock.patch.object(app, 'arm_moves', return_value=(['d5e4'], {})):
            app.human_move('a2a3')
        job, end, seen = app.runner.job, time.monotonic() + 240, []
        while not job.wait(0.05):
            self.assertLess(time.monotonic(), end, '\n'.join(job.output()[-20:]))
            seen.append(app.state()['job']['question'])          # as the page asks
        self.assertEqual({q['kind'] for q in seen if q}, {'go'}, 'only that it is about to move')
        kinds = [jobs.classify(a['question'])[0] for a in job.answers]
        self.assertEqual(set(kinds), {'confirm', 'go', 'step', 'by_hand'}, 'each kind was asked')
        self.assertLess(kinds.index('confirm'), kinds.index('go'))
        self.assertGreater(kinds.count('by_hand'), 2, 'over the pieces, down at them, and before one is let go')
        self.assertEqual({a['answer'] for a in job.answers}, {'go', 'y'})
        self.assertTrue(app.last['arm_move']['ok'], f'{app.last}\n' + '\n'.join(job.output()[-25:]))
        self.assertEqual((app.game.moves[-1]['uci'], app.game.moves[-1]['by']), ('d5e4', 'arm'))
        self.assertTrue(app.auto.on, 'on for the next move too')
        trial = yaml.safe_load((ROOT / app.last['arm_move']['trial']).read_text())
        self.assertEqual((trial['outcome'], len(trial['steps'])), ('done', 2))
        self.assertFalse(trial['steps'][0]['by_hand']['above']['moves'], 'no hand is said to have put it right')

    def test_in_the_lab_a_capture_waits_for_the_go_alone_and_is_made_in_its_time_or_not_at_all(self):
        world = lab_world(self)
        app = server.LabApp(sf.Paths(ROOT, world), fake_world=world, seed=3)
        self.addCleanup(app.close)
        for move, by in (('e2e4', 'you'), ('d7d5', 'arm'), ('a2a3', 'you')):
            app.game.push(move, by)
        app.set_arm_move('d5e4')
        app.settings['times'] = 8

        def go(stop=lambda plan: math.inf):
            """The arm at its move, the go given in the lab, stopped so many seconds into its plan: that plan."""
            app.arm_go()
            plan, end = None, time.monotonic() + 120
            while not app.runner.job.done.is_set():
                self.assertLess(time.monotonic(), end, '\n'.join(app.runner.job.output()[-20:]))
                is_ = app.lab_board()['plan'] or {}
                if is_.get('state') == 'asked':
                    app.lab_go(is_['at'])
                elif is_:
                    plan = is_
                    if time.time() > plan['went'] + stop(plan) / plan['times']:
                        app.stop()
                time.sleep(0.02)
            took = time.time() - plan['went']
            self.assertEqual([a['answer'] for a in app.runner.job.answers], ['go 8'], 'nothing else was asked')
            return plan, took

        def record():
            return yaml.safe_load(max(app.paths.trials.glob('chess-*.yaml')).read_text())

        def gripped(plan):
            """With the pawn it takes in the jaw, on its way."""
            n = next(n for n, leg in enumerate(plan['legs']) if 'grip' in leg)
            return sum(leg['s'] + plan['settle_s'] for leg in plan['legs'][:n + 1]) + plan['legs'][n + 1]['s'] / 2

        # Stopped part way: the arm, the pieces and the game as they were, and nothing to go on from.
        stood, was = app.lab_board(), (world / 'world.yaml').read_text()
        self.assertEqual((stood['turn'], stood['plan']), ('arm', None))
        go(gripped)
        self.assertEqual(app.lab_board(), stood)
        self.assertEqual((world / 'world.yaml').read_text(), was)
        self.assertEqual((app.last['stopped'], app.last['problem'], app.held), (True, jobs.BACK, None))
        self.assertEqual((len(app.game.moves), app.pending['uci']), (3, 'd5e4'))
        self.assertFalse(any(step['done'] for step in app.steps()))
        self.assertEqual((record()['outcome'], record().get('steps')), (jobs.BACK, None))

        # Made: as long as the plan is, and it ends where the plan does, the pawn it took beside the board.
        plan, took = go()
        self.assertTrue(app.last['arm_move']['ok'], app.last)
        length = sum(leg['s'] + plan['settle_s'] for leg in plan['legs']) / plan['times']
        self.assertGreater(took, length - 0.05, 'over before the drawn arm is there')
        self.assertLess(took, length + 10, 'a slow computer is let off, one that forgot the speed is not')
        self.assertEqual((app.game.moves[-1]['uci'], app.game.moves[-1]['by']), ('d5e4', 'arm'))
        self.assertEqual((record()['outcome'], len(record()['steps'])), ('done', 2))
        is_ = app.lab_board()
        self.assertEqual((is_['turn'], is_['plan']), ('you', None))
        for joint, angle in plan['legs'][-1]['to'].items():
            self.assertAlmostEqual(is_['arm_q'][joint], angle, delta=0.03, msg=joint)
        taken, = [piece for piece in is_['pieces'] if piece['square'] is None]
        self.assertEqual(taken['letter'], 'P')
        self.assertLess(math.dist(taken['at'][:2], plan['steps'][0]['stands'][:2]), 0.002)
        self.assertEqual({p['square']: p['letter'] for p in is_['pieces']}['e4'], 'p')


if __name__ == '__main__':
    unittest.main(verbosity=2)
