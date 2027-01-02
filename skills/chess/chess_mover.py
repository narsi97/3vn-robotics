#!/usr/bin/env python3
# Copyright 2026 3VN Systems
# SPDX-License-Identifier: Apache-2.0
"""
Move a chess piece on the real board with the SO-101: no trained model,
the board is a fixed grid and every move is planned from its geometry.

    make chess-board                where the board is, and which side white sits on (Terminal)
    make chess-reach                which squares the arm can reach, offline
    make chess-move MOVE=e2e4       the arm makes the move
    make chess-landed               how far the pieces landed from their squares' centres: you click them in the
                                    pictures the moves took (no arm)
    make chess-look SQUARE=e4       the same of one piece now: the arm goes over it and looks, you click
    make chess-rest                 let the arm down from where it waits, into a hand
    make chess-test                 the offline tests

`board`: the board empty, the arm LIMP (torque off; nothing moves), you
hold it so the wrist camera sees the whole board. Each time it has been
still for a moment with all 49 inner corners in view, the joints and the
picture are taken together, five times by default. Each gives the board
in the arm's base frame: base -> gripper (the joints through the URDF)
-> camera (the profile's measured camera block) -> board (the corners
through the measured lens). Their mean is kept, their spread says how
far to trust it. Which side white sits on, as seen from the arm, says
which edge is rank 1. The squares' shades say it is one of two sides
across from each other (a1 is dark, and so is h8); then you set the
pieces up and hold the arm over the board once more, and the lighter
army is white, whatever the set's two shades (each piece read on its
body against the light squares near it). WHITE= names the side instead.
A shot whose corners come out a square off (the light strip along the
board's edge taken for a row of them: 2 of 5 shots, 2026-12-21) is left
out. The wrist camera is found first, unless WRIST_CAMERA= names it:
the camera whose picture shows the gripper's fingers where they ride,
the black one dark and the white one light (camera numbers change as
cameras come and go).
-> datasets/calibration/chess-board-<time>.yaml

`reach`: for every square, a pinch planned with the jaws straight down
where possible, the jaws closing along one of eight lines (the files,
the ranks and the diagonals), at the lowest and the highest grip of the
pieces: the camera mount's keep_clear rule, the servo limits, the
gripper over the board. Which squares fail, how far each leans.
-> datasets/calibration/chess-reach-<time>.yaml

`move`: from where the last move left it holding itself, over the board
where it looks from (LOOK) or, with --wait upright, folded upright (PARK:
the jaws pointing straight up over the base), or at the start of a session
from the folded rest: if the fold faces the board, the arm first turns
itself aside on its pan, still folded, then comes up out of the fold.
A move stopped part way over the board, the arm kept holding there, goes
on from there: straight up over the pieces near by first.
Then it goes up where the wrist camera sees the whole board (LOOK), opens
its empty jaw wide, out of the camera's way (LOOK_JAW), and finds it
again: a hand may have nudged it since the last move. The first
look after `board` takes the board to be where it was measured; every
later one says how far it has moved since, and the move is planned
again on the board where it is now (skills/chess/board_find.py). Then for
each piece to move: open the jaw, over the piece; the camera looks again
from there, close, and if the jaw is off the square as it sees it, the
grip is planned again there and the arm goes over it again (NEAR); a
pawn it looks at itself, its round head, and moves the grip onto it
(PIECE); straight down, stopping short of it to read what each joint
lacks of where it was sent, the rest of the way sent on by as much;
down there the camera looks once more. The jaw closes only with the
pawn's head where it is held (GRIP_KEEP), and is not moved off a place
that is good enough; else it goes up, over and down again, moved by what
it saw, and one that came out worse is taken back between the two. Closed
on nothing, or the pawn slipped out as it was lifted: up, looked at from
above again, and another try, PICK_TRIES in all. Then straight up, over
the new square (the same close look), straight down, where the jaw
moves sideways by what the camera sees (DOWN), let go, straight up;
then, on the way back, over the piece once more, the camera straight
above it, for a picture to measure where it landed in (Landings);
then back to where it waits, powered, until the next move. If the jaws
have no room for the move, the first of the --instead moves they have
room for is made. A capture first puts the captured piece on a spot off
the board; castling is the king's move and then the rook's (the rook's
first if lifting it over the king leans too far). A move of more than
one piece that stopped part way goes on with --done, the squares whose
pieces are moved already (the trial's own `steps` say which).
Every leg is checked before torque goes on, the fingers against the
pieces standing beside the square, and a square the reach map refused
is refused. The plan is then in datasets/chess/plan.json, before anything
is asked, for the lab to play it (hand_out). Each move goes to
datasets/trials/chess-<time>.yaml.

Where the jaw is in the camera's pictures comes from the profile's camera
record, moved by the newest datasets/calibration/wrist-fingers-<time>.yaml
(skills/chess/wrist_fingers.py: the fingers' own pixels in the saved looks).

`rest`: the arm takes hold where it is and lets go when you say, into
your hand: fold it down to its folded rest, turned away from the board.

`landed`: how far the pieces landed from their squares' centres, in mm,
from the pictures the moves took from straight above them: you click the
middle of each piece (landings.py says of what of it), or skip. Measured
against the board's own corners in the picture, so the arm's own errors
do not hide in it. No arm and no camera: the chess app does the same on
its page, also while the next move runs. move --no-measure: no pictures.

`look`: the same of one piece as it stands now, in a run of its own. The
arm goes over it, its camera straight above (ABOVE), takes a picture and
goes back to where it waits; you click. With --by-hand the arm stays limp
and you hold it over the piece. Or type what a ruler says.

How the jaws hold a piece
-------------------------
One jaw is fixed, the other swings. The jaws come down open with the
piece midway between them, GAP_FIXED from either one's face to its side;
with another piece close beyond the fixed jaw, that jaw comes down nearer
the one it picks, midway between the two. Then the moving jaw closes and
pushes the piece the last few mm onto the fixed one. Carried, the piece's
centre is half its grip width from the fixed jaw's face; that, not the
middle of the jaws, is put over the new square. The jaws close along a
diagonal where they can: two neighbours along a file or a rank are
25.4 mm apart, along a diagonal 35.9 mm.
"""

import argparse
import datetime
import functools
import itertools
import json
import math
import pathlib
import sys
import time
import types

import numpy as np
import yaml

HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path[:0] = [str(HERE), str(ROOT / 'arm'), str(ROOT / 'vision')]
import chess_board as cb  # noqa: E402
from chess_board import plain_path  # noqa: E402
import by_hand  # noqa: E402
import keep_clear  # noqa: E402
import pick_place as pp  # noqa: E402
import so101_bus as bus  # noqa: E402
from so101_bus import PlanError, kin, say  # noqa: E402

OUT = ROOT / 'datasets/chess'                 # pictures, the session log, the position: not in git
LOG_PATH = OUT / 'session.log'
SEEN = OUT / 'board-seen.yaml'                 # where the looks found the board
POSITION = OUT / 'position.txt'
TRIALS = ROOT / 'datasets/trials'
LOOKS_AGAIN = 'looks-again.yaml'               # beside the trials: their looks judged again (relearn.py)
CALIBRATION = cb.RECORDS                       # the board, its reach, the wrist camera by its fingers

#: The arm folded at its rest, limp, with the wrist camera mount on, as read
#: on 2026-12-17 (datasets/calibration/rest-2026-12-17.yaml, kept with that
#: day's re-measure; the lift and the elbow on their own stops, the mount
#: 3.8 mm off the shoulder in the lab's model). The pan is left out: the arm
#: rests at any pan. so101_bus.FOLDED is the stock gripper's rest of
#: 2026-12-09, which puts the mount into the shoulder; this file does not
#: use it.
REST = {'shoulder_lift': -1.827, 'elbow_flex': 1.5693, 'wrist_flex': 1.3407,
        'wrist_roll': 1.5815, 'gripper': 0.0598}
REST_TOLERANCE = 0.15    # rad, any joint but the pan
START_PAST = 0.08        # rad: a joint left this far past its servo's limits by a hand comes back inside them
UP_STEP, UP_STEPS = 0.01, 7      # m: straight up from where a move was stopped over the board, so far at a time
#: rad: the jaw this far more open than it is told to be has something in it. Open and empty it stops
#: 0.4 deg short; on a piece it is sent 1 to 4 deg past where it stopped (hold_lightly).
JAW_BLOCKED = math.radians(0.8)
#: Where the arm waits between moves with --wait upright, powered: folded upright, the jaws pointing straight up
#: over the base. The whole gripper is then 200 mm or more over the table and within 91 mm of
#: the pan axis, clear of a board right in front of the arm. The user's pose from the lab,
#: 2026-12-21: lift -88.8, elbow 85.9, wrist -95 deg (the lab's stop). Here the wrist is
#: 0.11 rad short of this arm's stop. It is held, not left limp: limp, the wrist balances
#: on end and the lift sags back to its stop. Gravity puts 0.3 N.m on the elbow and next to
#: nothing on the rest. The pan faces the board.
PARK = {'shoulder_lift': -1.55, 'elbow_flex': 1.50, 'wrist_flex': -1.50, 'wrist_roll': 0.0}
#: Where the arm holds still to look at the whole board before a move, and waits between moves
#: (the user's choice, 2026-12-23: each move starts from here, not from a rest). Found offline
#: 2026-12-21 from the measured board: all 49 corners in view with 40 px to spare were the
#: board slid 12 mm any way, the camera 270 mm up and 25 deg from straight down, the jaw
#: 175 mm up; the legs to it from both rests clear of the starting position. The pan faces
#: the board's middle as measured, then LOOK_PAN more (the camera sits beside the jaw):
#: the same pose every time, so the joints' error is the same every time.
LOOK = {'shoulder_lift': -1.46, 'elbow_flex': 0.55, 'wrist_flex': 1.55, 'wrist_roll': 1.57}
LOOK_PAN = 0.12
#: Up there the empty jaw opens this wide (52 deg) while the camera looks: nearly closed, its two
#: fingers hide 5 or 6 of the 49 corners, all at the board's near end, and this far open the moving
#: one is out of the picture (by its model: 3 corners fewer hidden; not yet seen on the real arm).
LOOK_JAW = 0.9            # rad
#: Stopped with the jaw that wide, the arm does not go on to wait with it: no wider than this, so
#: that the jaw never opens on its way up from between the pieces.
WAIT_JAW = 0.3            # rad
LOOK_WARMUP = 10          # pictures thrown away while the camera sets its exposure
LOOK_SETTLE_S = 1.0       # waited at least at the look, the arm up there swaying longest
CLOSE_SETTLE_S = 0.4      # over a square and down at it
#: The arm is still, for a picture, when no joint has turned further than STILL in STILL_S. 2026-12-23
#: two moves stopped at the look, its pictures 1.6 and 1.7 mm apart, after a fixed second's wait.
STILL = 0.0025            # rad: a servo's reading steps by 0.0015
STILL_S = 0.3
STILL_POLL_S = 0.05
STILL_MOST_S = 3.0
STILL_TRIES = 2           # the pictures taken again, had the arm moved while they were taken
LOOK_FRAMES = 2           # pictures, the board found in each: they must agree
LOOK_AGREE = 0.0015       # m
LOOK_TRIES = 3            # looks for the whole board, each LOOK_FRAMES pictures, before it gives up
LOOK_KEEP = 0.0007        # m: a board found no further than this from the plan's is not planned again
#: How far a hand may have moved the board since the last look: past board_find's 12 mm the
#: board's own edge tells it from the look-alikes a square away (2026-12-21 16:37: 23 mm).
LOOK_WIDE = 0.035
#: Through the arm's joints the camera sees the grid a little warped, 2.6 to 4 mm on the
#: average from the hand-held shots of 2026-12-21: the first look is let fit that loosely.
LOOK_FIRST_RMS = 0.008
LOOK_FLUSH = 5            # pictures the camera held while the arm moved, thrown away
#: Where a piece landed is looked at from straight above it (Landings, make chess-look): on a slant the middle
#: of its top is not over its foot, and the answer is off by as much as its height is wrong (2026-12-27: two
#: looks held by hand, 18 and 21 deg off, 1 to 3 mm). The poses tried: the camera so high over the board
#: (m), the piece at that row of its picture (px). The best shows ABOVE_CORNERS of the board's corners, the
#: gripper ABOVE_FREE from any piece; one nearer than ABOVE_ROOM is not taken: it only looks. Offline
#: 2026-12-27, the board as measured: all 64 squares with that day's pieces, 5 corners on the least (h1);
#: with all 32 standing all but c8 and d8, by the queen: there the wrist cannot bend enough to stay higher.
ABOVE = tuple((height, row) for height in (0.175, 0.16, 0.19) for row in (215, 160, 270, 100, 300, 320))
ABOVE_CORNERS, ABOVE_FREE, ABOVE_ROOM = 12, 0.020, 0.008
#: The newest trials searched for the move that put the piece there.
LANDED_BACK = 20
#: Over a square, before going down, the camera looks again from close by and the grip is
#: planned again on the board as it sees it there: low over the board the arm aims a little
#: off, joints and all (2026-12-21: b7 missed twice, the board where the look had found it).
#: Over the far ranks fewer corners are in view: under NEAR_CORNERS it goes down as planned.
#: Each is a corner whose four squares meet at it (board_find.find_close): 5 such in view put the
#: square where the rest of them do.
NEAR_CORNERS = 5
NEAR_GRIP_CORNERS = 5     # down at the piece: the jaws hide the rest
NEAR_SLIDE_MAX = 0.015    # m: further off, and the board was not found close by
#: Down at the square, 30 mm under the look over it, the board is first looked for no further
#: than this from where that look (or the aim) put it, then as far as NEAR_SLIDE_MAX. Close up
#: the squares' shades fit sharply (2026-12-21 23:00, b5: 42 on the board, 35-38 at 1.5 mm off)
#: and boards about half a square off fit nearly as well (39.7, 20 mm off): searched to 21 mm
#: the steps missed the true board's top and the down look found none of its corners.
DOWN_SLIDE_MAX = 0.010    # m
NEAR_RMS = 0.003          # m: close by, the grid is warped less than from the look
#: One correction, by the first close look. Over b7 the first look put the jaw 6.3-8.3 mm toward
#: h in five runs (2026-12-21), steady; the looks after a correction wandered 0.3-3.2 mm, a
#: different way each time, and chasing them (17:36) moved the jaw round the pawn until it held
#: it by its tip and lost it on the way. Under NEAR_KEEP it does not move for it at all.
NEAR_KEEP = 0.003         # m: a jaw no further off than this goes down as planned
NEAR_TRIES = 1            # corrections at most; one more look after it, for the record
#: Aimed (Aim), the look over the square checks the aim more than it fine-tunes it. 2026-12-21
#: 21:42-23:56 on one board measure, b5: what the look over it saw less what the look down at
#: it then needed wandered up to 4 mm from run to run, a different way each time, while the
#: looks down needed the grip within 1.5 mm of where they did on average. At 23:56 the look
#: over b5 moved the grip 4.0 mm for it, and down there the camera saw it 5.2 mm from where
#: pieces had landed centred: 1.9 had it not moved (over b7 at 23:00 it moved 1.9 mm: 2.1 left
#: down there, 2.0 had it not). So aimed, the look over the square moves the grip only when it
#: is clearly off (the board slid, the aim not learned there yet), further than these from
#: where the aim expected; the look down there moves it for the rest. Not at a pick by the
#: board's corners (no round top to look at): down there that look does not move the grip, so
#: over it NEAR_KEEP stays. Nor at a pawn, seen itself (find_pawn): PIECE_KEEP.
NEAR_KEEP_AIMED = 0.005   # m: over where it lets go
#: Pictures that disagree (the arm still settling, 2026-12-21 16:27: 1.6 mm apart) are
#: taken again this many times before the look gives up.
LOOK_AGAIN = 1
#: Down at the piece, the camera close by sees the jaw against the square, the arm's own
#: aim out of it: the jaw and the camera ride the same link. 2026-12-21 the close look over
#: the square left the jaw 1.6-3.6 mm off; going down added its own, and down there the
#: camera saw 2.9-3.3 mm, the joints within 1.2-1.6 mm of where they were sent. So down
#: there the jaw is moved sideways by what the camera sees, before it closes or opens.
#: Only where it lets go. At the pick (17:08, b7) the camera down there put the jaw 3.7 mm
#: off, then after moving by as much 2.6 mm off another way, then 2.0 another again: with
#: 6-7 corners left by the jaws (the black jaw's tip taken for one) it wanders as far as it
#: corrects, and moving the open jaws round the pawn missed a pawn they had been round.
#: There, it looks for the record only.
DOWN_KEEP = 0.001         # m: a jaw no further off than this opens where it is
DOWN_MAX = 0.008          # m: further, the look down there is not trusted to move by
DOWN_TRIES = 1            # sideways moves at most where it lets go, looked at again
#: rad: no joint turns further than this for a grip moved (aside) over a square or down at it
#: (2026-12-21, offline: a grip planned again from scratch there took another closing line,
#: the wrist turning 230 deg by the board). Close in, 12 mm along the reach turn the elbow 6 deg.
ASIDE_TURN = 0.2
#: The piece to pick, not its square: a pawn, found in the picture over the square and down at
#: it, between the jaws, by its own outline (board_find.find_pawn: in the right place in all 50
#: pictures of a pawn being picked, 2026-12-21 to 12-23). Over the square the grip is
#: moved onto it when it is further off than PIECE_KEEP, by PIECE_MAX at most. That look, and
#: how far the earlier ones were from what the pinch then needed (Aim), told where the pawn is
#: down there within 2.5 mm along the fingers in 20 of the 21 picks since 2026-12-21 21:42,
#: every one followed; the aim learned alone, in 8.
ROUND_TOPS = ('p',)          # pieces whose top is a ball: the pawn's head
#: The other dark pieces are found by their foot, against the board's corners round it in the same picture
#: (board_find.find_foot), and the jaws put over the piece, not over its square's middle. Gone by for the king:
#: there are pictures of no other to try it on yet. For those it is kept in the trial ('stands'), no more.
#: Missed, the king is looked for again (NearLooks.foot_again): on e3 (2026-12-28 01:06) the jaw closing beside it
#: had pushed it 4 mm, and the second time down it closed on nothing where the king had been.
FOOT_TRUSTED = ('k',)
#: A dark piece in the jaws is looked for by its foot too (board_find.find_held), over the square it goes to and
#: again down there, just before it is let go: it does not hang straight under the grip, and it lands where its foot
#: is, not where the jaws are. So its foot is brought over the square's middle, not the grip: in the air by how it
#: hangs, down there by where it is seen. How wide its foot shows, of its base, for the kinds there are pictures of
#: in the jaws (from 2026-12-22 to 12-31; of the others next to none):
HELD_SHARES = {'p': (0.93, 0.965), 'k': (0.82, 0.86)}
#: Hanging no further aslant than this, it comes down as it was seen to hang over the square, seen again down there
#: or not: 9 such pieces landed 1.7 mm from there, and 3.6 from where the jaws were. Further, its low edge meets the
#: board and turns it in the jaws: 10 landed 4.9 mm from there, no nearer than from the jaws (4.7).
HANG_STAYS = math.radians(8)
PIECE_KEEP = 0.0015
PIECE_MAX = 0.016
#: Down at the pawn: where its head is in the open jaws, from the grip point, in the tool's
#: frame: across them (+ toward the fixed jaw) and along the fingers' width (+ away from the
#: camera). The 26 pawns looked at down there from 2026-12-21 to 12-24: the jaws held it with its
#: head -1.2 to +4.1 mm along the fingers (16 of 16) and closed beside it at -2.7 mm and beyond
#: or +5.3 and beyond (7 of 7: it is held by its ball, 18 mm up: off its middle it is squeezed out).
#: Across, anywhere from 4.4 mm one way of midway between the open jaws to 4.3 the other held. So the
#: jaws close on a head no further than GRIP_KEEP from GRIP_ALONG (and from within GRIP_ACROSS of
#: midway between them). Further off, the jaw goes up, moves by what the camera saw, and comes down
#: again on it, and the camera looks again; moved GRIP_FINE times it closes on one no further off than
#: GRIP_MOST, else it does not try.
#: Not moved sideways down there, a millimetre at a time, as before: a joint sent on by a
#: degree or less sticks, then jumps (the shoulder lift lagged 1.0, 1.5, 2.0, 2.5 deg behind goals
#: sent on and on, 12-23, and at h6, 20:39, 2.2 mm wanted became 7.3 mm: the pawn missed).
GRIP_ALONG = 0.001           # m
GRIP_ACROSS = 0.003          # m, either way
GRIP_KEEP = 0.0025
GRIP_MOST = 0.0035
GRIP_FINE = 2                # times it is moved for GRIP_KEEP; after them GRIP_MOST will do
GRIP_MOVE_MAX = 0.016        # m: further off than this, the head seen is not believed
GRIP_PART = 0.6              # of what it should move, a neighbour in the way of all of it
#: m: a pawn seen from above this much out of the way of the jaws, moved as far as they can be, is not gone
#: down to: they would come down on it. (2026-12-21 23:31 d7 and 12-23 19:47 e7: not moved onto the pawn for
#: a neighbour 3 mm away, down as planned, and closed beside it.)
PIECE_LEFT = 0.005
ON_IT = 0.001                # m: nearer than this to a piece beside, the jaws are taken to come down on it
#: Of how far a pawn is seen off, so much is the arm's own error there, and the pieces beside it are off as
#: much, the same way: 119 pairs of pawns side by side in 69 of the real pictures (2026-12-21 to 23), aimed as
#: learned, one 4.0 mm off (median) and the other within 2.3 mm of this share of it. Taken to stand where
#: the board had them, they were in the way of corrections that had room: d7 (12-21 23:31), e7 (12-23 19:47).
#: Not so for a pawn found before and then missed: pushed by the jaws, it moved and they did not.
SHARED = 0.7
SHARED_MOST = 0.009          # m: further off than this the rest is the pawn's own: aimed as learned, 8 mm at most
FINGER_GROW = 9              # px round the fingers' outlines, left out of the picture with them
PICK_TRIES = 4               # times down at a piece, for a head off its place or a jaw closed on nothing
PICK_TRIES_BLIND = 2         # one with no round top: once more, a king where it stands then, else as the board said
#: Held, the jaw reads where it stopped, within 0.1 deg (the 26 pieces carried on 12-23), its goal SQUEEZE
#: further closed. A jaw this share of the way to its goal has nothing in it any more.
SLIPPED = 0.4
#: The arm's own aim (Aim), learned from its camera's looks in the trials: each pick and place
#: aimed where the looks before found the arm needs its grip. 2026-12-21 the pinch needed the
#: grip 10 mm aside picking at b7 and 12 mm placing at b5, the same from run to run within
#: about 1 mm; over b5 the hover saw 6 mm less than the pinch then needed. A look this far out
#: or in (along the arm's reach), or round its pan axis, counts 0.6; one right there 1, and
#: AIM_PRIOR is how much "no shift" weighs against them; one AIM_HALF newer looks back counts
#: half. No more than AIM_MAX; less than AIM_MIN is not moved for.
AIM_SIGMA_R = 0.030       # m
AIM_SIGMA_ARC = 0.060     # m
AIM_PRIOR = 0.15          # one look right there: 87% of what it found; the looks still check
AIM_HALF = 10
AIM_MAX = 0.015           # m
AIM_MIN = 0.001           # m
#: A look on another board measure counts this much: what the grip needs is against the board
#: as measured, and each measure has its own few mm (b5's pinch needed 13 mm on 15:39's, 12 mm
#: on 21:36's, 4.7 mm apart; its hover saw 7.5 mm apart).
AIM_OTHER = 0.25
#: Where a piece put down was measured to land (a click in its picture, or the laptop camera), and the
#: camera had seen how it hung in the jaws (HELD_SHARES), the aim learns the place from that too: the
#: shift the pinch needed for one hanging straight to land centred. A landing farther off than this is
#: taken for a look at another piece (2026-12-21: looks 50-74 mm off b5 were of the pawn already put
#: back on b7).
LANDED_MAX = 0.010        # m
#: Where a piece landed is a few mm unsure (2026-12-21 22:00 and 22:06, one landing: 3.4 mm
#: apart): how far aside of what the camera sees down there the jaw lets go is learned against
#: "none" weighing this much, a look right there 1: half after one landing, 4/5 after four.
LANDED_PRIOR = 1.0
#: Down at a piece: while the jaw is more than NUDGE_MM from where it was sent (a joint left
#: short of its goal by gravity or friction: the pan 1.1 deg at b7 on 2026-12-21, 4 mm
#: there), the joints are sent on by what they lack, at most NUDGE_TRIES times. b7b5 at
#: 16:27: 6.2 -> 5.0 -> 3.2 mm at b7, 6.5 -> 4.7 -> 2.7 at b5, a third less each time.
NUDGE_MM = 1.0
NUDGE_TRIES = 4
#: Round a pawn the camera sees, the camera says whether the jaw is where it should be: the joints
#: are only sent on when they are this far short, and no more often than this.
NUDGE_SEEN_MM = 2.0
NUDGE_SEEN_TRIES = 2
#: Going down, the arm stops this far over the piece and reads what each joint lacks of where it was sent
#: (its weight and friction: 3 to 7 mm at the jaw, 2026-12-21 to 12-23, once 11.5); the rest of the way
#: is sent that much on, LACK_MOST at most. The same joints going the same way lack the same.
LACK_STOP = 0.015            # m
LACK_MOST = 0.06             # rad
#: ... but no further under where the jaw should be than this: the fingertips are planned 4 mm over the
#: board, and a jaw stopping 8 mm over where it was sent is taken for one resting on something.
LACK_LOW = 0.004             # m
#: Stopped so far over its grip the jaw hangs 3.5 mm aside of its way (half the picks of 12-27; 6 at most),
#: and is round a king already, 45 mm tall. So over a tall piece (tall), and where the person at the arm is asked, the
#: arm is levelled first, up there, where nothing is in the way, and goes down sent on by as much.
#: What the looks before found the jaw to be aside of its joints up there, more than down at the piece, is
#: taken off too (seen_over): then it is seen straight over where it will close. Not if more than this:
SAG_MOST = 0.006             # m
#: The pan carries no weight and does not turn on the way down: where it stops over the square is where the
#: jaw goes down. Up to 1.1 deg short of where it was sent (12-23), 5 mm at the board; sent on by as
#: little it sticks. So when it is more than PAN_KEEP off, it goes back PAN_RUNUP and comes again the way
#: it came, sent on by what it lacked.
PAN_KEEP = math.radians(0.25)      # 1 mm, 25 cm out
PAN_RUNUP = 0.05                   # rad
PAN_LACK_MOST = math.radians(1.5)

# The jaws, from upstream's meshes (gripper_frame_link: z out of the tip,
# the moving jaw on its -x side). The fixed jaw's inner face is the plane
# x = 0 near its tip, its finger 13.6 mm thick and 15.4 mm wide, its tip
# 6.3 mm out along z; the middle of the pinch is 5.5 mm back up the jaw.
FIXED_FACE = 0.0
PINCH_Z = -0.0055
TIP_Z = 0.0063
#: Coming down, the open jaws have the piece midway between them: the fixed one's face GAP_FIXED from
#: its side, the moving one's GAP_MOVING from the other. Until 2026-12-27 the fixed jaw came down 3 mm
#: from it, the moving one 8: with the arm 2 to 5 mm off, and the piece as much off its square's middle, it
#: came down against the king and pushed it (4 to 6 mm: 12-23 19:50, 12-25 00:48, 12-27 20:44), or
#: the person at the arm moved it off by hand (12-27, five of six picks of the king).
GAP_FIXED = 0.0055       # m
GAP_MOVING = 0.0055      # m
#: With another piece close beyond the fixed jaw, that jaw comes down as much nearer the one it picks as leaves
#: it the most room on both its sides (settled): the king on e4 beside a pawn on d4 can be gripped only so.
GAPS = (GAP_FIXED, 0.0048, 0.0042, 0.0036, 0.003)
#: A grip that leaves the fixed jaw less than this on a side is taken only where no other line has more.
GAP_TIGHT = 0.0045       # m
#: The fixed jaw's gap in the trials that do not say what it was ('gap_mm').
GAP_BEFORE = 0.003       # m
TIP_CLEAR = 0.004        # m: the fingertips at least this high over the board, gripping low
# 2026-12-21, the first real grip (a pawn on e7, held 10 mm up, its base rim 10 mm high and
# 15 mm wide): the fingertips, planned 4 mm over the board, came down onto it and the jaws
# closed on the pawn's base, not its neck. Two things, the user's words: "just hold at the
# grip and keep in mind the board thickness".
#  * The fingers are long: the jaws close on the widest part anywhere along them. So the
#    fingertips stay BASE_CLEAR over a base wider than the grip, and the hold point at least
#    TIP_HOLD up from the tips; a grip given lower than that is held higher (grip_pieces).
#  * The arm ended at least 4 mm lower than its model there: planning puts the board's top
#    ARM_LOW higher than it is, so every grip and put-down keeps that much more room.
#    A bound from one touch, not a measurement: measure it before trusting it further.
BASE_CLEAR = 0.003
TIP_HOLD = 0.005
ARM_LOW = 0.006
CLEAR_MIN = 0.003        # m: the gripper and its mount at least this far from any other piece
DROP = 0.0015            # m: a piece let go this high over the board
CARRY_CLEAR = 0.02       # m: a carried piece's bottom this far over the pieces it passes near
MIN_RISE = 0.03          # m: the jaw lifts at least this far straight up from a grip
RISE_STEP = 0.02         # m: a carry that does not clear is tried this much higher
BOARD_CLEAR = 0.0015     # m: no part of the gripper lower over the board than this
FACE_LEAN = math.radians(6)    # the jaws' faces may lean this far from upright: the piece with them
LEG_CHECKS = 8           # poses checked along each leg for the gripper against the pieces
COARSE = 0.003           # m: the gripper's points thinned to this, for the checks against pieces
#: How far the jaw may lean out from straight down, deg: no farther than it has to. Until 2026-12-31 from 0 straight to
#: 10, though 2.5 were enough to reach most squares that 0 does not: the pieces put down there hung 10 deg aslant.
GRIP_TILTS = (0, 2.5, 5, 7.5, 10, 15, 20, 25, 30)
#: Straight over a grip the arm should be able to go this much further out and this much further in, m, and the jaw may
#: lean so much more for it, deg: what the camera sees moves a grip up to 8 mm out and 5 mm in (19 of 20, 2026-12-21 to
#: 12-31). At the edge of the arm's reach, or close to its base, where the wrist meets its own stop, the jaw can then
#: only go down to it sideways, or not at all.
REACH_ROOM = (0.010, -0.005)
REACH_LEAN = 5
JAW_TURN = math.radians(10)    # the jaws may close this far off the line asked for
#: A piece held along one line only (a knight, across its head) may be held this far off it:
#: its 5 x 15 mm head turned 15 deg is still under 9 mm across.
CLOSE_TURN = math.radians(15)
HELD_MIN = 0.03          # rad: a jaw that stops wider than this has something in it
#: Holding a piece, the jaw's goal is this far past where it stopped on it, not fully closed.
#: 2026-12-21, the first real grip: the jaw pushing on toward closed, stalled on a pawn at
#: half its torque, tripped the servo's overload protection (error 0x20) within seconds, as
#: the arm began to lift. A goal just past the piece squeezes it lightly and steadily; a
#: wooden pawn needs a fraction of a newton.
SQUEEZE = math.radians(4)
HOLD_LOAD_WARN = 0.25    # of the jaw servo's full load, held: more and it is said
JAW_SPAN = math.radians(12)    # the jaw may stop this far from where the piece's width says
KEEP_CLEAR_SAMPLES = 12
LEG_SAMPLES = 40
#: The closing lines tried at each square, diagonals first: (along files, along ranks).
LINES = ((1, 1), (-1, 1), (-1, -1), (1, -1), (1, 0), (0, 1), (-1, 0), (0, -1))
#: A piece is carried with the wrist turned no more than this from how it was gripped, where a
#: line at the place allows it. 2026-12-22 c7c6 (00:29) and d7d6 (11:31), from the chess app,
#: picked the pawn closing along the file toward 8 and were to put it down closing toward 1,
#: the same line the other way (more room for the jaws that way): the wrist turned 177-179 deg
#: with the pawn in the jaw and stopped at +171 deg. c7c6 at 11:29, turning 79 deg, was done.
CARRY_TURN = math.radians(90)
#: A piece in the jaws turns with the hand. Gripped with the jaw upright and let go with it leaning 10 deg, or leaning
#: both times and the wrist turned between, it hangs as much aslant: its foot 4 to 5 mm aside of the grip, its low edge
#: 2 mm lower, on the board before the jaw is down. Until 2026-12-31 38 of the 71 pieces put down hung over 8 deg
#: aslant, and 6 of the 7 that landed more than 4.5 mm from the jaw were among them. So a step that would have a piece
#: more than ASLANT_KEEP aslant is planned with about the same lean and the same roll at both ends (held_level), the
#: jaws LEVEL_ROOM from the pieces beside it if they can be.
ASLANT_KEEP = math.radians(3)
LEVEL_ROOM = 0.006         # m
EDGE_COSTS = 0.002         # m: a grip at the edge of the arm's reach (REACH_ROOM) counts as one with so much less room
#: deg: the wrist's roll in every plan, until the range test (make arm-range) measures it again.
#: 2026-12-22 the real roll stopped at +171 and +172 deg carrying a pawn where the plans let it
#: go to +247: the range test of 2026-12-10 found it free to +250, before the wrist camera and
#: its cable were fitted (12-16). Every finished move had stayed within -81..+93 deg. A range
#: map made since ROLL_MEASURED_SINCE whose run found where the roll ends going up is believed
#: instead (Grips._apply_range_map).
ROLL_SAFE_DEG = (-90.0, 160.0)
ROLL_MEASURED_SINCE = '2026-12-16'
ROLL_SAFE_SOURCE = ("the wrist camera's cable, it seems, where the roll stopped at +171 deg on "
                    '2026-12-22; make arm-range measures it')
#: The spot a captured piece goes to: on the table this far beyond the board's edge (m).
CAPTURE_OUT = 0.045
#: The next captured piece goes this far from the ones already put down there (m): room for the
#: open jaws round it. 2026-12-25: every one went to the same spot, onto the one before.
CAPTURE_APART = 0.045
#: A piece put down off the board is taken to stand up to this far from where it was meant to (m).
CAPTURE_OFF = 0.006
#: The spots after the first are this far from the pan axis (m): nearer, the folded arm sweeps.
CAPTURE_REACH = (0.20, 0.33)
#: How many free spots are tried for one move, nearest the first spot first.
CAPTURE_TRIES = 4
#: A correction by hand: the jaw is sent on until it is this near where it was asked (mm), so many times.
HAND_KEEP_MM = 0.7
HAND_TRIES = 3
#: What the aim learns from a place put right by hand, against one look of the camera's: as much. (4 until 2026-12-27.)
HAND_WEIGHT = 1.0
#: From a pick put right by hand: a quarter. The jaws close on a piece as well 4 mm off either way, so where a person
#: leaves them says little of where the arm goes. 2026-12-27, the first five, all of the king: 5 to 12 mm from
#: where the camera then saw it; learned as four looks, the one on f5 (20:49) aimed the next, on e4, 15 mm
#: aside, where no way down was clear. The camera's own look down there counts as ever. One lined up from above
#: is learned from only where the camera then saw neither the piece nor the board.
HAND_PICK_WEIGHT = 0.25
#: The board's edge: the squares, then a 1 inch border and a 0.2 inch inlay strip.
BORDER = 0.0254 + 0.2 * 0.0254


def stamp():
    return datetime.datetime.now().strftime('%Y-%m-%d_%H%M%S')


LINE_NAMES = {(1, 1): 'diagonal toward h8', (-1, 1): 'diagonal toward a8',
              (-1, -1): 'diagonal toward a1', (1, -1): 'diagonal toward h1',
              (1, 0): 'along the rank toward h', (-1, 0): 'along the rank toward a',
              (0, 1): 'along the file toward 8', (0, -1): 'along the file toward 1'}


def line_angle(line):
    return math.atan2(line[1], line[0])


#: The board lines, either way along them.
LINE_KINDS = {(1, 1): 'the a1-h8 diagonal', (-1, -1): 'the a1-h8 diagonal',
              (-1, 1): 'the a8-h1 diagonal', (1, -1): 'the a8-h1 diagonal',
              (1, 0): 'the rank', (-1, 0): 'the rank', (0, 1): 'the file', (0, -1): 'the file'}


def line_name(line):
    """A closing line in words; one of `across`'s by the board line nearest it."""
    key = tuple(line)
    if key in LINE_NAMES:
        return LINE_NAMES[key]
    near = min(LINES, key=lambda ln: abs(pp.wrap(line_angle(ln) - line_angle(key))))
    off = math.degrees(abs(pp.wrap(line_angle(near) - line_angle(key))))
    side = '' if key[0] > 0 or (key[0] == 0 and key[1] > 0) else ', the other way'
    return f"across the arm's reach ({off:.0f} deg off {LINE_KINDS[near]}{side})"


# ------------------------------------------------------------------ the jaws

class Jaws:
    """
    The moving jaw from its mesh: how far it opens at a joint angle, and
    the angle that opens it to a gap. Upstream's mesh has the jaws 16 mm
    apart at its zero; this arm's calibration put zero where the jaws
    touch (2026-12-08). `zero` is the mesh's angle at which they touch,
    so mesh angle = this arm's angle + zero.
    """

    def __init__(self, kc, tool_in_link):
        self.kc = kc
        j = kc.joints['moving_jaw_so101_v1_link']
        self.link_to_jaw = keep_clear._frame(j['xyz'], j['rpy'])
        self.axis = j['axis']
        self.into_tool = np.linalg.inv(tool_in_link)
        self.points = kc.points['moving_jaw_so101_v1_link']
        self.angles = {}         # angle_for's answers: asked the same few again and again as a move is planned
        self.zero = 0.0
        lo, hi = -0.6, 0.3
        for _ in range(40):
            mid = (lo + hi) / 2
            if self._gap_at_mesh(mid) > 0:
                hi = mid
            else:
                lo = mid
        self.zero = (lo + hi) / 2

    def _gap_at_mesh(self, mesh_angle, z=PINCH_Z):
        m = self.into_tool @ self.link_to_jaw @ keep_clear._about(self.axis, mesh_angle)
        p = keep_clear._move(m, self.points)
        band = p[(np.abs(p[:, 2] - z) < 0.004) & (np.abs(p[:, 1]) < 0.008)]
        if not len(band):
            return math.inf
        return FIXED_FACE - float(band[:, 0].max())

    def gap(self, angle, z=PINCH_Z):
        """m between the jaws' faces at this arm's jaw angle, at height z in the tool frame."""
        return self._gap_at_mesh(angle + self.zero, z)

    def angle_for(self, gap, z=PINCH_Z):
        """The jaw angle (this arm's) that opens the jaws `gap` apart at z."""
        if (gap, z) in self.angles:
            return self.angles[gap, z]
        lo, hi = 0.0, 1.4
        if self.gap(hi, z) < gap:
            raise kin.Unreachable(f'the jaw does not open {gap * 1000:.0f} mm')
        for _ in range(40):
            mid = (lo + hi) / 2
            if self.gap(mid, z) >= gap:
                hi = mid
            else:
                lo = mid
        self.angles[gap, z] = hi
        return hi


# ------------------------------------------------------------------ planning


def until_there(missed, x):
    """The joints `x` turned until `missed(x)`, how far they are off (m), is nothing (Newton's steps), or None."""
    x = np.asarray(x, float)
    for _ in range(30):
        miss = missed(x)
        if np.linalg.norm(miss) < 1e-4:
            return x
        slope = np.stack([(miss - missed(x + dx)) / 1e-4 for dx in np.eye(len(x)) * 1e-4], axis=1)
        x = x + np.clip(np.linalg.lstsq(slope, miss, rcond=None)[0], -0.2, 0.2)
    return None


class Grips:
    """
    What pick_place.Arm needs to hold chess pieces: the grip point moved
    with the piece's width, the jaws' opening, the gripper and its mount
    against the pieces nearby and the board, and the keep_clear rule.
    """

    def _apply_range_map(self):
        """
        The range map's narrowing (so101_bus), and the wrist roll kept to ROLL_SAFE_DEG unless the
        range map in use was made since ROLL_MEASURED_SINCE by a run that found where the roll
        ends going up: held by its cable or a stop, or free to the end of its range. Not an end
        kept from an older map, nor a sweep that went weak or met the servo's stored limit (the
        range beyond untested). Returns what was narrowed.
        """
        narrowed = super()._apply_range_map()
        _, record = bus.latest_range_map(self.profile, self.cal)
        high = (((record or {}).get('found') or {}).get('wrist_roll') or {}).get('high')
        if (high and 'carried_from' not in high and str(record.get('date', '')) >= ROLL_MEASURED_SINCE
                and (high.get('kind') in ('cable', 'stop') or high.get('note') == 'end of range')):
            return narrowed
        n = 'wrist_roll'
        lo = max(self.lower[n], math.radians(ROLL_SAFE_DEG[0]))
        hi = min(self.upper[n], math.radians(ROLL_SAFE_DEG[1]))
        if (lo, hi) != (self.lower[n], self.upper[n]):
            self.lower[n], self.upper[n] = lo, hi
            narrowed[n] = (lo, hi, ROLL_SAFE_SOURCE)
        return narrowed

    def _check_margin(self, q):
        n, rad = 'wrist_roll', q.get('wrist_roll')
        safe = (getattr(self, 'setup_limits', None) or {}).get(n, (None, None, None))[2] == ROLL_SAFE_SOURCE
        if safe and rad is not None and not self.lower[n] <= rad <= self.upper[n]:
            raise kin.Unreachable(f'the wrist would roll to {math.degrees(rad):+.0f} deg, past the '
                                  f'{math.degrees(self.lower[n]):+.0f}..{math.degrees(self.upper[n]):+.0f} '
                                  'deg it is kept to (ROLL_SAFE_DEG)')
        return super()._check_margin(q)

    def _chess_setup(self):
        self.kc = keep_clear.KeepClear.from_profile(self.profile, root=ROOT)
        if self.kc is None:
            raise SystemExit('the profile has no keep_clear rule: is the wrist camera mount fitted?')
        tool_joint = next(j for j in self.kc.joints.values() if j['child'] == self.tool)
        self.jaws = Jaws(self.kc, keep_clear._frame(tool_joint['xyz'], tool_joint['rpy']))
        self.grip_offset = np.array(pp.PINCH, float)
        self._chains = {}
        # The gripper's points, thinned: a check against the pieces wants
        # millimetres, not the keep_clear rule's half-cell spacing.
        self.coarse = {}
        for link, pts in self.kc.points.items():
            _, keep = np.unique(np.floor(pts / COARSE).astype(np.int64), axis=0, return_index=True)
            self.coarse[link] = pts[np.sort(keep)]

    def use_grip(self, offset):
        """Plan with the grip point at `offset` in the tool frame (m) instead of the pinch."""
        offset = tuple(round(float(v), 6) for v in offset)
        if offset not in self._chains:
            parents = dict(self.pinch_parents)
            parents['pinch_point'] = dict(parents['pinch_point'],
                                          origin={'xyz': list(offset), 'rpy': [0.0, 0.0, 0.0]})
            chain = kin.Chain(parents, target='pinch_point', base=self.base)
            chain.lower, chain.upper = self.chain.lower.copy(), self.chain.upper.copy()
            self._chains[offset] = (parents, chain)
        self.pinch_parents, self.pinch_chain = self._chains[offset]
        self.grip_offset = np.array(offset)

    def pinch_at(self, q):
        pose = self.pose(q)
        return pose[:3, 3] + pose[:3, :3] @ self.grip_offset

    # -- the gripper as points
    def gripper_points(self, q, jaw, coarse=True):
        """The gripper, its mount and camera, and the moving jaw at `jaw` (this arm's angle), base frame."""
        qm = {n: q[n] for n in self.arm_joints}
        qm[self.gripper] = jaw + self.jaws.zero
        frames = self.kc.frames(qm)
        points = self.coarse if coarse else self.kc.points
        return np.vstack([keep_clear._move(frames[link], pts) for link, pts in points.items()])

    def held_points(self, q, sizes, up):
        """A held piece as points: rings of its base's radius, bottom to top, hanging from the grip."""
        pose = self.pose(q)
        grip = pose[:3, 3] + pose[:3, :3] @ np.array(grip_offset(sizes, True))
        bottom = grip - up * sizes['grip_height_mm'] / 1000
        side = np.cross(up, (1.0, 0.0, 0.0) if abs(up[0]) < 0.9 else (0.0, 1.0, 0.0))
        side /= np.linalg.norm(side)
        other = np.cross(up, side)
        turns = np.linspace(0, 2 * math.pi, 16, endpoint=False)
        ring = np.outer(np.cos(turns), side) + np.outer(np.sin(turns), other)
        base_h = min(sizes['base_height_mm'], sizes['height_mm']) / 1000
        rings = [bottom + up * h + ring * sizes['base_mm'] / 2000 for h in np.linspace(0.0, base_h, 3)]
        rings += [bottom + up * h + ring * sizes['body_mm'] / 2000
                  for h in np.linspace(base_h, sizes['height_mm'] / 1000, 5)]
        return np.vstack(rings)

    def clearance(self, q, jaw, plane, obstacles, held=None):
        """
        [(gap m, what)]: the gripper at q over the plane (point, up) it
        works over, and the gripper and the piece it holds (`held`, its
        sizes) against each obstacle (centre on the plane, radius, height,
        name: a piece standing there). Negative is inside. The held piece
        is not checked against the plane: it is set down on it.
        """
        pts = self.gripper_points(q, jaw)
        point, up = plane
        out = [(float(((pts - point) @ up).min()), 'the board')]
        if held is not None:
            pts = np.vstack([pts, self.held_points(q, held, up)])
        standing = [o for o in obstacles if not isinstance(o, Block)]
        if standing:
            # All of them at once, seen from above: every leg of every plan asks this, and it takes half the time.
            side = np.cross(up, (1.0, 0.0, 0.0) if abs(up[0]) < 0.9 else (0.0, 1.0, 0.0))
            side /= np.linalg.norm(side)
            seen = np.column_stack([side, np.cross(up, side), up])
            at = np.array([o[0] for o in standing], float) @ seen
            radius, low, high = np.array([o[1:4] for o in standing], float).T[:, :, None]
            x, y, h = (pts @ seen).T[:, None, :] - at.T[:, :, None]
            across = np.sqrt(x * x + y * y) - radius
            off = np.maximum(np.maximum(h - high, low - h), 0.0)
            beside = np.maximum(across, 0.0)
            gaps = iter(np.where(off > 0, np.sqrt(beside * beside + off * off), across).min(axis=1))
        for obstacle in obstacles:
            block = isinstance(obstacle, Block)
            out.append((obstacle.gap(pts), obstacle.name) if block else (float(next(gaps)), obstacle[4]))
        return out

    @staticmethod
    def too_close(gaps):
        """The first gap under its limit (the board BOARD_CLEAR, a piece CLEAR_MIN), or None."""
        for gap, what in gaps:
            if gap < (BOARD_CLEAR if what == 'the board' else CLEAR_MIN):
                return gap, what
        return None

    def leg_clearance(self, name, qa, qb, jaw, plane, obstacles, held=None):
        """Refuse a leg along which the gripper, or what it holds, comes too near a piece or the board."""
        a, b = np.array(self.arm_q(qa)), np.array(self.arm_q(qb))
        worst = math.inf
        for s in np.linspace(0.0, 1.0, LEG_CHECKS):
            q = dict(zip(self.arm_joints, a + s * (b - a)))
            gaps = self.clearance(q, jaw, plane, obstacles, held)
            bad = self.too_close(gaps)
            if bad:
                raise PlanError(f'{name}: the gripper{" or the piece it holds" if held else ""} comes '
                                f'{bad[0] * 1000:.0f} mm from {bad[1]}')
            worst = min([worst] + [g for g, w in gaps if w != 'the board'])
        return worst

    def exit_leg(self, rest, tuck, board, margin=0.01):
        """
        Out of the folded rest, and back into it: the jaw only rises
        (never more than 5 mm below where it rests), no joint near the
        table, and while any part of the gripper is lower than LOW_JAW
        over the board, it stays `margin` outside the board's edge (the
        rest itself only off the board). The arm rests with its jaw low in
        front of it; turned to the side, the board is clear of it.
        """
        self.check_servo_limits('out of the rest', tuck)
        a, b = np.array(self.arm_q(rest)), np.array(self.arm_q(tuck))
        z0 = self.tool_at(rest)[2]
        for s in np.linspace(0.0, 1.0, LEG_SAMPLES):
            edge = 4 + (BORDER + (margin if s > 0 else 0.0)) / board.square
            q = dict(zip(self.arm_joints, a + s * (b - a)))
            frames = self.chain._origins(a + s * (b - a))
            if frames[-1][2, 3] < z0 - 0.005:
                raise PlanError(f'out of the rest: the jaw dips to {frames[-1][2, 3] * 1000:.0f} mm')
            if min(f[2, 3] for f in frames[2:-1]) < pp.FLOOR:
                raise PlanError('out of the rest: a joint passes too near the table')
            pts = self.gripper_points(q, rest[self.gripper])
            d = pts - board.centre
            h = d @ board.up
            low = h < pp.LOW_JAW
            if low.any():
                f = np.abs(d[low] @ board.file_axis) / board.square
                r = np.abs(d[low] @ board.rank_axis) / board.square
                if np.any((f < edge) & (r < edge)):
                    raise PlanError('out of the rest: the jaw would pass low over the board. Fold the '
                                    'arm to its rest turned to the side, away from the board')

    def low_over_board(self, q, jaw, board, margin=0.01):
        """How far inside the board's outline (+ margin) the gripper's low part is, m (<= 0: outside)."""
        edge = (4 * board.square + BORDER + margin)
        d = self.gripper_points(q, jaw) - board.centre
        low = (d @ board.up) < pp.LOW_JAW
        if not low.any():
            return -math.inf
        f = edge - np.abs(d[low] @ board.file_axis)
        r = edge - np.abs(d[low] @ board.rank_axis)
        return float(np.minimum(f, r).max())

    def turn_aside_leg(self, rest, turned, board):
        """
        The fold turned on its pan alone, under power, before it rises: the
        jaw keeps its height, and its low part only ever gets farther from
        the board, ending outside it.
        """
        self.check_servo_limits('turning aside', turned)
        jaw = rest[self.gripper]
        before = self.low_over_board(rest, jaw, board)
        for s in np.linspace(0.0, 1.0, LEG_SAMPLES)[1:]:
            q = dict(rest, shoulder_pan=rest['shoulder_pan'] + s * (turned['shoulder_pan'] - rest['shoulder_pan']))
            inside = self.low_over_board(q, jaw, board)
            if inside > max(before, 0.0) + 1e-4:
                raise PlanError('turning aside: the jaw would swing low over the board')
            before = inside
        if before > 0:
            raise PlanError('turning aside: the jaw would still be over the board')
        self.keep_clear_leg('turning aside (folded)', rest, turned, jaw)

    def with_jaw(self, q, jaw):
        """q with the jaw `jaw` rad open (from closed), as keep_clear takes it."""
        out = {n: q[n] for n in self.arm_joints}
        out[self.gripper] = jaw + self.jaws.zero
        return out

    def mount_touches(self, q, jaw):
        """The links the camera mount comes within keep_clear's reach of at q, in words ('' if none)."""
        return ', '.join(keep_clear.plain(k) for k in self.kc.touching(self.with_jaw(q, jaw)))

    def keep_clear_leg(self, name, qa, qb, jaw):
        """Refuse a leg along which the mount comes nearer the arm than where it starts."""
        a, b = self.with_jaw(qa, jaw), self.with_jaw(qb, jaw)
        start = self.kc.hits(a)
        for s in np.linspace(0.0, 1.0, KEEP_CLEAR_SAMPLES)[1:]:
            q = {n: a[n] + s * (b[n] - a[n]) for n in a}
            if self.kc.refuses(a, q):
                touching = self.kc.touching(q)
                raise PlanError(f'{name}: the camera mount would come within '
                                f'{self.kc.cell * 1000:.0f} mm of the '
                                f'{", ".join(keep_clear.plain(k) for k in touching)} '
                                f'({self.kc.hits(q)} points, {start} where it starts)')

    # -- grips
    def quick_solve(self, xyz, seed, pointing, grip=True):
        """
        A solve from `seed` alone, no restarts: the grip point (or the tool
        frame) at `xyz`. Fails fast where pick_place's solves would try
        thirty other starts; the first solve of each tilt is a full one.
        """
        parents, chain, frame = ((self.pinch_parents, self.pinch_chain, 'pinch_point') if grip
                                 else (self.urdf, self.chain, self.tool))
        q = kin.solve(parents, tuple(float(v) for v in xyz), pointing=pointing, target=frame,
                      base=self.base, seed=self._seed(seed), tolerance=5e-4,
                      angle_tolerance=math.radians(1.5), chain=chain, restarts=())
        self._check_margin(q)
        if grip and np.linalg.norm(self.pinch_at(q) - np.asarray(xyz, float)) > 0.001:
            raise kin.Unreachable('the grip point misses its target')
        return q

    def raised(self, q, up, lean=0.0):
        """
        q with the jaw `up` m higher, straight above where it is, and leaned out by `lean` rad more: the
        pan and the roll as they are, only the three joints between them turned (their axes are
        parallel: the lean is in their sum). Raises kin.Unreachable.
        """
        three = ('shoulder_lift', 'elbow_flex', 'wrist_flex')
        total = sum(q[n] for n in three) - lean
        goal = self.tool_at(q) + (0.0, 0.0, up)
        out = goal[:2] - pan_axis()[:2]
        out = np.append(out / np.linalg.norm(out), 0.0)

        def at(x):
            return {**q, **dict(zip(three, (x[0], x[1], total - x[0] - x[1])))}

        def missed(x):
            d = goal - self.tool_at(at(x))
            return np.array([d @ out, d[2]])
        x = until_there(missed, [q[n] for n in three[:2]])
        if x is None:
            raise kin.Unreachable(f'{up * 1000:.0f} mm straight up is out of reach')
        self._check_margin({n: at(x)[n] for n in self.arm_joints})
        return at(x)

    def camera_above(self, eye, point, up, height, row, seed):
        """
        `seed` with the pan and the three joints between it and the roll turned to put the wrist camera
        (`eye`) `height` m straight above `point`, that at `row` of its picture. Raises kin.Unreachable.
        """
        free = ('shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex')
        goal, angle = point + height * up, math.atan2(row - eye.k[1, 2], eye.k[1, 1])

        def at(x):
            return {**seed, **dict(zip(free, x))}

        def missed(x):
            camera = eye.camera_in_base(at(x))
            down = -up @ camera[:3, :3]             # straight down, as the camera sees it: in front of it
            return np.append(goal - camera[:3, 3], 0.2 * (angle - math.atan2(down[1], down[2])))
        x = until_there(missed, [seed[n] for n in free])
        if x is None:
            raise kin.Unreachable(f'the camera cannot be {height * 1000:.0f} mm straight above there')
        self._check_margin({n: at(x)[n] for n in self.arm_joints})
        return at(x)

    def roll_to(self, q, target, pointing, direction):
        """
        q with the wrist rolled so the jaws close toward `direction`, the
        grip point kept on `target`; the closest of the rolls in range
        (the same line can be a full turn apart), or None. The grip point
        is within a few millimetres of the roll axis, so a roll turns the
        jaws about it nearly one for one; two corrections are plenty.
        """
        best = None
        error = pp.wrap(direction - self.jaw_direction(q))
        for k in (0, 1, -1):
            roll = q['wrist_roll'] + error + 2 * math.pi * k
            if not self.lower['wrist_roll'] <= roll <= self.upper['wrist_roll']:
                continue
            cur = dict(q, wrist_roll=roll)
            for _ in range(3):
                try:
                    cur = self.quick_solve(target, cur, pointing)
                except kin.Unreachable:
                    cur = None
                    break
                left = pp.wrap(direction - self.jaw_direction(cur))
                if abs(left) < math.radians(2):
                    break
                roll = cur['wrist_roll'] + left
                if not self.lower['wrist_roll'] <= roll <= self.upper['wrist_roll']:
                    break
                cur = dict(cur, wrist_roll=roll)
            if cur is not None and (best is None or self.misalign(cur, direction)
                                    < self.misalign(best, direction)):
                best = cur
        return best

    def solve_any_roll(self, target, seed, pointing):
        """
        solve_pinch with the wrist roll anywhere its URDF range allows: plan_grips only starts
        from it, rolling the jaws round to each line within the range this setup allows
        (roll_to). Kept to that range here, a solve that came out rolled past it (ROLL_SAFE_DEG)
        lost every line at that lean, the ones well inside it too.
        """
        n = 'wrist_roll'
        kept = self.lower[n], self.upper[n]
        self.lower[n], self.upper[n] = self.urdf_lower[n], self.urdf_upper[n]
        try:
            return self.solve_pinch(target, seed, pointing)
        finally:
            self.lower[n], self.upper[n] = kept

    def plan_grips(self, target, directions, offset, rise, seed=None, tilts=GRIP_TILTS):
        """
        Joint angles putting the grip point (`offset`, tool frame) at
        `target`, for each of `directions` (radians in the table: the
        tool's x axis, from the piece toward the fixed jaw) within JAW_TURN,
        and the pose `rise` m straight above. The jaw's `tilts` are tried from
        straight down, each solved once and then rolled round to every line still
        wanting one. Returns ({index: [{'tilt', 'pinch', 'hover', 'misalign',
        'edge'}]}, why the last one failed): for each the grip that leans least and is not at the
        'edge' of the arm's reach (can_be_moved), unless that takes REACH_LEAN more; and the one
        that leans least of all, where that is at the edge.
        """
        self.use_grip(offset)
        target = np.asarray(target, float)
        found, edge, last = {}, {}, None
        for tilt in tilts:
            wanted = [i for i in range(len(directions)) if i not in found
                      and not (i in edge and tilt > edge[i]['tilt'] + REACH_LEAN)]
            if not wanted:
                break
            pointing, moves = self.pointing(target, tilt), None
            try:
                first = self.solve_any_roll(target, seed, pointing)
            except kin.Unreachable as exc:
                last = exc
                continue
            for i in wanted:
                q = self.roll_to(first, target, pointing, directions[i])
                if q is None or self.misalign(q, directions[i]) > JAW_TURN:
                    last = f'the wrist cannot roll the jaws onto that line at {tilt} deg'
                    continue
                try:
                    hover = self.quick_solve(self.tool_at(q) + (0.0, 0.0, rise), q, pointing, grip=False)
                except kin.Unreachable as exc:
                    last = f'straight up {rise * 1000:.0f} mm: {exc}'
                    continue
                if abs(hover['wrist_roll'] - q['wrist_roll']) > 0.5:
                    last = 'the wrist would spin on the way down'
                    continue
                if moves is None:                     # the same for every line: only the wrist rolls
                    moves = self.can_be_moved(hover, pointing)
                grip = {'tilt': tilt, 'pinch': q, 'hover': hover, 'misalign': self.misalign(q, directions[i]),
                        'edge': not moves}
                if moves:
                    found[i] = grip
                else:
                    edge.setdefault(i, grip)
        return {i: [g[i] for g in (found, edge) if i in g] for i in {**found, **edge}}, last

    def can_be_moved(self, hover, pointing):
        """Whether the jaw can go REACH_ROOM further out, and in, from over a grip, pointing as it does."""
        at = self.tool_at(hover)
        out = at[:2] - pan_axis()[:2]
        out = np.append(out / np.linalg.norm(out), 0.0)
        try:
            for room in REACH_ROOM:
                self.quick_solve(at + out * room, hover, pointing, grip=False)
        except kin.Unreachable:
            return False
        return True

    def plan_grip(self, target, direction, offset, rise, seed=None):
        """One line's grip (plan_grips); raises kin.Unreachable."""
        found, last = self.plan_grips(target, [direction], offset, rise, seed)
        if 0 not in found:
            raise kin.Unreachable(f'no grip with the jaw leaning up to {GRIP_TILTS[-1]} deg'
                                  + (f' ({last})' if last else ''))
        return found[0][0]


class Planner(Grips, pp.Arm):
    """
    pick_place.Arm's planning with no arm plugged in: the same profile,
    kinematics, limits and range map; the servos' own limits from the
    range map's record of them.
    """

    def __init__(self):  # noqa: PLW0231  (pp.Arm's __init__ opens the port)
        profile = bus.load_profile()
        self.profile = profile
        self.arm_joints = profile['arm']['joints']
        self.gripper = profile['gripper']['joint']
        self.names = self.arm_joints + [self.gripper]
        self.cal = profile['joints']
        self.tool = profile['arm']['tool_frame']
        self.base = profile['arm']['base_frame']
        self.urdf = bus.arm_urdf(bus.URDF.read_text(), self.cal)
        self.chain = kin.Chain(self.urdf, target=self.tool, base=self.base)
        self._kinematics()
        limits = kin.joint_limits(self.urdf)
        self.lower = {n: limits[n][0] + bus.MARGIN for n in self.names}
        self.upper = {n: limits[n][1] - bus.MARGIN for n in self.names}
        self.urdf_lower, self.urdf_upper = dict(self.lower), dict(self.upper)
        self.setup_limits = self._apply_range_map()
        _, record = bus.latest_range_map(profile, self.cal)
        stored = (record or {}).get('servo_limits') or {}
        self._stored = {n: tuple(stored.get(n, (0, 0))) for n in self.names}
        self.open_rad = profile['gripper']['open']
        self.closed_rad = profile['gripper']['closed']
        self.armed = False

    def _kinematics(self):
        super()._kinematics()
        self._chess_setup()

    def torque_state(self):
        return {}                # no servos: it holds nothing up


class ChessArm(Grips, pp.Arm):
    """The arm on its bus (pick_place.Arm), holding chess pieces."""

    def _kinematics(self):
        super()._kinematics()
        self._chess_setup()

    def jaw_blocked(self):
        """Whether something in the jaw keeps it from closing as far as it is told to."""
        n = self.gripper
        told = self.to_rad(n, self.read(self.cal[n]['id'], bus.REG_GOAL, 2))
        now = self.positions()[n]
        return now > self.closed_rad + pp.HELD_MIN and now - told > JAW_BLOCKED


# ------------------------------------------------------------------ a move, planned

def tip_floor(sizes):
    """How high over the board the fingertips stay for this piece, m: over its base."""
    if sizes['base_mm'] > sizes['grip_width_mm']:
        return min(sizes['base_height_mm'], sizes['height_mm']) / 1000 + BASE_CLEAR
    return TIP_CLEAR


#: Pieces whose top is a ball (the pawn's head, `body_mm` across). A grip moved up onto it goes to
#: the ball's middle, its widest: below it the jaws squeeze the ball up and out. 2026-12-21 17:36
#: the pawn's grip, 10 mm up at its neck as measured, was moved up to 18 mm, the lower half of its
#: 10 mm head on a 25 mm pawn: it hung tilted in the jaw by its head and flew out on the way.
BALL_TOPS = ('pawn',)


def grip_pieces(record):
    """
    The pieces as the jaws hold them: a grip lower than the fingertips can
    reach without touching the base is moved up to the lowest that can (on
    a ball-shaped top, BALL_TOPS, to the ball's middle if that is higher),
    and its width is then the piece's widest part above the base (across a
    piece held along one line, the given width). The rest unchanged.
    """
    out = dict(record, pieces={})
    for name, s in record['pieces'].items():
        s = dict(s)
        lowest = (tip_floor(s) + TIP_HOLD) * 1000
        if s['grip_height_mm'] < lowest:
            s['given_grip_mm'] = [s['grip_height_mm'], s['grip_width_mm']]
            s['grip_height_mm'] = round(min(lowest, s['height_mm'] - 2), 1)
            if name in BALL_TOPS:
                s['grip_height_mm'] = round(max(s['grip_height_mm'], s['height_mm'] - s['body_mm'] / 2), 1)
            if not s.get('close_along'):
                s['grip_width_mm'] = max(s['grip_width_mm'], s.get('body_mm', s['grip_width_mm']))
        out['pieces'][name] = s
    return out


def load_pieces(path=None):
    return grip_pieces(cb.load_pieces(path) if path else cb.load_pieces())


def grip_offset(sizes, held, gap=GAP_FIXED):
    """
    The grip point in the tool frame for a piece: half its grip width from
    the fixed jaw's face (plus `gap` before it is pushed there), and
    PINCH_Z up the jaw, or lower for a low grip, so the fingertips stay
    clear of the board and the piece's base (tip_floor).
    """
    width = sizes['grip_width_mm'] / 1000
    height = sizes['grip_height_mm'] / 1000
    floor = tip_floor(sizes) if 'base_mm' in sizes else TIP_CLEAR
    # The fingertips are TIP_Z - z further down the jaw than the grip point.
    z = max(PINCH_Z, TIP_Z + floor - height)
    if z > TIP_Z - 0.003:
        raise kin.Unreachable(f'held {height * 1000:.0f} mm up, only the jaws\' very tips would '
                              'hold it: hold it higher')
    x = FIXED_FACE - width / 2 - (0.0 if held else gap)
    return (x, 0.0, z)


def step_grip(p, which):
    """Where step p's piece is between the jaws, in the tool frame: picked, as far from the fixed one as planned."""
    return grip_offset(p['sizes'], which == 'place', p['pick'].get('gap', GAP_FIXED))


def across(board, point):
    """
    The two closing lines square to the arm's reach at `point`, in board
    steps (along files, along ranks): leaning out along its reach, the
    arm keeps the jaws' faces upright on these, and on no other line.
    """
    r = np.asarray(point, float)[:2] - pan_axis()
    f, k = float(r @ board.file_axis[:2]), float(r @ board.rank_axis[:2])
    n = math.hypot(f, k)
    if n < 1e-6:
        return []
    t = (round(-k / n, 3), round(f / n, 3))
    return [t, (-t[0], -t[1])]


def line_direction(board, line):
    """A closing line on the board as an angle in the base frame's table."""
    v = line[0] * board.file_axis + line[1] * board.rank_axis
    return math.atan2(v[1], v[0])


def obstacles(board, pieces, position, near=None, reach=2):
    """
    The pieces standing on the board (within `reach` squares of `near`,
    if given), each as two cylinders: its base, then its body up to its
    top. (centre on the board, radius, from, to (m over the board), name).
    Without `near`, also the captured pieces standing on the table (pieces['put_off']).
    """
    out = [] if near else standing_off(pieces)
    chosen = cb.neighbours(position, near, reach) if near else position
    for sq, letter in chosen.items():
        s = cb.piece_sizes(pieces, letter)
        name = f'the {cb.NAMES[letter.lower()]} on {sq}'
        c = board.centre_of(sq)
        base_h = min(s['base_height_mm'], s['height_mm']) / 1000
        out.append((c, s['base_mm'] / 2000, 0.0, base_h, name))
        out.append((c, s['body_mm'] / 2000, base_h, s['height_mm'] / 1000, name))
    return out


def ground(board, pieces, square):
    """
    What the jaws work over at `square`, (point, up), and what else is in their way there: on the board its
    top, and nothing; at a spot beside it (cb.SPOTS) the table, and the board's own side.
    """
    if square in cb.SPOTS:
        return (board.centre_of(square), board.up), board_block(board, pieces)
    return (board.centre, board.up), []


def standing_off(pieces):
    """The captured pieces standing on the table beside the board, as `obstacles` gives those on it."""
    out = []
    for point, up, letter in pieces.get('put_off', []):
        s = cb.piece_sizes(pieces, letter)
        # As tall and as wide as it is, and as far off as it may stand.
        wide = max(s['base_mm'], s['body_mm']) / 2000 + CAPTURE_OFF
        out.append((np.asarray(point, float), wide, 0.0, s['height_mm'] / 1000,
                    f'the captured {cb.NAMES[letter.lower()]} put down before'))
    return out


class Block:
    """
    The board itself as a solid: its outline (squares and border), from
    the table up to its playing surface. Beside a thick board the jaws
    work below its top, putting a captured piece down on the table.
    """

    def __init__(self, board, thickness):
        self.board, self.thickness = board, thickness
        self.half = 4 * board.square + BORDER
        self.name = "the board's edge"

    def gap(self, pts):
        """The least distance of `pts` from the block, m (negative inside)."""
        b = self.board
        d = pts - b.centre
        q = np.stack([np.abs(d @ b.file_axis) - self.half, np.abs(d @ b.rank_axis) - self.half,
                      np.abs(d @ b.up + self.thickness / 2) - self.thickness / 2], axis=1)
        outside = np.linalg.norm(np.maximum(q, 0.0), axis=1)
        inside = np.minimum(q.max(axis=1), 0.0)
        return float((outside + inside).min())


def board_block(board, pieces):
    """[the board as a Block], or [] for a board as thin as a sheet."""
    thickness = pieces.get('board_thickness_mm', 0) / 1000
    return [Block(board, thickness)] if thickness > 0 else []


def tallest(pieces, position):
    return max((cb.piece_sizes(pieces, p)['height_mm'] / 1000 for p in position.values()), default=0.0)


def carry_rise(board, pieces, occupied, a, b, sizes):
    """
    How far to lift a piece straight up before carrying it from point a to
    point b: its bottom CARRY_CLEAR over every piece its way passes near
    (closer than the two pieces' radii and 10 mm, and closer than where it
    starts or ends: a piece beside a or b is passed going up or down,
    not across), and at least MIN_RISE. The legs are checked against
    every piece after, and the lift raised if one fails.
    """
    pa, pb = (np.array(board.local(p)[:2]) * board.square for p in (a, b))
    seg = pb - pa
    tall = 0.0
    for sq, letter in occupied.items():
        s = cb.piece_sizes(pieces, letter)
        c = np.array(cb.parse_square(sq), float) * board.square
        t = 0.0 if not seg.any() else float(np.clip((c - pa) @ seg / (seg @ seg), 0.0, 1.0))
        nearest = np.linalg.norm(c - (pa + t * seg))
        ends = min(np.linalg.norm(c - pa), np.linalg.norm(c - pb))
        if nearest < (s['base_mm'] + sizes['base_mm']) / 2000 + 0.010 and nearest < ends - 1e-4:
            tall = max(tall, s['height_mm'] / 1000)
    return max(MIN_RISE, tall + CARRY_CLEAR if tall else 0.0)


def face_lean(arm, q, up):
    """How far the jaws' faces lean from upright: the piece is squeezed leaning as much."""
    return math.asin(min(1.0, abs(float(arm.pose(q)[:3, 0] @ up))))


def lines_for(sizes):
    """
    The closing lines a piece may be held along, best first: all of LINES,
    or only along the rank or the file if the piece says so (a knight's
    head is thin one way: the jaws must close across it).
    """
    along = sizes.get('close_along')
    if along == 'rank':
        return ((1, 0), (-1, 0))
    if along == 'file':
        return ((0, 1), (0, -1))
    return LINES


def at_gap(arm, sizes, g, gap):
    """A pick's grip `g` with the fixed jaw `gap` from the piece's side, all else as it is. Raises kin.Unreachable."""
    if gap == g['gap']:
        return dict(g)
    pointing = tuple(arm.pose(g['pinch'])[:3, 2])
    arm.use_grip(grip_offset(sizes, False, g['gap']))
    piece = arm.pinch_at(g['pinch'])
    arm.use_grip(grip_offset(sizes, False, gap))
    pinch = arm.quick_solve(piece, g['pinch'], pointing)
    over = arm.tool_at(pinch) + (arm.tool_at(g['hover']) - arm.tool_at(g['pinch']))
    return dict(g, pinch=pinch, hover=arm.quick_solve(over, g['hover'], pointing, grip=False), gap=gap)


def room_round(arm, q, jaw, plane, others):
    """The gripper at q against what stands there: 'clear_m', its least room, 'clear_of' what, and all 'gaps'."""
    gaps = arm.clearance(q, jaw, plane, others)
    room, what = min(((gap, w) for gap, w in gaps if w != 'the board'), default=(math.inf, 'nothing'))
    return {'clear_m': room, 'clear_of': what, 'gaps': gaps}


def in_and_out(arm, sizes, g, plane, others):
    """Whether the way down to a pick's grip `g`, and up from it with the piece held, is clear of what stands there."""
    held = arm.jaws.angle_for(sizes['grip_width_mm'] / 1000, grip_offset(sizes, True)[2])
    try:
        arm.leg_clearance('down', g['hover'], g['pinch'], g['jaw'], plane, others)
        arm.leg_clearance('up', g['pinch'], g['hover'], held, plane, others, sizes)
    except PlanError:
        return False
    return True


def settled(arm, sizes, g, plane, others):
    """
    A pick's grip `g` with the fixed jaw where it has the most room, the piece it picks on one side and
    whatever stands beyond it on the other: midway between the open jaws (GAP_FIXED) unless something
    does stand there, then nearer the piece (GAPS), so near that the ways down and up are clear too: closing,
    the jaws push the piece as far as the gap toward the fixed one. With 'gap', and what room_round says.
    """
    tried = []
    for gap in GAPS:
        try:
            new = at_gap(arm, sizes, g, gap)
        except kin.Unreachable:
            continue
        new.update(room_round(arm, new['pinch'], g['jaw'], plane, others))
        if not tried and new['clear_m'] >= gap and in_and_out(arm, sizes, new, plane, others):
            return new                   # nothing beyond it is nearer than the piece itself
        tried.append(new)
    if not tried:
        return dict(g, **room_round(arm, g['pinch'], g['jaw'], plane, others))
    tried.sort(key=lambda new: -min(new['gap'], new['clear_m']))
    return next((new for new in tried if in_and_out(arm, sizes, new, plane, others)), tried[0])


def grip_rank(g):
    """For sorting grips, best first: room both sides of the fixed jaw, then the least lean, then the most room."""
    tight = 'gap' in g and min(g['gap'], g['clear_m']) < GAP_TIGHT
    return tight, g['tilt'], -min(g['clear_m'], 0.02)


def plan_grip_at(arm, board, place_point, up, sizes, others, rise, held, lines=None,
                 seed=None, table=None, every=False, roll_from=None, tilts=GRIP_TILTS, lift=0.0):
    """
    The best grip at a point (on the board, or the capture spot) over the
    closing lines: the jaws' faces upright within FACE_LEAN, no part of
    the gripper within CLEAR_MIN of another piece or BOARD_CLEAR of the
    board; carried from a wrist roll `roll_from` (rad), one the wrist
    turns no more than CARRY_TURN to, if any; then as grip_rank has them.
    Returns the plan with 'line', 'jaw' (open angle), 'clear_m',
    'clear_of', 'turn' (rad, from roll_from), and for a pick 'gap' (the
    fixed jaw's from the piece's side); with `every`, also 'options':
    every line that would do. `tilts`: how far the jaw may lean, deg; `lift`:
    a piece let go this much higher, m.
    """
    lines = [tuple(ln) for ln in (lines_for(sizes) if lines is None else lines)]
    extra = across(board, place_point)
    if sizes.get('close_along'):
        # Held across its thin side a few degrees off, the piece still fits the open jaws.
        extra = [ln for ln in extra if any(abs(pp.wrap(line_angle(ln) - line_angle(m))) <= CLOSE_TURN
                                           for m in lines_for(sizes))]
    lines += [ln for ln in extra
              if all(abs(pp.wrap(line_angle(ln) - line_angle(m))) > math.radians(2) for m in lines)]
    target = np.asarray(place_point, float) + up * (sizes['grip_height_mm'] / 1000 + (DROP + lift if held else 0.0))
    plane = (np.asarray(place_point, float), up) if table is None else table
    # Solved with the fixed jaw as far from a piece it picks as it goes at best; where no line has a grip so,
    # as near as it goes: a solve that is just inside the limits there may be just outside them here.
    for gap in (GAP_FIXED,) if held else (GAP_FIXED, GAPS[-1]):
        good, problems = grips_at(arm, board, lines, target, up, sizes, others, rise, held, gap, plane, seed, tilts)
        if good:
            break
    else:
        raise kin.Unreachable('; '.join(dict.fromkeys(problems[-3:])) or 'no closing line')
    for g in good:
        g['turn'] = 0.0 if roll_from is None else float(abs(g['hover']['wrist_roll'] - roll_from))
    best = dict(min(good, key=lambda g: (g['turn'] > CARRY_TURN, *grip_rank(g), g['turn'])))
    if every:
        best['options'] = good
    return best


def grips_at(arm, board, lines, target, up, sizes, others, rise, held, gap, plane, seed=None, tilts=GRIP_TILTS):
    """
    plan_grip_at's grips, one for each of `lines` that has one, solved with the fixed jaw `gap` from the side
    of a piece picked: (the grips, why the other lines have none).
    """
    offset = grip_offset(sizes, held, gap)
    jaw_open = arm.jaws.angle_for(sizes['grip_width_mm'] / 1000 + GAP_FIXED + GAP_MOVING, offset[2])
    found, last = arm.plan_grips(target, [line_direction(board, ln) for ln in lines], offset, rise, seed, tilts)

    def wrong(g):
        """The grip with all a plan has of it, and what is wrong with it, or None."""
        lean = face_lean(arm, g['pinch'], up)
        if lean > FACE_LEAN:
            return g, (f'the jaw leans {g["tilt"]} deg across the line, the '
                       f'piece would be held {math.degrees(lean):.0f} deg off upright')
        touches = arm.mount_touches(g['pinch'], jaw_open) or arm.mount_touches(g['hover'], jaw_open)
        if touches:
            return g, f'the camera mount would touch the {touches}'
        g.update(line=list(line), jaw=jaw_open, target=target, face_lean_deg=round(math.degrees(lean), 1))
        if held:
            g.update(room_round(arm, g['pinch'], jaw_open, plane, others))
        else:
            g = settled(arm, sizes, dict(g, gap=gap), plane, others)
        bad = arm.too_close(g.pop('gaps'))
        return g, None if not bad else f'the gripper {bad[0] * 1000:+.0f} mm from {bad[1]}'
    good, problems = [], []
    for i, line in enumerate(lines):
        why = last or 'no grip'
        for g in found.get(i, ()):
            g, why = wrong(g)
            if why is None:
                good.append(g)
                break
        if why is not None:
            problems.append(f'{line_name(line)}: {why}')
    return good, problems


def capture_spots(board, thickness):
    """
    Where a captured piece may go, on the table off the board: CAPTURE_OUT
    beyond the board's edge, opposite the middle of each side and two
    squares either way of it; the ones 11 to 33 cm from the pan axis,
    nearest 20 cm first. [(point on the table, up)].
    """
    axis = pan_axis()
    half = 4 * board.square + BORDER + CAPTURE_OUT
    out = []
    for a, b in ((board.file_axis, board.rank_axis), (board.rank_axis, board.file_axis)):
        for s in (1, -1):
            for along in (0, 2, -2):
                p = board.centre + s * half * a + along * board.square * b - board.up * thickness
                reach = math.hypot(p[0] - axis[0], p[1] - axis[1])
                if 0.11 <= reach <= 0.33:
                    out.append((abs(reach - 0.20), p))
    return [(p, board.up) for _, p in sorted(out, key=lambda o: o[0])]


#: What a plan, and its refusals, call it.
OFF_SPOT = 'the spot off the board'


def choose_capture_spot(arm, board, pieces):
    """The first capture spot the tallest piece can be put down on, straight down if any can."""
    thickness = pieces.get('board_thickness_mm', 0) / 1000
    s = max(pieces['pieces'].values(), key=lambda p: p['height_mm'])
    best = None
    for point, up in capture_spots(board, thickness):
        try:
            g = plan_grip_at(arm, board, point, up, s, board_block(board, pieces), 0.05, held=True,
                             table=(point, up))
        except kin.Unreachable:
            continue
        if best is None or g['tilt'] < best[1]:
            best = ((point, up), g['tilt'])
        if g['tilt'] == 0:
            break
    return best


def put_off_before(position, first, folder=None):
    """
    Where the arm put this game's captured pieces down, from its trials: [(point on the table, up,
    letter)], oldest first. Going back from the newest trial, a position with fewer pieces than a
    later one is of the game before. A trial from before the spot was kept (2026-12-25) put it on
    `first` (point, up), the one spot there was.
    """
    folder = TRIALS if folder is None else pathlib.Path(folder)
    letters = {name: letter for letter, name in cb.NAMES.items()}
    count, out = len(position), []
    for path in sorted(folder.glob('chess-*.yaml'), reverse=True):
        try:
            trial = yaml.safe_load(path.read_text()) or {}
            before = len(cb.parse_fen(trial['position_before']))
        except (OSError, KeyError, TypeError, AttributeError, ValueError, yaml.YAMLError):
            continue
        if before < count:
            break
        count = before
        for step in trial.get('steps') or []:
            if step.get('to') != 'off the board' or step.get('piece') not in letters:
                continue
            if step.get('put_off_mm'):
                point = np.array(step['put_off_mm'], float) / 1000
            elif step.get('placed') and first is not None:
                point = first[0]
            else:
                continue
            up = np.array([0.0, 0.0, 1.0]) if first is None else first[1]
            out.append((point, up, letters[step['piece']]))
    return out[::-1]


def free_spots(arm, board, pieces, first):
    """
    Where the next captured piece may go, `first` (point, up) if nothing stands there, else beside
    the ones put down before (pieces['put_off']): along the board's edge in a row, then rows further
    out, nearest `first` first; at most CAPTURE_TRIES that the tallest piece can be put down on.
    With none free, [`first`]: the person is asked whether it is clear.
    """
    point, up = first
    before = [np.asarray(p, float) for p, _, _ in pieces.get('put_off', [])]
    if not before:
        return [first]
    d = point - board.centre
    f, r = float(d @ board.file_axis), float(d @ board.rank_axis)
    out, along = ((board.file_axis * math.copysign(1, f), board.rank_axis) if abs(f) > abs(r) else
                  (board.rank_axis * math.copysign(1, r), board.file_axis))
    axis = pan_axis()
    spots = []
    for row in range(3):
        for k in range(-8, 9):
            p = point + CAPTURE_APART * (row * out + k * along)
            reach = math.hypot(p[0] - axis[0], p[1] - axis[1])
            if (row or k) and not CAPTURE_REACH[0] <= reach <= CAPTURE_REACH[1]:
                continue
            if all(np.linalg.norm((p - q)[:2]) >= CAPTURE_APART - 1e-6 for q in before):
                spots.append((math.hypot(row, k), p))
    tall = max(pieces['pieces'].values(), key=lambda s: s['height_mm'])
    others = board_block(board, pieces) + standing_off(pieces)
    good = []
    for _, p in sorted(spots, key=lambda s: s[0]):
        try:
            plan_grip_at(arm, board, p, up, tall, others, 0.05, held=True, table=(p, up))
        except kin.Unreachable:
            continue
        good.append((p, up))
        if len(good) == CAPTURE_TRIES:
            break
    if not good:
        say('  WARN  no free spot left beside the board for a captured piece: it goes to the first one '
            'again. Take the captured pieces off the table there')
        pieces['put_off'] = []
    return good or [first]


def on_a_spot(spots, plan):
    """plan(spot) with the first of `spots` it can be done with; a refusal not about the spot is final."""
    for n, spot in enumerate(spots):
        try:
            return plan(spot)
        except PlanError as exc:
            if n + 1 == len(spots) or OFF_SPOT not in str(exc):
                raise
            say(f'  the next spot off the board, then: {exc}')
    raise PlanError('no spot off the board to try')


def aslant(arm, pick, place):
    """How far from upright a piece gripped at `pick` hangs at `place` (two grips), rad: as far as the hand turns."""
    a, b = (arm.pose(g['pinch'])[2, :3] for g in (pick, place))         # which way is up, in the hand
    return math.acos(max(-1.0, min(1.0, float(a @ b))))


def aslant_lift(sizes, lean):
    """How much higher a piece hanging `lean` (rad) aslant is let go, its low edge then as high as a level foot, m."""
    drop = sizes['base_mm'] / 2 * math.sin(lean) - sizes['grip_height_mm'] * (1 - math.cos(lean))
    return max(0.0, drop) / 1000


def turned_from(pick, place):
    """`place` with its 'turn' (rad): how far the wrist turns to it from `pick`."""
    return dict(place, turn=float(abs(place['hover']['wrist_roll'] - pick['hover']['wrist_roll'])))


def held_level(arm, board, sizes, a, b, near_a, near_b, rise, picks, puts, place):
    """
    Two grips for a piece that would hang aslant between picks[0] and `place` (`picks`, `puts`: the grips it can be
    picked with on square a and let go with on b, best first): a pair of those, or one with the wrist at the same roll
    at both ends and the jaw leaning about as much, the piece then within ASLANT_KEEP of upright. The first with
    LEVEL_ROOM beside the pieces there; short of that the one with the most; where there is none, the least aslant.
    None with less than GAP_TIGHT, unless the two it would have had have less too. Returns the two, or None.
    """
    tight, least = grip_rank(picks[0])[0], min(GAP_TIGHT, picks[0]['clear_m'], place['clear_m'])
    point, up = board.centre_of(b), board.up
    target = point + up * (sizes['grip_height_mm'] / 1000 + DROP)
    there = {}                     # a solve over b for each lean: where the jaws close there, at its roll

    def pair(g, h):
        """(how aslant, rad; how good, m: the room up to LEVEL_ROOM; the two grips), or None if they will not do."""
        h, room = turned_from(g, h), min(g['clear_m'], h['clear_m'])
        if h['turn'] > CARRY_TURN or room < least or grip_rank(g)[0] > tight:
            return None
        return aslant(arm, g, h), min(room, LEVEL_ROOM) - (EDGE_COSTS if g['edge'] or h['edge'] else 0.0), g, h

    def line_at(tilt, roll):
        """The closing line on b with the jaw leaning `tilt` deg and the wrist at `roll`; None if out of reach."""
        if tilt not in there:
            arm.use_grip(grip_offset(sizes, True))
            try:
                there[tilt] = arm.solve_any_roll(target, place['pinch'], arm.pointing(target, tilt))
            except kin.Unreachable:
                there[tilt] = None
        q = there[tilt]
        if q is None:
            return None
        turned = arm.jaw_direction(q) + roll - q['wrist_roll']
        way = np.array([math.cos(turned), math.sin(turned), 0.0])
        line = round(float(way @ board.file_axis), 3), round(float(way @ board.rank_axis), 3)
        # A knight is held across its head, and goes on facing the way it did.
        if sizes.get('close_along') and not any(abs(pp.wrap(line_angle(line) - line_angle(m))) <= CLOSE_TURN
                                                for m in lines_for(sizes)):
            return None
        return line

    def leaning_more():
        """The picks, each leaning as little as it can; then the jaw leaning more, up to as far as at b."""
        yield picks
        for tilt in GRIP_TILTS:
            if picks[0]['tilt'] < tilt <= place['tilt']:
                try:
                    yield sorted(plan_grip_at(arm, board, board.centre_of(a), up, sizes, near_a, rise, held=False,
                                              every=True, tilts=(tilt,))['options'], key=grip_rank)
                except kin.Unreachable:
                    continue

    def at_its_roll(g):
        """The pairs with pick `g` and the wrist at its roll over b, the jaw leaning there about as much."""
        for tilt in sorted(GRIP_TILTS, key=lambda t: abs(t - g['tilt'])):
            if abs(tilt - g['tilt']) > math.degrees(ASLANT_KEEP):
                return
            line = line_at(tilt, g['hover']['wrist_roll'])
            if line is not None:
                good, _ = grips_at(arm, board, [line], target, up, sizes, near_b, rise, True, GAP_FIXED, (point, up),
                                   place['pinch'], (tilt,))
                yield from (pair(g, h) for h in good)
    had = [two for two in (pair(g, h) for g in picks for h in puts) if two is not None]
    best = None
    for two in itertools.chain(had, (two for some in leaning_more() for g in some
                                     if g['clear_m'] >= least and grip_rank(g)[0] <= tight for two in at_its_roll(g))):
        if two is not None and two[0] <= ASLANT_KEEP and (best is None or two[1] > best[1] + 0.0005):
            best = two
            if best[1] >= LEVEL_ROOM:
                break
    if best is None and had:
        best = min(had, key=lambda two: two[0])
    return None if best is None else best[2:]


def plan_step(arm, board, pieces, occupied, a, b, letter, spot, rise, level=True):
    """
    One piece from square a to square b (or the capture spot) at a given lift: both grips. Put on a square, it is held
    as upright as it stood where there are grips for it (held_level, if `level`), and the step with the grips chosen
    each by itself is kept as its 'instead'. Hanging aslant all the same, it is let go higher (aslant_lift).
    """
    sizes = cb.piece_sizes(pieces, letter)
    name = cb.NAMES[letter.lower()]
    near_a = obstacles(board, pieces, occupied, a) + ground(board, pieces, a)[1]
    try:
        pick = plan_grip_at(arm, board, board.centre_of(a), board.up, sizes, near_a, rise, held=False, every=True)
    except kin.Unreachable as exc:
        raise PlanError(f'cannot pick the {name} on {a}: {exc}') from exc
    picks = sorted(pick.pop('options'), key=grip_rank)
    picks = [pick] + [g for g in picks if g['line'] != pick['line']]
    if b == cb.CAPTURED:
        point, up = spot
        where, near_b = OFF_SPOT, board_block(board, pieces) + standing_off(pieces)
    else:
        point, up, where = board.centre_of(b), board.up, b
        near_b = obstacles(board, pieces, occupied, b)

    def put(pick, lines=None, **how):
        lines = lines or [tuple(pick['line'])] + [ln for ln in lines_for(sizes) if list(ln) != pick['line']]
        return plan_grip_at(arm, board, point, up, sizes, near_b, rise, held=True, lines=lines,
                            table=(point, up), roll_from=pick['hover']['wrist_roll'], **how)
    try:
        place = put(pick, every=True)
    except kin.Unreachable as exc:
        raise PlanError(f'cannot put the {name} down on {where}: {exc}') from exc
    puts = sorted(place.pop('options'), key=grip_rank)
    # The best grip there may need half a turn of the wrist from the best grip here: another of the
    # piece's grips, the wrist turned less from it, is taken instead (2026-12-23 e5f4 turned 220 deg).
    for g in picks[1:]:
        if place['turn'] <= CARRY_TURN:
            break
        try:
            other = put(g)
        except kin.Unreachable:
            continue
        if other['turn'] < place['turn']:
            pick, place = g, other

    def made(pick, place):
        return {'from': a, 'to': b, 'piece': letter, 'sizes': sizes, 'pick': pick, 'place': place,
                'rise_mm': round(rise * 1000), 'where': where, 'plane': (point, up),
                'aslant': aslant(arm, pick, place),
                'held_jaw': arm.jaws.angle_for(sizes['grip_width_mm'] / 1000, grip_offset(sizes, True)[2])}

    def higher(pick, place):
        """The step; its piece, if it hangs aslant, let go higher."""
        step = made(pick, place)
        if step['aslant'] <= ASLANT_KEEP:
            return step
        try:
            return made(pick, put(pick, [tuple(place['line'])], tilts=(place['tilt'],),
                                  lift=aslant_lift(sizes, step['aslant'])))
        except kin.Unreachable:
            return step                          # as low as a level one, then
    if b == cb.CAPTURED or aslant(arm, pick, place) <= ASLANT_KEEP:
        return made(pick, place)
    picks = [pick] + [g for g in picks if g['line'] != pick['line']]
    pair = held_level(arm, board, sizes, a, b, near_a, near_b, rise, picks, puts, place) if level else None
    step = higher(pick, place)
    return step if pair is None else dict(higher(*pair), instead=step)


def check_step(arm, board, pieces, occupied, p, here, tuck, board_b=None):
    """
    Every leg of one step, from `here`; along each, the gripper and the
    piece it holds against every piece standing (the one picked is off
    `occupied` already: the jaws go round it) and the surface under it.
    `board_b`: the board as the arm has it where the piece goes, if it is off there by
    another amount than where it picks (aimed): each end against the pieces round it there.
    Returns the least room any leg leaves, m.
    """
    a, b = p['from'], p['where']
    board_b = board if board_b is None else board_b
    over_board = (board.centre, board.up)
    under_b = p['plane'] if p['to'] == cb.CAPTURED else (board_b.centre, board_b.up)
    others = near_b = between = obstacles(board, pieces, occupied)
    if board_b is not board and p['to'] != cb.CAPTURED:
        near_b = obstacles(board_b, pieces, occupied)
        far = {sq for sq in occupied if np.linalg.norm(board.centre_of(sq) - board.centre_of(a))
               > np.linalg.norm(board.centre_of(sq) - board.centre_of(p['to']))}
        between = (obstacles(board, pieces, {sq: v for sq, v in occupied.items() if sq not in far})
                   + obstacles(board_b, pieces, {sq: v for sq, v in occupied.items() if sq in far}))
    # Down to the table beside a thick board, and up again: its side is in the way too.
    at_b = near_b + (board_block(board, pieces) if p['to'] == cb.CAPTURED else [])
    under_a, side = ground(board, pieces, a)
    at_a, between = others + side, between + side
    open_a, open_b = (p['pick']['jaw'], None), (p['place']['jaw'], None)
    held = (p['held_jaw'], p['sizes'])
    # Over the piece, before the jaws go down round it and once they have let go of it, they clear
    # its top: the ways there and on pass over it, not by its head (the legs straight down and up
    # leave it out). 2026-12-22 e8d8 (11:49): lifted 30 mm off the king, gripped 18 mm up and 45
    # tall, the open jaws were still by its head, 0.5 mm over its top, and the way back to the
    # upright rest was refused. Short, plan_steps lifts it higher.
    for which, square in (('pick', a), ('place', p['to'])):
        if square == cb.CAPTURED:
            continue
        on = board if which == 'pick' else board_b
        gaps = arm.clearance(p[which]['hover'], p[which]['jaw'], (on.centre, on.up),
                             obstacles(on, pieces, {square: p['piece']}))
        gap = min(g for g, w in gaps if w != 'the board')
        if gap < CLEAR_MIN:
            raise PlanError(f'over {square}: the open jaws {gap * 1000:.1f} mm from the top of the '
                            f'{cb.NAMES[p["piece"].lower()]} they '
                            + ('go down round' if which == 'pick' else 'let go of'))
    legs = [(f'-> over {a}', here, p['pick']['hover'], 'transit', open_a, over_board, others),
            (f'over {a} -> down', p['pick']['hover'], p['pick']['pinch'], 'vertical', open_a, under_a, at_a),
            (f'{a} -> up', p['pick']['pinch'], p['pick']['hover'], 'vertical', held, under_a, at_a),
            (f'over {a} -> over {b}', p['pick']['hover'], p['place']['hover'], 'transit', held, over_board, between),
            (f'over {b} -> down', p['place']['hover'], p['place']['pinch'], 'vertical', held, under_b, at_b),
            (f'{b} -> up', p['place']['pinch'], p['place']['hover'], 'vertical', open_b, under_b, at_b)]
    p['carry'] = 'straight'
    room = math.inf
    for name, qa, qb, rule, (jaw, holding), under, standing in legs:
        try:
            arm.check_leg(name, qa, qb, rule)
        except PlanError:
            if rule != 'transit' or holding is None:
                raise
            # Up by the tuck instead, as pick_place does.
            for n2, x, y in ((f'over {a} -> tuck', qa, tuck), (f'tuck -> over {b}', tuck, qb)):
                arm.check_leg(n2, x, y, 'transit')
                arm.keep_clear_leg(n2, x, y, jaw)
                room = min(room, arm.leg_clearance(n2, x, y, jaw, over_board, between, holding))
            p['carry'] = 'by the tuck'
            continue
        arm.keep_clear_leg(name, qa, qb, jaw)
        room = min(room, arm.leg_clearance(name, qa, qb, jaw, under, standing, holding))
    return room


class MoveRefused(PlanError):
    """This move cannot be made on this board from any start: another move still may."""


def steps_left(position, move, done=()):
    """
    A move's steps (chess_board.steps) but the ones made already, named by the square each
    one's piece stood on (`done`): (the steps left, the position with those made, the position after
    the move). A move stopped part way goes on where it stopped: 2026-12-23 two captures put the piece
    taken off the board, missed the piece taking it, and tried again went to lift the one already gone.
    """
    moves, after = cb.steps(position, move)
    unknown = sorted(set(done) - {a for a, _, _ in moves})
    if unknown:
        raise PlanError(f'{move} moves no piece from {", ".join(unknown)}')
    now, left = dict(position), []
    for a, b, letter in moves:
        if a not in done:
            left.append((a, b, letter))
            continue
        del now[a]
        if b != cb.CAPTURED:
            now[b] = letter
    if not left:
        raise PlanError(f'every piece of {move} has been moved already')
    return left, now, after


def inside_limits(arm, q):
    """
    Pose q with each joint a little past what its servo is set to (START_PAST at most) just inside it:
    a hand folds the arm harder than its motors do, and a servo takes no goal past its limits.
    2026-12-23 seven moves were refused for a wrist bent 1.1 and 4.3 deg too far.
    """
    out = dict(q)
    for n in arm.arm_joints:
        lo, hi = arm.stored_limits()[n]
        if hi == 0:
            continue
        ends = sorted((arm.to_rad(n, lo + 2), arm.to_rad(n, hi - 2)))
        best = min(max(q[n], ends[0]), ends[1])
        if 0 < abs(best - q[n]) <= START_PAST:
            say(f'  {n} is {math.degrees(abs(best - q[n])):.1f} deg past where its motor goes: '
                'it comes back that much first')
            out[n] = best
    return out


def left_over(arm, board, q):
    """Whether the arm holds itself over the board, where the move before was stopped part way."""
    torque = arm.torque_state()
    if not torque or not all(torque.values()):
        return False                 # limp, it leans on something or a hand has it: to be folded first
    pts = arm.gripper_points(q, q[arm.gripper]) - board.centre
    edge = 4 * board.square + BORDER
    return bool(np.any((np.abs(pts @ board.file_axis) < edge) & (np.abs(pts @ board.rank_axis) < edge)))


def past_pieces(arm, name, qa, qb, jaw, board, standing, start=None, clear=CLEAR_MIN):
    """
    Refuse a leg on which the gripper comes within `clear` of a piece of `standing` (obstacles), or, of
    one it is nearer to than that at `start` (else at qa), nearer still.
    """
    def gaps(q):
        return arm.clearance(q, jaw, (board.centre, board.up), standing)[1:]
    least = [min(clear, gap) - 0.0005 for gap, _ in gaps(start or qa)]
    a, b = np.array(arm.arm_q(qa)), np.array(arm.arm_q(qb))
    for s in np.linspace(0.0, 1.0, LEG_CHECKS):
        for (gap, what), wanted in zip(gaps(dict(zip(arm.arm_joints, a + s * (b - a)))), least):
            if gap < wanted:
                raise PlanError(f'{name}: the gripper comes {gap * 1000:.0f} mm from {what}')


def straight_up(arm, board, pieces, position, q0, to):
    """
    From where a move was stopped over the board (left_over), straight up until the gripper is over the
    pieces near by and the way on `to` a pose high over the board is clear: the poses to go through, none
    where it is so already. The jaw leans out a little more where the wrist would bend too far. On the way
    up the gripper comes no nearer than it is already to a piece it has less than CLEAR_MIN from; the one
    its jaws are round it only leaves. Raises PlanError. 2026-12-23 19:58 a move was stopped with the jaw
    20 mm over d7 and kept holding there: trying again was refused, "fold it by hand".
    """
    if arm.jaw_blocked():
        raise PlanError('something is in the jaw: a hand under it, then let it go first (make chess-rest)')
    name, jaw, plane = 'straight up, off the board', q0[arm.gripper], (board.centre, board.up)
    tool = arm.tool_at(q0)

    def near(squares):
        return {sq: v for sq, v in position.items()
                if np.linalg.norm((board.centre_of(sq) - tool)[:2]) < squares * board.square}
    beside = obstacles(board, pieces, {sq: v for sq, v in position.items() if sq not in near(0.5)})
    over = tallest(pieces, near(2.2)) + CLEAR_MIN
    here, out, last, lean = q0, [], 'not over the pieces near by', 0.0
    while True:
        if arm.clearance(here, jaw, plane, [])[0][0] >= over:
            try:
                arm.leg_clearance('on from there', here, to, jaw, plane, obstacles(board, pieces, position))
                arm.keep_clear_leg('on from there', here, to, jaw)
                arm.check_leg('on from there', here, to, 'transit')
                return out
            except PlanError as exc:
                last = exc
        if len(out) >= UP_STEPS:
            raise PlanError(f'{name}: {last}')
        for lean in (lean, lean + math.radians(5)):
            try:
                q = arm.raised(q0, UP_STEP * (len(out) + 1), lean)
                break
            except kin.Unreachable as exc:
                q, last = None, exc
        if q is None:
            raise PlanError(f'{name}: {last}')
        arm.check_leg(name, here, q, 'vertical')
        arm.keep_clear_leg(name, here, q, jaw)
        past_pieces(arm, name, here, q, jaw, board, beside, start=q0)
        here = q
        out.append(here)


def plan_start(arm, board, pieces, position, q0, look=None, wait=None):
    """
    The way from where the arm is up to its look (a pose; None: no look), every leg checked, and that
    it can go from there to the upright rest and to where it ends: `wait` (a pose), else
    the upright rest. Returns the plan so far: 'start', 'parked' (held up already, upright or over the
    board: no fold to come out of), 'up' (straight_up's poses, if a move was stopped over the board and
    the arm holds itself there; else None), 'turned', 'tuck', 'park' (where it ends), 'wait', 'look',
    'look_jaw' (how wide the jaw opens there, None: it does not) and 'here', where the steps start from.
    Raises PlanError.
    """
    start = {n: q0[n] for n in arm.names}
    over = at_look(q0)
    up = None
    if not over and not at_park(q0) and left_over(arm, board, q0):
        up = straight_up(arm, board, pieces, position, start, look or park_pose(arm, board, start))
    parked = over or at_park(q0) or up is not None
    from_ = start if parked else inside_limits(arm, start)
    turned = None
    if not parked:
        try:
            arm.exit_leg(start, arm.tuck(from_), board)
        except PlanError:
            aside = turn_to_leave(arm, board, from_, extra=math.radians(10))
            if aside is None:
                raise
            turned = dict(from_, shoulder_pan=aside[0])
            arm.turn_aside_leg(from_, turned, board)
            # Not through them, from a jaw left low among the pieces; a fold passes rank 1 near by.
            past_pieces(arm, 'turning aside', from_, turned, start[arm.gripper], board,
                        obstacles(board, pieces, position), clear=0.001)
            say(f'  ok  the fold faces the board: the arm turns itself aside first, still folded, '
                f'{math.degrees(start["shoulder_pan"]):+.0f} -> {math.degrees(aside[0]):+.0f} deg, '
                f'{aside[1]}')
    out_of = turned or start
    # Carries that cannot go straight go up by the tuck: the folded rest's, wherever the arm is.
    tuck = arm.tuck(dict(start, **REST) if parked else turned or from_)
    upright = park_pose(arm, board, start)
    park = wait or upright
    say('\n  checking every leg:')
    if parked:
        here = up[-1] if up else start
        say('  ok  starting from ' + ('over the board, where it waited' if over else 'the upright rest' if up is None
                                      else 'over the board, where it was stopped'))
    else:
        arm.exit_leg(out_of, tuck, board)
        arm.keep_clear_leg('rest -> tuck (up and back)', out_of, tuck, start[arm.gripper])
        say('  ok  out of the folded rest, beside the board')
        here = tuck
    wide = None
    if look is not None:
        jaw = start[arm.gripper]
        for name, a, b in (('up to look at the board', here, look),
                           ('from the look to the upright rest', look, upright)):
            arm.check_leg(name, a, b, 'transit')
            arm.keep_clear_leg(name, a, b, jaw)
            arm.leg_clearance(name, a, b, jaw, (board.centre, board.up), obstacles(board, pieces, position))
        say('  ok  up to where the wrist camera sees the whole board, to look for it')
        wide = look_jaw(arm, board, pieces, position, look, upright)
        here = look
    return {'start': start, 'parked': parked, 'up': up, 'turned': turned, 'tuck': tuck, 'park': park,
            'wait': wait, 'look': look, 'look_jaw': wide, 'here': here}


def plan_move(arm, board, pieces, position, move, q0, reach=None, spot=None, look=None, wait=None, done=()):
    """
    Every leg of a move, planned and checked, before anything moves; with `look` (a pose),
    by way of it, where the camera looks for the board. It ends at `wait` (a pose), else at the
    upright rest. `done`: the squares whose pieces an earlier try moved already. Returns
    plan_start's plan with 'move', 'moves', 'steps', 'position' (with those pieces moved), 'after',
    'board' and 'pieces', or raises PlanError: MoveRefused if it is the move, not the start.
    """
    moves, now, after = steps_left(position, move, done)
    refused = set((reach or {}).get('refused', []))
    for a, b, _ in [] if isinstance(move, cb.Carry) else moves:      # a reset's are planned square by square already
        for sq in (a, b):
            if sq in refused:
                raise MoveRefused(f'{sq} failed the reach check: the arm cannot work there')
    spot = capture_spot(arm, board, pieces, moves, spot)
    say(f'\n  planning {move}: ' + ', then '.join(
        f'{cb.NAMES[p.lower()]} {a} -> {"off the board" if b == cb.CAPTURED else b}' for a, b, p in moves)
        + (f' (done already: {", ".join(done)})' if done else ''))
    plan = plan_start(arm, board, pieces, now, q0, look, wait)
    try:
        plans = steps_and_back(arm, board, pieces, now, moves, after, spot, plan, plan['here'])
    except PlanError as exc:
        raise MoveRefused(str(exc)) from exc
    return dict(plan, move=move, moves=moves, steps=plans, position=now, after=after, board=board, pieces=pieces)


def capture_spot(arm, board, pieces, moves, spot=None):
    """Where a captured piece goes: `spot`, or one found if a step needs it; raises MoveRefused if there is none."""
    if spot is not None or not any(b == cb.CAPTURED for _, b, _ in moves):
        return spot
    found = choose_capture_spot(arm, board, pieces)
    if found is None:
        raise MoveRefused('no spot off the board the arm can put a captured piece on')
    return found[0]


def plan_from_look(arm, board, pieces, plan, spot=None):
    """The rest of a planned move from its look, on the board where the look found it."""
    spot = capture_spot(arm, board, pieces, plan['moves'], spot)
    plan = dict(plan, park=plan['wait'] or park_pose(arm, board, plan['start']))
    say('\n  planned again from the look, on the board where it is now:')
    plans = steps_and_back(arm, board, pieces, plan['position'], plan['moves'], plan['after'], spot, plan,
                           plan['look'])
    return dict(plan, steps=plans, board=board)


def steps_and_back(arm, board, pieces, position, moves, after, spot, plan, here):
    """
    Each step from `here`, then to where it ends (plan['park']): the plans. Castling, the king goes first, unless
    there is no way so, or the rook, lifted over it, would hang aslant in the jaws and rook first it would not.
    """
    first_here, tuck, park = here, plan['tuck'], plan['park']
    castling = len(moves) == 2 and {moves[0][2].lower(), moves[1][2].lower()} == {'k', 'r'}
    plans = why = None
    try:
        plans, here = plan_steps(arm, board, pieces, position, moves, spot, tuck, first_here)
    except PlanError as exc:
        if not castling:
            raise
        why = exc

    def leans(steps):
        return max(p['aslant'] for p in steps)
    if castling and (plans is None or leans(plans) > ASLANT_KEEP):
        # The rook first: it crosses the king's empty square, the king then hops the shorter rook.
        say('  king first: ' + (str(why) if plans is None else f'a piece would hang {math.degrees(leans(plans)):.0f} '
                                'deg aslant') + '\n  the rook first, then:')
        try:
            others, there = plan_steps(arm, board, pieces, position, moves[::-1], spot, tuck, first_here)
        except PlanError as exc:
            if plans is None:
                raise PlanError(f'{why}; the rook first: {exc}') from exc
            say(f'  {exc}: the king first, as it was')
        else:
            if plans is None or leans(others) < leans(plans):
                plans, here = others, there
    place = place_name(park)
    way_back(arm, board, pieces, after, f'-> {place}', here, park, plans[-1]['place']['jaw'])
    # A grip that closes on nothing goes back up and there, the jaw open.
    standing = dict(position)
    for p in plans:
        standing.pop(p['from'], None)
        missed_leg(arm, board, pieces, standing, p, plan)
        if p['to'] != cb.CAPTURED:
            standing[p['to']] = p['piece']
    say(f'  ok  back to {place}')
    return plans


def way_back(arm, board, pieces, standing, name, here, wait, jaw):
    """The way from over a square, the jaw empty, to where the arm waits: raises PlanError."""
    arm.check_leg(name, here, wait, 'transit')
    arm.keep_clear_leg(name, here, wait, jaw)
    arm.leg_clearance(name, here, wait, jaw, (board.centre, board.up), obstacles(board, pieces, standing))


def missed_leg(arm, board, pieces, standing, p, plan):
    """
    How step p's hover is left for where the arm waits, its grip having missed: 'straight', 'by the
    tuck', or None if neither way is clear of the pieces (the arm then stays up over the square).
    """
    name, over, jaw = f'over {p["from"]} -> where it waits (a missed grip)', p['pick']['hover'], p['pick']['jaw']
    p['missed'] = None
    for how, legs in (('straight', ((over, plan['park']),)),
                      ('by the tuck', ((over, plan['tuck']), (plan['tuck'], plan['park'])))):
        try:
            for a, b in legs:
                way_back(arm, board, pieces, standing, name, a, b, jaw)
        except PlanError:
            continue
        p['missed'] = how
        return


def plan_above(arm, eye, board, pieces, position, square, look, here=None, on=None, jaws=None):
    """
    The pose with the wrist camera straight above `square`, enough of the board's corners in its picture to
    measure against (ABOVE): `look` with the joints before the roll turned. The way there from `here` and on to
    `on` are clear (both `look`, if not given), the jaw as wide as `jaws` on the one and on the other (as at
    `look`). Returns {'q': the pose, 'height', 'row'} (ChessArm.camera_above), or raises PlanError.
    """
    import board_find as bf  # noqa: PLC0415
    here, on, jaws = here or look, on or look, jaws or 2 * (look[arm.gripper],)
    standing = obstacles(board, pieces, position)
    corners, fingers = bf.grid_points(lowered(board)), grid_keep_out(eye.warm, look)
    poses, why = [], None
    for height, row in ABOVE:
        try:
            q = arm.camera_above(eye, board.centre_of(square), board.up, height, row, look)
        except kin.Unreachable as exc:
            why = why or exc
            continue
        gaps = arm.clearance(q, max(jaws), (board.centre, board.up), standing)
        room, near = min(((gap, what) for gap, what in gaps if what != 'the board'), default=(math.inf, None))
        if room < ABOVE_ROOM:
            why = f'the gripper comes {room * 1000:.0f} mm from {near}'
            continue
        px, front = bf.to_pixels(corners, eye.camera_in_base(q), eye.k, eye.d)
        u, v = px[front].round().astype(int).T
        inside = (u > 10) & (u < eye.model.width - 10) & (v > 10) & (v < eye.model.height - 10)
        seen = int(inside.sum() if fingers is None else (~fingers[v[inside], u[inside]]).sum())
        poses.append((min(seen, ABOVE_CORNERS), min(room, ABOVE_FREE), {'q': q, 'height': height, 'row': row}))
    for _, _, above in sorted(poses, key=lambda pose: (-pose[0], -pose[1])):
        try:
            ways_over(arm, board, pieces, position, square, above['q'], here, on, jaws)
            return above
        except PlanError as exc:
            why = exc
    raise PlanError(f'the camera cannot go straight above {square}: {why}')


def ways_over(arm, board, pieces, position, square, q, here, on, jaws):
    """The ways from `here` to `q`, the camera above `square`, and on to `on`, its jaw empty: raises PlanError."""
    for name, a, b, jaw in ((f'over {square}, the camera above it', here, q, jaws[0]),
                            (f'on from over {square}', q, on, jaws[1])):
        way_back(arm, board, pieces, position, name, a, b, jaw)


def at_park(q, tolerance=REST_TOLERANCE):
    """Whether q is the upright rest (any pan)."""
    return all(abs(q[n] - v) <= tolerance for n, v in PARK.items())


def at_look(q, tolerance=REST_TOLERANCE):
    """Whether q is over the board, where the arm looks and may wait between moves (any pan)."""
    return all(abs(q[n] - v) <= tolerance for n, v in LOOK.items())


def place_name(park):
    """Where a move ends, in words."""
    return 'the wait over the board' if at_look(park) else 'the upright rest'


#: Folded by hand, the jaw may be twisted any way about its own axis: 2026-12-21 a good fold
#: was refused for 30 deg of wrist roll. The way out of the fold is checked from the pose
#: the arm is really in, roll and all, so only the joints that make the fold are checked.
FOLD_JOINTS = ('shoulder_lift', 'elbow_flex', 'wrist_flex')


def at_rest(q, tolerance=REST_TOLERANCE):
    """Whether q is the folded rest (any pan, any roll of the jaw)."""
    return all(abs(q[n] - REST[n]) <= tolerance for n in FOLD_JOINTS)


def park_pose(arm, board, start):
    """The upright rest, the pan facing the board's middle, the jaw as it starts (closed)."""
    axis = pan_axis()
    facing = math.atan2(board.centre[1] - axis[1], board.centre[0] - axis[0])
    out = {n: start[n] for n in arm.names}
    out.update(PARK, shoulder_pan=facing, gripper=min(start['gripper'], WAIT_JAW))
    return out


def look_pose(measured, start):
    """Where the camera looks for the board: LOOK, the pan from the board as measured."""
    axis = pan_axis()
    facing = math.atan2(measured.centre[1] - axis[1], measured.centre[0] - axis[0])
    out = dict(start)
    out.update(LOOK, shoulder_pan=facing + LOOK_PAN, gripper=min(start['gripper'], WAIT_JAW))
    return out


def look_jaw(arm, board, pieces, position, look, upright):
    """
    How wide the jaw opens at the look: LOOK_JAW, or None where it would come near the arm, the board or
    a piece, opening there or on the way on to the upright rest (the board not found, it goes there).
    """
    plane, standing = (board.centre, board.up), obstacles(board, pieces, position)
    try:
        for jaw in np.linspace(look[arm.gripper], LOOK_JAW, 4):
            arm.keep_clear_leg('the jaw opening at the look', look, dict(look), jaw)
            gaps = arm.clearance(look, jaw, plane, standing)
            bad = arm.too_close(gaps)
            if bad:
                raise PlanError(f'the jaw opening at the look comes {bad[0] * 1000:.0f} mm from {bad[1]}')
        arm.keep_clear_leg('from the look, the jaw open', look, upright, LOOK_JAW)
        arm.leg_clearance('from the look, the jaw open', look, upright, LOOK_JAW, plane, standing)
    except PlanError as exc:
        say(f'  the jaw stays as it is for the look: {exc}')
        return None
    return LOOK_JAW


def planning(board):
    """The board as the plans use it: ARM_LOW higher (the arm reaches that much low)."""
    return cb.Board(board.centre + ARM_LOW * board.up, board.file_axis, board.rank_axis,
                    board.up, board.square)


def carry(board, before, after):
    """`board` slid and turned (about up) the way `before` went to `after`."""
    turn = (math.atan2(after.rank_axis[1], after.rank_axis[0])
            - math.atan2(before.rank_axis[1], before.rank_axis[0]))
    c, s = math.cos(turn), math.sin(turn)
    r = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    centre = r @ (board.centre - before.centre) + after.centre
    centre[2] = board.centre[2]
    return cb.Board(centre, r @ board.file_axis, r @ board.rank_axis, board.up, board.square)


def load_seen(board_path):
    """Where the looks found the board measured in `board_path` ({'reference', 'last', 'look_q'}), or None."""
    if not SEEN.exists():
        return None
    state = yaml.safe_load(SEEN.read_text()) or {}
    return state if state.get('measured') == pathlib.Path(board_path).name else None


def as_seen(measured, state):
    """
    The measured board moved as the looks found it moved: from the first look (the board
    where it was measured) to the last. The joints' error from the look pose is in both.
    """
    if not state:
        return measured
    return carry(measured, cb.Board.from_record(state['reference']), cb.Board.from_record(state['last']))


def furthest_mm(a, b):
    """How far apart two boards put any square's centre, mm."""
    return max(float(np.linalg.norm(a.centre_of(n) - b.centre_of(n))) for n in cb.all_squares()) * 1000


#: The wrist camera opened now and then gives no first picture (2026-12-21 16:26, 18:12: the
#: next run's opened fine): it is opened again after a pause, this many times more.
CAMERA_AGAIN, CAMERA_PAUSE_S = 2, 1.5


def open_look_camera(camera, model):
    import camera_host  # noqa: PLC0415
    for again in range(CAMERA_AGAIN + 1):
        try:
            return camera_host.open_camera(camera_host.camera_source(camera), model.width, model.height,
                                           autofocus=False)
        except RuntimeError as exc:
            if 'gave no picture' not in str(exc) or again == CAMERA_AGAIN:
                raise
            say(f'  {exc}: opening it again')
            time.sleep(CAMERA_PAUSE_S)


def turned_most(a, b):
    """The most any joint of pose `a` is from its place in `b`, rad."""
    return max(abs(a[n] - b[n]) for n in a)


def still(arm, least=0.0, most=STILL_MOST_S):
    """
    The joints read once they have stopped: none more than STILL from where it was STILL_S
    before, `least` s waited at least and `most` at most.
    """
    start = since = time.monotonic()
    held = arm.positions()
    while True:
        time.sleep(STILL_POLL_S)
        q, now = arm.positions(), time.monotonic()
        if turned_most(held, q) > STILL:
            held, since = q, now
        if (now - since >= STILL_S and now - start >= least) or now - start >= most:
            return q


def finger_shift(warm, folder=None):
    """
    (record name, shift m) from the newest wrist-fingers record (skills/chess/wrist_fingers.py): how far
    the gripper is, as the camera sees it, from where the camera's record puts it. None if there
    is none, or it was measured against another camera record than the profile has now.
    """
    files = sorted((folder or CALIBRATION).glob('wrist-fingers-*.yaml'))
    if not files:
        return None
    record = yaml.safe_load(files[-1].read_text())
    camera = warm.part['camera']
    if any(not np.allclose(record['camera'][k], camera[k], atol=1e-4) for k in record['camera']):
        say(f'  {files[-1].name} was measured against another wrist camera record than the profile '
            'has now: not used. Measure it again: python3 skills/chess/wrist_fingers.py')
        return None
    return files[-1].name, np.asarray(record['shift_mm'], float) / 1000


def camera_on_link(warm, folder=None):
    """
    link -> camera, from the profile's camera record, then moved by the fingers' shift: the
    gripper, as this camera sees it, where the pictures show its fingers (2026-12-21: 7.7 mm
    from where the 2026-12-16 record put it, the jaw aimed that far beside a pawn it missed).
    """
    on = warm.camera_on_link(warm.part['camera'])
    found = finger_shift(warm, folder)
    if found is None:
        return on
    fix = np.eye(4)
    fix[:3, 3] = -found[1]
    return on @ fix


class WristCamera:
    """The wrist camera through the arm's joints: opened at its first picture, open until close()."""

    def __init__(self, number):
        import wrist_camera as wc  # noqa: PLC0415
        self.number, self.cam = number, None
        self.warm = wc.Arm(wc.load_profile())
        self.model, self.k, self.d = wc.load_lens()
        self.fingers = finger_shift(self.warm)
        self.on_link = camera_on_link(self.warm)
        if self.fingers:
            x, y, _ = self.fingers[1] * 1000
            say(f'  the wrist camera placed by its fingers ({self.fingers[0]}): the gripper '
                f'{x:+.1f} mm across, {y:+.1f} mm down its picture from the camera record')

    def camera_in_base(self, q):
        return self.warm.link_pose(q) @ self.on_link

    def _read(self):
        """A picture; a camera that gives none is opened again, CAMERA_AGAIN times."""
        for again in range(CAMERA_AGAIN + 1):
            if self.cam is None:
                self.cam = open_look_camera(self.number, self.model)
                for _ in range(LOOK_WARMUP):
                    self.cam.read()
            ok, frame = self.cam.read()
            if ok:
                return frame
            self.close()
            if again < CAMERA_AGAIN:
                say('  the wrist camera gave no picture: opening it again')
                time.sleep(CAMERA_PAUSE_S)
        raise RuntimeError('the wrist camera gave no picture')

    def pictures(self, arm, count=LOOK_FRAMES, least=LOOK_SETTLE_S):
        """
        The arm still: `count` pictures, each with the joints read just after it. It waits for the
        joints to stop, `least` s or more, and takes the pictures again if they moved meanwhile.
        """
        self._read()          # opened first: that takes a second or two
        out = []
        for _ in range(STILL_TRIES):
            before = still(arm, least)
            for _ in range(LOOK_FLUSH):
                self._read()
            out = [(self._read(), arm.positions()) for _ in range(count)]
            if turned_most(before, out[-1][1]) <= STILL:
                break
        return out

    def close(self):
        if self.cam is not None:
            self.cam.release()
            self.cam = None


def look_at_board(arm, eye, measured, board_path, state, look_q):
    """
    At the look: the board found in each picture. Returns (state, found, picture, first).
    The first look since the board was measured is the reference: the board taken to be
    where it was measured, and how the camera sees its grid warped from here kept.
    """
    import board_find as bf  # noqa: PLC0415
    k, d = eye.k, eye.d
    first = state is None
    prior = measured if first else cb.Board.from_record(state['last'])
    offsets = None
    if not first:
        offsets = np.array([[math.nan, math.nan] if o is None else o for o in state['reference']['offsets_mm']],
                           float) / 1000
    folder = OUT / f'look-move-{stamp()}'
    for attempt in range(1, LOOK_TRIES + 1):
        founds, why = [], None
        for image, q in eye.pictures(arm):
            cib = eye.camera_in_base(q)
            try:
                found = bf.find(image, prior, cib, k, d, offsets,
                                rms_max=LOOK_FIRST_RMS if first else bf.FIT_RMS_MAX, wide=LOOK_WIDE, grid=True)
            except bf.NotFound as exc:
                why = f'the board was not found from the look: {exc}'
                break
            founds.append((found, image, cib))
        if why is None:
            apart = max(furthest_mm(f['board'], founds[0][0]['board']) for f, _, _ in founds)
            if apart <= LOOK_AGREE * 1000:
                break
            why = f'the look\'s pictures put the board {apart:.1f} mm apart: was the arm still?'
        folder.mkdir(parents=True, exist_ok=True)
        import cv2  # noqa: PLC0415
        path = folder / f'not-found{"" if attempt == 1 else attempt}.png'
        cv2.imwrite(str(path), image)
        path.with_suffix('.yaml').write_text(yaml.safe_dump({'joints_rad': pp.rounded(q), 'why_not': why},
                                                            sort_keys=False))
        if attempt == LOOK_TRIES:
            raise RuntimeError(f'{why} (the picture: {plain_path(path)})')
        say(f'  {why}: looking again')
    found, image, cib = founds[-1]
    picture = bf.draw(image, found, cib, k, d, offsets)
    now = datetime.datetime.now().isoformat(timespec='seconds')
    seen = {'board': found['board'].as_record(), 'at': now, 'how': found['how'],
            'rms_mm': found['rms_mm']}
    if first:
        state = {'what': 'where the looks before each move found the board (skills/chess/chess_mover.py)',
                 'measured': pathlib.Path(board_path).name,
                 'look_q': {n: round(float(v), 4) for n, v in look_q.items()},
                 'reference': dict(seen, offsets_mm=[None if np.isnan(o).any() else [round(float(v) * 1000, 2)
                                                                                     for v in o]
                                                     for o in found['offsets']]),
                 'last': seen}
    else:
        state = dict(state, last=seen)
    return state, found, picture, first


def lifts(rise, tall):
    """
    The lifts to try for a carry, in turn: `rise` and up to `tall`, over everything standing; then under
    `rise`, highest first, down to MIN_RISE, by the pieces rather than over them. The legs are checked
    against every piece at each. Lifted higher the arm reaches over a far square at a lean its jaws have
    no room to go down at: 2026-12-23 f7f5 was refused at 65 mm and up, by a king on e6, and has 7 mm
    of room at 50.
    """
    up = [rise]
    while up[-1] < tall - 1e-6:
        up.append(min(tall, up[-1] + RISE_STEP))
    down = []
    while (down or [rise])[-1] > MIN_RISE + 1e-6:
        down.append(max(MIN_RISE, (down or [rise])[-1] - RISE_STEP))
    return up + down


def plan_steps(arm, board, pieces, position, moves, spot, tuck, here):
    """Each piece's step in turn, from `here`: (plans, the pose the last leaves the arm in)."""
    occupied = dict(position)
    plans = []
    tall = tallest(pieces, position) + CARRY_CLEAR
    for a, b, letter in moves:
        del occupied[a]
        to_point = spot[0] if b == cb.CAPTURED else board.centre_of(b)
        rise = carry_rise(board, pieces, occupied, board.centre_of(a), to_point,
                          cb.piece_sizes(pieces, letter))
        first = last = None
        deep = -board.local(board.centre_of(a))[2]            # a spot on the table: so far under the board's top
        for rise in lifts(rise + deep, tall + deep):
            try:
                p = plan_step(arm, board, pieces, occupied, a, b, letter, spot, rise)
                try:
                    p['clear_m'] = check_step(arm, board, pieces, occupied, p, here, tuck)
                except PlanError:
                    if p.get('instead') is None:
                        raise
                    p = p['instead']             # held upright, a way is not clear: aslant, then
                    p['clear_m'] = check_step(arm, board, pieces, occupied, p, here, tuck)
                p.pop('instead', None)
                break
            except PlanError as exc:
                first, last = first or exc, exc
        else:
            raise PlanError(f'{first} (at any lift from {MIN_RISE * 1000:.0f} to {tall * 1000:.0f} mm)') from last
        turn, lean = math.degrees(p['place'].get('turn', 0.0)), math.degrees(p['aslant'])
        say(f'  {cb.NAMES[letter.lower()]} {a}: jaw {p["pick"]["tilt"]} deg from straight down, '
            f'closing {line_name(p["pick"]["line"])}; lifted {p["rise_mm"]} mm; {p["where"]}: jaw '
            f'{p["place"]["tilt"]} deg' + (f', the wrist turned {turn:.0f} deg' if turn >= 10 else '')
            + (f', the piece {lean:.0f} deg aslant' if b != cb.CAPTURED and lean > ASLANT_KEEP else '')
            + f'; nothing nearer than {p["clear_m"] * 1000:.0f} mm on the way'
            + ('' if last is None else f' (another lift first: {last})'))
        if b != cb.CAPTURED:
            occupied[b] = letter
        plans.append(p)
        here = p['place']['hover']
    return plans, here


# ------------------------------------------------------------------ the board, from the camera

def mean_pose(poses):
    """The mean of 4 x 4 poses: translations averaged, rotations averaged and made a rotation again."""
    m = np.eye(4)
    m[:3, 3] = np.mean([p[:3, 3] for p in poses], axis=0)
    u, _, vt = np.linalg.svd(np.sum([p[:3, :3] for p in poses], axis=0))
    r = u @ vt
    if np.linalg.det(r) < 0:
        u[:, -1] *= -1
        r = u @ vt
    m[:3, :3] = r
    return m


def board_poses(wc, arm, camera, shots, k, d, points, reference=None):
    """
    Each shot's board in the base frame, every shot's corners numbered as
    the first's (or `reference`'s): the finder may start from any corner
    of a square board. Returns (poses, corners renumbered).
    """
    perms = wc.orderings(cb.PATTERN)
    cam = camera
    poses, renumbered = [], []
    for shot in shots:
        link = arm.link_pose(shot['q'])
        options = []
        for perm in perms:
            c = np.asarray(shot['corners'], float)[perm]
            pose = link @ cam @ wc.board_in_camera(c, points, k, d)
            options.append((pose, c))
        ref = reference if reference is not None else (poses[0] if poses else None)
        if ref is None:
            pose, c = options[0]
        else:
            pose, c = min(options, key=lambda o: wc.angle_deg(ref[:3, :3].T @ o[0][:3, :3]))
        poses.append(pose)
        renumbered.append(c)
    return poses, renumbered


def board_from_shots(wc, arm, camera, shots, k, d, white, pan_axis_xy):
    """(Board, mean 4 x 4, report) from shots: each {'q': joints, 'corners': 49 x 2}."""
    points = wc.board_points(cb.PATTERN, cb.SQUARE * 1000)
    poses, corners = board_poses(wc, arm, camera, shots, k, d, points)
    mean = mean_pose(poses)
    board = cb.orient(mean, white, pan_axis_xy)
    apart = [float(np.linalg.norm(p[:3, 3] - mean[:3, 3]) * 1000) for p in poses]
    turned = [wc.angle_deg(mean[:3, :3].T @ p[:3, :3]) for p in poses]
    report = {'shots': len(poses), 'apart_mm': [round(v, 1) for v in apart],
              'apart_deg': [round(v, 2) for v in turned]}
    return board, mean, corners, report


#: The corner finder may take the light strip along the board's edge for a row of corners in
#: every shot, not only in some: 2026-12-21 20:01, 20:26 and 20:35, the board close under the
#: camera and its near row half behind the fingers. Its 7 x 7 corners are then the board's
#: lines 0..6, not 1..7: every square named one off, which turns its shades a quarter (the
#: squares then put white left or right where it sat far) and puts the middle a square out.
#: A right grid has a row of squares just past each of its four sides; a grid a square off
#: has the frame just past one side, and squares two deep past the other.
EDGE_ROW_FLAT = 0.4     # of the board's own contrast: a row past the grid this flat is the frame
EDGE_ROW_SEEN = 5       # of its 8 would-be squares seen, for a row to be called flat
EDGE_ROW_SQUARES = 0.5  # of the board's contrast, the right way round: a row this checkered is squares
                        # (real: 0.58 to 1.4, the fingers not kept out; frame and table 0.33 at most)
GRID_SAMPLE_AT = 0.3    # squares from a square's middle toward its corners, where it is read
ROW_ACROSS = 0.15       # squares from a row's middle line, across it: 0.35 and 0.65 past the grid's
                        # outer line, clear of the light strip along the board's edge (5 mm, 0.2)


def _nanmedian(v):
    v = np.asarray(v, float)
    v = v[~np.isnan(v)]
    return float(np.median(v)) if len(v) else math.nan


def grid_named_right(image, corners, k, d, keep_out=None):
    """
    The finder's 49 corners as the board's own inner ones: (corners (49, 2) pixels, (di, dj)
    the squares they were moved along a row of corners and across the rows, and how checkered
    the row just past each side is, a share of the board's own contrast). The corners that
    were the board's edge are dropped; the row it lacked is put where the rest of the grid
    says (a plane seen through the lens: a homography of the undistorted corners).
    `keep_out`: a mask of pixels not read (the gripper's fingers; all False: none in view).
    """
    import cv2  # noqa: PLC0415
    grey = (image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)).astype(np.float32)
    h, w = grey.shape
    c = np.asarray(corners, float).reshape(-1, 2)
    grid = np.array([(i, j) for j in range(7) for i in range(7)], float)
    flat = cv2.undistortPoints(c.reshape(-1, 1, 2), k, d).reshape(-1, 2)
    edge = cv2.undistortPoints(np.array([[[0, 0]], [[w - 1, 0]], [[0, h - 1]], [[w - 1, h - 1]]], float), k, d)
    reach = float(np.max(np.linalg.norm(edge.reshape(-1, 2), axis=1)))   # past it the lens model folds back

    def pixels(ij, hom):
        q = np.c_[np.asarray(ij, float).reshape(-1, 2), np.ones(len(ij))] @ hom.T
        ok = q[:, 2] * np.sign(hom[2] @ np.array([3.0, 3.0, 1.0])) > 0
        xy = q[:, :2] / q[:, 2:]
        ok &= np.linalg.norm(xy, axis=1) < reach
        px, _ = cv2.projectPoints(np.c_[xy, np.ones(len(xy))], np.zeros(3), np.zeros(3), k, d)
        return px.reshape(-1, 2), ok

    hom, _ = cv2.findHomography(grid, flat)

    def shades(squares, along=(GRID_SAMPLE_AT, GRID_SAMPLE_AT)):
        pts = [(a + x * along[0], b + y * along[1]) for a, b in squares for x in (-1, 1) for y in (-1, 1)]
        px, ok = pixels(pts, hom)
        ok &= (px[:, 0] >= 0) & (px[:, 0] <= w - 1) & (px[:, 1] >= 0) & (px[:, 1] <= h - 1)
        v = np.full(len(px), np.nan)
        u, vv = px[ok, 0].round().astype(int), px[ok, 1].round().astype(int)
        v[ok] = np.where(keep_out[vv, u], np.nan, grey[vv, u]) if keep_out is not None else grey[vv, u]
        v = v.reshape(-1, 4)
        out = np.full(len(squares), np.nan)
        seen = np.sum(~np.isnan(v), axis=1) >= 2
        out[seen] = [float(np.nanmean(row)) for row in v[seen]]
        return out

    def parity(squares):
        return np.array([(math.floor(a) + math.floor(b)) % 2 for a, b in squares])

    inner = [(a + 0.5, b + 0.5) for b in range(6) for a in range(6)]
    s_in, p_in = shades(inner), parity(inner)
    m0, m1 = _nanmedian(s_in[p_in == 0]), _nanmedian(s_in[p_in == 1])
    if math.isnan(m0) or math.isnan(m1) or abs(m1 - m0) < 1:
        return c, (0, 0), {}
    dark_parity, contrast = (0 if m0 < m1 else 1), abs(m1 - m0)

    def checkered(squares, along):
        v, p = shades(squares, along), parity(squares)
        dark, light = v[p == dark_parity], v[p != dark_parity]
        if np.sum(~np.isnan(dark)) < 2 or np.sum(~np.isnan(light)) < 2:
            return math.nan, 0
        return (_nanmedian(light) - _nanmedian(dark)) / contrast, int(np.sum(~np.isnan(v)))

    rows, seen = {}, {}
    for name, at in (('before', -0.5), ('before2', -1.5), ('after', 6.5), ('after2', 7.5)):
        rows['j_' + name], seen['j_' + name] = checkered([(a + 0.5, at) for a in range(-1, 7)],
                                                         (GRID_SAMPLE_AT, ROW_ACROSS))
        rows['i_' + name], seen['i_' + name] = checkered([(at, b + 0.5) for b in range(-1, 7)],
                                                         (ROW_ACROSS, GRID_SAMPLE_AT))

    def frame(row):
        return abs(rows[row]) < EDGE_ROW_FLAT and seen[row] >= EDGE_ROW_SEEN

    def squares(row):
        return rows[row] >= EDGE_ROW_SQUARES

    def move(axis):
        # A right grid has one row of squares past each side, then the frame. The frame just
        # past one side, or squares two deep past the other, and its first (last) row of
        # corners is the board's edge; any row seen that says otherwise, and it is left.
        # Where the fingers are not known, both are asked for: a finger over a row can make it
        # look checkered, or flat.
        b, b2, a, a2 = (f'{axis}_{n}' for n in ('before', 'before2', 'after', 'after2'))
        enough = all if keep_out is None else any
        if enough((frame(b), squares(a2))) and not (squares(b) or frame(a) or frame(a2) or squares(b2)):
            return 1
        if enough((frame(a), squares(b2))) and not (squares(a) or frame(b) or frame(b2) or squares(a2)):
            return -1
        return 0

    shift = (move('i'), move('j'))
    rows = {n: round(float(v), 2) for n, v in rows.items() if not math.isnan(v)}
    if shift == (0, 0):
        return c, shift, rows
    moved = grid - np.array(shift, float)            # each found corner's place in the board's own grid
    real = np.all((moved >= 0) & (moved <= 6), axis=1)
    hom, _ = cv2.findHomography(moved[real], flat[real])
    new, _ = pixels(grid, hom)
    index = {(int(a), int(b)): n for n, (a, b) in enumerate(moved) if real[n]}
    for n, (a, b) in enumerate(grid):
        if (int(a), int(b)) in index:
            new[n] = c[index[(int(a), int(b))]]      # the finder's own, where it found one
    return new, shift, rows


def grid_keep_out(warm, q):
    """The gripper's fingers in the wrist camera's picture at joints `q`, grown a little; None if not known."""
    import cv2  # noqa: PLC0415
    try:
        masks = finger_masks(warm, q.get('gripper', 0.0))
    except Exception:   # noqa: BLE001 -- the fingers' record missing: every pixel is read
        return None
    out = np.zeros_like(next(iter(masks.values())), np.uint8)
    for m in masks.values():
        out |= m.astype(np.uint8)
    return cv2.dilate(out, np.ones((15, 15), np.uint8)).astype(bool)


def shifted_shots(wc, arm, camera, shots, images, k, d, white, pan_axis_xy):
    """
    The shots whose grid of corners is a square off, by their own squares' shades: the
    finder may take the light strip along the board's edge for a row of corners
    (2026-12-21: 2 of 5 shots, which put the shots' mean 10 mm off). Through such a shot
    the squares named dark come out light. A shot that cannot say is kept. Returns their
    indexes; none when most look so (white on another side, then: said apart).
    """
    points = wc.board_points(cb.PATTERN, cb.SQUARE * 1000)
    poses, _ = board_poses(wc, arm, camera, shots, k, d, points)
    out = []
    for n, (shot, pose, image) in enumerate(zip(shots, poses, images)):
        board = cb.orient(pose, white, pan_axis_xy)
        dark, light = colour_check(wc, image, arm.link_pose(shot['q']) @ camera, board, k, d)
        if dark is not None and dark > light:
            out.append(n)
    return out if len(out) * 2 < len(shots) else []


def colour_check(wc, image, camera_in_base, board, k, d):
    """
    The dark squares' and the light squares' brightness in a picture: a1
    must be dark, so the squares named dark should be the darker ones.
    Returns (dark mean, light mean) on 0..255.
    """
    import cv2  # noqa: PLC0415
    grey = image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    into = np.linalg.inv(camera_in_base)
    names = cb.all_squares()
    pts = np.array([into[:3, :3] @ board.centre_of(n) + into[:3, 3] for n in names])
    px, _ = cv2.projectPoints(pts, np.zeros(3), np.zeros(3), k, d)
    px = px.reshape(-1, 2)
    h, w = grey.shape
    shade = {True: [], False: []}
    for n, (u, v) in zip(names, px):
        if 3 <= u < w - 3 and 3 <= v < h - 3:
            shade[cb.dark(n)].append(float(grey[int(v) - 2:int(v) + 3, int(u) - 2:int(u) + 3].mean()))
    if not shade[True] or not shade[False]:
        return None, None
    return float(np.mean(shade[True])), float(np.mean(shade[False]))


# ------------------------------------------------------------ which camera, which side

#: The wrist camera told from any other by the gripper's own fingers, at the bottom of its
#: picture where the camera record and the jaw's angle put them: the fixed finger black, the
#: moving one white. 2026-12-21, 33 pictures: the wrist camera's white finger 67 to 125
#: brighter than its black one (that one 7 to 22 of 255); the Mac's own camera, looking at the
#: room, 6 to 10 (the table under both).
FINGERS_APART = 35          # the white finger's middle at least this much brighter, of 255
FINGER_DARK_MAX = 60        # the black finger's middle at most this bright
FINGER_CORE_PX = 300        # each finger's middle at least this many pixels in the picture
CAMERAS_TRIED = 4           # camera numbers 0 .. 3
CAMERA_WARMUP = 10          # pictures let go before the one judged: the exposure settles


def finger_masks(warm, jaw):
    """The gripper's two fingers in the wrist camera's picture, at jaw angle `jaw`: {'fixed', 'moving'} masks."""
    import wrist_fingers as wf  # noqa: PLC0415
    found = finger_shift(warm)
    fingers = wf.Fingers(jaw)
    return {w: fingers.render(w, np.zeros(3) if found is None else found[1]).astype(bool)
            for w in ('fixed', 'moving')}


def finger_cores(masks):
    """The middles of the fingers' masks: their edges, where the model may be a little off, left out."""
    import cv2  # noqa: PLC0415
    return {w: cv2.erode(m.astype(np.uint8), np.ones((11, 11), np.uint8)).astype(bool) for w, m in masks.items()}


def fingers_seen(image, cores):
    """
    The fingers' middles in a picture: {'white', 'black': mean brightness of 255, 'wrist':
    they look like the gripper's own}. None if too little of them is in the picture.
    """
    import cv2  # noqa: PLC0415
    grey = image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    if grey.shape != cores['fixed'].shape:
        return None
    white, black = grey[cores['moving']], grey[cores['fixed']]
    if min(white.size, black.size) < FINGER_CORE_PX:
        return None
    w, b = float(white.mean()), float(black.mean())
    return {'white': round(w, 1), 'black': round(b, 1),
            'wrist': bool(w - b >= FINGERS_APART and b <= FINGER_DARK_MAX)}


def probe_camera(number, model):
    """One picture from camera `number` once its exposure settles, at the lens's size; else why not."""
    import cv2  # noqa: PLC0415
    capture = cv2.VideoCapture(number)
    frame = None
    try:
        if not capture.isOpened():
            return 'does not open'
        capture.set(cv2.CAP_PROP_FRAME_WIDTH, model.width)
        capture.set(cv2.CAP_PROP_FRAME_HEIGHT, model.height)
        for _ in range(CAMERA_WARMUP):
            ok, picture = capture.read()
            if ok:
                frame = picture
    finally:
        capture.release()
    if frame is None:
        return 'gives no picture'
    if frame.shape[:2] != (model.height, model.width):
        return f'gives {frame.shape[1]} x {frame.shape[0]}, not the wrist camera\'s {model.width} x {model.height}'
    return frame


def find_wrist_camera(warm, model, jaw, first=None, numbers=range(CAMERAS_TRIED), cores=None):
    """
    The wrist camera's number: each camera is tried in turn (`first`, the one the board was
    last measured with, before the others) until one shows the gripper's fingers where they
    should be. Camera numbers change when cameras are plugged in or out. Returns (number or
    None, {number: what it showed}).
    """
    cores = cores if cores is not None else finger_cores(finger_masks(warm, jaw))
    order = [int(first)] if first is not None and str(first).isdigit() else []
    order += [n for n in numbers if n not in order]
    seen = {}
    for number in order:
        frame = probe_camera(number, model)
        if isinstance(frame, str):
            seen[number] = frame
            continue
        test = fingers_seen(frame, cores)
        seen[number] = test or 'shows too little where the fingers should be'
        if test and test['wrist']:
            break
    found = [n for n, s in seen.items() if isinstance(s, dict) and s['wrist']]
    return (found[0] if found else None), seen


def wrist_camera_number(servos, warm, model):
    """
    The wrist camera found by its fingers (find_wrist_camera), the arm asked to be lifted into the
    light until one shows them. Returns (number, {number: what it showed}).
    """
    say('  looking for the wrist camera: the one that shows the gripper\'s fingers (a number '
        'with no camera behind it may print a warning; that is all right)')
    while True:
        # Opened past about 45 deg the white finger swings out of the camera's view (2026-12-21
        # 21:32: the jaw left 95 deg open, every camera "showed too little").
        jaw = servos.positions()['gripper']
        cores = finger_cores(finger_masks(warm, jaw))
        if min(int(c.sum()) for c in cores.values()) < FINGER_CORE_PX:
            if pp.ask(f'The jaw is open {math.degrees(jaw):.0f} deg: its white finger is out of the wrist '
                      'camera\'s view. Close it by hand until nearly shut, then Enter (q stops)') == 'q':
                raise RuntimeError('the jaw was left open, so no camera could show both fingers: close it '
                                   'nearly shut and run again, or say the camera: make chess-board '
                                   'WRIST_CAMERA=<0, 1, ...>')
            continue
        number, seen = find_wrist_camera(warm, model, jaw, first=last_board_camera(), cores=cores)
        for line in said_seen(seen):
            say(f'    {line}')
        if number is not None:
            say(f'  the wrist camera is camera {number}')
            return number, seen
        if pp.ask('No camera showed the gripper\'s fingers at the bottom of its picture. Lift the arm so '
                  'the fingers are in the light, the jaw nearly closed, then Enter to look again (q stops)') == 'q':
            raise RuntimeError('no camera showed the gripper\'s fingers. Is the wrist camera plugged in? '
                               'Or name it: make chess-board WRIST_CAMERA=<0, 1, ...>')


def said_seen(seen):
    """What each camera tried showed, a line each."""
    out = []
    for number, what in seen.items():
        if isinstance(what, str):
            out.append(f'camera {number} {what}')
        else:
            out.append(f'camera {number}: where the fingers should be, {what["white"]:.0f} (white one) and '
                       f'{what["black"]:.0f} (black one) of 255: '
                       + ('the gripper\'s fingers' if what['wrist'] else 'not the gripper\'s fingers'))
    return out


def last_board() -> dict:
    """The latest board record, {} if there is none or it is marked not to be used."""
    try:
        record = yaml.safe_load((cb.RECORDS / cb.BOARD_LATEST.read_text().strip()).read_text()) or {}
    except (OSError, yaml.YAMLError):
        return {}
    return {} if record.get('not_used') else record


def last_board_camera():
    """The camera number the latest board was measured with, if it says."""
    camera = str(last_board().get('camera') or '')
    return camera if camera.isdigit() else None


def side_pair(wc, arm, camera, shots, images, k, d, pan_axis_xy):
    """
    The two sides white may sit on, from the empty board's shots: a1 is dark, so the squares'
    shades tell the board's quarter turns apart, but not its half turn (a1 and h8 are both
    dark). Each shot says; most win. Returns ('near', 'far') or ('left', 'right').
    """
    points = wc.board_points(cb.PATTERN, cb.SQUARE * 1000)
    poses, _ = board_poses(wc, arm, camera, shots, k, d, points)
    votes = 0
    for shot, pose, image in zip(shots, poses, images):
        dark, light = colour_check(wc, image, arm.link_pose(shot['q']) @ camera,
                                   cb.orient(pose, 'near', pan_axis_xy), k, d)
        if dark is not None:
            votes += 1 if dark < light else -1
    return ('near', 'far') if votes >= 0 else ('left', 'right')


#: Seen from the arm, where the dark corner squares are with white on each side: a1 is dark, at
#: white's left hand, and so is h8 across from it.
DARK_CORNERS = {'near': 'far-right and near-left', 'far': 'far-right and near-left',
                'left': 'far-left and near-right', 'right': 'far-left and near-right'}


def half_turned(board):
    """The same board, its squares named from the other end: white sitting across from where it was."""
    return cb.Board(board.centre, -board.file_axis, -board.rank_axis, board.up, board.square)


#: White's side told by its pieces: the lighter army is white, whatever the set's two shades.
#: Each piece's brightness is read on its axis, at PIECE_LOOK_HEIGHTS of its height, as a share
#: of the light squares' where it stands (a slope fitted across the empty ones): a lamp brighter
#: at one end of the board, or the lens darker at its edges, then counts for little (brightness,
#: not Lab's lightness, which a lamp twice as bright does not double). A reading counts only where it is not
#: what the empty board would show there, the square behind that point on the camera's line
#: of sight, light or dark: so a square with no piece on it says nothing (2026-12-21: read
#: without that, the real empty board's far end, the wood border and the table behind it,
#: came out 0.2 to 0.3 darker than its near end). The two armies' middles must differ by
#: WHITE_MARGIN.
WHITE_MARGIN = 0.15
PIECES_SEEN_MIN = 4                     # pieces of each colour seen
PIECE_LOOK_HEIGHTS = (0.45, 0.6, 0.75)  # where on a piece its shade is read: shares of its height
LIGHT_NEAR = 2.5                        # squares: with too few light squares for a slope, those this near
NOT_THE_BOARD = 0.25                    # a reading this far from the square behind it is a piece's
EDGE_CLEAR = 0.004                      # m: a line of sight meeting the board nearer a square's edge says nothing


def piece_shades(image, camera_in_base, board, position, pieces, k, d, keep_out=None):
    """
    Each piece's brightness in a picture of the board, as a share of the light squares' where it
    stands, from the readings on its body that are not what the empty board would show
    there. `keep_out`: pixels not to read (the gripper's fingers). Returns {square: share}
    for the pieces seen.
    """
    import cv2  # noqa: PLC0415
    lightness = (image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)).astype(float)
    h, w = lightness.shape
    into = np.linalg.inv(camera_in_base)
    eye = camera_in_base[:3, 3]
    fx = float(np.asarray(k)[0, 0])

    def read(point, radius_m):
        p = into[:3, :3] @ point + into[:3, 3]
        if p[2] < 0.02:
            return None
        px = cv2.projectPoints(p.reshape(1, 3), np.zeros(3), np.zeros(3), k, d)[0].reshape(2)
        r = max(1, int(round(fx * radius_m / p[2])))
        u, v = int(round(px[0])), int(round(px[1]))
        if not (r <= u < w - r and r <= v < h - r):
            return None
        dy, dx = np.mgrid[-r:r + 1, -r:r + 1]
        use = dx * dx + dy * dy <= r * r
        if keep_out is not None:
            use &= ~keep_out[v - r:v + r + 1, u - r:u + r + 1]
        values = lightness[v - r:v + r + 1, u - r:u + r + 1][use]
        return float(np.median(values)) if values.size >= 5 else None

    def behind(point):
        """The square the camera's line of sight through `point` meets the board's top on, if clear of its edges."""
        ray = point - eye
        t = ((board.centre - eye) @ board.up) / (ray @ board.up)
        rel = eye + t * ray - board.centre
        f, r = rel @ board.file_axis / board.square + 4, rel @ board.rank_axis / board.square + 4
        if not (0 <= f < 8 and 0 <= r < 8):
            return None
        edge = min(f % 1, 1 - f % 1, r % 1, 1 - r % 1) * board.square
        return cb.square_name(int(f), int(r)) if edge >= EDGE_CLEAR else None

    def file_rank(name):
        return np.array((ord(name[0]) - ord('a'), int(name[1]) - 1))

    light, dark = {}, []
    for name in cb.all_squares():
        if name not in position:
            value = read(board.centre_of(name), 0.3 * board.square)
            if value is not None:
                if cb.dark(name):
                    dark.append(value)
                else:
                    light[name] = value
    if not light or not dark:
        return {}
    middle = max(1.0, float(np.median(list(light.values()))))
    dark_share = float(np.median(dark)) / middle
    # The light squares' brightness as a slope across the board, read at each piece's own square:
    # under a lamp at one end the light squares a rank or two away are lit differently.
    at = np.array([file_rank(n) for n in light], float)
    slope = None
    if len(light) >= 6 and np.ptp(at[:, 0]) >= 2 and np.ptp(at[:, 1]) >= 2:
        slope = np.linalg.lstsq(np.c_[np.ones(len(at)), at], np.array(list(light.values())), rcond=None)[0]
    out = {}
    for name, letter in position.items():
        sizes = cb.piece_sizes(pieces, letter)
        if slope is not None:
            ref = float(np.clip(slope @ np.r_[1.0, file_rank(name)], 0.7 * middle, 1.3 * middle))
        else:
            near = [v for n, v in light.items() if np.linalg.norm(file_rank(n) - file_rank(name)) <= LIGHT_NEAR]
            ref = max(1.0, float(np.median(near or list(light.values()))))
        kept = []
        for share in PIECE_LOOK_HEIGHTS:
            point = board.centre_of(name, share * sizes['height_mm'] / 1000)
            value, square = read(point, 0.3 * sizes['body_mm'] / 2000), behind(point)
            if value is None or square is None:
                continue
            empty = dark_share if cb.dark(square) else 1.0
            if abs(value / ref - empty) >= NOT_THE_BOARD:
                kept.append(value / ref)
        if kept:
            out[name] = float(np.median(kept))
    return out


def white_by_pieces(image, camera_in_base, boards, position, pieces, k, d, keep_out=None):
    """
    Which side white sits on, of two, by the pieces in a picture of the board: the lighter army
    is white. `boards`: {side: the board as named with white there}. Returns (side, or None when
    the pieces do not say clearly; {side: {'lighter_by', 'white_pieces', 'black_pieces'}}):
    lighter_by is how much lighter the pieces white has there are than black's.
    """
    out = {}
    for side, board in boards.items():
        shades = piece_shades(image, camera_in_base, board, position, pieces, k, d, keep_out)
        whites = [v for n, v in shades.items() if position[n].isupper()]
        blacks = [v for n, v in shades.items() if position[n].islower()]
        enough = min(len(whites), len(blacks)) >= PIECES_SEEN_MIN
        out[side] = {'lighter_by': round(float(np.median(whites) - np.median(blacks)), 3) if enough else None,
                     'white_pieces': len(whites), 'black_pieces': len(blacks)}
    scored = sorted((s for s in out if out[s]['lighter_by'] is not None), key=lambda s: -out[s]['lighter_by'])
    if not scored:
        return None, out
    best = out[scored[0]]['lighter_by']
    if best < WHITE_MARGIN or (len(scored) > 1 and best - out[scored[1]]['lighter_by'] < WHITE_MARGIN):
        return None, out
    return scored[0], out


def find_white(wc, args, warm, cam, k, d, board, pair, folder):
    """
    White's side, of `pair`, from one more shot, the pieces set up on the measured `board`
    (named with white on pair[0]). Returns (side or None, what was seen, for the record).
    """
    import cv2  # noqa: PLC0415
    import board_find as bf  # noqa: PLC0415
    position = cb.parse_fen(args.fen or cb.START)
    args.any_view = True
    try:
        shots = capture_shots(
            wc, args, 1,
            '\n  WHITE\'S SIDE. Now set the pieces up on the board, ' + (
                'as FEN says' if args.fen else 'as a game starts') + ', and hold the arm again so the wrist '
            'camera sees the whole board, still. SPACE takes the shot. The lighter army is taken for '
            'white, whatever its shade. Q skips: white then sits where it did for the last board.',
            folder=folder, prefix='pieces')[0]
    finally:
        args.any_view = False
    if not shots:
        return None, {'how': 'no shot of the pieces taken'}
    shot = shots[0]
    image = cv2.imread(str(folder / shot['image']))
    cib = warm.link_pose(shot['q']) @ cam
    record = {'image': f'{folder.relative_to(ROOT)}/{shot["image"]}', 'fen': cb.to_fen(position)}
    try:
        # Through the joints the grid comes out a few mm warped: the first look's fit allowed.
        found = bf.find(image, board.laid_flat(float(board.centre[2])), cib, k, d, rms_max=LOOK_FIRST_RMS,
                        wide=LOOK_WIDE)
    except (bf.NotFound, ValueError) as exc:
        # Through the joints alone the squares may be read 10 mm off: what is behind a piece unknown.
        return None, {**record, 'how': f'the board not found in the picture ({exc})'}
    masks = finger_masks(warm, shot['q']['gripper'])
    keep_out = cv2.dilate((masks['fixed'] | masks['moving']).astype(np.uint8), np.ones((15, 15), np.uint8)) > 0
    side, scores = white_by_pieces(image, cib, {pair[0]: found['board'], pair[1]: half_turned(found['board'])},
                                   position, cb.load_pieces(args.pieces or cb.PIECES), k, d, keep_out)
    return side, {**record, 'how': f'the board found in the picture: {found["how"]}', 'sides': scores}


#: On a Mac a closed OpenCV window stays on screen, frozen, until it gets a few event cycles
#: (2026-12-21 20:05: it hid the question asked in Terminal behind it).
WINDOW_CLOSE_CYCLES = 5


def close_windows(title=None):
    """Close the camera window (`title`; all of them if None) so that it is gone from the screen."""
    import cv2  # noqa: PLC0415
    if title is None:
        cv2.destroyAllWindows()
    else:
        cv2.destroyWindow(title)
    for _ in range(WINDOW_CLOSE_CYCLES):
        cv2.waitKey(1)


def capture_shots(wc, args, count, prompt, folder=None, prefix='shot'):
    """
    Shots of the board from the limp arm, held still by hand: each the
    joints and the picture at one moment. With no args.camera, the wrist
    camera is found first, by its fingers (find_wrist_camera). Returns
    (shots, model, k, d, wrist arm, link -> camera, folder).
    """
    import cv2  # noqa: PLC0415
    import camera_host  # noqa: PLC0415
    profile = wc.load_profile()
    warm = wc.Arm(profile)
    model, k, d = wc.load_lens()
    servos = bus.Bus(args.port or bus.find_port())
    on = [n for n, t in servos.torque_state().items() if t]
    if on:
        raise RuntimeError(f'torque is on for {", ".join(on)}: the arm is holding itself (after a move, at '
                           'its upright rest). This never moves the arm: let it down first, make chess-rest, '
                           'then run this again holding it.')
    if args.camera is None:
        try:
            number, args.cameras_tried = wrist_camera_number(servos, warm, model)
        except RuntimeError:
            servos.link.close()
            raise
        args.camera = str(number)
        # Opened again at once after the search let it go, it gave no first picture (2026-12-21
        # 19:55): a pause first, and opened again as the looks are if it still does not.
        time.sleep(CAMERA_PAUSE_S)
    try:
        camera = open_look_camera(args.camera, model)
    except RuntimeError:
        servos.link.close()
        raise
    folder = folder or OUT / f'{args.what}-{stamp()}'
    folder.mkdir(parents=True, exist_ok=True)
    shots, last_q, still_since = [], None, time.monotonic()
    say(prompt)
    try:
        while len(shots) < count:
            q = servos.positions()
            ok, frame = camera.read()
            if not ok:
                raise RuntimeError('the camera stopped giving pictures')
            now = time.monotonic()
            if last_q is None or max(abs(q[n] - last_q[n]) for n in q) > wc.STILL_RAD:
                still_since = now
            last_q = q
            corners = camera_host.find_corners(frame, cb.PATTERN)
            if corners is not None and camera_host.edge_width(frame, cb.PATTERN, corners) > camera_host.MAX_EDGE_PX:
                corners = None
            view = frame.copy()
            still = now - still_since >= wc.STILL_S
            if corners is not None:
                cv2.drawChessboardCorners(view, cb.PATTERN, corners, True)
            text = [f'{len(shots)} of {count} taken', 'board: ' + ('found' if corners is not None
                                                                     else 'NOT all in view'),
                    'still' if still else 'moving']
            for i, line in enumerate(text):
                cv2.putText(view, line, (10, 25 + 24 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
            cv2.imshow('chess board, from the wrist camera: Q stops', view)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord('q'), 27):
                break
            needs_corners = not getattr(args, 'any_view', False)
            if still and (corners is not None or (not needs_corners and key == ord(' '))):
                q2 = servos.positions()
                if max(abs(q2[n] - q[n]) for n in q) > wc.STILL_RAD:
                    continue
                name = f'{prefix}-{len(shots)}.png'
                cv2.imwrite(str(folder / name), frame)
                shots.append({'image': name, 'q': {n: float(v) for n, v in q.items()},
                              'counts': servos.counts(),
                              'corners': None if corners is None else corners.reshape(-1, 2).tolist()})
                say(f'  took {name}' + ('' if corners is not None else ' (the board\'s corners not found)')
                    + '; joints, deg: ' + ', '.join(f'{n} {math.degrees(v):+.0f}' for n, v in q.items()))
                still_since = now + 1.0     # the next one wants another still moment, a little later
    finally:
        camera.release()
        close_windows()
        servos.link.close()
    return shots, model, k, d, warm, camera_on_link(warm), folder


def cmd_board(args):
    import cv2  # noqa: PLC0415
    import wrist_camera as wc  # noqa: PLC0415
    args.what = 'board'
    shots, model, k, d, warm, cam, folder = capture_shots(
        wc, args, args.shots,
        '\n  BOARD. Take every piece off the board. The arm is limp: hold it so the wrist camera '
        'sees the WHOLE board (about 30 cm above its middle, looking down), still. Each still '
        f'moment with all 49 inner corners in view is one shot; {args.shots} of them, a little '
        'apart. Q stops.')
    if len(shots) < 1:
        say('  no shot taken')
        return 1
    images = [cv2.imread(str(folder / s['image'])) for s in shots]
    keep_out = grid_keep_out(warm, shots[0]['q'])
    for shot, image in zip(shots, images):
        if shot.get('corners') is None or image is None:
            continue
        if keep_out is not None and keep_out.shape != image.shape[:2]:
            keep_out = None
        corners, moved, _ = grid_named_right(image, shot['corners'], k, d, keep_out)
        if moved != (0, 0):
            shot['corners'] = corners.tolist()
            shot['grid_moved'] = list(moved)
    moved = [s['image'] for s in shots if s.get('grid_moved')]
    if moved:
        say(f'  the finder took the board\'s edge for a row of corners in {len(moved)} of {len(shots)} shots '
            f'({", ".join(moved)}): their squares named one over, as the frame past that edge says')
    # White's side: given, else its pair from the squares' shades now, which of the two from the
    # pieces after the board is measured.
    pair = (args.white,) if args.white else side_pair(wc, warm, cam, shots, images, k, d, pan_axis())
    off = shifted_shots(wc, warm, cam, shots, images, k, d, pair[0], pan_axis())
    for n in off:
        say(f'  {shots[n]["image"]} not used: its grid of corners is a square off (the light strip along '
            'the board\'s edge taken for a row of corners)')
    dropped = [shots[n] for n in off]
    shots = [s for n, s in enumerate(shots) if n not in off]
    board, mean, _, report = board_from_shots(wc, warm, cam, shots, k, d, pair[0], pan_axis())
    image = cv2.imread(str(folder / shots[0]['image']))
    dark, light = colour_check(wc, image, warm.link_pose(shots[0]['q']) @ cam, board, k, d)
    say(f'\n  {report["shots"]} shots; each puts the board {", ".join(map(str, report["apart_mm"]))} mm '
        f'and {", ".join(map(str, report["apart_deg"]))} deg from their mean')
    c = board.centre * 1000
    say(f'  the board\'s middle at x {c[0]:.0f}  y {c[1]:.0f}  z {c[2]:.1f} mm from the arm\'s base; '
        f'tilted {board.tilt_deg():.1f} deg from the base\'s level')
    doubts = board_doubts(board, report['apart_mm'])
    if max(report['apart_mm']) > BOARD_APART_WARN:
        say(f'  the shots disagree: the board is known to about {mean_spread_mm(report["apart_mm"]):.0f} mm. '
            'More shots, each held still a moment longer, narrow that (ARGS="--shots 6").')
    if dark is not None:
        ok = dark < light
        say(f'  colours: the squares a1 should share {dark:.0f}, the others {light:.0f} (0 black, 255 '
            f'white): {"a1 is dark, as it should be" if ok else "a1 comes out LIGHT"}')
        if not ok:
            say('  WARN  either white is not on the side given, or the board is turned a quarter: '
                'from white\'s side the corner square on the right is light. Check, then run again.')
    def record_for(board, white, white_by, white_seen):
        record = {
            'what': 'the chess board in the SO-101\'s base frame, from the wrist camera',
            'date': datetime.date.today().isoformat(),
            'provenance': 'measured',
            'method': 'skills/chess/chess_mover.py board: the limp arm held still by hand, the wrist camera '
                      'on the empty board; per shot base -> gripper (joints, URDF) -> camera (the '
                      'profile\'s camera block) -> board (solvePnP on the 7 x 7 inner corners, the '
                      'measured lens); the mean of the shots',
            'white_sits': white,
            'white_by': white_by,
            **({'white_seen': white_seen} if white_seen else {}),
            'camera': str(args.camera),
            'camera_by': 'its fingers' if getattr(args, 'cameras_tried', None) else 'given',
            **({'cameras_tried': {n: s for n, s in args.cameras_tried.items()}}
               if getattr(args, 'cameras_tried', None) else {}),
            'calibration': warm.profile['calibration']['record'],
            'zeros': {n: warm.profile['joints'][n]['zero_count'] for n in shots[0]['counts']},
            'camera_block': warm.part['camera'],
            'lens': str(wc.LENS.relative_to(ROOT)),
            'board': board.as_record(),
            'corner0_in_base': [[round(float(v), 6) for v in row] for row in mean],
            'fit': {**report, 'colours': None if dark is None else {
                'dark_squares': round(dark, 1), 'light_squares': round(light, 1), 'a1_dark': bool(dark < light)}},
            'tilt_deg': round(board.tilt_deg(), 2),
            'mean_known_to_mm': round(mean_spread_mm(report['apart_mm']), 1),
            'squares_mm': board.squares_mm(),
            'shots': [{'image': f'{folder.relative_to(ROOT)}/{s["image"]}',
                       'q': {n: round(v, 5) for n, v in s['q'].items()}, 'counts': s['counts'],
                       **({'grid_moved': s['grid_moved']} if s.get('grid_moved') else {})} for s in shots],
        }
        if dropped:
            record['shots_a_square_off'] = [{'image': f'{folder.relative_to(ROOT)}/{s["image"]}',
                                             'q': {n: round(v, 5) for n, v in s['q'].items()}} for s in dropped]
        if args.surface:
            record['surface_mm'] = args.surface if args.surface == 'measured' else float(args.surface)
        if doubts:
            record['not_used'] = doubts
        return record

    path = cb.RECORDS / f'chess-board-{folder.name.removeprefix("board-")}.yaml'
    white, white_by, white_seen = pair[0], 'given' if args.white else None, None
    if not args.white and doubts:
        white_by = 'not looked for: the board is not used'
    elif not args.white:
        # The shots kept now: a run stopped before white's side is known keeps them.
        early = record_for(board, None, 'not known yet', None)
        early['not_used'] = ['white\'s side not known']
        path.write_text(yaml.safe_dump(early, sort_keys=False))
        last = last_board().get('white_sits')
        say(f'\n  the squares\' shades put white {pair[0]} or {pair[1]}: seen from the arm, the dark corner '
            f'squares are {DARK_CORNERS[pair[0]]}')
        if last and last not in pair:
            say(f'  NOTE  the last board had white {last}, its dark corners {DARK_CORNERS[last]}: this board is '
                f'turned a quarter from that. If white still sits {last}, turn the board a quarter, then run '
                'again (Q in the camera window, then q).')
        side, white_seen = find_white(wc, args, warm, cam, k, d, board, pair, folder)
        for s, seen in (white_seen.get('sides') or {}).items():
            say(f'  white {s}: ' + (f'the pieces white would have there {seen["lighter_by"]:+.2f} lighter than '
                                    'black\'s (as a share of the light squares\' brightness)'
                                    if seen['lighter_by'] is not None else 'too few pieces of each army seen')
                + f' ({seen["white_pieces"]} white and {seen["black_pieces"]} black pieces seen)')
        if side:
            white, white_by = side, 'the pieces: the lighter army is white'
            if last and last != side:
                say(f'  NOTE  the last board had white {last}. Turned round since? If not, say it: '
                    f'make chess-board WHITE={last}')
        elif last in pair:
            white, white_by = last, 'the last board (the pieces did not say)'
            say(f'  the pieces did not say clearly ({white_seen["how"]}): white sits {last}, as for the last board')
        else:
            while True:
                typed = pp.ask(f'The pieces did not say. Type here where white sits, seen from the arm: '
                               f'{pair[0]} or {pair[1]} (q stops)')
                if typed in pair:
                    break
                if typed == 'q':
                    say(f'  stopped: the shots kept in {path.relative_to(ROOT)}, not used (white\'s side not known)')
                    return 1
                if typed in cb.SIDES:
                    say(f'  with white {typed} the dark corners would be {DARK_CORNERS[typed]}: this board is turned '
                        'a quarter for that. Turn it a quarter and run again (q now)')
                else:
                    say(f'  type {pair[0]} or {pair[1]}, or q')
            white, white_by = typed, 'typed'
        say(f'  white sits {white} ({white_by})')
        if white != pair[0]:
            board = half_turned(board)
    for sq in ('a1', 'h1', 'a8', 'h8'):
        p = board.centre_of(sq) * 1000
        say(f'  {sq} at x {p[0]:+.0f}  y {p[1]:+.0f}  z {p[2]:.1f} mm')
    record = record_for(board, white, white_by, white_seen)
    path.write_text(yaml.safe_dump(record, sort_keys=False))
    if doubts:
        wrong_camera = len(doubts) > 1 or 'apart' not in doubts[0]
        say(f'\n  wrote {path.relative_to(ROOT)}, NOT to be used: {"; ".join(doubts)}. ' + (
            'That is not the wrist camera looking at a board lying flat: the window showed the room? '
            'Then the wrist camera has another number: make chess-board WRIST_CAMERA=<0, 1, ...>'
            if wrong_camera else
            'Hold the arm still a moment longer for each shot, and run again.'))
        return 1
    cb.BOARD_LATEST.write_text(path.name + '\n')
    say(f'\n  wrote {path.relative_to(ROOT)}. Next: make chess-reach')
    return 0


@functools.lru_cache(maxsize=1)
def _pan_axis():
    profile = bus.load_profile()
    chain = kin.Chain(bus.arm_urdf(bus.URDF.read_text(), profile['joints']),
                      target=profile['arm']['tool_frame'], base=profile['arm']['base_frame'])
    return tuple(chain.first_joint[:2])


def pan_axis():
    """Where the pan axis meets the table, from the URDF (no arm needed)."""
    return np.array(_pan_axis())


#: A board measured from the wrist camera that is believable: lying about flat on the arm's
#: table (the arm may stand on a riser), the shots agreeing. 2026-12-21, the real board held
#: over by hand: 17, 9, 9 mm from the shots' mean (the limp arm's joints give a little each,
#: 30 cm out); the Mac's own camera through the wrist's joints: 650 mm under, 49 deg, 66 mm.
BOARD_TILT_MAX = 8.0        # deg from the base's level
BOARD_HEIGHT_MM = (-150, 150)   # the playing surface, from the base's bottom
BOARD_APART_MAX = 30.0      # mm, a shot from the shots' mean: more, and the board is not used
BOARD_APART_WARN = 10.0     # mm: more, and how far to trust it is said


def board_doubts(board, apart_mm):
    """What makes a measured board unbelievable ([] when nothing does)."""
    out = []
    z = board.centre[2] * 1000
    if not BOARD_HEIGHT_MM[0] <= z <= BOARD_HEIGHT_MM[1]:
        out.append(f'its middle is {abs(z):.0f} mm {"below" if z < 0 else "above"} the arm\'s base')
    if board.tilt_deg() > BOARD_TILT_MAX:
        out.append(f'it is tilted {board.tilt_deg():.0f} deg from level')
    if apart_mm and max(apart_mm) > BOARD_APART_MAX:
        out.append(f'the shots put it up to {max(apart_mm):.0f} mm apart')
    return out


def mean_spread_mm(apart_mm):
    """About how far the shots' mean may be off: their scatter over the root of their count."""
    return math.sqrt(sum(a * a for a in apart_mm) / max(1, len(apart_mm) - 1)) / math.sqrt(len(apart_mm))


def load_board(path=None, pieces=None, plan=True):
    """
    The measured board, laid flat: its middle and turn from the camera,
    its top at the record's surface_mm, else the pieces file's board
    thickness (the board on the arm's own table). The camera's height
    and tilt come through every joint's small error: 2026-12-21 it put
    the far corner 15 mm low, tilted 4 deg, where both the board and
    the arm stand on one table. surface_mm: measured keeps them.
    """
    if path is None:
        if not cb.BOARD_LATEST.exists():
            raise FileNotFoundError('no board yet: make chess-board first')
        path = cb.RECORDS / cb.BOARD_LATEST.read_text().strip()
    path = pathlib.Path(path)
    record = yaml.safe_load(path.read_text())
    if record.get('not_used'):
        raise ValueError(f'{path.name} is not to be used ({"; ".join(map(str, record["not_used"]))}): '
                         'make chess-board again')
    board = cb.Board.from_record(record)
    doubts = board_doubts(board, (record.get('fit') or {}).get('apart_mm'))
    if doubts:
        raise ValueError(f'{path.name} is not a believable board ({"; ".join(doubts)}): '
                         'make chess-board again')
    surface = record.get('surface_mm', (pieces or {}).get('board_thickness_mm'))
    if surface is not None and surface != 'measured':
        flat = board.laid_flat(float(surface) / 1000)
        low = [(flat.centre_of(s) - board.centre_of(s))[2] * 1000 for s in ('a1', 'h1', 'a8', 'h8')]
        say(f'  the board laid flat, its top {float(surface):.0f} mm up (the camera had its corners '
            f'{min(low):+.0f} to {max(low):+.0f} mm off that, tilted {board.tilt_deg():.1f} deg)')
        board = flat
    if pieces is not None and plan:
        board = cb.Board(board.centre + ARM_LOW * board.up, board.file_axis, board.rank_axis,
                         board.up, board.square)
        say(f'  planned as if {ARM_LOW * 1000:.0f} mm higher: the arm reaches that much low (ARM_LOW)')
    return board, record, path


def board_at(text):
    """
    'x,y,turn[,height]' (mm from the pan axis, deg; the playing surface's
    height over the table, mm, 0 if left out) -> a Board where the user
    might put it, for `reach`.
    """
    values = [float(v) for v in text.split(',')]
    if len(values) not in (3, 4):
        raise ValueError(f'{text!r}: x,y,turn or x,y,turn,height')
    x, y, turn = values[:3]
    height = values[3] if len(values) == 4 else 0.0
    axis = pan_axis()
    a = math.radians(turn)
    rank_axis = np.array([math.cos(a), math.sin(a), 0.0])
    # As chess_board.orient: from white's side, up the ranks, the files run a to h to the right.
    file_axis = np.array([math.sin(a), -math.cos(a), 0.0])
    return cb.Board(np.array([axis[0] + x / 1000, axis[1] + y / 1000, height / 1000]), file_axis,
                    rank_axis, np.array([0.0, 0.0, 1.0]))


# ------------------------------------------------------------------ reach

def reach_square(arm, board, pieces, name, rise=0.05):
    """
    One square, at the lowest and the highest grip of the pieces, and for
    each piece that must be held along one line (a knight): the lines
    that work, the lean.
    """
    sizes = sorted(pieces['pieces'].values(), key=lambda s: s['grip_height_mm'])
    checks = [('low', sizes[0]), ('high', sizes[-1])]
    checks += [(piece, s) for piece, s in pieces['pieces'].items() if s.get('close_along')]
    out = {}
    for label, s in checks:
        try:
            g = plan_grip_at(arm, board, board.centre_of(name), board.up, s, [], rise, held=False,
                             every=True)
            arm.check_leg(f'{name} down', g['hover'], g['pinch'], 'vertical')
            arm.keep_clear_leg(f'{name} down', g['hover'], g['pinch'], g['jaw'])
            out[label] = {'tilt_deg': g['tilt'],
                          'lines': {line_name(o['line']): o['tilt'] for o in g['options']}}
        except (kin.Unreachable, PlanError) as exc:
            out[label] = {'refused': str(exc)}
    return out


def cmd_reach(args):
    planner = Planner()
    pieces = load_pieces(args.pieces)
    if args.board_at:
        board, source = board_at(args.board_at), f'assumed at {args.board_at} (mm from the pan axis, deg)'
    else:
        board, _, path = load_board(args.board, pieces)
        source = plain_path(path)
    names = [n.strip() for n in args.squares.split(',')] if args.squares else cb.all_squares()
    t0 = time.monotonic()
    result = {}
    for i, name in enumerate(names):
        result[name] = reach_square(planner, board, pieces, name)
        if args.verbose:
            print(f'  {name}: {result[name]}', flush=True)
        elif i % 8 == 7:
            print(f'  {i + 1} of {len(names)} squares', flush=True)
    refused = sorted(n for n, r in result.items() if any('refused' in v for v in r.values()))
    say(f'\n  reach, {source}; {time.monotonic() - t0:.0f} s')
    say('  lean of the jaw from straight down, deg, at the highest grip ("x": refused; a piece\'s '
        'letter: only that piece refused):')
    say('      ' + '   '.join(cb.FILES))
    letters = {name: letter.upper() for letter, name in cb.NAMES.items()}
    for rank in range(7, -1, -1):
        row = []
        for f in range(8):
            r = result.get(cb.square_name(f, rank))
            alone = [k for k, v in (r or {}).items() if 'refused' in v and k not in ('low', 'high')]
            row.append('  ' if r is None else ' x' if 'refused' in r['high'] or 'refused' in r['low']
                       else ' ' + ''.join(letters.get(k, '?') for k in alone) if alone
                       else f'{r["high"]["tilt_deg"]:g}')
        say(f'   {rank + 1} ' + ' '.join(f'{c:>3}' for c in row))
    for n in refused:
        say(f'  {n}: ' + '; '.join(f'{k} grip: {v["refused"]}' for k, v in result[n].items() if 'refused' in v))
    found = choose_capture_spot(planner, board, pieces)
    if found:
        (spot, _), tilt = found
        spot_ok = {'tilt_deg': tilt}
        say(f'  the spot off the board for captured pieces: x {spot[0] * 1000:.0f}  y '
            f'{spot[1] * 1000:.0f} mm, jaw {tilt} deg')
    else:
        spot, spot_ok = None, {'refused': 'no spot beside the board in reach'}
        say('  no spot off the board in reach for captured pieces')
    if args.board_at:
        return 0 if not refused else 2
    record = {
        'what': 'which squares of the chess board the SO-101 can grip a piece on, planned offline',
        'date': datetime.date.today().isoformat(),
        'provenance': 'computed',
        'method': 'skills/chess/chess_mover.py reach: per square, a grip planned with the jaws closing '
                  'along a file, a rank, a diagonal or square to the arm\'s reach, leaning up to '
                  f'{GRIP_TILTS[-1]} deg, at the lowest and the highest grip of the pieces; the '
                  'down leg checked (pick_place vertical rule, servo limits from the range map, the '
                  'camera mount\'s keep_clear rule), the gripper over the board. No neighbours.',
        'board': source,
        'pieces': plain_path(args.pieces or cb.PIECES),
        'tilts_deg': list(GRIP_TILTS),
        'refused': refused,
        'capture_spot_mm': None if spot is None else [round(float(v) * 1000, 1) for v in spot],
        'capture_spot': spot_ok,
        'squares': result,
    }
    path = cb.RECORDS / f'chess-reach-{stamp()}.yaml'
    path.write_text(yaml.safe_dump(record, sort_keys=False))
    (cb.RECORDS / 'chess-reach-latest.txt').write_text(path.name + '\n')
    say(f'\n  wrote {path.relative_to(ROOT)}')
    return 0


def load_reach(board_path):
    marker = cb.RECORDS / 'chess-reach-latest.txt'
    if not marker.exists():
        raise FileNotFoundError('no reach map yet: make chess-reach')
    record = yaml.safe_load((cb.RECORDS / marker.read_text().strip()).read_text())
    if record['board'] != plain_path(board_path):
        raise RuntimeError(f'the reach map is for {record["board"]}, not the board in use '
                           f'({board_path.name}): make chess-reach again')
    return record


# ------------------------------------------------------------------ the move, on the arm

def turn_to_leave(arm, board, q0, extra=math.radians(15)):
    """
    Where a folded arm the board is in the way of should be turned: (the
    pan that clears it with a margin, which way in words), or None when
    no turn of this fold does. The nearest pan out of the board's way,
    then `extra` more, within the pan's range, of the ways the jaw turns
    there without swinging low over the board (turn_aside_leg). The
    nearer way can be the one that swings it over: 2026-12-22 the range
    test kept the pan 3 deg short of where it had (-75.9 deg), so a fold
    facing the test board met that end turning left at -73, nearer than
    +75 to the right, was turned left and refused.
    """
    here = q0['shoulder_pan']
    best = None
    for sign in (1, -1):
        for k in range(1, 30):
            pan = here + sign * math.radians(5 * k)
            if not arm.lower['shoulder_pan'] <= pan <= arm.upper['shoulder_pan']:
                break
            q = dict(q0, shoulder_pan=pan)
            try:
                arm.exit_leg(q, arm.tuck(q), board)
            except PlanError:
                continue
            aim = pan + sign * extra
            aim = min(max(aim, arm.lower['shoulder_pan'] + 0.05), arm.upper['shoulder_pan'] - 0.05)
            try:
                arm.turn_aside_leg(q0, dict(q0, shoulder_pan=aim), board)
            except PlanError:
                break              # farther that way the turn starts the same
            if best is None or abs(aim - here) < abs(best - here):
                best = aim
            break
    if best is None:
        return None
    # Which board corner nearest the arm the jaw swings toward, as the arm turns that way.
    jaw = lambda pan: arm.tool_at(dict(q0, shoulder_pan=pan))[:2]  # noqa: E731
    step = jaw(here + math.copysign(0.2, best - here)) - jaw(here)
    corners = {sq: board.centre_of(sq)[:2] for sq in ('a8', 'h8', 'a1', 'h1')}
    near = sorted(corners, key=lambda sq: np.linalg.norm(corners[sq] - arm.tool_at(q0)[:2]))[:2]
    toward = max(near, key=lambda sq: float(step @ (corners[sq] - jaw(here))))
    clockwise = float(np.cross(np.append(jaw(here) - pan_axis()[:2], 0), np.append(step, 0))[2]) < 0
    return best, (f'{"clockwise" if clockwise else "anticlockwise"} seen from above, the jaw '
                  f'swinging toward the {toward} corner, to end beside the board')


def check_start(arm):
    """
    Where the arm is: over the board or at the upright rest (held there
    after the last move), the folded rest, or wherever a hand left it. Every leg is planned from
    the pose it is really in; 2026-12-21 hand folds came out 68..90 deg at
    the elbow and 75..92 at the wrist (the camera mount resting on the
    upper arm stops the elbow when the wrist is bent all the way), all of
    them fine to leave. Only a pose the way out cannot be planned from is
    refused (plan_move), with how to fold it.
    """
    q = pp.show_state(arm)
    if at_look(q):
        say('  over the board, where it waits between moves')
    elif at_park(q):
        say('  at the upright rest')
    elif at_rest(q):
        say('  folded')
    else:
        say('  not quite the folded rest: every leg is checked from where it is')
    return q


def fold_advice(arm, q):
    """What to do with a hand-left pose the way out of failed from."""
    if at_rest(q) or at_park(q) or at_look(q):
        return ''
    return (' Fold it by hand: the shoulder back, the elbow bent down until the jaw is low by the '
            'table (the wrist not bent all the way: then the camera mount stops the elbow), '
            'turned to the side of the board; then run again.')


def lowered(board):
    """A board as the plans use it (ARM_LOW higher) as the camera sees it."""
    return cb.Board(board.centre - ARM_LOW * board.up, board.file_axis, board.rank_axis,
                    board.up, board.square)


def stands_at(eye, founds, square, sizes, keep):
    """
    Where the dark piece on `square` stands on it, by its foot, in each picture of a look (the board found
    in it, the picture, where the camera was): board_find.find_foot's answer, 'off_mm' their mean; or
    {'not_found': why}, where one does not show it. In that too, where it is there: 'unsure', not surely where, or
    they disagree; 'too_far', from its square's middle.
    """
    import board_find as bf  # noqa: PLC0415
    try:
        feet = [bf.find_foot(image, found, square, sizes, cib, eye.k, eye.d, keep) for found, image, cib in founds]
    except bf.Unsure as exc:
        return {'not_found': str(exc), 'unsure': True}
    except bf.TooFar as exc:
        return {'not_found': str(exc), 'too_far': True}
    except bf.NotFound as exc:
        return {'not_found': str(exc)}
    return agreed(feet)


def agreed(feet):
    """A foot as each picture of one look has it, as one: 'off_mm' their mean; 'not_found', 'unsure': too far apart."""
    off = np.array([foot['off_mm'] for foot in feet])
    apart = float(np.linalg.norm(off - off[0], axis=1).max())
    if apart > LOOK_AGREE * 1000:
        return {'not_found': f'its pictures put it {apart:.1f} mm apart', 'unsure': True}
    return dict(feet[-1], off_mm=[round(float(v), 1) for v in off.mean(axis=0)])


def hangs_at(arm, eye, founds, joints, square, sizes, shares, keep, hang=None, stays=True):
    """
    Where the foot of the dark piece in the jaws is over `square`, in each picture of a look (as stands_at; `joints`:
    the arm's at each): board_find.find_held's answer, 'off_mm' their mean, 'hang' from the grip point to the foot, in
    the hand's frame (m: it goes with the hand); or {'not_found': why}. `hang`: as an earlier look had it, if one did:
    it is looked for near there and, not found, has as 'off_mm' where it is if it still hangs so, if that `stays`.
    """
    import board_find as bf  # noqa: PLC0415
    arm.use_grip(grip_offset(sizes, True))
    lever = sizes['grip_height_mm'] / 1000 + ARM_LOW         # gripped with the board taken for that much higher
    feet, hangs, if_so = [], [], []
    why = None
    for (found, image, cib), q in zip(founds, joints):
        turn, grip = arm.pose(q)[:3, :3], arm.pinch_at(q)
        if hang is not None and stays:
            hand = bf.hand_by_corners(found, square, cib, eye.k, eye.d)
            if_so.append(found['board'].offset_mm(square, hand[:3, :3] @ (grip + turn @ hang) + hand[:3, 3]))
        try:
            feet.append(bf.find_held(image, found, square, sizes, shares, grip, lever, cib, eye.k, eye.d, keep,
                                     None if hang is None else turn @ hang))
            hangs.append(turn.T @ feet[-1]['hang'])
        except bf.NotFound as exc:
            why = why or str(exc)
    got = {'not_found': why} if why else agreed(feet)
    if 'off_mm' in got:
        return dict(got, hang=np.mean(hangs, axis=0))
    if if_so:
        got['off_mm'] = [round(float(v), 1) for v in np.mean(if_so, axis=0)]
    return got


def foot_there(stands):
    """Whether the piece stands on its square at all, by stands_at's answer: surely where, or not, or too far off."""
    return any(n in stands for n in ('off_mm', 'unsure', 'too_far'))


def near_look(arm, eye, board, square, folder, name, corners_min=NEAR_CORNERS, windows=(NEAR_SLIDE_MAX,), foot=None,
              held=None, last=None):
    """
    The arm still over `square`: the board found close by, near `board` (as the plans use
    it): within the first of `windows` (m), else the next. Returns (the board found, as the
    plans would use it, or None; the finder's answer or why not; the picture saved). With `foot`, (the
    sizes of the dark piece on it, the pixels the fingers are not over), also where that stands: in the
    answer's 'stands' (stands_at). With `held` (what hangs_at wants from the sizes on), where the foot of
    the one in the jaws is: in its 'held'.
    With `last`, the board as the look before this one at the square found it, near that first. `board` is what
    the arm goes by, turned as the look over the whole board had it, and close by it is seen up to 4 deg from that:
    2026-12-31 18:01, over a6, "the squares go on past where the board's edge should be", and nothing had moved.
    Of 213 such looks, 12-22 to 12-31, 193 found the board near `board` alone, and 197 find it so.
    """
    import board_find as bf  # noqa: PLC0415
    import cv2  # noqa: PLC0415
    tried = [(lowered(b), window) for b in (last, board) if b is not None for window in windows]
    for _ in range(LOOK_AGAIN + 1):
        shots = eye.pictures(arm, least=CLOSE_SETTLE_S)
        founds, why, unsteady = [], None, False
        for image, q in shots:
            cib = eye.camera_in_base(q)
            try:
                for n, (prior, window) in enumerate(tried):
                    try:
                        found = bf.find_close(image, prior, cib, eye.k, eye.d, NEAR_RMS, corners_min, window)
                        break
                    except bf.NotFound:
                        if n == len(tried) - 1:
                            raise
                founds.append((found, image, cib))
            except bf.NotFound as exc:
                why, shots = str(exc), [(image, q)]       # the picture kept: the one it was not found in
                break
        if why is None:
            apart = max(np.linalg.norm(f['board'].centre_of(square) - founds[0][0]['board'].centre_of(square))
                        for f, _, _ in founds) * 1000
            if apart > LOOK_AGREE * 1000:
                why, unsteady = f'its pictures put the square {apart:.1f} mm apart: was the arm still?', True
        if not unsteady:
            break
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / f'{name}.png'
    cv2.imwrite(str(folder / f'{name}-raw.png'), shots[-1][0])
    (folder / f'{name}-raw.yaml').write_text(yaml.safe_dump({'joints_rad': pp.rounded(shots[-1][1]),
                                                             'why_not': why}, sort_keys=False))
    if why is not None:
        cv2.imwrite(str(path), shots[-1][0])
        return None, why, path
    found, image, cib = founds[-1]
    if foot is not None:
        found['stands'] = stands_at(eye, founds, square, *foot)
    if held is not None:
        found['held'] = hangs_at(arm, eye, founds, [q for _, q in shots], square, *held)
    cv2.imwrite(str(path), bf.draw(image, found, cib, eye.k, eye.d))
    return planning(found['board']), found, path


def occupied_at(position, steps, k):
    """The pieces standing while step k's piece is held: the steps before it made, its own off."""
    out = dict(position)
    for p in steps[:k]:
        out.pop(p['from'], None)
        if p['to'] != cb.CAPTURED:
            out[p['to']] = p['piece']
    out.pop(steps[k]['from'], None)
    return out


def another_line(arm, board, pieces, plan, k, p, point, here=None):
    """
    Step k's pick planned again at `point` (on the board), the jaws closing along another line than
    now: one the wrist turns no more than CARRY_TURN to, and on from, every leg checked from `here`
    (over the old one, if not given). Raises PlanError or kin.Unreachable.
    """
    old, last = p['pick'], None
    near = (obstacles(board, pieces, occupied_at(plan['position'], plan['steps'], k), p['from'])
            + ground(board, pieces, p['from'])[1])
    grips = plan_grip_at(arm, board, point, board.up, p['sizes'], near, p['rise_mm'] / 1000, held=False,
                         lines=[ln for ln in lines_for(p['sizes']) if list(ln) != list(old['line'])],
                         seed=old['pinch'], every=True)['options']
    for g in sorted(grips, key=grip_rank):
        roll = g['hover']['wrist_roll']
        if max(abs(roll - old['hover']['wrist_roll']), abs(roll - p['place']['hover']['wrist_roll'])) > CARRY_TURN:
            continue
        new = dict(p, pick=dict(g, slant=False))
        try:
            check_again(arm, board, pieces, plan, k, new, 'pick', old['hover'] if here is None else here)
        except PlanError as exc:
            last = exc
            continue
        return new
    raise last or PlanError('every other line turns the wrist too far')


def check_again(arm, board, pieces, plan, k, p, which, here):
    """The legs a step planned again on `board` goes along, from `here`: raises PlanError."""
    occupied = occupied_at(plan['position'], plan['steps'], k)
    over = (board.centre, board.up)
    if which == 'pick':
        check_step(arm, board, pieces, occupied, p, here, plan['tuck'], p.get('board_place', plan['board']))
        missed_leg(arm, board, pieces, occupied, p, plan)
        return
    b, held, open_b = p['to'], (p['held_jaw'], p['sizes']), (p['place']['jaw'], None)
    after = dict(occupied, **{b: p['piece']})     # up from it the jaws go round it, as check_step has it
    on = plan['steps'][k + 1]['pick']['hover'] if k + 1 < len(plan['steps']) else plan['park']
    for name, qa, qb, rule, (jaw, holding), standing in (
            (f'over {b}, where the camera sees it', here, p['place']['hover'], 'transit', held, occupied),
            (f'over {b} -> down', p['place']['hover'], p['place']['pinch'], 'vertical', held, occupied),
            (f'{b} -> up', p['place']['pinch'], p['place']['hover'], 'vertical', open_b, occupied),
            (f'over {b} -> on', p['place']['hover'], on, 'transit', open_b, after)):
        arm.check_leg(name, qa, qb, rule)
        arm.keep_clear_leg(name, qa, qb, jaw)
        arm.leg_clearance(name, qa, qb, jaw, over, obstacles(board, pieces, standing), holding)


def translated(board, shift):
    """A board moved `shift` (m, base frame), turned as it was."""
    return cb.Board(board.centre + np.asarray(shift, float), board.file_axis, board.rank_axis, board.up,
                    board.square)


def _mm_xy(v):
    """A base-frame vector, m, as the trials keep it: x and y, mm."""
    return [round(float(v[0]) * 1000, 1), round(float(v[1]) * 1000, 1)]


def _xy_m(v):
    return None if v is None else np.array([float(v[0]), float(v[1])]) / 1000


def looks_needed(step, which, board):
    """
    A step's looks as the trials kept them before they kept 'aim': how far aside of its plan
    the first look over the square found the hover needed the grip, and the first look down
    at it the pinch (base x, y, m; None where not seen). `board`: the record it was planned on.
    """
    def needed(off):
        return -(off[0] * board.file_axis + off[1] * board.rank_axis)[:2] / 1000
    over, down = step.get(f'near_{which}') or {}, step.get(f'down_{which}') or {}
    first, moved = None, np.zeros(2)
    piece = over.get('piece') or {}
    if piece.get('found'):
        first = piece['jaw_off_mm']
        if 'moved_mm' in piece:
            moved = moved + needed(first)
    else:
        tries = over.get('tries') or []
        for i, t in enumerate(tries):
            if 'jaw_off_mm' not in t:
                continue
            first = t['jaw_off_mm'] if first is None else first
            if (i < len(tries) - 1 or t.get('slant')) and not t.get('not_planned'):    # moved for
                moved = moved + needed(t['jaw_off_mm'])
    piece = down.get('piece') or {}
    if piece.get('found'):
        down_first = piece['jaw_off_mm']
    else:
        tries = [t for t in down.get('tries') or [] if 'jaw_off_mm' in t]
        down_first = tries[0]['jaw_off_mm'] if tries else None
    return (None if first is None else needed(first),
            None if down_first is None else moved + needed(down_first))


def landed_offset(trial, square):
    """
    Where the trial's looks after the move found the piece put on `square`, (toward h, toward 8)
    mm from its middle, the looks' mean; None if none was kept. A look marked not the landing,
    or farther off than LANDED_MAX, is left out; one measured again counts as measured again.
    """
    found = []
    for entry in trial.get('landed') or []:
        if entry.get('square') != square or entry.get('not_the_landing'):
            continue
        off = (entry.get('remeasured') or {}).get('offset_mm') or entry.get('offset_mm')
        if not off or off.get('files') is None or off.get('ranks') is None:
            continue
        files, ranks = float(off['files']), float(off['ranks'])
        if math.hypot(files, ranks) <= LANDED_MAX * 1000:
            found.append((files, ranks))
    return None if not found else tuple(np.mean(found, axis=0))


def looks_again(folder):
    """The trials' looks at the board judged again since (relearn.py): {trial: {step: {which: readings}}}."""
    try:
        return (yaml.safe_load((folder / LOOKS_AGAIN).read_text()) or {}).get('looks') or {}
    except (OSError, AttributeError, yaml.YAMLError):
        return {}


def aim_samples(folder=None):
    """
    The trials' looks over and down at each square, oldest first, as Aim learns from them:
    {'which', 'at' (the square's middle, base x, y), 'hover', 'pinch' (the grip shift each
    look needed, or None), 'landed' (a place: the shift its piece needed to land centred, hanging straight
    under the grip, where its landing was measured, else None), m, 'pair' (whether what one look needed
    beyond the other is to be learned from them)}. From each step's 'aim' where kept, as judged again where
    it was (looks_again), else worked out from its looks.
    A landing teaches only where the camera saw how the piece hung in the jaws ('hang'). Until 2026-12-31
    it did not look, and learned how each piece happened to hang as if that were the arm's: on the 20
    landings with others before them near there, the piece came down 3.9 mm from where the jaws were aimed
    with what was learned, and 3.7 without; a6a5 went from 5.0 to 8.1 by what a7a6 had taught.
    """
    folder = TRIALS if folder is None else pathlib.Path(folder)
    samples, boards, again = [], {}, looks_again(folder)

    def board_of(name):
        if name not in boards:
            try:
                boards[name] = cb.Board.from_record(yaml.safe_load((cb.RECORDS / name).read_text()))
            except (OSError, TypeError, KeyError, ValueError, yaml.YAMLError):
                boards[name] = None
        return boards[name]
    for path in sorted(folder.glob('chess-*.yaml')):
        try:
            trial = yaml.safe_load(path.read_text()) or {}
        except (OSError, yaml.YAMLError):
            continue
        name = str(trial.get('board'))
        for k, step in enumerate(trial.get('steps') or []):
            for which in ('pick', 'place'):
                square = step.get('from') if which == 'pick' else step.get('to')
                if not square or square in (cb.CAPTURED, 'off the board'):
                    continue
                kept = (step.get('aim') or {}).get(which)
                hang = None if kept is None else _xy_m(kept.get('hang_mm'))
                landed = (landed_offset(trial, square) if which == 'place' and step.get('placed')
                          and trial.get('outcome') == 'done' and hang is not None else None)
                if kept is not None:
                    kept = {**kept, **((again.get(path.stem) or {}).get(k) or {}).get(which, {})}
                    hover, pinch, at = _xy_m(kept.get('hover_mm')), _xy_m(kept.get('pinch_mm')), kept.get('at_mm')
                    released = _xy_m(kept.get('shift_mm'))
                else:
                    board = board_of(name)
                    if board is None:
                        continue
                    (hover, pinch), at = looks_needed(step, which, board), board.centre_of(square)[:2] * 1000
                    released = None
                by_a_hand = above = False
                hands = step.get('by_hand') or {}
                hand = hands.get(which) or {}
                if (which == 'pick' and pinch is None and not hand.get('moves')
                        and (hands.get('above') or {}).get('moves')):
                    hand, above = hands['above'], True
                if landed is not None and board_of(name) is not None and released is not None:
                    board = board_of(name)
                    landed = released + hang - (landed[0] * board.file_axis + landed[1] * board.rank_axis)[:2] / 1000
                elif hand.get('moves') and kept is not None and (hand.get('held') or which == 'place' and step.get('placed')):
                    # Moved by hand until it was right: that is where it should go, less how far off its
                    # square's middle the piece itself stood; or, put down, how far aside it hung in the jaws.
                    stood = _xy_m(kept.get('piece_mm')) if which == 'pick' else None if hang is None else -hang
                    landed, by_a_hand = released if stood is None else released - stood, True
                else:
                    landed = None
                # Until 2026-12-23 a pawn was found by a circle in the picture, now and then the wrong one
                # of its head's and its collar's: fine on the mean, 7 to 9 mm off between two looks.
                # What the pinch needs beyond what the hover saw is not learned from those (they
                # keep no 'score'). Replayed, that brings 12 of the 13 picks since within 2.5 mm, not 11.
                pawns = [(step.get(look) or {}).get('piece') or {} for look in ('near_pick', 'down_pick')]
                pair = which == 'place' or not any(s.get('found') and 'score' not in s for s in pawns)
                if at is not None and (hover is not None or pinch is not None or landed is not None):
                    samples.append({'which': which, 'at': _xy_m(at), 'hover': hover, 'pinch': pinch, 'pair': pair,
                                    'landed': landed, 'by_hand': by_a_hand,
                                    'above': by_a_hand and above, 'trial': path.stem, 'board': name})
    return samples


class Aim:
    """
    Where the arm needs its grip, learned from its own camera's looks (the trials): for each
    pick and place, how far aside of the plan the look over the square found the hover needed
    the grip, and the look down at it the pinch; and for a place whose landing was measured, and
    the piece seen hanging in the jaws before, how far a piece hanging straight would have needed it
    to land centred.
    A new pick or place is aimed by the shifts near it, nearest and newest counting most, each
    turned with the arm (along its reach and round its pan axis). The look over it then expects
    what the hover sees to differ from where the grip goes down as before, and the look down at
    it what the camera sees there to differ from where the pieces landed centred. The look over
    a square a piece is put down on moves the grip only for a rest clearly off (NEAR_KEEP_AIMED: a
    board slid, an aim not yet learned), the look down for the rest; the look over a pawn always
    does. Each difference is learned from the looks that saw both, so a few looks do not make one up.
    """

    def __init__(self, samples, axis=None, board=None, landings=True):
        self.samples, self.board = list(samples), board    # board: the record the move is planned on
        self.landings = landings                           # False: the wrist camera's looks alone
        self.axis = np.asarray(pan_axis() if axis is None else axis, float)[:2]

    @classmethod
    def from_trials(cls, folder=None, axis=None, board=None, landings=True):
        return cls(aim_samples(folder), axis, board, landings)

    def _polar(self, at):
        v = np.asarray(at, float)[:2] - self.axis
        r = float(np.hypot(*v))
        out = v / r if r > 1e-9 else np.array([1.0, 0.0])
        return r, math.atan2(out[1], out[0]), out, np.array([-out[1], out[0]])

    def _near(self, which, at):
        """[(weight, sample, turn)]: each look of `which`, newest first; turn: base x, y -> along its reach, across."""
        r, theta, _, _ = self._polar(at)
        near = []
        for rank, s in enumerate([s for s in self.samples if s['which'] == which][::-1]):
            ri, ti, out, across = self._polar(s['at'])
            arc = 0.5 * (r + ri) * math.remainder(ti - theta, 2 * math.pi)
            w = math.exp(-0.5 * (((ri - r) / AIM_SIGMA_R) ** 2 + (arc / AIM_SIGMA_ARC) ** 2)) * 0.5 ** (rank / AIM_HALF)
            if self.board is not None and s.get('board') != self.board:
                w *= AIM_OTHER
            near.append((w, s, np.array([out, across])))
        return near

    @staticmethod
    def _mean(near, value, prior=AIM_PRIOR):
        """
        Over the looks with a value (value(sample, turn): along, across; or that and its share of
        the look's weight; or None): (the weighted mean, "nothing" weighing `prior`; the weight;
        how many counted).
        """
        total, weight, count = np.zeros(2), 0.0, 0
        for w, s, turn in near:
            got = value(s, turn)
            if got is None:
                continue
            v, share = got if isinstance(got, tuple) else (got, 1.0)
            total, weight, count = total + w * share * v, weight + w * share, count + (w * share > 0.1)
        return total / (weight + prior), weight, count

    def guess(self, which, at):
        """
        For `which` ('pick' or 'place') at `at` (base x, y, m): {'shift' (3,): the grip moved by
        it; 'expect' (3,): where it goes down less what the hover sees; 'down_expect' (3,) or None:
        where the pieces landed centred less what the camera sees down there; 'looks', 'landings':
        how many went into it}, or None with nothing near. Where a person moved the jaw by hand
        (by_hand) counts as where a piece landed centred, for a pick too, where they weigh less
        (HAND_PICK_WEIGHT); 'down_share' is how far that is learned, 0 to 1.
        """
        near = self._near(which, at)

        def apart(a, b, turn):
            return None if a is None or b is None else turn @ (a - b)

        def share(s):
            return 1.0 if not s.get('by_hand') else HAND_PICK_WEIGHT if which == 'pick' else HAND_WEIGHT

        def told(s):
            """Where the grip should have gone: put right by hand, or, for a place, as its piece landed."""
            return s.get('landed') if s.get('by_hand') or (self.landings and which == 'place') else None
        paired = [entry for entry in near if entry[1].get('pair', True)]
        sag, _, _ = self._mean(paired, lambda s, t: apart(s['pinch'], s['hover'], t))
        gap, gap_weight, _ = self._mean(near, lambda s, t: None if told(s) is None or s['pinch'] is None else
                                        (apart(told(s), s['pinch'], t), share(s)), LANDED_PRIOR)

        def needed(s, t):
            if told(s) is not None and (which == 'place' or s['pinch'] is None):
                return t @ told(s), share(s)
            if s['pinch'] is not None:
                return t @ s['pinch'] + gap
            if s['hover'] is not None:
                return t @ s['hover'] + sag + gap, 0.5
            return None
        target, weight, looks = self._mean(near, needed)
        if weight < 0.05:
            return None
        landed = self._mean(near, lambda s, t: None if told(s) is None else t @ told(s))[2]
        _, _, out, across = self._polar(at)

        def base(v):
            return np.append(v[0] * out + v[1] * across, 0.0)
        shift = base(target)
        size = float(np.linalg.norm(shift))
        if size > AIM_MAX:
            shift = shift * (AIM_MAX / size)
        return {'shift': shift, 'expect': base(sag + gap), 'down_expect': base(gap) if gap_weight >= 0.05 else None,
                'down_share': round(float(gap_weight / (gap_weight + LANDED_PRIOR)), 3),
                'looks': int(looks), 'landings': int(landed)}


def aim_record(aim):
    """A step's aim as the trials keep it: mm, x and y in the base frame."""
    out = {}
    for which, entry in (aim or {}).items():
        out[which] = {(f'{k}_mm' if isinstance(v, np.ndarray) else k): (_mm_xy(v) if isinstance(v, np.ndarray) else v)
                      for k, v in entry.items()}
    return out


class NearLooks:
    """
    Over each square, before going down, the camera close by; and down at the piece, before
    the jaw closes or opens, again. Picking a piece with a round top (ROUND_TOPS), it looks
    at the piece itself: over it, it moves the grip onto it, and down there it says whether the
    jaws are round it, or where to come down instead. Otherwise, and where it lets go, at the
    board's corners close by, and moves the grip onto the square; where it lets go of a dark piece, that
    piece's foot, where it sees it (HELD_SHARES).
    """

    def __init__(self, eye, pieces, folder, aim=None, looking=True):
        self.eye, self.pieces, self.folder, self.learned = eye, pieces, folder, aim
        self.looking = looking and eye is not None     # False: aimed (if learned), not looked at
        self._clear = {}         # the picture's pixels the fingers are not over, by the jaw's degree
        self.known = False       # whether a look at this piece, a pawn, has found it
        self.tried = []          # this piece's times down with its head seen: where, and what it needed
        self.needs = None        # what the board said the last pick down at a piece needed (m)
        self.hovered = None      # where the last look over it had the pinch needed, from the plan (m)
        self.expect = None       # what the last time down needed beyond what the look over it saw (m)
        self.stands = np.zeros(3)  # how far from its square's middle the piece was seen to stand (m, base frame)
        self.stood = False       # whether the last look over it saw its foot there, surely where or not
        self.hang = None         # from the grip point to the held piece's foot, as last seen (m, in the hand's frame)
        self.asking = False      # the person at the arm is asked before it goes down: what is in the way is told
        self.short = None        # ... where the jaws are left, and why; None if they are over the piece

    def clear_of_fingers(self, jaw):
        """The picture's pixels the gripper's fingers are not over, the jaw at `jaw`; drawn once a degree (1 s)."""
        import cv2  # noqa: PLC0415
        key = round(math.degrees(jaw))
        if key not in self._clear:
            masks = finger_masks(self.eye.warm, math.radians(key))
            over = (masks['fixed'] | masks['moving']).astype(np.uint8)
            self._clear[key] = ~cv2.dilate(over, np.ones((FINGER_GROW, FINGER_GROW), np.uint8)).astype(bool)
        return self._clear[key]

    def ready(self, plan):
        """What the looks on the way need, made before the arm moves."""
        for p in plan['steps']:
            if self.looking and (p['piece'].lower() in ROUND_TOPS or p['piece'].islower()):
                self.clear_of_fingers(p['pick']['jaw'])

    def aim(self, arm, plan, k, p):
        """
        Step k's pick and place aimed where the looks before found the arm needs its grip
        (Aim), each kept as planned if moving it is not planned again. Returns the step, its
        'aim' kept for the looks: where (at), how far moved so far (shift), what was learned.
        """
        aim = p['aim'] = {}
        for which in ('pick', 'place'):
            square = p['from'] if which == 'pick' else p['to']
            if square == cb.CAPTURED or cb.SPOTS.get(square, ' ')[-1] == 'arm':
                continue           # put there as planned, by joints as far off as they are now: picked up so too
            board = p.get(f'board_{which}', plan['board'])
            entry = aim[which] = {'at': board.nearest_to(square)[:2], 'shift': np.zeros(3)}
            guess = self.learned.guess(which, entry['at']) if self.learned is not None else None
            if guess is None:
                continue
            entry.update(looks=guess['looks'], expect=guess['expect'])
            if guess['down_expect'] is not None:
                entry.update(landings=guess['landings'], down_expect=guess['down_expect'], down_share=guess['down_share'])
            shift = guess['shift']
            if np.linalg.norm(shift) < AIM_MIN:
                continue
            # Straight over the aimed grip out of reach: down to it a little sideways, as the
            # look over it would have it (aside: 'slant'; the legs' check allows 10 mm).
            moved, why, way = translated(board, shift), None, 'all'
            if which == 'pick':
                p, way, why = self.moved(arm, plan, k, p, shift, moved, arm.positions())
                shift = shift * (GRIP_PART if way == 'part' else 1.0)
            else:
                new = dict(p)
                try:
                    new[which] = aside(arm, p, which, shift)
                    check_again(arm, moved, self.pieces, plan, k, new, which,
                                new['pick']['hover'] if p['carry'] == 'straight' else plan['tuck'])
                    new[f'board_{which}'] = moved
                    p = plan['steps'][k] = new
                    entry['shift'] = shift.copy()
                except (PlanError, kin.Unreachable) as exc:
                    way, why = None, str(exc)
            if why is not None:
                entry['not_aimed' if way is None else f'aimed_{way}'] = why
            if way is None:
                say(f'  {which} at {square} not aimed as the looks before found ({why}): as planned')
                continue
            new = p
            entry['aimed'] = shift.copy()
            h, r = float(shift @ board.file_axis) * 1000, float(shift @ board.rank_axis) * 1000
            landed = f' ({guess["landings"]} with where the piece landed)' if guess['landings'] else ''
            say(f'  {which} at {square} aimed {np.linalg.norm(shift) * 1000:.1f} mm aside ({h:+.1f} toward h, '
                f'{r:+.1f} toward 8), as {guess["looks"]} looks there before{landed} found the arm needs it'
                + (': down to it a little sideways' if new[which]['slant'] else '')
                + ('' if why is None else f' ({why}: ' + (
                    f'closing {line_name(new[which]["line"])} instead)' if way == 'line' else 'part of the way)')))
        return p

    def head(self, arm, plan, k, p, where):
        """
        The pawn step k picks, seen from where the arm is (`where` names the pictures): what
        board_find.find_pawn found in two pictures that agree, and the joints at the last of them
        (None, None if it did not); and the look as the trials keep it, its 'found' saying which.
        """
        import board_find as bf  # noqa: PLC0415
        import cv2  # noqa: PLC0415
        square, true = p['from'], lowered(p.get('board_pick', plan['board']))   # as the plans have it: ARM_LOW up
        keep = self.clear_of_fingers(p['pick']['jaw'])
        name = f'{k}-pick-{square}-piece-{where}'
        self.folder.mkdir(parents=True, exist_ok=True)
        for _ in range(LOOK_AGAIN + 1):
            shots, heads, why = self.eye.pictures(arm, least=CLOSE_SETTLE_S), [], None
            try:
                heads = [bf.find_pawn(image, true, square, p['sizes'], p['piece'].islower(),
                                      self.eye.camera_in_base(q), self.eye.k, self.eye.d, keep=keep)
                         for image, q in shots]
            except bf.NotFound as exc:
                why = str(exc)
                continue
            apart = max(np.linalg.norm(h['centre'] - heads[0]['centre']) for h in heads) * 1000
            if apart <= LOOK_AGREE * 1000:
                break
            why = f'its pictures put it {apart:.1f} mm apart: was the arm still?'
        image, q = shots[-1]
        path = self.folder / f'{name}-raw.png'
        cv2.imwrite(str(path), image)
        (self.folder / f'{name}-raw.yaml').write_text(yaml.safe_dump({'joints_rad': pp.rounded(q)}, sort_keys=False))
        if why is not None:
            say(f'  {where_at(where)} {square}, the camera did not find the {cb.NAMES[p["piece"].lower()]} ({why})')
            return None, None, {'found': False, 'not_found': why, 'picture': plain_path(path)}
        x, y, r = heads[-1]['circle']
        drawn = image.copy()
        cv2.circle(drawn, (int(round(x)), int(round(y))), int(round(r)), (0, 255, 0), 2)
        cv2.imwrite(str(self.folder / f'{name}.png'), drawn)
        return heads[-1], q, {'found': True, 'picture': plain_path(self.folder / f'{name}.png'),
                              'score': heads[-1]['score'], 'circle_px': [round(v, 1) for v in heads[-1]['circle']],
                              'r_px_expected': heads[-1]['r_px_expected'],
                              **{n: heads[-1][n] for n in ('outline',) if n in heads[-1]}}

    def off_middle(self, plan, p, seen, off):
        """How far the grip point is from the pawn's middle (`off`, m, in the board's plane), as the board has it."""
        board = lowered(p.get('board_pick', plan['board']))
        h, r8 = float(off @ board.file_axis) * 1000, float(off @ board.rank_axis) * 1000
        seen['jaw_off_mm'] = [round(h, 1), round(r8, 1)]
        return f'{math.hypot(h, r8):.1f} mm off its middle, {h:+.1f} toward h, {r8:+.1f} toward 8'

    def onto(self, arm, plan, k, p, needed, board, here=None):
        """Step k with its pick's grip moved `needed` (m, base frame), the pieces round it on `board`, the fixed jaw
        where those leave it the most room: every leg checked again, from `here` (over it as it was, if not given)."""
        under, side = ground(board, self.pieces, p['from'])
        beside = obstacles(board, self.pieces, occupied_at(plan['position'], plan['steps'], k), p['from']) + side
        grip = dict(aside(arm, p, 'pick', needed), gap=p['pick'].get('gap', GAP_FIXED))
        grip = settled(arm, p['sizes'], grip, under, beside)
        grip.pop('gaps')
        new = dict(p, pick=grip, board_pick=board)
        check_again(arm, board, self.pieces, plan, k, new, 'pick', p['pick']['hover'] if here is None else here)
        aim = (p.get('aim') or {}).get('pick')
        if aim is not None:
            aim['shift'] = aim['shift'] + needed
        plan['steps'][k] = new
        return new

    def moved(self, arm, plan, k, p, needed, board, here=None, ways=('all', 'line', 'part')):
        """
        Step k with its pick moved `needed` (m, base frame), the pieces round it on `board`, by the first of
        `ways` that is clear of them: 'all', that far; 'line', there, closing along another line;
        'part', GRIP_PART of the way. Returns (the step, which way, or None: as it was, and why not simply 'all').
        """
        why = None
        for way in ways:
            try:
                if way != 'line':
                    return (self.onto(arm, plan, k, p, needed * (GRIP_PART if way == 'part' else 1.0), board, here),
                            way, why)
                middle = board.centre_of(p['from'])
                arm.use_grip(step_grip(p, 'pick'))
                new = another_line(arm, board, self.pieces, plan, k, p, middle + flat(
                    arm.pinch_at(p['pick']['pinch']) + needed - middle, board.up), here)
            except (PlanError, kin.Unreachable) as exc:
                why = why or str(exc)            # the first: why not simply over it
                continue
            new['board_pick'] = board
            aim = (p.get('aim') or {}).get('pick')
            if aim is not None:
                aim['shift'] = aim['shift'] + needed
            plan['steps'][k] = new
            return new, way, why
        return p, None, why

    def bring(self, arm, plan, k, p, needed, seen, share=SHARED, board=None):
        """
        Step k with its pick moved onto a piece that stands `needed` (m, in the board's plane) from where
        the jaws would close, the pieces beside it on `board`, or off by `share` of that: all the way
        there; with a neighbour in the way of that, another grip there, closing along another line, or
        some of the way. Returns the step and how far off it still is, m; how goes into `seen`.
        """
        off = float(np.linalg.norm(needed))
        short = off * (1 - GRIP_PART)
        if board is None:
            board = translated(p.get('board_pick', plan['board']), share * min(1.0, SHARED_MOST / off) * needed)
        p, way, why = self.moved(arm, plan, k, p, needed, board,
                                 ways=('all', 'part', 'line') if short <= GRIP_KEEP else ('all', 'line', 'part'))
        if why:
            seen['not_planned'] = why
        if way is None:
            return p, off
        seen['moved_mm'] = round((off - short if way == 'part' else off) * 1000, 1)
        if why:
            say(f'    not straight over it ({why}): '
                + (f'closing {line_name(p["pick"]["line"])} instead' if way == 'line' else 'part of the way'))
        if way == 'line':
            seen['line'] = list(p['pick']['line'])
        return p, short if way == 'part' else 0.0

    def left_off(self, p, left, why, on_another=False):
        """The jaws left `left` m from step p's piece, `why` they cannot be brought over it. Where they would come down
        on it, or `on_another`: raises EmptyJaw, or, the person at the arm asked first, is told in that question."""
        name, square, off = cb.NAMES[p['piece'].lower()], p['from'], f'{left * 1000:.0f} mm'
        if left > PIECE_LEFT:
            what, self.short = f'it stands {off} from where they would close', f'{off} off the {name} on {square}'
        elif on_another:
            what = 'they would come down on a piece beside it'
            self.short = f'over the {name} on {square}, but would come down on a piece beside it'
        else:
            return
        if not self.asking:
            raise EmptyJaw(f'cannot bring the jaws down round the {name} on {square}: {what}, and {why}')
        self.short += f' ({why})'
        say(f'    the jaw is {self.short}')

    def piece_over(self, arm, plan, k, p, n):
        """
        Over the pawn step k picks, before going down (the `n`th time over it: 0 the first): the
        step, its grip moved onto the pawn as far as the look tells what the pinch will need; and what
        was seen, its 'found' False if the pawn was not. Raises EmptyJaw if the jaws cannot be brought
        over it: gone down there, they would come down on it.
        """
        head, _, seen = self.head(arm, plan, k, p, f'over{n or ""}')
        if head is None:
            return p, seen
        square, up = p['from'], plan['board'].up
        # Where the grip point will be down there, against the pawn's middle, in the board's plane.
        arm.use_grip(step_grip(p, 'pick'))
        needed = flat(head['centre'] - arm.pinch_at(p['pick']['pinch']), up)
        say(f'  over {square}, the camera sees the {cb.NAMES[p["piece"].lower()]}: the jaw '
            f'{self.off_middle(plan, p, seen, -needed)}')
        aim = (p.get('aim') or {}).get('pick')
        if aim is not None and n == 0:
            aim['hover'] = aim['shift'] + needed
        self.hovered = None if aim is None else aim['shift'] + needed
        expect = self.expect if n and self.expect is not None else None if aim is None else aim.get('expect')
        if expect is not None:
            needed = needed + expect        # the hover sees what the pinch will need less what it saw before
        # Onto the place between the jaws that holds it best.
        needed = needed - flat(arm.pose(p['pick']['pinch'])[:3, :3] @ (0.0, GRIP_ALONG, 0.0), up)
        off = float(np.linalg.norm(needed)) * 1000
        share, self.known = 0.0 if n and self.known else SHARED, True
        seen['aim_off_mm'] = round(off, 1)
        say(f'    {off:.1f} mm from where the grip should be for it'
            + ('' if expect is None else ', going by what the looks before saw down there')
            + ('' if off >= PIECE_KEEP * 1000 else ': near enough'))
        if off < PIECE_KEEP * 1000:
            return p, seen
        left, why = off / 1000, 'that is too far from its square\'s middle'
        if off <= PIECE_MAX * 1000:
            p, left = self.bring(arm, plan, k, p, needed, seen, share)
            why = seen.get('not_planned')
        self.left_off(p, left, why)
        if p['pick']['slant']:
            say(f'    over the {cb.NAMES["p"]} is out of reach: down to it a little sideways')
            seen['slant'] = True
        return p, seen

    def round_it(self, arm, plan, k, p, n, last):
        """
        Down at the pawn step k picks, the jaws open round it (the `n`th time down: 0 the first):
        where its head is between them. Returns what to do, the step, and what was seen:
        'close' on it; 'again', up and down once more, the step moved by what was seen; 'no', the
        `last` time and still off; None, the pawn not found.
        """
        head, q, seen = self.head(arm, plan, k, p, f'down{n or ""}')
        if head is None:
            return None, p, seen
        square, up, name = p['from'], plan['board'].up, cb.NAMES[p['piece'].lower()]
        arm.use_grip(step_grip(p, 'pick'))
        pose, grip = arm.pose(q), arm.pinch_at(q)
        by = (p.get('aim') or {}).get('pick', {}).get('down_expect')
        # Where the person at the arm has put the jaw round pieces near here, not where this camera
        # sees the head between them, is where it holds one well: as far as that was learned.
        there = head['centre']
        if by is not None:
            well = pose[:3, :3] @ (0.0, -GRIP_ALONG, 0.0)
            there = there + by - p['aim']['pick']['down_share'] * flat(well, up)
        across, along, _ = pose[:3, :3].T @ (there - grip)
        gap = p['pick'].get('gap', GAP_FIXED)
        off, self.known = grip_off(across, along, gap), True
        keep = GRIP_KEEP if n < GRIP_FINE else GRIP_MOST
        needed = flat(head['centre'] - grip, up)
        said = self.off_middle(plan, p, seen, -needed)
        seen.update(across_mm=round(float(across) * 1000, 1), along_mm=round(float(along) * 1000, 1),
                    off_mm=round(off * 1000, 1), gap_mm=round(gap * 1000, 1))
        aim = (p.get('aim') or {}).get('pick')
        if aim is not None:
            if n == 0:
                aim['pinch'] = aim['shift'] + needed
            if self.hovered is not None:
                self.expect = aim['shift'] + needed + (0.0 if by is None else by) - self.hovered
        say(f'  down at {square}, the camera sees the {name}: the jaw {said}; {off * 1000:.1f} mm from where it '
            'holds one well' + (': round it' if off <= keep else ''))
        if off <= keep:
            return 'close', p, seen
        if last or off > GRIP_MOVE_MAX:
            close = off <= GRIP_MOST
            say('    near enough to try' if close else '    not closed on it: it would be squeezed out')
            return 'close' if close else 'no', p, seen
        needed = flat(pose[:3, :3] @ (across, along - GRIP_ALONG, 0.0), up)
        here = {'at': arm.pinch_at(p['pick']['pinch']), 'needed': needed, 'off': off}
        best = min(self.tried, key=lambda t: t['off'], default=None)
        self.tried.append(here)
        if best is not None and best['off'] <= off and float(best['needed'] @ needed) < 0:
            # Moved for the best one yet it went past, and is worse: between the two, nearer the better.
            say(f'    worse than the {best["off"] * 1000:.1f} mm before it moved: back between the two')
            share = best['off'] / (best['off'] + off)
            needed = flat(best['at'] + share * (here['at'] - best['at']) - here['at'], up)
        p, _ = self.bring(arm, plan, k, p, needed, seen)
        if 'moved_mm' not in seen:
            say(f'    not planned again there ({seen["not_planned"]})')
            close = off <= GRIP_MOST
            return 'close' if close else 'no', p, seen
        say(f'    up, {seen["moved_mm"]:.1f} mm over, and down on it again')
        return 'again', p, seen

    def after_miss(self, arm, plan, k, p, n):
        """
        Up over the piece the jaw closed on and did not hold: the step for the `n`th time down (1:
        the second), and what was seen. A pawn, and the dark king, is looked for again, where it stands
        now. Another piece's grip, and the king's if that is not seen surely, is moved by what the board
        said down there, or left where it was put by hand. Raises EmptyJaw if the piece is not seen
        any more, or cannot be gone down to where it is.
        """
        name, square = cb.NAMES[p['piece'].lower()], p['from']
        if square in cb.SPOTS:
            return p, None
        self.tried, self.short = [], None  # it may have been pushed: what was seen before is of before
        needed, self.needs = self.needs, None
        seen = there = None                # what this look saw, and whether the piece stands there: None, not surely
        if p['piece'].lower() in ROUND_TOPS:
            p, seen = self.piece_over(arm, plan, k, p, n)
            seen, there = {'piece': seen}, seen['found']
        elif p['piece'].islower() and p['piece'].lower() in FOOT_TRUSTED:
            p, seen, there = self.foot_again(arm, plan, k, p, n)
        if there is False:
            raise EmptyJaw(f'missed the {name} on {square}: nothing in the jaw, and the camera does not see it '
                           'standing there any more. Did it fall over?')
        if there:
            return p, seen
        if needed is None:
            return (p, seen) if seen else self.board_over(arm, plan, k, p, 'pick')
        off = float(np.linalg.norm(needed)) * 1000
        if not PIECE_KEEP * 1000 <= off <= DOWN_MAX * 1000:
            return p, seen
        seen = dict(seen or {}, by_the_board_mm=round(off, 1))
        try:
            p = self.onto(arm, plan, k, p, needed, translated(p.get('board_pick', plan['board']), needed))
        except (PlanError, kin.Unreachable) as exc:
            return p, dict(seen, not_planned=str(exc))
        say(f'  the {name} on {square} again, {off:.1f} mm over: as the board, seen down there, said')
        return p, dict(seen, moved_mm=round(off, 1))

    def foot_again(self, arm, plan, k, p, n):
        """
        Up over the dark piece step k's jaw closed beside, before the `n`th time down at it: its foot looked
        for again. Returns the step, its grip moved onto the piece where it stands now; what was seen; and
        whether it stands there: None if it is not seen surely where, the step as it was then. Raises
        EmptyJaw as left_off does, and where it stands too far from its square's middle.

        How far off the arm itself is, it goes by what the camera saw down at the piece, where the jaws close:
        from above that is up to 2.5 mm another from one look to the next (2026-12-23 to 12-28).
        """
        square, up = p['from'], plan['board'].up
        board, aim = p.get('board_pick', plan['board']), (p.get('aim') or {}).get('pick') or {}
        seen, found, path = near_look(arm, self.eye, board, square, self.folder, f'{k}-pick-{square}-again{n}',
                                      foot=(p['sizes'], self.clear_of_fingers(p['pick']['jaw'])),
                                      last=p.get('seen_pick'))
        if seen is None:
            say(f'  the close look over {square} did not find the board ({found})')
            return p, {'tries': [{'not_found': found, 'picture': plain_path(path)}]}, None
        arm.use_grip(step_grip(p, 'pick'))
        grip = arm.pinch_at(p['pick']['pinch'])
        h, r = seen.offset_mm(square, grip)
        look = {'how': found['how'], 'rms_mm': found['rms_mm'], 'jaw_off_mm': [round(h, 1), round(r, 1)],
                'picture': plain_path(path)}
        stands, far = found['stands'], 'too_far' in found['stands']
        gone = self.stood and not foot_there(stands)          # it was there before
        self.stands_on(p, seen, stands, look, 'not gone down to' if gone or far else 'taken to be where it was')
        if far:
            raise EmptyJaw(f'missed the {cb.NAMES[p["piece"].lower()]} on {square}: nothing in the jaw, and '
                           f'{stands["not_found"]} now')
        if 'off_mm' not in stands:
            return p, {'tries': [look]}, False if gone else None
        # How far the grip is from the square's middle down there: as it was seen down there, and as hands before
        # put it right near there. Not seen, or hardly to be believed: as this look has it, and what was learned.
        off = -(h * seen.file_axis + r * seen.rank_axis) / 1000 + aim.get('expect', 0.0)
        if 'pinch' in aim:
            down = aim['pinch'] - aim['shift'] + aim.get('down_expect', 0.0)
            off = down if np.linalg.norm(down - off) <= DOWN_MAX else off
        needed, far = off + self.stands, float(np.linalg.norm(off + self.stands))
        look['aim_off_mm'] = round(far * 1000, 1)
        say(f'    {far * 1000:.1f} mm from where the jaws closed' + ('' if far >= PIECE_KEEP else ': down there again'))
        if far < PIECE_KEEP:
            return p, {'tries': [look]}, True
        beside = translated(board, flat(grip - board.centre_of(square), up) + off)      # the pieces there: not pushed
        p, left = self.bring(arm, plan, k, p, needed, look, board=beside)
        if 'moved_mm' not in look:
            p = plan['steps'][k] = dict(p, board_pick=beside)
        self.left_off(p, left, look.get('not_planned'),
                      'moved_mm' not in look and self.on_something(arm, plan, k, p, beside))
        return p, {'tries': [look]}, True

    def over(self, arm, plan, k, p, which):
        """
        At step k's hover: (the step, planned again if the jaw was off; what was seen). For a
        piece with a round top, picked, the piece itself; the board if it is not found, and for the other
        pieces, with where on its square a dark one stands. Raises EmptyJaw as left_off does.
        """
        if which == 'pick':
            self.tried, self.needs, self.expect, self.hovered, self.known = [], None, None, None, False
            self.stands, self.stood, self.short = np.zeros(3), False, None
        self.hang = None
        if p['from' if which == 'pick' else 'to'] in (cb.CAPTURED, *cb.SPOTS) or not self.looking:
            return p, None         # beside the board: too few of its corners in view
        piece = None
        if which == 'pick' and p['piece'].lower() in ROUND_TOPS:
            p, piece = self.piece_over(arm, plan, k, p, 0)
            if piece['found']:
                return p, {'piece': piece}
        p, seen = self.board_over(arm, plan, k, p, which)
        return p, dict(seen, piece=piece) if piece else seen

    def board_over(self, arm, plan, k, p, which):
        """
        At step k's hover, the board close by: (the step, planned again if the jaw was off; what was seen).
        Picking, the grip goes onto the piece where it stands on its square, if that was seen (stands_on), and
        the pieces beside it are taken to stand where the camera sees the board, moved or not. Putting one down,
        the grip goes aside for how the piece hangs in the jaws, if that was seen (foot_over).
        """
        square = p['from'] if which == 'pick' else p['to']
        board = p.get(f'board_{which}', plan['board'])
        aim = (p.get('aim') or {}).get(which)
        expect = None if aim is None else aim.get('expect')
        foot, put = None, np.zeros(3)         # put: how far off the square's middle the grip is, for the piece
        if which == 'pick' and p['piece'].islower() and p['piece'].lower() not in ROUND_TOPS:
            foot = p['sizes'], self.clear_of_fingers(p['pick']['jaw'])
        tries = []
        for attempt in range(NEAR_TRIES + 1):
            seen, found, path = near_look(arm, self.eye, board, square, self.folder,
                                          f'{k}-{which}-{square}-{attempt}', foot=None if attempt else foot,
                                          held=self.in_jaws(arm, p) if which == 'place' else None,
                                          last=p.get(f'seen_{which}'))
            if seen is None:
                tries.append({'not_found': found, 'picture': plain_path(path)})
                say(f'  the close look over {square} did not find the board ({found}): down '
                    + ('as planned' if attempt == 0 else 'where the last one put it'))
                break
            p[f'seen_{which}'] = seen            # for the next look at it, and the picture of where it landed
            h, r = seen.offset_mm(square, board.centre_of(square))
            off = math.hypot(h, r)
            needed = -(h * seen.file_axis + r * seen.rank_axis) / 1000
            if aim is not None:
                aim.setdefault('hover', aim['shift'] + needed)
            tries.append({'how': found['how'], 'rms_mm': found['rms_mm'], 'jaw_off_mm': [round(h, 1), round(r, 1)],
                          'picture': plain_path(path)})
            say(f'  over {square}, the camera close by ({found["how"]}): the jaw {off:.1f} mm off the '
                f'square, {h:+.1f} toward h, {r:+.1f} toward 8')
            if 'stands' in found:
                self.stands_on(p, seen, found['stands'], tries[-1])
            if 'held' in found:
                self.hangs_on(p, found['held'], tries[-1])
            keep = NEAR_KEEP if which == 'place' else PIECE_KEEP
            if expect is not None:
                # Aimed: the hover sees what the pinch will need less what it saw before. Where it
                # lets go, under NEAR_KEEP_AIMED the look down there moves the grip for it.
                needed = needed + expect
                keep = NEAR_KEEP_AIMED if which == 'place' else PIECE_KEEP
            there = seen if expect is None else translated(board, needed)      # the board as the arm has it
            slid = 0.0                           # how far the pieces beside it are from where the plan has them
            if which == 'pick':
                slid = float(np.linalg.norm(needed)) * 1000
                needed = needed + self.stands - put
            if expect is not None or which == 'pick':
                off = float(np.linalg.norm(needed)) * 1000
                tries[-1]['aim_off_mm'] = round(off, 1)
                say(f'    {off:.1f} mm from where '
                    + ('the grip should be for it' if which == 'pick' else 'the aim expected it')
                    + ('' if off >= keep * 1000 else
                       f': under {keep * 1000:.0f}, left for the look down there' if which == 'place' else
                       ': near enough' if slid < keep * 1000 else
                       f', but what stands beside it is {slid:.1f} mm from where that was planned round'))
            if max(off, slid) < keep * 1000 or attempt == NEAR_TRIES:
                break
            if which == 'pick':
                p, left = self.bring(arm, plan, k, p, needed, tries[-1], board=there)
                if 'moved_mm' not in tries[-1]:
                    p = plan['steps'][k] = dict(p, board_pick=there)
                    self.left_off(p, left, tries[-1]['not_planned'], self.on_something(arm, plan, k, p, there))
                    say(f'    not planned again there ({tries[-1]["not_planned"]}): as it is')
                    break
                self.left_off(p, left, tries[-1].get('not_planned'))
                board, put = there, self.stands - needed * (left / max(off / 1000, left, 1e-9))
                if p['pick']['slant']:
                    say('    over where the camera sees it is out of reach: down to it a little sideways')
                    tries[-1]['slant'] = True
                    break
                be_over(arm, p['pick']['hover'], way_over(arm, plan, k, p, 'pick'),
                        f'over {square}, where the camera sees it')
                continue
            new = dict(p)
            try:
                # Moved, not planned again: planned again from scratch over e4 (offline) the grip
                # took another closing line, the wrist turning 4 rad over the board.
                new[which] = aside(arm, p, which, needed)
                new['plane'] = (seen.centre_of(square), seen.up)
                check_again(arm, seen, self.pieces, plan, k, new, which, p[which]['hover'])
            except (PlanError, kin.Unreachable) as exc:
                tries[-1]['not_planned'] = str(exc)
                say(f'    not planned again there ({exc}): down as planned')
                break
            new[f'board_{which}'] = board = there
            if aim is not None:
                aim['shift'] = aim['shift'] + needed
            p = plan['steps'][k] = new
            if p[which]['slant']:
                say(f'    over where the camera sees {square} is out of reach: down to it a little sideways')
                tries[-1]['slant'] = True
                break
            be_over(arm, p[which]['hover'], way_over(arm, plan, k, p, which),
                    f'over {square}, where the camera sees it')
        if self.hang is not None and aslant(arm, p['pick'], p['place']) <= HANG_STAYS:
            p = self.foot_over(arm, plan, k, p, tries[-1])
        return p, {'tries': tries}

    def in_jaws(self, arm, p):
        """What near_look needs to look for the foot of step p's piece in the jaws; None for one not found so."""
        shares = HELD_SHARES.get(p['piece'])
        if shares is None:
            return None
        stays = aslant(arm, p['pick'], p['place']) <= HANG_STAYS
        return p['sizes'], shares, self.clear_of_fingers(arm.positions()[arm.gripper]), self.hang, stays

    def hangs_on(self, p, held, look):
        """How step p's piece was seen to hang in the jaws (hangs_at), kept in the look's record and for the grip."""
        look['held'] = {n: v for n, v in held.items() if n not in ('rim', 'hang')}
        if 'hang' not in held:
            if 'off_mm' not in held:             # nor by an earlier look
                say(f"    the camera does not see the {cb.NAMES[p['piece'].lower()]}'s foot in the jaws "
                    f"({held['not_found']}): it goes by the jaws")
            return
        self.hang = held['hang']
        look['held']['hang_mm'] = [round(float(v) * 1000, 1) for v in self.hang]

    def foot_over(self, arm, plan, k, p, look):
        """
        Over the square step k's piece goes to: the grip moved as far aside as the piece was seen to hang aside in the
        jaws (hang), the other way, so that its foot comes down on the square's middle, not under the jaws. The arm goes
        there with the next move (put_down's be_over). Returns the step, as it was if that way is not clear.
        """
        name, board = cb.NAMES[p['piece'].lower()], p.get('board_place', plan['board'])
        hangs = flat(arm.pose(p['place']['pinch'])[:3, :3] @ self.hang, board.up)
        off = float(np.linalg.norm(hangs)) * 1000
        h, r = float(hangs @ board.file_axis) * 1000, float(hangs @ board.rank_axis) * 1000
        said = f'    the {name} hangs {off:.1f} mm aside in the jaws, {h:+.1f} toward h, {r:+.1f} toward 8'
        if off < AIM_MIN * 1000:
            say(said)
            return p
        new = dict(p)
        try:
            new['place'] = aside(arm, p, 'place', -hangs)
            check_again(arm, board, self.pieces, plan, k, new, 'place', p['place']['hover'])
        except (PlanError, kin.Unreachable) as exc:
            look['foot_not_planned'] = str(exc)
            say(f'{said}; the grip is not moved for it up here ({exc})')
            return p
        say(f'{said}: the grip goes as far the other way')
        look['foot_moved_mm'] = round(off, 1)
        aim = (p.get('aim') or {}).get('place')
        if aim is not None:
            aim['shift'] = aim['shift'] - hangs
        plan['steps'][k] = new
        return new

    def stands_on(self, p, seen, stands, look, otherwise='taken to be its middle'):
        """
        Where on its square the piece step p picks was seen to stand (stands_at): kept for the grip, if its
        kind is gone by (FOOT_TRUSTED), in the look's record, and, for the aim, in the step's: that far
        the grip goes aside for the piece, not for the arm. `otherwise`: what is done if it was not, to say.
        """
        name = cb.NAMES[p['piece'].lower()]
        look['stands'] = {n: v for n, v in stands.items() if n != 'rim'}
        self.stood = foot_there(stands)
        if 'off_mm' not in stands:
            say(f'    where on its square the {name} stands is not seen surely ({stands["not_found"]}): {otherwise}')
            return
        h, r = stands['off_mm']
        trusted = p['piece'].lower() in FOOT_TRUSTED
        say(f'    the {name} stands {math.hypot(h, r):.1f} mm off its square\'s middle, {h:+.1f} toward h, {r:+.1f} '
            f'toward 8' + (': the jaws go over it there' if trusted else ' (for the record: not gone by yet)'))
        if trusted:
            self.stands = (h * seen.file_axis + r * seen.rank_axis) / 1000
            aim = (p.get('aim') or {}).get('pick')
            if aim is not None:
                aim['piece'] = self.stands.copy()

    def on_something(self, arm, plan, k, p, board):
        """Whether step k's jaws would come down on one of the pieces beside the one it picks, those on `board`."""
        beside = obstacles(board, self.pieces, occupied_at(plan['position'], plan['steps'], k), p['from'])
        room = room_round(arm, p['pick']['pinch'], p['pick']['jaw'], (board.centre, board.up), beside)
        return room['clear_m'] < ON_IT

    def down(self, arm, plan, k, p, n, last):
        """
        Down at the piece step k picks, before the jaw closes on it (the `n`th time down: 0 the
        first): (what to do, as round_it has it; the step; what was seen). A piece with a round
        top by itself; otherwise, and if it is not found, the board is looked at, for the record.
        """
        if not self.looking or p['from'] in cb.SPOTS:
            return 'close', p, None
        piece = None
        if p['piece'].lower() in ROUND_TOPS:
            what, p, piece = self.round_it(arm, plan, k, p, n, last)
            if what is not None:
                return what, p, {'piece': piece}
            piece['nudge_mm'] = nudge(arm, p['pick']['pinch'])      # the camera is no help: by the joints then
        p, seen = self.board_down(arm, plan, k, p, 'pick', n)
        return 'close', p, dict(seen, piece=piece) if piece else seen

    def down_there(self, arm, plan, k, p):
        """Down where step k's piece is let go: (the step, moved if the jaw was off; what was seen)."""
        if p['to'] == cb.CAPTURED or not self.looking:
            return p, None
        return self.board_down(arm, plan, k, p, 'place')

    def board_down(self, arm, plan, k, p, which, n=0):
        """
        Down at the piece, the board close by: (the step, moved if the jaw was off; what was
        seen). The camera sees the square against the jaw where it is now (the joints read).
        Where it lets go, off more than DOWN_KEEP, the grip point is moved by as much (aside:
        nothing else about the grip changes), nudged, and looked at again. Off is then the foot of
        the piece in the jaws, where that is seen, or was over the square; else the jaw.
        """
        square = p['from'] if which == 'pick' else p['to']
        board = p.get(f'board_{which}', plan['board'])
        tries, moves = [], DOWN_TRIES if which == 'place' else 0
        for attempt in range(moves + 1):
            seen, found, path = near_look(arm, self.eye, board, square, self.folder,
                                          f'{k}-{which}-{square}-down{attempt or n or ""}',
                                          corners_min=NEAR_GRIP_CORNERS, windows=(DOWN_SLIDE_MAX, NEAR_SLIDE_MAX),
                                          held=self.in_jaws(arm, p) if which == 'place' else None,
                                          last=p.get(f'seen_{which}'))
            if seen is None:
                tries.append({'not_found': found, 'picture': plain_path(path)})
                if which == 'pick':
                    tries[-1]['gap_mm'] = round(p['pick'].get('gap', GAP_FIXED) * 1000, 1)
                say(f'    down at {square}, the camera did not find the board ({found}): '
                    + ('as it is' if attempt == 0 else 'where the last look put it'))
                break
            p[f'seen_{which}'] = seen
            # Where the grip point is by the joints, not by the plan's board: put over by hand from above, the
            # jaw goes down where no board has the square (2026-12-27 19:19, e7: moved 14 mm toward h, said
            # to be 8 mm off toward a, and learned so).
            arm.use_grip(step_grip(p, which))
            h, r = seen.offset_mm(square, arm.pinch_at(arm.positions()))
            off = math.hypot(h, r)
            shift = -(h * seen.file_axis + r * seen.rank_axis) / 1000
            aim = (p.get('aim') or {}).get(which)
            landed = None if aim is None else aim.get('down_expect')
            if aim is not None:
                aim.setdefault('pinch', aim['shift'] + shift)
            tries.append({'how': found['how'], 'jaw_off_mm': [round(h, 1), round(r, 1)],
                          'picture': plain_path(path)})
            said = ''
            if which == 'pick':
                self.needs = shift + self.stands
                tries[-1]['gap_mm'] = round(p['pick'].get('gap', GAP_FIXED) * 1000, 1)
                if self.stands.any():
                    said = f', {np.linalg.norm(self.needs) * 1000:.1f} off the {cb.NAMES[p["piece"].lower()]}'
            say(f'    down at {square}, the camera sees the jaw {off:.1f} mm off the square{said} '
                f'({h:+.1f} toward h, {r:+.1f} toward 8; {found["how"]})')
            held = found.get('held') or {}
            if held:
                self.hangs_on(p, held, tries[-1])
            if 'off_mm' in held:
                # It lands where its foot is, not where the jaw is.
                jaw, (h, r) = shift, held['off_mm']
                off, shift = math.hypot(h, r), -(h * seen.file_axis + r * seen.rank_axis) / 1000
                if aim is not None:
                    aim['hang'] = jaw - shift
                say(f'      the foot of the {cb.NAMES[p["piece"].lower()]} in it {off:.1f} mm off its middle, {h:+.1f} '
                    f'toward h, {r:+.1f} toward 8'
                    + ('' if 'hang' in held else f', if it hangs as over the square ({held["not_found"]})'))
            if landed is not None:
                # Where the pieces put down here before landed centred, not where this camera
                # sees the square's middle: the jaw lets go that much aside of it.
                shift = shift + landed
                off = float(np.linalg.norm(shift)) * 1000
                tries[-1]['aim_off_mm'] = round(off, 1)
                say(f'      {off:.1f} mm from where the pieces put down here before landed centred')
            if off < DOWN_KEEP * 1000 or attempt == moves:
                break
            if off > DOWN_MAX * 1000:
                tries[-1]['too_far'] = True
                say(f'    more than {DOWN_MAX * 1000:.0f} mm: not moved by a look this close; as it is')
                break
            occupied = occupied_at(plan['position'], plan['steps'], k)
            new = dict(p)
            try:
                new[which] = aside(arm, p, which, shift)
                check_aside(arm, seen, self.pieces, occupied, p, new, which)
                check_again(arm, seen, self.pieces, plan, k, new, which, p[which]['hover'])
            except (PlanError, kin.Unreachable) as exc:
                tries[-1]['not_planned'] = str(exc)
                say(f'    not planned again there ({exc}): as it is')
                break
            new[f'board_{which}'] = board = seen if landed is None else translated(seen, landed)
            # What the nudges sent the joints on by, kept: the sag is the same 4 mm along.
            lack = {n: arm.goal[n] - p[which]['pinch'][n] for n in arm.arm_joints}
            p = plan['steps'][k] = new
            if aim is not None:
                aim['shift'] = aim['shift'] + shift
            arm.move({n: p[which]['pinch'][n] + lack[n] for n in arm.arm_joints}, speed=bus.SPEED / 4,
                     label=f'at {square}, where the camera sees it', careful=True)
            tries[-1]['nudge_mm'] = nudge(arm, p[which]['pinch'])
        return p, {'tries': tries}


def where_at(where):
    """A look's name ('over', 'down', 'down2') in words."""
    return 'over' if where.startswith('over') else 'down at'


def flat(v, up):
    """A vector's part in the board's plane."""
    v = np.asarray(v, float)
    return v - up * float(v @ up)


def grip_off(across, along, gap=GAP_FIXED):
    """
    How far a head is from where the jaws hold one well (GRIP_ACROSS, GRIP_ALONG), m: the farther of the two
    ways. `across`, `along`: from the grip point, `gap` as it was planned (away from midway between the jaws).
    """
    return float(max(abs(along - GRIP_ALONG), abs(across + GAP_FIXED - gap) - GRIP_ACROSS))


def aside(arm, p, which, shift):
    """
    Step p's pick or place with its grip point moved `shift` (m, base frame) and nothing else:
    the jaw pointing as it was, solved from where it was. Raises kin.Unreachable. If the pose
    straight over the moved grip is out of reach, the old one is kept ('slant': the jaw goes
    down to it a little sideways; the legs' check allows 10 mm).
    """
    old = p[which]
    arm.use_grip(step_grip(p, which))
    pointing = tuple(arm.pose(old['pinch'])[:3, 2])
    pinch = arm.quick_solve(arm.pinch_at(old['pinch']) + shift, old['pinch'], pointing)
    turned = max(arm.arm_joints, key=lambda n: abs(pinch[n] - old['pinch'][n]))
    if abs(pinch[turned] - old['pinch'][turned]) > ASIDE_TURN:
        raise kin.Unreachable(f'{turned} would turn {math.degrees(abs(pinch[turned] - old["pinch"][turned])):.0f} '
                              f'deg for it')
    rise = arm.tool_at(old['hover'])[2] - arm.tool_at(old['pinch'])[2]
    over = arm.tool_at(pinch) + (0.0, 0.0, rise) + old.get('over', np.zeros(3))      # 'over': seen_over
    try:
        hover = arm.quick_solve(over, old['hover'], pointing, grip=False)
    except kin.Unreachable:
        return dict(old, pinch=pinch, slant=True)
    return dict(old, pinch=pinch, hover=hover, slant=False)


def check_aside(arm, board, pieces, occupied, p, new, which):
    """Down at the piece, the jaw moved sideways from p's pinch to new's: raises PlanError."""
    square = p['from'] if which == 'pick' else p['to']
    if which == 'pick':
        jaw, holding = p['pick']['jaw'], None
    else:
        jaw, holding = p['held_jaw'], p['sizes']
    name, qa, qb = f'at {square}, where the camera sees it', p[which]['pinch'], new[which]['pinch']
    arm.check_leg(name, qa, qb, 'vertical')
    arm.keep_clear_leg(name, qa, qb, jaw)
    under, side = ground(board, pieces, square)
    arm.leg_clearance(name, qa, qb, jaw, under, obstacles(board, pieces, occupied) + side, holding)


class EmptyJaw(RuntimeError):
    """A step stopped with the jaw open and empty, up over the board: the arm can go to where it waits."""


def nudge(arm, goal, keep=NUDGE_MM, tries=NUDGE_TRIES):
    """
    Down at a piece: while the jaw is more than `keep` mm from where `goal` puts it (by the
    joints read), the joints are sent on by what they lack, `tries` times at most. Returns how
    far off it was, mm, before each.
    """
    sent = {n: arm.goal[n] for n in arm.arm_joints}
    offs = []
    while True:
        q = arm.positions()
        off = float(np.linalg.norm(arm.pinch_at(q) - arm.pinch_at(goal))) * 1000
        offs.append(round(off, 1))
        if off <= keep or len(offs) > tries:
            return offs
        sent = {n: sent[n] + (goal[n] - q[n]) for n in arm.arm_joints}
        arm.move(sent, speed=bus.SPEED / 4, label=f'on by what the joints lack ({off:.1f} mm)',
                 careful=True)


def way_over(arm, plan, k, p, which):
    """
    For be_over: a function that raises PlanError where the way from one pose to another, over
    the square step k picks from or puts down on, is not clear of the pieces standing.
    """
    board = p.get(f'board_{which}', plan['board'])
    standing = occupied_at(plan['position'], plan['steps'], k)
    under, jaw, holding = (board.centre, board.up), p['pick']['jaw'], None
    if which == 'pick':
        standing[p['from']] = p['piece']
    else:
        jaw, holding = p['held_jaw'], p['sizes']
    others = obstacles(board, plan['pieces'], standing)
    if which == 'place' and p['to'] == cb.CAPTURED:
        under, others = p['plane'], others + board_block(board, plan['pieces'])

    def clear(name, a, b):
        arm.check_leg(name, a, b, 'transit')
        arm.keep_clear_leg(name, a, b, jaw)
        arm.leg_clearance(name, a, b, jaw, under, others, holding)
    return clear


def correct_by_hand(arm, plan, k, p, which, done):
    """
    Down at step k's square, before the jaw closes ('pick') or opens ('place'): the person at the
    arm moves it a few mm until it is right (by_hand.correct), each move planned and checked as the
    camera's own are. Where they left it is kept in the step's 'by_hand' and its aim's shift: what
    the next moves near there are aimed by (Aim). Returns the step, moved as they moved it, and
    whether they did.
    """
    if which == 'place' and p['to'] == cb.CAPTURED:
        return p, False
    square, name = p['from'] if which == 'pick' else p['to'], cb.NAMES[p['piece'].lower()]
    board = p.get(f'board_{which}', plan['board'])
    ways = {'a': -board.file_axis, 'h': board.file_axis, '1': -board.rank_axis, '8': board.rank_axis,
            'up': board.up, 'down': -board.up}
    arm.use_grip(step_grip(p, which))
    planned = arm.pinch_at(p[which]['pinch'])

    def go(shift):
        nonlocal p
        new = dict(p)
        try:
            new[which] = aside(arm, p, which, shift)
            check_aside(arm, board, plan['pieces'], occupied_at(plan['position'], plan['steps'], k), p, new, which)
            check_again(arm, board, plan['pieces'], plan, k, new, which, p[which]['hover'])
        except (PlanError, kin.Unreachable) as exc:
            raise by_hand.Refused(str(exc)) from exc
        lack = {n: arm.goal[n] - p[which]['pinch'][n] for n in arm.arm_joints}
        p = plan['steps'][k] = new
        arm.move({n: p[which]['pinch'][n] + lack[n] for n in arm.arm_joints}, speed=bus.SPEED / 4,
                 label=f'at {square}, by hand', careful=True)
        nudge(arm, p[which]['pinch'], HAND_KEEP_MM, HAND_TRIES)
    what = (f'The jaw is open round the {name} on {square}, about to close' if which == 'pick' else
            f'The {name} is over {square}, about to be let go')
    kept = by_hand.correct(what, ways, go, say=say)
    keep_hand(done, which, kept)
    if kept['moves']:
        # By the joints read, not by what was asked: a joint sticks at a step this small.
        arm.use_grip(step_grip(p, which))
        moved = arm.pinch_at(arm.positions()) - planned
        kept['moved_mm'] = [round(float(v) * 1000, 1) for v in moved]
        aim = (p.get('aim') or {}).get(which)
        if aim is not None:
            aim['shift'] = aim['shift'] + flat(moved, board.up)
    return p, bool(kept['moves'])


def keep_hand(done, which, kept):
    """
    What was moved by hand, in the step's record. Asked again on another time down and not moved
    then, what was moved before stands: the step has kept it.
    """
    hands = done.setdefault('by_hand', {})
    before = hands.get(which)
    if before and before['moves'] and not kept['moves']:
        return
    if before and before['moves']:
        kept['before'] = before
    hands[which] = kept


def tall(sizes):
    """Whether the jaws are round a piece already where they stop on the way down, LACK_STOP over its grip."""
    return sizes['height_mm'] / 1000 > tip_floor(sizes) + LACK_STOP


def seen_over(arm, plan, k, p):
    """
    Step k's pick with its hover where the jaw is seen straight over where it will close: up there the arm is
    aside of its joints by another amount than down at the piece, and the looks before found how much (its aim's
    'expect', less where the jaws should be put by it). As it was where that is not known, or not clear.
    """
    aim = (p.get('aim') or {}).get('pick') or {}
    if aim.get('expect') is None or p['pick'].get('slant'):
        return p
    sag = aim['expect'] - (0.0 if aim.get('down_expect') is None else aim['down_expect'])
    if not AIM_MIN <= np.linalg.norm(sag) <= SAG_MOST:
        return p
    new = dict(p, pick=dict(p['pick'], over=-sag))
    try:
        new['pick'] = aside(arm, new, 'pick', np.zeros(3))
        if new['pick']['slant']:
            return p
        check_again(arm, p.get('board_pick', plan['board']), plan['pieces'], plan, k, new, 'pick', p['pick']['hover'])
    except (PlanError, kin.Unreachable):
        return p
    plan['steps'][k] = new
    return new


def correct_above(arm, plan, k, p, done, short=None):
    """
    Over step k's piece, before going down to it: the person at the arm lines the jaw up, a few mm
    at a time, sideways only. The arm is levelled there already (pick_up), so the jaw is seen over
    where it will close; what it still hangs aside is kept, once moved by hand: it goes straight down
    from where it was left. Each move is planned and checked as the camera's own are. `short`: where it is
    left and why, if it could not be brought over the piece: told in the question. Returns (the step,
    whether it was moved).
    """
    square, name = p['from'], cb.NAMES[p['piece'].lower()]
    board = p.get('board_pick', plan['board'])
    ways = {'a': -board.file_axis, 'h': board.file_axis, '1': -board.rank_axis, '8': board.rank_axis}
    arm.use_grip(step_grip(p, 'pick'))
    first, q = p, arm.positions()
    lack = {n: max(-LACK_MOST, min(LACK_MOST, arm.goal[n] - q[n])) for n in arm.arm_joints}
    under = flat(arm.pinch_at(q) - arm.pinch_at(p['pick']['hover']), board.up)
    total = np.zeros(3)

    def go(shift):
        nonlocal p, total
        new, here = dict(p), arm.positions()
        try:
            new['pick'] = aside(arm, first, 'pick', under + total + shift)
            if new['pick']['slant']:
                raise PlanError('straight over there is out of reach')
            way_over(arm, plan, k, p, 'pick')(f'over {square}, by hand', here, new['pick']['hover'])
            check_again(arm, board, plan['pieces'], plan, k, new, 'pick', here)
        except (PlanError, kin.Unreachable) as exc:
            raise by_hand.Refused(str(exc)) from exc
        p, total = new, total + shift
        plan['steps'][k] = p
        arm.move({n: p['pick']['hover'][n] + lack[n] for n in arm.arm_joints}, speed=bus.SPEED / 4,
                 label=f'over {square}, by hand')
        nudge(arm, p['pick']['hover'], HAND_KEEP_MM, HAND_TRIES)
    where = short or f'over the {name} on {square}'
    kept = by_hand.correct(f'The jaw is {where}, about to go down', ways, go, say=say)
    keep_hand(done, 'above', kept)
    if not kept['moves']:
        return p, False
    # Down from where it was left, 1 or 2 mm from where it was sent: a joint sticks at steps this small, and
    # the pushes down there, where it stops short, would take it to where it was sent.
    arm.use_grip(step_grip(p, 'pick'))
    left = flat(arm.pinch_at(arm.positions()) - arm.pinch_at(p['pick']['hover']), board.up)
    try:
        new = dict(p, pick=aside(arm, first, 'pick', under + total + left))
        if not new['pick']['slant']:
            check_again(arm, board, plan['pieces'], plan, k, new, 'pick', p['pick']['hover'])
            p = plan['steps'][k] = new
    except (PlanError, kin.Unreachable):
        pass                                     # no way down right there: to where it was sent
    moved = flat(arm.pinch_at(p['pick']['pinch']) - arm.pinch_at(first['pick']['pinch']), board.up)
    kept['moved_mm'] = [round(float(v) * 1000, 1) for v in moved]
    aim = (p.get('aim') or {}).get('pick')
    if aim is not None:
        aim['shift'] = aim['shift'] + moved
    return p, True


def be_over(arm, goal, clear, label):
    """
    The arm at the pose `goal` over a square, the pan too: sent on by a degree or less it sticks
    where it is, so when it is more than PAN_KEEP off it goes back PAN_RUNUP first and comes
    again the way it came before, sent on by what it lacked then. `clear(name, a, b)`
    raises PlanError where the way is not clear (way_over): then straight there.
    """
    q, n = arm.positions(), 'shoulder_pan'
    rest = max(abs(goal[j] - arm.goal[j]) for j in arm.arm_joints if j != n)
    if abs(goal[n] - q[n]) <= PAN_KEEP and rest < 1e-3:
        return
    if abs(goal[n] - q[n]) > PAN_KEEP:
        lack = arm.goal[n] - q[n]
        way, lack = (1.0 if lack >= 0 else -1.0), min(abs(lack), PAN_LACK_MOST)
        here = {j: arm.goal[j] for j in arm.names}
        for side in (way, -way):
            back = {j: goal[j] for j in arm.arm_joints}
            back[n] = goal[n] - side * PAN_RUNUP
            on = dict(back, **{n: goal[n] + side * lack})
            if not (arm.lower[n] <= back[n] <= arm.upper[n] and arm.lower[n] <= on[n] <= arm.upper[n]):
                continue
            try:
                clear(f'{label}, the pan coming again', here, dict(here, **back))
                clear(label, dict(here, **back), dict(here, **on))
            except PlanError:
                continue
            arm.move(back, speed=bus.SPEED / 2, label=f'{label}: the pan back, to come at it again')
            arm.move(on, speed=bus.SPEED / 2, label=label)
            return
    arm.move({j: goal[j] for j in arm.arm_joints}, speed=bus.SPEED / 2, label=label)


def come_down(arm, hover, pinch, straight=False):
    """
    Down from `hover` to `pinch` the way that leg was checked, stopping LACK_STOP over it to read
    what each joint lacks of where it was sent; the rest of the way is sent that much on.
    `straight`: levelled up there, so it goes down from right there: what every joint was sent on by up
    there is kept on the way. Returns what they lacked, deg.
    """
    rise = float(arm.tool_at(hover)[2] - arm.tool_at(pinch)[2])
    share = LACK_STOP / rise if rise > 1.5 * LACK_STOP else 0.5
    nearly = {n: pinch[n] + share * (hover[n] - pinch[n]) for n in arm.arm_joints}
    on = {n: arm.goal[n] - hover[n] for n in arm.arm_joints}    # what they were sent on by, up there
    if straight:
        nearly = {n: nearly[n] + max(-LACK_MOST, min(LACK_MOST, on[n])) for n in arm.arm_joints}
    elif abs(on['shoulder_pan']) <= PAN_LACK_MOST:
        nearly['shoulder_pan'] += on['shoulder_pan']            # by be_over: kept
    arm.move(nearly, speed=bus.SPEED / 2, label='down', careful=True)
    q = arm.positions()
    lack = {n: max(-LACK_MOST, min(LACK_MOST, arm.goal[n] - q[n])) for n in arm.arm_joints}
    low = float(arm.tool_at(pinch)[2] - arm.tool_at({n: pinch[n] + lack[n] for n in arm.arm_joints})[2])
    share = min(1.0, LACK_LOW / low) if low > 0 else 1.0
    arm.move({n: pinch[n] + share * lack[n] for n in arm.arm_joints}, speed=bus.SPEED / 2,
             label='down the rest of the way, sent on by what the joints lacked', careful=True)
    return {n: round(math.degrees(v), 2) for n, v in lack.items()}


def still_held(arm, jaw, goal):
    """Whether the jaw, which stopped at `jaw` on a piece and was then sent to `goal`, still has it."""
    return jaw - arm.positions()[arm.gripper] < SLIPPED * (jaw - goal)


def hold_lightly(arm, jaw, done):
    """
    A piece in the jaw, which stopped at `jaw` on it: at once, before anything waits, no long
    push on toward fully closed. Lighter still while the servo works harder than
    HOLD_LOAD_WARN. Returns the jaw's goal.
    """
    for squeeze in (SQUEEZE, SQUEEZE / 2, SQUEEZE / 4):
        goal = max(arm.closed_rad, jaw - squeeze)
        arm.move({arm.gripper: goal}, label='hold it lightly')
        load = abs(arm.states()[arm.gripper]['load'])
        if load <= HOLD_LOAD_WARN:
            break
    done['jaw_hold'] = {'squeeze_deg': round(math.degrees(squeeze), 1), 'load': round(load, 2)}
    say(f'  holding it {math.degrees(squeeze):.0f} deg past where the jaw stopped, with '
        f'{load:.0%} of the jaw servo\'s strength'
        + (' (WARN: a long hold this hard may trip its overload protection)' if load > HOLD_LOAD_WARN else ''))
    return goal


def pick_up(arm, plan, k, p, step, near, done, correct=False, ask_above=False):
    """
    Step k's piece into the jaw: over it, down, closed on it, up. Where the camera sees a pawn out
    of its place between the jaws, or the jaw closed on nothing, or what it held slipped out as it was
    lifted, the jaw goes up and comes down again, PICK_TRIES times in all: moved by what was seen
    down there, or looked at from above again. The first time down is kept in `done` as ever, the
    others in its 'again'. Returns the step as it was done, where the jaw stopped on the piece and
    its goal since; raises EmptyJaw, up over the square, once it gives up.
    """
    name, square = cb.NAMES[p['piece'].lower()], p['from']
    seeing = near is not None and near.looking
    pawn = seeing and p['piece'].lower() in ROUND_TOPS
    tries = PICK_TRIES if pawn else PICK_TRIES_BLIND if seeing else 1
    why = 'nothing in the jaw'
    ask_above = ask_above or cb.SPOTS.get(square, ' ')[-1] == 'you'      # put there by hand: only eyes tell
    missed = False           # the last time down it closed, and held nothing
    ask_down = correct       # moved by hand from above, it asks down there too
    for n in range(tries):
        log = done if n == 0 else {}
        if n:
            done.setdefault('again', []).append(log)
        if near is not None and (n == 0 or missed):
            if n:
                say(f'  the {name} on {square} again ({n + 1} of {tries})')
            else:
                done['stage'] = f'looking at the {name} on {square}'
            near.asking = ask_above
            p, got = near.over(arm, plan, k, p, 'pick') if n == 0 else near.after_miss(arm, plan, k, p, n)
            if got is not None:
                log['near_pick'] = got
        level = ask_above or tall(p['sizes'])
        if level:
            p = seen_over(arm, plan, k, p)
        be_over(arm, p['pick']['hover'], way_over(arm, plan, k, p, 'pick'), f'over the {name} on {square}')
        if level:
            arm.use_grip(step_grip(p, 'pick'))
            log['level_pick_mm'] = nudge(arm, p['pick']['hover'], HAND_KEEP_MM, HAND_TRIES)
        if ask_above:
            short = None if near is None else near.short
            p, by_eye = correct_above(arm, plan, k, p, done, short)
            ask_down = ask_down or by_eye
            if short is not None:
                near.short = None                # told: down there it may be moved, and come here again
        done['stage'] = f'going down to the {name} on {square}'
        log['lack_pick_deg'] = come_down(arm, p['pick']['hover'], p['pick']['pinch'], level)
        log['nudge_pick_mm'] = nudge(arm, p['pick']['pinch'],
                                     *((NUDGE_SEEN_MM, NUDGE_SEEN_TRIES) if pawn else ()))
        what, was = 'close', p
        if near is not None:
            what, p, got = near.down(arm, plan, k, p, n, n == tries - 1)
            if got is not None:
                log['down_pick'] = got
        log['reached_pick'] = pp.rounded(arm.positions())      # where the jaw closes
        missed = what == 'close'
        if not missed:
            arm.move(was['pick']['hover'], speed=bus.SPEED / 2, label='up')
            if what == 'no':
                why = 'the jaw could not be brought round it, so it was not closed'
                break
            continue
        if ask_down:
            p, by_hand_now = correct_by_hand(arm, plan, k, p, 'pick', done)
            if by_hand_now and near is not None:
                near.needs = np.zeros(3)     # what the board said it needed was before it was moved
        step('Close the jaw')
        done['stage'] = f'gripping the {name} on {square}'
        jaw = arm.gripper_to(arm.closed_rad, 'close')
        log['jaw_closed_deg'] = round(math.degrees(jaw), 1)
        log['jaw_expected_deg'] = round(math.degrees(p['held_jaw']), 1)
        held = jaw > arm.closed_rad + HELD_MIN
        if held:
            goal = hold_lightly(arm, jaw, log)
        say(f'  jaw stopped at {math.degrees(jaw):+.1f} deg (the piece\'s width says about '
            f'{math.degrees(p["held_jaw"]):+.0f}): {"holding it" if held else "closed on nothing"}')
        why = 'nothing in the jaw'
        if held:
            if abs(jaw - p['held_jaw']) > JAW_SPAN:
                say('  WARN  the jaw stopped far from where the piece\'s width says: held off centre, '
                    'or the width in the pieces file is off')
            step('Lift it')
            done['stage'] = f'lifting the {name} off {square}'
            arm.move(p['pick']['hover'], speed=bus.SPEED / 2, label='up')
            if still_held(arm, jaw, goal):
                for hand in ('above', 'pick'):
                    if hand in done.get('by_hand', {}):
                        done['by_hand'][hand]['held'] = True
                return p, jaw, goal
            log['slipped'] = True
            why = 'nothing in the jaw: it slipped out as it was lifted'
            say(f'  the {name} slipped out of the jaw as it was lifted')
        arm.move({arm.gripper: p['pick']['jaw']}, label='open again')
        arm.move(p['pick']['hover'], speed=bus.SPEED / 2, label='up')
    raise EmptyJaw(f'missed the {name} on {square}: {why}' + (f' ({n + 1} tries)' if n else ''))


def put_down(arm, plan, k, p, step, near, done, jaw, goal, correct=False):
    """Step k's piece, held (the jaw stopped at `jaw` on it and was sent to `goal`), carried over and let go."""
    name = cb.NAMES[p['piece'].lower()]
    to = 'off the board' if p['to'] == cb.CAPTURED else p['to']
    step(f'Carry it over {to}')
    done['stage'] = f'carrying the {name} from {p["from"]} to {p["where"]}'
    if p['carry'] != 'straight':
        arm.move(plan['tuck'], label='up by the tuck', clip=False)
    arm.move(p['place']['hover'], label=f'over {to}')
    if not still_held(arm, jaw, goal):
        done['dropped'] = True
        arm.move({arm.gripper: p['place']['jaw']}, label='open the jaw')
        way = to if p['to'] == cb.CAPTURED else f'to {to}'
        raise EmptyJaw(f'lost the {name} on the way from {p["from"]} {way}: the jaw is empty')
    if near is not None:
        p, got = near.over(arm, plan, k, p, 'place')
        if got is not None:
            done['near_place'] = got
    be_over(arm, p['place']['hover'], way_over(arm, plan, k, p, 'place'), f'over {to}')
    step('Put it down')
    done['stage'] = f'putting the {name} down on {p["where"]}'
    if p['to'] == cb.CAPTURED:
        # From here on it may stand there, let go or dropped: the next one goes beside it.
        done['put_off_mm'] = [round(float(v) * 1000, 1) for v in p['plane'][0]]
    done['lack_place_deg'] = come_down(arm, p['place']['hover'], p['place']['pinch'])
    done['nudge_place_mm'] = nudge(arm, p['place']['pinch'])
    if near is not None:
        p, got = near.down_there(arm, plan, k, p)
        if got is not None:
            done['down_place'] = got
    if correct:
        p, _ = correct_by_hand(arm, plan, k, p, 'place', done)
    done['reached_place'] = pp.rounded(arm.positions())      # where the jaw opens
    arm.move({arm.gripper: p['place']['jaw']}, label='let go')
    done['placed'] = True              # stopped from here on, it is down already
    done.pop('stage', None)
    arm.move(p['place']['hover'], speed=bus.SPEED / 2, label='up')
    return p


class Landings:
    """
    On the way back from each piece put on a square, a picture of it from straight above, the board's corners round
    it: where it landed is worked out from that later, by a click (landings.py). It asks nothing. A way that is not
    clear, or a picture that fails, is said in one line and done without. Only what stops the arm on any leg stops
    it here: a fault of its own, and Stop.
    """

    def __init__(self, eye, pieces, folder, trial):
        self.eye, self.pieces, self.folder, self.trial = eye, pieces, folder, trial

    @staticmethod
    def about(plan, k, p):
        """
        Step k's piece just let go: what then stands on the board, the pose the arm is in, up over that piece, the
        one it goes on to, and how wide its jaw is on the way from the one and to the other.
        """
        standing = dict(occupied_at(plan['position'], plan['steps'], k), **{p['to']: p['piece']})
        here, jaw = p['place']['hover'], p['place']['jaw']
        if k + 1 == len(plan['steps']):
            return standing, here, plan['park'], (jaw, jaw)
        then = plan['steps'][k + 1]['pick']
        return standing, here, then['hover'], (jaw, then['jaw'])

    def plan(self, arm, plan):
        """
        For each step, where the camera looks at its piece from once it stands ('above', plan_above's), and the ways
        there and on, checked as its legs are. Where there is none the step has None, and says why ('not_above').
        """
        look = dict(plan['look'], gripper=plan['park']['gripper'])     # its jaw closes on the way, as to where it waits
        for k, p in enumerate(plan['steps']):
            p['above'] = None
            if p['to'] == cb.CAPTURED:
                continue
            standing, *ways = self.about(plan, k, p)
            try:
                p['above'] = plan_above(arm, self.eye, plan['board'], self.pieces, standing, p['to'], look, *ways)
                say(f'  ok  the camera straight above {p["to"]} on the way back, for a picture of where it landed')
            except Exception as exc:  # noqa: BLE001  (an extra: whatever is wrong with it, the move is made without)
                p['not_above'] = str(exc)
                say(f'  no picture of where the {cb.NAMES[p["piece"].lower()]} lands on {p["to"]}: {exc}')

    def there(self, arm, plan, k, p):
        """
        The view for step k's piece as the arm has that square there, by what it learned and saw on its way down:
        as planned, the camera stood 10 to 23 mm beside the piece in the seven pictures of 2026-12-27 to 12-31, and
        so moved it would have stood 0 to 7 in six of them. That way not clear, as planned. Raises PlanError.
        """
        standing, *ways = self.about(plan, k, p)
        square, board, above = p['to'], p.get('board_place', plan['board']), p['above']
        try:
            q = arm.camera_above(self.eye, board.centre_of(square), board.up, above['height'], above['row'], above['q'])
            ways_over(arm, board, self.pieces, standing, square, q, *ways)
        except (PlanError, kin.Unreachable):
            q = above['q']
            ways_over(arm, board, self.pieces, standing, square, q, *ways)
        return q

    def take(self, arm, plan, k, p, done):
        """
        Step k's piece just put down, the arm up over it: on to straight above it, and there, still, the picture.
        The next leg goes on from there. What came of it goes into `done`.
        """
        if p['to'] == cb.CAPTURED:
            return
        square, name, began = p['to'], cb.NAMES[p['piece'].lower()], time.monotonic()
        if p.get('above') is None:                       # said before the go
            done['landing'] = {'not_taken': p.get('not_above')}
            return
        q = picture = None
        # The piece stands: whatever is wrong with the view or its picture, the move goes on. Not so the motion
        # between the two: what goes wrong there is the arm's.
        try:
            q = self.there(arm, plan, k, p)
        except Exception as exc:  # noqa: BLE001
            why = exc
        if q is not None:
            arm.move(q, label=f'over {square}, the camera straight above it')
            try:
                picture = self.picture(arm, plan, k, p)
            except Exception as exc:  # noqa: BLE001
                why = exc
        if picture is None:
            done['landing'] = {'not_taken': str(why)}
            say(f'  no picture of where the {name} landed on {square}: {why}')
            return
        done['landing'] = {'picture': plain_path(picture), 'took_s': round(time.monotonic() - began, 1)}
        say(f'  the picture to measure where the {name} landed on {square}: {plain_path(picture)}')

    def picture(self, arm, plan, k, p):
        """Straight above step k's piece, the picture to click it in, all a click needs beside it: its path."""
        import landings  # noqa: PLC0415
        square, name = p['to'], f'{k}-landed-{p["to"]}'
        view = seen_from_above(arm, self.eye, p.get('board_place', plan['board']), square, self.folder, name,
                               last=p.get('seen_place'))
        shown, asked = landings.ask(view, square, cb.NAMES[p['piece'].lower()], p['sizes'])
        fingers = grid_keep_out(self.eye.warm, view['joints'])
        offer = landings.offered(view, square, p['piece'], p['sizes'], None if fingers is None else ~fingers)
        if offer:
            at = landings.click_at(asked, offer['offset_mm'])
            asked['offer'] = {'at_px': [round(float(v), 1) for v in at], 'by': offer['by']}
        asked.update({'from': view['from'], 'trial': self.trial, 'move': str(plan['move']),
                      'taken': datetime.datetime.now().isoformat(timespec='seconds')})
        return landings.keep(self.folder, name, shown, asked)


def open_to_look(arm, plan):
    """
    At the look: the empty jaw opened wide, out of the camera's way. Something in it (a stopped move's
    piece), it stays shut. What comes next, a grip or the way to where it waits, closes it again.
    """
    if plan.get('look_jaw') is None:
        return
    if arm.jaw_blocked():
        say('  something is in the jaw: it stays shut for the look')
        return
    arm.move({arm.gripper: plan['look_jaw']}, label='open the jaw wide, out of the camera\'s way')


def go_wait(arm, plan, straight=True):
    """To where the arm waits for the next move (the plan's `park`), held there: over the board, or upright."""
    if not straight:
        arm.move(plan['tuck'], label='up and back', clip=False)
    arm.move(plan['park'], label=f'to {place_name(plan["park"])}', clip=False)


def run_move(arm, plan, args, seen, look=None, near=None, measure=None):
    """
    Drive a planned move. What happens goes into `seen` as it happens. At the plan's look,
    `look(arm, plan)` gives the plan to go on with (planned again on the board where it is
    now). `near` (NearLooks) looks again over each square before going down, and down there;
    `measure` (Landings) takes a picture of each piece from straight above once it stands.
    The move done, or stopped with the jaw empty over the board (the board not found, a piece
    missed), the arm goes to where it waits for the next one (the plan's `park`): `waits` in `seen`.
    """
    step = pp.go_on if args.step else (lambda _text: None)
    correct = getattr(args, 'correct', False)
    pp.arm_with_go(arm, plan['start'])
    seen['moving_since'] = time.monotonic()
    if plan.get('turned'):
        arm.move(plan['turned'], speed=bus.SPEED / 2, label='turn aside, still folded', clip=False)
    for q in plan.get('up') or []:
        arm.move({n: q[n] for n in arm.arm_joints}, speed=bus.SPEED / 2, label='straight up, off the board')
    if not plan['parked']:
        arm.move(plan['tuck'], label='up and back, out of the fold', clip=False)
    if plan.get('look') is not None:
        arm.move(plan['look'], label='up to look at the board', clip=False)
        if look is not None:
            try:
                open_to_look(arm, plan)
                plan = look(arm, plan)
            except Exception:
                go_wait(arm, plan)
                seen['waits'] = True
                raise
    for k, p in enumerate(plan['steps']):
        name = cb.NAMES[p['piece'].lower()]
        to = 'off the board' if p['to'] == cb.CAPTURED else p['to']
        seen.setdefault('steps', []).append({'piece': name, 'from': p['from'], 'to': to})
        done = seen['steps'][-1]
        done['stage'] = f'going over the {name} on {p["from"]}'
        if near is not None:
            p = near.aim(arm, plan, k, p)
            done['aim'] = p['aim']      # kept up as the looks go on; mm when the trial is saved
        arm.move({arm.gripper: p['pick']['jaw']}, label='open the jaw')
        step(f'Go over the {name} on {p["from"]}')
        arm.move(p['pick']['hover'], label=f'over {p["from"]}')
        try:
            p, jaw, goal = pick_up(arm, plan, k, p, step, near, done, correct, args.step or correct)
            p = put_down(arm, plan, k, p, step, near, done, jaw, goal, correct)
        except EmptyJaw as exc:
            p = plan['steps'][k]
            if done.get('dropped'):
                try:
                    way_back(arm, plan['board'], plan['pieces'], occupied_at(plan['position'], plan['steps'], k),
                             'back, the jaw empty', p['place']['hover'], plan['park'], p['place']['jaw'])
                except PlanError:
                    raise exc from None        # it stays up there, holding itself
            elif p['missed'] is None:
                raise
            go_wait(arm, plan, bool(done.get('dropped')) or p['missed'] == 'straight')
            seen['waits'] = True
            raise
        if measure is not None:
            measure.take(arm, plan, k, p, done)
        if p['to'] == cb.CAPTURED and k + 1 < len(plan['steps']):
            say('  (the captured piece is off the board)')
    go_wait(arm, plan)
    seen['waits'] = True
    seen['back_at_rest'] = time.monotonic()


def plan_record(plan):
    """A plan's steps as the trial's record keeps them."""
    return [{'piece': cb.NAMES[p['piece'].lower()], 'from': p['from'],
             'to': 'off the board' if p['to'] == cb.CAPTURED else p['to'],
             'pick_tilt_deg': p['pick']['tilt'], 'place_tilt_deg': p['place']['tilt'],
             'aslant_deg': round(math.degrees(p['aslant']), 1),
             'line': line_name(p['pick']['line']),
             'place_line': line_name(p['place']['line']),
             'carry_turn_deg': round(math.degrees(p['place'].get('turn', 0.0)), 1),
             'clear_mm': round(p['pick']['clear_m'] * 1000, 1), 'gap_mm': round(p['pick']['gap'] * 1000, 1),
             'jaw_open_deg': round(math.degrees(p['pick']['jaw']), 1),
             'targets': {k: pp.rounded(v) for k, v in (
                 ('over_from', p['pick']['hover']), ('pick', p['pick']['pinch']),
                 ('over_to', p['place']['hover']), ('place', p['place']['pinch']),
                 *((('above', p['above']['q']),) if p.get('above') else ()))}}
            for p in plan['steps']]


def plan_legs(arm, plan):
    """
    The legs run_move drives for `plan`, in its order, for the lab to play (hand_out): each one's words
    ('say'), the pose it goes to ('to': every joint, rad, the jaw as its mesh has it), how long Bus.move
    takes over it ('s'; closing on a piece and letting go of it, a fraction of a second more) and, where a
    piece is gripped or let go, its step's number ('grip', 'let_go').
    What only the way there tells is not in it: the aim and the looks close by put a grip right by a few
    mm, and one that misses comes again. The order is run_move's, pick_up's, put_down's and Landings': a
    change there is one here too (test_chess.HandedOut drives a move and holds the two against each other).
    """
    legs, at = [], {n: float(plan['start'][n]) for n in arm.names}

    def go(words, to, speed=bus.SPEED, **does):
        nonlocal at
        new = {n: float(to.get(n, at[n])) for n in arm.names}
        span = max(abs(new[n] - at[n]) for n in arm.names)
        legs.append(dict(does, say=words, to=drawn(arm, new), s=round(max(1.5 * span / speed, 0.4), 2)))
        at = new

    if plan.get('turned'):
        go('Turns aside, still folded', plan['turned'], bus.SPEED / 2)
    for q in plan.get('up') or []:
        go('Straight up, off the board', {n: q[n] for n in arm.arm_joints}, bus.SPEED / 2)
    if not plan['parked']:
        go('Up and back, out of its fold', plan['tuck'])
    if plan.get('look') is not None:
        go('Up to look at the board', plan['look'])
        if plan.get('look_jaw') is not None:
            go('Opens the jaw wide, out of the camera\'s way', {arm.gripper: plan['look_jaw']})
    for k, p in enumerate(plan['steps']):
        name, pick, place = cb.NAMES[p['piece'].lower()], p['pick'], p['place']
        to = 'the spot off the board' if p['to'] == cb.CAPTURED else p['to']
        go(f'The jaw as wide as the {name} needs', {arm.gripper: pick['jaw']})
        go(f'Over the {name} on {p["from"]}', pick['hover'])
        go(f'Down round the {name}', pick['pinch'], bus.SPEED / 2)
        go(f'Closes on the {name}', {arm.gripper: p['held_jaw']}, grip=k)
        go(f'Lifts the {name}', pick['hover'], bus.SPEED / 2)
        if p['carry'] != 'straight':
            go(f'Up and back, the {name} in the jaw', plan['tuck'])
        go(f'Carries the {name} over {to}', place['hover'])
        go(f'Puts the {name} down', place['pinch'], bus.SPEED / 2)
        go('Lets go', {arm.gripper: place['jaw']}, let_go=k)
        go('Up again', place['hover'], bus.SPEED / 2)
        if p.get('above'):
            go(f'The camera straight above the {name}, for a picture of where it landed', p['above']['q'])
    go(f'To {place_name(plan["park"])}', plan['park'])
    return legs


def drawn(arm, q):
    """A pose as a drawing of the arm takes it: its jaw's mesh stands open at zero, where this arm's jaws touch."""
    return {n: round(float(v), 5) for n, v in arm.with_jaw(q, q[arm.gripper]).items()}


def plan_for_lab(arm, plan, after_look=False):
    """
    `plan` as the lab draws and plays it (lab/board.js), in metres and radians, in the base frame: the board
    and the pieces it was planned on, where the arm starts, its legs (plan_legs), and for each piece it
    moves how it sits in the jaws and where it ends. The board is where it is: the plans have it ARM_LOW
    higher, for a real arm that reaches that much low. A drawn one does not, so it holds each piece as much
    higher up ('foot': from the grip point down to the piece's foot).
    """
    up = plan['board'].up
    ours = next(p['piece'] for p in plan['steps'] if p['to'] != cb.CAPTURED)
    theirs = str.lower if ours.isupper() else str.upper         # (put_off_before says only what a piece is)

    def spot(point):
        return [round(float(v), 5) for v in np.asarray(point, float) - ARM_LOW * up]
    return {
        'at': datetime.datetime.now().isoformat(timespec='milliseconds'),       # tells one plan from the next
        'move': plan['move'], 'after_look': after_look, 'board': lowered(plan['board']).as_record(),
        'position': {sq: letter for sq, letter in plan['position'].items() if sq not in cb.SPOTS},
        'off': [{'piece': theirs(letter), 'stands': spot(point)}
                for point, _, letter in plan['pieces'].get('put_off', [])]
        + [{'piece': letter, 'square': sq, 'stands': spot(plan['board'].centre_of(sq))}
           for sq, letter in plan['position'].items() if sq in cb.SPOTS],
        'start': drawn(arm, plan['start']), 'legs': plan_legs(arm, plan), 'settle_s': 0.3,
        'steps': [{'piece': p['piece'], 'from': p['from'], 'to': None if p['to'] == cb.CAPTURED else p['to'],
                   'held': [round(float(v), 5) for v in grip_offset(p['sizes'], True)],
                   'gap': round(float(p['pick'].get('gap', GAP_FIXED)), 5),       # from the fixed jaw, before it closes
                   'foot': round(p['sizes']['grip_height_mm'] / 1000 + ARM_LOW, 5), 'stands': spot(p['plane'][0])}
                  for p in plan['steps']]}


def hand_out(arm, plan, after_look=False):
    """
    The plan in OUT/plan.json, for the lab to play before the arm moves (the chess app gives it out); with
    no plan, an earlier move's is taken away. Only a picture hangs on it: what goes wrong here is said and
    stops no move.
    """
    path = OUT / 'plan.json'
    try:
        if plan is None:
            path.unlink(missing_ok=True)
            return
        OUT.mkdir(parents=True, exist_ok=True)
        part = path.with_suffix('.part')
        part.write_text(json.dumps(plan_for_lab(arm, plan, after_look)))
        part.replace(path)              # the app may be reading: a whole plan, or the one before
    except Exception as exc:  # noqa: BLE001
        say(f'  (no plan for the lab: {exc})')


def read_position(args):
    if getattr(args, 'position', None) is not None:          # a reset's: the pieces beside the board in it too
        return dict(args.position), 'given'
    if args.fen:
        return cb.parse_fen(args.fen), 'given'
    if POSITION.exists():
        return cb.parse_fen(POSITION.read_text()), str(POSITION.relative_to(ROOT))
    return cb.parse_fen(cb.START), 'the starting position'


def plan_first(arm, board, pieces, position, moves, q0, reach, spots, look, wait, record, done=()):
    """
    The first of `moves` that can be planned: a square too crowded for the jaws refuses a move the
    reach map lets through (2026-12-23 f7f5: pawns on e5, g5 and f4), and only planning it says so.
    What was refused, and the move made instead, go into `record`.
    """
    asked, refused = moves[0], {}
    for move in moves:
        try:
            plan = on_a_spot(spots, lambda spot, move=move: plan_move(
                arm, board, pieces, position, move, q0, reach, spot, look=look, wait=wait, done=done))
        except MoveRefused as exc:
            refused[move] = str(exc)
            if len(moves) > 1:
                say(f'  {move} cannot be made: {exc}')
            continue
        if refused:
            record.update(asked=asked, refused=refused, move=move)
            say(f'\n  INSTEAD of {asked}: {move}')
        return plan
    if len(refused) > 1 or isinstance(asked, cb.Carry):
        record['refused'] = refused
    raise MoveRefused(refused[asked] + (f' (nor could it make {", ".join(moves[1:])})' if len(moves) > 1 else ''))


def capture_row(arm, board, pieces, position, moves, reach, done=()):
    """
    The spots to try for a captured piece, [None] if no move takes one; those standing go into `pieces`.
    A capture whose piece is off the board already (`done`) needs no spot: it only keeps clear of it.
    """
    taken = [a for move in moves for a, b, _ in cb.steps(position, move)[0] if b == cb.CAPTURED]
    if not taken:
        return [None]
    if reach.get('capture_spot_mm'):
        first = (np.array(reach['capture_spot_mm']) / 1000, board.up)
    else:
        found = choose_capture_spot(arm, board, pieces)
        first = None if found is None else found[0]
    pieces['put_off'] = put_off_before(position, first)
    if first is None or all(a in done for a in taken):
        return [None]           # with none to be found, plan_move refuses it by name
    spots = free_spots(arm, board, pieces, first)
    if pieces['put_off']:
        say(f'  {len(pieces["put_off"])} captured before in this game: the next goes beside, '
            f'{np.linalg.norm(spots[0][0] - first[0]) * 1000:.0f} mm from the first spot')
    return spots


def cmd_move(args):
    import landings  # noqa: PLC0415
    pieces = load_pieces(args.pieces)
    measured, board_record, board_path = load_board(args.board, pieces, plan=False)
    reach = load_reach(board_path)
    state = None if args.no_look else load_seen(board_path)
    board = planning(as_seen(measured, state))
    say(f'  planned as if {ARM_LOW * 1000:.0f} mm higher: the arm reaches that much low (ARM_LOW)')
    if state:
        say(f'  the board where the last look found it ({state["last"]["at"]}): '
            f'{furthest_mm(as_seen(measured, state), measured):.1f} mm from where it was measured')
    camera = args.camera or str(board_record.get('camera', '1'))
    position, source = read_position(args)
    say(f'  board {board_path.name}; position ({source}): {cb.to_fen(position)}')
    done = tuple(getattr(args, 'done', None) or ())
    if done:
        say(f'  going on with {args.move} where it stopped: the piece from {", from ".join(done)} is moved already')
    port = args.port or bus.find_port()
    arm = ChessArm(port)
    say(f'  arm on {port}')
    bus.say_setup_limits(arm)
    TRIALS.mkdir(parents=True, exist_ok=True)
    record = {'what': f'a chess move by the SO-101, scripted (skills/chess/chess_mover.py move {args.move})',
              'date': datetime.date.today().isoformat(),
              'started': datetime.datetime.now().isoformat(timespec='seconds'),
              'provenance': 'measured', 'board': board_path.name, 'move': args.move,
              'position_before': cb.to_fen(position), 'outcome': None}
    if done:
        record['done_before'] = list(done)      # the squares whose pieces an earlier try moved already
    record.update(getattr(args, 'also', {}))
    # A reset's carries are no moves of a game: the records, the site's counts and the aim read chess-*.yaml.
    path = TRIALS / f'{getattr(args, "records", "chess")}-{stamp()}.yaml'
    seen, eye, side, folder = {}, None, None, None
    hand_out(arm, None)
    try:
        q0 = check_start(arm)
        look_q = None if args.no_look else look_pose(measured, q0)
        if state and any(abs(state['look_q'].get(n, math.inf) - look_q[n]) > 0.01
                         for n in ('shoulder_pan', *LOOK)):
            say('  the look is from another pose than the last ones: it is taken as the first again')
            state = None
            board = planning(measured)
        wait = look_pose(measured, q0) if getattr(args, 'wait', 'upright') == 'board' else None
        spots = capture_row(arm, board, pieces, position, [args.move, *getattr(args, 'instead', [])], reach, done)
        try:
            plan = plan_first(arm, board, pieces, position, [args.move, *getattr(args, 'instead', [])],
                              q0, reach, spots, look_q, wait, record, done)
        except PlanError as exc:
            raise PlanError(f'{exc}.{fold_advice(arm, q0)}') from exc
        move = plan['move']
        folder = OUT / f'look-move-{stamp()}'
        eye = None if args.no_look else WristCamera(camera)
        # Each extra has its own switch, and the move goes on without it (no second camera, no wrist
        # camera): ARGS=--no-look, --no-close-looks, --no-aim, --no-landings, --no-measure, --no-side-camera.
        measure = Landings(eye, pieces, folder, path.name) if eye and getattr(args, 'measure', True) else None
        if measure:
            measure.plan(arm, plan)
        hand_out(arm, plan)
        looking = not args.no_look and getattr(args, 'close_looks', True)
        then = 'the camera close by corrects it' if looking else 'as planned'
        if not args.no_look and not looking:
            say('  no close looks over and down at each square (--no-close-looks)')
        learned = None
        if getattr(args, 'aim', True):
            learned = Aim.from_trials(board=board_path.name, landings=getattr(args, 'landings', True))
            here = sum(s.get('board') == board_path.name for s in learned.samples)
            landed = sum(s.get('landed') is not None for s in learned.samples) if learned.landings else 0
            say(f'  the arm\'s aim learned from {len(learned.samples)} picks and places watched before, {here} on '
                f'this board measure' + (f', {landed} with where the piece landed or was put right by hand' if landed else '')
                + ('' if learned.landings else ' (not from where pieces landed: --no-landings)')
                if learned.samples else f'  no picks or places watched before to learn the arm\'s aim from: {then}')
        else:
            say(f'  not aimed by what the moves before learned (--no-aim): {then}')
        near = NearLooks(eye, pieces, folder, learned, looking) if looking or learned is not None else None
        if eye and eye.fingers:
            record['camera_by_fingers'] = {'record': eye.fingers[0],
                                           'shift_mm': [round(float(v) * 1000, 1) for v in eye.fingers[1]]}

        def look(arm_, plan_):
            nonlocal state
            import cv2  # noqa: PLC0415
            before = as_seen(measured, state)
            new, found, picture, first = look_at_board(arm_, eye, measured, board_path, state, look_q)
            folder.mkdir(parents=True, exist_ok=True)
            cv2.imwrite(str(folder / 'seen.png'), picture)
            SEEN.write_text(yaml.safe_dump(new, sort_keys=False))
            state = new
            now = as_seen(measured, state)
            moved, since = furthest_mm(now, before), furthest_mm(now, measured)
            record['board_seen'] = {'how': found['how'], 'first_look': first, 'corners': found['corners'],
                                    'rms_mm': found['rms_mm'], 'moved_mm': round(moved, 1),
                                    'since_measured_mm': round(since, 1),
                                    'picture': plain_path(folder / 'seen.png'),
                                    'state': new}     # as board-seen.yaml had it: the move replayed offline
            if first:
                say(f'  the first look since the board was measured ({found["how"]}): the board is taken '
                    'to be where it was measured; later looks say how far it has moved since')
                return plan_
            say(f'  the board found again ({found["how"]}, {found["rms_mm"]:.1f} mm rms): '
                f'{moved:.1f} mm from where the plan had it, {since:.1f} mm from where it was measured')
            if moved < LOOK_KEEP * 1000:
                return plan_
            again = on_a_spot(spots, lambda spot: plan_from_look(
                arm_, planning(now), pieces, plan_, spot))
            if measure:
                measure.plan(arm_, again)
            record['plan_after_look'] = plan_record(again)
            hand_out(arm_, again, after_look=True)
            return again
        if plan['turned']:
            record['turned_aside_deg'] = [round(math.degrees(q0['shoulder_pan']), 1),
                                          round(math.degrees(plan['turned']['shoulder_pan']), 1)]
        if any(p['to'] == cb.CAPTURED for p in plan['steps']):
            pp.wait('A piece will be put down off the board'
                    + (', beside the ones before' if pieces.get('put_off') else '') + ': is that spot clear?')
        record['plan'] = plan_record(plan)
        if args.plan_only:
            say('\n  planned only: nothing moved')
            return 0
        if plan['turned']:
            pp.wait(TURNS_FIRST)
        import side_camera  # noqa: PLC0415  (the laptop camera beside the board, if placed: a picture now)
        if getattr(args, 'side_camera', True):
            side = side_camera.Watch.start(folder, camera, say, records_in=board_path.parent)
        else:
            side = None
            say('  the laptop camera not used (--no-side-camera): where the piece lands is not measured')
        if side:
            record['side_camera'] = side.record()
        if near is not None:
            near.ready(plan)
        say(f'\n  Hand on the power switch. {under_way(q0, plan)}')
        run_move(arm, plan, args, seen, look=None if args.no_look else look, near=near, measure=measure)
        record['outcome'] = 'done'
        record['position_after'] = cb.to_fen(plan['after'])
        OUT.mkdir(parents=True, exist_ok=True)
        POSITION.write_text(cb.to_fen(plan['after']) + '\n')
        say(f'\n  {move} done. The position is now {cb.to_fen(plan["after"])}')
        if side:
            record['landed'] = side.landed(plan['position'], plan['after'], pieces)
        last = plan['steps'][-1]['to']
        if any('picture' in s.get('landing', {}) for s in seen['steps']):
            say('  How far did it land? Click it in its picture, now or later: make chess-landed, or the chess app')
        elif last != cb.CAPTURED and not any('offset_mm' in r for r in record.get('landed', [])):
            say(f'  How far did it land? make chess-look SQUARE={last}')
    except KeyboardInterrupt:
        arm.hold()
        record['outcome'] = 'stopped by the person at the arm'
        say('\n  stopped')
    except Exception as exc:  # noqa: BLE001
        arm.hold()
        record['outcome'] = f'stopped: {exc}'
        say(f'\n  STOPPED: {exc}')
    finally:
        if eye is not None:
            eye.close()
        if side is not None:
            side.close()
        if 'moving_since' in seen:
            end = seen.get('back_at_rest', time.monotonic())
            record['cycle_s' if 'back_at_rest' in seen else 'stopped_after_s'] = round(
                end - seen.pop('moving_since'), 1)
            seen.pop('back_at_rest', None)
        waits = seen.pop('waits', False) or record['outcome'] == 'done'
        record.update(seen)
        for step in record.get('steps') or []:
            if 'aim' in step:
                step['aim'] = aim_record(step['aim'])
        record['ended'] = datetime.datetime.now().isoformat(timespec='seconds')
        if record['outcome'] is not None or 'plan' in record:
            landings.save_trial(path, plain(record), OUT, folder)
            say(f'  saved {plain_path(path)}')
        try:
            if waits:
                # A move that came to nothing (a missed grip, the board not found) too: let go here,
                # the arm would fall, on the pieces if it waits over them. make chess-rest lets it down.
                say(waits_where(plan))
                arm.armed = False      # nothing more from this run; the servos keep holding
            else:
                arm.release()
        finally:
            arm.link.close()
    return 0 if record['outcome'] in ('done', None) else 1


def plain(value):
    """`value`, numpy's numbers and arrays in it made Python's: yaml writes no others, and a trial must be kept."""
    if isinstance(value, dict):
        return {plain(k): plain(v) for k, v in value.items()}
    if isinstance(value, (list, tuple, np.ndarray)):
        return [plain(v) for v in value]
    if isinstance(value, str):
        return str(value)           # cb.Carry
    return value.item() if isinstance(value, np.generic) else value


TURNS_FIRST = ('The arm turns itself aside first, still folded, its jaw low over the table: '
               'is the table clear beside it on that side?')


def under_way(q0, plan):
    """What the arm does first, from the pose `q0` it is in, said before its torque goes on."""
    return ('The arm is over the board already, and goes on from there.' if at_look(q0) else
            'The arm goes straight up from where it was stopped, then on from there.' if plan['up'] is not None else
            'From the upright rest the arm unfolds over the board.' if plan['parked'] else
            'The arm comes up out of its fold first, then goes over the board.')


def waits_where(plan):
    """What a run says last, the arm held where it waits for the next move (the chess app reads it)."""
    return ('  The arm waits over the board, holding itself, until the next move. To let it down: make chess-rest'
            if at_look(plan['park']) else
            '  The arm holds itself at the upright rest until the next move. To let it down: make chess-rest')


def cmd_rest(args):
    """
    Let the arm down from wherever it holds itself, into a hand, limp. Waiting over the board, it
    goes to the upright rest first, so that it does not come down on the pieces.
    """
    port = args.port or bus.find_port()
    arm = ChessArm(port)
    try:
        q = pp.show_state(arm)
        if at_look(q) and any(arm.torque_state().values()):
            up = dict(q, **PARK)
            arm.check_leg('off the board, to the upright rest', q, up, 'transit')
            arm.keep_clear_leg('off the board, to the upright rest', q, up, q[arm.gripper])
            say('\n  The arm goes up off the board first, to its upright rest.')
            pp.arm_with_go(arm, q)
            arm.move(up, label='to the upright rest', clip=False)
            q = arm.positions()
        say('\n  The arm takes hold where it is, then lets go when you say: hold it up with a hand,'
            '\n  then fold it down to its folded rest, turned to the side, away from the board.')
        arm.arm_on(q)
        if arm.release():
            say('  limp: fold it down by hand')
            return 0
        say('  still holding')
        return 1
    finally:
        arm.link.close()


# ------------------------------------------------------------------ look

def click_point(image, title, where):
    """A click in a window, in the middle of the piece's `where` (landings.WHERE): (u, v) or None (Q, or no window)."""
    import cv2  # noqa: PLC0415
    clicked = []

    def on_mouse(event, u, v, *_):
        if event == cv2.EVENT_LBUTTONDOWN:
            clicked[:] = [(u, v)]
    cv2.namedWindow(title)
    cv2.setMouseCallback(title, on_mouse)
    while True:
        view = image.copy()
        if clicked:
            cv2.drawMarker(view, clicked[0], (0, 0, 255), cv2.MARKER_CROSS, 18, 2)
        cv2.putText(view, f'click the middle of its {where}; Enter keeps it, Q skips', (10, 22),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2)
        cv2.imshow(title, view)
        key = cv2.waitKey(30) & 0xFF
        if key in (13, 10, ord(' ')) and clicked:
            close_windows(title)
            return clicked[0]
        if key in (ord('q'), 27):
            close_windows(title)
            return None


def look_by_hand(args, board, record, board_path):
    """
    The picture from the limp arm, held above the piece by hand: {'image', 'camera' (its pose in the base
    frame), 'k', 'd', 'board' (where it is in that picture), 'from' (for the record), 'folder'}, or None.
    """
    import cv2  # noqa: PLC0415
    import board_find as bf  # noqa: PLC0415
    import wrist_camera as wc  # noqa: PLC0415
    args.what, args.any_view, result = 'look', True, {}
    shots, model, k, d, warm, cam, folder = capture_shots(
        wc, args, 1,
        f'\n  LOOK. The arm is limp: hold it so the wrist camera sees {args.square} from above, '
        'still, the board\'s corners in view if you can (lift other pieces off if they hide them; '
        'never the one moved). SPACE takes the picture without the corners. Q stops.')
    if not shots:
        return None
    shot = shots[0]
    image = cv2.imread(str(folder / shot['image']))
    saved = np.array(record['corner0_in_base'], float)
    if shot['corners'] is not None:
        points = wc.board_points(cb.PATTERN, cb.SQUARE * 1000)
        _, corners = board_poses(wc, warm, cam, [shot], k, d, points, reference=saved)
        through = saved @ np.linalg.inv(wc.board_in_camera(corners[0], points, k, d))
        dark, light = colour_check(wc, image, through, board, k, d)
        if dark is not None and dark > light:
            # The light strip along the board's edge taken for a row of corners.
            say('  WARN  the board\'s corners came out a square off in this picture: the camera\'s '
                'place is taken from the arm\'s joints instead')
            shot['corners'] = None
    if shot['corners'] is not None:
        # The board's own corners: the camera against the board, no joint in between.
        points = wc.board_points(cb.PATTERN, cb.SQUARE * 1000)
        poses, corners = board_poses(wc, warm, cam, [shot], k, d, points, reference=saved)
        cam_board = wc.board_in_camera(corners[0], points, k, d)
        camera_in_base = saved @ np.linalg.inv(cam_board)
        result['camera_from'] = 'the board\'s corners in the picture'
        moved = float(np.linalg.norm(poses[0][:3, 3] - saved[:3, 3]) * 1000)
        result['arm_against_corners_mm'] = round(moved, 1)
        say(f'  the arm\'s joints put the board {moved:.1f} mm from where the corners do')
    else:
        camera_in_base = warm.link_pose(shot['q']) @ cam
        board = as_seen(board, load_seen(board_path))
        try:
            # Held close, part of the grid: the board found from the corners in view, as the
            # moves find it close by. Measured against those squares, the joints' error
            # (8.7 mm at 22:00, against 2.2 mm from 23 corners) drops out.
            found = bf.find_close(image, board, camera_in_base, k, d, NEAR_RMS, NEAR_CORNERS, NEAR_SLIDE_MAX)
        except bf.NotFound as exc:
            found = None
            why = str(exc)
        if found is not None:
            board, camera_in_base = found['board'], bf.by_corners_alone(found, args.square, camera_in_base, k, d)
            result['camera_from'] = f'the board from {found["how"]}'
            result['corners_rms_mm'] = round(float(found['rms_mm']), 1)
            say(f'  the board found from {found["how"]} ({found["rms_mm"]:.1f} mm rms): the piece is '
                'measured against those squares')
        else:
            result['camera_from'] = 'the arm\'s joints (the corners were not all in view)'
            say('  WARN  the board\'s corners were not all in view and too few showed for the board '
                f'({why}): the camera\'s place is from the arm\'s joints, and their error is in the answer')
    return {'image': image, 'camera': camera_in_base, 'k': k, 'd': d, 'board': board, 'from': result, 'folder': folder}


def seen_from_above(arm, eye, board, square, folder, name, last=None):
    """
    The arm still, its camera straight above `square`, near `board` (as the plans use it) or `last` (as near_look
    has them): the picture as landings.ask takes it ('image', 'camera', 'k', 'd', 'board'), what the record says of
    it ('from'), and for landings.offered the board's corners in it ('found') and the joints it was taken at
    ('joints', and 'by_joints', the camera's pose by them). Saved in `folder` as near_look does. Raises
    RuntimeError: no picture, or no board in it.

    The camera's place over the board is taken by the corners, not by the joints: those had its tilt 3 deg wrong in
    two real pictures (2026-12-27), and the top of the king 2 mm off.
    """
    import board_find as bf  # noqa: PLC0415
    import cv2  # noqa: PLC0415
    _, found, _ = near_look(arm, eye, board, square, folder, name, last=last)
    if isinstance(found, str):
        raise RuntimeError(found)
    q = yaml.safe_load((folder / f'{name}-raw.yaml').read_text())['joints_rad']
    by_joints = eye.camera_in_base(q)
    return {'image': cv2.imread(str(folder / f'{name}-raw.png')), 'k': eye.k, 'd': eye.d, 'board': found['board'],
            'camera': bf.by_corners_alone(found, square, by_joints, eye.k, eye.d), 'found': found, 'joints': q,
            'by_joints': by_joints, 'folder': folder,
            'from': {'camera_from': f'the arm, from straight above, the board from {found["how"]}',
                     'corners_rms_mm': round(float(found['rms_mm']), 1)}}


def look_from_above(args, measured, board_path, pieces, position, what):
    """
    The picture from the arm by itself: over the board as a move starts, on until its camera is straight
    above the piece, then back to where it waits for the next move. As look_by_hand gives it, or None
    where the arm was stopped or did not find the board in the picture: it has said why.
    """
    board = planning(as_seen(measured, load_seen(board_path)))
    port = args.port or bus.find_port()
    arm = ChessArm(port)
    say(f'  arm on {port}')
    bus.say_setup_limits(arm)
    folder = OUT / f'look-{stamp()}'
    eye, view, waits = None, None, False
    try:
        q0 = check_start(arm)
        eye = WristCamera(args.camera)
        look = look_pose(measured, q0)
        try:
            plan = plan_start(arm, board, pieces, position, q0, look, look if args.wait == 'board' else None)
            above = plan_above(arm, eye, board, pieces, position, args.square, look)['q']
        except PlanError as exc:
            raise PlanError(f'{exc}.{fold_advice(arm, q0)}') from exc
        say(f'  ok  the camera straight above the {what}, and back')
        if plan['turned']:
            pp.wait(TURNS_FIRST)
        say(f'\n  Hand on the power switch. {under_way(q0, plan)}')
        run_move(arm, dict(plan, steps=[], park=look), types.SimpleNamespace(step=False), {})
        arm.move(above, label=f'over {args.square}, the camera straight above it')
        try:
            view, why = seen_from_above(arm, eye, board, args.square, folder, 'above'), None
        except RuntimeError as exc:         # no picture: the arm does not stay over the piece for that
            why = exc
        arm.move(look, label='back from over it', clip=False)
        if plan['wait'] is None:
            go_wait(arm, plan)
        waits = True
        if why is not None:
            raise RuntimeError(f'the piece on {args.square} was not measured: {why}')
    except KeyboardInterrupt:
        arm.hold()
        say('\n  stopped')
    except Exception as exc:  # noqa: BLE001
        arm.hold()
        say(f'\n  STOPPED: {exc}')
    finally:
        if eye is not None:
            eye.close()
        try:
            if waits:
                say(waits_where(plan))
                arm.armed = False      # nothing more from this run; the servos keep holding
            else:
                arm.release()
        finally:
            arm.link.close()
    return view


def click_typed(path, what, asked):
    """
    The click asked for at the input, no window: the chess app shows the picture on its page and types
    the pixel clicked. (u, v) in that picture, or None.
    """
    import landings  # noqa: PLC0415
    while True:
        answer = pp.ask(f'Click the middle of the {asked["where"]} of the {what} in {plain_path(path)}, '
                        f'{asked["rings"][0]["across_px"]:.0f} px wide: x y in its pixels, or Enter to skip:')
        if answer in ('', 'q'):
            return None
        try:
            u, v = (float(n) for n in answer.replace(',', ' ').split())
        except ValueError:
            u = v = math.nan
        if 0 <= min(u, v) and max(u, v) <= 2 * landings.CLICK_HALF * landings.CLICK_SCALE:
            return u, v
        say('  that is not a pixel of the picture')


def the_same_piece(square, other, off_mm):
    """A click on `other`, not on `square`: whether that is the piece the move put there all the same."""
    say(f'\n  the click is on {other}, not on {square} ({off_mm:.0f} mm from its centre)')
    answer = pp.ask(f'Is that the piece the move put on {square}? y keeps it as where '
                    'it landed; Enter or anything else does not (a piece put back, or another one)')
    return answer.strip().lower() in ('y', 'yes')


def measure_click(args, view, sizes, name):
    """Where the piece's middle is clicked in the view, against its square's (landings.py): for the trial's record."""
    import cv2  # noqa: PLC0415
    import landings  # noqa: PLC0415
    folder, what = view['folder'], f'{name} on {args.square}'
    shown, asked = landings.ask(view, args.square, name, sizes)
    cv2.imwrite(str(folder / 'click.png'), shown.image)
    if args.no_window:
        clicked = click_typed(folder / 'click.png', what, asked)
    else:
        clicked = click_point(shown.image, f'where is the {what}?', asked['where'])
    if clicked is None:
        return {}
    cv2.imwrite(str(folder / 'marked.png'), landings.marked(shown.image, asked, clicked))
    measured, other = landings.worked_out(asked, clicked)
    out = {'picture': plain_path(folder / 'marked.png'), **measured}
    if other and not the_same_piece(args.square, other, measured['off_centre_mm']):
        out['not_the_landing'] = f'the piece clicked is on {other}, not on {args.square}'
    return out


def move_that_put(square, name):
    """
    (path, trial) of the move that put the `name` now on `square` there, or (None, None): the newest
    finished one that did, unless a later one had no such piece there before it (another game's, or
    the piece came there some other way).
    """
    for path in sorted(TRIALS.glob('chess-*.yaml'), reverse=True)[:LANDED_BACK]:
        trial = yaml.safe_load(path.read_text()) or {}
        if trial.get('outcome') == 'done' and any(s.get('to') == square and s.get('piece') == name
                                                  for s in trial.get('steps') or []):
            return path, trial
        before = cb.parse_fen(trial['position_before']).get(square) if trial.get('position_before') else None
        if before is None or cb.NAMES[before.lower()] != name:
            break
    return None, None


def say_landed(what, landed):
    """Where a piece landed, in words."""
    o = landed['offset_mm']
    say(f'\n  the {what} is {landed["off_centre_mm"]:.1f} mm from the centre: '
        f'{o["files"]:+.1f} toward h, {o["ranks"]:+.1f} toward 8')


def cmd_look(args):
    """How far a piece the arm put down is from its square's middle: a picture of it, and a click on its middle."""
    import landings  # noqa: PLC0415
    pieces = load_pieces(args.pieces)
    board, record, board_path = load_board(args.board, pieces, plan=False)   # where it really is
    position, source = read_position(args)
    say(f'  board {board_path.name}; position ({source}): {cb.to_fen(position)}')
    if args.piece:          # said to stand there, whatever the position has: the arm keeps clear of it too
        position = {**position, args.square: next(k for k, named in cb.NAMES.items() if named == args.piece)}
    if args.square not in position:
        raise RuntimeError(f'which piece is on {args.square}? Give PIECE=pawn (or another)')
    name = cb.NAMES[position[args.square].lower()]
    sizes, what = pieces['pieces'][name], f'{name} on {args.square}'
    args.camera = args.camera or str(record.get('camera', '1'))
    result = {'square': args.square, 'piece_height_mm': sizes['height_mm']}
    if args.by_hand:
        view = look_by_hand(args, board, record, board_path)
    else:
        view = look_from_above(args, board, board_path, pieces, position, what)
        if view is None:
            return 1
    if view is not None:
        result.update(view['from'], **measure_click(args, view, sizes, name))
    if 'offset_mm' not in result and not args.no_window:
        answer = pp.ask('No click. Measured by hand? Type how far it is off toward h and toward 8, '
                        'mm, as two numbers (e.g. 3 -2), or Enter to skip:')
        try:
            a, b = (float(v) for v in answer.replace(',', ' ').split())
            result.update(offset_mm={'files': a, 'ranks': b}, off_centre_mm=round(math.hypot(a, b), 1),
                          measured_by='a ruler')
        except ValueError:
            pass
    if 'offset_mm' not in result:
        say('\n  not measured: no click')
        return 0
    say_landed(what, result)
    path, trial = move_that_put(args.square, name)
    if trial is None:
        say(f'  not kept: no finished move of the arm put the {what}')
    elif result.get('not_the_landing'):
        say(f'  not added to {plain_path(path)}: {result["not_the_landing"]}')
    else:
        landings.add(path, OUT, result)
        say(f'  added to {plain_path(path)}')
    return 0


def cmd_landed(_args):
    """The moves' pictures of where their pieces landed that nobody has answered yet, newest first: a click in each."""
    import cv2  # noqa: PLC0415
    import landings  # noqa: PLC0415
    pictures = landings.waiting(OUT)
    if not pictures:
        say('  no picture of a landing waits for a click')
    for n, picture in enumerate(pictures):
        asked = landings.read(picture)
        what = f'{asked["piece"]} on {asked["square"]}'
        say(f'\n  the {what}, put there by {asked["move"]} at {asked["taken"].replace("T", " ")}: '
            f'click the middle of its {asked["where"]}')
        clicked = click_point(cv2.imread(str(picture)), f'where is the {what}?', asked['where'])
        if clicked is None:
            say(f'  left for later: {len(pictures) - n}')
            break
        landed = landings.answer(picture, TRIALS, clicked)
        if 'on' in landed:
            if not the_same_piece(asked['square'], landed['on'], landed['off_centre_mm']):
                say('  not kept')
                continue
            landed = landings.answer(picture, TRIALS, clicked, anyway=True)
        say_landed(what, landed)
        say(f'  added to {plain_path(TRIALS / asked["trial"])}')
    return 0


# ------------------------------------------------------------------ main

def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    sub = p.add_subparsers(dest='command', required=True)
    for name, helptext in (('board', 'the board\'s place, from the wrist camera'),
                           ('reach', 'which squares the arm can reach (offline)'),
                           ('move', 'the arm makes a move'),
                           ('look', 'where a piece landed, from the wrist camera'),
                           ('landed', 'where pieces landed, by a click in the pictures the moves took (offline)'),
                           ('rest', 'let the arm down from where it waits into a hand')):
        s = sub.add_parser(name, help=helptext)
        if name == 'landed':
            continue
        s.add_argument('--board', help='a chess-board-*.yaml (default: the latest)')
        s.add_argument('--pieces', help=f'the piece sizes (default {cb.PIECES.relative_to(ROOT)})')
        s.add_argument('--port', help='the servo board (default: the only one plugged in)')
        s.add_argument('--camera', help='the wrist camera\'s number (camera-list; default: board: the one '
                                        'that shows the gripper\'s fingers; the others: the one the board '
                                        'was measured with, else 1)')
        if name == 'board':
            s.add_argument('--white', choices=cb.SIDES,
                           help='where white sits, seen from the arm looking out over the board (default: '
                                'from the pieces, set up after the empty board is measured: the lighter '
                                'army is white)')
            s.add_argument('--fen', help='the pieces on the board for that last shot (default: as a game starts)')
            s.add_argument('--shots', type=int, default=5)
            s.add_argument('--surface', help='the playing surface\'s height over the arm\'s base, mm '
                                             '(default: the pieces file\'s board thickness, the board '
                                             'on the arm\'s own table; measured: the camera\'s)')
        if name == 'reach':
            s.add_argument('--squares', help='only these, e.g. e2,e4')
            s.add_argument('--board-at', help='a board not yet measured: x,y,turn[,height] (mm from the pan '
                                              'axis, deg: 0 has rank 1 nearest the arm; mm over the table)')
            s.add_argument('--verbose', action='store_true')
        if name == 'move':
            s.add_argument('move', help='e.g. e2e4; castling is the king\'s move, e1g1')
            s.add_argument('--fen', help='the position before the move (default: the last one saved, '
                                         'else the starting position)')
            s.add_argument('--instead', type=lambda t: [m for m in t.split(',') if m], default=[],
                           help='moves to make instead, in order, if the arm cannot make that one, e.g. h7h6,b6b5')
            s.add_argument('--wait', choices=('board', 'upright'), default='board',
                           help='where the arm holds itself until the next move: over the board, where it looks '
                                'from (default), or folded upright, clear of it')
            s.add_argument('--plan-only', action='store_true', help='plan and check, move nothing')
            s.add_argument('--done', type=lambda text: tuple(text.lower().replace(',', ' ').split()),
                           help='go on with a move that stopped part way: the squares whose pieces it moved '
                                'already, e.g. f4 for e5f4, its pawn on f4 already off the board')
            s.add_argument('--step', action=argparse.BooleanOptionalAction, default=True,
                           help='ask before each phase (default on)')
            s.add_argument('--correct', action='store_true',
                           help='also down at each square, before the jaw closes or opens, ask whether it is right '
                                'and take small moves by hand (h 1: 1 mm toward h), as over each piece before it '
                                'goes down; later moves are aimed by them')
            s.add_argument('--no-look', action='store_true',
                           help='no wrist camera: plan on the board where it was last seen, no close looks')
            s.add_argument('--close-looks', action=argparse.BooleanOptionalAction, default=True,
                           help='look close by over and down at each square, and move the grip onto it '
                                '(default on; --no-close-looks: the first look only)')
            s.add_argument('--aim', action=argparse.BooleanOptionalAction, default=True,
                           help='aim where the moves before found the arm needs its grip (default on; '
                                '--no-aim: as planned, the camera corrects it)')
            s.add_argument('--landings', action=argparse.BooleanOptionalAction, default=True,
                           help='the aim learns from where pieces landed too (default on; --no-landings: '
                                'from the wrist camera\'s looks alone)')
            s.add_argument('--measure', action=argparse.BooleanOptionalAction, default=True,
                           help='on the way back from each piece put on a square, a picture of it from straight '
                                'above, to click where it landed in later (default on; --no-measure: none)')
            s.add_argument('--side-camera', action=argparse.BooleanOptionalAction, default=True,
                           help='the laptop camera beside the board, if placed: pictures before and after, '
                                'where the piece landed (default on; --no-side-camera: not used)')
        if name == 'look':
            s.add_argument('square')
            s.add_argument('--piece', choices=list(cb.NAMES.values()))
            s.add_argument('--fen')
            s.add_argument('--by-hand', action='store_true',
                           help='the arm stays limp: you hold it so that its camera sees the piece from above '
                                '(default: the arm goes there by itself, and back to where it waits)')
            s.add_argument('--no-window', action='store_true',
                           help='no window to click in: the click is asked for as its pixel (the chess app shows '
                                'the picture on its page)')
            s.add_argument('--wait', choices=('board', 'upright'), default='board',
                           help='where the arm then holds itself: over the board (default), or folded upright')
    args = p.parse_args(argv)
    if args.command == 'board' and args.fen:
        try:
            cb.parse_fen(args.fen)
        except ValueError as exc:
            p.error(str(exc))
    if args.command == 'move':
        try:
            for move in (args.move, *args.instead):
                cb.parse_move(move)
        except ValueError as exc:
            p.error(str(exc))
    OUT.mkdir(parents=True, exist_ok=True)
    bus._log = LOG_PATH.open('a', buffering=1)   # a line at a time: it can be followed live
    say(f'\n===== {stamp()}  chess_mover {args.command}')
    try:
        return {'board': cmd_board, 'reach': cmd_reach, 'move': cmd_move, 'look': cmd_look, 'landed': cmd_landed,
                'rest': cmd_rest}[args.command](args)
    except (FileNotFoundError, ValueError, RuntimeError) as exc:
        say(f'  {exc}')
        return 1


if __name__ == '__main__':
    sys.exit(main())
