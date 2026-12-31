# skills/chess/

The SO-101 makes chess moves on a real board, one at a time. A scripted
mover finds the board with the wrist camera, plans each grip and carries a
piece from square to square; a local web page (`app/`) sets up a game and
sends its moves to the arm. A skill: it drives the arm through the arm's
own interface and owns nothing of the arm
([ADR-0007](../../docs/decisions/0007-components.md)).

## Test it alone

```bash
make chess-skill-test   # make chess-test, side-test and chess-app-test (about 11 minutes on a Mac)
```

On the host, in `.venv-host`. The mover runs on `fake_arm`'s simulated bus
and on pictures the tests make, so no arm and no camera.

## What is here

| File | What |
|---|---|
| `chess_mover.py` | The mover: `board`, `reach`, `move`, `look`, `rest`, `landed` (`make chess-board`, `chess-reach`, `chess-move`, `chess-look`, `chess-rest`) |
| `chess_board.py` | The board as the arm sees it: where each square is and what stands on it. No arm, no camera |
| `board_find.py` | The board found again in a picture, near where it was |
| `side_camera.py` | A laptop camera beside the board (`make side-place`, `side-check`, `side-look`) |
| `wrist_fingers.py` | Where the wrist camera sits against the gripper's fingers (`make chess-fingers`) |
| `relearn.py` | The trials' close looks at the board, judged again from their saved pictures by the finder as it is now (`make chess-relearn`) |
| `app/` | The chess app: `server.py` (`make chess-app`; `FAKE=1` without an arm), the game and the page. `static/tokens.css` and `static/shell.css` are the course site's look, copied: change them there |
| `test_*.py` | The suites `make chess-skill-test` runs |

Every move the arm makes is recorded in `datasets/trials/`
(`chess-*.yaml`), which is this skill's; the site counts them. If you saw a
move fail and its record says `outcome: done`, say so in the record's
`note`, with the words "Done by the log only": the site then counts it as a
try, not as a move done.

The app's Stop is Ctrl-C to the run: the arm holds where it is, and is let
go only when you say you hold it. Kept holding, it can go on from there: Try
again takes it straight up over the pieces, looks at the board again and goes
on with the first piece that is not where it goes yet. When a run has not
stopped after 3 seconds the page says so, and what to do: switch the arm's
power off, or answer the question the run still waits at.

## Where the jaws come down

The open jaws come down with the piece midway between them, 5.5 mm of room on
either side. With another piece close beyond the fixed (black) jaw, that jaw
comes down midway between the two, never planned nearer than 3 mm to either.

The arm goes to where the piece stands, not to the middle of its square, as
far as the camera can tell from over it:

- a pawn, light or dark, is found by its head;
- the black king by its foot, against the corners of the board round it in the
  same picture (`board_find.find_foot`). A foot that does not stand out from its
  square, looking nearly as much like one 3 mm aside, is not gone by: the jaws
  go over the square's middle. That is so in 2 of the 26 pictures there are of
  it from above (2026-12-23 to 12-28). One is on e3, a dark square, where it had
  been taken 2.6 mm wrong and the jaw closed beside it;
- the other dark pieces are looked for the same way, but there are no pictures
  yet to try that on. Where they stood is kept in the trial (`stands`), and
  the jaws go over the square's middle. `FOOT_TRUSTED` says which are gone by;
- for the other light pieces, the square's middle.

If the jaws cannot be brought within 5 mm of the piece, or would come down on
one beside it, the arm says so in its question before going down. Run without
those questions (`--no-step`), it does not go down.

When the jaw closes on nothing it goes up, and a pawn or the black king is
looked for again from there: the jaw may have pushed it. The next time down is
onto where it stands now. If it does not stand there any more, or too far from
its square's middle, the arm stops and says so. Another piece, or a king not
seen surely, is tried once more where it was, moved by what the camera saw of
the board down there.

## The pretend arm or the real one

The strip under the app's header says which arm the page is connected to, on
every view, and changes it: **Test (pretend arm)** or **Real arm**. `make
chess-app` starts on the real one, `make chess-app FAKE=1` on the pretend one.
Each has its own board, game and records (`datasets/` and
`datasets/chess-app-demo/`; the strip's tooltip names the folder), so setting
up one does not set up the other.

The arm does not change while a run is going. A page left open on the pretend
arm cannot press a button once another window has changed to the real one, all
but Stop. One chess app on the computer has the real arm at a time.

## Correcting the arm by hand

Over each piece, before it goes down, the arm asks whether the jaw is lined up,
with a button for each way to move it sideways (a, h, 1, 8). This needs no
setting; only with the questions between phases off (`--no-step`) is it left
out. The jaw is then over where it will come down: what the joints hang short
of where they were sent is taken out first. Once moved by hand, it goes
straight down from where it was left, and asks once more before the jaw closes.

The next moves near there learn mostly from where the camera then sees the jaw,
down at the piece. The correction itself counts as a quarter of a look
(`HAND_PICK_WEIGHT`): the jaws hold a piece as well 4 mm off either way, so
where a person leaves them says little of where the arm goes. (Until 2026-12-27
it counted as four, and one on f5 aimed the next move, on e4, 15 mm aside.)

With **Let me correct the arm** on (Play, Game settings; `--correct` in the
Terminal), the arm stops down at the piece before the jaw closes, and at the
square before it opens. The page then has a button for each way to move it,
0.5 to 5 mm a press and 15 mm in all. Each press is planned and checked like
the camera's own corrections, and refused if it would touch the board or
another piece.

The move's trial keeps what was done (`by_hand`). If the grip then held, or
the piece was let go, the next moves near there are aimed by it (`Aim`): a
correction where a piece is put down counts as one look of the camera
(`HAND_WEIGHT`), one where it is picked up as a quarter. Moves up and down are
kept, and not learned from. Captured pieces put down beside the board are not
asked about.

The asking and the limits are the arm's own (`arm/by_hand.py`), for any skill.

## Measuring where a piece landed

**Measure the landing** on the app's page after the arm's move, or `make
chess-look SQUARE=e4`. The arm goes over the piece by itself, takes a picture
with the wrist camera straight above it, and goes back to where it waits. You
click the middle of the piece's top in the picture; in the app a ring shows how
wide that top is from there, so it can be laid round it before you save. How
far the piece is from its square's middle goes into the move's trial
(`landed`), and the next moves near there are aimed by it.

From straight above, because on a slant a piece's top is not over its foot: held
by hand, 18 and 21 degrees off (2026-12-27), the answer could be 1 to 3 mm wrong
from the piece's height alone. The camera's place over the board is taken from
the corners in the picture, not from the arm's joints: those had its tilt 3
degrees wrong in both, and the king 2 mm from where it stood.

The gripper stays 8 mm or more from every piece; where it cannot, the arm says
so and stays where it is. With all 32 pieces standing that is over c8 and d8, by
the black queen. `ARGS=--by-hand` is for those: the arm limp, held over the
piece by you. The app knows where the pieces stand; `make chess-look` takes them
as the arm's last move left them, so give it `FEN=` once you have moved too.

## What the arm learns from, and judging it again

Each move aims its grips by what the camera's close looks found the moves
before it needed (`Aim`, from the trials). Every look's picture and joints are
kept in `datasets/chess/look-move-*/`. When the finder of the board gets
better, `make chess-relearn` judges the old looks again from those pictures and
writes `datasets/trials/looks-again.yaml`, which the aim takes in place of the
trials' own readings. The trials are not changed, and without that file they
count as they are. It moves nothing and opens no camera; about 20 seconds.

It was first needed on 2026-12-27: close over a square the finder took marks on
the wood for the board's corners, and had e7 4 to 7 mm off in four looks of five.

## Interface

Nothing here is imported by another component. What it offers is the make
targets above. It uses the arm (`so101_bus`, `pick_place`, `keep_clear`,
`servo_ids`, `fake_arm`), vision (`camera_host`, `wrist_camera`) and the
ROS stack (`threevn_perception`'s camera model).
