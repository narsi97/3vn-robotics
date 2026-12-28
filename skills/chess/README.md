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
(`chess-*.yaml`), which is this skill's; the site counts them.

The app's Stop is Ctrl-C to the run: the arm holds where it is, and is let
go only when you say you hold it. Kept holding, it can go on from there: Try
again takes it straight up over the pieces, looks at the board again and goes
on with the first piece that is not where it goes yet. When a run has not
stopped after 3 seconds the page says so, and what to do: switch the arm's
power off, or answer the question the run still waits at.

## Correcting the arm by hand

Over each piece, before it goes down, the arm asks whether the jaw is lined up,
with a button for each way to move it sideways (a, h, 1, 8). This needs no
setting; only with the questions between phases off (`--no-step`) is it left
out. Up there the joints hang a little short of where they were sent, so the
jaw may look a few mm off where it would close. Once moved by hand, it goes
straight down from where it was left, and asks once more before the jaw closes.
What the next moves near there learn is where the camera then sees the jaw, down
at the piece: from above a person judges by eye, and the first two corrections
(2026-12-27) were 8 and 13 mm from it. Only where the camera saw nothing down
there does the correction itself count, as `HAND_ABOVE_WEIGHT` looks.

With **Let me correct the arm** on (Play, Game settings; `--correct` in the
Terminal), the arm stops down at the piece before the jaw closes, and at the
square before it opens. The page then has a button for each way to move it,
0.5 to 5 mm a press and 15 mm in all. Each press is planned and checked like
the camera's own corrections, and refused if it would touch the board or
another piece.

The move's trial keeps what was done (`by_hand`). If the grip then held, or
the piece was let go, the next moves near there are aimed by it (`Aim`): one
correction by hand counts as `HAND_WEIGHT` looks of the camera. Moves up and
down are kept, and not learned from. Captured pieces put down beside the
board are not asked about.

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
