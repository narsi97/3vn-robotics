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
| `board_reset.py` | The board reset after a game: what the arm can put back and in which order (`plan`), and one piece carried (`carry`). The app runs both |
| `chess_board.py` | The board as the arm sees it: where each square is and what stands on it. No arm, no camera |
| `board_find.py` | The board found again in a picture, near where it was |
| `side_camera.py` | A laptop camera beside the board (`make side-place`, `side-check`, `side-look`) |
| `wrist_fingers.py` | Where the wrist camera sits against the gripper's fingers (`make chess-fingers`) |
| `relearn.py` | The trials' close looks at the board, judged again from their saved pictures by the finder as it is now (`make chess-relearn`) |
| `app/` | The chess app: `server.py` (`make chess-app`; without an arm: `FAKE=1`, or `LAB=1` for the one drawn in the lab), the game and the page. `static/tokens.css` and `static/shell.css` are the course site's look, copied: change them there |
| `test_*.py` | The suites `make chess-skill-test` runs |

Every move the arm makes is recorded in `datasets/trials/`
(`chess-*.yaml`), which is this skill's; the site counts them. If you saw a
move fail and its record says `outcome: done`, say so in the record's
`note`, with the words "Done by the log only": the site then counts it as a
try, not as a move done.

The app's Stop is Ctrl-C to the run: the arm holds where it is, and is let
go only when you say you hold it. Kept holding, it can go on from there: Try
again takes it straight up over the pieces, looks at the board again and goes
on with the first piece that is not where it goes yet. (The arm in the lab goes
back instead: see below.) When a run has not
stopped after 3 seconds the page says so, and what to do: switch the arm's
power off, or answer the question the run still waits at.

Each press of Stop, and of Rest during a run, is sent to the app twice, by its
two names on this computer (`127.0.0.1` and `localhost`), and counts once. A
browser opens at most six connections to one name, for all its tabs together:
on 2026-12-31, on a busy computer, status requests had taken all six, and a
Stop waited behind them until it was called off. The page now sends one status
request at a time, and says when the app has not answered for 3 seconds: what
it shows may then be old, and Stop can be pressed whatever it says is running.

## The board in the lab

**Lab**, at the top of the app's page, opens the course's browser lab with the
real board and pieces in it (`make site` in this folder first; it needs
`make so101-fetch` and `make lab-fetch` once). The board is where the last look
found it, moved as the mover moves it before planning (`app/lab_board.py`); it
follows the game while the page is open. **Pose the arm as in the last look**
puts the drawn arm where the real one took that look, so the lab's wrist view
can be held against the look's picture.

Which piece stands where is the game's word, not the camera's: a piece put on
another square than the game says, or knocked over, does not show. Each is drawn
at the middle of its square, and nothing there has weight or stops the drawn
arm. The pieces the arm took stand beside the board where it put them; the ones
you took are not drawn. That page cannot open the arm's port or a camera: the
mover has them.

### The planned move, before the go

While the arm waits for your go, the lab plays the move it has planned: the
drawn arm picks each piece up, carries it and puts it down. **See the move in
the lab first**, beside the go button, opens it; it plays by itself, twice as
fast as the arm, and the slider goes to any moment of it. The go stays on the
chess page, beside Stop: nothing in the lab moves the real arm, and the app
refuses a go from there. With **Plan only** on (Game settings) the lab plays a
move that is not to be made.

It is the mover's own plan, not one made for the lab: before it asks anything,
`chess_mover.hand_out` writes it to `datasets/chess/plan.json`, every leg with
its joint angles and its time. What only the way there tells is not in it:

- the look at the board. A board found moved is planned on again, and the lab
  then has that plan;
- the few mm by which the camera close by and what it learned before put a grip
  right, and what you correct by hand;
- a grip that misses, and the next try.

The real arm ends a few mm lower than it is told, so the plans aim 6 mm higher
(`ARM_LOW`). The drawn arm goes where it is told: its jaws close 6 mm further up
the piece than the real ones are meant to.

### A game in the lab, with no arm

With **Lab (drawn arm)** chosen (see below), the arm drawn in the lab plays: you
click your move on the chess page, the same mover plans the arm's answer, and
the drawn arm makes it in the lab. That takes no arm, no board and no camera,
only the lab built in this folder (`make site`, as above). Keep the two pages
in windows side by side.

- Nothing to set up. Its board is measured and mapped already: a real one's
  records of 2026-12-21, which `fake_mover.lab_world` puts in its folder. The
  arm reaches 56 of its 64 squares, all but a1, a2, a4 and h1 to h5. **Make it
  without the arm** is for a move there, and for one the mover finds no safe way
  to make: it refuses here what it would refuse the real arm.
- One question. No one stands at the arm, so the mover's others (is that spot
  clear, hold the arm) are answered for you, and its output says so. The go is
  yours, on the chess page or in the lab, beside the move it is for. Auto (see
  below) gives that one too.
- In step. The drawn arm plays the plan by the clock from the go on, as fast as
  the real arm or 2 or 4 times that, and the pretend arm the mover drives keeps
  to the same clock (`fake_mover.LabRig`). So the move is over on both pages
  when the drawn arm has made it.
- A move is made whole or not at all. Stopped, from either page, or not
  finished, it leaves the arm and the pieces back where they were.
- No look at the board, and no grip put right by a few mm: the board and the
  pieces are where the plan has them.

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

## Which arm: pretend, in the lab, or real

The strip under the app's header says which arm the page is connected to, on
every view, and changes it. Each has its own board, game and records, in the
folder the strip's tooltip names, so setting up one does not set up another.

| In the strip | Started with | What moves | Its folder |
|---|---|---|---|
| **Test (pretend arm)** | `make chess-app FAKE=1` | nothing: a pretend arm and camera, for trying the app out, its setup and all its questions | `datasets/chess-app-demo/` |
| **Lab (drawn arm)** | `make chess-app LAB=1` | the arm drawn in the 3D lab: a game without an arm | `datasets/chess-app-lab/` |
| **Real arm** | `make chess-app` | the SO-101 | `datasets/` |

The arm does not change while a run is going. A page left open on one arm
cannot press a button once another window has changed to another, all but Stop.
One chess app on the computer has the real arm at a time.

## Auto: the arm makes its move without asking

The **Auto** switch on the Play page has the app press the arm's buttons for
you: once you click your move, the arm makes its own from start to end. It is
the same run as without it, only the answers come by themselves, so it can be
switched on or off in the middle of a move. Switched off, the next question
waits for you. The session log has `y` where Auto answered and nothing where you
did.

- Move your piece on the board first, take your hand away, then click the move.
  Keep the table round the arm clear: Auto also says yes to "is the table clear
  beside it" and "is that spot clear".
- Before the arm starts, the page counts down 3 seconds, with **Stop** beside
  it. The go is given only while the page is open, since Stop is on it. In the
  Lab, where nothing real moves, the drawn arm goes as soon as it has its way
  worked out.
- Stop and Rest switch Auto off, and so does letting the arm go limp. It is off
  each time the app starts, and after a change to another arm.

Some questions stay yours, and the page says so:

- letting the arm go limp: it has to be held;
- a jaw the arm could not bring over the piece, or that would come down on one
  beside it. Once you have moved it there by hand, whether it is right at that
  piece is yours to say as well;
- the spots for captured pieces all taken: the arm uses the first one again,
  and cannot see whether you cleared it;
- a click in a picture, and what measuring the board asks.

The rules are in `app/jobs.py` (`by_itself`, `Auto`).

## Resetting the board after a game

When a game is over, **Reset the board** on the Play page has the arm put
the pieces back where they start, those beside the board too. In the middle
of a game the same button is under Moves.

1. It works out what it can do. This takes a few minutes, and nothing moves.
2. The page says how many pieces the arm can put back, how long it takes and
   what is left to you, with the reason for each. It may ask two things of
   you before it starts:
   - **Move these yourself first**: a few pieces that stand so close
     together that the jaws have no way down round any of them.
   - **Pieces you took**: the arm knows where it put the ones it took, from
     its own records. Where yours stand it cannot know, so it names a spot
     for each, measured from the board's edge. Tick the ones you set there.
     It stops over each and lets you correct the jaw before it goes down.
3. It makes one carry after another, each with the same checks, looks,
   questions and Stop as a move. With Auto off it asks before each one.
   Put no piece on the board yourself meanwhile: the arm would not know.
4. At the end it lists what is yours. Once every piece stands, **The board
   stands: new game** starts the next one.

A piece it finds no way for, or misses, waits until the others stand, and is
then tried once more. After a miss where the camera cannot say that the piece
still stands, and after a Stop, it pauses; if a piece may be anywhere, it asks
you where it is now, and does not go on before you have said. Closing the app
loses nothing: it picks up from the last carry's record.

A carry is no move of a game. Its records are `datasets/trials/reset-*.yaml`,
which the Records page, the site's counts and the arm's aim leave out. The
game itself is kept in `datasets/chess/games/` when the next one begins.

It works on the pretend arm too: a whole reset was played there from a
finished game on 2027-01-01, 21 carries, with a Stop on the way. Not tried
on the real arm yet.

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
targets above, and two paths of the app for the lab's `board.js`:
`/api/lab/board`, which it draws and plays, and `/api/lab/go`, the go for the
arm in the lab. It uses the arm (`so101_bus`, `pick_place`, `keep_clear`,
`servo_ids`, `fake_arm`), vision (`camera_host`, `wrist_camera`) and the
ROS stack (`threevn_perception`'s camera model).
