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

## Interface

Nothing here is imported by another component. What it offers is the make
targets above. It uses the arm (`so101_bus`, `pick_place`, `keep_clear`,
`servo_ids`, `fake_arm`), vision (`camera_host`, `wrist_camera`) and the
ROS stack (`threevn_perception`'s camera model).
