# lab/

The browser lab: the SO-101 in a page, drawn with three.js and driven like
the real one, and over Web Serial the real arm itself. `make site` builds
it into the course site. A component of its own
([ADR-0007](../docs/decisions/0007-components.md)).

## Test it alone

```bash
make lab-test
```

In a `python:3.12-alpine` container with PyYAML, as `make course-check`
runs. Only `test_fetch.py` runs on the host, as the fetch scripts do: it
needs `python3`, `bash`, `curl` and `openssl` there. `make site` renders the
lab itself and refuses a lab it cannot build.

## What is here

| File | What |
|---|---|
| `build_lab.py` | The lab's pages and checks. Reads the robot profile, upstream's SO-101 description (`make so101-fetch`) and the keyboard teleop's `JOG_STEPS` |
| `build_flow.py` | The build-up page (`flow.html`), from `course/flow.yaml` |
| `lab.js` | The page's program: the arm, its scenes, and the keep-clear rule, the same one as `arm/keep_clear.py` |
| `serial.js` | The real arm over Web Serial, loaded only when it is opened |
| `board.js` | The real chess board and its pieces where the wrist camera last found them, and the arm's next move played as the mover planned it, before the arm makes it. Only in the page the chess app opens (`lab.html?board=real`, from that app's `/lab`). It reads that app and never moves the real arm. With **Lab** chosen in that app no other arm is behind the drawn one: it makes the game's moves itself, in step with the mover's plan, and the panel has its go, its Stop and its speed ([a game in the lab](../skills/chess/README.md#a-game-in-the-lab-with-no-arm)) |
| `capture.js` | The recorder's picture encoder, a worker |
| `flow.js` | The build-up panel |
| `fetch_lab.sh` | three.js, pinned and checksummed (`make lab-fetch`; `make site` runs it) |
| `test_flow.py`, `test_tasks.py`, `test_fetch.py` | The suites `make lab-test` runs: the build-up page, the lessons' tasks, and what `fetch_lab.sh` and `scripts/fetch_so101.sh` do when a server refuses them a file |

## Interface

What other components may import ([`components.yaml`](../components.yaml)):
`build_lab` (the lab's pages, and its URDF reader) and `build_flow`. The
lab uses the ROS stack: it reads `JOG_STEPS` from
`src/threevn_control/threevn_control/teleop.py`, so the browser jogs as the
teleop does. A change to `lab.js`'s keep-clear rule has to agree with
`arm/keep_clear.py`, which the maintainer reviews.
