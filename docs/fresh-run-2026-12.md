# Fresh-eyes run, stages 1–4 (2026-12-11)

The first time anyone other than the author ran the course from a clean
clone, taking the lessons as written. The "learner" was an agent, so
**reading time was not measured**; every time below is command wall time
on one machine.

**Machine:** MacBook, Apple M1, 8 GB RAM; Docker Desktop 29.5.3 with an 8 GB
/ 8-CPU VM; 18–20 GB free disk. Shared with other work: during the run
another session's idle container was up, and the Docker daemon was busy
with other builds.
**Clone:** `https://github.com/narsi97/3vn-robotics.git`, branch `main`,
commit `e31fdec`, into an empty folder. Nothing from the author's checkout
was used.

## How this run differs from a real first run

Read these before trusting any time below.

1. **The cold image build was not measured.** `make setup` could not
   pull from Docker Hub from this machine (problem 1). The Docker image
   `threevn-robotics-dev:local` already existed, built from the same
   `docker/Dockerfile` (unchanged since 2026-09-27), so the rest of
   `make setup` (start the container, `colcon build`) ran against it. The
   several-gigabyte first download, the longest step a stranger will meet,
   has no number here.
2. **Compose project name.** Compose names volumes after the folder of
   the compose file (`docker/`), so a second clone shares `docker_build`,
   `docker_install` and `docker_log` with the first. To avoid writing into
   other people's volumes I ran every `make` target with
   `COMPOSE_PROJECT_NAME=fresh3vn`, so the volumes were `fresh3vn_*`. A
   learner with one clone sees `docker_*`, as lesson 2 says. The container
   name `threevn-ros` and the ports are the stock ones.
3. **Terminals.** My shell had no TTY, so lesson steps that say
   `make shell` were run as `docker compose exec -T ros bash -lc '…'`
   with the same commands, and `make drive` was driven through a
   pseudo-terminal. Long-running targets (`make view`, `play`, `mock`,
   `sim`, `watch`) ran in the background.
4. **Fault injection** was done with `sed` on the clone and reverted with
   `git checkout`; `git status` was clean afterwards.
5. **Skipped, with the reason:**
   `make vnc` (opens macOS Screen Sharing on the host) and the Foxglove
   step (installs an app); stage 4 `make runtime` and `make runtime-verify`
   (needs the registry, and would retag an image other sessions use);
   `docker buildx imagetools inspect ghcr.io/narsi97/…` (hung, problem 1);
   everything that needs a GitHub copy of the repository: the push-and-watch-CI
   step, running the deploy workflow, the Settings → Environments reading;
   all physical-hardware steps (none of stages 1–4 needs any).
6. The clone's container, network and volumes were removed afterwards
   (`docker compose down --volumes`, project `fresh3vn` only). Nothing that
   this run did not start was stopped, removed or pruned.

## README Quick start, as written

| Step | Wall time | Did what it said? | Notes |
|---|---|---|---|
| `git clone` | 1 s | yes | |
| `make doctor` | 1.4 s | yes: eight `ok` lines, "Environment looks good" | Only port 8106 was checked; the compose file publishes five ports (problem 9; fixed here). |
| `make setup` | cold build: failed after 305 s; with the existing image: 0.5 s `up` + 27 s `colcon build` | **no** (cold), yes (warm) | Cold failure: `failed to solve: DeadlineExceeded: ros:jazzy-ros-base` (problem 1). The warm `colcon build` prints about 500 lines, mostly `-- Symlinking: …`, and ends `Summary: 11 packages finished [26.8s]`. |
| `make so101-fetch` | 4.7 s | yes: 13 meshes, `ok` | |
| `make test` | 70 s wall (colcon reports 56.6 s) | yes, but over the "under 60 s" target | `Summary: 1070 tests, 0 errors, 0 failures, 20 skipped`. 1,694 lines of output; "1 package had stderr output: threevn_control" is only flake8 warnings. |
| `make play` | controllers active about 35–60 s after start | yes | RViz showed the SO-101 upright with the forearm level, as lesson 1 of stage 3 describes. About 3–6 fps in the browser. |
| `make drive` | 9–26 s of `colcon build` before the keys work | yes, **except** Ctrl-C | Keys typed during the build are lost. Ctrl-C ends in a Python traceback, `make: *** [drive] Error 1` and Docker's "Debug this Compose error with Gordon" hint (problem 5; fixed here). |

## Stage 1 — Development environment

| Lesson | Listed | Commands (wall) | As the lesson says? | What differed |
|---|---|---|---|---|
| A containerised toolchain | 40 min | `make` 0.3 s, `doctor` 1.4 s, `setup` n/a cold, 28 s warm, `docker image inspect` → `arm64`, `so101-fetch` 4.7 s | partly | Cold build not measured (problem 1). `doctor` lists eight checks and then (after this PR) eleven; the lesson's list is "daemon, architecture, memory, CPUs, free disk, port 8106, git, gh". The lesson's `read:` list includes `docs/getting-started.md`, which was stale (problem 8; fixed here). |
| Container storage and rebuild rules | 30 min | about 5 s | yes | `jazzy`, Gazebo `8.15.0`, every config a symlink into `/ws/src`, `LOCALHOST`. The volume listing showed `fresh3vn_*` because of deviation 2. |
| A fast, budgeted test suite | 30 min | `make test` 70 s; with the planted fault 54 s | yes, with number drift | `1070` tests, not "about 970". 70 s wall, not "under a minute". The fault gave `6 failures` and the five named tests, as written. |
| The hardware seam | 30 min | five `make urdf` calls, about 10 s each (each runs `colcon build` first) | yes | `1`, `0`, `0`, `1`; the `esp32` refusal lists `gz`, `mock`, `feetech`. |
| Diagnosing misleading failures | 25 min | about 15 s | yes | `apt-cache … grep -c` printed `0` and the shell exited 1, the `make: *** [shell] Error 1` the lesson warns about. |
| Project: planted faults | 60 min | baseline 70 s; three faults at 54–75 s each | yes, with two snags | Fault 1: 6 failures. Fault 3 (bus id): 2 failures, one test. Fault 2 (`exec_depend`): 4 failures, not 1, when appended at the end of `package.xml` (problem 10). |

## Stage 2 — Robot description

| Lesson | Listed | Commands (wall) | As the lesson says? | What differed |
|---|---|---|---|---|
| Links, joints and the kinematic tree | 30 min | six `make urdf` calls (about 11 s each), `make view` up in about 10 s | **no, one count** | The lesson expects "Six `revolute` joints and two `fixed` ones". The default profile now also has `camera_link_joint` and `camera_optical_frame_joint`: **four** fixed joints. Axes (`0 0 1` ×6, `0 0 0` ×1) and all six limits match. RViz showed the meshes and six sliders; the Joint State Publisher window covers RViz's Displays panel, and the first frame was blank for about 10 s. |
| Upstream URDF and the profile overlay | 35 min | about 40 s | yes | Origins diff: no output, `exit status: 0`. Limits diff: six lines, only effort and velocity. |
| Validating CAD-exported inertia | 25 min | 1 s in the container | yes | Seven links pass; `gripper_frame_link` fails positive-definite; 0.632 kg. |
| Coordinate frames and TF | 30 min | `tf2_echo` ×2, about 20 s | yes | Translation `[0.391, -0.000, 0.226]` as stated. `tf2_echo` prints several "Waiting for transform … frame does not exist" lines first; the lesson does not say to expect them. |
| Validating with independent parsers | 30 min | about 10 s | yes | `ok` for `mock`, `gz`, `feetech`; no duplicate names. |
| Joint limits from the datasheet | 25 min | three `make urdf`, one `make test` | yes | `1.3002` / `1.7434`; two named tests fail on `effort: 1.2`. |
| Project: fault injection | 45 min | four `make test` at 60–89 s | yes, with one snag | Deleting the last `ready` value gave 15 failures and 7 errors (22 in all) across 12 test names; "write down the first failing test" is ambiguous. |

## Stage 3 — Simulation and control

| Lesson | Listed | Commands (wall) | As the lesson says? | What differed |
|---|---|---|---|---|
| Headless simulation in Gazebo | 30 min | `make play` to controllers active ≈ 35–60 s; two `ros2 control` calls ≈ 3 s each | yes | Three controllers `active`; one hardware component, six interfaces `[claimed]`. Both `ros2 control` commands first print "waiting for service … to become available". |
| Remote views and what they transmit | 25 min | `make watch` ≈ 25 s | partly run | `make watch` worked on top of `make mock`. `make vnc` and Foxglove skipped (deviation 5). |
| Keyboard teleoperation | 30 min | `make drive` 9–26 s build, then instant | yes, **except Ctrl-C** | `+` ×3 reaches 11.5° a step; twelve `.` end at `+110.0 deg  shoulder_pan at its limit`; `h` gives `homing`; `w` gives the "no base" message. Ctrl-C: traceback and `Error 1` (problem 5). |
| Topics, services and actions | 40 min | about 25 s | yes | `/joint_states` averaged 36 Hz (lesson: "well below 50"). Output also shows "A message was lost!!!". |
| Simulation time and wall time | 30 min | 1 s | yes | `real_time_factor` samples: 0.992, 0.994, **0.098**, 1.326, 0.961. The lesson says "about 0.5 and 1.2"; one sample was far outside that. |
| One interface, two backends | 35 min | mock goal 6 s; Gazebo goal 7 s | **no, one claim** | Mock: `SUCCEEDED`, positions exactly as listed. Gazebo: `SUCCEEDED`, but the positions are `0.49983, -6.8e-10, -0.29990, 0.39986, 0.19993, 1.7e-13`: they agree with the commands to about three decimals, not "nine decimal places: `0.49999999…`". |
| Scenarios as tests and demos | 35 min | mock 71 s, Gazebo 79 s (each includes a 12–26 s build) | yes | `6/6 scenarios passed` on both. Gazebo is not noticeably slower per scenario. |
| Project: a scenario for both backends | 90 min | write 5 min; run 23 s mock, 31 s Gazebo; `make lint` 42 s; `make test` 64 s | yes | `Wave` (last arm joint ±0.4 rad) passed on both; a check made wrong failed with `post-condition not met within 15s` after 17 s; `make lint` exit 0; `make test` still green with the new scenario. The lesson does not say which joint or file to edit beyond "`arm.py`". |

## Stage 4 — Testing, CI and delivery

| Lesson | Listed | Commands (wall) | As the lesson says? | What differed |
|---|---|---|---|---|
| Test layers and their scope | 30 min | `make test` 70 s; `make test-ros` 108 s; `make test-sim` **255 s, failed**; `make sim` + `make acceptance` 79 s | **no** | `test-ros`: 14 passed, 2 skipped. `test-sim`: 1 failed, 14 passed, **twice** (problem 2). `make acceptance-report` wrote `./acceptance.md`, but it does **not** name the commit or the target as the lesson says: it says "Telemetry unavailable: dashboard not reachable" unless `make dash` is also running (problem 4). |
| Tests that cannot pass by accident | 40 min | 86 s | yes | Replacing the pattern with `r'(?!)'`: only `test_test_dependencies_are_not_forbidden_by_accident` fails, as written. |
| Maintaining the test time budget | 30 min | `make test` 70 s, pytest `--durations` 16 s | yes | Slowest test 1.32 s. |
| Integration tests on mock hardware | 35 min | `make test-ros` ×2, 108 s and 106 s | yes | With `enforce_command_limits: false`: `test_out_of_limit_command_is_clamped_below_the_seam` FAILED, 1 failed / 13 passed. |
| A minimal runtime image | 35 min | not run | — | Needs the registry; would retag a shared image (deviation 5). |
| CI parity with local builds | 40 min | seam check 3 s | steps 1–2 yes | Step 3 (push, open a PR, watch both architectures go red) needs a GitHub copy (problem 3); skipped. |
| Versioning and release evidence | 30 min | `make test` with `VERSION` bumped, 92 s | yes | Three named failures. 15 `phase-*` tags in a normal clone. |
| Gating hardware deployment | 25 min | greps only | steps 1–2 yes | Step 3 needs a GitHub copy; skipped. |
| Supply-chain inputs of the robot image | 40 min | greps, `so101-fetch` with a wrong checksum | steps 1, 3, 4 yes; **2 no**; 5–7 not run | Eleven `FROM` lines, five external, all by tag. The checksum refusal is as written (`Nothing was installed.`). Step 2 says the nine actions are "pinned to a major-version tag such as `@v4`, not to a commit". In the repository they are pinned to **full commit SHAs** with a `# v4.4.0` comment, the opposite of what the lesson teaches. `imagetools inspect ghcr.io/…` hung. |
| Auditing the deploy workflow | 30 min | greps; `git show 99cb2a4:…` works in a normal clone | steps 1–3 yes | Steps 4–5 need Settings → Environments on a GitHub copy; skipped. |
| Project: fault injection across test layers | 90 min | `make test` ×5, 75–92 s each; `make test-ros` ×1 (106 s) | yes | Predictions and layers matched except as in problem 10. |

## Listed minutes against measured command time

Reading, thinking and typing are not in my numbers, so this is only a
floor on each stage.

| Stage | Listed | Command time (my run) | Where the clock is not command time |
|---|---|---|---|
| 1 | 215 min | about 12 min, **plus the cold build** | The cold build alone could be 10–40 min depending on the connection (about 6 GB); nothing in the lesson says so. |
| 2 | 220 min | about 15 min | Almost all reading. |
| 3 | 315 min | about 25 min | Almost all reading; `make play` start-up is the only wait. |
| 4 | 425 min | about 35 min, **plus the two red `make test-sim` runs (8.5 min)** and the steps that were not run | The CI and registry lessons are dominated by GitHub work and image builds I could not time. |

The `minutes:` values are plausible as reading-and-doing budgets. The
risk is not that they are too long but that the one wait with a large
variance, the first build, is not counted anywhere.

## The ten problems, worst first

Ranked by how badly each stops, or misleads, a learner who knows Docker
and Git but not ROS. "Fixed here" means this PR changes it.

### 1. The first build needs Docker Hub, with no size, time or diagnosis

`make setup` ran `docker compose build`, which sat 120 s on
"resolve image config for docker-image://docker.io/docker/dockerfile:1.7"
and then failed after 305 s with
`failed to solve: DeadlineExceeded: ros:jazzy-ros-base`. Afterwards even
`docker pull hello-world` and `docker buildx imagetools inspect
ghcr.io/narsi97/3vn-robotics:latest` made no progress in 40 s to 20
minutes, while `curl` to `registry-1.docker.io` and `ghcr.io` answered `401`
in under half a second. I did not touch Docker Desktop's settings or its
credential store, so the cause is undiagnosed; it may be this machine.
Whatever the cause, `make doctor` said everything was fine, the error names
no fix, and the learner has no way to tell "slow" from "stuck". It blocked
`make setup` from a cold start, and stage 4's runtime-image and registry steps.
**Suggested fix:**
(a) put the download size and a realistic time in the README and lesson 1
(the README comment now says "first run: ~6 GB download");
(b) have `doctor.sh` do one registry round trip the way the build does
(`docker buildx imagetools inspect ros:jazzy-ros-base` with a 20 s limit)
and warn with the likely causes (VPN or proxy, Docker Desktop restart, `docker logout`);
(c) drop the `# syntax=docker/dockerfile:1.7` line from the Dockerfile if no
1.7-only feature is used: it costs a second registry round trip on every build;
(d) add a "build hangs or says DeadlineExceeded" entry to `docs/troubleshooting.md`;
(e) longer term, publish the dev image to GHCR and let `make setup` pull it,
so a learner downloads layers instead of building them.

### 2. `make test-sim` is red on the default robot (fixed here)

`test_gz_gripper.py::test_a_light_press_does_not_lock_the_finger` fails
on a clean `main`: `ros2 action send_goal /gripper_controller/gripper_cmd
… position: 1.4` times out after 60 s, with "invalid value encountered in
divide" in the warnings. It failed 2 of 2 runs (about 4 min each).
`THREEVN_PROFILE=threevn_arm_v1 python3 -m pytest test/test_gz_gripper.py
-m slow` passes 3 of 3 in 38 s. The file's own docstring says it is about the
3VN arm's prismatic finger; `make test-sim` now defaults to
`PROFILE=so101_follower`, whose jaw is revolute. So stage 4's first
checkpoint ("All four layers are green on your machine") cannot be met, and the
README's status claim for this tier does not hold for the arm the course teaches.
Why nobody saw it: `simulation-tests.yml` runs the same pytest command
with no `THREEVN_PROFILE`, and `src/threevn_sim/test/conftest.py` defaults
to `threevn_arm_v1`, so CI is green on the arm the course no longer teaches
and never runs Gazebo against the SO-101.
**Fixed.** The cause was in the test: `closing_direction()` took the
direction the finger's link origin moves between closed and open. The
SO-101's jaw link origin sits on its joint axis, so that is a zero
vector, normalised to NaN, and the NaN wrench left the next gripper goal
hanging. `test_gz_gripper.py` now presses a revolute jaw with a torque
about its joint axis (a twentieth of its effort limit, the same fraction
as the Arm 1's 0.05 N of 10 N) and a prismatic finger with the force it
always used. With the fix `make test-sim` gives **15 passed in 254 s** on
the SO-101 and the three gripper tests still pass on `threevn_arm_v1`
(3 of 3). Overdriving the press to five times the effort limit makes the
test fail again, so the torque does act on the jaw. And
`simulation-tests.yml` gets a second run, on `so101_follower` after
fetching its description, so CI no longer covers only the arm the course
has moved away from (this step is new and has not run yet: the PR's own
CI run is its first test).

### 3. The CI and deploy lessons assume a GitHub copy the Quick start never makes

Stage 4's prerequisites say "your own copy of the repository to push to".
The Quick start clones `narsi97/3vn-robotics`, the only remote. No lesson says
to fork, set a remote, enable Actions, create the `robot` environment or find
a registry to push to. Lessons "CI parity", "Gating hardware deployment" and
"Auditing the deploy workflow" each have a step that cannot be done without that
(push and watch CI; run the workflow; read Settings → Environments), and
"Supply-chain inputs" inspects `ghcr.io/narsi97/…`, not the learner's.
I skipped all of them. **Suggested fix:** a short "Your own copy" step at
the start of stage 4: fork, `git remote`, enable Actions, what the first push
will build, and what is expected to fail in a fork (the GHCR publish, the SSH
deploy) so a red run is not read as the learner's mistake.

### 4. Some expected outputs do not match what a correct run prints

A learner who sees different output than the lesson promises will think the
environment is broken. All were checked against a correct run:

| Lesson | Says | Actually |
|---|---|---|
| Stage 2, links and joints | six revolute and two fixed joints | six revolute and **four** fixed (the camera adds two) |
| Stage 3, one interface two backends | Gazebo positions match "to about nine decimal places: `0.49999999…`" | about three decimals: `0.49983…` |
| Stage 4, test layers | `./acceptance.md` names the commit and the target | neither, unless `make dash` is also running |
| Stage 4, supply-chain inputs | the actions are pinned to a major-version tag, "not to a commit" | pinned to full commit SHAs with a version comment |
| Stage 1, fast tests | about 970 tests, under a minute | 1,070 tests, 54–92 s wall (70 s typical) |
| Stage 3, real-time factor | "about 0.5 and 1.2" | one of five samples was 0.098 |
| Stage 1, `make doctor` | eight checks listed | eleven after this PR |

**Suggested fix:** correct each in the YAML (other sessions own those
files, so not done here). For counts that drift (tests, fixed joints),
write "about" with a range, or have `make course-check` run the command and
compare. The acceptance line also needs "run `make dash` in a third terminal
first" in the step, or the report should say how to get the commit.

### 5. Ctrl-C in `make drive` prints a traceback and fails (fixed here)

`teleop.py` called `rclpy.shutdown()` in `finally`; Ctrl-C had already shut
rclpy down, so a learner following the lesson's last step saw
`RCLError: failed to shutdown: rcl_shutdown already called`,
`make: *** [drive] Error 1` and Docker's "Debug this Compose error with
Gordon" hint, right after being told that nothing is wrong. **Fixed:**
`rclpy.try_shutdown()`; verified by a Ctrl-C through a pseudo-terminal: no
traceback, no `Error 1`. The same `make: *** … Error 1` still appears
after `make shell` ends with a non-zero last command; the lesson already
explains that one.

### 6. ROS vocabulary is used before it is defined

A learner who knows Docker, Git and CI but not ROS meets, before any
definition: `make urdf` and "URDF" nine times in stage 1 (defined in
stage 2, lesson 1); "ros2_control", "controller manager" and
"`SystemInterface` plugin" in stage 1's seam lesson (ros2_control is never
a glossary term; "controller manager" arrives in stage 3, lesson 1);
`/joint_states` in stage 1's lab tasks; "colcon" in lesson 1's expected output
(defined in lesson 2); `ros2 control list_controllers` and "topic", "node"
in stage 3, lesson 1 (defined in lesson 4); `tf2_echo`, "frame" and `xacro`
without a sentence of explanation at first use. **Suggested fix:** a one-page
"ROS in ten minutes" before stage 1 (node, topic, service, action, URDF,
frame, launch file, colcon, ament) that the lessons link to at first use, or
move the existing `concepts:` entries earlier. The glossary page exists but
the first-use text does not link to it.

### 7. Output noise, and the build runs before every command

Nearly every target (`test`, `view`, `play`, `drive`, `scenario`, `urdf`)
depends on `build`, which runs a full `colcon build` first: 9–27 s and
about 500 lines, mostly `-- Symlinking: …` and `Built target …`. `make
test` prints about 1,700 lines. The lesson's expected output (e.g. the
`joints:` line of `make drive`) is below that. Keys typed while
`make drive` is still building are lost. `make test` took 54–92 s wall, so
the "under 60 seconds" budget the lesson calls a design constraint was missed on a normal laptop.
**Suggested fix:** use quieter colcon handlers for `build`
(`--event-handlers console_cohesion+ summary+` or `status+`) and print only
failures; skip `colcon build` when nothing under `src/` changed; for `make
drive`, print "ready" last. Say in the lesson what "good" looks like (the
`Summary:` line) rather than showing it only in `expect:`. Consider
measuring the budget from `colcon test` rather than wall time, or raising
it to 90 s.

### 8. Stale docs that a learner reaches by following a link (fixed here)

Lesson 1's reading list includes `docs/getting-started.md`, which had no
`make so101-fetch` step (so `make view` and `make urdf` stopped on a
missing `so101.urdf`), described the robot as an "arm on a mobile base,
with a camera", said `1..4` picks a joint and `w a s d` drives, and said
the sim runs at "a third of real time" (measured here: about 1.0). The
README said the fast suite was "166 tests in ~7 s", `make test` "~11s", and
that there were "12 Gazebo integration tests in ~106 s". **Fixed:**
both updated. Also: the live site at 3vnsystems.com has lesson titles that
differ from `main`'s YAML (for example "A simulator that runs in CI" against
"Headless simulation in Gazebo"); the commands in the lesson pages matched.
**Suggested fix:** deploy the site from `main` after each merge and show the
commit it was built from in the footer.

### 9. Shared Docker names, volumes and ports; doctor checked one port (partly fixed here)

`container_name: threevn-ros`, the image tag `threevn-robotics-dev:local`
and the compose project name `docker` (from the folder) are fixed. A second
clone, a worktree or an old checkout shares the first one's `docker_install`
volume and fights it for the container name, and `make nuke` also runs
`docker builder prune -f`, which empties the build cache for every project on the
machine. `make doctor` checked only port 8106, but the container publishes
8106, 8107, 6570, 5906 and 8765; a conflict on any of the last four stops
`make setup` at its `up` step, after the multi-gigabyte build. **Fixed:**
`doctor.sh` now checks all five, plus `make` and the `docker compose` v2 plugin
(tested with a listener on 8765: `FAIL … in use by another process`).
**Suggested fix:** give compose a `name:` and the container a per-clone name,
or say plainly in lesson 1 that one machine runs one clone at a time; drop
the machine-wide prune from `nuke`.

### 10. Fault-injection steps are under-specified

* Stage 1 fault 2: "add `<exec_depend>ros_gz_sim</exec_depend>` to
  `package.xml`" does not say where. Appended before `</package>` (after
  `<export>`), `make test` gave **four** failures, because `xmllint` also
  rejects the order, hiding the one test the lesson wants noticed.
* Stage 1 fault 3: "in the same file's `joints:` block, give `elbow_flex`
  the bus id 2". The file has two `joints:` blocks (top level and under
  `leader:`) and three lines starting `elbow_flex`.
* Stage 2 project, third error: deleting the last `ready` value gives 22
  failing items; "the first failing test" is not defined.
* Stage 3 project: no file or joint is suggested for `Wave`, which joint to
  move, or that adding a class to an existing file needs no rebuild.

**Suggested fix:** give exact line anchors (`sed -i` one-liners, as this run
used) or say which test the learner should look for; say "expect N failures,
look for this one".

## Smaller observations

* `make drive`'s help line "`1..9` select joint" is right, but the lesson says
  press `+` three times; two suffice (speed starts at 2/4).
* `ros2 topic echo` and `send_goal` print "A message was lost!!!" without
  explanation.
* `make view`'s Joint State Publisher window opens on top of RViz's Displays
  panel; RViz runs at 3–6 fps in the browser (the lesson says "possibly laggy").
* `make help` omitted `make acceptance-report`, which stage 4 uses (fixed here).
* `make` help and lessons do not mention that `make play`, `make mock`,
  `make sim` and `make view` stay in the foreground and need a second
  terminal (the README now says so for `drive` and `stop`).
* The noVNC page was reached with `?autoconnect=1`; whether a learner
  opening plain `vnc.html` must press **Connect** was not checked, and the
  lessons do not say.

## What this PR changes

* `src/threevn_control/threevn_control/teleop.py`: `rclpy.try_shutdown()`
  (problem 5).
* `scripts/doctor.sh`: all five published ports, `make`, `docker compose`
  (problem 9). Lesson 1's list of checks is now short by three; the
  YAML is not touched here.
* `docs/getting-started.md`, `README.md`: `so101-fetch` step, the SO-101's keys, current
  test numbers, `make stop`, first-build size (problems 1, 8).
* `Makefile`: `make` help lists `acceptance-report`; `.PHONY` too.
* `src/threevn_sim/test/test_gz_gripper.py` and
  `.github/workflows/simulation-tests.yml`: the `make test-sim` fix and
  an SO-101 run in CI (problem 2).

No file under `course/` was changed.
