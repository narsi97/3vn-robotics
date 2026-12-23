# 3VN Robotics

The code behind **Robotics Software Engineering**, a hands-on course
taught on one robot: TheRobotStudio's **SO-101**, an open five-joint arm
with bus servos. The arm is built up the way a software system is — a
description you can test, a simulator that runs in CI, a hardware seam
that lets the same code drive Gazebo or six real servos, then
deployment, observability, kinematics, a camera and models.

The premise: an experienced software engineer already knows Git, Docker,
testing, CI/CD, Linux and observability. Robotics is not a separate
discipline to learn from scratch — it is a domain those skills transfer
into. This repository is built to make that transfer concrete. The
course itself is `course/*.yaml`, rendered into a site by `make site`;
see [`docs/course-site.md`](docs/course-site.md).

**Running a small business, not writing robot software?** Start with
[`docs/for-small-businesses.md`](docs/for-small-businesses.md): which
tasks a US$130–140 open arm suits, what it really costs, how to measure
it on your own job, and what is not measured yet.

**You do not need a robot to start.** Simulation-first is a hard
requirement, not a convenience: the first four stages run entirely in
simulation, and the physical arm is simply another execution target.

> **The 3VN Arm 1**, the arm this project was first built on, is still
> here and still tested — its description, CAD, ESP32 firmware and
> mobile base — but it is no longer taught. Everything below that
> mentions it is reachable with `PROFILE=threevn_arm_v1`; see
> [`course/archive/README.md`](course/archive/README.md).

---

## Quick start

```bash
git clone https://github.com/narsi97/3vn-robotics.git
cd 3vn-robotics
make doctor      # checks Docker, RAM, disk, ports -- with exact fixes
make setup       # builds the image and the ROS workspace (first run: ~6 GB download)
make so101-fetch # the SO-101's upstream description, pinned and checksummed
make test        # the fast test suite (about a minute)
make play        # the SO-101 in Gazebo + RViz -> http://localhost:8106/vnc.html
make drive       # SECOND terminal: jog its joints from the keyboard
make stop        # when you are done: `make play` runs in the foreground
```

`make test` ends with a `Summary:` line; `0 errors, 0 failures` and about
twenty skipped (`cppcheck`) is green. Open the noVNC address in a browser
and give the first frame a few seconds.

Everything runs in a container. You need **Docker and nothing else** — no
ROS, no colcon, no Gazebo, no Python on your machine.

No Docker yet either? On the course site, at
[3vnsystems.com/robotics](https://3vnsystems.com/robotics/), every
lesson has the SO-101 simulated beside it: its real meshes and joint
limits, a world that grows stage by stage, and the lesson's tasks
checked as you go. Nothing to install. It is kinematic only; Gazebo is
still where the physics is. How it is built:
[`docs/course-site.md`](docs/course-site.md#the-lab).

No hardware? **Fourteen of the fifteen phases need none.** See
[`docs/learning-path.md`](docs/learning-path.md) for the route through
them and what the simulation will not teach you. If the browser view
lags, [`docs/viewing.md`](docs/viewing.md) has two faster ways to watch.

> Docker Desktop needs **≥ 6 GB RAM** (Settings → Resources). Below that
> Gazebo gets OOM-killed in a way that looks like a Gazebo bug.
> `make doctor` checks it.

Run `make` on its own for the full command list.

---

## The architecture, in one idea

The application does not know whether it is driving a simulator or a
physical robot.

```
                 3VN ROBOT APPLICATION
                          │
                        ROS 2
                          │
                  ros2_control
                          │
         ┌────────────────┼────────────────┐
      mock               gz         feetech / esp32
   (no sim,           Gazebo       real servos: SO-101
   no hardware)      Harmonic      or archived 3VN arm
```

That split is a **launch argument**, not a code fork:

```bash
make mock     # no simulator, no hardware
make sim      # Gazebo Harmonic
make robot    # physical arm (SO-101 on Feetech servos)
```

All three run the same launch files, the same controllers and the same
public API:

| ROS primitive | Name |
|---|---|
| topic | `/joint_states` |
| service | `/controller_manager/switch_controller` |
| action | `/arm_controller/follow_joint_trajectory` |
| action | `/gripper_controller/gripper_cmd` |

This is enforced, not merely documented.
[`test_ros2_control_targets.py`](src/threevn_robot_description/test/test_ros2_control_targets.py)
asserts that a `mock` or `esp32` build contains no Gazebo reference at
all, and
[`test_package_dependencies.py`](src/threevn_bringup/test/test_package_dependencies.py)
asserts that `threevn_bringup` never declares a Gazebo dependency. If
either fails, the decoupling has been broken.

### And the robot is an argument too

`PROFILE` chooses the robot, independently of the target:

```bash
make so101-fetch                       # once: a pinned, Apache-2.0 description
make sim      PROFILE=so101_follower   # somebody else's arm, in Gazebo
make test-ros PROFILE=so101_follower   # the same integration suite, against it
```

The SO-101 has five joints where the 3VN arm has four, different joint
names and a revolute jaw. The controllers, the client, the scenarios and
the tests are the same files for both. See
[docs/so101.md](docs/so101.md).

---

## Repository layout

The repository is divided into components
([ADR-0007](docs/decisions/0007-components.md)). Each has its folders, a
README, tests that run on their own, and an interface: what the others
may use. [`components.yaml`](components.yaml) lists them;
`make boundary-check` fails on an import that crosses into another
component outside its interface and on a copied file that has drifted from
its original, and [`.github/CODEOWNERS`](.github/CODEOWNERS)
says who reviews each.

| Component | Where | What | Its tests alone |
|---|---|---|---|
| Robot description | [`src/threevn_robot_description/`](src/threevn_robot_description/README.md), `cad/` | The robot profiles (one YAML holds every physical number), the URDF/Xacro that reads them, the printed parts | `make description-test` |
| Arm | [`arm/`](arm/README.md) | The SO-101 from a Mac over USB: the bus, calibration, limits, keep-clear rules. The 3VN Arm 1's ESP32 firmware | `make arm-test` |
| ROS stack | [`src/`](src/README.md), `scripts/` | Bringup, control, the hardware interfaces, perception, simulation, the dashboard | `make test` |
| Vision | [`vision/`](vision/README.md) | Cameras on the host: calibration, the wrist camera, a fixed camera's place | `make vision-test` |
| Skills | [`skills/chess/`](skills/chess/README.md), [`skills/policy/`](skills/policy/README.md) | What the arm does: chess, and open robot models with LeRobot | `make chess-skill-test`, `make policy-test` |
| Lab | [`lab/`](lab/README.md) | The browser lab: the arm in a page, and over Web Serial | `make lab-test` |
| Course and site | [`course/`](course/README.md), `docs/` | The lessons, the docs, and the builder that renders the site | `make course-check` |
| Services | [`vps/`](vps/README.md) | The fleet view and the learner service, in Go | `make services-test` |
| Build and release | [`docker/`](docker/README.md), `.github/`, `deploy/`, `monitoring/` | The images, CI, the deploy fragments, monitoring | `make boundary-check` |

`datasets/` is split by who writes it: `calibration/` and `trials/` are
the arm's, except the chess skill's moves (`trials/chess-*`), and
`same_move/` is the ROS stack's. Why things are
the way they are: [`docs/decisions/`](docs/decisions/).

ROS packages for later phases are listed in [`docs/roadmap.md`](docs/roadmap.md)
and deliberately **not** scaffolded — an empty package is a liability, not
a head start.

### Why `threevn_` and not `3vn_`

[REP-144](https://ros.org/reps/rep-0144.html): a ROS package name must
start with an alphabetic character, because it becomes a C++ namespace, a
Python module and a CMake target. The same rule binds topic and namespace
tokens, so `3vn_arm_v1` would parse fine as a config string and then fail
inside DDS. The repository, images and brand keep the digit;
[ADR-0001](docs/decisions/0001-package-naming.md) has the detail.

---

## One YAML holds every physical number

No dimension, mass or joint limit is hardcoded in a xacro. It all lives in
[`config/threevn_arm_v1.yaml`](src/threevn_robot_description/config/threevn_arm_v1.yaml),
read directly by xacro via `xacro.load_yaml()`.

```bash
make urdf PROFILE=threevn_arm_v1_long_reach
```

`threevn_arm_v1_long_reach.yaml` exists to prove it: same xacro, different
numbers, no code change. See
[ADR-0005](docs/decisions/0005-yaml-single-source.md).

Every mass carries a `provenance:` field — `measured`, `datasheet` or
`estimated`. The archived 3VN arm's are all `estimated`, because it was
never built. The SO-101 profile already has some values `measured` on
the real arm. A test enforces the field, so what is guessed stays visible in
the data rather than hidden in a comment.

---

## Hardware

3VN Arm v1 uses **our own geometry** — primitive boxes and cylinders —
rather than an existing 3D-printable design.

**To be clear about what that is:** it is a *kinematic* model — correct
link lengths, masses, joint axes and collision volumes, enough for
physics, TF and planning. It is **not** printable CAD. There are no STLs,
no STEP files, and nothing yet describing a servo pocket, a horn spline
or a bearing seat. Designing the physical parts is tracked in
[`docs/roadmap.md`](docs/roadmap.md).

This was a licence decision before it was a technical one. The EEZYbotARM
family, the obvious starting point and the design originally specified for
this project, is **CC BY-NC 4.0** — NonCommercial — which is incompatible
with a paid course. It turned out to be the better engineering call too:
primitives are analytic in the physics engine, keep collision checking
real-time on a CPU-only container, and keep binary blobs out of Git.

If you own an EEZYbotARM, printing one for your own learning is
non-commercial use and entirely within its licence — measure it and write
a profile YAML. We link to it; we ship nothing from it.

Full audit: [`THIRD_PARTY.md`](THIRD_PARTY.md) ·
[ADR-0004](docs/decisions/0004-own-geometry.md) · BOM:
[`docs/bom-hardware.md`](docs/bom-hardware.md)

---

## Status

**All 15 phases complete** (in simulation) (Phase 5 in software; no arm has been built yet).

- The robot description expands for all three hardware targets.
- The arm spawns in Gazebo Harmonic, with all three controllers active
  and `/joint_states` at the configured 50 Hz.
- Six scenarios — home, move_joint, move_to_position, gripper,
  safety_limit, pick_and_place — pass against **both** Gazebo and `mock`.
- **About 1,070 fast checks in about a minute** (measured 2026-12-11, M1,
  Docker VM at 8 GB / 8 CPUs; 20 skipped), plus Gazebo integration tests
  that take about four minutes.

```bash
make sim &                        # Gazebo, headless
make scenario NAME=pick_and_place
make test-sim                     # the full Gazebo suite
```

- A live dashboard on the robot itself, with liveness/readiness split
  and the deployment version block.

```bash
make sim &                        # Gazebo, headless
make dash                         # -> http://localhost:8107/
make scenario NAME=pick_and_place
make test-sim                     # the full Gazebo suite
```

- Four test tiers, and an end-to-end acceptance run that emits a report
  naming the commit that produced it.
- Joint limits now enforced **below** the hardware seam, not just
  validated above it.

```bash
make test        # ~1 min, no simulator
make test-ros    # ~2 min, real ROS graph
make test-sim    # ~4 min, Gazebo physics
make acceptance  # the full sequence + report
```

- ESP32 firmware and the `Esp32SystemInterface` plugin, with the wire
  protocol compiled into **both** so they cannot drift.
- Joint limits now clamp in three places, the last of which survives the
  host crashing.

`make robot` loads the plugin and stops only because no device is
attached — the honest state until an arm exists. See
[`docs/firmware.md`](docs/firmware.md).

- A runtime image that ships to the robot with **no simulator in it** —
  4.96 GB dev → **1.67 GB** runtime — published multi-arch to GHCR and
  rollback-able by immutable `sha-` tag.

```bash
make runtime-verify   # asserts it is clean AND that it runs
```

- Five CI workflows: lint/test on two architectures, Gazebo integration,
  multi-arch image publishing, releases, and a **gated** hardware deploy.
- One source of version truth, enforced by a test.

- A fleet view on the shared VPS that robots **push** to — ~5 MB of RSS,
  behind an unlisted path, and the robot keeps working when it is gone.

- Observability: the robot pushes OpenTelemetry metrics into a
  self-hosted collector, VictoriaMetrics and Grafana — using **no new
  dependencies on the robot**.

```bash
cd monitoring && docker compose up -d
ssh -L 3000:127.0.0.1:3000 root@<host>     # Grafana, localhost only
```

- A four-wheel skid-steer mobile base, driving in Gazebo, kept
  deliberately separate from the arm so Phase 11 can compose them.

```bash
make base-sim GUI=1        # watch it drive
```

- The two composed into a mobile manipulator that drives and
  manipulates at the same time, on one controller manager, without
  either component description being modified.

```bash
make mm-sim GUI=1          # watch it
make mm-verify             # drive and manipulate concurrently
```

- A camera that finds a coloured target and reports where it is, with
  the range error measured against known truth rather than asserted.

```bash
make mm-sim WORLD=bench_with_target
make perception
```

- A dataset pipeline that labels frames from simulator ground truth,
  records what produced them, and measures what a careless train/test
  split would cost.

```bash
make dataset && make dataset-describe
```

- A fitted model that beats the closed-form geometry tenfold, for a
  reason measured before the model was written — and a test set the
  docs admit is optimistic.

```bash
make train
```

- A model registry whose promotion gates refuse a model that loses to
  the geometry or regresses against what is running, with one-command
  rollback and drift monitoring.

```bash
make registry-status && make serve
```

- A $2 gyroscope that fixes the heading error Phase 10 proved no
  calibration constant could: 17.6° down to 0.2° per turn.

```bash
make fused-odom && make heading
```

- **Printable CAD**, generated from the same YAML the simulation reads,
  for both candidate arm mechanisms. Every part prints without support;
  168 checks cover geometry, fit, printability and stack-up.

```bash
make cad          # STL + STEP + PRINTING.md + assembly.step
make cad-test
```

Generating it changed the robot: the pan servo is 42.9 mm tall and the
base was 30 mm, so the base could not hold the part it exists to hold.
The simulation never noticed, because a URDF box does not have to hold
anything. **Nothing has been printed yet** — see
[docs/cad.md](docs/cad.md).

**Still outstanding**: Nav2 needs a range sensor the BOM does not have
(an RPLIDAR is ~$100 against a $45–55 robot), and everything physical —
there is no printable CAD and no robot has been built. See
[docs/navigation.md](docs/navigation.md), [docs/roadmap.md](docs/roadmap.md)
and [docs/hardware.md](docs/hardware.md).

See [`docs/roadmap.md`](docs/roadmap.md) for the 15-phase plan and
[`docs/risks.md`](docs/risks.md) for what is known to be fragile.

## Licence

Apache-2.0. See [`LICENSE`](LICENSE) and [`THIRD_PARTY.md`](THIRD_PARTY.md).
