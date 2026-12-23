# ADR-0007: Components inside one public repository; the platform in a private one

**Status:** accepted · **Date:** 2026-12-22

## Context

3VN Robotics began as one course and is now three businesses that feed
each other: Learn (the courses and the lab), Robot apps (skills such as
the chess player) and Solutions (customers' tasks). Everything still
lives in this one public repository: the course and its site, the lab,
the ROS 2 stack, the host tools for the real arm, the chess player, two
small services in `vps/`, and the records in `datasets/`.

Three things now pull against keeping it as one undivided tree:

- **A contributor needs a part they can hold.** `scripts/` alone has 89
  files. The servo driver, the camera tools, the chess player, the site
  builder and the lab sit side by side, and 43 of them reach the others
  by putting `scripts/` on `sys.path`. Nothing says where one part stops
  and the next begins.
- **Accounts, remote robots and customers are coming** (ADR-0008). The
  service that books a customer's robot and bills for it should not grow
  in a public repository next to student code.
- **Three programs speak the servo protocol:** the ROS driver
  (`src/threevn_hardware`, C++), `scripts/so101_bus.py` (Python) and the
  lab's `serial.js` (JavaScript). Their limits come from one YAML file
  (ADR-0005), but each enforces them in its own way. Remote access needs
  one of them to be the only door (ADR-0008).

Two ways to split were on the table: a repository per part now, or
boundaries inside this repository first and repositories later.

## Decision

**Boundaries first, repositories later.** This repository is divided
into the components below. A component is a set of paths with an owner,
a README, tests that run on their own, and an interface: the files or
modules other components may use. The rest of it is its own business.

| Component | Holds | Others may use |
|---|---|---|
| Robot description | `src/threevn_robot_description`, `cad/` | the profile YAML, the URDF and its meshes |
| Arm (drivers and agent) | `so101_bus` and the servo tools, the fake arm, `firmware/`; later the robot agent (ADR-0008) | the bus API today, the agent's API once it exists |
| ROS stack | the other `src/threevn_*` packages | ROS topics, services and actions; the `ros2_control` seam (ADR-0003) |
| Vision | the camera host, wrist camera and camera-mount tools | its Python modules |
| Skills | one folder per skill: chess (mover, board finder, app), pick-and-place, the ACT policy | each skill's own entry point |
| Lab | `scripts/lab` and the scripts that build it | the page, and the lab data it is built from |
| Course and site | `course/`, `docs/`, the site builder, `recordings/` | the built site |
| Services | `vps/learner`, `vps/fleet` | their HTTP APIs |
| Build and release | `.github/`, `docker/`, `deploy/`, `monitoring/`, `Makefile` | the make targets |

`datasets/` is split by who writes it: the chess records in
`datasets/trials` belong to the chess skill, `datasets/calibration` to
the arm.

Each component gets:

1. **One folder**, where today's layout allows it. ROS packages stay in
   `src/`, where colcon and the images expect them; the host tools leave
   `scripts/` for folders named after their component. The move is one
   pull request of `git mv`, so history follows the files.
2. **A README:** what it is for, how to test it alone, and its interface.
3. **Tests that run alone**, from one make target per component.
4. **A CODEOWNERS line.** The arm, its limits and the keep-clear rules
   always need the maintainer's review: they are what keeps a real arm
   from hurting itself or someone near it.
5. **A CI job filtered to its paths**, so a change to the lab does not
   wait on the ROS build.
6. **A boundary check in CI:** an import from one component into another
   that is not in that component's interface fails the build.

**What stays out of this repository.** The platform that signs people
in, pairs robots, books sessions, relays them and bills for them starts
in a private repository (working name `3vn-robotics-platform`), because
it is the paid service and will hold customers' setups. The protocol
between a robot and the platform is written down here, in the arm
component, so anyone can check what a robot will accept. The two
services already in `vps/` move there when they grow. Each customer's
own settings, data and records live in a private repository of their
own.

**When a component gets its own repository.** When three things hold:
its interface has not changed for a month, someone outside uses it or
wants to, and its tests run alone in CI. It leaves with its history
(`git filter-repo`), is released with a version number, and this
repository pins that version. The arm (the drivers and the agent) is
expected to go first, then the lab.

### Why boundaries first

1. **Most of the gain is in the boundary, not the repository.** A
   contributor needs a small part, its tests and a clear owner. A folder
   with a README, a CODEOWNERS line and its own CI job gives all three.
2. **Changes still cross parts.** The company site and the chess player
   met only in the `Makefile`, yet the site counts the chess records when
   it builds. In one repository that is one pull request; across two it
   is two, in order, with a version between them.
3. **It can be undone.** Folders move back in one pull request. A
   repository split, once published, cannot be taken back.
4. **The private part is the one that has to be apart now.** That is a
   question of who may see it, not of boundaries, so it gets its own
   repository from the start.

### What it costs

- **Every open branch has to take the move.** The move is one pull
  request, merged at a quiet moment, and open branches merge `main`
  straight after it. Git follows renamed files, but a branch that edited
  a moved file may need a hand. The chess mover's working branch is the
  one most likely to.
- **Paths change.** Make targets keep their names, but the paths quoted
  in the docs, lessons and plans move with the files. `make
  course-check` catches broken links; quoted paths need a search.
- **The boundary check has to stay honest.** An interface that grows
  every time a change needs to cross it is no boundary.
- **Two repositories to keep in step** once the platform starts: the
  protocol is written here, the service lives there.
