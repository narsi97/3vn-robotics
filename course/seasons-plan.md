# The course in seasons: plan

A working note (2026-12-07, updated 2026-12-12), not a lesson.
It lives in `course/` beside `interactive-plan.md`; the site builder
reads only `*.yaml` from here.

## 1. The idea: one robot that grows, one part at a time

Season 1 builds an SO-101 and teaches it to work at a table. Season 2
turns that same arm into an **XLeRobot**, one part at a time: wheels, a
head, a second arm. Nothing is replaced; every part is added on top of
what the student already has.

| Season | Robot | Computer | Where it works | Capstone prompt |
|---|---|---|---|---|
| 1 | SO-101 | The student's laptop | A table, the arm placed anywhere on it | "Put the nuts in the bowl and the tools on the left" |
| 2 | XLeRobot, grown from the Season 1 arm | The student's laptop, riding on the robot | A room with several tables | "Clear the kitchen table into the bin" |
| 3 | To decide (section 5) | | | |

Why this works:

- **One servo, one bus, one codebase.** XLeRobot is built from the
  same servo as the SO-101 (the Feetech STS3215): 12 in the two arms, 3
  turning the omni wheels, 2 in the head. The servo code a student
  writes in Season 1 drives every joint and wheel in Season 2.
- **The laptop is enough.** XLeRobot's own basic configuration is
  "use your laptop": it rides on the robot's cart, wired to the motor
  boards over USB, everything powered from one power station. No
  onboard computer, no Wi-Fi link to the robot, no new operating system
  to learn. A Jetson on board is a bonus lesson (section 4), not a
  requirement.
- **Composed, not merged.** The repo already did this once with the 3VN
  arm and a skid-steer base (`docs/mobile-manipulator.md`): each part
  has its own description, still builds and runs alone, and a test
  asserts it. Every part added in Season 2 follows the same rule.

What carries across every season, unchanged: the hardware seam, the
profile as the one source of truth, the test layers and budget, CI
parity, gated deploys, measured-not-assumed provenance, and the lab's
rule that every widget says what is real.

### Safety stays on the robot

A rule for every season and every way of reaching a robot (the laptop,
the browser lab, a remote session, a fleet service): **anything off
the robot sends authorized, high-level tasks; the robot's own local
controller does real-time motor control and enforces safety.** Speed
caps, joint and workspace limits, the range map, stopping on a stale
command or a lost link, and the emergency stop all live on the robot
side and cannot be turned off from a page or a cloud service. The
Season 1 tools already work this way (`so101_bus.py`'s 0.5 rad/s cap,
refusing targets outside the stored limits, the lab panel holding on
Esc, blur or lag); later seasons keep it, and a fleet makes it
mandatory.

## 2. Season 1: a fixed arm sorting things on a table

The whole idea of Season 1 is to stay as simple as possible: one arm,
one laptop, one table. The six stages that exist today become **Season
1, stages 1–6**, unchanged. Two new stages make the arm useful and
finish the season.

### Two levels

Season 1 is finished at one of two levels, each with its own
certificate:

| Level | Stages | Needs | Name |
|---|---|---|---|
| A | 1–4 | A laptop. Everything runs in simulation and the browser lab | Robotics software engineering: simulation |
| B | 5–8 | Level A plus a real SO-101 (about US$130–140) and any camera | Robotics software engineering: real robot |

Level B is taught on **an arm the student owns**. Stage 5's hardware
work is hands-on and can't be done from a booking: posing the limp
arm to find its zeros, checking and widening the servos' EEPROM
limits, fitting the table clamp, and recording demonstrations by
moving the follower by hand. A shared, remotely booked arm (section 8)
is an add-on, not the main path: good for running and evaluating
policies, practical assessments and final demos, not for calibration
or teaching by hand.

Each level ends in a portfolio built from the student's own repo:
source, test results, simulation recordings and CI runs for Level A;
for Level B also calibration records, measured trials
(`datasets/trials/`) and recordings of the real arm.

### Cameras: whatever the student has

The course works with any camera the student already owns: the
laptop's built-in camera, a phone, or a USB webcam. The code never
assumes a model. Every camera is calibrated and located (where it is
and which way it points) before it is used, and its numbers carry
`provenance`, so the choice changes the numbers, not the code.

The course **encourages the laptop's camera or a phone**: one is free
and already there, the other is usually the better camera and can be
propped above the table. A USB webcam is an option, not a requirement.
Only stage 8's wrist camera has to be a specific part, because it must
fit the mount on the arm. Details in
`season-1-stages-7-8-plan.md`, section 2.

### Stage 7: the sorting table

The task is sorting ordinary things on a table: vegetables, small tools,
nuts, into bowls or trays. Today's stage-6 `sort` scene (red and blue
blocks, two trays, a prompt) is the first version of it; this stage
replaces blocks with real objects.

- **Real objects, not blocks.** Different shapes, sizes and grips: a
  nut, a carrot, a screwdriver, a bowl that must not be knocked over.
  What the gripper can hold, and how the grasp changes per object.
- **Knowing what is on the table.** An object detector on the laptop,
  its classes chosen by the course, its dataset recorded and split by
  episode, measured against the scripted colour baseline the stage-6
  scene uses today. What the laptop can run at what rate is measured,
  not assumed.
- **The table's numbers.** Items sorted, wrong bowl, dropped, time per
  item, shown as metrics through the same OTLP pipeline as stage 5.

### Stage 8: eyes on the arm, any table, one prompt

- **Scene camera or wrist camera: evaluate, don't assume.** Mount a
  wrist camera, calibrate it eye-in-hand (hand-eye calibration), then compare
  both on the same task set: occlusion, resolution at the grasp, cost of
  recalibration, success rate. The lesson's answer is a measured table,
  and "both" is an allowed answer.
- **Placed anywhere.** The scene camera assumes a known mount
  (decision 0006). Here the arm finds its own pose relative to the table
  on startup: a printed marker on the table, surveyed with the wrist
  camera. Moving the arm to another table is a re-survey, not a
  re-calibration session.
- **One prompt.** The stage-6 scripted parser becomes a real path from
  words to actions. The default is what any laptop runs: the scripted
  parser (a baseline that cannot hallucinate) plus the detector. A small
  vision-language-action policy is the stretch, run on the student's
  laptop if it can hold the rate, judged against the baseline with the
  stage-6 promotion gates. Open prompts get a safety envelope: what the
  arm refuses, and how it says so.
- **Capstone.** Put the arm at an unmeasured spot on a new table, lay out
  a mix of objects and bowls, type a prompt, and report the measured
  success rate.

### Bonus: the conveyor belt demo

The same arm, the same detector and the same prompt, beside a conveyor
belt. What changes is that the objects move, so the grasp has to be
timed: track, predict, intercept. Shown in the browser lab and the
simulator, with a real belt as an optional build. It is a demo that the
Season 1 design carries to a factory-style setting, not a requirement:
no student has to build a belt to finish the season.

## 3. Season 2: growing the arm into an XLeRobot

[XLeRobot](https://github.com/Vector-Wangel/XLeRobot) is an open,
low-cost household robot: two SO-101 arms, a two-servo head with a
camera, and a three-omni-wheel base, built on an IKEA cart and powered
by a USB-C power station. Its builders put a complete build at about
US$660 (excluding printing, tools, shipping and taxes). A Season 1
student already has one arm.

### Every stage runs the same cycle

Each stage adds one part, and every stage goes through the same four
steps, in this order:

1. **Hardware added.** Build and wire the part: what to buy, print and
   assemble, and how it goes on the bus.
2. **Simulation updated.** The part joins the robot's description and
   the simulator; the browser lab draws it. The existing tests still
   pass, and the new part gets its own.
3. **Capability unlocked.** What the robot can now do that it couldn't
   before, built and tested in simulation first.
4. **Tested on the real robot.** The same task on the real hardware,
   with measured numbers, and a written comparison with what the
   simulator predicted.

The cycle is part of the course's data, not just a habit: each Season 2
stage file lists the part it adds, and `course-check` fails a stage
missing any of the four steps (section 6).

### The stages

| Stage | Hardware added | Capability unlocked | Tested on the real robot by |
|---|---|---|---|
| 1. The cart and the wheels | The cart, three wheel servos and omni wheels, the power station; the Season 1 arm mounted on the cart | Driving: body velocity to three wheel speeds and back, odometry, carrying the arm from table to table | Odometry measured against a taped-out course on the floor |
| 2. A head that looks | The two-servo neck and the head camera | Looking where the task needs: find a table, find the objects on it, find the way across the room with markers | Finding and driving to a named table from across the room |
| 3. Arriving and working | Nothing new: the parts so far, used together | Driving to a table, stopping where the arm can reach, re-surveying (Season 1's "placed anywhere"), then sorting | Season 1's sorting task, at a table the robot drove to |
| 4. A second arm | The second SO-101 and its wrist camera | Two arms from one profile, namespaced; not hitting yourself; who yields | Two arms moving in a shared workspace with no contact |
| 5. Two hands, one task | Nothing new | Two-handed teleoperation (Season 1's leader arm, doubled), bimanual datasets, a bimanual policy against a scripted baseline | Hold-and-place tasks that need both hands |
| 6. From a prompt to a plan | Nothing new | A planner that turns one sentence into a sequence of the skills above (go to, look, pick, hand over, place), each skill's success measured on its own | The capstone |

**Capstone.** From across the room, "clear the kitchen table into the
bin", with a failure report: which skill failed, how often, and why.

Stages that only use parts already built (3, 5 and 6) still go through
the cycle: their hardware step says "nothing new", and their simulation
step is the new scene or task.

## 4. Bonus lessons

Optional, at the end of the season they belong to:

- **Season 1: the conveyor belt demo** (section 2).
- **Season 2: cutting the cord.** Put a Jetson Orin Nano Super on the
  robot so it runs without the laptop: power from the robot's supply,
  Season 2's models moved to the board (which still hold their rate,
  what has to be made smaller), and the laptop becoming the place you
  watch from over Wi-Fi. Deploy, rollback and health checks over a link
  that drops.
- **Season 2: running unattended.** The capstone runs one task with
  someone watching. Here the robot works through a list of tasks for an
  hour with nobody at the keyboard: detecting its own failures,
  retrying or giving up safely, and leaving a report of what happened.
  Best done after "cutting the cord".
- **Season 2: learned skills.** Replace the scripted skills behind the
  planner (go to, look, pick, place) with learned ones, one at a time,
  each promoted only when it beats the scripted version on the same
  measured task set (stage 6's promotion gates).
- **Season 2: MOSS outdoors.** [MOSS](https://github.com/metrox-eth/moss)
  is a tracked outdoor litter-picking rover with an SO-101-derived arm
  and a 2D lidar. Different motors (DC behind an ESP32), a different
  stack (dimOS), about US$1,390 with a Jetson and depth camera, a
  noncommercial hardware licence, and still a prototype in its
  authors' words. For students who want lidar and the outdoors, as an
  elective.

## 5. Season 3: many robots (a direction, not yet stages)

**Direction, as of 2026-12-12: a fleet.** The stages are still decided
after Season 2 runs on real hardware, because what breaks there says
what Season 3 should teach. What is settled about the direction:

- **Robots first, not cloud services.** Identity, provisioning,
  scheduling, observability and staged rollout are taught as what a
  fleet of real robots needs, not as a cloud or SRE course with robots
  as props. Season 1 stage 4 already teaches CI, gated releases and
  monitoring for one robot; Season 3 does not re-teach them.
- **Multi-robot simulation comes first.** It is what every other
  lesson runs on: many simulated robots, mixed with the real ones the
  student has, with faults injected (a dropped link, a stalled joint, a
  bad release).
- **A small real fleet.** The student's own Season 1 arm and Season 2
  XLeRobot, plus simulated robots; more real arms are optional.
- **One interface for different robots, built from two.** A
  capability interface that isn't tied to the SO-101 or XLeRobot is
  designed once both exist and run, by generalizing what they share,
  not ahead of time. Robot profiles are the starting point.
- **Final project, as a direction:** register robots, assign tasks,
  watch their health, coordinate them, and recover from failures
  across the fleet, with the robot-side safety rule (section 1)
  unchanged.

Other candidates considered:

Season 2 already ends with a robot that does a task by itself from one
prompt, so making it "more autonomous" is not a season: running without
the laptop, running unattended and learned skills are Season 2 bonuses
(section 4). Season 3 has to teach something Season 2 cannot do.
Candidates, to decide once Season 2 has run on real hardware, because
what breaks there says what Season 3 should teach:

- **Many robots, not one** (chosen as the direction above). Several robots sharing a
  space and a task list, one place to watch and update them all, a bad
  release stopped before it reaches every robot. It builds on the
  course's own strengths: deployment, monitoring, gated releases.
- **A body that is really new.** Legs or a true humanoid form. A big
  step up in difficulty and cost, and no open, low-cost option at
  SO-101 prices is known yet.
- **BamBot B0** (an open, low-cost humanoid from bambot.org: 15 STS3215
  servos and omni wheels) was considered and set aside: two arms, a
  head and omni wheels is what XLeRobot already has.

## 6. How the repo and site change

- **Folders.** `course/season-1/` holds today's six stage files plus 7,
  8 and the bonus; `season-2/` follows. Each season gets a
  `season.yaml` with its robot block (today's `robot:` in
  `course.yaml` moves there). `course.yaml` keeps the course itself and
  lists the seasons.
- **The cycle in the data.** A Season 2 stage file names the hardware
  it `adds:` and has at least one lesson for each of `hardware`,
  `simulation`, `capability` and `real`. `course-check` enforces it.
  A stage can mark its hardware step "nothing new".
- **URLs.** `site/robotics-software-engineering/season-1/<stage>/…`.
  Today's lesson URLs redirect, so links people already have keep
  working.
- **Profiles compose.** `so101_follower` → `xlerobot_base` (arm +
  wheels) → `+ head` → `+ second arm` = `xlerobot`. Each step is its
  own profile, so the browser lab and the simulator show the robot as
  it is at that stage, and each component still expands alone.
- **The browser lab.** Kinematic only, as now. Season 1 adds real
  objects and bowls (and a belt for the bonus demo); Season 2 adds a
  room with tables and draws the robot part by part as stages add them.
- **Deploy target.** The laptop runs the robot directly in both seasons.
  The Jetson bonus is where the gated release (stage 4) and the
  pull-based rollback (stage 5) target a board on the robot. The VPS
  deployment stays for the dashboard and metrics.
- **What not to repeat.** Season 2 doesn't re-teach Docker, Git or CI.
  It reuses that practice on new problems: more servos on more buses,
  bigger datasets, a robot that moves.

## 7. Open questions

1. **Which XLeRobot base.** The documented build uses three omni
   wheels; its builders have since released a two-wheel version and a
   four-wheel mecanum version. The plan assumes the omni version, which
   has the full bill of materials.
2. **Season 2's price for a Season 1 student.** XLeRobot's builders
   give about US$660 for a complete build; a Season 1 student already
   has one arm. The exact upgrade cost needs pricing from the bill of
   materials (its line items don't add up exactly to the headline).
3. **Navigation without a range sensor.** XLeRobot has cameras and no
   lidar. Stage 2 plans camera-only navigation with markers on the
   tables; a cheap 2D lidar is the measured alternative if markers are
   not enough.
4. **LeRobot or ROS 2.** XLeRobot's own software builds on LeRobot; this
   course runs ROS 2. As with the SO-101, the course writes its own
   descriptions and hardware interface, and can compare with
   XLeRobot's on the same recorded run.
5. **What a laptop can run.** Both seasons assume an ordinary student
   laptop with no GPU. Detector, prompt path and policies are chosen to
   fit, and their rates are measured on a modest laptop before the
   lessons promise them. Training stays on a rented GPU, as stage 6
   says today.
6. **Jazzy on a Jetson (bonus only).** The course's images are ROS 2
   Jazzy (Ubuntu 24.04) and already build for arm64 in CI. JetPack 6 is
   Ubuntu 22.04, so Jazzy runs in containers on the Jetson; models need
   a CUDA base image matched to the Jetson's JetPack. A short spike on
   the real board settles it before the bonus depends on it.
7. **Season 3** (section 5): a fleet, as a direction; its stages wait
   until Season 2 has run on hardware.
8. **Order of build.** Stage 7's real objects and stage 8's wrist camera
   need no new robot and can start now; the season folders and URL
   redirects are a separate, mechanical change best done first, alone.

## 8. Platform and business: notes

Notes from reviewing a fuller roadmap on 2026-12-12; none of this is
built, and the order matters more than the list.

**Three areas, in this order:**

1. **The course (Academy).** What exists: the site, its lessons, the
   browser lab. Next: progress, assessments and certificates for the
   two Season 1 levels. Sold with a kit.
2. **A remote robot lab.** Shared, booked physical robots streamed to
   the browser, added when an institution pays for it. It needs an
   arm that resets its own scene, a fixed camera, recovery with nobody
   in the room, and the safety rule in section 1. Simulation handles
   most exercises; booked time is for assessments and final projects.
3. **Engineering tools.** Development environments, CI and deployment
   come from existing services (GitHub Actions, Codespaces or similar),
   taught on, not rebuilt. Model and fleet tooling grows out of
   Season 1 stage 6 and Season 3, not as a separate product.

**Business model, to test:**

- Free: introductory lessons and the browser lab in simulation.
- Individuals: per-season purchase or subscription; a kit (or a parts
  list) for Level B.
- Institutions: licences with cohorts, an instructor dashboard,
  assessments and usage reports; booked remote robots and workshops
  fit here first.
- Later: own hardware kits and dedicated institutional labs.

**Before charging:** every model, dataset and hardware design used
must allow commercial use. Check each against `THIRD_PARTY.md`, as
was done when ruling out pi0.5 and GR00T, and add XLeRobot's terms
before Season 2 is sold.
