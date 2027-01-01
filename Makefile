# 3VN Robotics -- one entry point for every workflow.
#
# Every target runs inside the dev container. Nothing here requires ROS,
# colcon, Gazebo or Python on the host. Only Docker.
#
# Written for GNU Make 3.81 (macOS stock): no .ONESHELL, no $(file ...).

SHELL   := /bin/bash
COMPOSE := docker compose -f docker/compose.yml
SVC     := ros
# The container has git but no repository: .git is deliberately not
# mounted. Dataset provenance needs the commit anyway, so the host
# resolves it and passes it in. A manifest with no commit cannot be
# tied to the code that produced it, and the validator says so.
GIT_COMMIT := $(shell git rev-parse HEAD 2>/dev/null)
GIT_DIRTY  := $(shell test -n "$$(git status --porcelain 2>/dev/null)" && echo 1 || echo 0)
GITENV     := THREEVN_GIT_COMMIT=$(GIT_COMMIT) THREEVN_GIT_DIRTY=$(GIT_DIRTY)

RUN     := $(COMPOSE) exec -T $(SVC) bash -lc
RUN_TTY := $(COMPOSE) exec    $(SVC) bash -lc
SHARE   := /ws/install/threevn_robot_description/share/threevn_robot_description
# The robot. The course is taught on the SO-101 (run `make so101-fetch`
# once: its description is upstream's, fetched rather than committed).
# The 3VN Arm 1 is still here and still tested, one argument away:
# PROFILE=threevn_arm_v1, or PROFILE=threevn_mm_v1 for it on its base.
PROFILE ?= so101_follower
BASE_PROFILE ?= threevn_base_v1
MM_PROFILE ?= threevn_mm_v1
# The world to spawn into. bench_with_target carries the green cube
# the perception phase looks for.
WORLD ?= empty_bench
TARGET  ?= mock
GUI     ?= 0
NOVNC   := http://localhost:8106/vnc.html
DASH    := http://localhost:8107/
# Raw VNC for a native viewer, and the Foxglove WebSocket. Both are
# bound to 127.0.0.1 by compose; neither is reachable off this machine.
VNCURL  := vnc://127.0.0.1:5906
VNCPASS ?= threevn
FOXURL  := ws://127.0.0.1:8765
# RVIZ=0 drops RViz from `make play`. Use it when you are watching
# through Foxglove and nothing is looking at the container's display.
# It plausibly frees CPU for the physics, but the real-time factor on
# this box is too noisy to prove that -- see docs/viewing.md.
RVIZ    ?= 1

.DEFAULT_GOAL := help
.PHONY: help doctor setup up down shell build test test-sim lint urdf \
        view mock sim robot stop scenario dash acceptance acceptance-report clean nuke test-ros \
        cad cad-test cad-masses play drive vnc foxglove workspace grasp \
        so101 so101-fetch site site-serve course-check fake-bus watch camera \
        leader leader-lag servo-ids serial-relay find-zero \
        camera-board camera-list camera-capture camera-calibrate camera-send camera-bridge \
        camera-mount camera-host-test camera-host \
        terms-check lab-fetch fake-arm same-move same-move-compare robot-first-run

help:
	@echo ""
	@echo "  3VN Robotics"
	@echo ""
	@echo "  make doctor    Check this machine can run the stack"
	@echo "  make setup     Build the image and the workspace (run this first)"
	@echo "  make up/down   Start / stop the dev container"
	@echo "  make shell     Interactive shell inside it, ROS already sourced"
	@echo ""
	@echo "  make build     colcon build --symlink-install"
	@echo "  make test      Fast tests, no simulator           (budget: <60s)"
	@echo "  make test-ros  ROS integration tests, mock target  (~60s)"
	@echo "  make test-sim  Gazebo integration tests           (slow)"
	@echo "  make lint      ament linters + check_urdf on every profile"
	@echo ""
	@echo "  Each component's tests on their own (components.yaml; the ROS stack's is make test):"
	@echo "  make description-test  Robot description: its package, every profile, the CAD"
	@echo "  make arm-test          Arm: the host tools, on a simulated bus (on the host)"
	@echo "  make vision-test       Vision: cameras, the wrist camera, the mount (on the host)"
	@echo "  make chess-skill-test  Chess: the mover, the side camera, the app (on the host, ~11 min)"
	@echo "  make policy-test       Policy: open robot models, LeRobot in .venv-policy (on the host)"
	@echo "  make lab-test          Lab: the build-up page, the lessons' tasks, the fetches"
	@echo "  make course-check      Course and site: the lessons, and the site builder's suites"
	@echo "  make services-test     Services: the Go services"
	@echo "  make boundary-check    No import crosses into a component outside its interface"
	@echo ""
	@echo "  make urdf      Expand the xacro and print the URDF"
	@echo "  make workspace Where the gripper can reach (PITCH=90 for side-on)"
	@echo "  make grasp     Grasp the cube and prove it (needs WORLD=so101_bench)"
	@echo "  make camera    Pixels to metres, error measured (needs WORLD=so101_bench)"
	@echo "  make camera-calibrate  A real webcam's lens, measured (host; see docs/perception.md)"
	@echo "  make camera-mount      Where the real camera is, with the arm as the ruler"
	@echo "  make so101-fetch  Fetch the SO-101's upstream description (once)"
	@echo "  make site      Render the docs into a static course site, lab included"
	@echo "  make lab-fetch Fetch three.js for the lab, pinned (make site does it)"
	@echo "  make course-check  Validate course/*.yaml without rendering"
	@echo "  make terms-check   Every glossary term has a keep-or-translate decision"
	@echo "  make view      RViz + joint sliders            -> $(NOVNC)"
	@echo "  make play      WHOLE ROBOT + RViz, watchable   -> $(NOVNC)"
	@echo "  make watch     RViz on whatever robot is RUNNING (mock, sim or hardware)"
	@echo "  make drive     Teleop: drive it from the keyboard (2nd terminal)"
	@echo "  make vnc       Open the desktop in a NATIVE viewer (faster than the browser)"
	@echo "  make foxglove  How to attach Foxglove   -> $(FOXURL)"
	@echo "  make mock      Run the stack: no simulator, no hardware"
	@echo "  make sim       Run the stack in Gazebo (GUI=1 for pixels)"
	@echo "  make robot     Run against real hardware (the SO-101's servo bus)"
	@echo "  make fake-bus  A simulated SO-101 servo bus (then: make robot BUS=fake)"
	@echo "  make leader    Read a leader arm and drive the follower (LEADER=host:port)"
	@echo "  make servo-ids Number a new arm's servos 1-6, one at a time (on the host, over USB)"
	@echo "  make find-zero Measure the arm's joint zeros by hand, read-only (on the host)"
	@echo "  make serial-relay  Serve the arm's USB port as TCP for make robot (on a Mac host)"
	@echo "  make fake-arm  The real SO-101's bus, simulated on the Mac: rehearse the relay path"
	@echo "  make robot-first-run  The first real make robot, step by step (prints the checklist)"
	@echo "  make same-move BACKEND=mock|gz|real  One scripted move, commanded vs measured, recorded"
	@echo "  make same-move-compare A=... B=...  Two recordings of it, side by side"
	@echo "  make policy    An open robot model on the real arm: record, train, watch, run (on a Mac host)"
	@echo "  make leader-lag  How far behind the leader the follower runs"
	@echo ""
	@echo "  make dash      Live dashboard             -> $(DASH)"
	@echo "  make scenario  Run a scenario (NAME=home, or NAME=all)"
	@echo "  make acceptance  Full end-to-end run + report (make dash too, to name the build in it)"
	@echo "  make acceptance-report  Copy that report out of the container to ./acceptance.md"
	@echo "  make stop      Stop any running robot/sim stack"
	@echo ""
	@echo "  make runtime         Build the robot image (no simulator)"
	@echo "  make runtime-verify  Prove it is clean and that it runs"
	@echo ""
	@echo "  make clean     Remove build/install/log"
	@echo "  make nuke      clean + drop the image and volumes"
	@echo ""
	@echo "  Vars: PROFILE=$(PROFILE)  TARGET=$(TARGET)  GUI=$(GUI)"
	@echo "  Robots: PROFILE=so101_follower (default; make so101-fetch first)"
	@echo "          PROFILE=threevn_arm_v1 | threevn_mm_v1   the 3VN Arm 1, kept but not taught"
	@echo ""

doctor:
	@bash docker/doctor.sh

setup: doctor
	TVN_UID=$$(id -u) $(COMPOSE) build
	TVN_UID=$$(id -u) $(COMPOSE) up -d
	@$(MAKE) --no-print-directory build
	@echo ""
	@echo "  Ready. Try:  make test   then   make view   then open $(NOVNC)"
	@echo ""

# Silent on stdout: targets like `make urdf` are piped and redirected, and
# an echoed command line there is a line of not-XML. Compose reports its
# own progress on stderr.
up:
	@TVN_UID=$$(id -u) $(COMPOSE) up -d

down:
	$(COMPOSE) down

shell: up
	$(RUN_TTY) "exec bash"

# --symlink-install never removes a link whose source has gone. Delete a
# profile, a world or a launch file and its link stays behind in
# install/, dangling: the test suite discovers profiles from that
# directory and dies on the dead one with a FileNotFoundError naming a
# file you deliberately deleted. Found by running the course's own
# "design your own arm" project. Pruning after every build removes the
# whole class of problem.
PRUNE := find /ws/install -xtype l -printf '  removed stale link %p\n' -delete

build: up
	$(RUN) "colcon build --symlink-install --event-handlers console_direct+ && $(PRUNE)"

# -m 'not slow' excludes the Gazebo tests. The 60s budget is a design
# constraint, not an aspiration: it is what makes people actually run it.
# The rm is not housekeeping. `colcon test-result` reports every XML
# under build/, including results from runs that are no longer relevant,
# so a fixed failure kept being reported and the test count drifted
# upward. Clearing first makes the summary describe THIS run.
test: build
	$(RUN) "rm -rf /ws/build/*/test_results /ws/build/*/pytest.xml /ws/build/*/Testing ; colcon test --event-handlers console_direct+ --pytest-args -m 'not slow' && colcon test-result --verbose"

# ROS integration tier: a real ROS graph and real controllers, no
# physics. Sits between the fast suite (no ROS at all) and the Gazebo
# suite (two minutes), and covers every interface contract in about a
# minute.
#
# PROFILE chooses the robot, as it does for `make mock`: the same suite
# runs against the 3VN arm and, with PROFILE=so101_follower, against an
# arm with different joints, a different gripper and nothing of ours in
# its description. -rs prints the reason for every skip, because a test
# that does not apply to a robot should say so rather than vanish.
#
# TARGET chooses what executes it. `mock` by default. With the robot's
# hardware target -- TARGET=feetech for the SO-101 -- the suite starts a
# simulated servo bus and runs the real hardware interface against it,
# over the same TCP transport a Mac uses to reach the physical one.
test-ros: build stop
	$(RUN) "cd /ws/src/threevn_bringup && THREEVN_PROFILE=$(PROFILE) THREEVN_TARGET=$(TARGET) python3 -m pytest test -m ros -v -rs"

# Runs pytest DIRECTLY rather than through colcon: the slow marker is
# excluded at the CMake level (see threevn_sim/CMakeLists.txt), so colcon
# would skip exactly the tests this target exists to run.
test-sim: build stop
	$(RUN) "cd /ws/src/threevn_sim && THREEVN_PROFILE=$(PROFILE) python3 -m pytest test -m slow -v -rs"

# `colcon test-result` reports every XML under build/, not just the tests
# this invocation ran -- so a failure from an earlier `make test` was
# still being reported here long after the code was fixed, and a green
# lint run looked red. Clear the results first so the report describes
# THIS run.
lint: build
	$(RUN) "rm -rf /ws/build/*/test_results /ws/build/*/pytest.xml /ws/build/*/Testing ; colcon test --ctest-args -R 'lint|copyright|flake8|xmllint' ; colcon test-result --verbose"
	$(RUN) "bash /ws/scripts/check_description.sh"

# ROBOT selects which description to expand: arm (default) or base.
# Before Phase 10 this target hardcoded the arm, so `ROBOT=base` was
# accepted and silently printed the arm -- the same class of quiet
# wrong-robot bug the description tests now guard against.
ROBOT   ?= arm
ifeq ($(ROBOT),base)
URDF_PROFILE := $(BASE_PROFILE)
else ifeq ($(ROBOT),arm)
URDF_PROFILE := $(PROFILE)
else ifeq ($(ROBOT),mm)
URDF_PROFILE := $(MM_PROFILE)
else
$(error ROBOT must be 'arm', 'base' or 'mm', not '$(ROBOT)')
endif

# Prints the expanded description and NOTHING else on stdout, so that
# `make urdf > robot.urdf` is valid XML and `make urdf | grep -c ...`
# counts only the robot. It used to depend on `build`, whose colcon log
# and make's own echoed command lines landed on stdout ahead of the XML.
# The build still runs first; its log goes to stderr, where you see it.
#
# `describe` rather than xacro directly: it is what the launch files
# call, so this prints the description that actually runs. For our own
# robots that is xacro's output byte for byte; for somebody else's
# (PROFILE=so101_follower) it is their URDF plus our overlay.
urdf: up
	@$(RUN) "(colcon build --symlink-install --event-handlers console_direct+ && $(PRUNE)) 1>&2"
	@$(RUN) "ros2 run threevn_robot_description describe $(URDF_PROFILE) --target $(TARGET)"

# The course site. Rendered in a throwaway python image rather than the
# dev container, which has no markdown and does not need one. The
# curriculum is validated first, and a lesson pointing at a Make target
# or a doc that does not exist fails the build.
# The lab draws the SO-101 from its upstream meshes with three.js, both
# fetched rather than committed, so the site depends on a file each fetch
# leaves behind. A fetch runs when its file is missing, or when its script
# is newer than the file: a pin is bumped by editing the script, so a bump
# is fetched on the next `make site` without anyone remembering to.
# fetch_so101.sh writes the URDF last, after every mesh. fetch_lab.sh may
# find nothing to download, so the file is touched to record the check.
# See lab/build_lab.py.
LAB_INPUTS := vendor/so101/so101.urdf vendor/three/three.module.min.js

vendor/so101/so101.urdf: scripts/fetch_so101.sh
	@./scripts/fetch_so101.sh

vendor/three/three.module.min.js: lab/fetch_lab.sh
	@./lab/fetch_lab.sh && touch $@

lab-fetch:
	@./lab/fetch_lab.sh

site: $(LAB_INPUTS)
	@docker run --rm -v "$(PWD)":/src -w /src \
	  -e THREEVN_GIT_COMMIT=$(GIT_COMMIT) python:3.12-alpine sh -lc \
	  "pip install --quiet --no-cache-dir --root-user-action=ignore --disable-pip-version-check markdown==3.7 pyyaml==6.0.2 && \
	   python3 course/builder/build_site.py --root /src --out /src/site --clean"

course-check:
	@docker run --rm -v "$(PWD)":/src:ro -w /src python:3.12-alpine sh -lc \
	  "pip install --quiet --no-cache-dir --root-user-action=ignore --disable-pip-version-check pyyaml==6.0.2 && \
	   python3 course/builder/build_site.py --root /src --check && \
	   PYTHONDONTWRITEBYTECODE=1 python3 course/builder/test_assembly.py && \
	   for t in course/builder/test_show*.py course/builder/test_topics.py course/builder/test_company.py course/builder/test_bonus.py; do PYTHONDONTWRITEBYTECODE=1 python3 \$$t || exit 1; done"

# Recordings are dubbed and subtitled into other languages, and
# course/recordings/terms.yaml says which words stay in English when they are.
# This checks that it decides every term in the course glossary, once:
# a lesson that adds a term fails here until somebody has decided how a
# dubbed recording should say it.
terms-check:
	@docker run --rm -v "$(PWD)":/src:ro -w /src python:3.12-alpine sh -lc \
	  "pip install --quiet --no-cache-dir --root-user-action=ignore --disable-pip-version-check pyyaml==6.0.2 && \
	   python3 course/recordings/check_terms.py"

# Each component's tests on their own (components.yaml,
# docs/decisions/0007-components.md). The others sit with their tools:
# arm-test, camera-host-test, chess-test, side-test, chess-app-test,
# policy-test, course-check, and `test` for the ROS stack.
.PHONY: vision-test chess-skill-test lab-test description-test services-test boundary-check

vision-test: camera-host-test

chess-skill-test: chess-test side-test chess-app-test

# test_fetch.py runs on the host, where the fetch scripts run: the
# container has no bash and no curl.
lab-test:
	@python3 -I lab/test_fetch.py
	@docker run --rm -v "$(PWD)":/src:ro -w /src python:3.12-alpine sh -lc \
	  "pip install --quiet --no-cache-dir --root-user-action=ignore --disable-pip-version-check pyyaml==6.0.2 && \
	   PYTHONDONTWRITEBYTECODE=1 python3 lab/test_flow.py && \
	   PYTHONDONTWRITEBYTECODE=1 python3 lab/test_tasks.py"

# The robot description: its package's tests, every profile through the
# C++ URDF parser (as lint does), and the CAD checks. The rm is the one in
# `test`, for this package: the summary describes THIS run.
description-test: build cad-test
	$(RUN) "rm -rf /ws/build/threevn_robot_description/test_results /ws/build/threevn_robot_description/Testing ; colcon test --packages-select threevn_robot_description --event-handlers console_direct+ && colcon test-result --test-result-base build/threevn_robot_description --verbose"
	$(RUN) "bash /ws/scripts/check_description.sh"

# The Go services, as CI tests them but without -race: that needs cgo, and
# the alpine image has no C compiler.
services-test:
	@for d in vps/fleet vps/learner; do \
	  echo "  $$d"; \
	  docker run --rm -v "$(PWD)/$$d":/src:ro -w /src golang:1.23-alpine go test ./... -count=1 || exit 1; \
	done

# Every file belongs to one component, and no import crosses into another
# component outside its interface (.github/components/check_boundaries.py).
boundary-check:
	@test -x $(HOST_PY) || python3 -m venv .venv-host
	@$(HOST_PY) -c "import yaml" 2>/dev/null || .venv-host/bin/pip -q install pyyaml
	$(HOST_PY) -I .github/components/check_boundaries.py

site-serve: site
	@echo ""
	@echo "  course site -> http://localhost:8109/"
	@docker run --rm -p 127.0.0.1:8109:80 \
	  -v "$(PWD)/site":/usr/share/nginx/html:ro nginx:alpine

# Somebody else's robot, our controllers. It began as a spike with its
# own launch file; it is now a profile like any other, so every target
# that takes PROFILE takes this one:
#
#   make sim  PROFILE=so101_follower      make mock     PROFILE=so101_follower
#   make view PROFILE=so101_follower      make test-ros PROFILE=so101_follower
#
# `make so101` stays as the short way to say the first of those.
SO101_PROFILE := so101_follower

so101-fetch:
	@./scripts/fetch_so101.sh

so101:
	@$(MAKE) --no-print-directory sim PROFILE=$(SO101_PROFILE)

# Grasp the cube and prove it: what the robot believes, what the
# simulator says happened, and a control on empty air. Per robot:
#   the SO-101 (default) needs a running: make sim WORLD=so101_bench
#   PROFILE=threevn_arm_v1 needs:        make play WORLD=grasp_bench
GRASP_SCRIPT := $(if $(filter so101_%,$(PROFILE)),verify_so101_grasp.py,verify_grasp.py)
grasp: build
	$(RUN_TTY) "python3 /ws/scripts/$(GRASP_SCRIPT)"

# The SO-101's overhead camera: put the cube on a grid, turn each pixel
# into metres, and measure the error against the simulator's truth.
# Needs a running: make play WORLD=so101_bench (or make sim WORLD=...).
# ARGS passes options through, e.g. ARGS="--plane-z 0".
camera: build
	$(RUN_TTY) "python3 /ws/scripts/verify_camera.py $(ARGS)"

# -- the real camera ---------------------------------------------------
#
# The host half needs OpenCV and the webcam, so it runs on the host in
# .venv-host, as servo-ids does: a Mac cannot hand a USB device to Docker.
# The container half is camera_bridge, which publishes what the host
# sends as /camera/image_raw and /camera/camera_info.
#
#   make camera-board                 a checkerboard to print (SQUARE_MM=25)
#   make camera-list                  which camera numbers open (run it in Terminal.app)
#   make camera-capture               photograph it (CAMERA=0)
#   make camera-calibrate SQUARE_MM=24.6   the square as MEASURED on the print
#   make camera-bridge                in the container; leave it running
#   make camera-send                  on the host; CAMERA=fake for a test pattern
#   make camera-mount                 the pose, with the arm as the ruler
CAMERA    ?= 0
SQUARE_MM ?= 25
HOST_PY   := .venv-host/bin/python
camera-host:
	@test -x $(HOST_PY) || python3 -m venv .venv-host
	@$(HOST_PY) -c "import cv2, numpy, yaml" 2>/dev/null || \
	  .venv-host/bin/pip -q install opencv-python numpy pyyaml

camera-board: camera-host
	$(HOST_PY) -I vision/camera_host.py board --square-mm $(SQUARE_MM)

camera-list: camera-host
	$(HOST_PY) -I vision/camera_host.py list

camera-capture: camera-host
	$(HOST_PY) -I vision/camera_host.py capture --camera $(CAMERA)

camera-calibrate: camera-host
	$(HOST_PY) -I vision/camera_host.py calibrate --square-mm $(SQUARE_MM) $(ARGS)

camera-send: camera-host
	$(HOST_PY) -I vision/camera_host.py send --camera $(CAMERA)

# The host tools' tests: photographs drawn through a known lens, and a
# saved mount session from a stand 1 deg out. No camera, no arm.
camera-host-test: camera-host
	$(HOST_PY) -I vision/test_camera_host.py
	$(HOST_PY) -I vision/test_camera_mount.py
	$(HOST_PY) -I vision/test_wrist_camera.py

# -- the wrist camera on the arm ---------------------------------------
#
# Its lens, then where it really sits on the arm (vision/wrist_camera.py):
# the profile's fitted: wrist_cam: camera: is read off the mount's mesh,
# with the lens's distance and the board's way up assumed. The camera
# steps open in Terminal.app (only it can have camera permission).
# WRIST_CAMERA is its number (make camera-list); SQUARE_MM as measured.
# Another board: ARGS="--cols 7 --rows 5" (INNER corners) on every step.
# The lens is fitted with the board free (--free-board): the folding
# wooden chess board is up to a millimetre off a grid and bowed, and held
# to a perfect grid the fit put the focal length 5% out (2026-12-16).
#
#   make wrist-cam-lens-capture      photograph the board with it (in Terminal)
#   make wrist-cam-lens              -> config/so101_wrist_camera.yaml
#   make wrist-cam-poses             board taped down, arm LIMP, moved by hand (in Terminal)
#   make wrist-cam-solve             -> datasets/calibration/wrist-camera-*.yaml
#   make wrist-cam-solve ARGS=--write   and into the profile
#   make wrist-cam-test              synthetic poses; no camera, no arm
.PHONY: wrist-cam-lens-capture wrist-cam-lens wrist-cam-poses wrist-cam-solve wrist-cam-test
WRIST_SHOTS := datasets/camera-calibration/wrist
WRIST_LENS  := src/threevn_robot_description/config/so101_wrist_camera.yaml
wrist-cam-lens-capture: camera-host
	@f=$${TMPDIR:-/tmp}/3vn-wrist-lens.command; \
	  printf '#!/bin/sh\ncd "%s" && %s -I vision/camera_host.py capture --auto --camera %s --shots %s %s\necho; echo Press Enter to close.; read _\n' \
	    "$(CURDIR)" "$(HOST_PY)" "$(or $(WRIST_CAMERA),1)" "$(WRIST_SHOTS)" "$(ARGS)" > $$f; \
	  chmod +x $$f; $(IN_TERMINAL)

wrist-cam-lens: camera-host
	$(HOST_PY) -I vision/camera_host.py calibrate --square-mm $(SQUARE_MM) \
	  --shots $(WRIST_SHOTS) --out $(WRIST_LENS) --name so101_wrist \
	  --title 'wrist camera' --hfov-deg 80 --free-board $(ARGS)

wrist-cam-poses: camera-host
	@$(HOST_PY) -c "import serial" 2>/dev/null || .venv-host/bin/pip -q install pyserial
	@f=$${TMPDIR:-/tmp}/3vn-wrist-poses.command; \
	  printf '#!/bin/sh\ncd "%s" && %s -I vision/wrist_camera.py capture --camera %s --square-mm %s %s\necho; echo Press Enter to close.; read _\n' \
	    "$(CURDIR)" "$(HOST_PY)" "$(or $(WRIST_CAMERA),1)" "$(SQUARE_MM)" "$(ARGS)" > $$f; \
	  chmod +x $$f; $(IN_TERMINAL)

wrist-cam-solve: camera-host
	$(HOST_PY) -I vision/wrist_camera.py solve $(ARGS)

wrist-cam-test: camera-host
	$(HOST_PY) -I vision/test_wrist_camera.py

camera-bridge: build
	$(RUN_TTY) "ros2 run threevn_perception camera_bridge --ros-args -p profile:=$(PROFILE)"

camera-mount: build
	$(RUN_TTY) "python3 /ws/vision/camera_mount.py --profile $(PROFILE) $(ARGS)"

# Pure geometry from the URDF: no simulator, no robot, nothing running.
# PROFILE chooses the arm. The 3VN Arm 1 fits the closed-form IK; the
# SO-101 does not, and is surveyed with the numerical solver (about a
# minute and a half). AT="x y z" solves that one point instead.
workspace: build
	$(RUN_TTY) "ros2 run threevn_control workspace --profile $(PROFILE) \
	            --pitch-deg $(if $(PITCH),$(PITCH),180) $(if $(AT),--at $(AT))"

view: build
	@echo ""
	@echo "  RViz will appear at $(NOVNC)"
	@echo ""
	$(RUN_TTY) "ros2 launch threevn_robot_description view_robot.launch.py profile:=$(PROFILE)"

# ---------------------------------------------------------------------
# The three targets below map 1:1 onto the three hardware_interface
# plugins. Same launch file, same controllers, same topics and actions.
# Switching between them is a launch argument, never a code change.
# This IS the architecture -- see docs/decisions/0003-hardware-seam.md.
# ---------------------------------------------------------------------
mock: build stop
	$(RUN_TTY) "ros2 launch threevn_bringup robot.launch.py target:=mock profile:=$(PROFILE)"

sim: build stop
	@echo "  Gazebo server headless. GUI=1 adds the gz GUI at $(NOVNC) (slow: llvmpipe)."
	$(RUN_TTY) "ros2 launch threevn_sim sim.launch.py profile:=$(PROFILE) world:=$(WORLD) gui:=$(if $(filter 1,$(GUI)),true,false)"

# Checks for the device first. Without it, controller_manager aborts
# with an uncaught runtime_error and exit code -6, which reads as a crash
# rather than "nothing is plugged in".
ESP32_PORT ?= /dev/ttyUSB0

# -- real hardware, per robot ------------------------------------------
#
# `make robot` runs a profile's own hardware target: esp32 for the 3VN
# arm, feetech for the SO-101. Which one is a fact about the profile;
# HW_TARGET is here only so it can be seen and overridden.
#
#   make robot PROFILE=so101_follower              its serial device
#   make robot PROFILE=so101_follower BUS=fake     a simulated bus: no arm
#   make robot PROFILE=so101_follower TRANSPORT=tcp ENDPOINT=host:port
#
# BUS=fake is the rehearsal. Start `make fake-bus` in another terminal
# first. Everything is the real thing except the six servos: the same
# plugin, protocol, transport, controllers and scenarios.
HW_TARGET ?= $(if $(filter so101_%,$(PROFILE)),feetech,esp32)
BUS_PORT  ?= 6560
ifeq ($(BUS),fake)
TRANSPORT := tcp
ENDPOINT  := 127.0.0.1:$(BUS_PORT)
endif
HW_ARGS   := $(if $(TRANSPORT),--transport $(TRANSPORT),) $(if $(ENDPOINT),--endpoint $(ENDPOINT),)
HW_LAUNCH := $(if $(TRANSPORT),transport:=$(TRANSPORT),) $(if $(ENDPOINT),endpoint:=$(ENDPOINT),)

# Six simulated STS3215s behind a TCP port. Test equipment: it is built
# with the tests and is not in the image that ships to a robot.
#
# IDS chooses which servos are on the bus, 1,2,3,4,5,6 by default.
# Leaving one out is how a missing servo is rehearsed:
#   make fake-bus IDS=1,2,4,5,6      # no elbow_flex
#
# HAND puts a hand on limp servos, which is a leader arm being moved:
# ID:AMPLITUDE_COUNTS:PERIOD_S, comma separated. The leader's bus is a
# second fake bus on its own port. The follower is capped at about 29
# degrees a second (the profile's max_velocity), and this hand reaches 18:
#   make fake-bus BUS_PORT=6561 HAND=1:200:6
# A new arm's servos all leave the factory as id 1, and answer at once.
# This numbers them 1 to 6, one plugged in at a time. It runs on the
# host, not in the container: a Mac cannot hand a USB port to Docker.
#   make servo-ids                 # walk through all six
#   make servo-ids CMD=check       # afterwards: all six answer?
#   make servo-ids CMD=scan PORT=/dev/cu.usbmodem...
servo-ids:
	@test -x .venv-host/bin/python || (python3 -m venv .venv-host && .venv-host/bin/pip -q install pyserial)
	.venv-host/bin/python -I arm/servo_ids.py $(or $(CMD),setup) $(PORT)

# Joint calibration, by hand and read-only: pose the limp arm at zero,
# then turn each joint a little. It refuses an arm with torque on.
#   make find-zero                 # print the twelve numbers, keep a record
#   make find-zero ARGS=--write    # and put them in the profile
#   make find-zero ARGS=--leader   # the leader arm's own block
find-zero:
	@test -x .venv-host/bin/python || python3 -m venv .venv-host
	@.venv-host/bin/python -c "import serial" 2>/dev/null || .venv-host/bin/pip -q install pyserial
	.venv-host/bin/python -I arm/find_zero.py $(PORT) $(ARGS)

# The arm's serial port as a TCP port on 127.0.0.1:6560, for a Mac,
# whose Docker cannot open USB. Leave it running, then in the container:
#   make robot TRANSPORT=tcp ENDPOINT=host.docker.internal:6560
serial-relay:
	@test -x .venv-host/bin/python || python3 -m venv .venv-host
	@.venv-host/bin/python -c "import serial" 2>/dev/null || .venv-host/bin/pip -q install pyserial
	.venv-host/bin/python -I arm/serial_relay.py $(PORT) $(ARGS)

# The real SO-101's servo bus, simulated ON THE MAC behind a serial device
# (a pseudo-terminal), for rehearsing the real path end to end: this, then
#   make serial-relay PORT=<the device it prints> ARGS="--baud 115200"
#   make robot TRANSPORT=tcp ENDPOINT=host.docker.internal:6560
# It starts folded at the measured rest, with the measured servo limits, and
# drops 1% of replies. ARGS="--dip 30:1:4.0" dips the supply; --help for more.
# It never opens a real serial port.
fake-arm:
	python3 -I arm/fake_arm.py $(ARGS)

# The first real make robot, step by step: the checklist in docs/so101.md.
robot-first-run:
	@awk '/^## The first real run/{on=1} on&&/^## /&&!/^## The first real run/{exit} on' docs/so101.md

# One scripted joint trajectory, run unchanged on whatever stack is up, with
# commanded and measured joint states recorded to datasets/same_move/.
# BACKEND only labels the recording: mock, gz or real.
same-move: build
	@test -n "$(BACKEND)" || { echo "  BACKEND=mock, gz or real: the label for the recording"; exit 1; }
	$(RUN_TTY) "ros2 run threevn_control same_move --backend $(BACKEND) $(ARGS)"

# Two recordings of it side by side. A and B are file names in datasets/same_move/.
same-move-compare:
	@test -n "$(A)" -a -n "$(B)" || { echo "  A=<recording> B=<recording>, from datasets/same_move/"; exit 1; }
	$(RUN) "cd /ws/datasets/same_move && ros2 run threevn_control compare_moves $(A) $(B) --out report-$(basename $(notdir $(A)))-vs-$(basename $(notdir $(B))).md"

# The *-terminal targets: on a Mac, only an app the user granted camera
# permission (Terminal.app) may open the camera, so the command is written
# to a .command file ($$f) and opened there. Linux and Windows have no such
# gate: it runs right here, in this terminal. The chess targets name the
# file after the shell's process id: opened again while the last run's
# window still waits for Enter, the same file only brings that window
# forward and nothing runs (2026-12-21, twice).
IN_TERMINAL = if [ "$$(uname)" = Darwin ]; then open -a Terminal $$f; echo "  opened Terminal: $$f"; \
	  else sh $$f; fi

# Pick what the laptop camera sees and place it, on the real SO-101, from
# the Mac (arm/pick_place.py). CMD: check | wiggle | teach | run.
# teach and run open the camera, which macOS allows only to an app with
# camera permission: pick-place-terminal runs it in Terminal.app.
pick-place: camera-host
	@$(HOST_PY) -c "import serial" 2>/dev/null || .venv-host/bin/pip -q install pyserial
	$(HOST_PY) -I arm/pick_place.py $(or $(CMD),check) $(PORT) $(ARGS)

pick-place-terminal: camera-host
	@$(HOST_PY) -c "import serial" 2>/dev/null || .venv-host/bin/pip -q install pyserial
	@f=$${TMPDIR:-/tmp}/3vn-pick-place.command; \
	  printf '#!/bin/sh\ncd "%s" && %s -I arm/pick_place.py %s %s %s\necho; echo Press Enter to close.; read _\n' \
	    "$(CURDIR)" "$(HOST_PY)" "$(or $(CMD),session)" "$(PORT)" "$(ARGS)" > $$f; \
	  chmod +x $$f; $(IN_TERMINAL)

# The measured run: N pick and place attempts in a row, one key after each
# for how it went (s success, m missed grasp, d dropped, w wrong place,
# a aborted), everything measured in datasets/trials/<date>_<time>.yaml.
# Needs a teach first (CMD=session or CMD=teach). Opens the camera, so it
# runs in Terminal.app. arm-test is the arm component's tests (arm/): the
# bus, the trials, the range test, pick and place, the gain test, the
# keep-clear rules, numbering the servos, the zeros, the relay and the
# simulated arm. No arm, no camera.
#   make pick-place-trials           20 attempts
#   make pick-place-trials N=3       a short rehearsal first
.PHONY: pick-place-trials arm-test
N ?= 20
pick-place-trials:
	@$(MAKE) --no-print-directory pick-place-terminal CMD=trials ARGS="--n $(N) $(ARGS)"

arm-test: camera-host
	@$(HOST_PY) -c "import serial" 2>/dev/null || .venv-host/bin/pip -q install pyserial
	$(HOST_PY) -I arm/test_so101_bus.py
	$(HOST_PY) -I arm/test_trials.py
	$(HOST_PY) -I arm/test_arm_range.py
	$(HOST_PY) -I arm/test_pick_place.py
	$(HOST_PY) -I arm/test_gain_test.py
	$(HOST_PY) -I arm/test_keep_clear.py
	$(HOST_PY) -I arm/test_servo_ids.py
	$(HOST_PY) -I arm/test_find_zero.py
	$(HOST_PY) -I arm/test_serial_relay.py
	$(HOST_PY) -I arm/test_fake_arm.py
	$(HOST_PY) -I arm/test_by_hand.py

# The scripted chess mover (skills/chess/chess_mover.py): the real SO-101 moves
# one piece on the wooden board, from the board's geometry, no trained model.
# The camera steps run in Terminal.app (camera permission, as above).
#   make chess-board                 the board's place: hold the limp arm over the EMPTY
#                                    board; then set the pieces up and hold it over once
#                                    more: the lighter army is white (WHITE=near|far|left|right,
#                                    from the arm, says it instead; FEN=... if not as a game starts)
#   make chess-reach                 which squares the arm can reach (offline)
#   make chess-fingers               where the wrist camera sits against the jaw, from the
#                                    fingers in the saved close looks (offline; again after
#                                    the camera mount is moved or measured again)
#   make chess-relearn               the saved close looks at the board judged again, after its
#                                    finder was made better, for the aim to learn from (offline)
#   make chess-move MOVE=e2e4        the arm makes the move (FEN=... for the position); it
#                                    looks for the board first, in case it was moved
#   make chess-move MOVE=e2e4 ARGS=--plan-only   plan and check, nothing moves
#   make chess-move MOVE=e5f4 ARGS='--done f4'   a capture that stopped part way, gone on with: the
#                                    pawn from f4 is off the board already (FEN= as before the move)
#                                    Each extra goes off on its own, and the move goes on without
#                                    it (no laptop camera, no wrist camera): ARGS='--no-side-camera'
#                                    (no laptop camera pictures or landing), --no-landings (the aim
#                                    learns from the wrist camera's looks alone), --no-aim (as
#                                    planned), --no-close-looks (the first look only), --no-measure
#                                    (no picture of where each piece landed), --no-look (no wrist
#                                    camera at all)
#   make chess-landed                where the pieces landed: you click the middle of each in the
#                                    picture its move took from straight above it (no arm, no camera)
#   make chess-look SQUARE=e4        the same of one piece as it stands now: the arm goes over it,
#                                    takes a picture and goes back; you click its middle
#                                    (FEN=... if a piece was moved since the arm's move;
#                                    ARGS=--by-hand: you hold the arm over it, limp)
#   make chess-rest                  let the arm down from where it waits, into a hand
#   make chess-test                  offline tests: no arm, no camera
# Between moves the arm holds itself over the board, where it looks from (ARGS='--wait upright':
# folded upright, jaws up, clear of the board).
# WRIST_CAMERA: chess-board finds it, the camera whose picture shows the gripper's
# fingers (numbers change as cameras come and go); chess-move and chess-look then use
# the camera the board was measured with.
.PHONY: chess-board chess-reach chess-fingers chess-relearn chess-move chess-landed chess-look chess-rest \
        chess-test
chess-board: camera-host
	@$(HOST_PY) -c "import serial" 2>/dev/null || .venv-host/bin/pip -q install pyserial
	@f=$${TMPDIR:-/tmp}/3vn-chess-board-$$$$.command; \
	  printf '#!/bin/sh\ncd "%s" && %s -I skills/chess/chess_mover.py board %s %s %s %s %s\necho; echo Press Enter to close.; read _\n' \
	    "$(CURDIR)" "$(HOST_PY)" "$(if $(WHITE),--white $(WHITE))" "$(if $(WRIST_CAMERA),--camera $(WRIST_CAMERA))" "$(if $(FEN),--fen '$(FEN)')" "$(if $(PORT),--port $(PORT))" "$(ARGS)" > $$f; \
	  chmod +x $$f; $(IN_TERMINAL)

chess-reach: camera-host
	$(HOST_PY) -I skills/chess/chess_mover.py reach $(ARGS)

chess-fingers: camera-host
	$(HOST_PY) -I skills/chess/wrist_fingers.py $(ARGS)

chess-relearn: camera-host
	$(HOST_PY) -I skills/chess/relearn.py $(ARGS)

chess-move: camera-host
	@$(HOST_PY) -c "import serial" 2>/dev/null || .venv-host/bin/pip -q install pyserial
	@test -n "$(MOVE)" || { echo "  MOVE=e2e4: the move, as its two squares"; exit 1; }
	@f=$${TMPDIR:-/tmp}/3vn-chess-move-$$$$.command; \
	  printf '#!/bin/sh\ncd "%s" && %s -I skills/chess/chess_mover.py move %s %s %s %s %s\necho; echo Press Enter to close.; read _\n' \
	    "$(CURDIR)" "$(HOST_PY)" "$(MOVE)" "$(if $(FEN),--fen '$(FEN)')" "$(if $(PORT),--port $(PORT))" "$(if $(WRIST_CAMERA),--camera $(WRIST_CAMERA))" "$(ARGS)" > $$f; \
	  chmod +x $$f; $(IN_TERMINAL)

chess-landed: camera-host
	$(HOST_PY) -I skills/chess/chess_mover.py landed

chess-look: camera-host
	@$(HOST_PY) -c "import serial" 2>/dev/null || .venv-host/bin/pip -q install pyserial
	@test -n "$(SQUARE)" || { echo "  SQUARE=e4: the square the piece was put on"; exit 1; }
	@f=$${TMPDIR:-/tmp}/3vn-chess-look-$$$$.command; \
	  printf '#!/bin/sh\ncd "%s" && %s -I skills/chess/chess_mover.py look %s %s %s %s %s %s\necho; echo Press Enter to close.; read _\n' \
	    "$(CURDIR)" "$(HOST_PY)" "$(SQUARE)" "$(if $(FEN),--fen '$(FEN)')" "$(if $(PORT),--port $(PORT))" "$(if $(WRIST_CAMERA),--camera $(WRIST_CAMERA))" "$(if $(PIECE),--piece $(PIECE))" "$(ARGS)" > $$f; \
	  chmod +x $$f; $(IN_TERMINAL)

chess-rest: camera-host
	@$(HOST_PY) -c "import serial" 2>/dev/null || .venv-host/bin/pip -q install pyserial
	@f=$${TMPDIR:-/tmp}/3vn-chess-rest-$$$$.command; \
	  printf '#!/bin/sh\ncd "%s" && %s -I skills/chess/chess_mover.py rest %s\necho; echo Press Enter to close.; read _\n' \
	    "$(CURDIR)" "$(HOST_PY)" "$(if $(PORT),--port $(PORT))" > $$f; \
	  chmod +x $$f; $(IN_TERMINAL)

chess-test: camera-host
	$(HOST_PY) -I skills/chess/test_chess.py
	$(HOST_PY) -I skills/chess/test_board_reset.py

# The chess player app (skills/chess/app/): a page on this Mac that sets up,
# plays and measures the arm's chess. It runs chess_mover as the Terminal
# would; the mover's questions (switch torque on, is the table clear, hold
# the arm before it goes limp) are buttons on the page. Its server runs in
# Terminal.app, for the camera permission, and opens the page.
#   make chess-app                 http://127.0.0.1:8754/ (CHESS_APP_PORT=...)
#   make chess-app FAKE=1          the same page, started on the fakes: no arm, no camera
#                                  (a pretend datasets/ in datasets/chess-app-demo)
#   make chess-app LAB=1           the same page, the arm drawn in the 3D lab making the moves: no arm either
#                                  (after make site; its games in datasets/chess-app-lab)
#                                  (each way the page shows which arm it has, and changes it)
#   make chess-app-test            offline tests (QUICK=1 leaves out the runs on the fakes)
# The arm's moves come from Stockfish if it is installed (brew install
# stockfish), else from random legal moves.
.PHONY: chess-app chess-app-test
CHESS_APP_PORT ?= 8754
chess-app: camera-host
	@$(HOST_PY) -c "import serial" 2>/dev/null || .venv-host/bin/pip -q install pyserial
	@f=$${TMPDIR:-/tmp}/3vn-chess-app.command; \
	  printf '#!/bin/sh\ncd "%s" && %s -I skills/chess/app/server.py --port %s %s %s\necho; echo Press Enter to close.; read _\n' \
	    "$(CURDIR)" "$(HOST_PY)" "$(CHESS_APP_PORT)" "$(if $(LAB),--lab datasets/chess-app-lab,$(if $(FAKE),--fake datasets/chess-app-demo))" "$(ARGS)" > $$f; \
	  chmod +x $$f; $(IN_TERMINAL)

chess-app-test: camera-host
	$(if $(QUICK),QUICK=1 )$(HOST_PY) -I skills/chess/test_chess_app.py

# The laptop's own camera, set fixed beside the chess board (skills/chess/side_camera.py):
# where a piece landed after a move, with no one holding the arm. Its steps run in
# Terminal.app (camera permission, as above). SIDE_CAMERA is its number (make
# camera-list): on this Mac the FaceTime HD camera is 1, the wrist camera 0.
#   make side-cam-lens-capture   its lens: hold the EMPTY board in front of it, still, at many
#                                places and tilts, into every part of the picture (it saves
#                                by itself when the board is held still at a new view)
#   make side-cam-lens           -> src/threevn_robot_description/config/mac_side_camera.yaml
#   make side-place WHITE=left   where it stands against the EMPTY board, set where it stays
#                                (WHITE: near|far|left|right, as the laptop camera sees it);
#                                again after the camera or the board is moved
#   make side-check              is the board still where it was placed (a picture, no arm)
#   make side-look SQUARE=b5     where the piece on b5 landed, into the newest chess trial
#   make side-test               offline tests: no camera, no arm
# Once it is placed, make chess-move takes a picture with it before the arm moves and one
# after, and measures by itself where each piece it put down landed.
.PHONY: side-cam-lens-capture side-cam-lens side-place side-check side-look side-test
SIDE_SHOTS  := datasets/camera-calibration/side
SIDE_LENS   := src/threevn_robot_description/config/mac_side_camera.yaml
SIDE_WIDTH  ?= 1280
SIDE_HEIGHT ?= 720
side-cam-lens-capture: camera-host
	@f=$${TMPDIR:-/tmp}/3vn-side-lens-$$$$.command; \
	  printf '#!/bin/sh\ncd "%s" && %s -I vision/camera_host.py capture --auto --camera %s --shots %s --cols 7 --rows 7 --width %s --height %s %s\necho; echo Press Enter to close.; read _\n' \
	    "$(CURDIR)" "$(HOST_PY)" "$(or $(SIDE_CAMERA),1)" "$(SIDE_SHOTS)" "$(SIDE_WIDTH)" "$(SIDE_HEIGHT)" "$(ARGS)" > $$f; \
	  chmod +x $$f; $(IN_TERMINAL)

side-cam-lens: camera-host
	$(HOST_PY) -I vision/camera_host.py calibrate --square-mm 25.4 --cols 7 --rows 7 \
	  --width $(SIDE_WIDTH) --height $(SIDE_HEIGHT) --shots $(SIDE_SHOTS) --out $(SIDE_LENS) \
	  --name mac_side --title 'laptop camera (FaceTime HD), beside the chess board' \
	  --hfov-deg 65 --free-board $(ARGS)

side-place: camera-host
	@test -n "$(WHITE)" || { echo "  WHITE=near|far|left|right: where white sits, as the laptop camera sees it"; exit 1; }
	@f=$${TMPDIR:-/tmp}/3vn-side-place-$$$$.command; \
	  printf '#!/bin/sh\ncd "%s" && %s -I skills/chess/side_camera.py place --white %s --camera %s %s\necho; echo Press Enter to close.; read _\n' \
	    "$(CURDIR)" "$(HOST_PY)" "$(WHITE)" "$(or $(SIDE_CAMERA),1)" "$(ARGS)" > $$f; \
	  chmod +x $$f; $(IN_TERMINAL)

side-check: camera-host
	@f=$${TMPDIR:-/tmp}/3vn-side-check-$$$$.command; \
	  printf '#!/bin/sh\ncd "%s" && %s -I skills/chess/side_camera.py check %s %s\necho; echo Press Enter to close.; read _\n' \
	    "$(CURDIR)" "$(HOST_PY)" "$(if $(SIDE_CAMERA),--camera $(SIDE_CAMERA))" "$(ARGS)" > $$f; \
	  chmod +x $$f; $(IN_TERMINAL)

side-look: camera-host
	@test -n "$(SQUARE)" || { echo "  SQUARE=b5: the square the piece was put on"; exit 1; }
	@f=$${TMPDIR:-/tmp}/3vn-side-look-$$$$.command; \
	  printf '#!/bin/sh\ncd "%s" && %s -I skills/chess/side_camera.py look %s %s %s %s\necho; echo Press Enter to close.; read _\n' \
	    "$(CURDIR)" "$(HOST_PY)" "$(SQUARE)" "$(if $(SIDE_CAMERA),--camera $(SIDE_CAMERA))" "$(if $(PIECE),--piece $(PIECE))" "$(ARGS)" > $$f; \
	  chmod +x $$f; $(IN_TERMINAL)

side-test: camera-host
	$(HOST_PY) -I skills/chess/test_side_camera.py

# Where each joint of the real arm really stops: a slow, low-torque sweep of
# each joint, planned through the kinematics first. Prompts for go, so Terminal.
arm-range:
	@$(HOST_PY) -c "import serial" 2>/dev/null || .venv-host/bin/pip -q install pyserial
	$(HOST_PY) -I arm/arm_range.py $(PORT) $(ARGS)

arm-range-terminal:
	@$(HOST_PY) -c "import serial" 2>/dev/null || .venv-host/bin/pip -q install pyserial
	@f=$${TMPDIR:-/tmp}/3vn-arm-range.command; \
	  printf '#!/bin/sh\ncd "%s" && %s -I arm/arm_range.py %s %s\necho; echo Press Enter to close.; read _\n' \
	    "$(CURDIR)" "$(HOST_PY)" "$(PORT)" "$(ARGS)" > $$f; \
	  chmod +x $$f; $(IN_TERMINAL)

# Does the servos' P gain decide where the shoulder and elbow stop? The
# raise the ROS runs froze on, held and measured at each P (default 16, the
# LeRobot value the servos hold, then the factory 32), written to RAM only
# (refused if a servo's EEPROM lock is open) and put back on every way out.
# Moves the arm: from a folded rest, power on, a hand near the switch.
#   make gain-test
#   make gain-test ARGS="--p 16,24,32 --joints shoulder_lift,elbow_flex"
.PHONY: gain-test
gain-test:
	@$(HOST_PY) -c "import serial" 2>/dev/null || .venv-host/bin/pip -q install pyserial
	$(HOST_PY) -I arm/gain_test.py $(PORT) $(ARGS)

# An open robot model (LeRobot's ACT or SmolVLA) on the real SO-101, from
# the Mac (skills/policy/policy_arm.py). LeRobot lives in its own .venv-policy
# (Python 3.12, about 1.3 GB) and drives nothing itself: the arm goes
# through pick_place's bus code. CMD: check | record | watch | run.
# record, watch and run open the camera: policy-terminal runs them in
# Terminal.app. TASK is what the demonstrations do, in words (no ' in it).
# WRIST_CAMERA=<number> adds the wrist camera to record, watch and run
# (make camera-list shows the numbers); a dataset keeps the cameras it was
# started with, and ARGS="--cameras front" trains on the front one only.
.PHONY: policy-setup policy policy-terminal policy-import policy-train policy-test
POLICY_PY := .venv-policy/bin/python
LEROBOT   := lerobot[smolvla,dataset,training]==0.7.1
POLICY_CAMS = $(if $(WRIST_CAMERA),--wrist-camera $(WRIST_CAMERA))
policy-setup:
	@command -v uv >/dev/null || { echo "  needs uv: https://docs.astral.sh/uv/"; exit 1; }
	@test -x $(POLICY_PY) || uv venv --python 3.12 .venv-policy
	@$(POLICY_PY) -c "import lerobot, serial, yaml" 2>/dev/null || \
	  uv pip install --python $(POLICY_PY) "$(LEROBOT)" pyserial pyyaml

policy: policy-setup
	TASK='$(TASK)' $(POLICY_PY) -I skills/policy/policy_arm.py $(or $(CMD),check) $(PORT) $(POLICY_CAMS) $(ARGS)

policy-terminal: policy-setup
	@f=$${TMPDIR:-/tmp}/3vn-policy.command; \
	  printf '#!/bin/sh\ncd "%s" && TASK=%s %s -I skills/policy/policy_arm.py %s %s %s\necho; echo Press Enter to close.; read _\n' \
	    "$(CURDIR)" "'$(TASK)'" "$(POLICY_PY)" "$(or $(CMD),record)" "$(PORT)" "$(POLICY_CAMS) $(ARGS)" > $$f; \
	  chmod +x $$f; $(IN_TERMINAL)

# The browser lab's recorded episodes (Arm panel, step 4) into a dataset:
#   make policy-import NAME=teleop-blocks
policy-import: policy-setup
	$(POLICY_PY) -I skills/policy/policy_arm.py import --name $(or $(NAME),teleop) $(ARGS)

policy-train: policy-setup
	$(POLICY_PY) -I skills/policy/policy_arm.py train $(ARGS)

policy-test: policy-setup
	$(POLICY_PY) -I skills/policy/test_policy_arm.py

fake-bus: build
	@echo ""
	@echo "  Simulated servo bus on 127.0.0.1:$(BUS_PORT) (inside the container)."
	@echo "  In a SECOND terminal:  make robot BUS=fake"
	@echo ""
	$(RUN_TTY) "ros2 run threevn_hardware fake_feetech_bus --port $(BUS_PORT) $(if $(IDS),--ids $(IDS),) $(if $(HAND),--hand $(HAND),)"

# The leader arm: read its bus, drive the follower. LEADER is where its
# bus is, the second fake bus by default. Needs a follower running
# (make robot BUS=fake, make mock or make sim).
LEADER ?= 127.0.0.1:6561
leader: build
	$(RUN_TTY) "ros2 run threevn_control leader --ros-args -p profile:=$(PROFILE) -p endpoint:=$(LEADER)"

# How far behind the leader the follower runs, from what both publish.
leader-lag: build
	$(RUN_TTY) "python3 /ws/scripts/verify_leader.py $(ARGS)"
# The mobile base, standalone. Phase 11 composes it with the arm; until
# then they are separate robots with separate controllers.
base-sim: build stop
	@echo "  Gazebo server headless. GUI=1 shows it at $(NOVNC) (slow: llvmpipe)."
	$(RUN_TTY) "ros2 launch threevn_sim base_sim.launch.py profile:=$(BASE_PROFILE) gui:=$(if $(filter 1,$(GUI)),true,false)"


base-drive: build
	@echo '  measuring against a running: make base-sim'
	$(RUN) "python3 /ws/scripts/verify_base_drive.py"

# The robot in Gazebo with RViz on it: one command, something to watch.
# For the SO-101 (the default) that is the arm on its own, through
# sim.launch.py. For the 3VN profiles it is the mobile manipulator, arm
# on base on one controller_manager, as it always was.
ifneq ($(filter so101_%,$(PROFILE)),)
PLAY_ARGS := profile:=$(PROFILE) sim:=sim.launch.py rviz_config:=watch.rviz
else
PLAY_ARGS := profile:=$(MM_PROFILE)
endif
play: build stop
	@echo ""
	@echo "  The robot in headless Gazebo, with RViz -> $(NOVNC)"
	@echo "  Then, in a SECOND terminal:  make drive"
	@echo ""
	$(RUN_TTY) "ros2 launch threevn_sim play.launch.py \
	            $(PLAY_ARGS) world:=$(WORLD) \
	            rviz:=$(if $(filter 0,$(RVIZ)),false,true)"

# RViz, attached to whatever robot is already running.
#
# `make view` brings its own robot_state_publisher and sliders, so it
# cannot be open beside a running robot. `make play` shows a moving
# robot, and is wired to the mobile manipulator. This starts no robot
# and drives none: it draws the description on /robot_description at
# the joint states being published, whoever is publishing them. So it is
# ONE picture across mock, Gazebo and real hardware, which is the point
# of having a seam.
#
# A simulator publishes /clock, and RViz has to run on that clock too or
# every transform it receives looks stale. Asking the graph whether
# /clock exists is what keeps this one command for every backend.
#
# `make stop` closes it along with the robot. Start it again once the
# next robot is up.
watch: build
	@echo ""
	@echo "  RViz on the running robot -> $(NOVNC)"
	@echo "  needs a running: make mock | make sim | make robot"
	@echo ""
	$(RUN_TTY) "rviz2 -d $(SHARE)/rviz/watch.rviz --ros-args -p use_sim_time:=\$$(ros2 topic list 2>/dev/null | grep -qx /clock && echo true || echo false)"

# Neither of these starts or stops anything: they are ways to LOOK at
# a session that is already running.
vnc: up
	@echo ""
	@echo "  Opening $(VNCURL)"
	@echo "  Password:  $(VNCPASS)"
	@echo ""
	@echo "  There is a password only because native clients (macOS"
	@echo "  Screen Sharing included) refuse a server that offers none --"
	@echo "  they hang on 'Connecting...' forever. The port is bound to"
	@echo "  127.0.0.1, so it is not protecting anything. Tick 'Remember'"
	@echo "  and you will not be asked again."
	@echo ""
	@open $(VNCURL) 2>/dev/null || echo "  open it manually: $(VNCURL)"

foxglove: up
	@echo ""
	@echo "  1. Install Foxglove:  https://foxglove.dev/download"
	@echo "  2. Open connection:   $(FOXURL)"
	@echo ""
	@echo "  This renders on THIS Mac's GPU -- no framebuffer is shipped,"
	@echo "  so the view stays smooth however slowly the sim is running."
	@echo "  Pair it with:  make play RVIZ=0"
	@echo ""

# No `stop` here: drive ATTACHES to whatever play started. A stop
# prerequisite would kill the simulator this is meant to drive.
drive: build
	@echo ""
	@echo "  needs a running: make play   (or make sim / make mock)"
	@echo ""
	$(RUN_TTY) "ros2 run threevn_control teleop"

mm-sim: build stop
	@echo '  Gazebo server headless. GUI=1 shows it at $(NOVNC) (slow: llvmpipe).'
	$(RUN_TTY) "ros2 launch threevn_sim mm_sim.launch.py profile:=$(MM_PROFILE) world:=$(WORLD) gui:=$(if $(filter 1,$(GUI)),true,false)"


mm-verify: build
	@echo '  measuring against a running: make mm-sim'
	$(RUN) "python3 /ws/scripts/verify_mm.py"


# Perception. Run against a sim started with WORLD=bench_with_target,
# which carries the green cube; against any other world the node runs
# and finds nothing, which is the correct behaviour and a boring demo.
perception: build
	@echo '  needs a running: make mm-sim WORLD=bench_with_target'
	$(RUN_TTY) "ros2 run threevn_perception find_target"

perception-verify: build
	@echo '  needs a running sim AND a running: make perception'
	$(RUN) "python3 /ws/scripts/verify_perception.py"


# Dataset collection. Needs a running: make mm-sim WORLD=bench_with_target
EPISODES ?= 6
dataset: build
	@echo '  needs a running: make mm-sim WORLD=bench_with_target'
	$(RUN) "$(GITENV) ros2 run threevn_data collect --episodes $(EPISODES)"

dataset-describe: build
	$(RUN) "ros2 run threevn_data describe"


# ALPHA overrides the ridge penalty. Its use in the course is to make a
# WORSE model on purpose (ALPHA=10), so the promotion gates have
# something real to refuse. Always through here rather than `ros2 run`
# in a shell: GITENV is what gives the artefact its provenance, and the
# provenance gate refuses a model without it.
train: build
	$(RUN) "$(GITENV) ros2 run threevn_ml train $(if $(ALPHA),--alpha $(ALPHA),)"


# The model registry. Versions are content-addressed and immutable;
# promotion runs the gates and rollback is the same operation backwards.
registry-register: build
	$(RUN) "ros2 run threevn_mlops registry register"

# FORCE=1 promotes past failing gates, and the registry records it as
# forced, with REASON. It exists so a rollback can be rehearsed before
# it is needed -- not as a way round the gates.
registry-promote: build
	$(RUN) "ros2 run threevn_mlops registry promote $(VERSION) $(if $(FORCE),--force --reason '$(or $(REASON),forced from make)',)"

registry-status: build
	$(RUN) "ros2 run threevn_mlops registry status"

registry-rollback: build
	$(RUN) "ros2 run threevn_mlops registry rollback"

serve: build
	@echo '  needs a running: make mm-sim WORLD=bench_with_target'
	$(RUN_TTY) "ros2 run threevn_mlops serve"


heading: build
	@echo '  needs a running: make mm-sim WORLD=bench_with_target'
	$(RUN) "python3 /ws/scripts/verify_heading.py"


fused-odom: build
	@echo '  needs a running: make mm-sim WORLD=bench_with_target'
	$(RUN_TTY) "ros2 run threevn_navigation fused_odom"


# Parametric CAD. Runs under the venv python from the `cad` Dockerfile
# stage, because build123d cannot be installed into Debian's system
# python without fighting dpkg over typing_extensions.
CAD_RUN := $(COMPOSE) exec -T $(SVC) bash -lc

cad:
	$(CAD_RUN) "cd /ws/cad && \$$CAD_PYTHON -m threevn_cad.export"

cad-masses:
	$(CAD_RUN) "cd /ws/cad && \$$CAD_PYTHON -c \"from threevn_cad import masses, profile; cfg=profile.load(); [print('  %-26s %7.1f g declared   %7.1f g computed' % (l, d*1000, c*1000)) for l,d,c in masses.compare(cfg)]\""

cad-test:
	$(CAD_RUN) "cd /ws/cad && \$$CAD_PYTHON -m pytest tests -q"


ifneq ($(HW_TARGET),esp32)
# The preflight asks the profile where the hardware is, applies any
# override, and refuses with a reason if a serial device is not there.
# `stop` is not a prerequisite here: it would kill a fake bus started
# for exactly this run.
robot: build
	-@$(RUN) "pkill -INT -f 'ros2 laun[c]h' ; \
	          for i in 1 2 3 4 5 6 7 8 9 10; do pgrep -f 'ros2_control_no[d]e' >/dev/null || break; sleep 0.5; done ; \
	          pkill -9 -f 'ros2 laun[c]h' ; pkill -9 -f 'robot_state_pub[l]isher' ; pkill -9 -f 'ros2_control_no[d]e' ; true" 2>/dev/null
	@$(RUN) "ros2 run threevn_robot_description describe $(PROFILE) --preflight $(HW_ARGS)" || exit 1
	$(RUN_TTY) "ros2 launch threevn_bringup robot.launch.py target:=$(HW_TARGET) profile:=$(PROFILE) $(HW_LAUNCH)"
else
robot: build stop
	@$(RUN) "test -e $(ESP32_PORT)" 2>/dev/null || { \
	  echo ""; \
	  echo "  No device at $(ESP32_PORT) inside the container."; \
	  echo ""; \
	  echo "  Plug the ESP32 in, then pass it through to Docker. On macOS,"; \
	  echo "  Docker Desktop cannot forward USB directly - see docs/firmware.md."; \
	  echo "  Override the path with:  make robot ESP32_PORT=/dev/ttyACM0"; \
	  echo ""; \
	  exit 1; }
	$(RUN_TTY) "ros2 launch threevn_bringup robot.launch.py target:=esp32 profile:=$(PROFILE)"
endif

# Stop any previously launched stack.
#
# Every run target depends on this. Leaving a robot_state_publisher from a
# previous `make mock` alive means TWO publishers on /robot_description,
# and whichever the simulator reads first wins - a genuinely confusing
# failure. One cheap target removes the whole class of problem.
#
# The bracket in the pattern stops pkill matching its own command line,
# which would otherwise kill the shell running it.
#
# The /ws/install/*/lib/ pattern catches every executable this workspace
# builds -- the dashboard, perception, serving, fusion. Killing `ros2
# launch` with -9 orphans its children, and an orphaned dashboard kept
# port 8107: the next `make dash` died with "Address already in use".
# Found by running the course's Tier 5 lessons after `make play`.
# The dashboard observes whatever robot is already running. It does NOT
# depend on `stop`, so it can be started alongside `make sim` / `make mock`
# without killing them.
#
# THREEVN_GIT_COMMIT is passed through so the version block is real rather
# than "unknown"; in production CI injects it at image build time. Which
# robot is running, and on what, is not passed: this cannot know, and the
# robot says so itself. PROFILE and TARGET here called the arm in Gazebo,
# and the real one, `mock`.
dash: build
	@echo ""
	@echo "  dashboard -> $(DASH)"
	@echo ""
	$(RUN_TTY) "THREEVN_GIT_COMMIT=$(shell git rev-parse --short HEAD 2>/dev/null || echo unknown) \
	            THREEVN_GIT_BRANCH=$(shell git rev-parse --abbrev-ref HEAD 2>/dev/null || echo unknown) \
	            ros2 launch threevn_dashboard dashboard.launch.py"

# The full end-to-end acceptance run (spec section 50). Needs a robot
# already up -- `make sim &` or `make mock &` -- and reads telemetry from
# the dashboard if that is running too, so the report can name the build
# that produced it.
acceptance: build
	$(RUN_TTY) "ros2 run threevn_control acceptance --report /ws/log/acceptance"
	@echo ""
	@echo "  report written inside the container at /ws/log/acceptance.{json,md}"
	@echo "  copy it out with:  make acceptance-report"

acceptance-report:
	@docker compose -f docker/compose.yml cp $(SVC):/ws/log/acceptance.md ./acceptance.md 2>/dev/null \
	  && echo "  -> ./acceptance.md" || echo "  no report yet; run 'make acceptance' first"


# The image that ships to a robot. Built from `base`, which has no
# Gazebo -- possible only because threevn_bringup and threevn_hardware
# genuinely do not depend on it.
runtime:
	docker build -f docker/Dockerfile --target runtime \
	  --build-arg THREEVN_GIT_COMMIT=$(shell git rev-parse HEAD 2>/dev/null || echo unknown) \
	  --build-arg THREEVN_GIT_BRANCH=$(shell git rev-parse --abbrev-ref HEAD 2>/dev/null || echo unknown) \
	  --build-arg THREEVN_BUILD_TIME=$(shell date -u +%Y-%m-%dT%H:%M:%SZ) \
	  -t threevn-robotics-runtime:local .
	@echo ""
	@docker images threevn-robotics-runtime:local --format '  built: {{.Repository}}:{{.Tag}}  {{.Size}}'
	@echo ""

# Asserts the robot image carries no simulator and no GPL/LGPL tooling,
# then proves it can actually start the control stack. Small and clean
# but unable to run would be worse than large and working.
runtime-verify: runtime
	@bash docker/verify_runtime.sh


# Asked first, then told. SIGINT lets the controller manager deactivate
# the hardware, and the Feetech interface releases the servos when it is
# deactivated: on the real SO-101 the arm goes limp, which is the
# decided behaviour on stop. A bare -9 skipped that, and left all six
# servos holding their last goal under power -- measured on the
# simulated bus, torque_enable still 1 on every servo after `make stop`.
# Only what is still running after a few seconds gets the -9.
stop: up
	-@$(RUN) "pkill -INT -f 'ros2 laun[c]h' ; \
	          for i in 1 2 3 4 5 6 7 8 9 10; do pgrep -f 'ros2_control_no[d]e' >/dev/null || break; sleep 0.5; done ; \
	          pkill -9 -f 'ros2 laun[c]h' ; pkill -9 -f '[g]z sim' ; \
	          pkill -9 -f 'robot_state_pub[l]isher' ; pkill -9 -f '[r]viz2' ; \
	          pkill -9 -f 'joint_state_pub[l]isher' ; pkill -9 -f 'ros2_control_no[d]e' ; \
	          pkill -9 -f 'parameter_brid[g]e' ; \
	          pkill -9 -f 'foxglove_brid[g]e' ; \
	          pkill -9 -f '/ws/instal[l]/[a-z_]*/lib/' ; sleep 2 ; \
	          pgrep -f '[r]os2 ' >/dev/null || rm -f /dev/shm/fastrtps_* ; \
	          true" 2>/dev/null
	@echo "  stopped"

# Run a scenario against whatever stack is currently up.
scenario: build
	$(RUN_TTY) "ros2 run threevn_control run_scenario $(if $(filter all,$(NAME)),--all,$(NAME))"

clean:
	-$(RUN) "rm -rf /ws/build/* /ws/install/* /ws/log/*"

# `down --volumes` removes the container and the named volumes this
# compose file declares, under whatever project name Compose gave them.
# No volume name is written here on purpose. This target used to remove
# 3vn-robotics_build, _install and _log, which never existed: Compose
# names a project after the folder its file is in, so the volumes are
# docker_build, docker_install and docker_log. The leading `-` hid the
# error, and `make nuke` left the volumes behind.
#
# The build cache is Docker's, not this project's: the prune below
# applies to every project on the machine.
nuke:
	$(COMPOSE) down --volumes
	-docker image rm threevn-robotics-dev:local
	-docker builder prune -f
