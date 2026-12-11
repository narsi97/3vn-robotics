# Season 1, stages 7 and 8: technical plan

A working note (2026-12-07), not a lesson. It turns sections 2 and 4 of
`seasons-plan.md` (the sorting table, the wrist camera, one prompt, and
the conveyor bonus) into lessons, code, data and an order of work. Facts
about the repo were checked against the tree on 2026-12-07; outside
facts carry a source. Anything not yet measured says so.

## 0. The one thing that comes first

**No real servo has answered this project yet** (`docs/so101.md`): the
profile's zeros and directions are `assumed`, the grasp has only been
tested in Gazebo, and the camera tooling has only seen synthetic data.
Stages 7 and 8 are about real objects in a real gripper, so their
"real" steps can't be written with measured numbers until stage 5's
hardware lessons have run on a physical SO-101. Milestone M0 (section 7)
is that run. Everything in M1–M3 can be built before it, in simulation.

## 1. What already exists, and what is missing

| Need | Exists today | Missing |
|---|---|---|
| A scene with things to sort | Stage 6's `sort` scene: 26 mm blocks, two colours, two trays, keyword parser and DLS solver in `scripts/lab/lab.js` (`makeSorter`, `parsePrompt`); `FEATURES`, `COLOURS`, `SIDES` in `scripts/build_lab.py` | Object classes, bowls, prompts beyond red/blue/left/right; the parser exists only in JavaScript |
| Seeing objects | `threevn_perception/detector.py`: colour blob, `pixel_ray`, `ray_onto_plane`; `camera_model.py`, `mount.py` (PnP, `leave_one_out`), `camera_bridge.py` | A detector with classes, a dataset, a model file, a detections topic |
| Reaching and grasping | `kinematics.solve()` (DLS, `pointing`), `scripts/verify_so101_grasp.py` (holding = jaw stops more than `HOLD_SHARE` = 10% of travel short of closed; lifted = more than 2 cm) | Per-object grasps; the gripper's opening in mm (the profile has `open: 1.4` rad only) |
| Learning and shipping models | `threevn_data` (episode split, manifest), `threevn_ml` (geometric baseline, ridge), `threevn_mlops` (registry, `beats_baseline`, `no_regression`, `feature_contract`, drift, serve) | Any SO-101 dataset or model; stage 6's `datasets`, `beats-geometry`, `mlops`, `serve-and-watch` lessons are `planned` waiting for exactly that |
| Metrics | `threevn_dashboard/otlp_metrics.py`: robot health (`threevn.robot.ready`, `joint_states.age`, …) into the collector, VictoriaMetrics and Grafana | Task metrics: items sorted, wrong bowl, dropped, time per item |
| Simulation | Worlds `so101_bench` (overhead camera, one 35 mm cube), `grasp_bench`; objects moved with `gz service …/set_pose` | Real-object models, bowls, more than one object, a conveyor |
| Cameras | Overhead camera (ADR 0006: fixed, straight down, 640×480, `provenance: assumed`); host calibration with a checkerboard (`camera_host.py`) | A wrist camera; fiducial markers; hand-eye calibration (none anywhere in the tree) |

**A useful overlap:** stage 7 records the first real SO-101 dataset.
That is what stage 6's five planned lessons are waiting for, so building
stage 7 also unblocks stage 6. Section 8, question 6 asks how to order
them.

## 2. Hardware for both stages

| Item | Choice | Why, and source |
|---|---|---|
| Gripper | **The stock SO-101 jaw** for the main path; a parallel gripper as an option | Keep Season 1 simple. The stock jaw opens by angle, not in parallel: about 97° fully open, with a 7.25 mm gap at the tips when closed, from an XLeRobot build report ([build report](https://suyang99-xlerobot-build-reports.static.hf.space/closure.html)). No official opening in mm exists, so **stage 7's first task measures it** and writes `jaw_opening_mm` into the profile as `measured`. Option: the Robonine parallel gripper, 84 mm stroke, one STS3215, about US$50 ([spec](https://raw.githubusercontent.com/roboninecom/SO-ARM100-101-Parallel-Gripper/main/docs/specifications.md)) |
| Wrist camera | **A 32×32 mm USB (UVC) module on the official SO-101 hex-nut wrist mount**, run at 640×480, 30 fps | The mount is in TheRobotStudio's repo under `Optional/`; their guide recommends an InnoMaker 32×32 module and 640×480 at 30 fps ([guide](https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/main/Optional/SO101_Wrist_Cam_Hex-Nut_Mount_32x32_UVC_Module/README.md)). Same resolution as the overhead camera. Field of view and price not published: measured in stage 8 |
| Scene camera | **Whatever the student has**: the laptop's own camera, a phone or a USB webcam (section 2a) | Nothing to buy for stages 6 and 7 |
| Objects | A fixed list the course names, buyable anywhere (section 3) | Reproducible results between students |
| Markers | Printed AprilTags (36h11) and a printed ChArUco board | Section 5 |
| Conveyor (bonus only) | None required; a printed DIY belt as the optional build | Section 6 |

## 2a. Cameras: bring your own

The course is written for **a camera, not a model**. Before any lesson
uses a camera, the student calibrates its lens (`make camera-calibrate`)
and locates it against the arm (`make camera-mount`, the arm as the
ruler); both results are saved with `provenance: measured`. Everything
downstream reads those numbers, so swapping cameras is a recalibration,
never a code change.

| Camera | How the tools reach it | Strengths | What to watch |
|---|---|---|---|
| **Laptop's built-in** (encouraged) | A camera number, usually `CAMERA=0` | Free, always there | Looks forward from the lid, so the table is seen at a slant; tilting the screen moves the camera, so the table markers (stage 8) earn their keep early |
| **Phone** (encouraged) | As a camera the OS offers (on a Mac, an iPhone through Continuity Camera), or a camera app streaming over Wi-Fi: `CAMERA=http://…` or `rtsp://…` | Usually the best optics; can be propped above the table for a near-overhead view | Autofocus and auto-exposure a streaming app may not let the tools turn off; battery and heat; network delay, which matters in the conveyor bonus |
| **USB webcam** (optional) | A camera number | Fixed, cheap, easy to clamp overhead | One more thing to buy |
| **Wrist module** (stage 8 only) | A camera number | Fits the official wrist mount | The one camera that has to be a specific part |

What this asks of the rest of the plan:

- **The tools take any of them.** `camera_host.py --camera` accepts a
  camera number or a stream address (`http://`, `https://`, `rtsp://`)
  since 2026-12-08; it used to take a number only, and `capture` passed
  it to OpenCV as text, which OpenCV reads as a file name.
- **The simulator offers the views students really have.** ADR 0006's
  simulated camera looks straight down, which matches a propped phone or
  a clamped webcam but not a laptop lid. A second preset, a camera low
  and in front of the arm looking down at a slant, makes the simulator
  match a laptop. The student picks the preset closest to their setup.
- **A lesson compares views.** Measured position error and how often
  the arm hides an object, for a slanted laptop view against a
  near-overhead one, so the advice "prop the phone above the table" is
  a measured result, not a rule.
- **Mismatched picture sizes are refused, as now.** A phone stream that
  won't give 640×480 is run at its own size, with the calibration done
  at that size; the tools already refuse a camera whose size differs
  from its calibration.
- **Frames stay on the laptop.** The camera stream into the container
  already listens on the laptop only (port 6570, loopback); a phone's
  Wi-Fi stream is on the student's own network and the lesson says so.

## 3. Stage 7: the sorting table

### The objects

Five object classes and one destination class, chosen to teach
different grasps. **To confirm by measurement** against the jaw (M1):

| Class | Example | What it teaches |
|---|---|---|
| `nut` | M12 hex nut | Small, heavy for its size, metal glare; the jaw closes almost fully, so the 10% holding threshold is wrong for it |
| `bolt` | M8 × 40 mm bolt | Long and thin: the grasp angle has to follow the object's direction |
| `carrot` | A baby carrot | Irregular, soft, varies piece to piece |
| `tomato` | A cherry tomato | Round and fragile: closing until the jaw stalls would crush it |
| `screwdriver` | A small precision screwdriver | Long; must be picked at the handle, not the tip |
| `bowl` | Two or three small plastic bowls | A destination, detected but never grasped |

All of this lives in one data file,
`src/threevn_robot_description/config/so101_table_objects.yaml`: per
class, its size, mass, colour hint for the baseline, grasp rule
(top-down or along the object's axis), closing target and holding
threshold, each value with `provenance`. The lab, Gazebo, the detector's
class list and the parser's vocabulary all read it, and `course-check`
validates it. That keeps the repo's "nothing typed twice" rule.

### The detector

- **Model: YOLOX-Nano or YOLOX-Tiny, exported to ONNX, run with
  onnxruntime on the CPU.** The reason is the licence. This repo is
  Apache-2.0. Ultralytics' YOLO is AGPL-3.0 or a paid licence
  ([repo](https://github.com/ultralytics/ultralytics)). YOLOX is
  Apache-2.0 ([licence](https://github.com/Megvii-BaseDetection/YOLOX/blob/main/LICENSE)):
  YOLOX-Nano is 0.91M parameters at 25.8 mAP (416 px), Tiny 32.8 mAP
  (README). For scale, Ultralytics publishes YOLO11n at 56 ms on CPU
  with ONNX, on an unnamed CPU ([docs](https://docs.ultralytics.com/models/yolo11)).
  No CPU latency is published for YOLOX, so **M3 benchmarks it on a
  modest laptop before any lesson promises a rate**.
- **The rate matters less than it seems.** On a still table, the arm
  looks, then acts; 2 Hz is enough. The simulated camera already runs at
  5 Hz (ADR 0006). Latency only matters in the conveyor bonus.
- **The baseline it must beat:** the existing colour detector
  (`detector.py`), extended to one colour range per class from the
  objects file. The detector is promoted only through
  `threevn_mlops.gates` (`beats_baseline`, `no_regression`), stored in
  the registry like stage 6's models. This is stage 6's practice on a
  real model.
- **Where it runs:** a new ROS node, `threevn_perception/detect_objects.py`,
  subscribed to `/camera/image_raw`, publishing
  `vision_msgs/Detection2DArray` on `/perception/detections`
  (`vision_msgs` is already an `exec_depend` of `threevn_perception`).
  A second step back-projects each detection onto the table plane with
  the existing `ray_onto_plane` and publishes object poses in
  `base_link`.

### The dataset

- **Labels from the arm, not by hand, for training.** In the style of
  `camera_mount.py` (the arm as the ruler): the arm places each object
  at known spots, and its known size projects to a bounding box. In
  Gazebo, ground truth gives the boxes for free.
- **A small hand-labelled test set** of real photographs, never used in
  training, split by episode with `threevn_data` so no layout appears
  on both sides.
- **How many images:** Ultralytics' "best results" guidance is at least
  1,500 images per class ([tips](https://docs.ultralytics.com/yolov5/tutorials/tips_for_best_training_results)),
  a ceiling, not a minimum. Nothing published gives the minimum for six
  classes on a fixed table, so **a lesson measures the learning curve**:
  accuracy against images per class, on the student's own table.
- **Simulated against real:** train on Gazebo images, test on real ones,
  and measure the gap. Then mix in real images and measure again.
- **Training** needs a GPU: Colab or a rented one, as stage 6 already
  says. Inference stays on the laptop.

### Picking and placing

1. Detect everything on the table; match each object to a bowl from the
   prompt's task list (section 4).
2. Per object, the grasp rule from the objects file: top-down for `nut`
   and `tomato`, along the object's long axis for `bolt` and
   `screwdriver` (direction from the principal axis of the detection's
   colour mask), at the handle for `screwdriver`.
3. Reach with `kinematics.solve()` and its `pointing` option, through a
   pre-grasp point above the object.
4. Close to the class's closing target. Check holding with the
   class's own threshold, not one global 10% (a nut and a carrot stop
   the jaw at very different places). Lift and check again.
5. Drop above the bowl's detected centre. Count the outcome.

### Task metrics

A new node, `threevn_control/sort_task.py`, runs the loop above and
publishes each outcome on `/sort/outcome`. `otlp_metrics.py` gains
`threevn.task.items_sorted`, `threevn.task.wrong_bowl`,
`threevn.task.dropped`, `threevn.task.grasp_failed` and
`threevn.task.item_seconds`, with a new Grafana panel beside
`robot-health.json`.

### Simulation and lab

- **Gazebo:** a new world, `so101_table.sdf`: the scene camera from
  `so101_bench` (overhead, plus the laptop preset from section 2a), simple shapes for each class (hex prism, cylinder,
  sphere) sized from the objects file, and bowls. Layouts are randomised
  by moving the models with `set_pose`, as the grasp and camera checks
  already do. **Caveat:** small, light objects are where Gazebo's
  contact is least trustworthy; a grasp that works in Gazebo is a
  hypothesis for the real arm, and the lesson says so.
- **Browser lab:** a new feature, `table` (objects and bowls drawn from
  the objects file, kinematic like `sort`), usable in lessons, not only
  as a finished scene. The `sort` scene's prompt schema generalises
  from `{red: left, blue: right}` to `{class: bowl}`.

### Lessons

| Lesson | What the student does | New code / data | Hardware |
|---|---|---|---|
| `what-the-jaw-can-hold` | Measure the jaw's opening and closing per object; fill the objects file | `so101_table_objects.yaml`, profile `jaw_opening_mm` | Arm, calipers |
| `a-table-in-simulation` | Build the Gazebo table and lab scene from the objects file; tests that both match it | `so101_table.sdf`, lab `table` feature | None |
| `labels-from-the-arm` | Record images; auto-label from known placements and from Gazebo; hand-label the test set | Recorder script, dataset manifest | Arm, camera |
| `a-detector-on-a-laptop` | Train YOLOX on a GPU, export ONNX, benchmark on the laptop, promote it only if it beats the colour baseline | `detect_objects.py`, registry entry | Camera |
| `simulated-and-real` | Train on simulated images, test on real; measure the gap and the learning curve | Evaluation script | Camera |
| `grasp-by-object` | Per-class grasps and holding checks; a negative control per class | `sort_task.py` grasp rules | Arm |
| `the-tables-numbers` | Task metrics through OTLP into Grafana | `otlp_metrics.py` additions, dashboard panel | Arm |

Lessons whose steps need hardware stay `planned` until they have run on
a real arm, as the course already does.

## 4. One prompt (stage 8, but used by stage 7 too)

Three levels, each judged against the one before it on the same
measured task set:

1. **Default: the keyword parser, moved to data.** Today's parser is
   JavaScript in `lab.js`. It becomes a grammar over the objects file's
   vocabulary (class names, synonyms, bowls by name, colour or side),
   implemented twice: Python in a ROS node and JavaScript in the lab.
   One shared file of test prompts with their expected task lists,
   `course/prompts.yaml`, is checked against both. The output is a task
   list like `[{class: nut, bowl: left}]`, checked against what the
   detector sees. Unknown words are refused with a message, as now.
2. **Optional: a small language model in front of the same checker.**
   It turns free text into the same task-list format; anything that
   doesn't validate is refused. This gives looser language without
   handing motion to a model. It runs locally or through an API, at the
   student's choice, and is labelled as a language model.
3. **Stretch: a learned policy end to end.** SmolVLA or ACT, trained on
   demonstrations from the leader arm (`leader.py` exists; stage 6's
   `leader-and-follower` lesson). Published numbers to set
   expectations:
   - **Data and training:** LeRobot recommends about 50 episodes, says
     25 performed poorly, and fine-tuning SmolVLA for 20k steps takes
     about 4 h on one A100 ([docs](https://huggingface.co/docs/lerobot/smolvla)).
   - **On a laptop CPU:** SmolVLA is reported "rather slow", pausing
     for each action chunk ([discussion](https://huggingface.co/papers/2506.01844)).
     ACT is about 100 ms per inference on a 2021 MacBook Pro
     ([blog](https://huggingface.co/blog/async-robot-inference)).
   - **On sorting:** SmolVLA's paper reports SO-100 sorting at 70%
     against ACT's 25% ([paper](https://arxiv.org/html/2506.01844v1)).

   The learned policy is promoted only if it beats the scripted pipeline
   on the capstone's task set.

   **Started early (2026-12-10), at the user's request.** The path chosen:
   ACT first, trained and run on the laptop (Apple-silicon GPU), then
   SmolVLA on the same data, trained on a rented GPU and run on the
   laptop. No leader arm: demonstrations are given by moving the limp
   follower by hand. LeRobot (0.7.1, in its own `.venv-policy`) supplies
   the models and the dataset format only; the arm is driven through
   `pick_place.py`'s bus code, never LeRobot's SO-101 driver, which keeps
   a calibration of its own and writes it to the servos. Tooling:
   `scripts/policy_arm.py` (`make policy`, `policy-terminal`,
   `policy-train`, `policy-test`), taught first in stage 6's
   `learn-from-demonstration`, which stays planned until it has run on
   the real arm. Stage 8 reuses it with the sorting task and the
   prompt. Checked 2026-12-10: pi0.5 (4B, Gemma terms) and GR00T N1.7
   (3B, NVIDIA Open Model License) need a large NVIDIA GPU, so they are
   at most a cloud bonus, not the laptop path.

**Safety envelope** for every level: only known classes and bowls, only
inside the surveyed table area (section 5), the existing speed cap and
hold-on-fault gate, and a refusal that says which rule a prompt broke.

## 5. Stage 8: eyes on the arm, any table

### The wrist camera in the profile

ADR 0006 already anticipated it: a wrist camera "added to the profile,
not a replacement". A new decision record, ADR 0007, adds
`sensors.wrist_camera` to the profile: a camera link on the wrist with
the mount offset taken from the printed mount's CAD (`assumed`), until
hand-eye calibration replaces it with a measured one. Gazebo gets a
second camera sensor. ADR 0006 measured what one camera costs to
render; the second one is measured the same way and may run at a lower
rate.

### Hand-eye calibration

- **Target:** a printed ChArUco board. `camera_host.py` already prints a
  checkerboard; it gains a ChArUco board. OpenCV 4.7 replaced the old
  ArUco functions with `cv.aruco.ArucoDetector` and `CharucoDetector`
  ([deprecations](https://docs.opencv.org/4.7.0/da/d58/deprecated.html)),
  so `.venv-host` pins `opencv-python>=4.7` (it is unpinned in the
  Makefile today).
- **Collecting:** a script drives the arm through 15–25 poses from an FK
  sweep, chosen so the wrist rotates about at least two non-parallel
  axes (a uniqueness condition for hand-eye,
  [TUM](https://campar.in.tum.de/Chair/HandEyeCalibration)). At each
  pose it saves the image and `base_link → gripper` from TF.
- **Solving, twice.** On the host, OpenCV's `calibrateHandEye` with all
  five methods (Tsai, Park, Horaud, Andreff, Daniilidis). In the
  container, a numpy implementation of Tsai and Park in
  `threevn_perception/handeye.py`, so the perception package stays free
  of OpenCV as it is today. The two must agree: the same idea as stage
  2's two independent parsers. When the five OpenCV methods disagree
  with each other, the data is the problem, and the lesson shows that.
- **Checking:** `leave_one_out` (already in `mount.py`) for the
  residuals, then a touch test: the camera finds a board corner, the arm
  moves the jaw tip to it, and the gap is measured in mm. No published
  accuracy exists for an SO-101 ([forum thread](https://forum.opencv.org/t/eye-to-hand-calibration-using-lerobot/24195)
  reports only reprojection error), so the number is the lesson's
  result. Servo backlash will likely dominate it.
- **The scene camera too.** The same code in its eye-to-hand form
  replaces the scene camera's assumed mount with a measured one,
  next to `camera_mount.py`'s existing method. Two methods, one answer.

### Placed anywhere

- **Markers:** three or four AprilTags (family 36h11, which OpenCV's
  ArUco module reads) at the table's corners, or one printed board.
  AprilTag shows slightly better pose accuracy and fewer false
  detections than ArUco in published comparisons
  ([survey](https://arxiv.org/pdf/1908.01450)); no study at 640×480 and
  0.3–0.6 m was found. **Size, estimated, not sourced:** at 0.6 m a 60°
  camera sees about 0.7 m, about 0.9 px per mm, so a 50–80 mm tag spans
  45–70 px. M6 measures it.
- **On startup:** the arm moves the wrist camera through a few survey
  poses, sees the tags, and through the hand-eye result estimates
  `base_link → table`, published as a `table` frame and saved with
  `provenance: measured` and the date. Bowl positions and the table
  plane height come from it.
- **Designed failure:** if the tags' residuals exceed a threshold, or
  fewer than two tags are seen, the arm refuses to run and says why.
  Moving the arm to another table means running the survey again, not
  recalibrating the camera.

### Scene camera or wrist: the evaluation

One fixed test set: 20 layouts of the five classes and the bowls,
photographed and saved, plus 10 full sorting runs per setup. Three
setups:

| Setup | How it works |
|---|---|
| Scene camera only | As in stage 7, with whichever camera the student uses |
| Wrist only | Survey poses to find objects, then approach and correct from the wrist view just before the grasp |
| Both | The scene camera finds, the wrist corrects |

Measured for each: detection recall per class, position error in mm
(against the touch probe), how often the arm hides the object during
approach, sorting success, and minutes to recalibrate after moving the
arm. The result is a table with `provenance: measured`; "both" is an
allowed answer.

### Lessons

| Lesson | What the student does | New code / data | Hardware |
|---|---|---|---|
| `a-camera-on-the-wrist` | Mount it, add it to the profile and Gazebo, measure the render cost | ADR 0007, profile `sensors.wrist_camera`, Gazebo sensor | Wrist camera |
| `hand-and-eye` | Collect poses, solve five ways and in numpy, touch-test in mm | `handeye.py`, collection script, ChArUco board | Arm, wrist camera, printed board |
| `any-table` | Tags, startup survey, `table` frame, refuse when unsure | Survey node | Arm, printed tags |
| `scene-or-wrist` | Run the test set three ways; write the table | Evaluation script | Both cameras |
| `words-to-tasks` | The shared grammar, test prompts, safety envelope; optional language model | `course/prompts.yaml`, parser node, lab parser from data | None, then arm |
| `a-learned-policy` (stretch) | Demonstrations, SmolVLA or ACT on a rented GPU, judged against the scripted pipeline | LeRobot training config | Arm, leader arm, GPU |
| Capstone | New table, unmeasured placement, 10 runs from one prompt each, measured success | Capstone protocol | Everything |

### The capstone as a business job

Added 2026-12-11 for `docs/for-small-businesses.md`. It changes none of
the choices above: same objects, detector, prompt path and metrics. It
says how the capstone's result reads to a small business deciding
whether the arm can take on a real job.

**The job.** *Kitting*: put the parts for one job into one bin. A kit
is, for example, two `nut`, two `bolt` and one `screwdriver`, taken
from a mixed tray and placed in a named `bowl`, which stands in for a
bin. The prompt is the order: "two nuts, two bolts and a screwdriver in
the left bowl". `carrot` and `tomato` stay in the course's object list
for what they teach about grasping; they are not part of the kit.

**What a business would ask for, from the same run.** Everything below
comes from the outcomes `sort_task.py` already publishes on
`/sort/outcome` (sorted, wrong bowl, dropped, grasp failed, seconds per
item). Kit-level figures are worked out from them, not measured
separately.

| Measure | What it means for the job | From |
|---|---|---|
| Item success rate | Share of items that end in the right bin, undamaged | `items_sorted` over all attempts |
| **Kit success rate** | Share of kits that are complete and correct. A kit with one wrong part is a wrong kit, so this is lower than the item rate | Outcomes grouped by run |
| Seconds per item, and per kit | Typical and slowest, so a business can plan around the slow ones | `item_seconds` |
| Good kits per hour | 3,600 ÷ seconds per kit × kit success rate | Derived |
| Interventions per hour | How often a person has to step in: a dropped part, a refusal, a stop on a fault | Failures and refusals |
| Failures by cause | Missed grasp, dropped, wrong bin, refused, stopped itself, with counts | Outcome kinds |
| Minutes to restart after moving the arm | The re-survey (`any-table`), timed | Survey log |
| Confidence | The success rates with a 95% interval: 10 runs leaves it wide, and the report says how many runs a target rate would need | Derived |

**Acceptance is decided before the run.** The business (or the
student, playing one) writes down the kit success rate and kits per
hour it would accept, and what a failure costs it, before the 10 runs.
The report then says pass or fail against those, with the interval,
rather than choosing a threshold afterwards.

**Not yet:** every value here waits on stages 7 and 8 running on the
real arm (M5 and M7). The first real figures are the single-object
20-trial pick-and-place run with `scripts/pick_place.py`; the business page
leaves its blanks marked `planned` until then.

## 6. Bonus: the conveyor belt demo

- **Gazebo:** gz-sim ships a conveyor example, `examples/worlds/conveyor.sdf`,
  using the TrackController system; a `gz.msgs.Double` on
  `/model/conveyor/link/base_link/track_cmd_vel` sets the speed
  ([example](https://raw.githubusercontent.com/gazebosim/gz-sim/gz-sim8/examples/worlds/conveyor.sdf)).
  A scaled-down copy goes in front of the arm in `so101_belt.sdf`, its
  speed bridged to ROS with `ros_gz_bridge`. **To verify in M8:** the
  claim that this needs the DART physics engine, and the exact bridge
  message mapping.
- **Lab:** a kinematic belt; objects move at a set speed.
- **What it teaches:** track each object across frames, estimate its
  velocity, predict where it will be after the measured latency
  (exposure, transfer, detector, solver, motion), and grasp ahead of
  it. Here the detector's rate on the laptop finally matters.
- **A real belt (optional):** commercial kits sized for small arms cost
  US$595 or more (the Dobot kit; [listing](https://robotlab.com/store/conveyor-belt-kit-for-robotic-arm)).
  A printed DIY belt ([example](https://makerworld.com/models/1886671))
  with one geared motor is the realistic route. Its speed is measured
  by the camera, not trusted from the motor.

## 7. Order of work

| Milestone | Work | Needs the real arm? |
|---|---|---|
| **M0** | Stage 5's hardware lessons run on a real SO-101: zeros, directions, a real grasp, the real camera; numbers set to `measured` | Yes |
| **M1** | Objects file and jaw measurements; `course-check` validates the file | Measurements only |
| **M2** | Gazebo `so101_table` world, lab `table` feature, the parser as data with shared test prompts (Python and JS) | No |
| **M3** | Detector pipeline on Gazebo images, ONNX benchmark on a modest laptop, the colour baseline per class | No |
| **M4** | Real images, auto-labelling, hand-labelled test set, training, promotion through the gates | Yes |
| **M5** | Pick-and-place loop, per-class grasps, task metrics and dashboard | Yes |
| **M6** | Wrist camera in profile and Gazebo, hand-eye (OpenCV and numpy), tags and the startup survey | Partly |
| **M7** | The scene-or-wrist evaluation, the capstone protocol | Yes |
| **M8** | Conveyor bonus | No (real belt optional) |

M2 and M3 can start now and run beside M0.

## 8. Decisions needed

1. **Detector licence.** YOLOX (Apache-2.0, matches the repo) is
   proposed over Ultralytics YOLO (AGPL-3.0), at some cost in accuracy
   and convenience.
2. **Gripper.** The stock jaw (proposed) or the parallel gripper as the
   course default.
3. **Object list.** The five classes in section 3, or others the
   student can buy anywhere.
4. **Dataset format for the stretch policy.** Decided 2026-12-10:
   LeRobot's dataset format (v3) directly, so its training and viewing
   tools read it as it is. The manifest and episode split of the
   `datasets` lesson are still to be added on top of it.
5. **The optional language-model layer.** In the course, or left out to
   keep Season 1 simpler.
6. **Stage 6 and stage 7 order.** Stage 7 produces the first SO-101
   dataset that stage 6's five planned lessons need. Either keep the
   order and point those lessons at stage 7's data, or move them after
   stage 7.
7. **A camera in the browser.** Decided 2026-12-08: `camera=(self)`.
   The Lab page has a Real camera panel that shows whichever camera the
   student picks, in the page only (nothing is sent or recorded). The
   host tools (`camera_host.py`) remain the path into ROS.
8. **Testing the JavaScript parser.** CI has no Node today. Either add
   Node to CI for the lab parser's tests, or generate the lab's parser
   tables from the same data and test only the Python side.
