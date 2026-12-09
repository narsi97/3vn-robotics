# Perception

## The SO-101's overhead camera

```bash
make sim WORLD=so101_bench    # the arm, the lab's cube, a camera that renders
make camera                   # put the cube on a grid; measure pixels-to-metres
```

The SO-101 has a fixed camera above the bench, looking straight down,
declared in its profile and added by the overlay
([ADR 0006](decisions/0006-so101-overhead-camera.md) says why not the
wrist). `scripts/verify_camera.py` moves the cube to 30 places, finds it
in each picture with the detector below, turns the pixel into a ray with
`/camera/camera_info`, carries the ray into `base_link` with TF, and meets
it with the plane through the cube's centre (`ray_onto_plane()` in
`detector.py`). Measured on 2026-11-30, and again on 2026-12-03 after
the two parts of the error were fitted together rather than one after
the other (`mount.error_shape()`; fitted in turn, part of the constant
leaked into the growing part):

| assumption | median | worst | the same everywhere | growing with distance |
|---|---|---|---|---|
| plane at the cube's centre | 1.3 mm | 2.0 mm | +0.9 mm x, +0.8 mm y | +0.2 mm per 100 mm |
| the same, plus half a pixel | 0.4 mm | 0.9 mm | +0.1 mm x, +0.0 mm y | +0.2 mm per 100 mm |
| plane on the bench, z = 0 | 4.8 mm | 8.2 mm | +0.9 mm x, +0.9 mm y | +2.7 mm per 100 mm |

One pixel is 1.6 mm on the bench. The constant part is half a pixel: a
blob's centre is an average of pixel indices, which put the first
pixel's centre at 0, while the intrinsics put the image centre at 320,
between pixels. The growing part is the height assumption: a ray met
too low lands too far out, by (distance from the point under the
camera) x (height error) / (depth), 2.5 mm per 100 mm for 17.5 mm.
`--shift-px` and `--plane-z` are there to take the error apart.

It renders only in worlds that load `gz-sim-sensors-system`. On a CPU,
with upstream's meshes, that is the expensive part of the simulation;
`empty_bench` does not, and `so101_bench` turns shadows off.

## A real camera over the real arm

```bash
make camera-host-test         # the host tools, on photographs drawn through a known lens
make camera-board             # a checkerboard to print; measure a square with a ruler
make camera-capture           # photograph it (host, webcam)
make camera-calibrate SQUARE_MM=24.6   # intrinsics and distortion, measured
make camera-bridge            # container: frames in, /camera/* out
make camera-send              # host: the webcam (CAMERA=fake: a test pattern)
make camera-mount             # the camera's pose, with the arm as the ruler
```

The simulated camera is exact. A real one is three claims, each labelled
`assumed` until it is measured:

| what | where it lives | measured by |
|---|---|---|
| intrinsics and lens distortion | `threevn_robot_description/config/so101_overhead_camera.yaml`, camera_info_manager's format plus `provenance` | `make camera-calibrate` |
| the mount's pose | the profile's `sensors.camera` `xyz`, `rpy`, `provenance` | `make camera-mount` |
| the arm, which is the ruler | the profile's servo calibration | `find-zero`, first |

**How frames get in.** Docker on macOS cannot hand a USB device to a
container, so the webcam is opened on the host (`scripts/camera_host.py`,
OpenCV in `.venv-host`) and its frames are pushed over TCP to
`camera_bridge` in the container, on port 6570, published on the host's
127.0.0.1 only. The same path on Linux, so there is one way a real camera
reaches ROS and the robot image carries no OpenCV. Frames are raw RGB:
4.6 MB/s at 640 x 480 and 5 Hz is nothing on one machine, and JPEG would
blur the edges a calibration measures. Stamps are taken on arrival in
the container. Do not run the bridge beside a world that renders a
camera: both publish `/camera/image_raw`.

**Calibration.** `calibrate` refuses what would make its numbers
untrustworthy, each rule found by testing it on synthetic photographs
first (`scripts/test_camera_host.py`):

- **Fewer than 12 photographs, or a corner of the picture with no board in it.**
  The picture is split 3 x 3 and every cell needs corners: distortion is
  largest exactly where boards held in the middle never go.
- **A photograph that disagrees with the rest.** One synthetic photograph
  with a single corner found 19 px out moved the image centre by 20 px;
  photographs over 3 times the median error are dropped by name, and the
  fit run again.
- **k3, unless asked for.** With the sixth-power term free, a synthetic lens
  that was fine to its corners came back folding the picture over a few
  pixels inside the corner. Held at zero, the fit agreed with the true lens
  to within the renderer's own error everywhere the boards reached.
- **A lens model that folds the picture anywhere on its edge.**
- It also reports the box the corners reached: outside it the lens model
  is extrapolation (on the synthetic lens, under 1 px inside the box and
  4 to 5 px past it).

`undistort_pixel()` in `camera_model.py` uses Newton's method, not the
fixed-point loop OpenCV's `undistortPoints` runs by default, which does
not converge at the corners of a strongly barrelled lens.

**The mount.** A 1 deg tilt at 0.723 m moves every estimate about 13 mm,
the same everywhere; 10 mm of height costs 1.4 mm per 100 mm from the
point under the camera. `mount.py` solves the optical frame's pose from
(truth, pixel) pairs by Levenberg-Marquardt from the profile's claim, and
reports the tilt and shift from the claim with one standard deviation
each, and the error on each place with that place left out of the fit.
On the real arm the truth is the jaw: close it on the cube and TF gives
the cube's centre from the servos (`PINCH`, from the grasp lesson). The
ruler's limit is about 0.46 mm per servo count at 30 cm, plus backlash.

Rehearsed in Gazebo with `make camera ARGS="--claim-tilt-deg 1 --solve-mount"`:
the claimed pose is tilted 1 deg on purpose, and the solve must undo it.

One trap the tests pin down: analyse a session as if the lens were a
perfect pinhole and the solve does not fail. It bends the pose to soak
up the lens (on the test's lens, 0.7 deg of extra tilt and 9 mm of shift)
and the bench error stays small at that height. A small error does not
prove the pose; calibrate the lens first.

The rest of this page is the 3VN Arm 1 on its mobile base, where
perception was first built.

## The 3VN Arm 1's camera

```bash
make mm-sim WORLD=bench_with_target   # the robot, and a green cube
make perception                       # find it
make perception-verify                # how wrong is the answer
```

The camera frames were created in Phase 1 and left empty on purpose: no
`<sensor>` was emitted, so every headless test avoided paying for
CPU-rendered images it never read. Phase 12 turns the camera on, and the
frame convention those links encode finally does something.

## The detection is arithmetic, not a pipeline

Everything that decides anything lives in
[`detector.py`](../src/threevn_perception/threevn_perception/detector.py):
pure functions over a `(h, w, 3)` uint8 array. No rclpy, no topics, no
simulator. The 30 tests draw their own images and run in under a second.

The ROS node is deliberately thin — subscribe, transform, publish.

This split is not tidiness. Perception is exactly where a swapped axis or
a wrong sign produces output that is plausible in every respect and wrong
by ninety degrees, and a detector you can only exercise by starting
Gazebo and waiting for a frame is a detector nobody tests.

## Why the target is green

The robot's livery is **orange** (`0.90 0.49 0.13`), which in hue terms
sits close enough to red that a red target makes the detector lock onto
the arm — intermittently, as the arm swings through frame, which is the
worst way for a test to fail.

A parametrized test feeds the detector each of the robot's own colours
and the ground, and requires that none of them is detected.

The mask tests **dominance**, not brightness: a channel must exceed the
other two by a margin. A plain threshold on the green channel calls every
specular highlight a target, and a rendered scene is full of them.

## Connectivity matters

Taking the centroid of every masked pixel is the obvious shortcut. With
two objects of the same colour it puts the answer midway between them, on
empty ground, and the result looks like an ordinary detection in every
respect except being of nothing at all. `largest_blob` does an iterative
flood fill and returns the biggest region; a test places two squares and
requires the answer to be the larger one.

## Which frame the image is in

Gazebo points a camera along **+X** of the link carrying it. ROS optical
convention (REP-103) is **+Z forward, +X right, +Y down**. Both are
right, and they are not the same.

That is why `camera_link` and `camera_optical_frame` are separate links
with a fixed joint carrying exactly that rotation — decided in Phase 1,
when it cost one joint. The sensor hangs off `camera_link` so Gazebo's
convention applies to the rendering, and `gz_frame_id` names the
**optical** frame, because that is what the published `Image` and
`CameraInfo` describe.

Naming `camera_link` there instead produces a pipeline that runs,
publishes at the right rate, reports plausible numbers, and sends the arm
to the wrong place.

One consequence that looks like a bug: image `v` increases downward and
optical `+y` is also down, so they share a sign and there is **no flip**.
The code that looks like it forgot one is correct.

## Intrinsics come from the camera, not the config

`fx = (width / 2) / tan(hfov / 2)`. With 640 px and 62°, that is 532.57 —
and the simulator publishes exactly 532.57.

The node still reads `CameraInfo` rather than recomputing from the robot
profile. The profile says what the camera *should* be; `CameraInfo` says
what it *is*. A test asserts the two agree, which is how a resolution
change that never reached the simulator gets noticed.

## How wrong is it?

The cube's true pose is in the world file and the robot has not moved, so
the truth is known exactly:

| axis | detected | true | error |
|---|---|---|---|
| x | +0.370 m | +0.400 m | **−30.2 mm** |
| y | +0.000 m | +0.000 m | +0.3 mm |
| z | −0.012 m | −0.018 m | +5.7 mm |

**Bearing is excellent, range is biased, and they fail for different
reasons.**

The centroid is robust. Sweeping the colour threshold across its usable
band (dominance 20→75) moved the horizontal centroid by **0.00 px**: a
soft edge fades symmetrically, so tightening the threshold removes the
same ring of pixels all the way round.

The **width** is measured at the edge, which is where the ambiguity
lives. Rendered boundary pixels blend into the background, and
segmentation includes roughly 3 px of bleed per side — 74 px measured
against 68 px true. That 6 px is the entire 8% shortfall. Nothing in the
pinhole arithmetic is wrong; its input is.

Because the bleed is an edge effect it stays a few pixels wide as the
target shrinks with distance, so **the proportional range error grows**.
Both properties are pinned by tests.

### The first explanation was wrong

The initial guess was that a cube seen off-axis shows more than one face
and so looks wider. Measuring killed it: the cube is dead ahead of a
camera on the centreline, its silhouette is one face, and the bias is in
the segmented edge. The threshold sweep is what settled it — and it is
in the repo, so the claim can be rechecked rather than believed.

## Known limits, stated rather than hidden

- **Monocular range needs the object's size known in advance.** It works
  for a cube of declared dimensions and not for an arbitrary object. A
  depth camera or a second viewpoint removes the assumption; neither
  exists in this phase.
- **No orientation.** A colour blob carries no rotation. The published
  pose has an identity quaternion, which is *not* a measurement — three
  numbers should not pretend to be six.
- **No sensor noise.** The simulated camera is noiseless, deliberately:
  Phase 12 is about geometry and plumbing, and adding noise now would
  make every test flaky for reasons unrelated to what it checks.
- **Colour thresholding is not object recognition.** It finds a
  saturated hue, and it would find a green mug just as happily. Learning
  what a thing *is* belongs to Phase 14.

## Cost

640×480 RGB at 15 Hz is about 14 MB/s through the bridge, rendered on
**llvmpipe** — CPU, no GPU. The update rate lives in the robot profile
next to a note saying not to raise it without measuring. Nothing
subscribes to the image by default.
