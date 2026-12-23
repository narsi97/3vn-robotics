#!/usr/bin/env python3
# Copyright 2026 3VN Systems
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Show the real SO-101 a task by hand, train an open model on it, and let
the model do the task, slowly, from the Mac.

    make policy-setup                      LeRobot 0.7.1 into .venv-policy (once, about 1.3 GB)
    make policy CMD=check                  read-only: arm, limits, dataset, model, bus speed
    make policy-terminal CMD=record TASK='put the cube in the bowl'
                                           show it: you move the limp arm, ~50 times
    make policy-terminal CMD=record TASK='...' WRIST_CAMERA=1
                                           the same, with a second camera on the wrist
    make policy-import NAME=teleop-blocks  episodes the browser lab recorded (a controller driving
                                           the arm) into datasets/policy/<NAME>
    make policy-train                      train ACT on the Mac's GPU (MPS)
    make policy-train ARGS="--cameras front"   the same demonstrations, the front camera only
    make policy-terminal CMD=watch         the model runs, the arm stays limp: what it would do
    make policy-terminal CMD=run           the model drives the arm, slowly, after you type go
    make policy-terminal CMD=run ARGS=--ensemble   the same, ACT's plans blended every frame: smoother

The camera modes run in Terminal.app, as pick_place's do: on macOS only an
app the user gave camera permission can open the camera.

The pieces
----------
* The arm is pick_place's `Arm`: the same bus code, calibration, speed cap,
  stored-limit checks and hold-on-trouble that already moved this arm.
  LeRobot is used only for its models and its dataset format; its own
  SO-101 driver never touches the servos (it keeps a calibration of its
  own and would write it into the servos' memory).
* A demonstration is an episode in LeRobot's dataset format (v3), in
  datasets/policy/<name>/: the joints in degrees and each camera's
  picture, 30 times a second. With no leader arm, the action at each frame
  is where your hand had the arm one frame later.
* The cameras: `front` (--camera, the laptop's or one looking at the
  table) always, and `wrist` (--wrist-camera, the 32x32 module on the
  wrist mount) if you give one. A dataset keeps the cameras it was started
  with. Fit the wrist camera before recording: a camera cannot be added to
  demonstrations afterwards, but one can be left out of training
  (--cameras front), which is how the two are compared on the same
  demonstrations.
* The model is any LeRobot checkpoint that reads `observation.state` (six
  joints) and one or both of `observation.images.front` and
  `observation.images.wrist`, and writes six joint targets: ACT trained
  here, or SmolVLA trained on a rented GPU from the same data. The model
  says which cameras watch and run open.

What it will not do
-------------------
* Move in `watch`, or in `record` (the arm is limp; you move it).
* Move in `run` before you type `go`, faster than --speed (0.25 rad/s by
  default, never over pick_place's 0.5), outside the joint limits below,
  or with the jaw tip below the table (--floor-mm).
* Keep pushing: a joint that falls behind, a stalled joint, a sagging
  supply or a servo's error flag holds the arm where it is.

Joint limits, narrowest wins: the URDF's (less a margin), a range map made
with the calibration in use, the profile's measured stops of fitted parts
(the table clamp) less a margin, and your own in datasets/policy/limits.yaml
(degrees, like the Lab page's Joints panel `limits`).
"""

import argparse
import csv
import datetime
import io
import json
import math
import os
import pathlib
import select
import shutil
import subprocess
import sys
import threading
import time

import numpy as np
import yaml

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'arm'))
import keep_clear  # noqa: E402  (the wrist camera mount kept clear of the arm)
import pick_place as pp  # noqa: E402  (Arm, the prompts, check, show_state, arm_with_go)
import so101_bus as bus  # noqa: E402  (the bus, the speed cap and every stop)

DATASETS = ROOT / 'datasets/policy'
USER_LIMITS = DATASETS / 'limits.yaml'
RUNS = DATASETS / 'runs'
LOG_PATH = DATASETS / 'session.log'
#: Which servo zeros a dataset's degrees went through, {joint: [zero_count,
#: direction]}: in a dataset's meta/, and beside a model (its
#: pretrained_model folder). Degrees are counts through the zeros in use
#: when they were written, so when a zero is put right they are out by the
#: change: wrist_roll 2089 -> 1105 on 2026-12-16 put every demonstration
#: before it 86.5 deg out, and a model trained on them would turn the real
#: wrist that far from what it was shown. A dataset is written, trained on
#: and converted (`rezero`) only through the profile's zeros; a model
#: trained through others is not run.
ZEROS = 'zeros.json'
# Where the browser lab's Arm panel writes its episodes (the person picks
# the folder; the panel says to pick this one), one folder a dataset name.
INCOMING = DATASETS / 'incoming'
TELEOP_FORMAT = '3vn-teleop/2'
# /1, before 2026-12-14 evening: a folder of jpgs per camera, which Chrome
# saved at 90 pictures a minute. /2: one <camera>.jpgs file per
# camera, the pictures end to end, sizes in episode.json's frame_bytes.
TELEOP_FORMATS = ('3vn-teleop/1', TELEOP_FORMAT)
IMPORTED = 'imported'          # written into an episode folder once it is in a dataset

FPS = 30
WIDTH, HEIGHT = 320, 240     # what is stored and what the model sees: small enough to train on a Mac
CAMERAS = ('front', 'wrist')  # every camera a dataset may have, in this order
IMAGE_PREFIX = 'observation.images.'
IMAGE = IMAGE_PREFIX + 'front'
CAMERA_LOW = 0.5             # a camera giving under this share of FPS repeats pictures: worth a redo
STATE, ACTION = 'observation.state', 'action'
ROBOT_TYPE = 'so101_follower'
EPISODE_SECONDS = 30         # an episode stops by itself after this
SPEED = 0.25                 # rad/s: the run's default cap, half of pick_place's
FLOOR_MM = 3.0               # the jaw tip is never sent below this over the table
SLOW_FRAME = 2.5             # a gap of this many frame periods in an episode is a stutter
LOW_RATE = 0.9               # an episode below this share of FPS is offered for a redo
STILL_DEG = 5.0              # an episode where no joint moves this far is empty (Enter pressed twice)
REPORT_EVERY = 0.5           # s between lines in watch and run

_log = None


def say(text=''):
    bus.say(text)


def stamp():
    return datetime.datetime.now().strftime('%Y-%m-%d_%H%M%S')


# ------------------------------------------------------------ units and limits

def joint_names(arm):
    return list(arm.names)


def feature_names(names):
    """LeRobot's names for the joints: `shoulder_pan.pos`, ... in the profile's order."""
    return [f'{n}.pos' for n in names]


def to_deg(q, names):
    return np.array([math.degrees(q[n]) for n in names], dtype=np.float32)


def from_deg(values, names):
    return {n: math.radians(float(v)) for n, v in zip(names, values)}


def profile_zeros(cal, names=None):
    """{joint: [zero_count, direction]} of the calibration `cal` (a profile's `joints`)."""
    return {n: [int(cal[n]['zero_count']), int(cal[n]['direction'])] for n in (names or cal)}


def read_zeros(path):
    """The zeros a zeros.json at `path` names ({joint: [zero_count, direction]}), or None."""
    import json  # noqa: PLC0415
    path = pathlib.Path(path)
    if not path.exists():
        return None
    return {n: [int(z), int(d)] for n, (z, d) in json.loads(path.read_text())['zeros'].items()}


def write_zeros(path, zeros, note=None):
    import json  # noqa: PLC0415
    doc = {'what': 'the servo zeros these degrees went through, joint: [zero_count, direction] '
                   '(skills/policy/policy_arm.py, ZEROS)', 'zeros': zeros}
    if note:
        doc['note'] = note
    pathlib.Path(path).write_text(json.dumps(doc, indent=1) + '\n')


def zeros_apart(have, want):
    """Where `have` differs from the profile's `want`, said for people; [] if they agree."""
    def one(z):
        return 'none' if z is None else f'{z[0]}' + ('' if z[1] == 1 else ' direction -1')
    return [f'{n} {one(have.get(n))} there, {one(want[n])} in the profile'
            for n in want if have.get(n) != want[n]]


def read_user_limits(path=None):
    """{joint: (lo, hi)} in radians from the user's limits file (degrees), or {}."""
    path = path or USER_LIMITS
    if not path.exists():
        return {}
    data = yaml.safe_load(path.read_text()) or {}
    limits = {}
    for n, ends in data.items():
        if not (isinstance(ends, (list, tuple)) and len(ends) == 2):
            raise ValueError(f'{path.name}: {n} needs [from, to] in degrees, got {ends!r}')
        lo, hi = sorted(math.radians(float(e)) for e in ends)
        limits[n] = (lo, hi)
    return limits


def joint_limits(arm, profile, user):
    """
    {joint: (lo, hi, why)} radians: the narrowest of the arm's own (URDF less
    a margin, narrowed by a range map that fits the calibration), each fitted
    part's measured stops less pick_place's SETUP_MARGIN, and the user's.
    `why` names where each end came from ('yours / clamp stop').
    """
    out = {n: [arm.lower[n], arm.upper[n], 'URDF', 'URDF'] for n in arm.names}
    for n, (lo, hi, source) in arm.setup_limits.items():
        if math.isclose(arm.lower[n], lo):
            out[n][2] = f'range map {source}'
        if math.isclose(arm.upper[n], hi):
            out[n][3] = f'range map {source}'

    def narrow(n, lo, hi, why):
        if lo > out[n][0]:
            out[n][0], out[n][2] = lo, why
        if hi < out[n][1]:
            out[n][1], out[n][3] = hi, why
    for part, spec in (profile.get('fitted') or {}).items():
        for n, ends in ((spec.get('measured') or {}).get('stops') or {}).items():
            if n in out:
                narrow(n, ends[0] + bus.SETUP_MARGIN, ends[1] - bus.SETUP_MARGIN, f'{part} stop')
    for n, (lo, hi) in user.items():
        if n not in out:
            raise ValueError(f'{USER_LIMITS.name}: no joint called {n} (joints: {", ".join(out)})')
        narrow(n, lo, hi, 'yours')
    limits = {}
    for n, (lo, hi, why_lo, why_hi) in out.items():
        why = why_lo if why_lo == why_hi else f'{why_lo} / {why_hi}'
        if lo >= hi:
            raise ValueError(f'{n}: the limits leave no room ({math.degrees(lo):+.1f} to '
                             f'{math.degrees(hi):+.1f} deg, from {why})')
        limits[n] = (lo, hi, why)
    return limits


def say_limits(limits):
    for n, (lo, hi, why) in limits.items():
        say(f'  {n:14s} {math.degrees(lo):+7.1f} .. {math.degrees(hi):+7.1f} deg   ({why})')


# ------------------------------------------------------------ the camera

class LatestFrame:
    """
    The camera read in a thread of its own, keeping only the newest frame,
    so the 30-a-second loop never waits on the camera: it takes what is
    there. Frames are RGB, WIDTH x HEIGHT.
    """

    def __init__(self, capture, width=WIDTH, height=HEIGHT):
        import cv2  # noqa: PLC0415
        self.cv2, self.capture = cv2, capture
        self.size = (width, height)
        self.frame, self.count, self.error = None, 0, None
        self.lock = threading.Lock()
        self.running = True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    @classmethod
    def open(cls, index):
        camera_host = bus.load('camera_host', ROOT / 'vision/camera_host.py')
        return cls(camera_host.open_camera(index, 640, 480, autofocus=True))

    def _loop(self):
        while self.running:
            ok, bgr = self.capture.read()
            if not ok:
                self.error = 'the camera stopped giving pictures'
                return
            rgb = self.cv2.cvtColor(self.cv2.resize(bgr, self.size, interpolation=self.cv2.INTER_AREA),
                                    self.cv2.COLOR_BGR2RGB)
            with self.lock:
                self.frame, self.count = rgb, self.count + 1

    def get(self, timeout=5.0):
        """The newest frame (waits for the first)."""
        t0 = time.monotonic()
        while True:
            if self.error:
                raise RuntimeError(self.error)
            with self.lock:
                if self.frame is not None:
                    return self.frame
            if time.monotonic() - t0 > timeout:
                raise RuntimeError(f'no picture from the camera in {timeout:.0f} s')
            time.sleep(0.01)

    def save(self, path):
        self.cv2.imwrite(str(path), self.cv2.cvtColor(self.get(), self.cv2.COLOR_RGB2BGR))

    def close(self):
        self.running = False
        self.thread.join(timeout=1)
        self.capture.release()


def image_key(camera):
    return IMAGE_PREFIX + camera


class Cameras:
    """
    The cameras by name ('front', 'wrist'), each a LatestFrame, read together:
    get() is {name: newest RGB frame}. Each keeps its own thread, so the two
    pictures of a frame are the newest of each, at most a frame apart.
    """

    def __init__(self, cams):
        self.cams = dict(cams)

    @classmethod
    def open(cls, sources):
        """`sources` {name: camera number}; any already opened are closed if one fails."""
        opened = {}
        try:
            for name, index in sources.items():
                say(f'  {name} camera: {index}')
                opened[name] = LatestFrame.open(index)
        except BaseException:
            for cam in opened.values():
                cam.close()
            raise
        return cls(opened)

    @property
    def names(self):
        return list(self.cams)

    def get(self):
        return {name: cam.get() for name, cam in self.cams.items()}

    def counts(self):
        """{name: pictures the camera has given so far}: their rate shows a camera that stalls."""
        return {name: getattr(cam, 'count', 0) for name, cam in self.cams.items()}

    def save(self, folder):
        """camera.jpg (front) and camera-wrist.jpg: what each camera sees, to check by eye."""
        for name, cam in self.cams.items():
            cam.save(folder / ('camera.jpg' if name == 'front' else f'camera-{name}.jpg'))

    def close(self):
        for cam in self.cams.values():
            cam.close()


def camera_sources(args, wanted=None):
    """
    {name: camera number} to open: front always, wrist if --wrist-camera.
    `wanted` (a model's cameras) narrows it, and must all be given.
    """
    given = {'front': args.camera}
    if getattr(args, 'wrist_camera', None) is not None:
        if args.wrist_camera == args.camera:
            raise SystemExit(f'--wrist-camera {args.wrist_camera} is the front camera too: '
                             'give each its own number')
        given['wrist'] = args.wrist_camera
    if wanted is None:
        return given
    missing = [c for c in wanted if c not in given]
    if missing:
        raise SystemExit(f'the model reads the {" and ".join(missing)} camera, and none was given: '
                         'add WRIST_CAMERA=<number> (or --wrist-camera)')
    unused = [c for c in given if c not in wanted]
    if unused:
        say(f'  the model does not read the {" or ".join(unused)} camera: not opening it')
    return {c: given[c] for c in wanted}


def camera_rates(before, after, seconds):
    """{name: pictures a second} between two Cameras.counts()."""
    return {n: (after[n] - before.get(n, 0)) / seconds if seconds > 0 else 0.0 for n in after}


# ------------------------------------------------------------ demonstrations

def features(names, cameras=('front',), width=WIDTH, height=HEIGHT):
    """The dataset's features: LeRobot's names, so its tools and models read it as they are."""
    joints = feature_names(names)
    out = {
        STATE: {'dtype': 'float32', 'shape': (len(joints),), 'names': joints},
        ACTION: {'dtype': 'float32', 'shape': (len(joints),), 'names': joints},
    }
    for cam in cameras:
        if cam not in CAMERAS:
            raise ValueError(f'camera {cam!r}: one of {", ".join(CAMERAS)}')
        out[image_key(cam)] = {'dtype': 'video', 'shape': (height, width, 3),
                               'names': ['height', 'width', 'channels']}
    return out


def recorded_cameras(feats):
    """The cameras a dataset's or a model's features hold, in CAMERAS order."""
    have = [k[len(IMAGE_PREFIX):] for k in feats if k.startswith(IMAGE_PREFIX)]
    unknown = [c for c in have if c not in CAMERAS]
    if unknown:
        raise RuntimeError(f'camera {", ".join(unknown)}: this script knows {", ".join(CAMERAS)}')
    return [c for c in CAMERAS if c in have]


def open_dataset(name, names, fps=FPS, cameras=('front',), zeros=None):
    """
    The demonstrations dataset datasets/policy/<name>, created or carried on,
    its degrees through `zeros` (the profile's, ZEROS): carried on only if
    it says it was written through the same.
    """
    from lerobot.datasets.lerobot_dataset import LeRobotDataset  # noqa: PLC0415
    root = DATASETS / name
    repo_id = f'local/{name}'
    if (root / 'meta/info.json').exists():
        if zeros is not None:
            had = read_zeros(root / 'meta' / ZEROS)
            if had is None:
                raise RuntimeError(
                    f'{root} does not say which servo zeros its degrees went through (meta/{ZEROS}). '
                    f'If the profile\'s, as they are now: policy_arm.py rezero --name {name} '
                    '--recorded profile. Or use another --name.')
            apart = zeros_apart(had, zeros)
            if apart:
                raise RuntimeError(f'{root} was written through other servo zeros ({"; ".join(apart)}): '
                                   f'convert it first (policy_arm.py rezero --name {name}), or use '
                                   'another --name.')
        ds = LeRobotDataset.resume(repo_id, root=root)
        had = recorded_cameras(ds.meta.features)
        if had != list(cameras):
            ds.finalize()
            hint = ('add WRIST_CAMERA=<number>' if 'wrist' in had
                    else 'leave out the wrist camera, or use another --name')
            raise RuntimeError(f'{root} was recorded with the {" and ".join(had)} camera(s), '
                               f'not {" and ".join(cameras)}: {hint}')
        want = features(names, cameras)
        for key, spec in want.items():
            got = ds.meta.features.get(key) or {}
            if list(got.get('shape', ())) != list(spec['shape']) or got.get('names') != spec['names']:
                ds.finalize()
                raise RuntimeError(f'{root} was recorded with another {key} ({got.get("shape")}, '
                                   f'{got.get("names")}): use another --name')
        if ds.meta.fps != fps:
            ds.finalize()
            raise RuntimeError(f'{root} was recorded at {ds.meta.fps} fps, not {fps}: use another --name')
        return ds
    ds = LeRobotDataset.create(repo_id, fps, features(names, cameras), root=root,
                               robot_type=ROBOT_TYPE, use_videos=True)
    if zeros is not None:
        write_zeros(root / 'meta' / ZEROS, zeros)
    return ds


def record_episode(read_state, read_frame, stop, fps=FPS, seconds=EPISODE_SECONDS, clock=None):
    """
    Sample the limp arm and the cameras `fps` times a second until `stop()`
    or `seconds`. Returns (rows, report): rows of (state in degrees, the
    cameras' RGB frames {name: frame}), report with the frames, seconds,
    rate and longest gap.
    """
    clock = time if clock is None else clock     # looked up now, so a test's stand-in for time is used
    rows, times = [], []
    t0 = clock.monotonic()
    k = 0
    while True:
        times.append(clock.monotonic())
        rows.append((read_state(), read_frame()))
        k += 1
        if stop() or k >= seconds * fps:
            break
        delay = t0 + k / fps - clock.monotonic()
        if delay > 0:
            clock.sleep(delay)
        else:
            t0 -= delay          # late: the schedule moves, frames are never bunched up
    span = times[-1] - times[0] if len(times) > 1 else 0.0
    gaps = np.diff(times) if len(times) > 1 else np.zeros(1)
    states = np.asarray([r[0] for r in rows], dtype=np.float64)
    report = {'frames': len(rows), 'seconds': span,
              'rate': (len(rows) - 1) / span if span > 0 else 0.0,
              'longest_gap': float(gaps.max()),
              'moved': float(np.ptp(states, axis=0).max()) if states.size else 0.0}
    return rows, report


def episode_frames(rows, task):
    """
    Dataset frames from an episode's rows. With no leader arm the action is
    where the hand had the arm next: frame k's action is frame k+1's state
    (the last frame's, its own).
    """
    frames = []
    for k, (state, images) in enumerate(rows):
        nxt = rows[min(k + 1, len(rows) - 1)][0]
        frame = {STATE: np.asarray(state, dtype=np.float32),
                 ACTION: np.asarray(nxt, dtype=np.float32), 'task': task}
        for cam, image in images.items():
            frame[image_key(cam)] = image
        frames.append(frame)
    return frames


# ------------------------------------------------------------ the browser's episodes

def teleop_episodes(folder):
    """The browser's whole, not yet imported episodes in `folder`, oldest first.

    episode.json is written last, so a folder without it was never finished."""
    folder = pathlib.Path(folder)
    return sorted(p for p in folder.glob('episode-*')
                  if (p / 'episode.json').is_file() and not (p / IMPORTED).exists())


def read_teleop_meta(path, names, cal):
    """An episode's episode.json, checked against this profile."""
    path = pathlib.Path(path)
    meta = json.loads((path / 'episode.json').read_text())
    if meta.get('format') not in TELEOP_FORMATS:
        raise ValueError(f'{path.name}: format {meta.get("format")!r}, not one of {TELEOP_FORMATS}')
    if list(meta.get('joints') or []) != list(names):
        raise ValueError(f'{path.name}: joints {meta.get("joints")}, not this profile\'s {list(names)}')
    ids = [cal[n]['id'] for n in names]
    if list(meta.get('ids') or []) != ids:
        raise ValueError(f'{path.name}: servo ids {meta.get("ids")}, not this profile\'s {ids}')
    cams = list(meta.get('cameras') or [])
    if not cams or cams[0] != 'front' or any(c not in CAMERAS for c in cams):
        raise ValueError(f'{path.name}: cameras {cams}: front, and perhaps wrist')
    return meta


def teleop_pictures(path, meta, cam):
    """One camera's pictures, as things PIL opens: files (/1) or bytes (/2)."""
    path = pathlib.Path(path)
    if meta.get('format') == '3vn-teleop/1':
        return sorted((path / cam).glob('*.jpg'))
    sizes = list((meta.get('frame_bytes') or {}).get(cam) or [])
    data = (path / f'{cam}.jpgs').read_bytes()
    if sum(sizes) != len(data):
        raise ValueError(f'{path.name}: {cam}.jpgs is {len(data)} bytes, its pictures add up to {sum(sizes)}')
    out, at = [], 0
    for n in sizes:
        out.append(io.BytesIO(data[at:at + n]))
        at += n
    return out


def on_the_clock(times, fps):
    """
    Which sample to use for each tick of a steady fps clock: the nearest one
    in time. The page samples when the serial line lets it, 38 ms apart or
    140, and a dataset says frame k is at k / fps; taken one for one, a
    60 s episode would play back in 46. A late sample is used twice, a
    crowded one skipped; its state, action and pictures stay together.
    """
    if not times:
        return []
    picks, j = [], 0
    # + 0.01 of a frame: the times are written to 0.1 ms, so 4 frames reads 3.999.
    for k in range(int((times[-1] - times[0]) * fps + 0.01) + 1):
        want = times[0] + k / fps
        while j + 1 < len(times) and abs(times[j + 1] - want) <= abs(times[j] - want):
            j += 1
        picks.append(j)
    return picks


def teleop_frames(path, meta, names, cal, task, width=WIDTH, height=HEIGHT):
    """
    Dataset frames from a browser episode, one at a time. The state is where
    each servo was, the action where the page told it to go, both in servo
    counts on disk and turned here into the profile's degrees, through the
    profile's calibration: the same numbers the terminal recorder and a run
    use. Unlike a hand-guided episode, the action is a real command.
    """
    from PIL import Image  # noqa: PLC0415  (LeRobot brings Pillow)
    path = pathlib.Path(path)
    with (path / 'samples.csv').open(newline='') as f:
        rows = list(csv.reader(f))
    want = ['t'] + [f'{n}.state' for n in names] + [f'{n}.goal' for n in names]
    if rows[0] != want:
        raise ValueError(f'{path.name}: samples.csv columns {rows[0]}, not {want}')
    rows = rows[1:]
    if len(rows) != meta.get('samples'):
        raise ValueError(f'{path.name}: {len(rows)} samples, episode.json says {meta.get("samples")}')
    pictures = {cam: teleop_pictures(path, meta, cam) for cam in meta['cameras']}
    for cam, pics in pictures.items():
        if len(pics) != len(rows):
            raise ValueError(f'{path.name}: {len(pics)} {cam} pictures for {len(rows)} samples')
    times = [float(r[0]) for r in rows]
    if any(b < a for a, b in zip(times, times[1:])):
        raise ValueError(f'{path.name}: its times go backwards (a page from before 2026-12-14): record it again')
    picks = on_the_clock(times, meta.get('fps') or FPS)
    k = len(names)
    deg = lambda counts: np.array([math.degrees(bus.rad_of(cal[n], int(c)))  # noqa: E731
                                   for n, c in zip(names, counts)], dtype=np.float32)
    for i in picks:
        row = rows[i]
        frame = {STATE: deg(row[1:1 + k]), ACTION: deg(row[1 + k:1 + 2 * k]), 'task': task}
        for cam in meta['cameras']:
            image = Image.open(pictures[cam][i]).convert('RGB')
            if image.size != (width, height):
                image = image.resize((width, height))
            frame[image_key(cam)] = np.asarray(image)
        yield frame


def mode_import(args):
    """The browser lab's recorded episodes into datasets/policy/<name>."""
    profile = bus.load_profile()
    names = list(profile['arm']['joints']) + [profile['gripper']['joint']]
    cal = profile['joints']
    source = pathlib.Path(args.source) if args.source else INCOMING / args.name
    episodes = teleop_episodes(source)
    if not episodes:
        say(f'  nothing to import in {source}: no finished episode that is not in a dataset yet')
        return 0
    metas = [read_teleop_meta(p, names, cal) for p in episodes]
    cams = metas[0]['cameras']
    for p, meta in zip(episodes, metas):
        if meta['cameras'] != cams:
            raise SystemExit(f'{p.name} has the {" and ".join(meta["cameras"])} camera(s), the first episode '
                             f'{" and ".join(cams)}: one dataset keeps one set of cameras')
        if meta.get('fps') != args.fps:
            raise SystemExit(f'{p.name} was recorded at {meta.get("fps")} a second, not {args.fps}')
        if not (meta.get('task') or args.task):
            raise SystemExit(f'{p.name} says no task: give one with TASK=...')
    ds = open_dataset(args.name, names, args.fps, cams, profile_zeros(cal, names))
    done = 0
    try:
        have = ds.meta.total_episodes
        say(f'  {len(episodes)} episode(s) from {source} into {DATASETS / args.name} '
            f'({have} there already); cameras: {", ".join(cams)}')
        for p, meta in zip(episodes, metas):
            frames = 0
            for frame in teleop_frames(p, meta, names, cal, meta.get('task') or args.task):
                ds.add_frame(frame)
                frames += 1
            ds.save_episode()
            (p / IMPORTED).write_text(f'{args.name} {stamp()}\n')
            done += 1
            say(f'  {p.name}: {meta["samples"]} samples -> {frames} frames at {FPS} a second, '
                f'{meta["seconds"]:.1f} s, "{meta.get("task") or args.task}"')
    finally:
        ds.finalize()
    say(f'\n  {done} episode(s) imported, {have + done} in {args.name}. Train it with '
        f'make policy-train ARGS="--name {args.name}"')
    return 0


def episode_problem(report, fps=FPS):
    """Why an episode is worth redoing, or None."""
    if report['frames'] < fps:
        return f'only {report["frames"]} frames: under a second'
    if report.get('moved', STILL_DEG) < STILL_DEG:
        return (f'no joint moved more than {report["moved"]:.1f} deg: an empty episode '
                '(Enter pressed twice at the start?)')
    if report['rate'] < LOW_RATE * fps:
        return f'recorded at {report["rate"]:.1f} a second, not {fps}'
    if report['longest_gap'] > SLOW_FRAME / fps:
        return f'a {report["longest_gap"] * 1000:.0f} ms gap (the bus or the Mac stalled)'
    for cam, rate in (report.get('cameras') or {}).items():
        if rate < CAMERA_LOW * fps:
            return (f'the {cam} camera gave {rate:.1f} pictures a second, not {fps}: '
                    'its picture repeats (too dark, or two cameras on one USB port?)')
    return None


def enter_pressed():
    """True once Enter was pressed in the terminal (non-blocking)."""
    ready, _, _ = select.select([sys.stdin], [], [], 0)
    if ready:
        sys.stdin.readline()
        return True
    return False


def make_limp(arm):
    """The arm must be limp to be moved by hand: release it (asking first) if it holds."""
    if any(arm.torque_state().values()):
        say('  The arm is holding (torque on). It has to be limp for you to move it.')
        arm.armed = True
        arm.goal = arm.positions()
        if not arm.release():
            raise RuntimeError('the arm is still holding: not recording')


def mode_record(arm, args):
    names = joint_names(arm)
    make_limp(arm)
    sources = camera_sources(args)
    camera = Cameras.open(sources)
    ds = None
    try:
        ds = open_dataset(args.name, names, args.fps, list(sources), profile_zeros(arm.cal, names))
        have = ds.meta.total_episodes
        say(f'\n  dataset {DATASETS / args.name}: {have} episode(s) so far; task: "{args.task}"; '
            f'cameras: {", ".join(sources)}')
        say('  Each episode: put the things where they start, press Enter, do the task by moving')
        say('  the limp arm (hold it by the upper arm and forearm, keep your hand out of the')
        say(f'  picture where you can), press Enter when done. At most {args.seconds} s each.')
        if 'wrist' in sources:
            say('  The wrist camera sees whatever holds the wrist: hold the forearm, behind the')
            say('  camera, so your fingers are not in its picture (the model never sees them in a run).')
        say(f'  Aim for about 50. What the cameras see is saved to {DATASETS.relative_to(ROOT)}/camera*.jpg.')
        camera.save(DATASETS)
        kept = 0
        while True:
            answer = pp.ask(f'Episode {have + kept + 1}: Enter to start, q to finish:')
            if answer == 'q':
                break
            say('  recording... Enter to stop')
            counts = camera.counts()
            rows, report = record_episode(lambda: to_deg(arm.positions(), names), camera.get,
                                          enter_pressed, args.fps, args.seconds)
            report['cameras'] = camera_rates(counts, camera.counts(), report['seconds'])
            camera.save(DATASETS)
            say(f'  {report["frames"]} frames in {report["seconds"]:.1f} s ({report["rate"]:.1f} a second, '
                f'longest gap {report["longest_gap"] * 1000:.0f} ms); pictures a second: '
                + ', '.join(f'{c} {r:.0f}' for c, r in report['cameras'].items()))
            problem = episode_problem(report, args.fps)
            if problem:
                # An empty or broken episode teaches the model to stand still:
                # here Enter, the key pressed out of habit, throws it away.
                say(f'  WARN  {problem}: worth doing again')
                answer = pp.ask('Enter throws it away, k keeps it anyway, q throws it away and finishes:')
                answer = 'q' if answer == 'q' else ('' if answer == 'k' else 'r')
            else:
                answer = pp.ask('Enter keeps it, r throws it away, q throws it away and finishes:')
            if answer in ('r', 'q'):
                say('  thrown away')
                if answer == 'q':
                    break
                continue
            for frame in episode_frames(rows, args.task):
                ds.add_frame(frame)
            ds.save_episode()
            kept += 1
            say(f'  kept: {have + kept} episode(s) in the dataset')
        say(f'\n  {kept} new episode(s), {have + kept} in all.')
    finally:
        camera.close()
        if ds is not None:
            ds.finalize()


# ------------------------------------------------------------ training

POLICIES = ('act', 'smolvla')


def latest_model(name=None):
    """
    The newest checkpoint under datasets/policy/runs/ (of dataset `name`, if
    given), or None. A run is <dataset>-<policy>-<date>, so `cube` never
    picks a run of `cube-front`.
    """
    found = []
    for p in RUNS.glob('*/checkpoints/last/pretrained_model'):
        run = p.parent.parent.parent.name
        if name is None or any(run.startswith(f'{name}-{pol}-') for pol in POLICIES):
            found.append(p)
    found.sort(key=lambda p: p.stat().st_mtime)
    return found[-1] if found else None


#: Measured 2026-12-10 on the user's M1 (8 GB): ACT, batch 8, 320x240, 3.3 s a step.
MAC_STEPS = 8000             # about 7 hours: an overnight run
GPU_STEPS = 20000            # LeRobot's usual; ACT on one cloud GPU takes about an hour or two


def train_command(name, policy='act', steps=GPU_STEPS, batch=8, device='mps', out=None, here=True):
    """
    The lerobot-train command that trains `policy` on datasets/policy/<name>.
    `here=False` writes it for another machine: paths relative to the repo.
    """
    out = out or RUNS / f'{name}-{policy}-{stamp()}'
    exe = ROOT / '.venv-policy/bin/lerobot-train' if here else 'lerobot-train'
    root = DATASETS / name if here else (DATASETS / name).relative_to(ROOT)
    cmd = [str(exe),
           f'--dataset.repo_id=local/{name}', f'--dataset.root={root}',
           f'--output_dir={out}', f'--job_name={name}-{policy}',
           f'--batch_size={batch}', f'--steps={steps}', f'--save_freq={max(1000, steps // 4)}',
           '--policy.push_to_hub=false', f'--policy.device={device}']
    if device == 'mps':
        cmd.append('--num_workers=0')    # with workers, training on macOS hung (2026-12-10)
    if policy == 'act':
        cmd.append('--policy.type=act')
    elif policy == 'smolvla':
        cmd.append('--policy.path=lerobot/smolvla_base')
    else:
        raise ValueError(f'policy {policy!r}: act or smolvla')
    return cmd, out


def dataset_cameras(name):
    """The cameras datasets/policy/<name> was recorded with."""
    import json  # noqa: PLC0415
    info = json.loads((DATASETS / name / 'meta/info.json').read_text())
    return recorded_cameras(info.get('features') or {})


def episode_count(name):
    import json  # noqa: PLC0415
    return json.loads((DATASETS / name / 'meta/info.json').read_text()).get('total_episodes', 0)


def camera_subset(name, keep):
    """
    datasets/policy/<name>-<keep...>: the same demonstrations with only the
    `keep` cameras, made with LeRobot's own dataset tool (remade when the
    source has more episodes). Returns the new dataset's name.
    """
    had = dataset_cameras(name)
    unknown = [c for c in keep if c not in had]
    if unknown:
        sys.exit(f'{name} has no {" or ".join(unknown)} camera (it has {", ".join(had)})')
    drop = [c for c in had if c not in keep]
    if not drop:
        return name
    sub = f'{name}-{"-".join(keep)}'
    root = DATASETS / sub
    zeros = read_zeros(DATASETS / name / 'meta' / ZEROS)
    if (root / 'meta/info.json').exists() and episode_count(sub) == episode_count(name) \
            and read_zeros(root / 'meta' / ZEROS) == zeros:
        say(f'  using {sub}: {name} without the {" and ".join(drop)} camera')
        return sub
    from lerobot.datasets.dataset_tools import remove_feature  # noqa: PLC0415
    from lerobot.datasets.lerobot_dataset import LeRobotDataset  # noqa: PLC0415
    if root.exists():
        shutil.rmtree(root)
    say(f'  making {sub}: {name} without the {" and ".join(drop)} camera')
    remove_feature(LeRobotDataset(f'local/{name}', root=DATASETS / name),
                   [image_key(c) for c in drop], output_dir=root, repo_id=f'local/{sub}')
    if zeros is not None:
        write_zeros(root / 'meta' / ZEROS, zeros)
    return sub


def best_device():
    """
    What this machine trains and runs a model on: an NVIDIA GPU (cuda), an
    Apple-silicon one (mps), or else the CPU. Without torch, the CPU.
    """
    try:
        import torch  # noqa: PLC0415
    except ImportError:
        return 'cpu'
    if torch.cuda.is_available():
        return 'cuda'
    mps = getattr(torch.backends, 'mps', None)
    if mps is not None and mps.is_available():
        return 'mps'
    return 'cpu'


def mode_train(args):
    if not (DATASETS / args.name / 'meta/info.json').exists():
        sys.exit(f'No dataset at {DATASETS / args.name}: record some first (CMD=record).')
    if args.cameras:
        keep = [c.strip() for c in args.cameras.split(',') if c.strip()]
        source, args.name = args.name, camera_subset(args.name, keep)
        if args.name != source:
            say(f'  watch and run this model with ARGS="--name {args.name}"')
    say(f'  cameras: {", ".join(dataset_cameras(args.name))}')
    profile = bus.load_profile()
    names = list(profile['arm']['joints']) + [profile['gripper']['joint']]
    want = profile_zeros(profile['joints'], names)
    zeros = read_zeros(DATASETS / args.name / 'meta' / ZEROS)
    if zeros is None:
        say(f'  WARN  {args.name} does not say which servo zeros its degrees went through '
            f'(meta/{ZEROS}); through any but the profile\'s, the model turns the arm wrong. If they '
            f'were the profile\'s: policy_arm.py rezero --name {args.name} --recorded profile')
    elif zeros_apart(zeros, want):
        sys.exit(f'{args.name} was written through other servo zeros '
                 f'({"; ".join(zeros_apart(zeros, want))}): convert it first, '
                 f'policy_arm.py rezero --name {args.name}')
    here = best_device()
    device = args.device or here
    # Train here unless the device asked for is not on this machine, or the
    # policy is SmolVLA and there is no NVIDIA GPU: then say what to run there.
    if (device != 'cpu' and device != here) or (args.policy == 'smolvla' and device != 'cuda'):
        batch = 64 if args.policy == 'smolvla' else args.batch
        cmd, _ = train_command(args.name, args.policy, args.steps or GPU_STEPS, batch, 'cuda',
                               out=f'outputs/{args.name}-{args.policy}', here=False)
        if args.policy == 'smolvla':
            say('  SmolVLA is too big to train without an NVIDIA GPU: LeRobot says about 4 h on one')
            say('  A100 for 20,000 steps.')
        say(f'  On a machine with an NVIDIA GPU (a rented one, or Colab): copy the folder')
        say(f'  {(DATASETS / args.name).relative_to(ROOT)} there, at the same path,')
        say(f'  pip install "lerobot[smolvla,dataset,training]==0.7.1", and run:')
        say('\n    ' + ' '.join(cmd))
        say(f'\n  Then copy outputs/{args.name}-{args.policy}/checkpoints/last/pretrained_model back')
        say(f'  into datasets/policy/runs/{args.name}-{args.policy}-<date>/checkpoints/last/,')
        say(f'  and {(DATASETS / args.name / "meta" / ZEROS).relative_to(ROOT)} into that pretrained_model')
        say('  folder: it says which servo zeros the model was trained through.')
        return 0
    steps = args.steps or (GPU_STEPS if device == 'cuda' else MAC_STEPS)
    cmd, out = train_command(args.name, args.policy, steps, args.batch, device)
    say(f'  training {args.policy} on {args.name} on {device} for {steps} steps, '
        f'into {out.relative_to(ROOT)}')
    if device == 'cpu':
        say('  No GPU here: on the CPU this will be very slow. A rented GPU is the faster road.')
    if device == 'mps':
        cams = len(dataset_cameras(args.name))
        say(f'  On this Mac a step took 3.3 s with one camera: about {steps * 3.3 / 3600:.0f} h'
            f'{"; with " + str(cams) + " cameras it is slower (not measured yet)" if cams > 1 else ""}.')
        say('  Leave it plugged in; a checkpoint is saved every quarter, so stopping early still')
        say('  leaves one.')
    say('  ' + ' '.join(cmd))
    code = subprocess.call(cmd)
    if zeros is not None:
        for model in pathlib.Path(out).glob('checkpoints/*/pretrained_model'):
            write_zeros(model / ZEROS, zeros)
    return code


# ------------------------------------------------------------ the model

ENSEMBLE = 0.01             # ACT's temporal ensembling weight, the ACT paper's


class Model:
    """
    A LeRobot checkpoint: reset(), then act(state in degrees, {camera: RGB
    frame}, task) -> degrees. `cameras` are the ones it reads.

    `ensemble` (ACT only): predict a new plan every frame and blend the
    overlapping ones (temporal ensembling, weight exp(-ensemble * age)),
    instead of playing each 100-frame plan to its end. Smoother: the first
    stacking model, run plan by plan, shook where one plan met the next
    (2026-12-13). Costs a prediction a frame (about 20 ms on the M1).
    """

    def __init__(self, path, device, ensemble=None):
        import torch  # noqa: PLC0415
        from lerobot.common.control_utils import predict_action  # noqa: PLC0415
        from lerobot.configs.policies import PreTrainedConfig  # noqa: PLC0415
        from lerobot.policies.factory import get_policy_class, make_pre_post_processors  # noqa: PLC0415
        self.path = pathlib.Path(path)
        cfg = PreTrainedConfig.from_pretrained(self.path)
        cfg.pretrained_path = self.path
        cfg.device = device
        inputs = cfg.input_features or {}
        self.cameras = recorded_cameras(inputs)
        if STATE not in inputs or not self.cameras:
            raise RuntimeError(f'{self.path} does not read the joints and a camera: '
                               'it was not trained on this setup')
        self.type = cfg.type
        if ensemble is not None:
            if cfg.type != 'act':
                raise RuntimeError(f'--ensemble is for ACT models; this one is {cfg.type}')
            cfg.temporal_ensemble_coeff = ensemble
            cfg.n_action_steps = 1          # LeRobot's rule for ensembling
        self.policy = get_policy_class(cfg.type).from_pretrained(self.path, config=cfg)
        self.policy.to(device).eval()
        self.pre, self.post = make_pre_post_processors(
            cfg, pretrained_path=self.path,
            preprocessor_overrides={'device_processor': {'device': device}})
        self.device = torch.device(device)
        self._predict = predict_action

    def reset(self):
        self.policy.reset()

    def act(self, state, frames, task):
        obs = {STATE: np.asarray(state, dtype=np.float32)}
        for cam in self.cameras:
            obs[image_key(cam)] = frames[cam]
        action = self._predict(obs,
                               self.policy, self.device, self.pre, self.post, use_amp=False,
                               task=task, robot_type=ROBOT_TYPE)
        return np.asarray(action.detach().cpu().numpy(), dtype=np.float32).reshape(-1)


def dataset_task(name):
    """The task the dataset was recorded with (its first), or None."""
    import pandas as pd  # noqa: PLC0415
    path = DATASETS / name / 'meta/tasks.parquet'
    if not path.exists():
        return None
    tasks = pd.read_parquet(path)
    return str(tasks.index[0]) if len(tasks) else None


class Driver:
    """
    The model's targets to the arm, one tick at a time: clipped to the
    limits, kept off the table, kept clear of the arm itself where a fitted
    part says so (`clear`, a keep_clear.KeepClear: the wrist camera mount),
    moved at most `speed` rad/s from the last goal, and watched as
    pick_place's moves are (lag, stall, supply, flags). With `live=False`
    it works out the same goals and sends nothing.
    """

    def __init__(self, arm, limits, speed, floor_m, fps, live, clear=None):
        self.arm, self.limits, self.fps, self.live = arm, limits, fps, live
        self.step = speed / fps
        self.floor = floor_m
        self.goal = dict(arm.goal) if live else arm.positions()
        self.clipped, self.floored, self.ticks = set(), 0, 0
        self.clear, self.kept_clear, self.near = clear, 0, {}
        self.goal_hits = clear.hits(self.goal) if clear else 0
        self.watch = bus.Watch(arm)

    @property
    def peak_lag(self):
        return self.watch.peak_lag

    def target(self, wanted):
        """Where the arm is sent this tick, from where the model wants it."""
        goal = {}
        for n in self.arm.names:
            lo, hi, _why = self.limits[n]
            w = min(max(wanted[n], lo), hi)
            if w != wanted[n]:
                self.clipped.add(n)
            d = max(-self.step, min(self.step, w - self.goal[n]))
            goal[n] = self.goal[n] + d
        if self.arm.tool_at(goal)[2] < self.floor and \
                self.arm.tool_at(goal)[2] < self.arm.tool_at(self.goal)[2]:
            self.floored += 1          # no lower than the floor: the arm joints keep their goal
            for n in self.arm.arm_joints:
                goal[n] = self.goal[n]
        if self.clear:
            # Closer in to the arm itself than the last goal: the last goal.
            # A goal already in contact can still be left.
            near = self.clear.touching(goal)
            hits = sum(near.values())
            if hits > 0 and hits > self.goal_hits:
                self.kept_clear += 1
                self.near = near
                goal = dict(self.goal)
            else:
                self.goal_hits = hits
        return goal

    def tick(self, wanted):
        goal = self.target(wanted)
        self.ticks += 1
        if self.live:
            self.arm.send(goal)
            self.arm.goal = goal
            self.arm.holding = False
        self.goal = goal
        return goal

    def check(self, states):
        """pick_place's in-move checks on one reading (so101_bus.Watch); holds and raises on trouble."""
        self.watch.check(states, self.goal)


def drive(arm, model, camera, args, live):
    """The model's loop, `args.seconds` long: watch (live False) or run (live True)."""
    names = joint_names(arm)
    limits = joint_limits(arm, arm.profile, read_user_limits())
    driver = Driver(arm, limits, args.speed, args.floor_mm / 1000, args.fps, live,
                    clear=keep_clear_rule(arm.profile))
    # The first prediction warms the GPU up (0.7 to 1.1 s on the M1 with MPS,
    # about 20 ms after, measured 2026-12-13): made here, before the timed
    # loop, so a run does not start a second behind and stop itself.
    model.reset()
    model.act(to_deg(arm.positions(), names), camera.get(), args.task)
    model.reset()
    task = args.task
    t0 = time.monotonic()
    last_report, k, slowest = t0, 0, 0.0
    while time.monotonic() - t0 < args.seconds:
        states = arm.states()
        if live:
            driver.check(states)
        q = {n: arm.to_rad(n, s['count']) for n, s in states.items()}
        t_model = time.monotonic()
        wanted = from_deg(model.act(to_deg(q, names), camera.get(), task), names)
        slowest = max(slowest, time.monotonic() - t_model)
        goal = driver.tick(wanted)
        k += 1
        now = time.monotonic()
        if now - last_report >= REPORT_EVERY:
            last_report = now
            far = max(names, key=lambda n: abs(wanted[n] - q[n]))
            x, y, z = arm.tool_at(goal)
            say(f'  {now - t0:5.1f} s  {"sent" if live else "would send"} jaw tip x {x * 1000:+4.0f} '
                f'y {y * 1000:+4.0f} z {z * 1000:+4.0f} mm; furthest from the model: {far} '
                f'{math.degrees(wanted[far] - q[far]):+.0f} deg')
        delay = t0 + k / args.fps - time.monotonic()
        if delay > 0:
            time.sleep(delay)
        elif delay < -bus.LATE_STOP and live:
            # A late tick only slows the arm (each tick moves at most speed/fps),
            # but a loop this late is not watching the arm: stop.
            arm.hold()
            raise RuntimeError(f'the loop fell {-delay:.1f} s behind (the model is too slow at '
                               f'{args.fps} a second?). Holding where it is.')
        elif delay < 0:
            t0 -= delay
    say(f'\n  {k} ticks in {time.monotonic() - t0:.1f} s; slowest model step '
        f'{slowest * 1000:.0f} ms; most behind its goal: {math.degrees(driver.peak_lag):.1f} deg')
    if driver.clipped:
        say(f'  the model asked past the limits of: {", ".join(sorted(driver.clipped))} (held at the limit)')
    if driver.floored:
        say(f'  the model asked for the jaw below the floor {driver.floored} time(s) (held above it)')
    if driver.kept_clear:
        say(f'  the model asked {driver.kept_clear} time(s) for the {driver.clear.title.lower()} to come '
            f'too near the {" and ".join(map(keep_clear.plain, driver.near))} (held short)')
    return driver


def keep_clear_rule(profile):
    """The profile's keep_clear rule (the wrist camera mount's), or None; exits if it cannot be built."""
    try:
        return keep_clear.KeepClear.from_profile(profile)
    except FileNotFoundError as error:
        sys.exit(f'The profile fits a part that must keep clear of the arm, but {error.filename} is '
                 f'missing: make so101-fetch fetches it.')


def load_model(args, cal=None):
    path = pathlib.Path(args.model) if args.model else latest_model(args.name)
    if path is None or not path.exists():
        sys.exit(f'No model found{" at " + str(path) if path else ""}: train one (make policy-train) '
                 'or give --model.')
    say(f'  model {path}')
    cal = cal or bus.load_profile()['joints']
    zeros = read_zeros(path / ZEROS)
    if zeros is None:
        say(f'  WARN  the model does not say which servo zeros it was trained through ({ZEROS}): '
            'trained before 2026-12-16, or copied back without it')
    else:
        apart = zeros_apart(zeros, profile_zeros(cal, [n for n in zeros if n in cal]))
        apart += [f'{n} not in the profile' for n in zeros if n not in cal]
        if apart:
            sys.exit(f'This model was trained through other servo zeros ({"; ".join(apart)}): it would '
                     'turn the arm wrong. Train it again on its dataset converted (policy_arm.py '
                     'rezero), then run the new one.')
    args.device = args.device or best_device()
    model = Model(path, args.device, ensemble=args.ensemble)
    say(f'  a {model.type} policy, on {args.device}, reading the {" and ".join(model.cameras)} camera(s)'
        + (f'; plans blended every frame (ensemble {args.ensemble})' if args.ensemble is not None else ''))
    if not args.task:
        args.task = dataset_task(args.name) or ''
    if args.task:
        say(f'  task: "{args.task}"')
    return model


def mode_watch(arm, args):
    """The model runs on the live camera and joints; nothing is sent to the arm."""
    model = load_model(args, arm.cal)
    camera = Cameras.open(camera_sources(args, model.cameras))
    try:
        say('\n  WATCH: the arm will not move. Put the things where an episode starts.')
        say('  Each line is where the model would send the jaw. Ctrl-C stops.')
        drive(arm, model, camera, args, live=False)
    finally:
        camera.close()


def mode_run(arm, args):
    if args.speed > bus.SPEED:
        sys.exit(f'--speed {args.speed} is over pick_place\'s {bus.SPEED} rad/s cap')
    model = load_model(args, arm.cal)
    camera = Cameras.open(camera_sources(args, model.cameras))
    try:
        limits = joint_limits(arm, arm.profile, read_user_limits())
        say('\n  Limits for this run:')
        say_limits(limits)
        clear = keep_clear_rule(arm.profile)
        if clear:
            say(f'  and the {clear.title.lower()} kept {clear.cell * 1000:g} mm clear of the '
                f'{", ".join(keep_clear.plain(n) for n in clear.of)}')
        say(f'\n  RUN: the model drives the arm for {args.seconds:.0f} s at most '
            f'{args.speed:.2f} rad/s. A hand on the power switch.')
        q0 = pp.show_state(arm)
        pp.arm_with_go(arm, q0)
        drive(arm, model, camera, args, live=True)
        arm.hold()
    finally:
        camera.close()


def mode_check(arm, args):
    pp.mode_check(arm, args)
    t0 = time.monotonic()
    for _ in range(10):
        arm.states()
    ms = (time.monotonic() - t0) * 100
    say(f'  one full read of the arm: {ms:.0f} ms (a {args.fps}-a-second loop has {1000 / args.fps:.0f} ms)')
    say('\n  Joint limits for the model (narrowest wins):')
    say_limits(joint_limits(arm, arm.profile, read_user_limits()))
    info = DATASETS / args.name / 'meta/info.json'
    if info.exists():
        import json  # noqa: PLC0415
        meta = json.loads(info.read_text())
        say(f'\n  dataset {args.name}: {meta["total_episodes"]} episodes, {meta["total_frames"]} frames '
            f'at {meta["fps"]} fps, cameras: {", ".join(recorded_cameras(meta.get("features") or {}))}')
    else:
        say(f'\n  dataset {args.name}: none yet (CMD=record)')
    model = latest_model(args.name)
    say(f'  model: {model.relative_to(ROOT) if model else "none yet (make policy-train)"}')


def mode_rezero(args):
    """
    datasets/policy/<name>'s degrees, written through other servo zeros,
    turned into the profile's: what putting a zero right needs. A joint
    whose zero moved by n counts is shifted by n counts' worth, in the state
    and the action of every frame and in the statistics LeRobot keeps of
    them (std and count do not move). The direction must be the same. The
    files changed are copied to datasets/policy/.before-rezero first.
    """
    import json  # noqa: PLC0415
    import pyarrow  # noqa: PLC0415
    import pyarrow.parquet as pq  # noqa: PLC0415
    profile = bus.load_profile()
    names = list(profile['arm']['joints']) + [profile['gripper']['joint']]
    want = profile_zeros(profile['joints'], names)
    root = DATASETS / args.name
    if not (root / 'meta/info.json').exists():
        sys.exit(f'No dataset at {root}')
    have = read_zeros(root / 'meta' / ZEROS)
    if have is None:
        if not args.recorded:
            sys.exit(f'{args.name} does not say which servo zeros its degrees went through. Say it: '
                     '--recorded profile (the profile\'s, as they are now), or --recorded '
                     'wrist_roll=2089 (each one that was not the profile\'s).')
        have = {n: list(z) for n, z in want.items()}
        if args.recorded != 'profile':
            for part in args.recorded.split(','):
                n, _, count = part.partition('=')
                if n.strip() not in want or not count.strip().isdigit():
                    sys.exit(f'--recorded {args.recorded!r}: joint=count, joints {", ".join(want)}')
                have[n.strip()][0] = int(count)
    elif args.recorded:
        sys.exit(f'{args.name} says which zeros it went through already (meta/{ZEROS}); --recorded '
                 'is for a dataset that does not')
    moved = [n for n in want if have.get(n) != want[n]]
    if not moved:
        write_zeros(root / 'meta' / ZEROS, want)
        say(f'  {args.name} is through the profile\'s zeros: nothing to convert (meta/{ZEROS} says so)')
        return 0
    bad = [n for n in moved if n not in have or have[n][1] != want[n][1]]
    if bad:
        sys.exit(f'{", ".join(bad)}: the direction changed, or the dataset has no zero for it; '
                 'only a moved zero can be converted')
    info = json.loads((root / 'meta/info.json').read_text())
    shift = {}
    for key in (STATE, ACTION):
        joints = [f.split('.')[0] for f in info['features'][key]['names']]
        # count = z_old + d q_old  and  q_new = d (count - z_new):  q_new = q_old + d (z_old - z_new)
        shift[key] = np.array([math.degrees(want[n][1] * (have[n][0] - want[n][0]) * bus.RAD_PER_COUNT)
                               if n in moved else 0.0 for n in joints])
    files = sorted(root.glob('data/**/*.parquet')) + sorted(root.glob('meta/episodes/**/*.parquet')) \
        + [root / 'meta/stats.json'] + ([root / 'meta' / ZEROS] if (root / 'meta' / ZEROS).exists() else [])
    backup = DATASETS / '.before-rezero' / f'{args.name}-{stamp()}'
    for f in files:
        (backup / f.relative_to(root)).parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(f, backup / f.relative_to(root))

    def shifted(column, by):
        """A column of fixed-size or variable lists of numbers, `by` added along each list."""
        column = column.combine_chunks() if hasattr(column, 'combine_chunks') else column
        values = column.flatten().to_numpy(zero_copy_only=False).reshape(len(column), len(by))
        values = (values + by).astype(values.dtype)
        flat = pyarrow.array(values.ravel(), type=column.type.value_type)
        if pyarrow.types.is_fixed_size_list(column.type):
            return pyarrow.FixedSizeListArray.from_arrays(flat, len(by))
        offsets = pyarrow.array(np.arange(len(column) + 1, dtype=np.int32) * len(by))
        return pyarrow.ListArray.from_arrays(offsets, flat).cast(column.type)

    frames = 0
    for f in sorted(root.glob('data/**/*.parquet')):
        table = pq.read_table(f)
        for key in (STATE, ACTION):
            i = table.schema.get_field_index(key)
            table = table.set_column(i, table.schema.field(i), shifted(table.column(key), shift[key]))
        pq.write_table(table, f)
        frames += table.num_rows
    for f in sorted(root.glob('meta/episodes/**/*.parquet')):
        table = pq.read_table(f)
        for i, field in enumerate(table.schema):
            parts = field.name.split('/')
            if len(parts) == 3 and parts[0] == 'stats' and parts[1] in shift \
                    and parts[2] not in ('std', 'count'):
                table = table.set_column(i, field, shifted(table.column(i), shift[parts[1]]))
        pq.write_table(table, f)
    stats = json.loads((root / 'meta/stats.json').read_text())
    for key in (STATE, ACTION):
        for stat, value in stats[key].items():
            if stat not in ('std', 'count'):
                stats[key][stat] = (np.asarray(value, float) + shift[key]).tolist()
    (root / 'meta/stats.json').write_text(json.dumps(stats, indent=4))
    write_zeros(root / 'meta' / ZEROS, want,
                note=f'converted {stamp()} by policy_arm.py rezero from '
                     + ', '.join(f'{n} {have[n][0]}' for n in moved)
                     + f'; the files before: {backup.relative_to(ROOT)}')
    for n in moved:
        k = [f.split('.')[0] for f in info['features'][STATE]['names']].index(n)
        say(f'  {n}: zero {have[n][0]} -> {want[n][0]}, every frame shifted {shift[STATE][k]:+.2f} deg')
    say(f'  {frames} frames of {args.name} converted; the files before are in '
        f'{backup.relative_to(ROOT)}')
    return 0


MODES = {'check': mode_check, 'record': mode_record, 'watch': mode_watch, 'run': mode_run,
         'train': None, 'import': None, 'rezero': None}


def main(argv=None):
    global _log
    p = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    p.add_argument('mode', choices=MODES)
    p.add_argument('port', nargs='?', help='serial port (default: the only board plugged in)')
    p.add_argument('--name', default='first-task', help='dataset name in datasets/policy/')
    p.add_argument('--task', default=os.environ.get('TASK', ''),
                   help='what the demonstrations do, in words (default: $TASK)')
    p.add_argument('--camera', type=int, default=0, help='the front camera\'s number')
    wrist = os.environ.get('WRIST_CAMERA')
    p.add_argument('--wrist-camera', type=int, default=int(wrist) if wrist else None,
                   help='the wrist camera\'s number (default: $WRIST_CAMERA; none if unset)')
    p.add_argument('--cameras', default=None,
                   help='train: the cameras to train on, e.g. front (a copy of the dataset without the others)')
    p.add_argument('--fps', type=int, default=FPS)
    p.add_argument('--seconds', type=float, default=None,
                   help=f'episode length cap (record, default {EPISODE_SECONDS}) or run length (watch/run, default 20)')
    p.add_argument('--model', help='a pretrained_model folder (default: the newest for --name)')
    p.add_argument('--policy', default='act', choices=('act', 'smolvla'))
    p.add_argument('--steps', type=int, default=None)
    p.add_argument('--batch', type=int, default=8)
    p.add_argument('--device', choices=('cuda', 'mps', 'cpu'),
                   help="default: this machine's best (cuda, then mps, then cpu)")
    p.add_argument('--speed', type=float, default=SPEED, help='rad/s cap in run')
    p.add_argument('--ensemble', type=float, nargs='?', const=ENSEMBLE, default=None,
                   help=f'watch/run, ACT: blend a new plan every frame (weight, default {ENSEMBLE}): smoother')
    p.add_argument('--floor-mm', type=float, default=FLOOR_MM)
    p.add_argument('--from', dest='source', default=None,
                   help='import: the folder of browser episodes (default: datasets/policy/incoming/<name>)')
    p.add_argument('--recorded', default=None,
                   help='rezero, for a dataset that does not say: the zeros its degrees went through, '
                        '"profile" or joint=count,... for those that were not the profile\'s')
    args = p.parse_args(argv)
    if args.seconds is None:
        args.seconds = EPISODE_SECONDS if args.mode == 'record' else 20.0
    if args.mode == 'record' and not args.task:
        sys.exit('Say what the demonstrations do: TASK="put the cube in the bowl"')

    DATASETS.mkdir(parents=True, exist_ok=True)
    _log = LOG_PATH.open('a')
    bus._log = _log
    say(f'\n===== {stamp()}  policy_arm {args.mode}')
    if args.mode == 'train':
        return mode_train(args)
    if args.mode == 'import':
        return mode_import(args)
    if args.mode == 'rezero':
        return mode_rezero(args)

    port = args.port or bus.find_port()
    arm = pp.Arm(port)
    say(f'  arm on {port}')
    try:
        MODES[args.mode](arm, args)
    except KeyboardInterrupt:
        say('\n  stopped')
        arm.hold()
    except Exception as exc:  # noqa: BLE001
        say(f'\n  STOPPED: {exc}')
        arm.hold()
    finally:
        try:
            arm.release()
        finally:
            arm.link.close()
            say(f'===== end {args.mode}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
