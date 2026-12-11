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
    make policy-train                      train ACT on the Mac's GPU (MPS)
    make policy-terminal CMD=watch         the model runs, the arm stays limp: what it would do
    make policy-terminal CMD=run           the model drives the arm, slowly, after you type go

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
  datasets/policy/<name>/: the joints in degrees and the camera, 30 times
  a second. With no leader arm, the action at each frame is where your
  hand had the arm one frame later.
* The model is any LeRobot checkpoint that reads `observation.state` (six
  joints) and `observation.images.front` and writes six joint targets:
  ACT trained here, or SmolVLA trained on a rented GPU from the same data.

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
import datetime
import math
import os
import pathlib
import select
import subprocess
import sys
import threading
import time

import numpy as np
import yaml

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / 'scripts'))
import pick_place as pp  # noqa: E402  (Arm, Camera's opener, say, ask, the safety limits)

DATASETS = ROOT / 'datasets/policy'
USER_LIMITS = DATASETS / 'limits.yaml'
RUNS = DATASETS / 'runs'
LOG_PATH = DATASETS / 'session.log'

FPS = 30
WIDTH, HEIGHT = 320, 240     # what is stored and what the model sees: small enough to train on a Mac
CAMERA_KEY = 'front'
IMAGE = f'observation.images.{CAMERA_KEY}'
STATE, ACTION = 'observation.state', 'action'
ROBOT_TYPE = 'so101_follower'
EPISODE_SECONDS = 30         # an episode stops by itself after this
SPEED = 0.25                 # rad/s: the run's default cap, half of pick_place's
FLOOR_MM = 3.0               # the jaw tip is never sent below this over the table
SLOW_FRAME = 2.5             # a gap of this many frame periods in an episode is a stutter
LOW_RATE = 0.9               # an episode below this share of FPS is offered for a redo
REPORT_EVERY = 0.5           # s between lines in watch and run

_log = None


def say(text=''):
    pp.say(text)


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
                narrow(n, ends[0] + pp.SETUP_MARGIN, ends[1] - pp.SETUP_MARGIN, f'{part} stop')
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
        camera_host = pp._load('camera_host', ROOT / 'scripts/camera_host.py')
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


# ------------------------------------------------------------ demonstrations

def features(names, width=WIDTH, height=HEIGHT):
    """The dataset's features: LeRobot's names, so its tools and models read it as they are."""
    joints = feature_names(names)
    return {
        STATE: {'dtype': 'float32', 'shape': (len(joints),), 'names': joints},
        ACTION: {'dtype': 'float32', 'shape': (len(joints),), 'names': joints},
        IMAGE: {'dtype': 'video', 'shape': (height, width, 3), 'names': ['height', 'width', 'channels']},
    }


def open_dataset(name, names, fps=FPS):
    """The demonstrations dataset datasets/policy/<name>, created or carried on."""
    from lerobot.datasets.lerobot_dataset import LeRobotDataset  # noqa: PLC0415
    root = DATASETS / name
    repo_id = f'local/{name}'
    if (root / 'meta/info.json').exists():
        ds = LeRobotDataset.resume(repo_id, root=root)
        want = features(names)
        for key, spec in want.items():
            got = ds.meta.features.get(key) or {}
            if list(got.get('shape', ())) != list(spec['shape']) or got.get('names') != spec['names']:
                raise RuntimeError(f'{root} was recorded with another {key} ({got.get("shape")}, '
                                   f'{got.get("names")}): use another --name')
        if ds.meta.fps != fps:
            raise RuntimeError(f'{root} was recorded at {ds.meta.fps} fps, not {fps}: use another --name')
        return ds
    return LeRobotDataset.create(repo_id, fps, features(names), root=root, robot_type=ROBOT_TYPE,
                                 use_videos=True)


def record_episode(read_state, read_frame, stop, fps=FPS, seconds=EPISODE_SECONDS, clock=time):
    """
    Sample the limp arm and the camera `fps` times a second until `stop()`
    or `seconds`. Returns (rows, report): rows of (state in degrees, RGB
    frame), report with the frames, seconds, rate and longest gap.
    """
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
    report = {'frames': len(rows), 'seconds': span,
              'rate': (len(rows) - 1) / span if span > 0 else 0.0,
              'longest_gap': float(gaps.max())}
    return rows, report


def episode_frames(rows, task):
    """
    Dataset frames from an episode's rows. With no leader arm the action is
    where the hand had the arm next: frame k's action is frame k+1's state
    (the last frame's, its own).
    """
    frames = []
    for k, (state, image) in enumerate(rows):
        nxt = rows[min(k + 1, len(rows) - 1)][0]
        frames.append({STATE: np.asarray(state, dtype=np.float32),
                       ACTION: np.asarray(nxt, dtype=np.float32),
                       IMAGE: image, 'task': task})
    return frames


def episode_problem(report, fps=FPS):
    """Why an episode is worth redoing, or None."""
    if report['frames'] < fps:
        return f'only {report["frames"]} frames: under a second'
    if report['rate'] < LOW_RATE * fps:
        return f'recorded at {report["rate"]:.1f} a second, not {fps}'
    if report['longest_gap'] > SLOW_FRAME / fps:
        return f'a {report["longest_gap"] * 1000:.0f} ms gap (the bus or the Mac stalled)'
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
    camera = LatestFrame.open(args.camera)
    ds = None
    try:
        ds = open_dataset(args.name, names, args.fps)
        have = ds.meta.total_episodes
        say(f'\n  dataset {DATASETS / args.name}: {have} episode(s) so far; task: "{args.task}"')
        say('  Each episode: put the things where they start, press Enter, do the task by moving')
        say('  the limp arm (hold it by the upper arm and forearm, keep your hand out of the')
        say(f'  picture where you can), press Enter when done. At most {args.seconds} s each.')
        say(f'  Aim for about 50. The camera picture is saved to {(DATASETS / "camera.jpg").relative_to(ROOT)}.')
        camera.save(DATASETS / 'camera.jpg')
        kept = 0
        while True:
            answer = pp.ask(f'Episode {have + kept + 1}: Enter to start, q to finish:')
            if answer == 'q':
                break
            say('  recording... Enter to stop')
            rows, report = record_episode(lambda: to_deg(arm.positions(), names), camera.get,
                                          enter_pressed, args.fps, args.seconds)
            camera.save(DATASETS / 'camera.jpg')
            say(f'  {report["frames"]} frames in {report["seconds"]:.1f} s ({report["rate"]:.1f} a second, '
                f'longest gap {report["longest_gap"] * 1000:.0f} ms)')
            problem = episode_problem(report, args.fps)
            if problem:
                say(f'  WARN  {problem}: worth doing again')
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

def latest_model(name=None):
    """The newest checkpoint under datasets/policy/runs/ (of dataset `name`, if given), or None."""
    pattern = f'{name}-*' if name else '*'
    found = sorted(RUNS.glob(f'{pattern}/checkpoints/last/pretrained_model'),
                   key=lambda p: p.stat().st_mtime)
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


def mode_train(args):
    if not (DATASETS / args.name / 'meta/info.json').exists():
        sys.exit(f'No dataset at {DATASETS / args.name}: record some first (CMD=record).')
    if args.policy == 'smolvla' or args.device == 'cuda':
        batch = 64 if args.policy == 'smolvla' else args.batch
        cmd, _ = train_command(args.name, args.policy, args.steps or GPU_STEPS, batch, 'cuda',
                               out=f'outputs/{args.name}-{args.policy}', here=False)
        if args.policy == 'smolvla':
            say('  SmolVLA is too big to train in 8 GB on this Mac: LeRobot says about 4 h on one')
            say('  A100 for 20,000 steps.')
        say(f'  On a machine with an NVIDIA GPU (a rented one, or Colab): copy the folder')
        say(f'  {(DATASETS / args.name).relative_to(ROOT)} there, at the same path,')
        say(f'  pip install "lerobot[smolvla,dataset,training]==0.7.1", and run:')
        say('\n    ' + ' '.join(cmd))
        say(f'\n  Then copy outputs/{args.name}-{args.policy}/checkpoints/last/pretrained_model back')
        say(f'  into datasets/policy/runs/{args.name}-{args.policy}-<date>/checkpoints/last/.')
        return 0
    steps = args.steps or MAC_STEPS
    cmd, out = train_command(args.name, args.policy, steps, args.batch, args.device)
    say(f'  training {args.policy} on {args.name} for {steps} steps, into {out.relative_to(ROOT)}')
    if args.device == 'mps':
        say(f'  On this Mac a step took 3.3 s: about {steps * 3.3 / 3600:.0f} h. Leave it plugged in;')
        say('  a checkpoint is saved every quarter, so stopping early still leaves one.')
    say('  ' + ' '.join(cmd))
    return subprocess.call(cmd)


# ------------------------------------------------------------ the model

class Model:
    """A LeRobot checkpoint: reset(), then act(state in degrees, RGB frame, task) -> degrees."""

    def __init__(self, path, device):
        import torch  # noqa: PLC0415
        from lerobot.common.control_utils import predict_action  # noqa: PLC0415
        from lerobot.configs.policies import PreTrainedConfig  # noqa: PLC0415
        from lerobot.policies.factory import get_policy_class, make_pre_post_processors  # noqa: PLC0415
        self.path = pathlib.Path(path)
        cfg = PreTrainedConfig.from_pretrained(self.path)
        cfg.pretrained_path = self.path
        cfg.device = device
        missing = [k for k in (STATE, IMAGE) if k not in (cfg.input_features or {})]
        if missing:
            raise RuntimeError(f'{self.path} does not read {missing}: it was not trained on this setup')
        self.type = cfg.type
        self.policy = get_policy_class(cfg.type).from_pretrained(self.path, config=cfg)
        self.policy.to(device).eval()
        self.pre, self.post = make_pre_post_processors(
            cfg, pretrained_path=self.path,
            preprocessor_overrides={'device_processor': {'device': device}})
        self.device = torch.device(device)
        self._predict = predict_action

    def reset(self):
        self.policy.reset()

    def act(self, state, frame, task):
        action = self._predict({STATE: np.asarray(state, dtype=np.float32), IMAGE: frame},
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
    limits, kept off the table, moved at most `speed` rad/s from the last
    goal, and watched as pick_place's moves are (lag, stall, supply, flags).
    With `live=False` it works out the same goals and sends nothing.
    """

    def __init__(self, arm, limits, speed, floor_m, fps, live):
        self.arm, self.limits, self.fps, self.live = arm, limits, fps, live
        self.step = speed / fps
        self.floor = floor_m
        self.goal = dict(arm.goal) if live else arm.positions()
        self.clipped, self.floored, self.ticks = set(), 0, 0
        self.loaded_since, self.sagging = {}, 0
        self.peak_lag = 0.0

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
        """pick_place's in-move checks on one reading; holds and raises on trouble."""
        arm, now = self.arm, time.monotonic()
        for n in arm.arm_joints:
            lag = abs(arm.to_rad(n, states[n]['count']) - self.goal[n])
            self.peak_lag = max(self.peak_lag, lag)
            if lag > pp.TRACK_LIMIT:
                arm.hold(states)
                raise RuntimeError(f'{n} fell {math.degrees(lag):.0f} deg behind its goal: '
                                   'blocked or overloaded. Holding where it is.')
            if states[n]['load'] >= pp.LOAD_STOP:
                self.loaded_since.setdefault(n, now)
                if now - self.loaded_since[n] >= pp.LOAD_FOR:
                    arm.hold(states)
                    raise RuntimeError(f'{n} at {states[n]["load"]:.0%} load for {pp.LOAD_FOR} s: '
                                       'stalled. Holding where it is.')
            else:
                self.loaded_since.pop(n, None)
        volts = min(s['volts'] for s in states.values())
        self.sagging = self.sagging + 1 if volts < arm.volts0 * (1 - arm.watch['supply_sag']) else 0
        if self.sagging >= 2:
            arm.hold(states)
            raise RuntimeError(f'supply down to {volts:.1f} V from {arm.volts0:.1f} V. Holding where it is.')
        try:
            if any(s['temp'] >= arm.watch['temperature_c'] or s['error'] & pp.ERROR_BITS & ~arm.error0.get(n, 0)
                   for n, s in states.items()):
                arm.health(states)
        except RuntimeError as exc:
            arm.hold(states)
            raise RuntimeError(f'{exc}. Holding where it is.') from exc


def drive(arm, model, camera, args, live):
    """The model's loop, `args.seconds` long: watch (live False) or run (live True)."""
    names = joint_names(arm)
    limits = joint_limits(arm, arm.profile, read_user_limits())
    driver = Driver(arm, limits, args.speed, args.floor_mm / 1000, args.fps, live)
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
        elif delay < -pp.LATE_STOP and live:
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
    return driver


def load_model(args):
    path = pathlib.Path(args.model) if args.model else latest_model(args.name)
    if path is None or not path.exists():
        sys.exit(f'No model found{" at " + str(path) if path else ""}: train one (make policy-train) '
                 'or give --model.')
    say(f'  model {path}')
    model = Model(path, args.device)
    say(f'  a {model.type} policy, on {args.device}')
    if not args.task:
        args.task = dataset_task(args.name) or ''
    if args.task:
        say(f'  task: "{args.task}"')
    return model


def mode_watch(arm, args):
    """The model runs on the live camera and joints; nothing is sent to the arm."""
    model = load_model(args)
    camera = LatestFrame.open(args.camera)
    try:
        say('\n  WATCH: the arm will not move. Put the things where an episode starts.')
        say('  Each line is where the model would send the jaw. Ctrl-C stops.')
        drive(arm, model, camera, args, live=False)
    finally:
        camera.close()


def mode_run(arm, args):
    if args.speed > pp.SPEED:
        sys.exit(f'--speed {args.speed} is over pick_place\'s {pp.SPEED} rad/s cap')
    model = load_model(args)
    camera = LatestFrame.open(args.camera)
    try:
        limits = joint_limits(arm, arm.profile, read_user_limits())
        say('\n  Limits for this run:')
        say_limits(limits)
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
            f'at {meta["fps"]} fps')
    else:
        say(f'\n  dataset {args.name}: none yet (CMD=record)')
    model = latest_model(args.name)
    say(f'  model: {model.relative_to(ROOT) if model else "none yet (make policy-train)"}')


MODES = {'check': mode_check, 'record': mode_record, 'watch': mode_watch, 'run': mode_run,
         'train': None}


def main(argv=None):
    global _log
    p = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    p.add_argument('mode', choices=MODES)
    p.add_argument('port', nargs='?', help='serial port (default: the only /dev/cu.usbmodem*)')
    p.add_argument('--name', default='first-task', help='dataset name in datasets/policy/')
    p.add_argument('--task', default=os.environ.get('TASK', ''),
                   help='what the demonstrations do, in words (default: $TASK)')
    p.add_argument('--camera', type=int, default=0)
    p.add_argument('--fps', type=int, default=FPS)
    p.add_argument('--seconds', type=float, default=None,
                   help=f'episode length cap (record, default {EPISODE_SECONDS}) or run length (watch/run, default 20)')
    p.add_argument('--model', help='a pretrained_model folder (default: the newest for --name)')
    p.add_argument('--policy', default='act', choices=('act', 'smolvla'))
    p.add_argument('--steps', type=int, default=None)
    p.add_argument('--batch', type=int, default=8)
    p.add_argument('--device', default='mps')
    p.add_argument('--speed', type=float, default=SPEED, help='rad/s cap in run')
    p.add_argument('--floor-mm', type=float, default=FLOOR_MM)
    args = p.parse_args(argv)
    if args.seconds is None:
        args.seconds = EPISODE_SECONDS if args.mode == 'record' else 20.0
    if args.mode == 'record' and not args.task:
        sys.exit('Say what the demonstrations do: TASK="put the cube in the bowl"')

    DATASETS.mkdir(parents=True, exist_ok=True)
    _log = LOG_PATH.open('a')
    pp._log = _log
    say(f'\n===== {stamp()}  policy_arm {args.mode}')
    if args.mode == 'train':
        return mode_train(args)

    port = args.port
    if not port:
        found = sorted(pathlib.Path('/dev').glob('cu.usbmodem*'))
        if len(found) != 1:
            sys.exit(f'Give the serial port: found {[str(f) for f in found] or "none"}. '
                     'Is the arm plugged in and powered?')
        port = str(found[0])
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
