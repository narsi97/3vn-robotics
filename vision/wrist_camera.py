#!/usr/bin/env python3
# Copyright 2026 3VN Systems
# SPDX-License-Identifier: Apache-2.0
"""
Where the wrist camera really is on the arm: a hand-eye calibration.

The profile's wrist camera (fitted: wrist_cam: camera:) was read off the
mount's mesh, with the lens's distance from the plate and the way the
board was screwed on assumed. Anything that turns a wrist-camera pixel
into a place on the table (the scene scan, a policy fed positions) is
off by as much as that guess. This measures it.

    make wrist-cam-lens-capture       the lens first: photograph the board
    make wrist-cam-lens               -> config/so101_wrist_camera.yaml
    make wrist-cam-poses              this file's `capture`
    make wrist-cam-solve              this file's `solve`; ARGS=--write puts it in the profile

`capture`: the checkerboard is taped flat on the table, where it stays.
The arm is LIMP (torque off: this never moves the arm, and refuses to
start with torque on); you move it by hand so the wrist camera sees the
board from many sides. Each time the arm has been still for a moment
with the whole board in the picture, and the pose is new, it is saved:
the joint angles, read from the servos, and the board's corners, from
the same moment. SPACE saves at once; Q stops.

`solve`: each saved pose gives two chains to the board: base -> gripper
(the joint angles through the URDF) -> camera (unknown, the same every
time) -> board (the corners through the measured lens), and the board
has not moved. So the camera's place on the gripper is the one that
puts the board in the same place from every pose: OpenCV's hand-eye
solution, then refined so the board's corners, drawn back through every
pose, land on the pixels they were seen at.

What makes it believable is the spread, not the fit: the board's place
as each pose alone sees it, and how far those disagree (mm). And the
turns: poses that only roll the wrist cannot tell a camera's offset
along the roll axis, so `solve` refuses unless the gripper was turned
about at least two directions by MIN_TURN_DEG.

The side record (datasets/calibration/wrist-camera-<time>.yaml) also
gives the board's height and tilt in the arm's base frame: the table, as
the arm sees it, which the scene scan needs next.
"""

import argparse
import datetime
import glob
import math
import os
import pathlib
import re
import sys
import time

import cv2
import numpy as np
import yaml

HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path[:0] = [str(HERE), str(ROOT / 'arm'), str(ROOT / 'lab'),
                str(ROOT / 'src' / 'threevn_perception')]
import build_lab  # noqa: E402  (parse_urdf: the arm as the lab and keep_clear read it)
import camera_host  # noqa: E402  (find_corners, open_camera, camera_source, PATTERN)
from keep_clear import _about, _frame  # noqa: E402
from threevn_perception import camera_model  # noqa: E402

PROFILE = ROOT / 'src/threevn_robot_description/config/so101_follower.yaml'
LENS = ROOT / 'src/threevn_robot_description/config/so101_wrist_camera.yaml'
SESSIONS = ROOT / 'datasets' / 'wrist-camera'        # pictures: ignored by git
RECORDS = ROOT / 'datasets' / 'calibration'          # the result: kept in git
PART = 'wrist_cam'

#: At least this many poses, and the gripper turned about two directions
#: by at least MIN_TURN_DEG each (see `turns`).
MIN_POSES = 10
MIN_TURN_DEG = 20.0
#: A pose is new when it is this far from every saved one, in turn or in
#: the camera's travel.
NEW_TURN_DEG = 8.0
NEW_MOVE_MM = 30.0
#: Still: no joint moved more than this between two reads, for STILL_S.
STILL_RAD = math.radians(0.3)
STILL_S = 0.8
#: A pose whose own reprojection error is over OUTLIER_FACTOR times the
#: median's, and over the floor, is dropped and the fit run again. Errors
#: are per corner (the distance, as OpenCV's calibrateCamera and
#: camera_host's lens fit report them; until 2026-12-16 they were per x and
#: per y, 1.4 times smaller, and the floor was 1.5).
OUTLIER_FACTOR = 3.0
OUTLIER_FLOOR_PX = 2.0
#: The servos' 4096 counts a turn (so101_bus.RAD_PER_COUNT; that module
#: needs pyserial, which only the capture does).
RAD_PER_COUNT = 2 * math.pi / 4096
#: A camera found turned more than this about its link's own joint axis
#: (the wrist roll's), and little otherwise, is the joint's zero, not the
#: camera: the mount fixes the camera to the gripper (see `roll_off`).
ROLL_OFF_DEG = 10.0


# ------------------------------------------------------------------ the arm

class Arm:
    """The URDF's chain from the base to the camera's link, and where the mount sits on it."""

    def __init__(self, profile):
        self.profile = profile
        part = profile['fitted'][PART]
        self.part = part
        urdf = ROOT / build_lab.VENDOR / profile['description']['urdf']
        links, joints = build_lab.parse_urdf(urdf.read_text())
        self.joints = {j['child']: j for j in joints}
        self.base = profile['arm']['base_frame']
        self.link = part['parent']
        rig = [v for v in links[self.link]['visuals'] if v['mesh'] == part['replaces']]
        if not rig:
            raise SystemExit(f'{self.link} has no visual {part["replaces"]} for the mount to replace')
        #: The mount's frame (its STL's axes, in metres) in the link's.
        self.rig = _frame(rig[0]['xyz'], rig[0]['rpy'])

    def link_pose(self, q):
        """base -> the camera's link (gripper_link) at q {joint: rad}, 4 x 4."""
        chain, link = [], self.link
        while link != self.base:
            j = self.joints[link]
            chain.append(j)
            link = j['parent']
        m = np.eye(4)
        for j in reversed(chain):
            turn = _about(j['axis'], q.get(j['name'], 0.0)) \
                if j['type'] in ('revolute', 'continuous') else np.eye(4)
            m = m @ _frame(j['xyz'], j['rpy']) @ turn
        return m

    def camera_in_mount(self, camera):
        """The profile's camera block (at_mm, look, up) as a 4 x 4 in the mount's frame, metres.
        OpenCV's axes: +z looks out, +y is down the picture, +x is right."""
        look = np.asarray(camera['look'], float)
        look /= np.linalg.norm(look)
        up = np.asarray(camera['up'], float)
        up -= look * up.dot(look)
        up /= np.linalg.norm(up)
        m = np.eye(4)
        m[:3, 0] = np.cross(look, up)
        m[:3, 1] = -up
        m[:3, 2] = look
        m[:3, 3] = np.asarray(camera['at_mm'], float) / 1000
        return m

    def camera_on_link(self, camera):
        """link -> camera, from a profile camera block."""
        return self.rig @ self.camera_in_mount(camera)

    def camera_block(self, link_to_camera):
        """The inverse of camera_on_link: at_mm, look, up in the mount's frame."""
        m = np.linalg.inv(self.rig) @ link_to_camera
        return {'at_mm': [round(float(v) * 1000, 2) for v in m[:3, 3]],
                'look': [round(float(v), 5) for v in m[:3, 2]],
                'up': [round(float(v), 5) for v in -m[:3, 1]]}


# ------------------------------------------------------------------ geometry

def board_points(pattern, square_mm):
    pts = np.zeros((pattern[0] * pattern[1], 3), np.float64)
    pts[:, :2] = np.mgrid[0:pattern[0], 0:pattern[1]].T.reshape(-1, 2)
    return pts * square_mm / 1000


def rt(m):
    """4 x 4 -> (rotation vector, translation)."""
    return cv2.Rodrigues(m[:3, :3])[0].ravel(), m[:3, 3].copy()


def matrix(rvec, t):
    m = np.eye(4)
    m[:3, :3] = cv2.Rodrigues(np.asarray(rvec, float).reshape(3, 1))[0]
    m[:3, 3] = np.ravel(t)
    return m


def angle_deg(r):
    return math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(r) - 1) / 2))))


def board_in_camera(corners, points, k, d):
    """camera -> board from one picture's corners."""
    ok, rvec, tvec = cv2.solvePnP(points, corners, k, d, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        raise ValueError('solvePnP failed')
    return matrix(rvec.ravel(), tvec.ravel())


def orderings(pattern):
    """
    The ways the corner finder may number one board's corners: the same
    grid read from another corner. A board that is the same turned 180 deg
    (both counts odd, as a chess board's 7 x 7) or 90 deg (square) gives
    no way to tell from the picture alone. Each is a permutation of the
    corner indices (row * cols + col).
    """
    cols, rows = pattern
    grid = np.arange(cols * rows).reshape(rows, cols)
    out = [grid, np.rot90(grid, 2)]
    if cols == rows:
        out += [np.rot90(grid, 1), np.rot90(grid, 3)]
    return [g.ravel() for g in out]


def screw(m):
    """
    A move as (turn, deg; slide along the turning axis, mm, unsigned): what
    stays the same seen from any frame fixed to the moving thing. Between
    two poses the gripper moves by A and the camera, seen from the board,
    by B = X^-1 A X for the camera X: the same turn and slide, wherever the
    camera sits.
    """
    rv = cv2.Rodrigues(m[:3, :3])[0].ravel()
    turn = float(np.linalg.norm(rv))
    axis = rv / turn if turn > 1e-9 else np.array([0.0, 0.0, 1.0])
    return math.degrees(turn), abs(float(axis @ m[:3, 3])) * 1000


def _mismatch(link_a, link_b, cam_a, cam_b):
    """How far the camera's move (camera in board, a -> b) is from the
    gripper's, deg; 10 mm of slide counts as 1 deg."""
    ga, gs = screw(np.linalg.inv(link_a) @ link_b)
    ca, cs = screw(np.linalg.inv(cam_a) @ cam_b)
    return abs(ga - ca) + abs(gs - cs) / 10


def align(link_poses, corners, points, pattern, k, d):
    """
    Number every pose's corners the same way, with no guess of the camera.
    Each numbering of a symmetric board moves the camera differently from
    pose to pose; the right one moves it as the gripper moved (`screw`),
    against every pose numbered before it (the median, so one bad pose
    does not decide). Returns the corners renumbered and, per pose, the
    median mismatch with all the others, deg: a pose far out had the board
    or the arm moving.

    Until 2026-12-16 a guess of the camera decided (the profile's): the
    real arm's first session showed the camera 87 deg round the wrist roll
    from it, and every numbering failed. Turns and slides numbered that
    session with the right numbering ahead of the next by 25 deg at least.
    """
    perms = orderings(pattern)
    cams = [[np.linalg.inv(board_in_camera(c[p], points, k, d)) for p in perms] for c in corners]
    chosen = [0]
    for j in range(1, len(corners)):
        scores = [np.median([_mismatch(link_poses[i], link_poses[j], cams[i][chosen[i]], cams[j][o])
                             for i in range(j)]) for o in range(len(perms))]
        chosen.append(int(np.argmin(scores)))
    picked = [cams[i][o] for i, o in enumerate(chosen)]
    mismatch = [float(np.median([_mismatch(link_poses[i], link_poses[j], picked[i], picked[j])
                                 for i in range(len(corners)) if i != j]))
                for j in range(len(corners))]
    return [corners[i][perms[o]] for i, o in enumerate(chosen)], mismatch


def roll_off(arm, x, assumed):
    """
    How far the camera found (x, link -> camera) is turned from `assumed`
    about its link's own joint axis (the wrist roll's), deg, signed, and
    how far otherwise, deg: a twist and swing split. The mount fixes the
    camera to the gripper, so a twist alone is the joint reading off by it
    (the gripper and its camera both turned), not the camera.
    """
    axis = np.asarray(arm.joints[arm.link]['axis'], float)
    axis /= np.linalg.norm(axis)
    rv = cv2.Rodrigues(x[:3, :3] @ assumed[:3, :3].T)[0].ravel()
    turn = float(np.linalg.norm(rv))
    along = float(rv @ axis) / turn if turn > 1e-12 else 0.0
    twist = 2 * math.atan2(math.sin(turn / 2) * along, math.cos(turn / 2))
    swing = cv2.Rodrigues(x[:3, :3] @ assumed[:3, :3].T @ _about(axis, -twist)[:3, :3])[0]
    return math.degrees(twist), math.degrees(float(np.linalg.norm(swing)))


def turns(link_poses):
    """
    How far the gripper was turned about each of three directions, degrees,
    largest first: each pose's turn from the first, as a rotation vector,
    spread along the principal directions (max - min). Hand-eye needs at
    least two directions; turns about one axis only leave the camera's
    offset along that axis unknown.
    """
    r0 = link_poses[0][:3, :3]
    v = np.array([cv2.Rodrigues(r0.T @ p[:3, :3])[0].ravel() for p in link_poses])
    if len(v) < 3:
        return [0.0, 0.0, 0.0]
    _, _, axes = np.linalg.svd(v - v.mean(axis=0))
    along = v @ axes.T
    return sorted((math.degrees(float(a.max() - a.min())) for a in along.T), reverse=True)


def project(points, camera_to_board, k, d):
    rvec, t = rt(camera_to_board)
    px, _ = cv2.projectPoints(points, rvec, t, k, d)
    return px.reshape(-1, 2)


# ------------------------------------------------------------------ the solve

def refine(link_poses, corners, points, k, d, x, b, iterations=30):
    """
    Least squares over x (link -> camera) and b (base -> board): every
    corner of every pose drawn back through base -> link -> camera ->
    board, against where it was seen. Levenberg-Marquardt, numeric
    Jacobian (12 numbers; OpenCV's own solvers fit one picture, not this).
    Returns x, b, per-pose rms (px).
    """
    def unpack(p):
        return matrix(p[0:3], p[3:6]), matrix(p[6:9], p[9:12])

    def residual(p):
        xx, bb = unpack(p)
        out = []
        for pose, seen in zip(link_poses, corners):
            cam_board = np.linalg.inv(pose @ xx) @ bb
            out.append((project(points, cam_board, k, d) - seen).ravel())
        return np.concatenate(out)

    p = np.concatenate([*rt(x), *rt(b)])
    r = residual(p)
    lam = 1e-3
    for _ in range(iterations):
        jac = np.empty((len(r), len(p)))
        for i in range(len(p)):
            step = 1e-6 if i % 6 < 3 else 1e-7
            q = p.copy()
            q[i] += step
            jac[:, i] = (residual(q) - r) / step
        jtj, jtr = jac.T @ jac, jac.T @ r
        while True:
            delta = np.linalg.solve(jtj + lam * np.diag(np.diag(jtj)), -jtr)
            trial = residual(p + delta)
            if trial @ trial < r @ r:
                p, r, lam = p + delta, trial, max(lam / 10, 1e-9)
                break
            lam *= 10
            if lam > 1e8:
                break
        if lam > 1e8 or np.abs(delta).max() < 1e-10:
            break
    x, b = unpack(p)
    n = len(points) * 2
    # Per corner, the distance: as the lens fit reports (OUTLIER_FLOOR_PX).
    per_pose = [float(np.sqrt(np.mean(np.sum(r[i * n:(i + 1) * n].reshape(-1, 2) ** 2, axis=1))))
                for i in range(len(corners))]
    return x, b, per_pose


def solve(link_poses, corners, points, k, d, names=None, pattern=None):
    """
    The camera on its link from poses of a still board. Returns (x, b,
    report). Raises ValueError, saying what to do, for too few poses, too
    little turning, or poses that disagree. With `pattern`, corners numbered
    from different ends of a symmetric board are put back in one order
    first (align), which needs no guess of the camera.
    """
    names = list(names or range(len(corners)))
    link_poses, corners = list(link_poses), list(corners)
    mismatch = None
    if pattern is not None and len(corners) > 1:
        corners, mismatch = align(link_poses, corners, points, pattern, k, d)
    if len(corners) < MIN_POSES:
        raise ValueError(f'{len(corners)} poses; at least {MIN_POSES} are needed.')
    spread = turns(link_poses)
    if spread[1] < MIN_TURN_DEG:
        raise ValueError(
            f'the gripper turned {spread[0]:.0f} deg about one direction but only '
            f'{spread[1]:.0f} about any other (at least {MIN_TURN_DEG:g} needed). '
            'Tilt the wrist (wrist_flex) as well as rolling it, and look at the '
            'board from its sides as well as from above.')
    seen = [board_in_camera(c, points, k, d) for c in corners]
    r_g, t_g = zip(*[(p[:3, :3], p[:3, 3]) for p in link_poses])
    r_c, t_c = zip(*[(s[:3, :3], s[:3, 3]) for s in seen])
    rx, tx = cv2.calibrateHandEye(r_g, t_g, r_c, t_c, method=cv2.CALIB_HAND_EYE_PARK)
    x = np.eye(4)
    x[:3, :3], x[:3, 3] = rx, tx.ravel()
    # The board's place from the first guess: the mean of every pose's own.
    each = [p @ x @ s for p, s in zip(link_poses, seen)]
    b = each[0].copy()
    b[:3, 3] = np.mean([e[:3, 3] for e in each], axis=0)
    x, b, per_pose = refine(link_poses, corners, points, k, d, x, b)
    # One bad pose drags the fit, so good poses near it look bad too
    # (measured in the test: a 4 deg elbow error took a good pose with
    # it). So only the worst is dropped each time, and the fit run again.
    dropped = []
    while True:
        limit = max(OUTLIER_FLOOR_PX, OUTLIER_FACTOR * float(np.median(per_pose)))
        worst = int(np.argmax(per_pose))
        if per_pose[worst] <= limit:
            break
        dropped.append(names[worst])
        if len(corners) - 1 < MIN_POSES:
            raise ValueError(
                f'{len(dropped)} poses disagree with the rest ({", ".join(map(str, dropped))}), '
                f'leaving {len(corners) - 1}; at least {MIN_POSES} are needed. The arm moved '
                'while it was read, or the board did: tape it down, hold the arm still.')
        for seq in (link_poses, corners, seen, names) + ((mismatch,) if mismatch else ()):
            del seq[worst]
        x, b, per_pose = refine(link_poses, corners, points, k, d, x, b)
    # Each pose alone: where it puts the board, against the fitted place.
    each = [p @ x @ s for p, s in zip(link_poses, seen)]
    apart_mm = [float(np.linalg.norm(e[:3, 3] - b[:3, 3]) * 1000) for e in each]
    apart_deg = [angle_deg(b[:3, :3].T @ e[:3, :3]) for e in each]
    normal = b[:3, 2] * (1 if b[2, 2] >= 0 else -1)
    report = {
        'poses': len(corners), 'names': names, 'dropped': dropped,
        'turns_deg': [round(t, 1) for t in turns(link_poses)],
        'rms_px': float(np.sqrt(np.mean(np.square(per_pose)))),
        'per_pose_px': dict(zip(names, per_pose)),
        'board_apart_mm': {'median': float(np.median(apart_mm)), 'worst': float(max(apart_mm))},
        'board_apart_deg': {'median': float(np.median(apart_deg)), 'worst': float(max(apart_deg))},
        'board_origin_mm': [float(v) * 1000 for v in b[:3, 3]],
        'board_tilt_deg': math.degrees(math.acos(min(1.0, float(normal[2])))),
    }
    if mismatch:
        report['turn_mismatch_deg'] = dict(zip(names, mismatch))
    return x, b, report


# ------------------------------------------------------------------ files

def load_profile():
    profile = yaml.safe_load(PROFILE.read_text())
    if PART not in (profile.get('fitted') or {}):
        raise SystemExit(f'the profile has no fitted: {PART}:')
    return profile


def load_lens(path=LENS, warn=print):
    if not pathlib.Path(path).exists():
        raise SystemExit(f'no lens calibration at {os.path.relpath(path, ROOT)}. '
                         'Measure the lens first: make wrist-cam-lens-capture, '
                         'then make wrist-cam-lens.')
    model = camera_model.load(path)
    if model.provenance != 'measured':
        warn(f'  WARN  {os.path.relpath(path, ROOT)} is {model.provenance}, not measured')
    k = np.array(model.k, float).reshape(3, 3)
    d = np.array(model.d, float)
    return model, k, d


def write_profile(block, hfov_deg, record):
    """Put a measured camera block into the profile, in place, its comments kept."""
    text = PROFILE.read_text()
    start = text.index(f'\n  {PART}:\n')
    cam = text.index('\n    camera:\n', start)
    end = text.index('\n    keep_clear:', cam)
    body = text[cam:end]

    def put(key, value):
        nonlocal body
        new, n = re.subn(rf'(\n      {key}: )[^\n]*', lambda m: m.group(1) + value, body, count=1)
        if n != 1:
            raise SystemExit(f'could not find {key}: in the profile\'s {PART} camera block')
        body = new
    fmt = lambda v: '[' + ', '.join(f'{x:g}' for x in v) + ']'  # noqa: E731
    put('at_mm', fmt(block['at_mm']))
    put('look', fmt(block['look']))
    put('up', fmt(block['up']))
    put('hfov_deg', f'{hfov_deg:.1f}')
    put('provenance', f'measured  # {record}')
    PROFILE.write_text(text[:cam] + body + text[end:])


# ------------------------------------------------------------------ capture

def cmd_capture(args):
    import so101_bus as bus  # noqa: PLC0415  (pyserial: only capture needs the arm)
    profile = load_profile()
    arm = Arm(profile)
    model, k, d = load_lens(args.lens)
    pattern = (args.cols, args.rows)
    points = board_points(pattern, args.square_mm)
    port = bus.find_port() if not args.port else args.port
    servos = bus.Bus(port)
    on = [n for n, t in servos.torque_state().items() if t]
    if on:
        print(f'  Torque is on for {", ".join(on)}. This never moves the arm: you move it '
              'by hand, limp. Release it first (make pick-place-terminal CMD=release).')
        return 1
    camera = camera_host.open_camera(camera_host.camera_source(args.camera),
                                     model.width, model.height, autofocus=False)
    stamp = time.strftime('%Y-%m-%d_%H%M%S')
    folder = SESSIONS / stamp
    folder.mkdir(parents=True, exist_ok=True)
    saved = []
    doc = {'when': stamp, 'pattern': list(pattern), 'square_mm': args.square_mm,
           'lens': os.path.relpath(args.lens, ROOT), 'port': port,
           'zeros': {n: profile['joints'][n]['zero_count'] for n in servos.names},
           'poses': []}

    def keep():
        # Every pose goes to disk the moment it is saved, not once at the
        # end: the first real session (2026-12-16) was ended some way that
        # runs no clean-up, its window closed or the program quit, and its
        # 27 poses were lost, the pictures alone left.
        doc['poses'] = [{k2: v for k2, v in s.items() if k2 != 'pose'} for s in saved]
        part = folder / 'poses.yaml.part'
        part.write_text(yaml.safe_dump(doc, sort_keys=False))
        os.replace(part, folder / 'poses.yaml')

    print(f'  Saving to {os.path.relpath(folder, ROOT)}.')
    print('  The board must stay where it is, taped down. Move the limp arm by hand so '
          'the camera sees it from above, from each side, tilted and rolled; hold still '
          'and the pose is saved by itself (SPACE saves at once, Q stops). Each pose is '
          'on disk as soon as it is saved.')
    last_q, still_since = None, time.monotonic()
    try:
        while True:
            q = servos.positions()
            ok, frame = camera.read()
            if not ok:
                print('  the camera stopped giving pictures')
                break
            now = time.monotonic()
            if last_q is None or max(abs(q[n] - last_q[n]) for n in q) > STILL_RAD:
                still_since = now
            last_q = q
            corners = camera_host.find_corners(frame, pattern)
            width = camera_host.edge_width(frame, pattern, corners) if corners is not None else None
            if width is not None and width > camera_host.MAX_EDGE_PX:
                corners = None      # seen, too blurred to trust (camera_host.MAX_EDGE_PX)
            pose = arm.link_pose(q)
            view = frame.copy()
            still = now - still_since >= STILL_S
            new = all(angle_deg(pose[:3, :3].T @ s['pose'][:3, :3]) >= NEW_TURN_DEG
                      or np.linalg.norm(pose[:3, 3] - s['pose'][:3, 3]) * 1000 >= NEW_MOVE_MM
                      for s in saved)
            if corners is not None:
                cv2.drawChessboardCorners(view, pattern, corners, True)
                cb = board_in_camera(corners.reshape(-1, 2), points, k, d)
                cv2.drawFrameAxes(view, k, d, *rt(cb), args.square_mm / 1000 * 3)
            spread = turns([s['pose'] for s in saved] + [pose]) if saved else [0, 0, 0]
            lines = [f'{len(saved)} saved (>= {MIN_POSES})',
                     f'turned {spread[0]:.0f} / {spread[1]:.0f} deg (>= {MIN_TURN_DEG:g} both)',
                     'board: ' + ('found' if corners is not None else
                                  f'BLURRED, edges {width:.1f} px' if width is not None else
                                  'NOT whole in view'),
                     'still' if still else 'moving', '' if new else 'pose already saved']
            for i, line in enumerate(lines):
                cv2.putText(view, line, (10, 25 + 24 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                            (255, 255, 255), 2)
            cv2.imshow('wrist camera on the arm: Q stops', view)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord('q'), 27):
                break
            if corners is not None and still and (new or key == ord(' ')) \
                    and (args.auto or key == ord(' ')):
                q2 = servos.positions()
                if max(abs(q2[n] - q[n]) for n in q) > STILL_RAD:
                    continue
                name = f'pose-{len(saved):03d}.png'
                cv2.imwrite(str(folder / name), frame)
                saved.append({'image': name, 'pose': pose,
                              'q': {n: round(float(v), 6) for n, v in q.items()},
                              'counts': servos.counts(),
                              'corners': corners.reshape(-1, 2).round(3).tolist()})
                keep()
                print(f'  saved {name}  ({len(saved)}; turned {spread[0]:.0f} / {spread[1]:.0f} deg)')
                still_since = now  # the next one needs another still moment
    finally:
        camera.release()
        cv2.destroyAllWindows()
        keep()
    print(f'  {len(saved)} poses in {os.path.relpath(folder, ROOT)}. Next: make wrist-cam-solve')
    return 0


# ------------------------------------------------------------------ solve

def cmd_solve(args):
    profile = load_profile()
    arm = Arm(profile)
    folder = pathlib.Path(args.session) if args.session else \
        max((pathlib.Path(p) for p in glob.glob(str(SESSIONS / '*' / 'poses.yaml'))),
            default=None, key=lambda p: p.parent.name)
    if folder is None:
        print('  no capture yet: make wrist-cam-poses')
        return 1
    if folder.name == 'poses.yaml':
        folder = folder.parent
    doc = yaml.safe_load((folder / 'poses.yaml').read_text())
    lens = pathlib.Path(args.lens) if args.lens else ROOT / doc['lens']
    model, k, d = load_lens(lens)
    print(f'  lens: {os.path.relpath(lens, ROOT)}')
    points = board_points(tuple(doc['pattern']), doc['square_mm'])
    cal = profile['joints']
    zeros = {n: cal[n]['zero_count'] for n in doc['zeros']}
    if zeros != doc['zeros']:
        changed = ', '.join(f'{n} {doc["zeros"][n]} then, {zeros[n]} now'
                            for n in zeros if zeros[n] != doc['zeros'][n])
        print(f'  the profile\'s zeros changed since the capture ({changed}): the angles are '
              'read again from the counts saved, through the zeros as they are now.')
    poses = doc['poses']
    # From the raw counts, so a session captured before a zero was put
    # right is solved with the right one.
    angles = [{n: cal[n]['direction'] * (c - cal[n]['zero_count']) * RAD_PER_COUNT
               for n, c in p['counts'].items()} for p in poses]
    link_poses = [arm.link_pose(q) for q in angles]
    corners = [np.array(p['corners'], float) for p in poses]
    try:
        x, b, report = solve(link_poses, corners, points, k, d, [p['image'] for p in poses],
                             pattern=tuple(doc['pattern']))
    except ValueError as error:
        print(f'  FAIL  {error}')
        return 1
    block = arm.camera_block(x)
    assumed = arm.camera_on_link(arm.part['camera'])
    moved_mm = float(np.linalg.norm(x[:3, 3] - assumed[:3, 3]) * 1000)
    look_deg = math.degrees(math.acos(min(1.0, float(x[:3, 2] @ assumed[:3, 2]))))
    turned_deg = angle_deg(assumed[:3, :3].T @ x[:3, :3])
    hfov = math.degrees(2 * math.atan(model.width / 2 / k[0, 0]))
    twist, swing = roll_off(arm, x, assumed)
    roll_joint = arm.joints[arm.link]['name']
    roll_cal = cal[roll_joint]
    roll_zero = None
    if abs(twist) > ROLL_OFF_DEG and swing < ROLL_OFF_DEG:
        # The gripper reads `twist` short of where it is: q + twist is
        # right, so the zero moves the other way.
        roll_zero = int(round(roll_cal['zero_count']
                              - roll_cal['direction'] * math.radians(twist) / RAD_PER_COUNT))

    print(f'\n  {report["poses"]} poses used'
          + (f'; dropped {", ".join(report["dropped"])} (disagreed with the rest)'
             if report['dropped'] else ''))
    print(f'  gripper turned      {report["turns_deg"][0]:.0f} / {report["turns_deg"][1]:.0f} / '
          f'{report["turns_deg"][2]:.0f} deg about three directions')
    print(f'  reprojection        {report["rms_px"]:.2f} px rms over every corner of every pose')
    print(f'  the board\'s place   each pose alone puts it {report["board_apart_mm"]["median"]:.1f} mm '
          f'from the fit (median), {report["board_apart_mm"]["worst"]:.1f} worst; '
          f'{report["board_apart_deg"]["median"]:.2f} / {report["board_apart_deg"]["worst"]:.2f} deg')
    print(f'  camera on the mount at_mm {block["at_mm"]}  look {block["look"]}  up {block["up"]}')
    print(f'  against the profile {moved_mm:.1f} mm away, looking {look_deg:.1f} deg apart, '
          f'turned {turned_deg:.1f} deg in all (assumed at_mm {arm.part["camera"]["at_mm"]})')
    print(f'  field of view       {hfov:.1f} deg across (the profile assumed '
          f'{arm.part["camera"]["hfov_deg"]})')
    o = report['board_origin_mm']
    print(f'  the board, from the base  first corner at ({o[0]:.0f}, {o[1]:.0f}, {o[2]:.1f}) mm; '
          f'tilted {report["board_tilt_deg"]:.1f} deg from the base\'s level')
    if report['board_apart_mm']['worst'] > 10:
        print('  WARN  a pose puts the board over 10 mm from the rest: a joint zero is off, '
              'the board moved, or the arm moved while it was read.')
    if report.get('turn_mismatch_deg'):
        worst = max(report['turn_mismatch_deg'].items(), key=lambda kv: kv[1])
        print(f'  turns, gripper against camera  {np.median(list(report["turn_mismatch_deg"].values())):.2f} deg '
              f'apart (median of each pose against the rest); worst {worst[0]} {worst[1]:.2f}')
    if roll_zero is not None:
        print(f'\n  WARN  the camera is turned {twist:+.1f} deg about the {roll_joint} axis from where '
              f'the profile has it, and {swing:.1f} deg otherwise.\n'
              f'        The mount holds the camera on the gripper, so the gripper is turned too: '
              f'{roll_joint} reads {abs(twist):.0f} deg\n'
              f'        {"short of" if twist > 0 else "past"} where it is. Its zero_count would be '
              f'{roll_zero} (the profile has {roll_cal["zero_count"]}).\n'
              f'        Check in a picture first: the jaws as the mount shows them. Put the zero '
              f'right, then solve again;\n'
              f'        the camera found here has the wrong zero in it, and is not written.')

    name = f'wrist-camera-{doc["when"]}.yaml'
    record = {
        'what': 'the wrist camera on the SO-101, measured by scripts/wrist_camera.py',
        'provenance': 'measured',
        'session': os.path.relpath(folder, ROOT),
        'lens': os.path.relpath(lens, ROOT), 'square_mm': doc['square_mm'],
        'pattern': doc['pattern'],
        'zeros': doc['zeros'],
        'camera': {**block, 'hfov_deg': round(hfov, 1), 'width': model.width,
                   'height': model.height},
        'against_assumed': {'moved_mm': round(moved_mm, 1), 'look_deg': round(look_deg, 2),
                            'turned_deg': round(turned_deg, 2)},
        'fit': {'poses': report['poses'], 'dropped': report['dropped'],
                'turns_deg': report['turns_deg'], 'rms_px': round(report['rms_px'], 3),
                'board_apart_mm': {k2: round(v, 2) for k2, v in report['board_apart_mm'].items()},
                'board_apart_deg': {k2: round(v, 3) for k2, v in report['board_apart_deg'].items()}},
        'table': {'board_origin_mm': [round(v, 1) for v in o],
                  'board_tilt_deg': round(report['board_tilt_deg'], 2),
                  'note': 'the board\'s top face; the table is under it by the paper\'s thickness'},
        'joints': [{'image': p['image'], 'q': {n: round(v, 6) for n, v in q.items()},
                    'counts': p['counts']} for p, q in zip(poses, angles)],
    }
    if zeros != doc['zeros']:
        record['zeros'], record['zeros_at_capture'] = zeros, doc['zeros']
    if roll_zero is not None:
        record['roll_off'] = {'joint': roll_joint, 'twist_deg': round(twist, 2),
                              'swing_deg': round(swing, 2),
                              'zero_count': {'profile': roll_cal['zero_count'], 'implied': roll_zero}}
    if report.get('turn_mismatch_deg'):
        record['fit']['turn_mismatch_deg'] = {
            str(n): round(v, 2) for n, v in report['turn_mismatch_deg'].items()}
    out = pathlib.Path(args.out) if args.out else RECORDS / name
    out.write_text(yaml.safe_dump(record, sort_keys=False))
    print(f'\n  wrote {os.path.relpath(out, ROOT)}')
    if args.write and roll_zero is not None:
        print(f'  the profile is unchanged: put {roll_joint}\'s zero right first.')
        return 1
    if args.write:
        write_profile(block, hfov, f'datasets/calibration/{name}')
        print(f'  wrote the camera into {os.path.relpath(PROFILE, ROOT)} (provenance: measured)')
    elif roll_zero is not None:
        print('  the profile is unchanged.')
    else:
        print('  the profile is unchanged; ARGS=--write puts this camera into it.')
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest='command', required=True)
    p = sub.add_parser('capture', help='poses of the limp arm over a still board')
    p.add_argument('--camera', default='1', help='the wrist camera\'s number (camera-list)')
    p.add_argument('--port', default=None, help='the servo board (found if there is one)')
    p.add_argument('--cols', type=int, default=camera_host.PATTERN[0])
    p.add_argument('--rows', type=int, default=camera_host.PATTERN[1])
    p.add_argument('--square-mm', type=float, default=camera_host.SQUARE_MM,
                   help='the square as MEASURED on the print')
    p.add_argument('--lens', default=str(LENS))
    p.add_argument('--no-auto', dest='auto', action='store_false',
                   help='save only on SPACE, never by itself')
    p.set_defaults(run=cmd_capture)
    p = sub.add_parser('solve', help='saved poses -> the camera on the mount')
    p.add_argument('session', nargs='?', help='a capture folder (default: the latest)')
    p.add_argument('--write', action='store_true', help='put the result into the profile')
    p.add_argument('--lens', default=None,
                   help='another lens file than the capture used, to compare two')
    p.add_argument('--out', default=None,
                   help='where to write the record (default datasets/calibration/wrist-camera-<time>.yaml)')
    p.set_defaults(run=cmd_solve)
    args = parser.parse_args(argv)
    return args.run(args)


if __name__ == '__main__':
    sys.exit(main())
