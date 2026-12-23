#!/usr/bin/env python3
"""
Where the wrist camera sits against the gripper's own fingers, measured from
pictures it took.

The camera rides on the gripper, so the fixed finger is in every picture, at
the same pixels: pixels that stay the same over pictures of different views
are the fingers. The gripper's model, seen from where the camera's record
(the profile's fitted wrist_cam) puts the camera, is shifted sideways in the
camera's frame until its fixed finger covers them. That shift is how far the
record has the jaw from where the camera sees it, and a close look aims the
jaw that far off: skills/chess/chess_mover.py takes it from the newest record
this writes (datasets/calibration/wrist-fingers-<stamp>.yaml).

Found 2026-12-21: 7.7 mm, mostly along the jaw's closing line, against the
2026-12-16 record; the fixed finger is on the same pixels in that record's own
pictures, so the camera had not moved. The jaw had closed on nothing beside a
pawn the camera saw.

    python3 skills/chess/wrist_fingers.py [--pictures GLOB] [--jaw RAD] [--dry-run]

Offline: it reads saved pictures and never opens the camera or moves the arm.
"""

import argparse
import datetime
import glob
import pathlib
import sys

import cv2
import numpy as np
import yaml

HERE = pathlib.Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parents[1] / 'arm'), str(HERE.parents[1] / 'vision')]
import chess_mover as cm  # noqa: E402
import keep_clear  # noqa: E402
import wrist_camera as wc  # noqa: E402

#: The close looks at a pick: the jaw open, all at one angle, over many views of the board.
PICTURES = 'datasets/chess/look-move-*/*-pick-*.png'
STILL_LEVEL = 12          # grey levels: a pixel that typically changes less between pictures is still
STILL_AREA = 1500         # pixels: smaller still patches are not a finger
STEPS_M = (0.003, 0.001, 0.0004)
SEARCH = 4                # steps either way at each size: +-12 mm at the first
CAMERA_KEYS = ('at_mm', 'look', 'up')


def still_regions(images):
    """The patches of pixels that stay the same over `images` (BGR, one size), largest first."""
    stack = np.stack([im.astype(np.float32) for im in images])
    middle = np.median(stack, axis=0)
    change = np.median(np.abs(stack - middle).max(axis=3), axis=0)
    still = cv2.morphologyEx((change < STILL_LEVEL).astype(np.uint8), cv2.MORPH_OPEN,
                             np.ones((5, 5), np.uint8))
    n, labels = cv2.connectedComponents(still)
    regions = [(labels == i).astype(np.uint8) for i in range(1, n)]
    return sorted((r for r in regions if r.sum() >= STILL_AREA), key=lambda r: -int(r.sum()))


class Fingers:
    """The fingers' model points in the camera's frame, as the camera's record puts the camera."""

    def __init__(self, jaw=0.0):
        self.warm = wc.Arm(wc.load_profile())
        self.model, self.k, self.d = wc.load_lens()
        self.size = (self.model.width, self.model.height)
        arm = cm.Planner()
        q = {n: 0.0 for n in arm.arm_joints}          # any pose: the fingers ride with the camera
        qm = dict(q)
        qm[arm.gripper] = jaw + arm.jaws.zero
        frames = arm.kc.frames(qm)
        into = np.linalg.inv(self.warm.link_pose(dict(q, gripper=jaw))
                             @ self.warm.camera_on_link(self.warm.part['camera']))
        self.points = {}
        for link, pts in arm.kc.points.items():
            c = keep_clear._move(into @ frames[link], pts)
            c = c[c[:, 2] > 0.02]
            px = cv2.projectPoints(c, np.zeros(3), np.zeros(3), self.k, self.d)[0].reshape(-1, 2)
            w, h = self.size
            near = (px[:, 0] > -w / 3) & (px[:, 0] < 4 * w / 3) & (px[:, 1] > -h / 3) & (px[:, 1] < 4 * h / 3)
            self.points['moving' if 'moving' in link else 'fixed'] = c[near]

    def render(self, which, shift):
        """The finger `which` as a filled patch, the model shifted by `shift` (m, camera frame)."""
        w, h = self.size
        px = cv2.projectPoints(self.points[which] + shift, np.zeros(3), np.zeros(3), self.k, self.d)[0]
        px = px.reshape(-1, 2).astype(int)
        inside = (px[:, 0] >= 0) & (px[:, 0] < w) & (px[:, 1] >= 0) & (px[:, 1] < h)
        mask = np.zeros((h, w), np.uint8)
        mask[px[inside, 1], px[inside, 0]] = 1
        mask = cv2.dilate(mask, np.ones((5, 5), np.uint8))
        return cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))

    def fit(self, which, region):
        """(shift m, overlap before, overlap after): the sideways shift that best covers `region`."""
        def overlap(shift):
            m = self.render(which, shift)
            return (m & region).sum() / max((m | region).sum(), 1)
        before = overlap(np.zeros(3))
        best, at = before, np.zeros(3)
        for step in STEPS_M:
            centre = at.copy()
            for a in np.arange(-SEARCH, SEARCH + 1) * step:
                for b in np.arange(-SEARCH, SEARCH + 1) * step:
                    shift = centre + np.array([a, b, 0.0])
                    s = overlap(shift)
                    if s > best:
                        best, at = s, shift
        return at, before, best


def measure(images, jaw=None):
    """
    The fingers' shift from `images` (BGR pictures by the wrist camera, the jaw at one angle):
    the fixed finger is the still patch the model's fixed finger best covers once shifted; the
    moving one is fitted too when `jaw` (the angle it was at) is given, as a check.
    """
    regions = still_regions(images)
    if not regions:
        raise RuntimeError('no pixels stay the same over these pictures: are they all from the wrist camera?')
    fingers = Fingers(0.0 if jaw is None else jaw)
    fits = [(fingers.fit('fixed', r), r) for r in regions[:8]]
    (shift, before, after), fixed = max(fits, key=lambda f: f[0][2])
    out = {'shift_mm': [round(float(v) * 1000, 1) for v in shift],
           'overlap': {'as_recorded': round(float(before), 2), 'shifted': round(float(after), 2)},
           'fixed_finger_px': int(fixed.sum())}
    if jaw is not None:
        others = [r for r in regions[:8] if r is not fixed]
        moving = [(fingers.fit('moving', r), r) for r in others]
        if moving:
            (m_shift, m_before, m_after), _ = max(moving, key=lambda f: f[0][2])
            out['moving_finger'] = {'jaw_rad': round(float(jaw), 4),
                                    'shift_mm': [round(float(v) * 1000, 1) for v in m_shift],
                                    'overlap': {'as_recorded': round(float(m_before), 2),
                                                'shifted': round(float(m_after), 2)}}
    return out


def jaw_of(files):
    """The jaw angle the pictures were taken at, from the joints saved beside any of them, or None."""
    for f in files:
        raw = pathlib.Path(f.replace('.png', '-raw.yaml') if not f.endswith('-raw.png')
                           else f.replace('.png', '.yaml'))
        if raw.exists():
            return float(yaml.safe_load(raw.read_text())['joints_rad']['gripper'])
    return None


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--pictures', default=PICTURES, help=f'a glob of wrist-camera pictures (default {PICTURES})')
    ap.add_argument('--jaw', type=float,
                    help='the jaw angle (rad) they were taken at; read beside them if left out')
    ap.add_argument('--dry-run', action='store_true', help='say what was found, write nothing')
    args = ap.parse_args(argv)
    files = sorted(f for f in glob.glob(str(cm.ROOT / args.pictures)) if 'not-found' not in f)
    if len(files) < 5:
        raise SystemExit(f'{len(files)} pictures match {args.pictures}: at least 5 different views are needed')
    jaw = args.jaw if args.jaw is not None else jaw_of(files)
    found = measure([cv2.imread(f) for f in files], jaw)
    camera = wc.load_profile()['fitted'][wc.PART]['camera']
    record = {'what': 'where the wrist camera sits against the gripper\'s fingers, by skills/chess/wrist_fingers.py: '
                      'the gripper as the camera sees it is this far (camera frame: x right, y down the '
                      'picture) from where the camera record puts it',
              'provenance': 'measured',
              'date': datetime.date.today().isoformat(),
              'pictures': len(files),
              'folders': sorted({str(pathlib.Path(f).parent.relative_to(cm.ROOT)) for f in files}),
              'camera': {k: camera[k] for k in CAMERA_KEYS},
              **found}
    s = found['shift_mm']
    print(f'  {len(files)} pictures: the fixed finger {s[0]:+.1f} mm across, {s[1]:+.1f} mm down the picture '
          f'from where the camera record puts it (overlap {found["overlap"]["as_recorded"]:.2f} -> '
          f'{found["overlap"]["shifted"]:.2f})')
    if 'moving_finger' in found:
        m = found['moving_finger']
        print(f'  the moving finger, as a check: {m["shift_mm"][0]:+.1f}, {m["shift_mm"][1]:+.1f} mm '
              f'(overlap {m["overlap"]["as_recorded"]:.2f} -> {m["overlap"]["shifted"]:.2f})')
    if args.dry_run:
        return 0
    path = cm.CALIBRATION / f'wrist-fingers-{cm.stamp()}.yaml'
    path.write_text(yaml.safe_dump(record, sort_keys=False))
    print(f'  saved {path.relative_to(cm.ROOT)}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
