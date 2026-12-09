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
The real camera, on the host: print a board, photograph it, calibrate, send.

Runs on the host, not in the container, for the reason scripts/servo_ids.py
does: Docker on macOS cannot hand a USB device to a container. OpenCV is
installed into .venv-host by the Makefile and never into the robot image.

    make camera-board                 a checkerboard to print
    make camera-capture               photograph it: SPACE saves, Q quits
    make camera-calibrate             photographs -> intrinsics and distortion
    make camera-send                  stream the webcam into the container
    make camera-send CAMERA=fake      a test pattern instead of a webcam

The calibration is written where the robot reads it,
src/threevn_robot_description/config/so101_overhead_camera.yaml, in the
format ROS's camera_info_manager reads, labelled `provenance: measured`.

What makes a calibration believable is not its reprojection error but
where the boards were. The capture window draws every corner saved so
far over a 3 x 3 grid of the picture, and calibrate refuses photographs
that leave a cell of that grid empty: the corners are where a lens bends
most, and a calibration from boards in the middle knows nothing there.
"""

import argparse
import datetime
import glob
import math
import os
import socket
import sys
import time

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
# The wire format and the file format are shared with the container, as
# plain files with no ROS in them.
sys.path.insert(0, os.path.join(ROOT, 'src', 'threevn_perception'))
from threevn_perception import camera_model, frames  # noqa: E402

CONFIG = os.path.join(ROOT, 'src', 'threevn_robot_description', 'config')
DEFAULT_OUT = os.path.join(CONFIG, 'so101_overhead_camera.yaml')
DEFAULT_SHOTS = os.path.join(ROOT, 'datasets', 'camera-calibration')

#: Inner corners of the default board (columns, rows) and its squares.
#: 9 x 6 inner corners is 10 x 7 squares, which fits A4 and Letter at
#: 25 mm. What is printed is measured, not trusted: see `board`.
PATTERN = (9, 6)
SQUARE_MM = 25.0

#: The picture is divided 3 x 3, and every cell must hold corners.
GRID = 3
MIN_SHOTS = 12
#: Corners per cell for it to count as covered.
MIN_PER_CELL = 20

#: A photograph is dropped when its own error is over this many times
#: the median photograph's, and over the floor.
OUTLIER_FACTOR = 3.0
OUTLIER_FLOOR_PX = 0.5

#: Where the container's camera_bridge listens, published on the host's
#: loopback only (docker/compose.yml). The host connects in, so nothing
#: is ever listening on the host, and the camera is not on the network.
BRIDGE = ('127.0.0.1', 6570)


# ------------------------------------------------------------------ board

def board_image(pattern=PATTERN, square_mm=SQUARE_MM, dpi=300):
    """A printable checkerboard: (pattern + 1) squares each way, white margin."""
    cols, rows = pattern[0] + 1, pattern[1] + 1
    px = int(round(square_mm / 25.4 * dpi))
    margin = px
    image = np.full((rows * px + 2 * margin, cols * px + 2 * margin), 255, np.uint8)
    for r in range(rows):
        for c in range(cols):
            if (r + c) % 2 == 0:
                image[margin + r * px:margin + (r + 1) * px,
                      margin + c * px:margin + (c + 1) * px] = 0
    return image


def cmd_board(args):
    image = board_image((args.cols, args.rows), args.square_mm, args.dpi)
    cv2.imwrite(args.out, image)
    print(f'  wrote {args.out}: {args.cols} x {args.rows} inner corners, '
          f'{args.square_mm:g} mm squares at {args.dpi} dpi.')
    print('  Print it at 100% ("actual size", no fit-to-page), glue it to '
          'something flat, and MEASURE a square with a ruler: a printer that '
          'scales by 3% makes every distance the calibration reports 3% '
          'wrong. Pass what you measure as SQUARE_MM.')
    return 0


# ------------------------------------------------------------------ corners

def find_corners(image, pattern=PATTERN):
    """Sub-pixel checkerboard corners in a BGR or grey image, or None."""
    grey = image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE
    found, corners = cv2.findChessboardCorners(grey, pattern, flags)
    if not found:
        return None
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 1e-4)
    return cv2.cornerSubPix(grey, corners, (7, 7), (-1, -1), criteria)


def coverage(corner_sets, size):
    """How many corners fell in each cell of a GRID x GRID split of the picture."""
    width, height = size
    counts = np.zeros((GRID, GRID), dtype=int)
    for corners in corner_sets:
        for u, v in corners.reshape(-1, 2):
            col = min(int(u / width * GRID), GRID - 1)
            row = min(int(v / height * GRID), GRID - 1)
            counts[row, col] += 1
    return counts


def coverage_text(counts):
    rows = []
    for row in counts:
        rows.append('  '.join(f'{n:5d}' if n >= MIN_PER_CELL else f'{n:4d}!' for n in row))
    return '\n'.join('          ' + r for r in rows)


# ------------------------------------------------------------------ calibrate

def calibrate(images, pattern=PATTERN, square_mm=SQUARE_MM, size=None, k3=False):
    """
    Measure intrinsics and distortion from photographs of a checkerboard.

    Returns (CameraModel, report dict). Raises ValueError, with what to
    do about it, for too few usable photographs, a picture size other
    than `size`, corners that leave part of the picture uncovered, or a
    lens model that folds the picture over before its edge.

    k3, the sixth-power term, is held at zero unless asked for. It is for
    fisheye-like lenses; on a webcam it mostly fits the noise in the
    outermost corners, and then extrapolates past the last corner seen
    into a lens that bends back on itself. Measured here first: with k3
    free, a synthetic lens that is fine to its corners came back folding
    a few pixels inside the corner.
    """
    board = np.zeros((pattern[0] * pattern[1], 3), np.float32)
    board[:, :2] = np.mgrid[0:pattern[0], 0:pattern[1]].T.reshape(-1, 2)
    board *= square_mm / 1000.0

    object_points, image_points, used, skipped = [], [], [], []
    shape = None
    for name, image in images:
        h, w = image.shape[:2]
        if size and (w, h) != tuple(size):
            raise ValueError(
                f'{name} is {w} x {h}, not {size[0]} x {size[1]}. Intrinsics '
                f'hold for one mode only; many webcams crop differently in '
                f'another. Photograph at the size the robot runs at.')
        if shape and (w, h) != shape:
            raise ValueError(f'{name} is {w} x {h}; the others are {shape}')
        shape = (w, h)
        corners = find_corners(image, pattern)
        if corners is None:
            skipped.append(name)
            continue
        object_points.append(board)
        image_points.append(corners)
        used.append(name)

    if len(used) < MIN_SHOTS:
        raise ValueError(
            f'{len(used)} photographs show the whole board ({len(skipped)} '
            f'did not); at least {MIN_SHOTS} are needed. Every inner corner '
            f'must be in the picture for a photograph to count.')
    counts = coverage(image_points, shape)
    if (counts < MIN_PER_CELL).any():
        raise ValueError(
            'the boards never reached part of the picture (cells marked !, '
            f'fewer than {MIN_PER_CELL} corners):\n{coverage_text(counts)}\n'
            'Distortion is largest exactly there. Photograph the board in '
            'those parts of the picture, tilted as well as flat.')

    flags = 0 if k3 else cv2.CALIB_FIX_K3
    rms, k, d, per_image = _fit(object_points, image_points, shape, flags)
    # One bad photograph -- a corner found on the wrong edge, a blurred
    # frame -- is enough to drag every number. Measured here first: one
    # synthetic photograph with a single corner 19 px out moved the image
    # centre by 20 px and tripled the error. So a photograph whose own
    # error is far above the rest's is dropped, by name, and the fit run
    # again without it.
    limit = max(OUTLIER_FLOOR_PX, OUTLIER_FACTOR * float(np.median(per_image)))
    rejected = [n for n, e in zip(used, per_image) if e > limit]
    if rejected:
        keep = [i for i, e in enumerate(per_image) if e <= limit]
        used = [used[i] for i in keep]
        object_points = [object_points[i] for i in keep]
        image_points = [image_points[i] for i in keep]
        if len(used) < MIN_SHOTS:
            raise ValueError(
                f'{len(rejected)} photographs disagree with the rest '
                f'({", ".join(rejected)}), leaving {len(used)}; at least '
                f'{MIN_SHOTS} are needed. Take more, holding the board still.')
        counts = coverage(image_points, shape)
        if (counts < MIN_PER_CELL).any():
            raise ValueError(
                f'without the photographs that disagree ({", ".join(rejected)}), '
                f'part of the picture is uncovered:\n{coverage_text(counts)}')
        rms, k, d, per_image = _fit(object_points, image_points, shape, flags)
    d = d.ravel()[:5]
    k = k.ravel()
    model = camera_model.CameraModel(
        width=shape[0], height=shape[1], name='so101_overhead',
        distortion_model='plumb_bob',
        k=tuple(float(x) for x in k), d=tuple(float(x) for x in d),
        r=(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0),
        p=(float(k[0]), 0.0, float(k[2]), 0.0, 0.0, float(k[4]), float(k[5]), 0.0,
           0.0, 0.0, 1.0, 0.0),
        provenance='measured')
    folds = folding_pixels(model)
    if folds:
        raise ValueError(
            f'the measured lens folds the picture over at {len(folds)} edge '
            f'pixels, e.g. {folds[0]}: the coefficients {model.d} do not '
            f'describe a lens there. Photograph the board closer to the '
            f'corners{"" if not k3 else ", or calibrate without k3"}.')
    report = {'rms_px': float(rms), 'used': used, 'skipped': skipped,
              'rejected': rejected,
              'per_image_px': dict(zip(used, per_image)), 'coverage': counts,
              'hfov_deg': math.degrees(2 * math.atan(shape[0] / 2 / k[0])),
              'corner_shift_px': corner_shift(model),
              # Outside this box no corner was ever seen, and the lens
              # model there is extrapolation: measured on a synthetic lens,
              # under 1 px inside the box and 4 to 5 px past it.
              'extent': corner_extent(image_points)}
    return model, report


def corner_extent(image_points):
    """The box (u0, v0, u1, v1) every corner fell inside."""
    corners = np.vstack([np.asarray(c).reshape(-1, 2) for c in image_points])
    (u0, v0), (u1, v1) = corners.min(axis=0), corners.max(axis=0)
    return float(u0), float(v0), float(u1), float(v1)


def _fit(object_points, image_points, shape, flags):
    """One calibrateCamera run, and each photograph's own rms error."""
    rms, k, d, rvecs, tvecs = cv2.calibrateCamera(
        object_points, image_points, shape, None, None, flags=flags)
    per_image = []
    for obj, img, r, t in zip(object_points, image_points, rvecs, tvecs):
        projected, _ = cv2.projectPoints(obj, r, t, k, d)
        # Both as (n, 2): OpenCV hands corners back as (n, 1, 2) or (n, 2)
        # depending on the call, and subtracting one from the other
        # broadcasts into an n x n table of nonsense without complaint.
        gap = projected.reshape(-1, 2) - np.asarray(img).reshape(-1, 2)
        per_image.append(float(np.sqrt(np.mean(np.sum(gap ** 2, axis=1)))))
    return rms, k, d, per_image


def folding_pixels(model, step=4):
    """Edge pixels the model cannot undistort: where it is not a lens."""
    w, h = model.width - 1, model.height - 1
    edge = ([(u, 0) for u in range(0, w + 1, step)] + [(u, h) for u in range(0, w + 1, step)]
            + [(0, v) for v in range(0, h + 1, step)] + [(w, v) for v in range(0, h + 1, step)])
    bad = []
    for u, v in edge:
        try:
            camera_model.undistort_pixel(u, v, model)
        except ValueError:
            bad.append((u, v))
    return bad


def corner_shift(model):
    """How far, in pixels, the lens moves the picture's corner pixel."""
    u, v = 0.0, 0.0
    ideal = camera_model.undistort_pixel(u, v, model)
    return math.hypot(ideal[0] - u, ideal[1] - v)


def cmd_calibrate(args):
    names = sorted(glob.glob(os.path.join(args.shots, '*.png')))
    if not names:
        print(f'  no photographs in {args.shots}. Take them with '
              f'`make camera-capture` first.')
        return 1
    images = [(os.path.basename(n), cv2.imread(n)) for n in names]
    try:
        model, report = calibrate(images, (args.cols, args.rows), args.square_mm,
                                  (args.width, args.height), k3=args.k3)
    except ValueError as error:
        print(f'  FAIL  {error}')
        return 1
    k = camera_model.intrinsics(model)
    assumed = camera_model.from_fov(args.width, args.height, args.hfov_deg)
    print(f'\n  {len(report["used"])} photographs used, '
          f'{len(report["skipped"])} without the whole board')
    if report['rejected']:
        print(f'  dropped             {", ".join(report["rejected"])}: each '
              f'disagreed with the rest by over {OUTLIER_FACTOR:g} times the '
              f'typical error. Look at them; delete them or keep them out.')
    print(f'  reprojection error  {report["rms_px"]:.3f} px rms; worst '
          f'photograph {max(report["per_image_px"].values()):.3f} px')
    print(f'  focal length        fx {k.fx:.1f}, fy {k.fy:.1f} px '
          f'({report["hfov_deg"]:.1f} deg across; the profile assumed '
          f'{assumed.k[0]:.1f} px, {args.hfov_deg:g} deg)')
    print(f'  image centre        ({k.cx:.1f}, {k.cy:.1f}); a perfect one is '
          f'({args.width / 2:g}, {args.height / 2:g})')
    print(f'  distortion          k1 {model.d[0]:+.4f}  k2 {model.d[1]:+.4f}  '
          f'p1 {model.d[2]:+.5f}  p2 {model.d[3]:+.5f}  k3 {model.d[4]:+.4f}')
    print(f'                      the corner pixel moves '
          f'{report["corner_shift_px"]:.1f} px when undistorted')
    u0, v0, u1, v1 = report['extent']
    print(f'  corners reached     u {u0:.0f} to {u1:.0f}, v {v0:.0f} to {v1:.0f} '
          f'of {args.width} x {args.height}; outside that the lens model is a guess')
    print('  corners per cell of the picture:')
    print(coverage_text(report['coverage']))
    worst = sorted(report['per_image_px'].items(), key=lambda kv: -kv[1])[:3]
    print('  worst photographs   ' + ', '.join(f'{n} {e:.2f} px' for n, e in worst))

    comment = (
        "The SO-101's overhead camera: intrinsics and lens distortion.\n\n"
        f'provenance: measured, {datetime.date.today().isoformat()}, by '
        f'scripts/camera_host.py calibrate:\n'
        f'{len(report["used"])} photographs of a {args.cols} x {args.rows} '
        f'board, {args.square_mm:g} mm squares (as measured with a ruler),\n'
        f'reprojection error {report["rms_px"]:.3f} px rms, '
        f'{report["hfov_deg"]:.1f} deg across.\n\n'
        'Measured at this size only. Refocusing, or another resolution, '
        'needs a new calibration.')
    with open(args.out, 'w', encoding='utf-8') as f:
        f.write(camera_model.dumps(model, comment))
    print(f'\n  wrote {os.path.relpath(args.out, ROOT)} (provenance: measured)')
    if report['rms_px'] > 1.0:
        print('  WARN  over 1 px rms: a blurred or moving photograph, or a '
              'board that is not flat. Remove the worst ones and run again.')
    return 0


# ------------------------------------------------------------------ the camera

#: Stream addresses a camera may be given as: a phone running a camera
#: app that serves its picture over the local network, or an IP camera.
STREAM_SCHEMES = ('http://', 'https://', 'rtsp://')


def camera_source(text):
    """What --camera names, as OpenCV should be given it.

    A number is a camera this computer sees: the laptop's own, a USB
    webcam, or a phone the operating system offers as a camera (on a Mac,
    an iPhone through Continuity Camera). An address is a picture served
    over the network, such as a phone's camera app. OpenCV reads a number
    passed as text, '0', as a file name, so numbers become int here.
    """
    text = str(text).strip()
    if text.isdigit():
        return int(text)
    if text.lower().startswith(STREAM_SCHEMES):
        return text
    raise ValueError(
        f'--camera {text!r} is neither a camera number (0, 1, ...) nor a '
        f'stream address ({", ".join(STREAM_SCHEMES)}). `list` shows the '
        f'numbers that open.')


def open_camera(source, width, height, autofocus):
    """Open a camera at a fixed size; refuse one that will not give it."""
    capture = cv2.VideoCapture(source)
    if not capture.isOpened() and isinstance(source, int) and sys.platform == 'darwin':
        # The first time, macOS has not decided yet: OpenCV asks for camera
        # permission and fails at once, and a program that exits then takes
        # the question with it, so no dialog ever shows (seen 2026-12-08).
        # Staying alive lets the dialog appear; after Allow it opens.
        print('  macOS may be asking for camera permission: click Allow. '
              'Waiting up to 60 s...', flush=True)
        for _ in range(30):
            time.sleep(2)
            capture = cv2.VideoCapture(source)
            if capture.isOpened():
                break
    if not capture.isOpened():
        if isinstance(source, str):
            raise RuntimeError(
                f'the stream {source} did not open. Check the address, that '
                f'the phone or camera is on the same network, and that its '
                f'app is serving.')
        raise RuntimeError(
            f'camera {source} did not open. On macOS, the terminal running '
            f'this needs camera permission (System Settings, Privacy & '
            f'Security, Camera). `python3 scripts/camera_host.py list` shows '
            f'which numbers open.')
    capture.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    capture.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    if not autofocus:
        capture.set(cv2.CAP_PROP_AUTOFOCUS, 0)
    ok, frame = capture.read()
    if not ok:
        raise RuntimeError(f'camera {source} opened but gave no picture')
    if frame.shape[1] != width or frame.shape[0] != height:
        raise RuntimeError(
            f'camera {source} gives {frame.shape[1]} x {frame.shape[0]}, not '
            f'{width} x {height}. The calibration and the profile are for '
            f'{width} x {height}; a different mode needs both changed.')
    focus = capture.get(cv2.CAP_PROP_AUTOFOCUS)
    if not autofocus and focus not in (0.0, -1.0):
        print('  WARN  the camera did not accept autofocus off (it reports '
              f'{focus}). If it refocuses, the focal length the calibration '
              'measured moves with it.')
    return capture


class FakeCamera:
    """
    A test pattern instead of a webcam: grey bench, a green square circling.

    The rehearsal for the bridge, as `make fake-bus` is for the servos:
    everything is the real path except the lens.
    """

    def __init__(self, width, height):
        self.width, self.height, self.n = width, height, 0

    def read(self):
        self.n += 1
        image = np.full((self.height, self.width, 3), (102, 94, 89), np.uint8)
        angle = self.n * 0.2
        u = int(self.width / 2 + self.width / 4 * math.cos(angle))
        v = int(self.height / 2 + self.height / 4 * math.sin(angle))
        image[v - 15:v + 15, u - 15:u + 15] = (51, 217, 20)  # BGR green
        cv2.putText(image, f'fake {self.n}', (10, 30), cv2.FONT_HERSHEY_SIMPLEX,
                    0.8, (255, 255, 255), 2)
        return True, image

    def release(self):
        pass


def cmd_list(args):
    found = False
    for index in range(args.max):
        capture = cv2.VideoCapture(index)
        if capture.isOpened():
            ok, frame = capture.read()
            size = f'{frame.shape[1]} x {frame.shape[0]}' if ok else 'no picture'
            print(f'  camera {index}: opens, {size} by default')
            found = True
        capture.release()
    if not found:
        print('  no camera opened. On macOS, give the terminal camera permission.')
    return 0 if found else 1


def cmd_capture(args):
    os.makedirs(args.shots, exist_ok=True)
    camera = open_camera(camera_source(args.camera), args.width, args.height,
                         autofocus=False)
    pattern = (args.cols, args.rows)
    saved = [find_corners(cv2.imread(n), pattern) for n in
             sorted(glob.glob(os.path.join(args.shots, '*.png')))]
    saved = [c for c in saved if c is not None]
    print(f'  {len(saved)} usable photographs already in {args.shots}.')
    print('  SPACE saves (only when the whole board is found), Q quits.')
    print('  Fill every cell of the grid; tilt the board as well as moving it.')
    while True:
        ok, frame = camera.read()
        if not ok:
            print('  the camera stopped giving pictures')
            break
        view = frame.copy()
        corners = find_corners(frame, pattern)
        for c in saved:
            for u, v in c.reshape(-1, 2):
                cv2.circle(view, (int(u), int(v)), 2, (0, 200, 255), -1)
        counts = coverage(saved, (args.width, args.height))
        for row in range(GRID):
            for col in range(GRID):
                x0, y0 = col * args.width // GRID, row * args.height // GRID
                colour = (0, 180, 0) if counts[row, col] >= MIN_PER_CELL else (0, 0, 220)
                cv2.rectangle(view, (x0, y0), (x0 + args.width // GRID - 1,
                              y0 + args.height // GRID - 1), colour, 1)
        if corners is not None:
            cv2.drawChessboardCorners(view, pattern, corners, True)
        cv2.putText(view, f'{len(saved)} saved', (10, 25), cv2.FONT_HERSHEY_SIMPLEX,
                    0.7, (255, 255, 255), 2)
        cv2.imshow('camera calibration: SPACE saves, Q quits', view)
        key = cv2.waitKey(30) & 0xFF
        if key in (ord('q'), 27):
            break
        if key == ord(' ') and corners is not None:
            name = os.path.join(args.shots, f'board-{time.strftime("%Y%m%d-%H%M%S")}'
                                f'-{len(saved):03d}.png')
            cv2.imwrite(name, frame)
            saved.append(corners)
            print(f'  saved {os.path.basename(name)}')
    camera.release()
    cv2.destroyAllWindows()
    print(f'  {len(saved)} photographs. Next: make camera-calibrate')
    return 0


def send_frames(camera, address, rate, width, height, limit=None, log=print):
    """
    Push frames to the container's bridge, reconnecting until stopped.

    Returns the number of frames sent. `limit` stops after that many,
    for the tests.
    """
    period = 1.0 / rate
    sent = 0
    while limit is None or sent < limit:
        try:
            connection = socket.create_connection(address, timeout=5)
        except OSError as error:
            log(f'  waiting for the bridge at {address[0]}:{address[1]} ({error}); '
                f'is `make camera-bridge` running?')
            time.sleep(2)
            continue
        log(f'  connected to the bridge at {address[0]}:{address[1]}')
        connection.settimeout(None)
        try:
            with connection:
                next_time = time.monotonic()
                while limit is None or sent < limit:
                    ok, bgr = camera.read()
                    if not ok:
                        raise RuntimeError('the camera stopped giving pictures')
                    taken = time.time()
                    rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
                    connection.sendall(frames.encode(width, height, sent, taken,
                                                     rgb.tobytes()))
                    sent += 1
                    if sent % (int(rate) * 10 or 1) == 0:
                        log(f'  {sent} frames sent')
                    next_time += period
                    time.sleep(max(0.0, next_time - time.monotonic()))
        except (BrokenPipeError, ConnectionResetError) as error:
            log(f'  the bridge went away ({error}); reconnecting')
    return sent


def cmd_send(args):
    if args.camera == 'fake':
        camera = FakeCamera(args.width, args.height)
        print('  sending a test pattern, not a webcam')
    else:
        camera = open_camera(camera_source(args.camera), args.width, args.height,
                             autofocus=False)
    try:
        send_frames(camera, (args.host, args.port), args.rate, args.width, args.height)
    except KeyboardInterrupt:
        pass
    finally:
        camera.release()
    return 0


# ------------------------------------------------------------------ main

def main(argv=None):
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest='command', required=True)

    def common(p, camera=True):
        p.add_argument('--cols', type=int, default=PATTERN[0], help='inner corners across')
        p.add_argument('--rows', type=int, default=PATTERN[1], help='inner corners down')
        p.add_argument('--width', type=int, default=640)
        p.add_argument('--height', type=int, default=480)
        if camera:
            p.add_argument('--camera', default='0',
                           help="a camera number from `list` (laptop, USB webcam, "
                                "or a phone the OS offers as a camera), a stream "
                                "address (http://, https://, rtsp://) such as a "
                                "phone's camera app, or 'fake' for send")

    p = sub.add_parser('board', help='write a printable checkerboard')
    common(p, camera=False)
    p.add_argument('--square-mm', type=float, default=SQUARE_MM)
    p.add_argument('--dpi', type=int, default=300)
    p.add_argument('--out', default=os.path.join(ROOT, 'datasets', 'checkerboard.png'))
    p.set_defaults(run=cmd_board)

    p = sub.add_parser('list', help='which camera numbers open')
    p.add_argument('--max', type=int, default=5)
    p.set_defaults(run=cmd_list)

    p = sub.add_parser('capture', help='photograph the board')
    common(p)
    p.add_argument('--shots', default=DEFAULT_SHOTS)
    p.set_defaults(run=cmd_capture)

    p = sub.add_parser('calibrate', help='photographs -> camera_info file')
    common(p, camera=False)
    p.add_argument('--square-mm', type=float, default=SQUARE_MM,
                   help='the square as MEASURED on the print')
    p.add_argument('--k3', action='store_true',
                   help='also fit k3; for very wide lenses only')
    p.add_argument('--hfov-deg', type=float, default=72.9,
                   help="the profile's assumed field of view, to compare with")
    p.add_argument('--shots', default=DEFAULT_SHOTS)
    p.add_argument('--out', default=DEFAULT_OUT)
    p.set_defaults(run=cmd_calibrate)

    p = sub.add_parser('send', help='stream frames into the container')
    common(p)
    p.add_argument('--rate', type=float, default=5.0,
                   help="frames a second; the profile's update_rate")
    p.add_argument('--host', default=BRIDGE[0])
    p.add_argument('--port', type=int, default=BRIDGE[1])
    p.set_defaults(run=cmd_send)

    args = parser.parse_args(argv)
    try:
        return args.run(args)
    except (RuntimeError, ValueError) as error:
        print(f'  FAIL  {error}')
        return 1


if __name__ == '__main__':
    sys.exit(main())
