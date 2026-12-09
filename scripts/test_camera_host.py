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
The host-side camera tools, with no camera: photographs drawn through a known lens.

Each photograph is rendered from a known board pose through a pinhole
with known intrinsics, then bent by known distortion coefficients. So
calibrate() is checked against the answer it should find, and the
coverage rule against boards that leave the corners empty on purpose.

    make camera-host-test             (needs OpenCV: runs in .venv-host)
"""

import math
import os
import socket
import sys
import threading
import unittest

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import camera_host  # noqa: E402
from threevn_perception import camera_model, frames  # noqa: E402

WIDTH, HEIGHT = 640, 480
#: A wide cheap webcam's kind of lens. fx is the profile's assumed 72.9 deg.
TRUE_K = np.array([[455.0, 0, 316.0], [0, 455.0, 243.0], [0, 0, 1]])
TRUE_D = np.array([-0.30, 0.10, 0.0005, -0.0004, -0.015])
SQUARE = 0.025
TEXEL = 40  # texture pixels per square


def texture(pattern=camera_host.PATTERN):
    """The board as a picture, square px = TEXEL, one square of margin."""
    cols, rows = pattern[0] + 1, pattern[1] + 1
    image = np.full(((rows + 2) * TEXEL, (cols + 2) * TEXEL), 255, np.uint8)
    for r in range(rows):
        for c in range(cols):
            if (r + c) % 2 == 0:
                image[(r + 1) * TEXEL:(r + 2) * TEXEL, (c + 1) * TEXEL:(c + 2) * TEXEL] = 0
    return image


def ideal_pixels(u, v):
    """Undistort arrays of pixels through the true lens: Newton, over arrays."""
    fx, fy, cx, cy = TRUE_K[0, 0], TRUE_K[1, 1], TRUE_K[0, 2], TRUE_K[1, 2]
    d = TRUE_D
    xd, yd = (u - cx) / fx, (v - cy) / fy
    x, y = xd.copy(), yd.copy()
    for _ in range(30):
        ex, ey = camera_model._distort_normalised(x, y, d)
        ex, ey = ex - xd, ey - yd
        a, b, c, e = camera_model._lens_jacobian(x, y, d)
        det = a * e - b * c
        x, y = x - (e * ex - b * ey) / det, y - (a * ey - c * ex) / det
    return cx + fx * x, cy + fy * y


def photograph(rvec, tvec, pattern=camera_host.PATTERN):
    """
    The board at (rvec, tvec) as this lens sees it, as a BGR image.

    The texture's first inner corner, at texel (2T, 2T), is the board
    origin calibrate() uses; texel (x, y) is board point
    ((x - 2T) / T, (y - 2T) / T) squares.
    """
    tex = texture(pattern)
    rotation, _ = cv2.Rodrigues(np.asarray(rvec, float))
    to_board = np.array([[SQUARE / TEXEL, 0, -2 * SQUARE],
                         [0, SQUARE / TEXEL, -2 * SQUARE],
                         [0, 0, 1]])
    plane = np.column_stack([rotation[:, 0], rotation[:, 1], np.asarray(tvec, float)])
    homography = TRUE_K @ plane @ to_board
    ideal = cv2.warpPerspective(tex, homography, (WIDTH, HEIGHT),
                                flags=cv2.INTER_LINEAR, borderValue=200)
    # Bend it: each pixel of the real photograph shows the ideal pixel
    # its undistorted position names.
    us, vs = np.meshgrid(np.arange(WIDTH, dtype=float), np.arange(HEIGHT, dtype=float))
    maps = np.stack(ideal_pixels(us, vs), -1).astype(np.float32)
    bent = cv2.remap(ideal, maps[..., 0], maps[..., 1], cv2.INTER_LINEAR,
                     borderValue=200)
    return cv2.cvtColor(bent, cv2.COLOR_GRAY2BGR)


def poses(everywhere=True):
    """
    Board poses: tilted, about 0.6 m away, aimed at a 4 x 4 grid over the
    whole picture, or all at its middle.
    """
    rng = np.random.default_rng(11)
    # The middle of the inner corners, in board coordinates.
    middle = np.array([(camera_host.PATTERN[0] - 1) / 2 * SQUARE,
                       (camera_host.PATTERN[1] - 1) / 2 * SQUARE, 0.0])
    if everywhere:
        aims = [(u, v) for u in (115, 250, 390, 525) for v in (95, 190, 290, 385)]
    else:
        aims = [(320 + rng.uniform(-15, 15), 240 + rng.uniform(-15, 15))
                for _ in range(16)]
    out = []
    for u, v in aims:
        rvec = rng.uniform(-0.35, 0.35, 3) * (1, 1, 0.5)
        rotation, _ = cv2.Rodrigues(rvec)
        z = rng.uniform(0.58, 0.66)
        ray = np.array([(u - TRUE_K[0, 2]) / TRUE_K[0, 0],
                        (v - TRUE_K[1, 2]) / TRUE_K[1, 1], 1.0])
        out.append((rvec, ray * z - rotation @ middle))
    return out


class TestBoard(unittest.TestCase):

    def test_the_printed_board_is_the_size_asked_for(self):
        image = camera_host.board_image((9, 6), 25.0, 300)
        square_px = round(25.0 / 25.4 * 300)
        self.assertEqual(image.shape, (7 * square_px + 2 * square_px,
                                       10 * square_px + 2 * square_px))

    def test_the_board_drawn_here_is_found(self):
        image = photograph((0.1, -0.1, 0.0), (-0.1, -0.06, 0.45))
        corners = camera_host.find_corners(image)
        self.assertIsNotNone(corners)
        self.assertEqual(len(corners), 54)


class TestCalibrate(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.images = [(f'p{i}', photograph(r, t)) for i, (r, t) in enumerate(poses())]

    def test_it_finds_the_lens_it_was_given(self):
        model, report = camera_host.calibrate(self.images, size=(WIDTH, HEIGHT))
        k = camera_model.intrinsics(model)
        self.assertLess(report['rms_px'], 0.3)
        # Within 1.5%: this renderer alone, with no distortion at all,
        # comes back about 1% short (451 of 455), from how it samples
        # small squares. The test is of the method, not the renderer.
        self.assertAlmostEqual(k.fx, 455.0, delta=455 * 0.015)
        self.assertAlmostEqual(k.fy, 455.0, delta=455 * 0.015)
        self.assertAlmostEqual(k.cx, 316.0, delta=4)
        self.assertAlmostEqual(k.cy, 243.0, delta=4)
        self.assertAlmostEqual(model.d[0], TRUE_D[0], delta=0.03)
        self.assertEqual(model.provenance, 'measured')

    def test_undistorting_with_it_agrees_with_the_true_lens(self):
        """The coefficients may trade off; what matters is where the pixels go."""
        model, report = camera_host.calibrate(self.images, size=(WIDTH, HEIGHT))
        u0, v0, u1, v1 = report['extent']
        truth = camera_model.CameraModel(
            WIDTH, HEIGHT, 't', 'plumb_bob', tuple(TRUE_K.ravel()), tuple(TRUE_D),
            (1, 0, 0, 0, 1, 0, 0, 0, 1), (0,) * 12, 'measured')
        # Inside the box the corners reached. Past it, the numbers are
        # extrapolation, and calibrate says so rather than this test. The
        # bound is the renderer's: its 1% short focal length (above) is
        # 2 to 2.5 px at 250 px from the centre. A wrong distortion fit
        # is tens of pixels at the edges, which is what this catches.
        inside = ((u0 + 5, v0 + 5), (u1 - 5, v0 + 5), (320, 240),
                  (u1 - 5, v1 - 5), (u0 + 5, v1 - 5))
        for u, v in inside:
            mine = camera_model.undistort_pixel(u, v, model)
            right = camera_model.undistort_pixel(u, v, truth)
            self.assertLess(math.hypot(mine[0] - right[0], mine[1] - right[1]), 2.5,
                            f'pixel ({u}, {v})')

    def test_a_photograph_with_a_wrong_corner_is_dropped_by_name(self):
        """
        One of these photographs has a corner found 19 px from where it is
        (the renderer's sampling, at the edge of a square). Kept, it moves
        the image centre 20 px; the fit drops it and says which.
        """
        _, report = camera_host.calibrate(self.images, size=(WIDTH, HEIGHT))
        self.assertEqual(report['rejected'], ['p7'])

    def test_the_file_it_writes_reads_back(self):
        model, _ = camera_host.calibrate(self.images, size=(WIDTH, HEIGHT))
        self.assertEqual(camera_model.loads(camera_model.dumps(model)), model)

    def test_boards_only_in_the_middle_are_refused(self):
        """The rule that makes a small reprojection error mean something."""
        middle = [(f'm{i}', photograph(r, t)) for i, (r, t) in
                  enumerate(poses(everywhere=False))]
        with self.assertRaisesRegex(ValueError, 'never reached part of the picture'):
            camera_host.calibrate(middle, size=(WIDTH, HEIGHT))

    def test_too_few_photographs_are_refused(self):
        with self.assertRaisesRegex(ValueError, 'at least'):
            camera_host.calibrate(self.images[:5], size=(WIDTH, HEIGHT))

    def test_photographs_at_another_size_are_refused(self):
        small = [(n, cv2.resize(i, (320, 240))) for n, i in self.images]
        with self.assertRaisesRegex(ValueError, 'one mode only'):
            camera_host.calibrate(small, size=(WIDTH, HEIGHT))


class TestSend(unittest.TestCase):

    def test_frames_reach_a_listener_intact(self):
        """The fake camera, over a real socket, read with the container's reader."""
        server = socket.socket()
        server.bind(('127.0.0.1', 0))
        server.listen(1)
        got = []

        def listen():
            connection, _ = server.accept()
            with connection:
                for _ in range(3):
                    got.append(frames.read_frame(connection.recv))

        thread = threading.Thread(target=listen)
        thread.start()
        sent = camera_host.send_frames(
            camera_host.FakeCamera(WIDTH, HEIGHT), server.getsockname(), 50.0,
            WIDTH, HEIGHT, limit=3, log=lambda *_: None)
        thread.join(5)
        server.close()
        self.assertEqual(sent, 3)
        self.assertEqual([f.sequence for f in got], [0, 1, 2])
        rgb = np.frombuffer(got[0].rgb, np.uint8).reshape(HEIGHT, WIDTH, 3)
        # Sent as RGB: the fake's green square is green, not swapped to blue.
        green = (rgb[:, :, 1] > 200) & (rgb[:, :, 0] < 80) & (rgb[:, :, 2] < 80)
        self.assertGreater(green.sum(), 500)


class TestCameraSource(unittest.TestCase):
    """Any camera the student has: a number, or a phone's stream address."""

    def test_a_number_is_a_camera_this_computer_sees(self):
        # As int: OpenCV reads the text '0' as a file name, not a camera.
        self.assertEqual(camera_host.camera_source('0'), 0)
        self.assertIsInstance(camera_host.camera_source('2'), int)

    def test_a_stream_address_is_passed_through(self):
        for url in ('http://192.168.1.20:8080/video', 'HTTPS://cam.local/x',
                    'rtsp://192.168.1.20:8554/live'):
            self.assertEqual(camera_host.camera_source(url), url)

    def test_anything_else_is_refused_with_a_reason(self):
        for bad in ('', 'webcam', '-1', 'file:///tmp/x.mp4', '0.5'):
            with self.assertRaises(ValueError):
                camera_host.camera_source(bad)


if __name__ == '__main__':
    unittest.main(verbosity=1)
