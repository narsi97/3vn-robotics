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
A real camera's numbers: intrinsics, lens distortion, and the file they live in.

The simulated camera is a perfect pinhole, so `detector.py` can turn a
pixel into a ray with four numbers. A real lens also bends the picture,
most at its edges, and five more numbers (the `plumb_bob` model ROS
uses) say how. Before the pinhole model may be used on a real pixel,
that bending is taken out: `undistort_pixel()`.

The numbers are measured by calibration (scripts/camera_host.py
calibrate) and kept in the file format ROS's camera_info_manager reads,
so `ros2 run camera_calibration` and this project agree about them. One
key is added, `provenance`: `assumed` until a calibration has measured
the camera, `measured` after. The same word the servo zeros carry.

Pure functions: no rclpy, no OpenCV. The host side has OpenCV; the
robot image does not need it to use what OpenCV measured.
"""

import collections
import math

import yaml

from threevn_perception.detector import Intrinsics

#: Everything a camera_info file says, as plain numbers.
#: k: 3x3 row-major; d: distortion coefficients (k1 k2 p1 p2 k3);
#: r: 3x3 rectification; p: 3x4 projection, all as flat tuples.
CameraModel = collections.namedtuple(
    'CameraModel', 'width height name distortion_model k d r p provenance')

PROVENANCE = ('assumed', 'measured')

#: Undistortion is iterative; past this many steps without settling, the
#: coefficients are not a lens (or the pixel is far outside the picture).
UNDISTORT_ITERATIONS = 50
UNDISTORT_TOLERANCE = 1e-12


def from_fov(width, height, hfov_deg, name='camera'):
    """
    Return the model a perfect pinhole with this field of view would have.

    What a camera is assumed to be before it has been calibrated, and
    exactly what the simulator renders: no distortion, the centre in the
    middle, square pixels. Labelled `assumed`.
    """
    fx = (width / 2.0) / math.tan(math.radians(hfov_deg) / 2.0)
    cx, cy = width / 2.0, height / 2.0
    return CameraModel(
        width=width, height=height, name=name, distortion_model='plumb_bob',
        k=(fx, 0.0, cx, 0.0, fx, cy, 0.0, 0.0, 1.0),
        d=(0.0, 0.0, 0.0, 0.0, 0.0),
        r=(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0),
        p=(fx, 0.0, cx, 0.0, 0.0, fx, cy, 0.0, 0.0, 0.0, 1.0, 0.0),
        provenance='assumed')


def intrinsics(model):
    """Return the pinhole part, as `detector.py` uses it."""
    return Intrinsics(fx=model.k[0], fy=model.k[4], cx=model.k[2], cy=model.k[5])


def _matrix(node, rows, cols, key):
    if not isinstance(node, dict) or 'data' not in node:
        raise ValueError(f'{key}: expected rows, cols and data')
    data = tuple(float(x) for x in node['data'])
    if len(data) != rows * cols:
        raise ValueError(f'{key}: expected {rows * cols} numbers, got {len(data)}')
    return data


def loads(text):
    """
    Read a camera_info YAML document.

    Refuses rather than guesses: a missing matrix, the wrong number of
    coefficients, or a distortion model other than plumb_bob. A model
    quietly read as plumb_bob when it is not is a picture undistorted
    with the wrong formula, which looks fine in the middle and is wrong
    at the edges, exactly where nobody looks first.
    """
    doc = yaml.safe_load(text)
    if not isinstance(doc, dict):
        raise ValueError('not a camera_info document')
    model = doc.get('distortion_model', 'plumb_bob')
    if model != 'plumb_bob':
        raise ValueError(f'distortion model {model!r}: only plumb_bob is handled')
    d = tuple(float(x) for x in doc['distortion_coefficients']['data'])
    if len(d) != 5:
        raise ValueError(f'plumb_bob has 5 coefficients, the file has {len(d)}')
    provenance = doc.get('provenance', 'assumed')
    if provenance not in PROVENANCE:
        raise ValueError(f'provenance {provenance!r} is not one of {PROVENANCE}')
    return CameraModel(
        width=int(doc['image_width']), height=int(doc['image_height']),
        name=str(doc.get('camera_name', 'camera')), distortion_model=model,
        k=_matrix(doc['camera_matrix'], 3, 3, 'camera_matrix'),
        d=d,
        r=_matrix(doc.get('rectification_matrix',
                          {'data': (1, 0, 0, 0, 1, 0, 0, 0, 1)}), 3, 3,
                  'rectification_matrix'),
        p=_matrix(doc['projection_matrix'], 3, 4, 'projection_matrix'),
        provenance=provenance)


def load(path):
    """Read a camera_info YAML file."""
    with open(path, encoding='utf-8') as f:
        return loads(f.read())


def dumps(model, comment=''):
    """
    Write a camera_info YAML document, in camera_info_manager's layout.

    `comment` goes at the top, one `#` line per line: where the numbers
    came from, which a file of bare numbers otherwise loses.
    """
    def block(rows, cols, data):
        return {'rows': rows, 'cols': cols, 'data': [float(x) for x in data]}

    doc = {
        'image_width': int(model.width),
        'image_height': int(model.height),
        'camera_name': model.name,
        'provenance': model.provenance,
        'camera_matrix': block(3, 3, model.k),
        'distortion_model': model.distortion_model,
        'distortion_coefficients': block(1, 5, model.d),
        'rectification_matrix': block(3, 3, model.r),
        'projection_matrix': block(3, 4, model.p),
    }
    head = ''.join(f'# {line}\n'.rstrip() + '\n' if line else '#\n'
                   for line in comment.splitlines())
    return head + yaml.safe_dump(doc, sort_keys=False, default_flow_style=None)


def _distort_normalised(x, y, d):
    k1, k2, p1, p2, k3 = d
    r2 = x * x + y * y
    radial = 1.0 + r2 * (k1 + r2 * (k2 + r2 * k3))
    xd = x * radial + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x)
    yd = y * radial + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y
    return xd, yd


def distort_pixel(u, v, model):
    """
    Return where a perfect pinhole's pixel (u, v) lands through this lens.

    The forward direction: what the lens does. Used by the tests to make
    distorted pixels with known answers, and by nothing that measures.
    """
    k = intrinsics(model)
    x, y = (u - k.cx) / k.fx, (v - k.cy) / k.fy
    xd, yd = _distort_normalised(x, y, model.d)
    return k.cx + k.fx * xd, k.cy + k.fy * yd


def _lens_jacobian(x, y, d):
    """d(xd, yd) / d(x, y) of the plumb_bob model, analytically."""
    k1, k2, p1, p2, k3 = d
    r2 = x * x + y * y
    radial = 1.0 + r2 * (k1 + r2 * (k2 + r2 * k3))
    slope = k1 + r2 * (2.0 * k2 + 3.0 * k3 * r2)
    cross = 2.0 * x * y * slope + 2.0 * p1 * x + 2.0 * p2 * y
    return (radial + 2.0 * x * x * slope + 2.0 * p1 * y + 6.0 * p2 * x, cross,
            cross, radial + 2.0 * y * y * slope + 6.0 * p1 * y + 2.0 * p2 * x)


def undistort_pixel(u, v, model):
    """
    Return the pixel a perfect pinhole would have put this point at.

    The lens's bending has no closed-form inverse, so it is solved with
    Newton's method from the distorted point. Not the fixed-point loop
    OpenCV's undistortPoints runs by default: that loop does not
    converge at the corners of a strongly barrelled lens, which a cheap
    wide webcam is, and the corners are where the answer matters most.

    With all five coefficients zero this returns (u, v) unchanged, so it
    is safe to call on the simulated camera too.

    Raises ValueError if it does not settle, or settles where the lens
    folds the picture over (the bending's Jacobian is not positive), which
    means the coefficients are not a lens there: a calibration from boards
    that never reached that part of the picture can produce exactly that.
    """
    if not any(model.d):
        return float(u), float(v)
    k = intrinsics(model)
    xd, yd = (u - k.cx) / k.fx, (v - k.cy) / k.fy
    x, y = xd, yd
    for _ in range(UNDISTORT_ITERATIONS):
        fx_, fy_ = _distort_normalised(x, y, model.d)
        ex, ey = fx_ - xd, fy_ - yd
        a, b, c, e = _lens_jacobian(x, y, model.d)
        det = a * e - b * c
        if det <= 0:
            break
        if abs(ex) < UNDISTORT_TOLERANCE and abs(ey) < UNDISTORT_TOLERANCE:
            return k.cx + k.fx * x, k.cy + k.fy * y
        x -= (e * ex - b * ey) / det
        y -= (a * ey - c * ex) / det
    raise ValueError(
        f'undistorting pixel ({u:.1f}, {v:.1f}) did not settle: the '
        f'distortion coefficients {model.d} do not describe a lens there. '
        f'Calibrate again with boards that reach that part of the picture.')


def from_camera_info(msg):
    """Return a CameraModel from a sensor_msgs/CameraInfo message."""
    d = tuple(msg.d) if len(msg.d) else (0.0,) * 5
    if len(d) != 5:
        raise ValueError(f'expected 5 plumb_bob coefficients, got {len(d)}')
    return CameraModel(
        width=msg.width, height=msg.height, name='camera',
        distortion_model=msg.distortion_model or 'plumb_bob',
        k=tuple(msg.k), d=d, r=tuple(msg.r), p=tuple(msg.p),
        # A message does not say whether its numbers were measured.
        provenance=None)
