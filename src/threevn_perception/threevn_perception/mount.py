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
Where the camera really is: its pose, solved from points the arm knows.

The profile says where the camera is mounted. That is a claim about a
stand, and a stand tilted by 1 degree moves every estimate on the bench
by about 13 mm. No spirit level reads 0.16 degrees, which is what
keeping that under 2 mm needs, so the pose is measured from the picture.

The method: a handful of points whose positions in `base_link` are
known some other way (the simulator's truth, or the arm's own jaw), each
seen at a pixel. Find the camera pose that best explains every pair, by
least squares on the pixel error, starting from the profile's claim.
That is the perspective-n-point problem, solved here in numpy so the
robot image needs no OpenCV and the tests need no camera.

Three things come back, and each is reported, not just the pose:

  * how far the pose is from the claim, as tilts about base_link's axes
    and a shift in millimetres, because that is what a person adjusts;
  * how well the pose is KNOWN, from the fit's own spread, because a
    pose solved from six points in a clump is a guess with decimals;
  * the error each point would have had if it had been left out of the
    fit (leave-one-out), because an error measured on the points that
    made the fit flatters it.
"""

import collections
import math

import numpy as np

#: What a solve returns. rotation and translation are the OPTICAL frame
#: in base_link (what a TF lookup of (base_link, camera_optical_frame)
#: gives). tilt_deg is the rotation from the claim to the fit, as a
#: rotation vector in base_link (x, y, z), in degrees; shift_m the
#: translation difference. sigma_tilt_deg and sigma_shift_m are one
#: standard deviation of each, from the fit's own residuals.
MountFit = collections.namedtuple(
    'MountFit',
    'rotation translation rms_px residuals_px tilt_deg shift_m '
    'sigma_tilt_deg sigma_shift_m')

#: The fewest points a pose is solved from. Three points determine a
#: pose up to four ambiguous answers; six leave room to see the error.
MIN_POINTS = 6


def rotation_from_vector(w):
    """Rodrigues: the rotation matrix of rotation vector `w` (radians)."""
    w = np.asarray(w, dtype=float)
    angle = float(np.linalg.norm(w))
    if angle < 1e-15:
        return np.eye(3)
    axis = w / angle
    x, y, z = axis
    skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + math.sin(angle) * skew + (1 - math.cos(angle)) * skew @ skew


def vector_from_rotation(r):
    """The rotation vector (radians) of rotation matrix `r`."""
    r = np.asarray(r, dtype=float)
    cos = max(-1.0, min(1.0, (np.trace(r) - 1.0) / 2.0))
    angle = math.acos(cos)
    if angle < 1e-12:
        return np.zeros(3)
    if math.pi - angle < 1e-6:
        # Half a turn: the axis comes from the symmetric part.
        axis = np.sqrt(np.maximum((np.diag(r) + 1.0) / 2.0, 0.0))
        axis *= np.sign([r[2, 1] - r[1, 2] or 1, r[0, 2] - r[2, 0] or 1,
                         r[1, 0] - r[0, 1] or 1])
        return axis / np.linalg.norm(axis) * angle
    w = np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]])
    return w / (2.0 * math.sin(angle)) * angle


def rotation_from_quaternion(q):
    """The rotation matrix of unit quaternion (x, y, z, w)."""
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def rotation_from_rpy(rpy):
    """URDF's convention: fixed-axis roll about x, then pitch y, then yaw z."""
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(p),
                              math.sin(p), math.cos(y), math.sin(y))
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def rpy_from_rotation(r):
    """
    URDF roll, pitch, yaw for rotation matrix `r`.

    Near a pitch of 90 degrees, which a camera looking straight down
    has, roll and yaw describe almost the same motion and can come out
    as large opposite numbers. The matrix is what matters: the tests
    check the round trip, not the three numbers.
    """
    r = np.asarray(r, dtype=float)
    pitch = math.asin(max(-1.0, min(1.0, -r[2, 0])))
    if abs(math.cos(pitch)) < 1e-9:
        # Exactly at the singularity: put it all in roll.
        return (math.atan2(-r[1, 2], r[1, 1]), pitch, 0.0)
    return (math.atan2(r[2, 1], r[2, 2]), pitch, math.atan2(r[1, 0], r[0, 0]))


def project(points, rotation, translation, k):
    """
    Pixels, through a perfect pinhole, of `points` (n, 3) in base_link.

    rotation and translation are the optical frame in base_link; k the
    pinhole intrinsics (fx, fy, cx, cy). Points behind the camera come
    back as NaN rather than as a plausible pixel on the wrong side.
    """
    points = np.atleast_2d(np.asarray(points, dtype=float))
    camera = (points - np.asarray(translation)) @ np.asarray(rotation)
    z = camera[:, 2]
    with np.errstate(divide='ignore', invalid='ignore'):
        u = np.where(z > 0, k.cx + k.fx * camera[:, 0] / z, np.nan)
        v = np.where(z > 0, k.cy + k.fy * camera[:, 1] / z, np.nan)
    return np.column_stack([u, v])


def back_project(pixel, rotation, translation, k, plane_z):
    """
    Where the ray through `pixel` meets the plane z = plane_z in base_link.

    The same arithmetic as `detector.ray_onto_plane`, over a matrix
    rather than a quaternion. Raises ValueError for a ray that never
    reaches the plane.
    """
    ray = np.asarray(rotation) @ np.array(
        [(pixel[0] - k.cx) / k.fx, (pixel[1] - k.cy) / k.fy, 1.0])
    if abs(ray[2]) < 1e-12:
        raise ValueError('the ray is parallel to the plane')
    scale = (plane_z - translation[2]) / ray[2]
    if scale <= 0:
        raise ValueError('the plane is behind the camera')
    return np.asarray(translation, dtype=float) + scale * ray


def _pose(params, rotation0, translation0):
    return (rotation_from_vector(params[:3]) @ rotation0,
            np.asarray(translation0, dtype=float) + params[3:])


def _residuals(params, points, pixels, rotation0, translation0, k):
    rotation, translation = _pose(params, rotation0, translation0)
    return (project(points, rotation, translation, k) - pixels).ravel()


def solve(points, pixels, k, rotation0, translation0, iterations=100):
    """
    Return the MountFit that best explains `pixels` (n, 2) of `points` (n, 3).

    Pixels must already be undistorted (camera_model.undistort_pixel):
    this is a pinhole fit. rotation0 and translation0 are where the fit
    starts, the profile's claim; they are also what tilt_deg and shift_m
    are measured from.

    Levenberg-Marquardt over six numbers: a rotation vector applied in
    base_link and a shift. The Jacobian is taken numerically; six
    unknowns and a few dozen pixels make that cheap and keep the
    arithmetic short enough to read.
    """
    points = np.asarray(points, dtype=float)
    pixels = np.asarray(pixels, dtype=float)
    if len(points) != len(pixels):
        raise ValueError('points and pixels differ in number')
    if len(points) < MIN_POINTS:
        raise ValueError(f'{len(points)} points; at least {MIN_POINTS} are needed')
    rotation0 = np.asarray(rotation0, dtype=float)
    args = (points, pixels, rotation0, translation0, k)

    params = np.zeros(6)
    error = _residuals(params, *args)
    if not np.all(np.isfinite(error)):
        raise ValueError('a point is behind the claimed camera; the claim is '
                         'too far from the truth to start from')
    damping = 1e-3
    for _ in range(iterations):
        jac = _jacobian(params, args)
        normal = jac.T @ jac
        gradient = jac.T @ error
        cost = error @ error
        improved = False
        while damping < 1e10:
            step = -np.linalg.solve(normal + damping * np.diag(np.diag(normal) + 1e-12),
                                    gradient)
            trial = _residuals(params + step, *args)
            if np.all(np.isfinite(trial)) and trial @ trial < cost:
                params, error = params + step, trial
                damping = max(damping / 10.0, 1e-12)
                improved = True
                break
            damping *= 10.0
        if not improved or np.linalg.norm(step) < 1e-12:
            break

    rotation, translation = _pose(params, rotation0, translation0)
    n = len(points)
    dof = max(2 * n - 6, 1)
    rms = math.sqrt(float(error @ error) / (2 * n))
    # The fit's spread: pixel noise estimated from what is left over,
    # carried through the normal equations. A clump of points gives a
    # large spread here even when the residuals are tiny.
    jac = _jacobian(params, args)
    variance = float(error @ error) / dof
    try:
        covariance = np.linalg.inv(jac.T @ jac) * variance
        sigma = np.sqrt(np.maximum(np.diag(covariance), 0.0))
    except np.linalg.LinAlgError:
        sigma = np.full(6, np.inf)
    return MountFit(
        rotation=rotation, translation=translation, rms_px=rms,
        residuals_px=error.reshape(-1, 2),
        tilt_deg=np.degrees(params[:3]), shift_m=params[3:].copy(),
        sigma_tilt_deg=np.degrees(sigma[:3]), sigma_shift_m=sigma[3:])


def _jacobian(params, args, eps=1e-7):
    columns = []
    for i in range(6):
        delta = np.zeros(6)
        delta[i] = eps
        columns.append((_residuals(params + delta, *args)
                        - _residuals(params - delta, *args)) / (2 * eps))
    return np.column_stack(columns)


def leave_one_out(points, pixels, k, rotation0, translation0):
    """
    Return, for each point, its (x, y) error with the pose fitted without it.

    The honest error of the whole chain: the pose is solved from every
    other point, then this point's pixel is turned back into metres on
    the plane at its own height, and compared with where it was. A point
    the fit never saw cannot have been fitted to.
    """
    points = np.asarray(points, dtype=float)
    pixels = np.asarray(pixels, dtype=float)
    errors = []
    for i in range(len(points)):
        keep = np.arange(len(points)) != i
        fit = solve(points[keep], pixels[keep], k, rotation0, translation0)
        seen = back_project(pixels[i], fit.rotation, fit.translation, k,
                            points[i][2])
        errors.append(seen[:2] - points[i][:2])
    return np.array(errors)


#: The shape of an error over the bench: the part that is the same
#: everywhere, and the part that grows with distance from the point
#: under the camera. See error_shape().
ErrorShape = collections.namedtuple(
    'ErrorShape', 'median worst constant_x constant_y outward_per_m')


def error_shape(truth_xy, errors_xy, nadir_xy):
    """
    Take an error over the bench apart, as the camera lesson does.

    The constant part is the mean error, as a vector: a tilt, or half a
    pixel. The growing part is the outward component of each error,
    fitted against distance from the point under the camera (`nadir_xy`)
    by least squares: a wrong height. Different causes, different
    signatures, which is why it is reported as two parts and not one.
    """
    truth_xy = np.asarray(truth_xy, dtype=float)
    errors_xy = np.asarray(errors_xy, dtype=float)
    size = np.hypot(errors_xy[:, 0], errors_xy[:, 1])
    offset = truth_xy - np.asarray(nadir_xy, dtype=float)
    # Both parts fitted together, by linear least squares:
    #     error = (cx, cy) + s * (offset from the nadir)
    # Fitted one after the other, each steals from the other whenever the
    # places are not centred on the nadir: a constant offset read as
    # growth (a 1 deg tilt came out as -11 mm per 100 mm), or growth read
    # as a constant. Together, a tilt is all constant and a wrong height
    # is all growth, as the geometry says.
    n = len(errors_xy)
    design = np.zeros((2 * n, 3))
    design[0::2, 0] = 1.0
    design[1::2, 1] = 1.0
    design[0::2, 2] = offset[:, 0]
    design[1::2, 2] = offset[:, 1]
    (cx, cy, slope), *_ = np.linalg.lstsq(design, errors_xy.ravel(), rcond=None)
    return ErrorShape(
        median=float(np.median(size)), worst=float(size.max()),
        constant_x=float(cx), constant_y=float(cy), outward_per_m=float(slope))


def camera_link_pose(fit, optical_rpy):
    """
    Return (xyz, rpy) for the profile's camera block, from a fit.

    The fit is the optical frame; the profile places camera_link, one
    fixed rotation (optical_rpy) away, at the same origin. These are the
    numbers that go back into the profile, labelled measured.
    """
    link = fit.rotation @ rotation_from_rpy(optical_rpy).T
    return tuple(float(x) for x in fit.translation), rpy_from_rotation(link)
