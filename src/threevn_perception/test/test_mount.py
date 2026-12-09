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
Solving the camera's pose, on stands this file tilts on purpose.

The camera here is the SO-101's: 0.723 m up, looking straight down. Each
test mounts it wrong by a known amount, makes the pixels that wrong
mount would see, and checks the solver finds the amount and the error
it leaves behind matches the lesson's arithmetic.
"""

import math

import numpy as np
import pytest
from threevn_perception.detector import intrinsics_from_fov
from threevn_perception.mount import (
    back_project,
    camera_link_pose,
    error_shape,
    leave_one_out,
    project,
    rotation_from_quaternion,
    rotation_from_rpy,
    rotation_from_vector,
    rpy_from_rotation,
    solve,
    vector_from_rotation,
)

K = intrinsics_from_fov(640, 480, 72.9)
#: From the profile: camera_link and the optical frame's fixed rotation.
LINK_XYZ = (0.226, 0.0, 0.723)
LINK_RPY = (0.0, 1.5707963, 0.0)
OPTICAL_RPY = (-1.5707963, 0.0, -1.5707963)
CLAIM_R = rotation_from_rpy(LINK_RPY) @ rotation_from_rpy(OPTICAL_RPY)
CLAIM_T = np.array(LINK_XYZ)


def bench_points(z=0.0175):
    """A grid on the bench, like make camera's, at the cube's centre height."""
    return np.array([(x, y, z) for x in (0.14, 0.20, 0.26, 0.32, 0.38)
                     for y in (-0.20, -0.13, -0.07, 0.07, 0.13, 0.20)])


def jaw_points():
    """What the arm gives: places on the bench, at more than one height."""
    rng = np.random.default_rng(7)
    xy = rng.uniform((0.14, -0.18), (0.36, 0.18), size=(14, 2))
    z = rng.choice((0.0175, 0.05, 0.09), size=(14, 1))
    return np.hstack([xy, z])


def mounted(tilt_deg=(0, 0, 0), shift=(0, 0, 0)):
    """The true pose of a camera mounted this far from the claim."""
    return (rotation_from_vector(np.radians(tilt_deg)) @ CLAIM_R,
            CLAIM_T + np.array(shift))


def test_the_claim_looks_straight_down_with_forward_up():
    """The optical frame's +z is base_link's -z, and the picture's up is forward."""
    assert CLAIM_R[:, 2] == pytest.approx((0, 0, -1), abs=1e-6)
    # Image v grows downward; the picture's top (smaller v) is +x, forward.
    near, far = project([(0.20, 0, 0), (0.30, 0, 0)], CLAIM_R, CLAIM_T, K)
    assert far[1] < near[1]


def test_the_point_under_the_camera_is_the_centre_of_the_picture():
    (u, v), = project([(0.226, 0.0, 0.0)], CLAIM_R, CLAIM_T, K)
    assert (u, v) == pytest.approx((320, 240), abs=1e-3)


def test_back_project_undoes_project():
    points = bench_points()
    pixels = project(points, CLAIM_R, CLAIM_T, K)
    for point, pixel in zip(points, pixels):
        assert back_project(pixel, CLAIM_R, CLAIM_T, K, point[2]) == \
            pytest.approx(point, abs=1e-9)


def test_a_one_degree_tilt_moves_every_estimate_about_13_mm():
    """The lesson's number: 0.723 x tan(1 deg), the same in every direction."""
    rotation, translation = mounted(tilt_deg=(1, 0, 0))
    points = bench_points()
    pixels = project(points, rotation, translation, K)
    errors = np.array([back_project(p, CLAIM_R, CLAIM_T, K, q[2])[:2] - q[:2]
                       for p, q in zip(pixels, points)])
    shape = error_shape(points[:, :2], errors, LINK_XYZ[:2])
    # The claimed camera, looking straight down, puts the point it sees at
    # the centre where the tilted one sees a point about 12.3 mm over.
    assert math.hypot(shape.constant_x, shape.constant_y) * 1000 == \
        pytest.approx(0.7055 * math.tan(math.radians(1)) * 1000, abs=0.6)
    assert shape.median * 1000 == pytest.approx(12.3, abs=1.0)
    # And none of it reads as growth: a tilt is the constant signature.
    assert abs(shape.outward_per_m * 100) < 0.3


def test_a_wrong_height_grows_with_distance_from_the_nadir():
    """10 mm too high: about 1.4 mm per 100 mm, inward, and nothing constant."""
    rotation, translation = mounted(shift=(0, 0, 0.010))
    points = bench_points()
    pixels = project(points, rotation, translation, K)
    errors = np.array([back_project(p, CLAIM_R, CLAIM_T, K, q[2])[:2] - q[:2]
                       for p, q in zip(pixels, points)])
    shape = error_shape(points[:, :2], errors, LINK_XYZ[:2])
    # outward_per_m is metres per metre: times 100 is mm per 100 mm.
    assert shape.outward_per_m * 100 == pytest.approx(-1.4, abs=0.1)
    assert abs(shape.constant_x) < 0.001 and abs(shape.constant_y) < 0.001


@pytest.mark.parametrize('tilt, shift', [
    ((1.0, 0.0, 0.0), (0, 0, 0)),
    ((0.0, -0.7, 0.0), (0.004, -0.003, 0.0)),
    ((0.3, 0.4, 2.0), (0.0, 0.0, 0.012)),
])
def test_the_solver_finds_the_mount_error(tilt, shift):
    rotation, translation = mounted(tilt, shift)
    points = jaw_points()
    pixels = project(points, rotation, translation, K)
    fit = solve(points, pixels, K, CLAIM_R, CLAIM_T)
    assert fit.rms_px < 1e-4
    assert fit.tilt_deg == pytest.approx(tilt, abs=1e-4)
    assert fit.shift_m == pytest.approx(shift, abs=1e-6)


def test_noise_is_reported_as_uncertainty_not_hidden():
    """A third of a pixel of noise: the answer is near, and says how near."""
    rotation, translation = mounted((0.8, -0.5, 1.0), (0.003, 0.0, 0.008))
    points = jaw_points()
    rng = np.random.default_rng(1)
    pixels = project(points, rotation, translation, K) + rng.normal(0, 0.33, (14, 2))
    fit = solve(points, pixels, K, CLAIM_R, CLAIM_T)
    assert fit.rms_px == pytest.approx(0.33, abs=0.15)
    for found, true, sigma in zip(fit.tilt_deg, (0.8, -0.5, 1.0), fit.sigma_tilt_deg):
        assert abs(found - true) < 4 * sigma
        assert sigma < 0.5


def test_points_in_a_clump_give_a_large_uncertainty():
    """Six points within 2 cm cannot pin a tilt, and the fit admits it."""
    rotation, translation = mounted((0.5, 0.0, 0.0))
    rng = np.random.default_rng(3)
    clump = np.column_stack([rng.uniform(0.22, 0.24, 8), rng.uniform(-0.01, 0.01, 8),
                             np.full(8, 0.0175)])
    pixels = project(clump, rotation, translation, K) + rng.normal(0, 0.3, (8, 2))
    spread = solve(jaw_points(), project(jaw_points(), rotation, translation, K)
                   + rng.normal(0, 0.3, (14, 2)), K, CLAIM_R, CLAIM_T)
    clumped = solve(clump, pixels, K, CLAIM_R, CLAIM_T)
    assert clumped.sigma_tilt_deg[0] > 5 * spread.sigma_tilt_deg[0]


def test_leave_one_out_measures_the_error_after_the_fix():
    """Mount it wrong, solve, and the error left on unseen points is the noise's."""
    rotation, translation = mounted((1.0, 0.5, 0.0), (0.0, 0.0, 0.01))
    points = jaw_points()
    rng = np.random.default_rng(5)
    pixels = project(points, rotation, translation, K) + rng.normal(0, 0.3, (14, 2))
    errors = leave_one_out(points, pixels, K, CLAIM_R, CLAIM_T)
    size = np.hypot(errors[:, 0], errors[:, 1])
    # A third of a pixel is half a millimetre on the bench; well under 2 mm.
    assert np.median(size) < 0.002


def test_too_few_points_are_refused():
    points = jaw_points()[:5]
    with pytest.raises(ValueError, match='at least 6'):
        solve(points, project(points, CLAIM_R, CLAIM_T, K), K, CLAIM_R, CLAIM_T)


def test_the_profile_numbers_round_trip_through_a_fit():
    """No error: the fit gives back exactly what the profile says."""
    points = jaw_points()
    fit = solve(points, project(points, CLAIM_R, CLAIM_T, K), K, CLAIM_R, CLAIM_T)
    xyz, rpy = camera_link_pose(fit, OPTICAL_RPY)
    assert xyz == pytest.approx(LINK_XYZ, abs=1e-9)
    assert rotation_from_rpy(rpy) == pytest.approx(rotation_from_rpy(LINK_RPY), abs=1e-6)


def test_a_tilted_mount_round_trips_into_profile_numbers():
    """Near pitch 90 deg the three numbers are awkward; the matrix must still agree."""
    rotation, translation = mounted((0.6, -0.4, 3.0), (0.002, 0.001, -0.005))
    points = jaw_points()
    fit = solve(points, project(points, rotation, translation, K), K, CLAIM_R, CLAIM_T)
    xyz, rpy = camera_link_pose(fit, OPTICAL_RPY)
    link = rotation_from_rpy(rpy) @ rotation_from_rpy(OPTICAL_RPY)
    assert link == pytest.approx(rotation, abs=1e-6)
    assert xyz == pytest.approx(translation, abs=1e-7)


@pytest.mark.parametrize('rpy', [(0.1, 0.2, 0.3), (0, 1.5707963, 0), (-2.0, 0.4, 2.5),
                                 (0.01, 1.56, -0.02)])
def test_rpy_round_trips(rpy):
    r = rotation_from_rpy(rpy)
    assert rotation_from_rpy(rpy_from_rotation(r)) == pytest.approx(r, abs=1e-9)


@pytest.mark.parametrize('w', [(0.1, -0.2, 0.3), (0, 0, 0), (0, 0, 3.0), (1e-9, 0, 0)])
def test_rotation_vectors_round_trip(w):
    assert vector_from_rotation(rotation_from_vector(w)) == pytest.approx(w, abs=1e-9)


def test_quaternions_agree_with_rpy():
    """A yaw of 90 deg as a quaternion (0, 0, sin 45, cos 45)."""
    s = math.sqrt(0.5)
    assert rotation_from_quaternion((0, 0, s, s)) == pytest.approx(
        rotation_from_rpy((0, 0, math.pi / 2)), abs=1e-12)
