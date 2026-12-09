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
A real camera's numbers, on lenses this file makes up.

Every lens here has known coefficients, so undistortion is checked
against the answer, not against another library's opinion of it.
"""

import os

import pytest
from threevn_perception import camera_model
from threevn_perception.camera_model import (
    distort_pixel,
    dumps,
    from_fov,
    intrinsics,
    loads,
    undistort_pixel,
)

#: A cheap wide webcam's kind of lens: strong barrel distortion, a
#: little decentring. Not any particular camera's numbers.
BARREL = (-0.32, 0.12, 0.0008, -0.0005, -0.02)

#: The committed file the bridge publishes before a calibration exists.
COMMITTED = os.path.join(
    os.path.dirname(__file__), '..', '..', 'threevn_robot_description', 'config',
    'so101_overhead_camera.yaml')


def lens(d=BARREL):
    return from_fov(640, 480, 72.9)._replace(d=d, provenance='measured')


def test_the_assumed_camera_is_the_simulated_one():
    """The same fx the lesson checks by hand: 320 / tan(36.45 deg)."""
    model = from_fov(640, 480, 72.9)
    k = intrinsics(model)
    assert k.fx == pytest.approx(433.245, abs=1e-3)
    assert (k.cx, k.cy) == (320.0, 240.0)
    assert model.provenance == 'assumed'
    assert not any(model.d)


def test_a_perfect_lens_leaves_every_pixel_where_it_was():
    model = from_fov(640, 480, 72.9)
    assert undistort_pixel(12.3, 470.1, model) == (12.3, 470.1)


@pytest.mark.parametrize('u, v', [(320, 240), (10, 10), (630, 470), (5, 240),
                                  (320, 2), (100, 400)])
def test_undistort_inverts_the_lens_across_the_picture(u, v):
    """The corners are where it matters, and where a five-step loop falls short."""
    model = lens()
    du, dv = distort_pixel(u, v, model)
    back = undistort_pixel(du, dv, model)
    assert back == pytest.approx((u, v), abs=1e-6)


def test_barrel_distortion_pulls_the_corners_in():
    """The sign a lesson's numbers depend on: barrel moves a corner towards the centre."""
    du, dv = distort_pixel(10, 10, lens())
    assert 10 < du < 320 and 10 < dv < 240
    # And by enough to matter: tens of pixels, which is centimetres on the bench.
    assert du - 10 > 10


def test_the_centre_does_not_move():
    assert distort_pixel(320, 240, lens()) == pytest.approx((320, 240))


def test_coefficients_that_are_not_a_lens_are_refused():
    """A wild k1 folds the picture over; there is no pixel to return, so it says so."""
    folded = lens((-3.0, 0.0, 0.0, 0.0, 0.0))
    with pytest.raises(ValueError, match='did not settle'):
        undistort_pixel(5, 5, folded)


def test_the_file_round_trips():
    model = lens()
    again = loads(dumps(model, comment='measured 2026-12-03\nwith 24 boards'))
    assert again == model


def test_the_comment_survives_as_yaml_comments():
    text = dumps(lens(), comment='first line\n\nthird line')
    assert text.startswith('# first line\n#\n# third line\n')


def test_a_distortion_model_other_than_plumb_bob_is_refused():
    text = dumps(lens()).replace('plumb_bob', 'equidistant')
    with pytest.raises(ValueError, match='only plumb_bob'):
        loads(text)


def test_the_wrong_number_of_coefficients_is_refused():
    text = dumps(lens()._replace(d=(0.1, 0.2, 0.0, 0.0, 0.0)))
    text = text.replace('rows: 1\n  cols: 5\n  data: [0.1, 0.2, 0.0, 0.0, 0.0]',
                        'rows: 1\n  cols: 4\n  data: [0.1, 0.2, 0.0, 0.0]')
    with pytest.raises(ValueError, match='5 coefficients'):
        loads(text)


def test_an_unknown_provenance_is_refused():
    text = dumps(lens()).replace('provenance: measured', 'provenance: guessed')
    with pytest.raises(ValueError, match='provenance'):
        loads(text)


def test_the_committed_file_is_the_assumed_camera_the_profile_describes():
    """
    Until a calibration replaces it, the file the bridge publishes is
    the pinhole the profile describes, and says it is assumed.
    """
    yaml = pytest.importorskip('yaml')
    model = camera_model.load(COMMITTED)
    profile_path = os.path.join(os.path.dirname(COMMITTED), 'so101_follower.yaml')
    with open(profile_path, encoding='utf-8') as f:
        camera = yaml.safe_load(f)['sensors']['camera']
    assert (model.width, model.height) == (camera['width'], camera['height'])
    if model.provenance == 'assumed':
        expected = from_fov(camera['width'], camera['height'], camera['hfov_deg'])
        assert model.k == pytest.approx(expected.k, abs=1e-6)
        assert not any(model.d)
    assert os.path.basename(COMMITTED) == camera['camera_info']
