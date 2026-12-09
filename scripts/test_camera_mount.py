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
camera_mount's analysis, on a saved session from a stand mounted 1 deg out.

No arm and no ROS: the pairs a real session would save are made here
from a known wrong mount and a known lens, written to a file, read back
the way `make camera-mount ARGS="--pairs ..."` reads them, and analysed.

    make camera-host-test
"""

import os
import sys
import tempfile
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(os.path.dirname(HERE), 'src', 'threevn_perception'))
import camera_mount  # noqa: E402
from threevn_perception import camera_model, mount  # noqa: E402

LINK_RPY = (0.0, 1.5707963, 0.0)
OPTICAL_RPY = (-1.5707963, 0.0, -1.5707963)
CLAIM_R = mount.rotation_from_rpy(LINK_RPY) @ mount.rotation_from_rpy(OPTICAL_RPY)
CLAIM_T = np.array([0.226, 0.0, 0.723])
LENS = camera_model.from_fov(640, 480, 72.9)._replace(
    d=(-0.28, 0.09, 0.0, 0.0, 0.0), provenance='measured')


def session(tilt_deg=(1.0, 0.0, 0.0), shift=(0.0, 0.0, 0.0), noise_px=0.3):
    """Pairs a real session would save: the arm's truth, the camera's raw pixel."""
    true_r = mount.rotation_from_vector(np.radians(tilt_deg)) @ CLAIM_R
    true_t = CLAIM_T + np.array(shift)
    rng = np.random.default_rng(2)
    points = np.column_stack([rng.uniform(0.14, 0.36, 12), rng.uniform(-0.18, 0.18, 12),
                              np.full(12, 0.0175)])
    ideal = mount.project(points, true_r, true_t, camera_model.intrinsics(LENS))
    ideal += rng.normal(0, noise_px, ideal.shape)
    raw = [camera_model.distort_pixel(u, v, LENS) for u, v in ideal]
    return [(tuple(p), tuple(q)) for p, q in zip(points, raw)]


class TestAnalyse(unittest.TestCase):

    def run_saved(self, pairs, lens=LENS):
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, 'pairs.yaml')
            camera_mount.save_pairs(path, pairs, {
                'camera_info': camera_model.dumps(lens),
                'claim_rotation': CLAIM_R.tolist(), 'claim_origin': CLAIM_T.tolist()})
            loaded, doc = camera_mount.load_pairs(path)
        lines = []
        fit = camera_mount.analyse(loaded, camera_model.loads(doc['camera_info']),
                                   np.array(doc['claim_rotation']),
                                   np.array(doc['claim_origin']), OPTICAL_RPY,
                                   out=lines.append)
        return fit, '\n'.join(lines)

    def test_a_one_degree_stand_is_found_and_undone(self):
        fit, text = self.run_saved(session())
        self.assertAlmostEqual(fit.tilt_deg[0], 1.0, delta=3 * fit.sigma_tilt_deg[0] + 0.02)
        # Before: the lesson's 13 mm, constant. After: about the noise.
        self.assertIn('with the pose the profile claims', text)
        before = text.split('with the solved pose')[0]
        self.assertRegex(before, r'median 1[1-4]\.\d mm')
        after = text.split('with the solved pose')[1]
        self.assertRegex(after, r'median [0-1]\.\d mm')

    def test_the_profile_numbers_put_the_camera_where_it_is(self):
        tilt, shift = (0.4, -0.6, 2.0), (0.003, -0.002, 0.009)
        fit, text = self.run_saved(session(tilt, shift, noise_px=0.0))
        xyz, rpy = mount.camera_link_pose(fit, OPTICAL_RPY)
        true_r = mount.rotation_from_vector(np.radians(tilt)) @ CLAIM_R
        link = mount.rotation_from_rpy(rpy) @ mount.rotation_from_rpy(OPTICAL_RPY)
        np.testing.assert_allclose(link, true_r, atol=1e-6)
        np.testing.assert_allclose(xyz, CLAIM_T + shift, atol=1e-6)
        self.assertIn('xyz: [0.2290, -0.0020, 0.7320]', text)

    def test_ignoring_the_lens_hides_it_in_a_wrong_pose(self):
        """
        The same session analysed as if the camera were a perfect pinhole.

        The solve does not fail. It bends the pose to soak up the lens --
        measured here, about 0.7 deg of extra tilt and 9 mm of shift -- and
        the error on the bench stays small at this one height. A small
        bench error does not prove the pose; a lens left out of the model
        moves into it.
        """
        pinhole = LENS._replace(d=(0.0,) * 5, provenance='assumed')
        fit_lens, _ = self.run_saved(session(noise_px=0.0))
        fit_pin, without = self.run_saved(session(noise_px=0.0), lens=pinhole)
        self.assertIn('assumed, not measured', without)
        self.assertAlmostEqual(fit_lens.tilt_deg[0], 1.0, delta=1e-3)
        self.assertGreater(abs(fit_pin.tilt_deg[0] - 1.0), 0.3)
        self.assertGreater(np.abs(fit_pin.shift_m).max(), 0.004)


if __name__ == '__main__':
    unittest.main(verbosity=1)
