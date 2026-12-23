#!/usr/bin/env python3
# Copyright 2026 3VN Systems
# SPDX-License-Identifier: Apache-2.0
"""
keep_clear.py: the wrist camera mount kept clear of the arm it is on.

    .venv-policy/bin/python -I scripts/test_keep_clear.py

Needs numpy and the fetched description with the mount's mesh (make
so101-fetch); without them every test is skipped. The lab does the same
check in lab.js; its numbers for these poses (flowApi.keepClear) were
compared by hand on 2026-12-16 and agreed to within a few points.
"""

import copy
import math
import pathlib
import sys
import unittest

import yaml

HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE))
PROFILE = yaml.safe_load((ROOT / 'src/threevn_robot_description/config/so101_follower.yaml').read_text())
MOUNT = ROOT / PROFILE['fitted']['wrist_cam']['mesh']['file']
STOCK = 'vendor/so101/assets/wrist_roll_follower_so101_v1.stl'
ARM = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll']

try:
    import numpy  # noqa: F401
    HAVE = MOUNT.is_file() and (ROOT / STOCK).is_file()
except ImportError:
    HAVE = False


def pose(*degrees, gripper=0.0):
    return dict(zip(ARM, map(math.radians, degrees)), gripper=gripper)


#: Where the folded arm drove the mount into itself in the lab (2026-12-16).
FOLDED = pose(0, -100, 89.8, 56.5, -136.8)
REST = dict(zip(ARM, PROFILE['poses']['rest']), gripper=0.0)


def stock_profile():
    """The same rule with the stock gripper body in place of the mount."""
    profile = copy.deepcopy(PROFILE)
    part = profile['fitted']['wrist_cam']
    part['mesh'] = {'file': STOCK, 'scale': 1.0}
    part.pop('camera')
    return profile


@unittest.skipUnless(HAVE, 'needs numpy and the fetched meshes (make so101-fetch)')
class KeepClear(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        import keep_clear  # noqa: PLC0415
        cls.kc = keep_clear
        cls.mount = keep_clear.KeepClear.from_profile(PROFILE)
        cls.stock = keep_clear.KeepClear.from_profile(stock_profile())

    def test_the_named_poses_are_clear(self):
        for name, q in PROFILE['poses'].items():
            self.assertEqual(self.mount.touching(dict(zip(ARM, q))), {}, name)

    def test_the_folded_arm_drives_the_mount_into_the_shoulder(self):
        self.assertEqual(list(self.mount.touching(FOLDED)), ['shoulder_link'])

    def test_the_stock_gripper_is_clear_there(self):
        self.assertEqual(self.stock.touching(FOLDED), {})

    def test_from_rest_the_roll_stops_before_the_shoulder(self):
        """At rest the camera turns into the shoulder somewhere between -45 and -60 deg of roll."""
        clear = dict(REST, wrist_roll=math.radians(-45))
        into = dict(REST, wrist_roll=math.radians(-60))
        self.assertEqual(self.mount.touching(clear), {})
        self.assertIn('shoulder_link', self.mount.touching(into))
        self.assertEqual(self.stock.touching(dict(REST, wrist_roll=math.radians(-90))), {})

    def test_a_move_further_in_is_refused_and_one_out_is_not(self):
        deeper = dict(FOLDED, wrist_roll=math.radians(-100))
        out = dict(FOLDED, wrist_roll=math.radians(-157))
        self.assertTrue(self.mount.refuses(FOLDED, deeper))
        self.assertFalse(self.mount.refuses(FOLDED, out))
        self.assertFalse(self.mount.refuses(REST, dict(REST, wrist_roll=0.3)))

    def test_it_is_built_once(self):
        self.assertIs(self.kc.KeepClear.from_profile(PROFILE), self.mount)

    def test_a_profile_without_the_rule_has_none(self):
        profile = copy.deepcopy(PROFILE)
        profile['fitted']['wrist_cam'].pop('keep_clear')
        self.assertIsNone(self.kc.KeepClear.from_profile(profile))

    def test_links_read_as_words(self):
        self.assertEqual(self.kc.plain('upper_arm_link'), 'upper arm')


if __name__ == '__main__':
    unittest.main()
