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
Where the real camera is, with the arm as the ruler.

    make robot                        the real SO-101, calibrated (find-zero)
    make camera-bridge                in a second terminal
    make camera-send                  on the host: the webcam
    make camera-mount                 in a third terminal: this
    make drive                        in a fourth, to move the jaw

At each place: put the cube on the bench with the arm out of the picture,
press Enter, and the camera's pixel for it is taken. Then close the jaw
on the cube and press Enter again, and the arm's own idea of where the
cube is, from the servos and the description through TF, is taken. No
camera is involved in the second number and no servo in the first.

After six or more places (twelve, spread over the bench, is better), Q
solves the camera's pose from the pairs and reports:

  * the pixels-to-metres error with the pose the profile CLAIMS;
  * the solved pose, as tilts and a shift from the claim, each with how
    well it is known;
  * the error left with the solved pose, each place left out of the fit
    in turn, so no place grades a fit it helped make;
  * the numbers to put in the profile's camera block.

Every pair is saved as it is taken, under datasets/camera-mount/, so the
analysis can be run again without the arm:

    make camera-mount ARGS="--pairs /ws/datasets/camera-mount/<file>.yaml"

The ruler's own limit is stated, not hidden: one servo count is
2 pi / 4096 rad, about 0.46 mm at 30 cm of reach, plus backlash, and the
jaw centres the cube along its closing line only. A median error below a
couple of millimetres is the arm's resolution, not the camera's.
"""

import argparse
import datetime
import os
import sys

import numpy as np
from threevn_perception import camera_model, mount
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))

PROFILE_DIR = '/ws/src/threevn_robot_description/config'
#: Two places closer than this are the same place.
SAME_PLACE_M = 0.01
OUT_DIR = '/ws/datasets/camera-mount'


def analyse(pairs, model, claim_rotation, claim_origin, optical_rpy, out=print):
    """
    Report everything the lesson reads from a set of (truth, pixel) pairs.

    `pairs` is a list of ((x, y, z) in base_link, (u, v) raw pixel).
    Returns the MountFit. Pure: no ROS, so it is tested on its own.
    """
    k = camera_model.intrinsics(model)
    points = np.array([p for p, _ in pairs], dtype=float)
    pixels = np.array([camera_model.undistort_pixel(u, v, model)
                       for _, (u, v) in pairs])
    if model.provenance != 'measured':
        out('  WARN  the camera_info is assumed, not measured: lens distortion '
            'is being ignored. Calibrate first (make camera-calibrate).')

    before = np.array([mount.back_project(px, claim_rotation, claim_origin, k, p[2])[:2]
                       - p[:2] for p, px in zip(points, pixels)])
    shape = mount.error_shape(points[:, :2], before, np.asarray(claim_origin)[:2])
    out(f'\n  with the pose the profile claims, {len(pairs)} places:')
    out(f'          median {shape.median * 1000:.1f} mm, worst {shape.worst * 1000:.1f} mm')
    out(f'          the same everywhere: {shape.constant_x * 1000:+.1f} mm in x, '
        f'{shape.constant_y * 1000:+.1f} mm in y; growing: '
        f'{shape.outward_per_m * 100:+.1f} mm per 100 mm')

    fit = mount.solve(points, pixels, k, claim_rotation, claim_origin)
    tx, ty, tz = fit.tilt_deg
    sx, sy, sz = fit.sigma_tilt_deg
    dx, dy, dz = fit.shift_m * 1000
    ex, ey, ez = fit.sigma_shift_m * 1000
    out(f'\n  solved   {fit.rms_px:.2f} px rms left over')
    out(f'          tilt from the claim: {tx:+.3f} deg about x (+/- {sx:.3f}), '
        f'{ty:+.3f} about y (+/- {sy:.3f}), {tz:+.3f} about z (+/- {sz:.3f})')
    out(f'          shift from the claim: {dx:+.1f} mm x (+/- {ex:.1f}), '
        f'{dy:+.1f} y (+/- {ey:.1f}), {dz:+.1f} z (+/- {ez:.1f})')
    if max(sx, sy) > 0.2:
        out('  WARN  the tilt is known only to +/- 0.2 deg or worse (3 mm on '
            'the bench): the places are too few or too bunched. Add places '
            'near the edges of the picture.')

    if len(pairs) > mount.MIN_POINTS:
        errors = mount.leave_one_out(points, pixels, k, claim_rotation, claim_origin)
        after = mount.error_shape(points[:, :2], errors, fit.translation[:2])
        out('\n  with the solved pose, each place left out of the fit in turn:')
        out(f'          median {after.median * 1000:.1f} mm, worst {after.worst * 1000:.1f} mm')
        out(f'          the same everywhere: {after.constant_x * 1000:+.1f} mm in x, '
            f'{after.constant_y * 1000:+.1f} mm in y; growing: '
            f'{after.outward_per_m * 100:+.1f} mm per 100 mm')
    else:
        out(f'\n  (leave-one-out needs more than {mount.MIN_POINTS} places)')

    xyz, rpy = mount.camera_link_pose(fit, optical_rpy)
    out('\n  for the profile, sensors.camera (then set provenance: measured):')
    out(f'    xyz: [{xyz[0]:.4f}, {xyz[1]:.4f}, {xyz[2]:.4f}]')
    out(f'    rpy: [{rpy[0]:.6f}, {rpy[1]:.6f}, {rpy[2]:.6f}]')
    out('  Near a pitch of 90 deg, roll and yaw can come out large and '
        'opposite; that is the same rotation, not an error.')
    return fit


def save_pairs(path, pairs, meta):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    doc = dict(meta)
    doc['pairs'] = [{'truth': [float(x) for x in p], 'pixel': [float(x) for x in q]}
                    for p, q in pairs]
    with open(path, 'w', encoding='utf-8') as f:
        yaml.safe_dump(doc, f, sort_keys=False)


def load_pairs(path):
    with open(path, encoding='utf-8') as f:
        doc = yaml.safe_load(f)
    return [(tuple(p['truth']), tuple(p['pixel'])) for p in doc['pairs']], doc


def collect(args, provenance):
    """Take pairs from the real arm and camera. Returns (pairs, claim, model)."""
    import time

    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import CameraInfo, Image
    import tf2_ros
    from threevn_perception.detector import as_rgb, colour_mask, largest_blob
    # The cube's centre in the tool frame when the jaws are closed on it,
    # measured for the grasp lesson.
    sys.path.insert(0, os.path.join(os.path.dirname(HERE), 'scripts'))
    from verify_so101_grasp import PINCH

    class Watch(Node):
        def __init__(self):
            super().__init__('camera_mount')
            self.info = self.frame = None
            self.create_subscription(CameraInfo, '/camera/camera_info',
                                     lambda m: setattr(self, 'info', m), 1)
            self.create_subscription(Image, '/camera/image_raw',
                                     lambda m: setattr(self, 'frame', m), 1)
            self.buffer = tf2_ros.Buffer()
            self.listener = tf2_ros.TransformListener(self.buffer, self)

        def spin_for(self, seconds):
            end = time.time() + seconds
            while time.time() < end:
                rclpy.spin_once(self, timeout_sec=0.05)

        def fresh_frame(self, timeout=10.0):
            self.frame = None
            end = time.time() + timeout
            while time.time() < end and self.frame is None:
                rclpy.spin_once(self, timeout_sec=0.05)
            return self.frame

        def transform(self, parent, child):
            for _ in range(100):
                rclpy.spin_once(self, timeout_sec=0.05)
                try:
                    t = self.buffer.lookup_transform(parent, child, rclpy.time.Time())
                except tf2_ros.TransformException:
                    continue
                r, p = t.transform.rotation, t.transform.translation
                return (mount.rotation_from_quaternion((r.x, r.y, r.z, r.w)),
                        np.array([p.x, p.y, p.z]))
            raise RuntimeError(f'no transform {parent} <- {child}: is the robot running?')

    rclpy.init()
    node = Watch()
    pairs = []
    try:
        node.spin_for(1.0)
        if node.fresh_frame(15.0) is None or node.info is None:
            raise RuntimeError('no picture on /camera/image_raw. Is `make camera-bridge` '
                               'running, and `make camera-send` on the host?')
        # The message cannot say whether its numbers were measured; the
        # file the bridge read can.
        model = camera_model.from_camera_info(node.info)._replace(provenance=provenance)
        claim_rotation, claim_origin = node.transform(args.base, node.frame.header.frame_id)
        print(f'\n  camera {node.info.width} x {node.info.height}, frame '
              f'{node.frame.header.frame_id}; claimed {claim_origin[2]:.3f} m up')
        print(f'  saving every pair to {args.save}\n')
        while True:
            try:
                answer = input(f'  place {len(pairs) + 1}: cube on the bench, arm out '
                               f'of the picture, Enter (q to finish) ').strip().lower()
            except EOFError:
                answer = 'q'
            if answer == 'q':
                break
            frame = node.fresh_frame()
            if frame is None:
                print('  no fresh frame; is the camera still sending?')
                continue
            rgb = as_rgb(bytes(frame.data), frame.height, frame.width, frame.encoding)
            blob = largest_blob(colour_mask(rgb))
            if blob is None:
                print('  the cube is not in the picture; try again')
                continue
            print(f'          seen at pixel ({blob.u:.1f}, {blob.v:.1f})')
            try:
                input('          now close the jaw on it (make drive), then Enter ')
            except EOFError:
                break
            rotation, origin = node.transform(args.base, args.tool)
            truth = rotation @ np.array(PINCH) + origin
            # The same arm position twice is the same truth twice: the
            # second adds nothing, and a whole session of them (an arm
            # that never moved, a stale TF) makes the pose meaningless.
            near = [i for i, (p, _) in enumerate(pairs, 1)
                    if np.linalg.norm(np.array(p) - truth) < SAME_PLACE_M]
            if near:
                print(f'          the arm is where it was for place {near[0]}, '
                      f'within {SAME_PLACE_M * 1000:.0f} mm: not kept. Did the jaw move?')
                continue
            pairs.append((tuple(truth), (blob.u, blob.v)))
            print(f'          the arm says ({truth[0] * 1000:.0f}, {truth[1] * 1000:.0f}, '
                  f'{truth[2] * 1000:.0f}) mm. Open the jaw and lift it clear.')
            save_pairs(args.save, pairs, {
                'taken': datetime.datetime.now().isoformat(timespec='seconds'),
                'camera_info': camera_model.dumps(model),
                'claim_rotation': claim_rotation.tolist(),
                'claim_origin': claim_origin.tolist()})
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return pairs, (claim_rotation, claim_origin), model


def main(argv=None):
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--profile', default='so101_follower')
    parser.add_argument('--base', default='base_link')
    parser.add_argument('--tool', default='gripper_frame_link')
    parser.add_argument('--pairs', help='analyse a saved file instead of the arm')
    parser.add_argument('--save', default=os.path.join(
        OUT_DIR, f'pairs-{datetime.datetime.now():%Y%m%d-%H%M%S}.yaml'))
    args = parser.parse_args(argv)

    with open(os.path.join(PROFILE_DIR, f'{args.profile}.yaml'), encoding='utf-8') as f:
        camera = yaml.safe_load(f)['sensors']['camera']

    try:
        if args.pairs:
            pairs, doc = load_pairs(args.pairs)
            model = camera_model.loads(doc['camera_info'])
            claim = (np.array(doc['claim_rotation']), np.array(doc['claim_origin']))
        else:
            provenance = camera_model.load(
                os.path.join(PROFILE_DIR, camera['camera_info'])).provenance
            pairs, claim, model = collect(args, provenance)
    except RuntimeError as error:
        print(f'  FAIL  {error}')
        return 1
    if len(pairs) < mount.MIN_POINTS:
        print(f'  {len(pairs)} places; at least {mount.MIN_POINTS} are needed to solve '
              f'the pose (twelve, spread out, is better).')
        return 1
    analyse(pairs, model, claim[0], claim[1], camera['optical_rpy'])
    return 0


if __name__ == '__main__':
    sys.exit(main())
