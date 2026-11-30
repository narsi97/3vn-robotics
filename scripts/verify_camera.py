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
Pixels into metres, and how wrong that is: the SO-101's overhead camera.

    make play WORLD=so101_bench        (or make sim WORLD=so101_bench)
    make camera                        in a second terminal

The simulator puts the cube at each point of a grid on the bench. At
each, this finds the cube in the camera's picture, turns the pixel into
a ray with the intrinsics from /camera/camera_info, carries the ray into
the arm's frame with TF, and meets it with the plane the cube's centre
is on. Then it asks the simulator where the cube really is.

Not one number but a distribution, and the distribution against where
the cube was in the picture, because the error has a shape before it
has a size. `--plane-z` changes the height assumed, which is the
lesson's exercise.

Nothing here is tuned to pass. The bounds below were set from the first
measured run with room to spare, and say so.
"""

import argparse
import math
import statistics
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image
import tf2_ros
from threevn_perception.detector import (
    as_rgb,
    colour_mask,
    intrinsics_from_camera_info,
    largest_blob,
    ray_onto_plane,
)

MODEL = 'graspable_cube'
#: The cube's edge, from threevn_sim/worlds/so101_bench.sdf. The plane
#: through its centre is the default height assumption.
CUBE = 0.035
SET_POSE = '/world/{world}/set_pose'
POSE_INFO = '/world/{world}/dynamic_pose/info'

#: Where the cube is put, in the arm's base frame. Clear of the arm's
#: own line (|y| < 7 cm), which it would hide, and inside the picture.
GRID_X = (0.14, 0.20, 0.26, 0.32, 0.38)
GRID_Y = (-0.20, -0.13, -0.07, 0.07, 0.13, 0.20)

#: Simulated seconds to let the cube settle and a frame render after a
#: move, before the picture is believed.
SETTLE_S = 0.6

#: Pass bounds, set from the first measured run (2026-11-30, 640x480,
#: plane at the cube's centre: median 1.4 mm, worst 3.0 mm) with room
#: for a different machine's rendering. They are here to catch a broken
#: pipeline -- a mirrored axis, a wrong frame, a stale intrinsic -- which
#: is wrong by centimetres, not to grade the camera.
MEDIAN_BOUND_M = 0.006
WORST_BOUND_M = 0.012


class Camera(Node):
    """Keep the latest frame and the intrinsics; look up TF on request."""

    def __init__(self):
        super().__init__('verify_camera')
        self.info = None
        self.frame = None
        self.now = -1.0
        self.create_subscription(
            Clock, '/clock',
            lambda m: setattr(self, 'now', m.clock.sec + m.clock.nanosec * 1e-9), 10)
        self.create_subscription(CameraInfo, '/camera/camera_info',
                                 lambda m: setattr(self, 'info', m), 1)
        self.create_subscription(Image, '/camera/image_raw',
                                 lambda m: setattr(self, 'frame', m), 1)
        self.buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buffer, self)

    def spin_until(self, condition, timeout):
        end = time.time() + timeout
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            if condition():
                return True
        return False

    def stamp(self):
        if self.frame is None:
            return -1.0
        return self.frame.header.stamp.sec + self.frame.header.stamp.nanosec * 1e-9

    def transform(self, parent, child, timeout=10.0):
        end = time.time() + timeout
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            try:
                t = self.buffer.lookup_transform(parent, child, rclpy.time.Time())
            except tf2_ros.TransformException:
                continue
            r, p = t.transform.rotation, t.transform.translation
            return (r.x, r.y, r.z, r.w), (p.x, p.y, p.z)
        raise RuntimeError(f'no transform {parent} <- {child}')


def place(world, xyz):
    """Put the cube at `xyz` (world frame). True if the simulator agreed."""
    request = (f'name: "{MODEL}", position: {{x: {xyz[0]}, y: {xyz[1]}, '
               f'z: {xyz[2]}}}, orientation: {{w: 1}}')
    try:
        out = subprocess.run(
            ['gz', 'service', '-s', SET_POSE.format(world=world),
             '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
             '--timeout', '3000', '--req', request],
            capture_output=True, text=True, timeout=10).stdout
    except (subprocess.SubprocessError, OSError):
        return False
    return 'true' in out.lower()


def truth(world):
    """The cube's position in the world, from the simulator, or None."""
    from threevn_data.collect import _read_pose
    pose = _read_pose(POSE_INFO.format(world=world), MODEL)
    return pose[:3] if pose else None


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--world', default='so101_bench')
    parser.add_argument('--base', default='base_link')
    parser.add_argument('--plane-z', type=float, default=CUBE / 2,
                        help='height assumed for the cube, metres in the base '
                             'frame (default: its centre, %(default)s)')
    parser.add_argument('--shift-px', type=float, default=0.0,
                        help='add this to the blob centre, in pixels, before '
                             'it becomes a ray (default: %(default)s)')
    args = parser.parse_args(argv)

    rclpy.init()
    cam = Camera()
    try:
        if not cam.spin_until(lambda: cam.info and cam.frame, 60.0):
            print('  FAIL  no picture on /camera/image_raw, or no '
                  '/camera/camera_info. Is it running in a world that renders '
                  '(WORLD=so101_bench)?')
            return 1
        k = intrinsics_from_camera_info(cam.info)
        optical = cam.frame.header.frame_id
        rotation, origin = cam.transform(args.base, optical)
        _, world_to_base = cam.transform('world', args.base)
        print(f'\n  camera  {cam.info.width}x{cam.info.height}, '
              f'fx {k.fx:.1f} px, centre ({k.cx:.0f}, {k.cy:.0f}), '
              f'frame {optical}')
        print(f'          {origin[2]:.3f} m above {args.base}, over '
              f'({origin[0]:.3f}, {origin[1]:.3f}); '
              f'one pixel is {1000 * (origin[2] - args.plane_z) / k.fx:.1f} mm '
              f'on the plane')
        print(f'  plane   z = {args.plane_z * 1000:.1f} mm '
              f'(the cube\'s centre is {CUBE * 500:.1f} mm)\n')
        print('     true x,y (mm)    seen x,y (mm)    error   from nadir  outward')

        rows, missed = [], []
        for x in GRID_X:
            for y in GRID_Y:
                target = (x + world_to_base[0], y + world_to_base[1],
                          CUBE / 2 + world_to_base[2])
                if not place(args.world, target):
                    print(f'  FAIL  the simulator would not move {MODEL}')
                    return 1
                # Simulated time. Nothing was spun while the move was
                # made, so the frames and clock ticks queued meanwhile are
                # drained first: the first run took the frame stamp from
                # before the move as its reference, accepted a frame that
                # predated the move, and reported the cube 70 mm from
                # where it was put. The clock after draining is no earlier
                # than the move, and a frame SETTLE_S after it is believed.
                cam.spin_until(lambda: False, 0.3)
                moved = cam.now
                if not cam.spin_until(lambda: cam.stamp() > moved + SETTLE_S, 30.0):
                    print('  FAIL  the camera stopped publishing')
                    return 1
                frame = cam.frame
                real = truth(args.world)
                rgb = as_rgb(bytes(frame.data), frame.height, frame.width,
                             frame.encoding)
                blob = largest_blob(colour_mask(rgb))
                if real is None or blob is None:
                    missed.append((x, y))
                    print(f'    {x * 1000:6.0f} {y * 1000:6.0f}     not seen')
                    continue
                real = tuple(real[i] - world_to_base[i] for i in range(3))
                seen = ray_onto_plane(blob.u + args.shift_px, blob.v + args.shift_px,
                                      k, rotation, origin, args.plane_z)
                ex, ey = seen[0] - real[0], seen[1] - real[1]
                rx, ry = real[0] - origin[0], real[1] - origin[1]
                radius = math.hypot(rx, ry)
                # The error's component along the line from the point
                # under the camera: positive is outward.
                outward = (ex * rx + ey * ry) / radius if radius else 0.0
                error = math.hypot(ex, ey)
                rows.append((radius, error, outward, ex, ey))
                print(f'    {real[0] * 1000:6.0f} {real[1] * 1000:6.0f}   '
                      f'{seen[0] * 1000:7.1f} {seen[1] * 1000:7.1f}   '
                      f'{error * 1000:5.1f} mm  {radius * 1000:6.0f} mm  '
                      f'{outward * 1000:+6.1f}')
    finally:
        cam.destroy_node()
        rclpy.shutdown()

    if not rows:
        print('\n  FAIL  the cube was not found at any position')
        return 1
    errors = sorted(r[1] for r in rows)
    median = statistics.median(errors)
    worst = errors[-1]
    p90 = errors[min(len(errors) - 1, int(0.9 * len(errors)))]
    # The error's shape, in two parts. A part that is the same
    # everywhere -- the mean error, as a vector -- and a part that grows
    # with distance from the point under the camera: the outward
    # component, fitted against that distance by least squares.
    n = len(rows)
    mean_x = sum(r[3] for r in rows) / n
    mean_y = sum(r[4] for r in rows) / n
    mean_r = sum(r[0] for r in rows) / n
    mean_o = sum(r[2] for r in rows) / n
    spread = sum((r[0] - mean_r) ** 2 for r in rows)
    slope = (sum((r[0] - mean_r) * (r[2] - mean_o) for r in rows) / spread
             if spread else 0.0)
    print(f'\n  {n} positions seen, {len(missed)} missed')
    print(f'  error   median {median * 1000:.1f} mm, 90% under '
          f'{p90 * 1000:.1f} mm, worst {worst * 1000:.1f} mm')
    print(f'  shape   the same everywhere: {mean_x * 1000:+.1f} mm in x, '
          f'{mean_y * 1000:+.1f} mm in y')
    print(f'          and growing: {slope * 100:+.1f} mm outward per 100 mm '
          f'from the point under the camera')

    failures = []
    if missed:
        failures.append(f'{len(missed)} positions not seen: {missed}')
    if median > MEDIAN_BOUND_M:
        failures.append(f'median error {median * 1000:.1f} mm is over '
                        f'{MEDIAN_BOUND_M * 1000:.0f} mm')
    if worst > WORST_BOUND_M:
        failures.append(f'worst error {worst * 1000:.1f} mm is over '
                        f'{WORST_BOUND_M * 1000:.0f} mm')
    print()
    for line in failures:
        print(f'  FAIL  {line}')
    if failures:
        return 1
    print('  ok    every position seen, and every estimate inside the bounds')
    return 0


if __name__ == '__main__':
    sys.exit(main())
