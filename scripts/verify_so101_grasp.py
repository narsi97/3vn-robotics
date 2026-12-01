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
Grasp the cube with the SO-101, and prove it.

    make sim WORLD=so101_bench        (or make play WORLD=so101_bench)
    make grasp                        in a second terminal

The same three questions as scripts/verify_grasp.py asks of the 3VN
Arm 1, asked of an arm with one moving jaw:

  holding   what the ROBOT believes: the jaw was told to close and
            stopped well short of closed. The check a real arm keeps.
  lifted    what HAPPENED: the simulator says the cube rose with the
            jaw. The check that cannot be fooled, and that only a
            simulator can make.
  control   the same grasp at empty air, which must fail both, or the
            first check is a detector that says yes to nothing.

What is particular to the SO-101, and decided here rather than
discovered by the cube:

  * The jaw is one swinging finger against a fixed one, so the pinch is
    on one side. The tool frame, gripper_frame_link, is the fixed jaw's
    tip; the cube's centre goes half a cube in from that jaw's inner
    face, along the line the moving jaw closes on, not on the tool frame.
  * The wrist roll is free when the jaw points down, so the solver's
    answer decides which way the jaws face. The cube is turned square to
    them. Finding an object's orientation from the camera is a later
    lesson; this one is about whether a grasp can be believed.
  * Only the two jaw links have mesh collisions; everything else is a
    box (so101_follower.yaml, description.collision). Boxes cannot grasp:
    the fixed jaw's box alone is 65 mm across, and fills the space the
    cube has to go in.
"""

import argparse
import math
import subprocess
import sys

import numpy as np
import rclpy
from threevn_control.kinematics import Unreachable, forward_kinematics, solve
from threevn_control.robot_client import RobotClient

MODEL = 'graspable_cube'
CUBE = 0.035
SET_POSE = '/world/{world}/set_pose'
POSE_INFO = '/world/{world}/dynamic_pose/info'

#: Where the grasp is tried, in the arm's base frame: inside the arm's
#: top-down workspace (make workspace: radius 60-280 mm), on the bench.
#: The lab's cube, at 294 mm, is just outside it with the jaw straight
#: down, so the verifier moves the cube here first.
SPOT = (0.20, 0.08)

#: The cube's centre in the TOOL frame when the jaws are on it, measured
#: from upstream's meshes (gripper_frame_link: z out of the tip, the
#: moving jaw on its -x side): the fixed jaw's inner face is at about
#: x = +2 mm near the tip, so the centre is half a cube further, at
#: -19.5 mm; and 5.5 mm back from the tip, which leaves the fingertips
#: 6 mm above the bench.
PINCH = (-0.0195, 0.0, -0.0055)

#: Above the cube before descending, and how far to lift.
APPROACH = 0.06
LIFT = 0.06

#: Lifted means risen by more than this: well over settling jitter,
#: well under the lift.
LIFT_THRESHOLD_M = 0.02

#: Holding means the jaw stopped at least this far from closed, as a
#: share of its travel. In radians, 0.1 of 1.4 is 8 degrees; a 35 mm
#: cube stops it at about 0.3 rad, and empty air lets it reach closed.
HOLD_SHARE = 0.1

#: The control is tried this far round the arm's pan axis from the
#: cube, at the same radius and height, so it is reachable whenever the
#: grasp is.
CONTROL_SWING_DEG = -40.0


def place(world, xyz, yaw=0.0):
    """Put the cube at `xyz` turned by `yaw` about z. True if the simulator agreed."""
    request = (f'name: "{MODEL}", position: {{x: {xyz[0]}, y: {xyz[1]}, '
               f'z: {xyz[2]}}}, orientation: {{z: {math.sin(yaw / 2)}, '
               f'w: {math.cos(yaw / 2)}}}')
    try:
        out = subprocess.run(
            ['gz', 'service', '-s', SET_POSE.format(world=world),
             '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
             '--timeout', '3000', '--req', request],
            capture_output=True, text=True, timeout=10).stdout
    except (subprocess.SubprocessError, OSError):
        return False
    return 'true' in out.lower()


def cube_height(world):
    """The cube's ground-truth z, from the simulator, or None."""
    from threevn_data.collect import _read_pose
    pose = _read_pose(POSE_INFO.format(world=world), MODEL)
    return pose[2] if pose else None


class Grasp:
    """Solve and run one grasp; report what the robot believes and what happened."""

    def __init__(self, robot, world):
        self.robot = robot
        self.world = world
        # semantics() waits for /robot_description; read it first.
        semantics = robot.semantics()
        self.urdf = robot._description
        self.tool = semantics['tool_frame']
        self.base = semantics['base_frame']
        self.joints = robot.arm_joints()
        closed, opened = robot.gripper_travel()
        self.closed, self.opened = closed, opened
        self.hold_above = closed + HOLD_SHARE * (opened - closed)

    def _solve(self, position, seed):
        return solve(self.urdf, position, pointing=(0.0, 0.0, -1.0),
                     target=self.tool, base=self.base, seed=seed)

    def _tool_rotation(self, solution):
        q = dict(solution)
        q.setdefault(self.robot.gripper_joint(), 0.0)
        return np.array(forward_kinematics(self.urdf, q, target=self.tool,
                                           base=self.base))[:3, :3]

    def plan(self, centre):
        """
        Return (joint angles on the cube, the cube's yaw, the tool frame's
        target), or raise Unreachable.

        The tool frame's place depends on which way the solver turned the
        wrist, and which way it turned the wrist depends on where the tool
        frame is asked to go. Two passes settle it: solve for the cube's
        centre to learn the orientation, then for the point that puts the
        pinch on the centre, seeded from the first.
        """
        first = self._solve(centre, None)
        rotation = self._tool_rotation(first)
        tool_at = np.array(centre) - rotation @ np.array(PINCH)
        final = self._solve(tuple(tool_at), first)
        rotation = self._tool_rotation(final)
        closing = rotation[:, 0]            # the line the jaws close on
        return final, math.atan2(closing[1], closing[0]), tuple(tool_at)

    def attempt(self, centre, label, cube):
        """Try one grasp at `centre`; put the cube there first if `cube`."""
        print(f'\n  {label}')
        print(f'    at ({centre[0] * 1000:.0f}, {centre[1] * 1000:.0f}, '
              f'{centre[2] * 1000:.0f}) mm in {self.base}')
        try:
            on, yaw, tool = self.plan(centre)
            # Straight down onto it and straight up: the tool frame, not
            # the cube, is what moves vertically, or the fixed jaw sweeps
            # sideways through the cube on the way down. The first run
            # did exactly that, and tipped the cube over.
            above = self._solve((tool[0], tool[1], tool[2] + APPROACH), on)
            lifted = self._solve((tool[0], tool[1], tool[2] + LIFT), on)
        except Unreachable as exc:
            print(f'    REFUSED: {exc}')
            return None
        order = lambda q: [q[name] for name in self.joints]   # noqa: E731

        robot = self.robot
        robot.home()
        if cube:
            place(self.world, centre, yaw)
            robot._spin(1.0)
        before = cube_height(self.world)
        robot.open_gripper()
        robot.move_joints(order(above), duration=3.0)
        robot.move_joints(order(on), duration=2.0)
        robot._spin(0.5)
        robot.close_gripper()
        robot._spin(1.0)
        jaw = robot.get_joint_state()[robot.gripper_joint()]
        held = self.hold_above < jaw < self.opened - 0.02
        print(f'    jaw stopped at {jaw:+.3f} rad '
              f'({math.degrees(jaw):+.1f} deg)  -> holding={held}')
        robot.move_joints(order(lifted), duration=3.0)
        robot._spin(1.0)
        after = cube_height(self.world)
        rose = (after - before) if (after is not None and before is not None) else 0.0
        up = rose > LIFT_THRESHOLD_M
        print(f'    cube rose {rose * 1000:+.0f} mm'
              f'{"":17s}-> lifted={up}')
        robot.open_gripper()
        robot._spin(1.0)
        return {'held': held, 'lifted': up, 'rose': rose, 'jaw': jaw}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--world', default='so101_bench')
    args = parser.parse_args(argv)

    rclpy.init()
    robot = RobotClient()
    robot.connect()
    failures = []
    try:
        grasp = Grasp(robot, args.world)
        print(f'  holding means the jaw stopped above {grasp.hold_above:.2f} rad '
              f'and short of open ({grasp.opened:.2f})')
        centre = (SPOT[0], SPOT[1], CUBE / 2)
        real = grasp.attempt(centre, 'GRASP the cube', cube=True)
        if real is None or not real['held'] or not real['lifted']:
            failures.append('the cube was not picked up')
        if real and real['held'] != real['lifted']:
            failures.append(
                f"holding said {real['held']} but the cube "
                f"{'rose' if real['lifted'] else 'did not rise'}")

        # The control: the same grasp, swung round the pan axis to bare
        # bench. The cube is put back where it started first, out of the
        # way. Refused counts as a failure: a control that cannot run
        # shows nothing.
        place(args.world, (0.271, 0.113, CUBE / 2))
        swing = math.radians(CONTROL_SWING_DEG)
        empty = (SPOT[0] * math.cos(swing) - SPOT[1] * math.sin(swing),
                 SPOT[0] * math.sin(swing) + SPOT[1] * math.cos(swing),
                 CUBE / 2)
        control = grasp.attempt(empty, 'CONTROL: grasp empty air', cube=False)
        if control is None:
            failures.append('the control could not be run, so nothing shows '
                            'holding can say no')
        elif control['held']:
            failures.append('holding reported a grasp of empty air')
        robot.home()
    finally:
        robot.destroy_node()
        rclpy.shutdown()

    print()
    for line in failures:
        print(f'  FAIL  {line}')
    if failures:
        return 1
    print('  ok    grasped, lifted, and the control did not false-positive')
    return 0


if __name__ == '__main__':
    sys.exit(main())
