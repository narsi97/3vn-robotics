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
One scripted move, run unchanged on any backend, and recorded.

The course's claim is that the application does not know whether it is
driving the mock, Gazebo or the real SO-101. This is the application
that tests it: the same joint trajectory, sent the same way, to
whichever stack is running, with what the controller commanded and what
the joints measured recorded side by side. `compare_moves` then sets two
recordings against each other.

    ros2 run threevn_control same_move --backend mock     # or gz, or real
    make same-move BACKEND=mock

It runs in two parts:

  1. APPROACH. From wherever the arm is to START, slowly, and not
     compared: a real arm starts folded at its rest, a simulated one at
     zero. From the rest it goes the way scripts/pick_place.py leaves it:
     the elbow alone first (the tuck), so the jaw rises before anything
     swings.
  2. THE MOVE. START, out and back, every arm joint at once, in
     MOVE_SECONDS. Every joint starts and ends at rest, and none moves
     faster than PEAK_SPEED: well under the 0.5 rad/s the real arm's
     hardware interface caps goals at, so the cap shapes nothing being
     compared. Only this part is recorded.
  3. BACK, the approach reversed, to just above where it started: a real
     arm goes limp where the stack leaves it, so it is not left in the air.

Every point of both parts is checked before anything is sent: inside
each joint's limits with a margin, inside the range the real setup
allows (the table clamp's stops), and no joint of the arm lower than
CLEARANCE over the table. A plan that fails is refused, on every backend.

Nothing in it names a backend except the label on the recording.
"""

import argparse
import datetime
import math
import pathlib
import sys

#: The pose the move starts and ends at: the profile's `ready`, tucked
#: back over the base with the jaw tilted down at the work area.
START = (0.0, -0.6, 0.8, 0.5, 0.0)

#: Per arm joint: how far it goes (rad) and how many times out and back.
#: q(t) = start + amplitude * (1 - cos(2 pi k t / T)) / 2
#: Chosen so that the lowest the arm gets is START itself, 95 mm over the
#: table at the jaw: the first draft leaned forward and folded, and took a
#: joint to 6 mm over the table, which check() refused.
SHAPE = (
    (0.45, 2),     # shoulder_pan: out to the left twice
    (-0.20, 1),    # shoulder_lift: leans back a little
    (-0.25, 1),    # elbow_flex: opens a little
    (-0.35, 2),    # wrist_flex: the jaw lifts twice
    (0.60, 1),     # wrist_roll: a turn and back
)

MOVE_SECONDS = 12.0
#: How often the trajectory has a point. The controller interpolates
#: between them; every point carries its velocity, so it does smoothly.
STEP = 0.1
#: The fastest any joint moves, rad/s, by construction (checked below).
PEAK_SPEED = 0.3
#: The approach's own speed. Slower than the move: it starts from
#: wherever the arm was found.
APPROACH_SPEED = 0.25
#: Where the tuck takes the elbow from the folded rest: scripts/pick_place.py
#: TUCK_ELBOW, which the real arm has done.
TUCK_ELBOW = -0.4
#: A joint further than this past START's lift counts as folded at rest.
FOLDED_LIFT = -1.3
#: Going back to a folded rest, the arm stops just short of it, every
#: joint a little off its stop, and settles the rest of the way limp when
#: the stack is stopped: scripts/so101_bus.py FOLD_ABOVE, which keeps the
#: wrist camera mount 7.4 mm off the shoulder (2026-12-17).
FOLD_ABOVE = {1: -1.69, 2: 1.42, 3: 1.31}

#: Kept clear of every joint limit, rad.
MARGIN = 0.05
#: No joint frame of the arm lower than this over the table, m: the same
#: floor scripts/pick_place.py plans to.
CLEARANCE = 0.02

DATA = pathlib.Path('/ws/datasets/same_move')


#: What to do when a goal fails part way. The trajectory controller
#: aborts a goal the arm cannot keep up with (its path and goal
#: tolerances in so101_controllers.yaml) and then holds the arm where
#: it is, which on the real arm can be in the air.
HELD = ('  the controller is holding the arm where it stopped: support it, then stop '
        'the stack and it settles limp')


def move_point(t):
    """Return (positions, velocities) of THE MOVE at `t` seconds."""
    positions, velocities = [], []
    w = 2.0 * math.pi / MOVE_SECONDS
    for start, (amplitude, k) in zip(START, SHAPE):
        positions.append(start + amplitude * (1.0 - math.cos(k * w * t)) / 2.0)
        velocities.append(amplitude * k * w * math.sin(k * w * t) / 2.0)
    return positions, velocities


def move_points():
    """Return [(t, positions, velocities)] of THE MOVE, START to START."""
    count = int(round(MOVE_SECONDS / STEP))
    return [(i * STEP,) + tuple(move_point(i * STEP)) for i in range(count + 1)]


def _smooth(a, b, seconds):
    """Points from `a` to `b` in `seconds`, starting and ending at rest."""
    count = max(2, int(math.ceil(seconds / STEP)))
    out = []
    for i in range(count + 1):
        s = i / count
        blend = (1.0 - math.cos(math.pi * s)) / 2.0
        rate = math.pi * math.sin(math.pi * s) / (2.0 * seconds)
        out.append((s * seconds, [x + (y - x) * blend for x, y in zip(a, b)],
                    [(y - x) * rate for x, y in zip(a, b)]))
    return out


def _leg_seconds(a, b, speed):
    # A half-cosine blend peaks at pi/2 times its mean speed.
    span = max(abs(y - x) for x, y in zip(a, b))
    return max(1.0, math.pi / 2.0 * span / speed)


def approach_legs(here):
    """
    Return the legs from `here` to START, each [(t, positions, velocities)].

    From a folded rest the elbow moves alone first, as pick_place's tuck
    does: the forearm swings up and back before the shoulder lifts.
    """
    legs, at = [], list(here)
    if here[1] < FOLDED_LIFT:
        tucked = list(at)
        tucked[2] = TUCK_ELBOW
        legs.append(_smooth(at, tucked, _leg_seconds(at, tucked, APPROACH_SPEED)))
        at = tucked
    if max(abs(x - y) for x, y in zip(at, START)) > 1e-3:
        legs.append(_smooth(at, list(START), _leg_seconds(at, START, APPROACH_SPEED)))
    return legs


def return_legs(here):
    """
    Return the legs from START back to where the approach began.

    The approach reversed: from a folded rest, the shoulder first and the
    elbow alone last. It stops short of the rest (FOLD_ABOVE), so nothing
    is driven onto its stop, and a stopped stack lets it settle there.
    """
    back = list(here)
    if here[1] < FOLDED_LIFT:
        back[1] = max(here[1], FOLD_ABOVE[1])
        back[2] = min(here[2], FOLD_ABOVE[2])
        back[3] = min(here[3], FOLD_ABOVE[3])
        tucked = list(back)
        tucked[2] = TUCK_ELBOW
        return [_smooth(list(START), tucked, _leg_seconds(START, tucked, APPROACH_SPEED)),
                _smooth(tucked, back, _leg_seconds(tucked, back, APPROACH_SPEED))]
    if max(abs(x - y) for x, y in zip(back, START)) > 1e-3:
        return [_smooth(list(START), back, _leg_seconds(START, back, APPROACH_SPEED))]
    return []


def check(points, limits, setup=None, height=None, what='the move', origin=None):
    """
    Return the problems with a list of points, [] if there are none.

    `limits` is [(lower, upper)] per arm joint, `setup` the same for the
    range the real setup allows (narrower, or None), `height` a function
    from positions to the lowest joint frame over the table, m.

    `origin` is where an approach starts. The real arm rests folded with a
    joint near or inside the margin of its limit, and its jaw near the table
    (14 mm over it with the wrist camera mount on, 2026-12-17), so an
    approach may start there as long as it gets no closer to the limit, nor
    to the table, than it started.
    """
    problems = []
    floor = CLEARANCE
    if height is not None and origin is not None:
        floor = min(CLEARANCE, height(origin))
    for t, q, v in points:
        for j, (x, (lo, hi)) in enumerate(zip(q, limits)):
            low, high = lo + MARGIN, hi - MARGIN
            if origin is not None:
                low, high = min(low, origin[j]), max(high, origin[j])
            if not low <= x <= high:
                problems.append(f'{what}: joint {j} at {x:+.3f} rad at {t:.1f} s, within '
                                f'{MARGIN} of its limits {lo:+.3f}..{hi:+.3f}')
            if setup and setup[j] and not setup[j][0] <= x <= setup[j][1]:
                problems.append(f'{what}: joint {j} at {x:+.3f} rad at {t:.1f} s, outside the '
                                f'{setup[j][0]:+.3f}..{setup[j][1]:+.3f} this setup allows')
        if max(abs(s) for s in v) > PEAK_SPEED + 1e-9:
            problems.append(f'{what}: {max(abs(s) for s in v):.3f} rad/s at {t:.1f} s')
        if height is not None:
            low = height(q)
            if low < floor:
                problems.append(f'{what}: a joint {low * 1000:.0f} mm over the table at '
                                f'{t:.1f} s')
        if len(problems) > 5:
            break
    return problems


# ---------------------------------------------------------------- ROS --

def _run(args):  # pragma: no cover - needs a running stack
    import rclpy  # noqa: PLC0415
    from builtin_interfaces.msg import Duration  # noqa: PLC0415
    from control_msgs.action import FollowJointTrajectory  # noqa: PLC0415
    from control_msgs.msg import JointTrajectoryControllerState  # noqa: PLC0415
    from rclpy.action import ActionClient  # noqa: PLC0415
    from trajectory_msgs.msg import JointTrajectoryPoint  # noqa: PLC0415

    from threevn_control.kinematics import parent_map, forward_kinematics  # noqa: PLC0415
    from threevn_control.robot_client import RobotClient  # noqa: PLC0415

    rclpy.init()
    robot = RobotClient(node_name='threevn_same_move')
    node = robot
    try:
        robot.connect()
        tool = robot.semantics()['tool_frame']     # waits for /robot_description
        joints = robot.arm_joints()
        if len(joints) != len(START):
            raise SystemExit(f'same_move is written for a {len(START)}-joint arm; this one '
                             f'has {len(joints)}: {joints}')
        limits = [robot.get_limits(j) for j in joints]
        setup = _setup_range(robot, joints)
        parents = parent_map(robot._description)
        links = _arm_links(parents, tool)

        def height(q):
            frames = dict(zip(joints, q))
            return min(forward_kinematics(parents, frames, target=link)[2, 3]
                       for link in links)

        here = [robot.get_joint_state()[j] for j in joints]
        legs = approach_legs(here)
        back = return_legs(here) if args.back else []
        problems = check(move_points(), limits, setup, height)
        for i, leg in enumerate(legs):
            problems += check(leg, limits, setup, height, f'approach leg {i + 1}', origin=here)
        for i, leg in enumerate(back):
            problems += check(leg, limits, setup, height, f'return leg {i + 1}', origin=here)
        if problems:
            print('  REFUSED, nothing sent:')
            for p in problems:
                print(f'    {p}')
            return 1

        client = ActionClient(node, FollowJointTrajectory,
                              '/arm_controller/follow_joint_trajectory')
        if not client.wait_for_server(timeout_sec=10.0):
            raise SystemExit('no /arm_controller/follow_joint_trajectory: is a stack running?')

        def goal_of(points, start_at=None):
            goal = FollowJointTrajectory.Goal()
            goal.trajectory.joint_names = list(joints)
            if start_at is not None:
                sec = int(start_at)
                goal.trajectory.header.stamp.sec = sec
                goal.trajectory.header.stamp.nanosec = int(round((start_at - sec) * 1e9))
            for t, q, v in points:
                point = JointTrajectoryPoint()
                point.positions = [float(x) for x in q]
                point.velocities = [float(x) for x in v]
                sec = int(t)
                point.time_from_start = Duration(sec=sec, nanosec=int(round((t - sec) * 1e9)))
                goal.trajectory.points.append(point)
            return goal

        def send(goal, seconds):
            sent = client.send_goal_async(goal)
            rclpy.spin_until_future_complete(node, sent, timeout_sec=10.0)
            handle = sent.result()
            if handle is None or not handle.accepted:
                raise SystemExit('the controller refused the trajectory')
            done = handle.get_result_async()
            # Wall-clock seconds: Gazebo on a laptop CPU can run at a third
            # of real time, so the move's own length is not enough.
            rclpy.spin_until_future_complete(node, done, timeout_sec=5.0 * seconds + 30.0)
            result = done.result()
            if result is None:
                raise SystemExit('no result from the controller')
            return result.result.error_code, result.result.error_string

        for i, leg in enumerate(legs):
            print(f'  approach {i + 1}/{len(legs)}: {leg[-1][0]:.1f} s')
            code, text = send(goal_of(leg), leg[-1][0])
            if code != 0:
                print(f'  the approach failed ({code}: {text}); nothing recorded')
                print(HELD)
                return 1

        rows = []
        start = {}

        def on_state(msg):
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            start['latest'] = stamp
            if 'at' not in start:
                return
            tau = stamp - start['at']
            if -0.5 <= tau <= MOVE_SECONDS + 1.5:
                index = [msg.joint_names.index(j) for j in joints]
                rows.append([tau] + [msg.reference.positions[k] for k in index]
                            + [msg.feedback.positions[k] for k in index])

        node.create_subscription(
            JointTrajectoryControllerState, '/arm_controller/controller_state', on_state, 100)
        # The move starts at a stamp in the CONTROLLER's clock, half a
        # second ahead, so every sample has an exact place on the move's own
        # time axis. Its clock, not this node's: under Gazebo that is
        # simulated time, and a stamp from the wrong clock is a start time
        # a lifetime away.
        waited = 0
        while 'latest' not in start and waited < 100:
            rclpy.spin_once(node, timeout_sec=0.1)
            waited += 1
        if 'latest' not in start:
            raise SystemExit('nothing on /arm_controller/controller_state')
        delay = 0.5
        start['at'] = start['latest'] + delay
        goal = goal_of(move_points(), start['at'])
        print(f'  the move: {MOVE_SECONDS:.0f} s, recording')
        code, text = send(goal, MOVE_SECONDS + delay)
        for _ in range(20):            # the last samples, after the result
            rclpy.spin_once(node, timeout_sec=0.05)
        path = write_recording(args.out, args.backend, joints, rows, code, text)
        said = '' if code == 0 else f'  (controller said {code}: {text})'
        print(f'  {len(rows)} samples -> {path}{said}')
        if code != 0:
            print(HELD)
            return 1
        for i, leg in enumerate(back):
            print(f'  back {i + 1}/{len(back)}: {leg[-1][0]:.1f} s')
            code, text = send(goal_of(leg), leg[-1][0])
            if code != 0:
                print(f'  the way back failed ({code}: {text})')
                print(HELD)
                return 1
        if back:
            print('  back where it started' + (', just above its rest: support the arm, then '
                                               'stop the stack and it settles limp'
                                               if here[1] < FOLDED_LIFT else ''))
        return 0
    finally:
        robot.destroy_node()
        rclpy.try_shutdown()


def _setup_range(robot, joints):  # pragma: no cover - needs a running stack
    """Return the real setup's range per joint from the description, or None."""
    import xml.etree.ElementTree as ET  # noqa: PLC0415
    root = ET.fromstring(robot._description)
    out = []
    for name in joints:
        found = None
        for joint in root.iter('joint'):
            if joint.get('name') != name or joint.find('param') is None:
                continue
            params = {p.get('name'): p.text for p in joint.findall('param')}
            if 'min_rad' in params:
                found = (float(params['min_rad']), float(params['max_rad']))
        out.append(found)
    return out


def _arm_links(parents, tool):
    """Every link from the tool back to the base, but the first two."""
    chain, node = [], tool
    while node in parents:
        chain.append(node)
        node = parents[node]['parent']
    return chain[:-2] if len(chain) > 2 else chain


def write_recording(out, backend, joints, rows, code=0, text=''):
    """Write a recording as CSV with a commented header. Return its path."""
    out = pathlib.Path(out)
    out.mkdir(parents=True, exist_ok=True)
    when = datetime.datetime.now()
    path = out / f'{backend}-{when:%Y-%m-%d_%H%M%S}.csv'
    with path.open('w') as f:
        f.write(f'# same_move recording\n# backend: {backend}\n# date: {when:%Y-%m-%d %H:%M:%S}\n')
        f.write(f'# move: START {list(START)}, {MOVE_SECONDS} s, peak {PEAK_SPEED} rad/s\n')
        f.write(f'# result: {code} {text}\n')
        f.write(','.join(['t'] + [f'ref_{j}' for j in joints] + [f'meas_{j}' for j in joints])
                + '\n')
        for row in rows:
            f.write(','.join(f'{x:.5f}' for x in row) + '\n')
    return path


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    p.add_argument('--backend', required=True,
                   help='a label for the recording: mock, gz or real. It changes nothing else.')
    p.add_argument('--out', default=str(DATA), help=f'where recordings go (default {DATA})')
    p.add_argument('--no-back', dest='back', action='store_false',
                   help='stay at START after the move instead of going back the way it came')
    p.add_argument('--check', action='store_true',
                   help='print the plan and its checks against joint limits only; send nothing')
    args = p.parse_args(argv)
    if args.check:
        points = move_points()
        peak = max(max(abs(s) for s in v) for _, _, v in points)
        print(f'  the move: {len(points)} points, {MOVE_SECONDS} s, peak {peak:.3f} rad/s')
        return 0
    return _run(args)


if __name__ == '__main__':
    sys.exit(main())
