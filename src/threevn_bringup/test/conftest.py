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
Shared fixtures for the ROS integration tier.

The robot is launched ONCE per session and shared by every module.
Launching per module meant two robots overlapping while the first was
still shutting down, which the duplicate-node check correctly caught -
two robot_state_publishers on one graph is exactly the condition that
made Gazebo spawn the wrong plugin back in Phase 2.

WHICH robot is THREEVN_PROFILE, set by `make test-ros PROFILE=...`. The
tests name no joint and no frame of their own: they read ROBOT below,
which is built from the description that robot runs. So the same files
are the integration suite for the 3VN arm and for an arm nobody here
designed, and a test that cannot apply to a robot says so with a skip
and a reason rather than being written around it.

WHAT EXECUTES it is THREEVN_TARGET, set by `make test-ros TARGET=...`.
`mock` by default. With a robot's real hardware target -- `feetech` for
the SO-101 -- the suite starts a simulated servo bus and launches the
real hardware interface against it over TCP. Nothing in the tests
changes: the same assertions then pass through the plugin, the wire
protocol and the transport the physical arm will use, and only the far
end of the socket is not a robot.
"""

import math
import os
import signal
import subprocess
import time

import pytest
from threevn_robot_description.describe import robot_facts

#: The robot under test. One environment variable, so that the Makefile,
#: CI and a developer at a shell all choose it the same way.
PROFILE = os.environ.get('THREEVN_PROFILE', 'threevn_arm_v1')

#: What executes it.
TARGET = os.environ.get('THREEVN_TARGET', 'mock')

#: Simulated hardware per target: the command that starts it, the line
#: it prints when it is listening, and the launch arguments that point
#: the real plugin at it. A hardware target with no entry here cannot be
#: run without the hardware, and the fixture says so.
FAKE_BUS_PORT = 6560
FAKE_HARDWARE = {
    'feetech': {
        'command': ['ros2', 'run', 'threevn_hardware', 'fake_feetech_bus',
                    '--port', str(FAKE_BUS_PORT)],
        'ready': 'fake Feetech bus',
        'launch_args': ['transport:=tcp',
                        f'endpoint:=127.0.0.1:{FAKE_BUS_PORT}'],
    },
}

#: Its joints, limits, frames and named poses, from the description it
#: runs on this target: the driver of a real arm may keep goals tighter,
#: and slower, than the mock does. Built at import, because pytest
#: parametrizes at collection time. If the description cannot be built --
#: the SO-101's has to be fetched first -- collection fails here with the
#: reason, which is the earliest and clearest place for it.
ROBOT = robot_facts(PROFILE, target=TARGET)

#: How much of the driver's speed cap a goal uses. At the whole of it, an
#: arm that one late control cycle leaves behind never catches up.
SPEED_SHARE = 0.8

#: Frames every later phase depends on. The 3VN arm promises four; a
#: foreign arm promises the tool frame its profile names.
REQUIRED_FRAMES = {
    'arm': ['tool0', 'grasp_frame', 'camera_optical_frame',
            'mount_plate_link'],
}.get(ROBOT['kind'], [ROBOT['tool_frame']])

STARTUP_TIMEOUT = 90.0
POLL = 2.0

EXPECTED_CONTROLLERS = {
    'joint_state_broadcaster',
    'arm_controller',
    'gripper_controller',
}


def pytest_configure(config):
    """Declare the custom marker."""
    config.addinivalue_line(
        'markers',
        'ros: test needs a running ROS graph (excluded from `make test`)')


def run(args, timeout=30.0, cwd=None):
    """Run a command and return (returncode, combined output)."""
    proc = subprocess.run(
        args, capture_output=True, text=True, timeout=timeout, check=False,
        cwd=cwd)
    return proc.returncode, proc.stdout + proc.stderr


def controllers_active():
    """Return True when every expected controller reports active."""
    code, out = run(['ros2', 'control', 'list_controllers'])
    if code != 0:
        return False
    active = {line.split()[0] for line in out.splitlines()
              if line.strip().endswith('active')}
    return EXPECTED_CONTROLLERS <= active


@pytest.fixture(scope='session')
def robot():
    """
    Launch the mock robot once, yield when ready, tear down at the end.

    Teardown kills the whole process group. `ros2 launch` forks the
    control node, robot_state_publisher and three spawners; killing only
    the parent leaves nodes holding the graph, so the next run sees
    duplicates and fails for reasons unrelated to the code.
    """
    # Anything left from a previous run would produce duplicate nodes.
    subprocess.run(['pkill', '-9', '-f', 'ros2_control_no[d]e'], check=False)
    subprocess.run(['pkill', '-9', '-f', 'robot_state_pub[l]isher'], check=False)
    subprocess.run(['pkill', '-9', '-f', 'fake_feetech_bu[s]'], check=False)
    time.sleep(2)

    launch_args = [f'target:={TARGET}', f'profile:={PROFILE}']
    fake = None
    if TARGET != 'mock':
        if TARGET not in FAKE_HARDWARE:
            pytest.fail(
                f'target {TARGET!r} has no simulated hardware, so this '
                f'suite cannot run against it without the robot. Simulated: '
                f'{sorted(FAKE_HARDWARE)}')
        spec = FAKE_HARDWARE[TARGET]
        fake = subprocess.Popen(
            spec['command'], stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            text=True, env=dict(os.environ), start_new_session=True)
        # Wait for it to say it is listening. Launching the robot before
        # then is a race the robot loses: the plugin's connect is
        # refused, and the failure reads as a broken interface.
        line = fake.stdout.readline()
        if spec['ready'] not in line:
            fake.kill()
            pytest.fail(f'simulated {TARGET} hardware did not start: {line!r}')
        launch_args += spec['launch_args']

    proc = subprocess.Popen(
        ['ros2', 'launch', 'threevn_bringup', 'robot.launch.py', *launch_args],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        text=True, env=dict(os.environ), start_new_session=True)
    try:
        deadline = time.monotonic() + STARTUP_TIMEOUT
        while time.monotonic() < deadline:
            if proc.poll() is not None:
                pytest.fail(f'robot exited early, code {proc.returncode}')
            if controllers_active():
                break
            time.sleep(POLL)
        else:
            pytest.fail(f'controllers not active within {STARTUP_TIMEOUT:.0f}s')
        time.sleep(3.0)          # let TF fill
        yield proc
    finally:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
            proc.wait(timeout=20)
        except Exception:                              # noqa: BLE001
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except Exception:                          # noqa: BLE001
                pass
        if fake is not None:
            try:
                os.killpg(os.getpgid(fake.pid), signal.SIGTERM)
                fake.wait(timeout=5)
            except Exception:                          # noqa: BLE001
                pass
        time.sleep(3)


def legal_targets(scale=1.0):
    """
    Return one in-limit, non-zero position per arm joint.

    A different fraction of each joint's travel, toward whichever limit
    is further from zero. Different on purpose: equal targets would not
    notice two joints swapped, and zero would not notice a limiter that
    clamps everything to nothing.
    """
    targets = []
    for index, joint in enumerate(ROBOT['arm_joints']):
        lower, upper = ROBOT['limits'][joint]
        fraction = scale * (0.10 + 0.04 * index)
        wider = upper if upper >= -lower else lower
        targets.append(round(fraction * wider, 4))
    return targets


def send_arm_goal(positions):
    """
    Send a one-point trajectory straight to the action, by CLI.

    In 2 s, or longer where the robot's driver caps how fast a goal moves
    (`goal_speed`). A plan faster than the cap leaves the arm behind, and
    the controller aborts it part way (`constraints` in the controllers
    file): wherever the arm is then, it is not where the test sent it.
    """
    seconds = 2
    if ROBOT['goal_speed']:
        here = joint_positions()
        farthest = max(abs(there - here[joint]) for joint, there
                       in zip(ROBOT['arm_joints'], positions))
        seconds = max(seconds, math.ceil(
            farthest / (SPEED_SHARE * ROBOT['goal_speed'])))
    joints = ', '.join(ROBOT['arm_joints'])
    pos = ', '.join(str(p) for p in positions)
    goal = (f'{{trajectory: {{joint_names: [{joints}], '
            f'points: [{{positions: [{pos}], '
            f'time_from_start: {{sec: {seconds}}}}}]}}}}')
    return run(['ros2', 'action', 'send_goal',
                '/arm_controller/follow_joint_trajectory',
                'control_msgs/action/FollowJointTrajectory', goal],
               timeout=60)


def send_gripper_goal(position, effort=5.0):
    """Send one gripper goal straight to the action, by CLI."""
    goal = f'{{command: {{position: {position}, max_effort: {effort}}}}}'
    return run(['ros2', 'action', 'send_goal',
                '/gripper_controller/gripper_cmd',
                'control_msgs/action/GripperCommand', goal],
               timeout=60)


def joint_positions(attempts=3):
    """
    Read the live joint positions from /joint_states, by CLI.

    Asked up to three times. `ros2 topic echo --once` has to discover
    the publisher before it can hear it, and on a busy machine that can
    outlast its timeout: the robot is publishing at 50 Hz and the
    listener simply was not ready. Asking again is not leniency about
    the robot -- every assertion made on the answer is as strict as it
    was. And when there is still no answer, the failure says that, with
    what the command printed, instead of a StopIteration from the
    parsing below.
    """
    out = ''
    for _ in range(attempts):
        code, out = run(['timeout', '10', 'ros2', 'topic', 'echo',
                         '/joint_states', '--once'], timeout=20)
        lines = out.splitlines()
        if any(ln.startswith('name:') for ln in lines) and \
                any(ln.startswith('position:') for ln in lines):
            break
    else:
        raise AssertionError(
            f'no /joint_states message in {attempts} attempts:\n{out}')
    names_idx = next(i for i, ln in enumerate(lines) if ln.startswith('name:'))
    pos_idx = next(i for i, ln in enumerate(lines) if ln.startswith('position:'))
    names = [ln.strip('- ').strip() for ln in lines[names_idx + 1:pos_idx]]
    values = []
    for ln in lines[pos_idx + 1:]:
        stripped = ln.strip()
        if not stripped.startswith('- '):
            break
        values.append(float(stripped[2:]))
    return dict(zip(names, values))
