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
How far behind the leader does the follower run?

    make fake-bus                                  terminal 1: the follower's bus
    make robot BUS=fake                            terminal 2: the follower
    make fake-bus BUS_PORT=6561 HAND=1:600:4       terminal 3: the leader's bus, moved
    make leader                                    terminal 4: the reader
    make leader-lag                                terminal 5: this

Records what the leader reader read (/leader/joint_states) and where the
follower is (/joint_states), for one joint, and finds the delay that
best lines the second up with the first: the delay that leaves the
smallest error, tried in 5 ms steps.

On two FAKE buses this measures the software: a bus read, the node, the
trajectory controller, the hardware interface, a bus write, and a
simulated servo that moves at the STS3215's free speed. It does not
measure a real arm, whose servos, gears and USB adapter add their own.
That number needs the physical pair, and the lesson says so.
"""

import argparse
import bisect
import math
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


class Recorder(Node):
    def __init__(self, joint):
        super().__init__('verify_leader')
        self.joint = joint
        self.leader, self.follower = [], []
        self.create_subscription(JointState, '/leader/joint_states',
                                 lambda m: self._keep(m, self.leader), 50)
        self.create_subscription(JointState, '/joint_states',
                                 lambda m: self._keep(m, self.follower), 50)

    def _keep(self, msg, into):
        if self.joint in msg.name:
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            into.append((stamp, msg.position[list(msg.name).index(self.joint)]))


def at(series, t):
    """Linear interpolation of a sorted [(t, value)] at t, or None outside it."""
    times = [s[0] for s in series]
    i = bisect.bisect_left(times, t)
    if i == 0 or i >= len(series):
        return None
    (t0, v0), (t1, v1) = series[i - 1], series[i]
    return v0 + (v1 - v0) * (t - t0) / (t1 - t0) if t1 > t0 else v0


def best_delay(leader, follower, longest=1.0, step=0.005):
    """Return (delay, rms error at it, rms error at no delay), in s and rad."""
    def rms(delay):
        errors = [v - at(follower, t + delay) for t, v in leader
                  if at(follower, t + delay) is not None]
        return math.sqrt(sum(e * e for e in errors) / len(errors)) if errors else math.inf
    trials = [(rms(k * step), k * step) for k in range(int(longest / step) + 1)]
    error, delay = min(trials)
    return delay, error, trials[0][0]


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--joint', default='shoulder_pan')
    parser.add_argument('--seconds', type=float, default=12.0)
    args = parser.parse_args(argv)

    rclpy.init()
    node = Recorder(args.joint)
    end = time.time() + args.seconds
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
    leader, follower = sorted(node.leader), sorted(node.follower)
    node.destroy_node()
    rclpy.shutdown()

    print(f'\n  {args.joint}: {len(leader)} leader readings, '
          f'{len(follower)} follower states in {args.seconds:.0f} s')
    if len(leader) < 20 or len(follower) < 20:
        print('  FAIL  not enough of both to compare. Is the leader node running, '
              'and the follower?')
        return 1
    swing = max(v for _, v in leader) - min(v for _, v in leader)
    delay, error, undelayed = best_delay(leader, follower)
    print(f'  the leader swung {math.degrees(swing):.0f} deg')
    print(f'  follower behind the leader by {delay * 1000:.0f} ms '
          f'(error left {math.degrees(error):.2f} deg; '
          f'{math.degrees(undelayed):.2f} deg if it were not behind)')

    failures = []
    if swing < math.radians(5):
        failures.append('the leader hardly moved; is a hand on it (HAND=...)?')
    if delay >= 0.995:
        failures.append('the best delay is the longest tried: the follower may '
                        'not be following at all')
    if error > math.radians(3):
        failures.append(f'even at the best delay the follower is '
                        f'{math.degrees(error):.1f} deg off: it is not copying')
    print()
    for line in failures:
        print(f'  FAIL  {line}')
    if failures:
        return 1
    print('  ok    the follower copies the leader; the delay above is the '
          'software chain on fake buses, not a real arm')
    return 0


if __name__ == '__main__':
    sys.exit(main())
