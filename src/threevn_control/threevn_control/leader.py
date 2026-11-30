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
Read a leader arm's servos, and drive the follower with them.

    ros2 run threevn_control leader --ros-args -p endpoint:=127.0.0.1:6561

One more client of the same interface as the keyboard teleop: it sends
the follower's arm_controller a trajectory and its gripper_controller a
goal. Nothing below the seam knows its targets come from a hand.

Three things it does on purpose:

  * It only READS the leader's bus (threevn_control/feetech.py cannot
    write). A leader's servos are limp so a hand can move them.
  * Each arm has its OWN calibration. The leader's zeros and directions
    are the profile's `leader:` block; the follower's are its `joints:`.
    Reading the leader through the follower's numbers moves the follower
    somewhere else.
  * The FOLLOWER's limits decide. A hand can push the leader past where
    the follower may go; such a target is clipped to the follower's
    limit, read from its description, and the clip is counted.

It also publishes what it read, stamped, on /leader/joint_states: the
record a lag measurement or a demonstration needs.
"""

from control_msgs.action import GripperCommand
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from sensor_msgs.msg import JointState
from threevn_control.feetech import BusError, TcpBus, to_radians
from threevn_robot_description import describe as describing
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


def leader_map(cfg):
    """
    Return [(joint, servo id, zero count, direction)] for the leader, in order.

    The arm's joints in arm_controller order, then the gripper, from the
    profile. Refuses a leader block that leaves a joint out, rather than
    driving the follower with a joint missing.
    """
    joints = list(cfg['arm']['joints']) + [cfg['gripper']['joint']]
    declared = (cfg.get('leader') or {}).get('joints') or {}
    missing = [j for j in joints if j not in declared]
    if missing:
        raise ValueError(f"the profile's leader block has no {missing}")
    return [(j, int(declared[j]['id']), int(declared[j]['zero_count']),
             int(declared[j]['direction'])) for j in joints]


def clip(value, limits):
    """Return (value inside `limits`, whether it had to be moved)."""
    low, high = limits
    inside = min(max(value, low), high)
    return inside, inside != value


class Leader(Node):
    """Read the leader at a fixed rate; send each reading to the follower."""

    def __init__(self):
        super().__init__('leader')
        self.declare_parameter('profile', 'so101_follower')
        self.declare_parameter('endpoint', '127.0.0.1:6561')
        profile = self.get_parameter('profile').value
        cfg = describing.load_profile(describing.profile_path(profile))
        self.map = leader_map(cfg)
        self.arm = list(cfg['arm']['joints'])
        self.gripper = cfg['gripper']['joint']
        rate = float(cfg['leader'].get('rate_hz', 30.0))
        self.declare_parameter('rate_hz', rate)
        rate = float(self.get_parameter('rate_hz').value)
        # The follower's limits, from the description it runs, not from a
        # second list typed here.
        self.limits = describing.robot_facts(profile)['limits']
        self.horizon = Duration(seconds=2.0 / rate)
        self.bus = TcpBus(self.get_parameter('endpoint').value)
        self.trajectory = self.create_publisher(
            JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.readings = self.create_publisher(JointState, '/leader/joint_states', 10)
        self.jaw = ActionClient(self, GripperCommand, '/gripper_controller/gripper_cmd')
        self.last_jaw = None
        self.clipped = 0
        self.timer = self.create_timer(1.0 / rate, self.tick)
        self.get_logger().info(
            f'reading the leader at {self.get_parameter("endpoint").value}, '
            f'{rate:.0f} Hz, servos {[sid for _, sid, _, _ in self.map]}')

    def tick(self):
        try:
            counts = self.bus.positions([sid for _, sid, _, _ in self.map])
        except (BusError, OSError) as exc:
            self.get_logger().warn(f'leader not read: {exc}', throttle_duration_sec=2.0)
            return
        now = self.get_clock().now()
        angles = {joint: to_radians(count, zero, direction)
                  for (joint, _, zero, direction), count in zip(self.map, counts)}

        state = JointState()
        state.header.stamp = now.to_msg()
        state.name = list(angles)
        state.position = list(angles.values())
        self.readings.publish(state)

        targets = {}
        for joint, angle in angles.items():
            targets[joint], moved = clip(angle, self.limits[joint])
            if moved:
                self.clipped += 1
                self.get_logger().warn(
                    f'{joint}: the leader is at {angle:+.2f} rad, past the '
                    f"follower's limit; sending {targets[joint]:+.2f}",
                    throttle_duration_sec=2.0)

        trajectory = JointTrajectory()
        trajectory.joint_names = self.arm
        point = JointTrajectoryPoint()
        point.positions = [targets[j] for j in self.arm]
        point.time_from_start = self.horizon.to_msg()
        trajectory.points = [point]
        self.trajectory.publish(trajectory)

        jaw = targets[self.gripper]
        if self.jaw.server_is_ready() and (
                self.last_jaw is None or abs(jaw - self.last_jaw) > 0.02):
            goal = GripperCommand.Goal()
            goal.command.position = jaw
            goal.command.max_effort = 10.0
            self.jaw.send_goal_async(goal)
            self.last_jaw = jaw

    def destroy_node(self):
        self.bus.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = Leader()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
