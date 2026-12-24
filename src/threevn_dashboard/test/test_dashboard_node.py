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
The dashboard node names the robot that is running.

The node is built in a process of its own. A process that has had a ROS
node in it keeps some of the middleware's threads, and the flake8 test in
this suite forks.
"""

import json
import os
import socket
import subprocess
import sys

SO101_IN_GAZEBO = """
<robot name="so101_follower">
  <threevn_semantics profile="so101_follower"/>
  <ros2_control name="so101" type="system">
    <hardware><plugin>gz_ros2_control/GazeboSimSystem</plugin></hardware>
  </ros2_control>
</robot>
"""

#: Hands the node a description the way its subscription would, then asks
#: it over HTTP. No robot, and nothing is spun.
ASK_THE_NODE = """
import sys
import urllib.request

import rclpy
from std_msgs.msg import String
from threevn_dashboard.dashboard_node import DashboardNode

port, description = sys.argv[1:]
rclpy.init(args=['--ros-args', '-p', 'host:=127.0.0.1', '-p', 'port:=' + port])
node = DashboardNode()
node._on_description(String(data=description))
url = 'http://127.0.0.1:' + port + '/api/version'
print(urllib.request.urlopen(url, timeout=5).read().decode())
node.shutdown()
rclpy.shutdown()
"""


def test_the_running_robot_is_named_whatever_the_dashboard_was_told():
    """
    What the robot says it is wins over what the dashboard was started with.

    `make dash` cannot know what is running. It said `mock`, and the
    simulated SO-101 was shown as a threevn_arm_v1 on mock hardware.
    """
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        port = sock.getsockname()[1]
    told = {'THREEVN_ROBOT_MODEL': 'threevn_arm_v1',
            'THREEVN_PROFILE': 'threevn_arm_v1', 'THREEVN_TARGET': 'mock'}
    asked = subprocess.run(
        [sys.executable, '-c', ASK_THE_NODE, str(port), SO101_IN_GAZEBO],
        env={**os.environ, **told}, capture_output=True, text=True, timeout=60)
    assert asked.returncode == 0, asked.stderr
    version = json.loads(asked.stdout)
    assert (version['robot_model'], version['config_profile'],
            version['hardware_target']) == ('so101_follower', 'so101_follower', 'gz')
