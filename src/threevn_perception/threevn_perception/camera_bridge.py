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
The real camera's way into ROS: frames from the host, published as a camera.

    make camera-bridge                       in the container; leave it running
    make camera-send                         on the host: the webcam
    make camera-send CAMERA=fake             or a test pattern

The host pushes frames (threevn_perception.frames) to this node's port,
which docker/compose.yml publishes on the host's loopback only. This
node publishes them as `/camera/image_raw` and `/camera/camera_info`,
in `camera_optical_frame`, which is what Gazebo's camera publishes. So
nothing downstream, `make camera` included, can tell which camera it is
reading: the hardware seam again, for a sensor.

The CameraInfo comes from the calibration file the profile names
(sensors.camera.camera_info). It is read once at start; after
`make camera-calibrate`, restart this node.

Stamps are taken when a frame ARRIVES here, not when the host's camera
took it: the host's clock and the container's are not the same clock,
and a USB camera's own timestamp is when the frame reached the host
anyway. For a cube that is not moving it does not matter; for a moving
arm, the gap is measured, not assumed away.
"""

import os
import socket
import threading

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from threevn_perception import camera_model, frames
import yaml

DEFAULT_PORT = 6570


def profile_camera_info(profile):
    """The calibration file a robot profile names, from the installed description."""
    from ament_index_python.packages import get_package_share_directory
    config = os.path.join(get_package_share_directory('threevn_robot_description'),
                          'config')
    with open(os.path.join(config, f'{profile}.yaml'), encoding='utf-8') as f:
        camera = (yaml.safe_load(f).get('sensors') or {}).get('camera') or {}
    if 'camera_info' not in camera:
        raise RuntimeError(f'profile {profile!r} names no camera_info file')
    return os.path.join(config, camera['camera_info'])


def camera_info_message(model, frame_id):
    msg = CameraInfo()
    msg.header.frame_id = frame_id
    msg.width, msg.height = model.width, model.height
    msg.distortion_model = model.distortion_model
    msg.d = [float(x) for x in model.d]
    msg.k = [float(x) for x in model.k]
    msg.r = [float(x) for x in model.r]
    msg.p = [float(x) for x in model.p]
    return msg


class CameraBridge(Node):

    def __init__(self):
        super().__init__('camera_bridge')
        self.declare_parameter('profile', 'so101_follower')
        self.declare_parameter('camera_info', '')
        self.declare_parameter('port', DEFAULT_PORT)
        self.declare_parameter('frame_id', 'camera_optical_frame')
        path = (self.get_parameter('camera_info').value
                or profile_camera_info(self.get_parameter('profile').value))
        self.model = camera_model.load(path)
        self.frame_id = self.get_parameter('frame_id').value
        self.info = camera_info_message(self.model, self.frame_id)
        self.image_pub = self.create_publisher(Image, '/camera/image_raw', 5)
        self.info_pub = self.create_publisher(CameraInfo, '/camera/camera_info', 5)
        k = camera_model.intrinsics(self.model)
        self.get_logger().info(
            f'{os.path.basename(path)}: {self.model.width} x {self.model.height}, '
            f'fx {k.fx:.1f}, provenance {self.model.provenance}')
        if self.model.provenance != 'measured':
            self.get_logger().warning(
                'the camera_info is ASSUMED: a perfect pinhole, no distortion. '
                'Calibrate (make camera-calibrate) before trusting a position '
                'from this camera.')
        self.port = self.get_parameter('port').value
        self.server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        # All interfaces INSIDE the container; compose publishes the port
        # on the host's 127.0.0.1 only, so nothing off the machine reaches it.
        self.server.bind(('0.0.0.0', self.port))
        self.server.listen(1)
        self.published = 0
        self.thread = threading.Thread(target=self.serve, daemon=True)
        self.thread.start()
        self.get_logger().info(
            f'waiting for frames on port {self.port}: run `make camera-send` '
            f'on the host')

    def serve(self):
        while rclpy.ok():
            try:
                connection, peer = self.server.accept()
            except OSError:
                return
            self.get_logger().info(f'frames arriving from {peer[0]}')
            with connection:
                try:
                    while rclpy.ok():
                        frame = frames.read_frame(connection.recv)
                        if frame is None:
                            break
                        self.publish(frame)
                except (frames.FrameError, OSError) as error:
                    self.get_logger().error(f'dropped the sender: {error}')
            self.get_logger().info('the sender went away; waiting for another')

    def publish(self, frame):
        if (frame.width, frame.height) != (self.model.width, self.model.height):
            # Published anyway, the intrinsics would be for another
            # picture: every position off by the ratio, and nothing to say so.
            self.get_logger().error(
                f'frame is {frame.width} x {frame.height}; the calibration is '
                f'{self.model.width} x {self.model.height}. Not published.',
                throttle_duration_sec=5.0)
            return
        stamp = self.get_clock().now().to_msg()
        image = Image()
        image.header.stamp = stamp
        image.header.frame_id = self.frame_id
        image.width, image.height = frame.width, frame.height
        image.encoding = 'rgb8'
        image.step = frame.width * 3
        image.data = frame.rgb
        self.info.header.stamp = stamp
        self.image_pub.publish(image)
        self.info_pub.publish(self.info)
        self.published += 1
        if self.published == 1 or self.published % 50 == 0:
            self.get_logger().info(f'{self.published} frames published')

    def destroy_node(self):
        self.server.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CameraBridge()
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
