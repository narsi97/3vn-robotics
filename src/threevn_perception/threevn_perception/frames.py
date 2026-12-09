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
Camera frames over a socket: the wire between the host and the container.

Docker on macOS cannot hand a USB device to a container, so the webcam
is opened on the host (scripts/camera_host.py serve) and its frames
cross a TCP socket to the container (camera_bridge), which publishes
them. The same path is used on Linux, so there is one way a real camera
reaches ROS, and OpenCV and camera access stay off the robot image.

Uncompressed on purpose. 640 x 480 RGB is 0.9 MB a frame, 4.6 MB/s at
5 Hz: nothing for a socket on one machine, and JPEG would add a decoder
to the robot image and blur exactly the edges a calibration measures.

    b'3VNF'  u16 version  u16 width  u16 height  u16 reserved
    u32 sequence  f64 host time (seconds)  u32 payload length
    payload: width * height * 3 bytes, rgb8, rows top to bottom

Plain struct, no ROS, no numpy: the host side imports this file too.
"""

import collections
import struct

MAGIC = b'3VNF'
VERSION = 1
HEADER = struct.Struct('<4sHHHHIdI')
#: Larger than any webcam mode this project uses, small enough that a
#: corrupt length cannot make the reader allocate gigabytes.
MAX_PIXELS = 1920 * 1080

Frame = collections.namedtuple('Frame', 'width height sequence host_time rgb')


class FrameError(ValueError):
    """The stream is not frames: wrong magic, version or size."""


def encode(width, height, sequence, host_time, rgb):
    """Return the bytes for one frame. `rgb` is width * height * 3 bytes."""
    if len(rgb) != width * height * 3:
        raise FrameError(f'{len(rgb)} bytes is not {width} x {height} x 3')
    return HEADER.pack(MAGIC, VERSION, width, height, 0, sequence & 0xFFFFFFFF,
                       float(host_time), len(rgb)) + bytes(rgb)


def decode_header(header):
    """Return (width, height, sequence, host_time, payload length)."""
    magic, version, width, height, _, sequence, host_time, length = \
        HEADER.unpack(header)
    if magic != MAGIC:
        raise FrameError(f'bad magic {magic!r}: this is not a camera frame '
                         f'stream (is the port another service?)')
    if version != VERSION:
        raise FrameError(f'frame version {version}, this reader speaks {VERSION}')
    if not 0 < width * height <= MAX_PIXELS:
        raise FrameError(f'{width} x {height} is not a picture this reads')
    if length != width * height * 3:
        raise FrameError(f'payload of {length} bytes for {width} x {height} rgb8')
    return width, height, sequence, host_time, length


def read_exactly(read, size):
    """
    Read `size` bytes with `read(n)` (a socket's recv), or None at a clean end.

    A stream that stops part-way through is an error, not an end: half a
    frame published as a frame is a picture with its bottom missing.
    """
    chunks, got = [], 0
    while got < size:
        chunk = read(min(size - got, 1 << 20))
        if not chunk:
            if got == 0:
                return None
            raise FrameError(f'the stream ended {size - got} bytes into a frame')
        chunks.append(chunk)
        got += len(chunk)
    return b''.join(chunks)


def read_frame(read):
    """Return the next Frame from `read`, or None when the stream ends cleanly."""
    header = read_exactly(read, HEADER.size)
    if header is None:
        return None
    width, height, sequence, host_time, length = decode_header(header)
    payload = read_exactly(read, length)
    if payload is None:
        raise FrameError('the stream ended between a header and its picture')
    return Frame(width, height, sequence, host_time, payload)
