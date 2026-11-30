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
Read an STS3215 bus from Python: enough of the protocol for a leader arm.

The follower's driver is C++ (threevn_hardware/feetech_protocol.hpp),
because it runs inside the controller manager's real-time loop. A leader
arm is read by an ordinary node, and needs only two things from its
servos: their positions, and to be left limp. So this is the read half
of the same protocol, byte for byte, and NOTHING that writes:

    FF FF  ID  LEN  INSTR  PARAM...  CHK
    LEN = params + 2;  CHK = ~(ID + LEN + INSTR + PARAMS) & 0xFF

No write instruction is encoded here on purpose. A leader's servos are
limp so a hand can move them; a reader that could enable torque could
also lock a student's hand in place.

The pure functions are tested without a bus (test/test_feetech.py),
against packets worked out by hand and against the C++ encoder's
documented examples.
"""

import math
import socket
import time

HEADER = 0xFF
BROADCAST = 0xFE
READ = 0x02
SYNC_READ = 0x82
PRESENT_POSITION = 56
TORQUE_ENABLE = 40
COUNTS_PER_TURN = 4096
CENTRE = 2048
RADIANS_PER_COUNT = 2.0 * math.pi / COUNTS_PER_TURN


class BusError(RuntimeError):
    """The bus did not answer as asked: silence, a bad checksum, a wrong id."""


def checksum(body):
    """Return the servo's checksum over ID, LEN, INSTR and params."""
    return (~sum(body)) & 0xFF


def encode(servo_id, instruction, params=()):
    """Return one instruction packet, as bytes."""
    body = [servo_id, len(params) + 2, instruction, *params]
    return bytes([HEADER, HEADER, *body, checksum(body)])


def encode_read(servo_id, address, length):
    """Ask one servo for `length` bytes from `address`."""
    return encode(servo_id, READ, (address, length))


def encode_sync_read(address, length, ids):
    """Ask every servo in `ids`, in that order, for the same registers."""
    return encode(BROADCAST, SYNC_READ, (address, length, *ids))


def parse_status(data):
    """
    Split `data` into status packets: a list of (id, error, params), and the rest.

    The rest is whatever is left of an incomplete packet, to be kept and
    prefixed to the next delivery. Bytes that cannot start a packet are
    skipped; a packet whose checksum fails raises BusError, because a
    position read from a corrupted reply is a position nobody sent.
    """
    packets, i = [], 0
    while True:
        start = data.find(bytes([HEADER, HEADER]), i)
        if start < 0 or len(data) - start < 6:
            return packets, data[start:] if start >= 0 else b''
        length = data[start + 3]
        end = start + 4 + length
        if len(data) < end:
            return packets, data[start:]
        body = data[start + 2:end - 1]
        if checksum(body) != data[end - 1]:
            raise BusError(f'checksum failed on a reply from servo {body[0]}')
        packets.append((body[0], body[2], bytes(body[3:])))
        i = end


def word(low, high):
    """Join two bytes, low first, as the servo stores a 16-bit value."""
    return low | (high << 8)


def to_radians(count, zero_count=CENTRE, direction=1):
    """Convert a servo count to a joint angle, through one arm's calibration."""
    return direction * (count - zero_count) * RADIANS_PER_COUNT


class TcpBus:
    """
    A servo bus behind a TCP socket.

    The fake bus, or a real adapter served from a Mac, where Docker
    cannot reach USB. Serial is the other transport. It is not here yet, because nothing on
    this side has had a real leader arm to read; when one exists it is a
    second class with the same positions().
    """

    def __init__(self, endpoint, timeout=0.05):
        host, port = endpoint.rsplit(':', 1)
        self.sock = socket.create_connection((host, int(port)), timeout=2.0)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.timeout = timeout
        self.pending = b''

    def close(self):
        self.sock.close()

    def _exchange(self, packet, replies):
        self.sock.sendall(packet)
        got, deadline = [], time.monotonic() + self.timeout
        while len(got) < replies:
            left = deadline - time.monotonic()
            if left <= 0:
                break
            self.sock.settimeout(left)
            try:
                chunk = self.sock.recv(512)
            except socket.timeout:
                break
            if not chunk:
                raise BusError('the bus closed the connection')
            packets, self.pending = parse_status(self.pending + chunk)
            got.extend(packets)
        return got

    def positions(self, ids):
        """
        Return the present position of every servo in `ids`, in counts, in order.

        One sync read: one request, one reply per servo. Raises BusError
        naming the servos that did not answer, rather than returning a
        list with a hole where a joint should be.
        """
        replies = self._exchange(encode_sync_read(PRESENT_POSITION, 2, ids),
                                 len(ids))
        found = {sid: params for sid, _, params in replies if len(params) == 2}
        missing = [sid for sid in ids if sid not in found]
        if missing:
            raise BusError(f'no position from servo(s) {missing}')
        return [word(*found[sid]) for sid in ids]
