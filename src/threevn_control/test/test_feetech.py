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
The leader arm's half of the servo protocol, and its calibration.

No bus, no ROS graph: packets worked out by hand, and the profile's
leader block read the way the node reads it. The node against a bus is
rehearsed with two fake buses; see the leader-and-follower lesson.
"""

import math

import pytest
from threevn_control import feetech
from threevn_control.leader import clip, leader_map
from threevn_robot_description import describe as describing


def test_a_read_packet_matches_the_one_worked_by_hand():
    """Read 2 bytes at 56 from servo 1: FF FF 01 04 02 38 02 BE."""
    # 1 + 4 + 2 + 56 + 2 = 65 = 0x41; ~0x41 & 0xFF = 0xBE.
    assert feetech.encode_read(1, 56, 2) == bytes(
        [0xFF, 0xFF, 0x01, 0x04, 0x02, 0x38, 0x02, 0xBE])


def test_a_sync_read_asks_every_servo_in_order():
    packet = feetech.encode_sync_read(56, 2, [1, 2, 3])
    assert packet[:5] == bytes([0xFF, 0xFF, 0xFE, 7, 0x82])
    assert list(packet[5:10]) == [56, 2, 1, 2, 3]
    assert packet[-1] == feetech.checksum(list(packet[2:-1]))


def _status(servo_id, params, error=0):
    body = [servo_id, len(params) + 2, error, *params]
    return bytes([0xFF, 0xFF, *body, feetech.checksum(body)])


def test_replies_are_split_and_a_partial_one_is_kept():
    data = _status(1, [0x00, 0x08]) + _status(2, [0x10, 0x08])[:4]
    packets, rest = feetech.parse_status(data)
    assert packets == [(1, 0, bytes([0x00, 0x08]))]
    assert rest == _status(2, [0x10, 0x08])[:4]
    packets, rest = feetech.parse_status(rest + _status(2, [0x10, 0x08])[4:])
    assert packets == [(2, 0, bytes([0x10, 0x08]))] and rest == b''


def test_a_reply_with_a_bad_checksum_is_refused():
    """A position read from a corrupted reply is a position nobody sent."""
    bad = bytearray(_status(1, [0x00, 0x08]))
    bad[-1] ^= 0xFF
    with pytest.raises(feetech.BusError):
        feetech.parse_status(bytes(bad))


def test_noise_before_a_packet_is_skipped():
    packets, _ = feetech.parse_status(b'\x00\x13' + _status(3, [0x00, 0x08]))
    assert packets == [(3, 0, bytes([0x00, 0x08]))]


def test_counts_become_radians_through_a_calibration():
    assert feetech.to_radians(2048) == 0.0
    assert feetech.to_radians(3072) == pytest.approx(math.pi / 2)
    # The same shaft, read through a reversed servo, is the other way.
    assert feetech.to_radians(3072, direction=-1) == pytest.approx(-math.pi / 2)
    # And through a different zero, somewhere else entirely.
    assert feetech.to_radians(3072, zero_count=2000) == pytest.approx(
        (3072 - 2000) * 2 * math.pi / 4096)


def test_this_module_cannot_write_to_a_servo():
    """A leader is limp so a hand can move it; the reader has no way to lock it."""
    names = [n for n in dir(feetech) if 'write' in n.lower() or 'torque' in n.lower()]
    assert names == ['TORQUE_ENABLE'], names


# -- the profile's leader block -------------------------------------------

CFG = describing.load_profile('so101_follower')


def test_the_leader_names_every_joint_the_follower_drives_in_order():
    order = [joint for joint, _, _, _ in leader_map(CFG)]
    assert order == list(CFG['arm']['joints']) + [CFG['gripper']['joint']]


def test_the_leader_has_its_own_calibration_block():
    """Two arms, two calibrations; the leader's is not the follower's joints block."""
    assert 'leader' in CFG and CFG['leader']['joints'] is not CFG['joints']
    assert CFG['leader'].get('provenance') in ('assumed', 'measured')


def test_a_leader_block_missing_a_joint_is_refused():
    cfg = dict(CFG, leader={'joints': {k: v for k, v in CFG['leader']['joints'].items()
                                       if k != 'wrist_roll'}})
    with pytest.raises(ValueError, match='wrist_roll'):
        leader_map(cfg)


def test_the_followers_limits_decide():
    assert clip(2.5, (-1.9, 1.9)) == (1.9, True)
    assert clip(-0.3, (-1.9, 1.9)) == (-0.3, False)
