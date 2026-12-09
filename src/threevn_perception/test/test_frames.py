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

"""The wire between the host's webcam and the container, without either."""

import io

import pytest
from threevn_perception.frames import (
    HEADER,
    FrameError,
    encode,
    read_frame,
)


def picture(width=4, height=3, value=7):
    return bytes([value]) * (width * height * 3)


def stream(*chunks, piece=None):
    """A recv() over `chunks`, optionally handing out `piece` bytes at a time."""
    data = io.BytesIO(b''.join(chunks))
    return lambda n: data.read(min(n, piece) if piece else n)


def test_a_frame_round_trips():
    frame = read_frame(stream(encode(4, 3, 9, 123.5, picture())))
    assert (frame.width, frame.height, frame.sequence, frame.host_time) == (4, 3, 9, 123.5)
    assert frame.rgb == picture()


def test_frames_arrive_in_order_even_a_byte_at_a_time():
    """A socket hands out whatever it has; the reader must not care where it splits."""
    read = stream(encode(4, 3, 1, 0.0, picture(value=1)),
                  encode(4, 3, 2, 0.2, picture(value=2)), piece=1)
    assert read_frame(read).rgb == picture(value=1)
    assert read_frame(read).sequence == 2
    assert read_frame(read) is None


def test_a_clean_end_is_none():
    assert read_frame(stream()) is None


def test_a_stream_cut_part_way_through_a_frame_is_an_error():
    """Half a picture published as a picture has its bottom missing."""
    whole = encode(4, 3, 1, 0.0, picture())
    with pytest.raises(FrameError, match='ended'):
        read_frame(stream(whole[:-5]))
    with pytest.raises(FrameError):
        read_frame(stream(whole[:HEADER.size - 2]))


def test_something_else_on_the_port_is_named():
    with pytest.raises(FrameError, match='not a camera frame'):
        read_frame(stream(b'HTTP/1.1 200 OK\r\n' + b'x' * 64))


def test_a_corrupt_size_cannot_make_the_reader_allocate_gigabytes():
    header = bytearray(encode(4, 3, 1, 0.0, picture())[:HEADER.size])
    header[6:8] = (60000).to_bytes(2, 'little')
    header[8:10] = (60000).to_bytes(2, 'little')
    with pytest.raises(FrameError, match='not a picture'):
        read_frame(stream(bytes(header)))


def test_the_payload_must_match_the_size():
    with pytest.raises(FrameError):
        encode(4, 3, 1, 0.0, picture()[:-1])
