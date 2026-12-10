# Copyright 2026 Niel MBEDE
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

"""Handshake and frames of websocket.py against RFC 6455."""

import asyncio

import pytest

from pge_hmi.websocket import (
    accept_key, apply_mask, CLOSE_TOO_BIG, CONTINUATION, encode_frame, MessageReader, PING,
    ProtocolError, read_frame, TEXT, valid_key)


def reader_of(*frames):
    reader = asyncio.StreamReader()
    for frame in frames:
        reader.feed_data(frame)
    reader.feed_eof()
    return reader


def run(coroutine):
    return asyncio.run(coroutine)


def read(frame, max_size):
    """read_frame() of one frame; the stream is made in the event loop, as asyncio requires."""
    async def scenario():
        return await read_frame(reader_of(frame), max_size)
    return run(scenario())


def test_accept_key_of_the_rfc_example():
    # Section 1.3 of RFC 6455.
    assert accept_key('dGhlIHNhbXBsZSBub25jZQ==') == 's3pPLMBiTxaQ9kYGzzhZRbK+xOo='
    assert valid_key('dGhlIHNhbXBsZSBub25jZQ==')
    assert not valid_key('short')
    assert not valid_key('not base64 !!')


def test_mask_is_its_own_inverse():
    key = b'\x01\x02\x03\x04'
    payload = b'Hello, orchestrator'
    assert apply_mask(apply_mask(payload, key), key) == payload
    assert apply_mask(b'', key) == b''


@pytest.mark.parametrize('size', [0, 5, 125, 126, 1000, 65535, 65536, 70000])
def test_masked_frames_of_every_length_are_read_back(size):
    payload = bytes(range(256)) * (size // 256) + bytes(range(size % 256))
    assert read(encode_frame(payload, TEXT, mask=True), 1 << 20) == (True, TEXT, payload)


def test_unmasked_client_frame_is_refused():
    with pytest.raises(ProtocolError):
        read(encode_frame(b'x', TEXT), 1024)


def test_too_big_frame_is_refused_with_1009():
    with pytest.raises(ProtocolError) as error:
        read(encode_frame(b'x' * 2000, TEXT, mask=True), 1024)
    assert error.value.code == CLOSE_TOO_BIG


def test_long_control_frame_is_refused():
    with pytest.raises(ProtocolError):
        read(encode_frame(b'x' * 126, PING, mask=True), 1024)


def test_fragmented_message_with_a_ping_in_between():
    frames = (encode_frame(b'{"op":', TEXT, fin=False, mask=True),
              encode_frame(b'are you there', PING, mask=True),
              encode_frame(b'"subscribe"}', CONTINUATION, mask=True))

    async def scenario():
        messages = MessageReader(reader_of(*frames), 1024)
        return [await messages.next(), await messages.next()]

    assert run(scenario()) == [(PING, b'are you there'), (TEXT, b'{"op":"subscribe"}')]


def test_continuation_without_start_is_refused():
    async def scenario():
        await MessageReader(reader_of(encode_frame(b'x', CONTINUATION, mask=True)), 1024).next()

    with pytest.raises(ProtocolError):
        run(scenario())


def test_peer_gone_raises_incomplete_read():
    with pytest.raises(asyncio.IncompleteReadError):
        read(b'\x81', 1024)
