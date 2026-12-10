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

"""The parts of WebSocket (RFC 6455) that the HMI page needs, with the Python standard library.

Opening handshake, text frames, fragmented messages, ping, pong and close; no extension. Frames
from a client must be masked (section 5.1); frames from the server are not.
"""

import base64
import hashlib
import os
import struct

GUID = '258EAFA5-E914-47DA-95CA-C5AB0DC85B11'

CONTINUATION = 0x0
TEXT = 0x1
BINARY = 0x2
CLOSE = 0x8
PING = 0x9
PONG = 0xA
CONTROL = (CLOSE, PING, PONG)

CLOSE_NORMAL = 1000
CLOSE_PROTOCOL_ERROR = 1002
CLOSE_UNSUPPORTED = 1003
CLOSE_TOO_BIG = 1009


class ProtocolError(Exception):
    """A frame that breaks RFC 6455; the connection is closed with the code given."""

    def __init__(self, message, code=CLOSE_PROTOCOL_ERROR):
        super().__init__(message)
        self.code = code


def accept_key(key):
    """Sec-WebSocket-Accept answering the Sec-WebSocket-Key of a client."""
    return base64.b64encode(hashlib.sha1((key + GUID).encode('ascii')).digest()).decode('ascii')


def valid_key(key):
    """A client key is 16 random bytes in base64 (section 4.1)."""
    try:
        return len(base64.b64decode(key, validate=True)) == 16
    except (ValueError, TypeError):
        return False


def encode_frame(payload, opcode=TEXT, fin=True, mask=False):
    """One frame. mask=True for a client (tests): a random masking key is used."""
    if isinstance(payload, str):
        payload = payload.encode('utf-8')
    first = (0x80 if fin else 0) | opcode
    length = len(payload)
    mask_bit = 0x80 if mask else 0
    if length < 126:
        header = struct.pack('!BB', first, mask_bit | length)
    elif length < 1 << 16:
        header = struct.pack('!BBH', first, mask_bit | 126, length)
    else:
        header = struct.pack('!BBQ', first, mask_bit | 127, length)
    if not mask:
        return header + payload
    key = os.urandom(4)
    return header + key + apply_mask(payload, key)


def apply_mask(payload, key):
    """XOR with the 4-byte masking key; the same operation masks and unmasks."""
    if not payload:
        return b''
    repeated = (key * (len(payload) // 4 + 1))[:len(payload)]
    return (int.from_bytes(payload, 'big') ^ int.from_bytes(repeated, 'big')).to_bytes(
        len(payload), 'big')


def close_payload(code, reason=''):
    return struct.pack('!H', code) + reason.encode('utf-8')[:120]


async def read_frame(reader, max_size, require_mask=True):
    """(fin, opcode, payload) of the next frame; IncompleteReadError when the peer is gone."""
    first, second = await reader.readexactly(2)
    fin = bool(first & 0x80)
    if first & 0x70:
        raise ProtocolError('reserved bits set (no extension was negotiated)')
    opcode = first & 0x0F
    masked = bool(second & 0x80)
    length = second & 0x7F
    if length == 126:
        (length,) = struct.unpack('!H', await reader.readexactly(2))
    elif length == 127:
        (length,) = struct.unpack('!Q', await reader.readexactly(8))
    if opcode in CONTROL and (length > 125 or not fin):
        raise ProtocolError('control frame fragmented or longer than 125 bytes')
    if opcode not in CONTROL and opcode not in (CONTINUATION, TEXT, BINARY):
        raise ProtocolError(f'unknown opcode {opcode}')
    if require_mask and not masked:
        raise ProtocolError('frame from the client not masked')
    if length > max_size:
        raise ProtocolError(f'frame of {length} bytes, more than {max_size}', CLOSE_TOO_BIG)
    key = await reader.readexactly(4) if masked else b''
    payload = await reader.readexactly(length) if length else b''
    if masked:
        payload = apply_mask(payload, key)
    return fin, opcode, payload


class MessageReader:
    """Assembles data frames into messages; control frames are returned as they come."""

    def __init__(self, reader, max_size, require_mask=True):
        self.reader = reader
        self.max_size = max_size
        self.require_mask = require_mask
        self._opcode = None
        self._parts = []
        self._size = 0

    async def next(self):
        """(opcode, payload) of the next whole message or control frame."""
        while True:
            fin, opcode, payload = await read_frame(self.reader, self.max_size,
                                                    self.require_mask)
            if opcode in CONTROL:
                return opcode, payload
            if opcode == CONTINUATION:
                if self._opcode is None:
                    raise ProtocolError('continuation frame without a message started')
            else:
                if self._opcode is not None:
                    raise ProtocolError('new message before the end of the previous one')
                self._opcode = opcode
            self._size += len(payload)
            if self._size > self.max_size:
                raise ProtocolError(f'message longer than {self.max_size} bytes', CLOSE_TOO_BIG)
            self._parts.append(payload)
            if fin:
                message = (self._opcode, b''.join(self._parts))
                self._opcode, self._parts, self._size = None, [], 0
                return message
