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

"""Small WebSocket client of the HMI bridge for the tests: what the page does, without a browser."""

import asyncio
import base64
import json
import os

from pge_hmi.websocket import accept_key, CLOSE, encode_frame, MessageReader, PING, TEXT


class HmiClient:
    """Connects to ws://host:port/ws; send() and receive() JSON messages."""

    def __init__(self, reader, writer):
        self.reader = reader
        self.writer = writer
        self.messages = MessageReader(reader, 1 << 20, require_mask=False)

    @classmethod
    async def connect(cls, host, port, origin=None, path='/ws'):
        """Returns the client, or raises ConnectionError with the HTTP status line."""
        reader, writer = await asyncio.open_connection(host, port)
        key = base64.b64encode(os.urandom(16)).decode('ascii')
        lines = [f'GET {path} HTTP/1.1', f'Host: {host}:{port}', 'Upgrade: websocket',
                 'Connection: Upgrade', f'Sec-WebSocket-Key: {key}', 'Sec-WebSocket-Version: 13']
        if origin:
            lines.append(f'Origin: {origin}')
        writer.write(('\r\n'.join(lines) + '\r\n\r\n').encode('latin-1'))
        await writer.drain()
        head = (await reader.readuntil(b'\r\n\r\n')).decode('latin-1')
        status = head.split('\r\n', 1)[0]
        accepted = f'Sec-WebSocket-Accept: {accept_key(key)}' in head
        if status.split(' ')[1:2] != ['101'] or not accepted:
            writer.close()
            raise ConnectionError(status)
        return cls(reader, writer)

    async def send(self, message):
        text = message if isinstance(message, str) else json.dumps(message)
        self.writer.write(encode_frame(text, TEXT, mask=True))
        await self.writer.drain()

    async def send_frame(self, payload, opcode, mask=True):
        self.writer.write(encode_frame(payload, opcode, mask=mask))
        await self.writer.drain()

    async def receive(self, timeout=5.0):
        """Next JSON message; ('close', code) when the server closes."""
        while True:
            opcode, payload = await asyncio.wait_for(self.messages.next(), timeout)
            if opcode == TEXT:
                return json.loads(payload)
            if opcode == CLOSE:
                return ('close', int.from_bytes(payload[:2], 'big') if payload else None)
            if opcode == PING:
                continue
            return (opcode, payload)

    async def wait_for(self, predicate, timeout=10.0):
        """Receives until predicate(message) is true; returns that message."""
        loop = asyncio.get_running_loop()
        end = loop.time() + timeout
        while True:
            message = await self.receive(max(0.01, end - loop.time()))
            if predicate(message):
                return message

    async def close(self):
        try:
            await self.send_frame(b'\x03\xe8', CLOSE)
        except (ConnectionError, OSError):
            pass
        self.writer.close()
