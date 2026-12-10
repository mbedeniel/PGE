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

"""HTTP and WebSocket server of the HMI, on one port, with asyncio only.

    GET /            the page (files of web_dir, and the generated files given at construction)
    GET /ws          WebSocket to the gateway (gateway.py)

The server runs its event loop in a thread of its own (start_thread), next to the ROS executor;
ROS callbacks hand their messages over with call_soon().

A page from another site could open a WebSocket to this port in the operator's browser and send
commands: the Origin of a browser must be this server (or one of allowed_origins). Clients that
are not browsers (tests, tools) send no Origin.
"""

import asyncio
from pathlib import Path
import threading
from urllib.parse import unquote, urlsplit

from pge_hmi.websocket import (
    accept_key, BINARY, CLOSE, CLOSE_NORMAL, CLOSE_PROTOCOL_ERROR, CLOSE_UNSUPPORTED,
    close_payload, encode_frame, MessageReader, PING, PONG, ProtocolError, TEXT, valid_key)

WS_PATH = '/ws'
HEAD_LIMIT = 16 * 1024
HEAD_TIMEOUT_S = 10.0

CONTENT_TYPES = {
    '.html': 'text/html; charset=utf-8',
    '.css': 'text/css; charset=utf-8',
    '.js': 'text/javascript; charset=utf-8',
    '.mjs': 'text/javascript; charset=utf-8',
    '.json': 'application/json',
    '.svg': 'image/svg+xml',
    '.png': 'image/png',
    '.ico': 'image/x-icon',
}

# The page loads its own files only; its WebSocket may go to another bridge (Connection tab).
CONTENT_SECURITY_POLICY = ("default-src 'self'; script-src 'self'; style-src 'self'; "
                           "img-src 'self' data:; connect-src 'self' ws: wss:; "
                           "frame-ancestors 'none'")

REASONS = {101: 'Switching Protocols', 200: 'OK', 400: 'Bad Request', 403: 'Forbidden',
           404: 'Not Found', 405: 'Method Not Allowed', 426: 'Upgrade Required'}


class Client:
    """One WebSocket connection; send() queues a text, a task writes the queue."""

    def __init__(self, writer, peer, max_queue=1000):
        self.writer = writer
        self.peer = peer
        self.subscriptions = set()
        self.max_queue = max_queue
        self.closed = False
        self._queue = asyncio.Queue()

    def send(self, text):
        self.send_frame(encode_frame(text, TEXT))

    def send_frame(self, frame):
        if self.closed:
            return
        if self._queue.qsize() >= self.max_queue:
            # A page that no longer reads (tab frozen): drop it rather than keep everything.
            self.close(CLOSE_NORMAL, 'too many messages waiting')
            return
        self._queue.put_nowait(frame)

    def close(self, code=CLOSE_NORMAL, reason=''):
        """Closing handshake: a close frame, then the end of the writing task."""
        if not self.closed:
            self.closed = True
            self._queue.put_nowait(encode_frame(close_payload(code, reason), CLOSE))
            self._queue.put_nowait(None)

    def abort(self):
        """The connection is gone: end the writing task without a close frame."""
        if not self.closed:
            self.closed = True
            self._queue.put_nowait(None)

    async def pump(self):
        while True:
            frame = await self._queue.get()
            if frame is None:
                return
            try:
                self.writer.write(frame)
                await self.writer.drain()
            except (ConnectionError, OSError):
                self.closed = True
                return


class HmiServer:
    """Serves web_dir over HTTP and the gateway over WebSocket on host:port."""

    def __init__(self, gateway, web_dir, host='localhost', port=8080, allowed_origins=(),
                 generated=None, max_message=64 * 1024, log=None):
        """generated: {path: (content type, bytes)} served before the files of web_dir."""
        self.gateway = gateway
        self.web_root = Path(web_dir).absolute()
        self.generated = dict(generated or {})
        self.host = host or None          # None or '': every interface
        self.port = port
        self.allowed_origins = {origin.rstrip('/') for origin in allowed_origins if origin}
        self.max_message = max_message
        self.loop = None
        self.thread = None
        self._server = None
        self._connections = set()
        self._log = log or (lambda level, text: None)

    # ------------------------------------------------------------------ life cycle
    async def start(self):
        self._server = await asyncio.start_server(self._serve, self.host, self.port,
                                                  limit=HEAD_LIMIT)
        self.port = self._server.sockets[0].getsockname()[1]

    async def close(self):
        if self._server is not None:
            self._server.close()
        for writer in list(self._connections):
            writer.close()
        if self._server is not None:
            try:
                await asyncio.wait_for(self._server.wait_closed(), 2.0)
            except asyncio.TimeoutError:
                pass

    def start_thread(self):
        """Starts the event loop in a thread; returns once the port is open (or raises)."""
        self.loop = asyncio.new_event_loop()
        ready = threading.Event()
        failure = []

        def run():
            asyncio.set_event_loop(self.loop)
            try:
                self.loop.run_until_complete(self.start())
            except Exception as error:  # port taken, unknown host: given to the caller
                failure.append(error)
                ready.set()
                self.loop.close()
                return
            ready.set()
            self.loop.run_forever()
            self.loop.run_until_complete(self.close())
            self.loop.close()

        self.thread = threading.Thread(target=run, name='hmi_server', daemon=True)
        self.thread.start()
        ready.wait(10.0)
        if failure:
            raise failure[0]

    def call_soon(self, function, *args):
        """Runs function(*args) in the server's loop (from a ROS callback)."""
        if self.loop is not None and self.loop.is_running():
            self.loop.call_soon_threadsafe(function, *args)

    def stop_thread(self):
        if self.loop is not None and self.loop.is_running():
            self.loop.call_soon_threadsafe(self.loop.stop)
        if self.thread is not None:
            self.thread.join(5.0)

    # ------------------------------------------------------------------ requests
    async def _serve(self, reader, writer):
        self._connections.add(writer)
        peer = writer.get_extra_info('peername')
        peer = f'{peer[0]}:{peer[1]}' if isinstance(peer, tuple) else str(peer)
        try:
            request = await self._read_head(reader)
            if request is None:
                return
            method, path, headers = request
            if path == WS_PATH:
                await self._websocket(reader, writer, method, headers, peer)
            else:
                await self._file(writer, method, path)
        except (ConnectionError, OSError, asyncio.IncompleteReadError):
            pass
        finally:
            self._connections.discard(writer)
            writer.close()

    async def _read_head(self, reader):
        try:
            head = await asyncio.wait_for(reader.readuntil(b'\r\n\r\n'), HEAD_TIMEOUT_S)
        except (asyncio.TimeoutError, asyncio.IncompleteReadError, asyncio.LimitOverrunError):
            return None
        lines = head.decode('latin-1').split('\r\n')
        parts = lines[0].split(' ')
        if len(parts) != 3:
            return None
        method, target, _version = parts
        headers = {}
        for line in lines[1:]:
            if ':' in line:
                name, value = line.split(':', 1)
                headers[name.strip().lower()] = value.strip()
        return method, unquote(urlsplit(target).path), headers

    @staticmethod
    async def _respond(writer, status, body=b'', content_type='text/plain; charset=utf-8',
                       extra=(), head_only=False):
        lines = [f'HTTP/1.1 {status} {REASONS.get(status, "")}',
                 f'Content-Type: {content_type}', f'Content-Length: {len(body)}',
                 'Cache-Control: no-cache', 'X-Content-Type-Options: nosniff',
                 'Connection: close', *extra]
        writer.write(('\r\n'.join(lines) + '\r\n\r\n').encode('latin-1'))
        if not head_only:
            writer.write(body)
        await writer.drain()

    async def _file(self, writer, method, path):
        if method not in ('GET', 'HEAD'):
            await self._respond(writer, 405, b'Method not allowed\n', extra=('Allow: GET, HEAD',))
            return
        if path in self.generated:
            content_type, body = self.generated[path]
            await self._respond(writer, 200, body, content_type, head_only=method == 'HEAD')
            return
        # Only names inside web_dir: no '..', no hidden file. The files themselves may be symbolic
        # links (colcon build --symlink-install links them to the source tree), so the path is
        # checked by its names, not by where it resolves.
        parts = [part for part in path.split('/') if part not in ('', '.')] or ['index.html']
        if any(part.startswith('.') or '\\' in part or '\0' in part for part in parts):
            parts = None
        target = self.web_root.joinpath(*parts) if parts else None
        if target is None or not target.is_file():
            await self._respond(writer, 404, b'Not found\n', head_only=method == 'HEAD')
            return
        body = target.read_bytes()
        content_type = CONTENT_TYPES.get(target.suffix, 'application/octet-stream')
        await self._respond(writer, 200, body, content_type,
                            extra=(f'Content-Security-Policy: {CONTENT_SECURITY_POLICY}',),
                            head_only=method == 'HEAD')

    def origin_allowed(self, origin, host):
        """True for a client without Origin, the page of this server, or allowed_origins."""
        if origin is None:
            return True
        origin = origin.rstrip('/')
        if origin in self.allowed_origins:
            return True
        netloc = urlsplit(origin).netloc.lower()
        return bool(netloc) and netloc == (host or '').lower()

    async def _websocket(self, reader, writer, method, headers, peer):
        key = headers.get('sec-websocket-key', '')
        if (method != 'GET' or headers.get('upgrade', '').lower() != 'websocket'
                or 'upgrade' not in headers.get('connection', '').lower()):
            await self._respond(writer, 426, b'WebSocket expected\n', extra=('Upgrade: websocket',))
            return
        if headers.get('sec-websocket-version') != '13' or not valid_key(key):
            await self._respond(writer, 400, b'Bad WebSocket request\n',
                                extra=('Sec-WebSocket-Version: 13',))
            return
        origin = headers.get('origin')
        if not self.origin_allowed(origin, headers.get('host')):
            self._log('warn', f'WebSocket refused: origin {origin} is not this HMI ({peer})')
            await self._respond(writer, 403, b'Origin not allowed\n')
            return
        writer.write(('HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\n'
                      'Connection: Upgrade\r\n'
                      f'Sec-WebSocket-Accept: {accept_key(key)}\r\n\r\n').encode('latin-1'))
        await writer.drain()
        await self._session(reader, writer, peer)

    async def _session(self, reader, writer, peer):
        client = Client(writer, peer)
        self.gateway.connect(client)
        self._log('info', f'page connected ({peer})')
        pump = asyncio.ensure_future(client.pump())
        tasks = set()
        messages = MessageReader(reader, self.max_message)
        try:
            while not client.closed:
                opcode, payload = await messages.next()
                if opcode == TEXT:
                    try:
                        text = payload.decode('utf-8')
                    except UnicodeDecodeError:
                        client.close(1007, 'text is not UTF-8')
                        break
                    # One task per message: a STOP is not held behind a slow service call.
                    task = asyncio.ensure_future(self.gateway.handle(client, text))
                    tasks.add(task)
                    task.add_done_callback(tasks.discard)
                elif opcode == BINARY:
                    client.close(CLOSE_UNSUPPORTED, 'binary messages are not used')
                elif opcode == PING:
                    client.send_frame(encode_frame(payload, PONG))
                elif opcode == CLOSE:
                    client.close(CLOSE_NORMAL)
        except ProtocolError as error:
            client.close(error.code, str(error))
        except (asyncio.IncompleteReadError, ConnectionError, OSError):
            client.abort()
        except Exception as error:  # keep the server up whatever a page sends
            self._log('error', f'page {peer}: {type(error).__name__}: {error}')
            client.close(CLOSE_PROTOCOL_ERROR, 'internal error')
        finally:
            self.gateway.disconnect(client)
            for task in list(tasks):
                task.cancel()
            client.close()
            try:
                await asyncio.wait_for(pump, 2.0)
            except asyncio.TimeoutError:
                pump.cancel()
            self._log('info', f'page disconnected ({peer})')
