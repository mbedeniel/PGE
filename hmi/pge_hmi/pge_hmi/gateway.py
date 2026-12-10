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

"""Messages of the HMI page, a subset of the rosbridge v2 protocol, limited to the orchestrator.

The page sends JSON objects with an "op" field, as to a rosbridge server:

    {"op": "subscribe", "topic": "/orchestrator/state"}
    {"op": "unsubscribe", "topic": "/orchestrator/state"}
    {"op": "call_service", "id": "7", "service": "/orchestrator/start", "args": {...}}

and receives

    {"op": "publish", "topic": "/orchestrator/state", "msg": {...}}
    {"op": "service_response", "id": "7", "service": "...", "values": {...}, "result": true}
    {"op": "status", "level": "error", "msg": "...", "id": "7"}

Only the topics and services given at construction are served: those of the orchestrator. Any
other name (the arm, the conveyor) and any other operation (publish, advertise, actions) is
refused, so the HMI can only talk to the orchestrator. Because the format is that of rosbridge, the
page also works with a rosbridge server.

No ROS here: the services are called through a backend (bridge_node.py, or a fake in the tests).
"""

import collections
import json


class BackendError(Exception):
    """A service that could not be called; the text is sent to the page."""


def to_json(value):
    return json.dumps(value, default=_jsonable, separators=(',', ':'))


def _jsonable(value):
    if isinstance(value, (bytes, bytearray)):
        return list(value)
    try:
        return list(value)   # array.array, tuple-like values of ROS messages
    except TypeError:
        return str(value)


class Gateway:
    """The operations of the page, the whitelist, and the last messages of each topic."""

    def __init__(self, backend, topics, services, history_depth=10, log=None):
        """topics and services: {name: type}, the only ones the page may use."""
        self.backend = backend
        self.topics = dict(topics)
        self.services = dict(services)
        self.history = {name: collections.deque(maxlen=history_depth) for name in self.topics}
        self.clients = set()
        self._logger = log or (lambda level, text: None)

    def _log(self, level, text):
        try:
            self._logger(level, text)
        except Exception:  # a log that fails must not cost the page its answer
            pass

    # ------------------------------------------------------------------ connections
    def connect(self, client):
        client.subscriptions = set()
        self.clients.add(client)

    def disconnect(self, client):
        self.clients.discard(client)

    # ------------------------------------------------------------------ from ROS
    def publish(self, topic, msg):
        """A message received on a served topic: kept, then sent to the subscribed pages.

        The last messages are given to a page when it subscribes, as a transient local
        subscription would receive them.
        """
        self.history[topic].append(msg)
        text = to_json({'op': 'publish', 'topic': topic, 'msg': msg})
        for client in list(self.clients):
            if topic in client.subscriptions:
                client.send(text)

    # ------------------------------------------------------------------ from the page
    async def handle(self, client, text):
        try:
            request = json.loads(text)
        except ValueError:
            client.send(self._status('message is not JSON'))
            return
        if not isinstance(request, dict):
            client.send(self._status('message is not a JSON object'))
            return
        op = request.get('op')
        ident = request.get('id')
        if ident is not None and not isinstance(ident, (str, int)):
            ident = str(ident)
        try:
            if op == 'subscribe':
                self._subscribe(client, request, ident)
            elif op == 'unsubscribe':
                client.subscriptions.discard(request.get('topic'))
            elif op == 'call_service':
                await self._call_service(client, request, ident)
            else:
                self._log('warn', f'refused operation {op!r} from {client.peer}')
                client.send(self._status(f'operation {op!r} is not offered: this bridge only '
                                         'serves the orchestrator (subscribe, unsubscribe, '
                                         'call_service)', ident))
        except Exception as error:  # the page always gets an answer
            self._log('error', f'{op!r} from {client.peer}: {type(error).__name__}: {error}')
            client.send(self._status(f'bridge error on {op!r}: {type(error).__name__}: {error}',
                                     ident))

    def _subscribe(self, client, request, ident):
        topic = request.get('topic')
        kind = request.get('type')
        if topic not in self.topics:
            self._log('warn', f'refused subscription to {topic!r} from {client.peer}')
            client.send(self._status(f'topic {topic!r} is not served: only '
                                     f'{", ".join(sorted(self.topics))}', ident))
            return
        if kind not in (None, '', self.topics[topic]):
            client.send(self._status(f'topic {topic} has type {self.topics[topic]}, '
                                     f'not {kind}', ident))
            return
        client.subscriptions.add(topic)
        for msg in list(self.history[topic]):
            client.send(to_json({'op': 'publish', 'topic': topic, 'msg': msg}))

    async def _call_service(self, client, request, ident):
        service = request.get('service')
        kind = request.get('type')
        args = request.get('args', {})
        answer = {'op': 'service_response', 'service': service}
        if ident is not None:
            answer['id'] = ident
        if service not in self.services:
            self._log('warn', f'refused call of {service!r} from {client.peer}')
            answer.update(result=False, values=f'service {service!r} is not served: only '
                                               f'{", ".join(sorted(self.services))}')
        elif kind not in (None, '', self.services[service]):
            answer.update(result=False, values=f'service {service} has type '
                                               f'{self.services[service]}, not {kind}')
        elif not isinstance(args, dict):
            answer.update(result=False, values='args must be a JSON object')
        else:
            try:
                values = await self.backend.call_service(service, self.services[service], args)
                answer.update(result=True, values=values)
            except BackendError as error:
                self._log('warn', str(error))
                answer.update(result=False, values=str(error))
            except Exception as error:  # the page always gets an answer
                self._log('error', f'{service}: {type(error).__name__}: {error}')
                answer.update(result=False, values=f'{service}: {type(error).__name__}: {error}')
        client.send(to_json(answer))

    @staticmethod
    def _status(text, ident=None):
        status = {'op': 'status', 'level': 'error', 'msg': text}
        if ident is not None:
            status['id'] = ident
        return to_json(status)
