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

"""The HMI server and gateway without ROS: a fake orchestrator behind the gateway.

The server runs in its thread as in the node; each test is a page (HmiClient) in the main thread.
"""

import asyncio

import pytest

from pge_hmi.client import HmiClient
from pge_hmi.gateway import BackendError, Gateway
from pge_hmi.server import HmiServer
from pge_hmi.websocket import BINARY, CLOSE_PROTOCOL_ERROR, CLOSE_UNSUPPORTED, PING, PONG, TEXT

STATE = '/orchestrator/state'
START = '/orchestrator/start'
STOP = '/orchestrator/stop'
SERVICES = {START: 'pge_orchestrator_interfaces/srv/StartCycle', STOP: 'std_srvs/srv/Trigger'}


class FakeOrchestrator:
    """Backend of the gateway: answers START (slowly if asked) and Stop."""

    def __init__(self):
        self.calls = []
        self.start_delay_s = 0.0
        self.available = True
        self.broken = False

    async def call_service(self, name, type_name, args):
        self.calls.append((name, type_name, args))
        if not self.available:
            raise BackendError(f'{name} is not available: is the orchestrator running?')
        if self.broken:
            raise RuntimeError('unexpected failure of the backend')
        if name == START:
            await asyncio.sleep(self.start_delay_s)
            return {'success': True, 'message': f'Cycle started: {args["source"]}.'}
        return {'success': False, 'message': 'No cycle running (state IDLE).'}


@pytest.fixture
def web(tmp_path):
    # As installed by colcon build --symlink-install: the page's files are links to the source.
    source = tmp_path / 'source'
    (source / 'js').mkdir(parents=True)
    (source / 'index.html').write_text('<!doctype html><title>HMI</title>')
    (source / 'js' / 'main.js').write_text('export {};')
    root = tmp_path / 'share' / 'web'
    (root / 'js').mkdir(parents=True)
    (root / 'index.html').symlink_to(source / 'index.html')
    (root / 'js' / 'main.js').symlink_to(source / 'js' / 'main.js')
    (root / '.hidden').write_text('not served')
    (tmp_path / 'share' / 'secret.txt').write_text('not served')
    return root


@pytest.fixture
def bridge(web):
    backend = FakeOrchestrator()
    gateway = Gateway(backend, {STATE: 'pge_orchestrator_interfaces/msg/CycleState'}, SERVICES,
                      history_depth=3)
    server = HmiServer(gateway, web, 'localhost', 0,
                       generated={'/hmi_config.json': ('application/json', b'{"a":1}')})
    server.start_thread()
    yield server, gateway, backend
    server.stop_thread()


def state(name, sec):
    return {'stamp': {'sec': sec, 'nanosec': 0}, 'state': name, 'message': ''}


async def http_get(port, path, method='GET'):
    reader, writer = await asyncio.open_connection('localhost', port)
    writer.write(f'{method} {path} HTTP/1.1\r\nHost: localhost:{port}\r\n\r\n'.encode())
    await writer.drain()
    answer = await reader.read()
    writer.close()
    head, _, body = answer.partition(b'\r\n\r\n')
    return head.decode(), body


def page(server, coroutine_function, origin=None):
    async def scenario():
        client = await HmiClient.connect('localhost', server.port, origin=origin)
        try:
            return await coroutine_function(client)
        finally:
            await client.close()
    return asyncio.run(scenario())


def test_files_of_the_page_are_served_and_nothing_else(bridge):
    server = bridge[0]

    async def scenario():
        return [await http_get(server.port, path, method) for path, method in (
            ('/', 'GET'), ('/js/main.js', 'GET'), ('/hmi_config.json', 'GET'),
            ('/../secret.txt', 'GET'), ('/%2e%2e/secret.txt', 'GET'),
            ('/js/../../secret.txt', 'GET'), ('/.hidden', 'GET'), ('/missing.js', 'GET'),
            ('/', 'POST'))]

    index, script, config, *refused, post = asyncio.run(scenario())
    assert index[0].startswith('HTTP/1.1 200') and b'<title>HMI</title>' in index[1]
    assert 'Content-Security-Policy:' in index[0]
    assert script[0].startswith('HTTP/1.1 200') and 'text/javascript' in script[0]
    assert config[1] == b'{"a":1}'
    for head, body in refused:
        assert head.startswith('HTTP/1.1 404') and b'not served' not in body
    assert post[0].startswith('HTTP/1.1 405')


def test_subscription_gives_the_last_states_then_the_new_ones(bridge):
    server, gateway, _ = bridge
    for sec, name in enumerate(('IDLE', 'VERIFYING', 'CALLING_SHUTTLE', 'LOADING')):
        server.call_soon(gateway.publish, STATE, state(name, sec))

    async def scenario(client):
        await client.send({'op': 'subscribe', 'topic': STATE,
                           'type': 'pge_orchestrator_interfaces/msg/CycleState'})
        history = [(await client.receive())['msg']['state'] for _ in range(3)]
        server.call_soon(gateway.publish, STATE, state('CIRCULATING', 9))
        live = await client.receive()
        return history, live

    history, live = page(server, scenario)
    assert history == ['VERIFYING', 'CALLING_SHUTTLE', 'LOADING']     # depth 3
    assert live == {'op': 'publish', 'topic': STATE, 'msg': state('CIRCULATING', 9)}


def test_service_call_round_trip(bridge):
    server, _, backend = bridge
    args = {'shuttle': 0, 'source': 'YR1', 'station': 'MR2', 'destination': 'YR3'}

    async def scenario(client):
        await client.send({'op': 'call_service', 'id': 'a1', 'service': START, 'args': args})
        return await client.receive()

    answer = page(server, scenario)
    assert answer == {'op': 'service_response', 'service': START, 'id': 'a1', 'result': True,
                      'values': {'success': True, 'message': 'Cycle started: YR1.'}}
    assert backend.calls == [(START, SERVICES[START], args)]


def test_only_the_orchestrator_is_reachable(bridge):
    server, _, backend = bridge

    async def scenario(client):
        answers = []
        for request in (
                {'op': 'subscribe', 'id': 1, 'topic': '/conveyor/navettes'},
                {'op': 'call_service', 'id': 2, 'service': '/conveyor/envoyer_navette',
                 'args': {}},
                {'op': 'call_service', 'id': 3,
                 'service': '/yaskawa_RIGHT/pick_place/check_ready'},
                {'op': 'publish', 'id': 4, 'topic': '/conveyor/cmd/liberer_navette',
                 'msg': {'data': 'NAV_1'}},
                {'op': 'advertise', 'id': 5, 'topic': STATE},
                {'op': 'send_action_goal', 'id': 6, 'action': '/yaskawa_RIGHT/pick_place'},
                {'op': 'call_service', 'id': 7, 'service': START, 'type': 'std_srvs/srv/Trigger'},
                {'op': 'call_service', 'id': 8, 'service': START, 'args': [1, 2]}):
            await client.send(request)
            answers.append(await client.receive())
        await client.send('not json')
        answers.append(await client.receive())
        return answers

    answers = page(server, scenario)
    assert [a['op'] for a in answers] == ['status', 'service_response', 'service_response',
                                          'status', 'status', 'status', 'service_response',
                                          'service_response', 'status']
    assert all(a.get('result') is False for a in answers if a['op'] == 'service_response')
    assert STATE in answers[0]['msg']            # the refusal names what is served
    assert 'only serves the orchestrator' in answers[3]['msg']
    assert backend.calls == []


def test_stop_is_not_held_behind_a_slow_start(bridge):
    server, _, backend = bridge
    backend.start_delay_s = 1.0

    async def scenario(client):
        await client.send({'op': 'call_service', 'id': 'start', 'service': START,
                           'args': {'source': 'YR1'}})
        await client.send({'op': 'call_service', 'id': 'stop', 'service': STOP})
        return [(await client.receive(3.0))['id'] for _ in range(2)]

    assert page(server, scenario) == ['stop', 'start']


def test_orchestrator_absent_is_reported(bridge):
    server, _, backend = bridge
    backend.available = False

    async def scenario(client):
        await client.send({'op': 'call_service', 'id': 1, 'service': STOP})
        return await client.receive()

    answer = page(server, scenario)
    assert answer['result'] is False and 'is the orchestrator running?' in answer['values']


def test_a_failing_backend_still_answers_the_page(bridge):
    server, _, backend = bridge
    backend.broken = True

    async def scenario(client):
        await client.send({'op': 'call_service', 'id': 1, 'service': STOP})
        return await client.receive()

    answer = page(server, scenario)
    assert answer['result'] is False and 'RuntimeError' in answer['values']


def test_a_failing_log_does_not_cost_the_answer(web):
    def log(level, text):
        if level != 'info':
            raise ValueError('Logger severity cannot be changed between calls.')

    gateway = Gateway(FakeOrchestrator(), {STATE: 'pge_orchestrator_interfaces/msg/CycleState'},
                      SERVICES, log=log)
    server = HmiServer(gateway, web, 'localhost', 0, log=log)
    server.start_thread()

    async def scenario(client):
        answers = []
        for request in ({'op': 'call_service', 'id': 'arm',
                         'service': '/yaskawa_RIGHT/pick_place/check_ready'},
                        {'op': 'subscribe', 'id': 'conveyor', 'topic': '/conveyor/navettes'},
                        {'op': 'publish', 'id': 'pub', 'topic': '/conveyor/cmd/liberer_navette'}):
            await client.send(request)
            answers.append(await client.receive())
        return answers

    try:
        answers = page(server, scenario)
    finally:
        server.stop_thread()
    assert [a['id'] for a in answers] == ['arm', 'conveyor', 'pub']
    assert answers[0]['result'] is False


def test_origin_of_another_site_is_refused(bridge):
    server = bridge[0]
    with pytest.raises(ConnectionError, match='403'):
        page(server, lambda client: asyncio.sleep(0), origin='http://example.com')
    # The page served by the bridge itself is accepted.
    page(server, lambda client: asyncio.sleep(0), origin=f'http://localhost:{server.port}')


def test_ping_binary_and_unmasked_frames(bridge):
    server = bridge[0]

    async def ping(client):
        await client.send_frame(b'hello', PING)
        return await client.messages.next()

    assert page(server, ping) == (PONG, b'hello')

    async def binary(client):
        await client.send_frame(b'\x00\x01', BINARY)
        return await client.receive()

    assert page(server, binary) == ('close', CLOSE_UNSUPPORTED)

    async def unmasked(client):
        await client.send_frame(b'{"op":"subscribe"}', TEXT, mask=False)
        return await client.receive()

    assert page(server, unmasked) == ('close', CLOSE_PROTOCOL_ERROR)


def test_port_already_taken_raises(bridge):
    server, gateway, _ = bridge
    other = HmiServer(gateway, server.web_root, 'localhost', server.port)
    with pytest.raises(OSError):
        other.start_thread()
