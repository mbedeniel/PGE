// Copyright 2026 Niel MBEDE
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// What the page makes of the orchestrator's states (web/js/model.js).   node --test test/web

import assert from 'node:assert/strict';
import { test } from 'node:test';

import {
  applyState, counters, createModel, cycleElapsed, formatDuration, scene, stepRows,
} from '../../web/js/model.js';

const PARAMS = { shuttle: 0, source: 'YR1', station: 'MR2', destination: 'YR3' };

function msg(state, sec, extra = {}) {
  return {
    stamp: { sec, nanosec: 0 },
    state,
    function: '',
    ...PARAMS,
    error_code: '',
    error_state: '',
    message: '',
    ...extra,
  };
}

// The real-cell cycle of 10/12/2026: call 8.7 s, loading 88 s, loop 27 s.
function nominal(model) {
  const states = [
    ['IDLE', 1000], ['VERIFYING', 1001], ['CALLING_SHUTTLE', 1002],
    ['LOADING', 1011, { shuttle: 1 }], ['CIRCULATING', 1099, { shuttle: 1 }],
    ['UNLOADING', 1126, { shuttle: 1 }], ['DONE', 1214, { shuttle: 1 }], ['IDLE', 1214.001, { shuttle: 1 }],
  ];
  for (const [state, sec, extra] of states) applyState(model, msg(state, sec, extra), sec * 1000);
}

test('a nominal cycle: steps, durations, counters, places', () => {
  const model = createModel();
  nominal(model);
  const rows = stepRows(model, 1214001);
  assert.deepEqual(rows.map((r) => r.status), ['done', 'done', 'done', 'done', 'done', 'done']);
  assert.deepEqual(rows.slice(0, 5).map((r) => Math.round(r.duration)), [1, 9, 88, 27, 88]);
  assert.equal(rows[5].duration, null);
  const c = counters(model);
  assert.equal(c.done, 1);
  assert.equal(c.failed, 0);
  assert.equal(Math.round(c.lastDuration), 213);
  assert.equal(Math.round(cycleElapsed(model)), 213);
  const s = scene(model);
  assert.deepEqual([s.cube.mode, s.cube.at], ['at', 'YR3']);
  assert.deepEqual([s.shuttle.mode, s.shuttle.station, s.shuttle.number], ['at', 'MR2', 1]);
  assert.match(model.journal.find((e) => e.level === 'ok').text, /Cycle 1 done in 3 min 33 s/);
});

test('the scene follows the cycle: transfers, loop, arm places', () => {
  const model = createModel();
  applyState(model, msg('IDLE', 1), 1000);
  applyState(model, msg('VERIFYING', 2), 2000);
  assert.deepEqual([scene(model).cube.mode, scene(model).cube.at], ['at', 'YR1']);
  applyState(model, msg('CALLING_SHUTTLE', 3), 3000);
  assert.equal(scene(model).shuttle.mode, 'to_station');
  applyState(model, msg('LOADING', 12), 12000);
  let s = scene(model);
  assert.deepEqual([s.armFrom, s.armTo, s.cube.mode], ['YR1', 'MR2', 'transfer']);
  applyState(model, msg('CIRCULATING', 100), 100000);
  s = scene(model);
  assert.deepEqual([s.shuttle.mode, s.cube.mode, s.armFrom], ['loop', 'shuttle', null]);
  assert.equal(s.shuttle.sinceMs, 100000);
  applyState(model, msg('UNLOADING', 127), 127000);
  s = scene(model);
  assert.deepEqual([s.armFrom, s.armTo, s.shuttle.mode], ['MR2', 'YR3', 'at']);
});

test('the running step is extrapolated between two messages', () => {
  const model = createModel();
  applyState(model, msg('IDLE', 1), 1000);
  applyState(model, msg('VERIFYING', 10), 50000);
  applyState(model, msg('CALLING_SHUTTLE', 11), 51000);
  const row = stepRows(model, 54500).find((r) => r.state === 'CALLING_SHUTTLE');
  assert.equal(row.status, 'active');
  assert.equal(row.duration, 3.5);
});

test('older messages (history given again at reconnection) are ignored', () => {
  const model = createModel();
  nominal(model);
  const journal = model.journal.length;
  assert.equal(applyState(model, msg('LOADING', 1011), 5), false);
  assert.equal(applyState(model, msg('IDLE', 1214.001, { shuttle: 1 }), 6), false);
  assert.equal(model.journal.length, journal);
  assert.equal(counters(model).done, 1);
});

test('an error in CIRCULATING: failed, shuttle and cube unknown, then reset', () => {
  const model = createModel();
  applyState(model, msg('IDLE', 1), 1000);
  applyState(model, msg('VERIFYING', 2), 2000);
  applyState(model, msg('CALLING_SHUTTLE', 3), 3000);
  applyState(model, msg('LOADING', 12), 12000);
  applyState(model, msg('CIRCULATING', 100), 100000);
  applyState(model, msg('ERROR', 120, {
    error_code: 'TRANSPORT_FAILED', error_state: 'CIRCULATING',
    message: 'circulate_shuttle: NAV_1 did not leave its post.',
  }), 120000);
  const rows = stepRows(model, 120000);
  assert.equal(rows.find((r) => r.state === 'CIRCULATING').status, 'fault');
  assert.equal(rows.find((r) => r.state === 'UNLOADING').status, 'pending');
  const s = scene(model);
  assert.deepEqual([s.shuttle.mode, s.cube.mode, s.errorAt], ['unknown', 'unknown', 'CIRCULATING']);
  assert.deepEqual([counters(model).failed, counters(model).stopped], [1, 0]);
  assert.match(model.journal[1].text, /ERROR TRANSPORT_FAILED in CIRCULATING: The shuttle loop failed/);
  assert.equal(model.journal[0].level, 'warn'); // the operator message of the orchestrator
  applyState(model, msg('IDLE', 130, { message: 'Waiting for START.' }), 130000);
  assert.ok(model.journal.some((e) => e.text.startsWith('Reset done')));
});

test('Stop on the HMI is counted as stopped, a timeout as failed', () => {
  const model = createModel();
  applyState(model, msg('IDLE', 1), 1000);
  applyState(model, msg('VERIFYING', 2), 2000);
  applyState(model, msg('ERROR', 3, { error_code: 'ABORTED', error_state: 'VERIFYING' }), 3000);
  applyState(model, msg('IDLE', 4), 4000);
  applyState(model, msg('VERIFYING', 5), 5000);
  applyState(model, msg('CALLING_SHUTTLE', 6), 6000);
  const timeout = { error_code: 'TIMEOUT_CALLING_SHUTTLE', error_state: 'CALLING_SHUTTLE' };
  applyState(model, msg('ERROR', 130, timeout), 130000);
  assert.deepEqual([counters(model).stopped, counters(model).failed], [1, 1]);
  assert.match(model.journal.find((e) => e.level === 'error').text, /CALLING_SHUTTLE took too long/);
  assert.equal(model.cycle.id, 2);
});

test('a page opened during a cycle: earlier steps done, no duration counted', () => {
  const model = createModel();
  applyState(model, msg('LOADING', 500, { shuttle: 2 }), 1000);
  let rows = stepRows(model, 1000);
  assert.deepEqual(rows.map((r) => r.status), ['done', 'done', 'active', 'pending', 'pending', 'pending']);
  assert.equal(rows[0].duration, null);
  assert.equal(model.cycle.partial, true);
  applyState(model, msg('CIRCULATING', 580, { shuttle: 2 }), 81000);
  applyState(model, msg('UNLOADING', 600, { shuttle: 2 }), 101000);
  applyState(model, msg('DONE', 690, { shuttle: 2 }), 191000);
  rows = stepRows(model, 191000);
  assert.equal(Math.round(rows[2].duration), 80);
  const c = counters(model);
  assert.deepEqual([c.done, c.mean, c.lastDuration], [1, null, null]);
  assert.equal(cycleElapsed(model), null);
});

test('durations are written for an operator', () => {
  assert.equal(formatDuration(8.66), '8.7 s');
  assert.equal(formatDuration(213.4), '3 min 33 s');
  assert.equal(formatDuration(null), '—');
});
