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

// The demo stand-in of the orchestrator (web/js/demo.js), on a fake clock.   node --test test/web

import assert from 'node:assert/strict';
import { test } from 'node:test';

import { checkParameters, DemoOrchestrator } from '../../web/js/demo.js';
import { applyState, counters, createModel } from '../../web/js/model.js';

class FakeTimers {
  constructor() {
    this.now = 0;
    this.tasks = new Map();
    this.next = 1;
  }

  setTimeout(fn, ms) {
    const id = this.next++;
    this.tasks.set(id, { at: this.now + ms, fn, every: null });
    return id;
  }

  setInterval(fn, ms) {
    const id = this.next++;
    this.tasks.set(id, { at: this.now + ms, fn, every: ms });
    return id;
  }

  clearTimeout(id) {
    this.tasks.delete(id);
  }

  clearInterval(id) {
    this.tasks.delete(id);
  }

  advance(ms) {
    const end = this.now + ms;
    for (;;) {
      let first = null;
      for (const [id, task] of this.tasks) {
        if (task.at <= end && (first === null || task.at < first[1].at)) first = [id, task];
      }
      if (first === null) break;
      const [id, task] = first;
      this.now = task.at;
      if (task.every) task.at += task.every;
      else this.tasks.delete(id);
      task.fn();
    }
    this.now = end;
  }
}

function demo(speed = 1) {
  const timers = new FakeTimers();
  const states = [];
  const model = createModel();
  const orchestrator = new DemoOrchestrator({
    speed,
    timers,
    clock: () => 1.7e12 + timers.now,
    onState: (m) => {
      if (states.at(-1) !== m.state) states.push(m.state);
      applyState(model, m, timers.now);
    },
  });
  return { timers, states, model, orchestrator };
}

const START = { shuttle: 0, source: 'YR1', station: 'MR2', destination: 'YR3' };

test('a nominal demo cycle goes through the states of the orchestrator', () => {
  const { timers, states, model, orchestrator } = demo(1);
  const answer = orchestrator.start(START);
  assert.deepEqual(answer, {
    success: true,
    message: 'Cycle started: YR1 -> MR2 with the closest free shuttle -> YR3.',
  });
  timers.advance(300_000);
  assert.deepEqual(states, ['IDLE', 'VERIFYING', 'CALLING_SHUTTLE', 'LOADING', 'CIRCULATING',
    'UNLOADING', 'DONE', 'IDLE']);
  assert.equal(orchestrator.params.shuttle, 1); // the closest free one, as the supervision gives
  assert.equal(counters(model).done, 1);
  assert.equal(Math.round(counters(model).lastDuration), 213);
  orchestrator.dispose();
});

test('START is checked as by the orchestrator', () => {
  const { orchestrator } = demo();
  assert.equal(checkParameters({ ...START, station: 'MR3' }), 'station MR3: unknown (known: MR1, MR2).');
  assert.equal(checkParameters({ ...START, shuttle: 5 }), 'shuttle 5: expected 0 (closest free) or 1 to 3.');
  assert.equal(checkParameters({ ...START, source: 'table' }), "source 'table': expected a table spot YR<n>.");
  assert.equal(orchestrator.start({ ...START, destination: 'YR9' }).success, false);
  assert.equal(orchestrator.state, 'IDLE');
  orchestrator.dispose();
});

test('Stop during LOADING, then Reset', () => {
  const { timers, states, model, orchestrator } = demo(8);
  orchestrator.start(START);
  timers.advance(3_000);
  assert.equal(orchestrator.state, 'LOADING');
  assert.deepEqual(orchestrator.stop(), { success: true, message: 'Stop requested in LOADING.' });
  assert.deepEqual([orchestrator.errorCode, orchestrator.errorState], ['ABORTED', 'LOADING']);
  assert.equal(orchestrator.start(START).success, false);
  assert.deepEqual(orchestrator.stop(), { success: false, message: 'Already in ERROR: the cell is stopped.' });
  assert.equal(orchestrator.reset().success, true);
  timers.advance(1_000);
  assert.equal(states.at(-1), 'IDLE');
  assert.equal(orchestrator.reset().message, 'RESET refused: not in ERROR (state IDLE).');
  assert.equal(counters(model).stopped, 1);
  orchestrator.dispose();
});

test('an injected failure stops the cycle in its state', () => {
  const { timers, orchestrator, model } = demo(8);
  orchestrator.fault = 'TRANSPORT_FAILED';
  orchestrator.start(START);
  timers.advance(60_000);
  assert.deepEqual([orchestrator.state, orchestrator.errorCode, orchestrator.errorState],
    ['ERROR', 'TRANSPORT_FAILED', 'CIRCULATING']);
  assert.equal(counters(model).failed, 1);
  orchestrator.dispose();
});

test('the state is published every second, as by the orchestrator', () => {
  const timers = new FakeTimers();
  let count = 0;
  const orchestrator = new DemoOrchestrator({ timers, clock: () => timers.now, onState: () => { count += 1; } });
  timers.advance(5_000);
  assert.equal(count, 6); // the first one, then one per second
  orchestrator.dispose();
});
