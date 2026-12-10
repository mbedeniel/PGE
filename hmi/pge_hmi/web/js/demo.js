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

// Offline demo: a stand-in for the orchestrator inside the browser, so that the page can be shown
// without ROS. It follows the orchestrator's state machine (same states, functions, START checks
// and answers) with durations measured on the real cell, sped up. Nothing here reaches the cell:
// the page says "Demo" in its top bar while it is used.

export const DEMO_CONFIG = {
  table_spots: ['YR1', 'YR2', 'YR3'],
  stations: ['MR1', 'MR2'],
  max_shuttle: 3,
};

// Seconds, real cell 10/12/2026: shuttle call 8.7 s, loading 88 s, loop 27 s.
export const REAL_DURATIONS = {
  VERIFYING: 1.0,
  CALLING_SHUTTLE: 8.7,
  LOADING: 88.0,
  CIRCULATING: 27.2,
  UNLOADING: 88.0,
};

export const DEMO_FAULTS = {
  none: 'Nominal cycle',
  NOT_READY: 'Cell not ready (VERIFYING)',
  LOADING_FAILED: 'Pick and place fails (LOADING)',
  TRANSPORT_FAILED: 'Shuttle loop fails (CIRCULATING)',
  TIMEOUT_CALLING_SHUTTLE: 'Shuttle call too long (CALLING_SHUTTLE)',
};

const FAULT_STATE = {
  NOT_READY: 'VERIFYING',
  LOADING_FAILED: 'LOADING',
  TRANSPORT_FAILED: 'CIRCULATING',
  TIMEOUT_CALLING_SHUTTLE: 'CALLING_SHUTTLE',
};

const FAULT_MESSAGE = {
  NOT_READY: 'Demo: the arm is not ready (servos off).',
  LOADING_FAILED: 'Demo: pick_place failed: the gripper did not close.',
  TRANSPORT_FAILED: 'Demo: the shuttle did not leave its post.',
  TIMEOUT_CALLING_SHUTTLE: 'CALLING_SHUTTLE lasted more than 120 s.',
};

const NEXT = {
  VERIFYING: 'CALLING_SHUTTLE',
  CALLING_SHUTTLE: 'LOADING',
  LOADING: 'CIRCULATING',
  CIRCULATING: 'UNLOADING',
  UNLOADING: 'DONE',
};

const TABLE_SPOT = /^YR[0-9]+$/;
const MONTRAC_STATION = /^MR[0-9]+$/;

// Same reasons as check_parameters() of the orchestrator (machine.py).
export function checkParameters(p, config = DEMO_CONFIG) {
  const max = config.max_shuttle;
  if (!Number.isInteger(p.shuttle) || p.shuttle < 0 || p.shuttle > max) {
    return `shuttle ${p.shuttle}: expected 0 (closest free) or 1 to ${max}.`;
  }
  const fields = [
    ['source', p.source, TABLE_SPOT, config.table_spots, 'table spot YR<n>'],
    ['station', p.station, MONTRAC_STATION, config.stations, 'Montrac station MR<n>'],
    ['destination', p.destination, TABLE_SPOT, config.table_spots, 'table spot YR<n>'],
  ];
  for (const [field, value, pattern, known, what] of fields) {
    if (typeof value !== 'string' || !pattern.test(value)) return `${field} '${value}': expected a ${what}.`;
    if (!known.includes(value)) return `${field} ${value}: unknown (known: ${known.join(', ')}).`;
  }
  return null;
}

export class DemoOrchestrator {
  constructor({ onState, speed = 8, clock = () => Date.now(), timers = globalThis } = {}) {
    this.onState = onState || (() => {});
    this.speed = speed;
    this.clock = clock;
    this.timers = timers;
    this.fault = 'none';
    this.state = 'IDLE';
    this.function = 'wait_start()';
    this.params = { shuttle: 0, source: '', station: '', destination: '' };
    this.errorCode = '';
    this.errorState = '';
    this.message = 'Waiting for START.';
    this._step = null;
    this._heartbeat = this.timers.setInterval(() => this._publish(), 1000);
    this._publish();
  }

  dispose() {
    this.timers.clearInterval(this._heartbeat);
    this._cancelStep();
  }

  start(request) {
    if (this.state !== 'IDLE') {
      return { success: false, message: `START refused: a cycle is running (state ${this.state}).` };
    }
    const p = {
      shuttle: Number(request.shuttle),
      source: String(request.source || '').trim(),
      station: String(request.station || '').trim(),
      destination: String(request.destination || '').trim(),
    };
    const reason = checkParameters(p);
    if (reason) {
      this._inform(`START refused: ${reason}`);
      return { success: false, message: `START refused: ${reason}` };
    }
    this.params = p;
    const shuttle = p.shuttle ? `NAV_${p.shuttle}` : 'the closest free shuttle';
    const message = `Cycle started: ${p.source} -> ${p.station} with ${shuttle} -> ${p.destination}.`;
    this.errorCode = '';
    this.errorState = '';
    this._inform(message);
    this._schedule(0.05, () => this._enter('VERIFYING'));
    return { success: true, message };
  }

  stop() {
    if (NEXT[this.state]) {
      const state = this.state;
      this._error('ABORTED', state, 'Stop pressed on the HMI.');
      return { success: true, message: `Stop requested in ${state}.` };
    }
    if (this.state === 'ERROR') return { success: false, message: 'Already in ERROR: the cell is stopped.' };
    return { success: false, message: `No cycle running (state ${this.state}).` };
  }

  reset() {
    if (this.state !== 'ERROR') {
      return { success: false, message: `RESET refused: not in ERROR (state ${this.state}).` };
    }
    this._schedule(0.3, () => {
      this.errorCode = '';
      this.errorState = '';
      this._go('IDLE', 'wait_start()', 'Waiting for START.');
    });
    return { success: true, message: 'RESET accepted.' };
  }

  // ------------------------------------------------------------------ states
  _call(state) {
    const p = this.params;
    switch (state) {
      case 'VERIFYING':
        return ['verify()', 'Demo: arm ready, one shuttle tracked on the conveyor.'];
      case 'CALLING_SHUTTLE':
        return [`call_shuttle(${p.shuttle}, ${p.station})`, `Demo: shuttle called to ${p.station}.`];
      case 'LOADING':
        return [`pick_place(${p.source}, ${p.station})`, `Demo: arm picks at ${p.source}, places at ${p.station}.`];
      case 'CIRCULATING':
        return [`circulate_shuttle(${p.shuttle}, [${p.station}])`, `Demo: NAV_${p.shuttle} released for a full loop.`];
      case 'UNLOADING':
        return [`pick_place(${p.station}, ${p.destination})`,
          `Demo: arm picks at ${p.station}, places at ${p.destination}.`];
      default:
        return ['', ''];
    }
  }

  _enter(state) {
    const [fn, message] = this._call(state);
    this._go(state, fn, message);
    const duration = REAL_DURATIONS[state] / this.speed;
    if (FAULT_STATE[this.fault] === state) {
      const code = this.fault;
      this._schedule(duration / 2, () => this._error(code, state, FAULT_MESSAGE[code]));
      return;
    }
    this._schedule(duration, () => {
      if (state === 'CALLING_SHUTTLE' && !this.params.shuttle) this.params.shuttle = 1;
      const next = NEXT[state];
      if (next === 'DONE') {
        this._go('DONE', 'report_done()', 'Cycle done.');
        this._schedule(0.001, () => this._go('IDLE', 'wait_start()', 'Waiting for START.'));
      } else {
        this._enter(next);
      }
    });
  }

  _error(code, state, message) {
    this._cancelStep();
    this.errorCode = code;
    this.errorState = state;
    this._go('ERROR', `handle_error(${code})`, message);
  }

  _go(state, fn, message) {
    this.state = state;
    this.function = fn;
    if (message) this.message = message;
    this._publish();
  }

  _inform(message) {
    this.message = message;
    this._publish();
  }

  _schedule(seconds, action) {
    this._cancelStep();
    this._step = this.timers.setTimeout(() => {
      this._step = null;
      action();
    }, seconds * 1000);
  }

  _cancelStep() {
    if (this._step !== null) this.timers.clearTimeout(this._step);
    this._step = null;
  }

  _publish() {
    const ms = this.clock();
    this.onState({
      stamp: { sec: Math.floor(ms / 1000), nanosec: Math.round((ms % 1000) * 1e6) },
      state: this.state,
      function: this.function,
      shuttle: this.params.shuttle,
      source: this.params.source,
      station: this.params.station,
      destination: this.params.destination,
      error_code: this.errorCode,
      error_state: this.errorState,
      message: this.message,
    });
  }
}
