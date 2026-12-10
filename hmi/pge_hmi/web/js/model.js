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

// What the page knows of the cell, built from the orchestrator's state messages only
// (pge_orchestrator_interfaces/msg/CycleState). No DOM here: the tests run it with Node.
//
// The HMI does not read the arm or the conveyor. Where the cube and the shuttle are is inferred
// from the state of the cycle: in LOADING the cube goes from the source to the station, in
// CIRCULATING the shuttle makes its loop, and so on. After an error in a state that moves them,
// their place is unknown.

export const ACTIVE_STATES = ['VERIFYING', 'CALLING_SHUTTLE', 'LOADING', 'CIRCULATING', 'UNLOADING'];

export const STEPS = [
  { state: 'VERIFYING', label: 'Check the cell' },
  { state: 'CALLING_SHUTTLE', label: 'Call the shuttle' },
  { state: 'LOADING', label: 'Load the shuttle' },
  { state: 'CIRCULATING', label: 'Shuttle loop' },
  { state: 'UNLOADING', label: 'Unload the shuttle' },
  { state: 'DONE', label: 'Cycle done' },
];

export const ERROR_TEXT = {
  NOT_READY: 'The cell is not ready',
  SHUTTLE_CALL_FAILED: 'The shuttle call failed',
  LOADING_FAILED: 'Loading failed',
  TRANSPORT_FAILED: 'The shuttle loop failed',
  UNLOADING_FAILED: 'Unloading failed',
  ABORTED: 'Stopped from the HMI',
};

const JOURNAL_SIZE = 200;
const MEAN_OF = 10;

export function stampSeconds(stamp) {
  if (!stamp) return 0;
  return Number(stamp.sec || 0) + Number(stamp.nanosec || 0) * 1e-9;
}

export function errorText(code) {
  if (!code) return '';
  if (code.startsWith('TIMEOUT_')) return `${code.slice(8)} took too long`;
  return ERROR_TEXT[code] || code;
}

export function createModel() {
  return {
    last: null, // last state message
    lastStamp: -Infinity, // its stamp (s): older messages (history replayed) are ignored
    receivedAtMs: 0, // when it arrived (browser clock), to extrapolate the running step
    cycle: null, // the current or last cycle: { id, params, start, steps, partial, end, result }
    cycleCount: 0,
    counters: { done: 0, failed: 0, stopped: 0, durations: [], lastDuration: null },
    journal: [], // { atMs, level: info | ok | warn | error, text }, newest first
    cube: { at: null, from: null, to: null, mode: 'none' },
    // shuttle.mode: none (not seen yet), to_station, at, loop, unknown (after an error)
    shuttle: { mode: 'none', station: null, number: 0, sinceMs: 0 },
  };
}

export function log(model, level, text, atMs = Date.now()) {
  model.journal.unshift({ atMs, level, text });
  if (model.journal.length > JOURNAL_SIZE) model.journal.length = JOURNAL_SIZE;
}

function params(msg) {
  return {
    shuttle: msg.shuttle,
    source: msg.source,
    station: msg.station,
    destination: msg.destination,
  };
}

function describe(p) {
  const shuttle = p.shuttle ? `NAV_${p.shuttle}` : 'the closest free shuttle';
  return `${p.source} → ${p.station} → ${p.destination} with ${shuttle}`;
}

function newCycle(model, msg, t, partial) {
  model.cycleCount += 1;
  model.cycle = {
    id: model.cycleCount,
    params: params(msg),
    start: partial ? null : t,
    steps: {},
    partial,
    end: null,
    result: null,
  };
  return model.cycle;
}

function closeRunning(cycle, t, status) {
  for (const step of Object.values(cycle.steps)) {
    if (step.status === 'active') {
      step.status = status;
      step.end = t;
    }
  }
}

function enterStep(cycle, state, t) {
  closeRunning(cycle, t, 'done');
  // A page opened during a cycle has not seen the first steps: they were done.
  for (const step of STEPS) {
    if (step.state === state) break;
    if (!cycle.steps[step.state]) {
      cycle.steps[step.state] = { start: null, end: null, status: 'done' };
      cycle.partial = true;
    }
  }
  cycle.steps[state] = { start: t, end: null, status: 'active' };
}

function placeObjects(model, msg, nowMs) {
  const { state, station, source, destination } = msg;
  const shuttle = model.shuttle;
  const previous = shuttle.mode;
  if (msg.shuttle) shuttle.number = msg.shuttle;
  switch (state) {
    case 'VERIFYING':
      model.cube = { at: source, from: null, to: null, mode: 'at' };
      break;
    case 'CALLING_SHUTTLE':
      model.cube = { at: source, from: null, to: null, mode: 'at' };
      shuttle.mode = 'to_station';
      shuttle.station = station;
      break;
    case 'LOADING':
      model.cube = { at: null, from: source, to: station, mode: 'transfer' };
      shuttle.mode = 'at';
      shuttle.station = station;
      break;
    case 'CIRCULATING':
      model.cube = { at: null, from: null, to: null, mode: 'shuttle' };
      shuttle.mode = 'loop';
      shuttle.station = station;
      break;
    case 'UNLOADING':
      model.cube = { at: null, from: station, to: destination, mode: 'transfer' };
      shuttle.mode = 'at';
      shuttle.station = station;
      break;
    case 'DONE':
      model.cube = { at: destination, from: null, to: null, mode: 'at' };
      shuttle.mode = 'at';
      shuttle.station = station;
      break;
    case 'ERROR': {
      const where = msg.error_state;
      if (where === 'LOADING' || where === 'UNLOADING') {
        model.cube = { at: null, from: null, to: null, mode: 'unknown' };
      } else if (where === 'CIRCULATING') {
        model.cube = { at: null, from: null, to: null, mode: 'unknown' };
        shuttle.mode = 'unknown';
      } else if (where === 'CALLING_SHUTTLE') {
        shuttle.mode = 'unknown';
      }
      break;
    }
    default:
      break;
  }
  if (shuttle.mode !== previous) shuttle.sinceMs = nowMs;
}

// Applies one state message. Returns true when something changed for the page.
export function applyState(model, msg, nowMs = Date.now()) {
  const t = stampSeconds(msg.stamp);
  if (t < model.lastStamp) return false; // replayed history, older than what is shown
  const prev = model.last;
  if (prev && t === model.lastStamp && prev.state === msg.state && prev.message === msg.message) {
    return false;
  }
  model.last = msg;
  model.lastStamp = t;
  model.receivedAtMs = nowMs;

  const stateChanged = !prev || prev.state !== msg.state;
  if (stateChanged) {
    const { state } = msg;
    let cycle = model.cycle;
    if (ACTIVE_STATES.includes(state)) {
      const fresh = !cycle || cycle.result !== null;
      if (state === 'VERIFYING' && prev) {
        // The page saw the START (live, or in the history given at connection).
        cycle = newCycle(model, msg, t, false);
        // The orchestrator's own "Cycle started: ..." line gets the cycle number instead of a
        // second line.
        const text = `Cycle ${cycle.id} started: ${describe(cycle.params)}.`;
        const top = model.journal[0];
        if (top && top.text.startsWith('Cycle started:')) top.text = text;
        else log(model, 'info', text, nowMs);
      } else if (fresh) {
        cycle = newCycle(model, msg, t, true);
        log(model, 'info', `Cycle ${cycle.id} already running (page opened during the cycle).`, nowMs);
      }
      cycle.params = params(msg);
      enterStep(cycle, state, t);
      placeObjects(model, msg, nowMs);
    } else if (state === 'DONE' && cycle && cycle.result === null) {
      closeRunning(cycle, t, 'done');
      cycle.steps.DONE = { start: t, end: t, status: 'done' };
      cycle.end = t;
      cycle.result = 'done';
      model.counters.done += 1;
      if (cycle.start !== null) {
        const duration = t - cycle.start;
        model.counters.lastDuration = duration;
        model.counters.durations.push(duration);
        if (model.counters.durations.length > MEAN_OF) model.counters.durations.shift();
        log(model, 'ok', `Cycle ${cycle.id} done in ${formatDuration(duration)}.`, nowMs);
      } else {
        log(model, 'ok', `Cycle ${cycle.id} done.`, nowMs);
      }
      placeObjects(model, msg, nowMs);
    } else if (state === 'ERROR') {
      if (!cycle || cycle.result !== null) cycle = newCycle(model, msg, t, true);
      closeRunning(cycle, t, 'fault');
      const where = msg.error_state;
      if (where && cycle.steps[where]) cycle.steps[where].status = 'fault';
      else if (where) cycle.steps[where] = { start: null, end: t, status: 'fault' };
      cycle.end = t;
      cycle.result = msg.error_code === 'ABORTED' ? 'stopped' : 'failed';
      if (cycle.result === 'stopped') model.counters.stopped += 1;
      else model.counters.failed += 1;
      log(model, 'error', `ERROR ${msg.error_code} in ${where || '?'}: ${errorText(msg.error_code)}.`, nowMs);
      placeObjects(model, msg, nowMs);
    } else if (state === 'IDLE' && prev && prev.state === 'ERROR') {
      log(model, 'ok', 'Reset done: the cell is ready for a new START.', nowMs);
    }
  }
  if (msg.message && (!prev || prev.message !== msg.message)) {
    const warn = msg.state === 'ERROR' || / refused/.test(msg.message);
    log(model, warn ? 'warn' : 'info', msg.message, nowMs);
  }
  return true;
}

// Duration of each step of the current cycle, in seconds (null when not known), the running one
// extrapolated with the browser clock since the last message.
export function stepRows(model, nowMs = Date.now()) {
  const cycle = model.cycle;
  const live = model.lastStamp + Math.max(0, (nowMs - model.receivedAtMs) / 1000);
  return STEPS.map((step, index) => {
    const entry = cycle?.steps[step.state];
    let status = entry ? entry.status : 'pending';
    let duration = null;
    if (entry && entry.start !== null) {
      if (entry.status === 'active') duration = live - entry.start;
      else if (entry.end !== null) duration = entry.end - entry.start;
    }
    if (step.state === 'DONE') duration = null;
    return { ...step, index: index + 1, status, duration };
  });
}

export function cycleElapsed(model, nowMs = Date.now()) {
  const cycle = model.cycle;
  if (!cycle || cycle.start === null) return null;
  if (cycle.end !== null) return cycle.end - cycle.start;
  return model.lastStamp + Math.max(0, (nowMs - model.receivedAtMs) / 1000) - cycle.start;
}

export function counters(model) {
  const { done, failed, stopped, durations, lastDuration } = model.counters;
  const mean = durations.length ? durations.reduce((a, b) => a + b, 0) / durations.length : null;
  return { done, failed, stopped, mean, meanOf: durations.length, lastDuration };
}

export function formatDuration(seconds) {
  if (seconds === null || seconds === undefined || !Number.isFinite(seconds)) return '—';
  if (seconds < 60) return `${seconds.toFixed(1)} s`;
  const m = Math.floor(seconds / 60);
  const s = Math.round(seconds - m * 60);
  return `${m} min ${String(s).padStart(2, '0')} s`;
}

// What the synoptic draws: places highlighted, arm target, cube, shuttle.
export function scene(model) {
  const msg = model.last;
  const state = msg ? msg.state : 'UNKNOWN';
  let armFrom = null;
  let armTo = null;
  if (msg && (state === 'LOADING' || state === 'UNLOADING')) {
    armFrom = state === 'LOADING' ? msg.source : msg.station;
    armTo = state === 'LOADING' ? msg.station : msg.destination;
  }
  // A Stop from the HMI is not a fault of the arm or the conveyor: both are only stopped.
  const errorAt = state === 'ERROR' && msg.error_code !== 'ABORTED' ? msg.error_state : null;
  return {
    state,
    armFrom,
    armTo,
    cube: { ...model.cube },
    shuttle: { ...model.shuttle },
    station: msg ? msg.station : null,
    errorAt,
    stopped: state === 'ERROR',
  };
}
