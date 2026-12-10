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

// The page: commands to the orchestrator (START, Stop, RESET) and what it reports (state topic),
// in live mode through the HMI bridge, or in demo mode from a stand-in in the browser.

import { BridgeConnection } from './connection.js';
import { DEMO_CONFIG, DEMO_FAULTS, DemoOrchestrator } from './demo.js';
import {
  ACTIVE_STATES, applyState, counters, createModel, cycleElapsed, errorText, formatDuration,
  log, scene, stepRows,
} from './model.js';
import { Synoptic } from './synoptic.js';

const DEFAULT_NAMES = {
  stateTopic: '/orchestrator/state',
  stateType: 'pge_orchestrator_interfaces/msg/CycleState',
  services: {
    start: '/orchestrator/start',
    stop: '/orchestrator/stop',
    reset: '/orchestrator/reset',
    parameters: '/orchestrator/orchestrator/get_parameters',
  },
};
const STALE_MS = 3500; // the orchestrator publishes its state every second
const PARAMETER_STRING_ARRAY = 9;
const PARAMETER_INTEGER = 2;

const $ = (id) => document.getElementById(id);

const store = {
  get(key) {
    try { return window.localStorage.getItem(`pge_hmi.${key}`); } catch { return null; }
  },
  set(key, value) {
    try { window.localStorage.setItem(`pge_hmi.${key}`, value); } catch { /* private mode */ }
  },
};

const app = {
  names: DEFAULT_NAMES,
  served: false, // page served by the bridge (hmi_config.json found)
  mode: 'live',
  url: '',
  connection: null,
  demo: null,
  linkState: 'offline',
  linkDetail: '',
  connectedAtMs: 0,
  model: createModel(),
  choices: { ...DEMO_CONFIG, fromOrchestrator: false },
  activity: {},
  synoptic: null,
  toastTimer: null,
};

// ------------------------------------------------------------------ helpers
function option(select, value, text) {
  const node = document.createElement('option');
  node.value = value;
  node.textContent = text;
  select.appendChild(node);
}

function fillSelect(select, values, labels = null) {
  const previous = select.value;
  select.replaceChildren();
  values.forEach((value, i) => option(select, value, labels ? labels[i] : value));
  if (values.map(String).includes(previous)) select.value = previous;
}

function timeOf(ms) {
  return new Date(ms).toLocaleTimeString('en-GB', { hour12: false });
}

function toast(text, kind = 'info') {
  const node = $('toast');
  node.textContent = text;
  node.className = `toast-banner ${kind}`;
  node.hidden = false;
  clearTimeout(app.toastTimer);
  app.toastTimer = setTimeout(() => { node.hidden = true; }, 5000);
}

function setTag(node, label, kind, text) {
  node.className = `scada-tag ${kind}`;
  label.textContent = text;
}

function stateKind(state) {
  if (state === 'ERROR') return 'fault';
  if (state === 'DONE') return 'ok';
  if (ACTIVE_STATES.includes(state)) return 'active';
  if (state === 'IDLE') return 'ok';
  return 'standby';
}

// Milliseconds without a state from the orchestrator while the bridge is connected.
function silentMs() {
  if (app.mode !== 'live' || app.linkState !== 'connected') return 0;
  return Date.now() - Math.max(app.model.receivedAtMs, app.connectedAtMs);
}

function stale() {
  return silentMs() > STALE_MS;
}

// ------------------------------------------------------------------ sources
function onState(msg) {
  app.activity.state = Date.now();
  if (applyState(app.model, msg)) render();
}

function startLive() {
  stopSources();
  app.mode = 'live';
  app.model = createModel();
  app.connection = new BridgeConnection({
    url: app.url,
    stateTopic: app.names.stateTopic,
    stateType: app.names.stateType,
    onState,
    onStatus: (state, detail) => {
      app.linkState = state;
      app.linkDetail = detail;
      if (state === 'connected') {
        app.connectedAtMs = Date.now();
        readChoices();
      }
      render();
    },
    onNotice: (level, text) => {
      log(app.model, 'warn', `Bridge: ${text}`);
      render();
    },
  });
  app.connection.connect();
  render();
}

function startDemo() {
  stopSources();
  app.mode = 'demo';
  app.model = createModel();
  app.choices = { ...DEMO_CONFIG, fromOrchestrator: false };
  app.demo = new DemoOrchestrator({ onState, speed: Number($('f-speed').value) });
  app.demo.fault = $('f-fault').value;
  app.linkState = 'demo';
  app.linkDetail = 'Demo mode: no connection.';
  fillChoices();
  render();
}

function stopSources() {
  if (app.connection) app.connection.disconnect();
  if (app.demo) app.demo.dispose();
  app.connection = null;
  app.demo = null;
}

async function readChoices() {
  const names = ['table_spots', 'stations', 'max_shuttle'];
  const answer = await app.connection.callService(app.names.services.parameters, { names });
  app.activity.parameters = Date.now();
  const values = answer.ok ? answer.values.values : null;
  if (values && values.length === 3 && values[0].type === PARAMETER_STRING_ARRAY
      && values[1].type === PARAMETER_STRING_ARRAY && values[2].type === PARAMETER_INTEGER) {
    app.choices = {
      table_spots: values[0].string_array_value,
      stations: values[1].string_array_value,
      max_shuttle: values[2].integer_value,
      fromOrchestrator: true,
    };
  } else {
    app.choices = { ...DEMO_CONFIG, fromOrchestrator: false };
    log(app.model, 'warn', `Choices of the form not read from the orchestrator (${answer.error || 'unexpected answer'}); `
      + 'default ones shown, the orchestrator still checks every START.');
  }
  fillChoices();
  render();
}

function fillChoices() {
  const { table_spots: spots, stations, max_shuttle: max } = app.choices;
  fillSelect($('f-source'), spots);
  fillSelect($('f-destination'), spots);
  if (!$('f-destination').dataset.touched && spots.length > 1) $('f-destination').value = spots[spots.length - 1];
  fillSelect($('f-station'), stations);
  const shuttles = [0];
  for (let n = 1; n <= max; n += 1) shuttles.push(n);
  fillSelect($('f-shuttle'), shuttles, shuttles.map((n) => (n ? `NAV_${n}` : 'Closest free')));
  $('choices-note').textContent = app.choices.fromOrchestrator ? 'choices from the orchestrator' : '';
  app.synoptic.setPlaces(spots);
}

// ------------------------------------------------------------------ commands
async function command(name, args = {}) {
  if (app.mode === 'demo') {
    return app.demo[name](args);
  }
  const answer = await app.connection.callService(app.names.services[name], args);
  app.activity[name] = Date.now();
  if (!answer.ok) return { success: false, message: answer.error };
  return { success: Boolean(answer.values.success), message: String(answer.values.message || '') };
}

// An accepted command shows in the states that follow; a refusal is written in the journal, once
// (the orchestrator may already have given it as its message).
function refused(name, answer) {
  if (answer.success) return;
  const text = answer.message.startsWith(`${name} refused`) ? answer.message : `${name} refused: ${answer.message}`;
  if (!app.model.journal.slice(0, 3).some((entry) => entry.text === text)) log(app.model, 'warn', text);
}

async function onStart() {
  const request = {
    shuttle: Number($('f-shuttle').value),
    source: $('f-source').value,
    station: $('f-station').value,
    destination: $('f-destination').value,
  };
  $('start-btn').disabled = true;
  const answer = await command('start', request);
  $('f-clear').checked = false;
  refused('START', answer);
  toast(answer.message, answer.success ? 'ok' : 'err');
  render();
}

async function onStop() {
  const answer = await command('stop');
  refused('Stop', answer);
  toast(answer.message, answer.success ? 'ok' : 'err');
  render();
}

async function onReset() {
  const answer = await command('reset');
  refused('RESET', answer);
  toast(answer.message, answer.success ? 'ok' : 'err');
  render();
}

// ------------------------------------------------------------------ rendering
function renderTop() {
  const tag = $('source-tag');
  const label = $('source-label');
  if (app.mode === 'demo') setTag(tag, label, 'warning', 'Demo');
  else if (app.linkState === 'connected' && stale()) setTag(tag, label, 'warning', 'No state');
  else if (app.linkState === 'connected') setTag(tag, label, 'ok', 'Live');
  else if (app.linkState === 'connecting') setTag(tag, label, 'standby', 'Connecting');
  else setTag(tag, label, 'fault', 'Offline');
  $('conn-tag').className = tag.className;
  $('conn-label').textContent = label.textContent;
  $('conn-detail').textContent = app.linkDetail;
  $('demo-bar').hidden = app.mode !== 'demo';
  $('mode-live').checked = app.mode === 'live';
  $('mode-demo').checked = app.mode === 'demo';
}

function renderBanner() {
  const banner = $('banner');
  const last = app.model.last;
  let content = null;
  if (last && last.state === 'ERROR') {
    content = {
      kind: 'fault',
      code: last.error_code || 'ERROR',
      title: `${errorText(last.error_code)} (in ${last.error_state || '?'}). `
        + 'The orchestrator stopped the arm and the conveyor.',
      text: `${last.message} Make the cell safe, then press Reset.`,
    };
  } else if (app.mode === 'live' && app.linkState === 'offline') {
    content = {
      kind: 'warning',
      code: 'NO LINK',
      title: 'No connection to the HMI bridge: the states shown may be old.',
      text: 'Start it with: ros2 launch pge_hmi hmi.launch.py (Connection tab for the address).',
    };
  } else if (stale()) {
    content = {
      kind: 'warning',
      code: 'NO STATE',
      title: `The HMI bridge is connected, but no state from the orchestrator for ${Math.round(silentMs() / 1000)} s.`,
      text: 'Is the orchestrator running (pge_orchestrator, pge_gazebo or pge_bringup)?',
    };
  }
  banner.hidden = content === null;
  if (!content) return;
  banner.className = `safety-banner ${content.kind}`;
  $('banner-code').textContent = content.code;
  $('banner-title').textContent = content.title;
  $('banner-text').textContent = content.text;
}

function renderStatus() {
  const last = app.model.last;
  setTag($('state-tag'), $('state-label'), last ? stateKind(last.state) : 'standby', last ? last.state : 'No state');
  $('state-function').textContent = last ? last.function : '';
  $('state-message').textContent = last ? last.message : 'Waiting for the orchestrator.';
}

function renderButtons() {
  const last = app.model.last;
  const state = last ? last.state : null;
  const linked = app.mode === 'demo' || (app.linkState === 'connected' && !stale());
  const idle = state === 'IDLE';
  $('start-btn').disabled = !(linked && idle && $('f-clear').checked);
  $('stop-btn').disabled = !(linked && ACTIVE_STATES.includes(state));
  $('reset-btn').disabled = !(linked && state === 'ERROR');
  let note = '';
  if (!linked) note = 'Commands need the orchestrator.';
  else if (state && !idle && state !== 'ERROR') note = 'A cycle is running.';
  else if (state === 'ERROR') note = 'Reset first.';
  else if (idle && !$('f-clear').checked) note = 'Tick the box above to enable Start.';
  $('command-note').textContent = note;
}

function renderCounters() {
  const c = counters(app.model);
  $('k-done').textContent = String(c.done);
  $('k-failed').textContent = String(c.failed);
  $('k-stopped').textContent = String(c.stopped);
  $('k-mean').textContent = c.mean === null ? '—' : formatDuration(c.mean);
  $('k-mean-name').textContent = c.meanOf > 1 ? `Mean (${c.meanOf})` : 'Duration';
}

function renderSteps() {
  const cycle = app.model.cycle;
  $('seq-title').textContent = cycle ? `Sequence · cycle ${cycle.id}` : 'Sequence';
  const elapsed = cycleElapsed(app.model);
  $('seq-elapsed').textContent = elapsed === null ? '' : formatDuration(elapsed);
  const list = $('steps');
  list.replaceChildren();
  for (const row of stepRows(app.model)) {
    const item = document.createElement('li');
    item.className = `step-row ${row.status}`;
    const idx = document.createElement('span');
    idx.className = 'step-idx mono';
    idx.textContent = { done: '✓', active: '▶', fault: '!' }[row.status] || String(row.index);
    const label = document.createElement('span');
    label.textContent = row.label;
    const time = document.createElement('span');
    time.className = 'step-time';
    time.textContent = row.duration === null ? '' : formatDuration(row.duration);
    item.append(idx, label, time);
    list.appendChild(item);
  }
}

function renderJournal() {
  const list = $('journal');
  list.replaceChildren();
  for (const entry of app.model.journal) {
    const item = document.createElement('li');
    item.className = `log-row ${entry.level}`;
    const time = document.createElement('span');
    time.className = 'log-time';
    time.textContent = timeOf(entry.atMs);
    const text = document.createElement('span');
    text.className = 'log-msg';
    text.textContent = entry.text;
    item.append(time, text);
    list.appendChild(item);
  }
  $('journal-title').textContent = `Journal (${app.model.journal.length})`;
}

function renderInterfaces() {
  const s = app.names.services;
  const rows = [
    [app.names.stateTopic, 'topic CycleState', 'states of the cycle', app.activity.state],
    [s.start, 'service StartCycle', 'START', app.activity.start],
    [s.stop, 'service Trigger', 'Stop cycle', app.activity.stop],
    [s.reset, 'service Trigger', 'Reset', app.activity.reset],
    [s.parameters, 'service GetParameters', 'choices of the form', app.activity.parameters],
  ];
  const body = $('interfaces');
  body.replaceChildren();
  for (const [name, kind, use, at] of rows) {
    const tr = document.createElement('tr');
    for (const [text, mono] of [[name, true], [kind, false], [use, false], [at ? timeOf(at) : '—', true]]) {
      const td = document.createElement('td');
      td.textContent = text;
      if (mono) td.className = 'mono';
      tr.appendChild(td);
    }
    body.appendChild(tr);
  }
}

function render() {
  renderTop();
  renderBanner();
  renderStatus();
  renderButtons();
  renderCounters();
  renderSteps();
  renderJournal();
  renderInterfaces();
  app.synoptic.update(scene(app.model));
}

// ------------------------------------------------------------------ page set-up
function selectTab(id) {
  for (const tab of document.querySelectorAll('[role="tab"]')) {
    const selected = tab.id === id;
    tab.setAttribute('aria-selected', String(selected));
    tab.tabIndex = selected ? 0 : -1;
    $(tab.getAttribute('aria-controls')).hidden = !selected;
  }
}

function setTheme(theme) {
  document.documentElement.dataset.theme = theme;
  $('theme-btn').textContent = theme === 'dark' ? 'Light' : 'Dark';
  store.set('theme', theme);
}

async function loadNames() {
  if (window.location.protocol === 'file:') return false;
  try {
    const response = await fetch('hmi_config.json', { cache: 'no-store' });
    if (!response.ok) return false;
    const config = await response.json();
    app.names = { ...DEFAULT_NAMES, ...config, services: { ...DEFAULT_NAMES.services, ...config.services } };
    return true;
  } catch {
    return false;
  }
}

function defaultUrl() {
  if (window.location.protocol === 'file:') return 'ws://localhost:8080/ws';
  const scheme = window.location.protocol === 'https:' ? 'wss' : 'ws';
  return `${scheme}://${window.location.host}/ws`;
}

async function init() {
  setTheme(store.get('theme') === 'light' ? 'light' : 'dark');
  app.synoptic = new Synoptic($('synoptic'));
  fillSelect($('f-fault'), Object.keys(DEMO_FAULTS), Object.values(DEMO_FAULTS));

  for (const tab of document.querySelectorAll('[role="tab"]')) {
    tab.addEventListener('click', () => selectTab(tab.id));
    tab.addEventListener('keydown', (event) => {
      if (event.key !== 'ArrowRight' && event.key !== 'ArrowLeft') return;
      const tabs = [...document.querySelectorAll('[role="tab"]')];
      const next = tabs[(tabs.indexOf(tab) + (event.key === 'ArrowRight' ? 1 : tabs.length - 1)) % tabs.length];
      selectTab(next.id);
      next.focus();
    });
  }
  $('theme-btn').addEventListener('click', () => {
    setTheme(document.documentElement.dataset.theme === 'dark' ? 'light' : 'dark');
  });
  $('start-btn').addEventListener('click', onStart);
  $('stop-btn').addEventListener('click', onStop);
  $('reset-btn').addEventListener('click', onReset);
  $('f-clear').addEventListener('change', renderButtons);
  $('f-destination').addEventListener('change', (event) => { event.target.dataset.touched = '1'; });
  $('start-form').addEventListener('submit', (event) => event.preventDefault());
  $('mode-live').addEventListener('change', () => { store.set('mode', 'live'); startLive(); });
  $('mode-demo').addEventListener('change', () => { store.set('mode', 'demo'); startDemo(); });
  $('live-btn').addEventListener('click', () => { store.set('mode', 'live'); startLive(); });
  $('f-fault').addEventListener('change', () => { if (app.demo) app.demo.fault = $('f-fault').value; });
  $('f-speed').addEventListener('change', () => { if (app.demo) app.demo.speed = Number($('f-speed').value); });
  $('url-form').addEventListener('submit', (event) => {
    event.preventDefault();
    app.url = $('f-url').value.trim() || defaultUrl();
    store.set('url', app.url);
    if (app.mode === 'live') startLive();
  });

  app.served = await loadNames();
  app.url = store.get('url') || defaultUrl();
  $('f-url').value = app.url;
  fillChoices();
  const mode = store.get('mode') || (app.served ? 'live' : 'demo');
  if (mode === 'demo') startDemo();
  else startLive();

  setInterval(() => {
    $('clock').textContent = timeOf(Date.now());
    renderTop();
    renderBanner();
    renderButtons();
    renderSteps();
  }, 500);
}

init();
