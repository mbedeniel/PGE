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

// WebSocket link to the HMI bridge (pge_hmi), in the rosbridge v2 message format: one
// subscription to the orchestrator's state, and service calls. Reconnects by itself.

export class BridgeConnection {
  constructor({ url, stateTopic, stateType, onState, onStatus, onNotice, reconnectMs = 2500 }) {
    this.url = url;
    this.stateTopic = stateTopic;
    this.stateType = stateType;
    this.onState = onState || (() => {});
    this.onStatus = onStatus || (() => {});
    this.onNotice = onNotice || (() => {});
    this.reconnectMs = reconnectMs;
    this.ws = null;
    this.stopped = true;
    this.seq = 0;
    this.pending = new Map();
    this.retry = null;
    this.lastMessageMs = 0;
  }

  connect() {
    this.stopped = false;
    this._open();
  }

  disconnect() {
    this.stopped = true;
    if (this.retry !== null) clearTimeout(this.retry);
    this.retry = null;
    this._failPending('Connection closed.');
    if (this.ws) {
      this.ws.onclose = null;
      this.ws.close();
      this.ws = null;
    }
    this.onStatus('offline', 'Disconnected.');
  }

  get connected() {
    return this.ws !== null && this.ws.readyState === WebSocket.OPEN;
  }

  callService(service, args = {}, timeoutMs = 12000) {
    if (!this.connected) {
      return Promise.resolve({ ok: false, error: `No connection to the HMI bridge (${this.url}).` });
    }
    this.seq += 1;
    const id = `hmi-${this.seq}`;
    return new Promise((resolve) => {
      const timer = setTimeout(() => {
        this.pending.delete(id);
        resolve({ ok: false, error: `No answer from ${service} within ${timeoutMs / 1000} s.` });
      }, timeoutMs);
      this.pending.set(id, { resolve, timer });
      this.ws.send(JSON.stringify({ op: 'call_service', id, service, args }));
    });
  }

  _open() {
    if (this.stopped) return;
    this.onStatus('connecting', `Connecting to ${this.url}`);
    let ws;
    try {
      ws = new WebSocket(this.url);
    } catch (error) {
      this.onStatus('offline', `Invalid address: ${this.url}`);
      return;
    }
    this.ws = ws;
    ws.onopen = () => {
      this.onStatus('connected', `Connected to ${this.url}`);
      ws.send(JSON.stringify({ op: 'subscribe', topic: this.stateTopic, type: this.stateType }));
    };
    ws.onmessage = (event) => this._onMessage(event.data);
    ws.onclose = () => {
      this.ws = null;
      this._failPending('Connection lost.');
      if (this.stopped) return;
      this.onStatus('offline', `HMI bridge not reachable at ${this.url}; retrying every ${this.reconnectMs / 1000} s.`);
      this.retry = setTimeout(() => {
        this.retry = null;
        this._open();
      }, this.reconnectMs);
    };
  }

  _onMessage(text) {
    let message;
    try {
      message = JSON.parse(text);
    } catch {
      return;
    }
    this.lastMessageMs = Date.now();
    if (message.op === 'publish' && message.topic === this.stateTopic && message.msg) {
      this.onState(message.msg);
    } else if (message.op === 'service_response') {
      const entry = this.pending.get(message.id);
      if (!entry) return;
      clearTimeout(entry.timer);
      this.pending.delete(message.id);
      if (message.result) entry.resolve({ ok: true, values: message.values || {} });
      else entry.resolve({ ok: false, error: String(message.values || 'refused by the bridge') });
    } else if (message.op === 'status') {
      this.onNotice(message.level || 'info', String(message.msg || ''));
    }
  }

  _failPending(reason) {
    for (const entry of this.pending.values()) {
      clearTimeout(entry.timer);
      entry.resolve({ ok: false, error: reason });
    }
    this.pending.clear();
  }
}
