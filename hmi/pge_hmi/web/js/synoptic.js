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

// Synoptic of the right cell (schematic, not to scale): the right Montrac with its central loop
// and the branch of posts P2 and P1 in front of the HC10 (P2 the closest), the right HC10, its
// table spots YR<n>. It draws model.scene(): positions inferred from the cycle state.

const NS = 'http://www.w3.org/2000/svg';

// Central loop: x 90..390, y 110..490, corner radius 70. Shuttles go bottom -> right side (up)
// -> top -> left side (down). The branch leaves the right side at switch A11 (bottom), passes
// P2 then P1, and comes back at switch A12 (top).
const BRANCH_X = 470;
const POSTS = { MR2: { post: 'P2', y: 330 }, MR1: { post: 'P1', y: 250 } };
const LOOP = 'M 390 180 A 70 70 0 0 0 320 110 L 160 110 A 70 70 0 0 0 90 180 L 90 420 '
  + 'A 70 70 0 0 0 160 490 L 320 490 A 70 70 0 0 0 390 420 Z';
const BRANCH = `M 390 420 C 430 420 ${BRANCH_X} 400 ${BRANCH_X} 360 L ${BRANCH_X} 240 `
  + `C ${BRANCH_X} 200 430 180 390 180`;
const SHUTTLE_SPEED_PX_S = 45; // about one loop in 29 s, as on the real conveyor (27 s)

const ARM_BASE = { x: 650, y: 300 };
const ARM_LINKS = [125, 125];
const ARM_HOME = { x: 700, y: 175 };
const SPOT_X = 830;
const SPOT_YS = [190, 300, 410];

function el(tag, attrs = {}, parent = null, text = null) {
  const node = document.createElementNS(NS, tag);
  for (const [key, value] of Object.entries(attrs)) node.setAttribute(key, String(value));
  if (text !== null) node.textContent = text;
  if (parent) parent.appendChild(node);
  return node;
}

function loopFrom(y) {
  // From a post, a full loop back to it.
  return `M ${BRANCH_X} ${y} L ${BRANCH_X} 240 C ${BRANCH_X} 200 430 180 390 180 `
    + 'A 70 70 0 0 0 320 110 L 160 110 A 70 70 0 0 0 90 180 L 90 420 A 70 70 0 0 0 160 490 '
    + `L 320 490 A 70 70 0 0 0 390 420 C 430 420 ${BRANCH_X} 400 ${BRANCH_X} 360 L ${BRANCH_X} ${y}`;
}

function callTo(y) {
  // From somewhere on the central loop to a post.
  return `M 160 490 L 320 490 A 70 70 0 0 0 390 420 C 430 420 ${BRANCH_X} 400 ${BRANCH_X} 360 `
    + `L ${BRANCH_X} ${y}`;
}

// Elbow of a two-link arm whose tip is at target (tip pulled back if out of reach).
function armPose(target) {
  const [a, b] = ARM_LINKS;
  const dx = target.x - ARM_BASE.x;
  const dy = target.y - ARM_BASE.y;
  const d = Math.min(Math.hypot(dx, dy), a + b - 1);
  const heading = Math.atan2(dy, dx);
  const bend = Math.acos(Math.min(1, (a * a + d * d - b * b) / (2 * a * d)));
  const elbow = {
    x: ARM_BASE.x + a * Math.cos(heading - bend),
    y: ARM_BASE.y + a * Math.sin(heading - bend),
  };
  const tip = { x: ARM_BASE.x + d * Math.cos(heading), y: ARM_BASE.y + d * Math.sin(heading) };
  return { elbow, tip };
}

export class Synoptic {
  constructor(container) {
    this.svg = el('svg', {
      viewBox: '0 0 1000 600',
      class: 'synoptic-svg',
      role: 'img',
      'aria-label': 'Synoptic of the right cell: Montrac right, HC10 right and its table',
    }, container);
    this.places = {};
    this.scene = null;
    this._build();
    this._frame = this._frame.bind(this);
    requestAnimationFrame(this._frame);
  }

  _build() {
    const svg = this.svg;
    el('rect', { x: 20, y: 20, width: 960, height: 560, class: 'syn-floor' }, svg);
    el('text', { x: 40, y: 50, class: 'syn-zone' }, svg, 'RIGHT CELL · ROOM 315');

    // Montrac right
    this.conveyor = el('g', { class: 'syn-conveyor' }, svg);
    el('path', { d: LOOP, class: 'syn-rail' }, this.conveyor);
    el('path', { d: BRANCH, class: 'syn-rail syn-branch' }, this.conveyor);
    el('text', { x: 240, y: 305, class: 'syn-label', 'text-anchor': 'middle' }, this.conveyor, 'Montrac right');
    this.conveyorInfo = el('text', { x: 240, y: 325, class: 'syn-info', 'text-anchor': 'middle' }, this.conveyor, '');
    for (const [name, y] of [['A11', 438], ['A12', 172]]) {
      el('rect', { x: 384, y: y - 6, width: 12, height: 12, class: 'syn-switch' }, this.conveyor);
      el('text', { x: 372, y: y + 4, class: 'syn-small', 'text-anchor': 'end' }, this.conveyor, name);
    }
    for (const [station, { post, y }] of Object.entries(POSTS)) {
      const group = el('g', { class: 'syn-place syn-post' }, this.conveyor);
      el('rect', { x: BRANCH_X - 16, y: y - 12, width: 32, height: 24, class: 'syn-post-box' }, group);
      el('text', { x: BRANCH_X + 26, y: y + 4, class: 'syn-small' }, group, `${post} · ${station}`);
      this.places[station] = { x: BRANCH_X, y, group };
    }

    // Right HC10 and its table
    this.table = el('g', { class: 'syn-table' }, svg);
    el('rect', { x: 770, y: 130, width: 120, height: 340, class: 'syn-table-top' }, this.table);
    el('text', { x: 830, y: 500, class: 'syn-label', 'text-anchor': 'middle' }, this.table, 'Table');
    this.spotLayer = el('g', {}, this.table);

    this.robot = el('g', { class: 'syn-robot' }, svg);
    el('circle', { cx: ARM_BASE.x, cy: ARM_BASE.y, r: 30, class: 'syn-base' }, this.robot);
    this.arm = {
      upper: el('line', { class: 'syn-link' }, this.robot),
      fore: el('line', { class: 'syn-link' }, this.robot),
      elbow: el('circle', { r: 8, class: 'syn-joint' }, this.robot),
      tip: el('circle', { r: 7, class: 'syn-tip' }, this.robot),
    };
    el('text', { x: ARM_BASE.x, y: 380, class: 'syn-label', 'text-anchor': 'middle' }, this.robot, 'HC10 right');
    this.robotInfo = el('text', { x: ARM_BASE.x, y: 400, class: 'syn-info', 'text-anchor': 'middle' }, this.robot, '');

    this.route = el('path', { class: 'syn-route', d: '' }, svg);
    this.travel = el('path', { class: 'syn-travel', d: '' }, svg);

    this.shuttle = el('g', { class: 'syn-shuttle' }, svg);
    el('rect', { x: -15, y: -11, width: 30, height: 22, rx: 2 }, this.shuttle);
    this.shuttleText = el('text', { x: 0, y: -18, class: 'syn-small', 'text-anchor': 'middle' }, this.shuttle, '');

    this.cube = el('rect', { width: 16, height: 16, class: 'syn-cube' }, svg);
    this.unknown = el('text', { x: 960, y: 50, class: 'syn-warning', 'text-anchor': 'end' }, svg, '');
    el('text', { x: 960, y: 560, class: 'syn-note', 'text-anchor': 'end' }, svg,
      'Schematic. Cube and shuttle positions are inferred from the cycle state, not measured.');
    this._drawArm(ARM_HOME);
  }

  setPlaces(tableSpots) {
    this.spotLayer.replaceChildren();
    for (const name of Object.keys(this.places)) {
      if (name.startsWith('YR')) delete this.places[name];
    }
    tableSpots.forEach((name, i) => {
      const y = i < SPOT_YS.length ? SPOT_YS[i] : 160 + (i * 300) / Math.max(1, tableSpots.length - 1);
      const group = el('g', { class: 'syn-place syn-spot' }, this.spotLayer);
      el('rect', { x: SPOT_X - 22, y: y - 22, width: 44, height: 44, class: 'syn-spot-box' }, group);
      el('text', { x: SPOT_X + 32, y: y + 4, class: 'syn-small' }, group, name);
      this.places[name] = { x: SPOT_X, y, group };
    });
    if (this.scene) this.update(this.scene);
  }

  update(scene) {
    this.scene = scene;
    const { state, armFrom, armTo, errorAt } = scene;
    for (const [name, place] of Object.entries(this.places)) {
      const involved = name === armFrom || name === armTo || name === scene.station;
      place.group.classList.toggle('involved', involved);
      place.group.classList.toggle('active', name === armFrom || name === armTo);
    }
    const armFault = errorAt === 'LOADING' || errorAt === 'UNLOADING' || errorAt === 'VERIFYING';
    const conveyorFault = errorAt === 'CALLING_SHUTTLE' || errorAt === 'CIRCULATING' || errorAt === 'VERIFYING';
    this.robot.classList.toggle('fault', armFault);
    this.robot.classList.toggle('active', Boolean(armFrom));
    this.conveyor.classList.toggle('fault', conveyorFault);
    this.conveyor.classList.toggle('active', state === 'CALLING_SHUTTLE' || state === 'CIRCULATING');

    const stopped = scene.stopped ? 'stopped' : '';
    this.robotInfo.textContent = armFrom ? `pick and place ${armFrom} → ${armTo}`
      : (armFault ? 'stopped (error)' : stopped);
    this.conveyorInfo.textContent = {
      CALLING_SHUTTLE: `shuttle called to ${scene.station}`,
      CIRCULATING: 'shuttle on its loop',
    }[state] || (conveyorFault ? 'stopped (error)' : stopped);

    const from = this.places[armFrom];
    const to = this.places[armTo];
    this.route.setAttribute('d', from && to ? `M ${from.x} ${from.y} L ${to.x} ${to.y}` : '');

    const y = POSTS[scene.shuttle.station]?.y;
    let travel = '';
    if (y !== undefined && scene.shuttle.mode === 'to_station') travel = callTo(y);
    if (y !== undefined && scene.shuttle.mode === 'loop') travel = loopFrom(y);
    this.travel.setAttribute('d', travel);

    const notes = [];
    if (scene.shuttle.mode === 'unknown') notes.push('shuttle');
    if (scene.cube.mode === 'unknown') notes.push('cube');
    this.unknown.textContent = notes.length
      ? `Position of the ${notes.join(' and of the ')} unknown after the error: check the cell.` : '';
  }

  _drawArm(target) {
    const { elbow, tip } = armPose(target);
    const set = (node, attrs) => Object.entries(attrs).forEach(([k, v]) => node.setAttribute(k, v.toFixed(1)));
    set(this.arm.upper, { x1: ARM_BASE.x, y1: ARM_BASE.y, x2: elbow.x, y2: elbow.y });
    set(this.arm.fore, { x1: elbow.x, y1: elbow.y, x2: tip.x, y2: tip.y });
    set(this.arm.elbow, { cx: elbow.x, cy: elbow.y });
    set(this.arm.tip, { cx: tip.x, cy: tip.y });
    return tip;
  }

  _place(node, point, visible, dx = 0, dy = 0) {
    node.classList.toggle('hidden', !visible);
    if (!visible || !point) return;
    if (node === this.cube) {
      node.setAttribute('x', (point.x - 8 + dx).toFixed(1));
      node.setAttribute('y', (point.y - 8 + dy).toFixed(1));
    } else {
      node.setAttribute('transform', `translate(${point.x.toFixed(1)} ${point.y.toFixed(1)})`);
    }
  }

  _frame(timeMs) {
    requestAnimationFrame(this._frame);
    const scene = this.scene;
    if (!scene) {
      this._place(this.shuttle, null, false);
      this._place(this.cube, null, false);
      return;
    }
    // Arm: swings between the two places of the running pick and place (period 8 s).
    let tip;
    const from = this.places[scene.armFrom];
    const to = this.places[scene.armTo];
    if (from && to) {
      const s = (1 - Math.cos((2 * Math.PI * timeMs) / 8000)) / 2;
      tip = this._drawArm({ x: from.x + (to.x - from.x) * s, y: from.y + (to.y - from.y) * s });
    } else {
      tip = this._drawArm(ARM_HOME);
    }

    // Shuttle
    const shuttle = scene.shuttle;
    let shuttlePoint = null;
    const post = POSTS[shuttle.station];
    if (shuttle.mode === 'at' && post) shuttlePoint = { x: BRANCH_X, y: post.y };
    if ((shuttle.mode === 'loop' || shuttle.mode === 'to_station') && this.travel.getAttribute('d')) {
      const length = this.travel.getTotalLength();
      const run = ((Date.now() - shuttle.sinceMs) / 1000) * SHUTTLE_SPEED_PX_S;
      shuttlePoint = this.travel.getPointAtLength(Math.min(run, 0.97 * length));
    }
    this._place(this.shuttle, shuttlePoint, shuttlePoint !== null);
    this.shuttleText.textContent = shuttle.number ? `NAV_${shuttle.number}` : 'shuttle';

    // Cube
    const cube = scene.cube;
    let cubePoint = null;
    if (cube.mode === 'at') cubePoint = this.places[cube.at] || null;
    if (cube.mode === 'transfer') cubePoint = tip;
    if (cube.mode === 'shuttle') cubePoint = shuttlePoint;
    this._place(this.cube, cubePoint, cubePoint !== null, 0, cube.mode === 'shuttle' ? -1 : 0);
  }
}
