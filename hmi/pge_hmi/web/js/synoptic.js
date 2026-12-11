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

// Synoptic of the right cell, seen from above as the team HMI of Room 315 draws it: the right
// Montrac (outer loop, two central branches, switches A11, A12, A1, A2, posts P1 to P4) drawn from
// its geometry, and below it the HC10 facing posts P2 and P1 with its table spots YR<n>. It draws
// model.scene(): the cube and the shuttle are where the cycle state puts them, not measured.

import {
  SHUTTLE_SPEED_MPS, armLayout, callRoute, loopRoute, postOfStation, postPoint, railPoint,
} from './cell_geometry.js';
import { POSTS, SEGMENTS, SWITCHES } from './montrac_right.js';

const NS = 'http://www.w3.org/2000/svg';

const VIEW = { width: 1000, height: 680 };
const AREA = { left: 40, top: 66, right: 960, bottom: 630 }; // where the cell is drawn

// Sizes in metres, drawn to the scale of the rail (proportions of the team HMI).
const SIZE = {
  outerCasing: 0.088,
  outerGroove: 0.027,
  centralCasing: 0.067,
  centralGroove: 0.02,
  post: 0.13,
  switch: 0.09,
  shuttle: [0.29, 0.2],
  spot: 0.09,
  cube: 0.08,
  base: 0.11,
  reach: 1.2, // HC10
  // Table: size of the digital twin's, centred on the arm (not measured on the real cell).
  tableGap: 0.25, // from the posts' lane
  tableSize: [1.2, 1.2],
};

// Side of each table spot's name, so that close spots keep readable names.
const SPOT_LABEL_SIDE = { YR1: 'left', YR2: 'left', YR3: 'right' };

function el(tag, attrs = {}, parent = null, text = null) {
  const node = document.createElementNS(NS, tag);
  for (const [key, value] of Object.entries(attrs)) node.setAttribute(key, String(value));
  if (text !== null) node.textContent = text;
  if (parent) parent.appendChild(node);
  return node;
}

const fixed = (value) => value.toFixed(1);

// World frame (metres) to the picture, as the team HMI: world x to the left, world y downwards.
function makeView(cell) {
  const xs = [];
  const ys = [];
  for (const segment of Object.values(SEGMENTS)) {
    for (const [x, y] of segment.points) {
      xs.push(x);
      ys.push(y);
    }
  }
  xs.push(cell.table.left, cell.table.right);
  ys.push(cell.table.bottom);
  const margin = SIZE.outerCasing;
  const minX = Math.min(...xs) - margin;
  const maxX = Math.max(...xs) + margin;
  const minY = Math.min(...ys) - margin;
  const maxY = Math.max(...ys) + margin;
  const scale = Math.min((AREA.right - AREA.left) / (maxX - minX), (AREA.bottom - AREA.top) / (maxY - minY));
  const left = (AREA.left + AREA.right - (maxX - minX) * scale) / 2;
  const top = (AREA.top + AREA.bottom - (maxY - minY) * scale) / 2;
  return {
    scale,
    point: (x, y) => ({ x: left + (maxX - x) * scale, y: top + (y - minY) * scale }),
    // A world heading as an angle of the picture, degrees.
    angle: (heading) => (Math.atan2(Math.sin(heading), -Math.cos(heading)) * 180) / Math.PI,
  };
}

function cellLayout() {
  const arm = armLayout();
  const lane = postPoint('P1').y;
  const [width, depth] = SIZE.tableSize;
  const table = {
    left: arm.base.x + width / 2, // world x grows to the left of the picture
    right: arm.base.x - width / 2,
    top: lane + SIZE.tableGap,
    bottom: lane + SIZE.tableGap + depth,
  };
  return { ...arm, table };
}

// Arm seen from above: joint 1 is vertical and joints 2 and 3 bend in one vertical plane, so the arm
// is a straight line from its base to the tool, the elbow on it (drawn half-way). The tip stops at
// the arm's reach.
function armPose(base, reach, target) {
  const dx = target.x - base.x;
  const dy = target.y - base.y;
  const d = Math.hypot(dx, dy);
  const k = d > reach ? reach / d : 1;
  const tip = { x: base.x + dx * k, y: base.y + dy * k };
  const elbow = { x: (base.x + tip.x) / 2, y: (base.y + tip.y) / 2 };
  return { elbow, tip };
}

export class Synoptic {
  constructor(container) {
    this.svg = el('svg', {
      viewBox: `0 0 ${VIEW.width} ${VIEW.height}`,
      class: 'synoptic-svg',
      role: 'img',
      'aria-label': 'Synoptic of the right cell: Montrac right, HC10 right and its table',
    }, container);
    this.cell = cellLayout();
    this.view = makeView(this.cell);
    this.places = {};
    this.scene = null;
    this._build();
    this._frame = this._frame.bind(this);
    requestAnimationFrame(this._frame);
  }

  _px(metres) {
    return metres * this.view.scale;
  }

  _build() {
    const svg = this.svg;
    el('rect', { x: 20, y: 20, width: VIEW.width - 40, height: VIEW.height - 40, class: 'syn-floor' }, svg);
    el('text', { x: 40, y: 50, class: 'syn-zone' }, svg, 'RIGHT CELL · ROOM 315');

    this._buildConveyor();
    this._buildArm();

    this.route = el('path', { class: 'syn-route', d: '' }, svg);

    const [length, width] = SIZE.shuttle.map((m) => this._px(m));
    this.shuttle = el('g', { class: 'syn-shuttle' }, svg);
    this.shuttleBody = el('g', {}, this.shuttle);
    el('rect', { x: -length / 2, y: -width / 2, width: length, height: width, rx: 2, class: 'syn-shuttle-body' },
      this.shuttleBody);
    el('rect', { x: -length * 0.27, y: -width * 0.33, width: length * 0.54, height: width * 0.66, rx: 1,
      class: 'syn-shuttle-plate' }, this.shuttleBody);

    this.cubeSize = Math.max(10, this._px(SIZE.cube));
    this.cube = el('rect', { width: this.cubeSize, height: this.cubeSize, class: 'syn-cube' }, svg);
    this.unknown = el('text', { x: 960, y: 50, class: 'syn-warning', 'text-anchor': 'end' }, svg, '');
    el('text', { x: 960, y: VIEW.height - 28, class: 'syn-note', 'text-anchor': 'end' }, svg,
      'Cube and shuttle positions are inferred from the cycle state, not measured.');
    this._drawArm(this.home);
  }

  _buildConveyor() {
    const view = this.view;
    this.conveyor = el('g', { class: 'syn-conveyor' }, this.svg);
    const pathOf = (points) => points.map(([x, y], i) => {
      const p = view.point(x, y);
      return `${i ? 'L' : 'M'} ${fixed(p.x)} ${fixed(p.y)}`;
    }).join(' ');
    // Central branches under the outer loop, as in the team HMI; for each, every casing before the
    // grooves, so that no casing cuts a groove where two segments meet.
    for (const lane of ['central', 'outer']) {
      for (const part of ['Casing', 'Groove']) {
        for (const segment of Object.values(SEGMENTS)) {
          if (segment.lane !== lane) continue;
          el('path', { d: pathOf(segment.points), class: `syn-${part.toLowerCase()} syn-${lane}`,
            'stroke-width': fixed(this._px(SIZE[`${lane}${part}`])) }, this.conveyor);
        }
      }
    }

    // Way of the moving shuttle, over the rail.
    this.travel = el('path', { class: 'syn-travel', d: '', 'stroke-width': fixed(this._px(SIZE.outerGroove) + 1) },
      this.conveyor);

    // Switches, named inside the middle loop.
    const s = this._px(SIZE.switch);
    for (const [name, [x, y]] of Object.entries(SWITCHES)) {
      const p = view.point(x, y);
      el('rect', { x: fixed(p.x - s / 2), y: fixed(p.y - s / 2), width: fixed(s), height: fixed(s), rx: 1,
        class: 'syn-switch' }, this.conveyor);
      const onLeft = p.x < VIEW.width / 2; // A11, A2 on the bulge side, A12, A1 on the other one
      const below = name === 'A2' || name === 'A1'; // upper junctions: name under the branch
      el('text', {
        x: fixed(p.x + (onLeft ? 1 : -1) * (s / 2 + 6)),
        y: fixed(p.y + (below ? 20 : -10)),
        class: 'syn-tiny',
        'text-anchor': onLeft ? 'start' : 'end',
      }, this.conveyor, name);
    }

    // Posts: P2 and P1 on the lane next to the HC10, P3 and P4 on the far one; names inside the loop.
    const size = this._px(SIZE.post);
    const nearLane = postPoint('P1').y;
    for (const [post, { station }] of Object.entries(POSTS)) {
      const at = postPoint(post);
      const p = view.point(at.x, at.y);
      const near = Math.abs(at.y - nearLane) < 0.2;
      const group = el('g', { class: station ? 'syn-place syn-post' : 'syn-post' }, this.conveyor);
      el('rect', { x: fixed(p.x - size / 2), y: fixed(p.y - size / 2), width: fixed(size), height: fixed(size),
        rx: 1.5, class: 'syn-post-box' }, group);
      el('circle', { cx: fixed(p.x), cy: fixed(p.y), r: 2, class: 'syn-post-dot' }, group);
      el('text', { x: fixed(p.x), y: fixed(near ? p.y - size / 2 - 7 : p.y + size / 2 + 15), class: 'syn-small',
        'text-anchor': 'middle' }, group, station ? `${post} · ${station}` : post);
      if (station) this.places[station] = { x: p.x, y: p.y, group };
    }

    // Name of the conveyor in the middle loop, between the two central branches.
    const upper = railPoint('A1_to_A2_inner', 0.5);
    const lower = railPoint('A11_to_A12_inner', 0.5);
    const middle = view.point((upper.x + lower.x) / 2, (upper.y + lower.y) / 2);
    el('text', { x: fixed(middle.x), y: fixed(middle.y - 2), class: 'syn-label', 'text-anchor': 'middle' },
      this.conveyor, 'Montrac right');
    this.conveyorInfo = el('text', { x: fixed(middle.x), y: fixed(middle.y + 18), class: 'syn-info',
      'text-anchor': 'middle' }, this.conveyor, '');
  }

  _buildArm() {
    const view = this.view;
    const { table, base, home } = this.cell;
    const a = view.point(table.left, table.top);
    const b = view.point(table.right, table.bottom);
    this.table = el('g', { class: 'syn-table' }, this.svg);
    el('rect', { x: fixed(a.x), y: fixed(a.y), width: fixed(b.x - a.x), height: fixed(b.y - a.y),
      class: 'syn-table-top' }, this.table);
    el('text', { x: fixed(b.x - 10), y: fixed(b.y - 10), class: 'syn-small', 'text-anchor': 'end' }, this.table,
      'Table');
    this.spotLayer = el('g', {}, this.table);

    this.base = view.point(base.x, base.y);
    this.home = view.point(home.x, home.y);
    this.reach = this._px(SIZE.reach);
    this.robot = el('g', { class: 'syn-robot' }, this.svg);
    el('circle', { cx: fixed(this.base.x), cy: fixed(this.base.y), r: fixed(this._px(SIZE.base)), class: 'syn-base' },
      this.robot);
    this.arm = {
      upper: el('line', { class: 'syn-link' }, this.robot),
      fore: el('line', { class: 'syn-link' }, this.robot),
      elbow: el('circle', { r: 6, class: 'syn-joint' }, this.robot),
      tip: el('circle', { r: 5, class: 'syn-tip' }, this.robot),
    };
    el('text', { x: fixed(b.x + 18), y: fixed(this.base.y), class: 'syn-label' }, this.robot, 'HC10 right');
    this.robotInfo = el('text', { x: fixed(b.x + 18), y: fixed(this.base.y + 20), class: 'syn-info' }, this.robot, '');
  }

  setPlaces(tableSpots) {
    this.spotLayer.replaceChildren();
    for (const name of Object.keys(this.places)) {
      if (name.startsWith('YR')) delete this.places[name];
    }
    const size = this._px(SIZE.spot);
    const { spots, base } = this.cell;
    let extra = 0;
    for (const name of tableSpots) {
      let world = spots[name];
      if (!world) {
        // A spot not taught on the real cell: drawn on a row behind the taught ones.
        world = { x: base.x + 0.3 - 0.16 * extra, y: base.y + 0.85 };
        extra += 1;
      }
      const p = this.view.point(world.x, world.y);
      const side = SPOT_LABEL_SIDE[name] || 'right';
      const group = el('g', { class: 'syn-place syn-spot' }, this.spotLayer);
      el('rect', { x: fixed(p.x - size / 2), y: fixed(p.y - size / 2), width: fixed(size), height: fixed(size),
        class: 'syn-spot-box' }, group);
      el('text', { x: fixed(p.x + (side === 'left' ? -1 : 1) * (size / 2 + 6)), y: fixed(p.y + 4), class: 'syn-small',
        'text-anchor': side === 'left' ? 'end' : 'start' }, group, name);
      this.places[name] = { x: p.x, y: p.y, group };
    }
    if (this.scene) this.update(this.scene);
  }

  _routePath(points) {
    return points.map(([x, y], i) => {
      const p = this.view.point(x, y);
      return `${i ? 'L' : 'M'} ${fixed(p.x)} ${fixed(p.y)}`;
    }).join(' ');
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
    const shuttle = scene.shuttle.number ? `NAV_${scene.shuttle.number}` : 'shuttle';
    let conveyorInfo = conveyorFault ? 'stopped (error)' : stopped;
    if (state === 'CALLING_SHUTTLE') conveyorInfo = `${shuttle} called to ${scene.station}`;
    else if (state === 'CIRCULATING') conveyorInfo = `${shuttle} on its loop`;
    else if (scene.shuttle.mode === 'at' && !scene.stopped) conveyorInfo = `${shuttle} at ${scene.shuttle.station}`;
    this.conveyorInfo.textContent = conveyorInfo;

    const from = this.places[armFrom];
    const to = this.places[armTo];
    const line = from && to ? `M ${fixed(from.x)} ${fixed(from.y)} L ${fixed(to.x)} ${fixed(to.y)}` : '';
    this.route.setAttribute('d', line);

    const post = postOfStation(scene.shuttle.station);
    let travel = null;
    if (post && scene.shuttle.mode === 'to_station') travel = callRoute(post);
    if (post && scene.shuttle.mode === 'loop') travel = loopRoute(post);
    this.travel.setAttribute('d', travel ? this._routePath(travel) : '');

    const notes = [];
    if (scene.shuttle.mode === 'unknown') notes.push('shuttle');
    if (scene.cube.mode === 'unknown') notes.push('cube');
    this.unknown.textContent = notes.length
      ? `Position of the ${notes.join(' and of the ')} unknown after the error: check the cell.` : '';
  }

  _drawArm(target) {
    const { elbow, tip } = armPose(this.base, this.reach, target);
    const set = (node, attrs) => Object.entries(attrs).forEach(([k, v]) => node.setAttribute(k, fixed(v)));
    set(this.arm.upper, { x1: this.base.x, y1: this.base.y, x2: elbow.x, y2: elbow.y });
    set(this.arm.fore, { x1: elbow.x, y1: elbow.y, x2: tip.x, y2: tip.y });
    set(this.arm.elbow, { cx: elbow.x, cy: elbow.y });
    set(this.arm.tip, { cx: tip.x, cy: tip.y });
    return tip;
  }

  _place(node, point, visible, angle = 0) {
    node.classList.toggle('hidden', !visible);
    if (!visible || !point) return;
    if (node === this.cube) {
      node.setAttribute('x', fixed(point.x - this.cubeSize / 2));
      node.setAttribute('y', fixed(point.y - this.cubeSize / 2));
    } else {
      node.setAttribute('transform', `translate(${fixed(point.x)} ${fixed(point.y)})`);
      this.shuttleBody.setAttribute('transform', `rotate(${fixed(angle)})`);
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
    // Arm: swings between the two places of the running pick and place (period 8 s), turning about
    // its base the short way round as joint 1 does, its reach changing on the way.
    let tip;
    const from = this.places[scene.armFrom];
    const to = this.places[scene.armTo];
    if (from && to) {
      const s = (1 - Math.cos((2 * Math.PI * timeMs) / 8000)) / 2;
      const polar = (p) => ({
        a: Math.atan2(p.y - this.base.y, p.x - this.base.x),
        r: Math.hypot(p.x - this.base.x, p.y - this.base.y),
      });
      const a = polar(from);
      const b = polar(to);
      const turn = Math.atan2(Math.sin(b.a - a.a), Math.cos(b.a - a.a));
      const angle = a.a + turn * s;
      const reach = a.r + (b.r - a.r) * s;
      tip = this._drawArm({ x: this.base.x + reach * Math.cos(angle), y: this.base.y + reach * Math.sin(angle) });
    } else {
      tip = this._drawArm(this.home);
    }

    // Shuttle: at its post, or on its way at the conveyor's speed (stops short of the end until the
    // next state says it arrived).
    const shuttle = scene.shuttle;
    const post = postOfStation(shuttle.station);
    let shuttlePoint = null;
    let angle = 0;
    if (shuttle.mode === 'at' && post) {
      const at = postPoint(post);
      shuttlePoint = this.view.point(at.x, at.y);
      angle = this.view.angle(at.heading);
    }
    if ((shuttle.mode === 'loop' || shuttle.mode === 'to_station') && this.travel.getAttribute('d')) {
      const length = this.travel.getTotalLength();
      const run = ((Date.now() - shuttle.sinceMs) / 1000) * this._px(SHUTTLE_SPEED_MPS);
      const along = Math.min(run, 0.97 * length);
      shuttlePoint = this.travel.getPointAtLength(along);
      const ahead = this.travel.getPointAtLength(Math.min(length, along + 2));
      const behind = this.travel.getPointAtLength(Math.max(0, along - 2));
      angle = (Math.atan2(ahead.y - behind.y, ahead.x - behind.x) * 180) / Math.PI;
    }
    this._place(this.shuttle, shuttlePoint, shuttlePoint !== null, angle);

    // Cube
    const cube = scene.cube;
    let cubePoint = null;
    if (cube.mode === 'at') cubePoint = this.places[cube.at] || null;
    if (cube.mode === 'transfer') cubePoint = tip;
    if (cube.mode === 'shuttle') cubePoint = shuttlePoint;
    this._place(this.cube, cubePoint, cubePoint !== null);
  }
}
