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

// Places of the right cell for the synoptic, in the world frame (metres): points on the Montrac
// rail, the ways a shuttle is drawn taking, the HC10 and its table. No DOM: tested with Node.js.

import { LOOP, POSTS, SEGMENTS, WAITING } from './montrac_right.js';

export const SHUTTLE_SPEED_MPS = 0.2; // as in the simulation; a loop takes about 29 s (27 s measured)

// Places taught on the real cell (yaskawa/mfja_yaskawa_pick_place/config/montrac_cycle.yaml): TCP
// in base_link, x and y, metres. The arm is drawn where they put posts P1 and P2 (their middle),
// its x axis pointing away from the conveyor; the table spots follow.
const TAUGHT = {
  MR1: [-0.542, 0.703],
  MR2: [-0.546, 0.295],
  YR1: [0.626, -0.172],
  YR2: [0.732, -0.172],
  YR3: [0.624, -0.001],
  home: [-0.051, 0.391],
};

function lengths(points) {
  const out = [0];
  for (let i = 1; i < points.length; i += 1) {
    const [x0, y0] = points[i - 1];
    const [x1, y1] = points[i];
    out.push(out[i - 1] + Math.hypot(x1 - x0, y1 - y0));
  }
  return out;
}

export function pathLength(points) {
  const all = lengths(points);
  return all[all.length - 1];
}

// Part of a polyline between two places given as fractions of its length (0 <= from <= to <= 1).
export function slice(points, from, to) {
  const cum = lengths(points);
  const total = cum[cum.length - 1];
  const at = (d) => {
    for (let i = 1; i < points.length; i += 1) {
      if (cum[i] >= d) {
        const f = cum[i] === cum[i - 1] ? 0 : (d - cum[i - 1]) / (cum[i] - cum[i - 1]);
        const [x0, y0] = points[i - 1];
        const [x1, y1] = points[i];
        return [x0 + f * (x1 - x0), y0 + f * (y1 - y0)];
      }
    }
    return points[points.length - 1];
  };
  const a = from * total;
  const b = to * total;
  const out = [at(a)];
  for (let i = 1; i < points.length - 1; i += 1) {
    if (cum[i] > a && cum[i] < b) out.push(points[i]);
  }
  out.push(at(b));
  return out;
}

// Point of the rail at a place, with the heading of a shuttle there (radians, world frame).
export function railPoint(segment, s) {
  const points = SEGMENTS[segment].points;
  const ahead = slice(points, s, Math.min(1, s + 0.02));
  const behind = slice(points, Math.max(0, s - 0.02), s);
  const [x, y] = ahead[0];
  const [x0, y0] = behind[0];
  const [x1, y1] = ahead[ahead.length - 1];
  return { x, y, heading: Math.atan2(y1 - y0, x1 - x0) };
}

export function postPoint(post) {
  const { segment, s } = POSTS[post];
  return railPoint(segment, s);
}

export function postOfStation(station) {
  return Object.keys(POSTS).find((post) => POSTS[post].station === station) || null;
}

function join(parts) {
  const out = [];
  for (const part of parts) out.push(...(out.length ? part.slice(1) : part));
  return out;
}

// Way of a shuttle called to a post: from the stop ST20 to the post.
export function callRoute(post) {
  const { segment, s } = POSTS[post];
  const parts = [slice(SEGMENTS[WAITING.segment].points, WAITING.s, 1)];
  let name = SEGMENTS[WAITING.segment].next[0];
  while (name !== segment) {
    parts.push(SEGMENTS[name].points);
    name = SEGMENTS[name].next[0];
  }
  parts.push(slice(SEGMENTS[segment].points, 0, s));
  return join(parts);
}

// Way of a shuttle sent round from a post back to it (LOOP); null for a post off that way.
export function loopRoute(post) {
  const { segment, s } = POSTS[post];
  const start = LOOP.indexOf(segment);
  if (start < 0) return null;
  const parts = [slice(SEGMENTS[segment].points, s, 1)];
  for (let i = 1; i < LOOP.length; i += 1) parts.push(SEGMENTS[LOOP[(start + i) % LOOP.length]].points);
  parts.push(slice(SEGMENTS[segment].points, 0, s));
  return join(parts);
}

// HC10 base and the places it reaches, from the taught places and the posts P1 and P2.
export function armLayout() {
  const p1 = postPoint('P1');
  const p2 = postPoint('P2');
  const [m1x, m1y] = TAUGHT.MR1;
  const [m2x, m2y] = TAUGHT.MR2;
  // base_link x along the world's +y, base_link y along the world's -x (the arm faces its table,
  // away from the conveyor; P1 lies further along base_link y than P2, as on the real cell).
  const toWorld = (base, [bx, by]) => ({ x: base.x - by, y: base.y + bx });
  const mid = { x: (p1.x + p2.x) / 2, y: (p1.y + p2.y) / 2 };
  const offset = toWorld({ x: 0, y: 0 }, [(m1x + m2x) / 2, (m1y + m2y) / 2]);
  const base = { x: mid.x - offset.x, y: mid.y - offset.y };
  const spots = {};
  for (const name of ['YR1', 'YR2', 'YR3']) spots[name] = toWorld(base, TAUGHT[name]);
  return { base, home: toWorld(base, TAUGHT.home), spots };
}
