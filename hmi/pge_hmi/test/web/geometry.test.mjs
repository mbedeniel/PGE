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

// Geometry of the synoptic (web/js/montrac_right.js, cell_geometry.js).   node --test test/web

import assert from 'node:assert/strict';
import { test } from 'node:test';

import {
  armLayout, callRoute, loopRoute, pathLength, postOfStation, postPoint, SHUTTLE_SPEED_MPS, slice,
} from '../../web/js/cell_geometry.js';
import { LOOP, POSTS, SEGMENTS, SWITCHES } from '../../web/js/montrac_right.js';

const distance = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1]);
const first = (name) => SEGMENTS[name].points[0];
const last = (name) => SEGMENTS[name].points.at(-1);

test('every segment ends where the segments that follow it start', () => {
  for (const [name, segment] of Object.entries(SEGMENTS)) {
    for (const next of segment.next) {
      assert.ok(next in SEGMENTS, `${name} -> ${next}`);
      assert.ok(distance(last(name), first(next)) < 0.01, `${name} -> ${next}`);
    }
  }
});

test('the rail is an outer loop and two central branches', () => {
  const central = Object.keys(SEGMENTS).filter((name) => SEGMENTS[name].lane === 'central');
  assert.deepEqual(central.sort(), [
    'A11_left', 'A11_to_A12_inner', 'A12_left', 'A1_left', 'A1_to_A2_inner', 'A2_left',
  ].sort());
  // Diverging switches A11 and A1: two ways out; converging A12 and A2: two ways in.
  for (const [name, at] of Object.entries(SWITCHES)) {
    const out = Object.keys(SEGMENTS).filter((s) => distance(first(s), at) < 0.01);
    const into = Object.keys(SEGMENTS).filter((s) => distance(last(s), at) < 0.01);
    if (name === 'A11' || name === 'A1') assert.equal(out.length, 2, name);
    else assert.equal(into.length, 2, name);
  }
});

test('posts P1 and P2 are where the shuttle stops in Gazebo, P2 first', () => {
  // Shuttle at rest in the twin (montrac_cycle_twin.yaml): P1 (-15.4299, -3.8553), P2 (-14.8993, -3.8561).
  const p1 = postPoint('P1');
  const p2 = postPoint('P2');
  assert.ok(distance([p1.x, p1.y], [-15.4299, -3.8553]) < 0.06);
  assert.ok(distance([p2.x, p2.y], [-14.8993, -3.8561]) < 0.06);
  assert.ok(POSTS.P2.s < POSTS.P1.s);
  assert.equal(postOfStation('MR1'), 'P1');
  assert.equal(postOfStation('MR2'), 'P2');
  assert.equal(postOfStation('MR9'), null);
});

test('slice keeps the ends and the points between them', () => {
  const line = [[0, 0], [1, 0], [2, 0], [3, 0]];
  assert.deepEqual(slice(line, 0, 1), line);
  assert.deepEqual(slice(line, 0.5, 1), [[1.5, 0], [2, 0], [3, 0]]);
  assert.equal(pathLength(slice(line, 0.25, 0.75)), 1.5);
});

test('a called shuttle comes from ST20 to the post', () => {
  for (const post of ['P1', 'P2']) {
    const route = callRoute(post);
    const at = postPoint(post);
    assert.ok(distance(route.at(-1), [at.x, at.y]) < 1e-6, post);
    assert.ok(pathLength(route) > 0.5 && pathLength(route) < 2.0, post);
  }
});

test('a loop leaves a post and comes back to it in about 29 s', () => {
  assert.equal(LOOP.length, 8);
  LOOP.forEach((name, i) => {
    const next = LOOP[(i + 1) % LOOP.length];
    assert.ok(SEGMENTS[name].next.includes(next), `${name} -> ${next}`);
  });
  for (const post of ['P1', 'P2']) {
    const route = loopRoute(post);
    const at = postPoint(post);
    assert.ok(distance(route[0], [at.x, at.y]) < 1e-6, post);
    assert.ok(distance(route.at(-1), [at.x, at.y]) < 1e-6, post);
    const seconds = pathLength(route) / SHUTTLE_SPEED_MPS;
    assert.ok(seconds > 25 && seconds < 32, `${post}: ${seconds} s`);
  }
  assert.equal(loopRoute('P3'), null);
});

test('the HC10 faces P1 and P2 from the table side and reaches every place', () => {
  const { base, home, spots } = armLayout();
  const p1 = postPoint('P1');
  const p2 = postPoint('P2');
  assert.ok(base.y > p1.y && base.y > p2.y); // on the far side of the rail from the conveyor
  for (const place of [p1, p2, home, ...Object.values(spots)]) {
    assert.ok(distance([place.x, place.y], [base.x, base.y]) < 1.0);
  }
  assert.deepEqual(Object.keys(spots), ['YR1', 'YR2', 'YR3']);
  assert.ok(spots.YR2.y > spots.YR1.y); // YR2 further from the conveyor than YR1
});
