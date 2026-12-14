'use strict';

const assert = require('node:assert/strict');
const {test} = require('node:test');
const {createWaypointPlanner, createRouteController, gridFromPixels} = require('./web/map.js');
const layout = require('./geometry.json');

function fixture(goal = [1, 0], home = null, initialPose = [0, 0, 0]) {
  let time = 10_000;
  let revision = 1;
  let scan = 0;
  let request;
  const planner = createWaypointPlanner();
  const controller = createRouteController({
    requestPlan: next => { request = next; },
    now: () => time, wallClock: () => time,
  });
  function observe({pose = [0, 0, 0], stamp = time, received = time, hit, estop = false} = {}) {
    const points = Array.from({length: 32}, (_, i) => [i - 16, 4]);
    if (hit) points.push(hit);
    controller.update({
      clock_ms: time, drive: {armed: true, online: true, level: 0, estop}, ros: {online: true},
      mapping: {id: revision, pose, pose_stamp_ms: stamp, pose_received_ms: received, wheels_online: true},
      lidar: {id: ++scan, stamp: time / 1000, points},
    }, layout);
  }
  function grid(block, origin = [-2, -2, 0]) {
    const width = 200, height = 200, step = .02;
    const free = new Uint8Array(width * height).fill(1);
    if (block) free[Math.floor((block[1] - origin[1]) / step) * width + Math.floor((block[0] - origin[0]) / step)] = 0;
    const map = {id: revision++, free, width, height, step, origin, unknown: new Uint8Array(width * height)};
    planner.prepare(map);
    controller.setGridId(map.id, map);
  }
  function answer(result) {
    const q = request;
    request = null;
    controller.acceptPlan({...(result ?? planner.plan(q)), mapId: q.mapId, generation: q.generation});
  }
  observe({pose: initialPose});
  controller.start({level: 0, goals: [goal], loopToStart: Boolean(home), first: home ? 1 : 0, startPose: home});
  grid();
  answer();
  return {controller, observe, grid, answer, answerIfRequested: () => { if (request) answer(); }, advance: ms => {time += ms;}, clock: () => time};
}

test('a free segment keeps moving across a remote map edit, with its original expiry', () => {
  const f = fixture();
  assert(f.controller.command()[0] > 0);
  f.grid([0, 1.5]);
  assert(f.controller.command()[0] > 0);
  f.advance(1201); f.observe();
  assert.deepEqual(f.controller.command(), [0, 0]);
  assert.match(f.controller.status().reason, /fresh route/);
});

test('a newly blocked cell on the route or in the pivot envelope immediately clears motion', () => {
  for (const [goal, obstacle] of [[[1, 0], [.6, .1]], [[0, 1], [-.2, .17]]]) {
    const f = fixture(goal);
    assert(f.controller.command().some(Boolean));
    f.grid(obstacle);
    assert.deepEqual(f.controller.command(), [0, 0]);
    assert.equal(f.controller.status().legs.length, 0);
  }
});

test('a changed map frame needs a new plan, and a live return overrides an unchanged grid', () => {
  const f = fixture();
  f.grid(null, [-2.001, -2, 0]);
  assert.deepEqual(f.controller.command(), [0, 0]);
  f.answer();
  assert(f.controller.command()[0] > 0);
  f.grid(null, [-2.001, -2, 0]);
  f.observe({hit: [0, .32]});
  assert.deepEqual(f.controller.command(), [0, 0]);
  assert.match(f.controller.status().reason, /obstacle/i);
});

test('a carried pivot approval expires after translation', () => {
  const f = fixture([0, 1]);
  assert(f.controller.command()[1]);
  f.grid(null);
  f.observe({pose: [.035, 0, 0]});
  assert.deepEqual(f.controller.command(), [0, 0]);
  assert.match(f.controller.status().reason, /turning space/);
});

test('stale localization holds, then requires two fresh poses and scans and a new plan', () => {
  const f = fixture();
  assert(f.controller.command()[0] > 0);
  f.advance(500); f.observe({stamp: f.clock() - 500});
  assert.deepEqual(f.controller.command(), [0, 0]);
  assert.match(f.controller.status().reason, /localization delayed/);
  const firstGood = f.clock();
  f.observe(); assert.deepEqual(f.controller.command(), [0, 0]);
  f.advance(80); f.observe({stamp: firstGood}); assert.deepEqual(f.controller.command(), [0, 0]);
  f.advance(80); f.observe(); assert.deepEqual(f.controller.command(), [0, 0]);
  f.answer(); assert(f.controller.command()[0] > 0);
});

test('expired bridge receipt or a missing source stamp cannot authorize a command', () => {
  for (const bad of [{received: 0}, {stamp: null}]) {
    const f = fixture();
    f.observe(bad);
    assert.deepEqual(f.controller.command(), [0, 0]);
    assert.match(f.controller.status().reason, /localization delayed/);
    f.advance(2500); f.observe(bad);
    assert.equal(f.controller.command(), null);
    assert.match(f.controller.status().reason, /stopped.*localization delayed/);
  }
});

test('fresh localization that shows no physical progress still trips the stall guard', () => {
  const f = fixture();
  assert(f.controller.command()[0] > 0);
  for (let i = 0; i < 16; i++) {
    f.advance(80); f.observe();
    if (i % 3 === 2) f.answer();
    f.controller.command();
  }
  assert.match(f.controller.status().reason, /pose did not advance/);
});

test('fresh localization at the stop deadline can confirm consecutive poses and replan while stationary', () => {
  const f = fixture();
  assert(f.controller.command()[0] > 0);
  f.advance(2250); f.observe({stamp: f.clock() - 600});
  assert.deepEqual(f.controller.command(), [0, 0]);
  f.advance(150); f.observe();
  const firstRecovered = f.clock();
  assert.deepEqual(f.controller.command(), [0, 0]);
  f.advance(80); f.observe({stamp: firstRecovered});
  assert.deepEqual(f.controller.command(), [0, 0]);
  f.advance(80); f.observe();
  assert.deepEqual(f.controller.command(), [0, 0]);
  f.answer();
  f.observe({hit: [0, .32]});
  assert.deepEqual(f.controller.command(), [0, 0]);
  assert.match(f.controller.status().reason, /obstacle/i);
  f.observe();
  assert(f.controller.command()[0] > 0);
});

test('a single recovered pose cannot renew the watchdog indefinitely', () => {
  const f = fixture();
  f.advance(2200); f.observe({received: f.clock() - 500});
  assert.deepEqual(f.controller.command(), [0, 0]);
  f.advance(200); f.observe();
  assert.deepEqual(f.controller.command(), [0, 0]);
  f.advance(299);
  assert.deepEqual(f.controller.command(), [0, 0]);
  f.advance(1);
  assert.equal(f.controller.command(), null);
  assert.match(f.controller.status().reason, /stopped.*localization delayed/);
});

test('a gap in controller execution still stops a route without a prior localization hold', () => {
  const f = fixture();
  assert(f.controller.command()[0] > 0);
  f.advance(2400); f.observe();
  assert.equal(f.controller.command(), null);
  assert.match(f.controller.status().reason, /control updates delayed/);
});

test('E-stop takes effect on the first fresh localization sample at the deadline', () => {
  const f = fixture();
  f.advance(2200); f.observe({stamp: f.clock() - 500});
  assert.deepEqual(f.controller.command(), [0, 0]);
  f.advance(200); f.observe({estop: true});
  assert.equal(f.controller.command(), null);
  assert.match(f.controller.status().reason, /E-stop active/);
});

test('recorded final approach travels through the acceptance disk and then aligns with the saved heading', () => {
  const home = [.06495, -.081315, -1.39535];
  // Samples from the 63ed868412f19a3c return. It previously stalled at the last sample.
  const path = [
    [.0260, .0766, -1.3493], [.0305, .0435, -1.3459], [.0361, .0192, -1.3385],
    [.0431, -.0092, -1.3241], [.0354, -.0137, -1.2967], [.0347, -.0113, -1.2442],
    [.0336, -.0096, -1.1908], [.0370, -.0189, -1.1740], [.0419, -.0305, -1.1631],
  ];
  for (let i = 0; i < path.length; i++) {
    // Once the new command differs from the historical pivot, that observed
    // motion is no longer a valid closed-loop response. Check every recorded
    // pose independently, then simulate from the final observed position.
    const snapshot = fixture([1, 1], home, path[i]);
    assert(snapshot.controller.command()[0] > 0, 'Checked approach remains forward at each recorded pose');
  }
  const f = fixture([1, 1], home, path.at(-1));
  assert(f.controller.command()[0] > 0);
  const pose = [.046, -.044, -1.1631];
  f.advance(100); f.observe({pose}); f.answerIfRequested();
  const pivot = f.controller.command();
  assert.equal(pivot[0], 0); assert(pivot[1] > 0);
  // Still continue the verified pivot if the position briefly crosses the 5 cm boundary.
  f.advance(100); f.observe({pose: [.043, -.034, -1.20]}); f.answerIfRequested();
  assert.equal(f.controller.command()[0], 0);
  for (const heading of [-1.25,-1.29,-1.33,-1.36]) {
    f.advance(100); f.observe({pose:[.046,-.044,heading], rpm:[2,-2]}); f.answerIfRequested();
    f.controller.command(); assert(f.controller.status().running);
  }
  f.advance(250); f.observe({pose:[.046,-.044,-1.36], rpm:[0,0]}); f.answerIfRequested();
  assert.equal(f.controller.command(), null);
  assert.equal(f.controller.status().reason, 'Returned to start');
});

test('inside the return disk a live obstacle or blocked pivot envelope prevents alignment motion', () => {
  const home = [0,0,1];
  const f = fixture([1,1],home,[.01,0,0]);
  f.observe({pose: [.01,0,0], hit: [0,.3]});
  assert.deepEqual(f.controller.command(),[0,0]);
  assert.match(f.controller.status().reason,/obstacle/i);
  f.grid([-.21,.13]); f.observe({pose:[.01,0,0]}); f.answerIfRequested();
  assert.deepEqual(f.controller.command(),[0,0]); assert(f.controller.status().running);
});

test('outside position tolerance with correct heading does not complete a route', () => {
  const pose = [-.055,0,0];
  const f = fixture([1,1],[0,0,0],pose);
  for (let i=0;i<4;i++) {
    f.observe({pose}); f.answerIfRequested();
    assert(f.controller.command()[0] > 0); f.advance(100);
  }
});

test('translation alone cannot disguise a blocked pivot', () => {
  const f = fixture([0,1]);
  for (let i=0;i<17;i++) {
    f.advance(80); f.observe({pose:[i * .003,0,0]}); f.answerIfRequested();
    f.controller.command();
  }
  assert.match(f.controller.status().reason,/did not advance while turning/);
});

test('heading jitter alone cannot disguise a blocked forward command', () => {
  const f = fixture([1,0]);
  for (let i=0;i<17;i++) {
    f.advance(80); f.observe({pose:[0,0,i%2 ? .030 : -.030]}); f.answerIfRequested();
    f.controller.command();
  }
  assert.match(f.controller.status().reason,/did not advance while driving/);
});

test('a single missing centimeter inside known free floor permits a home turn on both grid decoders', () => {
  const width = 660, height = 300;
  const pose = [0, 0, 0], goal = [-1, 0];
  const request = {pose, goals: [goal], first: 0, returnIndex: -1, footprint: layout.footprint,
    radius: Math.max(...layout.footprint.map(p => Math.hypot(...p))) + .055, obstacles: []};
  for (const channels of [1, 4]) {
    const raw = new Uint8Array(width * height * channels).fill(177);
    const at = (x, y) => ((height - y - 1) * width + x) * channels;
    const plan = () => {
      const planner = createWaypointPlanner();
      planner.prepare(gridFromPixels(raw, width, height, {resolution: .01, origin: [-3.3,-1.5,0]}, channels));
      return planner;
    };
    raw[at(359, 124)] = 18;
    raw[at(328, 109)] = 18;
    const planner = plan();
    assert.deepEqual(planner.plan(request).pivotOrigin, [0, 0]);
    assert.deepEqual(planner.plan(request).legs[0].at(-1), goal);
    assert.match(planner.plan({...request, obstacles: [[.29, -.26, 0, 'LiDAR']]}).error, /LiDAR/);
    raw[at(360, 125)] = 18;
    assert.match(plan().plan(request).error, /unmapped/);
    raw[at(360, 125)] = 177;
    raw[at(359, 124)] = 40;
    assert.match(plan().plan(request).error, /mapped obstacle/);
  }
});

test('unknown near an edge, another gap, uncertain terrain, or on a coarser map stays blocked', () => {
  const w = 60, mid = w * 30 + 30;
  const pixels = new Uint8Array(w * w).fill(177);
  const read = (resolution = .01) => gridFromPixels(pixels, w, w, {resolution}, 1);
  const source = w * 29 + 30;
  pixels[source] = pixels[w * 59 + 9] = 18;
  assert.equal(read().free[mid], 1);
  assert.equal(read().free[9], 0);
  assert.equal(read(.02).free[mid], 0);
  for (const value of [18, 40, 165]) {
    pixels[source + 5] = value;
    assert.equal(read().unknown[mid], 1);
  }
});

test('map updates may move isolated gaps without blocking the pivot, but adjacent gaps remain unknown', () => {
  const w = 150;
  const pixels = new Uint8Array(w*w).fill(177);
  const a = 70*w + 70, b = a + 6;
  const read = () => gridFromPixels(pixels, w, w, {resolution: .01}, 1);
  pixels[a] = pixels[b] = 18;
  assert.equal(read().unknown.some(Boolean), false);
  pixels[a + 1] = 18;
  assert.equal(read().unknown.filter(Boolean).length, 3);
});

test('a coarse cell straddling the turn is checked at 1 cm resolution and replanned on changes', () => {
  for (const channels of [1, 4]) {
    const width = 1320, height = 300, geometry = {resolution: .01, origin: [-6.60, -1.50, 0]};
    const raw = new Uint8Array(width * height * channels).fill(177);
    const at = (x,y) => ((height - y - 1) * width + x) * channels;
    const grid = () => gridFromPixels(raw, width, height, geometry, channels);
    const planner = createWaypointPlanner();
    const request = {pose: [0,0,0], goals: [[-1,0]], first: 0, returnIndex: -1, footprint: layout.footprint,
      radius: Math.max(...layout.footprint.map(p => Math.hypot(...p))) + .055, obstacles: []};
    // The cell starts at 45 cm, but both missing samples are outside the 45.18 cm disk.
    raw[at(706,150)] = raw[at(707,150)] = 18;
    const outside = grid();
    planner.prepare(outside);
    const result = planner.plan(request);
    assert(result.legs?.length, result.error);
    assert.equal(result.usedDetail, true);
    assert.equal(result.pivotOrigin, null); // the larger alignment disk still intersects
    const f = fixture([-1,0]);
    f.controller.setGridId(50, outside);
    f.answer(result);
    assert(f.controller.status().legs.length);
    raw[at(705,150)] = 18;
    const inside = grid();
    assert.deepEqual(inside.free, outside.free);
    f.controller.setGridId(51, inside);
    assert.equal(f.controller.status().legs.length, 0);
    planner.prepare(inside);
    assert.match(planner.plan(request).error, /unmapped/);
    raw[at(706,150)] = 40;
    planner.prepare(grid());
    assert.match(planner.plan(request).error, /mapped obstacle/);
  }
});
