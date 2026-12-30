'use strict';
const test = require('node:test');
const assert = require('node:assert/strict');
const {createWaypointPlanner} = require('./web/map.js');
const {footprint} = require('./geometry.json');

test('an offset grid start keeps a broad first span only with full axle clearance', () => {
  // Approach an 80 cm doorway. The actual doorway still needs a straight crossing.
  const width = 160;
  const grid = {width, height:width, step:.05, origin:[-4,-4,0],
    free:new Uint8Array(width*width).fill(1), edges:new Uint16Array(width*width)};
  for (let y=0; y<135; y++) if (y<72 || y>=88) grid.free[y*width+80]=0;
  const planner = createWaypointPlanner();
  planner.prepare(grid);
  const radius = Math.max(...footprint.map(p=>Math.hypot(...p))) + .055;
  const request = {pose:[-2,0,0], goals:[[2,.9]], footprint, radius, first:0,
    returnIndex:-1, allowPartial:true, obstacles:[[-2.49,0]], remembered:[]};

  // The return behind the axle offsets the inflated grid join. Its measured
  // distance still leaves a complete padded pivot disk and approach.
  const plan = planner.plan(request);
  const first = plan.legs[0][0];
  assert.ok(planner.checkPivot(request));
  assert.ok(planner.arcClear(request.pose,first,radius+.03,request.obstacles,[]));
  assert.ok(!plan.constrained && !plan.passage);
  assert.equal(plan.passageEntry,1);
  assert.ok(first[0]>-1 && first[0]<0, 'no short straight-only join before the door');

  // Two centimeters closer, in the same grid cell, the pivot is blocked.
  const close = {...request, obstacles:[[-2.47,0]]};
  assert.equal(planner.checkPivot(close),false);
  assert.equal(planner.arcClear(close.pose,first,radius+.03,close.obstacles,[]),false);
  const restricted = planner.plan(close);
  assert.ok(restricted.constrained && restricted.passage && !restricted.pivotOrigin);
});
