'use strict';
const test = require('node:test');
const assert = require('node:assert/strict');
const {createWaypointPlanner} = require('./web/map.js');
const {footprint} = require('./geometry.json');

function doorway() {
  // An 80 cm opening allows a straight passage. A long bypass runs
  // above the end of the partition at y=2.75 m.
  const width = 160;
  const grid = {width, height:width, step:.05, origin:[-4,-4,0],
    free:new Uint8Array(width*width).fill(1), edges:new Uint16Array(width*width)};
  for (let y=0; y<135; y++) if (y<72 || y>=88) grid.free[y*width+80]=0;
  const planner = createWaypointPlanner();
  planner.prepare(grid);
  const radius = Math.max(...footprint.map(p=>Math.hypot(...p)))+.055;
  const request = {pose:[-2,0,0], goals:[[2,.9]], footprint, radius, first:0,
    returnIndex:-1, allowPartial:true, obstacles:[], remembered:[]};
  function path(extra={}) {
    const q = {...request,...extra};
    const leg = planner.plan(q).legs[0];
    assert.deepEqual(leg.at(-1),q.goals[0]);
    let pose = q.pose;
    for (const goal of leg) {
      assert.ok(planner.checkPivot({...q,pose}));
      assert.ok(planner.checkStraight({...q,pose,goals:[goal]}));
      pose = [...goal,0];
    }
    return leg;
  }
  return {planner,grid,path};
}

test('guide keeps the doorway route as a nearby observation becomes a mapped obstacle',()=>{
  const {planner,grid,path} = doorway();
  const clear = path();
  const point = [-.775,.125];
  for (const key of ['obstacles','remembered']) {
    const leg = path({[key]:[point]});
    assert.ok(leg.every(([,y])=>y<2.75));
    assert.deepEqual(path(),clear,'temporary costs must not alter the floor cache');
  }
  grid.free[82*grid.width+64]=0; // Same point in the new floor revision
  planner.prepare(grid);
  assert.ok(path().every(([,y])=>y<2.75));
});

test('a blocked doorway still requires the long bypass',()=>{
  const {planner,grid,path} = doorway();
  for (const key of ['obstacles','remembered'])
    assert.ok(path({[key]:[[0,0]]}).some(([,y])=>y>2.75));
  grid.free[80*grid.width+80]=0;
  planner.prepare(grid);
  assert.ok(path().some(([,y])=>y>2.75));
});
