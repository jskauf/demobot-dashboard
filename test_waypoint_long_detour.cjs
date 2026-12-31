'use strict';
const test=require('node:test');
const assert=require('node:assert/strict');
const {createWaypointPlanner}=require('./web/map.js');
const {footprint}=require('./geometry.json');
const radius=Math.max(...footprint.map(p=>Math.hypot(...p)))+.055;

function twoRooms() {
  // 84 cm opening near the middle of a partition, plus a wide bypass
  // at the far end. The offset goal requires a bend to align with the gap.
  const width=540, height=600, step=.06;
  const grid={width,height,step,origin:[-width*step/2,-height*step/2,0],
    free:new Uint8Array(width*height).fill(1),edges:new Uint16Array(width*height)};
  for (let row=0;row<height-40;row++) {
    if (Math.abs(row+.5-height/2)>7) grid.free[row*width+width/2]=0;
  }
  const planner=createWaypointPlanner();
  planner.prepare(grid);
  const q={pose:[-14.4,0,0],goals:[[14.4,-1.2]],footprint,radius,first:0,returnIndex:-1,
    allowPartial:true,obstacles:[],remembered:[]};
  return {planner,q};
}

function routeLength(q,plan) {
  assert.deepEqual(plan.legs[0].at(-1),q.goals[0]);
  let prev=q.pose, total=0;
  for (const pt of plan.legs[0]) {
    total+=Math.hypot(pt[0]-prev[0],pt[1]-prev[1]);
    prev=pt;
  }
  return total;
}

test('a distant bypass still allows a shorter verified straight passage between rooms',()=>{
  const {planner,q}=twoRooms();
  const plan=planner.plan(q);
  assert.ok(routeLength(q,plan)<30);
  assert.ok(plan.passageEntry>0);
  const a=plan.legs[0][plan.passageEntry-1], b=plan.legs[0][plan.passageEntry];
  assert.ok(a[0]<0 && b[0]>0);
  for (const turn of [a,b]) assert.ok(planner.checkPivot({...q,pose:[...turn,0]}));
  const pose=[...a,Math.atan2(b[1]-a[1],b[0]-a[0])];
  assert.ok(planner.checkPassage({...q,pose,goals:[b]}));
});

test('live and remembered obstructions in the opening both retain the wide bypass',()=>{
  const {planner,q}=twoRooms();
  for (const key of ['obstacles','remembered']) {
    const plan=planner.plan({...q,[key]:[[0,0]]});
    assert.ok(routeLength(q,plan)>43);
    assert.ok(plan.legs[0].some(([x,y])=>Math.abs(x)<1 && y>15.6));
    assert.equal(plan.passageEntry,undefined);
  }
});
