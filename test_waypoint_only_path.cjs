'use strict';
const test=require('node:test');
const assert=require('node:assert/strict');
const {createWaypointPlanner}=require('./web/map.js');
const {footprint}=require('./geometry.json');
const radius=Math.max(...footprint.map(p=>Math.hypot(...p)))+.055;

function partition(openingCm) {
  // A wall spanning the entire map. The goal is offset from the doorway,
  // so a straight shot from the initial pose would clip the door jamb.
  const width=240, step=.05;
  const grid={width,height:width,step,origin:[-6,-6,0],
    free:new Uint8Array(width*width).fill(1),edges:new Uint16Array(width*width)};
  for (let y=0;y<width;y++) {
    if (Math.abs(y+.5-width/2)*step*100>openingCm/2) grid.free[y*width+width/2]=0;
  }
  const planner=createWaypointPlanner();
  planner.prepare(grid);
  const q={pose:[-2,0,0],goals:[[2,.9]],footprint,radius,first:0,returnIndex:-1,
    allowPartial:true,obstacles:[],remembered:[]};
  return {planner,q};
}

function nearSide(planner,q) {
  const plan=planner.plan(q);
  assert.ok(plan.partial?.offset>0);
  assert.ok(plan.legs[0].every(([x])=>x<0));
  const stop=plan.legs[0].at(-1);
  assert.ok(stop[0]>q.pose[0]);
  assert.ok(planner.checkPivot({...q,pose:[...stop,0]}));
  return stop;
}

test('the only route can line up, traverse a 70 cm gap straight and turn beyond it',()=>{
  const {planner,q}=partition(70);
  assert.equal(planner.checkStraight(q),false);
  assert.equal(planner.checkPivot({...q,pose:[0,0,0]}),false);
  const plan=planner.plan(q);
  assert.equal(plan.partial,undefined);
  assert.deepEqual(plan.legs[0].at(-1),q.goals[0]);
  assert.ok(plan.passageEntry>0);
  const a=plan.legs[0][plan.passageEntry-1], b=plan.legs[0][plan.passageEntry];
  assert.ok(a[0]<0 && b[0]>0);
  for (const turn of [a,b]) assert.ok(planner.checkPivot({...q,pose:[...turn,0]}));
  const pose=[...a,Math.atan2(b[1]-a[1],b[0]-a[0])];
  const crossing={...q,pose,goals:[b]};
  assert.ok(planner.checkPassage(crossing));
  assert.equal(planner.checkPassage({...crossing,obstacles:[[0,0]]}),false);
  assert.ok(planner.plan({...q,allowPartial:false}).error);
  assert.ok(planner.plan({...q,exitRequired:true}).error);
});

test('a sealed partition and an undersized gap both leave a reachable near-side stop',()=>{
  for (const gap of [0,40]) {
    const {planner,q}=partition(gap);
    nearSide(planner,q);
  }
});

test('a blocked doorway permits only an approach until the original waypoint is reachable again',()=>{
  for (const gap of [70,80]) for (const key of ['obstacles','remembered']) {
    const {planner,q}=partition(gap);
    const blocked={...q,[key]:[[0,0]]};
    const stop=nearSide(planner,blocked);
    const pose=[...stop,0];
    assert.ok(planner.plan({...blocked,pose}).partial);
    const clear=planner.plan({...q,pose});
    assert.equal(clear.partial,undefined);
    assert.deepEqual(clear.legs[0].at(-1),[2,.9]);
  }
});
