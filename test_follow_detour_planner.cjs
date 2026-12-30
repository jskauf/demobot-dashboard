'use strict';
const test = require('node:test');
const assert = require('node:assert/strict');
const {createWaypointPlanner} = require('./web/map.js');
const {footprint} = require('./geometry.json');
const radius = Math.max(...footprint.map(p=>Math.hypot(...p)))+.055;
const request = {directOnly:true,tracking:true,tag:true,radius,footprint,pose:[0,0,0],
  allowApproach:true,advance:.85,aim:0,error:0,obstacles:[],remembered:[]};
const pursuit = {target:[3,0],trail:[],spacing:1.121};
function prepare(cells=[],rotation=0,step=.02) {
  const width=Math.ceil(4/step), n=width*width;
  const free=new Uint8Array(n).fill(1), unknown=new Uint16Array(n);
  for(const [x,y,u] of cells) {
    const i=Math.floor((x+2)/step)+width*Math.floor((y+2)/step);
    free[i]=0;
    unknown[i]=Number(!!u);
  }
  const planner=createWaypointPlanner();
  const c=Math.cos(rotation), s=Math.sin(rotation);
  planner.prepare({width,height:width,step,free,unknown,origin:[2*(s-c),-2*(c+s),rotation]},true);
  return (extra={},guide=pursuit)=>planner.plan({...request,pursuit:guide,...extra});
}
test('a forward-only tagged sweep bends around live, remembered and mapped obstructions',()=>{
  for(const sign of [-1,1]) for (const source of ['obstacles','remembered','map','unknown']) {
    const hit=[1.1,sign*.15,0,'LiDAR'];
    const map=source==='map'||source==='unknown';
    const run=prepare(map ? [[...hit.slice(0,2),source==='unknown']] : []);
    const extra=map ? {} : {[source]:[hit]};
    const r=run(extra), {detour,...grant}=r.followStep;
    assert.equal(detour?.source,'route',source);
    assert.equal(detour.aim,-sign);
    assert.ok(Math.abs(detour.error)<=.30 && detour.error*sign<0);
    assert.equal(grant.kind,'track');
    assert.deepEqual(grant,run(extra,null).followStep);
    assert.deepEqual(detour.target,pursuit.target);
    assert.ok(detour.point[0]>0 && Math.hypot(...detour.point)<=1.401);
  }
});
test('prefer the recent bend, recheck every lane, then resume direct tracking',()=>{
  const guide={...pursuit,trail:[[-.45,.1],[.9,.2],[2.54,.1]]};
  const run=prepare();
  const advice=run({},guide).followStep.detour;
  assert.equal(advice.source,'trail');
  assert.deepEqual(advice.point,[.9,.2]);
  assert.equal(advice.aim,1);
  const obstacle=[.88,.17,0,'LiDAR'];
  assert.notEqual(run({remembered:[obstacle]},guide).followStep.detour?.source,'trail');
  assert.equal(run().followStep.detour,undefined);
  assert.equal(run({},{...pursuit,trail:[[.3,-1.4],[-1,0],[1.9,.3]]}).followStep.detour,undefined);
});
test('lateral preference is stable on a symmetric obstacle and respects rotated crops',()=>{
  for (const sign of [-1,1]) {
    const r=prepare([[1.32,0]],Math.PI/2)({pose:[0,0,Math.PI/2]}, {...pursuit,target:[0,3],side:sign});
    assert.equal(r.followStep.detour.side,sign);
    assert.equal(r.followStep.detour.aim,sign);
    assert.ok(r.followStep.detour.point[1]>0 && r.followStep.detour.point[0]*sign<0);
  }
});
test('no heading advice without a fresh approach grant or a clear forward corridor',()=>{
  const hit=[1.1,.15,0,'LiDAR'];
  const run=prepare();
  for (const extra of [{tracking:false},{tag:false},{allowApproach:false},{advance:0},
    {error:.6},{obstacles:[[.22,0,0,'LiDAR']]},{pursuit:{...pursuit,target:[1.25,0]}}]) {
    const current={obstacles:[hit],...extra};
    assert.deepEqual(run(current),run({...current,pursuit:null}));
  }
  const wall=prepare(Array.from({length:160},(_,i)=>[.95,i*.02-1.6]));
  assert.equal(wall().followStep.detour,undefined);
  assert.equal(run({obstacles:[[.75,0,0,'LiDAR']]}).followStep.detour,undefined);
});
test('a shifting crop boundary cannot manufacture a bend on a clear lane',()=>{
  for (const step of [.01,.02,.03,.05]) {
    const run=prepare([],0,step);
    for (const x of [.46,.50,.65]) {
      const pose=[x,0,0];
      assert.equal(run({pose}).followStep.detour,undefined);
      const badInputs=[{target:[NaN,0]},{target:[.95,0]},{spacing:NaN},{spacing:-1}];
      for (const bad of badInputs)
        assert.equal(run({pose,obstacles:[[x+1,.17,0]]},{...pursuit,...bad}).followStep.detour,undefined);
    }
  }
});
test('constrained sweep keeps its normal steering and does not adopt a bend',()=>{
  const run=prepare(), extra={obstacles:[[0,.62,0],[1.2,0,0]]};
  const path=run(extra);
  assert.equal(path.followStep.kind,'track');
  assert.equal(path.followStep.limited,true);
  assert.equal(path.followStep.detour,undefined);
  assert.deepEqual(path,run(extra,null));
});
