'use strict';
const test=require('node:test'), assert=require('node:assert/strict');
const {createRouteController,createWaypointPlanner}=require('./web/map.js');
const layout=require('./geometry.json');
function setup(goal=[.8,0]){
  let t=10000;
  const planner=createWaypointPlanner();
  const grid={width:160,height:160,step:.025,origin:[-2,-2,0],free:new Uint8Array(25600).fill(1)};
  planner.prepare(grid);
  const c=createRouteController({now:()=>t,wallClock:()=>t,requestPlan:q=>{
    c.acceptPlan({...planner.plan(q),generation:q.generation,mapId:q.mapId});
  }});
  function update(id,{hit=false,stale=false,stop=false,reset=false,shift=0,near=false}={}){
    t+=50;
    const points=Array.from({length:60},(_,i)=>[i-30,4]);
    if(hit)points.push([0,.28]);
    const r={id:t,state:'live',meters:near ? .10 : 2};
    c.update({clock_ms:t,drive:{armed:true,online:true,level:0,rpm:[0,0],rpm_stamp_ms:t,estop:stop},
      ros:{online:true},ultrasonic:{3:r,4:r},mapping:{id,pose:[shift,0,0],odom_pose:[0,0,0],
      odom_stamp_ms:t,wheels_online:true,pose_stamp_ms:t,pose_received_ms:t,reset:{ticket:reset?2:1}},
      lidar:{id:t,stamp:(t-(stale?600:0))/1000,points}},layout);
  }
  update(1);c.setGridId(1,grid);
  c.start({level:0,voiceMove:true,goals:[goal],startPose:[0,0,0]});
  return {tick(id=1,opts){update(id,opts);return c.command()},load(id,blocked=false){
    const next=blocked?{...grid,free:new Uint8Array(grid.free.length)}:grid;
    planner.prepare(next);c.setGridId(id,next);
  }};
}
const moving=v=>Boolean(v?.some(Boolean));
for(const goal of [[.8,0],[-.8,0],[0,.8],[0,-.8]]){
  test('refresh during voice motion '+goal,()=>{
    const {tick,load}=setup(goal);
    const first=tick(),second=tick();
    assert.ok(moving(first)&&Math.hypot(...first)<Math.hypot(...second));
    for(let i=0;i<5;i++)assert.deepEqual(tick(2),second);
    load(2);assert.ok(moving(tick(2)));
  });
  test('no startup on mismatch or renewal through repeated map changes '+goal,()=>{
    const {tick,load}=setup(goal);
    assert.ok(!moving(tick(2)));load(2);
    assert.ok(moving(tick(2)));
    for(let i=0;i<7;i++)assert.ok(moving(tick(3+i)));
    assert.ok(!moving(tick(10)));assert.ok(!moving(tick(11)));
  });
}
for(const opt of ['hit','stale','stop','reset','shift','near']){
  test('refresh preserves '+opt+' stop',()=>{
    const {tick}=setup(opt==='near'?[-.8,0]:[.8,0]);
    assert.ok(moving(tick()));
    assert.ok(!moving(tick(2,{[opt]:opt==='shift' ? .06 : true})));
  });
}
test('new occupied grid immediately revokes turning',()=>{
  const {tick,load}=setup([0,.8]);
  assert.ok(moving(tick()));assert.ok(moving(tick(2)));
  load(2,true);assert.ok(!moving(tick(2)));
});
