'use strict';
const {test}=require('node:test'), assert=require('node:assert/strict');
const {createRouteController,createWaypointPlanner}=require('./web/map.js');
const layout=require('./geometry.json');
function run(sign, sonar=1, obstacle=false) {
  const planner=createWaypointPlanner();
  const grid={width:200,height:200,step:.025,origin:[-2.5,-2.5,0],free:new Uint8Array(40000).fill(1)};
  planner.prepare(grid);
  let t=10000;
  const ctrl=createRouteController({now:()=>t,wallClock:()=>t,requestPlan:q=>{
    ctrl.acceptPlan({...planner.plan(q),generation:q.generation,mapId:q.mapId});
  }});
  function update(x=0,yaw=0) {
    t+=100;
    const points=Array.from({length:60},(_,i)=>[i-30,4]);
    if(obstacle)points.push([160,.61]);
    const echo={state:'live',meters:sonar};
    ctrl.update({clock_ms:t,drive:{armed:true,online:true,level:0,rpm:[0,0]},ros:{online:true},
      mapping:{id:1,pose:[x,0,yaw],wheels_online:true,pose_stamp_ms:t,pose_received_ms:t,reset:{ticket:1}},
      ultrasonic:{3:echo,4:echo},lidar:{id:t,stamp:t/1000,points}},layout);
  }
  update();ctrl.setGridId(1,grid);
  ctrl.start({level:0,voiceMove:true,goals:[[sign*.6096,0]],startPose:[0,0,0]});
  return (x,yaw)=>{update(x,yaw);return [ctrl.command(),ctrl.status().reason]};
}
for (const sign of [-1,1]) test('voice axis sign '+sign+' from start through arrival',()=>{
  const tick=run(sign);
  for(let i=0;i<55;i++){
    const [cmd,msg]=tick(sign*i*.01,.015);
    assert.ok(cmd && sign*cmd[0]>0 && cmd[1]===0,msg);
  }
  assert.equal(tick(sign*.59)[0],null);
});
test('no reverse on missing or short rear clearance, heading error or rear LiDAR hit',()=>{
  for(const tick of [run(-1,NaN),run(-1,.15),run(-1,1,true)])assert.ok(!tick()[0]?.some(Boolean));
  assert.ok(!run(-1)(0,.16)[0]?.some(Boolean));
});
test('reverse stall watchdog still trips',()=>{
  const tick=run(-1);let state;
  for(let i=0;i<18;i++)state=tick();
  assert.match(state[1],/did not advance/);
});
