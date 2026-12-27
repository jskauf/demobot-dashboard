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
    const echo=typeof sonar==='object'?sonar:{state:'live',meters:sonar};
    ctrl.update({clock_ms:t,drive:{armed:true,online:true,level:0,rpm:[0,0]},ros:{online:true},
      mapping:{id:1,pose:[x,0,yaw],wheels_online:true,pose_stamp_ms:t,pose_received_ms:t,reset:{ticket:1}},
      ultrasonic:{3:{id:t,...echo},4:{id:t,...(echo.left ?? echo)}},lidar:{id:t,stamp:t/1000,points}},layout);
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

test('fresh far readings allow reverse, no echo expires',()=>{
  const echo={state:'live',meters:1};
  const tick=run(-1,echo);
  assert.ok(tick()[0][0]<0);
  Object.assign(echo,{state:'out_of_range',limit:'far',meters:null,raw_um:7941068});
  assert.ok(tick()[0][0]<0);
  Object.assign(echo,{state:'live',meters:1});
  assert.ok(tick()[0][0]<0);
  Object.assign(echo,{state:'no_echo',meters:null});
  for(let i=0;i<9;i++)assert.deepEqual(tick()[0],[0,0]);
  echo.state='live';echo.meters=1;
  assert.equal(tick()[0],null);
});

test('rear clearance accounts for sensor offset, yaw and stopping travel',()=>{
  const echo={state:'live',meters:.30};
  const tick=run(-1,echo);
  tick();
  const cmd=tick()[0];
  assert.ok(cmd[0]<0 && Math.abs(cmd[0])<.35);
  const remaining=.30*Math.SQRT1_2-.062-Math.abs(cmd[0])*20*2*Math.PI*.085/60*1.9;
  assert.ok(remaining>=.10);
  echo.meters=.225;
  assert.equal(tick()[0],null);
  assert.equal(run(-1,.1)()[0],null);
});
test('an unchanged rear packet expires even while telemetry advances',()=>{
  const tick=run(-1,{state:'live',meters:1,id:7});
  for(let i=0;i<10;i++) assert.ok(tick(-.005*i)[0][0]<0);
  assert.equal(tick(-.05)[0],null);
});
test('both far sensors must refresh after startup, then allow reverse',()=>{
  const echo={state:'out_of_range',limit:'far',meters:null,raw_um:7941068,id:1};
  const tick=run(-1,echo);
  for(let i=0;i<7;i++)assert.deepEqual(tick()[0],[0,0]);
  for(let i=0;i<25;i++){
    echo.id=2+Math.floor(i/7);
    assert.ok(tick(-.005*i)[0][0]<0);
  }
  echo.left={state:'unavailable',reason:'i2c',meters:null};
  assert.equal(tick(-.13)[0],null);
});
test('far never overrides close opposite side or permits invalid data',()=>{
  for(const left of [{state:'live',meters:.10},{state:'out_of_range',limit:'near',meters:null},
    ...[undefined,0,4500000,0xffffff].map(raw_um=>({state:'out_of_range',limit:'far',meters:null,raw_um}))]){
    const echo={state:'out_of_range',limit:'far',meters:null,raw_um:7941068};
    const tick=run(-1,echo);
    tick();assert.ok(tick()[0][0]<0);
    echo.left=left;
    assert.equal(tick()[0],null);
  }
});
test('two far polls on one side do not interrupt reverse',()=>{
  const echo={id:1,state:'live',meters:1.48,left:{state:'live',meters:3.41}};
  const tick=run(-1,echo);
  assert.ok(tick()[0][0]<0);
  Object.assign(echo,{state:'out_of_range',meters:null,limit:'far',raw_um:7941068});
  for(const id of [2,3]){
    echo.id=id;
    for(let i=0;i<7;i++)assert.ok(tick(-.005*((id-2)*7+i+1))[0][0]<0);
  }
  Object.assign(echo,{id:4,state:'live',meters:1.5,limit:undefined});
  assert.ok(tick(-.075)[0][0]<0);
});
test('cached far packets expire and invalid updates cannot restart reverse',()=>{
  for(const change of [{id:3},{id:4,state:'live',meters:1},{id:5,limit:'near'},{id:5,state:'unavailable'}]){
    const echo={state:'out_of_range',limit:'far',meters:null,raw_um:7941068,id:4};
    const tick=run(-1,echo);
    assert.deepEqual(tick()[0],[0,0]);
    Object.assign(echo,change);
    assert.equal(tick()[0],null);
  }
  const tick=run(-1,{state:'out_of_range',limit:'far',meters:null,raw_um:7941068,id:7});
  for(let i=0;i<9;i++)assert.deepEqual(tick()[0],[0,0]);
  assert.equal(tick()[0],null);
});
test('a continuing no echo on one side times out despite far on the other',()=>{
  const echo={state:'no_echo',meters:null};
  const tick=run(-1,echo);
  tick();
  echo.left={state:'out_of_range',limit:'far',meters:null,raw_um:7941068};
  for(let i=0;i<8;i++)assert.deepEqual(tick()[0],[0,0]);
  assert.equal(tick()[0],null);
});
test('a far stream that freezes during reverse stops on stale data',()=>{
  const echo={id:1,state:'out_of_range',limit:'far',meters:null,raw_um:7941068};
  const tick=run(-1,echo);
  tick();echo.id=2;
  for(let i=0;i<10;i++)assert.ok(tick(-.005*i)[0][0]<0);
  const [cmd,reason]=tick(-.05);
  assert.equal(cmd,null);assert.match(reason,/stale/);
});
