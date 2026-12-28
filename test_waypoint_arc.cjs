'use strict';

const {test}=require('node:test');
const assert=require('node:assert/strict');
const {createRouteController,createWaypointPlanner}=require('./web/map.js');
const layout=require('./geometry.json');

// Match route_runner's grid message. The revision travels outside the grid.
function floor(yaw=0,block=null) {
  const width=260, step=.02, free=new Uint8Array(width*width).fill(1);
  const c=Math.cos(yaw),s=Math.sin(yaw);
  if (block) {
    const x=Math.floor(130+(block[0]*c+block[1]*s)/step);
    const y=Math.floor(130+(block[1]*c-block[0]*s)/step);
    free[y*width+x]=0;
  }
  return {width,height:width,step,free,origin:[2.6*(s-c),-2.6*(s+c),yaw]};
}
function fixture({level=0,goal=[1.15,0],priorHits=[],start=[0,0,0],block,returning=false,heading=0}={}) {
  let at=10000, rev=1, scan=0, query;
  const p=createWaypointPlanner();
  const c=createRouteController({now:()=>at,wallClock:()=>at,requestPlan:q=>{query=q;}});
  function load(id,obstacle) {
    rev=id;
    const g=floor(.26,obstacle);
    p.prepare(g);
    c.setGridId(id,g);
  }
  function answer() {
    if (!query) return;
    const {generation,mapId}=query;
    c.acceptPlan({...p.plan(query),generation,mapId});
    query=null;
  }
  function observe({pose=[.005,-.15,0],odom=[.005,0,0],rpm=[12,12],id=rev,
      ms=50,hit,age=30,laserAge=70,rpmAge=45,stop='',reset=false,estop=false}={}) {
    at+=ms;
    const points=Array.from({length:40},(_,i)=>[i*9,3.5,47]);
    if (hit) points.push(hit);
    c.update({clock_ms:at,ros:{online:true},ultrasonic_stop:stop,
      drive:{armed:true,online:true,estop,level,rpm,rpm_stamp_ms:at-rpmAge},
      mapping:{pose,id,pose_stamp_ms:at-30,pose_received_ms:at-10,odom_pose:odom,odom_stamp_ms:at-age,
        wheel_stamp_ms:at-45,wheel_sample_id:scan+1,wheels_online:true,reset:{ticket:1,pending:reset}},
      lidar:{id:++scan,stamp:(at-laserAge)/1000,points}},layout);
  }
  observe({pose:start,odom:[0,0,0]});
  c.start({level,goals:[goal],priorHits,loopToStart:returning,first:returning?1:0,startPose:[...goal,heading]});
  load(1,block);answer();
  function step(options) {observe(options);answer();return c.command();}
  return {c,step,load,observe,answer};
}
function moving(params) {
  const f=fixture(params);
  assert.ok(f.c.command()[0]>0);
  return f;
}
function arc(f,options) {
  const cmd=f.step(options);
  assert.equal(f.c.status().check,'verified waypoint arc',JSON.stringify([cmd,f.c.status().reason]));
  return cmd;
}

test('correct left and right without stopping, keep raw SLAM pose and both wheels forward',()=>{
  for (const sign of [1,-1]) {
    const f=moving(), pose=[.005,-sign*.15,0];
    const [v,w]=arc(f,{pose});
    assert.deepEqual(f.c.status().pose,pose);
    assert.equal(v,.58);
    assert.equal(Math.sign(w),-sign);
    assert.deepEqual([v+w*.6,v-w*.6].map(x=>Math.round(x*20)),sign===1?[11,12]:[12,11]);
    assert.ok(sign*f.c.status().correctionAngle>7);
  }
});

test('do not start an arc from a pivot, distant Home, faster level or a large/unverified change',()=>{
  const start=fixture({start:[0,-.15,0]});
  assert.equal(start.c.command()[0],0);
  for (const params of [{level:1},{level:2},{returning:true}]) assert.equal(moving(params).step()[0],0);
  for (const options of [{id:2},{rpm:[0,0]},{rpm:[-1,2]},{rpmAge:400},{age:210},{laserAge:380},
    {stop:'Front center'},{odom:null},{odom:[.1,0,0]},{ms:360},{pose:[.005,-.15,-.08]},
    {pose:[-.18,-.14,0]},{pose:[.005,-.21,0]}]) {
    assert.equal(moving().step(options)[0],0,JSON.stringify(options));
  }
  assert.equal(moving().step({reset:true}),null);
  assert.equal(moving().step({estop:true}),null);
});

test('cover the bow, padded rear and braking reserve, rotated grid edges, memory and both frames',()=>{
  const p=createWaypointPlanner(), clear=(hits=[],memory=[])=>p.arcClear([0,0],[1.1,0],.60,hits,memory);
  for (const yaw of [0,.26,-.76]) {
    p.prepare(floor(yaw),true);
    assert.ok(clear());
    assert.ok(!clear([[.50,.59]]));
    assert.ok(!clear([],[[-.61,0,.02]]));
    assert.ok(!clear([[1.69,0]]));
    assert.ok(!clear([[NaN,0]]));
    assert.ok(!p.arcClear([2.5,0],[3,0],.6,[],[]));
    p.prepare(floor(yaw,[.5,.599]),true);
    assert.ok(!clear());
  }
  // Outside a corrected-only corridor. The previous map frame still matters.
  for (const config of [{priorHits:[[.60,.64]]},{block:[.60,.64]}])
    assert.equal(moving(config).step()[0],0);
});

test('a hazard, reversed wheel, lost data or another jump revokes a running arc immediately',()=>{
  for (const options of [{hit:[0,.3,47]},{hit:[300,.57,47]},{rpm:[2,-1]},{age:300},
      {stop:'Front center'},{laserAge:490},{pose:[.01,-.09,0]},{id:2,pose:[.01,-.13,0]}]) {
    const f=moving();arc(f);
    assert.deepEqual(f.step(options),[0,0],JSON.stringify(options));
    assert.notEqual(f.c.status().check,'verified waypoint arc');
  }
  const f=moving();arc(f);
  assert.equal(f.step({estop:true}),null);
});

test('grid handoff only continues a stable arc briefly, checks replacement cells immediately',()=>{
  const f=moving();arc(f);
  for (let i=0;i<5;i++) arc(f,{id:2});
  assert.deepEqual(f.step({id:2}),[0,0]);
  for (const block of [null,[.60,.62]]) {
    const g=moving();arc(g);arc(g,{id:2});
    g.load(2,block);
    if (block) assert.deepEqual(g.step(),[0,0]);
    else arc(g);
  }
});

test('the distance and frame-change budgets cover the entire grid handoff',()=>{
  for (const drift of [false,true]) {
    const f=moving();arc(f);
    for (let k=1;k<=3;k++) {
      const x=.005+(drift ? .005 : .012)*k;
      const sample={id:2,pose:[x,-.15+(drift ? .004 : 0)*k,0],odom:[x,0,0]};
      if (k<3) arc(f,sample);
      else assert.deepEqual(f.step(sample),[0,0]);
    }
  }
});

test('a corrected pose never counts as wheel progress, stall still ends the route',()=>{
  const f=moving();arc(f);
  for (let i=1;i<=26 && f.c.status().running;i++) f.step({pose:[.005+.002*i,-.15,0]});
  assert.equal(f.c.status().running,false);
  assert.match(f.c.status().reason,/did not advance/);
});

test('closed loop through replans and repeated grid deliveries reaches waypoint without a pivot',()=>{
  const f=moving();
  let x=.005,y=-.15,h=0,rpm=[12,12],id=1,curves=0;
  for (let n=0;n<300;n++) {
    if (n%24===16) id++;
    if (n%24===19) f.load(id);
    const cmd=f.step({pose:[x,y,h],odom:[x,y+.15,h],rpm,id});
    if (!cmd) break;
    const [v,w]=cmd;
    if (f.c.status().check==='verified waypoint arc') curves++;
    rpm=[v+w*.6,v-w*.6].map(z=>Math.round(20*z));
    assert.ok(rpm.every(z=>z>0),JSON.stringify([n,cmd,f.c.status().reason]));
    const meters=.05*2*Math.PI*layout.wheel_radius_m/60;
    const ds=(rpm[0]+rpm[1])*meters/2,dh=(rpm[1]-rpm[0])*meters/layout.wheel_track_m;
    x+=ds*Math.cos(h+dh/2);y+=ds*Math.sin(h+dh/2);h+=dh;
  }
  assert.ok(curves>100);
  assert.ok(Math.hypot(1.15-x,y)<.15);
  assert.match(f.c.status().reason,/Arrived/);
});

function nearHome(sign=1,options={}) {
  const goal=[.3086,.0119*sign];
  return moving({returning:true,goal,heading:.044*sign,...options});
}
function shiftHome(sign=1) {
  return {pose:[.005,-sign*.0059,0],odom:[.005,0,0]};
}
test('a small miss on the return leg steers toward Home independently of the parking heading',()=>{
  for (const sign of [1,-1]) {
    const f=moving({returning:true,goal:[.65,sign*.0178],heading:sign*2.88});
    const moved={pose:[.01,-sign*.0143,0],odom:[.01,0,0],ms:30};
    for (let i=0;i<3;i++) assert.deepEqual(f.step({...moved,id:2}),[0,0]);
    f.load(2);
    const [v,w]=f.step(moved);
    assert.ok(v>Math.abs(w) && Math.sign(w)===-sign);
    assert.equal(f.c.status().check,'verified return arc');
    // Continue through the old pivot threshold and release at half the threshold.
    for(const yaw of [.012,.03]) {
      const cmd=f.step({pose:[.01,-sign*.0143,sign*yaw],odom:[.01,0,sign*yaw]});
      assert.ok(cmd[0]>0);
      assert.equal(f.c.status().check==='verified return arc',yaw<.025);
    }
  }
});
test('a return arc requires current sweep clearance and positive wheel feedback',()=>{
  for(const bad of [{hit:[0,.36,47]},{rpm:[0,0]},{age:410},{stop:'front left'},{obstacle:true}]){
    const f=moving({returning:true,goal:[.65,.0178],heading:2.88});
    if(bad.obstacle) f.load(2,[.24,0]);
    const cmd=f.step({pose:[.01,-.0143,0],odom:[.01,0,0],...bad});
    assert.ok(!cmd || !cmd[0],JSON.stringify([cmd,bad]));
    assert.notEqual(f.c.status().check,'verified return arc');
  }
});
test('the near return uses a checked straight projection when the parking direction is still far away',()=>{
  for(const [along,before,after] of [[.12,.0032,.0094],[.065,.0139,.0201]]){
    const f=moving({returning:true,goal:[along,before],heading:1.1});
    const [v,w]=f.step({pose:[.001,before-after,0],odom:[.001,0,0],rpm:[5,5]});
    assert.ok(v>0 && w===0);
    assert.equal(f.c.status().check,'verified approach to start');
    assert.deepEqual(f.step({pose:[.002,before-after,0],odom:[.002,0,0],rpm:[5,5],hit:[0,.3,47]}),[0,0]);
  }
});
test('near Home the recorded 3.35 degree correction keeps both wheels rolling on either side',()=>{
  for (const sign of [-1,1]) {
    const f=nearHome(sign);
    const [v,w]=f.step(shiftHome(sign));
    assert.equal(f.c.status().check,'verified home approach');
    assert.deepEqual([v+.6*w,v-.6*w].map(x=>Math.round(20*x)),sign===1?[11,12]:[12,11]);
    assert.ok(Math.abs(w)<=.075);
    assert.ok(f.c.status().running);
  }
  const [v,w]=nearHome(1,{heading:-.04}).step(shiftHome());
  assert.ok(v>0);assert.equal(w,0);
});
test('no rolling Home entry with a large miss, bad heading, stale data, obstruction or mismatch',()=>{
  for (const [params,options] of [
    [{heading:.095},{}],[{level:1},{}],[{block:[.51,.46]},{}],
    [{priorHits:[[.48,.51]]},{}],[{},{rpm:[0,0]}],[{},{pose:[.005,-.019,0]}],
    [{},{hit:[0,.30,47]}],[{},{age:380}],[{},{id:2}],[{},{stop:'front left'}]
  ]) {
    const f=nearHome(1,params), cmd=f.step({...shiftHome(),...options});
    assert.equal(cmd[0],0,JSON.stringify([params,options,cmd]));
  }
});
test('live brake, drift, stale feedback, changed grid, reset and E-stop revoke a Home approach',()=>{
  for(const option of [{hit:[0,.34,47]},{pose:[.01,-.06,0]},{laserAge:460},
      {id:2,blocked:true},{rpmAge:330},{reset:true},{estop:true}]) {
    const f=nearHome();assert.ok(f.step(shiftHome())[0]>0);
    if (option.blocked) f.load(2,[.52,-.47]);
    const cmd=f.step({...shiftHome(),...option});
    assert.ok(cmd===null || cmd.every(n=>n===0),JSON.stringify([option,cmd]));
  }
});
test('the Slow loop only finishes after reaching and settling inside both original tolerances',()=>{
  const f=nearHome();let x=.005,y=-.0059,h=0,cmd=f.step(shiftHome()),ticks=0,settle=0;
  for(;ticks<170 && cmd;ticks++){
    const [v,w]=cmd;
    assert.ok(v>0 || (!w && f.c.status().reason==='Settling at start'));
    if (!v) settle++;
    const rpm=[v+.6*w,v-.6*w].map(n=>Math.round(20*n));
    const k=.05*2*Math.PI*layout.wheel_radius_m/60;
    const ds=(rpm[0]+rpm[1])*k/2,dh=(rpm[1]-rpm[0])*k/layout.wheel_track_m;
    x+=ds*Math.cos(h+dh/2);y+=ds*Math.sin(h+dh/2);h+=dh;
    cmd=f.step({pose:[x,y,h],odom:[x,y+.0059,h],rpm});
  }
  assert.ok(settle>=4 && Math.hypot(.3086-x,.0119-y)<=.05 && Math.abs(.044-h)<=Math.PI/36);
  assert.equal(f.c.status().reason,'Returned to start');
});

test('a map correction ramps steering, freezes the ramp on grid handoff and brakes on a hit',()=>{
  const f=moving();
  const first=arc(f,{ms:25});
  assert.ok(first[1]<0 && Math.abs(first[1])<=.0125);
  const next=arc(f,{ms:25});
  assert.ok(Math.abs(next[1])>Math.abs(first[1]) && Math.abs(next[1])<=.025);
  const held=arc(f,{id:2,ms:25});
  assert.equal(held[1],next[1]);
  assert.deepEqual(f.step({id:2,ms:25,hit:[0,.26,47]}),[0,0]);
});
