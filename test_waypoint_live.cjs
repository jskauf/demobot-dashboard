'use strict';
const test = require('node:test');
const assert = require('node:assert/strict');
const {createRouteController,createWaypointPlanner} = require('./web/map.js');
const layout = require('./geometry.json');

function fan(distance=3, angle=0) {
  return Array.from({length:61},(_,i)=>[(angle+i-30+360)%360,i===30?distance:3,47]);
}
function setup({initial=fan(),priorHits=[],voiceMove=false,goal=[1,0]}={}) {
  let t=10000,id=0,plan;
  const c=createRouteController({now:()=>t,wallClock:()=>t,requestPlan:p=>{plan=p;}});
  const grid={width:200,height:200,step:.02,origin:[-2,-2,0],free:new Uint8Array(40000).fill(1)};
  const planner=createWaypointPlanner();
  planner.prepare(grid);
  function tick(points=fan(),{pose=[0,0,0],rpm=[0,0],scan,age=60,ms=100,rpmAge=20,poseAge=35,stamp}={}) {
    t+=ms;
    c.update({clock_ms:t,ros:{online:true},
      drive:{level:0,armed:true,online:true,rpm,rpm_stamp_ms:t-rpmAge},
      mapping:{id:1,reset:{ticket:1},wheels_online:true,pose,pose_stamp_ms:t-poseAge,pose_received_ms:t-20},
      lidar:{id:scan??++id,stamp:stamp??(t-age)/1000,points}},layout);
    return c.nearbyReturns();
  }
  function answer() {
    assert.ok(plan);
    c.acceptPlan({...planner.plan(plan),mapId:plan.mapId,generation:plan.generation});
    plan=null;
  }
  tick(initial);
  c.start({goals:[goal],level:0,priorHits,voiceMove,startPose:[0,0,0]});
  c.setGridId(1,grid);
  return {tick,c,answer,grid,request:()=>plan};
}
const isNear=hits=>hits.some(([x,y])=>Math.abs(x-.361)<1e-6 && Math.abs(y+.009)<1e-6);

function crossingFixture() {
  let t=10000, id=0, request, gridId=1;
  const c=createRouteController({now:()=>t,wallClock:()=>t,requestPlan:q=>{request=q}});
  const grid={width:500,height:500,origin:[-5,-5,0],step:.02,free:new Uint8Array(250000).fill(1)};
  const goal=[3,0], long=[[0,-2],[3,-2],goal];
  function tick({x=0,points=fan(),repeat=false,estop=false,rpm=0,registered=true,revision=false}={}) {
    t+=100;
    if (!repeat) id++;
    if (revision) gridId++;
    const pose=[x,0,0];
    c.update({clock_ms:t,ros:{online:true},drive:{armed:true,online:true,level:0,estop,
      rpm:[rpm,rpm],rpm_stamp_ms:t-12},mapping:{id:gridId,pose,reset:{ticket:1},wheels_online:true,
      pose_stamp_ms:t-30,pose_received_ms:t-10,odom_stamp_ms:t-30,odom_pose:pose},
      lidar:{stamp:(t-50)/1000,id,period:.1,timed:registered,scan_odom:pose,scan_ticket:1,points}},layout);
    c.setGridId(gridId,grid);
  }
  function plan(leg,options={}) {
    if (!request) return;
    c.acceptPlan({generation:request.generation,mapId:request.mapId,legs:[leg],
      straight:[leg.length===1],pivotOrigin:[0,0],...options});
    request=null;
  }
  tick();
  c.start({goals:[goal],level:0});
  plan([goal]);
  assert.ok(c.command()[0]>0);
  tick(); // The next scan is due for a 200 ms waypoint replan.
  return {c,goal,long,tick,plan};
}

test('a crossing brakes before a big diversion and needs two fresh short plans to resume',()=>{
  const {c,goal,long,tick,plan}=crossingFixture();
  for (let i=0;i<10;i++) {
    tick({revision:i===4,points:fan(1.7)});
    plan(long);
    assert.deepEqual(c.status().legs,[],'do not publish a provisional diversion');
    assert.deepEqual(c.command(),[0,0]);
  }
  assert.match(c.status().reason,/crossing/);
  tick({revision:true});plan([goal]);
  assert.deepEqual(c.command(),[0,0]);
  assert.deepEqual(c.status().legs,[]);
  tick();tick();plan([goal]);
  assert.ok(c.command()[0]>0);
  assert.deepEqual(c.status().legs,[[goal]]);
  assert.deepEqual(c.status().goals,[goal]);
});

test('a sustained blockage permits a checked detour then switches back to a freshly planned shorter route',()=>{
  const {c,goal,long,tick,plan}=crossingFixture();
  for(let i=0;i<36;i++) {
    tick({points:fan(1.7)});plan(long);
    assert.deepEqual(c.command(),[0,0]);
  }
  tick();tick({points:fan(1.7)});plan(long);
  assert.ok(c.command()[1]);
  assert.deepEqual(c.status().legs,[long]);
  tick();tick();plan([goal]);
  assert.ok(c.command()[0]>0);
});

test('opposing diversions cannot accumulate votes or reverse an approved turn',()=>{
  const {c,goal,long,tick,plan}=crossingFixture();
  const opposite=[[0,2],[3,2],goal];
  for(let i=0;i<50;i++) {
    tick({points:fan(1.7)});plan(i%4===0?long:opposite);
    assert.deepEqual(c.command(),[0,0]);
    assert.deepEqual(c.status().legs,[]);
  }
  for(let i=0;i<40;i++) {
    tick({points:fan(1.7)});plan(long);
    c.command();
  }
  assert.deepEqual(c.status().legs,[long]);
  tick();tick();plan(opposite);
  assert.deepEqual(c.command(),[0,0]);
  assert.deepEqual(c.status().legs,[]);
});

test('a proposed straight exit must not latch exit mode during a crossing',()=>{
  const {c,goal,tick,plan}=crossingFixture();
  for(let i=0;i<10;i++) {
    tick({points:fan(1.7)});
    plan([[5,0],goal],{straight:[true],pivotOrigin:null});
    assert.deepEqual(c.command(),[0,0]);
    assert.deepEqual(c.status().legs,[]);
    assert.match(c.status().reason,/checking for a crossing/);
  }
  tick();tick();plan([goal]);
  assert.deepEqual(c.command(),[0,0]);
  tick();tick();plan([goal]);
  assert.ok(c.command()[0]>0);
});

test('the short reference survives a temporary loss of all paths while parked',()=>{
  const {c,long,tick,plan}=crossingFixture();
  for(let i=0;i<20;i++) {
    tick();plan([],{error:'No path',legs:[]});
    assert.deepEqual(c.command(),[0,0]);
  }
  tick();tick();plan(long);
  assert.deepEqual(c.status().legs,[]);
  assert.deepEqual(c.command(),[0,0]);
});

test('a short-looking partial stop cannot release an unconfirmed diversion',()=>{
  const {c,goal,long,tick,plan}=crossingFixture();
  tick();plan(long);assert.deepEqual(c.command(),[0,0]);
  for(let i=0;i<6;i++) {
    tick();plan([[2.5,0]],{partial:{offset:.5}});
    assert.deepEqual(c.command(),[0,0]);
    assert.deepEqual(c.status().legs,[]);
  }
  for(let i=0;i<4;i++) {tick();plan([goal]);}
  assert.ok(c.command()[0]>0);
});

test('neither timeout nor replayed scans authorize a detour, Stop still wins',()=>{
  const {c,long,tick,plan}=crossingFixture();
  for (let i=0;i<42;i++) {
    tick({repeat:i>1});plan(long);
    assert.deepEqual(c.command(),[0,0]);
  }
  tick({estop:true});
  assert.equal(c.command(),null);
  assert.equal(c.status().running,false);
});

test('moving clearance needs matched odometry, clear independent rays and no intervening hit',()=>{
  for(const kind of ['clear','occluded','untimed','repeat','invalid','still there']) {
    const {c,tick}=crossingFixture();
    tick({points:fan(.31)});
    for(let i=1;i<=6;i++) {
      const points=kind==='occluded'?fan(3,61):kind==='still there'?fan(.31):fan();
      if (kind==='invalid') points[30][2]=0;
      tick({x:i*.01,rpm:12,registered:kind!=='untimed',repeat:kind==='repeat',points});
      if (i<3) assert.ok(c.nearbyReturns().length,kind);
    }
    assert.equal(c.nearbyReturns().length===0,kind==='clear',kind);
  }
});

test('a sparse fan edge needs direct evidence through the old point, away from braking range',()=>{
  for (const kind of ['clear','near','unseen','invalid','no odometry','blocked','wide','blind center']) {
    const {c,tick}=crossingFixture();
    const range=kind==='near' ? .60 : .909;
    tick({points:fan(range)});
    const remembered=()=>c.occupancy().remembered.some(p=>Math.abs(p[0]-range-layout.lidar.x)<.005);
    assert.ok(remembered());
    for(let i=1;i<=8;i++) {
      // Leave a sampling gap only at the outside of the safety margin.
      const points=fan().filter(([a])=>!(a>3 && a<(kind==='wide'?15:9)) &&
        !(kind==='blind center' && a===0));
      if (kind==='invalid') points.find(p=>p[0]===0)[2]=0;
      if (kind==='blocked') points.find(p=>p[0]===0)[1]=.5;
      tick({x:i*.002,rpm:4,registered:kind!=='no odometry',
        points:kind==='unseen'?fan(3,100):points});
      if(i<7)assert.ok(remembered(),kind);
    }
    assert.equal(remembered(),kind!=='clear',kind);
  }
});

test('capture a fleeting waypoint hazard between requests, even while a plan is pending',()=>{
  const f=setup();
  const old=f.request();
  assert.ok(isNear(f.tick(fan(.31))));
  assert.ok(isNear(f.tick()));
  assert.equal(f.request(),old);
  f.answer();
  assert.deepEqual(f.c.command(),[0,0]);
  assert.match(f.c.status().reason,/checking obstacle/);
  assert.ok(isNear(f.tick()));
  assert.ok(isNear(f.request().remembered));
  assert.deepEqual(f.c.command(),[0,0]);
  assert.deepEqual(f.tick(),[]);
  assert.ok(f.c.command()[0]>0);
});

test('a fresh front return still brakes immediately and its padded detour expires only after clear rays',()=>{
  const f=setup();
  f.answer();
  assert.ok(f.c.command()[0]>0);
  f.tick(fan(.31));
  assert.deepEqual(f.c.command(),[0,0]);
  assert.match(f.c.status().reason,/Obstacle ahead/);
  assert.ok(isNear(f.tick()));
  assert.ok(f.request().remembered.some(p=>p[2]>=.42));
  assert.ok(isNear(f.tick()));
  assert.deepEqual(f.tick(),[]);
});

test('repeats and stale observations cannot produce a clear lane',()=>{
  for (const options of [{rpm:[1,1]},{rpmAge:400},{age:260},{poseAge:400},{pose:[0,.05,0]}]) {
    const f=setup({initial:fan(.31)});
    assert.ok(isNear(f.tick()));
    assert.ok(isNear(f.tick()));
    assert.ok(isNear(f.tick(fan(),options)));
    assert.ok(isNear(f.tick()));
    assert.ok(isNear(f.tick()));
  }
  const f=setup({initial:fan(.31)});
  f.tick();
  for(let i=0;i<4;i++) assert.ok(isNear(f.tick(fan(),{ms:10,scan:2})));
  assert.ok(isNear(f.tick(fan(),{ms:60})));
  assert.deepEqual(f.tick(),[]);
});

test('blind or invalid beams never age out a local hit, including after the old timeout',()=>{
  for (const pts of [
    [],fan(3,40),fan(3).filter(([angle])=>angle!==0),fan(.21),
    fan().map(([a,d,q])=>[a,d,a===3?0:q]),
    fan().map(([a,d,q])=>[a,d,a===3?undefined:q]),
    fan().map(([a,d,q])=>[a,a===1?Infinity:d,q])
  ]) {
    const f=setup({initial:fan(.31)});
    for (let i=0;i<66;i++) assert.ok(isNear(f.tick(pts)));
  }
  const masked=setup({initial:fan(.31,73)});
  const [hit]=masked.c.nearbyReturns();
  assert.ok(hit);
  for(let i=0;i<66;i++) assert.deepEqual(masked.tick(fan(3,73)),[hit]);
});

test('clearing a local cell cannot clear an occupied grid, supplied prior, or voice history',()=>{
  const f=setup({initial:fan(.31),priorHits:[[.361,-.009]]});
  f.grid.free[100*200+118]=0;
  for(let i=0;i<5;i++) f.tick();
  assert.deepEqual(f.c.nearbyReturns(),[[.361,-.009]]);
  assert.equal(f.grid.free[100*200+118],0);
  const voice=setup({initial:fan(.31),voiceMove:true});
  for(let i=0;i<5;i++) assert.ok(isNear(voice.tick()));
});

test('retire distant cells after leaving the rolling window and the original reserve',()=>{
  const f=setup({initial:fan(.31)});
  f.answer();
  for(const x of [-.3,-.6,-.9,-1.2]) f.tick(fan(3,60),{pose:[x,0,0],rpm:[-6,-6]});
  assert.ok(isNear(f.request().remembered));
  f.answer();
  f.tick(fan(3,60),{pose:[-1.2,0,0],ms:5900});
  assert.deepEqual(f.request().remembered,[]);
});

test('only complementary fresh, stationary, registered sweeps close small sampling gaps',()=>{
  for (const kind of ['complementary','fixed','wide','invalid','near','moving','ticket','untimed']) {
    let t=10000,id=0;
    const c=createRouteController({now:()=>t,wallClock:()=>t,requestPlan:()=>{}});
    function scan(points) {
      t+=100;
      const pose=[0,0,0];
      c.update({clock_ms:t,ros:{online:true},drive:{level:0,armed:true,online:true,rpm:kind==='moving'?[1,1]:[0,0],rpm_stamp_ms:t-10},
        mapping:{id:1,reset:{ticket:1},wheels_online:true,pose,odom_pose:pose,odom_stamp_ms:t-30,pose_stamp_ms:t-30,pose_received_ms:t-10},
        lidar:{id:++id,stamp:(t-50)/1000,points,period:.1,timed:kind!=='untimed',scan_odom:pose,scan_ticket:kind==='ticket'?2:1}},layout);
    }
    scan(fan());
    c.start({goals:[[1,0]],level:0,first:0});
    scan(fan(.31));
    for (let i=0;i<8;i++) {
      const gap=kind==='fixed'?0:i%3-1;
      const points=fan().filter(([a])=>Math.abs((a+180)%360-180-gap)>(kind==='wide'?3:0));
      if(kind==='invalid')points.push([4,3,0]);
      if(kind==='near')points.push([3,.2,40]);
      scan(points);
      if(i<2)assert.ok(isNear(c.nearbyReturns()));
    }
    assert.equal(isNear(c.nearbyReturns()),kind!=='complementary',kind);
  }
});

test('a tight straight slows progressively for a side return and still stops for a crossing',()=>{
  const f=setup({goal:[1.4,0]});
  f.answer();
  const normal=f.c.command()[0];
  function next(x,y) {
    const a=Math.atan2(-y-.009,x-.051)*180/Math.PI;
    f.tick([...fan(),[a,Math.hypot(x-.051,y+.009),47]],{ms:30});
    return f.c.command()[0];
  }
  const distant=next(.70,-.31), close=next(.42,-.31);
  assert(normal>distant && distant>close && close>0);
  assert.equal(next(.36,-.19),0);
});
