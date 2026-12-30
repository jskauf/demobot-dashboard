'use strict';
const {test} = require('node:test');
const assert = require('node:assert/strict');
const {createWaypointPlanner,createRouteController} = require('./web/map.js');
const layout=require('./geometry.json');
const radius=Math.max(...layout.footprint.map(p=>Math.hypot(...p)))+.055;
const start=[0,0,0], goal=[2,0];
function setup(blocks=[],wall=false) {
  const planner=createWaypointPlanner(), width=200, step=.04;
  const grid={width,height:width,step,origin:[-4,-4,0],free:new Uint8Array(width*width).fill(1)};
  for(const [x,y] of blocks) grid.free[Math.floor((y+4)/step)*width+Math.floor((x+4)/step)]=0;
  if(wall) for(let j=0;j<width;j++) grid.free[j*width+125]=0;
  planner.prepare(grid);
  const q={first:0,returnIndex:-1,pose:start,goals:[goal],footprint:layout.footprint,radius,
      obstacles:[],remembered:[],allowPartial:true};
  return {planner,grid,q};
}

test('a blocked later leg cannot veto the current waypoint',()=>{
  const {planner,q}=setup([goal]);
  const p=planner.plan({...q,goals:[[.9,0],goal]});
  assert.deepEqual(p.legs,[[[.9,0]]]);
  assert.equal(p.partial,undefined);
  assert.match(p.pendingReturn,/Waypoint 2 blocked/);
});

test('blocked home gets a reachable clear disk without replacing the original target',()=>{
  const {planner,q}=setup([goal]);
  q.returnIndex=0;
  assert.match(planner.plan({...q,allowPartial:false}).error,/mapped obstacle/);
  const p=planner.plan(q), at=p.legs[0].at(-1);
  assert.ok(p.partial.offset>=radius && p.partial.offset<.64);
  assert.ok(at[0]>1);
  assert.deepEqual(q.goals,[goal]);
  assert.equal(planner.plan({...q,pose:[...at,0],goals:[at]}).partial,undefined);
  assert.ok(planner.plan({...q,obstacles:[[.1,0]]}).error);
  assert.ok(planner.plan({...q,exitRequired:true}).error);
});

test('choose a reachable stop on this side of a wall, even for a free but disconnected endpoint',()=>{
  const {planner,q}=setup([],true);
  const p=planner.plan(q);
  assert.ok(p.partial);
  for(const point of p.legs[0]) assert(point[0]<1-radius);
  assert.ok(p.legs[0].at(-1)[0]>.35);
});

test('the planner cannot use unknown floor or an observed obstruction as a stopping spot',()=>{
  const {planner,grid,q}=setup();
  for(let i=0;i<grid.free.length;i++) if (i%grid.width>=135)grid.free[i]=0;
  grid.unknown=Uint8Array.from(grid.free,x=>1-x);
  planner.prepare(grid);
  const obstacle=[.95,0,0,'Observed'];
  const p=planner.plan({...q,obstacles:[obstacle]});
  assert.ok(p.partial);
  const [x,y]=p.legs[0].at(-1);
  assert.ok(x<1.4-radius);
  assert.ok(Math.hypot(x-obstacle[0],y)>radius);
});

function runtime() {
  let ms=10000, req, id=0;
  const {planner,grid}=setup(Array.from({length:31},(_,i)=>[2,(i-15)*.04+.01]));
  const ctrl=createRouteController({requestPlan:q=>{req=q;},now:()=>ms,wallClock:()=>ms});
  function tick(x,active=false) {
    ms+=250;
    ctrl.update({clock_ms:ms,drive:{online:true,level:0,armed:true,rpm:active?[7,7]:[0,0],rpm_stamp_ms:ms-20},
      ros:{online:true},mapping:{id:1,pose:[x,0,0],odom_pose:[x,0,0],wheel_sample_id:id,odom_stamp_ms:ms-20,
      pose_stamp_ms:ms-20,pose_received_ms:ms-10,wheels_online:true},lidar:{id:++id,stamp:(ms-80)/1000,
      points:Array.from({length:40},(_,i)=>[i-20,4,47])}},layout);
    if (req) {
      assert.equal(req.allowPartial,true);
      ctrl.acceptPlan({...planner.plan(req), generation:req.generation,mapId:req.mapId});
      req=null;
    }
    return ctrl.command();
  }
  ctrl.setGridId(1,grid);
  ctrl.start({goals:[goal],level:0});
  assert.ok(tick(0)[0]>0);
  const end=ctrl.status().legs[0].at(-1)[0];
  for(let i=1;i<=3;i++) tick(end*i/4,true);
  return {ctrl,tick,end,planner,grid};
}
test('a partial stop never counts as arrival and retries the original when it opens',()=>{
  const {ctrl,tick,end,planner,grid}=runtime();
  assert.deepEqual(tick(end),[0,0]);
  assert.match(ctrl.status().reason,/short/);
  assert.equal(ctrl.status().nextGoal,0);
  grid.free.fill(1);
  planner.prepare(grid);
  assert.ok(tick(end)[0]>0);
  assert.deepEqual(ctrl.status().legs[0].at(-1),goal);
  assert.equal(ctrl.status().running,true);
});
test('a persistently blocked target ends explicitly short after stationary replans',()=>{
  const {ctrl,tick,end}=runtime();
  for(let i=0;i<16 && ctrl.status().running;i++) tick(end);
  assert.equal(ctrl.status().running,false);
  assert.equal(ctrl.status().nextGoal,0);
  assert.match(ctrl.status().reason,/blocked · stopped .* short/);
});

test('a side mark and a distant obstacle allow a verified straight section, not a pivot or arrival',()=>{
  const {planner,q}=setup([[.08,-.41],[.12,-.42]]);
  const request={...q,obstacles:[[1.12,.02]],remembered:[[.22,-.34]]};
  const p=planner.plan(request);
  assert.equal(p.exitOnly,true);
  assert.equal(p.pivotOrigin,null);
  assert.equal(p.legs[0].length,1);
  const [end]=p.legs[0];
  assert.ok(end[0]>.4 && end[0]<.7);
  assert.equal(end[1],0);
  assert.ok(planner.checkExit({...request,goals:[end]}));
  assert.equal(planner.plan({...request,allowPartial:false}).exitOnly,undefined);
  for(const hit of [[.24,.1],[.53,0]]) {
    assert.ok(planner.plan({...request,obstacles:[hit]}).error);
    assert.equal(planner.checkExit({...request,obstacles:[hit],goals:[end]}),false);
    assert.ok(planner.plan({...request,remembered:[hit]}).error);
  }
  assert.deepEqual(q.goals,[goal]);
});

test('a short straight exit cannot finish a waypoint and brakes for a new crossing',()=>{
  let t=10000, seq=0, req;
  const c=createRouteController({now:()=>t,wallClock:()=>t,requestPlan:q=>req=q});
  const {planner,grid}=setup([[.08,-.41],[.12,-.42]]);
  grid.id=1;
  function observe(x,range) {
    t+=100;
    const pose=[x,0,0];
    c.update({clock_ms:t,ros:{online:true}, drive:{level:0,armed:true,online:true,rpm:[0,0],rpm_stamp_ms:t},
      mapping:{id:1,wheels_online:true,pose,pose_stamp_ms:t-20,pose_received_ms:t-10},
      lidar:{id:++seq,stamp:(t-50)/1000,points:Array.from({length:41},(_,i)=>[(340+i)%360,i===20?range:3,40])}},layout);
  }
  observe(0,1.12);
  c.start({level:0,goals:[goal],first:0});
  c.setGridId(1,grid);
  const result=planner.plan(req);
  assert.equal(result.exitOnly,true);
  c.acceptPlan({...result,mapId:1,generation:req.generation});
  const [v,w]=c.command();
  assert.ok(v>0 && v<=.4,JSON.stringify(c.status()));
  assert.equal(w,0);
  observe(result.legs[0][0][0]-.1,.19);
  assert.deepEqual(c.command(),[0,0]);
  assert.equal(c.status().nextGoal,0);
  assert.ok(c.status().running);
});

test('prefer a wider line around a close side wall, in either direction',()=>{
  for (const side of [-1,1]) {
    const wall=Array.from({length:11},(_,i)=>[.8+i*.04,side*.32]);
    const {planner,q}=setup(wall);
    assert(planner.checkStraight({...q,remembered:[]}), 'the narrow line is feasible');
    const plan=planner.plan({...q,goals:[goal,start],returnIndex:1});
    assert.deepEqual(plan.straight,[false,false]);
    for (const leg of plan.legs) {
      assert(leg.length>1);
      assert(leg.slice(0,-1).some(point=>side*point[1]<-.10));
    }
    assert.deepEqual(plan.legs[0].at(-1),goal);
    assert.deepEqual(plan.legs[1].at(-1),start);
    assert(planner.plan({...q,allowPartial:false}).straight[0], 'voice axes stay straight');
  }
});

test('fresh and remembered returns prefer space but still permit the only clear doorway',()=>{
  const {planner,q}=setup();
  for(const key of ['obstacles','remembered']) {
    const point=[1,-.31,0,'LiDAR'];
    const wide=planner.plan({...q,[key]:[point]});
    assert.equal(wide.straight[0],false);
    assert(wide.legs[0].some(p=>p[1]>.10));
    assert(planner.plan({...q,[key]:[[1,-.45]]}).straight[0]);
  }
  const ends=Array.from({length:100},(_,j)=>[1,(j-50)*.08]).filter(p=>Math.abs(p[1])>=.31);
  const narrow=planner.plan({...q,obstacles:ends});
  assert.deepEqual(narrow.legs,[[goal]]);
  assert(narrow.straight[0]);
  const blocked=planner.plan({...q,obstacles:[...ends,[1,0]]});
  assert.notDeepEqual(blocked.legs,[[goal]]);
});

test('an existing bend resists small clearance changes and releases in open space',()=>{
  const {planner,q}=setup();
  const obs=[[1,-.41]];
  assert(planner.plan({...q,obstacles:obs}).straight[0]);
  assert.equal(planner.plan({...q,obstacles:obs,keepBend:true}).straight[0],false);
  assert(planner.plan({...q,obstacles:[[1,-.46]],keepBend:true}).straight[0]);
  assert(planner.plan({...q,keepBend:true}).straight[0]);
});

test('a short steering corner can be bypassed without changing the waypoint or a required exit',()=>{
  const {planner,q}=setup();
  q.obstacles=[[.49,-.13]];
  const raw=planner.plan({...q,exitRequired:true}).legs[0];
  const [near,next]=raw;
  assert.ok(Math.hypot(...near)>.065 && Math.hypot(...near)<radius/3);
  assert.ok(Math.hypot(...next)>.3);
  const plan=planner.plan(q);
  assert.deepEqual(plan.legs[0],raw.slice(1));
  assert.deepEqual(plan.legs[0].at(-1),goal);
  assert.equal(plan.straight[0],false);
  assert.deepEqual(plan.pivotOrigin,start.slice(0,2));
  assert.deepEqual(planner.plan({...q,allowPartial:false}).legs[0],raw);
});

test('keep the short corner if the wider lane or next pivot is not proved clear',()=>{
  const {planner,q}=setup();
  q.obstacles=[[.49,-.13]];
  const raw=planner.plan({...q,exitRequired:true}).legs[0];
  const next=raw[1];
  // The first hit clips the preferred lane behind the axle. The second
  // overlaps the next turn disk once the observation radius is included.
  for(const key of ['remembered','obstacles']) {
    for(const hit of [[-.52,-.15],[-.34,.54,.10]]) {
      const req={...q,[key]:[...q[key],hit]};
      assert.ok(planner.checkStraight({...req,goals:[next]}));
      const plan=planner.plan(req);
      assert.ok(plan.pivotOrigin);
      assert.deepEqual(plan.legs[0],raw);
    }
  }
});
