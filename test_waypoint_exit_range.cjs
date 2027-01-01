'use strict';
const {test}=require('node:test');
const assert=require('node:assert/strict');
const {createWaypointPlanner, createRouteController}=require('./web/map.js');
const layout=require('./geometry.json');
const {footprint}=layout;
const radius=Math.max(...footprint.map(p=>Math.hypot(...p)))+.055;

function corridor(length, side=-1) {
  // The lane fits the padded chassis along its entire length. A full turn
  // would clip the side wall. A second obstruction occupies waypoint one.
  const width=200, step=.04, origin=[-4,-4,0];
  const grid={id:1, width,height:width,step,origin,free:new Uint8Array(width*width).fill(1),
    unknown:new Uint8Array(width*width)};
  function mark(x,y,unknown=false) {
    const i=Math.floor((x-origin[0])/step)+width*Math.floor((y-origin[1])/step);
    grid.free[i]=0;
    grid.unknown[i]=Number(unknown);
  }
  for (let i=0;i<length/step;i++) mark((i+.5)*step, side*.38);
  mark(3.02,.02);
  const planner=createWaypointPlanner();
  planner.prepare(grid);
  const q={first:0,returnIndex:-1,pose:[0,0,0],goals:[[3,0],[3,1]],allowPartial:true,
    footprint,radius,obstacles:[],remembered:[]};
  return {planner,grid,q,mark};
}

test('a blocked waypoint can use the first clear turn beyond the old short exit search',()=>{
  for(const [length,side] of [[.64,1],[1.04,-1],[1.36,1]]) {
    const {planner,q}=corridor(length,side);
    const r=planner.plan(q);
    assert.equal(r.exitOnly,true,JSON.stringify(r));
    assert.equal(r.pivotOrigin,null);
    assert.deepEqual(r.straight,[true]);
    assert.equal(r.legs.length,1);
    assert.equal(r.legs[0].length,1);
    const [x,y]=r.legs[0][0];
    assert.equal(y,0);
    assert.ok(x>.90 && x>length && x<length+.45,'stop just past the side wall');
    assert.ok(planner.checkExit({...q,goals:[[x,y]]}));
    assert.ok(planner.checkPivot({...q,pose:[x,y,0]}));
    assert.equal(planner.checkPivot({...q,pose:[length,0,0]}),false);
    assert.deepEqual(q.goals,[[3,0],[3,1]]);
    assert.ok(planner.plan({...q,goals:[[length,0]]}).error,'do not pass the goal to find a turn');
  }
});

test('a longer exit never spans a live hit, a remembered hit, a wall or unknown floor',()=>{
  for(const kind of ['obstacles','remembered','occupied','unknown']) {
    const {planner,q,grid,mark}=corridor(1.12);
    const plan=planner.plan(q);
    assert.equal(plan.exitOnly,true);
    const [end]=plan.legs[0];
    if (kind==='occupied'||kind==='unknown') {
      mark(.94,.10,kind==='unknown');
      planner.prepare(grid);
    } else q[kind]=[[.94,.10,0,'LiDAR']];
    assert.ok(planner.plan(q).error,kind);
    assert.equal(planner.checkExit({...q,goals:[end]}),false,kind);
  }
});

test('extended straight travel replans without advancing the waypoint and brakes on new evidence',()=>{
  for(const stop of ['crossing','grid','stale','bend']) {
    const {planner,q,grid}=corridor(1.04);
    let time=10000,seq=0,req;
    const c=createRouteController({now:()=>time,wallClock:()=>time,requestPlan:v=>{req=v;}});
    function observe(x,ms,change) {
      time+=ms;
      const pose=[x,0,0];
      const points=Array.from({length:40},(_,i)=>[(340+i)%360,4,47]);
      if(change==='crossing') points.push([0,.57,47]);
      c.update({clock_ms:time,ros:{online:true},
        drive:{online:true,armed:true,level:0,rpm:[8,8],rpm_stamp_ms:time-10},
        mapping:{id:change==='grid'?2:1,wheels_online:true,pose,pose_stamp_ms:time-15,
          pose_received_ms:time-10,odom_pose:pose,odom_stamp_ms:time-15,wheel_sample_id:seq},
        lidar:{id:++seq,stamp:(time-40)/1000,points}},layout);
    }
    observe(0,0);
    c.start({goals:q.goals,level:0,first:0});
    c.setGridId(1,grid);
    let end;
    // Advance to within a few centimeters of the first clear pivot in
    // the bend case. Keep all other rechecks near the lane entrance.
    const samples=stop==='bend'?68:5;
    for (let i=0;i<samples;i++) {
      if(i) observe(i*.02,210);
      assert.ok(req);
      const plan=planner.plan(req);
      assert.equal(plan.exitOnly,true,JSON.stringify(plan));
      end=plan.legs[0][0][0];
      c.acceptPlan({...plan,mapId:1,generation:req.generation});
      req=null;
      const [v,w]=c.command();
      assert.ok(v>0 && v<=.4,JSON.stringify(c.status()));
      assert.equal(w,0);
    }
    // No planner reply may arrive before the next control tick.
    observe(stop==='bend'?end-.06:.09,stop==='stale'?470:stop==='bend'?190:90,stop);
    assert.deepEqual(c.command(),[0,0],stop);
    assert.equal(c.status().nextGoal,0);
    assert.ok(c.status().running);
  }
});

test('one exit trace keeps the blocker, search and decision without raw control data',async t=>{
  const fs=require('node:fs/promises'),path=require('node:path'),os=require('node:os');
  const {createRouteTrace}=require('./route_trace.js');
  const {planner,q}=corridor(1.04);
  const search=planner.plan({...q,mapId:20,scanId:22}).exitSearch;
  assert.equal(search.outcome,'straight exit');
  assert.equal(search.originHit.source,'occupied');
  assert.ok(search.lastDiskHit && search.goalHit && search.selectedM>.8);
  assert.equal(search.tested,search.diskBlocked+1);
  const cacheDir=await fs.mkdtemp(path.join(os.tmpdir(),'exit-trace-'));
  t.after(()=>fs.rm(cacheDir,{recursive:true,force:true}));
  const trace=createRouteTrace({cacheDir});
  trace.sample({},{},{exitSearch:{...search,accepted:true,receivedUs:10,pin:'hidden',
    originHit:{...search.originHit,token:'hidden'}}});
  trace.sample({},{},{});
  await trace.close();
  const raw=await fs.readFile(path.join(cacheDir,'demobot-routes/route-0.jsonl'),'utf8');
  assert.ok(!raw.includes('hidden'));
  const [a,b]=raw.trim().split('\n').map(l=>JSON.parse(l)[0]);
  assert.equal(a.exitSearch.originHit.source,'occupied');
  assert.equal(a.exitSearch.accepted,true);
  assert.equal(a.exitSearch.selectedM,search.selectedM);
  assert.equal(a.exitSearch.scanId,22);
  assert.equal(a.exitSearch.mapId,20);
  assert.equal(b.exitSearch,undefined);
});

test('a clear disk after the straight exit can replan toward the same obstructed target',()=>{
  const {planner,q,grid}=corridor(1.04);
  let time=10000,seq=0,req;
  const c=createRouteController({now:()=>time,wallClock:()=>time,requestPlan:v=>{req=v;}});
  const observe=(x)=>{
    time+=205;
    const pose=[x,0,0];
    c.update({clock_ms:time,ros:{online:true},
      drive:{armed:true,level:0,online:true,rpm:[6,6],rpm_stamp_ms:time},
      mapping:{id:1,pose,pose_stamp_ms:time-10,pose_received_ms:time-5,wheels_online:true,
        odom_pose:pose,odom_stamp_ms:time-10},
      lidar:{id:++seq,stamp:(time-40)/1000,points:Array.from({length:51},(_,i)=>[(335+i)%360,4,40])}},layout);
  };
  observe(0); c.start({goals:q.goals,level:0,first:0}); c.setGridId(1,grid);
  const answer=()=>{
    const r=planner.plan(req);
    assert.ok(c.acceptPlan({...r,generation:req.generation,mapId:1}));
    req=null;
    return r;
  };
  const initial=answer();
  assert.equal(initial.exitOnly,true);
  const x=initial.legs[0][0][0];
  assert.equal(c.command()[1],0);
  for(let v=.02;v<x-.015;v+=.02) {
    observe(v);answer();assert.equal(c.command()[1],0);
  }
  observe(x+.02);
  assert.equal(req.exitRequired,true);
  const handoff=answer();
  assert.ok(handoff.pivotOrigin);
  assert.deepEqual(c.command(),[0,0]);
  observe(x+.02);
  assert.equal(req.exitRequired,false);
  assert.ok(answer().partial);
  assert.equal(c.status().nextGoal,0);
  assert.deepEqual(c.status().goals,q.goals);
});
