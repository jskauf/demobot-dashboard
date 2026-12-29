'use strict';
const {test}=require('node:test');
const assert=require('node:assert/strict');
const {getPeopleMap,createPersonFollower,createWaypointPlanner}=require('./web/map.js');
const layout=require('./geometry.json');

test('raw camera cadence selects the measured wheel pose in the corrected map frame',async()=>{
  global.window={savedMaps:{navigationBlocked:false},personFollow:{active:()=>true,fastTurn:()=>false},
    botboxUwb:{read:()=>({meters:2,age:15,estimateMeters:2,radialMps:1})}};
  global.routePacketAge=stamp=>10100-stamp;
  for(const periodMs of [33,50,67]){
    const sample=(stamp,angle,shift)=>({drive:{level:1,rpm:[-5,5]},mapping:{id:1,pose:[0,0,angle+shift],
      odom_pose:[0,0,angle],wheels_online:true,pose_stamp_ms:stamp,odom_stamp_ms:stamp,reset:{ticket:1}}});
    const feed={authoritative:true,history:[sample(10000,0,0),sample(10050,.03,.04),sample(10075,.045,.04)],
      camera:{frame:1,periodMs,boxes:Object.assign([[.38,.05,.62,.96,.95]],{poseMs:10060})}};
    const result=await getPeopleMap({aborted:false},feed,layout,true);
    const point=result.raw[0], offset=Math.floor(periodMs/2);
    assert(Math.abs(point.imageYaw-(.04+.0006*(60-offset)))<1e-8);
    assert(Math.abs(point.captureRange-(2-(40+offset)/1000))<1e-8);
    assert.equal(result.stamp,10060);
  }
});

// The same camera -> association -> Follow -> clearance path as the runner,
// with independent synthetic clocks and no camera or drive connection.
function setup(){
  let t=10000, radio;
  const feed={history:[],lastFrame:null,authoritative:true};
  global.window={savedMaps:{navigationBlocked:false},personFollow:{active:()=>true,fastTurn:()=>true},
    botboxUwb:{read:()=>radio}};
  global.routePacketAge=stamp=>t-stamp;
  const planner=createWaypointPlanner();
  planner.prepare({id:1,width:100,height:100,step:.04,origin:[-2,-2,0],free:new Uint8Array(10000).fill(1)});
  const f=createPersonFollower({now:()=>t,wallClock:()=>t,readRange:()=>radio,
    requestPlan:q=>f.acceptPlan({...planner.plan(q),generation:q.generation,mapId:q.mapId})});
  const sample=()=>({clock_ms:t,drive:{level:1,rpm:[0,0],rpm_stamp_ms:t-30,armed:true,online:true},
    ros:{online:true},mapping:{id:1,wheels_online:true,pose:[0,0,0],reset:{ticket:5},
      pose_stamp_ms:t-73,pose_received_ms:t-65},lidar:{id:t,stamp:(t-70)/1000,
      points:Array.from({length:45},(_,i)=>[i-20,4])}});
  f.start(sample(),layout,1);
  return async function frame(rectangles,{age=40,meters=1.3,near=meters,ms=100}={}){
    t+=ms;
    radio={meters,near,latest:meters,epoch:'live',height:80,spacing:13,age,at:t-age};
    const d=sample();feed.history=[d]; f.update(d,layout,1);
    if (rectangles) feed.camera={frame:t,boxes:Object.assign(rectangles.slice(),{poseMs:t-40})};
    const v=await getPeopleMap({aborted:false},feed,layout,true);
    if(v.state==='ok'||v.raw?.length||v.state==='missed')
      f.observe(v.points,v.stamp,v.oldest,v.raw,v.boxCount);
    else if(v.state==='camera-gap')f.coast();
    else if(v.state!=='unchanged')f.miss(v.state==='ambiguous'?'ambiguous':false);
    const cmd=f.command();
    return {...f.status(),cmd,state:v.state,point:v.points?.[0]};
  };
}

test('recorded foreground keeps its identity when detection order and confidence change',async()=>{
  const frame=setup();
  // Recorded normalized boxes from run 2, frames 84868, 84950, 84974.
  const first=[.2124,.0038,.3401,.6363,.9101];
  await frame([first]);const initial=await frame([first]);
  const companion=[.4847,.1314,.5722,.5911,.8466];
  const next=await frame([companion,[.2217,.001,.3703,.6303,.9139]]);
  const last=await frame([[.2339,.0011,.3834,.6301,.76],[.4832,.1308,.5733,.5922,.8429]]);
  for(const s of [next,last]){
    assert.equal(s.state,'ok');
    assert.equal(s.point.trackId,initial.target.trackId);
    assert.ok(s.point.imageX<.32 && s.cmd[1]<0);
  }
  for(let i=0;i<15;i++){
    const s=await frame([companion]);
    assert.equal(s.stamp,last.stamp);
    assert.deepEqual(s.cmd,[0,0]);
    assert.equal(s.targetValid,false);
  }
  let resumed;
  for(let i=0;i<4;i++)resumed=await frame([first]);
  assert.ok(resumed.cmd[1]<0 && resumed.targetValid);
});

test('two similarly sized people brake; an established rival cannot inherit the tag after loss',async()=>{
  const frame=setup(), main=[.44,0,.56,.68,.91], other=[.59,0,.71,.68,.95];
  await frame([main]);const original=await frame([main]);
  for(const boxes of [[main,other],[other,main],...Array.from({length:18},()=>[other])]){
    const s=await frame(boxes);
    assert.equal(s.state,'ambiguous');
    assert.deepEqual(s.cmd,[0,0]);
    assert.equal(s.stamp,original.stamp);
  }
});

test('weak detector fragments inside a confirmed large box differ from a plausible crossing person',async()=>{
  const frame=setup(), front=[.3624,.0018,.6042,.6796,.9329];
  await frame([front]);await frame([front]);
  const weak=await frame([front,[.3897,.2569,.4229,.3583,.5061]]);
  assert.equal(weak.state,'ok');
  const crossing=await frame([front,[.39,.18,.50,.61,.85]]);
  assert.equal(crossing.state,'ambiguous');
  assert.deepEqual(crossing.cmd,[0,0]);
});

test('a radio outage cannot clear the identity of a visible companion or advance the wearer timestamp',async()=>{
  const frame=setup(), main=[.44,0,.56,.68,.91], rival=[.59,0,.71,.68,.95];
  await frame([main]);const original=await frame([main]);
  await frame([main,rival]);await frame([rival,main]);
  for(let i=0;i<24;i++){
    const s=await frame([rival],{age:i<19?480:40});
    assert.equal(s.state,i<19?'uwb':'ambiguous');
    assert.deepEqual(s.cmd,[0,0]);
    assert.equal(s.stamp,original.stamp);
  }
});

test('recovered radio clears the stale reason without releasing a visual hold',async()=>{
  for (const fault of [{age:450},{near:.8}]) {
    const frame=setup(), main=[.23,0,.37,.67,.92];
    await frame([main]);const initial=await frame([main]);
    assert.ok(initial.cmd[1]<0);
    const blocked=await frame(null,{...fault,ms:50});
    assert.match(blocked.reason,/no fresh tag|tag too close/);
    const recovered=await frame(null,{ms:50});
    assert.match(recovered.reason,/waiting for camera|looking for person/);
    assert.equal(recovered.stamp,initial.stamp);
    assert.deepEqual(recovered.cmd,[0,0]);
    const uncertain=await frame([main,[.33,0,.49,.69,.94]]);
    assert.match(uncertain.reason,/confirming identity/);
    assert.deepEqual(uncertain.cmd,[0,0]);
  }
});
