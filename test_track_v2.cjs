'use strict';
const {test}=require('node:test');
const assert=require('node:assert/strict');
const {trackingRange}=require('./web/uwb.js');
const {createPersonFollower,createWaypointPlanner,getPeopleMap,tagPersonPoint,smoothPeople}=require('./web/map.js');
const layout=require('./geometry.json');
const range=(rows,now,extra={})=>trackingRange(rows,{now,online:[1,2],epoch:'test',...extra},now,now,13,80);

test('one-second mean stays simple, latest and projected ranges ignore USB order',()=>{
  const rows=Array.from({length:5},(_,i)=>[[i*200,1,i,200+i*10],[i*200+1,2,i,210+i*10]]).flat();
  const a=range(rows,840),b=range(rows.slice().reverse(),840);
  assert.deepEqual(a,b);
  assert.equal(a.slant,2.25);
  assert.equal(a.latest,Math.sqrt(245**2-80**2)/100);
  assert.ok(a.radialMps>.49 && a.radialMps<.6 && a.estimateMeters>a.meters);
  assert.equal(a.age,39);
  assert.equal(range(rows,1651),null);
  assert.equal(range(rows,840,{online:[1]}).slant,2.2);
});

test('disconnect and block reset cannot erase recent close evidence',()=>{
  const samples=[[1000,1,500,111],[1002,2,500,147]];
  const first=range(samples,1010);
  assert.ok(first.meters>1 && first.near<.8);
  const disconnected={online:[2],link_generation:3,link_since:{1:1030,2:100}};
  const next=range(samples,1050,disconnected);
  assert.equal(next.awaitingSample,true);
  assert.equal(next.near,first.near);
  samples.push([1200,2,1,152]);
  const newRound=range(samples,1240,disconnected);
  assert.equal(newRound.awaitingSample,false);
  assert.equal(newRound.near,first.near);
  samples.push([1400,2,2,155]);
  assert.ok(range(samples,1450,disconnected).near>1);
});

const box=x=>[x-.06,0,x+.06,1,.94];
test('side pass at 1.03 m stays associated through realistic frame jitter',()=>{
  for (const ms of [67,110,150,200,270]) {
    const point=x=>tagPersonPoint([box(x)],[0,0,0],{meters:1.03});
    const prev=smoothPeople(null,[point(.5)],1,1,5000,3);
    const next=point(.5-Math.tan(1.3*ms/1000)*685/1280);
    assert.equal(smoothPeople(prev,[next],2,2,5000+ms,3).shown.length,1);
  }
});

function fixture(){
  let t=5000, radio, frame=0;
  const planner=createWaypointPlanner();
  planner.prepare({id:1,width:100,height:100,step:.04,origin:[-2,-2,0],free:new Uint8Array(10000).fill(1)});
  const follower=createPersonFollower({now:()=>t,wallClock:()=>t,readRange:()=>radio,
    requestPlan:q=>follower.acceptPlan({...planner.plan(q),generation:q.generation,mapId:q.mapId})});
  const telemetry=()=>({clock_ms:t,drive:{rpm:[0,0],level:1,rpm_stamp_ms:t-60,armed:true,online:true},
    ros:{online:true},mapping:{pose:[0,0,0],pose_stamp_ms:t-70,pose_received_ms:t-60,id:1,
      wheels_online:true,reset:{ticket:1}},lidar:{id:++frame,stamp:(t-84)/1000,
      points:Array.from({length:55},(_,i)=>[i-27,4])}});
  follower.start(telemetry(),layout,1);
  const tick=(dt=70,r=1.07,near=r)=>{
    t+=dt; follower.update(telemetry(),layout,1);
    radio={meters:r,near,latest:r,age:10,at:t-10,epoch:'test',height:80,spacing:13};
  };
  function detect(x){
    const point=tagPersonPoint([box(x)],[0,0,0],radio);
    follower.observe([point],t-40,t-107,[point],1);
  }
  return {follower,tick,detect,command:()=>follower.command(),get t(){return t;}};
}

test('close proximity brakes both wheels while camera tracking persists, radio alone never relaunches',()=>{
  const f=fixture();
  for (const x of [.48,.42,.35]) {
    f.tick(100,1.04,.79); f.detect(x);
    assert.deepEqual(f.command(),[0,0]);
    const s=f.follower.status();
    assert.ok(s.targetValid && s.motionBlocked);
    assert.equal(s.stamp,f.t-40);
    assert.ok(Number.isFinite(s.target.uncertaintyM) && s.target.predictionMs<=150);
  }
  f.tick(50);
  assert.deepEqual(f.command(),[0,0]);
  f.tick(50); f.detect(.30);
  const [v,w]=f.command();
  assert.equal(v,0);assert.ok(w<0);
  const stamp=f.follower.status().stamp;
  f.tick();f.follower.coast();
  assert.deepEqual(f.command(),[0,0]);
  assert.equal(f.follower.status().stamp,stamp);
  f.tick();f.detect(.28);
  assert.ok(f.command()[1]<0);
});

test('ambiguous detections need an unambiguous continuation before steering',()=>{
  const f=fixture();
  f.tick();f.detect(.40);assert.ok(f.command()[1]<0);
  f.follower.miss('ambiguous');
  for (let i=0;i<2;i++) {
    f.tick();f.detect(.39);assert.deepEqual(f.command(),[0,0]);
  }
  f.tick();f.detect(.38);assert.ok(f.command()[1]<0);
});

test('50 ms control ticks ease both ways and always defer to an immediate proximity brake',()=>{
  const f=fixture(),profile=[];
  for(let i=0;i<13;i++) {
    f.tick(50,i<9?2.8:2.06); f.detect(.5);
    const [v,w]=f.command();
    assert.equal(w,0);
    const previous=profile.at(-1)??0;
    assert.ok(v-previous<=1.45*.05+1e-8 && previous-v<=1.65*.05+1e-8);
    profile.push(v);
  }
  assert.equal(profile[8],.52);
  assert.ok(profile[8]>profile[9] && profile[9]>profile[10] && profile[10]>profile[11]);
  f.tick(50,2.06,.82); f.detect(.5);
  assert.deepEqual(f.command(),[0,0]);
});

test('one dropped straight frame keeps original source time, zero yaw and bounded speed recovery',()=>{
  const f=fixture();
  let cruise;
  for(let i=0;i<9;i++) {
    f.tick(50,2.8); f.detect(.5); cruise=f.command()[0];
  }
  const {stamp,deadline}=f.follower.status();
  assert.equal(cruise,.52);
  f.tick(50,2.8);
  f.follower.observe([],f.t-40,f.t-107,[],0);
  assert.deepEqual(f.command(),[.14,0]);
  assert.equal(f.follower.status().stamp,stamp);
  assert.equal(f.follower.status().deadline,deadline);
  let previous=.14;
  for(let i=0;i<6;i++) {
    f.tick(50,2.8); f.detect(.5);
    const [v,w]=f.command();
    assert.equal(w,0);
    assert.ok(v>previous && v-previous<=.0725+1e-8 && v<=cruise);
    if (!i) assert.ok(Math.abs(v-.18)<1e-8);
    previous=v;
  }
  assert.equal(previous,cruise);
});

test('authoritative camera queues a frame for matching pose, interpolates through yaw wrap and expires',async()=>{
  let now=10000;
  global.routePacketAge=stamp=>now-stamp;
  global.window={personFollow:{active:()=>true,fastTurn:()=>true},botboxUwb:{read:()=>({meters:1.5})}};
  const pose=(stamp,yaw)=>({mapping:{pose:[0,0,yaw],pose_stamp_ms:stamp,wheels_online:true,id:1,
    reset:{ticket:1}},drive:{level:1,rpm:[-12,12]}});
  const image=(frame,stamp)=>({frame,boxes:Object.assign([box(.5)],{poseMs:stamp})});
  const feed={authoritative:true,camera:image(1,9963),history:[pose(9720,3.0)]};
  const read=()=>getPeopleMap({aborted:false},feed,layout,true);
  assert.equal((await read()).state,'unchanged');
  now+=80;feed.camera=image(2,10030);
  feed.history.push(pose(9880,3.1),pose(9980,-3.1));
  const result=await read();
  assert.equal(result.stamp,9963);
  assert.ok(Math.abs(Math.abs(result.raw[0].imageYaw)-Math.PI)<1e-9);
  await read();
  now=10280; assert.equal((await read()).state,'camera-gap');
  now=10400; assert.equal((await read()).state,'unavailable');
});

test('long gap does not hand off a stationary tagged target to a bystander on the opposite side',()=>{
  const f=fixture();
  f.tick(60,1.3);f.detect(.30);assert.ok(f.command()[1]<0);
  for(let i=0;i<13;i++){f.tick(100,1.3);f.follower.miss();assert.deepEqual(f.command(),[0,0]);}
  for(let i=0;i<5;i++){f.tick(100,1.3);f.detect(.70);assert.deepEqual(f.command(),[0,0]);}
  let cmd;
  for(let i=0;i<4;i++){f.tick(100,1.3);f.detect(.31);cmd=f.command();}
  assert.ok(cmd[1]<0);
});
