'use strict';
const {test}=require('node:test');
const assert=require('node:assert/strict');
const {deflateSync}=require('node:zlib');
const {makeRunner}=require('./follow_runner.js');
const layout=require('./geometry.json');

// Synthetic signed 512-byte unit descriptors. The second person has the
// opposite sign. Treating the payload as unsigned makes the two look alike.
const embedding=(n=0)=>Buffer.from(Array.from({length:512},(_,i)=>
  (i%2 ? 6 : -6)*(i<n ? -1 : 1))).toString('base64');
const wearer=embedding(), rival=embedding(512), similar=embedding(15);
const box=x=>[x-.06,.03,x+.06,.72,.89];
const grid={id:1,width:200,height:200,resolution:.02,origin:[-2,-2,0],
  cells:deflateSync(Buffer.alloc(200*200)).toString('base64')};
function fixture() {
  const step=makeRunner();
  let seq=0,t=10000;
  return async function frame(centers,descriptors,{age=40,frame,poseAge=73,cm=153,ms=100}={}) {
    seq++;
    t+=ms;
    const out=await step({seq,mono:t,enabled:true,generation:1,after:0,layout,spacing:13,height:80,
      grid:seq===1?grid:null,
      radio:{epoch:'tag',now:t,online:[1,2],rows:[[t-age-1,1,seq,cm],[t-age,2,seq,cm]]},
      camera:{frame:frame??seq,stamp:t-40,boxes:centers.map(box),reid:descriptors},
      sensors:{clock_ms:t,ros:{online:true},drive:{level:1,armed:true,online:true,rpm:[0,0],rpm_stamp_ms:t-20},
        mapping:{id:1,reset:{ticket:1},pose:[0,0,0],pose_stamp_ms:t-poseAge,
          pose_received_ms:t-70,wheels_online:true},
        lidar:{id:seq,stamp:(t-50)/1000,points:Array.from({length:40},(_,i)=>[i-20,4])}}});
    assert.ok(out.active,out.reason);
    const serialized=JSON.stringify(out);
    assert.doesNotMatch(serialized,/reid|descriptor[s]?":|gallery|embedding|vectors/i);
    for(const descriptor of descriptors??[]) if(descriptor?.length>50)
      assert.ok(!serialized.includes(descriptor.slice(0,50)),'private appearance leaked');
    return out;
  };
}
async function enroll(frame) {
  for (let i=0;i<3;i++) {
    const s=await frame([.30],[embedding(4*i)]);
    assert.equal(s.identity,i===2?'enrolled':'enrolling');
    if(i===2) {
      assert.ok(s.w<0 && s.target?.y>0);
      return s;
    }
  }
}
function stopped(s,stamp) {
  assert.deepEqual([s.v,s.w],[0,0]);
  assert.equal(s.stamp,stamp);
  assert.equal(s.target,null);
}

test('changing detection order in a crowd keeps only the original wearer paired to UWB',async()=>{
  const frame=fixture(), original=await enroll(frame);
  let s;
  for(let i=0;i<8;i++) {
    s=i%2 ? await frame([.3,.7],[wearer,rival]) : await frame([.7,.3],[rival,wearer]);
    if(i<2) {
      assert.equal(s.identity,'checking');
      stopped(s,original.stamp);
    }
  }
  assert.ok(s.w<0 && s.target?.y>0 && s.identity==='matched');
  assert.ok(s.identityScore>.95 && s.identityMargin>1.9);
  const accepted=s.stamp;
  for(let i=0;i<18;i++) stopped(await frame([.3],[rival]),accepted);
});

test('occlusion and a crossing freeze identity until repeated matches on the opposite side',async()=>{
  const frame=fixture(), initial=await enroll(frame);
  for(let i=0;i<4;i++) stopped(await frame([.43,.48],[wearer,rival]),initial.stamp);
  for(let i=0;i<11;i++) stopped(await frame([],[]),initial.stamp);
  for(let i=0;i<8;i++) stopped(await frame([.3],[rival]),initial.stamp);
  let s;
  for(let i=0;i<7;i++) {
    s=await frame([.30,.70],[rival,wearer]);
    if(i<4) stopped(s,initial.stamp);
  }
  assert.ok(s.w>0 && s.target?.y<0 && s.identity==='matched');
});

test('a lookalike or an unscored competitor cannot receive the tag',async()=>{
  const frame=fixture(), initial=await enroll(frame);
  for (const d of [[wearer,similar],[null,wearer],[wearer,null],[wearer],[wearer,embedding().slice(4)],
    [wearer,Buffer.alloc(512).toString('base64')],[wearer,'?'.repeat(684)]]) {
    for(let i=0;i<4;i++) stopped(await frame([.3,.7],d),initial.stamp);
  }
  for(let i=0;i<6;i++) stopped(await frame([.3],undefined),initial.stamp);
});

test('changing winner, repeated frames and stale UWB cannot accumulate confirmation',async()=>{
  const frame=fixture(), initial=await enroll(frame);
  for(let i=0;i<6;i++) stopped(await frame([.3,.7],i%2?[wearer,rival]:[rival,wearer]),initial.stamp);
  for(let i=0;i<5;i++) stopped(await frame([.3,.7],[wearer,rival],{frame:9}),initial.stamp);
  for(let i=0;i<6;i++) stopped(await frame([.3,.7],[wearer,rival],{age:460}),initial.stamp);
  for(let i=0;i<2;i++) stopped(await frame([.3,.7],[wearer,rival]),initial.stamp);
});

test('an unsynchronized pose cannot enroll a wearer or change the target',async()=>{
  const frame=fixture();
  for(let i=0;i<5;i++) {
    const s=await frame([.3],[rival],{poseAge:400});
    assert.deepEqual([s.v,s.w],[0,0]);
    assert.equal(s.target,null);
    assert.notEqual(s.identity,'enrolled');
  }
  const enrolled=await enroll(frame);
  for(let i=0;i<5;i++) {
    const s=await frame([.3,.7],[rival,wearer],{poseAge:400});
    assert.deepEqual([s.v,s.w],[0,0]);
    assert.equal(s.stamp,enrolled.stamp);
  }
});

test('a fresh tag measurement with no horizontal intersection cannot enroll a wearer',async()=>{
  const frame=fixture();
  for(let i=0;i<6;i++) {
    const s=await frame([.3],[rival],{cm:79});
    assert.equal(s.identity,'geometry');
    assert.deepEqual([s.v,s.w],[0,0]);
    assert.equal(s.target,null);
  }
  await enroll(frame);
});

test('a pending image retains its own descriptors while waiting for pose telemetry',async()=>{
  const frame=fixture(), initial=await enroll(frame);
  const queued=await frame([.3],[wearer],{ms:250,poseAge:340});
  assert.equal(queued.frame,initial.frame);
  const matched=await frame([.3],[rival],{ms:50,poseAge:100});
  assert.equal(matched.frame,4);
  assert.equal(matched.identity,'matched');
  assert.ok(matched.w<0 && matched.stamp===initial.stamp+250);
  const other=await frame([.3],[rival],{ms:250,poseAge:340});
  assert.equal(other.frame,4);
  const rejected=await frame([.3],[wearer],{ms:50,poseAge:100});
  assert.equal(rejected.frame,6);
  assert.equal(rejected.identity,'mismatch');
  stopped(rejected,matched.stamp);
});

test('a single returning wearer can be reidentified far from the old bearing; close range still brakes',async()=>{
  const frame=fixture(), initial=await enroll(frame);
  for(let i=0;i<12;i++) {
    const absent=await frame([],[]);
    assert.deepEqual([absent.v,absent.w],[0,0]);
    assert.equal(absent.stamp,initial.stamp);
    if(i>=4) assert.equal(absent.target,null);
  }
  for(let i=0;i<8;i++) stopped(await frame([.30],[rival]),initial.stamp);
  let s;
  for(let i=0;i<7;i++) {
    s=await frame([.72],[wearer]);
    if(i<4) stopped(s,initial.stamp);
  }
  assert.ok(s.w>0 && s.target?.y<0);
  const close=await frame([.72],[wearer],{cm:105});
  assert.deepEqual([close.v,close.w],[0,0]);
});

test('a one-frame dropout permits the same wearer to continue without a full reenrollment',async()=>{
  const frame=fixture(), initial=await enroll(frame);
  const held=await frame([],[]);
  assert.equal(held.stamp,initial.stamp);
  assert.equal(held.identityScore,null);
  const back=await frame([.30],[wearer]);
  assert.ok(back.w<0 && back.stamp>initial.stamp && back.identity==='matched');
  const partial=await frame([.31],[null]);
  assert.ok(partial.w<0 && partial.identity==='no descriptor');
  stopped(await frame([.31],[rival]),partial.stamp);
});

test('session samples stay private, absent descriptors preserve the geometry tracker',async()=>{
  const frame=fixture();
  for(const v of [wearer,rival,wearer,rival,wearer,null]) {
    const s=await frame([.3],[v]);
    assert.notEqual(s.identity,'enrolled');
  }
  await enroll(fixture());
  const fresh=fixture();
  for(let i=0;i<5;i++) {
    const s=await fresh([.7],undefined);
    assert.equal(s.identity,'geometry');
    if(i>1) assert.ok(s.w>0);
  }
  for(let i=0;i<6;i++) {
    const s=await fresh([.3,.7],[wearer,rival]);
    assert.equal(s.identity,'geometry');
    assert.deepEqual([s.v,s.w],[0,0]);
  }
});
