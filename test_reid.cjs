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
  return async function frame(centers,descriptors,{age=40,frame,poseAge=73,cm=153,ms=100,link=0,radioBlock,blocked=false,stale=false,yaw=0}={}) {
    seq++;
    t+=ms;
    const out=await step({seq,mono:t,enabled:true,generation:1,after:0,layout,spacing:13,height:80,
      grid:seq===1?grid:null,
      radio:{epoch:'tag',link_generation:link,now:t,online:[1,2],rows:[[t-age-1,1,radioBlock??seq,cm],[t-age,2,radioBlock??seq,cm]]},
      camera:{frame:frame??seq,stamp:t-40,boxes:centers.map(x=>Array.isArray(x)?x:box(x)),reid:descriptors},
      sensors:{clock_ms:t,ros:{online:true},drive:{level:1,armed:true,online:true,rpm:[0,0],rpm_stamp_ms:t-20},
        mapping:{id:1,reset:{ticket:1},pose:[0,0,yaw],pose_stamp_ms:t-poseAge,
          pose_received_ms:t-70,wheels_online:true},
        lidar:{id:seq,stamp:(t-(stale?500:50))/1000,points:Array.from({length:40},(_,i)=>[i-20,blocked?.25:4])}}});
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
    if(i<2) stopped(s,0);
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

test('session samples stay private and geometry alone cannot start motion',async()=>{
  const frame=fixture();
  for(const v of [wearer,rival,wearer,rival,wearer,null]) {
    const s=await frame([.3],[v]);
    assert.notEqual(s.identity,'enrolled');
    stopped(s,0);
  }
  await enroll(fixture());
  const fresh=fixture();
  for(let i=0;i<5;i++) {
    const s=await fresh([.7],undefined);
    assert.equal(s.identity,'no descriptor');
    assert.match(s.reason,/appearance data/i);
    stopped(s,0);
  }
  for(let i=0;i<6;i++) {
    const s=await fresh([.3,.7],[wearer,rival]);
    assert.equal(s.identity,'ambiguous');
    stopped(s,0);
  }
});

test('a replacement at the same range and bearing cannot inherit initial enrollment',async()=>{
  const frame=fixture();
  let i=0;
  const next=v=>frame([.5],[v],{ms:50,cm:240,age:40+50*(i%4),radioBlock:1+Math.floor(i++/4)});
  for (const v of [wearer,wearer,rival,rival,rival,rival,rival,wearer,wearer]) stopped(await next(v),0);
  const acquired=await next(wearer);
  assert.equal(acquired.identity,'enrolled');
  assert.ok(acquired.target && Math.abs(acquired.v-.04)<1e-8);
  assert.equal(acquired.w,0);
});

test('startup needs three fresh matching frames on the same radio link',async()=>{
  for (const item of [{v:null},{v:rival},{v:wearer,age:440},{v:wearer,link:1}]) {
    const frame=fixture();
    const next=(v,opts={})=>frame([.5],[v],{ms:50,cm:240,...opts});
    stopped(await next(wearer),0);
    stopped(await next(wearer),0);
    stopped(await next(item.v,item),0);
    stopped(await next(wearer),0);
    stopped(await next(wearer),0);
    const s=await next(wearer);
    assert.equal(s.identity,'enrolled');
    assert.ok(s.v>0 && s.target);
  }
});

test('a flickering background box preserves proof for the same strongly matched wearer',async()=>{
  for (const period of [2,3,4]) {
    const frame=fixture(), original=await enroll(frame);
    for(let i=0;i<60;i++) {
      const rows=[[.3,wearer]];
      if(i%period===0) rows.unshift([.66,rival]);
      // Report actual turn progress after the first authorized command.
      const s=await frame(rows.map(r=>r[0]),rows.map(r=>r[1]),{
        ms:50,age:40+50*(i%4),radioBlock:4+Math.floor(i/4),yaw:.012*Math.max(0,i-2)});
      if(i<2) stopped(s,original.stamp);
      else assert.ok(s.identity==='matched' && s.w<0 && s.target,JSON.stringify({period,i,s}));
    }
  }
});

test('only a tiny detached weak border fragment can be omitted from appearance scoring',async()=>{
  const frame=fixture(); await enroll(frame);
  for(let i=0;i<8;i++) {
    const rows=[[.3,wearer],[[.993,.75,1,.82,.51],null]];
    if(i%2) rows.reverse();
    const s=await frame(rows.map(r=>r[0]),rows.map(r=>r[1]),{ms:50});
    assert.ok(s.w<0 && s.target && s.identity==='matched');
  }
  for(const b of [[.993,.75,1,.82,.80],[.993,.10,1,.82,.51],[.67,.75,.677,.82,.51],[.89,.75,1,.82,.51]]) {
    const other=fixture(), base=await enroll(other);
    for(let i=0;i<6;i++) stopped(await other([.3,b],[wearer,null],{ms:50}),base.stamp);
  }
});

test('an unscored plausible rival blocks motion even after stable single-person confirmation',async()=>{
  const frame=fixture(); await enroll(frame);
  let previous;
  for(let i=0;i<4;i++) previous=await frame([.3],[wearer],{ms:50});
  const crowded=await frame([.3,.47,.61,.76,.90],[wearer,rival,rival,rival,null],{ms:50});
  stopped(crowded,previous.stamp);
  assert.equal(crowded.identityIssue,'4 of 5 people scored');
  const small=await frame([.3,[.993,.1,1,.8,.88]],[wearer,null],{ms:50});
  stopped(small,previous.stamp);
  assert.equal(small.identityIssue,'small crop');
  for (const other of [similar,wearer,null]) {
    const s=await frame([.3,.72],[wearer,other],{ms:50});
    stopped(s,previous.stamp);
  }
});

test('overlap confirmation on three fresh, separated exposures at 20 FPS and 5 Hz UWB',async()=>{
  for(const count of [2,3,4]) {
    const frame=fixture(), start=await enroll(frame);
    for(let i=0;i<3;i++) {
      const rows=[[.3+.005*i,wearer],[.52,rival],[.70,rival],[.88,rival]].slice(0,count);
      if(i%2) rows.reverse();
      const s=await frame(rows.map(r=>r[0]),rows.map(r=>r[1]),{ms:50,age:40+50*i,radioBlock:4});
      if(i<2) {
        assert.equal(s.identity,'checking');
        stopped(s,start.stamp);
      } else {
        assert.equal(s.identity,'matched');
        assert.equal(s.stamp,start.stamp+150);
        assert.ok(s.target.y>0 && s.w<0);
      }
    }
  }
});

test('recovery following a short identity gap checks both tracks on the same frames',async()=>{
  const frame=fixture(), initial=await enroll(frame);
  stopped(await frame([.30],[rival],{ms:50}),initial.stamp);
  for (let i=0;i<2;i++)stopped(await frame([.3],[wearer],{ms:50}),initial.stamp);
  const s=await frame([.30],[wearer],{ms:50});
  assert.equal(s.identity,'matched');
  assert.ok(s.w<0 && s.target?.y>0);
});

test('a partial crop, radio outage, lookalike or crossing discards pending confirmation',async()=>{
  for (const bad of [
    [[.30,.68],[wearer,null],{}],
    [[.30,.68],[wearer,rival],{age:460}],
    [[.30,.68],[wearer,similar],{}],
    [[.30,.32],[wearer,rival],{}],
    [[.30,.68],[rival,wearer],{}]
  ]) {
    const frame=fixture(), s=await enroll(frame);
    const clean=()=>frame([.30,.68],[wearer,rival],{ms:50});
    stopped(await clean(),s.stamp);
    stopped(await clean(),s.stamp);
    stopped(await frame(bad[0],bad[1],{ms:50,...bad[2]}),s.stamp);
    stopped(await clean(),s.stamp);
    stopped(await clean(),s.stamp);
  }
});

test('partial geometric evidence cannot bridge duplicate frames or changed radio link',async()=>{
  for(const opt of [{frame:5}, {link:1}, {stale:true}]) {
    const frame=fixture(), start=await enroll(frame);
    const read=options=>frame([.30,.70],[wearer,rival],{ms:50,...options});
    stopped(await read(),start.stamp);
    stopped(await read(),start.stamp);
    stopped(await read(opt),start.stamp);
  }
});

test('too-close tag still stops a verified crowd match',async()=>{
  const frame=fixture();await enroll(frame);
  for (let i=0;i<6;i++) {
    const s=await frame([.30,.70],[wearer,rival],{cm:104,ms:50});
    assert.deepEqual([s.v,s.w],[0,0]);
  }
});

test('confirmation cannot override blocked turning clearance',async()=>{
  const frame=fixture();await enroll(frame);
  for (let i=0;i<6;i++) {
    const s=await frame([.3,.7],[wearer,rival],{ms:50,blocked:true});
    assert.deepEqual([s.v,s.w],[0,0]);
    if(i>=2) {
      assert.equal(s.identity,'matched');
      assert.match(s.reason,/blocked/i);
    }
  }
});

// A moving wearer crossing the lens at waist height. Hold the pose
// stationary to isolate reacquisition from the physical turn response.
async function walkByScenario(x,{gap=400,person=wearer,blocked=false,cm=130}={}) {
  const f=fixture();
  let i=0;
  const send=(xs,vs,opts={})=>{
    const j=i++;
    return f(xs,vs,{ms:50,age:15+50*(j%4),radioBlock:10+Math.floor(j/4),cm:130,...opts});
  };
  for(let k=0;k<5;k++)await send([.30],[wearer]);
  for(let k=0;k<gap/50;k++)await send([],[]);
  const seen=[];
  for(let k=0;k<7;k++)seen.push(await send([x],[person],{cm,blocked}));
  return seen;
}
test('verified close walk-by returns without a one-second bearing cliff',async()=>{
  for(const [gap,x] of [[400,.46],[400,.48],[400,.55],[500,.62],[650,.68]]) {
    const seen=await walkByScenario(x,{gap});
    assert.equal(seen[2].identity,'matched');
    assert.ok(seen.slice(0,2).every(s=>!s.v&&!s.w&&!s.target));
    assert.ok(seen.findIndex(s=>s.target)>=2 && seen.findIndex(s=>s.target)<=4);
    assert.ok(seen.every(s=>!s.v));
    if(x>=.55)assert.ok(seen[4].w>0);
  }
});
test('a walk-by cannot override identity, reachable angle, minimum range or turn clearance',async()=>{
  for(const opts of [{person:rival},{person:null},{blocked:true},{cm:104}]) {
    const seen=await walkByScenario(.55,opts);
    assert.ok(seen.every(s=>!s.v&&!s.w),JSON.stringify(opts));
  }
  const far=await walkByScenario(.9);
  assert.ok(far.every(s=>!s.v&&!s.w&&!s.target));
  assert.ok(far.some(s=>s.reason==='Paused · checking new bearing'));
});
