'use strict';
const {test}=require('node:test');
const assert=require('node:assert/strict');
const {trackingRange,createRangeSmoother}=require('./web/uwb.js');

function fixture(){
  const smooth=createRangeSmoother();
  const rows=[];
  return (now,added=[],options={})=>{
    rows.push(...added);
    const pkt={epoch:'tag',link_generation:1,now,online:[1,2],...options};
    const raw=trackingRange(rows.slice(-24),pkt,now,now,13,80);
    const result=smooth(raw,now);
    if(!raw || raw.awaitingSample || raw.age>=380)assert.equal(result,raw);
    else {
      for(const key of Object.keys(raw))assert.equal(result[key],raw[key],key);
      assert.ok(Number.isFinite(result.positionMeters)&&result.positionMeters>=0);
      assert.ok(Math.abs(result.positionMps)<=2);
    }
    return result;
  };
}
function pair(t,b,x,y=x){
  return [[t,1,b,x],[t,2,b,y]];
}

test('range changes stay bounded at 5 and 10 Hz during a long jump and drop, including intermediate control ticks',()=>{
  for(const period of [100,200]){
    const read=fixture();
    let prior,peak=0;
    for(let t=0;t<period*24;t+=50){
      const b=Math.floor(t/period), cm=b<5?240:b<13?650:110;
      const r=read(t,t%period===0?pair(t,b,cm):[]);
      if(prior){
        assert.ok(Math.abs(prior.positionMeters-r.positionMeters)<=.1+1e-9);
        peak=Math.max(peak,Math.abs(prior.estimateMeters-r.estimateMeters));
      }
      if(b===13){
        assert.ok(r.near<.95 && r.latest<.95 && r.positionMeters>.95);
        assert.equal(r.age,t%period);
      }
      prior=r;
    }
    assert.ok(peak>.6);
  }
});

test('ordinary walking does not accumulate lag and repeated samples never extend the radio clock',()=>{
  for(const period of [100,200]){
    const read=fixture();
    let prev;
    for(let t=0;t<=3000;t+=50){
      const b=Math.floor(t/period), cm=Math.round(Math.hypot(80,180+t*.1));
      const r=read(t,t%period===0?pair(t,b,cm):[]);
      if(t>=1250) assert.ok(Math.abs(r.positionMeters-(1.8+t*.001))<.025);
      assert.equal(r.at,b*period);
      prev=r;
    }
    const old=read(3200);
    assert.equal(old.at,prev.at);
    assert.equal(old.positionMeters,read(3379).positionMeters);
    assert.equal(read(3380).positionMeters,undefined);
    assert.equal(read(3900),null);
  }
});

test('a second receiver replaces the provisional observation without counting the round twice',()=>{
  const full=fixture(), partial=fixture();
  for(let b=0;b<10;b++){
    const t=b*200;
    const extra=b===6?45:0;
    const rows=[[t,1,b,260+extra],[t+3,2,b,262-extra]];
    const both=full(t+3,rows);
    partial(t,[rows[0]]);
    const merged=partial(t+3,[rows[1]]);
    assert.equal(merged.positionMps,both.positionMps);
    assert.equal(merged.at,both.at);
    assert.equal(merged.block,both.block);
    assert.equal(merged.latest,both.latest);
    // Consume more camera ticks between readings on the split-USB path.
    for(let offset=50;offset<=150;offset+=50)partial(t+offset);
    assert.ok(Math.abs(partial(t+180).positionMeters-full(t+180).positionMeters)<1e-8);
  }
});

test('block wrap, stale gaps, changed geometry, epoch or link reset the filtered position immediately',()=>{
  for(const changed of [{block:1},{height:90},{spacing:19},{epoch:'new'},{link:3},{at:1600,now:1600}]){
    const smooth=createRangeSmoother();
    const base={epoch:'x',block:9,link:2,height:80,spacing:13,age:0,at:1000,estimateMeters:3,radialMps:0,latest:3};
    smooth(base,1000);
    const r={...base,block:10,at:1050,estimateMeters:5,latest:5,...changed};
    assert.equal(smooth(r,r.now??1050).positionMeters,5);
  }
  const read=fixture();
  read(0,pair(0,1,220));
  assert.equal(read(200,[],{link_generation:2,link_since:{1:150,2:150}}),null);
  const fresh=read(250,[[245,2,2,400]],{link_generation:2,link_since:{1:150,2:150}});
  assert.equal(fresh.positionMeters,fresh.estimateMeters);
  assert.equal(fresh.source,1);
});

test('radio uncertainty reduces correction size without masking a close reading',()=>{
  function delta(noise){
    const smooth=createRangeSmoother();
    const base={epoch:'a',link:2,block:5,at:0,age:0,spacing:13,height:80,estimateMeters:1.3,latest:1.3,radialMps:0};
    smooth(base,0);
    const q=smooth({...base,at:200,block:6,estimateMeters:1.0,latest:.80,near:.72,uncertaintyM:noise},200);
    assert.equal(q.latest,.80);
    assert.equal(q.near,.72);
    return 1.3-q.positionMeters;
  }
  assert.ok(delta(0)>delta(.8) && delta(.8)>0);
});

test('varying snapshot latency cannot turn a repeated radio report into a fresh position',()=>{
  const smooth=createRangeSmoother();
  function sample(tick,delay,t,b,cm) {
    const r=trackingRange(pair(t,b,cm),{epoch:'tag',online:[1,2],now:tick+delay},tick,tick,13,80);
    return smooth(r,tick);
  }
  sample(1000,1,980,5,200);
  const a=sample(1200,1,1180,6,800);
  const b=sample(1250,7,1180,6,800);
  assert.equal(a.sampleAt,b.sampleAt);
  assert.ok(b.at<a.at && b.age>a.age);
  assert.ok(Math.abs(b.positionMeters-a.positionMeters)<=.100001);
  assert.ok(b.positionMeters<3 && b.estimateMeters>7);
});

test('a nonprojectable observation brakes immediately without inventing a previous position at zero',()=>{
  const smooth=createRangeSmoother();
  const read=(t,cm)=>smooth(trackingRange(pair(t,t,cm),{epoch:'tag',online:[1,2],now:t},t,t,13,80),t);
  read(1000,500);
  const bad=read(1200,79);
  assert.equal(bad.near,0);
  assert.equal(bad.positionMeters,undefined);
  const data=read(1400,153);
  assert.equal(data.positionMeters,data.estimateMeters);
});

test('the Follow dot smooths an outward step while the next inward report can still stop the wheels',async()=>{
  const {makeRunner}=require('./follow_runner.js');
  const {deflateSync}=require('node:zlib');
  const layout=require('./geometry.json');
  const reid=[Buffer.from(Array.from({length:512},(_,i)=>i%2 ? 6 : -6)).toString('base64')];
  const grid={id:1,width:200,height:200,resolution:.02,origin:[-2,-2,0],
    cells:deflateSync(Buffer.alloc(200*200)).toString('base64')};
  const step=makeRunner(), results=[];
  for(let i=0;i<17;i++){
    // 136 cm slant at 80 cm height projects to 1.10 m from the axle,
    // inside the 1 m front gap but still outside the 95 cm radio brake.
    const t=10000+i*50, b=Math.floor(i/4), cm=[240,240,450,136,100][b];
    const out=await step({seq:i+1,mono:t,enabled:true,generation:1,after:0,layout,spacing:13,height:80,
      grid:i===0?grid:null,
      radio:{epoch:'tag',link_generation:0,now:t,online:[1,2],rows:pair(t-15-50*(i%4),b,cm)},
      camera:{frame:i+1,stamp:t-40,boxes:[[.44,.03,.56,.72,.89]],reid},
      sensors:{clock_ms:t,ros:{online:true},drive:{level:1,armed:true,online:true,rpm:[0,0],rpm_stamp_ms:t-20},
        mapping:{id:1,reset:{ticket:1},pose:[0,0,0],pose_stamp_ms:t-60,pose_received_ms:t-36,wheels_online:true},
        lidar:{id:Math.floor(i/2)+1,stamp:(t-50*(1+i%2))/1000,points:Array.from({length:41},(_,j)=>[j-20,4])}}});
    assert.ok(out.active,out.reason);
    results.push(out);
  }
  assert.ok(results[7].v>0 && results[11].v>0);
  assert.ok(Math.abs(results[8].target.x-results[7].target.x)<.11);
  assert.ok(results[12].positionMeters>2 && results[12].near>.95 && results[12].near<1.12);
  assert.deepEqual([results[12].v,results[12].w],[0,0]);
  assert.deepEqual([results[16].v,results[16].w],[0,0]);
  assert.match(results[16].reason,/too close/i);
});
