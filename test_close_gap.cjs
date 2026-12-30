'use strict';
const {test}=require('node:test');
const assert=require('node:assert/strict');
const {deflateSync}=require('node:zlib');
const {makeRunner}=require('./follow_runner.js');
const standingScan=require('./follow_fixture.cjs');
const layout=require('./geometry.json');

// Simulated drive receipts. Test the full supervised radio -> identity ->
// pivot path without sending any hardware commands.
async function walkBy(kind) {
  const step=makeRunner({supervised:true}), rows=[],trace=[];
  const grid={id:1,width:200,height:200,resolution:.02,origin:[-2,-2,0],
    cells:deflateSync(Buffer.alloc(40000)).toString('base64')};
  let dispatch;
  const tag=Buffer.alloc(512,1).toString('base64');
  for(let i=1;i<=46;i++) {
    const t=10000+i*25, f=Math.floor(i*25*30/1000);
    const stamp=10000+Math.floor(f*1000/30)-36;
    const missing=f===30 || (f===31 && kind==='double');
    const boxes=kind==='low' || !missing ? [[.19,.04,.43,.92,.94]] : [];
    const points=i<=12 ? standingScan(.31,1.025) : standingScan();
    if (kind==='hit' && i===40) points.push([0,.3,47]);
    rows.push([t-3,1,i,i===40 && kind==='low'?124:130],[t-2,2,i,130]);
    const rpm=dispatch?.w ? [-5,5] : [0,0];
    const pose=[0,0,0];
    const o=await step({mono:t,seq:i,dispatch,enabled:true,generation:1,after:0,layout,spacing:13,height:80,
      grid:i===1?grid:null,radio:{epoch:'live',now:t,online:[1,2],rows:rows.slice(-96)},
      camera:{frame:f+1,periodMs:33,stamp,boxes,reid:boxes.map(()=>tag)},
      sensors:{clock_ms:t,ros:{online:true},drive:{level:1,armed:true,online:true,rpm,rpm_stamp_ms:t-15},
        mapping:{id:1,reset:{ticket:1},pose,odom_pose:pose,odom_stamp_ms:t-30,pose_stamp_ms:t-30,
          pose_received_ms:t-20,wheels_online:true},lidar:{id:i,stamp:(t-60)/1000,points}}});
    assert(o.active);assert.equal(o.v,0);
    trace[i]=o;
    dispatch={seq:i,v:o.v,w:kind==='brake'&&i===39?0:o.w,at:t,until:t+o.remaining};
  }
  return trace;
}

test('one empty image can only slow a confirmed pivot within its original grant',async()=>{
  const r=await walkBy('single');
  assert(r[39].w<r[40].w && r[40].w<=r[41].w && r[41].w<0);
  assert.equal(r[40].stamp,r[39].stamp);
  assert(r[40].remaining+25<=r[39].remaining && r[41].remaining+25<=r[40].remaining);
  assert.equal((await walkBy('double'))[42].w,0);
  for(const kind of ['brake','hit'])assert.equal((await walkBy(kind))[40].w,0,kind);
});

test('a borderline low reading brakes first, then reacquires after four fresh pairs',async()=>{
  const r=await walkBy('low');
  assert(r[39].w<0);
  for(let i=40;i<44;i++)assert.equal(r[i].w,0);
  assert(r[44].rangeRecovered && r[44].w<0 && r[44].stamp>r[40].stamp);
});

test('after a close visual gap, reject a sole opposite-side bystander and recover the original bearing',async()=>{
  // Drive the real decision worker with synthetic telemetry and a clear grid.
  // A constant tag at 1.30 m cannot identify who is in a camera rectangle.
  const step=makeRunner();
  const grid={id:1,width:200,height:200,resolution:.02,origin:[-2,-2,0],
    cells:deflateSync(Buffer.alloc(200*200)).toString('base64')};
  const rows=[];
  const history=new Map();
  for (let ms=100;ms<=3000;ms+=100) {
    const t=10000+ms;
    const center=ms===500 || (ms>=1000 && ms<=2000) ? null :
      ms<=900 ? .30 : ms<=2500 ? .70 : .31;
    const boxes=center===null ? [] : [[center-.09,.01,center+.09,1,.9]];
    if (ms%200===100) rows.push([t-41,1,ms,153],[t-40,2,ms,153]);
    const out=await step({
      mono:t,enabled:true,generation:1,after:0,layout,spacing:13,height:80,
      grid:ms===100 ? grid : null,
      radio:{epoch:'tag',now:t,online:[1,2],rows:rows.slice(-24)},
      camera:{frame:ms,stamp:t-40,boxes,reid:boxes.map(()=>Buffer.alloc(512,center===.70?255:1).toString('base64'))},
      sensors:{clock_ms:t,ros:{online:true},
        drive:{level:1,armed:true,online:true,rpm:[0,0],rpm_stamp_ms:t-20},
        mapping:{id:1,reset:{ticket:1},pose:[0,0,0],pose_stamp_ms:t-73,
          pose_received_ms:t-70,wheels_online:true},
        lidar:{id:ms,stamp:(t-50)/1000,points:Array.from({length:40},(_,i)=>[i-20,4])}}
    });
    history.set(ms,out);
    assert.ok(out.active,'unexpected termination at '+ms+' ms, '+out.reason);
    assert.equal(out.v,0,'walk-by is inside the following distance');
  }
  assert.ok(history.get(400).w<0);
  assert.equal(history.get(500).w,0);
  assert.ok(history.get(600).w<0);
  const original=history.get(900);
  assert.ok(original.w<0 && original.target.y>0);
  for (let ms=1000;ms<=2500;ms+=100) {
    const out=history.get(ms);
    assert.equal(out.w,0,'unexpected steering at '+ms+' ms');
    assert.equal(out.stamp,original.stamp,'lost target was replaced at '+ms+' ms');
    if (ms>=2100) assert.equal(out.target,null,'bystander assigned the tag at '+ms+' ms');
  }
  assert.equal(history.get(2600).w,0,'a single returning frame must not release the brake');
  const recovered=history.get(3000);
  assert.ok(recovered.w<0 && recovered.target?.y>0 && recovered.stamp>original.stamp,
    'fresh observations near the original bearing must restore the correct turn');
});
