'use strict';
const {test}=require('node:test');
const assert=require('node:assert/strict');
const {deflateSync}=require('node:zlib');
const {makeRunner}=require('./follow_runner.js');
const standingScan=require('./follow_fixture.cjs');
const layout=require('./geometry.json');

// Exercise the supervisor protocol, OSNet enrollment, real range smoother,
// grid planner and wheel receipts in the same loop. No motor or camera I/O.
async function replay({side=1,scenario='search',supervised=true}={}) {
  const step=makeRunner({supervised}), rows=[], trace=[];
  const grid={id:1,width:400,height:400,resolution:.02,origin:[-4,-4,0],
    cells:deflateSync(Buffer.alloc(160000)).toString('base64')};
  let dispatch;
  const owner=Buffer.alloc(512,1).toString('base64'), other=Buffer.alloc(512,255).toString('base64');
  const bend=scenario==='bend';
  for(let i=1;i<=100;i++) {
    const t=10000+i*25, f=Math.floor(i*25*30/1000);
    const stamp=10000+Math.floor(f*1000/30)-36;
    const x=bend ? .5 : .5-side*(.19+Math.min(.145,Math.max(0,f-19)*.0145));
    const gone=f>=30 && (scenario!=='return' && scenario!=='other' || f<43);
    const boxes=gone ? [] : [[x-.11,.04,x+.11,.92,.94]];
    const points=i<=12 ? standingScan(x,bend?2.99:1.328) : standingScan();
    if (scenario==='hit' && i>=55) points.push([0,.22,47]);
    if (bend) points.push([-7*side,1.1,47]);
    const cm=bend ? 310 : 155;
    rows.push([t-3,1,i,cm],[t-2,2,i,cm]);
    const rpm=dispatch?.w ? [-5*side,5*side] : [0,0];
    const yaw=bend ? 0 : side*(.004*Math.min(i,40)+.004*Math.max(0,i-50));
    const pose=[0,0,yaw+(scenario==='yaw' && i>=55 ? .22*side : 0)];
    const symbol=scenario==='other' && f>=43 ? other : owner;
    const o=await step({mono:t,seq:i,dispatch,enabled:!(scenario==='pause'&&i>=55),generation:1,after:0,layout,spacing:13,height:80,
      grid:i===1?grid:null,radio:{epoch:'live',now:t,online:[1,2],rows:rows.slice(-96)},
      camera:scenario==='offline'&&i>=55?null:{frame:f+1,periodMs:33,stamp,boxes,reid:boxes.map(()=>symbol)},
      sensors:{clock_ms:t,ros:{online:true},drive:{level:1,armed:true,online:true,rpm,rpm_stamp_ms:t-15},
        mapping:{id:1,reset:{ticket:1},pose,odom_pose:pose,odom_stamp_ms:t-30,pose_stamp_ms:t-30,
          pose_received_ms:t-20,wheels_online:true},lidar:{id:i,stamp:(t-60)/1000,points}}});
    assert(o.active,o.reason);
    trace[i]=o;
    dispatch={seq:i,v:o.v,w:o.w,at:t,until:t+o.remaining};
  }
  return trace;
}
test('loss at either edge brakes, looks once with empty-frame permits and never drives forward',async()=>{
  for (const side of [-1,1]) {
    const r=await replay({side});
    assert(r[39].w*side<0);
    assert(r.slice(40,49).every(o=>!o.v&&!o.w));
    const moving=r.slice(40).filter(o=>o.w);
    assert(moving.length>3);
    assert(moving.every(o=>o.searching && !o.v && o.w*side<0 && Math.abs(o.w)<=.24 &&
      o.remaining<=75 && !o.target && o.stamp===r[39].stamp));
    assert(r.slice(85).every(o=>!o.v&&!o.w));
  }
});
test('a detour steers away under the speed limit and is revoked on loss',async()=>{
  for (const side of [-1,1]) {
    const r=await replay({scenario:'bend',side});
    assert(r.slice(20,40).some(o=>o.detour && o.w*side>0 && o.v>0 && o.v<=.32));
    assert(r.slice(40).every(o=>!o.v&&!o.w&&!o.trailSize));
  }
});
test('a new obstacle, lost camera, yaw limit or loss of supervision ends the look',async()=>{
  for(const scenario of ['hit','pause','offline','yaw']){
    const r=await replay({scenario});
    assert(r[53].searching && r[53].w<0,scenario);
    assert(r.slice(55).every(o=>!o.w&&!o.v),scenario);
  }
  const r=await replay({supervised:false});
  assert(r.slice(40).every(o=>!o.searching));
});
test('a returning box terminates search and must prove identity before following',async()=>{
  const wrong=await replay({scenario:'other'}), right=await replay({scenario:'return'});
  for (const r of [wrong,right]) {
    assert(r[54].searching);
    assert(r.slice(58,60).every(o=>!o.v&&!o.w&&!o.searching));
  }
  assert(wrong.slice(58).every(o=>!o.v&&!o.w&&!o.target));
  assert(right.slice(60).some(o=>o.target && o.w<0 && !o.searching));
});
