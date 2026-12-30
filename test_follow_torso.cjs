'use strict';
const {test}=require('node:test');
const assert=require('node:assert/strict');
const {deflateSync}=require('node:zlib');
const {makeRunner}=require('./follow_runner.js');
const layout=require('./geometry.json');

const vector=Buffer.alloc(512,6).toString('base64');
const grid={id:1,width:200,height:200,resolution:.02,origin:[-2,-2,0],
  cells:deflateSync(Buffer.alloc(200*200)).toString('base64')};
async function replay(torsoX,top=0,lastHint=8) {
  const step=makeRunner(), trace=[];
  for(let seq=1;seq<=8;seq++) {
    const t=10000+seq*50;
    const rect=[.21,top,.39,.9,.95];
    const out=await step({seq,mono:t,enabled:true,generation:1,after:0,layout,spacing:13,height:80,
      grid:seq===1?grid:null,
      radio:{epoch:'tag',link_generation:0,now:t,online:[1,2],rows:[[t-41,1,seq,140],[t-40,2,seq,140]]},
      camera:{frame:seq,stamp:t-40,boxes:[rect],reid:[vector],torsoX:seq<=lastHint?torsoX:undefined},
      sensors:{clock_ms:t,ros:{online:true},drive:{level:1,armed:true,online:true,rpm:[0,0],rpm_stamp_ms:t-20},
        mapping:{id:1,reset:{ticket:1},pose:[0,0,0],pose_stamp_ms:t-73,pose_received_ms:t-70,wheels_online:true},
        lidar:{id:seq,stamp:(t-50)/1000,points:Array.from({length:40},(_,i)=>[i-20,4])}}});
    assert.ok(out.active,out.reason);
    assert.deepEqual(rect,[.21,top,.39,.9,.95]);
    assert.ok(!('torsoX' in out));
    trace.push(out.bearingError);
  }
  return trace;
}

test('only a verified clipped wearer gets a bounded bearing adjustment',async()=>{
  const raw=await replay(), refined=await replay(.34);
  assert.deepEqual(refined.slice(0,5),raw.slice(0,5));
  assert.ok(refined.at(-1)>0 && refined.at(-1)<raw.at(-1));
  assert.deepEqual(await replay(.325),refined);
  assert.equal((await replay(.34,0,7)).at(-1),raw.at(-1));
  assert.deepEqual(await replay(.34,.1),await replay(undefined,.1));
  assert.deepEqual(await replay(.38),raw);
  assert.deepEqual(await replay(NaN),raw);
});
