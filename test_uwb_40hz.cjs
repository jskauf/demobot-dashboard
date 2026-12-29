const {test}=require('node:test');
const assert=require('node:assert/strict');
const {series,trackingRange,createRangeSmoother}=require('./web/uwb.js');
test('a near hit stays in the brake history and only fresh paired rounds can support recovery',()=>{
  const rows=[];
  for(let b=0;b<=5;b++) for (const id of [1,2]) rows.push([1000+25*b+id,id,b,b===1&&id===1?124:140]);
  const sample=(input,now=1127,updates={})=>trackingRange(input,{online:[1,2],now,...updates},now,now,13,80);
  const confirmed=sample(rows);
  assert(confirmed.near<.95 && confirmed.recovered && confirmed.lowAt===1026);
  assert(!sample(rows.slice(0,-2),1102).recovered);
  assert(!sample(rows,1210).recovered);
  assert(!sample(rows,1127,{online:[1]}).recovered);
  assert(!sample(rows,1127,{link_since:{2:1050}}).recovered);
  assert(!sample(rows.filter(r=>r[0]!==1077)).recovered);
  assert(!sample([...rows,[1053,1,2,115]]).recovered);
  assert(!sample(rows.map(r=>r[3]===124?[...r.slice(0,3),90]:r)).recovered);
});
test('40 Hz keeps a one second fit and proximity evidence for 380 ms',()=>{
  const input=[];
  for(let b=0;b<13200;b++){
    const cm=b===13184?68:(b<13160?240:200);
    input.push([25*b,1,b,cm],[25*b+2,2,b,cm]);
  }
  const now=input.at(-1)[0];
  const packet={online:[1,2],now};
  const range=trackingRange(input.slice(-96), packet,now,now,13,0);
  assert.equal(range.near,.68);
  assert.ok(Math.abs(range.meters-1.967)<1e-8);
  assert.deepEqual(range,trackingRange(input,packet,now,now,13,0));
  assert.equal(series(input,30000,10000)[2].length,12000);
  const smooth=createRangeSmoother();
  for(let b=96;b<=input.length;b+=4){
    const t=input[b-1][0];
    const raw=trackingRange(input.slice(b-96,b),{...packet,now:t},t,t,13,0);
    const sample=smooth(raw,t);
    assert.ok(Number.isFinite(sample.positionMeters));
  }
});
