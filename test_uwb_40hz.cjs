const {test}=require('node:test');
const assert=require('node:assert/strict');
const {series,trackingRange,createRangeSmoother}=require('./web/uwb.js');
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
