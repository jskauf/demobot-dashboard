const {test}=require('node:test');
const assert=require('node:assert/strict');
const {series, trackingRange}=require('./web/uwb.js');

test('ten reports/s per anchor, paired block order, dropped round, recent close, expiry',()=>{
  const input=[];
  for(let b=0;b<3300;++b) {
    const first=b%2+1;
    for(const a of [first,3-first]) input.push([b*100+(a===first?0:2),a,b,
      b===3280 && a===1?null:b===3298 && a===2?64:200+a]);
  }
  for (const roll of [1000,3000,5000,10000]){
    const paired=series(input,30000,roll)[2];
    assert.equal(paired.length,3000);
    assert.equal(paired[0].avg,201.5);
    assert.equal(paired[2980].v,null);
    assert.equal(paired.at(-1).v,201.5);
  }
  const recent=input.slice(-24);
  const packet={online:[1,2],now:329922};
  const result=trackingRange(recent,packet,100,100,13,0);
  assert.equal(result.source,2);
  assert.equal(result.age,20);
  assert.equal(result.near,.64);
  assert.equal(trackingRange(recent,packet,100,930,13,0),null);
});
