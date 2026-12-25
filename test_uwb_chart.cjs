// Unit tests for the pure time-series transform, with no browser or hardware needed.
const fs=require('node:fs');
const assert=require('node:assert/strict');
const src=fs.readFileSync(__dirname+'/web/uwb.js','utf8');
const series=require('node:vm').runInNewContext('('+src.slice(src.indexOf('function series('),src.indexOf('function render()')).trim()+')');
const sample=JSON.parse(fs.readFileSync(__dirname+'/web/uwb-test.json'));
const data=sample.rounds.flatMap(([n,a,b],i)=>[[i*200,1,n,a],[i*200+3,2,n,b]]);
for(const roll of [1000,3000,5000,10000]) {
  const out=series(data,0,roll);
  assert.equal(out[2].length,70);
  for(let i=0;i<70;i++){
    for(let j=0;j<3;j++) {
      const vals=sample.rounds.slice(Math.max(0,i+1-roll/200),i+1).map(([n,a,b])=>[a,b,(a+b)/2][j]);
      assert.equal(out[j][i].avg,vals.reduce((a,b)=>a+b)/vals.length);
      assert.equal(out[j][i].v,vals[vals.length-1]);
    }
  }
}
const mixed=series([[0,1,4,0],[3,2,4,18],[200,1,5,null],[206,2,5,25],[400,2,6,33],[403,1,6,14],[600,1,7,12],[801,2,8,15],[1800,2,7,33],[2010,1,0,56],[2014,2,0,56]],0,3000);
assert.equal(mixed[0][0].avg,0);
assert.equal(mixed[0][1].avg,null);
assert.equal(mixed[0][2].avg,7);
assert.equal(mixed[2].length,4);
assert.equal(mixed[2][0].v,9);
assert.equal(mixed[2][1].v,null);
assert.equal(mixed[2][2].avg,16.25);
assert.equal(mixed[2][3].avg,56);
console.log('Matched sample means, all four smoothing windows, dropouts, zero values, late reports and resets passed.');
