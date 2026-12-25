'use strict';
const test = require('node:test');
const assert = require('node:assert/strict');
const http = require('node:http');
const {once} = require('node:events');
const {Worker} = require('node:worker_threads');
const {crc32,deflateSync} = require('node:zlib');

// Synthetic indexed PNG with one known-free palette entry.
function tile() {
  function chunk(type, data) {
    const out=Buffer.alloc(12+data.length);
    out.writeUInt32BE(data.length); out.write(type,4); data.copy(out,8);
    out.writeUInt32BE(crc32(out.subarray(4,-4)),out.length-4);
    return out;
  }
  const header=Buffer.alloc(13);
  header.writeUInt32BE(16); header.writeUInt32BE(16,4); header[8]=8; header[9]=3;
  const png=Buffer.concat([Buffer.from('89504e470d0a1a0a','hex'),chunk('IHDR',header),
    chunk('PLTE',Buffer.from([177,196,194])),chunk('IDAT',deflateSync(Buffer.alloc(17*16))),
    chunk('IEND',Buffer.alloc(0))]).toString('base64');
  return JSON.stringify({id:83,width:16,height:16,origin:[0,0,0],resolution:.05,png,
    padding:'x'.repeat(260000)});
}

test('loopback planner reads large plain map JSON and rejects an incomplete next grid',async t=>{
  const requests=[];
  const body=tile();
  const server=http.createServer((req,res)=>{
    requests.push([req.method,req.url,req.headers['accept-encoding']]);
    res.writeHead(200,{'Content-Length':Buffer.byteLength(body),'Connection':'close'});
    res.end(requests.length===1?body:body.slice(0,1000));
  });
  server.listen(0,'127.0.0.1');
  await once(server,'listening');
  const worker=new Worker(require.resolve('./route_runner.js'),{env:{...process.env,
    BOTBOX_DASHBOARD_URL:'http://127.0.0.1:'+server.address().port}});
  t.after(async()=>{await worker.terminate();server.close()});
  async function grid(){
    const reply=once(worker,'message',{signal:AbortSignal.timeout(4000)});
    worker.postMessage({type:'grid'});
    return (await reply)[0];
  }
  const first=await grid();
  assert.equal(first.type,'grid',first.reason);
  assert.equal(first.id,83);
  assert.ok(first.grid.free.length>0);
  const next=await grid();
  assert.equal(next.type,'error');
  assert.match(next.reason,/grid unavailable/);
  assert.deepEqual(requests,Array(2).fill(['GET','/api/map','identity']));
});
