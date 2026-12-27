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

const {gridHeader, decodeGrid} = require('./route_grid.js');
const {decodeMapPixels} = require('./map_png.js');
const {gridFromPixels} = require('./web/map.js');
const meta = {version:1, instance:'a'.repeat(32), ticket:5, id:83,
  width:16, height:16, resolution:.05, origin:[0,0,0]};
function packet(data=Buffer.alloc(256), changes={}, compressed=deflateSync(data)) {
  const body = Buffer.concat([Buffer.alloc(4), Buffer.from(JSON.stringify({...meta,...changes})+'\n'), compressed]);
  body.writeUInt32BE(crc32(body.subarray(4)));
  return body;
}
const decode = p=>decodeGrid(gridHeader(p));

test('native map agrees with indexed PNG decode',()=>{
  const original = JSON.parse(tile());
  assert.deepEqual(decode(packet()), gridFromPixels(decodeMapPixels(original),16,16,original,1));
});

test('native parity over 84 maps, all strides, rotated origins, pinholes and walls',()=>{
  const red = Array.from({length:256},(_,v)=>{
    const f=177-137*(v/100);
    return v>100 ? 18 : f%1===.5 && Math.floor(f)%2===0 ? Math.floor(f) : Math.round(f);
  });
  let seed=23;
  for(let n=0;n<84;n++){
    const width=64+640*(n%7)+n%9, height=21+n%11;
    const changes={width,height,resolution:n%3?.01:.05,origin:[-12.3,99.16,n/40]};
    const raw=Buffer.alloc(width*height), pixels=Buffer.alloc(raw.length);
    for(let j=0;j<raw.length;j++){
      seed=(Math.imul(seed,1664525)+1013904223)>>>0;
      raw[j]=n%4===0 ? seed>>>24 : n%4===1 ? 255 : 0;
    }
    raw[10*width+8]=n%4===1 ? 100 : 255;
    if(n%4===3)raw[10*width+13]=255;
    for(let y=0;y<height;y++)for(let x=0;x<width;x++)pixels[(height-y-1)*width+x]=red[raw[y*width+x]];
    assert.deepEqual(decode(packet(raw,changes)),gridFromPixels(pixels,width,height,{...meta,...changes},1));
  }
});

test('malformed metadata, damaged, trailing, truncated and oversized streams fail closed',()=>{
  for(const changes of [{version:2},{instance:''},{ticket:-1},{id:0},{id:2**53},{width:0},{width:4097},
    {width:4096,height:4096},{height:1,width:2048},{resolution:.009},{resolution:.21},{origin:[0,1,null]}])
    assert.throws(()=>decode(packet(undefined,changes)));
  const p=packet(), packed=deflateSync(Buffer.alloc(256));
  for(const damage of [0,14,p.length-1]){
    const bad=Buffer.from(p);bad[damage]^=1;
    assert.throws(()=>decode(bad));
  }
  for(const packedBad of [packed.subarray(0,-1),Buffer.concat([packed,packed]),
    deflateSync(Buffer.alloc(255)),deflateSync(Buffer.alloc(1000000))])
    assert.throws(()=>decode(packet(undefined,{},packedBad)));
});

test('local worker rejects old revisions, resets, wrong instance and incomplete data',async t=>{
  const requests=[];
  let body=packet(), truncate=false;
  const server=http.createServer((req,res)=>{
    requests.push([req.method,req.url,req.headers['accept-encoding'],req.headers['x-botbox-grid']]);
    res.writeHead(200,{'Content-Type':'application/octet-stream','Content-Length':body.length,'Connection':'close'});
    res.end(truncate ? body.subarray(0,30) : body);
  });
  server.listen(0,'127.0.0.1');
  await once(server,'listening');
  const worker=new Worker(require.resolve('./route_runner.js'),{env:{...process.env,
    BOTBOX_DASHBOARD_URL:'http://127.0.0.1:'+server.address().port}});
  t.after(async()=>{await worker.terminate();server.close()});
  async function grid(changes={}){
    const reply=once(worker,'message',{signal:AbortSignal.timeout(4000)});
    worker.postMessage({type:'grid',request:{...meta,...changes}});
    return (await reply)[0];
  }
  const first=await grid();
  assert.equal(first.type,'grid',first.reason);
  assert.equal(first.id,83);
  assert.deepEqual(first.grid.free,new Uint8Array(256).fill(1));
  assert.equal((await grid({id:82})).type,'superseded');
  for(const mismatch of [{id:84},{ticket:6},{instance:'b'.repeat(32)}])
    assert.equal((await grid(mismatch)).type,'error');
  // Incompressible cells exceed a single HTTP read.
  const data=require('node:crypto').randomBytes(520*520);
  body=packet(data,{width:520,height:520,id:84,origin:[-5,3,1]});
  const next=await grid({id:84});
  assert.deepEqual(next.grid.free,decode(body).free);
  assert.deepEqual(next.grid.origin,[-5,3,1]);
  truncate=true;
  const rejected=await grid({id:84});
  assert.equal(rejected.type,'error');
  assert.match(rejected.reason,/grid unavailable/);
  assert.deepEqual(requests,Array(7).fill(['GET','/api/route/grid','identity','1']));
});
