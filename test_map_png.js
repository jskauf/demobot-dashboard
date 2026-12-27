'use strict';

const {test} = require('node:test');
const assert = require('node:assert/strict');
const {crc32, deflateSync} = require('node:zlib');
const {decodeMapPixels} = require('./map_png.js');
const {gridFromPixels} = require('./web/map.js');

function chunk(name, data) {
  const result = Buffer.alloc(12 + data.length);
  result.writeUInt32BE(data.length);
  result.write(name,4,'latin1');
  data.copy(result,8);
  result.writeUInt32BE(crc32(result.subarray(4,-4)),result.length-4);
  return result;
}
const free = [177,196,194], wall = [40,63,65], unknown = [18,28,35], pad = [0,0,0];
function fixture({
  width=5, height=2, depth=2, format=3, interlace=0, colors=[free,wall,unknown,pad],
  rows=[0,0b00011000,0b01000000,0,0b10010010,0b00000000], suffix=[],
}={}) {
  const header = Buffer.alloc(13);
  header.writeUInt32BE(width);
  header.writeUInt32BE(height,4);
  header.set([depth,format,0,0,interlace],8);
  const data = Buffer.concat([deflateSync(Buffer.from(rows)),Buffer.from(suffix)]);
  const png = Buffer.concat([Buffer.from('89504e470d0a1a0a','hex'),chunk('IHDR',header),
    chunk('PLTE',Buffer.from(colors.flat())),chunk('IDAT',data.subarray(0,3)),
    chunk('IDAT',data.subarray(3)),chunk('IEND',Buffer.alloc(0))]);
  return {id:77, width,height,origin:[1,-2,0],resolution:.01,png:png.toString('base64')};
}

test('dashboard PNG with row padding, multiple chunks and a black palette tail keeps all classifications', () => {
  const tile = fixture(), expected = Buffer.from([177,40,18,177,40,18,40,177,18,177]);
  const pixels = decodeMapPixels(tile);
  assert.deepEqual(pixels,expected);
  const grid = gridFromPixels(pixels,tile.width,tile.height,tile,1);
  assert.deepEqual([...grid.free],[0,0,1,0,1,1,0,0,1,0]);
  assert.deepEqual([...grid.unknown],[1,0,0,1,0,0,0,1,0,0]);
});

test('one bit and four bit packed indices keep row boundaries and remapped colors', () => {
  assert.deepEqual([...decodeMapPixels(fixture({depth:1,colors:[wall,unknown],
    rows:[0,0x80,0,0x08]}))],[18,40,40,40,40,40,40,40,40,18]);
  assert.deepEqual([...decodeMapPixels(fixture({width:3,depth:4,
    rows:[0,0x12,0x00,0,0x22,0x10]}))],[40,18,177,18,18,40]);
});

test('8-bit indices and every PNG filter decode into identical top-down rows', () => {
  const tile = fixture({width:4,height:5,depth:8,colors:[free,[176,195,193],[174,193,191]],
    rows:[0,0,2,1,1, 1,0,2,255,0, 2,0,0,0,0, 3,0,1,0,0, 4,0,0,0,0]});
  assert.deepEqual([...decodeMapPixels(tile)],Array(5).fill([177,174,176,176]).flat());
});

test('malformed geometry and unexpected PNG formats cannot become navigable', () => {
  for (const changes of [{width:4},{width:0},{width:2049},{height:1.5},{height:Infinity},
    {origin:[1,0,NaN]}, {resolution:0},{resolution:1},{png:'bad'},{png:'a'.repeat(6300000)}]) {
    assert.throws(()=>decodeMapPixels({...fixture(),...changes}));
  }
  for (const changes of [{interlace:1},{format:2},{depth:3},{rows:[5,0,0,0,0,0]}]) {
    assert.throws(()=>decodeMapPixels(fixture(changes)));
  }
});

test('padded, missing, invalid, or reordered palette colors fail closed', () => {
  for (const changes of [{colors:[]},{colors:[free,wall]},{colors:[free,wall,[255,255,255]]},
    {colors:[free,unknown,wall]}, {colors:[free,pad,unknown]}, {rows:[0,255,0,0,0,0]}]) {
    assert.throws(()=>decodeMapPixels(fixture(changes)), /palette/);
  }
});

test('CRC failures, truncation, trailing data and overlong decompression fail closed', () => {
  const tile=fixture(), file=Buffer.from(tile.png,'base64');
  const corrupt=Buffer.from(file);
  corrupt[42]^=1;
  for (const bytes of [corrupt,file.subarray(0,-2),Buffer.concat([file,Buffer.alloc(1)])]) {
    assert.throws(()=>decodeMapPixels({...tile,png:bytes.toString('base64')}));
  }
  for (const changes of [{rows:[0,0,0]}, {rows:new Uint8Array(3000)}, {suffix:[0,0]}]) {
    assert.throws(()=>decodeMapPixels(fixture(changes)));
  }
});

test('worker publishes the exact new revision, discards stale plan requests and rejects corrupt updates', async t => {
  const {Worker} = require('node:worker_threads');
  const {once} = require('node:events');
  const tile = fixture({width:128,height:128,depth:1,colors:[free],rows:new Uint8Array(128*17)});
  tile.origin=[-1,-1,0];
  tile.resolution=.02;
  // The planner requests a native grid with a revision, epoch and reset ticket.
  // Retain the image as an independent reference for the decoded free cells.
  const {png, ...geometry} = tile;
  const meta = {...geometry, version:1, instance:'a'.repeat(32), ticket:5};
  function gridPacket(id) {
    const header = Buffer.from(JSON.stringify({...meta,id})+'\n');
    const data = deflateSync(Buffer.alloc(tile.width * tile.height));
    const body = Buffer.concat([Buffer.alloc(4), header, data]);
    body.writeUInt32BE(crc32(body.subarray(4)));
    return body;
  }
  const broken = gridPacket(79);
  broken[broken.length-1] ^= 1;
  const worker = new Worker(`
    const {workerData} = require('node:worker_threads');
    globalThis.fetch = async url => {
      if (url.pathname !== '/api/route/grid') throw new Error('Unexpected request');
      const body = workerData.tiles.shift();
      return new Response(body, {headers:{'Content-Type':'application/octet-stream',
        'Content-Length':String(body.length)}});
    };
    require(workerData.runner);
  `, {eval:true, workerData:{runner:require.resolve('./route_runner.js'),
    tiles:[gridPacket(77),gridPacket(78),broken]}});
  t.after(()=>worker.terminate());
  async function exchange(packet) {
    const next=once(worker,'message',{signal:AbortSignal.timeout(3000)});
    worker.postMessage(packet);
    return (await next)[0];
  }
  for (const id of [77,78]) {
    const msg=await exchange({type:'grid',request:{...meta,id}});
    assert.equal(msg.type,'grid');
    assert.equal(msg.id,id);
    assert.equal(msg.grid.free.length,128*128);
    assert(msg.grid.free.every(x=>x===1));
    assert.deepEqual(msg.grid.free,gridFromPixels(decodeMapPixels(tile),128,128,tile,1).free);
  }
  const request={generation:1,mapId:77,pose:[0,0,0],goals:[[.5,0]],
    first:0,returnIndex:-1,obstacles:[],remembered:[],radius:.45,
    footprint:require('./geometry.json').footprint};
  worker.postMessage({type:'plan',request});
  const reply=await exchange({type:'plan',request:{...request,mapId:78,generation:2}});
  assert.equal(reply.type,'plan');
  assert.equal(reply.result.mapId,78);
  assert.equal(reply.result.generation,2);
  assert.deepEqual(reply.result.legs,[[[.5,0]]]);
  assert.equal((await exchange({type:'grid',request:{...meta,id:79}})).type,'error');
});
