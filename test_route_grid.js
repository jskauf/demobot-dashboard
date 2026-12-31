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

const {createWaypointPlanner, createRouteController} = require('./web/map.js');
const layout = require('./geometry.json');
const normal = {pose:[0,0,0],goals:[[2,0]],first:0,returnIndex:-1,obstacles:[],
  allowPartial:true,mapId:83,footprint:layout.footprint,
  radius:Math.max(...layout.footprint.map(p=>Math.hypot(...p)))+.055};

function fine(cells, yaw=0) {
  const width=2600,height=300;
  const raw=Buffer.alloc(width*height), image=Buffer.alloc(width*height,177);
  for(const [x,y,value=100] of cells) {
    raw[y*width+x]=value;
    image[(height-1-y)*width+x]=value===255?18:value===100?40:176;
  }
  const c=Math.cos(yaw),s=Math.sin(yaw);
  const g={width,height,resolution:.01,origin:[-13.02*c+1.48*s,-13.02*s-1.48*c,yaw],id:83};
  const grid=decode(packet(raw,g));
  assert.deepEqual(grid,gridFromPixels(image,width,height,g,1));
  return grid;
}

test('same 5 cm block, real occupied square must intersect the padded waypoint corridor',()=>{
  for (const theta of [0,.78]) {
    const p=createWaypointPlanner(),q={...normal,pose:[0,0,theta],goals:[[2*Math.cos(theta),2*Math.sin(theta)]]};
    // The path extends to y=.25. The native sample is at y=.26 to .27.
    const g=fine([[1400,174]],theta);
    assert.equal(g.free[34*g.width+280],0);
    p.prepare(g);
    assert.equal(p.plan(q).straight[0],true);
    const hazard=[Math.cos(theta), Math.sin(theta),0,'LiDAR'];
    assert.notEqual(p.plan({...q,obstacles:[hazard]}).straight?.[0],true);
    assert.notEqual(p.plan({...q,remembered:[hazard]}).straight?.[0],true);
    for(const cells of [[[1400,173]],[[1400,172]],[[1400,174],[1401,172]],
                        [[1400,174],[1401,172,255]],[[1400,174],[1401,172,1]]]) {
      p.prepare(fine(cells,theta));
      const plan=p.plan(q);
      assert.notEqual(plan.straight?.[0],true);
      assert.equal(plan.blocker.source,'occupied');
      assert.deepEqual(plan.blocker.cell,[280,34]);
      assert.equal(plan.blocker.gridId,83);
      assert(Math.abs(plan.blocker.cellSizeM-(cells.length===1 ? .01 : .05))<1e-9);
    }
  }
});

test('turn still blocks when the edge of a single pixel enters the disk',()=>{
  const p=createWaypointPlanner(),q={...normal,goals:[[-1.4,0]]};
  p.prepare(fine([[1255,148]]));
  assert.ok(p.plan(q).legs?.length);
  p.prepare(fine([[1257,148]]));
  const reply=p.plan(q);
  assert.match(reply.error,/At robot.*mapped obstacle/);
  assert.ok(Math.abs(reply.blocker.x+.445)<1e-8);
  assert.ok(Math.abs(reply.blocker.cellSizeM-.01)<1e-9);
});

test('moving an occupied pixel inside the same coarse cell revokes a prior grant',()=>{
  const planner=createWaypointPlanner();
  let request;
  const controller=createRouteController({now:()=>10000,wallClock:()=>10000,requestPlan:q=>{request=q}});
  controller.update({ros:{online:true},drive:{armed:true,online:true,level:0,rpm:[0,0]},
    lidar:{id:1,points:[],stamp:10},mapping:{id:83,wheels_online:true,pose:[0,0,0],
      odom_pose:[0,0,0],pose_stamp_ms:10000,reset:{ticket:3}}},layout);
  const clear=fine([[1400,174]]),blocked=fine([[1400,172]]);
  assert.deepEqual(clear.free,blocked.free);
  controller.setGridId(83,clear);
  controller.start({goals:normal.goals,level:0,first:0,loopToStart:false});
  planner.prepare(clear);
  controller.acceptPlan({...planner.plan(request),mapId:83,generation:request.generation});
  assert.equal(controller.status().legs[0].length,1);
  controller.setGridId(84,clear);
  assert.equal(controller.status().legs[0].length,1);
  controller.setGridId(85,blocked);
  assert.equal(controller.status().legs.length,0);
});

function doorway(edge=194, value=100) {
  const width=3210, height=480, raw=Buffer.alloc(width*height), image=Buffer.alloc(width*height,177);
  const g={width,height,resolution:.01,origin:[0,0,0],id:83};
  for (let y=0;y<height;y++) if (y<edge || y>=295) {
    for (let x=1584;x<1620;x++) {
      raw[y*width+x]=value;
      image[(height-1-y)*width+x]=value===255 ? 18 : 40;
    }
  }
  const grid=decode(packet(raw,g));
  assert.deepEqual(grid,gridFromPixels(image,width,height,g,1));
  return grid;
}
const crossing={...normal,pose:[14,1,0],goals:[[18,1]]};
test('native wall edges recover an offset passage without shrinking the disk or overriding live hits',()=>{
  const p=createWaypointPlanner(), grid=doorway();
  p.prepare({...grid,edges:undefined});
  assert.ok(p.plan(crossing).partial);
  p.prepare(grid);
  const route=p.plan(crossing);
  assert.deepEqual(route.legs[0].at(-1),crossing.goals[0]);
  assert.ok(route.legs[0].length>1);
  const hit=[[16,2.43,0,'LiDAR']];
  for (const q of [{obstacles:hit},{remembered:hit},{radius:normal.radius+.02}]) {
    assert.ok(p.plan({...crossing,...q}).partial);
    assert.deepEqual(p.plan(crossing).legs,route.legs);
  }
  // These narrower doorways revoke the full-disk route but still fit a
  // straight chassis. Require alignment, clear pivots and a fresh sweep.
  for (const narrow of [doorway(195),doorway(194,255),doorway(210)]) {
    p.prepare(narrow);
    const plan=p.plan(crossing);
    assert.equal(plan.passageEntry,1);
    const [a,b]=plan.legs[0], h=Math.atan2(b[1]-a[1],b[0]-a[0]);
    const lane={...crossing,pose:[...a,h],goals:[b],remembered:[]};
    assert.ok(p.checkPivot(lane));
    assert.ok(p.checkPivot({...lane,pose:[...b,h]}));
    assert.equal(p.checkPivot({...lane,pose:[16,2.43,h]}),false);
    assert.ok(p.checkPassage(lane));
    assert.equal(p.checkPassage({...lane,obstacles:hit}),false);
    assert.ok(p.plan({...crossing,remembered:hit}).partial);
  }
  for (const closed of [doorway(240),doorway(240,255),doorway(295)]) {
    p.prepare(closed);
    assert.ok(p.plan(crossing).partial);
  }
});

test('an obstruction growing inside a mixed tile invalidates a carried detour',()=>{
  const clear=doorway(), blocked=doorway(195);
  assert.deepEqual(clear.free,blocked.free);
  assert.deepEqual(clear.single,blocked.single);
  let request;
  const c=createRouteController({now:()=>10000,wallClock:()=>10000,requestPlan:q=>{request=q}});
  c.update({ros:{online:true},drive:{armed:true,online:true,level:0,rpm:[0,0]},
    lidar:{id:1,points:[],stamp:10},mapping:{id:83,wheels_online:true,pose:crossing.pose,
      odom_pose:crossing.pose,pose_stamp_ms:10000,reset:{ticket:3}}},layout);
  c.setGridId(83,clear);
  c.start({goals:crossing.goals,level:0,first:0,loopToStart:false});
  const p=createWaypointPlanner();
  p.prepare(clear);
  c.acceptPlan({...p.plan(request),mapId:83,generation:request.generation});
  assert.ok(c.status().legs[0].length>1);
  c.setGridId(84,clear);
  assert.equal(c.status().legs.length,1);
  c.setGridId(85,blocked);
  assert.equal(c.status().legs.length,0);
});

test('coalescing drops an obsolete revision during the native pass without returning partial cells',()=>{
  const tile=gridHeader(packet(Buffer.alloc(4800),{width:48,height:100}));
  let polls=0;
  assert.equal(decodeGrid(tile,()=>++polls===3),null);
  assert.equal(polls,3);
  assert.deepEqual(decodeGrid(tile,()=>false),decodeGrid(tile));
});

test('a newer in-flight packet must match the shared revision, reset and instance',async t=>{
  const revision=new BigInt64Array(new SharedArrayBuffer(8));
  // Same revision sequence as the delayed startup. Include high bits in
  // the second sequence to catch accidental truncation to 32 bits.
  let response, observed;
  const server=http.createServer((req,res)=>{
    Atomics.store(revision,0,BigInt(observed));
    res.writeHead(200,{'Content-Type':'application/octet-stream','Content-Length':response.length});
    res.end(response);
  });
  server.listen(0,'127.0.0.1');
  await once(server,'listening');
  const worker=new Worker(require.resolve('./route_runner.js'),{workerData:{revision},env:{...process.env,
    BOTBOX_CONTROL_SOCKET:'',BOTBOX_DASHBOARD_URL:'http://127.0.0.1:'+server.address().port}});
  t.after(async()=>{await worker.terminate();server.close()});
  async function exchange(id, received, latest, extra={}) {
    observed=latest;
    response=packet(undefined,{id:received,...extra});
    Atomics.store(revision,0,BigInt(id));
    const reply=once(worker,'message',{signal:AbortSignal.timeout(4000)});
    worker.postMessage({type:'grid',request:{...meta,id}});
    return (await reply)[0];
  }
  for (const shift of [0,2**40]) {
    const a=559767+shift, b=a+100, c=b+100;
    assert.equal((await exchange(a,a,b)).type,'superseded');
    assert.equal((await exchange(a,b,a)).type,'superseded');
    const reply=await exchange(b,c,c);
    assert.equal(reply.type,'grid',reply.reason);
    assert.equal(reply.id,c);
    assert.deepEqual(reply.grid.free,new Uint8Array(256).fill(1));
    assert.equal((await exchange(b,c,c,{ticket:6})).type,'error');
    assert.equal((await exchange(b,c,c,{instance:'b'.repeat(32)})).type,'error');
    assert.equal((await exchange(b,a,c)).type,'error');
    assert.equal((await exchange(b,b,b+2**32)).type,'superseded');
  }
});
