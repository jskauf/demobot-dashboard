'use strict';
const {test} = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs'), vm = require('node:vm');
const {createMapDisplay} = require('./web/map.js');
const layout = require('./geometry.json');
const origin = [0, 0, 0];
const close = (a, b) => assert(Math.abs(a-b) < 1e-8, a + ' != ' + b);

function sample(display, t, pose=origin, odom=origin, hits=[], scan=t, overrides={}) {
  const mapping = {pose, odom_pose:odom, reset:{ticket:1}, wheels_online:true,
    pose_stamp_ms:t, odom_stamp_ms:t, ...overrides};
  display.update({clock_ms:t, mapping, lidar:{stamp:scan/1000}}, hits, {x:0,y:0}, t);
  return display.poseAt(t);
}
function dots(display, t) {
  const points = [];
  display.draw(t, (x,y,opacity) => points.push({x, y, opacity}));
  return points;
}
function black(display, t) {
  const marks = [];
  display.draw(t, () => {}, (x,y,size) => marks.push({x,y,size}));
  return marks;
}
function parked() {
  const view = createMapDisplay();
  for (let t=1000; t<=2000; t+=100) sample(view,t,origin,origin,[[1,0]]);
  return view;
}

test('parked returns turn black after a second of distinct sweeps, independent of SLAM updates', () => {
  const view = createMapDisplay();
  for (let t=1000; t<2000; t+=100) {
    sample(view,t,origin,origin,[[1,0],[1.004,.005]],t,{id:42});
    assert.equal(black(view,t).length,0);
    assert(dots(view,t).length);
  }
  sample(view,2000,origin,origin,[[1,0]],2000,{id:42});
  assert.deepEqual(black(view,2000),[{x:1,y:0,size:.04}]);
  sample(view,2100,origin,origin,[[1,0]],2100,{id:43});
  assert.equal(black(view,2100).length,1);
});

test('two real sweeps through the old position remove black without promoting the background', () => {
  const view=parked();
  sample(view,2100,origin,origin,[[2,0]]);
  sample(view,2150,origin,origin,[[2,0]],2100);
  assert.equal(black(view,2150).length,1);
  sample(view,2200,origin,origin,[[1,0]]);
  sample(view,2300,origin,origin,[[2,-.012]]);
  assert.equal(black(view,2300).length,1);
  sample(view,2400,origin,origin,[[2,.012]]);
  assert.deepEqual(black(view,2400),[]);
  assert(dots(view,2400).some(p=>p.x===2));
});

test('nearer occlusion and gaps do not clear immediately, or leave a permanent ghost', () => {
  const view=parked();
  sample(view,2100,origin,origin,[[.6,0]]);
  sample(view,2200,origin,origin,[[.6,0],[2,.01]]);
  assert.equal(black(view,2200).length,1);
  for(let t=2300; t<3500; t+=100) sample(view,t);
  assert.equal(black(view,3400).length,1);
  sample(view,3500);
  assert.deepEqual(black(view,3500),[]);
});

test('duplicate IDs, isolated hits and a moving target do not leave black trails', () => {
  const view=createMapDisplay();
  for(let t=1000; t<=2600; t+=100) {
    const mapping={pose:origin, odom_pose:origin, wheels_online:true, pose_stamp_ms:t,odom_stamp_ms:t};
    view.update({clock_ms:t,mapping,lidar:{stamp:t/1000,id:2}},[[1,0]],{x:0,y:0},t);
    assert.deepEqual(black(view,t),[]);
  }
  const other=createMapDisplay();
  for(let t=1000; t<=3000; t+=100) {
    const points=[[1,t/1000]];
    if(t%500===0) points.push([2,0]);
    sample(other,t,origin,origin,points);
    assert.deepEqual(black(other,t),[]);
  }
});

test('a fixed obstacle stays in place during travel and clears on reset or pose jump', () => {
  const view=createMapDisplay();
  for(let t=1000; t<=2200; t+=100) {
    const x=(t-1000)/3000, p=[x,0,0];
    sample(view,t,p,p,[[1-x,0]]);
  }
  close(black(view,2200)[0].x,1);
  sample(view,2300,[.4,0,0],[.4,0,0],[[.6,0]],2300,{reset:{ticket:2}});
  assert.deepEqual(black(view,2300),[]);
  const jumped=parked();
  sample(jumped,2100,[.2,0,0],origin,[[1,0]]);
  assert.deepEqual(black(jumped,2100),[]);
  assert.deepEqual(black(parked(),2300),[]);
});

test('visible movement keeps true wheel travel and damps only the observed 1.8 cm correction', () => {
  const view = createMapDisplay();
  sample(view, 1000);
  const pose = Object.freeze([-.01187,.00523,.00702]);
  const odom = Object.freeze([.00628,0,0]);
  const shown = sample(view, 1035, pose, odom);
  assert(shown[0] > 0 && shown[0] < .00628);
  assert(shown[1] > 0 && shown[1] < pose[1]);
  assert(shown[2] > 0 && shown[2] < pose[2]);
  for(let ms=1085; ms<=2035; ms+=50) sample(view,ms,pose,odom);
  assert(Math.abs(view.poseAt(2035)[0]-pose[0])<.00001);
  assert.deepEqual(pose,[-.01187,.00523,.00702]);
  assert.deepEqual(odom,[.00628,0,0]);
});

test('translation and rotation are preserved across odometry and map frame changes', () => {
  const view = createMapDisplay();
  sample(view, 1000, [1,2,Math.PI/2], [3,-2,0]);
  const moved = sample(view, 1100, [1,2.1,Math.PI/2+.25], [3.1,-2,.25]);
  close(moved[0],1); close(moved[1],2.1); close(moved[2],Math.PI/2+.25);
});

test('interpolated scan uses the capture time including wrapped heading', () => {
  const view = createMapDisplay();
  const a = [0,0,Math.PI-.12], b = [-.1,0,-Math.PI+.12];
  sample(view,1000,a,a);
  sample(view,1100,b,b,[[1,0]],1050);
  const [hit] = dots(view,1100);
  close(hit.x,-1.05); close(hit.y,0);
  const c = [-.2,.02,-Math.PI+.18];
  sample(view,1200,c,c,[[1,0]],1050);
  assert.equal(dots(view,1200).length,1);
  close(dots(view,1200)[0].x,-1.05);
});

test('only a positive farther ray clears a hit, hidden rays expire and duplicate scans never refresh', () => {
  const view = createMapDisplay();
  sample(view,1000,origin,origin,[[1,0],[0,1],[-1,0]]);
  sample(view,1100,origin,origin,[[2,0],[0,.7]]);
  assert.deepEqual(dots(view,1100).map(h=>[h.x,h.y]),[[0,1],[-1,0],[2,0],[0,.7]]);
  sample(view,1200,origin,origin,[[2,0],[0,.7]],1100);
  sample(view,1300,origin,origin,[[2,0],[0,.7]],1100);
  sample(view,1400);
  assert.equal(dots(view,1450).length,2);
  assert.equal(dots(view,1551).length,0);
});

test('map reset, large corrections, stale or unsynchronized samples discard visual history', () => {
  for (const changed of [
    {reset:{pending:true,ticket:1}}, {reset:{ticket:2}}, {wheels_online:false},
    {odom_stamp_ms:1010}, {pose_stamp_ms:400,odom_stamp_ms:400}, {odom_pose:null},
    {pose:[.09,0,0]}, {pose:[0,0,.08]}, {odom_pose:[.5,0,0]},
  ]) {
    const view = createMapDisplay();
    sample(view,1000,origin,origin,[[1,0]]);
    assert.equal(dots(view,1000).length,1);
    const shown = sample(view,1050,origin,origin,[],1050,changed);
    if (shown) assert.deepEqual(shown,changed.pose || origin);
    assert.equal(dots(view,1050).length,0);
  }
  const view = createMapDisplay();
  sample(view,1000,origin,origin,[[1,0]]);
  assert.deepEqual(dots(view,1251),[]);
  assert.equal(view.poseAt(1251),null);
});

test('worker accepts the transferred full raster, honors occupied pixels and ignores prior map IDs', () => {
  const responses = [];
  const self = {postMessage: data=>responses.push(data)};
  vm.runInNewContext(fs.readFileSync(require.resolve('./web/map.js'),'utf8'),{self});
  const send = data=>self.onmessage({data});
  const geometry = {id:1,width:650,height:650,origin:[-3.25,-3.25,0],resolution:.01};
  const pixels = new Uint8ClampedArray(650*650*4).fill(177);
  const request = {pose:origin,goals:[[1,0]],radius:.46,footprint:layout.footprint,
                   obstacles:[],remembered:[],mapId:1,generation:1};
  send({pixels,geometry});
  send(request);
  assert.equal(responses.length,1);
  assert(!responses[0].error);
  pixels.fill(40);
  send({pixels,geometry:{...geometry,id:2}});
  send(request);
  assert.equal(responses.length,1);
  send({...request,mapId:2});
  assert.equal(responses.length,2);
  assert.match(responses[1].error,/obstacle/);
});

function liveTrail(view, t, end) {
  const points=[];
  view.drawRecent(t,end,(x,y,connect)=>points.push({x,y,connect}));
  return points;
}

test('the trail follows every 50 ms pose around a corner while the graph lags by over 35 cm',()=>{
  const view=createMapDisplay(), end=[0,0];
  for(let i=0;i<=20;i++) {
    const t=1000+50*i;
    const p=[Math.min(10,i)*.03,Math.max(0,i-10)*.03,0];
    sample(view,t,p,p);
    const line=liveTrail(view,t,end);
    assert.equal(line.length,i+1);
    close(line.at(-1).x,p[0]); close(line.at(-1).y,p[1]);
    assert.ok(line.every(p=>p.connect));
  }
  const synced=liveTrail(view,2000,[.30,.06]);
  assert.equal(synced.length,9);
  close(synced[0].x,.30); close(synced[0].y,.06);
  close(synced.at(-1).y,.30);
});

test('trail starts before the graph, ignores stationary samples and breaks across gaps and resets',()=>{
  const view=createMapDisplay();
  for(let i=0;i<10;i++) sample(view,1000+i*50,origin,origin);
  assert.deepEqual(liveTrail(view,1450),[{x:0,y:0,connect:false}]);
  sample(view,1500,[.02,0,0],[.02,0,0]);
  assert.equal(liveTrail(view,1500).length,2);
  assert.deepEqual(liveTrail(view,1751),[]);
  sample(view,1800,[1,1,0],[1,1,0]);
  assert.deepEqual(liveTrail(view,1800,[.02,0]),[{x:1,y:1,connect:false}]);
  sample(view,1850,origin,origin,[],1850,{reset:{ticket:2}});
  assert.deepEqual(liveTrail(view,1850,[1,1]),[{x:0,y:0,connect:false}]);
});

test('recent path stays bounded and tracks the displayed map transform',()=>{
  const view=createMapDisplay();
  for(let i=0;i<300;i++) {
    const t=1000+i*50;
    sample(view,t,[1,2+i*.01,Math.PI/2],[i*.01,0,0]);
  }
  const points=liveTrail(view,15950);
  assert.equal(points.length,240);
  close(points[0].x,1); close(points[0].y,2.6);
  close(points.at(-1).x,1); close(points.at(-1).y,4.99);
});

const {createFloorHistory} = require('./web/map.js');
const raster = reds => Uint8ClampedArray.from(reds.flatMap(r=>[r,0,0,255]));
const geometry = {width:2,height:2,resolution:.01,origin:[0,0,0],id:1};
test('actual mapped area and new floor and wall cells use the source image, not planning inflation',()=>{
  const floor = createFloorHistory();
  const first = floor(raster([18,40,177,18]), geometry, 1);
  close(first.area,.0002);
  assert.equal(first.changed,0);
  const image=raster([177,177,18,40]);
  const updated = floor(image,{...geometry,id:2},1);
  close(updated.area,.0003);
  assert.deepEqual([...updated.marks],[1,2,-4]);
  assert.deepEqual(image,raster([177,177,18,40]));
  assert.equal(floor(image,{...geometry,id:3},1).changed,0);
});

test('a growing graph keeps existing cells anchored across bounds and world-axis changes',()=>{
  for (const h of [0,Math.PI/2,1.2]) {
    const floor = createFloorHistory();
    floor(raster([18,40,177,18]), {...geometry,origin:[0,0,h]}, 1);
    const larger={id:2,width:3,height:4,resolution:.01,
      origin:[.01*(Math.sin(h)-Math.cos(h)),-.01*(Math.sin(h)+Math.cos(h)),h]};
    const result=floor(raster([18,18,18, 177,18,40, 18,177,18, 18,40,18]),larger,1);
    close(result.area,.0004);
    assert.deepEqual([...result.marks],[4,-11]);
  }
});

test('load, scale change, heading change and a new SLAM epoch rebase without flashing a whole floor',()=>{
  for (const [epoch,patch] of [[1,{id:1}],[1,{resolution:.02}],[1,{origin:[0,0,.05]}],[2,{}]]) {
    const floor = createFloorHistory();
    floor(raster([18,18,18,18]),geometry,1);
    const result = floor(raster([177,177,177,177]),{...geometry,id:2,...patch},epoch);
    assert.equal(result.changed,0);
    assert.equal(result.marks.length,0);
  }
});

test('large map changes are sampled across the whole raster at a bounded cost',()=>{
  const floor = createFloorHistory(), g={...geometry,width:200,height:100};
  const buf=new Uint8ClampedArray(4*20000);
  floor(buf.fill(18),g,1);
  const result=floor(buf.fill(177),{...g,id:2},1);
  close(result.area,2);
  assert.equal(result.changed,20000);
  assert.ok(result.marks.length<=4096);
  assert.equal(result.marks[0],1);
  assert.ok(result.marks.at(-1)>19990);
});

const beam=(degrees,range=2)=>[range*Math.cos(degrees*Math.PI/180),range*Math.sin(degrees*Math.PI/180)];
function observed(view,t) {
  const out=[];
  view.drawFloor(t,(...data)=>out.push(data));
  return out;
}

function rays(view,t) {
  const lines=[];
  view.drawRays(t,(...line)=>lines.push(line));
  return lines;
}

test('missed sweep fades individual rays at the original scan pose, never fills stale floor',()=>{
  const view=createMapDisplay({trackCells:false});
  const hits=[beam(0),beam(1)];
  sample(view,1000,origin,origin,hits);
  sample(view,1100,origin,origin,hits);
  assert.equal(observed(view,1100).length,1);
  assert.deepEqual(rays(view,1100),[]);
  for(const t of [1200,1300,1400]) {
    const p=[(t-1100)/3000,0,(t-1100)/1000];
    sample(view,t,p,p,[],1100);
  }
  assert.deepEqual(observed(view,1400),[]);
  const fading=rays(view,1400);
  assert.equal(fading.length,2);
  for(const [i,v] of [0,0,2,0].entries()) close(fading[0][i],v);
  assert.ok(fading[0][4]>0 && fading[0][4]<1);
  assert.ok(rays(view,1480)[0][4]<fading[0][4]);
  assert.deepEqual(rays(view,1550),[]);
  sample(view,1550,origin,origin,[[.55,0]]);
  assert.deepEqual(rays(view,1550),[[0,0,.55,0,1]]);
  assert.deepEqual(observed(view,1550),[]);
  assert.deepEqual(rays(view,1801),[]);
});

test('ray fallback needs a valid capture pose and resets on invalid data and jumps',()=>{
  const view=createMapDisplay({trackCells:false});
  sample(view,1000,origin,origin,[[2,0]],900);
  assert.deepEqual(rays(view,1000),[]);
  const p=[.1,0,0];
  sample(view,1100,p,p,[[2,0]],1050);
  close(rays(view,1100)[0][0],.05);
  close(rays(view,1100)[0][2],2.05);
  sample(view,1150,p,p,[],1050,{wheels_online:false});
  assert.deepEqual(rays(view,1150),[]);
  sample(view,1200,p,p,[[2,0]]);
  sample(view,1300,origin,p,[]);
  assert.deepEqual(rays(view,1300),[]);
  const worker=createMapDisplay({scanWorker:true});
  sample(worker,1000,origin,origin,[[1,0]]);
  assert.deepEqual(rays(worker,1000),[]);
});

test('active routes retain streaming, bound fallback reads and ignore late replies after a page change',async()=>{
  const app=fs.readFileSync(require.resolve('./web/app.js'),'utf8');
  let now=0, polls=0, resolve;
  const opened=[], seen=[];
  const browser={
    window:{waypointNavigation:{hasRoute:()=>true}},document:{hidden:false},
    performance:{now:()=>now},enabledHere:true,telemetryStamp:0,driveOffset:null,
    telemetryStream:null,streamReceived:-Infinity,lastClockProbe:-Infinity,
    snapshotClocks:[],snapshotPending:false,telemetryConnecting:0,
    EventSource:class {
      constructor(path) {assert.equal(path,'/api/live');opened.push(this);}
      close(){assert.fail('stream closed by route polling');}
    },
    showTelemetry:data=>{browser.telemetryStamp=data.clock_ms;seen.push(data.clock_ms);},
    getJSON:()=>{polls++;return new Promise(r=>{resolve=r;});},
  };
  vm.runInNewContext(app.slice(app.indexOf('function connectTelemetry()'),app.indexOf('function checkFreshness()')),browser);
  const push=stamp=>opened[0].onmessage({data:JSON.stringify({clock_ms:stamp})});
  browser.connectTelemetry();
  now=1000;
  push(1000);
  const probe=browser.refreshRouteTelemetry();
  now=1050;
  push(1050);
  resolve({clock_ms:1005});
  await probe;
  assert.deepEqual(seen,[1000,1050]);
  for(now=1100;now<=1800;now+=50) {
    push(now);
    await browser.refreshRouteTelemetry();
  }
  assert.equal(polls,1);
  now=2100;
  const fallback=browser.refreshRouteTelemetry();
  await browser.refreshRouteTelemetry();
  assert.equal(polls,2);
  resolve({clock_ms:2100});
  await fallback;
  assert.equal(seen.at(-1),2100);
  assert.equal(opened.length,1);
  now=2300;
  const late=browser.refreshRouteTelemetry();
  browser.document.hidden=true;
  browser.telemetryStream=null;
  resolve({clock_ms:2300});
  await late;
  assert.equal(seen.at(-1),2100);
  assert.equal(browser.snapshotPending,false);
});

test('while parked a new sweep updates the floor even when the SLAM image is identical',()=>{
  const view=createMapDisplay(), hits=[beam(0),beam(1),beam(40),beam(41)];
  const stationary=(t,points,stamp=t)=>sample(view,t,origin,origin,points,stamp,{id:23});
  stationary(1000,hits);
  assert.deepEqual(observed(view,1000),[]);
  stationary(1050,hits,1000);
  assert.deepEqual(observed(view,1050),[]);
  stationary(1100,hits);
  const first=observed(view,1100);
  assert.equal(first.length,2);
  close(first[0][2],1.9);
  stationary(1200,[beam(0,.55),beam(1),beam(40)]);
  const nearer=observed(view,1200);
  assert.equal(nearer.length,1);
  close(nearer[0][2],Math.fround(.55)-.1);
  stationary(1300,hits);
  close(observed(view,1300)[0][2],Math.fround(.55)-.1);
  stationary(1400,hits);
  close(observed(view,1400)[0][2],1.9);
  stationary(1500,[]);
  stationary(1600,[]);
  assert.deepEqual(observed(view,1651),[]);
  stationary(1700,hits);
  assert.equal(observed(view,1700).length,0);
});

test('live scan coverage rotates with the displayed map and drops on gaps, invalid pose or reset',()=>{
  const view=createMapDisplay(), hits=[beam(359.5),beam(0),beam(20),beam(22)];
  const pose=[1,2,Math.PI/2];
  sample(view,1000,pose,origin,hits);
  sample(view,1100,pose,origin,hits);
  const sectors=observed(view,1100);
  assert.equal(sectors.length,1);
  close(sectors[0][0],1); close(sectors[0][1],2);
  close(sectors[0][4],1); close(sectors[0][5],3.9);
  assert.deepEqual(observed(view,1351),[]);
  sample(view,1200,pose,origin,hits,1200,{wheels_online:false});
  assert.deepEqual(observed(view,1200),[]);
  sample(view,1300,pose,origin,hits);
  sample(view,1400,pose,origin,hits,1400,{reset:{ticket:2}});
  assert.deepEqual(observed(view,1400),[]);
});

test('worker supplies coverage for the requested epoch and preserves route validation',()=>{
  const results=[], self={postMessage:d=>results.push(d)};
  vm.runInNewContext(fs.readFileSync(require.resolve('./web/map.js'),'utf8'), {self});
  const send=data=>self.onmessage({data});
  const g={...geometry,id:41,width:200,height:200,origin:[-1,-1,0]};
  const pixels=new Uint8ClampedArray(200*200*4).fill(177);
  send({pixels,geometry:g,floorEpoch:9});
  assert.equal(results[0].epoch,9);
  assert.equal(results[0].mapId,41);
  close(results[0].floor.area,4);
  pixels.fill(40);
  send({pixels,geometry:{...g,id:42},floorEpoch:9});
  assert.equal(results[1].floor.changed,40000);
  send({mapId:42,pose:origin,goals:[[.5,0]],footprint:layout.footprint,radius:.46,
        obstacles:[],remembered:[],generation:3});
  assert.match(results[2].error,/obstacle/);
});
