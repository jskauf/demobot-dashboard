'use strict';
const {test} = require('node:test');
const assert = require('node:assert/strict');
const vm = require('node:vm');
const path = require('node:path');
const source = require('node:fs').readFileSync(path.join(__dirname, 'web/app.js'), 'utf8');
const camera = source.slice(source.indexOf('const peopleButton ='), source.indexOf('new IntersectionObserver', source.indexOf('const peopleButton =')));
const jpeg = Buffer.from([0xff, 0xd8, 0xff, 0xd9]);
const boxes = [[.25, .2, .75, .9, .946]];

function packet(id, detections) {
  const meta = Buffer.from(JSON.stringify(detections));
  const header = Buffer.alloc(10);
  header.writeUInt32BE(id);
  header.writeUInt32BE(meta.length + jpeg.length + 2, 4);
  header.writeUInt16BE(meta.length, 8);
  return Buffer.concat([header, meta, jpeg]);
}

function fixture() {
  const nodes = {}, timers = [], calls = [];
  function element(id) {
    return nodes[id] ??= {children: [], setAttribute(k,v){this[k] = v;},
      replaceChildren(){this.children=[];}, append(...nodes){this.children.push(...nodes);}};
  }
  const ctx = {
    element, document: {hidden: false, createElement: () => ({style:{}})}, window:{},
    cameraVisible:true, cameraStream:null, cameraFrame:0, cameraReceived:0,
    enabledHere:false, telemetryReceived:99, telemetryStamp:0, driveOffset:null,
    cameraPixels:'', performance:{now:()=>100}, display(){}, Blob, TextDecoder, AbortController,
    setTimeout(fn, ms){timers.push({fn,ms});return timers.length;}, clearTimeout(){},
    URL: {createObjectURL(){return 'image'},revokeObjectURL(){}},
    Image: class { async decode(){} },
    fetch: async (url, options) => {calls.push({url,options});return ctx.response;},
  };
  vm.createContext(ctx);
  vm.runInContext(camera, ctx);
  return {ctx, element, timers, calls};
}

test('stream metadata follows newest complete frame across partial chunks and expires',async()=>{
  const {ctx, element, timers, calls}=fixture();
  const bundle=Buffer.concat([packet(100, []),packet(101,boxes)]);
  const parts=[bundle.subarray(0,6),bundle.subarray(6)];
  ctx.response={ok:true,headers:new Headers({'X-BotBox-People':'1'}),
    body:{getReader:()=>({read:async()=>parts.length?{value:parts.shift()}:{done:true}})}};
  await ctx.connectCamera();
  assert.equal(calls[0].options.headers['X-BotBox-People'],'1');
  assert.equal(ctx.cameraFrame,101);
  assert.equal(element('peopleCount').textContent,'1');
  assert.equal(element('personBoxes').children[0].style.left,'25%');
  assert.equal(element('personBoxes').children[1].textContent,'Person 95%');
  timers.find(t=>t.ms===1000).fn();
  assert.equal(element('personBoxes').children.length,0);
});

test('fallback uses per-frame snapshot header and turning People off cancels stale work',async()=>{
  const {ctx,element,timers,calls}=fixture();
  ctx.enabledHere=true;
  ctx.performance.now=()=>1100; // 1 s without telemetry while armed
  ctx.response={ok:true,status:200,arrayBuffer:async()=>jpeg,
    headers:new Headers({'X-Frame-Id':'42','X-Person-Boxes':JSON.stringify(boxes)})};
  await ctx.connectCamera();
  assert.equal(ctx.cameraFrame,42);
  assert.match(calls[0].url,/camera-preview\.jpg/);
  assert.equal(calls[0].options.headers['X-BotBox-People'],'1');
  assert.equal(element('personBoxes').children.length,2);
  assert(timers.some(t=>t.ms===500));
  const controller = new AbortController();
  ctx.cameraStream=controller;
  const pending=ctx.showCameraFrame(43,jpeg,boxes,controller.signal);
  element('cameraPeople').onclick();
  await pending;
  assert(controller.signal.aborted);
  assert.equal(ctx.cameraFrame,42);
  assert.equal(element('personBoxes').children.length,0);
  ctx.cameraStream=null;
  await ctx.connectCamera();
  assert.equal(calls[1].options.headers['X-BotBox-People'],undefined);
  assert.equal(element('personBoxes').children.length,0);
});

test('legacy JPEG remains intact and corrupt metadata never draws boxes',()=>{
  const {ctx}=fixture();
  assert.equal(ctx.unpackCameraFrame(jpeg,false).jpeg,jpeg);
  assert.equal(ctx.unpackCameraFrame(jpeg,false).boxes,null);
  assert.equal(ctx.parsePersonBoxes('bad'),null);
  assert.equal(ctx.parsePersonBoxes('null'),null);
  assert.equal(ctx.parsePersonBoxes('[[0,0,1,1,3],[1,1,0,0,1]]').length,0);
  assert.throws(()=>ctx.unpackCameraFrame(jpeg,true),/metadata/);
});

test('HD stays connected across arm and route changes and short telemetry jitter', async () => {
  const {ctx,calls} = fixture();
  const controller = new AbortController();
  ctx.cameraStream=controller;
  ctx.telemetryReceived=1000;
  ctx.checkCameraQuality(1450);
  ctx.enabledHere=true;
  ctx.checkCameraQuality(1475);
  ctx.enabledHere=false;
  ctx.window.waypointNavigation={isRunning:()=>true};
  ctx.checkCameraQuality(1480);
  assert.equal(controller.signal.aborted,false);
  ctx.cameraStream=null;
  ctx.performance.now=()=>1490;
  ctx.response={ok:false};
  await ctx.connectCamera();
  assert.equal(calls[0].url,'/api/camera-stream');
  assert.equal(calls[0].options.priority,'low');
});

test('armed dashboard requests HD on a healthy link',async()=>{
  const {ctx,calls}=fixture();
  ctx.enabledHere=true;
  ctx.response={ok:false};
  await ctx.connectCamera();
  assert.equal(calls[0].url,'/api/camera-stream');
});

test('parked stream uses medium first, then snapshots for sustained gaps and recovers in steps',()=>{
  const {ctx}=fixture();
  const quality=()=>vm.runInContext('cameraQuality',ctx);
  const controller=ctx.cameraStream=new AbortController();
  ctx.telemetryReceived=1000;
  ctx.checkCameraQuality(1700);
  assert.equal(quality(),'hd');
  ctx.checkCameraQuality(1800);
  assert.equal(quality(),'medium');
  assert(controller.signal.aborted);
  ctx.checkCameraQuality(2500);
  assert.equal(quality(),'snapshot');
  const healthy=t=>{
    ctx.cameraReceived=ctx.telemetryReceived=t-30;
    ctx.checkCameraQuality(t);
  };
  for(let t=2700;t<=5500;t+=200) healthy(t);
  assert.equal(quality(),'snapshot');
  healthy(5700);
  assert.equal(quality(),'medium');
  for(let t=5900;t<=8900;t+=200) healthy(t);
  assert.equal(quality(),'hd');
});

test('buffered telemetry degrades the preview and missing frames prevent recovery',()=>{
  const {ctx}=fixture();
  const quality=()=>vm.runInContext('cameraQuality',ctx);
  ctx.enabledHere=true;
  ctx.driveOffset=0;
  ctx.telemetryReceived=100;
  ctx.telemetryStamp=Date.now()-595;
  ctx.checkCameraQuality(150);
  assert.equal(quality(),'medium');
  ctx.telemetryStamp=Date.now()-920;
  ctx.checkCameraQuality(160);
  assert.equal(quality(),'snapshot');
  ctx.telemetryStamp=0;
  for(let t=200;t<5000;t+=100) {
    ctx.telemetryReceived=t;
    ctx.checkCameraQuality(t);
  }
  assert.equal(quality(),'snapshot');
});

test('a failed HD request tries 640 by 360 before falling back to snapshots',async()=>{
  const {ctx,calls}=fixture();
  ctx.response={ok:false};
  await ctx.connectCamera();
  await ctx.connectCamera();
  await ctx.connectCamera();
  assert.deepEqual(calls.map(c=>c.url),['/api/camera-stream','/api/camera-stream?driving=1','/api/camera-preview.jpg?after=0']);
});

test('timed stream skips detector frames without creating or clearing people data',async()=>{
  const {ctx,element,calls}=fixture();
  const timed=(id,payload)=>{
    const header=Buffer.alloc(16);
    header.writeUInt32BE(id);
    header.writeUInt32BE(8+payload.length,4);
    header.writeDoubleBE(Date.now()-36,8);
    return Buffer.concat([header,payload]);
  };
  const chunks=[timed(9,packet(9,boxes).subarray(8)),timed(10,Buffer.concat([Buffer.alloc(2),jpeg]))];
  ctx.driveOffset=0;
  ctx.response={ok:true,headers:new Headers({'X-BotBox-Video':'2','X-BotBox-People':'1'}),
    body:{getReader:()=>({read:async()=>chunks.length?{value:chunks.shift()}:{done:true}})}};
  await ctx.connectCamera();
  assert.equal(calls[0].options.headers['X-BotBox-Video'],'2');
  assert.equal(ctx.cameraFrame,10);
  assert.equal(element('peopleCount').textContent,'1');
});

test('late camera bytes reduce HD rate before resolution, then recover with fresh telemetry',()=>{
  const {ctx}=fixture();
  ctx.driveOffset=0;
  ctx.cameraStream=new AbortController();
  const state={late:0}, old=Date.now()-370;
  assert(ctx.videoOnTime(old,500,state));
  assert(ctx.videoOnTime(old,550,state));
  assert(!ctx.videoOnTime(old,590,state));
  assert(ctx.cameraStream.signal.aborted);
  assert(vm.runInContext("limitedHD && cameraQuality==='hd'",ctx));
  ctx.cameraStream=null;
  for(let t=650;t<=14900;t+=100){
    ctx.cameraReceived=ctx.telemetryReceived=t;
    ctx.checkCameraQuality(t);
    if(t<10590)assert(vm.runInContext('limitedHD',ctx));
  }
  assert(!vm.runInContext('limitedHD',ctx));
});

test('display rate counts only decoded updates and resets after a pause',()=>{
  const {ctx}=fixture();
  let text;
  ctx.display=(key,val)=>{text=val;};
  for(let i=0;i<=30;i++){
    const now=100+i*2000/30;
    ctx.videoStats(now,1280,720);
    ctx.cameraReceived=now;
  }
  assert.equal(text,'1280 × 720 · 15.0 FPS');
  ctx.videoStats(7000,1280,720);
  assert.equal(text,'1280 × 720');
});

test('delayed overlays retain their source frame for the map and expire independently of video', async()=>{
  const {ctx}=fixture(), stamp=1000;
  const published=[];
  ctx.CustomEvent=class { constructor(name,{detail}){this.detail=detail;} };
  ctx.window.dispatchEvent=e=>published.push(e.detail);
  const detection={frame:24,stamp,boxes:[...boxes,{poseMs:stamp,legs:[null]}]};
  const unpack=(obj,id=26,time=1100)=>ctx.unpackCameraFrame(packet(id,obj).subarray(8),true,id,time);
  const data=unpack(detection);
  await ctx.showCameraFrame(26,data.jpeg,data.boxes,new AbortController().signal);
  assert.equal(ctx.cameraFrame,26);
  assert.equal(published.length,1);
  assert.equal(published[0].frame,24);
  assert.equal(published[0].boxes.poseMs,stamp);
  assert.equal(unpack({...detection,frame:27}).boxes,null);
  assert.equal(unpack({...detection,stamp:1001}).boxes,null);
  assert.equal(unpack(detection,30,1210).boxes,null);
  ctx.driveOffset=0;
  assert.equal(unpack(detection).boxes,null);
});

test('one TCP burst drains late frames without forcing a resolution change',()=>{
  const {ctx}=fixture();
  ctx.driveOffset=0;
  const state={late:0};
  const old=Date.now()-400;
  for (let t=100;t<110;t++) assert(ctx.videoOnTime(old,t,state));
  assert(state.late>0);
  assert(ctx.videoOnTime(Date.now(),115,state));
  assert.equal(state.late,0);
  assert(vm.runInContext("!limitedHD && cameraQuality==='hd'",ctx));
});

test('one long video stall can reconnect medium before falling back, telemetry always wins',()=>{
  const {ctx}=fixture();
  ctx.driveOffset=0;
  ctx.reduceCameraQuality();
  const burst={late:0};
  for(const [t,age] of [[0,608],[80,440],[140,405],[210,300],[260,60]])
    assert(ctx.videoOnTime(Date.now()-age,t,burst));
  assert.equal(burst.late,0);
  const stall=t=>{
    const state={late:0};
    for(const dt of [0,100,250,400]) assert(ctx.videoOnTime(Date.now()-850,t+dt,state));
    assert(!ctx.videoOnTime(Date.now()-850,t+480,state));
  };
  stall(1000);
  assert.equal(vm.runInContext('cameraQuality',ctx),'medium');
  stall(1700);
  assert.equal(vm.runInContext('cameraQuality',ctx),'snapshot');
});

test('paced preview drains a late batch without reconnecting while the producer adapts',()=>{
  const {ctx}=fixture();
  ctx.driveOffset=0;
  const state={paced:true,late:0};
  for(let i=0;i<10;i++) assert(ctx.videoOnTime(Date.now()-450,100+i*100,state));
  assert.equal(state.late,10);
  assert(ctx.videoOnTime(Date.now(),1100,state));
  assert.equal(state.late,0);
  assert.equal(vm.runInContext('cameraQuality',ctx),'hd');
});

test('paced snapshot recovery tolerates jitter but requires fresh sensor data and frames',()=>{
  const {ctx}=fixture();
  vm.runInContext("pacedPreview=true;cameraQuality='snapshot'",ctx);
  const check=(t,lag)=>{ctx.telemetryReceived=t-lag;ctx.checkCameraQuality(t);};
  for(let t=1000;t<3000;t+=100) check(t,50);
  assert.equal(vm.runInContext('cameraQuality',ctx),'snapshot');
  ctx.cameraReceived=2950;
  for(let t=3000;t<3600;t+=100) check(t,50);
  check(3600,900);
  assert.equal(vm.runInContext('cameraQuality',ctx),'snapshot');
  for(let t=3700;t<=5200;t+=100){
    ctx.cameraReceived=t-50;check(t,t===4100?330:60);
  }
  assert.equal(vm.runInContext('cameraQuality',ctx),'hd');
});

test('old fallback images are discarded before rendering',async()=>{
  const {ctx}=fixture();
  ctx.driveOffset=0;
  ctx.enabledHere=true;
  ctx.performance.now=()=>1100;
  ctx.response={ok:true,status:200,arrayBuffer:async()=>jpeg,
    headers:new Headers({'X-Frame-Id':'42','X-Capture-Ms':String(Date.now()-700)})};
  await ctx.connectCamera();
  assert.equal(ctx.cameraFrame,0);
});
