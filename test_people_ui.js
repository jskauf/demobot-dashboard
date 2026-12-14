'use strict';
const {test} = require('node:test');
const assert = require('node:assert/strict');
const vm = require('node:vm');
const path = require('node:path');
const source = require('node:fs').readFileSync(path.join(__dirname, 'web/app.js'), 'utf8');
const camera = source.slice(source.indexOf('const peopleButton ='), source.indexOf('function checkParkedCamera'));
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
    cameraVisible:true, cameraStream:null, cameraFrame:0, cameraReceived:0, cameraPreview:false,
    cameraBackoffUntil:0, parkedCameraBackoffUntil:0, enabledHere:false, telemetryReceived:99,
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
  ctx.cameraBackoffUntil=200;
  ctx.response={ok:true,status:200,arrayBuffer:async()=>jpeg,
    headers:new Headers({'X-Frame-Id':'42','X-Person-Boxes':JSON.stringify(boxes)})};
  await ctx.connectCamera();
  assert.equal(ctx.cameraFrame,42);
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
