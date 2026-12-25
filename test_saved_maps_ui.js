'use strict';
const {test} = require('node:test');
const assert = require('node:assert/strict');
const {savedMapPose} = require('./web/saved-maps.js');

function near(actual, expected) {
  actual.forEach((v, i) => assert.ok(Math.abs(v - expected[i]) < 1e-8, `component ${i}: ${v} versus ${expected[i]}`));
}
const grid = {width: 600, height: 400, resolution: .01, origin: [-3, -2, 0]};

test('image clicks convert to map meters with image Y increasing downwards', () => {
  near(savedMapPose(grid, [300, 200], [320, 200]), [0, 0, 0]);
  near(savedMapPose(grid, [100, 40], [100, 20]), [-2, 1.6, Math.PI / 2]);
  near(savedMapPose(grid, [300, 200], [300, 230]), [0, 0, -Math.PI / 2]);
});

test('a rotated grid origin rotates both the position and wrapped heading', () => {
  const tile = {...grid, origin: [5, -7, Math.PI / 2]};
  near(savedMapPose(tile, [100, 200], [80, 200]), [3, -6, -Math.PI / 2]);
});

test('a second click too close to the first never defines a heading', () => {
  assert.equal(savedMapPose(grid, [50, 30], [50, 30]), null);
  assert.equal(savedMapPose(grid, [50, 30], [53, 31]), null);
});

const vm = require('node:vm');
const fs = require('node:fs');
const code = fs.readFileSync(require.resolve('./web/saved-maps.js'), 'utf8');
const settle = () => new Promise(resolve => setImmediate(resolve));
const id = 'a'.repeat(32);

async function dashboard({retry=false, pending=false, level=0}={}) {
  const nodes={}, posts=[], events={}, intervals=new Map();
  const state = {maps:[{name:'Circuit Launch Floor',id}], selectedId:id, navigationBlocked:true,
    operation:retry ? {state:'needs_seed',id,searchReady:true,message:'Too little evidence of nearby occlusion'} : {state:'idle'}};
  const parked={online:true, armed:false, rpm:[0,0], level,rpm_stamp_ms:900};
  let poll, release, serial=0;
  const listen=(event,fn)=>{events[event]=fn;};
  const ctx={
    document:{hidden:false, addEventListener:listen, getElementById(key) {
      return nodes[key] ??= {value:'',dataset:{},hidden:true,
        addEventListener(type,fn){this[type]=fn;},setAttribute(){},replaceChildren(...options){this.options=options;}};
    }},
    addEventListener:listen,dispatchEvent(){},Event,AbortSignal,
    crypto:{getRandomValues(a){return a.fill(++serial);}},
    Option:class {constructor(name,id){this.name=name;this.value=id;}},
    setInterval(fn,ms){intervals.set(fn,ms);return fn;},
    clearInterval(fn){intervals.delete(fn);},
    setTimeout(fn,ms){if(ms===160)queueMicrotask(fn);else poll=fn;return fn;},clearTimeout(){},
    stopPending:false,actionPending:false,
    getJSON:async path=>({'/api/telemetry':{clock_ms:1000,drive:parked},'/api/route/status':{running:false},
      '/api/voice/status':{enabled:false}}[path]),
    driveRequest:async(action,body)=>{
      posts.push({path:'/api/drive/'+action,body});
      return Object.assign(parked,body);
    },
    fetch:async(path,opts)=>{
      const ok=data=>({ok:true,json:async()=>data});
      if (path==='/api/maps') return ok({...state});
      if (path==='/api/drive/status') return ok(parked);
      const body=JSON.parse(opts.body);
      posts.push({path,body,method:opts.method,keepalive:opts.keepalive});
      if (path==='/api/maps/load') {
        if (pending) await new Promise(resolve=>{release=resolve;});
        state.operation={id,action:'load',state:'working',autoLocate:body.autoLocate,message:'Checking fresh scans…'};
        return ok(state.operation);
      }
      return ok({active:path==='/api/maps/heartbeat'});
    }
  };
  ctx.window=ctx;
  vm.runInNewContext(code,ctx);
  await settle();
  return {nodes,ctx,events,intervals,posts,state,parked,poll:()=>poll(),release:()=>release(),
    choose(){nodes.savedMapChoice.value=id;nodes.savedMapChoice.onchange();}};
}

test('one selection starts fresh localization and retains one lease through search and return',async()=>{
  const d=await dashboard(), {nodes,state,posts,intervals}=d;
  assert.equal(posts.length,0);
  d.choose();await settle();
  const key=posts[0].body.scanKey;
  assert.match(key,/^[a-f0-9]{32}$/);
  assert.equal(posts[0].path,'/api/maps/load');
  assert.equal(posts[0].method,'POST');
  assert.deepEqual(posts[0].body,{id,scanKey:key,autoLocate:true});
  assert.equal(nodes.savedMapChoice.value,'');
  assert.equal(nodes.savedMapStop.hidden,false);
  assert.equal(nodes.savedMapChoice.disabled,true);
  assert.equal(d.ctx.savedMaps.navigationBlocked,true);
  await settle();
  assert.equal(nodes.savedMapBanner.textContent,'Checking fresh scans…');
  for(const message of ['Scanning · 25° / 360°','Searching','Returning']) {
    state.operation={...state.operation,message};
    await d.poll();
    assert.equal(nodes.savedMapBanner.textContent,message);
    assert.equal(intervals.size,1);
    const [[beat,ms]]=[...intervals];
    assert.equal(ms,200);
    await beat();
    assert.equal(posts.at(-1).path,'/api/maps/heartbeat');
    assert.deepEqual(posts.at(-1).body,{scanKey:key});
    assert.equal(nodes.savedMapStop.hidden,false);
  }
  state.operation={id,action:'load',state:'done'};
  state.activeId=id; state.navigationBlocked=false;
  await d.poll();
  assert.equal(nodes.savedMapBanner.textContent,'Circuit Launch Floor · Position verified');
  assert.equal(d.ctx.savedMaps.navigationBlocked,false);
  assert.equal(nodes.savedMapStop.hidden,true);
  assert.equal(intervals.size,0);
  d.choose();await settle();
  assert.notEqual(posts.at(-1).body.scanKey,key);
  assert.equal(posts.at(-1).body.autoLocate,true);
  await settle();
});

test('retry requests a forced scan and manual search stays separate', async()=>{
  for(const mode of ['Retry','Search']) {
    const d=await dashboard({retry:true});
    assert.equal(d.nodes.savedMapRetry.hidden,true);
    d.choose(); await settle();
    d.state.operation={id,action:'load',state:'needs_seed',autoLocate:true,searchReady:true,message:'Too little evidence of nearby occlusion'};
    await d.poll();
    assert.doesNotMatch(d.nodes.savedMapBanner.textContent,/occlusion/i);
    d.nodes['savedMap'+mode].onclick();await settle();
    const body=d.posts[1].body;
    assert.deepEqual(body,{id,scanKey:body.scanKey,...(mode==='Search'?{search:true}:{})});
    await settle();
  }
});

test('stop, hidden page and navigation cancel exactly the outstanding lease',async()=>{
  for (const method of ['stop','visibilitychange','pagehide']) {
    const d=await dashboard();
    d.choose(); await settle();
    const beat=[...d.intervals.keys()][0];
    if(method==='stop') d.nodes.savedMapStop.onclick();
    else {d.ctx.document.hidden=true;d.events[method]();}
    assert.equal(d.intervals.size,0);
    assert.equal(d.nodes.savedMapStop.hidden,true);
    assert.equal(d.posts[1].path,'/api/maps/cancel');
    assert.equal(d.posts[1].keepalive,true);
    assert.deepEqual(d.posts[1].body,{scanKey:d.posts[0].body.scanKey});
    await beat(); await d.poll();
    assert.equal(d.posts.length,2);
  }
});

test('early Stop cancels a delayed load again on acknowledgement',async()=>{
  const d=await dashboard({pending:true});
  d.choose();await settle();
  d.nodes.savedMapStop.onclick();
  d.release(); await settle();
  assert.deepEqual(d.posts.map(p=>p.path),['/api/maps/load','/api/maps/cancel','/api/maps/cancel']);
  assert.ok(d.posts.every(p=>p.body.scanKey===d.posts[0].body.scanKey));
  assert.equal(d.intervals.size,0);
});

test('no hidden, route-active or duplicate load requests',async()=>{
  const d=await dashboard();
  d.ctx.document.hidden=true; d.choose();
  d.ctx.document.hidden=false;
  d.events['demobot-route']({detail:{running:true}}); d.choose();
  assert.equal(d.posts.length,0);
  d.events['demobot-route']({detail:{running:false}}); d.choose(); d.choose();await settle();
  assert.equal(d.posts.length,1);
  await settle();
});

test('no startup error or retry until a local map selection actually fails', async()=>{
  const d=await dashboard();
  for (const prop of [{},{autoScan:true},{autoLocate:true}]) {
    d.state.operation={id,state:'needs_seed',action:'load',message:'Not enough live map detail',...prop};
    await d.poll();
    assert.equal(d.nodes.savedMapRetry.hidden,true);
    assert.equal(d.nodes.savedMapSearch.hidden,true);
    assert.equal(d.nodes.savedMapBanner.textContent,'');
    assert.equal(d.ctx.savedMaps.navigationBlocked,true);
    assert.equal(d.nodes.savedMapChoice.disabled,false);
    assert.equal(d.posts.length,0);
  }
  d.choose(); await settle();
  d.state.operation={id,action:'load',autoLocate:true,state:'needs_seed',message:'Fresh scans disagree'};
  await d.poll();
  assert.equal(d.nodes.savedMapBanner.textContent,'Position unverified');
  assert.equal(d.nodes.savedMapRetry.hidden,false);
});
test('hide internal wall diagnostics but surface actual drive stops',async()=>{
 const d=await dashboard();
 d.choose();await settle();
 d.state.operation={id,action:'load',state:'error',message:'Wall verification failed · Too few well-spaced distant wall hits. Recovery needs localization: error'};
 await d.poll();
 assert.equal(d.nodes.savedMapBanner.textContent,'Position unverified');
 d.state.operation.message='Could not confirm Stop. Check the physical E-stop.';
 await d.poll();
 assert.match(d.nodes.savedMapBanner.textContent,/E-stop/);
});

test('selection and retry each switch an idle parked drive to Slow and verify the cached result', async()=>{
  for (const level of [1,2]) {
    const d=await dashboard({level});
    d.choose();await settle();
    assert.deepEqual(d.posts.map(p=>p.path),['/api/drive/speed','/api/maps/load']);
    assert.equal(d.posts[0].body.level,0);
    assert.equal(d.posts[1].body.autoLocate,true);
    d.state.operation={state:'needs_seed',id,autoLocate:true,message:'Scan paused. Check drive, E-stop and Slow speed.'};
    d.parked.level=level;
    await d.poll();
    assert.doesNotMatch(d.nodes.savedMapBanner.textContent,/Park in Slow/);
    d.nodes.savedMapRetry.onclick();await settle();
    assert.deepEqual(d.posts.slice(2).map(p=>p.path),['/api/drive/speed','/api/maps/load']);
    assert.equal(d.posts[3].body.autoLocate,undefined);
    assert.notEqual(d.posts[1].body.scanKey,d.posts[3].body.scanKey);
  }
});
test('a cached Medium status cannot start a turn, even if the speed request acknowledged Slow',async()=>{
  const d=await dashboard({level:1});
  d.ctx.driveRequest=async()=>({...d.parked,level:0});
  d.choose();await settle();
  assert.deepEqual(d.posts.map(p=>p.path),['/api/maps/cancel']);
  assert.match(d.nodes.savedMapBanner.textContent,/not confirmed/);
});
test('armed, moving, occupied, stale and faulty drives cannot change speed or load',async()=>{
  for(const patch of [{armed:true},{driver:'other'},{rpm:[0,1]},{rpm_stamp_ms:0},{estop:true},{fault:1},{online:false}]){
    const d=await dashboard({level:1});
    Object.assign(d.parked,patch);
    d.choose();await settle();
    assert.deepEqual(d.posts.map(p=>p.path),['/api/maps/cancel']);
  }
});
test('cancelling during speed confirmation revokes the key before a deferred load',async()=>{
  for(const cancel of [d=>d.nodes.stop.click(),d=>d.nodes.savedMapStop.onclick(),d=>d.events.keydown({key:'Escape'}),
        d=>d.events.pagehide(),d=>d.events['demobot-route']({detail:{running:true}}),
        d=>{d.ctx.document.hidden=true;d.events.visibilitychange();}]) {
    const d=await dashboard({level:1});
    let finish;
    d.ctx.driveRequest=()=>new Promise(r=>{finish=r;});
    d.choose(); await settle();
    cancel(d);
    finish(Object.assign(d.parked,{level:0}));await settle();
    assert.deepEqual(d.posts.map(p=>p.path),['/api/maps/cancel']);
    assert.equal(d.intervals.size,0);
  }
});
