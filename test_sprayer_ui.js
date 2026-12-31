'use strict';
const {test} = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const vm = require('node:vm');
const html = fs.readFileSync(__dirname + '/web/index.html','utf8');
const source = fs.readFileSync(__dirname + '/web/sprayer.js','utf8');
const flush = () => new Promise(resolve => setImmediate(resolve));

function element() {
  const listeners = {};
  return {
    dataset: {}, value:'', disabled:false,
    addEventListener(type,fn) { listeners[type]=fn; },
    setPointerCapture() {},
    fire(type,props={}) {
      return listeners[type]({button:0,pointerId:1,preventDefault(){},...props});
    }
  };
}
async function bench() {
  const window=element(), document=element(), elements={}, sent=[];
  const get=document.getElementById=id=>{
    assert.ok(html.includes('id="'+id+'"'), id);
    return elements[id] ||= element();
  };
  let now=10, poll, tick;
  const f={online:true,reason:'',applied:[0,0],enabled:false,ready:false,version:1};
  async function fetch(path,opts) {
    assert.equal(path,'/api/sprayer');
    if (!opts.body) return {ok:true,json:async()=>({...f,clockMs:now})};
    const cmd=JSON.parse(opts.body);
    sent.push(cmd);
    if (cmd.action==='enable') f.enabled=true;
    if (cmd.action==='stop') f.enabled=f.ready=false;
    return {ok:true,json:async()=>({session:'mine'})};
  }
  vm.runInNewContext(source,{window,document,performance:{now:()=>now},fetch,AbortSignal,
    setTimeout:fn=>{poll=fn;},clearTimeout(){},setInterval:(fn,ms)=>{assert.equal(ms,80);tick=fn;}});
  await flush();
  function set(n,value) {
    const slider=get('spraySpeed'+n);
    slider.value=String(value);
    slider.fire('input');
  }
  async function enable() {
    await get('sprayerEnable').fire('click');
    await flush();
    assert.equal(get('sprayHold1').disabled,true);
    f.ready=true;
    await poll();
  }
  return {get,sent,set,enable,window,document,f,tick,poll:()=>poll(),advance:ms=>{now+=ms;}};
}

test('v1 reports output commands and wrapping counters, never measured flow', async()=>{
  const b=await bench();
  Object.assign(b.f,{applied:[25,0],sequence:0,commands:255});
  await b.poll();
  assert.equal(b.get('sprayerState').textContent,'Outputs active');
  assert.match(b.get('sprayApplied1').textContent,/Output 25% · valve commanded open/);
  assert.match(b.get('sprayApplied2').textContent,/Output off · valve commanded closed/);
  assert.match(b.get('sprayerBus').textContent,/Seq 0 · Count 255/);
  Object.assign(b.f,{applied:[0,0],faults:1});
  await b.poll();
  assert.match(b.get('sprayerBus').textContent,/Idle timeout/);
});

test('requires enable, confirmed OFF and a positive slider before any hold',async()=>{
  const b=await bench();
  b.set(1,27);
  b.get('sprayHold1').fire('pointerdown');
  b.tick();
  assert.deepEqual(b.sent,[]);
  await b.enable();
  assert.equal(b.get('sprayHold1').disabled,false);
  assert.equal(b.get('sprayHold2').disabled,true);
  assert.deepEqual(b.sent.map(x=>x.action),['enable']);
});

test('two contacts release independently, including lost capture',async()=>{
  const b=await bench();
  b.set(1,26); b.set(2,45);
  await b.enable();
  const a=b.get('sprayHold1'), c=b.get('sprayHold2');
  a.fire('pointerdown');
  c.fire('pointerdown',{pointerId:2});
  a.fire('pointerup',{pointerId:2});
  a.fire('pointercancel');
  c.fire('lostpointercapture',{pointerId:2});
  b.tick();
  assert.deepEqual(b.sent.slice(1).map(x=>x.speeds),[[26,0],[26,45],[0,45],[0,0]]);
  assert.deepEqual(b.sent.slice(1).map(x=>x.seq),[1,2,3,4]);
});

test('keyboard repeat does not latch, zero slider and key blur release',async()=>{
  const b=await bench();
  b.set(1,33); await b.enable();
  const a=b.get('sprayHold1');
  a.fire('keydown',{key:'Enter'});
  a.fire('keydown',{key:'Enter',repeat:true});
  a.fire('blur');
  a.fire('keydown',{key:' '});
  b.set(1,0);
  assert.deepEqual(b.sent.slice(1).map(x=>x.speeds),[[33,0],[0,0],[33,0],[0,0]]);
});

for (const what of ['drive stop','window blur','expired','feedback lost','page hidden']) {
  test(what+' cancels the session and cannot resume a hold',async()=>{
    const b=await bench();
    b.set(1,18); await b.enable();
    b.get('sprayHold1').fire('pointerdown');
    await flush();
    b.advance(80); b.tick(); await flush();
    assert.equal(b.sent.at(-1).seq,2);
    if (what==='drive stop') b.get('stop').fire('click');
    if (what==='window blur') b.window.fire('blur');
    if (what==='expired') {
      b.advance(500); b.tick();
      assert.equal(b.get('sprayerState').textContent,'Offline');
      assert.equal(b.get('sprayApplied1').textContent,'No feedback');
      assert.equal(b.get('sprayApplied2').textContent,'No feedback');
    }
    if (what==='feedback lost') {b.f.ready=false; b.f.online=false; await b.poll();}
    if (what==='page hidden') {b.document.hidden=true; b.document.fire('visibilitychange');}
    b.f.online=true; await b.poll(); b.tick();
    assert.equal(b.sent.at(-1).action,'stop');
    assert.equal(b.get('sprayHold1').disabled,true);
  });
}
