'use strict';

const {test} = require('node:test');
const assert = require('node:assert/strict');
const {readFileSync} = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

const script = readFileSync(path.join(__dirname, 'web', 'app.js'), 'utf8');
const voice = script.slice(script.indexOf('let voiceSession = null;'), script.indexOf('function heldDirections()'));
const arm = script.slice(script.indexOf('async function arm('), script.indexOf('async function changeSpeed('));

function mockDashboard(shared = {}) {
  const calls = [], controls = new Map(), listeners = new Map();
  const motor = {online: true, level: 0, armed: false, rpm: [0,0], pin: false};
  const status = shared.status || {enabled: false, supportsVoiceArm: true, state: 'off'};
  const storage = shared.storage || new Map();
  const selection = {count: 0, options: null};
  let running = false, failureStatus = null;
  const element = id => {
    if (!controls.has(id)) controls.set(id, {setAttribute(){}, addEventListener(){}});
    return controls.get(id);
  };
  const context = {
    AbortSignal, crypto: require('node:crypto').webcrypto, performance, clearTimeout(){}, setTimeout(){},
    document: {hidden: false, addEventListener(name, fn){listeners.set(name,fn);}}, element, display(id, text) {element(id).textContent = text;},
    window: {localStorage: {getItem:key=>storage.get(key)||null,setItem:(key,value)=>storage.set(key,value),removeItem:key=>storage.delete(key)},addEventListener(name, fn){listeners.set(name,fn);}, prompt(){return 'correct-pin';},
      waypointNavigation:{voiceSelection:()=>selection,isRunning:()=>running}},
    controllerId:shared.owner || 'abc123abc123',pin:'',drive:motor,actionPending:false,stopPending:false,enabledHere:false,
    clearDirections(){},heldDirections:()=>new Set(),sentMotion:false,lastRequest:Promise.resolve(),webArmSession:null,
    showDrive(data){context.drive = data;}, canDrive:()=> context.enabledHere && context.drive.armed && !context.actionPending,
    getJSON:async url=>url==='/api/route/status'?{running}:motor,
    driveRequest:async(action, body)=> {
      calls.push({action, body}); assert.equal(action,'arm'); assert.equal(body.voice,true);
      motor.armed=true; motor.web_arm_session=9; return {...motor};
    },
    fetch:async(url,opts)=>{
      const action=url.split('/').at(-1), body=opts.body?JSON.parse(opts.body):null;
      calls.push({action,body});
      if (action==='enable') Object.assign(status,{persistent:false, requested:!!body.persistent},{enabled:true,driveAuthorized:body.driveAuthorized,routeSelected:!!body.goals,state:'listening'});
      if (action==='disable') Object.assign(status,{persistent:false},{enabled:false,driveAuthorized:false,routeSelected:false,state:'off'});
      if(action==='refresh' && failureStatus!==null) {
        const code=failureStatus;failureStatus=null;
        if(code===0)throw Error('network timeout');
        return {ok:false,status:code,json:async()=>({error:'expired'})};
      }
      if (action==='refresh' && status.requested && status.enabled) status.persistent=true;
      return {ok:true,json:async()=>({...status, ...(action==='enable'?{lease:'a'.repeat(48)}:{})})};
    },
  };
  vm.createContext(context);vm.runInContext(voice+'\n'+arm,context);
  const run=code=>vm.runInContext(code,context);
  context.initialStatus=status;run("voiceStatus={...initialStatus};voiceConnected=true");
  function select(goals, loopToStart) {
    selection.count=goals.length;
    selection.options=goals.length?{goals,first:0,level:motor.level,loopToStart,startPose:[0,0,.7],mapTicket:17}:null;
    context.window.robotVoice.selectionChanged();
  }
  return {calls,run,motor,status,context,select,element, listeners,storage,
    setRunning: v=>{running=v;}, failRefresh: code=>{failureStatus=code;}};
}

test('one click arms using the operator PIN, enables a three-point loop, and emits no motor velocity', async()=>{
  const f=mockDashboard();f.motor.pin=true;f.select([[1,2],[2,3],[4,1]],true);
  await f.run("changeVoice('control')");
  assert.deepEqual(f.calls.map(x=>x.action),['arm','enable','refresh']);
  const body=f.calls[1].body;
  assert.equal(body.pin,'correct-pin');assert.equal(body.driveAuthorized,true);assert.equal(body.mapTicket,17);
  assert.equal(body.loopToStart,true);assert.deepEqual(body.goals,[[1,2],[2,3],[4,1]]);
  assert.equal(f.status.routeSelected,true);
});

test('mic test never arms and later drive arming or waypoint edits do not promote it',async()=>{
  const f=mockDashboard();await f.run("changeVoice('test')");
  f.motor.armed=f.context.enabledHere=true;f.select([[1,2]],false);
  await f.run('applyVoiceSelection()');
  assert.deepEqual(f.calls.map(x=>x.action),['enable','refresh']);
  assert.equal(f.calls[0].body.driveAuthorized,false);assert.equal(f.status.routeSelected,false);
});

test('committed edits revoke an old route before binding the latest points, once',async()=>{
  const f=mockDashboard();await f.run("changeVoice('control')");
  assert.equal(f.status.driveAuthorized,true);assert.equal(f.status.routeSelected,false);
  await f.context.window.robotVoice.revokeMotion();
  f.select([[2,2]],false);f.select([[2,2],[4,1]],true);
  await f.run('applyVoiceSelection()');
  const grants=f.calls.filter(c=>c.action==='enable'&&c.body.goals);assert.equal(grants.length,1);
  assert.deepEqual(grants[0].body.goals,[[2,2],[4,1]]);assert.equal(grants[0].body.loopToStart,true);
  await f.run('applyVoiceSelection()');assert.equal(f.calls.filter(c=>c.action==='enable'&&c.body.goals).length,1);
  assert.equal(f.calls.filter(c=>c.action==='arm').length,1);
});

test('refuses moving, already navigating, or differently owned drive before arming',async()=>{
  for(const condition of ['moving','route','owner','noCap','pin']){
    const f=mockDashboard();
    if(condition==='moving')f.motor.rpm=[1,0];
    if(condition==='route')f.setRunning(true);
    if(condition==='owner')f.motor.driver='web:someoneelse';
    if(condition==='noCap')f.run('voiceStatus.supportsVoiceArm=false');
    if(condition==='pin'){f.motor.pin=true;f.context.window.prompt=()=>'';}
    await f.run("changeVoice('control')");
    assert.equal(f.calls.length,0);assert(f.element('voiceFeedback').textContent);
  }
});

test('a dropped acknowledgment retries the same lease, a 409 ends it without recreation',async()=>{
  const f=mockDashboard();await f.run("changeVoice('control')");
  f.failRefresh(0);await f.run('pollVoice()');
  const refreshes=f.calls.filter(c=>c.action==='refresh');assert.equal(refreshes.length,3);
  assert.equal(refreshes[1].body.lease,refreshes[2].body.lease);
  f.failRefresh(409);await f.run('pollVoice()');await f.run('pollVoice()');
  assert.equal(f.status.enabled,false);assert.equal(f.calls.filter(c=>c.action==='arm').length,1);
  assert.equal(f.calls.filter(c=>c.action==='enable').length,1);
});

test('page exit during asynchronous preflight cancels the pending arm',async()=>{
  const f=mockDashboard();let resolveStatus;
  f.context.getJSON= url=>url.endsWith('route/status')?Promise.resolve({running:false}):new Promise(resolve=>{resolveStatus=resolve;});
  const pending=f.run("changeVoice('control')");f.listeners.get('pagehide')();resolveStatus(f.motor);
  await pending;assert.deepEqual(f.calls,[]);
});


test('Stop during a queued arm cancels it even after the Stop request has returned', async()=>{
  const f=mockDashboard();
  let releaseQueue;
  f.context.lastRequest=new Promise(resolve=>{releaseQueue=resolve;});
  const pending=f.run("changeVoice('control')");
  await new Promise(resolve=>setImmediate(resolve));
  assert.equal(f.context.actionPending,true);
  f.run('voiceOperatorEpoch++;stopPending=false');
  releaseQueue();
  await pending;
  assert.equal(f.calls.length,0);
});

test('opening a hidden tab again does not revive a previous voice grant',async()=>{
  const f=mockDashboard();
  await f.run("changeVoice('control')");
  f.context.document.hidden=true;f.listeners.get('visibilitychange')();
  await new Promise(resolve=>setImmediate(resolve));
  f.context.document.hidden=false;f.listeners.get('visibilitychange')();
  await f.run('pollVoice()');
  assert.equal(f.status.enabled,false);
  assert.equal(f.calls.filter(c=>c.action==='arm').length,1);
  assert.equal(f.calls.filter(c=>c.action==='enable').length,1);
});

test('a failed upgrade preserves an existing microphone-only test',async()=>{
  const f=mockDashboard();
  await f.run("changeVoice('test')");f.motor.rpm=[1,0];
  await f.run("changeVoice('control')");
  assert.equal(f.status.enabled,true);
  assert.equal(f.status.driveAuthorized,false);
  assert.equal(f.calls.filter(c=>c.action==='arm').length,0);
  assert.match(f.element('voiceFeedback').textContent,/Park/);
});

test('a localization hold prevents granting voice motion or arming',async()=>{
  const f=mockDashboard();f.context.window.savedMaps={navigationBlocked:true};
  await f.run("changeVoice('control')");
  assert.equal(f.calls.length,0);assert.match(f.element('voiceFeedback').textContent,/map position/);
});

test('confirmed onboard enrollment survives background, page closure and loss of network',async()=>{
  const status={enabled:false,supportsVoiceArm:true,supportsOnboardVoice:true};
  const f=mockDashboard({status});f.select([[1,1],[2,0]],true);
  await f.run("changeVoice('control')");
  assert.equal(f.calls.find(c=>c.action==='enable').body.persistent,true);
  assert(status.persistent);assert.equal(f.storage.size,1);
  f.context.document.hidden=true;f.listeners.get('visibilitychange')();f.listeners.get('pagehide')();
  assert.equal(f.calls.filter(c=>c.action==='disable').length,0);
  f.context.document.hidden=false;f.failRefresh(0);await f.run('pollVoice()');
  assert(status.enabled);assert.equal(f.storage.size,1);
  await f.run('pollVoice()');
  assert.equal(f.calls.filter(c=>c.action==='enable').length,1);
  assert.equal(f.calls.filter(c=>c.action==='arm').length,1);
  assert.equal(f.calls.filter(c=>c.action==='disable').length,0);
});

test('new tab recovers exactly the prior voice capability, preserves onboard route, and can disable',async()=>{
  const status={enabled:false,supportsVoiceArm:true,supportsOnboardVoice:true};
  const f=mockDashboard({status});f.motor.pin=true;f.select([[1,1],[2,0]],true);
  await f.run("changeVoice('control')");
  const saved=JSON.parse(Array.from(f.storage.values())[0]);
  assert(!('pin' in saved));assert(!('goals' in saved));
  const reopened=mockDashboard({status,storage:f.storage,owner:'newtab1234'});
  await reopened.run('pollVoice()');
  assert.deepEqual(reopened.calls.map(c=>c.action),['refresh']);
  assert.equal(reopened.calls[0].body.id,'abc123abc123');
  assert.match(reopened.element('voiceRoute').textContent,/2 waypoints · loop to start on BotBox/);
  reopened.context.window.robotVoice.discardDraft();reopened.select([[9,9]],false);
  await reopened.run('applyVoiceSelection()');
  assert(status.routeSelected);assert.equal(reopened.calls.length,1);
  await reopened.run("changeVoice('control')");
  assert.deepEqual(reopened.calls.map(c=>c.action),['refresh','disable']);
  assert.deepEqual(reopened.calls.at(-1).body,{id:saved.owner,draftId:saved.draftId,lease:saved.lease});
  assert.equal(f.storage.size,0);assert.equal(status.enabled,false);
});

test('revoked durable capability is forgotten without arm, enable, or unsolicited disable',async()=>{
  const status={enabled:false,supportsVoiceArm:true,supportsOnboardVoice:true};
  const f=mockDashboard({status});await f.run("changeVoice('test')");
  const r=mockDashboard({status,storage:f.storage});r.failRefresh(409);await r.run('pollVoice()');
  assert.equal(r.storage.size,0);
  assert.deepEqual(r.calls.map(c=>c.action),['refresh']);
});

test('navigating during an upgrade keeps onboard mic testing and cancels the pending arm',async()=>{
  const status={enabled:false,supportsVoiceArm:true,supportsOnboardVoice:true};
  const f=mockDashboard({status});await f.run("changeVoice('test')");
  let release;
  f.context.getJSON=url=>url.endsWith('route/status')?Promise.resolve({running:false}):new Promise(resolve=>{release=resolve;});
  const activation=f.run("changeVoice('control')");
  f.listeners.get('pagehide')();release(f.motor);
  await activation;
  assert.equal(status.persistent,true);
  assert.equal(status.driveAuthorized,false);
  assert.equal(f.calls.filter(c=>c.action==='arm').length,0);
});

test('voice metrics show the actual noise floor and distinguish movement from listening', () => {
  const f=mockDashboard({status:{enabled:true,state:'moving',levels:[-21,-21],
    signal:{noiseDb:-56,clipping:true},recognition:{earlyStop:true},audioGaps:2}});
  f.run("renderVoice()");
  assert.equal(f.element('voiceState').textContent,'Moving');
  assert.equal(f.element('voiceRight').value,-56);
  assert.match(f.element('voiceQuality').textContent,/Mic clipping.*2 audio gaps.*Stop detected/);
  f.run("voiceStatus = {enabled:false,state:'off',accepted:2,rejected:1};renderVoice()");
  assert.match(f.element('voiceQuality').textContent,/2 accepted.*1 rejected/);
});
