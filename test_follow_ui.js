'use strict';
const {test} = require('node:test');
const assert = require('node:assert/strict');
const fs=require('node:fs'),vm=require('node:vm');
const app=fs.readFileSync(require.resolve('./web/app.js'),'utf8');
const source=fs.readFileSync(require.resolve('./web/map.js'),'utf8');
const layout=require('./geometry.json');
const settle=()=>new Promise(resolve=>setImmediate(resolve));

async function setup() {
  let t=10000, visible, timeouts=new Map(), handlers={}, nodes={}, sends=[], detection=[], keys=new Set();
  function node(id) {
    return nodes[id] ??= {dataset:{},setAttribute(k,v){this[k]=v;},getAttribute(k){return this[k];},addEventListener(){},
      querySelector(){return null;},getContext(){return {drawImage(){},getImageData(){return {data:new Uint8Array(40000).fill(255)};}};},
      getBoundingClientRect(){return {width:460,height:460};}};
  }
  const planner = require('./web/map.js').createWaypointPlanner();
  const requests=[], timers=new Set();
  const c={
    element:node,crypto:require('node:crypto').webcrypto,Date:{now:()=>t},
    setInterval:fn=>{timers.add(fn);return fn;},clearInterval:fn=>timers.delete(fn),
    document:{hidden:false,getElementById:node,createElement:node,addEventListener(){},readyState:'complete'},
    requestAnimationFrame(){},performance:{now:()=>t},atob,Blob,AbortController,AbortSignal,
    setTimeout(fn,ms){timeouts.set(fn,t+ms);return fn;},clearTimeout(fn){timeouts.delete(fn);},
    addEventListener(name,fn){handlers[name]=fn;},
    ResizeObserver:class {observe(){}},
    IntersectionObserver:class {constructor(fn){visible=fn;}observe(){}},
    Worker:class {postMessage(q){ if(q.map) planner.prepare(q.map);
      if(q.personPlan) {
      assert.ok(q.directOnly);
      this.onmessage({data:{...planner.plan(q),personPlan:true,mapId:q.mapId,generation:q.generation}});
    }}},
    savedMaps:{navigationBlocked:false},createImageBitmap:async()=>({width:100,height:100,close(){}}),
    fetch:async url=>({ok:true,json:async()=>url==='/api/layout'?layout:{id:c.mapRevision||1,width:100,height:100,resolution:.04,origin:[-2,-2,0],png:''}}),
    CustomEvent:class {},dispatchEvent(){},
    canDrive:()=>c.enabledHere&&!c.document.hidden,enabledHere:false,drive:{armed:true,online:true,level:1,web_arm_session:1,rpm:[0,0],rpm_stamp_ms:t},
    routePacketAge:stamp=>t-stamp,stopPending:false,commandPending:false,actionPending:false,
    driveOffset:0,driveReceived:t,telemetryReceived:t,controllerId:'test12345',pin:'',webArmSession:1,WebSocket:{OPEN:1},
    driveSocket:{readyState:1,bufferedAmount:0,send(s){sends.push(JSON.parse(s));}},
    heldDirections:()=>keys,ultrasonicStop:'',routeLink:true,routeActions:0,voiceConnected:true,
    voiceSession:null,voiceStatus:{enabled:false},voiceWanted:false,voiceBusy:false,sentMotion:false
  };
  c.botboxUwb={watch(){},read:()=>c.noTag?null:{meters:2.6,latest:2.6,near:c.tooClose?.72:2.54,at:t-90,age:90,epoch:'x',spacing:13,height:80}};
  c.window=c;
  node('uwbSpacing').value='13'; node('uwbTagHeight').value='100'; node('uwbBoardHeight').value='20';
  const original=c.fetch;
  c.fetch=async(url,options)=>{
    if(!url.startsWith('/api/follow/'))return original(url,options);
    const op=url.split('/').at(-1),data=JSON.parse(options.body);
    requests.push({op,data});
    const reply={active:op!=='stop',reason:'Following · 2.1 m',gridId:1,stamp:t-50,
      target:{x:2.1,y:0,radius:.46,estimated:false,meters:2.1}};
    if(c.delayStart && op==='start')await c.delayStart;
    const reject=c.reject===op;
    return {ok:!reject,json:async()=>reject?{error:'Rejected'}:reply};
  };
  vm.createContext(c);
  vm.runInContext(source,c);
  vm.runInContext(app.slice(app.indexOf('let followRouteAt'),app.indexOf('async function arm(')),c);
  c.getPeopleMap=async()=>({state:'ok',mapId:1,ageMs:95,stamp:t-40,oldest:t-95,points:detection.map(p=>({...p,uwb:c.botboxUwb.read()})),raw:detection.map(p=>({...p,uwb:c.botboxUwb.read()}))});
  function tick() {
    vm.runInContext('followRouteAt=followVoiceAt=performance.now()',c);
    c.driveReceived=c.telemetryReceived=c.drive.rpm_stamp_ms=t;
    handlers['demobot-telemetry']({detail:{clock_ms:t,ros:{online:true},drive:c.drive,
      mapping:{id:c.mapRevision||1,reset:{ticket:1},pose:[c.testX||0,0,c.testYaw||0],pose_received_ms:t,pose_stamp_ms:t-(c.poseLag||0),wheels_online:true},
      lidar:{stamp:(t-(c.scanLag||80))/1000,id:t,points:Array.from({length:40},(_,i)=>[i-20,4])}}});
  }
  handlers['demobot-route-link']({detail:{available:true}});
  await settle();tick();await settle();visible([{isIntersecting:true}]);
  return {c,sends,nodes,keys,visible,tick,requests,handlers,async beat(){t+=100;tick();for (const fn of timers)await fn();await settle();},advance:ms=>{t+=ms;},focus:()=>handlers.focus(),follow:()=>nodes.followPerson.onclick(),
    async move(ms,points) {
      await settle();
      t+=ms;detection=points;tick();
      for(const [fn,at] of [...timeouts])if(at<=t&&timeouts.delete(fn))fn();
      await settle(); c.tickDrive();
    }};
}
async function active(){
 const f=await setup(); f.c.enabledHere=true;
 await f.follow(); await settle();
 assert.ok(f.c.personFollow.active(),f.nodes.routeStatus.textContent);
 return f;
}
test('page never arms or starts Follow without explicit operator control',async()=>{
 const f=await setup();await f.follow();assert.equal(f.requests.length,0);
 assert.match(f.nodes.routeStatus.textContent,/Arm web/);
 f.c.enabledHere=true;f.c.drive.rpm=[3,0];await f.follow();
 assert.match(f.nodes.routeStatus.textContent,/Park/);assert.equal(f.requests.length,0);
});
test('page sends consent, geometry and ordered supervision, never wheel demands',async()=>{
 const f=await active();
 for(let i=0;i<10;i++){await f.beat();f.c.tickDrive();}
 const first=f.requests[0];assert.equal(first.op,'start');
 assert.equal(first.data.spacing,13);assert.equal(first.data.height,80);assert.equal(first.data.arm,1);
 let n=0;
 for(const {op,data} of f.requests.slice(1)){
  assert.equal(op,'beat');assert.equal(data.key,first.data.key);assert.equal(data.beat,++n);
  assert.equal(data.focused,true);assert.equal(data.v,undefined);assert.equal(data.w,undefined);
 }
 assert.equal(n,11);assert.equal(f.sends.length,0);
 assert.match(f.nodes.mapPeopleStatus.textContent,/2.10 m/);
 await f.follow();assert.equal(f.requests.at(-1).op,'stop');
 assert.equal(f.c.personFollow.active(),false);
});
test('scrolling and an unrelated status poll cannot end a supervised session',async()=>{
 const f=await active();f.visible([{isIntersecting:false}]);f.handlers['demobot-route-link']({detail:{available:false}});
 f.c.voiceConnected=false;f.c.routeLink=false;
 await f.beat();f.c.tickDrive();
 assert.ok(f.c.personFollow.active());assert.equal(f.requests.at(-1).op,'beat');
});
test('blur clears manual controls without interrupting a visible Follow session',async()=>{
 const f=await active();
 let cleared=0;
 f.c.clearDirections=()=>{cleared++;f.keys.clear();};
 vm.runInContext(app.slice(app.indexOf("window.addEventListener('blur'"),app.indexOf("window.addEventListener('pagehide', releaseDirections")),f.c);
 f.handlers.blur(); await f.beat();
 assert.equal(cleared,1);
 assert.ok(f.c.personFollow.active());
 assert.equal(f.requests.at(-1).op,'beat');
 assert.equal(f.requests.at(-1).data.focused,true);
 assert.ok(!f.requests.some(r=>r.op==='stop'||r.data.focused===false));
 assert.equal(f.sends.length,0);
 assert.doesNotMatch(f.nodes.routeStatus.textContent,/Paused/);
});
test('manual inputs, mode changes, page hiding, disarm and changed arm session revoke',async()=>{
 for(const change of [f=>f.keys.add('ArrowLeft'),f=>f.c.drive.level=2,f=>f.c.document.hidden=true,
    f=>f.c.drive.web_arm_session=2,f=>f.c.enabledHere=false,f=>f.c.voiceStatus.enabled=true,
    f=>f.c.ultrasonicStop='Proximity']){
  const f=await active();change(f);await f.beat();f.c.tickDrive();
  assert.equal(f.c.personFollow.active(),false,String(change));assert.equal(f.requests.at(-1).op,'stop');
 }
});
test('missing Medium confirmation prevents follow',async()=>{
 const f=await setup();f.c.enabledHere=true;f.c.drive.level=0;
 f.c.followDrive.medium=async()=>{throw Error('Medium unavailable');};
 await f.follow();assert.equal(f.requests.length,0);
});
test('rejected heartbeats stop and never automatically start again',async()=>{
 const f=await active();f.c.reject='beat';await f.beat();
 assert.equal(f.requests.at(-1).op,'stop');assert.equal(f.c.personFollow.active(),false);
 const n=f.requests.length;await f.beat();assert.equal(f.requests.length,n);
});
test('cancel before start ACK cannot resurrect the Pi worker',async()=>{
 const f=await setup();f.c.enabledHere=true;
 let finish;f.c.delayStart=new Promise(r=>finish=r);
 const promise=f.follow();await settle();await f.follow();finish();await promise;
 assert.deepEqual(f.requests.map(x=>x.op),['start','stop']);
 assert.equal(f.c.personFollow.active(),false);
});
