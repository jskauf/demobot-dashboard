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
  const c={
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
    fetch:async url=>({ok:true,json:async()=>url==='/api/layout'?layout:{id:1,width:100,height:100,resolution:.04,origin:[-2,-2,0],png:''}}),
    CustomEvent:class {},dispatchEvent(){},
    canDrive:()=>c.enabledHere,enabledHere:false,drive:{armed:true,online:true,level:1,web_arm_session:1,rpm:[0,0],rpm_stamp_ms:t},
    routePacketAge:stamp=>t-stamp,stopPending:false,commandPending:false,actionPending:false,
    driveOffset:0,driveReceived:t,telemetryReceived:t,controllerId:'test12345',pin:'',webArmSession:1,WebSocket:{OPEN:1},
    driveSocket:{readyState:1,bufferedAmount:0,send(s){sends.push(JSON.parse(s));}},
    heldDirections:()=>keys,ultrasonicStop:'',routeLink:true,routeActions:0,voiceConnected:true,
    voiceSession:null,voiceStatus:{enabled:false},voiceWanted:false,voiceBusy:false,sentMotion:false
  };
  c.window=c;
  vm.createContext(c);
  vm.runInContext(source,c);
  vm.runInContext(app.slice(app.indexOf('let followRouteAt'),app.indexOf('async function arm(')),c);
  c.getPeopleMap=async()=>({state:'ok',mapId:1,ageMs:95,stamp:t-40,oldest:t-95,points:detection,raw:detection});
  function tick() {
    vm.runInContext('followRouteAt=followVoiceAt=performance.now()',c);
    c.driveReceived=c.telemetryReceived=c.drive.rpm_stamp_ms=t;
    handlers['demobot-telemetry']({detail:{clock_ms:t,ros:{online:true},drive:c.drive,
      mapping:{id:1,reset:{ticket:1},pose:[c.testX||0,0,0],pose_received_ms:t,pose_stamp_ms:t,wheels_online:true},
      lidar:{stamp:(t-80)/1000,id:t,points:Array.from({length:40},(_,i)=>[i-20,4])}}});
  }
  handlers['demobot-route-link']({detail:{available:true}});
  await settle();tick();await settle();visible([{isIntersecting:true}]);
  return {c,sends,nodes,keys,visible,tick,focus:()=>handlers.focus(),follow:()=>nodes.followPerson.onclick(),
    async move(ms,points) {
      await settle();
      t+=ms;detection=points;tick();
      for(const [fn,at] of [...timeouts])if(at<=t&&timeouts.delete(fn))fn();
      await settle(); c.tickDrive();
    }};
}
const points=[{x:2.5,y:0,radius:.28}];
test('follow requires explicit arming, never arms, launches one live target and brakes on loss',async()=>{
  const f=await setup();
  f.follow();assert.equal(f.c.personFollow.active(),false);assert.match(f.nodes.routeStatus.textContent,/Arm web/);
  f.c.enabledHere=true;f.follow();assert.ok(f.c.personFollow.active());assert.equal(f.sends.length,0);
  await f.move(185,points);await f.move(100,points);
  assert.ok(f.sends.at(-1)?.v>0,f.nodes.routeStatus.textContent);
  assert.equal(f.sends.at(-1).time_ms,10000+185-40-67);
  const stamp=f.sends.at(-1).time_ms;
  await f.move(100,[]);
  assert.ok(f.sends.at(-1).v>0 && f.sends.at(-1).v<=.14);
  assert.equal(f.sends.at(-1).w,0);
  assert.equal(f.sends.at(-1).time_ms,stamp);
  await f.move(100,[]);
  await f.move(100,[]);
  assert.equal(f.sends.at(-1).v,0);
  assert.match(f.nodes.routeStatus.textContent,/Paused/);
  for(let i=0;i<30;i++) await f.move(180,[]);
  assert.equal(f.c.personFollow.active(),true);
  for(let i=0;i<2;i++){
    await f.move(170,points);assert.equal(f.sends.at(-1).v,0);
  }
  await f.move(170,points);assert.ok(f.sends.at(-1).v>0);
  f.c.getPeopleMap=async()=>({state:'missed'});
  await f.move(150,[]);
  assert.equal(f.sends.at(-1).v,0);
  assert.equal(f.c.personFollow.active(),true);
});
test('manual arrows, button, visibility, voice and speed each cancel following',async()=>{
  for(const interrupt of [f=>f.keys.add('ArrowRight'),f=>f.follow(),f=>f.visible([{isIntersecting:false}]),f=>f.c.voiceStatus.enabled=true,f=>f.c.drive.level=0]){
    const f=await setup();f.c.enabledHere=true;f.follow();
    await f.move(185,points);await f.move(100,points);
    assert.ok(f.sends.at(-1)?.v>0);
    interrupt(f);f.c.tickDrive();
    assert.equal(f.c.personFollow.active(),false);assert.ok(f.sends.some(p=>p.v===0&&p.w===0));
  }
});
test('starting from Slow waits for confirmed Medium and respects cancellation',async()=>{
  for(const cancel of [true,false]){
    const f=await setup();
    f.c.enabledHere=true;f.c.drive.level=0;f.tick();
    let ready;
    f.c.followDrive.medium=()=>new Promise(resolve=>{ready=resolve;});
    const pending=f.follow();
    assert.equal(f.c.personFollow.active(),false);
    if(cancel)f.c.personFollow.cancel('Stop');
    f.c.drive.level=1;f.tick();ready();await pending;
    assert.equal(f.c.personFollow.active(),!cancel);
    assert.equal(f.sends.length,0);
  }
});
test('focus loss brakes without ending follow and requires fresh observations on return',async()=>{
  const f=await setup();f.c.enabledHere=true;await f.follow();
  await f.move(185,points);await f.move(100,points);
  assert.ok(f.sends.at(-1).v>0);
  f.c.personFollow.pauseForFocus();
  for(let i=0;i<6;i++)await f.move(170,points);
  assert.ok(f.c.personFollow.active());assert.equal(f.sends.at(-1).v,0);
  f.focus();await f.move(170,points);assert.equal(f.sends.at(-1).v,0);
  for(let i=0;i<4;i++)await f.move(170,points);
  assert.ok(f.sends.at(-1).v>0);
  f.follow();assert.equal(f.c.personFollow.active(),false);
});
test('web drive tracks through steering changes with no forced stops on a clear map',async()=>{
  const f=await setup();f.c.enabledHere=true;await f.follow();
  for(let i=0;i<12;i++){
    f.c.testX=.017*i;
    const y=.36*Math.sin(i*.52);
    await f.move(170,[{x:2.6,y,radius:.32}]);
  }
  assert.ok(f.sends.some(p=>p.v>0&&p.w>0));
  assert.ok(f.sends.some(p=>p.v>0&&p.w<0));
  assert.ok(f.sends.every(p=>p.v>0 && p.v+Math.abs(p.w)<=1));
});
