'use strict';
const {test} = require('node:test');
const assert = require('node:assert/strict');
const vm = require('node:vm');
const fs = require('node:fs');
const html = fs.readFileSync('web/index.html','utf8');
const code = fs.readFileSync('web/saved-maps.js','utf8');
const settle = () => new Promise(done => setImmediate(done));
function setup(initial = {}, saved = null) {
  const nodes = {}, handlers = {}, posts = [];
  function element(id) {
    assert(html.includes('id="'+id+'"'),id);
    return nodes[id] ??= {
      value:'', dataset:{}, hidden:true, addEventListener(){}, setAttribute(){}, focus(){},
      getContext(){return {}}, replaceChildren(...options){this.options=options}
    };
  }
  const maps = [{id:'b',name:'Recovery',savedMs:4,backup:true},{id:'a',name:'Office',savedMs:1},{id:'c',name:'Home',savedMs:3}];
  const state = {maps,operation:{state:'idle'},navigationBlocked:false,...initial};
  const win = {dispatchEvent(){},addEventListener(name,fn){handlers[name]=fn}};
  const document = {getElementById:element,addEventListener(name,fn){handlers[name]=fn}};
  vm.runInNewContext(code,{
    document,window:win,Event,AbortSignal,crypto:require('node:crypto').webcrypto,Uint8Array,
    stopPending:false,actionPending:false,
    getJSON:async path=>({
      '/api/telemetry':{clock_ms:1000,drive:{online:true,armed:false,level:0,rpm:[0,0],rpm_stamp_ms:995}},
      '/api/route/status':{running:false}, '/api/voice/status':{enabled:false}}[path]),
    clearInterval(){delete handlers.heartbeat},setInterval(fn){handlers.heartbeat=fn},
    Option:class {constructor(text,value){this.text=text;this.value=value}},
    clearTimeout(){},setTimeout(){},fetch:async(path,options)=>{
      if(options.body) {
        posts.push([path,JSON.parse(options.body)]);
        if (path === '/api/maps/heartbeat') return {ok:true,json:async()=>({active:true})};
        if (saved) saved(state, JSON.parse(options.body));
      }
      return {ok:true,json:async()=>options.body?{state:'working'}:state};
    }
  });
  return {nodes,handlers,posts,state,win,document};
}
test('persistent disagreement identifies the source without initiating motion',async()=>{
 const {nodes,win,posts}=setup({activeId:'c',selectedId:'c',navigationBlocked:true,
   localization:{wallConflict:true,hits:21,known:125},localCrossings:{id:1,cells:[23]}});
 await settle();
 assert.match(nodes.savedMapBanner.textContent,/position uncertain.*21\/125/);
 assert.equal(win.savedMaps.crossings.id,1);
 assert.equal(win.savedMaps.navigationBlocked,true);
 assert.equal(posts.length,0);
});
// Startup diagnostics stay hidden until this tab asks to load a map.
async function selectHere(d) {
  await settle();
  assert(d.nodes.savedMapRetry.hidden);
  assert.equal(d.posts.length,0);
  d.nodes.savedMapChoice.value='c';
  d.nodes.savedMapChoice.onchange();
  await settle();
  assert.equal(d.posts.length,1);
  assert.equal(d.posts[0][1].autoLocate,true);
  d.posts.length=0;
  return d;
}
test('Only named maps appear, newest first. Selection loads once and the same map can be retried.', async()=>{
 const {nodes,posts,state,win}=setup(); await settle();
 assert(!html.includes('<dialog'));
 const choice=nodes.savedMapChoice;
 assert.deepEqual(choice.options.map(o=>o.text),['Saved maps','Home','Office']);
 assert.equal(posts.length,0);
 state.operation={state:'needs_seed',autoLocate:true,id:'c',action:'load'}; state.navigationBlocked=true;
 choice.value='c';choice.onchange();
 assert.equal(choice.disabled,true);assert.equal(win.savedMaps.navigationBlocked,true);
 await settle();
 assert.equal(choice.value,'');assert(!nodes.savedMapRetry.hidden);
 assert(!html.includes('savedMapSeed'));assert(!code.includes('Tap where'));
 assert.equal(posts.length,1);assert.equal(posts[0][0],'/api/maps/load');assert.equal(posts[0][1].id,'c');assert.match(posts[0][1].scanKey,/^[a-f0-9]{32}$/);
 state.navigationBlocked=false;state.activeId='c';state.operation={state:'done',action:'load',id:'c'};
 nodes.savedMapRetry.onclick(); await settle();
 assert.notEqual(posts[1][1].scanKey,posts[0][1].scanKey);assert(!('seed' in posts[1][1]));
 assert.equal(posts.length,2);assert.equal(nodes.savedMapRetry.hidden,true);assert.match(nodes.savedMapBanner.textContent,/Home.*verified/);
});
test('Route blocks selection and saving stays separate',async()=>{
 const {nodes,handlers,posts}=setup();await settle();
 handlers['demobot-route']({detail:{running:true}});
 assert(nodes.savedMapChoice.disabled && nodes.savedMapNew.disabled);
 handlers['demobot-route']({detail:{running:false}});
 nodes.savedMapNew.onclick();nodes.savedMapName.value='Workshop';nodes.savedMapName.oninput();
 nodes.savedMapSaveForm.onsubmit({preventDefault(){}});await settle();
 assert.deepEqual(posts,[['/api/maps/save',{name:'Workshop'}]]);
});

test('Save map updates the verified active map once, without opening a name form',async()=>{
 const {nodes,posts}=setup({activeId:'a',versionedSaves:true});await settle();
 nodes.savedMapNew.onclick();nodes.savedMapNew.onclick();await settle();
 assert.equal(nodes.savedMapSaveForm.hidden,true);
 assert.deepEqual(posts,[['/api/maps/save',{id:'a',savedMs:1}]]);
});
test('Saving twice on a running legacy service shows one name and loads the latest graph',async()=>{
 const root='1'.repeat(32), next='2'.repeat(32), last='3'.repeat(32);
 const {nodes,posts}=setup({activeId:root,maps:[{id:root,name:'BotBox floor',savedMs:1}]},(state,body)=>{
   if (!body.name) return;
   const id=body.id===root?next:last;
   state.maps.unshift({id,name:body.name,savedMs:state.maps.length+1});
   state.activeId=id;
   state.operation={action:'save',state:'done',id};
 });
 await settle();
 for(const id of [next,last]) {
   await nodes.savedMapNew.onclick();
   assert.deepEqual(nodes.savedMapChoice.options.map(o=>o.text),['Saved maps','BotBox floor']);
   assert.equal(nodes.savedMapChoice.options[1].value,id);
   assert.equal(nodes.savedMapBanner.textContent,'BotBox floor · Saved');
   assert(nodes.savedMapSaveForm.hidden);
 }
 nodes.savedMapChoice.value=last;nodes.savedMapChoice.onchange();await settle();
 assert.equal(posts[2][1].id,last);
});
test('a stale tab or unverified pose cannot update a different map',async()=>{
 const {nodes,state,posts}=setup({activeId:'a'});await settle();
 state.activeId='c';await nodes.savedMapNew.onclick();
 assert.equal(posts.length,0);
 state.navigationBlocked=true;await nodes.savedMapNew.onclick();
 assert(nodes.savedMapNew.disabled);
 assert.equal(posts.length,0);
});

test('E-stop blocks retry and never opens a manual picker or sends motion',async()=>{
 const {nodes,posts}=await selectHere(setup({operation:{state:'needs_seed',autoLocate:true,id:'c',autoScan:true},navigationBlocked:true,estop:true}));
 await settle();
 assert.match(nodes.savedMapBanner.textContent,/E-stop/);
 assert(nodes.savedMapRetry.disabled);
 nodes.savedMapRetry.onclick();assert.equal(posts.length,0);
});

test('scan failures explain the result without asking for a manual position',async()=>{
 for (const [reason,expected] of [
   ['360° scan inconclusive. Mark the position.', '360° scan complete · No reliable map match'],
   ['Incomplete 360° view. Mark the position.', 'Incomplete 360° view'],
   ['Several map positions fit the scan; mark the robot and heading','Position unverified'],
   ['360° scan complete · Live scan does not fit enough saved walls','360° scan complete · Live scan does not fit enough saved walls'],
   ['Scan paused. LiDAR detected less than 10 cm of turning clearance.','Scan paused. LiDAR detected less than 10 cm of turning clearance.']
 ]) {
   const {nodes,posts}=await selectHere(setup({operation:{state:'needs_seed',autoLocate:true,id:'c',scanReason:reason,message:reason},navigationBlocked:true}));
   await settle();
   assert.equal(nodes.savedMapBanner.textContent,expected);
   assert.equal(posts.length,0);
 }
});

const ready = {
  selectedId:'c', navigationBlocked:true, online:true, armed:false, level:0, rpm:[0,0],
  operation:{state:'needs_seed',action:'load',autoLocate:true,id:'c',searchReady:true}
};
test('Search is only available for the selected unresolved map and a parked drive',async()=>{
 for (const change of [
   {selectedId:'a'}, {navigationBlocked:false}, {operation:{...ready.operation,searchReady:false}},
   {operation:{...ready.operation,state:'done'}}, {selectedId:'b',operation:{...ready.operation,id:'b'}},
   {online:false}, {armed:true}, {estop:true}, {fault:1}, {rpm:[2,-2]}, {driver:'web:other'}
 ]) {
   const {nodes,posts}=await selectHere(setup({...ready,...change}));
   assert(nodes.savedMapSearch.disabled);
   nodes.savedMapSearch.onclick();
   assert.equal(posts.length,0);
 }
});
test('Retry keeps the original 360° operation even when search is available',async()=>{
 const {nodes,posts}=await selectHere(setup(ready));
 nodes.savedMapRetry.onclick();await settle();
 assert.equal(posts.length,1);
 assert.deepEqual(Object.keys(posts[0][1]).sort(),['id','scanKey']);
});
test('Search sends one explicit request and keeps Stop and heartbeat until cancelled or hidden',async()=>{
 for(const event of ['stop','visibilitychange','pagehide']) {
   const {nodes,handlers,posts,document}=await selectHere(setup(ready,(state,body)=>{
     if(body.search) state.operation={state:'working',search:true,message:'Turning back…'};
   }));
   await settle();
   assert(!nodes.savedMapSearch.hidden && !nodes.savedMapSearch.disabled && !nodes.searchNote.hidden);
   assert.match(html,/Turns up to 90° and back/);
   handlers['demobot-route']({detail:{running:true}});
   nodes.savedMapSearch.onclick();
   handlers['demobot-route']({detail:{running:false}});
   document.hidden=true;nodes.savedMapSearch.onclick();document.hidden=false;
   assert.equal(posts.length,0);
   nodes.savedMapSearch.onclick();nodes.savedMapSearch.onclick();await settle();
   assert.equal(nodes.savedMapStop.hidden,false);
   assert.equal(nodes.savedMapStop.textContent,'Stop search');
   assert.equal(nodes.savedMapBanner.textContent,'Turning back…');
   const {scanKey}=posts[0][1];
   assert.match(scanKey,/^[0-9a-f]{32}$/);
   assert.deepEqual(posts,[['/api/maps/load',{id:'c',scanKey,search:true}]]);
   await handlers.heartbeat();
   assert.deepEqual(posts[1],['/api/maps/heartbeat',{scanKey}]);
   if(event==='stop') nodes.savedMapStop.onclick();
   else {document.hidden=true;handlers[event]();}
   assert.equal(nodes.savedMapStop.hidden,true);
   assert.equal(handlers.heartbeat,undefined);
   assert.deepEqual(posts[2],['/api/maps/cancel',{scanKey}]);
 }
});
