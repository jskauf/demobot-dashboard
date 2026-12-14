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
  vm.runInNewContext(code,{
    document:{getElementById:element,addEventListener(){}},window:win,Event,AbortSignal,crypto:require('node:crypto').webcrypto,Uint8Array,clearInterval(){},setInterval(){},
    Option:class {constructor(text,value){this.text=text;this.value=value}},
    clearTimeout(){},setTimeout(){},fetch:async(path,options)=>{
      if(options.body) {
        posts.push([path,JSON.parse(options.body)]);
        if (saved) saved(state, JSON.parse(options.body));
      }
      return {ok:true,json:async()=>options.body?{state:'working'}:state};
    }
  });
  return {nodes,handlers,posts,state,win};
}
test('Only named maps appear, newest first. Selection loads once and the same map can be retried.', async()=>{
 const {nodes,posts,state,win}=setup(); await settle();
 assert(!html.includes('<dialog'));
 const choice=nodes.savedMapChoice;
 assert.deepEqual(choice.options.map(o=>o.text),['Saved maps','Home','Office']);
 assert.equal(posts.length,0);
 state.operation={state:'needs_seed',id:'c',action:'load'}; state.navigationBlocked=true;
 choice.value='c';choice.onchange();
 assert.equal(choice.disabled,true);assert.equal(win.savedMaps.navigationBlocked,true);
 await settle();
 assert.equal(choice.value,'');assert.equal(nodes.savedMapPickPose.hidden,true);assert(!nodes.savedMapSeed.hidden);
 assert.equal(nodes.savedMapMode.textContent,'Home · Preview');
 nodes.savedMapSeedCancel.onclick();
 assert(nodes.savedMapSeed.hidden);assert.equal(nodes.savedMapPickPose.hidden,false);
 assert.equal(nodes.savedMapPickPose.textContent,'Locate on Home');
 assert.equal(posts.length,1);assert.equal(posts[0][0],'/api/maps/load');assert.equal(posts[0][1].id,'c');assert.match(posts[0][1].scanKey,/^[a-f0-9]{32}$/);
 state.navigationBlocked=false;state.activeId='c';state.operation={state:'done',action:'load',id:'c'};
 choice.value='c';choice.onchange(); await settle();
 assert.equal(posts.length,2);assert.equal(nodes.savedMapPickPose.hidden,true);assert.match(nodes.savedMapBanner.textContent,/Home.*verified/);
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
