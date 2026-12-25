const {test}=require('node:test');
const assert=require('node:assert/strict');
const {trackingRange,midpoint,series}=require('./web/uwb.js');
const {tagPersonPoint,getPeopleMap,personProjection}=require('./web/map.js');
const packet={now:9700,epoch:'live1',online:[1,2]};
const rows=Array.from({length:9},(_,i)=>[[8000+200*i,1,i,200,null],[8001+200*i,2,i,200,null]]).flat();
const estimate=(input,now=1040,options={})=>trackingRange(input,{...packet,...options},1000,now,13,80);
test('simple rolling mean first, then height correction',()=>{
  const r=estimate(rows);
  assert.ok(Math.abs(r.meters-Math.sqrt(4-.8**2))<1e-9);
  assert.equal(r.at,901);
  assert.equal(r.age,139);
  assert.equal(midpoint(8,6,10),5);
  assert.equal(midpoint(4,3,13),null);
  const changing=rows.map(([t,id,b])=>[t,id,b,150+b*10]);
  const expected=[4,5,6,7,8].reduce((n,b)=>n+150+b*10,0)/500;
  assert.ok(Math.abs(estimate(changing).slant-expected)<1e-8);
  assert.ok(Math.abs(series(changing,8000,1000,null,true)[2].at(-1).avg-expected*100)<1e-8);
});
test('one valid reading suffices and disagreements do not blank the estimate',()=>{
  assert.equal(estimate(rows.slice(-1)).slant,2);
  assert.equal(estimate(rows,1050,{online:[2]}).slant,2);
  assert.equal(estimate(rows.filter(r=>r[1]===1)).slant,2);
  const wide=rows.map(r=>[...r.slice(0,3),r[1]===2?350:220]);
  assert.equal(estimate(wide).slant,2.85);
  wide.at(-1)[3]=null;
  assert.equal(estimate(wide).slant,(5*220+4*350)/900);
  assert.equal(series(wide,8000,1000,null,true)[2].at(-1).avg,(5*220+4*350)/9);
  const spike=rows.map(r=>r.slice()); spike.at(-1)[3]=400;
  assert.equal(estimate(spike).slant,2.2);
  assert.ok(Math.abs(estimate(spike).near-Math.sqrt(4-.8**2))<1e-9);
  assert.equal(estimate(rows.map(r=>[...r.slice(0,3),50])).meters,0);
  assert.equal(estimate(rows,1282).age,381);
});
test('stale or absent data expires and a new tag session starts a new average',()=>{
  assert.equal(estimate(rows,1800),null);
  assert.equal(estimate(rows,1050,{online:[]}),null);
  assert.equal(estimate(rows.map(r=>[...r.slice(0,3),null])),null);
  assert.equal(estimate([...rows,[9660,1,0,320]]).slant,3.2);
});
test('same angle independent of box height or cropped ankles, proper yaw and world position',()=>{
 const tag=estimate(rows), robot=[2.5,-3,.74];
 for (let a of [-.5,-.1,0,.6]) {
   const x=tag.meters*Math.cos(a), y=tag.meters*Math.sin(a);
   const c=personProjection(x,y).u/1280;
   const p=tagPersonPoint([[c-.04,.01,c+.04,1,.93]],robot,tag);
   assert.ok(Math.abs(p.x-(robot[0]+tag.meters*Math.cos(.74+a)))<1e-5);
   assert.ok(Math.abs(p.y-(robot[1]+tag.meters*Math.sin(.74+a)))<1e-5);
   assert.deepEqual(p,tagPersonPoint([[c-.04,.2,c+.04,.61,.93]],robot,tag));
 }
 assert.equal(tagPersonPoint([],robot,tag),null);
 assert.equal(tagPersonPoint([[.1,0,.2,1,.8],[.6,0,.9,1,.95]],robot,tag),null);
 assert.equal(tagPersonPoint([[.2,0,.6,1,.32]],robot,tag),null);
});
test('real map pipeline uses only the camera box center, matched pose and radio with no depth hints',async()=>{
 let t=11000, r=estimate(rows);
 global.routePacketAge=s=>t-s;
 global.window={savedMaps:{navigationBlocked:false},botboxUwb:{read:()=>r}};
 const feed={history:[],lastFrame:null};
 async function frame(n,people){
  t+=150;
  people.poseMs=t-60;
  feed.camera={frame:n,boxes:people};
  feed.history=[{drive:{level:1,rpm:[0,0]},mapping:{reset:{ticket:1},id:4,pose:[0,0,0],pose_stamp_ms:t-90,wheels_online:true}}];
  return getPeopleMap({aborted:false},feed,{},true);
 }
 const box=[.38,.2,.62,1,.91];
 assert.equal((await frame(1,[box])).state,'uncertain');
 const data=await frame(2,[box]);
 assert.equal(data.state,'ok');assert.equal(data.points.length,1);
 assert.ok(Math.abs(Math.hypot(data.points[0].x,data.points[0].y)-r.meters)<1e-6);
 assert.equal((await frame(3,[box,box])).state,'ambiguous');
 r=null; assert.equal((await frame(4,[box])).state,'uwb');
 global.window.savedMaps.navigationBlocked=true;
 assert.equal((await frame(5,[box])).state,'unlocalized');
 r=estimate(rows);
 assert.equal((await frame(6,[box])).state,'unlocalized');
 await getPeopleMap({aborted:false},feed,{},true,true);
 await frame(7,[box]);
 const preview=await getPeopleMap({aborted:false},feed,{},true,true);
 assert.equal(preview.state,'ok');
 assert.ok(preview.points[0].uwb);
 assert.equal((await frame(8,[box])).state,'unlocalized');
});
test('medium follow keeps the dot during its own fastest allowed turn and rejects excessive yaw',async()=>{
 let t=12000;
 global.routePacketAge=s=>t-s;
 global.window={savedMaps:{navigationBlocked:false},personFollow:{active:()=>true},botboxUwb:{read:()=>estimate(rows)}};
 const feed={history:[],lastFrame:null};
 async function at(n,rpm) {
   t+=100;
   const boxes=[[.25,.1,.42,.85,.92]];
   boxes.poseMs=t-60;
   feed.camera={frame:n,boxes};
   feed.history=[{drive:{level:1,rpm},mapping:{reset:{ticket:1},id:4,pose:[0,0,0],pose_stamp_ms:t-90,wheels_online:true}}];
   return getPeopleMap({aborted:false},feed,{},true);
 }
 await at(1,[-12,12]);
 assert.equal((await at(2,[-12,12])).state,'ok');
 assert.equal((await at(3,[-14,14])).state,'uncertain');
 global.window.personFollow.fastTurn=()=>true;
 await at(4,[-15,15]);
 assert.equal((await at(5,[-15,15])).state,'ok');
 assert.equal((await at(6,[-17,17])).state,'uncertain');
 global.window.personFollow.active=()=>false;
 assert.equal((await at(7,[-12,12])).state,'uncertain');
});
test('replayed foreground remains the only mapped tag with distant boxes, competing people still pause',async()=>{
 let t=60000, range=estimate(rows);
 global.routePacketAge=s=>t-s;
 global.window={savedMaps:{navigationBlocked:false},personFollow:{active:()=>true},botboxUwb:{read:()=>range}};
 const feed={history:[],lastFrame:null};
 async function frame(boxes) {
  t+=120;
  boxes.poseMs=t-55;
  feed.camera={frame:t,boxes};
  feed.history=[{drive:{level:1,rpm:[0,0]},mapping:{reset:{ticket:7},id:1,pose:[0,0,0],pose_stamp_ms:t-83,wheels_online:true}}];
  return getPeopleMap({aborted:false},feed,{},true);
 }
 const main=[.337,.001,.468,.654,.85], back=[.733,.397,.767,.572,.78], minor=[.133,.270,.159,.370,.56];
 await frame([back,main]);
 const tracked=await frame([minor,main,back]);
 assert.equal(tracked.state,'ok');assert.equal(tracked.boxCount,1);
 assert.equal(tracked.points[0].imageX,(main[0]+main[2])/2);
 range={...range,meters:5.6};
 assert.equal((await frame([back,main])).state,'ok');
 assert.equal((await frame([main,[.73,.02,.9,.64,.70]])).state,'ambiguous');
 assert.equal((await frame([main,[.36,.002,.52,.649,.78]])).state,'ambiguous');
 assert.equal((await frame([main,[.36,.35,.40,.55,.73]])).state,'ambiguous');
});
