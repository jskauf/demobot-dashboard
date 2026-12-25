const {test}=require('node:test');
const assert=require('node:assert/strict');
const {trackingRange,createRangeSmoother}=require('./web/uwb.js');
const {createPersonFollower,tagPersonPoint,createWaypointPlanner}=require('./web/map.js');
const geometry=require('./geometry.json');
function radio(){
 const rows=[],filter=createRangeSmoother();
 return (n,left,right,link=1,age=20)=>{
  const now=n*200+age;
  if(left!==null)rows.push([n*200,1,n,left]);
  if(right!==null)rows.push([n*200,2,n,right]);
  const r=trackingRange(rows,{now,online:right===null?[1]:[1,2],link_generation:link,epoch:'tag'},now,now,13,80);
  const out=filter(r,now);
  if(r) for(const k of Object.keys(r))assert.equal(out[k],r[k]);
  return out;
 };
}
test('recorded UWB jump softens acceleration, keeps every reading and recovery is gradual',()=>{
 const round=radio();
 for (let n=1;n<=6;n++) assert.equal(round(n,280,285).approachScale,1);
 const jump=round(7,845,366);
 assert.ok(jump.approachScale<.4 && jump.jumpM>2);
 assert.ok(jump.slant>3);
 let scale=round(8,290,298).approachScale;
 for(let i=9;i<=25;i++){
  const next=round(i,290,298);
  assert.ok(next.approachScale>=scale && next.approachScale<=1);
  scale=next.approachScale;
 }
 assert.equal(scale,1);
});
test('closer readings remain immediate, one receiver and a new session do not inherit a jump',()=>{
 const round=radio();
 round(1,278,276);round(2,278,280);
 assert.ok(round(3,1268,693).approachScale<1);
 assert.ok(round(4,104,279).near<.95);
 assert.ok(round(5,268,null,2).near<.95);
 const single=round(6,270,null,2);
 assert.equal(single.source,1);assert.ok(single.near>.95 && single.approachScale>0);
 assert.equal(round(7,null,null,2,900),null);
});
test('UWB noise can only soften forward acceleration, never delay a proximity brake',()=>{
 function simulate(scale){
  let t=3000, range;
  const planner=createWaypointPlanner();
  planner.prepare({id:1,width:200,height:200,step:.02,origin:[-2,-2,0],free:new Uint8Array(40000).fill(1)},true);
  const f=createPersonFollower({now:()=>t,wallClock:()=>t,readRange:()=>range,requestPlan:q=>
     f.acceptPlan({...planner.plan(q),generation:q.generation,mapId:q.mapId})});
  const outputs=[];
  for(let i=0;i<9;i++){
   t+=50;
   range={approachScale:scale,epoch:'tag',at:t-10,age:10,meters:3,near:i===8?.8:3,latest:3,spacing:13,height:80};
   const d={clock_ms:t,drive:{armed:true,online:true,level:1,rpm:[0,0],rpm_stamp_ms:t-30},ros:{online:true},
     mapping:{id:1,pose:[0,0,0],pose_stamp_ms:t-40,pose_received_ms:t-35,wheels_online:true,reset:{ticket:4}},
     lidar:{id:t,stamp:(t-50)/1000,points:Array.from({length:48},(_,j)=>[j-24,4])}};
   if(!i)f.start(d,geometry,1);else f.update(d,geometry,1);
   const p=tagPersonPoint([[.4,0,.6,1,.95]],d.mapping.pose,range);
   f.observe([p],t-32,t-99,[p],1);outputs.push(f.command());
  }
  return outputs;
 }
 const clear=simulate(1),smooth=simulate(.2);
 assert.ok(smooth[6][0]>0 && smooth[6][0]<clear[6][0]);
 for(let i=0;i<smooth.length;i++)assert.ok(smooth[i][0]<=clear[i][0]);
 assert.deepEqual(smooth.at(-1),[0,0]);
});
