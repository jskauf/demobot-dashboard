'use strict';
const {test}=require('node:test');
const assert=require('node:assert/strict');
const {createWaypointPlanner,createRouteController}=require('./web/map.js');
const layout=require('./geometry.json'), footprint=layout.footprint;
const radius=Math.max(...footprint.map(p=>Math.hypot(...p)))+.055;

function sideLane(side=-1){
  const width=200,step=.04,grid={width,height:width,step,id:1,origin:[-4,-4,0],
    free:new Uint8Array(width*width).fill(1),unknown:new Uint8Array(width*width)};
  function mark(x,y,unknown=false){
    const i=Math.floor((y+4)/step)*width+Math.floor((x+4)/step);
    grid.free[i]=0;
    grid.unknown[i]=Number(unknown);
  }
  for(let k=0;k<15;k++)mark(.02+k*step,side*.38);
  const p=createWaypointPlanner();p.prepare(grid);
  const q={pose:[0,0,0],goals:[[2.6,side*2.2]],first:0,returnIndex:-1,allowPartial:true,
    footprint,radius,obstacles:[],remembered:[]};
  return {grid,mark,p,q};
}
test('an off-axis waypoint can leave a side wall on a straight command only',()=>{
  for(const side of [-1,1]){
    const {q,p}=sideLane(side),original=structuredClone(q.goals);
    const r=p.plan(q);
    assert.ok(r.exitOnly && !r.pivotOrigin && r.straight[0],JSON.stringify(r));
    assert.equal(r.legs[0].length,1);
    assert.equal(r.exitAxis,0);
    const [x,y]=r.legs[0][0];
    assert.ok(x>.6 && x<1.2 && y===0);
    assert.equal(p.checkPivot(q),false);
    assert.ok(p.checkExit({...q,goals:[[x,y]]}));
    for(const d of [x,x-.065])assert.ok(p.checkPivot({...q,pose:[d,0,0]}));
    assert.ok(p.plan({...q,pose:[.16,0,0],exitRequired:true,exitAxis:0}).exitOnly);
    assert.ok(p.plan({...q,pose:[.16,0,-.20],exitRequired:true,exitAxis:0}).error);
    assert.deepEqual(q.goals,original);
    const clear=p.plan({...q,pose:[x,0,0]});
    assert.ok(clear.pivotOrigin);
    assert.deepEqual(clear.legs[0].at(-1),original[0]);
  }
});
test('the oblique exit requires straight sweep, fresh clearance and positive progress',()=>{
  for (const type of ['wall','unknown','obstacles','remembered']){
    const {q,p,grid,mark}=sideLane(),end=p.plan(q).legs[0][0];
    if(type==='wall'||type==='unknown'){mark(.58,.10,type==='unknown');p.prepare(grid);}
    else q[type]=[[.58,.10]];
    assert.equal(p.checkExit({...q,goals:[end]}),false);
    assert.ok(p.plan(q).error);
  }
  const {p,q}=sideLane();
  for (const goals of [[[-1,2]],[[.2,2]],[[0,2]]])assert.ok(!p.plan({...q,goals}).exitOnly);
  assert.ok(!p.plan({...q,allowPartial:false}).exitOnly);
  assert.ok(!p.plan({...q,directOnly:true}).exitOnly);
  assert.ok(!p.plan({...q,obstacles:[[.18,-.39]]}).exitOnly);
});
test('the off-axis controller cannot steer, consume the goal, or continue through a crossing',()=>{
  const {p,q,grid}=sideLane();
  let t=10000,id=0,req;
  const c=createRouteController({now:()=>t,wallClock:()=>t,requestPlan:r=>{req=r;}});
  function update(x,hit=false){
    const pose=[x,0,0],points=Array.from({length:50},(_,i)=>[(335+i)%360,4,47]);
    if(hit)points.push([0,.26,47]);
    c.update({clock_ms:t,ros:{online:true},drive:{online:true,armed:true,level:0,rpm:[0,0],rpm_stamp_ms:t-10},
      mapping:{id:1,wheels_online:true,pose,pose_stamp_ms:t-10,pose_received_ms:t-10,
        odom_pose:pose,odom_stamp_ms:t-15,wheel_sample_id:++id},
      lidar:{id,points,stamp:(t-45)/1000}},layout);
  }
  update(0);c.start({level:0,first:0,goals:q.goals});c.setGridId(1,grid);
  for(const x of [0,.08]){
    if(x){t+=215;update(x);assert.equal(req.exitAxis,0);assert.equal(req.exitRequired,true);}
    const o=p.plan(req);assert.ok(o.exitOnly);
    c.acceptPlan({...o,mapId:1,generation:req.generation});
    const [v,w]=c.command();assert.ok(v>0 && w===0);assert.equal(c.status().nextGoal,0);
  }
  t+=25;update(.09,true);assert.deepEqual(c.command(),[0,0]);assert.equal(c.status().nextGoal,0);
});
test('a long wraparound through the only door is distinct from a partial approach',()=>{
  const width=180,height=450,step=.05;
  const g={width,height,step,id:1,origin:[-4.5,-2,0],free:new Uint8Array(width*height).fill(1),edges:new Uint16Array(width*height)};
  const p=createWaypointPlanner(),q={pose:[-2,17,0],goals:[[2,17]],footprint,radius,first:0,returnIndex:-1,
    allowPartial:true,obstacles:[],remembered:[]};
  for(const gap of [8,0,8]){
    for(let y=0;y<height;y++)g.free[y*width+width/2]=Number(Math.abs(y-39.5)<=gap);
    p.prepare(g);
    const r=p.plan(q),leg=r.legs[0];
    if(gap){
      assert.ok(!r.partial && r.passageEntry>0);
      assert.deepEqual(leg.at(-1),q.goals[0]);
      const a=leg[r.passageEntry-1],b=leg[r.passageEntry];
      assert.ok(a[0]<0 && b[0]>0 && Math.abs(a[1])<.4 && Math.abs(b[1])<.4);
      const pose=[...a,Math.atan2(b[1]-a[1],b[0]-a[0])];
      assert.ok(p.checkPassage({...q,pose,goals:[b]}));
      assert.ok(!p.checkPassage({...q,pose,goals:[b],obstacles:[[0,0]]}));
    }else{
      assert.ok(r.partial && leg.every(a=>a[0]<0));
      assert.match(r.adjusted[0],/Partial path/);
    }
  }
});
