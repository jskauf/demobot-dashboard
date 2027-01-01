'use strict';
const test=require('node:test'),assert=require('node:assert/strict');
const {createMotionTracker}=require('./motion_tracker.js');
const {projectScan,createRouteController,createMapDisplay}=require('./web/map.js');
const {makeFloor}=require('./floor_worker.js');
const layout=require('./geometry.json');
const zero=[0,0,0];
const blob=(x,y)=>[-.024,-.012,0,.012,.024].map(d=>[x+d,y]);
function fixture(){
  const tracker=createMotionTracker();
  let i=0;
  const update=(points=[],opts={})=>tracker.update({id:++i,stamp:10+i/10,ticket:4,pose:zero,points,...opts});
  for(let i=0;i<13;i++) update();
  return update;
}
test('velocity uses actual sweep timestamps and only a short gap is predicted',()=>{
  const update=fixture();
  let last;
  for(const dt of [0,.09,.21,.32,.42,.54]){
    const frame=update(blob(1,-.8+dt),{stamp:11.4+dt});
    if(dt<.3)assert.equal(frame.tracks.length,0);
    else {
      const t=frame.tracks[0];
      assert.ok(t&&!t.predicted);assert.equal(t.vy,1);assert.equal(t.vx,0);
      if(last)assert.equal(t.id,last.id);
      last=t;
    }
  }
  assert.equal(update([],{stamp:12.04}).tracks[0].predicted,true);
  assert.equal(update([],{stamp:12.14}).tracks[0].id,last.id);
  assert.deepEqual(update([],{stamp:12.24}).tracks,[]);
});
test('two crossing objects give distinct tracks and stops drop the moving label',()=>{
  const update=fixture();
  let tracks=[];
  for(let i=0;i<7;i++){
    ({tracks}=update([...blob(.75,-.8+.1*i),...blob(1.5,.8-.1*i)]));
  }
  assert.equal(tracks.length,2);assert.notEqual(tracks[0].id,tracks[1].id);
  assert.deepEqual(tracks.map(t=>t.vy).sort(),[-1,1]);
  for(let i=0;i<4;i++)({tracks}=update(blob(.75,-.2)));
  assert.deepEqual(tracks,[]);
});
test('static leg stays stationary through translation and rotation',()=>{
  const update=fixture();
  for(let i=0;i<35;i++){
    const x=.02*i,h=.07*i;
    const points=blob(1,.3).map(([a,b])=>[(a-x)*Math.cos(h)+b*Math.sin(h),b*Math.cos(h)-(a-x)*Math.sin(h)]);
    assert.deepEqual(update(points,{pose:[x,0,h]}).tracks,[]);
  }
});
test('repeated scans, ticket change, pose jump and invalid data cannot seed motion',()=>{
  for(const opts of [{id:19},{stamp:11.75},{ticket:5},{pose:[.5,0,0]},{pose:[0,0,1.5]},{stamp:14},{pose:[NaN,0,0]}]){
    const update=fixture();let frame;
    for(let i=0;i<6;i++)frame=update(blob(.8,-1+i*.1));
    assert.ok(frame.tracks.length);
    assert.deepEqual(update(blob(.8,-.4),opts).tracks,[]);
  }
});
test('a singleton cannot bridge missed sweeps into a new track',()=>{
  const update=fixture();update(blob(.8,-.9));update();
  for(let i=0;i<3;i++)assert.deepEqual(update(blob(.8,-.7+i*.1)).tracks,[]);
  assert.equal(update(blob(.8,-.4)).tracks.length,1);
});
test('moving evidence delays live-cell confirmation and cannot erase a verified static hit',()=>{
  for(const preexisting of [true,false]){
    const v=createMapDisplay({trackCells:true,scanWorker:true});
    let marks;
    for(let i=1;i<=25;i++){
      const t=1000+i*100, d={clock_ms:t,lidar:{id:i,stamp:t/1000},
        mapping:{pose:zero,odom_pose:zero,reset:{ticket:1},wheels_online:true,pose_stamp_ms:t,odom_stamp_ms:t}};
      const motion=i>12 || !preexisting ? [{x:1,y:0,radius:.1,predicted:false}] : [];
      v.update(d,[[1,0]],layout.lidar,t,0,motion);
      marks=[];v.draw(t,()=>{},(x,y)=>marks.push([x,y]));
    }
    assert.equal(marks.length,+preexisting);
  }
});
test('real floor worker to real controller yields for crossing and preserves raw measurements',()=>{
  const observe=makeFloor(layout);
  let clock=0,req;
  const c=createRouteController({now:()=>clock,wallClock:()=>clock,requestPlan:q=>{req=q;}});
  const grid={width:250,height:250,origin:[-5,-5,0],step:.04,free:new Uint8Array(62500).fill(1)};
  let detected=false;
  for(let i=1;i<=22;i++){
    const ms=10000+i*100;clock=ms+60;
    const points=Array.from({length:90},(_,a)=>[(a-45+360)%360,4,47]);
    if(i>14)for(const [x,y] of blob(.70,-1.04+.08*(i-15))){
      const a=x-layout.lidar.x,b=y-layout.lidar.y;
      points.push([(360-Math.atan2(b,a)*180/Math.PI)%360,Math.hypot(a,b),47]);
    }
    const d={clock_ms:clock,ros:{online:true},drive:{armed:true,online:true,rpm:[0,0],level:0,rpm_stamp_ms:clock-10},
      lidar:{id:i,stamp:ms/1000,period:.1,timed:true,points,scan_ticket:1,scan_odom:zero},
      mapping:{id:1,pose:zero,odom_pose:zero,wheels_online:true,wheel_stamp_ms:ms,reset:{ticket:1},pose_stamp_ms:ms,odom_stamp_ms:ms,pose_received_ms:ms+15}};
    const raw=projectScan(d,layout,zero).obstacles;
    const f=d.mapping.floor=observe(d);
    assert.deepEqual(projectScan(d,layout,zero).obstacles.filter(p=>p[3]==='LiDAR'),raw);
    c.update(d,layout);
    if(i<13)continue;
    if(i===13){c.start({level:0,goals:[[3,0]]});c.setGridId(1,grid);}
    if(req){c.acceptPlan({...req,legs:[[[3,0]]],pivotOrigin:[0,0],straight:[true]});req=null;}
    const cmd=c.command();
    if(f.motion.tracks.length){
      assert.equal(c.status().yielding,true);
      assert.deepEqual(cmd,[0,0]);detected=true;
    }else if(i<=14)assert.ok(cmd[0]>0);
  }
  assert.equal(detected,true);
});
