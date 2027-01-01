'use strict';
const test=require('node:test'),assert=require('node:assert/strict');
const {createRouteController,createWaypointPlanner}=require('./web/map.js');
const layout=require('./geometry.json');
const degree=Math.PI/180;
function fixture({level=0,move=true,home=false,angle=287.6,range=.47,side=1}={}) {
  const grid={id:1,width:180,height:180,step:.05,origin:[-4.5,-4.5,0],free:new Uint8Array(180*180).fill(1)};
  for(let y=0;y<180;y++) grid.free[118+y*180]=0;
  const planner=createWaypointPlanner();planner.prepare(grid);
  let time=10000,id=0,request,initial=true,lastPlan;
  const controller=createRouteController({requestPlan:q=>{request=q},now:()=>time,wallClock:()=>time});
  function tick({yaw=0,odom=yaw,rpm=[0,0],hit=false,exposed=false,newHit=false,stop='',estop=false,gridId=1,late=0,age=0,translate=0,armed=true,untimed=false,wrongWay=false}={}){
    time+=100+late;
    const pose=[translate,0,yaw*degree],wheels=[translate,0,odom*degree];
    const points=Array.from({length:45},(_,i)=>[(338+i)%360,4,47]);
    if(exposed)for(let a=286+.15*(id%4);a<330;a+=.7)points.push([a,4,47]);
    if(hit) points.push([angle,range,47]);
    if(newHit) points.push([32,.32,47]);
    const d={clock_ms:time,ros:{online:true},ultrasonic_stop:stop,
      drive:{armed,online:true,estop,fault:0,level,rpm:wrongWay?[3,-3]:rpm,rpm_stamp_ms:time-10,rpm_sample_id:++id},
      lidar:{id,stamp:(time-50-age)/1000,scan_odom:wheels,timed:!untimed,period:.1,scan_ticket:1,points},
      mapping:{id:gridId,pose,odom_pose:wheels,reset:{ticket:1},wheels_online:true,
       wheel_sample_id:id,wheel_stamp_ms:time-10,pose_stamp_ms:time-25,odom_stamp_ms:time-25,pose_received_ms:time-10}};
    controller.update(d,layout);
    if(initial){
      initial=false;
      controller.start({level,goals:[[3,1.8*side]],first:home?1:0,loopToStart:home,startPose:[3,1.8*side,0]});
      controller.setGridId(1,grid);
    }
    if(request) {
      // Supply an earlier verified straight prefix. Afterward all replies use
      // the real planner, including the inaccessible segment beyond the wall.
      lastPlan=move&&id<=2?{straight:[true],legs:[[[.8,0]]],pivotOrigin:[0,0],adjusted:[]}:planner.plan(request);
      controller.acceptPlan({...lastPlan,mapId:request.mapId,generation:request.generation});
      request=null;
    }
    return controller.command();
  }
  if(move)assert.ok(tick()[0]>0);else tick({hit:true});
  tick({hit:true,rpm:move?[5,5]:[0,0]});
  function wait(config={},n=36) {
    for(let i=0;i<n;i++){
      const v=tick(config);
      if(!v||v.some(Boolean))return v;
    }
    return [0,0];
  }
  return {controller,tick,wait,grid,plan:()=>lastPlan};
}
test('stationary blocked waypoint can observe once toward a masked hit without advancing',()=>{
  const f=fixture();
  assert.deepEqual(f.wait(),[0,-.19],JSON.stringify(f.plan()));
  for(let i=1;i<=9;i++)assert.deepEqual(f.tick({yaw:i,rpm:[-2,2]}),[0,-.19],String(i));
  assert.deepEqual(f.tick({yaw:10,rpm:[-2,2]}),[0,0]);
  assert.deepEqual(f.wait({yaw:10},50),[0,0]);
  assert.equal(f.controller.status().nextGoal,0);
  assert.ok(f.controller.nearbyReturns().length);
});
test('live hit, wrong side, unmasked hit, no progress, Home and higher speed remain parked',()=>{
  for (const [options,inputs] of [[{},{hit:true}],[{side:-1},{}],[{angle:315},{}],[{move:false},{}],[{home:true},{}],[{level:1},{}],[{},{untimed:true}],[{},{stop:'proximity'}]]) {
    const f=fixture(options);assert.deepEqual(f.wait(inputs),[0,0],JSON.stringify({options,inputs}));
  }
});
test('stale or changed observations, translation and feedback faults brake without retry',()=>{
  for(const change of [{gridId:2},{newHit:true},{stop:'near'},{age:240},{late:160},{wrongWay:true},{translate:.016},{yaw:4,odom:0},{yaw:-1},{untimed:true},{estop:true},{armed:false}]){
    const f=fixture();
    assert.deepEqual(f.wait(),[0,-.19]);
    const stop=f.tick(change);
    assert.ok(!stop||!stop.some(Boolean),JSON.stringify(change));
    const after=f.wait();
    assert.ok(!after||!after.some(Boolean),JSON.stringify(change));
  }
});
test('observation sweep checks the rear overhang, unknown grid, memory and turn cap',()=>{
  const grid={width:180,height:180,step:.02,origin:[-1.8,-1.8,0],free:new Uint8Array(180*180).fill(1)};
  const p=createWaypointPlanner();p.prepare(grid,true);
  const q={pose:[0,0,0],footprint:layout.footprint,remembered:[],obstacles:[]};
  assert.equal(p.checkViewSweep(q,11*degree),true);
  assert.equal(p.checkViewSweep(q,12.1*degree),false);
  assert.equal(p.checkViewSweep(q,NaN),false);
  // A point beside the rear corner is outside the stationary shape.
  for(const field of ['remembered','obstacles'])
    assert.equal(p.checkViewSweep({...q,[field]:[[-.33,-.28,0]]},11*degree),false);
  grid.free[76*grid.width+73]=0;
  assert.equal(p.checkViewSweep(q,11*degree),false);
});
test('loss of feedback progress and duplicate commands cannot renew the turn',()=>{
  const f=fixture();
  assert.deepEqual(f.wait(),[0,-.19]);
  assert.deepEqual(f.controller.command(),[0,0]);
  assert.deepEqual(f.wait(),[0,0]);
  const g=fixture();
  assert.deepEqual(g.wait(),[0,-.19]);
  let stop;
  for(let i=0;i<35;i++){stop=g.tick();if(!stop||!stop.some(Boolean))break;}
  assert.ok(!stop||!stop.some(Boolean));
});
test('after a verified stop and fresh exposure, empty memory does not deadlock the normal replanner',()=>{
  const f=fixture();
  assert.deepEqual(f.wait(),[0,-.19]);
  for(let i=1;i<=9;i++)f.tick({yaw:i,rpm:[-2,2]});
  assert.deepEqual(f.tick({yaw:10,rpm:[-2,2]}),[0,0]);
  for(let i=0;i<4;i++)assert.deepEqual(f.tick({yaw:10,exposed:true}),[0,0]);
  const next=f.wait({yaw:10,exposed:true},52);
  assert.equal(f.controller.nearbyReturns().length,0);
  assert.ok(next.some(Boolean),JSON.stringify(f.controller.status()));
  assert.notEqual(f.controller.status().check,'verified observation sweep');
  assert.ok(f.plan().legs.length);
});
