const test=require('node:test'),assert=require('node:assert/strict');
const {createRouteController}=require('./web/map.js');
const layout=require('./geometry.json');
for(const sign of [-1,1])for(const feet of [1,2,10])test('side '+sign+' '+feet+' feet',()=>{
  let t=10000,x=0,y=0,h=0,rpm=[0,0];
  const ctrl=createRouteController({now:()=>t,wallClock:()=>t,requestPlan:()=>assert.fail('detour')});
  const grid={width:200,height:200,step:.05,origin:[-5,-5,0],free:new Uint8Array(40000).fill(1)};
  function update(){
    const points=Array.from({length:60},(_,i)=>[i-30,4]);
    ctrl.update({clock_ms:t,drive:{armed:true,online:true,level:0,rpm,rpm_stamp_ms:t},ros:{online:true},
      mapping:{id:1,pose:[x,y,h],odom_pose:[x,y,h],odom_stamp_ms:t,wheels_online:true,pose_stamp_ms:t,pose_received_ms:t,reset:{ticket:1}},
      lidar:{id:t,stamp:t/1000,points}},layout);
  }
  update();ctrl.setGridId(1,grid);
  ctrl.start({level:0,voiceMove:true,goals:[[0,sign*feet*.3048]],startPose:[0,0,0]});
  const phases=[];
  for(let i=0;i<1100;i++){
    t+=50;update();const cmd=ctrl.command();if(!cmd)break;
    const [v,w]=cmd;assert.ok(!v||!w);
    const phase=v?'drive':w?Math.sign(w):null;
    if(phase && phase!==phases.at(-1))phases.push(phase);
    h-=w*.57*.05;x+=Math.cos(h)*v*.178*.05;y+=Math.sin(h)*v*.178*.05;
    rpm=[Math.round(20*(v+.6*w)),Math.round(20*(v-.6*w))];
  }
  assert.match(ctrl.status().reason,/Arrived/);
  assert.deepEqual(phases,[-sign,'drive',sign]);assert.ok(Math.abs(h)<.03);
  assert.ok(Math.abs(y-sign*feet*.3048)<.04);
});
