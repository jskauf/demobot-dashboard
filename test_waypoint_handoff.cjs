'use strict';
const {test} = require('node:test');
const assert = require('node:assert/strict');
const {createRouteController} = require('./web/map.js');
const geometry = require('./geometry.json');

function approach({level=0,first=[.45,.04],entry=1,priorHits=[]}={}) {
  let t=10000,scan=0,rev=1,request;
  const c=createRouteController({now:()=>t,wallClock:()=>t,requestPlan:q=>{request=q;}});
  const goal=[2,1];
  function observe({ms=25,x=0,y=0,h=0,dy=0,rpm=[10,11],age=10,hit,stop='',timed=true,
                    wheelAge=20,estop=false,ticket=1,id=rev}={}) {
    t+=ms;
    const pose=[x,y+dy,h], odom=[x,y,h];
    const points=Array.from({length:61},(_,i)=>[(330+i)%360,4,46]);
    if(hit) points.push(hit);
    c.update({clock_ms:t,ros:{online:true},ultrasonic_stop:stop,
      drive:{armed:true,level,online:true,rpm,rpm_stamp_ms:t-age,estop},
      mapping:{pose,id,odom_pose:odom,reset:{ticket},wheels_online:true,
        pose_stamp_ms:t-20,pose_received_ms:t-10,odom_stamp_ms:t-20,wheel_stamp_ms:t-wheelAge},
      lidar:{id:++scan,stamp:(t-40)/1000,timed,period:.1,scan_odom:odom,scan_ticket:ticket,points}},geometry);
  }
  function grid(block,opts={}) {
    const width=240, step=.025, origin=[-3,-3,0], free=new Uint8Array(width*width).fill(1);
    if(block) free[Math.floor((block[1]+3)/step)*width+Math.floor((block[0]+3)/step)]=0;
    return {free,step,origin,width,height:width,...opts};
  }
  function answer(r=request,extra={}) {
    c.acceptPlan({generation:r.generation,mapId:r.mapId,legs:[[first,[1.5,.4],goal]],
      straight:[false],pivotOrigin:r.pose.slice(0,2),passageEntry:entry,...extra});
  }
  observe();
  c.start({goals:[goal],level,priorHits});
  c.setGridId(1,grid());
  answer();
  return {c,answer,get request(){return request;},
    step(opts){observe(opts);return c.command();},
    change(block=[1.7,.6],opts={},extra={}) {
      rev++;
      observe(opts);
      c.setGridId(rev,grid(block,extra));
      return c.command();
    }};
}

test('Slow keeps a rolling approach during one remote revision, then follows only the new reply',()=>{
  const a=approach(), before=a.request;
  const v=a.c.command();
  assert.ok(v[0]>0 && v[1]<0);
  assert.deepEqual(a.change(),v);
  a.answer(before,{legs:[],error:'obsolete'});
  for(let n=1;n<=4;n++) {
    const u=a.step({x:n*.002});
    assert.ok(u[0]>0 && u[0]<=v[0] && Math.abs(u[1])<=Math.abs(v[1]));
  }
  a.answer(a.request,{legs:[],error:'No clear route'});
  assert.deepEqual(a.step(),[0,0]);
});

test('new blocked or unknown cells, a changed frame and nearby returns still brake',()=>{
  for(const block of [[.25,0],[-.26,.25],[.53,.05]]) {
    const a=approach();
    assert.ok(a.c.command()[0]>0);
    assert.deepEqual(a.change(block),[0,0]);
  }
  const shifted=approach();
  shifted.c.command();
  assert.deepEqual(shifted.change(undefined,{}, {origin:[-3.02,-3,0]}),[0,0]);
  const remembered=approach({priorHits:[[-.27,.22]]});
  remembered.c.command();
  assert.deepEqual(remembered.change(),[0,0]);
  for(const opts of [{hit:[0,.28,45]},{stop:'front'},{x:.023},{dy:.015},{age:250},
    {timed:false},{rpm:[0,0]},{rpm:[-2,1]},{wheelAge:900},{id:3},{h:.09},{ms:160}]) {
    const a=approach();
    a.c.command();
    assert.ok(a.change()[0]>0);
    assert.deepEqual(a.step(opts),[0,0],JSON.stringify(opts));
    assert.deepEqual(a.step(),[0,0],'cannot restart without fresh plan');
  }
});
test('a hold cannot be extended into a start, pivot, new corner, or second revision',()=>{
  assert.deepEqual(approach().change(),[0,0]);
  for (const cfg of [{level:1},{first:[.09,0]},{first:[0,.5]}]) {
    const a=approach(cfg);
    a.c.command();
    assert.deepEqual(a.change(),[0,0]);
  }
  const a=approach();
  a.c.command();
  assert.ok(a.change()[0]>0);
  assert.deepEqual(a.change(),[0,0]);
  const b=approach();
  b.c.command();
  assert.ok(b.change()[0]>0);
  assert.equal(b.step({estop:true}),null);
  const timed=approach();
  timed.c.command();
  timed.change();
  for (let n=2;n<=6;n++) assert.ok(timed.step()[0]>0);
  assert.deepEqual(timed.step(),[0,0]);
});
