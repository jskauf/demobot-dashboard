'use strict';
const {test}=require('node:test');
const assert=require('node:assert/strict');
const {locatePeople, smoothPeople, getPeopleMap}=require('./web/map.js');
const foot=[.456,.565,.9], knee=[.453,.38,.86], unknown=[0,0,0];
const box=[.33,0,.59,.62,.88];
const joints=[unknown,unknown,knee,unknown,foot,unknown];
const leg=(x,y)=>[-.045,-.02,0,.02,.045].map(d=>[x,y+d]);
const scan=leg(2,.07).concat(leg(2,-.14));
test('one visible planted ankle matches a leg rather than the box centre, with map rotation',()=>{
  const [p]=locatePeople([box],[joints],scan,[1,2,Math.PI/2]);
  assert.ok(Math.abs(p.x-.93)<.001 && Math.abs(p.y-4)<.001);
  const both=joints.slice(); both[3]=[.51,.35,.9]; both[5]=[.514,.565,.91];
  const [q]=locatePeople([box],[both],scan,[0,0,0]);
  assert.ok(Math.abs(q.y+.035)<.001 && q.radius < p.radius);
});
test('occlusion, a wall, cropped feet, conflicting depths and shared returns stay hidden',()=>{
  const f=(b,j,s)=>locatePeople(b,j,s,[0,0,0]);
  assert.deepEqual(f([box],[null],scan),[]);
  assert.deepEqual(f([box],[joints],Array.from({length:22},(_,i)=>[2,i*.025-.25])),[]);
  assert.deepEqual(f([[.33,0,.59,1,.95]],[joints],scan),[]);
  assert.deepEqual(f([box],[joints],leg(1.8,.066).concat(leg(2.22,.075))),[]);
  assert.deepEqual(f([box,box],[joints,joints],scan),[]);
});
test('walking requires two different camera frames and scans and expires on gaps/reset',()=>{
  const last=smoothPeople(null,[{x:0,y:1,radius:.3}],10,23,100,1);
  const step=(frame=11,id=24,ms=310,ticket=1)=>smoothPeople(last,[{x:.3,y:1,radius:.32}],frame,id,ms,ticket).shown;
  assert.equal(step().length,1);
  assert.equal(step(10).length,0);
  assert.equal(step(11,23).length,0);
  assert.equal(step(11,24,600).length,0);
  assert.equal(step(11,24,310,2).length,0);
});
test('timestamped detections join the live scan, excluding turns and stale poses',async()=>{
  global.window={savedMaps:{navigationBlocked:false}};
  global.routePacketAge=stamp=>now-stamp;
  let now=1000;
  const feed={};
  const layout={lidar:{x:0,y:0,yaw_deg:0,wheel_masks_deg:[]},footprint:[[.1,.1],[.1,-.1],[-.1,-.1],[-.1,.1]]};
  function tick(frame,rpm=[0,0],lag=40) {
    now+=175;
    feed.camera={frame, boxes:Object.assign([box],{poseMs:now-20,legs:[joints]})};
    feed.history=[{lidar:{id:frame+1,stamp:(now-100)/1000,points:scan.map(([x,y])=>[-Math.atan2(y,x)*180/Math.PI,Math.hypot(x,y)])},
      mapping:{id:9,pose:[0,0,0],pose_stamp_ms:now-lag,wheels_online:true,reset:{ticket:1}},drive:{rpm}}];
    return getPeopleMap(new AbortController().signal,feed,layout);
  }
  assert.equal((await tick(1)).state,'uncertain');
  assert.equal((await tick(2)).points.length,1);
  assert.equal((await tick(3,[-6,6])).state,'uncertain');
  assert.equal((await tick(4,[0,0],500)).state,'uncertain');
});
