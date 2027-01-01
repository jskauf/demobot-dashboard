'use strict';
const test = require('node:test');
const assert = require('node:assert/strict');
const {createRouteController} = require('./web/map.js');
const layout = require('./geometry.json');

// The stored point is visible just before the 75° wheel mask. The entire
// 8 cm memory bin can never fit on the visible side of that boundary.
const angle = 74.6, range = .41;
const ray = (a, r = 4.4) => [a, r, 47];
const clear = i => [ray(73.65 + i * .15), ray(74.69 + i * .10)];
const oneSide = [ray(73.5), ray(74.1)];

function fixture({voiceMove = false} = {}) {
  let t = 10000, id = 0;
  const pose = [0, 0, 0];
  const c = createRouteController({now: () => t, wallClock: () => t, requestPlan() {}});
  function tick(points, {repeat = false, rpm = 0, timed = true} = {}) {
    t += 100;
    if (!repeat) id++;
    c.update({clock_ms:t, ros:{online:true},
      drive:{armed:true, online:true, level:0, rpm:[rpm,rpm], rpm_stamp_ms:t-10},
      mapping:{id:1, reset:{ticket:1}, pose, odom_pose:pose, wheels_online:true,
        pose_stamp_ms:t-30, odom_stamp_ms:t-30, pose_received_ms:t-10},
      lidar:{id, stamp:(t-50)/1000, period:.1, timed, scan_ticket:1, scan_odom:pose,
        points:[...Array.from({length:24},(_,i)=>ray(i)), ray(60), ray(71), ...points]}}, layout);
  }
  tick([ray(angle, range)]);
  c.start({goals:[[1,0]], level:0, startPose:pose, voiceMove});
  c.setGridId(1, {width:200,height:200,origin:[-2,-2,0],step:.02,free:new Uint8Array(40000).fill(1)});
  const [hit] = c.nearbyReturns();
  assert.ok(hit);
  const retained = () => c.nearbyReturns().some(p => Math.hypot(p[0]-hit[0],p[1]-hit[1]) < .001);
  return {tick, retained};
}

test('intermittent stationary sweeps straddle the measured point inside the wheel mask boundary', () => {
  const {tick,retained} = fixture();
  for (let i=0; i<3; i++) {
    tick(oneSide);
    assert.ok(retained());
    tick(clear(i));
    assert.equal(retained(), i<2);
  }
});

test('unseen, one-sided, masked, sparse and shallow rays cannot retire a local hit', () => {
  for (const kind of ['unseen','one side','mask','gap','depth','invalid']) {
    const {tick,retained} = fixture();
    for (let i=0; i<70; i++) {
      const [lo,hi] = clear(i%3);
      if (kind==='mask') hi[0] += .5;
      if (kind==='gap') lo[0] -= 2;
      if (kind==='depth') hi[1] = range+.04;
      if (kind==='invalid') hi[2] = 0;
      tick(kind==='unseen' ? [] : kind==='one side' ? [lo] : [lo,hi]);
    }
    assert.ok(retained(), kind);
  }
});

test('repeated frames, motion, untimed sweeps and voice control do not supply endpoint votes', () => {
  for (const options of [{repeat:true},{rpm:5},{timed:false},{voiceMove:true}]) {
    const {tick,retained} = fixture(options);
    for (let i=0; i<9; i++) tick(clear(i%3),options);
    assert.ok(retained(), JSON.stringify(options));
  }
});

test('a foreground obstruction or stale votes invalidate a partial crossing', () => {
  for (const blocked of [true,false]) {
    const {tick,retained} = fixture();
    tick(clear(0));
    tick(clear(1));
    if (blocked) tick([ray(angle,.26)]);
    else for (let i=0; i<16; i++) tick(oneSide);
    tick(clear(2));
    assert.ok(retained());
  }
});
