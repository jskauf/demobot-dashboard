'use strict';

const assert = require('node:assert/strict');
const {test} = require('node:test');
const {createWaypointPlanner, createRouteController, gridFromPixels, turnEstimate} = require('./web/map.js');
const layout = require('./geometry.json');

function fixture(goal = [1, 0], home = null, initialPose = [0, 0, 0]) {
  let time = 10_000;
  let revision = 1;
  let scan = 0;
  let request;
  const planner = createWaypointPlanner();
  const controller = createRouteController({
    requestPlan: next => { request = next; },
    now: () => time, wallClock: () => time,
  });
  function observe({pose = [0, 0, 0], stamp = time, received = time, hit, estop = false, mapId = revision, odom, sample, rpm, rpmStamp = time, scanId, scanAge=0, period=.1, timed=true} = {}) {
    const points = Array.from({length: 32}, (_, i) => [i - 16, 4]);
    if (hit) points.push(hit);
    controller.update({
      clock_ms: time, drive: {armed: true, online: true, level: 0, estop, rpm, rpm_stamp_ms: rpmStamp}, ros: {online: true},
      mapping: {id: mapId, pose, odom_pose: odom, odom_stamp_ms: stamp, wheel_sample_id: sample, pose_stamp_ms: stamp, pose_received_ms: received, wheels_online: true},
      lidar: {id: scanId ?? ++scan, stamp: (time-scanAge) / 1000, period, timed, points},
    }, layout);
  }
  function grid(block, origin = [-2, -2, 0]) {
    const width = 200, height = 200, step = .02;
    const free = new Uint8Array(width * height).fill(1);
    if (block) free[Math.floor((block[1] - origin[1]) / step) * width + Math.floor((block[0] - origin[0]) / step)] = 0;
    const map = {id: revision++, free, width, height, step, origin, unknown: new Uint8Array(width * height)};
    planner.prepare(map);
    controller.setGridId(map.id, map);
  }
  function answer(result) {
    const q = request;
    request = null;
    controller.acceptPlan({...(result ?? planner.plan(q)), mapId: q.mapId, generation: q.generation});
  }
  observe({pose: initialPose});
  controller.start({level: 0, goals: [goal], loopToStart: Boolean(home), first: home ? 1 : 0, startPose: home});
  grid();
  answer();
  return {controller, observe, grid, answer, answerIfRequested: () => { if (request) answer(); }, advance: ms => {time += ms;}, clock: () => time};
}

test('a free segment keeps moving across a remote map edit, with its original expiry', () => {
  const f = fixture();
  assert(f.controller.command()[0] > 0);
  f.grid([0, 1.5]);
  assert(f.controller.command()[0] > 0);
  f.advance(1201); f.observe();
  assert.deepEqual(f.controller.command(), [0, 0]);
  assert.match(f.controller.status().reason, /fresh route/);
});

test('a newly blocked cell on the route or in the pivot envelope immediately clears motion', () => {
  for (const [goal, obstacle] of [[[1, 0], [.6, .1]], [[0, 1], [-.2, .17]]]) {
    const f = fixture(goal);
    assert(f.controller.command().some(Boolean));
    f.grid(obstacle);
    assert.deepEqual(f.controller.command(), [0, 0]);
    assert.equal(f.controller.status().legs.length, 0);
  }
});

test('a changed map frame needs a new plan, and a live return overrides an unchanged grid', () => {
  const f = fixture();
  f.grid(null, [-2.001, -2, 0]);
  assert.deepEqual(f.controller.command(), [0, 0]);
  f.answer();
  assert(f.controller.command()[0] > 0);
  f.grid(null, [-2.001, -2, 0]);
  f.observe({hit: [0, .32]});
  assert.deepEqual(f.controller.command(), [0, 0]);
  assert.match(f.controller.status().reason, /obstacle/i);
});

test('a carried pivot approval expires after translation', () => {
  const f = fixture([0, 1]);
  assert(f.controller.command()[1]);
  f.grid(null);
  f.observe({pose: [.035, 0, 0]});
  assert.deepEqual(f.controller.command(), [0, 0]);
  assert.match(f.controller.status().reason, /turning space/);
});

test('stale localization holds, then requires two fresh poses and scans and a new plan', () => {
  const f = fixture();
  assert(f.controller.command()[0] > 0);
  f.advance(500); f.observe({stamp: f.clock() - 500});
  assert.deepEqual(f.controller.command(), [0, 0]);
  assert.match(f.controller.status().reason, /localization delayed/);
  const firstGood = f.clock();
  f.observe(); assert.deepEqual(f.controller.command(), [0, 0]);
  f.advance(80); f.observe({stamp: firstGood}); assert.deepEqual(f.controller.command(), [0, 0]);
  f.advance(80); f.observe(); assert.deepEqual(f.controller.command(), [0, 0]);
  f.answer(); assert(f.controller.command()[0] > 0);
});

test('expired bridge receipt or a missing source stamp cannot authorize a command', () => {
  for (const bad of [{received: 0}, {stamp: null}]) {
    const f = fixture();
    f.observe(bad);
    assert.deepEqual(f.controller.command(), [0, 0]);
    assert.match(f.controller.status().reason, /localization delayed/);
    f.advance(2500); f.observe(bad);
    assert.equal(f.controller.command(), null);
    assert.match(f.controller.status().reason, /stopped.*localization delayed/);
  }
});

test('fresh localization that shows no physical progress still trips the stall guard', () => {
  const f = fixture();
  assert(f.controller.command()[0] > 0);
  for (let i = 0; i < 16; i++) {
    f.advance(80); f.observe();
    if (i % 3 === 2) f.answer();
    f.controller.command();
  }
  assert.match(f.controller.status().reason, /pose did not advance/);
});

test('fresh localization at the stop deadline can confirm consecutive poses and replan while stationary', () => {
  const f = fixture();
  assert(f.controller.command()[0] > 0);
  f.advance(2250); f.observe({stamp: f.clock() - 600});
  assert.deepEqual(f.controller.command(), [0, 0]);
  f.advance(150); f.observe();
  const firstRecovered = f.clock();
  assert.deepEqual(f.controller.command(), [0, 0]);
  f.advance(80); f.observe({stamp: firstRecovered});
  assert.deepEqual(f.controller.command(), [0, 0]);
  f.advance(80); f.observe();
  assert.deepEqual(f.controller.command(), [0, 0]);
  f.answer();
  f.observe({hit: [0, .32]});
  assert.deepEqual(f.controller.command(), [0, 0]);
  assert.match(f.controller.status().reason, /obstacle/i);
  f.observe();
  assert(f.controller.command()[0] > 0);
});

test('a single recovered pose cannot renew the watchdog indefinitely', () => {
  const f = fixture();
  f.advance(2200); f.observe({received: f.clock() - 500});
  assert.deepEqual(f.controller.command(), [0, 0]);
  f.advance(200); f.observe();
  assert.deepEqual(f.controller.command(), [0, 0]);
  f.advance(299);
  assert.deepEqual(f.controller.command(), [0, 0]);
  f.advance(1);
  assert.equal(f.controller.command(), null);
  assert.match(f.controller.status().reason, /stopped.*localization delayed/);
});

test('a gap in controller execution still stops a route without a prior localization hold', () => {
  const f = fixture();
  assert(f.controller.command()[0] > 0);
  f.advance(2400); f.observe();
  assert.equal(f.controller.command(), null);
  assert.match(f.controller.status().reason, /control updates delayed/);
});

test('E-stop takes effect on the first fresh localization sample at the deadline', () => {
  const f = fixture();
  f.advance(2200); f.observe({stamp: f.clock() - 500});
  assert.deepEqual(f.controller.command(), [0, 0]);
  f.advance(200); f.observe({estop: true});
  assert.equal(f.controller.command(), null);
  assert.match(f.controller.status().reason, /E-stop active/);
});

test('recorded final approach travels through the acceptance disk and then aligns with the saved heading', () => {
  const home = [.06495, -.081315, -1.39535];
  // Samples from the 63ed868412f19a3c return. It previously stalled at the last sample.
  const path = [
    [.0260, .0766, -1.3493], [.0305, .0435, -1.3459], [.0361, .0192, -1.3385],
    [.0431, -.0092, -1.3241], [.0354, -.0137, -1.2967], [.0347, -.0113, -1.2442],
    [.0336, -.0096, -1.1908], [.0370, -.0189, -1.1740], [.0419, -.0305, -1.1631],
  ];
  for (let i = 0; i < path.length; i++) {
    // Once the new command differs from the historical pivot, that observed
    // motion is no longer a valid closed-loop response. Check every recorded
    // pose independently, then simulate from the final observed position.
    const snapshot = fixture([1, 1], home, path[i]);
    assert(snapshot.controller.command()[0] > 0, 'Checked approach remains forward at each recorded pose');
  }
  const f = fixture([1, 1], home, path.at(-1));
  assert(f.controller.command()[0] > 0);
  const pose = [.046, -.044, -1.1631];
  f.advance(100); f.observe({pose,mapId:1}); f.answerIfRequested();
  const pivot = f.controller.command();
  assert.equal(pivot[0], 0); assert(pivot[1] > 0);
  // Still continue the verified pivot if the position briefly crosses the 5 cm boundary.
  f.advance(100); f.observe({pose: [.043, -.034, -1.20]}); f.answerIfRequested();
  assert.equal(f.controller.command()[0], 0);
  for (const heading of [-1.25,-1.29,-1.33,-1.36]) {
    f.advance(100); f.observe({pose:[.046,-.044,heading], rpm:[2,-2]}); f.answerIfRequested();
    f.controller.command(); assert(f.controller.status().running);
  }
  f.advance(250); f.observe({pose:[.046,-.044,-1.36], odom:[0,0,0], rpm:[0,0]}); f.answerIfRequested();
  assert.deepEqual(f.controller.command(), [0,0]);
  f.advance(210); f.observe({pose:[.046,-.044,-1.36], odom:[0,0,0], rpm:[0,0]}); f.answerIfRequested();
  assert.equal(f.controller.command(), null);
  assert.equal(f.controller.status().reason, 'Returned to start');
});

test('inside the return disk a live obstacle or blocked pivot envelope prevents alignment motion', () => {
  const home = [0,0,1];
  const f = fixture([1,1],home,[.01,0,0]);
  f.observe({pose: [.01,0,0], hit: [0,.3]});
  assert.deepEqual(f.controller.command(),[0,0]);
  assert.match(f.controller.status().reason,/obstacle/i);
  f.grid([-.21,.13]); f.observe({pose:[.01,0,0]}); f.answerIfRequested();
  assert.deepEqual(f.controller.command(),[0,0]); assert(f.controller.status().running);
});

test('outside position tolerance with correct heading does not complete a route', () => {
  const pose = [-.055,0,0];
  const f = fixture([1,1],[0,0,0],pose);
  for (let i=0;i<4;i++) {
    f.observe({pose}); f.answerIfRequested();
    assert(f.controller.command()[0] > 0); f.advance(100);
  }
});

test('translation alone cannot disguise a blocked pivot', () => {
  const f = fixture([0,1]);
  for (let i=0;i<17;i++) {
    f.advance(80); f.observe({pose:[i * .003,0,0]}); f.answerIfRequested();
    f.controller.command();
  }
  assert.match(f.controller.status().reason,/did not advance while turning/);
});

test('heading jitter alone cannot disguise a blocked forward command', () => {
  const f = fixture([1,0]);
  for (let i=0;i<17;i++) {
    f.advance(80); f.observe({pose:[0,0,i%2 ? .030 : -.030]}); f.answerIfRequested();
    f.controller.command();
  }
  assert.match(f.controller.status().reason,/did not advance while driving/);
});

test('a single missing centimeter inside known free floor permits a home turn on both grid decoders', () => {
  const width = 660, height = 300;
  const pose = [0, 0, 0], goal = [-1, 0];
  const request = {pose, goals: [goal], first: 0, returnIndex: -1, footprint: layout.footprint,
    radius: Math.max(...layout.footprint.map(p => Math.hypot(...p))) + .055, obstacles: []};
  for (const channels of [1, 4]) {
    const raw = new Uint8Array(width * height * channels).fill(177);
    const at = (x, y) => ((height - y - 1) * width + x) * channels;
    const plan = () => {
      const planner = createWaypointPlanner();
      planner.prepare(gridFromPixels(raw, width, height, {resolution: .01, origin: [-3.3,-1.5,0]}, channels));
      return planner;
    };
    raw[at(359, 124)] = 18;
    raw[at(328, 109)] = 18;
    const planner = plan();
    assert.deepEqual(planner.plan(request).pivotOrigin, [0, 0]);
    assert.deepEqual(planner.plan(request).legs[0].at(-1), goal);
    assert.match(planner.plan({...request, obstacles: [[.29, -.26, 0, 'LiDAR']]}).error, /LiDAR/);
    raw[at(360, 125)] = 18;
    assert.match(plan().plan(request).error, /unmapped/);
    raw[at(360, 125)] = 177;
    raw[at(359, 124)] = 40;
    assert.match(plan().plan(request).error, /mapped obstacle/);
  }
});

test('unknown near an edge, another gap, uncertain terrain, or on a coarser map stays blocked', () => {
  const w = 60, mid = w * 30 + 30;
  const pixels = new Uint8Array(w * w).fill(177);
  const read = (resolution = .01) => gridFromPixels(pixels, w, w, {resolution}, 1);
  const source = w * 29 + 30;
  pixels[source] = pixels[w * 59 + 9] = 18;
  assert.equal(read().free[mid], 1);
  assert.equal(read().free[9], 0);
  assert.equal(read(.02).free[mid], 0);
  for (const value of [18, 40, 165]) {
    pixels[source + 5] = value;
    assert.equal(read().unknown[mid], 1);
  }
});

test('map updates may move isolated gaps without blocking the pivot, but adjacent gaps remain unknown', () => {
  const w = 150;
  const pixels = new Uint8Array(w*w).fill(177);
  const a = 70*w + 70, b = a + 6;
  const read = () => gridFromPixels(pixels, w, w, {resolution: .01}, 1);
  pixels[a] = pixels[b] = 18;
  assert.equal(read().unknown.some(Boolean), false);
  pixels[a + 1] = 18;
  assert.equal(read().unknown.filter(Boolean).length, 3);
});

test('a coarse cell straddling the turn is checked at 1 cm resolution and replanned on changes', () => {
  for (const channels of [1, 4]) {
    const width = 1320, height = 300, geometry = {resolution: .01, origin: [-6.60, -1.50, 0]};
    const raw = new Uint8Array(width * height * channels).fill(177);
    const at = (x,y) => ((height - y - 1) * width + x) * channels;
    const grid = () => gridFromPixels(raw, width, height, geometry, channels);
    const planner = createWaypointPlanner();
    const request = {pose: [0,0,0], goals: [[-1,0]], first: 0, returnIndex: -1, footprint: layout.footprint,
      radius: Math.max(...layout.footprint.map(p => Math.hypot(...p))) + .055, obstacles: []};
    // The cell starts at 45 cm, but both missing samples are outside the 45.18 cm disk.
    raw[at(706,150)] = raw[at(707,150)] = 18;
    const outside = grid();
    planner.prepare(outside);
    const result = planner.plan(request);
    assert(result.legs?.length, result.error);
    assert.equal(result.usedDetail, true);
    assert.equal(result.pivotOrigin, null); // the larger alignment disk still intersects
    const f = fixture([-1,0]);
    f.controller.setGridId(50, outside);
    f.answer(result);
    assert(f.controller.status().legs.length);
    raw[at(705,150)] = 18;
    const inside = grid();
    assert.deepEqual(inside.free, outside.free);
    f.controller.setGridId(51, inside);
    assert.equal(f.controller.status().legs.length, 0);
    planner.prepare(inside);
    assert.match(planner.plan(request).error, /unmapped/);
    raw[at(706,150)] = 40;
    planner.prepare(grid());
    assert.match(planner.plan(request).error, /mapped obstacle/);
  }
});

test('an edit in the comparison margin can pass a fresh full straight sweep, never a turn or expiry', () => {
  const f = fixture();
  assert(f.controller.command()[0] > 0);
  // Inside the broad 58 cm margin, clear of both endpoint disks and the lane.
  f.grid([.50, .42]);
  assert(f.controller.command()[0] > 0);
  f.advance(80); f.observe({pose: [.01,0,.10]});
  assert.deepEqual(f.controller.command(), [0,0]);
  assert.match(f.controller.status().reason, /turning space/);
  f.advance(1121); f.observe();
  assert.deepEqual(f.controller.command(), [0,0]);
  assert.match(f.controller.status().reason, /fresh route/);
});

test('an edited lane, pivot disk, goal, or live obstacle fails straight revalidation', () => {
  for (const block of [[.50,.24],[.23,.39],[1.18,.39]]) {
    const f = fixture();
    assert(f.controller.command()[0] > 0);
    f.grid(block);
    assert.deepEqual(f.controller.command(), [0,0]);
    assert.equal(f.controller.status().legs.length,0);
  }
  const f = fixture();
  assert(f.controller.command()[0] > 0);
  f.observe({hit:[0,.65]});
  f.grid([.50,.42]);
  assert.deepEqual(f.controller.command(), [0,0]);
});

test('steering filters only the map correction and stops blending at gaps, resets and large shifts',()=>{
  const sample=(time,x,yaw,shift=0,ticket=1)=>({pose_stamp_ms:time,odom_stamp_ms:time,
    wheels_online:true,pose:[x+shift,0,yaw],odom_pose:[x,0,yaw],reset:{ticket}});
  const initial=turnEstimate(null,sample(1000,0,3.13),1000);
  const moving=turnEstimate(initial,sample(1025,.01,-3.13),1030);
  assert(Math.abs(moving.pose[0]-.01)<1e-8);
  assert(Math.abs(moving.pose[2]+3.13)<1e-8);
  const shifted=sample(1050,.02,-3.10,.05);
  const out=turnEstimate(moving,shifted,1050);
  assert(out.pose[0]>.03 && out.pose[0]<.032);
  assert.equal(turnEstimate(out,shifted,1060),out);
  for (const data of [sample(1075,.02,-3.10,.05,2),sample(1200,.02,-3.10,.05),sample(1075,.02,-3.10,.09)])
    assert.deepEqual(turnEstimate(out,data,data.pose_stamp_ms).pose,data.pose);
  assert.equal(turnEstimate(out,shifted,1350),null);
  assert.equal(turnEstimate(out,{...shifted,odom_stamp_ms:1051},1052),null);
});

test('a current native disk may only continue an existing pivot during the grid handoff',()=>{
  function scenario(kind) {
    const f=fixture([0,1]);
    let time=f.clock();
    function tick(n,x,h=0) {
      f.advance(25); time=f.clock();
      const pose=[x,0,h],stamp=time-15, odom=[0,0,h], id=n===1?1:2;
      const proof={id,ticket:0,center:pose.slice(0,2),radius:.49,poseMs:stamp,scanId:n,gridAgeMs:25};
      const data={clock_ms:time,ros:{online:true},drive:{level:0,armed:true,online:true,rpm:[-4,4],rpm_stamp_ms:stamp},
        mapping:{id,pose,odom_pose:odom,wheels_online:true,pose_stamp_ms:stamp,pose_received_ms:stamp,odom_stamp_ms:stamp,
          wheel_stamp_ms:stamp,reset:{ticket:0},pivot_clearance:proof},
        lidar:{id:n,stamp:(time-60)/1000,period:.1,timed:true,scan_odom:odom,scan_ticket:0,points:Array.from({length:32},(_,i)=>[i,4,45])}};
      if(n===2) {
        if(kind==='missing') delete data.mapping.pivot_clearance;
        if(kind==='small') proof.radius=.4;
        if(kind==='center') proof.center=[0,0];
        if(kind==='old') proof.gridAgeMs=390;
        if(kind==='ticket') proof.ticket=2;
        if(kind==='revision') proof.id=1;
        if(kind==='stamp') proof.poseMs--;
        if(kind==='scan') proof.scanId--;
        if(kind==='stopped') data.drive.rpm=[0,0];
        if(kind==='straight') data.drive.rpm=[4,4];
        if(kind==='stale') data.lidar.stamp-=.2;
        if(kind==='sonar') data.ultrasonic_stop='blocked';
        if(kind==='hit') data.lidar.points.push([0,.3,45]);
        if(kind==='observed') data.mapping.floor={ticket:0,scanId:n,stampMs:stamp,points:[[.46,0]]};
      }
      f.controller.update(data,layout);
      return f.controller.command();
    }
    assert(tick(1,0)[1]<0);
    const during=tick(2,.05);
    if (kind) return during;
    assert(during[0]===0 && during[1]<0);
    assert.equal(f.controller.status().check,'verified current pivot disk');
    assert(tick(3,.05)[1]<0);
    assert.deepEqual(tick(4,.066),[0,0]);
  }
  scenario();
  for (const kind of ['missing','small','center','old','ticket','revision','stamp','scan','stopped','straight','stale','sonar','hit','observed'])
    assert.deepEqual(scenario(kind),[0,0],kind);
});

test('a small pose correction during a turn requires a fresh full pivot check on the same grid', () => {
  const f = fixture([0,1]);
  assert(f.controller.command()[1]);
  f.advance(120); f.observe({pose:[.035,0,.03],mapId:1});
  assert(f.controller.command()[1]);
  f.advance(80); f.observe({pose:[.07,0,.06],mapId:1});
  assert.deepEqual(f.controller.command(),[0,0]); // cannot chain old approvals
  for(const opts of [{mapId:2},{hit:[0,.42]},{delay:351}]) {
    const other=fixture([0,1]);
    assert(other.controller.command()[1]);
    other.advance(opts.delay || 115);
    other.observe({pose:[.035,0,.03],mapId:1,...opts});
    assert.deepEqual(other.controller.command(),[0,0]);
    assert.match(other.controller.status().reason,/turning space/);
  }
});

test('a correction toward a mapped obstacle cannot continue a previous pivot', () => {
  const f = fixture([0,1]);
  f.grid([.505,0]); f.answer();
  assert(f.controller.command()[1]);
  f.advance(100); f.observe({pose:[.035,0,.04],mapId:2});
  assert.deepEqual(f.controller.command(),[0,0]);
  assert.match(f.controller.status().reason,/turning space/);
});

test('slow return credits braking progress only when fresh map and odometry agree after a hold', () => {
  for (const [x,dx,sample,valid] of [[.016,.016,2,true], [0,0,2,false], [.016,0,2,false], [0,.016,2,false], [.016,.016,1,false]]) {
    const f = fixture([1,1],[.1,0,0]);
    for (let i=0;i<5;i++) {
      if (i) f.advance(200);
      f.observe({odom:[0,0,0],sample:1}); f.answerIfRequested();
      assert(f.controller.command()[0]>0);
    }
    f.advance(110); f.observe({stamp:f.clock()-466,odom:[0,0,0],sample:1});
    assert.deepEqual(f.controller.command(),[0,0]);
    assert.match(f.controller.status().reason,/localization delayed/);
    const recovered={pose:[x,0,0],odom:[dx,0,0],sample};
    for(let i=0;i<2;i++){
      f.advance(100); f.observe(recovered);
      assert.deepEqual(f.controller.command(),[0,0]);
    }
    f.answer();
    for(let i=0;i<4 && f.controller.status().running;i++){
      f.advance(180); f.observe(recovered); f.answerIfRequested(); f.controller.command();
    }
    assert.equal(f.controller.status().running,valid);
    for(let i=0;i<6 && f.controller.status().running;i++){
      f.advance(180); f.observe(recovered); f.answerIfRequested(); f.controller.command();
    }
    assert.match(f.controller.status().reason,/pose did not advance/);
  }
});

test('a map edit beside the leg can only carry a pivot on a fresh, clear disk', () => {
  for (const [cell,ok] of [[[.42,.50],true],[[.39,.23],false]]) {
    const f=fixture([0,1]);
    assert(f.controller.command()[1]);
    f.advance(80); f.observe({pose:[0,0,.02],mapId:2});
    f.grid(cell);
    assert.equal(Boolean(f.controller.command()[1]),ok);
  }
});

test('a side return permits only a checked straight exit, followed by a fresh pivot check', () => {
  const f=fixture([.74,.065]);
  f.advance(205); f.observe({mapId:1, hit:[287,.423]}); f.answer();
  const legs=f.controller.status().legs;
  assert.equal(legs[0].length,2);
  assert.deepEqual(legs[0][1],[.74,.065]);
  assert(legs[0][0][0]>.45);
  assert.equal(legs[0][0][1],0);
  const [v,w]=f.controller.command();
  assert(v>0 && v<=.4,JSON.stringify([v,w,f.controller.status().reason])); assert.equal(w,0);
  f.advance(110);f.observe({mapId:1, pose:[.01,0,.075],hit:[287,.423]});
  assert.deepEqual(f.controller.command(),[0,0]);
  f.advance(120);f.observe({mapId:1, pose:[.01,0,0],hit:[0,.29]});f.answer();
  assert.deepEqual(f.controller.command(),[0,0]);
});
test('a side exit cannot cross unknown or occupied space, overshoot the goal, or authorize a pivot',()=>{
  const planner=createWaypointPlanner(), width=200;
  const req={pose:[0,0,0],goals:[[.74,.065]],first:1,returnIndex:1,footprint:layout.footprint,
    radius:.452,obstacles:[[.17,.40,0,'LiDAR']]};
  const free=new Uint8Array(width*width).fill(1);
  function setup(){planner.prepare({id:2,free,width,height:width,step:.02,origin:[-2,-2,0]});}
  setup();
  assert.equal(planner.plan(req).pivotOrigin,null);
  assert.equal(planner.plan({...req,obstacles:[],remembered:req.obstacles}).pivotOrigin,null);
  assert(planner.plan({...req,goals:[[.26,.05]]}).error);
  assert(planner.plan({...req,obstacles:[...req.obstacles,[.36,.10]]}).error);
  assert(planner.plan({...req,remembered:[[.31,.01]]}).error);
  free[100*width+114]=0; setup();
  assert(planner.plan(req).error);
});

test('an exit cannot use a stale plan, an old map, or skip directly to its last point',()=>{
  for (const reason of ['grid','stale','end']) {
    const f=fixture([.74,.065]);
    f.advance(205);f.observe({mapId:1,hit:[287,.423]});f.answer();
    assert(f.controller.command()[0] > 0);
    const corner=f.controller.status().legs[0][0];
    f.advance(reason==='stale'?460:80);
    f.observe({mapId:reason==='grid'?2:1,pose:reason==='end'?[...corner,0]:[0,0,0]});
    assert.deepEqual(f.controller.command(),[0,0]);
  }
});

test('a new lateral pose correction rechecks the full forward sweep before the worker responds',()=>{
  const f=fixture([.74,.065]);
  f.grid([.05,.29]); f.answer();
  f.advance(205); f.observe({mapId:2,hit:[287,.423]}); f.answer();
  assert.deepEqual(f.controller.command(),[.4,0]);
  f.advance(90);f.observe({mapId:2,pose:[.01,.012,0]});
  assert.deepEqual(f.controller.command(),[0,0]);
});
test('a small change to the target bearing cannot enable steering while the pivot is blocked',()=>{
  const f=fixture([.74,.065]);
  f.advance(205); f.observe({mapId:1,hit:[287,.423]}); f.answer();
  assert.deepEqual(f.controller.command(),[.4,0]);
  f.advance(210); f.observe({mapId:1,pose:[.01,.032,0],hit:[287,.423]}); f.answer();
  const [v,w]=f.controller.command();
  assert(v<=.4);assert.equal(w,0);
  f.advance(210); f.observe({mapId:1,pose:[.60,0,0]}); f.answer();
  const pivot=f.controller.command();
  assert.equal(pivot[0],0);assert.notEqual(pivot[1],0);
});

test('recorded 508 ms exit hold retains corroborated braking travel, without extending a real stall',()=>{
  // Project the two onboard event poses onto the forward axis of each sensor.
  function projected(a,b) {return (b[0]-a[0])*Math.cos(a[2])+(b[1]-a[1])*Math.sin(a[2]);}
  const delta=projected([-1.2207920837,4.8251366517,-1.8077358191],[-1.226157166,4.8030198127]);
  const wheel=projected([.551565517,-.23779011,2.697159118],[.53102833,-.22798385]);
  for(const [dx,roll,sample,valid] of [[delta,wheel,7566,true],[0,0,7566,false],[0,wheel,7566,false],
    [delta,0,7566,false],[delta,wheel,7565,false],[delta,.08,7566,false]]) {
    const f=fixture([.74,.065]);
    function drive(x,o,id,ms,mapId=1) {
      f.advance(ms); f.observe({mapId,pose:[x,0,0],odom:[o,0,0],hit:[287,.423],sample:id});
      f.answerIfRequested(); return f.controller.command();
    }
    for(let i=0;i<5;i++) assert(drive(i*.001,i*.001,7565,205)[0]>0);
    assert.deepEqual(drive(.004,.004,7565,80,2),[0,0]);
    f.grid();f.answer();
    const x=.004+dx,o=.004+roll;
    assert(drive(x,o,sample,428,2)[0]>0);
    for(let i=0;i<3 && f.controller.status().running;i++)drive(x,o,sample,190,2);
    assert.equal(f.controller.status().running,valid);
    for(let i=0;i<6 && f.controller.status().running;i++)drive(x,o,sample,190,2);
    assert.match(f.controller.status().reason,/pose did not advance/);
  }
});

test('the recorded 18-degree home bearing does not end a verified straight exit',()=>{
  const planner=createWaypointPlanner(),width=200;
  const free=new Uint8Array(width*width).fill(1);
  planner.prepare({id:2,free,width,height:width,step:.02,origin:[-2,-2,0]});
  const q={pose:[0,0,0],goals:[[.266,.086,1.89]],first:2,returnIndex:2,footprint:layout.footprint,
    radius:.452,obstacles:[],remembered:[[-.235,.413]],exitRequired:true};
  const plan=planner.plan(q);
  assert.equal(plan.pivotOrigin,null);
  assert.equal(plan.legs[0].length,2);
  assert.deepEqual(plan.legs[0][0],[.10,0]);
  assert.equal(planner.checkExit({...q,goals:[plan.legs[0][0]]}),true);
  assert(planner.plan({...q,obstacles:[[.10,.05]]}).error);
  assert(planner.plan({...q,goals:[[-.266,.086]]}).error);
  assert(planner.plan({...q,goals:[[.266,.195]]}).error);
});
test('losing a verified exit stops instead of turning on expired side readings',()=>{
  const f=fixture([.74,.065]);
  f.advance(205);f.observe({mapId:1,hit:[287,.423]});f.answer();
  assert.deepEqual(f.controller.command(),[.4,0]);
  for(let i=0;i<32&&f.controller.status().running;i++){
    f.advance(210);f.observe({mapId:1,pose:[0,0,-.40]});f.answerIfRequested();
    const cmd=f.controller.command();
    if (cmd) assert.deepEqual(cmd,[0,0]);
  }
  assert.equal(f.controller.status().running,false);
  assert.match(f.controller.status().reason,/no verified straight exit/);
});

// The controller consumes new samples at 40 Hz while the sensor clocks
// advance independently. Keep all synthetic positions in the same map frame.
function arrivalFixture({side=0, heading=2.83, from=.056}={}) {
  const home = [0,0,heading];
  const f = fixture([1,1],home,[-from,side,0]);
  function tick(x, yaw, extra={}) {
    const {ms=25, ...data}=extra;
    f.advance(ms);
    const pose=[x,side,yaw];
    f.observe({pose,odom:pose,rpm:[4,4],mapId:1,...data});
    f.answerIfRequested();
    return f.controller.command();
  }
  return {...f,tick,heading};
}

test('use the inner target on the verified final straight, with braking allowance and no extra distance command',()=>{
  for(const side of [0,.012,-.012,.025]) {
    const f=arrivalFixture({side});
    assert.ok(f.tick(-.056,0)[0]>0);
    let x=-.056, cmd;
    while (x<0) {
      x+=.001;
      cmd=f.tick(x,0);
      if (cmd[0]===0) break;
      assert.ok(cmd[0]>0);
      if(Math.hypot(x,side)<=.05) assert.equal(cmd[1],0);
    }
    assert.ok(cmd[1]<0);
    const afterCoast=Math.hypot(x+.006,side);
    // The 2 cm braking target is independent of the planner's lateral
    // tolerance. Oblique approaches can run out of verified corridor first.
    assert.ok(-x<=.02001 && x<-.006,JSON.stringify({side,x,afterCoast}));
    assert.ok(afterCoast<.03 && afterCoast>=.012,JSON.stringify({side,x,afterCoast}));
    if (!side) assert.ok(afterCoast<=.0141);
  }
});

test('do not extend a return past its closest point, on a lateral miss, from rest or with unusable feedback',()=>{
  for(const [side,x,extra] of [[0,.049,{}],[.033,-.035,{}],[0,-.049,{rpm:[0,0]}],
      [0,-.049,{rpmStamp:9000}],[0,-.049,{odom:null}],[0,-.049,{mapId:2}]]) {
    const f=arrivalFixture({side});
    f.tick(-.056,0);
    assert.equal(f.tick(x,0,extra)[0],0);
  }
  const f=arrivalFixture({heading:.04});
  f.tick(-.056,0);
  assert.deepEqual(f.tick(-.049,0),[0,0]);
});

test('a live hit, a changed grid, stale localization and E-stop override the inner approach',()=>{
  for (const issue of [{hit:[0,.28]},{stamp:9320},{estop:true},{grid:true}]) {
    const f=arrivalFixture();
    f.tick(-.056,0);
    assert.ok(f.tick(-.049,0)[0]>0);
    if (issue.grid) f.grid([.24,0]);
    const cmd=f.tick(-.048,0,{...issue,mapId:issue.grid ? 2 : 1});
    assert.ok(!cmd || !cmd.some(Boolean));
  }
});

function nearlyAligned() {
  const f=arrivalFixture({heading:.19,from:.029});
  assert.ok(f.tick(-.029,0,{rpm:[0,0]})[1]<0);
  return f;
}
test('a temporary 6 cm estimate while aligning does not request a second turn',()=>{
  const f=nearlyAligned();
  for(const x of [-.061,-.062,-.049,-.039]) {
    assert.deepEqual(f.tick(x,.15,{rpm:[0,0],odom:[0,0,.15],ms:100}),[0,0]);
  }
  assert.equal(f.tick(-.038,.15,{rpm:[0,0],odom:[0,0,.15],ms:110}),null);
  assert.equal(f.controller.status().reason,'Returned to start');
});
test('a real miss requires a new plan and never succeeds on the 7 cm recheck band',()=>{
  const f=nearlyAligned();
  assert.deepEqual(f.tick(-.061,.15,{rpm:[-2,2]}),[0,0]);
  for(let n=0;n<3;n++) {
    assert.deepEqual(f.tick(-.061,.15,{rpm:[0,0],ms:108}),[0,0]);
  }
  assert.equal(f.controller.status().legs.length,0);
  assert.ok(f.controller.status().running);
  assert.ok(f.tick(-.061,.15,{rpm:[0,0]}).some(Boolean));
});
test('a repeated scan, pose or wheel stamp cannot confirm arrival and unstable evidence times out',()=>{
  for (const freeze of ['scanId','stamp','rpmStamp']) {
    const f=nearlyAligned(), prior=f.clock()+25;
    const obs={rpm:[0,0],[freeze]:freeze==='scanId'?111:prior};
    assert.deepEqual(f.tick(-.035,.15,obs),[0,0]);
    assert.deepEqual(f.tick(-.035,.15,{...obs,ms:210}),[0,0]);
    assert.equal(f.tick(-.035,.15,{rpm:[0,0],scanId:114}),null);
    assert.equal(f.controller.status().reason,'Returned to start');
  }
  const f=nearlyAligned();
  for(let i=0;i<14 && f.controller.status().running;i++)
    f.tick(i%2?-.049:-.051,.15,{rpm:[0,0],ms:100});
  assert.match(f.controller.status().reason,/could not confirm/);
});
test('a short map handoff cannot trigger a second pivot or renew an expired crawl',()=>{
  const f=arrivalFixture();
  f.tick(-.056,0);
  assert.ok(f.tick(-.048,0)[0]>0);
  assert.ok(f.tick(-.047,0,{mapId:2})[0]>0);
  assert.ok(f.tick(-.046,0,{mapId:2})[0]>0);
  assert.equal(f.tick(-.045,0,{mapId:2,ms:120})[0],0);
  const g=arrivalFixture();
  g.tick(-.056,0);
  g.tick(-.048,0);
  assert.deepEqual(g.tick(-.047,0,{mapId:2,hit:[0,.28]}),[0,0]);
});

test('first entry during a grid load brakes without committing to the pivot',()=>{
  for(const blocked of [false,true]){
    const f=arrivalFixture();
    f.tick(-.056,0);
    assert.deepEqual(f.tick(-.049,0,{mapId:2}),[0,0]);
    f.grid(blocked ? [.24,0] : null);
    const cmd=f.tick(-.048,0,{mapId:2});
    if(blocked) assert.deepEqual(cmd,[0,0]);
    else assert.deepEqual(cmd,[.22,0]);
  }
});
test('an already checked approach crosses the disk during a brief grid load',()=>{
  for(const delay of [1,2,3,4]){
    const f=arrivalFixture();
    f.tick(-.056,0);
    f.tick(-.053,0);
    for(let i=0;i<delay;i++) assert.deepEqual(f.tick(-.049+i*.001,0,{mapId:2}),[.22,0]);
    f.grid();
    assert.deepEqual(f.tick(-.044,0,{mapId:2}),[.22,0]);
  }
});
test('stopped return requires a complete later scan and stationary wheel odometry',()=>{
  for(const bad of [{scanAge:280},{scanAge:175},{timed:false},{period:.5},{odom:null},{odom:[-.025,0,.15]}]){
    const f=nearlyAligned();
    const stopped={rpm:[0,0]};
    assert.deepEqual(f.tick(-.04,.15,{...stopped,scanAge:180}),[0,0]);
    assert.deepEqual(f.tick(-.04,.15,{...stopped,ms:200,...bad}),[0,0]);
    f.tick(-.04,.15,{...stopped,ms:100});
    if(f.controller.status().running) f.tick(-.04,.15,{...stopped,ms:220});
    assert.equal(f.controller.status().reason,'Returned to start');
  }
});
test('heading threshold chatter cannot restart the settling deadline or pulse the motors',()=>{
  const f=nearlyAligned();
  for(let n=0;n<12;n++){
    assert.deepEqual(f.tick(-.04,n%2?.10:.105,{rpm:[0,0],ms:100}),[0,0]);
  }
  assert.equal(f.tick(-.04,.105,{rpm:[0,0],ms:100}),null);
  assert.match(f.controller.status().reason,/could not confirm/);
});
test('a persistent heading miss needs a real correction and fresh confirmation',()=>{
  const f=nearlyAligned();
  for(const yaw of [.15,.08,.08]) assert.deepEqual(f.tick(-.04,yaw,{rpm:[0,0],ms:100}),[0,0]);
  assert.ok(f.tick(-.04,.08,{rpm:[0,0],ms:100})[1]<0);
  assert.deepEqual(f.tick(-.04,.15,{rpm:[0,0],ms:100}),[0,0]);
  assert.equal(f.tick(-.04,.15,{rpm:[0,0],ms:230}),null);
  assert.equal(f.controller.status().reason,'Returned to start');
});

test('recorded final turns finish once across 100–200 ms wheel delays',()=>{
  // Local coordinates. Apply recorded map corrections at their measured
  // turn angles, integrating fresh wheel responses after the new decision.
  const cases = [
    {entry:[.030546,.039125,-2.27038], heading:.56320, updates:[
      [.30,-.00901,.00423,-.001], [2.00,-.00350,.00360,-.01236],
      [2.15,-.00174,.01885,.00223], [2.732,-.00284,-.00128,.00213]]},
    {entry:[.043530,.024457,-3.09419],heading:-2.02321,updates:[
      [.38,-.00015,.00234,-.00661],[.84,-.01252,.00308,-.01738]]}
  ];
  for (const {entry,heading,updates} of cases) for (const delay of [4,6,8]) {
    const home=[0,0,heading], h=entry[2];
    let pose=[entry[0]-.006*Math.cos(h),entry[1]-.006*Math.sin(h),h];
    let odom=pose.slice();
    const f=fixture([1,1],home,pose);
    const queue=Array.from({length:delay},()=>[4,4]);
    let change=0,pivot=false,rpm=[4,4];
    for(let step=0;step<600;step++){
      f.advance(25);
      f.observe({pose,odom,rpm,mapId:1,scanId:2+Math.floor(step/4)});
      f.answerIfRequested();
      const cmd=f.controller.command();
      if(!cmd)break;
      const [v,w]=cmd;
      if(v===0 && w!==0) pivot=true;
      if(pivot) assert.ok(v===0 && w<=0,'no reverse pivot or second approach');
      queue.push([v+.6*w,v-.6*w].map(n=>Math.round(n*20)));
      rpm=queue.shift();
      const k=.025*Math.PI*layout.wheel_radius_m/60;
      const ds=(rpm[0]+rpm[1])*k,dh=2*(rpm[1]-rpm[0])*k/layout.wheel_track_m;
      const move=([x,y,a])=>[x+ds*Math.cos(a+dh/2),y+ds*Math.sin(a+dh/2),a+dh];
      pose=move(pose);
      odom=move(odom);
      while(change<updates.length && odom[2]-h>=updates[change][0]) {
        const correction=updates[change++];
        pose=pose.map((n,i)=>n+correction[i+1]);
      }
    }
    assert.equal(change,updates.length);
    assert.equal(f.controller.status().reason,'Returned to start');
    assert.ok(pivot && Math.hypot(...pose.slice(0,2))<=.05 && Math.abs(heading-pose[2])<=Math.PI/36);
  }
});
