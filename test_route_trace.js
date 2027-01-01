'use strict';

const assert = require('node:assert/strict');
const {test} = require('node:test');
const os = require('node:os');
const path = require('node:path');
const fs = require('node:fs/promises');
const {createRouteTrace} = require('./route_trace.js');

async function fixture(t) {
  const tmp = await fs.mkdtemp(path.join(os.tmpdir(), 'route-trace-'));
  t.after(() => fs.rm(tmp, {recursive: true, force: true}));
  const cacheDir = path.join(tmp, '.cache'), dir = path.join(cacheDir, 'demobot-routes');
  const file = (n = 0) => path.join(dir, 'route-' + n + '.jsonl');
  const logs = async n => (await fs.readFile(file(n), 'utf8')).trim().split('\n').map(s => JSON.parse(s));
  return {tmp, cacheDir, dir, file, logs};
}

test('full scan pairs with its decision, timing and geometry without credentials', async t => {
  const {cacheDir, dir, file, logs} = await fixture(t);
  const trace = createRouteTrace({cacheDir});
  const privateData = {routeToken: 'private', driver: 'private', pin: 'private', web_arm_session: 'private'};
  const points = Array.from({length: 8192}, (_, i) => [i / 100, 0.41, 47]);
  const telemetry = {clock_ms: 1000, lidar: {id: 52, points, timed:true, scan_odom:[1,2,.3], scan_ticket:2, ...privateData}, ros: {online: true},
    mapping: {floor:{scanId:51,stampMs:950,points:[[0,1]],motion:{ready:true,
      tracks:[{id:5,x:.3,y:.4,vx:0,vy:1,predicted:false,...privateData}]}},id: 49, pose: [0, 1, 2], map_odom: [1, 2, .3], reset: {ticket: 2, ...privateData},
      pivot_clearance:{id:49,center:[0,1],ticket:2,radius:.48,poseMs:950,scanId:52,gridAgeMs:10,...privateData}},
    drive: {armed: true, rpm: [10, 11], volts_sample_id:52,
      battery:{state:'reserve',locked:true,trend_v_min:-.5,...privateData}, ...privateData},
    ultrasonic: {0: {state: 'live', meters: .4, ...privateData}}};
  const state = {running: true, mapId: 43, reason: 'Planning', scanId: 52, correctionAngle: 3.4,
    blocker:{source:'occupied',x:2,y:3,cell:[3,4],gridId:43,cellSizeM:.01,...privateData},
    legs: [[[0, 1], [2, 3], [4, 5]], [[6, 7]]], check: 'grid mismatch', ...privateData};
  trace.sample(telemetry, state, {motion: 'holding', velocity: [0, 0], reason: 'Holding',
    gridId: 43, tickMs: 61, readMs: 7, gridWaitMs: 110, ...privateData});
  telemetry.drive.rpm[0] = 0;
  telemetry.mapping.id = 43;
  trace.sample(telemetry, state, {velocity: [.3, 0], plannedTarget: [1, 2]});
  trace.close();
  trace.sample(telemetry, state);
  await trace.close();
  assert.equal((await fs.stat(dir)).mode & 0o077, 0);
  assert.equal((await fs.stat(file())).mode & 0o077, 0);
  const data = await logs();
  assert.equal(data.length, 2);
  assert.equal(data[0][1].drive.volts_sample_id,52);
  assert.deepEqual(data[0][1].drive.battery,{state:'reserve',locked:true,trend_v_min:-.5});
  assert.ok(!JSON.stringify(data).includes('private'));
  const [[a, first], [b, second]] = data;
  assert.equal(a.reason, 'Holding');
  assert.equal(a.motion, 'holding');
  assert.equal(a.correctionAngle, 3.4);
  assert.deepEqual(a.blocker,{source:'occupied',x:2,y:3,cell:[3,4],gridId:43,cellSizeM:.01});
  assert.equal(a.check, 'grid mismatch');
  assert.equal(a.movingScan,51);
  assert.equal(a.movingStamp,950);
  assert.deepEqual(a.movers,[{id:5,x:.3,y:.4,vx:0,vy:1,predicted:false}]);
  assert.equal(first.mapping.floor,undefined);
  assert.equal(a.gridWaitMs, 110);
  assert.equal(a.gridMismatch, true);
  assert.equal(a.requestedMapId,49);
  assert.deepEqual(first.lidar.scan_odom,[1,2,.3]);
  assert.equal(first.lidar.timed,true);
  assert.equal(first.lidar.scan_ticket,2);
  assert.deepEqual(first.mapping.pivot_clearance,{id:49,center:[0,1],ticket:2,radius:.48,poseMs:950,scanId:52,gridAgeMs:10});
  assert.equal(b.gridMismatch, false);
  assert.deepEqual(a.legs, [[[0, 1], [2, 3]]]);
  assert.deepEqual(a.plannedTarget, [0, 1]);
  assert.deepEqual(b.plannedTarget, [1, 2]);
  assert.deepEqual(first.lidar.points, points);
  assert.deepEqual(first.mapping.map_odom, [1, 2, .3]);
  assert.deepEqual(first.drive.rpm, [10, 11]);
  assert.deepEqual(second.drive.rpm, [0, 11]);
  assert.equal(first.lidar.id, a.scanId);
});

test('rotate by byte limit and on each route, retaining at most four private files', async t => {
  const {cacheDir, dir, file, logs} = await fixture(t);
  const trace = createRouteTrace({cacheDir, maxBytes: 800});
  for (let i = 1; i <= 6; i++) trace.sample({}, {reason: 'R'.repeat(240)});
  await trace.close();
  assert.equal((await fs.readdir(dir)).length, 4);
  for (let i = 0; i < 4; i++) {
    assert.ok((await fs.stat(file(i))).size <= 800);
    assert.equal((await logs(i))[0][0].seq, 6 - i);
  }
  const next = createRouteTrace({cacheDir});
  next.sample({}, {reason: 'new route'});
  await next.close();
  assert.equal((await logs())[0][0].reason, 'new route');
  assert.equal((await logs(1))[0][0].seq, 6);
});

test('logging never blocks a drive tick and drops excess queued samples', async t => {
  const {cacheDir, logs} = await fixture(t);
  const trace = createRouteTrace({cacheDir});
  // No filesystem completion can run while this synchronous burst executes.
  for (let i = 0; i < 1000; i++) assert.equal(trace.sample({}, {}), undefined);
  await trace.close();
  const data = await logs();
  assert.equal(data.length, 24);
  assert.equal(data[23][0].seq, 24);
});

test('invalid and oversized records are skipped without interrupting later writes', async t => {
  const {cacheDir, logs} = await fixture(t);
  const trace = createRouteTrace({cacheDir, maxBytes: 1024});
  trace.sample(null, null);
  trace.sample({lidar: {points: Array(500).fill([1, 2])}}, {});
  trace.sample({clock_ms: 42}, {running: true});
  await trace.close();
  const [[state, data]] = await logs();
  assert.equal(state.seq, 3);
  assert.equal(state.dropped, 2);
  assert.equal(data.clock_ms, 42);
});

for (const unsafe of ['cache link', 'directory link', 'file link', 'public directory', 'hard link']) {
  test('refuses a ' + unsafe + ' without disrupting the caller', async t => {
    const {tmp, cacheDir, dir, file} = await fixture(t);
    const other = path.join(tmp, 'unrelated');
    await fs.writeFile(other, 'preserve', {mode: 0o600});
    if (unsafe === 'cache link') await fs.symlink(tmp, cacheDir);
    else {
      await fs.mkdir(cacheDir, {mode: 0o700});
      if (unsafe === 'directory link') await fs.symlink(tmp, dir);
      else {
        await fs.mkdir(dir, {mode: 0o700});
        if (unsafe === 'file link') await fs.symlink(other, file());
        if (unsafe === 'hard link') await fs.link(other, file());
        if (unsafe === 'public directory') await fs.chmod(dir, 0o755);
      }
    }
    const trace = createRouteTrace({cacheDir});
    trace.sample({}, {running: true});
    await trace.close();
    assert.equal(await fs.readFile(other, 'utf8'), 'preserve');
    if (unsafe === 'file link' || unsafe === 'hard link') assert.equal(await fs.readFile(file(), 'utf8'), 'preserve');
    else await assert.rejects(fs.stat(file()), {code: 'ENOENT'});
    await assert.rejects(fs.stat(file(1)), {code: 'ENOENT'});
  });
}

test('a final waypoint summary retains exact timing through the end of a route', async t => {
  const {cacheDir, logs} = await fixture(t);
  const trace = createRouteTrace({cacheDir});
  const timing = {controlIntervals:3810, controlMaxUs:151683, controlMisses50ms:14,
    snapshotWriteReturnUs:100003, commandWriteReturnUs:100505, commandWriteCpuUs:58,
    commandWaitUs:100015, snapshotWaitUs:99500};
  trace.sample({}, {running:false}, timing);
  await trace.close();
  const [[state]] = await logs();
  for (const key of Object.keys(timing)) assert.equal(state[key], timing[key]);
});

test('validated sweep reuse preserves every decision and the first acquisition',async t=>{
  const {cacheDir,logs}=await fixture(t);
  const trace=createRouteTrace({cacheDir});
  const lidar={id:52,stamp:18,count:1,points:[[2,3,4]]};
  trace.sample({lidar,drive:{armed:true}}, {}, {sharedSnapshot:true,sharedAgeUs:351});
  trace.sample({lidar,drive:{armed:false}}, {}, {snapshotReused:true,sharedSnapshot:false,sharedMiss:'drive_status'});
  await trace.close();
  const [[a,x],[b,y]]=await logs();
  assert.equal(a.sharedAgeUs,351);
  assert.equal(a.sharedSnapshot,true);
  assert.equal(b.sharedSnapshot,false);
  assert.equal(b.sharedMiss,'drive_status');
  assert.equal(y.drive.armed,false);
  assert.deepEqual(y.lidar,x.lidar);
  assert.equal(b.seq,2);
});

test('passage brake stores replayable local cells once per revision without private state', async t => {
  const {cacheDir,logs}=await fixture(t);
  const trace=createRouteTrace({cacheDir});
  const data={lidar:{id:10,points:[]},mapping:{wall_check:{epoch:1,blocked:false,checked:123,key:'secret'}}};
  const grid={width:4,height:3,step:.05,origin:[0,0,0],crc:1234,private:'secret',
    free:new Uint8Array(12).fill(1),edges:new Uint16Array(12)};
  grid.free[6]=0;
  grid.edges[6]=513;
  const state={pose:[.1,.1,.2],mapId:7,passageCheck:{waiting:true,lateral:.047,
    target:[1,2],oldTarget:[1,1],reason:'alignment',token:'secret'}};
  for(let i=0;i<2;i++)trace.sample(data,state,{motion:'holding'},grid);
  trace.sample(data,state,{motion:'holding'},{...grid,crc:1235});
  await trace.close();
  const rows=await logs();
  assert.ok(!JSON.stringify(rows).includes('secret'));
  const [a,b,c]=rows.map(r=>r[0]);
  assert.equal(a.passageCheck.lateral,.047);
  assert.equal(a.gridCrc,1234);
  assert.equal(b.floorWindow,undefined);
  assert.equal(c.floorWindow.crc,1235);
  const unpack=k=>require('node:zlib').inflateRawSync(Buffer.from(a.floorWindow[k],'base64'));
  assert.deepEqual(unpack('free'),Buffer.from(grid.free));
  assert.equal(unpack('edges').readUInt16LE(12),513);
  assert.equal(rows[0][1].mapping.wall_check.epoch,1);
});
