'use strict';

// The onboard runner already has both inputs to each decision. Keep them
// together in the [controller, telemetry] format used for offline replays.
const fs = require('node:fs/promises');
const {constants} = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const {deflateRawSync} = require('node:zlib');

const MAX_PENDING = 24, MAX_BUFFER = 1024 * 1024, FILES = 4;
const text = value => typeof value === 'string' ? value.slice(0, 256) : undefined;
const vector = (v, size = 3) => Array.isArray(v) && v.length <= size && v.every(Number.isFinite) ? v.slice() : null;
function numbers(source, fields) {
  const result = {};
  for (const k of fields.split(' ')) {
    const v = source?.[k];
    if (v === null || typeof v === 'boolean' || Number.isFinite(v)) result[k] = v;
  }
  return result;
}

function traceDrive(d, rpm) {
  return {...numbers(d, 'online armed fault estop volts volts_sample_id volts_mono_ms level rpm_stamp_ms rpm_sample_id status_received_ms'),
    ...(d?.battery ? {battery:{state:text(d.battery.state),
      ...numbers(d.battery,'locked trend_v_min auto_return')}} : {}), rpm};
}

function traceExit(e) {
  const hit=h=>h && {...numbers(h,'x y distanceM alongM lateralM cellSizeM gridId'),
    source:text(h.source),cell:vector(h.cell,2)};
  return {...numbers(e,'mapId scanId goalIndex limitM tested searchedM diskBlocked remembered selectedM accepted receivedUs'),
    pivotReason:text(e.pivotReason),goalReason:text(e.goalReason),outcome:text(e.outcome),
    originHit:hit(e.originHit),goalHit:hit(e.goalHit),laneHit:hit(e.laneHit),lastDiskHit:hit(e.lastDiskHit)};
}

// A bounded planner window once per passage brake or grid revision.
// Motor acknowledgement precedes the copy. Compression runs off the
// controller thread. Never include the grid packet header or control lease.
function localWindow(g, pose) {
  if (!g?.free || !pose || !g.origin || !(g.step>0)) return;
  const [ox,oy,h]=g.origin, dx=pose[0]-ox, dy=pose[1]-oy;
  const c=Math.cos(h), s=Math.sin(h);
  const x=Math.floor((dx*c+dy*s)/g.step), y=Math.floor((dy*c-dx*s)/g.step);
  const r=Math.min(64,Math.ceil(3.1/g.step));
  const x0=Math.max(0,x-r),y0=Math.max(0,y-r);
  const width=Math.min(g.width,x+r)-x0,height=Math.min(g.height,y+r)-y0;
  if (!(width>0 && height>0)) return;
  const window={width,height,x0,y0,step:g.step,origin:vector(g.origin),crc:g.crc};
  for (const [key,Type] of [['free',Uint8Array],['single',Uint8Array],['edges',Uint16Array]]) {
    const src=g[key];
    if (!(src instanceof Type)) continue;
    const cells=new Type(width*height);
    for (let i=0;i<height;i++) {
      const start=(y0+i)*g.width+x0;
      cells.set(src.subarray(start,start+width),i*width);
    }
    window[key]=cells;
  }
  return window;
}
function packWindow(w) {
  const result={...numbers(w,'width height x0 y0 step crc'),origin:vector(w.origin)};
  for (const key of ['free','single','edges']) {
    if (ArrayBuffer.isView(w[key])) result[key]=deflateRawSync(w[key],{level:1}).toString('base64');
  }
  return result;
}

function record(data, state, meta, seq, dropped, stamp) {
  // Never serialize the raw drive, route, or configuration objects. They
  // also contain the private control lease, operator ID and PIN.
  const m = data?.mapping, d = data?.drive, l = data?.lidar;
  const gridId = meta.gridId ?? state.mapId;
  const status = {
    seq, dropped, time_ms: stamp, ...numbers(state, 'batteryHome'),
    ...numbers(state, 'running nextGoal level loopToStart scanId mapId scanAgeMs planAgeMs poseAgeMs poseStampMs poseReceiptAgeMs poseEmittedMs mapOdomStampMs odomStampMs odomWheelSampleId odomWheelStampMs rpmSampleId rpmStampMs rpmAgeMs'),
    ...numbers(state, 'correctionAngle yielding'),
    ...(state.passageCheck ? {passageCheck:{
      ...numbers(state.passageCheck,'generation resetTicket scan brakeScan revision attempts waiting ageMs forward lateral brakeOffset pivot'),
      trigger:text(state.passageCheck.trigger),
      reason:text(state.passageCheck.reason),target:vector(state.passageCheck.target,2),
      oldTarget:vector(state.passageCheck.oldTarget,2)}} : {}),
    ...(meta.floorWindow ? {floorWindow:packWindow(meta.floorWindow)} : {}),
    ...numbers(meta,'gridCrc'),
    ...(m?.floor?.motion?.ready ? {movingScan:m.floor.scanId,movingStamp:m.floor.stampMs,
      movers:m.floor.motion.tracks.slice(0,8).map(t=>numbers(t,'id x y vx vy hits radius spread predicted age'))} : {}),
    ...(meta.exitSearch ? {exitSearch:traceExit(meta.exitSearch)} : {}),
    requestedMapId: Number.isSafeInteger(m?.id) ? m.id : null,
    ...numbers(m, 'slam_scan_ms slam_result_ms slam_latency_ms slam_age_ms slam_tf_seen_ms'),
    ...(m?.frame_review ? {frameReview:numbers(m.frame_review,'id stamp checked ok started settled')} : {}),
    ...numbers(meta, 'controlIntervals controlMaxUs controlMisses50ms snapshotWriteReturnUs commandWriteReturnUs commandWriteCpuUs commandWaitUs snapshotWaitUs'),
    ...numbers(meta, 'schedulerDueUs schedulerStartUs previousWorkUs skippedSlots'),
    ...numbers(meta, 'snapshotSampleLockUs commandSampleLockUs snapshotFirstUs snapshotHandlerCpuUs snapshotPriorWriteUs commandFirstUs commandHandlerCpuUs commandPriorWriteUs'),
    ...numbers(meta, 'slotBuilding slotWaiting slotPublishedDuringRead snapshotDispatchedUs commandUnlockedUs commandDispatchedUs commandPostAckCpuUs commandVoluntary commandInvoluntary'),
    ...numbers(data?.load, 'slotBuilds slotPublished slotRenewals slotSuperseded slotDriveWrites slotSonarWrites slotPoseWrites slotScanReuses slotErrors slotDelayUs slotBuildUs'),
    ...numbers(meta, 'motorSendUs motorReadyUs motorReplyUs motorDecodedUs driveTicks driveSkippedSlots'),
    ...numbers(data?.load, 'cpuBusyPct cpuPeakCorePct cpuSupervisorPct cpuSampleMs cpuWindowMs channelTid channelRunqueueUs'),
    ...numbers(meta, 'tickStartUs previousTraceUs previousPublishUs previousEndUs gridRequestedId gridRequestedUs gridAcceptedUs planGridId planRequestedUs planAcceptedUs'),
    sharedMiss: text(meta.sharedMiss), sharedRetry: text(meta.sharedRetry),
    ...numbers(meta, 'snapshotEnqueuedUs snapshotWriteUs snapshotReceivedUs snapshotReadyUs snapshotReplyUs snapshotResumeUs snapshotOutsideUs snapshotReused snapshotBytes sharedSnapshot sharedAgeUs sharedDriveAgeUs sharedRetryUs sharedSonarAgeUs'),
    ...numbers(meta, 'commandEnqueuedUs commandWriteUs commandReceivedUs commandQueuedUs commandLockedUs commandValidatedUs commandAckUs commandReadyUs commandReplyUs commandResumeUs commandOutsideUs'),
    ...numbers(meta, 'tickMs readMs sendMs decisionMs gridWaitMs gridLoadMs correctionAngle lockWaitMs motorRoundTripMs cmdSeq acceptedMonoMs motorReceivedMs motorLockMs outputCmdSeq outputTickMs outputWriteMs'),
    ...numbers(meta, 'standby runtimeInitMs workerInitMs startToRunnerMs startToGridMs startToMotionMs gridCacheHit gridBuildMs'),
    plannedTarget: vector(meta.plannedTarget ?? state.plannedTarget ?? state.legs?.[0]?.[0]),
    gridId: Number.isFinite(gridId) ? gridId : null,
    ...(state.blocker ? {blocker:{
      ...numbers(state.blocker, 'x y distanceM alongM lateralM cellSizeM gridId'),
      source:text(state.blocker.source), cell:vector(state.blocker.cell,2),
    }} : {}),
    gridMismatch: m?.id != null && m.id !== gridId,
    motion: text(meta.motion ?? state.motion), reason: text(meta.reason ?? state.reason), check: text(meta.check ?? state.check),
    velocity: vector(meta.velocity ?? state.velocity, 2), rpm: vector(d?.rpm, 2),
    pose: vector(state.pose), odomPose: vector(state.odomPose), startPose: vector(state.startPose),
    goals: state.goals?.slice(0, 24).map(p => vector(p)),
    legs: state.legs?.slice(0, 1).map(leg => leg.slice(0, 2).map(p => vector(p))),
  };
  const ultrasonic = {};
  for (let i = 0; i < 5; i++) {
    const u = data?.ultrasonic?.[i];
    if (u) ultrasonic[i] = {...numbers(u, 'id meters raw_um'), state: text(u.state)};
  }
  return JSON.stringify([status, {
    ...numbers(data, 'clock_ms'), ros: numbers(data?.ros, 'online'),
    drive: traceDrive(d, status.rpm),
    mapping: {...numbers(m, 'id trajectory_id wheels_online pose_stamp_ms pose_received_ms pose_emitted_ms map_odom_stamp_ms odom_stamp_ms wheel_sample_id wheel_stamp_ms home_ticket'),
      ...(m?.wall_check ? {wall_check:numbers(m.wall_check,'epoch blocked checked')} : {}),
      reset: numbers(m?.reset, 'ticket pending'), pose: vector(m?.pose), odom_pose: vector(m?.odom_pose), map_odom: vector(m?.map_odom),
      ...(m?.pivot_clearance ? {pivot_clearance:{
        ...numbers(m.pivot_clearance,'id ticket radius poseMs scanId gridAgeMs'),
        center:vector(m.pivot_clearance.center,2)}} : {}),
      ...(m?.raw_odom_pose ? {raw_odom_pose:vector(m.raw_odom_pose),travel_bias:m.travel_bias} : {}),
      home: vector(m?.home)},
    // The lidar SDK's maximum scan size is 8192 nodes.
    lidar: {...numbers(l, 'id stamp period count nearest timed scan_ticket'), scan_odom:vector(l?.scan_odom),
      points: l?.points?.slice(0, 8192).map(p => vector(p))},
    ultrasonic, ultrasonic_stop: text(data?.ultrasonic_stop),
  }]) + '\n';
}

async function directory(name, mask) {
  try { await fs.mkdir(name, {mode: 0o700}); }
  catch (e) { if (e.code !== 'EEXIST') throw e; }
  const st = await fs.lstat(name);
  if (!st.isDirectory() || st.uid !== process.getuid() || (st.mode & mask)) throw Error('Unsafe trace directory');
}

async function rotate(cacheDir) {
  const dir = path.join(cacheDir, 'demobot-routes');
  await directory(cacheDir, 0o022);
  await directory(dir, 0o077);
  const file = n => path.join(dir, 'route-' + n + '.jsonl');
  const existing = [];
  for (let i = 0; i < FILES; i++) {
    let st;
    try { st = await fs.lstat(file(i)); }
    catch (e) { if (e.code === 'ENOENT') continue; throw e; }
    if (!st.isFile() || st.uid !== process.getuid() || st.nlink !== 1 || (st.mode & 0o077))
      throw Error('Unsafe trace file');
    existing.push(i);
  }
  for (const i of existing.reverse()) {
    if (i < FILES - 1) await fs.rename(file(i), file(i + 1));
  }
  return fs.open(file(0), constants.O_WRONLY | constants.O_CREAT | constants.O_EXCL | constants.O_NOFOLLOW, 0o600);
}

// Only the writer formats JSON, opens files or waits for storage. The producer
// owns the original timestamp, sequence and a bounded number of cloned inputs.
const {Worker, isMainThread, parentPort, workerData} = require('node:worker_threads');

function writer({cacheDir, maxBytes}) {
  if (process.platform === 'linux') {
    // Linux nice applies to the calling thread. Leave the controller alone.
    try { os.setPriority(0, Math.max(6, os.getPriority(0))); } catch {}
  }
  let handle, size = 0, skipped = 0, scan, pending = Promise.resolve();
  async function release() {
    if (handle) await handle.close();
    handle = null;
  }
  async function append(message) {
    const {data,state,meta,seq,dropped,stamp,repeat} = message;
    const l = data?.lidar;
    if (repeat) {
      if (!scan || scan.id !== l.id || scan.stamp !== l.stamp || scan.points.length !== l.count) {
        skipped++;
        return;
      }
      l.points = scan.points;
    } else {
      scan = Array.isArray(l?.points) ? l : null;
    }
    let line;
    try { line = record(data, state, meta, seq, dropped + skipped, stamp); }
    catch { skipped++; return; }
    const bytes = Buffer.byteLength(line);
    if (bytes > maxBytes || bytes > MAX_BUFFER) { skipped++; return; }
    if (!handle || size + bytes > maxBytes) {
      await release();
      handle = await rotate(cacheDir);
      size = 0;
    }
    await handle.writeFile(line);
    size += bytes;
  }
  let failed = false;
  parentPort.on('message', message => {
    pending = pending.then(async () => {
      if (failed) return;
      if (!message) {
        await release();
        parentPort.close();
      } else {
        await append(message);
        parentPort.postMessage(message.cost);
      }
    }).catch(async () => {
      // Diagnostics are best effort. A full disk or unsafe trace directory
      // closes this worker without failing the route or retrying writes.
      failed = true;
      parentPort.close();
      await release().catch(() => {});
    });
  });
}

function createRouteTrace({cacheDir = path.join(os.homedir(), '.cache'), maxBytes = 16 * 1024 * 1024} = {}) {
  let worker, done, lastScan, queued = 0, buffered = 0, seq = 0, dropped = 0, closed = false;
  try {
    worker = new Worker(__filename, {workerData:{cacheDir,maxBytes}});
    worker.on('message', cost => { queued--; buffered -= cost; });
    worker.on('error', () => { closed = true; });
    done = new Promise(resolve => worker.once('exit', () => { closed = true; resolve(); }));
  } catch { closed = true; }
  let lastWindow;
  function sample(data, state, meta = {}, grid) {
    if (closed) return;
    seq++;
    const l = data?.lidar, points = l?.points;
    // Only the validated scan cache shares an immutable array across ticks.
    // Re-send the full sweep after any dropped record.
    const repeat = Boolean(meta.snapshotReused && lastScan && points === lastScan &&
                           points.length === l.count);
    const capture = !!grid && state.passageCheck && meta.motion==='holding';
    if (!capture) lastWindow=undefined;
    const needWindow=capture && lastWindow!==grid;
    const cost = 8192 + (needWindow ? 65536 : 0) + (repeat ? 0 : (points?.length || 0) * 48);
    if (queued >= MAX_PENDING || cost + buffered > MAX_BUFFER) {
      lastScan = null;
      dropped++;
      return;
    }
    try {
      // Exclude large occupancy grids, private drive fields and planner paths.
      const drive = data.drive, frame=data.mapping?.floor;
      const floor=frame?.motion?.ready && Array.isArray(frame.motion.tracks) ?
        {...numbers(frame,'scanId stampMs'),motion:{ready:true,tracks:frame.motion.tracks.slice(0,8)}} : undefined;
      const packet = {
        clock_ms:data.clock_ms, ros:{online:data.ros?.online}, load:data.load,
        drive:drive && traceDrive(drive, drive.rpm),
        mapping:{...data.mapping, floor},
        lidar:repeat ? {...l, points:undefined} : l,
        ultrasonic:data.ultrasonic, ultrasonic_stop:data.ultrasonic_stop,
      };
      if (grid) meta={...meta,gridCrc:grid.crc,...(needWindow ? {floorWindow:localWindow(grid,state.pose)} : {})};
      worker.postMessage({data:packet,state:{...state,legs:state.legs?.slice(0,1).map(leg => leg.slice(0,2))},
                          meta,seq,dropped,stamp:Date.now(),repeat,cost});
      if (needWindow) lastWindow=grid;
      queued++;
      buffered += cost;
      lastScan = points;
    } catch { lastScan = null; dropped++; }
  }
  function close() {
    if (!closed) {
      closed = true;
      worker.postMessage(null);
    }
    return done || Promise.resolve();
  }
  return {sample,close};
}

if (!isMainThread && require.main === module) writer(workerData);
module.exports = {createRouteTrace};
