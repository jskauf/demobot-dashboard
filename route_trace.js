'use strict';

// The onboard runner already has both inputs to each decision. Keep them
// together in the [controller, telemetry] format used for offline replays.
const fs = require('node:fs/promises');
const {constants} = require('node:fs');
const os = require('node:os');
const path = require('node:path');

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

function record(data, state, meta, seq, dropped) {
  // Never serialize the raw drive, route, or configuration objects. They
  // also contain the private control lease, operator ID and PIN.
  const m = data?.mapping, d = data?.drive, l = data?.lidar;
  const gridId = meta.gridId ?? state.mapId;
  const status = {
    seq, dropped, time_ms: Date.now(),
    ...numbers(state, 'running nextGoal level loopToStart scanId mapId scanAgeMs planAgeMs poseAgeMs poseStampMs poseReceiptAgeMs poseEmittedMs mapOdomStampMs odomStampMs odomWheelSampleId odomWheelStampMs rpmSampleId rpmStampMs rpmAgeMs'),
    ...numbers(state, 'correctionAngle'),
    requestedMapId: Number.isSafeInteger(m?.id) ? m.id : null,
    ...numbers(meta, 'controlIntervals controlMaxUs controlMisses50ms snapshotWriteReturnUs commandWriteReturnUs'),
    ...numbers(meta, 'schedulerDueUs schedulerStartUs previousWorkUs skippedSlots'),
    ...numbers(meta, 'snapshotSampleLockUs commandSampleLockUs snapshotFirstUs snapshotHandlerCpuUs snapshotPriorWriteUs commandFirstUs commandHandlerCpuUs commandPriorWriteUs'),
    ...numbers(meta, 'motorSendUs motorReadyUs motorReplyUs motorDecodedUs driveTicks driveSkippedSlots'),
    ...numbers(data?.load, 'cpuBusyPct cpuPeakCorePct cpuSupervisorPct cpuSampleMs cpuWindowMs channelTid channelRunqueueUs'),
    ...numbers(meta, 'tickStartUs previousTraceUs previousPublishUs previousEndUs gridRequestedId gridRequestedUs gridAcceptedUs planGridId planRequestedUs planAcceptedUs'),
    ...numbers(meta, 'snapshotEnqueuedUs snapshotWriteUs snapshotReceivedUs snapshotReadyUs snapshotReplyUs snapshotResumeUs snapshotOutsideUs snapshotReused snapshotBytes'),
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
    drive: {...numbers(d, 'online armed fault estop volts level rpm_stamp_ms rpm_sample_id status_received_ms'), rpm: status.rpm},
    mapping: {...numbers(m, 'id trajectory_id wheels_online pose_stamp_ms pose_received_ms pose_emitted_ms map_odom_stamp_ms odom_stamp_ms wheel_sample_id wheel_stamp_ms home_ticket'),
      reset: numbers(m?.reset, 'ticket pending'), pose: vector(m?.pose), odom_pose: vector(m?.odom_pose), map_odom: vector(m?.map_odom),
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

function createRouteTrace({cacheDir = path.join(os.homedir(), '.cache'), maxBytes = 16 * 1024 * 1024} = {}) {
  let pending = Promise.resolve(), handle, size = 0, queued = 0, buffered = 0;
  let seq = 0, dropped = 0, failed = false, closed = false;
  async function release() {
    if (handle) await handle.close().catch(() => {});
    handle = null;
  }
  function sample(data, state, meta = {}) {
    if (failed || closed) return;
    seq++;
    // At most one async write in flight. Never wait on a slow disk from a
    // drive tick. Sequence gaps and dropped counts make overload visible.
    if (queued >= MAX_PENDING || buffered >= MAX_BUFFER) { dropped++; return; }
    let line;
    try { line = record(data, state, meta, seq, dropped); }
    catch { dropped++; return; }
    const bytes = Buffer.byteLength(line);
    if (bytes > maxBytes || buffered + bytes > MAX_BUFFER) { dropped++; return; }
    queued++;
    buffered += bytes;
    pending = pending.then(async () => {
      try {
        if (failed) return;
        if (!handle || size + bytes > maxBytes) {
          await release();
          handle = await rotate(cacheDir);
          size = 0;
        }
        await handle.writeFile(line);
        size += bytes;
      } catch {
        failed = true;
        await release();
      } finally {
        queued--;
        buffered -= bytes;
      }
    });
  }
  function close() {
    if (!closed) { closed = true; pending = pending.then(release); }
    return pending;
  }
  return {sample, close};
}

module.exports = {createRouteTrace};
