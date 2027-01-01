'use strict';

const { Worker, isMainThread, parentPort, workerData } = require('node:worker_threads');
const { gridHeader, decodeGrid } = require('./route_grid.js');
const { createRouteTrace } = require('./route_trace.js');
const readline = require('node:readline');
const { createWaypointPlanner, createRouteController } = require('./web/map.js');
const runtimeInitMs = Math.round(process.uptime()*1000);

// In production all transfers are local IPC. Separate sockets keep grid
// delivery off the control channel. No HTTP retry if a local request fails.
const {RouteLink,monoUs,DecisionReader} = require('./route_link.js');
const controlPath = process.env.BOTBOX_CONTROL_SOCKET;
const link = controlPath && new RouteLink(controlPath);
const auxiliary = controlPath && new RouteLink(controlPath);
// Standalone HTTP fixtures use a loopback-only test service.
const dashboard = new URL(process.env.BOTBOX_DASHBOARD_URL || 'http://127.0.0.1:8090');
if (dashboard.protocol !== 'http:' || dashboard.hostname !== '127.0.0.1') {
  throw new Error('Waypoint executor requires the loopback dashboard');
}

async function readJSON(path, timeout = 500, stamps) {
  if (link) {
    if (path === '/api/layout') return new RouteLink(controlPath).call('layout', {}, timeout);
    if (path === '/api/telemetry') return link.call('snapshot', {}, timeout, stamps);
    throw Error('Unknown control operation');
  }
  // The local server writes HTTP/1.1 headers and body separately. Closing
  // each loopback connection avoids a delayed ACK on the next short reply.
  const response = await fetch(new URL(path, dashboard), {
    headers: {Connection: 'close', 'Accept-Encoding': 'identity', 'X-BotBox-Runner':'1'},
    signal: AbortSignal.timeout(timeout), redirect:'error',
  });
  if (!response.ok) throw new Error('Dashboard returned ' + response.status);
  return response.json();
}

async function readGrid(warm=false) {
  if (link) return (warm ? new RouteLink(controlPath) : auxiliary).call('grid', {}, 1500);
  const response = await fetch(new URL('/api/route/grid', dashboard), {
    headers: {Connection:'close', 'Accept-Encoding':'identity', 'X-BotBox-Grid':'1'},
    signal: AbortSignal.timeout(1500), redirect:'error',
  });
  const length = Number(response.headers.get('Content-Length'));
  if (response.status !== 200 || response.headers.get('Content-Type') !== 'application/octet-stream' ||
      response.headers.has('Content-Encoding') || !Number.isSafeInteger(length) || length < 6 || length > 2_000_000) {
    await response.body?.cancel();
    throw Error('Invalid grid response');
  }
  const packet = Buffer.from(await response.arrayBuffer());
  if (packet.length !== length) throw Error('Incomplete grid');
  return packet;
}

// Spoken distances specify one exact endpoint. The normal waypoint planner
// can substitute a nearby goal or detour, neither of which is a voice request.
function voicePlanIssue(route, result) {
  if (!route.voiceMove) return '';
  const leg = result.legs?.[0], target = route.goals[0];
  if (result.error || result.adjusted?.length || result.legs?.length !== 1 ||
      leg?.length !== 1 || result.straight?.[0] !== true ||
      leg[0]?.[0] !== target[0] || leg[0]?.[1] !== target[1])
    return result.error || 'Voice move stopped · no clear direct path';
  return '';
}

function voiceMoveIssue(route, sample, lastMotion, now) {
  if (!route.voiceMove) return '';
  const m = sample.mapping, d = sample.drive, origin = route.startPose, target = route.goals[0];
  if (!d || d.level !== 0 || d.follow_active || !route.voiceArm || d.web_arm_session !== route.voiceArm ||
      (d.driver && d.driver !== 'web:' + route.id) ||
      !Number.isFinite(d.rpm_stamp_ms) || d.rpm_stamp_ms > now || now - d.rpm_stamp_ms > 750)
    return 'Voice move stopped · drive authorization changed';
  if (!m?.pose?.every(Number.isFinite) || m.pose.length !== 3 || m.reset?.ticket !== route.voiceTicket ||
      m.reset.pending || !m.wheels_online || !m.id)
    return 'Voice move stopped · map changed';
  const distance = Math.hypot(target[0] - origin[0], target[1] - origin[1]);
  const age = now - route.voiceIssuedMs;
  // Do not queue a delayed launch, or resume a blocked move minutes later.
  if (!Number.isFinite(age) || age < 0 || age > 20000 + 16000*distance ||
      (lastMotion === null ? age > 2500 : now - lastMotion > 2400))
    return 'Voice move expired';
  const dx = m.pose[0] - origin[0], dy = m.pose[1] - origin[1];
  const dh = m.pose[2] - origin[2];
  if (lastMotion === null && (Math.hypot(dx, dy) > .035 ||
      Math.abs(Math.atan2(Math.sin(dh), Math.cos(dh))) > .04 ||
      d.rpm?.length !== 2 || d.rpm.some(v => v !== 0)))
    return 'Voice move stopped · start position changed';
  return '';
}

async function plannerThread() {
  const planner = createWaypointPlanner();
  const revision = workerData?.revision;
  let loadedId = null, cached = null, activated = false;
  parentPort.on('message', async ({type, request}) => {
    try {
      if (type === 'warm') {
        const packet = await readGrid(true);
        if (activated) return;
        const tile = gridHeader(packet);
        const obsolete = () => revision && Atomics.load(revision, 0) > BigInt(tile.id);
        if (obsolete()) return;
        const grid = decodeGrid(tile, obsolete);
        if (!grid || obsolete()) return;
        planner.prepare(grid);
        cached = {packet, grid};
      } else if (type === 'grid') {
        activated = true;
        const packet = await readGrid();
        const tile = gridHeader(packet);
        if (tile.instance !== request.instance || tile.ticket !== request.ticket ||
            !Number.isSafeInteger(request.id) || request.id <= 0 || tile.id < request.id)
          throw Error('Map reset or revision changed');
        // Telemetry can advance while the socket read is outstanding. Only
        // consume the exact revision it now names, within the same ticket.
        const obsolete = () => revision ? Atomics.load(revision, 0) !== BigInt(tile.id) : tile.id !== request.id;
        const discard = () => parentPort.postMessage({type:'superseded'});
        if (obsolete()) return discard();
        // A new read must match every byte of the prewarmed snapshot,
        // including the instance, reset, revision, geometry and cell data.
        const started = performance.now();
        const gridCacheHit = Boolean(cached?.packet.equals(packet));
        const grid = gridCacheHit ? cached.grid : decodeGrid(tile, obsolete);
        cached = null;
        if (!grid || obsolete()) return discard();
        const gridBuildMs = Math.round(performance.now() - started);
        // Send the verified cells immediately. This worker finishes the cost
        // grid synchronously before it can process a plan for this revision.
        // The controller compares known-free cells around the current leg when a grid arrives.
        const free = grid.free.slice(), single = grid.single?.slice(), edges = grid.edges?.slice();
        parentPort.postMessage({type, id: tile.id, ticket:tile.ticket, gridCacheHit, gridBuildMs,
          grid: {width: grid.width, height: grid.height, crc:packet.readUInt32BE(0),
          origin: grid.origin, step: grid.step, free, single, edges}},
          [free,single,edges].filter(Boolean).map(a=>a.buffer));
        if (!gridCacheHit) planner.prepare(grid);
        loadedId = tile.id;
      } else if (type === 'plan' && loadedId === request.mapId) {
        const result = planner.plan(request);
        parentPort.postMessage({type, result: {...result, generation: request.generation, mapId: request.mapId}});
      }
    } catch (error) {
      if (type === 'warm') return; // A real request must still pass every check.
      parentPort.postMessage({type: 'error', reason: 'Waypoint ' + type + ' unavailable: ' + error.message});
    }
  });
}

// Retain nearby obstacles across a route stop. The local file can only add
// measured obstacles to a new plan. Never restore commands, goals or owners.
const fs = require('node:fs');
const cacheFile = require('node:path').join(require('node:os').homedir(),'.cache','demobot-last-returns.json');
function previousReturns(latest) {
  if (!fs.existsSync(cacheFile)) return [];
  const saved = JSON.parse(fs.readFileSync(cacheFile,'utf8'));
  const m=latest.mapping;
  if (saved.ticket !== m.reset?.ticket || saved.map !== m.id ||
      latest.clock_ms < saved.at || latest.clock_ms-saved.at > 180000 ||
      !m.odom_pose || !saved.odom || Math.hypot(m.odom_pose[0]-saved.odom[0],m.odom_pose[1]-saved.odom[1]) > .06 ||
      Math.abs(m.odom_pose[2]-saved.odom[2]) > .08) return [];
  if (!Array.isArray(saved.hits) || saved.hits.length>256 ||
      !saved.hits.every(p=>Array.isArray(p) && p.length===2 && p.every(Number.isFinite)))
    throw new Error('Invalid previous obstacle readings');
  return saved.hits;
}
// Waypoints and Home share the motor service's nominal cadence. Short
// spoken distance moves retain their separately tested ramp timing.
const WAYPOINT_HZ = 40, VOICE_MOVE_HZ = 20;
const WAYPOINT_RECOVERY_US = 2000;

// Reuse the running waypoint worker and its original arm lease. No timer
// may initiate a return from rest. A new scan and wheel pair must be
// acquired after the brake, even if an earlier sample already read zero.
function batteryBrake(route, sample, brake, now, gridId, controller) {
  const d = sample.drive, m = sample.mapping, target = route.batteryTarget;
  const state = d.battery?.state;
  if (state === 'critical' || state === 'stale' || state === 'unknown')
    throw Error('Battery protection');
  if (state !== 'reserve') {
    if (brake) throw Error('Battery return authorization changed');
    return null;
  }
  if (!target || route.voiceMove || route.level !== 0 || !d.battery.auto_return ||
      !d.armed || d.estop || d.fault || d.follow_active ||
      m?.home_ticket !== target.ticket || m.reset?.ticket !== target.ticket ||
      m.reset.pending !== false || m.home?.length !== 2 ||
      m.home.some((v, i) => v !== target.home[i])) throw Error('Battery reserve · return unavailable');
  if (!brake) return {at: now, sent: false, ready: false};
  if (brake.ready) return brake;
  if (now - brake.at > 2250) throw Error('Battery reserve · unable to verify stop');
  const stamp = d.rpm_stamp_ms;
  if (!brake.sent || !Number.isFinite(stamp) || stamp <= brake.sent ||
      now - stamp > 250 || stamp > now + 20 || d.rpm?.length !== 2 ||
      !d.rpm.every(v => v === 0) || (d.odom_rpm && !d.odom_rpm.every(v => v === 0))) {
    brake.still = null;
    return brake;
  }
  brake.still ??= stamp;
  const scan = sample.lidar;
  if (stamp - brake.still < 80 || !scan?.timed || !(scan.period >= .06 && scan.period <= .14) ||
      !(scan.stamp * 1000 - scan.period * 500 > brake.still) ||
      m.id !== gridId || m.pose_stamp_ms !== m.odom_stamp_ms) return brake;
  controller.returnHome(target.home);
  brake.ready = true;
  return brake;
}

// One observation and command at a time. Charge all work (including the
// acknowledgement and publication) to this interval. A late cycle gets one
// fresh read after yielding to I/O, never a queue of missed timer ticks.
function createDriveScheduler(tick, {
  now, delay = setTimeout, cancelDelay = clearTimeout,
  defer = setImmediate, cancelDefer = clearImmediate,
} = {}) {
  // Use the same monotonic epoch as the socket and trace stamps. Test clocks
  // and the first argument to tick are in milliseconds.
  const clockUs = now ? () => Math.round(now()*1000) : monoUs;
  let periodUs = null, recoveryUs, deadline, previousWorkUs;
  let stopped = false, cancel = null;
  function schedule(due) {
    if (stopped) return;
    const left = due - clockUs();
    if (left > 0) {
      const timer = delay(() => runOnce(due), Math.ceil(left/1000));
      cancel = () => cancelDelay(timer);
    } else {
      const wake = defer(() => runOnce(due));
      cancel = () => cancelDefer(wake);
    }
  }
  async function runOnce(due) {
    cancel = null;
    if (stopped) return;
    const at = clockUs();
    // Node may wake a fractional millisecond early.
    if (due !== undefined && at < due) return schedule(due);
    deadline ??= at;
    const skippedSlots = Math.floor((at-deadline)/periodUs);
    // Keep the waypoint clock anchored through ordinary timer jitter. After
    // a slow reply or a missed slot, discard the debt and start fresh. Voice
    // moves always keep their original start-relative ramp.
    if (!recoveryUs || previousWorkUs >= periodUs || skippedSlots) deadline = at;
    await tick(at/1000, {schedulerDueUs:due ?? at, schedulerStartUs:at, previousWorkUs, skippedSlots});
    previousWorkUs = clockUs()-at;
    deadline += periodUs;
    schedule(Math.max(deadline, at + periodUs - recoveryUs));
  }
  return {
    start({voiceMove = false} = {}) {
      if (periodUs !== null || stopped) return;
      periodUs = 1e6 / (voiceMove ? VOICE_MOVE_HZ : WAYPOINT_HZ);
      recoveryUs = voiceMove ? 0 : WAYPOINT_RECOVERY_US;
      return runOnce();
    },
    stop() {
      stopped = true;
      cancel?.();
      cancel = null;
    },
  };
}

// Count exact, consecutive decision starts even when local trace writes drop.
// This is independent of timer debt, reporting rate and motor refresh slots.
function waypointIntervals() {
  let previous, intervals = 0, maximum = 0, misses = 0;
  return (at, timing) => {
    if (previous !== undefined) {
      const us = at - previous;
      intervals++;
      if (us >= 50000) misses++;
      maximum = Math.max(maximum, us);
      timing.controlIntervals = intervals;
      timing.controlMaxUs = maximum;
      timing.controlMisses50ms = misses;
    }
    previous = at;
  };
}

function run() {
  const input = readline.createInterface({input: process.stdin, terminal: false});
  const workerStarted = performance.now();
  // One worker per route/reset. Preserve the full safe integer ID range.
  const revision = new BigInt64Array(new SharedArrayBuffer(BigInt64Array.BYTES_PER_ELEMENT));
  const planner = new Worker(__filename, {workerData:{revision}});
  const timing = {runtimeInitMs};
  const countInterval = waypointIntervals();
  planner.once('online', () => { timing.workerInitMs = Math.round(performance.now()-workerStarted); });
  if (process.argv.includes('--standby')) {
    planner.postMessage({type:'warm'});
    // Initialize the HTTP runtime too. Never retain layout or telemetry.
    void readJSON('/api/layout', 1000).catch(() => {});
  }
  let route = null;
  let controller = null;
  let geometry = null;
  let latest = null;
  let gridId = null, traceGrid = null;
  let resetTicket = null;
  let loadingGrid = false;
  let gridMismatchAt = null;
  let lastHealthy = performance.now();
  let lastDrive = null;
  let lastVoiceMotion = null;
  let brake = null;
  const scheduler = createDriveScheduler((_, stamps) => driveTick(performance.now(), stamps));
  let finishing = null;
  let lastState = '';
  let lastReport = 0;
  let lastTransition;
  let occupancyKey;
  let inFlight = Promise.resolve();
  let previousTick = null, gridLoadMs = null;
  let lastOutput, planSent, planTiming, exitDecision;
  const gridTiming = {};
  const trace = createRouteTrace();
  const fd = Number(process.env.BOTBOX_DECISION_FD);
  const reader = link && Number.isSafeInteger(fd) && fd >= 3 ? new DecisionReader(fd) : null;

  function publish(state) {
    // Keep the command cadence independent of the 20 Hz display. Transitions,
    // including holds, failures and the terminal record, always go immediately.
    const transition = [state.motion,state.reason,state.nextGoal].join('/');
    if (state.running && transition === lastTransition && performance.now()-lastReport < 50) return;
    lastTransition = transition;
    // Send geometry once per observation over the private supervisor pipe.
    // The controller state and the route trace never contain this payload.
    const key = state.running && controller && latest ?
      [resetTicket,latest.mapping?.id,gridId,latest.lidar?.id].join('/') : null;
    let occupancy;
    if (key !== occupancyKey) {
      occupancy = key ? controller.occupancy?.() ?? null : null;
      occupancyKey = key;
    }
    const serialized = JSON.stringify({...state, ...timing, occupancy});
    if (lastState === serialized && performance.now() - lastReport < 1000) return;
    lastState = serialized;
    lastReport = performance.now();
    process.stdout.write(serialized + '\n');
  }

  function status(running, reason) {
    return {...(controller?.status() || {
      nextGoal: route?.first || 0, legs: [], goals: route?.goals || [], startPose: route?.startPose || null,
      loopToStart: Boolean(route?.loopToStart),
    }), running, reason};
  }

  async function send(v, w, stamps, wallEpoch) {
    let result;
    if (link) {
      // finish() has already awaited the last command. A sensor read can
      // still own this connection. Send the final zero on its own channel
      // in that case, with the same supervisor ownership checks, once.
      const channel = finishing !== null && !v && !w && link.pending ?
        new RouteLink(controlPath) : link;
      result = await channel.call('command', {token:route.routeToken, id:route.id, v, w,
        ...(wallEpoch ? {wallEpoch} : {}),
        ...(brake?.ready ? {batteryHome:true} : {}),
        time_ms:Date.now(), ticket:resetTicket, level:route.level}, 650, stamps);
    } else {
      const response = await fetch(new URL('/api/drive/cmd', dashboard), {
        method: 'POST',
        headers: {Connection: 'close', 'Content-Type': 'application/json', 'X-DemoBot-Drive': '1',
          'X-DemoBot-Route': route.routeToken, Origin: dashboard.origin},
        body: JSON.stringify({id: route.id, pin: route.pin || '', v, w, time_ms: Date.now()}),
        signal: AbortSignal.timeout(650), redirect:'error',
      });
      result = await response.json();
      if (!response.ok) throw new Error(result.error || 'Drive command rejected');
    }
    if (result.mine === false) {
      if (result.armed === false) {
        // Shutdown still sends zero. A disarmed motor has no command owner.
        if (!v && !w && finishing !== null) return result;
        throw new Error('Drive disarmed');
      }
      throw new Error('Another controller has the drive');
    }
    if ((v || w) && (!result.armed || !result.online || result.fault || result.estop)) throw new Error('Motor controls unavailable');
    return result;
  }

  async function finish(reason) {
    if (finishing !== null) return;
    finishing = reason || 'Route stopped';
    scheduler.stop();
    controller?.stop(finishing);
    // Wait for any previous write before zero. The motor service also expires
    // commands independently if this process or the dashboard exits abruptly.
    try { await inFlight; } catch {}
    if (lastDrive !== null) {
      try { await send(0, 0); }
      catch (error) { finishing += ' · ' + error.message; }
    }
    if (latest?.mapping && controller) {
      const m=latest.mapping;
      try {
        fs.mkdirSync(require('node:path').dirname(cacheFile),{recursive:true,mode:0o700});
        fs.writeFileSync(cacheFile+'.tmp',JSON.stringify({at:latest.clock_ms,map:m.id,
          ticket:m.reset?.ticket,odom:m.odom_pose,hits:controller.nearbyReturns()}),{mode:0o600});
        fs.renameSync(cacheFile+'.tmp',cacheFile);
      } catch { process.stderr.write('Could not save nearby returns\n'); }
    }
    await planner.terminate();
    const ended = status(false, finishing);
    if (finishing==='Returned to start') ended.returnTicket=resetTicket;
    if (latest) trace.sample(latest, ended, {...timing, motion:'stopped', velocity:[0,0], gridId});
    void trace.close();
    if (route) publish(ended);
    input.close();
    process.stdin.destroy();
  }

  function requestGrid() {
    const id = latest?.mapping?.id;
    if (!Number.isSafeInteger(id) || id <= 0) return;
    Atomics.store(revision, 0, BigInt(id));
    if (loadingGrid || id === gridId) return;
    loadingGrid = true;
    gridTiming.gridRequestedId=latest.mapping.id;
    gridTiming.gridRequestedUs=monoUs();
    if (gridMismatchAt === null) gridMismatchAt = performance.now();
    planner.postMessage({type:'grid', request:{id:latest.mapping.id, ticket:resetTicket, instance:route.instance}});
  }

  planner.on('message', message => {
    if (finishing !== null) return;
    if (message.type === 'error') {
      void finish(message.reason);
      return;
    }
    if (message.type === 'superseded' || message.type === 'grid') {
      loadingGrid = false;
      // A newer pose revision may have arrived during decompression.
      // Do not restart the mismatch deadline while waiting for the next read.
      if (latest.mapping?.reset?.ticket !== resetTicket || latest.mapping.reset.pending) return;
      if (message.type === 'superseded' || message.id !== latest.mapping.id) {
        // Start immediately on an observed advance. If the server is ahead
        // of telemetry, wait for the next tick rather than busy-polling it.
        if (latest.mapping.id > gridTiming.gridRequestedId) requestGrid();
        return;
      }
      if (message.ticket !== resetTicket) return;
      gridLoadMs = gridMismatchAt === null ? null : Math.round(performance.now()-gridMismatchAt);
      timing.startToGridMs ??= Date.now()-route.startedMs;
      timing.gridCacheHit = message.gridCacheHit;
      timing.gridBuildMs = message.gridBuildMs;
      gridId = message.id;
      traceGrid = message.grid;
      gridTiming.gridAcceptedUs=monoUs();
      gridMismatchAt = null;
      controller.setGridId(gridId, message.grid);
    } else {
      const issue = voicePlanIssue(route, message.result);
      if (issue) {
        void finish(issue);
        return;
      }
      const accepted=controller.acceptPlan(message.result);
      if (message.result.exitSearch) {
        exitDecision={...message.result.exitSearch,accepted:accepted===true,receivedUs:monoUs()};
      }
      if (accepted) {
        planTiming={planRequestedUs:planSent,planAcceptedUs:monoUs(),planGridId:message.result.mapId};
      }
    }
  });
  planner.on('error', error => void finish('Planner unavailable · ' + error.message));
  planner.on('exit', () => {
    if (finishing === null) void finish('Planner exited');
  });

  async function driveTick(started, schedulerTiming) {
    if (finishing !== null) return;
    const tickMs = previousTick === null ? null : Math.round(started-previousTick);
    previousTick = started;
    let readMs = null;
    const stamps = {tickStartUs:monoUs(),...schedulerTiming,...lastOutput};
    if (!route.voiceMove) countInterval(stamps.tickStartUs, timing);
    try {
      let issue = '';
      try {
        latest = reader && !route.voiceMove ? await link.snapshot(reader, resetTicket, 260, stamps)
                                            : await readJSON('/api/telemetry', 260, stamps);
        stamps.snapshotResumeUs=monoUs();
        readMs = Math.round(performance.now()-started);
        if (finishing !== null) return;
        if (!latest.drive?.online || !latest.drive.armed || latest.drive.estop || latest.drive.fault ||
            latest.drive.level !== route.level) {
          const reason = latest.drive?.estop ? 'E-stop active' : latest.drive?.fault ? 'Motor fault'
            : latest.drive?.message === 'auto-stopped after standing still' ? 'Drive disarmed after standing still'
            : latest.drive && latest.drive.level !== route.level ? 'Drive speed changed' : 'Drive controls unavailable';
          void finish(reason);
          return;
        }
        if (latest.mapping?.reset?.pending || latest.mapping?.reset?.ticket !== resetTicket ||
            (latest.mapping.id && (!Number.isSafeInteger(latest.mapping.id) || latest.mapping.id < 0)) ||
            (gridId !== null && latest.mapping.id < gridId)) {
          void finish('Map reset');
          return;
        }
        const voiceIssue = voiceMoveIssue(route, latest, lastVoiceMotion, Date.now());
        if (voiceIssue) {
          void finish(voiceIssue);
          return;
        }
        controller.update(latest, geometry);
        requestGrid();
        if (gridMismatchAt !== null && performance.now() - gridMismatchAt > 1200) issue = 'occupancy grid delayed';
      } catch (error) {
        issue = 'telemetry unavailable';
      }
      if (finishing !== null) return;
      // Advance sensor freshness/recovery even on a failed HTTP read. We only
      // forward motion after both the transport and the controller are healthy.
      if (!issue) brake = batteryBrake(route, latest, brake, Date.now(), gridId, controller);
      const braking = brake && !brake.ready;
      const requested = braking ? [0, 0] : controller.command();
      let command = issue ? [0, 0] : requested;
      const state = controller.status();
      if (!state.running || !requested) {
        void finish(issue ? 'Route stopped · ' + issue : state.reason);
        return;
      }
      if (!issue) lastHealthy = performance.now();
      if (performance.now() - lastHealthy >= 2400) {
        void finish('Route stopped · ' + issue);
        return;
      }
      if (command.some(n => !Number.isFinite(n)) || Math.abs(command[0]) + Math.abs(command[1]) > 1.000001) {
        void finish('Invalid route command');
        return;
      }
      const decided = performance.now();
      const cycle = {...stamps,...gridTiming,...planTiming,tickMs, readMs, decisionMs:Math.round(decided-started), gridId, gridLoadMs,
        gridWaitMs:gridMismatchAt === null ? 0 : Math.round(decided-gridMismatchAt)};
      // Attach each worker decision once to the first resulting tick.
      if (exitDecision) { cycle.exitSearch=exitDecision; exitDecision=undefined; }
      if (command.some(Boolean) || lastDrive?.some(Boolean) || (braking && !brake.sent)) {
        if (route.voiceMove && command.some(Boolean)) lastVoiceMotion = Date.now();
        lastDrive = command;
        inFlight = send(...command,cycle,state.wallEpoch);
        const reply = await inFlight;
        if (braking) brake.sent = Date.now();
        if (reply.wallHeld) {
          lastDrive = command = [0,0];
          issue = 'checking position against live walls';
        }
        cycle.commandResumeUs=monoUs();
        if (link && reply.timing) Object.assign(cycle, reply.timing);
        if (command.some(Boolean)) timing.startToMotionMs ??= Date.now()-route.startedMs;
      }
      if (finishing === null) {
        const motion = command[0] ? 'driving' : command[1] ? 'turning' : 'holding';
        const reason = issue ? 'Holding · ' + issue : braking ? 'Low battery · braking before return' : state.reason;
        const beforeTrace=monoUs();
        trace.sample(latest, state, {...timing, ...cycle, sendMs:Math.round(performance.now()-decided),
          motion, reason, velocity:command},traceGrid);
        const beforePublish=monoUs();
        publish({...state, reason, motion, velocity: command, rpm: latest?.drive?.rpm || null});
        const done=monoUs();
        lastOutput={previousTraceUs:beforePublish-beforeTrace,previousPublishUs:done-beforePublish,previousEndUs:done};
      }
    } catch (error) {
      void finish('Route stopped · ' + error.message);
    }
  }

  async function start(parameters) {
    if (route || finishing !== null) return;
    route = parameters;
    timing.standby = route.standby;
    timing.startToRunnerMs = Date.now()-route.startedMs;
    publish(status(true, 'Starting onboard planner'));
    try {
      [geometry, latest] = await Promise.all([readJSON('/api/layout', 1000), readJSON('/api/telemetry', 500)]);
      if (finishing !== null) return;
      if (!latest.drive?.online || !latest.drive.armed || latest.drive.estop || latest.drive.fault ||
          latest.drive.level !== route.level || ![0, 1, 2].includes(route.level)) {
        throw new Error('Drive is unavailable for this speed');
      }
      resetTicket = latest.mapping?.reset?.ticket;
      if (!latest.mapping?.pose || !latest.mapping.id || latest.mapping.reset?.pending ||
          !Number.isSafeInteger(resetTicket) || resetTicket < 0) throw new Error('Map pose unavailable');
      controller = createRouteController({
        now: () => performance.now(), wallClock: () => Date.now(),
        requestPlan: request => {
          planSent=monoUs();
          planner.postMessage({type: 'plan', request});
        },
      });
      controller.update(latest, geometry);
      controller.start({...route,priorHits:previousReturns(latest)});
      lastHealthy = performance.now();
      requestGrid();
      // Repeated hardware samples keep their original freshness timestamps.
      void scheduler.start({voiceMove: route.voiceMove});
    } catch (error) {
      void finish('Route could not start · ' + error.message);
    }
  }

  input.on('line', line => {
    try {
      const packet = JSON.parse(line);
      if (packet.action === 'start') void start(packet);
      else if (packet.action === 'stop') void finish(packet.reason || 'Route stopped');
    } catch {
      void finish('Invalid route instruction');
    }
  });
  input.on('close', () => void finish('Route service disconnected'));
  for (const signal of ['SIGTERM', 'SIGINT']) process.on(signal, () => void finish('Route service stopping'));
}

if (!isMainThread) void plannerThread();
else if (require.main === module) run();
else module.exports = {voicePlanIssue, voiceMoveIssue, batteryBrake, createDriveScheduler, waypointIntervals};
