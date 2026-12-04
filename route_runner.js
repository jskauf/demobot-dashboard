'use strict';

const { Worker, isMainThread, parentPort } = require('node:worker_threads');
const { execFileSync } = require('node:child_process');
const readline = require('node:readline');
const { createWaypointPlanner, createRouteController, gridFromPixels } = require('./web/map.js');

// The only drive endpoint used here is the dashboard's guarded local command path.
const dashboard = new URL(process.env.BOTBOX_DASHBOARD_URL || 'http://127.0.0.1:8090');
if (dashboard.protocol !== 'http:' || dashboard.hostname !== '127.0.0.1') {
  throw new Error('Waypoint executor requires the loopback dashboard');
}

async function readJSON(path, timeout = 500) {
  const response = await fetch(new URL(path, dashboard), {signal: AbortSignal.timeout(timeout)});
  if (!response.ok) throw new Error('Dashboard returned ' + response.status);
  return response.json();
}

async function plannerThread() {
  const planner = createWaypointPlanner();
  let loadedId = null;
  parentPort.on('message', async ({type, request}) => {
    try {
      if (type === 'grid') {
        const tile = await readJSON('/api/map', 1500);
        if (!Number.isInteger(tile.width) || !Number.isInteger(tile.height) ||
            Math.min(tile.width, tile.height) < 1 || Math.max(tile.width, tile.height) > 2048) {
          throw new Error('Invalid occupancy grid dimensions');
        }
        // PIL decodes the same lossless palette PNG used by the live map.
        const decode = [
          'import io, sys',
          'from PIL import Image',
          'im = Image.open(io.BytesIO(sys.stdin.buffer.read()))',
          'assert im.size == (int(sys.argv[1]), int(sys.argv[2]))',
          'sys.stdout.buffer.write(im.convert("RGB").getchannel("R").tobytes())',
        ].join('\n');
        const pixels = execFileSync('python3', ['-c', decode, String(tile.width), String(tile.height)], {
          input: Buffer.from(tile.png, 'base64'), maxBuffer: tile.width * tile.height + 8192, timeout: 2000,
        });
        const grid = gridFromPixels(pixels, tile.width, tile.height, tile, 1);
        planner.prepare(grid);
        loadedId = tile.id;
        // The controller compares known-free cells around the current leg when a grid arrives.
        const free = grid.free.slice();
        parentPort.postMessage({type, id: loadedId, grid: {width: grid.width, height: grid.height,
          origin: grid.origin, step: grid.step, free}}, [free.buffer]);
      } else if (type === 'plan' && loadedId === request.mapId) {
        const result = planner.plan(request);
        parentPort.postMessage({type, result: {...result, generation: request.generation, mapId: request.mapId}});
      }
    } catch (error) {
      parentPort.postMessage({type: 'error', reason: 'Waypoint ' + type + ' unavailable: ' + error.message});
    }
  });
}

function run() {
  const input = readline.createInterface({input: process.stdin, terminal: false});
  const planner = new Worker(__filename);
  let route = null;
  let controller = null;
  let geometry = null;
  let latest = null;
  let gridId = null;
  let loadingGrid = false;
  let gridMismatchAt = null;
  let lastHealthy = performance.now();
  let lastDrive = null;
  let cyclePending = false;
  let finishing = null;
  let lastState = '';
  let lastReport = 0;
  let inFlight = Promise.resolve();
  let timer;

  function publish(state) {
    const serialized = JSON.stringify(state);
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

  async function send(v, w) {
    const response = await fetch(new URL('/api/drive/cmd', dashboard), {
      method: 'POST',
      headers: {'Content-Type': 'application/json', 'X-DemoBot-Drive': '1',
        'X-DemoBot-Route': route.routeToken, Origin: dashboard.origin},
      body: JSON.stringify({id: route.id, pin: route.pin || '', v, w, time_ms: Date.now()}),
      signal: AbortSignal.timeout(650),
    });
    const result = await response.json();
    if (!response.ok) throw new Error(result.error || 'Drive command rejected');
    if (result.mine === false) throw new Error('Another controller has the drive');
    if ((v || w) && (!result.armed || !result.online || result.fault || result.estop)) throw new Error('Motor controls unavailable');
    return result;
  }

  async function finish(reason) {
    if (finishing !== null) return;
    finishing = reason || 'Route stopped';
    clearInterval(timer);
    controller?.stop(finishing);
    // Wait for any previous write before zero. The motor service also expires
    // commands independently if this process or the dashboard exits abruptly.
    try { await inFlight; } catch {}
    if (lastDrive !== null) {
      try { await send(0, 0); }
      catch (error) { finishing += ' · ' + error.message; }
    }
    await planner.terminate();
    publish(status(false, finishing));
    input.close();
    process.stdin.destroy();
  }

  function requestGrid() {
    if (loadingGrid || !latest?.mapping?.id || latest.mapping.id === gridId) return;
    loadingGrid = true;
    if (gridMismatchAt === null) gridMismatchAt = performance.now();
    planner.postMessage({type: 'grid'});
  }

  planner.on('message', message => {
    if (finishing !== null) return;
    if (message.type === 'error') {
      void finish(message.reason);
      return;
    }
    if (message.type === 'grid') {
      gridId = message.id;
      gridMismatchAt = null;
      loadingGrid = false;
      controller.setGridId(gridId, message.grid);
    } else {
      controller.acceptPlan(message.result);
    }
  });
  planner.on('error', error => void finish('Planner unavailable · ' + error.message));
  planner.on('exit', () => {
    if (finishing === null) void finish('Planner exited');
  });

  async function driveTick() {
    if (cyclePending || finishing !== null) return;
    cyclePending = true;
    try {
      let issue = '';
      try {
        latest = await readJSON('/api/telemetry', 260);
        if (finishing !== null) return;
        if (!latest.drive?.online || !latest.drive.armed || latest.drive.estop || latest.drive.fault ||
            latest.drive.level !== route.level) {
          const reason = latest.drive?.estop ? 'E-stop active' : latest.drive?.fault ? 'Motor fault'
            : latest.drive && latest.drive.level !== route.level ? 'Drive speed changed' : 'Drive controls unavailable';
          void finish(reason);
          return;
        }
        if (latest.mapping?.reset?.pending) {
          void finish('Map reset');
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
      const requested = controller.command();
      const command = issue ? [0, 0] : requested;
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
      if (command.some(Boolean) || lastDrive?.some(Boolean)) {
        lastDrive = command;
        inFlight = send(...command);
        await inFlight;
      }
      if (finishing === null) {
        const motion = command[0] ? 'driving' : command[1] ? 'turning' : 'holding';
        publish({...state, reason: issue ? 'Holding · ' + issue : state.reason,
          motion, velocity: command, rpm: latest?.drive?.rpm || null});
      }
    } catch (error) {
      void finish('Route stopped · ' + error.message);
    } finally {
      cyclePending = false;
    }
  }

  async function start(parameters) {
    if (route || finishing !== null) return;
    route = parameters;
    publish(status(true, 'Starting onboard planner'));
    try {
      geometry = await readJSON('/api/layout', 1000);
      latest = await readJSON('/api/telemetry', 500);
      if (finishing !== null) return;
      if (!latest.drive?.online || !latest.drive.armed || latest.drive.estop || latest.drive.fault ||
          latest.drive.level !== route.level || ![0, 1, 2].includes(route.level)) {
        throw new Error('Drive is unavailable for this speed');
      }
      if (!latest.mapping?.pose || !latest.mapping.id || latest.mapping.reset?.pending) throw new Error('Map pose unavailable');
      controller = createRouteController({
        now: () => performance.now(), wallClock: () => Date.now(),
        requestPlan: request => planner.postMessage({type: 'plan', request}),
      });
      controller.update(latest, geometry);
      controller.start(route);
      lastHealthy = performance.now();
      requestGrid();
      timer = setInterval(driveTick, 80);
      void driveTick();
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

if (isMainThread) run();
else void plannerThread();
