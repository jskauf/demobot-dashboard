'use strict';

// This script also runs as the map's planning worker.
function createWaypointPlanner() {
  let map;
  let clearance;
  function gridPoint(point) {
    const dx = point[0] - map.origin[0],
      dy = point[1] - map.origin[1];
    const c = Math.cos(map.origin[2]),
      s = Math.sin(map.origin[2]);
    return [(dx * c + dy * s) / map.step, (-dx * s + dy * c) / map.step];
  }
  function cell(point) {
    return gridPoint(point).map(Math.floor);
  }
  function world(index) {
    const x = ((index % map.width) + 0.5) * map.step,
      y = (Math.floor(index / map.width) + 0.5) * map.step;
    const c = Math.cos(map.origin[2]),
      s = Math.sin(map.origin[2]);
    return [map.origin[0] + c * x - s * y, map.origin[1] + s * x + c * y];
  }
  function prepare(input) {
    map = input;
    const { width: w, height: h, free } = map;
    clearance = new Float32Array(w * h);
    for (let y = 0; y < h; y++)
      for (let x = 0; x < w; x++) {
        const i = y * w + x;
        if (free[i] && x && y && x < w - 1 && y < h - 1)
          clearance[i] = Math.min(
            clearance[i - 1] + 1,
            clearance[i - w] + 1,
            clearance[i - w - 1] + Math.SQRT2,
            1e6,
          );
        // The other forward diagonal needs the preceding row to be complete.
        if (clearance[i]) clearance[i] = Math.min(clearance[i], clearance[i - w + 1] + Math.SQRT2);
      }
    for (let y = h - 2; y > 0; y--)
      for (let x = w - 2; x > 0; x--) {
        const i = y * w + x;
        clearance[i] = Math.min(
          clearance[i],
          clearance[i + 1] + 1,
          clearance[i + w] + 1,
          clearance[i + w + 1] + Math.SQRT2,
          clearance[i + w - 1] + Math.SQRT2,
        );
      }
  }
  function plan(request) {
    const { width: w, height: h, step } = map;
    const radius = request.radius / step;
    const open = Uint8Array.from(clearance, (d) => d > radius * 1.083 + 0.71);
    for (const obstacle of [...request.obstacles, ...(request.remembered || [])]) {
      const [cx, cy] = cell(obstacle);
      const inflation = Math.max(radius, (obstacle[2] || 0) / step) + 1;
      const r = Math.ceil(inflation);
      for (let y = Math.max(0, cy - r); y <= Math.min(h - 1, cy + r); y++)
        for (let x = Math.max(0, cx - r); x <= Math.min(w - 1, cx + r); x++)
          if ((x - cx) ** 2 + (y - cy) ** 2 <= inflation ** 2) open[y * w + x] = 0;
    }
    const index = ([x, y]) => (x >= 0 && x < w && y >= 0 && y < h ? y * w + x : -1);
    function visible(a, b) {
      let x = a % w,
        y = Math.floor(a / w);
      const dx = (b % w) - x,
        dy = Math.floor(b / w) - y,
        sx = Math.sign(dx),
        sy = Math.sign(dy);
      const nx = Math.abs(dx),
        ny = Math.abs(dy);
      let ix = 0,
        iy = 0;
      while (ix < nx || iy < ny) {
        const d = (1 + 2 * ix) * ny - (1 + 2 * iy) * nx;
        if (!d && (!open[y * w + x + sx] || !open[(y + sy) * w + x])) return false;
        if (d <= 0) {
          x += sx;
          ix++;
        }
        if (d >= 0) {
          y += sy;
          iy++;
        }
        if (!open[y * w + x]) return false;
      }
      return true;
    }
    let reachable;
    function search(start, goal) {
      if (visible(start, goal)) return [start, goal];
      const costs = new Float64Array(w * h).fill(Infinity),
        parent = new Int32Array(w * h).fill(-1);
      const closed = new Uint8Array(w * h),
        heap = [];
      const gx = goal % w,
        gy = Math.floor(goal / w);
      function push(i, score) {
        const item = [i, score];
        let n = heap.length;
        heap.push(item);
        while (n > 0) {
          const p = (n - 1) >> 1;
          if (heap[p][1] <= score) break;
          heap[n] = heap[p];
          n = p;
        }
        heap[n] = item;
      }
      function pop() {
        const i = heap[0][0],
          last = heap.pop();
        if (heap.length) {
          let n = 0;
          while (n * 2 + 1 < heap.length) {
            let child = n * 2 + 1;
            if (child + 1 < heap.length && heap[child + 1][1] < heap[child][1]) child++;
            if (last[1] <= heap[child][1]) break;
            heap[n] = heap[child];
            n = child;
          }
          heap[n] = last;
        }
        return i;
      }
      costs[start] = 0;
      push(start, 0);
      while (heap.length) {
        const i = pop();
        if (closed[i]) continue;
        if (i === goal) {
          const path = [i];
          while (path[path.length - 1] !== start) path.push(parent[path[path.length - 1]]);
          path.reverse();
          const corners = [start];
          let a = 0;
          while (a < path.length - 1) {
            let b = a + 1;
            while (b + 1 < path.length && visible(path[a], path[b + 1])) b++;
            corners.push(path[b]);
            a = b;
          }
          return corners;
        }
        closed[i] = 1;
        const x = i % w,
          y = Math.floor(i / w);
        for (let dy = -1; dy <= 1; dy++)
          for (let dx = -1; dx <= 1; dx++) {
            if (!dx && !dy) continue;
            const j = (y + dy) * w + x + dx;
            if (!open[j] || closed[j] || (dx && dy && (!open[i + dx] || !open[i + dy * w]))) continue;
            const next = costs[i] + (dx && dy ? Math.SQRT2 : 1);
            if (next < costs[j]) {
              costs[j] = next;
              parent[j] = i;
              push(j, next + Math.hypot(gx - x - dx, gy - y - dy));
            }
          }
      }
      reachable = closed;
      return null;
    }
    // Check the physical turning circle at the real coordinates, including occupied cell edges.
    function blocker(point, extra = 0) {
      const r = request.radius + extra;
      let nearestHit = Infinity;
      let hitSource = 'Live sensor';
      for (const hit of request.obstacles) {
        const distance = Math.hypot(point[0] - hit[0], point[1] - hit[1]);
        if (distance >= nearestHit) continue;
        nearestHit = distance;
        hitSource = hit[3] || 'live sensor';
      }
      if (nearestHit <= r) return hitSource + ' detected something ' + Math.round(nearestHit * 100) + ' cm from the target';
      const [gx, gy] = gridPoint(point), cells = r / step;
      let unmapped = false;
      for (let y = Math.floor(gy - cells); y <= Math.floor(gy + cells); y++) {
        for (let x = Math.floor(gx - cells); x <= Math.floor(gx + cells); x++) {
          const dx = Math.max(x - gx, gx - x - 1, 0), dy = Math.max(y - gy, gy - y - 1, 0);
          if (dx * dx + dy * dy > cells * cells) continue;
          const i = index([x, y]);
          if (i < 0 || map.unknown?.[i]) unmapped = true;
          else if (!map.free[i]) return 'a mapped obstacle is inside the turning circle';
        }
      }
      return unmapped ? 'part of the turning circle is unmapped' : '';
    }
    function endpoint(point) {
      const reason = blocker(point);
      if (reason) return { reason };
      const [cx, cy] = cell(point);
      const direct = index([cx, cy]);
      if (direct >= 0 && open[direct]) return { index: direct };
      // Grid inflation can reject a clear point near a cell boundary. Join it to the grid
      // without moving the destination, checking the swept footprint over the entire join.
      const candidates = [];
      const reach = Math.max(3, Math.ceil(0.25 / step));
      for (let y = cy - reach; y <= cy + reach; y++) {
        for (let x = cx - reach; x <= cx + reach; x++) {
          const i = index([x, y]);
          if (i < 0 || !open[i]) continue;
          const center = world(i);
          candidates.push({ index: i, center, length: Math.hypot(center[0] - point[0], center[1] - point[1]) });
        }
      }
      candidates.sort((a, b) => a.length - b.length);
      for (const candidate of candidates) {
        const count = Math.max(1, Math.ceil(candidate.length / (step / 4)));
        let clear = true;
        for (let n = 0; n < count; n++) {
          const t = (n + 0.5) / count;
          const sample = [point[0] + (candidate.center[0] - point[0]) * t, point[1] + (candidate.center[1] - point[1]) * t];
          if (blocker(sample, candidate.length / (2 * count))) { clear = false; break; }
        }
        if (clear) return candidate;
      }
      return { reason: 'no clear approach from the planned path' };
    }
    // Sweep the padded chassis along a straight segment. Use the actual grid-cell
    // squares, including unknown space, so a diagonal wall cannot slip between samples.
    function straightCorridor(from, to) {
      if (!request.footprint) return false;
      const [ax, ay] = gridPoint(from), [bx, by] = gridPoint(to);
      const length = Math.hypot(bx - ax, by - ay);
      if (length < 0.02 / step) return false;
      const ux = (bx - ax) / length, uy = (by - ay) / length;
      const pad = 0.031;
      const back = (Math.min(...request.footprint.map(p => p[0])) - pad) / step;
      const front = length + (Math.max(...request.footprint.map(p => p[0])) + pad) / step;
      const side = (Math.max(...request.footprint.map(p => Math.abs(p[1]))) + pad) / step;
      const half = (front - back) / 2;
      const mx = ax + ux * (back + half), my = ay + uy * (back + half);
      const ex = Math.abs(ux) * half + Math.abs(uy) * side;
      const ey = Math.abs(uy) * half + Math.abs(ux) * side;
      const cellProjection = (Math.abs(ux) + Math.abs(uy)) / 2;
      for (let y = Math.floor(my - ey); y <= Math.floor(my + ey); y++) {
        for (let x = Math.floor(mx - ex); x <= Math.floor(mx + ex); x++) {
          const i = index([x, y]);
          if (i >= 0 && map.free[i]) continue;
          const dx = x + 0.5 - mx, dy = y + 0.5 - my;
          if (Math.abs(dx * ux + dy * uy) <= half + cellProjection &&
              Math.abs(dy * ux - dx * uy) <= side + cellProjection) return false;
        }
      }
      for (const hit of [...request.obstacles, ...(request.remembered || [])]) {
        const [x, y] = gridPoint(hit);
        const along = (x - ax) * ux + (y - ay) * uy;
        const across = Math.abs((y - ay) * ux - (x - ax) * uy);
        if (along >= back && along <= front && across <= side) return false;
        if (hit[2] && Math.hypot(along - Math.max(0, Math.min(length, along)), across) * step <= hit[2]) return false;
      }
      return true;
    }
    let start = endpoint(request.pose);
    let segmentStart = request.pose;
    const straight = [];
    const pivotOrigin = blocker(request.pose, 0.03) ? null : request.pose.slice(0, 2);
    const legs = [];
    const adjusted = [];
    for (const [n, point] of request.goals.entries()) {
      let destination = point;
      let goal = endpoint(point);
      const returning = request.first + n === request.returnIndex;
      const label = returning ? 'Return to start' : 'Waypoint ' + (request.first + n + 1);
      const bearing = Math.atan2(point[1] - segmentStart[1], point[0] - segmentStart[0]);
      const headingError = bearing - segmentStart[2];
      const aligned = n === 0 && Math.abs(Math.atan2(Math.sin(headingError), Math.cos(headingError))) <= 0.05;
      if (n === 0 && returning && !goal.reason && pivotOrigin) {
        // Near home the bearing to the exact center can swing sharply with a
        // small pose correction. Continue on the current heading if a checked
        // straight approach passes through the inner 3 cm of the goal.
        const dx = point[0] - request.pose[0], dy = point[1] - request.pose[1];
        const ux = Math.cos(request.pose[2]), uy = Math.sin(request.pose[2]);
        const along = dx * ux + dy * uy;
        if (along > 0.02 && Math.hypot(dx, dy) <= 0.20 && Math.abs(dx * uy - dy * ux) <= 0.03) {
          const capture = [request.pose[0] + along * ux, request.pose[1] + along * uy];
          if (!blocker(capture, 0.03) && straightCorridor(request.pose, capture)) {
            legs.push([capture]);
            straight.push(true);
            continue;
          }
        }
      }
      if (!goal.reason && (!start.reason || aligned) && straightCorridor(segmentStart, point)) {
        legs.push([point]);
        straight.push(true);
        start = goal;
        segmentStart = point;
        continue;
      }
      if (start.reason) return { error: 'At robot · ' + start.reason };
      reachable = null;
      let path = goal.reason ? null : search(start.index, goal.index);
      if (!path && !returning) {
        const [cx, cy] = cell(point);
        const reach = Math.ceil(0.35 / step);
        const nearby = [];
        for (let y = cy - reach; y <= cy + reach; y++) {
          for (let x = cx - reach; x <= cx + reach; x++) {
            const candidate = index([x, y]);
            if (candidate < 0 || !open[candidate]) continue;
            const center = world(candidate);
            const offset = Math.hypot(center[0] - point[0], center[1] - point[1]);
            if (offset <= 0.35) nearby.push({ candidate, center, offset });
          }
        }
        nearby.sort((a, b) => a.offset - b.offset);
        for (const option of nearby) {
          if ((reachable && !reachable[option.candidate]) || blocker(option.center)) continue;
          path = search(start.index, option.candidate);
          if (!path) continue;
          goal = { index: option.candidate };
          destination = option.center;
          adjusted.push(label + ' adjusted ' + Math.round(option.offset * 100) + ' cm for clearance');
          break;
        }
      }
      if (!path) {
        const reason = goal.reason ? label + ' needs a clear stopping spot · ' + goal.reason : 'No clear route to ' + (returning ? 'start' : label.toLowerCase()) + '.';
        if (returning && legs.length) return { legs, straight, pivotOrigin, adjusted, pendingReturn: reason };
        return { error: reason };
      }
      const leg = path.slice(1, -1).map(world);
      if (start.center) leg.unshift(start.center);
      if (goal.center) leg.push(goal.center);
      leg.push(destination);
      legs.push(leg);
      straight.push(false);
      segmentStart = destination;
      start = goal;
    }
    return { legs, straight, pivotOrigin, adjusted };
  }
  return {prepare, plan};
}

const distance = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1]);
const angleDiff = (a, b) => Math.atan2(Math.sin(a - b), Math.cos(a - b));

function robotPoint(x, y, robot) {
  const [rx, ry, heading] = robot;
  return [
    rx + Math.cos(heading) * x - Math.sin(heading) * y,
    ry + Math.sin(heading) * x + Math.cos(heading) * y,
  ];
}

function projectScan(data, layout, pose) {
  const scan = [], bodyHits = [], obstacles = [];
  const polar = [];
  const lidar = layout.lidar;
  for (const [angle, range] of data.lidar.points) {
    if (range < 0.12 || lidar.wheel_masks_deg.some(([a, b]) => angle >= a && angle <= b))
      continue;
    const th = ((lidar.yaw_deg - angle) * Math.PI) / 180;
    const x = lidar.x + range * Math.cos(th),
      y = lidar.y + range * Math.sin(th);
    if (
      layout.footprint.every(([a, b], i, v) => {
        const [c, d] = v[(i + 1) % v.length];
        return (c - a) * (y - b) - (d - b) * (x - a) <= 0;
      })
    )
      continue;
    scan.push([x, y]);
    polar.push([angle, range]);
    if (range <= 6) bodyHits.push([x, y]);
    if (pose && range < 2.5) obstacles.push([...robotPoint(x, y, pose), 0, 'LiDAR']);
  }
  return {scan, polar, bodyHits, obstacles};
}

function gridFromPixels(pixels, imageWidth, imageHeight, geometry, channels = 4) {
  const stride = Math.max(1, Math.ceil(Math.max(imageWidth, imageHeight) / 640));
  const width = Math.floor(imageWidth / stride),
    height = Math.floor(imageHeight / stride);
  const free = new Uint8Array(width * height).fill(1);
  const unknown = new Uint8Array(width * height);
  for (let y = 0; y < height * stride; y++)
    for (let x = 0; x < width * stride; x++) {
      // The dashboard palette maps known free cells to light grey and unknown cells to dark blue.
      const red = pixels[((imageHeight - y - 1) * imageWidth + x) * channels];
      if (red >= 155) continue;
      const i = Math.floor(y / stride) * width + Math.floor(x / stride);
      if (red === 18) {
        if (free[i]) unknown[i] = 1;
      } else {
        unknown[i] = 0;
      }
      free[i] = 0;
    }
  return {id: geometry.id, origin: geometry.origin, step: geometry.resolution * stride, width, height, free, unknown};
}

// Every previously free cell in the conservative swept envelope must remain free.
// Include the pivot disk and cell inflation around every segment of the active leg.
function legClearanceUnchanged(previous, next, pose, leg, radius) {
  if (!previous || !next || !pose || !leg?.length || previous.step !== next.step ||
      previous.origin.some((v, i) => Math.abs(v - next.origin[i]) > 1e-7)) return false;
  const step = next.step;
  const margin = Math.ceil((radius + 0.03) * 1.083 / step) + 2;
  const cos = Math.cos(next.origin[2]), sin = Math.sin(next.origin[2]);
  function cell(point) {
    const x = point[0] - next.origin[0], y = point[1] - next.origin[1];
    return [Math.floor((x * cos + y * sin) / step), Math.floor((y * cos - x * sin) / step)];
  }
  let from = cell(pose);
  let checkedCells = 0;
  for (const point of leg) {
    const to = cell(point);
    const x0 = Math.min(from[0], to[0]) - margin, x1 = Math.max(from[0], to[0]) + margin;
    const y0 = Math.min(from[1], to[1]) - margin, y1 = Math.max(from[1], to[1]) + margin;
    if (x0 < 0 || y0 < 0 || x1 >= Math.min(previous.width, next.width) || y1 >= Math.min(previous.height, next.height)) return false;
    checkedCells += (x1 - x0 + 1) * (y1 - y0 + 1);
    if (checkedCells > 1_000_000) return false; // Replan long, winding legs in the worker.
    const dx = to[0] - from[0], dy = to[1] - from[1];
    const lengthSquared = dx * dx + dy * dy;
    for (let y = y0; y <= y1; y++) {
      let a = y * previous.width + x0, b = y * next.width + x0;
      for (let x = x0; x <= x1; x++, a++, b++) {
        if (!previous.free[a] || next.free[b]) continue;
        const px = x - from[0], py = y - from[1];
        const t = lengthSquared ? Math.max(0, Math.min(1, (px * dx + py * dy) / lengthSquared)) : 0;
        if ((px - t * dx) ** 2 + (py - t * dy) ** 2 <= margin ** 2) return false;
      }
    }
    from = to;
  }
  return true;
}

function createRouteController({requestPlan, now = () => performance.now(), wallClock = () => Date.now()}) {
  let running = false, goals = [], legs = [], nextGoal = 0, loopToStart = false, startPose = null, routeLevel = 0;
  let sensorData = null, layout = null, pose = null, bodyHits = [], obstacles = [], resetTicket = null;
  let mapId = null, generation = 0, pending = false, planningAt = -Infinity, plannedAt = -Infinity;
  let straightLeg = false, pivotOrigin = null, planMessage = '', planError = '', guardMessage = '';
  let lastHealthyAt = 0, updatedAt = -Infinity, lastProgress = null;
  let aligningStart = false, recapturingStart = false, arrivalStamp = null, arrivalSince = 0;
  const progress = {driving: {amount: 0, elapsed: 0}, turning: {amount: 0, elapsed: 0}};
  let holdReason = '', recoveryScan = null, recoveryPose = null, needsPoseRecovery = false;
  let grid = null, awaitingReplan = false;
  const detourHits = new Map();
  const routeTargets = () => loopToStart && startPose ? [...goals, startPose] : goals;
  function stopRoute(reason) {
    if (!running) return;
    running = false;
    guardMessage = reason;
    invalidateRoute();
  }
  function start(params) {
    if (running) throw new Error('A route is already active');
    if (![0, 1, 2].includes(params.level) || !Array.isArray(params.goals) || !params.goals.length || params.goals.length > 24 ||
        !params.goals.every(p => Array.isArray(p) && p.length === 2 && p.every(Number.isFinite))) throw new Error('Invalid route');
    goals = params.goals.map(p => p.slice());
    loopToStart = Boolean(params.loopToStart);
    nextGoal = params.first ?? 0;
    aligningStart = recapturingStart = false;
    arrivalStamp = null;
    for (const state of Object.values(progress)) { state.amount = 0; state.elapsed = 0; }
    if (!Number.isInteger(nextGoal) || nextGoal < 0 || nextGoal > goals.length || (nextGoal === goals.length && !loopToStart)) {
      throw new Error('Invalid next waypoint');
    }
    startPose = null;
    if (loopToStart && nextGoal > 0) {
      if (!Array.isArray(params.startPose) || params.startPose.length !== 3 || !params.startPose.every(Number.isFinite)) {
        throw new Error('Return position unavailable');
      }
      startPose = params.startPose.slice();
    }
    routeLevel = params.level;
    running = true;
    holdReason = guardMessage = planMessage = '';
    lastHealthyAt = now();
    lastProgress = recoveryScan = recoveryPose = null;
    needsPoseRecovery = false;
    detourHits.clear();
    invalidateRoute();
    planRoute();
  }
  function setGridId(id, nextGrid) {
    if (mapId === id) return;
    if (mapId !== null && id < mapId) stopRoute('Route stopped · map restarted');
    const carry = running && layout && now() - plannedAt <= 1200 && !holdReason && legs.length &&
      legClearanceUnchanged(grid, nextGrid, pose, legs[0], Math.max(...layout.footprint.map(p => Math.hypot(...p))) + 0.055);
    mapId = id;
    grid = nextGrid;
    if (carry) {
      // Reject outstanding replies from the old grid. The retained plan keeps its
      // original timestamp and pivot approval until the replacement is ready.
      generation++;
      pending = false;
      planningAt = -Infinity;
      awaitingReplan = true;
    } else {
      invalidateRoute();
    }
    planRoute();
  }
  function update(data, geometry) {
    const nextPose = data.mapping?.pose;
    const ticket = data.mapping?.reset?.ticket ?? 0;
    if (running && (data.mapping?.reset?.pending || (resetTicket !== null && ticket !== resetTicket))) stopRoute('Route stopped · map reset');
    if (running && pose && nextPose && (distance(pose, nextPose) > 0.65 || Math.abs(angleDiff(pose[2], nextPose[2])) > 0.8)) stopRoute('Route stopped · pose changed');
    resetTicket = ticket;
    sensorData = data;
    updatedAt = now();
    layout = geometry;
    pose = nextPose || null;
    const hits = layout && data.lidar?.points ? projectScan(data, layout, pose) : {bodyHits: [], obstacles: []};
    bodyHits = hits.bodyHits;
    obstacles = hits.obstacles;
    planRoute();
  }
  function invalidateRoute() {
    generation++;
    pending = false;
    awaitingReplan = false;
    legs = [];
    planError = '';
    plannedAt = -Infinity;
    planningAt = -Infinity;
  }
  function planRoute() {
    const targets = routeTargets();
    if (
      !running ||
      mapId === null ||
      !layout ||
      !pose ||
      !goals.length ||
      nextGoal >= targets.length ||
      pending ||
      now() - planningAt < 200
    )
      return;
    pending = true;
    planningAt = now();
    for (const [cell, hit] of detourHits) if (hit.expires < planningAt) detourHits.delete(cell);
    for (const point of obstacles) {
      if (distance(point, pose) > 1.2) continue;
      const cell = point.slice(0, 2).map(value => Math.round(value / 0.08)).join(',');
      if (detourHits.get(cell)?.point[2]) continue;
      detourHits.set(cell, {point, expires: planningAt + 6000});
    }
    const radius = Math.max(...layout.footprint.map(([x, y]) => Math.hypot(x, y))) + 0.055;
    requestPlan({
      generation,
      mapId,
      pose,
      goals: targets.slice(nextGoal),
      first: nextGoal,
      returnIndex: loopToStart ? goals.length : -1,
      obstacles,
      remembered: Array.from(detourHits.values(), hit => hit.point),
      radius,
      footprint: layout.footprint,
    });
  }
  function acceptPlan(data) {
    if (!running || data.generation !== generation || data.mapId !== mapId) return;
    pending = false;
    awaitingReplan = false;
    legs = data.legs || [];
    straightLeg = data.straight?.[0] === true;
    pivotOrigin = data.pivotOrigin;
    plannedAt = planningAt; // Freshness starts with the pose and scan used to request this plan.
    planError = data.error || '';
    planMessage = planError || (loopToStart && nextGoal === goals.length ? 'Returning to start' : 'Navigating to waypoint ' + (nextGoal + 1) + ' of ' + goals.length);
    if (data.adjusted?.length) planMessage += ' · ' + data.adjusted.join(' · ');
    if (data.pendingReturn) planMessage += ' · ' + data.pendingReturn;
  }
  function sensingIssue() {
    const age = now() - updatedAt;
    const networkAge = sensorData ? wallClock() - sensorData.clock_ms : Infinity;
    if (!Number.isFinite(networkAge) || networkAge < -200 || networkAge >= 450 || age >= 350)
      return 'telemetry delayed';
    if (!sensorData.drive?.online) return 'motor status unavailable';
    if (!sensorData.mapping?.wheels_online) return 'wheel feedback delayed';
    if (!sensorData.ros?.online) return 'ROS offline';
    if (!pose || !sensorData.mapping.id) return 'map pose unavailable';
    const mapping = sensorData.mapping;
    if (![mapping.pose_stamp_ms, mapping.pose_received_ms].every(stamp => {
      const ageMs = wallClock() - stamp;
      return Number.isFinite(stamp) && ageMs >= -200 && ageMs < 450;
    })) return 'localization delayed';
    const laserAge = sensorData.clock_ms - sensorData.lidar?.stamp * 1000;
    if (!sensorData.lidar?.id || !Number.isFinite(laserAge) || laserAge < -30 || laserAge + Math.max(age, networkAge) >= 450)
      return 'LiDAR scan delayed';
    if (!layout || bodyHits.length < 15) return 'too few LiDAR returns';
    return '';
  }
  function checkedMotion(v, w) {
    const tick = now();
    if (lastProgress) {
      const previous = lastProgress.pose, previousMode = lastProgress.mode;
      const state = progress[previousMode];
      state.elapsed += tick - lastProgress.at;
      if (previousMode === 'turning') {
        state.amount += angleDiff(pose[2], previous[2]) * lastProgress.direction;
      } else {
        state.amount += (pose[0] - previous[0]) * Math.cos(previous[2]) + (pose[1] - previous[1]) * Math.sin(previous[2]);
      }
      if (state.amount >= lastProgress.threshold) {
        state.amount = state.elapsed = 0;
      } else if (state.elapsed > 1200) {
        stopRoute('Route stopped · pose did not advance while ' + previousMode);
        return null;
      }
    }
    const mode = v ? 'driving' : 'turning';
    const effort = Math.abs(v || w) * ([1, 2, 5][routeLevel] ?? 1);
    const threshold = v ? (effort <= 0.30 ? 0.012 : 0.023) : (effort <= 0.30 ? 0.025 : 0.045);
    lastProgress = {at: tick, pose: pose.slice(), mode, threshold, direction: -Math.sign(w)};
    return [v, w];
  }
  function command() {
    if (!running) return null;
    const drive = sensorData?.drive;
    if (drive && (!drive.armed || drive.estop || drive.fault || drive.level !== routeLevel)) {
      const reason = drive.estop ? 'E-stop active' : drive.fault ? 'motor fault' : !drive.armed ? 'drive disarmed' : 'drive speed changed';
      stopRoute('Route stopped · ' + reason);
      return null;
    }
    const issue = sensingIssue();
    const sinceHealthy = now() - lastHealthyAt;
    // A fresh pose can arrive on the timeout tick. While already holding for
    // localization, allow 300 ms to confirm the next distinct pose and scan.
    const confirmingLocalization = !issue && holdReason === 'localization delayed' && sinceHealthy < 2700;
    if (sinceHealthy >= 2400 && !confirmingLocalization) {
      const reason = issue || holdReason || 'control updates delayed';
      stopRoute('Route stopped · ' + reason);
      return null;
    }
    if (issue) {
      holdReason = issue;
      recoveryScan = null;
      recoveryPose = null;
      if (issue === 'localization delayed') needsPoseRecovery = true;
      lastProgress = null;
      guardMessage = 'Holding · ' + issue;
      return [0, 0];
    }
    if (loopToStart && !startPose) {
      startPose = pose.slice();
      invalidateRoute();
      planRoute();
    }
    if (holdReason) {
      if (recoveryScan === null) recoveryScan = sensorData.lidar.id;
      if (needsPoseRecovery && recoveryPose === null) recoveryPose = sensorData.mapping.pose_stamp_ms;
      if (recoveryScan === sensorData.lidar.id || (needsPoseRecovery && sensorData.mapping.pose_stamp_ms <= recoveryPose)) return [0, 0];
      needsPoseRecovery = false;
      recoveryPose = null;
      holdReason = '';
      guardMessage = '';
      invalidateRoute();
      planRoute();
    }
    lastHealthyAt = now();
    const returning = loopToStart && nextGoal === goals.length;
    const homeDistance = returning ? distance(pose, startPose) : Infinity;
    const atStart = homeDistance <= 0.05;
    const headingError = returning ? angleDiff(startPose[2], pose[2]) : 0;
    const headingReady = Math.abs(headingError) <= Math.PI / 36;
    if (homeDistance <= (recapturingStart ? 0.035 : 0.05)) {
      aligningStart = true;
      recapturingStart = false;
    }
    // A small pose fluctuation during a pivot shouldn't switch to steering at
    // the center. Reacquire position if heading is ready or drift exceeds 7 cm.
    if (aligningStart && (homeDistance > 0.07 || (!atStart && headingReady))) {
      aligningStart = false;
      recapturingStart = true;
    }
    const destination = legs[0]?.at(-1);
    if (returning && atStart && headingReady) {
      const stamp = sensorData.mapping.pose_stamp_ms;
      if (arrivalStamp === null) {
        arrivalStamp = stamp;
        arrivalSince = now();
      }
      if (stamp <= arrivalStamp || now() - arrivalSince < 200 || sensorData.drive?.rpm?.some(rpm => Math.abs(rpm) > 1)) {
        guardMessage = 'Settling at start';
        lastProgress = null;
        return [0, 0];
      }
    } else {
      arrivalStamp = null;
    }
    if (returning ? atStart && headingReady : destination && distance(pose, destination) < 0.15) {
      nextGoal++;
      lastProgress = null;
      invalidateRoute();
      if (nextGoal >= routeTargets().length) {
        stopRoute(returning ? 'Returned to start' : 'Arrived at all ' + goals.length + ' waypoints');
        return null;
      }
      planRoute();
      return [0, 0];
    }
    if (!legs.length || now() - plannedAt > 1200) {
      guardMessage = planError || 'Holding · waiting for a fresh route';
      lastProgress = null;
      return [0, 0];
    }
    const corner = legs[0].find((point, i, leg) => distance(pose, point) > 0.065 || i === leg.length - 1);
    if (!corner) { guardMessage = 'Holding · route has no next point'; return [0, 0]; }
    const angle = aligningStart ? headingError : angleDiff(Math.atan2(corner[1] - pose[1], corner[0] - pose[0]), pose[2]);
    const turn = aligningStart || Math.abs(angle) > (straightLeg ? 0.05 : 0.30);
    if (turn && (aligningStart || straightLeg || awaitingReplan) && (!pivotOrigin || distance(pose, pivotOrigin) > 0.03)) {
      guardMessage = 'Holding · waiting for verified turning space';
      lastProgress = null;
      return [0, 0];
    }
    // Reserve more forward clearance at higher drive speeds.
    const forwardLimit = [0.42, 0.55, 0.70][routeLevel] ?? 0.42;
    const turnClearance = aligningStart ? Math.max(...layout.footprint.map(p => Math.hypot(...p))) + 0.055 : 0.45;
    const near = bodyHits.filter(([x, y]) =>
      turn ? Math.hypot(x, y) < turnClearance : x > 0.1 && x < forwardLimit && Math.abs(y) < (straightLeg ? 0.25 : 0.28),
    );
    if (near.length) {
      // Give the planner the same extra forward clearance as the motion guard.
      // Retain close returns briefly as the robot turns through the LiDAR's blind sectors.
      if (!turn) {
        for (const hit of near) {
          const point = robotPoint(...hit, pose);
          const key = point.map(value => Math.round(value / 0.08)).join(',');
          detourHits.set(key, {point: [...point, Math.max(forwardLimit, Math.hypot(...hit) + 0.03)], expires: now() + 6000});
        }
        planRoute();
      }
      guardMessage = turn ? 'Holding · obstacle in turning space' : 'Obstacle ahead · finding a detour';
      lastProgress = null;
      return [0, 0];
    }
    guardMessage = '';
    const steering = -Math.sign(angle) * Math.min(0.64, Math.max(0.19, Math.abs(angle) * 1.25));
    const speedRatio = [1, 2, 5][routeLevel] ?? 1;
    if (turn) return checkedMotion(0, steering / speedRatio);
    const approach = Math.max(0.22, distance(pose, corner) * 1.9) / speedRatio;
    const forward = Math.abs(angle) > 0.16 ? Math.min(approach, 0.22 / speedRatio) : approach;
    return checkedMotion(Math.min(0.58, forward), -angle * 0.75 / speedRatio);
  }
  return {start, update, setGridId, acceptPlan, command, stop: stopRoute, status: () => ({
    running, reason: guardMessage || planMessage, nextGoal, legs, goals, loopToStart, startPose,
    rpmStampMs: sensorData?.drive?.rpm_stamp_ms ?? null,
    rpmSampleId: sensorData?.drive?.rpm_sample_id ?? null,
    rpmAgeMs: Number.isFinite(sensorData?.drive?.rpm_stamp_ms) ? Math.round(wallClock() - sensorData.drive.rpm_stamp_ms) : null,
    pose, poseStampMs: sensorData?.mapping?.pose_stamp_ms ?? null,
    poseEmittedMs: sensorData?.mapping?.pose_emitted_ms ?? null,
    mapOdomStampMs: sensorData?.mapping?.map_odom_stamp_ms ?? null,
    poseAgeMs: Number.isFinite(sensorData?.mapping?.pose_stamp_ms) ? Math.round(wallClock() - sensorData.mapping.pose_stamp_ms) : null,
    poseReceiptAgeMs: Number.isFinite(sensorData?.mapping?.pose_received_ms) ? Math.round(wallClock() - sensorData.mapping.pose_received_ms) : null,
    odomWheelStampMs: sensorData?.mapping?.wheel_stamp_ms ?? null,
    odomWheelSampleId: sensorData?.mapping?.wheel_sample_id ?? null,
    odomPose: sensorData?.mapping?.odom_pose ?? null, odomStampMs: sensorData?.mapping?.odom_stamp_ms ?? null,
    planAgeMs: Number.isFinite(plannedAt) ? Math.round(now() - plannedAt) : null,
    scanId: sensorData?.lidar?.id, mapId, scanAgeMs: sensorData?.lidar?.stamp ? Math.round(wallClock() - sensorData.lidar.stamp * 1000) : null,
  })};
}

if (typeof module !== 'undefined' && module.exports) {
  module.exports = {createWaypointPlanner, createRouteController, gridFromPixels};
} else if (!globalThis.BOTBOX_ROUTE_LIBRARY && typeof document === 'undefined') {
  const planner = createWaypointPlanner();
  let currentId;
  self.onmessage = ({data}) => {
    if (data.map) { planner.prepare(data.map); currentId = data.map.id; }
    else if (data.mapId === currentId) self.postMessage({...planner.plan(data), generation: data.generation, mapId: currentId});
  };
} else if (!globalThis.BOTBOX_ROUTE_LIBRARY)
  (() => {
    const find = (id) => document.getElementById(id);
    const canvas = find('slamMap');
    const ctx = canvas.getContext('2d');
    const status = find('mapStatus');
    const detail = find('mapDetail');
    const follow = find('mapFollow');
    const center = { x: 0, y: 0 };
    let scale = 76;
    let pose = null;
    let tracked = false;
    let wheelsOnline = false;
    let layout = null;
    let readings = {};
    let scan = [];
    let tile = null;
    let wantedMap = 0;
    let loadingMap = false;
    let lastMapAttempt = 0;
    let trail = [];
    let trailId = 0;
    let wantedTrail = 0;
    let loadingTrail = false;
    let lastTrailAttempt = -Infinity;
    let drag = null;
    let resetTicket = 0;
    let resetRequest = false;
    const resetButton = find('mapReset');

    const planner = new Worker('/map.js');
    let routeRequest = false, routeLink = false, latestRouteId = null;
    const loopButton = find('loopToStart');
    let loopToStart = false;
    let startPose = null;
    const edit = find('waypointEdit'),
      run = find('routeStart'),
      cancel = find('routeStop');
    const undo = find('waypointUndo'),
      clear = find('waypointClear'),
      routeStatus = find('routeStatus');
    let goals = [],
      legs = [],
      nextGoal = 0,
      running = false,
      editing = false;
    let generation = 0,
      pending = false,
      planningAt = -Infinity;
    let sensorData = null, obstacles = [];
    let guardMessage = '', planMessage = '';
    let mapBounds = null,
      zoomBias = 1;
    const now = () => performance.now();
    function routeTargets() {
      const start = startPose || pose;
      return loopToStart && goals.length && start ? [...goals, start] : goals;
    }
    function routeControls() {
      run.disabled = Boolean(window.savedMaps?.navigationBlocked) || !routeLink || routeRequest || running || !legs.length || nextGoal >= routeTargets().length || !tracked;
      const level = sensorData?.drive?.level;
      run.textContent = ['Start route · Slow', 'Start route · Medium', 'Start route · Fast'][level] ?? 'Start route';
      cancel.disabled = !running;
      undo.disabled = clear.disabled = !goals.length || running || routeRequest;
      edit.disabled = running || routeRequest;
      loopButton.disabled = running || routeRequest;
      loopButton.setAttribute('aria-pressed', String(loopToStart));
      edit.setAttribute('aria-pressed', String(editing));
      canvas.dataset.editing = String(editing);
      if (running && !routeLink) {
        routeStatus.textContent = 'Route status unavailable · last update: ' + (guardMessage || 'Navigating');
      } else {
        routeStatus.textContent = sensorData?.ultrasonic_stop || guardMessage || planMessage ||
          (editing ? 'Tap explored floor to add waypoints.' : 'No waypoints');
      }
    }
    function invalidateRoute() {
      generation++;
      pending = false;
      legs = [];
      planningAt = -Infinity;
    }
    function clearGoals() {
      if (running) return;
      if (goals.length) window.robotVoice?.discardDraft();
      goals = [];
      startPose = null;
      nextGoal = 0;
      guardMessage = '';
      planMessage = '';
      invalidateRoute();
      routeControls();
    }
    function planRoute() {
      const targets = routeTargets();
      if (
        running ||
        !tile ||
        !layout ||
        !pose ||
        !tracked ||
        !goals.length ||
        nextGoal >= targets.length ||
        pending ||
        now() - planningAt < 200
      )
        return;
      pending = true;
      planningAt = now();
      const radius = Math.max(...layout.footprint.map(([x, y]) => Math.hypot(x, y))) + 0.055;
      planner.postMessage({
        generation,
        mapId: tile.id,
        pose,
        goals: targets.slice(nextGoal),
        first: nextGoal,
        returnIndex: loopToStart ? goals.length : -1,
        obstacles,
        remembered: [],
        radius,
        footprint: layout.footprint,
      });
    }
    planner.onmessage = ({ data }) => {
      if (running || data.generation !== generation || data.mapId !== tile?.id) return;
      pending = false;
      legs = data.legs || [];
      planMessage = data.error || 'Route ready · ' + goals.length + ' waypoint' + (goals.length === 1 ? '' : 's');
      if (data.adjusted?.length) planMessage += ' · ' + data.adjusted.join(' · ');
      if (data.pendingReturn) planMessage += ' · ' + data.pendingReturn;
      routeControls();
      redraw();
    };
    planner.onerror = () => {
      if (running) return;
      invalidateRoute();
      planMessage = 'Planner unavailable';
      routeControls();
    };
    function sendGrid(image, geometry) {
      const surface = document.createElement('canvas');
      surface.width = image.width;
      surface.height = image.height;
      const context = surface.getContext('2d', { willReadFrequently: true });
      context.drawImage(image, 0, 0);
      const pixels = context.getImageData(0, 0, image.width, image.height).data;
      const map = gridFromPixels(pixels, image.width, image.height, geometry);
      planner.postMessage({map}, [map.free.buffer, map.unknown.buffer]);
      if (!running) {
        invalidateRoute();
        planRoute();
      }
    }
    function sense(data) {
      sensorData = data;
      if (!layout) return;
      const hits = projectScan(data, layout, tracked ? pose : null);
      scan = hits.scan;
      obstacles = hits.obstacles;
      window.dispatchEvent(new CustomEvent('demobot-lidar-view', {detail: hits.polar}));
    }
    async function cancelRoute(reason) {
      try {
        await window.robotRoute.stop(typeof reason === 'string' ? reason : 'Route stopped');
      } catch (error) {
        guardMessage = 'Stop unconfirmed · ' + error.message;
        routeControls();
      }
    }
    function selectedRoute() {
      const level = sensorData?.drive?.level;
      const mapTicket = sensorData?.mapping?.reset?.ticket;
      const options = !run.disabled && pose && [0, 1].includes(level) && Number.isInteger(mapTicket) ? {
        goals: goals.map(p => p.slice()), first: nextGoal, loopToStart, level, startPose: (startPose || pose).slice(),
        mapTicket,
      } : null;
      return {options, count: goals.length, loopToStart, pending: !running && goals.length > 0 && nextGoal < routeTargets().length && !options};
    }
    async function canEditDraft() {
      if (running || routeRequest) return false;
      if (window.robotVoice && !await window.robotVoice.revokeMotion()) {
        guardMessage = 'Waiting for BotBox to release the previous voice selection';
        routeControls();
        return false;
      }
      return !running && !routeRequest;
    }
    window.waypointNavigation = {
      voiceSelection: selectedRoute,
      stop: cancelRoute,
      isRunning: () => running,
      hasRoute: () => routeTargets().length > nextGoal,
    };
    window.addEventListener('demobot-map-access', routeControls);
    window.addEventListener('demobot-route-link', ({detail}) => {
      routeLink = detail.available;
      routeControls();
    });
    window.addEventListener('demobot-route', ({detail: state}) => {
      routeLink = true;
      const unseen = state.routeId && state.routeId !== latestRouteId;
      if (state.routeId) latestRouteId = state.routeId;
      if (!state.running && !running && !(unseen && !editing && !goals.length && state.goals?.length)) {
        routeControls();
        return;
      }
      if (state.running && !running) invalidateRoute();
      running = state.running;
      editing = false;
      if (Array.isArray(state.goals)) goals = state.goals;
      nextGoal = state.nextGoal || 0;
      legs = state.legs || [];
      loopToStart = Boolean(state.loopToStart);
      startPose = state.startPose || null;
      guardMessage = state.reason || (running ? 'Navigating' : 'Route stopped');
      if (!running) { invalidateRoute(); planRoute(); }
      routeControls();
      redraw();
    });
    loopButton.onclick = async () => {
      if (!await canEditDraft()) return;
      loopToStart = !loopToStart;
      window.robotVoice?.selectionChanged();
      startPose = null;
      nextGoal = 0;
      guardMessage = planMessage = '';
      invalidateRoute();
      planRoute();
      routeControls();
      redraw();
    };
    edit.onclick = () => {
      editing = !editing;
      guardMessage = '';
      routeControls();
    };
    undo.onclick = async () => {
      if (!await canEditDraft()) return;
      goals.pop();
      window.robotVoice?.selectionChanged();
      startPose = null;
      nextGoal = 0;
      guardMessage = '';
      planMessage = '';
      invalidateRoute();
      planRoute();
      routeControls();
      redraw();
    };
    clear.onclick = async () => {
      if (!await canEditDraft()) return;
      clearGoals();
      window.robotVoice?.selectionChanged();
      redraw();
    };
    cancel.onclick = cancelRoute;
    run.onclick = async () => {
      if (window.savedMaps?.navigationBlocked || !routeLink || running || routeRequest || !legs.length) return;
      if (!canDrive()) {
        guardMessage = 'Arm web controls to start this route.';
        routeControls();
        return;
      }
      const level = drive.level;
      if (![0, 1, 2].includes(level)) {
        guardMessage = 'Select a Drive speed to start this route.';
        routeControls();
        return;
      }
      routeRequest = true;
      guardMessage = 'Starting route on BotBox…';
      routeControls();
      try {
        if (window.robotVoice && !await window.robotVoice.revokeMotion()) throw new Error('Voice selection is still active');
        await window.robotRoute.start({goals, first: nextGoal, loopToStart, level, startPose: (startPose || pose).slice()});
      } catch (error) {
        guardMessage = error.message;
      } finally {
        routeRequest = false;
        routeControls();
      }
    };
    function drawRoute(width, height) {
      if (!pose || !goals.length) return;
      ctx.save();
      ctx.strokeStyle = '#2375d4';
      ctx.lineWidth = 3;
      ctx.setLineDash([7, 4]);
      ctx.beginPath();
      ctx.moveTo(...screen(pose[0], pose[1], width, height));
      for (const leg of legs) for (const [x, y] of leg) ctx.lineTo(...screen(x, y, width, height));
      ctx.stroke();
      ctx.setLineDash([]);
      if (loopToStart) {
        const start = startPose || pose;
        const [sx, sy] = screen(start[0], start[1], width, height);
        ctx.strokeStyle = '#78ebca';
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.arc(sx, sy, 8, 0, Math.PI * 2);
        ctx.stroke();
        ctx.font = 'bold 12px system-ui';
        ctx.fillStyle = '#101b23';
        ctx.fillRect(sx + 10, sy - 22, 36, 16);
        ctx.fillStyle = '#78ebca';
        ctx.textAlign = 'left';
        ctx.textBaseline = 'middle';
        ctx.fillText('Start', sx + 13, sy - 14);
      }
      goals.forEach(([x, y], i) => {
        const [sx, sy] = screen(x, y, width, height);
        ctx.beginPath();
        ctx.arc(sx, sy, 10, 0, 2 * Math.PI);
        ctx.fillStyle = i < nextGoal ? '#4e716c' : '#1b64b5';
        ctx.fill();
        ctx.strokeStyle = 'white';
        ctx.lineWidth = 1.7;
        ctx.stroke();
        ctx.fillStyle = 'white';
        ctx.font = 'bold 11px system-ui';
        ctx.textAlign = 'center';
        ctx.textBaseline = 'middle';
        ctx.fillText(String(i + 1), sx, sy);
      });
      ctx.restore();
    }
    function frameMap() {
      if (!mapBounds) return;
      const { width, height } = canvas.getBoundingClientRect();
      if (!width || !height) return;
      const [x0, y0, x1, y1] = mapBounds;
      const following = follow.getAttribute('aria-pressed') === 'true' && pose;
      center.x = following ? pose[0] : (x0 + x1) / 2;
      center.y = following ? pose[1] : (y0 + y1) / 2;
      const rangeX = 2 * Math.max(x1 - center.x, center.x - x0, 0.5),
        rangeY = 2 * Math.max(y1 - center.y, center.y - y0, 0.5);
      scale = Math.max(
        0.1,
        Math.min(260, Math.min((width - 48) / rangeY, (height - 48) / rangeX) * zoomBias),
      );
    }
    function expandMap(tile) {
      const w = tile.width * tile.resolution,
        h = tile.height * tile.resolution;
      const corners = [
        [0, 0],
        [w, 0],
        [0, h],
        [w, h],
      ].map(([x, y]) => robotPoint(x, y, tile.origin));
      const xs = corners.map((p) => p[0]),
        ys = corners.map((p) => p[1]);
      const next = [Math.min(...xs), Math.min(...ys), Math.max(...xs), Math.max(...ys)];
      if (mapBounds) {
        next[0] = Math.min(next[0], mapBounds[0]);
        next[1] = Math.min(next[1], mapBounds[1]);
        next[2] = Math.max(next[2], mapBounds[2]);
        next[3] = Math.max(next[3], mapBounds[3]);
      }
      const grew = !mapBounds || next.some((v, i) => Math.abs(v - mapBounds[i]) > 0.015);
      mapBounds = next;
      if (grew && !drag) frameMap();
    }

    function screen(x, y, width, height) {
      return [width / 2 - (y - center.y) * scale, height / 2 - (x - center.x) * scale];
    }

    function drawGrid(width, height) {
      const interval = scale < 42 ? 2 : 1;
      const grid = interval * scale;
      const [ox, oy] = screen(0, 0, width, height);
      ctx.strokeStyle = '#23343b';
      ctx.lineWidth = 1;
      ctx.beginPath();
      for (let x = ((ox % grid) + grid) % grid; x <= width; x += grid) {
        ctx.moveTo(x, 0);
        ctx.lineTo(x, height);
      }
      for (let y = ((oy % grid) + grid) % grid; y <= height; y += grid) {
        ctx.moveTo(0, y);
        ctx.lineTo(width, y);
      }
      ctx.stroke();
    }

    function drawTile(width, height) {
      if (!tile) return;
      const { origin, resolution, image } = tile;
      const [x, y] = screen(origin[0], origin[1], width, height);
      const w = image.width * resolution * scale;
      const h = image.height * resolution * scale;
      ctx.save();
      ctx.translate(x, y);
      ctx.rotate(-origin[2] - Math.PI / 2);
      ctx.imageSmoothingEnabled = false;
      ctx.drawImage(image, 0, -h, w, h);
      ctx.restore();
    }

    function drawTrail(width, height) {
      if (trail.length < 2) return;
      ctx.strokeStyle = '#3b9eaa';
      ctx.lineWidth = 2;
      ctx.beginPath();
      trail.forEach(([x, y], i) => {
        const [sx, sy] = screen(x, y, width, height);
        if (i) ctx.lineTo(sx, sy);
        else ctx.moveTo(sx, sy);
      });
      if (tracked && pose && distance(trail[trail.length - 1], pose) < 0.35) {
        ctx.lineTo(...screen(pose[0], pose[1], width, height));
      }
      ctx.stroke();
    }

    function drawScan(robot, width, height) {
      if (!layout) return;
      ctx.fillStyle = '#43a794';
      ctx.globalAlpha = 0.68;
      for (const [baseX, baseY] of scan) {
        const world = robotPoint(baseX, baseY, robot);
        const [x, y] = screen(...world, width, height);
        if (x >= 0 && y >= 0 && x <= width && y <= height) ctx.fillRect(x - 1, y - 1, 2, 2);
      }
      ctx.globalAlpha = 1;
    }

    function shortLabel(sensor, reading) {
      const name = {
        'Front left': 'FL',
        'Front center': 'FC',
        'Front right': 'FR',
        'Rear left': 'RL',
        'Rear right': 'RR',
      }[sensor.name];
      const label = name + '·' + (sensor.channel + 1);
      if (reading?.state === 'live') return label + ' ' + reading.meters.toFixed(2) + ' m';
      if (reading?.state === 'no_echo') return label + ' no echo';
      if (reading?.state === 'out_of_range') return label + ' out of range';
      if (reading?.reason === 'i2c') return label + ' bus error';
      return label + ' —';
    }

    function drawSonar(robot, width, height) {
      const labels = [];
      for (const sensor of layout.ultrasonic) {
        const start = screen(...robotPoint(sensor.x, sensor.y, robot), width, height);
        const reading = readings[sensor.channel];
        const live = reading?.state === 'live';
        const angle = -robot[2] - (sensor.yaw_deg * Math.PI) / 180 - Math.PI / 2;
        const ray = (live ? reading.meters : 0.28) * scale;
        const fan = Math.min(ray, 0.85 * scale);
        const cos = Math.cos(angle);
        const sin = Math.sin(angle);

        ctx.fillStyle = live ? 'rgba(255, 177, 65, .30)' : 'rgba(135, 151, 160, .17)';
        ctx.beginPath();
        ctx.moveTo(...start);
        ctx.arc(...start, fan, angle - 0.35, angle + 0.35);
        ctx.closePath();
        ctx.fill();
        ctx.strokeStyle = live ? '#ce791c' : '#8b9da1';
        ctx.lineWidth = live ? 1.8 : 1;
        ctx.beginPath();
        ctx.moveTo(...start);
        ctx.lineTo(start[0] + ray * cos, start[1] + ray * sin);
        ctx.stroke();
        if (live) {
          ctx.fillStyle = '#fee08d';
          ctx.beginPath();
          ctx.arc(start[0] + ray * cos, start[1] + ray * sin, 3.5, 0, Math.PI * 2);
          ctx.fill();
          ctx.stroke();
        }
        ctx.fillStyle = live ? '#f8c872' : '#a7b8b8';
        ctx.beginPath();
        ctx.arc(...start, 3.4, 0, Math.PI * 2);
        ctx.fill();

        // Stagger the front labels so they remain readable while following the bot.
        const reach = sensor.name === 'Front center' ? 47 : 35;
        const shift = sensor.name.startsWith('Front') && sensor.yaw_deg ? -Math.sign(sensor.y) * 48 : 0;
        const textX = start[0] + cos * reach - sin * shift;
        const textY = start[1] + sin * reach + cos * shift;
        labels.push({ x: textX, y: textY, live, text: shortLabel(sensor, reading) });
      }
      return labels;
    }

    function drawLabels(labels, width, height) {
      ctx.font = '600 12px system-ui';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      for (const { x, y, live, text } of labels) {
        const size = ctx.measureText(text).width + 14;
        const sx = Math.max(size / 2 + 3, Math.min(width - size / 2 - 3, x));
        const sy = Math.max(12, Math.min(height - 12, y));
        ctx.fillStyle = '#172229';
        ctx.beginPath();
        ctx.roundRect(sx - size / 2, sy - 10, size, 20, 5);
        ctx.fill();
        ctx.fillStyle = live ? '#ffd397' : '#c0cbcd';
        ctx.fillText(text, sx, sy);
      }
    }

    function drawRobot(robot, width, height) {
      const [x, y] = screen(robot[0], robot[1], width, height);
      ctx.save();
      ctx.translate(x, y);
      ctx.rotate(-robot[2] - Math.PI / 2);
      const bodyScale = Math.max(52, scale);
      ctx.fillStyle = '#10292c';
      ctx.strokeStyle = '#69f1cc';
      ctx.lineWidth = 2;
      ctx.beginPath();
      layout.footprint.forEach(([x, y], i) => {
        if (i) ctx.lineTo(x * bodyScale, -y * bodyScale);
        else ctx.moveTo(x * bodyScale, -y * bodyScale);
      });
      ctx.closePath();
      ctx.fill();
      ctx.stroke();
      ctx.fillStyle = '#69f1cc';
      ctx.beginPath();
      ctx.moveTo(0.074 * bodyScale, 0);
      ctx.lineTo(-0.065 * bodyScale, -0.065 * bodyScale);
      ctx.lineTo(-0.065 * bodyScale, 0.065 * bodyScale);
      ctx.closePath();
      ctx.fill();
      ctx.restore();
    }

    let framePending = false;
    function redraw() {
      if (framePending) return;
      framePending = true;
      requestAnimationFrame(drawFrame);
    }
    function drawFrame() {
      framePending = false;
      const { width, height } = canvas.getBoundingClientRect();
      if (!width || !height) return;
      const ratio = window.devicePixelRatio || 1;
      if (canvas.width !== Math.round(width * ratio) || canvas.height !== Math.round(height * ratio)) {
        canvas.width = Math.round(width * ratio);
        canvas.height = Math.round(height * ratio);
      }
      ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
      ctx.clearRect(0, 0, width, height);
      drawGrid(width, height);
      drawTile(width, height);
      drawTrail(width, height);
      drawRoute(width, height);
      if (layout) {
        const robot = pose || [0, 0, 0];
        if (tracked) drawScan(robot, width, height);
        drawRobot(robot, width, height);
        const labels = drawSonar(robot, width, height);
        drawLabels(labels, width, height);
      }
      const ruler = scale > 120 ? 0.5 : scale < 45 ? 2 : 1;
      ctx.fillStyle = '#101b23';
      ctx.fillRect(9, height - 27, ruler * scale + 18, 20);
      ctx.strokeStyle = '#c3d3d1';
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(17, height - 12);
      ctx.lineTo(17 + ruler * scale, height - 12);
      ctx.stroke();
      ctx.font = '11px system-ui';
      ctx.textAlign = 'left';
      ctx.textBaseline = 'alphabetic';
      ctx.fillStyle = '#d4e1dd';
      ctx.fillText(ruler + ' m', 17, height - 20);
    }

    function setFollow(on) {
      follow.setAttribute('aria-pressed', String(on));
      if (on && pose) frameMap();
      redraw();
    }

    function zoom(factor) {
      zoomBias = Math.max(0.3, Math.min(6, zoomBias * factor));
      frameMap();
      redraw();
    }

    find('mapZoomOut').onclick = () => zoom(1 / 1.3);
    find('mapZoomIn').onclick = () => zoom(1.3);
    follow.onclick = () => setFollow(follow.getAttribute('aria-pressed') !== 'true');
    canvas.addEventListener('pointerdown', async (event) => {
      if (event.button !== 0) return;
      if (editing) {
        if (!tile || running || routeRequest || goals.length >= 24) return;
        const b = canvas.getBoundingClientRect();
        const point = [
          center.x + (b.height / 2 - event.clientY + b.top) / scale,
          center.y + (b.width / 2 - event.clientX + b.left) / scale,
        ];
        if (!await canEditDraft() || !editing || !tile || goals.length >= 24) return;
        goals.push(point);
        window.robotVoice?.selectionChanged();
        startPose = null;
        nextGoal = 0;
        guardMessage = '';
        planMessage = 'Planning…';
        invalidateRoute();
        planRoute();
        routeControls();
        redraw();
        return;
      }
      if (event.pointerType !== 'touch') event.preventDefault();
      canvas.setPointerCapture(event.pointerId);
      drag = { id: event.pointerId, x: event.clientX, y: event.clientY };
      canvas.dataset.dragging = 'true';
      setFollow(false);
    });
    canvas.addEventListener('pointermove', (event) => {
      if (drag?.id !== event.pointerId) return;
      center.x += (event.clientY - drag.y) / scale;
      center.y += (event.clientX - drag.x) / scale;
      drag.x = event.clientX;
      drag.y = event.clientY;
      redraw();
    });
    for (const name of ['pointerup', 'pointercancel', 'lostpointercapture']) {
      canvas.addEventListener(name, (event) => {
        if (drag?.id === event.pointerId) {
          drag = null;
          canvas.dataset.dragging = 'false';
        }
      });
    }

    function clearMap() {
      clearGoals();
      mapBounds = null;
      zoomBias = 1;
      tile?.image.close();
      tile = null;
      wantedMap = 0;
      trail = [];
      wantedTrail = trailId = 0;
      pose = null;
    }

    resetButton.onclick = async () => {
      if (running || routeRequest || resetRequest || !window.confirm('Clear the current map and start mapping again?')) return;
      if (!await canEditDraft()) return;
      resetRequest = true;
      resetButton.disabled = true;
      try {
        const response = await fetch('/api/map/reset', {
          method: 'POST',
          headers: { 'Content-Type': 'application/json', 'X-DemoBot-Map': '1' },
          body: '{}',
          signal: AbortSignal.timeout(3500),
        });
        const data = await response.json();
        if (!response.ok) throw new Error(data.error || 'Map reset failed');
        clearMap();
        status.textContent = 'Resetting';
        status.dataset.state = 'waiting';
        redraw();
      } catch (error) {
        detail.textContent = error.message;
      } finally {
        resetRequest = false;
      }
    };

    async function loadTrail() {
      if (!wantedTrail || wantedTrail === trailId || loadingTrail || performance.now() - lastTrailAttempt < 500)
        return;
      loadingTrail = true;
      lastTrailAttempt = performance.now();
      const ticket = resetTicket;
      try {
        const response = await fetch('/api/trajectory', { cache: 'no-store', signal: AbortSignal.timeout(4000) });
        if (!response.ok) return;
        const { id, points } = await response.json();
        if (ticket === resetTicket && wantedTrail && !resetRequest && id && Array.isArray(points)) {
          trail = points;
          trailId = id;
          redraw();
        }
      } catch {
        // Keep the last optimized path through brief connection losses.
      } finally {
        loadingTrail = false;
      }
    }

    async function loadMap() {
      if (!wantedMap || wantedMap === tile?.id || loadingMap || performance.now() - lastMapAttempt < 500)
        return;
      loadingMap = true;
      const ticket = resetTicket;
      lastMapAttempt = performance.now();
      try {
        const response = await fetch('/api/map', { cache: 'no-store', signal: AbortSignal.timeout(8000) });
        if (!response.ok) return;
        const { png, ...geometry } = await response.json();
        const raw = Uint8Array.from(atob(png), (c) => c.charCodeAt(0));
        const image = await createImageBitmap(new Blob([raw], { type: 'image/png' }));
        if (ticket !== resetTicket || !wantedMap || resetRequest) {
          image.close();
          return;
        }
        if (tile && geometry.id < tile.id) {
          clearGoals();
          mapBounds = null;
        }
        tile?.image.close();
        tile = { ...geometry, image };
        expandMap(tile);
        sendGrid(image, geometry);
      } catch {
        // Keep the last successfully received map while the connection recovers.
      } finally {
        loadingMap = false;
        redraw();
      }
    }

    window.addEventListener('demobot-telemetry', ({ detail: data }) => {
      const lastPose = pose;
      const reset = data.mapping?.reset;
      if (reset && reset.ticket !== resetTicket) {
        resetTicket = reset.ticket;
        clearMap();
      }
      resetButton.disabled = running || routeRequest || resetRequest || Boolean(reset?.pending) || !data.mapping?.id;
      readings = data.ultrasonic;
      tracked = Boolean(data.mapping?.pose);
      wheelsOnline = data.mapping?.wheels_online === true;
      if (tracked) {
        pose = data.mapping.pose;
        if (follow.getAttribute('aria-pressed') === 'true') [center.x, center.y] = pose;
      }
      wantedTrail = data.mapping?.trajectory_id || 0;
      if (!wantedTrail && trailId) {
        trail = [];
        trailId = 0;
      }
      loadTrail();
      const nextMap = data.mapping?.id || 0;
      if (!nextMap && wantedMap && !tracked) {
        clearMap();
        trail = [];
      }
      if (
        !running && lastPose &&
        pose &&
        (distance(lastPose, pose) > 0.65 || Math.abs(angleDiff(lastPose[2], pose[2])) > 0.8) &&
        goals.length
      ) {
        clearGoals();
        guardMessage = 'Pose changed · select waypoints again';
      }
      sense(data);
      planRoute();
      routeControls();
      wantedMap = nextMap;
      loadMap();
      status.textContent = reset?.pending
        ? 'Resetting'
        : tracked && wheelsOnline
          ? 'Mapping'
          : tracked
            ? 'Wheel feedback delayed'
            : lastPose
              ? 'Pose delayed'
              : 'Waiting for SLAM';
      status.dataset.state = tracked && wheelsOnline ? 'live' : 'waiting';
      detail.textContent =
        reset?.error ||
        (tracked
          ? 'Pose ' +
            pose[0].toFixed(2) +
            ', ' +
            pose[1].toFixed(2) +
            ' m · ' +
            Math.round((pose[2] * 180) / Math.PI) +
            '°'
          : 'Waiting for map pose');
      redraw();
    });

    async function loadLayout() {
      try {
        const response = await fetch('/api/layout', { signal: AbortSignal.timeout(5000) });
        if (!response.ok) throw new Error('Layout unavailable');
        layout = await response.json();
        // Older dashboard processes cache the original left/right wiring until they restart.
        const left = layout.ultrasonic.find(s => s.name === 'Rear left');
        const right = layout.ultrasonic.find(s => s.name === 'Rear right');
        if (left?.channel === 3 && right?.channel === 4) [left.channel, right.channel] = [4, 3];
        for (const sensor of layout.ultrasonic) {
          const label = find('rangeList').querySelector('[data-channel="' + sensor.channel + '"]');
          if (label) label.textContent = 'Sensor ' + (sensor.channel + 1) + ' · ' + sensor.name;
        }
        redraw();
      } catch {
        setTimeout(loadLayout, 2500);
      }
    }
    new ResizeObserver(() => {
      frameMap();
      redraw();
    }).observe(canvas);
    if (document.readyState === 'complete') loadLayout();
    else window.addEventListener('DOMContentLoaded', loadLayout, { once: true });
  })();
