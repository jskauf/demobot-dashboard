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
  function prepare(input, followOnly = false) {
    map = input;
    if (followOnly) return; // Direct checks read native occupancy, never the A* cost grid.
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
    const open = request.directOnly ? null : Uint8Array.from(clearance, (d) => d > radius * 1.083 + 0.71);
    if (!request.directOnly) for (const obstacle of [...request.obstacles, ...(request.remembered || [])]) {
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
    // A coarse planning cell can straddle the pivot disk. For unknown pixels,
    // check each native square against the disk, including its nearest edge.
    // Obstacles and the search grid retain their full conservative inflation.
    let usedDetail = false;
    function unknownInDisk(mask, x, y, gx, gy, cells) {
      const n = map.detail || 1;
      if (n === 1) return true;
      const cx = (gx - x) * n, cy = (gy - y) * n;
      for (let bit = 0; mask; bit++, mask >>>= 1) {
        if (!(mask & 1)) continue;
        const u = bit % n, v = Math.floor(bit / n);
        const dx = Math.max(u - cx, cx - u - 1, 0);
        const dy = Math.max(v - cy, cy - v - 1, 0);
        if (dx * dx + dy * dy <= (cells * n) ** 2) return true;
      }
      usedDetail = true;
      return false;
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
          if (i < 0) unmapped = true;
          else if (map.unknown?.[i]) unmapped ||= unknownInDisk(map.unknown[i], x, y, gx, gy, cells);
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
      const pad = request.directOnly ? .055 : .031;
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
          // The rectangular sweep has square rear corners that extend past
          // the padded chassis radius. A cell wholly behind the axle and
          // outside that radius only gets farther away on a straight move.
          if (request.directOnly && (x+.5-ax)*ux + (y+.5-ay)*uy + cellProjection < 0 &&
              (Math.hypot(x+.5-ax,y+.5-ay)-Math.SQRT1_2)*step > request.radius) continue;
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
    if (request.directOnly) {
      // A moving turn needs its own swept-area grant. Straight and pivot
      // permissions remain mutually exclusive when that area is tight.
      const origin = request.pose.slice(), aim = request.aim;
      const ahead = d => robotPoint(d,0,origin);
      const grant = (kind,d=0) => ({legs:[[ahead(d)]],straight:[true], usedDetail,
        adjusted:[], followStep:{kind,origin,d,aim}, pivotOrigin:kind==='center'?origin.slice(0,2):null});
      const budget = request.advance;
      if (![-1,0,1].includes(aim) || !Number.isFinite(budget) || budget<0 || budget>.85)
        return {error:'Invalid follow plan'};
      // Include the same pivot drift allowance at prospective turning points.
      const turnBlock = point => {
        const reason = blocker(point,.03);
        if (reason) return reason;
        if (request.remembered?.some(hit=>distance(hit,point)<=Math.max(request.radius+.03,hit[2]||0)))
          return 'recent LiDAR return';
        return '';
      };
      const clear = d => straightCorridor(origin,ahead(d+.13));
      // Cover every steering direction. Reserve 8 cm of center travel
      // and the same 13 cm stopping allowance as a straight approach.
      const sweep = .08 + .13;
      if (request.tracking && !blocker(origin,sweep) &&
          ![...request.obstacles,...(request.remembered || [])].some(hit =>
            distance(origin,hit) <= request.radius+sweep+(hit[2]||0)))
        return grant('track',.08);
      if (aim) {
        const blocked = turnBlock(origin);
        if (!blocked) return grant('center');
        const source = blocked.includes('unmapped') ? 'unmapped space' :
          blocked.includes('mapped obstacle') ? 'mapped obstacle' : 'LiDAR';
        // Only approach a confirmed, forward target. The stopping point must
        // itself have room for a complete pivot. No detours or reverse.
        if (request.allowApproach) {
          for (let i=0;i<=22;i++) {
            const d = .10+i*.025;
            if (turnBlock(ahead(d))) continue;
            if (!clear(d)) return {error:'Path blocked · no clear approach'};
            // The room to turn must fit before the following gap, with
            // extra distance to settle. Remain stationary if it doesn't.
            if (budget < d+.12) return grant('wait');
            return grant('advance',d);
          }
        }
        return {error:'Turn blocked · '+source};
      }
      if (budget < .10 || !clear(budget)) return {error:'Path blocked · straight ahead'};
      return grant('forward',budget);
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
        if (returning && legs.length) return { legs, straight, pivotOrigin, usedDetail, adjusted, pendingReturn: reason };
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
    return { legs, straight, pivotOrigin, usedDetail, adjusted };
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
  // Keep native unknown locations within each planning cell. The dashboard
  // accepts images up to 2048 px (at most 4x4 samples per cell).
  const detail = geometry.resolution === 0.01 && stride <= 4 ? stride : 1;
  const unknown = new Uint16Array(width * height);
  // Only interpolate isolated 1 cm pinholes surrounded by 5 cm of fully free
  // cells. Inspect raw samples so a cluster can never disappear in stages.
  function isolatedGap(x, y, offset) {
    const border = 5;
    if (geometry.resolution !== 0.01 || x < border || y < border ||
        x + border >= imageWidth || y + border >= imageHeight) return false;
    if (pixels[offset - channels] !== 177 || pixels[offset + channels] !== 177) return false;
    for (let dy = -border; dy <= border; dy++) {
      const row = offset + dy * imageWidth * channels;
      for (let dx = -border; dx <= border; dx++) {
        if ((dx || dy) && pixels[row + dx * channels] !== 177) return false;
      }
    }
    return true;
  }
  for (let y = 0; y < height * stride; y++)
    for (let x = 0; x < width * stride; x++) {
      // The dashboard palette maps known free cells to light grey and unknown cells to dark blue.
      const offset = ((imageHeight - y - 1) * imageWidth + x) * channels;
      const red = pixels[offset];
      if (red >= 155 || (red === 18 && isolatedGap(x, y, offset))) continue;
      const i = Math.floor(y / stride) * width + Math.floor(x / stride);
      if (red === 18) {
        // Occupied pixels always win, regardless of scan order.
        if (free[i] || unknown[i]) unknown[i] |= 1 << ((y % detail) * detail + x % detail);
      } else {
        unknown[i] = 0;
      }
      free[i] = 0;
    }
  return {id: geometry.id, origin: geometry.origin, step: geometry.resolution * stride, width, height, free, unknown, detail};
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

function createRouteController({requestPlan, directOnly = false, now = () => performance.now(), wallClock = () => Date.now()}) {
  let running = false, goals = [], legs = [], nextGoal = 0, loopToStart = false, startPose = null, routeLevel = 0;
  let sensorData = null, layout = null, pose = null, bodyHits = [], obstacles = [], resetTicket = null;
  let mapId = null, generation = 0, pending = false, planningAt = -Infinity, plannedAt = -Infinity;
  let usedDetail = false;
  let followStep = null;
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
  function retarget(goal) {
    if (!running || !directOnly || !Array.isArray(goal) || goal.length !== 2 || !goal.every(Number.isFinite))
      throw new Error('Invalid follow target');
    goals = [goal.slice()];
    invalidateRoute();
    planRoute();
  }
  function setGridId(id, nextGrid) {
    if (mapId === id) return;
    if (mapId !== null && id < mapId) stopRoute('Route stopped · map restarted');
    // A coarse free-cell comparison cannot detect changes within a mixed cell.
    // Require a new plan if turning clearance depended on native pixels.
    const carry = running && !usedDetail && layout && now() - plannedAt <= 1200 && !holdReason && legs.length &&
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
    followStep = null;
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
      now() - planningAt < (directOnly ? 110 : 200)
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
      directOnly, generation,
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
    followStep = data.followStep || null;
    usedDetail = data.usedDetail === true;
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
  function followCommand(intent) {
    function hold(reason) {
      lastProgress = null;
      guardMessage = reason;
      return [0,0];
    }
    const wait = 'Holding · waiting for a fresh route';
    if (planError) return hold(planError);
    if (!intent || !followStep || !legs.length || now()-plannedAt > 365) return hold(wait);
    const {kind,origin,d,aim} = followStep;
    const steer = intent.aim ? -intent.aim * Math.min(intent.tracking ? .38 : .24,
      Math.max(.16,Math.abs(intent.error)*(intent.tracking ? 1.45 : 1.1))) : 0;
    if (kind === 'track' && intent.tracking) {
      if (distance(pose,origin) > .055 || now()-plannedAt > 280) return hold(wait);
      const radius = Math.max(...layout.footprint.map(p=>Math.hypot(...p)))+.055+.13;
      if (bodyHits.some(p=>Math.hypot(...p)<radius)) return hold('Turn blocked · LiDAR');
      const v = intent.allowApproach && intent.advance >= .17 ?
        Math.min(.52, intent.advance, .52-.8*Math.abs(steer)) : 0;
      if (!v && !steer) return hold(wait);
      guardMessage = '';
      return checkedMotion(v,steer);
    }
    if (aim !== intent.aim) return hold(wait);
    guardMessage = '';
    if (kind === 'wait') return hold('Waiting for turning room');
    if (kind === 'center') {
      if (!aim || !pivotOrigin || distance(pose,pivotOrigin) > .03) return hold(wait);
      if (bodyHits.some(p => Math.hypot(...p) < Math.max(...layout.footprint.map(p=>Math.hypot(...p)))+.055))
        return hold('Turn blocked · LiDAR');
      return checkedMotion(0,steer);
    }
    if (kind !== 'forward' && kind !== 'advance') return hold(wait);
    if (kind === 'advance' && (!intent.allowApproach || !aim || intent.advance < .17)) return hold(wait);
    if (kind === 'forward' && aim) return hold(wait);
    const dx=pose[0]-origin[0],dy=pose[1]-origin[1], c=Math.cos(origin[2]),s=Math.sin(origin[2]);
    const progress=dx*c+dy*s;
    if (Math.abs(angleDiff(pose[2],origin[2])) > .025 || Math.abs(dy*c-dx*s) > .015 ||
        progress < -.015 || progress >= d-.045 || intent.advance < .10) return hold(wait);
    if (bodyHits.some(([x,y])=>x>.1 && x<.42 && Math.abs(y)<.28))
      return hold('Path blocked · LiDAR ahead');
    // Forward permission is never steering permission, even if the person
    // changes direction while this reply is in flight.
    return checkedMotion(Math.min(kind==='advance' ? .32 : .52,Math.max(.22,Math.min(d-progress,intent.advance)*1.9)),0);
  }
  function command(intent) {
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
    if (directOnly) return followCommand(intent);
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
  return {start, retarget, update, setGridId, acceptPlan, command, stop: stopRoute, status: () => ({
    running, maneuver:followStep?.kind, reason: guardMessage || planMessage, nextGoal, legs, goals, loopToStart, startPose,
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
  module.exports = {createPersonFollower, personProjection, ankleClusters, locatePeople, cameraPeople, smoothPeople, getPeopleMap, createWaypointPlanner, createRouteController, gridFromPixels};
} else if (!globalThis.BOTBOX_ROUTE_LIBRARY && typeof document === 'undefined') {
  const planner = createWaypointPlanner();
  let currentId;
  self.onmessage = ({data}) => {
    if (data.map) { planner.prepare(data.map); currentId = data.map.id; }
    else if (data.mapId === currentId) self.postMessage({...planner.plan(data), generation: data.generation, mapId: currentId, homeCheck: data.homeCheck, personPlan:data.personPlan});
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
    const pointers = new Map();
    let tap = null, manualView = false, fitScale = scale;
    let resetTicket = 0;
    let resetRequest = false;
    const resetButton = find('mapReset');

    const planner = new Worker('/map.js');
    let routeRequest = false, routeLink = false, latestRouteId = null;
    const homeButton = find('comeHome');
    let home = null, homeCheck = null, homeSequence = 0, homeTrip = null;
    let telemetryAt = -Infinity;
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
    const followButton = find('followPerson');
    // Direct Follow checks are bounded local footprint tests. Run them
    // on the current grid in this tick, leaving global A* on the worker.
    const localFollow = createWaypointPlanner();
    const follower = createPersonFollower({
      now, wallClock: () => routePacketAge(0),
      requestPlan: q => {
        if (!tile || q.mapId !== tile.id) throw new Error('Map changed');
        follower.acceptPlan({...localFollow.plan(q),generation:q.generation,mapId:q.mapId});
      }
    });
    const following = () => follower.status().active;
    let followMessage = '', pendingFollow = null, focusPaused = false;
    window.addEventListener('demobot-armed', () => { followMessage = ''; routeControls(); });
    function followUI() {
      if (!followButton) return;
      const active = following();
      const caption = active ? 'Stop following' : 'Follow person';
      if (followButton.textContent !== caption) followButton.textContent = caption;
      followButton.setAttribute('aria-pressed', String(active));
      followButton.title = active ? 'Stop following immediately' : 'Follow the first person in view on Medium';
      if (active) {
        homeButton.disabled = run.disabled = edit.disabled = loopButton.disabled = resetButton.disabled = true;
        cancel.disabled = false;
        routeStatus.textContent = follower.status().reason;
      } else if (followMessage && !running) routeStatus.textContent = followMessage;
    }
    function finishFollowing(message, brake = true) {
      if (pendingFollow) {
        pendingFollow = null;
        followButton.disabled = false;
        followMessage = message;
        followUI();
      }
      if (!followButton || followButton.getAttribute('aria-pressed') !== 'true') return;
      focusPaused = false;
      follower.stop(message);
      followMessage = message;
      followButton.setAttribute('aria-pressed','false');
      if (brake) window.followDrive?.brake();
      routeControls();
      redraw();
    }
    function followIssue() {
      if (running || routeRequest || !routeLink) return 'Wait for an idle route';
      if (editing) return 'Finish editing waypoints first';
      if (!peopleVisible || document.hidden) return 'Keep the map visible';
      if (resetRequest || !layout || !peopleLocalized(tile?.id))
        return 'Waiting for map position';
      return '';
    }
    if (followButton) followButton.onclick = async () => {
      if (pendingFollow) return;
      if (following()) return finishFollowing('Following stopped');
      const issue = followIssue() || window.followDrive?.issue(true);
      if (issue || !window.followDrive) {
        followMessage = issue || 'Drive unavailable';
        followUI();
        return;
      }
      try {
        followMessage = '';
        if (sensorData.drive.level !== 1) {
          const token = pendingFollow = {};
          followButton.disabled = true;
          try {
            await window.followDrive.medium();
            for(let i=0;i<12 && token===pendingFollow && sensorData.drive.level!==1;i++)
              await new Promise(resolve=>setTimeout(resolve,40));
            if (token!==pendingFollow) return;
            const error = followIssue() || window.followDrive.issue(true);
            if (error || sensorData.drive.level!==1) throw new Error(error || 'Medium unavailable');
          } finally {
            if (token===pendingFollow) pendingFollow = null;
            followButton.disabled = false;
          }
        }
        follower.start(sensorData, layout, tile.id);
        if (!following()) throw new Error(follower.status().reason);
        peopleEnabled = true;
        peopleToggle.setAttribute('aria-pressed','true');
        peopleRequest?.abort();
        peopleRequest = null;
        feed.last = feed.camera = null;
        feed.lastFrame = null;
        syncPeople();
        followUI();
      } catch (e) {
        follower.stop();
        followMessage = e.message;
        followUI();
      }
    };
    window.addEventListener('focus', () => {
      if (!focusPaused) return;
      focusPaused = false;
      peopleRequest?.abort();
      peopleRequest = null;
      feed.last = feed.camera = null;
      syncPeople();
    });
    window.personFollow = {
      pauseForFocus() {
        if (pendingFollow) finishFollowing('Start cancelled');
        if (!following()) return;
        focusPaused = true;
        follower.miss();
        window.followDrive.brake();
        peopleRequest?.abort();
        peopleRequest = null;
        routeStatus.textContent = 'Paused · return to dashboard';
      },
      active: following,
      cancel: finishFollowing,
      command() {
        if (!following()) return null;
        const issue = followIssue();
        if (issue) { finishFollowing(issue,false); return null; }
        if (focusPaused) follower.miss();
        const motion = follower.command();
        const state = follower.status();
        if (!motion || !state.active) { finishFollowing(state.reason,false); return null; }
        if (focusPaused) {
          routeStatus.textContent = 'Paused · return to dashboard';
          return {v:0,w:0,stamp:state.stamp};
        }
        if (routeStatus.textContent !== state.reason) routeStatus.textContent = state.reason;
        return {v:motion[0],w:motion[1],stamp:state.stamp};
      },
    };

    function routeTargets() {
      const start = startPose || pose;
      return loopToStart && goals.length && start ? [...goals, start] : goals;
    }
    // During a rolling upgrade the existing process has no home field. Only trust
    // the deployment snapshot for its original odometry session and reset ticket.
    let legacyEpoch = null, legacyAttempt = -Infinity;
    function legacyHome(mapping) {
      if (!homeButton.dataset.homeSession || !Number.isInteger(resetTicket)) return;
      if (legacyEpoch === null) {
        if (now() - legacyAttempt < 2500) return;
        legacyAttempt = now();
        fetch('/api/odometry-input', {cache: 'no-store', signal: AbortSignal.timeout(2000)})
          .then(r => r.json()).then(data => { legacyEpoch = data.gyro?.epoch ?? null; }).catch(() => {});
        return;
      }
      const [epoch, ticket, x, y] = JSON.parse(homeButton.dataset.homeSession);
      if (epoch !== legacyEpoch || resetTicket < ticket || !mapping.id || !tracked || !wheelsOnline ||
          mapping.reset?.pending || window.savedMaps?.navigationBlocked) return;
      if (resetTicket === ticket) {
        home = [x, y];
        return;
      }
      const key = 'botbox.home.' + epoch + '.' + resetTicket;
      try {
        const saved = JSON.parse(localStorage.getItem(key));
        if (Array.isArray(saved) && saved.length === 2 && saved.every(Number.isFinite)) home = saved;
        else if (drive?.rpm?.every(rpm => rpm === 0)) {
          home = pose.slice(0, 2);
          localStorage.setItem(key, JSON.stringify(home));
        }
      } catch { /* Storage can be unavailable in private windows. */ }
    }
    function homeIssue() {
      if (!home || !tracked || !tile || !layout || !wheelsOnline || !routeLink ||
          window.savedMaps?.navigationBlocked || resetRequest || sensorData?.mapping?.reset?.pending)
        return 'Waiting for a verified position';
      if (running) return 'Stop the current route first';
      if (distance(pose, home) < 0.15) return 'Already home';
      return '';
    }
    function routeControls() {
      const issue = homeIssue();
      homeButton.disabled = Boolean(issue) || routeRequest;
      homeButton.title = issue || 'Return to where mapping started · ' + distance(pose, home).toFixed(1) + ' m away';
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
          (editing ? 'Tap explored floor to add waypoints.' : issue === 'Already home' ? issue : 'No waypoints');
      }
      followUI();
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
    function requestPlan(options) {
      const radius = Math.max(...layout.footprint.map(([x, y]) => Math.hypot(x, y))) + 0.055;
      planner.postMessage({mapId: tile.id, pose, obstacles, remembered: [], radius, footprint: layout.footprint, ...options});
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
      requestPlan({generation, goals: targets.slice(nextGoal), first: nextGoal, returnIndex: loopToStart ? goals.length : -1});
    }
    planner.onmessage = ({ data }) => {
      if (data.personPlan) {
        follower.acceptPlan(data);
        return;
      }
      if (data.homeCheck) {
        if (homeCheck?.id === data.homeCheck) homeCheck.resolve(data);
        return;
      }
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
      finishFollowing('Planner unavailable');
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
      localFollow.prepare(map,true);
      planner.postMessage({map});
      if (following()) follower.setGrid(geometry.id);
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
      if (following()) return finishFollowing('Following stopped');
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
    window.addEventListener('demobot-map-access', () => {
      if (window.savedMaps?.navigationBlocked) finishFollowing('Map unavailable');
      routeControls();
    });
    window.addEventListener('demobot-route-link', ({detail}) => {
      routeLink = detail.available;
      if (!routeLink) finishFollowing('Route status unavailable');
      routeControls();
    });
    window.addEventListener('demobot-route', ({detail: state}) => {
      routeLink = true;
      if (state.running) followMessage = '';
      if (state.running) finishFollowing('Route active');
      // A finished route can arrive before the first map packet on refresh.
      // Wait for a matching map before restoring its markers. Leave it complete.
      const finished = !state.running && state.goals?.length &&
        state.nextGoal >= state.goals.length + Number(Boolean(state.loopToStart));
      if (!running && finished && state.mapId && state.routeId !== latestRouteId) {
        const mapping = sensorData?.mapping;
        if (!mapping?.id || !mapping.pose || mapping.reset?.pending) return;
        // SLAM can publish another grid as the wheels settle. Confirm the same
        // stopped pose independently in the map and odometry frames.
        const samePose = (a, b) => a && b && distance(a, b) < 0.05 && Math.abs(angleDiff(a[2], b[2])) < 0.1;
        const settled = samePose(mapping.pose, state.pose) && samePose(mapping.odom_pose, state.odomPose);
        if (mapping.id !== state.mapId && !settled) {
          latestRouteId = state.routeId;
          return;
        }
      }
      const unseen = state.routeId && state.routeId !== latestRouteId;
      if (state.routeId) latestRouteId = state.routeId;
      if (!state.running && !running && !(unseen && !editing && !goals.length && state.goals?.length)) {
        routeControls();
        return;
      }
      if (state.running && !running) invalidateRoute();
      // Keep the operator's waypoint selection separate from the temporary trip home.
      if (homeTrip && !homeTrip.id && state.running && !state.loopToStart &&
          state.goals?.length === 1 && distance(state.goals[0], homeTrip.target) < 0.001)
        homeTrip.id = state.routeId;
      if (homeTrip?.id && state.routeId === homeTrip.id && !state.running) {
        running = false;
        ({goals, nextGoal, loopToStart, startPose} = homeTrip);
        homeTrip = null;
        guardMessage = state.reason?.startsWith('Arrived') ? 'Arrived home' : state.reason || 'Route stopped';
        invalidateRoute();
        planRoute();
        routeControls();
        redraw();
        return;
      }
      running = state.running;
      editing = false;
      if (Array.isArray(state.goals)) goals = state.goals;
      nextGoal = state.nextGoal || 0;
      legs = state.legs || [];
      loopToStart = Boolean(state.loopToStart);
      startPose = state.startPose || null;
      guardMessage = state.reason || (running ? 'Navigating' : 'Route stopped');
      if (homeTrip?.id && running) guardMessage = 'Coming home · ' + guardMessage;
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
      followMessage = '';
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
    homeButton.onclick = async () => {
      if (routeRequest || homeIssue()) return;
      const ticket = resetTicket, target = home.slice(), level = drive?.level;
      const checkReady = () => {
        const issue = homeIssue();
        if (issue) throw new Error(issue);
        if (ticket !== resetTicket || distance(home, target) > 0.001) throw new Error('Home changed · try again');
        if (!canDrive() || stopPending) throw new Error('Arm web controls to come home.');
        if (sentMotion || heldDirections().size || drive.rpm?.length !== 2 || !drive.rpm.every(rpm => rpm === 0))
          throw new Error('Park BotBox before coming home.');
        if (![0, 1, 2].includes(level) || drive.level !== level) throw new Error('Check drive speed.');
        if (!Number.isFinite(sensorData.mapping.pose_stamp_ms) || now() - telemetryAt > 600 || sensorData.clock_ms - sensorData.mapping.pose_stamp_ms > 600)
          throw new Error('Waiting for a fresh position.');
      };
      routeRequest = true;
      guardMessage = 'Checking route home…';
      routeControls();
      let timeout;
      try {
        checkReady();
        const result = await new Promise((resolve, reject) => {
          homeCheck = {id: ++homeSequence, resolve};
          timeout = setTimeout(() => reject(new Error('Home check timed out · try again')), 2500);
          requestPlan({homeCheck: homeCheck.id, goals: [target], first: 0, returnIndex: -1});
        });
        if (!result.legs?.length) throw new Error(result.error || 'No clear route home');
        if (distance(result.legs[0].at(-1), target) > 0.1) throw new Error('Home is blocked · clear the starting spot');
        if (result.mapId !== tile?.id) throw new Error('Map changed · try again');
        checkReady();
        if (window.robotVoice && !await window.robotVoice.revokeMotion()) throw new Error('Voice selection is still active');
        checkReady();
        homeTrip = {target, goals, nextGoal, loopToStart, startPose};
        await window.robotRoute.start({goals: [target], first: 0, loopToStart: false, level,
          startPose: pose.slice(), homeTicket: ticket});
      } catch (error) {
        if (!homeTrip?.id) homeTrip = null;
        guardMessage = error.message;
      } finally {
        clearTimeout(timeout);
        homeCheck = null;
        routeRequest = false;
        routeControls();
      }
    };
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
    function drawHome(width, height) {
      if (!home || !tile || window.savedMaps?.navigationBlocked) return;
      const [x, y] = screen(...home, width, height);
      ctx.save();
      ctx.translate(x, y);
      ctx.lineWidth = 2;
      ctx.strokeStyle = '#101b23';
      ctx.fillStyle = '#78ebca';
      ctx.beginPath();
      ctx.arc(0, 0, 11, 0, 2 * Math.PI);
      ctx.fill();
      ctx.stroke();
      ctx.fillStyle = '#101b23';
      ctx.fill(new Path2D('M-7 0 L0 -6 L7 0 H5 V5 H1.5 V1 H-1.5 V5 H-5 V0 Z'));
      ctx.restore();
    }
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
      if (!mapBounds || manualView) return;
      const { width, height } = canvas.getBoundingClientRect();
      if (!width || !height) return;
      const [x0, y0, x1, y1] = mapBounds;
      const following = follow.getAttribute('aria-pressed') === 'true' && pose;
      center.x = following ? pose[0] : (x0 + x1) / 2;
      center.y = following ? pose[1] : (y0 + y1) / 2;
      const rangeX = 2 * Math.max(x1 - center.x, center.x - x0, 0.5),
        rangeY = 2 * Math.max(y1 - center.y, center.y - y0, 0.5);
      fitScale = Math.max(0.1, Math.min((width - 48) / rangeY, (height - 48) / rangeX));
      scale = Math.min(260, fitScale * zoomBias);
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
      if (grew) frameMap();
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

    // People are a display layer only. Their coordinates are already in the map frame.
    const peopleToggle = find('mapPeople'), peopleStatus = find('mapPeopleStatus');
    let peopleVisible = false, peopleEnabled = false, people = null;
    let peopleRequest = null, peopleTimer, peopleExpiry;
    const peopleActive = () => peopleEnabled && peopleVisible && !document.hidden;
    const feed = {history:[], last:null, camera:null, lastFrame:null};
    window.addEventListener('botbox-person-frame', ({detail}) => {
      if (!peopleActive()) return;
      feed.camera = detail;
      if (following() && !peopleRequest && detail.frame > (feed.lastFrame || 0)) {
        clearTimeout(peopleTimer);
        void pollPeople();
      }
    });
    function peopleLocalized(id) {
      const mapping = sensorData?.mapping;
      const poseAge = sensorData?.clock_ms - mapping?.pose_stamp_ms + (now() - telemetryAt);
      return id > 0 && tile && tracked && wheelsOnline && !window.savedMaps?.navigationBlocked &&
        !resetRequest && !mapping?.reset?.pending && mapping?.id && poseAge >= -200 && poseAge < 600 &&
        (id === mapping.id || id === tile.id);
    }
    function showPeople(message, sample = null) {
      clearTimeout(peopleExpiry);
      people = sample;
      peopleStatus.hidden = !message;
      if (peopleStatus.textContent !== message) peopleStatus.textContent = message;
      peopleStatus.dataset.dots = String(Boolean(sample?.points.length));
      if (sample) {
        peopleExpiry = setTimeout(() => showPeople('People · Delayed'), sample.expires - now());
      }
      redraw();
    }
    async function pollPeople() {
      if (!peopleActive() || peopleRequest) return;
      const started = now(), ticket = resetTicket;
      let retrySoon = false;
      const request = peopleRequest = new AbortController();
      const timeout = setTimeout(() => request.abort(), following() ? 350 : 1200);
      try {
        const {state, points, mapId, ageMs, stamp, oldest, raw, boxCount} = await getPeopleMap(request.signal, feed, layout);
        if (request !== peopleRequest || !peopleActive() || ticket !== resetTicket) return;
        if (following() && !focusPaused && state !== 'unchanged') {
          if (state === 'unlocalized') follower.stop('Position lost');
          else if ((state === 'ok' || raw?.length || (state === 'missed' && boxCount === 0)) && peopleLocalized(mapId))
            follower.observe(points,stamp,oldest,raw,boxCount);
          else follower.miss();
          if (!following()) finishFollowing(follower.status().reason);
          else if (follower.status().paused) window.followDrive?.brake();
        }
        retrySoon = state === 'unchanged';
        if (retrySoon || state === 'missed') return;
        if (state !== 'ok') {
          const messages = {checking:'Checking…', uncertain: 'Location uncertain', unlocalized: 'Waiting for position', calibrating: 'Calibrating'};
          showPeople('People · ' + (messages[state] || 'Unavailable'));
          return;
        }
        if (!peopleLocalized(mapId)) return showPeople('People · Waiting for position');
        // Include request latency in the age budget. Expire even if the next fetch stalls.
        const expires = started + 500 - ageMs;
        if (!Number.isFinite(ageMs) || ageMs < 0 || expires <= now()) return showPeople('People · Delayed');
        if (!Array.isArray(points) || !points.every(p => p && Number.isFinite(p.x) &&
            Number.isFinite(p.y) && Number.isFinite(p.radius) && p.radius > 0)) {
          return showPeople('People · Location uncertain');
        }
        const label = points.length === 1 ? '1 person' : points.length + ' people';
        showPeople(points.length ? label + ' · Estimated' : 'No people located', {points, mapId, expires});
      } catch {
        if (request === peopleRequest) {
          if (following()) {
            follower.miss();
            window.followDrive?.brake();
            if (!following()) finishFollowing(follower.status().reason);
          }
          showPeople('People · Unavailable');
        }
      } finally {
        clearTimeout(timeout);
        if (request === peopleRequest) {
          peopleRequest = null;
          if (peopleActive()) {
            const newFrame = feed.camera?.frame > (feed.lastFrame || 0) && routePacketAge(feed.camera.boxes.poseMs) < 240;
            const delay = following() && (retrySoon || newFrame) ? 35 : Math.max(0, (following() ? 145 : 180) - (now() - started));
            peopleTimer = setTimeout(pollPeople, delay);
          }
        }
      }
    }
    function syncPeople() {
      clearTimeout(peopleTimer);
      if (!peopleActive()) {
        finishFollowing('Map hidden');
        feed.history.length = 0;
        feed.camera = feed.last = feed.lastFrame = null;
        peopleRequest?.abort();
        peopleRequest = null;
        showPeople('');
      } else {
        if (!people) showPeople('People · Checking…');
        void pollPeople();
      }
    }
    if (peopleToggle && peopleStatus && typeof IntersectionObserver !== 'undefined') {
      peopleToggle.onclick = () => {
        peopleEnabled = !peopleEnabled;
        peopleToggle.setAttribute('aria-pressed', String(peopleEnabled));
        syncPeople();
      };
      new IntersectionObserver(([entry]) => {
        peopleVisible = entry.isIntersecting;
        syncPeople();
      }).observe(canvas);
      document.addEventListener('visibilitychange', syncPeople);
    }
    function drawPeople(width, height) {
      if (!people || !peopleActive()) return;
      if (now() >= people.expires) return showPeople('People · Delayed');
      if (!peopleLocalized(people.mapId)) return showPeople('People · Waiting for position');
      ctx.save();
      for (const point of people.points) {
        const [x, y] = screen(point.x, point.y, width, height);
        ctx.beginPath();
        ctx.arc(x, y, Math.max(8, point.radius * scale), 0, Math.PI * 2);
        ctx.fillStyle = 'rgba(240, 31, 161, .20)';
        ctx.fill();
        ctx.strokeStyle = 'rgba(193, 22, 128, .65)';
        ctx.lineWidth = 1;
        ctx.stroke();
        ctx.beginPath();
        if (follower.status().target === point) {
          ctx.arc(x, y, 10, 0, Math.PI*2);
          ctx.strokeStyle = '#581137';
          ctx.lineWidth = 2;
          ctx.stroke();
          ctx.beginPath();
        }
        ctx.arc(x, y, 5, 0, Math.PI * 2);
        ctx.fillStyle = '#ff6dca';
        ctx.fill();
        ctx.lineWidth = 2;
        ctx.strokeStyle = '#39162e';
        ctx.stroke();
      }
      ctx.restore();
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
      drawHome(width, height);
      if (layout) {
        const robot = pose || [0, 0, 0];
        if (tracked) drawScan(robot, width, height);
        drawRobot(robot, width, height);
        const labels = drawSonar(robot, width, height);
        drawLabels(labels, width, height);
      }
      drawPeople(width, height);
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
      if (on) {
        manualView = false;
        frameMap();
      }
      redraw();
    }

    // Screen axes are swapped on the LiDAR canvas. Preserve the point under the
    // pointer or pinch midpoint while changing scale and applying translation.
    function mapPoint(bounds, x, y) {
      return [
        center.x + (bounds.top + bounds.height / 2 - y) / scale,
        center.y + (bounds.left + bounds.width / 2 - x) / scale,
      ];
    }
    function zoom(factor) {
      const min = Math.max(0.1, Math.min(260, fitScale * 0.3));
      const max = Math.max(min, Math.min(260, fitScale * 6));
      scale = Math.max(min, Math.min(max, scale * factor));
      zoomBias = scale / fitScale;
      redraw();
    }
    function moveView(from, to, factor = 1) {
      const bounds = canvas.getBoundingClientRect();
      const anchor = mapPoint(bounds, from.x, from.y);
      manualView = true;
      if (follow.getAttribute('aria-pressed') === 'true') setFollow(false);
      zoom(factor);
      const point = mapPoint(bounds, to.x, to.y);
      center.x += anchor[0] - point[0];
      center.y += anchor[1] - point[1];
    }

    find('mapZoomOut').onclick = () => zoom(1 / 1.3);
    find('mapZoomIn').onclick = () => zoom(1.3);
    follow.onclick = () => setFollow(follow.getAttribute('aria-pressed') !== 'true');

    // Keep the decision stable through the inertial tail of a trackpad swipe.
    let wheelAt = -Infinity, horizontal = false;
    canvas.addEventListener('wheel', event => {
      event.preventDefault();
      if (!mapBounds) return;
      tap = null;
      const unit = event.deltaMode === 1 ? 16 : event.deltaMode === 2 ? canvas.clientHeight : 1;
      const dx = event.deltaX * unit, dy = event.deltaY * unit;
      if (now() - wheelAt > 160) horizontal = Math.abs(dx) > Math.abs(dy);
      wheelAt = now();
      const cursor = {x: event.clientX, y: event.clientY};
      if (!event.ctrlKey && (event.shiftKey || horizontal)) {
        moveView(cursor, {x: cursor.x - dx, y: cursor.y - dy});
      } else {
        const delta = dy * (event.ctrlKey ? 0.01 : 0.003);
        moveView(cursor, cursor, Math.exp(-Math.max(-0.7, Math.min(0.7, delta))));
      }
    }, {passive: false});

    async function addWaypoint(x, y) {
      if (!tile || running || routeRequest || goals.length >= 24) return;
      const ticket = resetTicket;
      const point = mapPoint(canvas.getBoundingClientRect(), x, y);
      if (!await canEditDraft() || !editing || !tile || ticket !== resetTicket || goals.length >= 24) return;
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
    }
    function gesture() {
      const [a, b] = pointers.values();
      if (!b) return a;
      return {x: (a.x + b.x) / 2, y: (a.y + b.y) / 2, span: Math.max(1, Math.hypot(a.x - b.x, a.y - b.y))};
    }
    canvas.addEventListener('pointerdown', event => {
      if (event.button !== 0) return;
      event.preventDefault();
      canvas.setPointerCapture(event.pointerId);
      const point = {x: event.clientX, y: event.clientY};
      pointers.set(event.pointerId, point);
      // Defer waypoint creation until release. A second finger or drag cancels the tap.
      tap = pointers.size === 1 ? point : null;
    });
    canvas.addEventListener('pointermove', event => {
      if (!pointers.has(event.pointerId)) return;
      const point = {x: event.clientX, y: event.clientY};
      if (tap && Math.hypot(point.x - tap.x, point.y - tap.y) < 5) return;
      tap = null;
      const before = gesture();
      pointers.set(event.pointerId, point);
      const after = gesture();
      canvas.dataset.dragging = 'true';
      moveView(before, after, before.span ? after.span / before.span : 1);
    });
    for (const name of ['pointerup', 'pointercancel', 'lostpointercapture']) {
      canvas.addEventListener(name, event => {
        if (!pointers.delete(event.pointerId)) return;
        const start = tap;
        tap = null;
        if (!pointers.size) canvas.dataset.dragging = 'false';
        if (name === 'pointerup' && editing && start &&
            Math.hypot(event.clientX - start.x, event.clientY - start.y) < 5)
          return addWaypoint(start.x, start.y);
      });
    }

    function clearMap() {
      if (people) showPeople('People · Waiting for position');
      manualView = false;
      pointers.clear();
      tap = null;
      canvas.dataset.dragging = 'false';
      home = homeTrip = null;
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
      if (!wantedMap || wantedMap === tile?.id || loadingMap || performance.now() - lastMapAttempt < (following() ? 90 : 500))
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
          manualView = false;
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
      telemetryAt = now();
      if (peopleActive() && data.lidar?.stamp && data.mapping?.pose && !data.mapping.reset?.pending) {
        feed.history.push(data);
        if (feed.history.length > 7) feed.history.shift();
      }
      const lastPose = pose;
      const reset = data.mapping?.reset;
      if (reset && reset.ticket !== resetTicket) {
        finishFollowing('Map changed');
        feed.history.length = 0;
        feed.camera = feed.last = feed.lastFrame = null;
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
      const origin = data.mapping?.home;
      if (data.mapping?.home_ticket === resetTicket && !reset?.pending)
        home = Array.isArray(origin) && origin.length === 2 && origin.every(Number.isFinite) ? origin : null;
      else if (!home && data.mapping && !('home_ticket' in data.mapping)) legacyHome(data.mapping);
      if (guardMessage === 'Arrived home' && home && tracked && distance(pose, home) >= 0.2) guardMessage = '';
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
      if (following()) {
        follower.update(data,layout,tile?.id);
        if (!following()) finishFollowing(follower.status().reason);
      }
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


// The C1 samples a horizontal slice 109 mm above the floor. This approximate
// radial fit is specific to the R1's uncropped 16:9 Arducam. Fit from the
// camera mount and LiDAR/visible landmarks (post, cabinet, wheel, cone and
// bucket). Refit if the mount, lens or crop changes. Output in 1280x720 px.
function personProjection(x, y) {
  const dx = x - .080, dy = .017 - y;
  const angle = Math.atan2(dy, dx);
  const f = 685 * (1 + .048 * angle * angle);
  const scale = f / Math.hypot(dx, dy);
  return {u: 602 + f * angle, floor: 386 + .168 * scale, ankle: 386 + .059 * scale, scale};
}

function ankleClusters(scan) {
  const groups = [];
  // Unwrap the scan through zero so directly forward legs aren't split.
  for (const p of scan.map(([x, y]) => ({x, y, a: Math.atan2(y, x)})).sort((a, b) => a.a - b.a)) {
    const group = groups.at(-1), last = group?.at(-1);
    if (last && p.a - last.a < .043 && Math.hypot(p.x - last.x, p.y - last.y) < .105) group.push(p);
    else groups.push([p]);
  }
  const clusters = [];
  for (const group of groups) {
    if (group.length < 3) continue;
    const a = group[0], b = group.at(-1);
    const size = Math.hypot(a.x - b.x, a.y - b.y);
    if (size < .025 || size > .26) continue;
    const x = group.reduce((s,p) => s + p.x, 0) / group.length;
    const y = group.reduce((s,p) => s + p.y, 0) / group.length;
    const range = Math.hypot(x, y);
    if (x < .35 || range > 4.5 || group.some(p => Math.abs(Math.hypot(p.x,p.y) - range) > .105)) continue;
    clusters.push({x, y, range, ...personProjection(x, y)});
  }
  return clusters;
}

// Match only observed ankles. Box centers can land on chair wheels or a wall.
// Ignore uncertain depth and contested associations rather than picking the
// closest return in a person's entire camera frustum.
function locatePeople(boxes, legs, scan, pose) {
  const clusters = ankleClusters(scan);
  const guesses = [];
  boxes.forEach(([x0,y0,x1,y1,score], i) => {
    const joints = legs?.[i];
    if (score < .60 || y1 > .99 || !Array.isArray(joints) || joints.length !== 6) return;
    const valid = j => Array.isArray(j) && j.length === 3 && j.every(v => Number.isFinite(v) && v >= 0 && v <= 1);
    const matches = [];
    for (const side of [0,1]) {
      const foot = joints[4 + side], knee = joints[2 + side];
      if (!valid(foot) || foot[2] < .45 || !valid(knee) || knee[2] < .35 ||
          foot[1] < knee[1] || foot[0] < x0 - .025 || foot[0] > x1 + .025 ||
          foot[1] < y0 + (y1-y0)*.62 || foot[1] > y1 + .02) continue;
      const candidates = [];
      for (const c of clusters) {
        const du = Math.abs(c.u - foot[0]*1280);
        const dv = Math.abs(c.ankle - foot[1]*720);
        const floor = Math.abs(c.floor - y1*720);
        if (du > 22 + .05*c.scale || dv > 24 + .06*c.scale || floor > 26 + .055*c.scale) continue;
        const cost = Math.hypot(du/(18+.025*c.scale), dv/(19+.045*c.scale), floor/(22+.035*c.scale));
        if (cost < 1.85) candidates.push({c, cost});
      }
      candidates.sort((a,b) => a.cost-b.cost);
      if (!candidates.length) continue;
      const best = candidates[0];
      if (candidates.slice(1).some(other => other.cost < best.cost + .55 &&
          Math.abs(best.c.range-other.c.range) > .24)) continue;
      if (!matches.includes(best.c)) matches.push(best.c);
    }
    if (!matches.length) return;
    if (matches.length === 2 && Math.hypot(matches[0].x-matches[1].x,matches[0].y-matches[1].y) > .77) return;
    const center = key => matches.reduce((s,p) => s+p[key],0)/matches.length;
    const [x,y] = robotPoint(center('x'),center('y'),pose);
    guesses.push({x,y,imageX:(x0+x1)/2,imageYaw:pose[2],radius:(matches.length === 2 ? .16 : .32) + .055*center('range'), matches});
  });
  return guesses.filter(g => !guesses.some(h => g !== h && g.matches.some(c => h.matches.includes(c))))
    .map(({matches,...point}) => point);
}

// Standing-person range is approximate. Prefer the longer visible shin
// (less foreshortening) and bound it with the floor at the box bottom.
// LiDAR can refine a compatible range, never create or veto a target.
function cameraPeople(boxes,legs,scan,pose) {
  const hints = scan?.length ? locatePeople(boxes,legs,scan,pose) : [];
  const people = [];
  boxes.forEach(([left,top,right,bottom,score],i)=>{
    const j = legs?.[i], imageX = (left+right)/2;
    if (!j || score < .60 || bottom >= .99 || bottom <= .56 || right-left < .04) return;
    const valid = p => p?.length === 3 && p.every(v=>Number.isFinite(v) && v>=0 && v<=1);
    let shin = 0;
    for (const side of [0,1]) {
      const knee = j[2+side], foot = j[4+side];
      if (!valid(knee) || !valid(foot) || knee[2]<.4 || foot[2]<.45 ||
          foot[0]<left-.025 || foot[0]>right+.025 || foot[1]>bottom+.02 ||
          foot[1]<top+.75*(bottom-top) || knee[1]<top || foot[1]<=knee[1]) continue;
      shin = Math.max(shin,720*(foot[1]-knee[1]));
    }
    if (shin < 50) return;
    const u = imageX*1280-602;
    let angle = u/685;
    for(let k=0;k<3;k++) angle = u/(685*(1+.048*angle*angle));
    const focal = 685*(1+.048*angle*angle);
    // 37 cm nominal knee-to-ankle length. The second estimate uses an
    // empirical box-bottom fit for this camera, including detector padding.
    const range = Math.min(.37*focal/shin,.22*focal/(720*bottom-386));
    if (!(range > 0 && range < 4.4)) return;
    const at = r=>robotPoint(.080+r*Math.cos(angle),.017-r*Math.sin(angle),pose);
    const point = at(range);
    const hint = hints.find(h=>h.imageX===imageX && Math.hypot(h.x-point[0],h.y-point[1])<.45);
    const cam = at(0);
    const refined = hint ? range+.20*(Math.hypot(hint.x-cam[0],hint.y-cam[1])-range) : range;
    const [x,y] = at(refined);
    people.push({x,y,imageX,imageYaw:pose[2],radius:.40+.03*range});
  });
  return people;
}

function smoothPeople(last, points, frame, observation, stamp, ticket) {
  const valid = last && ticket === last.ticket && stamp > last.stamp && stamp - last.stamp < 470;
  const shown = [];
  if (valid && frame !== last.frame && observation !== last.observation) {
    const available = new Set(last.points);
    for (const p of points) {
      const distance = q => Math.hypot(p.x-q.x, p.y-q.y);
      const prev = [...available].sort((a,b) => distance(a)-distance(b))[0];
      if (!prev || distance(prev) > .18 + .00155*(stamp-last.stamp)) continue;
      available.delete(prev);
      shown.push({...p, x:.72*p.x+.28*prev.x, y:.72*p.y+.28*prev.y});
    }
  }
  return {points, shown, frame, observation, stamp, ticket};
}


// Camera frames and scans arrive independently. Join on the Pi clock rather
// than the time a video frame finished downloading to a particular browser.
async function getPeopleMap(signal, feed, layout) {
  const unavailable = {state:'unavailable'};
  if (!layout || !feed.history.length) return {state:'checking'};
  const head = feed.history.at(-1);
  if (!head.mapping?.pose || !head.mapping?.wheels_online || head.mapping.reset?.pending ||
      window.savedMaps?.navigationBlocked) return {state:'unlocalized'};
  const started = performance.now();
  let {frame, boxes} = feed.camera || {};
  if (boxes && frame <= feed.lastFrame && routePacketAge(boxes.poseMs) < 265)
    return {state:'unchanged'};
  if (!boxes || frame <= feed.lastFrame || routePacketAge(boxes.poseMs) > 265) {
    // Map-only views don't have a running video stream. Read one annotated
    // frame, leaving camera visibility and its separate display toggle alone.
    const r = await fetch('/api/camera.jpg', {
      headers:{'X-BotBox-People':'1'}, cache:'no-store', priority:'low', signal
    });
    if (!r.ok) return unavailable;
    frame = Number(r.headers.get('X-Frame-Id'));
    boxes = parsePersonBoxes(r.headers.get('X-Person-Boxes'));
    // Only headers are needed. Do not hold up a newer stream detection
    // waiting for a full-resolution fallback JPEG to finish downloading.
    void r.arrayBuffer().catch(()=>{});
    if (feed.camera?.frame > (feed.lastFrame || 0) &&
        (!boxes?.poseMs || feed.camera.frame >= frame)) ({frame,boxes}=feed.camera);
  }
  if (signal.aborted) return unavailable;
  if (frame && frame <= feed.lastFrame) return {state:'unchanged'};
  if (!boxes?.poseMs || !frame) {
    if (feed.last && routePacketAge(feed.last.stamp) < 350) return {state:'missed'};
    return unavailable;
  }
  const stamp = boxes.poseMs;
  if (feed.last && stamp <= feed.last.stamp) return {state:'unchanged'};
  const latest = feed.history.at(-1);
  if (!latest || latest.mapping?.reset?.ticket !== head.mapping.reset?.ticket ||
      latest.mapping?.reset?.pending || window.savedMaps?.navigationBlocked) return {state:'unlocalized'};
  // The detector receives the most recent frame from a 15Hz source.
  const when = stamp-33;
  const t = feed.history.reduce((best,cur) =>
    Math.abs(cur.mapping.pose_stamp_ms-when) < Math.abs(best.mapping.pose_stamp_ms-when) ? cur : best);
  const m = t.mapping;
  // A Medium steering command contributes up to +/-9 RPM. Use the matched
  // pose yaw for these frames and omit any unaligned range hints.
  const rpm = t.drive?.rpm;
  const pivot = rpm?.length === 2 && rpm.every(Number.isFinite) && t.drive.level===1 &&
    Math.abs(rpm[0]-rpm[1])<=20 && rpm.every(n=>Math.abs(n)<=24) &&
    Math.abs(rpm[0]-rpm[1])>8;
  // Wait briefly for matching pose telemetry instead of dropping this frame.
  if (m.pose_stamp_ms < when-(pivot ? 125 : 210) && when-m.pose_stamp_ms < 300 && routePacketAge(stamp)<205)
    return {state:'unchanged'};
  const oldest = Math.min(m?.pose_stamp_ms,stamp-67);
  const age = routePacketAge(oldest);
  if (!Number.isFinite(age) || age < -60 || age > 460 ||
      Math.abs(m.pose_stamp_ms-when)>(pivot ? 125 : 210) || !m.pose || !m.wheels_online || !m.id ||
      m.reset?.ticket !== latest.mapping.reset?.ticket ||
      !Array.isArray(rpm) || rpm.length!==2 || !rpm.every(Number.isFinite) || (!pivot && Math.abs(rpm[0]-rpm[1]) > 8)) {
    feed.last = null;
    return {state:'uncertain'};
  }
  feed.lastFrame = frame;
  const scan = !pivot && t.lidar?.points?.length && Math.abs(t.lidar.stamp*1000-when)<=155
    ? projectScan(t,layout,null).scan : [];
  const points = cameraPeople(boxes,boxes.legs,scan,m.pose);
  // Occupancy revisions within this reset share world coordinates.
  // Retain the observation across a normal redraw, never a pose jump.
  const mapId = latest.mapping.id;
  if (!mapId || !latest.mapping.pose || m.id>mapId || distance(m.pose,latest.mapping.pose)>.30 ||
      Math.abs(angleDiff(m.pose[2],latest.mapping.pose[2]))>.35) return {state:'uncertain'};
  if (!points.length && feed.last?.shown.length && stamp-feed.last.stamp < 315)
    return {state:'missed',stamp,oldest,mapId,points:[],raw:[],boxCount:boxes.length};
  feed.last = smoothPeople(feed.last,points,frame,stamp,stamp,m.reset?.ticket);
  return {
    state:boxes.length && !feed.last.shown.length ? 'uncertain' : 'ok',
    points:feed.last.shown, mapId, stamp, oldest, raw:points, boxCount:boxes.length,
    ageMs:Math.max(0,age-(performance.now()-started))
  };
}


// A short-lived moving waypoint. Never hand a person to the persistent route
// service: the open page must continually confirm both sight and clearance.
function createPersonFollower({requestPlan, now, wallClock}) {
  let intent = null, lastMode = null, settleAt = null;
  const route = createRouteController({requestPlan:q=>requestPlan({...q,...intent}), now, wallClock, directOnly:true});
  let active = false, target = null, updated = 0, deadline = 0, ticket, waitingGrid = null;
  let reason = '', current, gridId, lastTick, lastPose, segment, lastSeen, locked = false;
  let gap = null, vx = 0, vy = 0;
  let level, forward = null, dropout = null, frameStamp = 0;
  function stop(message = 'Following stopped') {
    route.stop(message);
    active = false;
    forward = dropout = gap = intent = null;
    vx = vy = 0;
    target = segment = null;
    locked = false;
    reason = message;
    return null;
  }
  function start(data, geometry, id) {
    if (active) return;
    const m = data?.mapping;
    if (!id || !m?.pose || !m.wheels_online || m.reset?.pending || !geometry ||
        !data.drive?.armed || ![0,1].includes(data.drive.level) || !data.drive.rpm?.every(n => n === 0))
      throw new Error('Park and arm web controls');
    level = data.drive.level;
    target = segment = null;
    ticket = m.reset?.ticket;
    lastPose = m.pose;
    updated = lastTick = now();
    lastSeen = 0;
    lastMode = settleAt = null;
    waitingGrid = null;
    gridId = id;
    deadline = frameStamp = 0;
    locked = false;
    active = true;
    reason = 'Looking for a person…';
    update(data, geometry, id);
  }
  function update(data, geometry, id) {
    if (!active) return;
    const m = data?.mapping, d = data?.drive;
    if (!id || !m?.pose || !m.wheels_online || !m.id || m.reset?.ticket !== ticket || m.reset?.pending ||
        distance(lastPose,m.pose) > .30 || Math.abs(angleDiff(lastPose[2],m.pose[2])) > .35 ||
        gridId && id < gridId) return stop('Position lost');
    if (!d?.armed || !d.online || d.level !== level || d.fault || d.estop || data.ultrasonic_stop)
      return stop(data.ultrasonic_stop || 'Drive unavailable');
    lastPose = m.pose;
    current = data;
    updated = now();
    setGrid(id);
    route.update(data, geometry);
  }
  function setGrid(id) {
    if (!active || !current) return;
    if (!id || id < gridId) return stop('Position lost');
    if (id !== current.mapping.id) waitingGrid ??= now();
    else waitingGrid = null;
    gridId = id;
    route.setGridId(id);
  }
  // Waiting preserves the operator's Follow session, never a motion plan.
  function miss() {
    if (!active || !locked) return;
    if (!gap) {
      gap = {until:Math.min(dropout?.start ?? now(),deadline)+1000, candidate:null};
      route.stop('Waiting for person');
      forward = dropout = segment = intent = null;
    }
    gap.candidate = null;
    reason = 'Paused · looking for person';
  }
  function observe(points, stamp, oldest, allPoints, boxCount) {
    if (!active) return;
    const t = now(), age = wallClock()-oldest;
    if (locked && !gap && (t >= deadline || stamp-lastSeen > 420 || wallClock()-lastSeen > 450)) miss();
    const valid = p => p && [p.x,p.y,p.radius].every(Number.isFinite) && p.radius > 0;
    if (!Number.isSafeInteger(stamp) || !Number.isFinite(oldest) || oldest > stamp ||
        !Number.isFinite(age) || age < -50 || age >= 380 || stamp <= frameStamp ||
        !Array.isArray(points) || !points.every(valid) ||
        (allPoints && (!Array.isArray(allPoints) || !allPoints.every(valid)))) return miss();
    frameStamp = stamp;
    const raw = allPoints || points;
    boxCount ??= raw.length;
    // Only a successfully processed empty frame can bridge a detection gap.
    // Leave the confirmed target, timestamp and waypoint untouched.
    if (!points.length && !raw.length && !boxCount && forward && !gap &&
        forward.stamp === lastSeen && t-forward.at <= 220 && waitingGrid === null &&
        intent?.advance >= .45 && ['track','forward'].includes(route.status().maneuver)) {
      dropout ??= {start:t,pose:lastPose.slice(),frames:0};
      if (++dropout.frames <= 2) {
        reason = 'Following · last position';
        return;
      }
    }
    const dist = (a,b) => Math.hypot(a.x-b.x,a.y-b.y);
    const dt = (stamp-lastSeen)/1000;
    let p;
    if (gap) {
      // For a short gap prefer the previous track. After that, require a
      // single consistently localized person before acquiring a new track.
      const nearbyOnly = t <= gap.until;
      const horizon = Math.min(dt,.65);
      const expected = {x:target.x+vx*horizon,y:target.y+vy*horizon};
      const nearby = q => !nearbyOnly || (dist(q,expected) <= Math.min(.95,.26+dt*.94) &&
        dist(q,target) <= Math.min(1.45,.22+dt*1.6));
      const candidates = raw.filter(nearby);
      if (candidates.length !== 1 || (!nearbyOnly && boxCount !== 1)) return miss();
      const q = candidates[0];
      if (raw.some(other=>other !== q && dist(q,other)<.90)) return miss();
      const prev = gap.candidate;
      const delta = stamp-(prev?.stamp ?? 0);
      const count = prev && delta <= 400 && dist(prev.q,q) <= .16+.0016*delta ? prev.count+1 : 1;
      gap.candidate = {q,stamp,count,nearby:nearbyOnly || (count>1 && prev.nearby)};
      reason = 'Paused · confirming person';
      if (count < (gap.candidate.nearby ? 2 : 3)) return;
      const matches = points.filter(other=>dist(q,other)<.23 && nearby(other));
      if (matches.length !== 1) return miss();
      p = matches[0];
      gap = null;
      vx = vy = 0;
    } else {
      if (!points.length) return miss();
      const candidates = locked ? points.filter(q => dist(target,q) <= .15+1.6*dt) : [points[0]];
      if (candidates.length !== 1) return miss();
      p = candidates[0];
      if (points.some(q => q !== p && dist(p,q)<.90) ||
          raw.filter(q => dist(p,q)<.80).length>1 ||
          (dropout && (boxCount !== 1 || raw.length !== 1 || dist(p,raw[0]) >= .23))) return miss();
      if (locked && dt >= .07) {
        vx = .55*vx+.45*(p.x-target.x)/dt;
        vy = .55*vy+.45*(p.y-target.y)/dt;
      }
    }
    dropout = null;
    target = p;
    lastSeen = stamp;
    deadline = t+Math.min(380,460-Math.max(age,0));
    locked = true;
  }
  function acceptPlan(data) {
    if (!active || !locked || gap) return;
    route.acceptPlan(data);
  }
  function command() {
    if (!active) return null;
    const t = now();
    if (t-lastTick > 320 || t-updated > 270) return stop('Updates delayed');
    const previous = forward;
    forward = null;
    if (locked && !gap && t >= deadline) miss();
    lastTick = t;
    const m = current.mapping, d = current.drive;
    if (![current.clock_ms, m.pose_stamp_ms,m.pose_received_ms,current.lidar?.stamp*1000]
        .every(s => Number.isFinite(s) && wallClock()-s >= -100 && wallClock()-s < 430) ||
        !current.ros?.online || !current.lidar?.id || !(current.lidar.points?.length >= 15))
      return stop('Sensor data delayed');
    // Wheel speed arrives on a separate ~500ms poll. Its age budget is
    // independent of the faster scan/pose checks and target deadline.
    const rpmAge = wallClock()-d.rpm_stamp_ms;
    if (!Number.isFinite(d.rpm_stamp_ms) || rpmAge < -100 || rpmAge > 850 ||
        d.rpm?.length !== 2 || !d.rpm.every(Number.isFinite)) return stop('Wheel feedback delayed');
    if (waitingGrid !== null) {
      if (dropout) miss();
      if (t-waitingGrid > 450) return stop('Map delayed');
      reason = 'Checking map…';
      return [0,0];
    }
    if (!locked || gap) return [0,0];
    const r = Math.hypot(target.x-lastPose[0],target.y-lastPose[1]);
    const bearing = Math.atan2(target.y-lastPose[1],target.x-lastPose[0]);
    if (r < .95) {
      miss();
      reason = 'Paused · person too close';
      return [0,0];
    }
    if (r > 4.5 || Math.abs(angleDiff(bearing,lastPose[2])) > .89) {
      miss();
      return [0,0];
    }
    const floorAngle = angleDiff(bearing,lastPose[2]);
    // Account for rotation since capture. Center the matched camera box,
    // independently of the offset between the lens and the wheel axle.
    const hasImage = Number.isFinite(target.imageX) && Number.isFinite(target.imageYaw);
    const error = hasImage ? angleDiff(target.imageYaw + Math.atan((.5-target.imageX)*1280/685),lastPose[2]) : floorAngle;
    const aim = Math.abs(error) > (intent?.aim ? .028 : .057) ? Math.sign(error) : 0;
    const spacing = 1.50 + Math.max(0,target.radius-.35);
    const projected = r*Math.cos(floorAngle);
    const budget = Math.min(.85,Math.max(0,projected-spacing));
    const allowApproach = Math.abs(floorAngle)<.35 && Math.abs(error)<.36 &&
      Math.abs(r*Math.sin(floorAngle)) < .72;
    if (dropout) {
      // Never start, turn, extend the endpoint or bypass a clearance check
      // based on a missing detection. Reuse the last good command timestamp.
      const remaining = (segment[0]-lastPose[0])*Math.cos(lastPose[2]) +
        (segment[1]-lastPose[1])*Math.sin(lastPose[2]);
      if (previous && !aim && allowApproach && budget >= .40 && remaining > .10 &&
          distance(dropout.pose,lastPose) < .04 && wallClock()-lastSeen < 390 &&
          ['track','forward'].includes(route.status().maneuver)) {
        const motion = route.command(intent);
        if (motion?.[0] > 0 && motion[1] === 0) {
          const speed = Math.min(level ? .14 : .28,previous.speed,motion[0]);
          forward = {at:t,stamp:lastSeen,speed};
          return [speed,0];
        }
        const state = route.status();
        if (!state.running) return stop(state.reason);
      }
      miss();
      return [0,0];
    }
    const movingForward = segment && (!intent?.aim || route.status().maneuver === 'advance');
    const advance = budget >= (movingForward ? .17 : .32) && allowApproach ? budget : 0;
    if (!aim && !advance) {
      route.stop('Holding distance');
      segment = intent = null;
      reason = allowApproach ? 'Holding distance' : 'Waiting for alignment';
      return [0,0];
    }
    const goal = robotPoint(advance,0,lastPose);
    const changed = !intent || intent.advance-advance > .18 || aim !== intent.aim || allowApproach !== intent.allowApproach ||
      Boolean(advance) !== Boolean(intent.advance);
    intent = {aim, error, advance, allowApproach, tracking:level===1};
    if (!segment) {
      route.start({goals:[goal],level});
      segment = goal;
    } else if (route.status().maneuver === 'track') {
      segment = goal;
    } else if (changed || (aim && distance(segment,goal) > .075)) {
      route.retarget(goal);
      segment = goal;
    }
    // Straight steps already replan every 200 ms with the latest budget.
    // A range update alone cannot extend the current clearance grant.
    if (!aim) segment = goal;
    const motion = route.command(intent), state = route.status();
    if (!motion || !state.running) return stop(state.reason || 'Following stopped');
    if (motion[0] === 0 && motion[1] === 0) {
      if (state.reason === 'Waiting for turning room' || /^(Path|Turn) blocked/.test(state.reason)) {
        reason = state.reason;
        return [0,0];
      }
      if (state.reason !== 'Holding · waiting for a fresh route' && !state.reason.startsWith('Holding · waiting for verified turning'))
        return stop(state.reason || 'Path blocked');
      reason = 'Checking path…';
      return [0,0];
    }
    const mode = motion[0] ? 'forward' : 'pivot';
    if (state.maneuver !== 'track' && lastMode && mode !== lastMode) {
      // Don't carry forward velocity into a pivot (or yaw into a nudge).
      // Wait for stopped wheels and a plan from the settled pose.
      settleAt ??= wallClock();
      if (d.rpm_stamp_ms <= settleAt || d.rpm.some(n=>n!==0)) {
        if (wallClock()-settleAt > 1300) return stop('Wheels did not settle');
        reason = 'Waiting for wheels to stop';
        return [0,0];
      }
      route.stop('Rechecking clearance');
      segment = intent = lastMode = settleAt = null;
      return [0,0];
    }
    if (['track','forward'].includes(state.maneuver) && motion[0]>0 && !motion[1]) forward = {at:t,stamp:lastSeen,speed:motion[0]};
    lastMode = motion[0] && motion[1] ? 'curve' : mode;
    settleAt = null;
    reason = state.maneuver === 'center' ? 'Centering person' :
      state.maneuver === 'advance' ? 'Moving to turning space' : 'Following · ' + r.toFixed(1) + ' m';
    // Use Medium for tracking, retaining the slower turning-space nudge.
    const scale = level ? 2 : 1;
    const cap = state.maneuver === 'advance' ? .32/scale : Math.min(.52,Math.max(.18,budget));
    return [Math.min(cap,Math.max(0,motion[0])),Math.max(-.38,Math.min(.38,motion[1]))];
  }
  return {start, stop, update, setGrid, observe, miss, command, acceptPlan,
    status: () => ({active, target, reason, stamp:lastSeen, deadline, segment, paused:Boolean(gap)})};
}
