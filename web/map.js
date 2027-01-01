'use strict';

// The inner point is a steering target. Only the outer radius and the
// original heading tolerance determine whether a loop really completed.
const returnGoal = Object.freeze({pivot: .02, aim: .03, radius: .05, heading: Math.PI / 36, recheck: .07, capture: .20});

// This script also runs as the map's planning worker.
const preferredSideGap = .18;
// Reserve the smaller margin only for a verified, straight-only crossing.
const passageSideGap = .10;
// A forward exit must fit the entire padded turn disk within the same
// near-field range used to project raw obstacle hits. Re-evaluate each plan.
const localLidarRange = 2.5;
const exitReach = radius => localLidarRange - radius - .03;

// Preserve native extents only at wall edges on downsampled 1 cm maps.
// A zero entry means the entire non-free tile stays blocked. Unknown-only
// tiles stay solid; a mixed tile includes every unknown and occupied pixel
// in a single conservative rectangle. Offsets are in native cells, inset
// from the left, right, bottom and top edges respectively.
function indexWallEdges(grid, stride, blocked) {
  if (stride < 4 || stride > 7 || grid.step !== .01*stride) return grid;
  const {width, free, unknown} = grid;
  const edges = new Uint16Array(free.length);
  for (let i=0; i<free.length; i++) {
    if (free[i] || unknown[i]) continue;
    const x = (i%width)*stride, y = Math.floor(i/width)*stride, last = stride-1;
    if (blocked(x,y) && blocked(x+last,y+last)) continue;
    let left=stride, right=stride, bottom=stride, top=stride;
    for (let v=0; v<stride; v++) for (let u=0; u<stride; u++) {
      if (!blocked(x+u,y+v)) continue;
      left = Math.min(left,u);
      right = Math.min(right,last-u);
      bottom = Math.min(bottom,v);
      top = Math.min(top,last-v);
    }
    if (left<stride) edges[i] = left | right<<4 | bottom<<8 | top<<12;
  }
  grid.edges = edges;
  return grid;
}

// Certify the ENTIRE candidate square, including diagonal corner joins,
// against the padded disk. Only the thin band rejected by cell rounding
// needs this test. Nearby blocks are visited first for early rejection.
function refinePassages(map, clearance, radius, open) {
  const {width:w, height:h, edges, free, step} = map;
  const stride = Math.round(step/.01), reach = Math.floor(radius)+1;
  if (!edges || edges.length!==free.length || !(radius>0 && reach<=16)) return;
  const offsets = [], limit = (radius*stride)**2 + 1e-8;
  for (let y=-reach; y<=reach; y++) for (let x=-reach; x<=reach; x++) {
    const dx = Math.max(0,Math.abs(x)-1)*stride, dy = Math.max(0,Math.abs(y)-1)*stride;
    if (dx*dx+dy*dy <= limit) offsets.push({offset:y*w+x,dx,dy,x,y});
  }
  offsets.sort((a,b)=>a.dx*a.dx+a.dy*a.dy-b.dx*b.dx-b.dy*b.dy);
  cells: for (let i=0; i<open.length; i++) {
    if (open[i] || clearance[i]<=radius) continue;
    const x=i%w, y=Math.floor(i/w);
    if (x<=reach || x>=w-1-reach || y<=reach || y>=h-1-reach) continue;
    for (let k=0; k<offsets.length; k++) {
      const a=offsets[k], j=i+a.offset;
      if (free[j]) continue;
      const e=edges[j];
      if (!e) continue cells;
      const dx=a.dx+(a.x>0 ? e&15 : a.x<0 ? (e>>4)&15 : 0);
      const dy=a.dy+(a.y>0 ? (e>>8)&15 : a.y<0 ? e>>12 : 0);
      if (dx*dx+dy*dy<=limit) continue cells;
    }
    open[i]=1;
  }
}

function createWaypointPlanner() {
  let map;
  let clearance;
  let passageCache;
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
  function prepare(input, checksOnly = false) {
    map = input;
    passageCache = null;
    if (checksOnly) return; // Follow builds a small local grid only on demand.
    clearance = distanceField(map.width,map.height,map.free);
  }
  function distanceField(w,h,free) {
    const clearance = new Float32Array(w * h);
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
    return clearance;
  }
  // A small heading correction is not a grant to spin freely. Check the
  // actual convex hull at 2 degree intervals, including braking in either
  // direction. Inflate by the maximum arc between samples. A non-free
  // cell is tested as its circumscribed disk, including unknown cells.
  function sweepClear(request, angle, followTravel = null) {
    const body = request.footprint, pose = request.pose;
    const local = followTravel !== null, travel = followTravel ?? 0;
    if (!body || body.length < 3 || body.length > 32 || !pose.every(Number.isFinite) ||
        !body.every(p => p.length === 2 && p.every(Number.isFinite)) ||
        !Number.isFinite(angle) || Math.abs(angle) > 4*Math.PI/180) return false;
    const radius = Math.max(...body.map(p => Math.hypot(...p)));
    const planes = [];
    for (let i=0; i<body.length; i++) {
      const [x,y] = body[i], [u,v] = body[(i+1)%body.length];
      const len = Math.hypot(u-x,v-y);
      if (!(len > 0)) return false;
      const nx = (y-v)/len, ny = (u-x)/len, b = nx*x + ny*y;
      // Require the configured clockwise convex chassis containing the axle.
      if (b <= 0 || body.some(([a,c]) => nx*a + ny*c > b+1e-8)) return false;
      planes.push([nx,ny,b]);
    }
    // A Follow grant covers steering in either direction, including braking
    // after a reversal. Recheck against each new pose, grid and scan.
    const degree = Math.PI/180, step = 2*degree, reserve = (local ? 28 : 12)*degree;
    const lo = Math.min(0,angle)-reserve, hi = Math.max(0,angle)+reserve;
    const count = Math.ceil((hi-lo)/step);
    // 55 mm stand-off, 30 mm pivot error, another 30 mm for braking.
    const margin = .055 + .030 + .030 + radius*step/2;
    const rotations = [];
    for (let i=0; i<=count; i++) {
      const delta = lo + (hi-lo)*i/count, h = pose[2] + delta;
      // Bound every forward arc by projecting the entire distance onto
      // each edge normal at the most adverse allowed heading. Include zero
      // translation for a pivot. This path never permits reverse.
      const expanded = travel ? planes.map(([nx,ny,b])=>{
        const normal = Math.atan2(ny,nx)+delta;
        const angle = Math.abs(Math.atan2(Math.sin(normal),Math.cos(normal)));
        const extra = Math.max(0,Math.cos(Math.max(0,angle-reserve)));
        return [nx,ny,b+travel*extra];
      }) : planes;
      rotations.push([Math.cos(h),Math.sin(h),expanded]);
    }
    function overlaps(dx,dy,extra) {
      if (![dx,dy,extra].every(Number.isFinite) || extra < 0) return true;
      if (dx*dx + dy*dy > (radius+margin+travel+extra)**2) return false;
      for (const [c,s,edges] of rotations) {
        const x = dx*c+dy*s, y = dy*c-dx*s;
        if (edges.every(([nx,ny,b]) => nx*x+ny*y <= b+margin+extra)) return true;
      }
      return false;
    }
    for (const hit of [...request.obstacles,...(request.remembered || [])])
      if (overlaps(hit[0]-pose[0],hit[1]-pose[1],hit[2] ?? 0)) return false;
    const [gx,gy] = gridPoint(pose), {width,height,free,step:cellSize} = map;
    const bound = (radius+margin+travel)/cellSize, extra = Math.SQRT1_2*cellSize;
    if (![gx,gy,bound].every(Number.isFinite) || bound > (local ? 80 : 64) ||
        gx-bound <= 0 || gy-bound <= 0 || gx+bound >= width || gy+bound >= height) return false;
    const c = Math.cos(map.origin[2]), s = Math.sin(map.origin[2]);
    for (let y=Math.floor(gy-bound); y<=Math.floor(gy+bound); y++) {
      for (let x=Math.floor(gx-bound); x<=Math.floor(gx+bound); x++) {
        if (free[y*width+x] === 1) continue;
        const dx=(x+.5-gx)*cellSize, dy=(y+.5-gy)*cellSize;
        if (overlaps(dx*c-dy*s,dx*s+dy*c,extra)) return false;
      }
    }
    return true;
  }
  // Bound a circular approach by its chord plus the maximum bow away
  // from that chord. Use the entire chassis disk at every point so the
  // outside rear corner, braking distance and both pose frames fit too.
  function arcClear(from, to, radius, live, memory) {
    const {width,height,step,free,origin}=map;
    if (!free || free.length!==width*height || !(step>=.0099 && step<=.2) ||
        !origin?.every(Number.isFinite) || !(radius>0 && radius<=1)) return false;
    const [ax,ay]=gridPoint(from), [bx,by]=gridPoint(to);
    const dx=bx-ax, dy=by-ay, square=dx*dx+dy*dy;
    if (!(square>0 && square<=256*256)) return false;
    function touches(x,y,r) {
      x-=ax; y-=ay;
      const t=Math.max(0,Math.min(1,(x*dx+y*dy)/square));
      return (x-t*dx)**2+(y-t*dy)**2<=r*r;
    }
    // Include the entire cell, even if just a corner touches the sweep.
    const r=radius/step+Math.SQRT1_2;
    const x0=Math.floor(Math.min(ax,bx)-r), x1=Math.floor(Math.max(ax,bx)+r);
    const y0=Math.floor(Math.min(ay,by)-r), y1=Math.floor(Math.max(ay,by)+r);
    if (x0<0 || y0<0 || x1>=width || y1>=height) return false;
    for (let y=y0;y<=y1;y++) for (let x=x0;x<=x1;x++)
      if (free[y*width+x]!==1 && touches(x+.5,y+.5,r)) return false;
    for (const hits of [live,memory]) for (const hit of hits) {
      const [x,y]=gridPoint(hit), extra=hit[2]??0;
      if (![x,y,extra].every(Number.isFinite) || extra<0 || touches(x,y,(radius+extra)/step)) return false;
    }
    return true;
  }
  function plan(request, checkStraightOnly = false, audit = null) {
    const { width: w, height: h, step } = map;
    const radius = request.radius / step;
    let open = null;
    if (!request.directOnly && !checkStraightOnly) {
      const minClearance = radius * 1.083 + .71;
      const refine = request.allowPartial && request.footprint && map.edges;
      if (refine && passageCache?.radius===radius) open=passageCache.open.slice();
      else {
        open = new Uint8Array(clearance.length);
        for (let i=0; i<open.length; i++) open[i] = clearance[i] > minClearance;
        if (refine) {
          refinePassages(map,clearance,radius,open);
          // Cache only the static floor. Reapply live and remembered hits
          // to a private copy on every request, even on the same revision.
          passageCache = {radius,open:open.slice()};
        }
      }
    }
    if (open) for (const obstacle of [...request.obstacles, ...(request.remembered || [])]) {
      const [cx, cy] = cell(obstacle);
      const inflation = Math.max(radius, (obstacle[2] || 0) / step) + 1;
      const r = Math.ceil(inflation);
      for (let y = Math.max(0, cy - r); y <= Math.min(h - 1, cy + r); y++)
        for (let x = Math.max(0, cx - r); x <= Math.min(w - 1, cx + r); x++)
          if ((x - cx) ** 2 + (y - cy) ** 2 <= inflation ** 2) open[y * w + x] = 0;
    }
    const index = ([x, y]) => (x >= 0 && x < w && y >= 0 && y < h ? y * w + x : -1);
    function visible(a, b, grid) {
      const {w,open} = grid;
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
    const full = {w,h,open};
    function search(start, goal, budget = Infinity, grid = full) {
      const {w,h,open} = grid;
      if (visible(start, goal, grid)) return [start, goal];
      const costs = new Float64Array(w * h).fill(Infinity),
        parent = new Int32Array(w * h).fill(-1);
      const closed = new Uint8Array(w * h),
        heap = [], scores = [];
      const gx = goal % w,
        gy = Math.floor(goal / w);
      function push(i, score) {
        // Parallel numeric arrays avoid allocating a pair for every
        // relaxation on a long search. Keep the same cost and tie ordering.
        let n = heap.length;
        while (n > 0) {
          const p = (n - 1) >> 1;
          if (scores[p] <= score) break;
          heap[n] = heap[p];
          scores[n] = scores[p];
          n = p;
        }
        heap[n] = i;
        scores[n] = score;
      }
      function pop() {
        const i = heap[0], last = heap.pop(), score = scores.pop();
        if (heap.length) {
          let n = 0;
          while (n * 2 + 1 < heap.length) {
            let child = n * 2 + 1;
            if (child + 1 < heap.length && scores[child + 1] < scores[child]) child++;
            if (score <= scores[child]) break;
            heap[n] = heap[child];
            scores[n] = scores[child];
            n = child;
          }
          heap[n] = last;
          scores[n] = score;
        }
        return i;
      }
      costs[start] = 0;
      push(start, 0);
      while (heap.length) {
        const i = pop();
        if (closed[i]) continue;
        if (--budget < 0) {
          if (grid.guideClearance) grid.exhausted=true;
          return null;
        }
        if (i === goal) {
          const path = [i];
          while (path[path.length - 1] !== start) path.push(parent[path[path.length - 1]]);
          path.reverse();
          if (grid.guideClearance) return path;
          const corners = [start];
          let a = 0;
          while (a < path.length - 1) {
            let b = a + 1;
            while (b + 1 < path.length && visible(path[a], path[b + 1], grid)) b++;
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
            // Bias guide bends away from both mapped and observed obstacles.
            const next = costs[i] + (dx && dy ? Math.SQRT2 : 1) +
              (grid.guideClearance ? Math.max(0,radius+2-grid.guideClearance[j]) : 0);
            if (next < costs[j]) {
              costs[j] = next;
              parent[j] = i;
              push(j, next + Math.hypot(gx - x - dx, gy - y - dy));
            }
          }
      }
      if (grid===full) reachable = closed;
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
    // The native pixel is still occupied. Test its entire square, not just
    // its centre. Keep the coarse A* grid, live guards, voice and Follow
    // unchanged. An ambiguous or incomplete block has no such refinement.
    const stride = Math.round(step/.01);
    let passageSweep=false, nextBlocked=null;
    let projectedHits;
    function nativeSquare(x,y,i) {
      // The straight-exit verifier must project exactly the same occupied
      // square as the worker. Reject missing, mixed and incomplete detail.
      const exitProof = checkStraightOnly==='exit' || (checkStraightOnly==='pivot' && request.exitRelease);
      if (passageSweep || request.directOnly || (!exitProof && (!request.allowPartial || checkStraightOnly)) ||
          i<0 || map.single?.length!==map.free.length || !map.single[i] || map.unknown?.[i] || stride<2 ||
          stride>15 || Math.abs(step-.01*stride)>1e-9) return null;
      const bit=map.single[i]-1;
      if (bit<0 || bit>=stride*stride) return null;
      return [x+(bit%stride+.5)/stride,y+(Math.floor(bit/stride)+.5)/stride,.5/stride];
    }
    function cellSource(x,y,i) {
      const [cx,cy,half]=nativeSquare(x,y,i) || [x+.5,y+.5,.5];
      const p=robotPoint(cx*step,cy*step,map.origin);
      return {...describeBlocker(request.pose,p,i<0?'outside-map':map.unknown?.[i]?'unknown':'occupied',[x,y]),
        cellSizeM:2*half*step, gridId:request.mapId};
    }
    function blocker(point, extra = 0, report = null) {
      const r = request.radius + extra;
      let nearestHit = Infinity, nearest;
      let hitSource = 'Live sensor';
      for (const hit of request.obstacles) {
        const distance = Math.hypot(point[0] - hit[0], point[1] - hit[1]);
        if (distance >= nearestHit) continue;
        nearestHit = distance;
        nearest = hit;
        hitSource = hit[3] || 'live sensor';
      }
      if (nearestHit <= r) {
        if (report) report(describeBlocker(request.pose,nearest,'lidar'));
        return hitSource + ' detected something ' + Math.round(nearestHit * 100) + ' cm from the target';
      }
      const [gx, gy] = gridPoint(point), cells = r / step;
      let unmapped = false;
      for (let y = Math.floor(gy - cells); y <= Math.floor(gy + cells); y++) {
        for (let x = Math.floor(gx - cells); x <= Math.floor(gx + cells); x++) {
          const dx = Math.max(x - gx, gx - x - 1, 0), dy = Math.max(y - gy, gy - y - 1, 0);
          if (dx * dx + dy * dy > cells * cells) continue;
          const i = index([x, y]);
          if (i < 0 || (map.unknown?.[i] && !unmapped && unknownInDisk(map.unknown[i],x,y,gx,gy,cells))) {
            if (report && !unmapped) report(cellSource(x,y,i));
            unmapped = true;
          } else if (!map.unknown?.[i] && !map.free[i]) {
            const square=nativeSquare(x,y,i);
            if (square) {
              const [cx,cy,half]=square;
              if (Math.max(0,Math.abs(cx-gx)-half)**2 + Math.max(0,Math.abs(cy-gy)-half)**2 >
                  cells*cells+1e-9) continue;
            }
            if (report) report(cellSource(x,y,i));
            return 'a mapped obstacle is inside the turning circle';
          }
        }
      }
      return unmapped ? 'part of the turning circle is unmapped' : '';
    }
    function endpoint(point, report = null) {
      const reason = blocker(point,0,report);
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
    function straightCorridor(from, to, extraPadding = false, report = null, sidePadding = 0, preferenceOnly = false) {
      if (!request.footprint) return false;
      const [ax, ay] = gridPoint(from), [bx, by] = gridPoint(to);
      const length = Math.hypot(bx - ax, by - ay);
      if (length < 0.02 / step) return false;
      const ux = (bx - ax) / length, uy = (by - ay) / length;
      const pad = request.directOnly || extraPadding ? .055 : .031;
      const back = (Math.min(...request.footprint.map(p => p[0])) - pad) / step;
      const front = length + (Math.max(...request.footprint.map(p => p[0])) + pad) / step;
      const side = (Math.max(...request.footprint.map(p => Math.abs(p[1]))) + Math.max(pad, sidePadding)) / step;
      const half = (front - back) / 2;
      const mx = ax + ux * (back + half), my = ay + uy * (back + half);
      const ex = Math.abs(ux) * half + Math.abs(uy) * side;
      const ey = Math.abs(uy) * half + Math.abs(ux) * side;
      const cellProjection = (Math.abs(ux) + Math.abs(uy)) / 2;
      for (let y = Math.floor(my - ey); y <= Math.floor(my + ey); y++) {
        for (let x = Math.floor(mx - ex); x <= Math.floor(mx + ex); x++) {
          const i = x>=0 && x<w && y>=0 && y<h ? y*w+x : -1;
          if (i >= 0 && map.free[i]) {
            // Skip only consecutive free cells on this row. The next
            // occupied/unknown square still gets the full projection test.
            if (nextBlocked) x=nextBlocked[i]-1;
            continue;
          }
          const dx = x + 0.5 - mx, dy = y + 0.5 - my;
          // The rectangular sweep has square rear corners that extend past
          // the padded chassis radius. A cell wholly behind the axle and
          // outside that radius only gets farther away on a straight move.
          if (request.directOnly && (x+.5-ax)*ux + (y+.5-ay)*uy + cellProjection < 0 &&
              (Math.hypot(x+.5-ax,y+.5-ay)-Math.SQRT1_2)*step > request.radius) continue;
          if (Math.abs(dx * ux + dy * uy) <= half + cellProjection &&
              Math.abs(dy * ux - dx * uy) <= side + cellProjection) {
            // Project the entire occupied bounding rectangle, including any
            // unknown pixels. An incomplete edge table keeps the full cell.
            const e=(passageSweep || checkStraightOnly==='passage') && i>=0 &&
              stride>=4 && stride<=7 && step===stride*.01 &&
              map.edges?.length===map.free.length && map.edges[i];
            if (e) {
              const left=e&15,right=(e>>4)&15,bottom=(e>>8)&15,top=(e>>12)&15;
              const sx=dx+(left-right)/(2*stride),sy=dy+(bottom-top)/(2*stride);
              const rx=.5-(left+right)/(2*stride), ry=.5-(bottom+top)/(2*stride);
              if (rx>0 && ry>0 &&
                  (Math.abs(sx*ux+sy*uy)>half+Math.abs(ux)*rx+Math.abs(uy)*ry+1e-9 ||
                   Math.abs(sy*ux-sx*uy)>side+Math.abs(uy)*rx+Math.abs(ux)*ry+1e-9)) continue;
            }
            const square=nativeSquare(x,y,i);
            if (square) {
              // A lone native pixel outside the already verified hard
              // corridor cannot *by itself* justify a detour. Still test it
              // for every real path, including each proposed alternate.
              if (preferenceOnly) continue;
              const [cx,cy,h]=square, sx=cx-mx, sy=cy-my;
              const projection=(Math.abs(ux)+Math.abs(uy))*h;
              if (Math.abs(sx*ux+sy*uy)>half+projection+1e-9 ||
                  Math.abs(sy*ux-sx*uy)>side+projection+1e-9) continue;
            }
            if (report) report(cellSource(x,y,i));
            return false;
          }
        }
      }
      // Reuse projections only within this request. A fresh scan always
      // gets its own live and remembered hits, even on an unchanged grid.
      projectedHits ??= [...request.obstacles, ...(request.remembered || [])].map(hit=>{
        const [x,y]=gridPoint(hit);
        return {x,y,hit};
      });
      for (const {x,y,hit} of projectedHits) {
        const along = (x - ax) * ux + (y - ay) * uy;
        const across = Math.abs((y - ay) * ux - (x - ax) * uy);
        if ((along >= back && along <= front && across <= side) ||
            (hit[2] && Math.hypot(along - Math.max(0, Math.min(length, along)), across) * step <= hit[2])) {
          if (report) report(describeBlocker(request.pose,hit,request.obstacles.includes(hit)?'lidar':'remembered'));
          return false;
        }
      }
      return true;
    }
    // Grid joins near the axle can flip the steering bearing between plans.
    // Look past only the short prefix of the active waypoint leg. Require
    // the preferred lane and the full padded pivot disk at both ends and
    // throughout the shortcut, including live hits and blind-sector memory.
    function smoothDeparture(leg, finalGap = preferredSideGap) {
      if (!request.allowPartial || request.directOnly || request.exitRequired ||
          !request.footprint || !pivotOrigin || leg.length < 2) return;
      const from = request.pose;
      let i = 0;
      while (i < leg.length-1 && distance(from,leg[i]) <= request.radius/3) i++;
      if (!i || distance(from,leg[i]) <= request.radius/3) return;
      const gap = i === leg.length-1 ? finalGap : preferredSideGap;
      if (straightCorridor(from,leg[i],false,null,gap) &&
          arcClear(from,leg[i],request.radius+.03,request.obstacles,memory))
        leg.splice(0,i);
    }
    // A straight sweep proves feasibility, not that the shortcut is the
    // best route. Compare against the normal inflated turning-disk path
    // before cutting close to a wall. This is worker-only, never a new
    // constraint on a narrow passage or a change to a motion grant.
    function widerLeg(from, start, point, goal, first) {
      if (!request.allowPartial || !request.footprint || start.reason || goal.reason ||
          (first && (!pivotOrigin || request.exitRequired))) return null;
      // Require another half cell of clearance to abandon an existing bend.
      const margin = preferredSideGap + (first && request.keepBend ? Math.min(.03, step/2) : 0);
      if (straightCorridor(from,point,false,null,margin,true)) return null;

      // Bound speculative work when a narrow doorway disconnects the
      // inflated grid. The already checked straight path remains available.
      const path = search(start.index,goal.index,Math.min(6000,open.length));
      if (!path || path.length < 3) return null;
      const leg = path.slice(1,-1).map(world);
      if (start.center) leg.unshift(start.center);
      if (goal.center) leg.push(goal.center);
      leg.push(point);
      if (first) smoothDeparture(leg,margin);
      // Use the same first corner as the controller. Validate the actual
      // world-space joins, including current and remembered LiDAR returns.
      while (leg.length>1 && distance(from,leg[0])<=.065) leg.shift();
      if (leg.length<2) return null;
      let a=from;
      for (const b of leg) {
        if (!straightCorridor(a,b,false,null,preferredSideGap)) return null;
        a=b;
      }
      return leg;
    }
    // Improve only the first two *broad* spans. The far join stays fixed,
    // so later doorways, compulsory passage bearings and goals cannot move.
    function widenApproach(leg) {
      if (!request.allowPartial || !pivotOrigin || request.exitRequired || request.transit ||
          request.straightRecovery || !request.footprint || leg.length<2 || usedDetail) return;
      const a=request.pose, mid=leg[0], b=leg[1], pad=request.radius+.03;
      const l=distance(a,mid), r=distance(mid,b), span=Math.min(l,r);
      if (span<request.radius || Math.max(l,r)>step*240) return;
      const cap=preferredSideGap-passageSideGap;
      const fits=(p,bonus,near=false)=>{
        if (!arcClear(a,p,pad+bonus,request.obstacles,memory)) return false;
        const t=near?Math.min(1,2*pad/distance(p,b)):1;
        const end=t===1?b:[p[0]+(b[0]-p[0])*t,p[1]+(b[1]-p[1])*t];
        return arcClear(p,end,pad+bonus,request.obstacles,memory);
      };
      if (fits(mid,cap)) return;
      const length=l+r, reach=Math.min(request.radius,span/2);
      // Compare minimum extra radius on both spans, with diminishing returns
      // once the preferred margin is reached. Bound the sampling effort.
      function margin(p,near=false) {
        let lo=0,hi=cap;
        for (let n=0;n<4;n++) {
          const test=(lo+hi)/2;
          if (fits(p,test,near)) lo=test;
          else hi=test;
        }
        return lo;
      }
      // A far pinch shared by every candidate should not obscure the
      // clearance available at this turn. Preserve the full sweep too.
      const floor=margin(mid);
      let best=mid, bestScore=2*floor+margin(mid,true);
      function consider(p,retain) {
        const da=distance(a,p), db=distance(p,b), extra=da+db-length;
        if (Math.min(da,db)<span/2 || extra>cap*3 || distance(p,mid)>reach+1e-6 ||
            !fits(p,Math.min(cap,floor+cap/16))) return;
        const bonus=margin(p);
        if (!bonus) return;
        const score=2*bonus+margin(p,true)-Math.max(0,extra)+(retain?cap/4:0);
        if (score<=bestScore+.005 || !straightCorridor(a,p,true,null,preferredSideGap) ||
            !straightCorridor(p,b,true,null,preferredSideGap)) return;
        best=p;
        bestScore=score;
      }
      if (request.previousBend) consider(request.previousBend,true);
      const heading=Math.atan2(b[1]-a[1],b[0]-a[0]);
      for(let i=0;i<12;i++) {
        const angle=heading+i*Math.PI/6;
        for(let j=1;j<=4;j++) {
          const d=reach*j/4;
          consider([mid[0]+d*Math.cos(angle),mid[1]+d*Math.sin(angle)],false);
        }
      }
      if (best!==mid) leg[0]=best;
    }
    function correctionClear(target) {
      const [x,y,h] = request.pose;
      const dx=target[0]-x, dy=target[1]-y, length=Math.hypot(dx,dy);
      const a=Math.atan2(dy,dx)-h;
      const angle=Math.atan2(Math.sin(a),Math.cos(a));
      if (!(length >= .30 && length <= 2.5) || Math.abs(angle) > 4*Math.PI/180 ||
          !sweepClear(request,angle) || blocker(target,.03) || usedDetail) return false;
      if (request.remembered?.some(hit =>
        Math.hypot(target[0]-hit[0],target[1]-hit[1]) <= request.radius+.03+(hit[2]||0))) return false;
      // Check the stopping lane on the current heading as well as the
      // entire padded corridor after the correction.
      return straightCorridor(request.pose,[x+.13*Math.cos(h),y+.13*Math.sin(h)],true) &&
        straightCorridor(request.pose,target,true);
    }
    if (checkStraightOnly) {
      // Use exactly the worker's collision tests, with no A* search or endpoint
      // adjustment on the control thread. Missing detail remains non-free.
      const target = request.goals[0];
      if (checkStraightOnly === 'pivot') return !blocker(request.pose,.03) &&
        !request.remembered.some(p=>distance(p,request.pose)<=request.radius+.03+(p[2]||0));
      if (checkStraightOnly === 'correction') return correctionClear(target);
      if (checkStraightOnly === 'exit' || checkStraightOnly === 'passage') {
        // An exit authorizes zero steering. Test the actual heading, including
        // braking room, rather than assuming the last plan still lines up.
        const [x,y,h] = request.pose;
        const dx=target[0]-x, dy=target[1]-y, c=Math.cos(h), s=Math.sin(h);
        const along=dx*c+dy*s, lateral=dy*c-dx*s;
        const limit=checkStraightOnly==='passage' ? 2.5 : exitReach(request.radius);
        // Near the end, even a few mm of lateral error can swing the
        // bearing. A passage stops on the projected line, never steers
        // toward the old point. Verify that actual stopping disk below.
        if (!(along > .065 && along <= limit && Math.abs(lateral) <= .03 &&
              (checkStraightOnly==='passage' || Math.abs(Math.atan2(lateral,along)) <= .05))) return false;
        const end=[x+c*along,y+s*along];
        const stop=[x+c*(along+.05),y+s*(along+.05)];
        if (checkStraightOnly==='passage') {
          // The controller brakes before the bend. Check the earliest
          // stopping point too, including any blind-sector observations.
          const early=[end[0]-c*.065,end[1]-s*.065];
          if (blocker(early,.03) || request.remembered.some(hit=>
              distance(hit,early)<=request.radius+.03+(hit[2]||0))) return false;
        }
        return !blocker(end,.03) && !usedDetail &&
          !request.remembered.some(hit => Math.hypot(end[0]-hit[0],end[1]-hit[1]) <= request.radius+.03+(hit[2]||0)) &&
          straightCorridor(request.pose,stop,true,null,checkStraightOnly==='passage' ? passageSideGap : 0);
      }
      return !blocker(request.pose, .03) && !blocker(target) &&
        straightCorridor(request.pose, target) && !usedDetail;
    }
    if (request.directOnly) {
      // A moving turn needs its own swept-area grant. Straight and pivot
      // permissions remain mutually exclusive when that area is tight.
      const origin = request.pose.slice(), aim = request.aim;
      const ahead = d => robotPoint(d,0,origin);
      let obstruction = null;
      const report = item => { obstruction=item; };
      const grant = (kind,d=0,limited=false,shortCurve=false) => {
        const followStep={kind,origin,d,aim,limited,shortCurve};
        if (request.trailGoal) followStep.trailGoal=request.trailGoal.slice();
        // A detour is a steering hint within the same checked short sweep.
        // It never grants a longer step or converts a straight move to a turn.
        if (kind==='track' && !limited && !shortCurve && request.pursuit) {
          const hint = pursuitHint();
          if (hint) followStep.detour=hint;
        }
        return {legs:[[ahead(d)]],straight:[true],usedDetail,adjusted:[],
          blocker:obstruction,followStep,pivotOrigin:kind==='center'?origin.slice(0,2):null};
      };
      function pursuitHint() {
        const {target,trail,spacing,side} = request.pursuit;
        const xy = p=>Array.isArray(p) && Number.isFinite(p[0]) && Number.isFinite(p[1]);
        if (!request.tag || !request.allowApproach || budget<.35 || !request.footprint ||
            !xy(target) || !Number.isFinite(spacing) || spacing<.95 || !Number.isFinite(request.error) ||
            Math.abs(request.error)>.35 || !(step>=.0099 && step<=.2)) return null;
        const bearing=p=>Math.atan2(p[1]-origin[1],p[0]-origin[0]);
        // A sliding Follow window can be reused as the robot moves. Clip
        // lookahead before its edge so a missing tile cannot suggest a turn.
        const [gx,gy]=gridPoint(origin), edge=step*Math.min(gx,w-gx,gy,h-gy);
        const heading=bearing(target);
        const reach=Math.min(1.40,distance(target,origin)-spacing,edge-request.radius-step);
        if (!(reach>=.35) || Math.abs(angleDiff(heading,origin[2]))>.35) return null;
        const along=(length,delta)=>robotPoint(length,0,[origin[0],origin[1],heading+delta]);
        const hint=(point,source)=>{
          const delta=angleDiff(bearing(point),heading), error=angleDiff(bearing(point),origin[2]);
          const length=distance(point,origin);
          // Stay inside the normal approach cone. Both the direct distance
          // and a leg's full length must leave the requested gap intact.
          if (Math.abs(delta)>.30 || Math.abs(error)>.46 || length<.20 || length>reach+.001 ||
              distance(point,target)<spacing || !straightCorridor(origin,point)) return null;
          return {point,target:target.slice(0,2),side:Math.sign(delta),source,error,
            aim:Math.abs(error)>.028?Math.sign(error):0};
        };
        // Prefer the near bend actually walked by this wearer. Never follow
        // a crumb through a wall or past the current wearer if they double back.
        let probes=0;
        if (Array.isArray(trail)) for (const point of trail.slice(-64)) {
          if (!xy(point) || distance(point,origin)<.35) continue;
          const delta=angleDiff(bearing(point),heading);
          if (Math.abs(delta)<.065 || side && side!==Math.sign(delta)) continue;
          if (Math.abs(delta)>.30 || distance(point,origin)>reach+.001) continue;
          if (++probes>6) break;
          const crumb=hint(point.slice(0,2),'trail');
          if (crumb) return crumb;
        }
        if (straightCorridor(origin,along(reach,0))) return null;

        // Keep planning independent of the saved floor size, including when
        // prepare(grid,true) skipped full-map costs. Coarsen conservatively:
        // every native cell must be free. Outside the crop stays occupied.
        const stride=Math.ceil(.04/step), unit=step*stride;
        const half=Math.ceil((reach+request.radius+.08)/unit), n=2*half+1;
        if (!Number.isFinite(half) || half<1 || n>101) return null;
        const x0=Math.floor(gx-stride/2+.5)-half*stride;
        const y0=Math.floor(gy-stride/2+.5)-half*stride;
        const mask=new Uint8Array(n*n);
        for (let j=0;j<n;j++) for (let i=0;i<n;i++) {
          const x=x0+i*stride, y=y0+j*stride;
          if (x<0 || y<0 || x+stride>w || y+stride>h) continue;
          let clear=true;
          cells: for (let row=0;row<stride;row++) for (let col=0;col<stride;col++) {
            if (map.free[(y+row)*w+x+col]!==1) { clear=false; break cells; }
          }
          if (clear) mask[j*n+i]=1;
        }
        // The route ranks forward lanes only. Actual turns still need the
        // full-body sweep below. Inflate every measured and remembered hit.
        const lateral=Math.max(...request.footprint.map(p=>Math.abs(p[1])))+.055;
        const dist=distanceField(n,n,mask), threshold=lateral/unit*1.083+.71;
        for (let i=0;i<mask.length;i++) mask[i]=dist[i]>threshold;
        const localCell=p=>{
          const [x,y]=gridPoint(p);
          return [(x-x0)/stride,(y-y0)/stride];
        };
        for (const hit of [...request.obstacles,...(request.remembered||[])]) {
          const [x,y]=localCell(hit), r=(lateral+(hit[2]??0))/unit;
          if (![x,y,r].every(Number.isFinite) || r<0) return null;
          for (let j=Math.max(0,Math.floor(y-r));j<=Math.min(n-1,Math.floor(y+r));j++) {
            const span=Math.sqrt(Math.max(0,r*r-(j+.5-y)**2));
            mask.fill(0,j*n+Math.min(n,Math.max(0,Math.floor(x-span))),
              j*n+Math.min(n,Math.max(0,Math.ceil(x+span))));
          }
        }
        const start=half*n+half;
        if (!mask[start]) return null;
        const local={w:n,h:n,open:mask};
        // Try the previous side first to avoid oscillation. Short A* runs
        // can finish to the side of an occupied goal, never on the wearer.
        const sign=side===-1?-1:1;
        let alternative=null;
        for (const delta of [0,sign*.16,sign*.29,-sign*.16,-sign*.29]) {
          const end=along(reach,delta), [x,y]=localCell(end);
          const goal=Math.floor(y)*n+Math.floor(x);
          if (!mask[goal]) continue;
          const path=search(start,goal,700,local);
          if (!path) continue;
          const i=path[1];
          const point=path.length===2 ? end :
            robotPoint((x0+(i%n+.5)*stride)*step,(y0+(Math.floor(i/n)+.5)*stride)*step,map.origin);
          const steer=hint(point,'route');
          if (!steer || Math.abs(angleDiff(bearing(point),heading))<=.03) continue;
          if (!side || side===steer.side) return steer;
          alternative ??= steer;
        }
        return alternative;
      }
      const budget = request.advance;
      if (![-1,0,1].includes(aim) || !Number.isFinite(budget) || budget<0 || budget>.85)
        return {error:'Invalid follow plan'};
      // Include the same pivot drift allowance at prospective turning points.
      const turnBlock = point => {
        const reason = blocker(point,.03,point===origin?report:null);
        if (reason) return reason;
        const hit=request.remembered?.find(hit=>distance(hit,point)<=Math.max(request.radius+.03,hit[2]||0));
        if (hit) {
          if (point===origin) report(describeBlocker(origin,hit,'remembered'));
          return 'recent LiDAR return';
        }
        return '';
      };
      const clear = d => straightCorridor(origin,ahead(d+.13),false,report);
      // Each trail step must fit a complete moving turn AND the swept
      // disk up to the lookahead in the latest grid. Never fall back to
      // a narrow, straight or partial grant during a camera occlusion.
      if (request.trailGoal) {
        const goal=request.trailGoal;
        if (!request.tracking || !request.tag || !Array.isArray(goal) || goal.length!==2 ||
            !goal.every(Number.isFinite) || distance(origin,goal)>1.8 ||
            !arcClear(origin,goal,request.radius+.03,request.obstacles,request.remembered||[]))
          return {error:'Path blocked · recorded turn'};
      }
      // Cover every steering direction. Reserve 8 cm of center travel
      // and the same 13 cm stopping allowance as a straight approach.
      const sweep = .08 + .13;
      if (request.tracking && !blocker(origin,sweep) &&
          ![...request.obstacles,...(request.remembered || [])].some(hit =>
            distance(origin,hit) <= request.radius+sweep+(hit[2]||0)))
        return grant('track',.08);
      if (request.trailGoal) return {error:'Path blocked · recorded turn'};
      // A tight space may admit a short arc even if an unrestricted turn
      // would hit something. This is a distinct, speed-limited permission.
      // A new or recently occluded range return may be moving. Preserve
      // the live stop disks in addition to checking the mapped sweep.
      const local = request.tracking && request.tag && Number.isFinite(request.error);
      const recentWithin = margin => [...request.obstacles,...(request.remembered || [])]
        .some(hit=>distance(origin,hit) <= request.radius+margin+(hit[2]||0));
      if (local && !recentWithin(.13) && sweepClear(request,0,sweep)) return grant('track',.08,true);
      // Continue an existing gentle curve only on a newly checked short
      // sweep. Keep all 13 cm of stopping reserve, the original ±28°
      // heading envelope and the live stop disk. Only travel is shortened.
      if (local && request.continueCurve && request.allowApproach && budget>=.17 &&
          Math.abs(request.error)<=.14 && !recentWithin(.13) && sweepClear(request,0,.03+.13))
        return grant('track',.03,true,true);
      function straightStep() {
        if (clear(budget)) return grant('forward',budget);
        // For a fixed heading these corridors are nested. Bisect only
        // between a verified prefix and a rejected endpoint. Keep the
        // blocker from the shortest rejected probe for the decision log.
        if (!local || !request.allowApproach || budget<=.17 || !clear(.17)) return null;
        let lo=.17, hi=budget;
        for (let i=0; i<7 && hi-lo>.01; i++) {
          const mid=(lo+hi)/2;
          if (clear(mid)) lo=mid;
          else hi=mid;
        }
        return grant('forward',lo);
      }
      if (aim) {
        // Keep a straight approach through a small image correction only
        // when its entire lane and stopping distance are verified. A
        // straight grant does not authorize any steering.
        if (local && request.preferStraight && request.allowApproach && budget>=.17 &&
            Math.abs(request.error)<=.10) {
          const step=straightStep();
          if (step) return step;
        }
        const blocked = turnBlock(origin);
        if (!blocked) return grant('center');
        if (local && !recentWithin(.03) && sweepClear(request,0,0)) return grant('center',0,true);
        const source = blocked.includes('unmapped') ? 'unmapped space' :
          blocked.includes('mapped obstacle') ? 'mapped obstacle' : 'LiDAR';
        // Only approach a confirmed, forward target. The stopping point must
        // itself have room for a complete pivot. No detours or reverse.
        if (request.allowApproach) {
          for (let i=0;i<=22;i++) {
            const d = .10+i*.025;
            if (turnBlock(ahead(d))) continue;
            if (!clear(d)) return {error:'Path blocked · no clear approach',blocker:obstruction};
            // The room to turn must fit before the following gap, with
            // extra distance to settle. Remain stationary if it doesn't.
            if (budget < d+.12) return grant('wait');
            return grant('advance',d);
          }
        }
        return {error:'Turn blocked · '+source,blocker:obstruction};
      }
      return (budget>=.10 && straightStep()) || {error:'Path blocked · straight ahead',blocker:obstruction};
    }
    let obstruction = null;
    const reportFirst = value => { obstruction = value; };
    let start = endpoint(request.pose,reportFirst);
    let segmentStart = request.pose;
    let correction = false;
    const straight = [];
    const memory = request.remembered || [];
    const rememberedAt = center => memory.some(hit =>
      Math.hypot(center[0]-hit[0],center[1]-hit[1]) <= request.radius+.03+(hit[2] || 0));
    let pivotHit;
    const pivotReason = blocker(request.pose,.03,h=>{pivotHit=h;}) || (rememberedAt(request.pose) ? 'remembered' : '');
    const pivotOrigin = pivotReason ? null : request.pose.slice(0, 2);
    // A full disk is required at bends. Between them a narrower guide can
    // suggest a straight segment, but no guide cell grants motion. Validate
    // the actual padded rectangle, turn disks and all current observations.
    let searchLimited=false;
    function passageLeg(from, start, target, goal, normal) {
      if (!request.allowPartial || request.exitRequired || goal.center ||
          !request.footprint?.length || goal.reason || !map.edges || step<.025) return null;
      // Straight-only sweeps use the standard chassis padding. A caller
      // asking for a larger envelope still requires full disk clearance.
      if (request.radius>Math.max(...request.footprint.map(p=>Math.hypot(...p)))+.055+1e-9) return null;
      const length = leg => {
        let sum=0, a=from;
        for (const b of leg) {sum+=distance(a,b); a=b;}
        return sum;
      };
      const direct=distance(from,target);
      // A turning disk may disconnect two rooms that are joined by a
      // straight lane. Only compare savings when a wider route exists.
      const wide=normal ? length([...normal.slice(1,-1).map(world),target]) : Infinity;
      const worthwhile = d => wide-d>Math.max(1,.2*d);
      if (!worthwhile(direct)) return null;
      const side=Math.max(...request.footprint.map(p=>Math.abs(p[1])))+.055;
      const lane=new Uint8Array(clearance.length);
      const min=side/step*1.083+.71;
      for (let i=0;i<lane.length;i++) lane[i]=clearance[i]>min;
      // Apply the same distance cost to hits before the next floor revision.
      // Live hits already get one extra cell of hard inflation. Count it
      // once, and keep the cached floor independent of each scan.
      const hits=[...request.obstacles,...memory];
      const guideClearance=hits.length ? clearance.slice() : clearance;
      for (const hit of hits) {
        const [cx,cy]=cell(hit), r=Math.ceil((side+(hit[2]||0))/step+1);
        const reach=Math.max(r,Math.ceil(radius+1));
        for(let y=Math.max(0,cy-reach);y<=Math.min(h-1,cy+reach);y++)
          for(let x=Math.max(0,cx-reach);x<=Math.min(w-1,cx+reach);x++) {
            const dx=Math.abs(x-cx), dy=Math.abs(y-cy), i=y*w+x;
            if (dx*dx+dy*dy<=r*r) lane[i]=0;
            else if (lane[i]) {
              // Match the orthogonal and diagonal steps in distanceField.
              const d=Math.max(dx,dy)+(Math.SQRT2-1)*Math.min(dx,dy);
              guideClearance[i]=Math.min(guideClearance[i],d+1);
            }
          }
      }
      if (!lane[start.index] || !lane[goal.index]) return null;
      // worthwhile(direct) already skips searches with little to gain.
      // Finding a wide detour must not cut the passage search short.
      // A disconnected disk grid makes the passage search the only way
      // to reach the goal. Reserve extra worker effort in that case only.
      // Bound both the frontier and the work along the reconstructed guide.
      const guideBudget=normal ? 36000 : 72000;
      const corridor={w,h,open:lane,guideClearance};
      const guide=search(start.index,goal.index,guideBudget,corridor);
      if (corridor.exhausted || (guide && guide.length>1024)) searchLimited=true;
      if (!guide || searchLimited || !worthwhile((guide.length-1)*step)) return null;
      const turnAt=p=>!blocker(p,.03) && !rememberedAt(p) && !usedDetail;
      // The actual start was checked separately for pivotOrigin. A start
      // without that disk must prove a zero-yaw exit below.
      if (!turnAt(target)) return null;
      const nodes=[from], cells=[start.index];
      for(let j=1;j<guide.length-1;j++) {
        if (!open[guide[j]]) {
          // The approach can be parallel to a wall after waiting for a
          // crossing. Project the middle of the throat into both rooms so
          // we can line up before entry even if the guide bends too early.
          // These are candidate pivots only, subject to the same checks.
          const first=j;
          while (j+1<guide.length-1 && !open[guide[j+1]]) j++;
          if (normal || j-first<3) continue;
          const inset=Math.floor((j-first)/4);
          const a=world(guide[first+inset]), b=world(guide[j-inset]);
          const d=distance(a,b);
          if (!(d>0)) continue;
          const ux=(b[0]-a[0])/d, uy=(b[1]-a[1])/d;
          for (const [origin,sign] of [[a,-1],[b,1]]) {
            for (let span=inset*step;span<=inset*step+request.radius;span+=step) {
              const k=index(cell([origin[0]+sign*span*ux,origin[1]+sign*span*uy]));
              if (!open[k]) continue;
              const p=world(k);
              if (!turnAt(p)) continue;
              if (distance(p,nodes.at(-1))>=.14 && distance(p,target)>=.14) {
                nodes.push(p);
                cells.push(k);
              }
              break;
            }
          }
          continue;
        }
        const p=world(guide[j]);
        if (distance(p,nodes.at(-1))<.14 || distance(p,target)<.14 || !turnAt(p)) continue;
        nodes.push(p);
        cells.push(guide[j]);
      }
      // For approaches where the guide leaves the pivotable region, sample
      // both sides of the centreline. These are proposals only. Keep the
      // same clearance tests at every possible turn.
      const banks=[], entrances=[];
      for (let k=1;k<nodes.length;k++) {
        if (distance(nodes[k-1],nodes[k])>.4) entrances.push(nodes[k-1],nodes[k]);
      }
      for(let i=1;i<nodes.length;i++) {
        const at=nodes[i], far=nodes[Math.min(i+1,nodes.length-1)], before=nodes[i-1];
        const head=Math.atan2(far[1]-before[1],far[0]-before[0]);
        const bank=[cells[i]];
        const near=entrances.some(p=>distance(at,p)<.65);
        if (near) for(const sign of [-1,1]) for(let n=1;n<=3;n++) {
          const p=[at[0]-sign*Math.sin(head)*n*step,at[1]+sign*Math.cos(head)*n*step];
          const k=index(cell(p));
          if(open[k]&&turnAt(world(k))&&!bank.includes(k)) bank.push(k);
        }
        banks.push(bank);
      }
      nodes.length=cells.length=1;
      for(const bank of banks)for(const k of bank){nodes.push(world(k));cells.push(k);}
      nodes.push(target);
      cells.push(goal.index);
      // Score backwards. Open spans keep normal steering and the wider
      // margin. Charge extra for lining up, straight-only distance and each
      // loss of side clearance, even if a diagonal would be shorter.
      // Index long guides once per request, never across grid changes.
      // Each free run ends at the first non-free square or the map edge.
      if (nodes.length>64) {
        nextBlocked=new Int32Array(w*h);
        for (let y=0;y<h;y++) {
          let end=w;
          for (let x=w-1;x>=0;x--) {
            const i=y*w+x;
            if (!map.free[i]) end=x;
            nextBlocked[i]=end;
          }
        }
      }
      const last=nodes.length-1, next=new Int32Array(nodes.length).fill(-1);
      const costs=new Float64Array(nodes.length).fill(Infinity);
      const narrow=new Uint8Array(nodes.length);
      costs[last]=0;
      let probes=0;
      for(let i=last-1;i>=0;i--) {
        for (let j=last;j>i;j--) {
          if (!Number.isFinite(costs[j])) continue;
          const a=nodes[i], b=nodes[j], d=distance(a,b);
          if (d<.12) continue;
          const cost=d+costs[j]+.12;
          if (cost>=costs[i]) continue;
          // A grid join can offset the start cell. It supplies no steering
          // permission from the real axle. Require an actual straight exit.
          const needsExit=!i && (!pivotOrigin || start.center);
          // An offset start cell can introduce an artificial bend just in
          // front of the axle. Prove a broad first span in world coordinates
          // using the entire padded chassis disk and the preferred lane below.
          // A real constriction still needs a straight-only passage.
          const broad=(!needsExit && visible(cells[i],cells[j],full)) ||
            (!i && pivotOrigin && !usedDetail && d<=2.5 &&
              arcClear(a,b,request.radius+.03,request.obstacles,memory));
          if (!broad && (d>2.45 || cost+d+1>=costs[i])) continue;
          if (++probes>10000) {searchLimited=true; return null;}
          let gap=preferredSideGap;
          if (!straightCorridor(a,b,true,null,gap)) {
            if (broad) continue;
            for (gap-=.02;gap>=passageSideGap-1e-9;gap-=.02) {
              if (straightCorridor(a,b,true,null,gap)) break;
            }
            if (gap<passageSideGap-1e-9) continue;
          }
          const total=cost+(broad ? 0 : d+1+30*(preferredSideGap-gap));
          if (total>=costs[i]) continue;
          if (needsExit && !broad && !plan({...request,goals:[b]},'passage')) continue;
          if (!broad) {
            const ux=(b[0]-a[0])/d, uy=(b[1]-a[1])/d;
            if (!turnAt([b[0]-.065*ux,b[1]-.065*uy]) ||
                !straightCorridor(a,[b[0]+.05*ux,b[1]+.05*uy],true,null,passageSideGap)) continue;
          }
          costs[i]=total;
          next[i]=j;
          narrow[i]=!broad;
        }
      }
      if (next[0]<0) return null;
      const leg=[];
      let entry=-1;
      for(let i=0;i<last;i=next[i]) {
        if (narrow[i] && entry<0) entry=leg.length;
        leg.push(nodes[next[i]]);
      }
      if (!worthwhile(length(leg))) return null;
      return {leg,entry};
    }
    // Only a waypoint route can approach a blocked goal. Keep the real goal
    // intact so each replan tries it first. Search the robot's component of
    // the inflated grid, never an isolated pocket on the far side of a wall.
    function closestApproach(point) {
      if (!pivotOrigin || request.exitRequired || !request.footprint || index(cell(point)) < 0) return null;
      const [gx,gy] = gridPoint(point);
      let best = -1, limit = Infinity, tie = Infinity;
      const [sx,sy] = gridPoint(request.pose);
      function consider(i) {
        const x = i%w+.5, y = Math.floor(i/w)+.5;
        const offset = (x-gx)**2 + (y-gy)**2;
        if (offset > limit + 1e-8) return;
        const travel = (x-sx)**2 + (y-sy)**2;
        if (Math.abs(offset-limit) <= 1e-8 && travel >= tie) return;
        best = i;
        limit = offset;
        tie = travel;
      }
      if (reachable) {
        // An unsuccessful A* has already visited every reachable cell.
        for (let i=0; i<reachable.length; i++) if (reachable[i]) consider(i);
      } else {
        const queue = new Int32Array(open.length), seen = new Uint8Array(open.length);
        queue[0] = start.index;
        seen[start.index] = 1;
        let tail = 1;
        // The inflated map border is always closed. Use the same diagonal
        // rule as A*, including both adjacent cardinal cells.
        for (let head=0; head<tail; head++) {
          const i=queue[head];
          consider(i);
          for (let dy=-1;dy<=1;dy++) for (let dx=-1;dx<=1;dx++) {
            const j=i+dx+dy*w;
            if (!open[j] || seen[j] || (dx && dy && (!open[i+dx] || !open[i+dy*w]))) continue;
            seen[j]=1;
            queue[tail++]=j;
          }
        }
      }
      if (best < 0) return null;
      const center=world(best), offset=Math.sqrt(limit)*step;
      if (blocker(center) || rememberedAt(center)) return null;
      return {index:best, center, offset};
    }
    const legs = [];
    const adjusted = [];
    let passageInfo={};
    for (const [n, point] of request.goals.entries()) {
      let destination = point;
      let goal = endpoint(point);
      const returning = request.first + n === request.returnIndex;
      const label = returning ? 'Return to start' : 'Waypoint ' + (request.first + n + 1);
      const bearing = Math.atan2(point[1] - segmentStart[1], point[0] - segmentStart[0]);
      const headingError = bearing - segmentStart[2];
      const aligned = n === 0 && Math.abs(Math.atan2(Math.sin(headingError), Math.cos(headingError))) <= 0.05;
      // A side obstacle can prevent a pivot but leave a straight exit. Search
      // forward on the current heading for the first fully clear turning disk.
      // The second segment is a preview only. No pivot is granted until a
      // fresh plan at the new center independently clears a full disk.
      // Once committed, the bearing to the destination naturally grows while
      // moving past a side obstacle. Test lateral offset and forward travel.
      // The angle of the *next* segment is not the steering angle of this one.
      const exitBearing = Math.abs(Math.atan2(Math.sin(headingError), Math.cos(headingError)));
      if (n === 0 && !aligned && !pivotOrigin && !goal.reason && !request.exitRequired &&
          request.allowCorrection && correctionClear(point)) {
        correction = true;
        legs.push([point]);
        straight.push(true);
        start = goal;
        segmentStart = point;
        continue;
      }
      const continuingExit = request.exitRequired && Math.abs(
        (point[1]-segmentStart[1])*Math.cos(segmentStart[2]) -
        (point[0]-segmentStart[0])*Math.sin(segmentStart[2])) <= .15;
      // A distant obstruction can invalidate the full leg while a side hit
      // rules out pivoting here. A verified forward exit provides a new planning
      // position. It never grants permission to follow the obstructed leg.
      const localExit = n===0 && request.allowPartial && !pivotOrigin &&
        (aligned || continuingExit) && (request.exitRequired || goal.reason ||
          !straightCorridor(segmentStart,point));
      // The waypoint can be well off the nose even though the only
      // immediately useful motion is straight. If a checked through-route
      // exists prefer it. Otherwise look for a turn pocket on the current
      // heading, bounded by forward progress and current sensor reach.
      // A near live or masked return still gets the existing crossing or
      // observation behavior. A fresh plan cannot rotate a latched exit.
      const independentExit=n===0 && !aligned && !pivotOrigin && request.allowPartial &&
        !request.directOnly && !request.transit && request.footprint?.length &&
        Number.isFinite(segmentStart[2]) && Math.cos(exitBearing)>0 &&
        pivotHit?.source==='occupied' && !rememberedAt(segmentStart) &&
        (!request.exitRequired || (Number.isFinite(request.exitAxis) &&
          Math.abs(Math.atan2(Math.sin(request.exitAxis-segmentStart[2]),
            Math.cos(request.exitAxis-segmentStart[2])))<=.05));
      const ordinaryExit=n===0 && !pivotOrigin &&
        (localExit || (!goal.reason && (!aligned || request.exitRequired))) &&
        (exitBearing <= .30 || continuingExit) &&
        request.footprint && Number.isFinite(segmentStart[2]);
      let pocket=null;
      if (ordinaryExit || independentExit) {
        const ux = Math.cos(segmentStart[2]), uy = Math.sin(segmentStart[2]);
        const along = (point[0]-segmentStart[0])*ux + (point[1]-segmentStart[1])*uy;
        let exit = null;
        const limit = Math.min(along-.07, request.allowPartial ? exitReach(request.radius) : .80);
        const search = {mapId:request.mapId, scanId:request.scanId, goalIndex:request.first,
          pivotReason, goalReason:goal.reason || '', limitM:limit, tested:0,
          diskBlocked:0, remembered:0, outcome:'no turning space'};
        if (audit) audit.exitSearch=search;
        // Collect one representative blocker at the axle and one for the
        // rejected lane, never the whole obstacle array or a log per probe.
        if (pivotReason==='remembered') {
          const hit=memory.find(p=>distance(p,request.pose)<=request.radius+.03+(p[2]||0));
          if (hit) search.originHit=describeBlocker(request.pose,hit,'remembered');
        } else blocker(request.pose,.03,h=>{search.originHit=h;});
        if (goal.reason) blocker(point,0,h=>{search.goalHit=h;});
        let lastDisk;
        const laneHit=h=>{search.laneHit=h;};
        for (let i=0; .10+i*.025<=limit; i++) {
          const d = .10 + i*.025;
          search.tested++;
          search.searchedM=d;
          const center = [segmentStart[0]+ux*d, segmentStart[1]+uy*d];
          if (blocker(center,.03)) {search.diskBlocked++; lastDisk=center; continue;}
          if (rememberedAt(center)) {search.remembered++; continue;}
          // All farther candidates share this sweep. Never skip a blocked
          // or unknown section to reach an otherwise clear disk beyond it.
          if (!straightCorridor(segmentStart,center,true,laneHit)) {
            search.outcome='lane blocked';
            break;
          }
          // A replacement must meet the controller's stricter passage
          // sweep too. A disk right on a cell edge may pass the exit check
          // but fail the early stop. Try the next center along the same ray.
          if (request.straightRecovery &&
              !plan({...request,goals:[center],transit:null},'passage')) continue;
          // A separate straight command ends before the turn. Check the
          // earliest braking point as well as the nominal stop. Never feed
          // the distant goal to the steering controller for this maneuver.
          if (independentExit && !localExit && !usedDetail && !pocket) {
            const early=[center[0]-.065*ux,center[1]-.065*uy];
            if (!blocker(early,.03) && !rememberedAt(early) && !usedDetail) {
              const stop=[center[0]+.05*ux,center[1]+.05*uy];
              if (straightCorridor(segmentStart,stop,true,laneHit)) {
                pocket={legs:[[center]],straight:[true],exitOnly:true,pivotOrigin:null,exitAxis:segmentStart[2],
                  adjusted:['Straight to turning space · recheck ahead'],usedDetail};
                search.selectedM=d;
                search.outcome='straight exit';
                if (!ordinaryExit) break;
              }
            }
          }
          if (!ordinaryExit) continue;
          if (localExit && !usedDetail) {
            const stop = [center[0]+.05*ux, center[1]+.05*uy];
            if (!straightCorridor(segmentStart,stop,true,laneHit)) {
              search.outcome='braking space blocked';
              break;
            }
            if (lastDisk) blocker(lastDisk,.03,h=>{search.lastDiskHit=h;});
            search.outcome='straight exit';
            search.selectedM=d;
            return {legs:[[center]], straight:[true], exitOnly:true, pivotOrigin:null, adjusted, usedDetail};
          }
          if (goal.reason || !straightCorridor(center, point, true)) {
            search.outcome=usedDetail ? 'incomplete clearance' : 'next leg blocked';
            continue;
          }
          search.outcome='exit before bend';
          search.selectedM=d;
          exit = center;
          break;
        }
        if (lastDisk) blocker(lastDisk,.03,h=>{search.lastDiskHit=h;});
        if (exit) {
          legs.push([exit, point]);
          straight.push(true);
          start = goal;
          segmentStart = point;
          continue;
        }
      }
      if (pocket && (request.exitRequired || start.reason || goal.reason)) return pocket;
      if (n === 0 && request.exitRequired && !pivotOrigin) {
        return {error: 'Holding · checking straight exit'};
      }
      if (n === 0 && returning && !goal.reason && pivotOrigin) {
        // Near home the bearing to the exact center can swing sharply with a
        // small pose correction. Continue on the current heading if a checked
        // straight approach passes through the inner 3 cm of the goal.
        const dx = point[0] - request.pose[0], dy = point[1] - request.pose[1];
        const ux = Math.cos(request.pose[2]), uy = Math.sin(request.pose[2]);
        const along = dx * ux + dy * uy;
        if (along > 0.02 && Math.hypot(dx, dy) <= returnGoal.capture && Math.abs(dx * uy - dy * ux) <= returnGoal.aim) {
          const capture = [request.pose[0] + along * ux, request.pose[1] + along * uy];
          if (!blocker(capture, 0.03) && straightCorridor(request.pose, capture)) {
            legs.push([capture]);
            straight.push(true);
            continue;
          }
        }
      }
      if (!independentExit && !goal.reason && (!start.reason || aligned) &&
          straightCorridor(segmentStart, point, false, n===0 && !start.reason ? reportFirst : null)) {
        if (n===0) obstruction=null;
        const wider = widerLeg(segmentStart,start,point,goal,n===0);
        legs.push(wider || [point]);
        straight.push(!wider);
        start = goal;
        segmentStart = point;
        continue;
      }
      if (start.reason) return { error: 'At robot · ' + start.reason.replace('from the target', 'from the axle'),
        ...(obstruction ? {blocker:obstruction} : {}) };
      reachable = null;
      let path = goal.reason ? null : search(start.index, goal.index);
      if (n===0) {
        const detail=usedDetail;
        passageSweep=true;
        const via=passageLeg(segmentStart,start,point,goal,path);
        passageSweep=false;
        usedDetail=detail;
        if (via) {
          if (pocket && audit) delete audit.exitSearch;
          obstruction=null;
          passageInfo=via.entry===0 ? {passage:true,constrained:true} :
            via.entry>0 ? {passageEntry:via.entry} : {};
          if (via.entry<0 || via.entry>=2) widenApproach(via.leg);
          legs.push(via.leg);
          straight.push(false);
          start=goal;
          segmentStart=point;
          continue;
        }
      }
      if (pocket) return pocket;
      if (independentExit && !goal.reason)
        return {error:'Holding · no clear straight exit to turning space'};
      if (!path && request.allowPartial) {
        const why = goal.reason || (searchLimited ? 'passage search limit' : 'no clear route');
        // A future obstruction cannot cancel a valid earlier leg. Do not
        // route through a substitute or count it as a completed waypoint.
        if (legs.length) return {legs, straight, pivotOrigin, usedDetail, correction, adjusted, ...passageInfo,
          pendingReturn: label + ' blocked · will recheck on approach'};
        const near = closestApproach(point);
        if (near) {
          const remaining = Math.hypot(point[0]-request.pose[0],point[1]-request.pose[1]);
          const hold = remaining-near.offset <= step || near.index === start.index;
          const center = hold ? request.pose.slice(0,2) : near.center;
          const offset = hold ? remaining : near.offset;
          const partial = {label, offset, why};
          const direct = !hold && straightCorridor(request.pose, center, true);
          // The blocked waypoint changes only the endpoint. Give its
          // reachable approach the same clearance preference as a full leg.
          // center is already the grid cell center, so it needs no extra join.
          const wider = direct && widerLeg(request.pose,start,center,{index:near.index},true);
          const via = wider || (hold || direct ? [] : search(start.index, near.index)?.slice(1,-1).map(world));
          if (via) {
            if (!wider) {
              if (!hold && !direct && start.center) via.unshift(start.center);
              via.push(center);
              if (!hold && !direct) smoothDeparture(via);
            }
            return {legs:[via], straight:[direct && !wider], pivotOrigin, usedDetail, partial,
              adjusted:[hold ? 'Blocked · rechecking' :
                'Partial path · ends '+offset.toFixed(1)+' m short · will recheck']};
          }
        }
      }
      if (!path && !returning && !request.allowPartial) {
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
        const reason = goal.reason ? label + ' needs a clear stopping spot · ' + goal.reason : searchLimited ? 'Holding · passage search incomplete' : 'No clear route to ' + (returning ? 'start' : label.toLowerCase()) + '.';
        if (returning && legs.length) return { legs, straight, pivotOrigin, usedDetail, ...passageInfo, ...(correction ? {correction} : {}), adjusted, pendingReturn: reason };
        // An obstructed destination still needs a fresh partial approach
        // after leaving the tight lane. Hold zero for this plan, then retry
        // from the verified disk without consuming the original waypoint.
        if (n===0 && request.exitRequired && pivotOrigin && request.allowPartial) {
          if (audit) audit.exitSearch={mapId:request.mapId,scanId:request.scanId,
            goalIndex:request.first,goalReason:goal.reason || '',outcome:'recheck from clear disk'};
          return {error:reason,pivotOrigin};
        }
        // An observation request is never a pivot grant. Only the controller
        // can authorize its bounded sweep after checking newer measurements.
        if (!n && !returning && request.allowPartial && !request.exitRequired &&
            !request.transit && !usedDetail && !goal.reason && pivotReason==='remembered')
          return {error:reason, reobserve:true};
        return { error: reason };
      }
      const leg = path.slice(1, -1).map(world);
      if (start.center) leg.unshift(start.center);
      if (goal.center) leg.push(goal.center);
      leg.push(destination);
      if (n===0) {
        smoothDeparture(leg);
        widenApproach(leg);
      }
      legs.push(leg);
      straight.push(false);
      segmentStart = destination;
      start = goal;
    }
    return { legs, straight, pivotOrigin, usedDetail, ...passageInfo, ...(correction ? {correction} : {}),
      ...(obstruction ? {blocker:obstruction} : {}), adjusted };
  }
  return {prepare, arcClear, plan(request) {
    // A committed segment needs a fresh, local swept-lane check. Skip
    // inflating the entire floor and running the global search until it
    // fails or we reach the next turn. This never grants a pivot.
    const leg=request.transit;
    if (request.allowPartial && !request.directOnly && leg?.length &&
        distance(leg.at(-1),request.goals[0])<1e-6 &&
        plan({...request,goals:[leg[0]],transit:null},'passage')) {
      const lane={legs:[leg],straight:[false],passage:true,constrained:true,
        continuing:true,pivotOrigin:null,adjusted:[],localPassage:true};
      // Start the expensive route search on the worker while the last
      // straight section is still valid. A preview alone grants no turn.
      if (request.prepareBend && plan(request,'pivot')) {
        const ahead=plan({...request,transit:null,allowCorrection:false});
        if (ahead?.pivotOrigin && !ahead.error && !ahead.partial && !ahead.pendingReturn &&
            !ahead.adjusted?.length && !ahead.usedDetail && !ahead.passage && !ahead.exitOnly &&
            !ahead.correction && ahead.legs?.[0]?.length &&
            distance(ahead.legs[0].at(-1),request.goals[0])<1e-6)
          return {...lane,localPassage:false,ahead};
      }
      return lane;
    }
    if (request.allowPartial && leg && !request.directOnly &&
        !plan({...request,remembered:request.remembered||[]},'pivot'))
      return {error:'Holding · checking straight passage',localPassage:true};
    const audit={};
    const result=plan(request,false,audit);
    if (result && audit.exitSearch) result.exitSearch=audit.exitSearch;
    return result;
  }, checkStraight: request => plan(request, true),
    checkApproach: (request,travel) => sweepClear(request,0,travel),
    checkPivot: request => plan(request,'pivot'),
    checkViewSweep(request, angle) {
      // Keep the original 4° swept hull, including braking on both sides.
      if (!Number.isFinite(angle) || !angle || Math.abs(angle)>12*Math.PI/180) return false;
      const [x,y,h]=request.pose, delta=angle/3;
      for (let i=0;i<3;i++)
        if (!sweepClear({...request,pose:[x,y,h+i*delta]},delta)) return false;
      return true;
    },
    checkPassage: request => plan(request,'passage'),
    checkCorrection: request => plan(request, 'correction'),
    checkExit: request => plan(request, 'exit')};
}

const distance = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1]);
function describeBlocker(pose,[x,y],source,cell) {
  const dx=x-pose[0], dy=y-pose[1], c=Math.cos(pose[2]), s=Math.sin(pose[2]);
  return {source,x,y,cell,distanceM:Math.hypot(dx,dy),alongM:dx*c+dy*s,lateralM:dy*c-dx*s};
}
const angleDiff = (a, b) => Math.atan2(Math.sin(a - b), Math.cos(a - b));

function robotPoint(x, y, robot) {
  const [rx, ry, heading] = robot;
  return [
    rx + Math.cos(heading) * x - Math.sin(heading) * y,
    ry + Math.sin(heading) * x + Math.cos(heading) * y,
  ];
}

// Combine the current guards with the Pi's confirmed returns, in the same
// map frame as the SLAM grid. Never promote a historical cell to a new ray.
function movingFrame(data,pose,clock) {
  const m=data?.mapping, f=m?.floor, odom=m?.odom_pose, tracks=f?.motion?.tracks;
  if (!f?.motion?.ready || !Array.isArray(tracks) || tracks.length>8 || !pose ||
      !m.wheels_online || m.reset?.pending || f.ticket!==m.reset?.ticket ||
      !(f.scanId>0 && f.scanId<=data.lidar?.id) || !Array.isArray(odom) ||
      odom.length!==3 || !odom.every(Number.isFinite) ||
      !(clock>=f.stampMs-20 && clock-f.stampMs<=300)) return null;
  const h=pose[2]-odom[2], c=Math.cos(h), s=Math.sin(h);
  const items=[];
  for (const t of tracks) {
    if (!t || !Number.isSafeInteger(t.id) || !(t.hits>=4) ||
        ![t.x,t.y,t.vx,t.vy,t.radius,t.age,t.spread].every(Number.isFinite) ||
        t.radius<0 || t.radius>.34 || t.age<0 || t.age>.24 || t.spread<0 || t.spread>.07 ||
        Math.hypot(t.vx,t.vy)>2.81 || Math.hypot(t.vx,t.vy)<.19) continue;
    const dx=t.x-odom[0],dy=t.y-odom[1];
    if (Math.hypot(dx,dy)>4.5) continue;
    items.push({...t,x:pose[0]+c*dx-s*dy,y:pose[1]+s*dx+c*dy,
      vx:c*t.vx-s*t.vy,vy:s*t.vx+c*t.vy});
  }
  return {id:f.scanId,stamp:f.stampMs,items};
}

function floorObstacles(data, pose, obstacles) {
  const m = data.mapping, floor = m?.floor, odom = m?.odom_pose;
  if (!floor || !pose || !odom || !m.wheels_online || m.reset?.pending ||
      floor.ticket !== m.reset?.ticket || !Array.isArray(floor.points) ||
      !(floor.scanId>0 && floor.scanId<=data.lidar?.id) ||
      !(data.clock_ms-floor.stampMs>=-20 && data.clock_ms-floor.stampMs<=300)) return;
  const h=pose[2]-odom[2], c=Math.cos(h), s=Math.sin(h);
  for (const [x,y] of floor.points) {
    const dx=x-odom[0],dy=y-odom[1];
    if (Number.isFinite(dx) && Number.isFinite(dy))
      obstacles.push([pose[0]+c*dx-s*dy,pose[1]+s*dx+c*dy,0,'Observed']);
  }
}

// Browser previews and the black marks use one set of points. While driving
// the worker's actual decision frame wins, including its blind-sector memory.
function navigationView(data, current) {
  const m=data.mapping, frame=data.navigation;
  if (!m?.pose || m.reset?.pending || !m.wheels_online) return {obstacles:[],remembered:[]};
  if (frame && frame.ticket===m.reset?.ticket && frame.scanId>0 && frame.scanId<=data.lidar?.id &&
      frame.mapId>0 && frame.mapId<=m.id && data.clock_ms-frame.stampMs>=-20 &&
      data.clock_ms-frame.stampMs<=400 && Array.isArray(frame.obstacles) && Array.isArray(frame.remembered))
    return frame;
  return {obstacles:current,remembered:[]};
}

// Hold measured rays fixed in odometry across controller ticks, including
// during a turn. A real change of map transform still moves the whole scan.
function scanOdom(data) {
  const l=data.lidar, m=data.mapping, at=l?.scan_odom, current=m?.odom_pose;
  const dt=m?.odom_stamp_ms-l?.stamp*1000;
  if (!at || l.timed!==true || !m?.wheels_online || m.reset?.pending ||
      !Number.isSafeInteger(l.scan_ticket) || l.scan_ticket!==m.reset?.ticket ||
      !Array.isArray(at) || at.length!==3 || !at.every(Number.isFinite) ||
      !Array.isArray(current) || current.length!==3 || !current.every(Number.isFinite) ||
      m.pose_stamp_ms!==m.odom_stamp_ms || !(dt>=0 && dt<=300) ||
      distance(at,current)>.001*dt+.005 || Math.abs(angleDiff(at[2],current[2]))>.004*dt+.01)
    return null;
  return at;
}
function scanMapPose(data,pose) {
  const at=pose && scanOdom(data);
  if (!at) return pose;
  return transportPose(pose,data.mapping.odom_pose,at);
}
function transportPose(pose,from,at) {
  const [x,y,h]=from, rot=pose[2]-h, c=Math.cos(rot), s=Math.sin(rot);
  return [pose[0]+c*(at[0]-x)-s*(at[1]-y),pose[1]+s*(at[0]-x)+c*(at[1]-y),rot+at[2]];
}
// Steering only. Transport measured wheel motion without delay, then blend
// the residual map correction over four nominal control intervals. Never
// feed this estimate to obstacle checks, map writes, arrival or the watchdog.
function turnEstimate(previous,m,clock) {
  const stamp=m?.pose_stamp_ms, odom=m?.odom_pose, pose=m?.pose, ticket=m?.reset?.ticket;
  if (!m?.wheels_online || m.reset?.pending || !Number.isSafeInteger(ticket) ||
      !Number.isFinite(stamp) || stamp!==m.odom_stamp_ms || !(clock-stamp>=0 && clock-stamp<=200) ||
      ![pose,odom].every(p=>Array.isArray(p) && p.length===3 && p.every(Number.isFinite))) return null;
  const seed={stamp,odom,pose,ticket};
  if (!previous || previous.ticket!==ticket) return seed;
  const dt=stamp-previous.stamp;
  if (dt<0 || dt>110 || distance(odom,previous.odom)>.001*dt+.005 ||
      Math.abs(angleDiff(odom[2],previous.odom[2]))>.004*dt+.01) return seed;
  const predicted=transportPose(previous.pose,previous.odom,odom);
  const yaw=angleDiff(pose[2],predicted[2]);
  if (distance(pose,predicted)>.06 || Math.abs(yaw)>.06) return seed;
  if (!dt) return previous;
  const alpha=-Math.expm1(-dt/100);
  seed.pose=[predicted[0]+alpha*(pose[0]-predicted[0]),predicted[1]+alpha*(pose[1]-predicted[1]),
    angleDiff(predicted[2]+alpha*yaw,0)];
  return seed;
}
function projectScan(data, layout, pose, coverage) {
  const scan = [], bodyHits = [], obstacles = [];
  const polar = [];
  const lidar = layout.lidar;
  const measured = scanMapPose(data,pose);
  for (const [angle, range, quality] of data.lidar?.points || []) {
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
    // Build coverage after rejecting masks and chassis hits. The same
    // scan ID can be delivered again with fewer valid returns.
    if (coverage && Number.isFinite(angle) && range>=.12 && range<=12 &&
        Number.isFinite(quality) && quality>0) {
      const i=(Math.round(angle)%360+360)%360;
      coverage[i]=coverage[i] ? Math.min(range,coverage[i]) : range;
    }
    if (range <= 6) bodyHits.push([x, y]);
    if (measured && range < localLidarRange) obstacles.push([...robotPoint(x, y, measured), 0, 'LiDAR']);
  }
  floorObstacles(data,pose,obstacles);
  return {scan, polar, bodyHits, obstacles};
}

function gridFromPixels(pixels, imageWidth, imageHeight, geometry, channels = 4, nativeStride = null) {
  const stride = nativeStride ?? Math.max(1, Math.ceil(Math.max(imageWidth, imageHeight) / 640));
  const width = Math.floor(imageWidth / stride),
    height = Math.floor(imageHeight / stride);
  const free = new Uint8Array(width * height).fill(1);
  // The 16-bit mask stores up to 4×4 native unknowns per planning cell.
  // At larger strides an unknown conservatively marks the entire cell.
  const detail = geometry.resolution === 0.01 && stride <= 4 ? stride : 1;
  const unknown = new Uint16Array(width * height);
  const single = geometry.resolution === .01 && stride > 1 && stride <= 15 ?
    new Uint8Array(width * height) : null;
  function lonePixel(base,hit) {
    for (let y=0; y<stride; y++) for (let x=0; x<stride; x++) {
      const i=base-y*pitch+x*channels;
      if (i!==hit && pixels[i]!==177) return false;
    }
    return true;
  }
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
  // Each coarse cell owns a complete stride × stride block. Visit each
  // pixel once without per-pixel division and skip the rest on a wall.
  const pitch = imageWidth*channels;
  for (let gy=0; gy<height; gy++) {
    const row = (imageHeight-1-gy*stride)*pitch;
    for (let gx=0; gx<width; gx++) {
      const i = gy*width+gx;
      let mask = 0;
      cell: for (let dy=0; dy<stride; dy++) {
        const first = row-dy*pitch + gx*stride*channels;
        for (let dx=0; dx<stride; dx++) {
          const offset = first+dx*channels, red = pixels[offset];
          if (red >= 155) continue;
          if (red !== 18) {
            // Occupied pixels win over all unknown or free pixels.
            if (single && red===40 && lonePixel(row+gx*stride*channels,offset))
              single[i]=1+dy*stride+dx;
            free[i] = 0;
            mask = 0;
            break cell;
          }
          if (pixels[offset-channels] === 177 && pixels[offset+channels] === 177 &&
              isolatedGap(gx*stride+dx,gy*stride+dy,offset)) continue;
          mask |= 1 << ((dy % detail)*detail + dx % detail);
        }
      }
      if (mask) { free[i] = 0; unknown[i] = mask; }
    }
  }
  const grid={id: geometry.id, origin: geometry.origin, step: geometry.resolution * stride, width, height, free, unknown, detail, single};
  if (nativeStride!==null || geometry.resolution!==.01) return grid;
  return indexWallEdges(grid,stride,(x,y)=>pixels[(imageHeight-1-y)*pitch+x*channels]<155);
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
        // A previously free part of a mixed cell may have become occupied
        // even when both coarse cells still read as blocked.
        if (next.free[b] || (!previous.free[a] &&
            (previous.edges?.[a] ?? 0)===(next.edges?.[b] ?? 0) &&
            (!previous.single?.[a] || previous.single[a]===next.single?.[b]))) continue;
        const px = x - from[0], py = y - from[1];
        const t = lengthSquared ? Math.max(0, Math.min(1, (px * dx + py * dy) / lengthSquared)) : 0;
        if ((px - t * dx) ** 2 + (py - t * dy) ** 2 <= margin ** 2) return false;
      }
    }
    from = to;
  }
  return true;
}

// Normalized drive units per second, angles in radians, times in ms.
// One profile for all maps, target distances and camera frame rates.
const followResponse = Object.freeze({
  turnGain: .6, mediumRPM: 40, turnRPM: 15, forwardRise: 1.45, fineRise: 1.5, fastRise: 6.25,
  trailSpeed:.30, trailYaw:.24,
  fastSteer: .24, maxRampStepMs: 150, gapMs: 240, coastDecayMs: 300,
  fineGain: 1.40, extraGain: 2.50, fineAngle: .075
});

const followTurnMax = followResponse.turnRPM / (followResponse.mediumRPM * followResponse.turnGain);
// Tagged Follow measures the horizontal gap from the front of the footprint
// to the wearer's projected tag. The planner works in the axle frame and
// holds once the remaining step falls below its minimum travel budget.
const followGap = Object.freeze({front:1.00, hysteresis:.15, minStep:.17});
const followStartStep = followGap.minStep + followGap.hysteresis;

// Fade the forward component before the first approach boundary. The side
// offset can be the binding constraint even at a small camera angle.
function approachEnvelope(observedAngle, floorAngle, observedError, error, range) {
  const bearing = Math.max(Math.abs(observedAngle), Math.abs(floorAngle));
  const camera = Math.max(Math.abs(observedError), Math.abs(error));
  const lateral = Math.max(Math.abs(range*Math.sin(observedAngle)), Math.abs(range*Math.sin(floorAngle)));
  const load = Math.max(bearing/.35, camera/.36, lateral/.72);
  return {allowed: bearing < .35 && camera < .36 && lateral < .72, load};
}

function smoothFraction(x) {
  const t = Math.max(0, Math.min(1, x));
  return t*t*(3-2*t);
}

function blendSpeed(load, budget, aim) {
  // Use the existing start/continue hysteresis band to ease into a hold.
  // Keep the last straight crawl measurable by integer-RPM wheel feedback.
  const crawl = 2 / followResponse.mediumRPM;
  const nearCap = crawl + (.52-crawl)*smoothFraction((budget-followGap.minStep)/followGap.hysteresis);
  const angleCap = .52*smoothFraction((1-load)/.80);
  return Math.min(Math.max(aim ? 0 : crawl,angleCap),nearCap);
}

function createRouteController({requestPlan, directOnly = false, now = () => performance.now(), wallClock = () => Date.now()}) {
  let running = false, goals = [], legs = [], nextGoal = 0, loopToStart = false, startPose = null, routeLevel = 0;
  let batteryHome = null;
  let sensorData = null, layout = null, pose = null, bodyHits = [], obstacles = [], resetTicket = null;
  let mapId = null, generation = 0, pending = false, planningAt = -Infinity, plannedAt = -Infinity;
  let usedDetail = false, voiceMove = false, axial = null, side = null;
  let followStep = null;
  let plannedBlocker=null, guardBlocker=null, lastMotionWall=null, brakeWall=null;
  let exitRequired = false, exitOnly = false, exitWaitSince = null, exitAxis = null;
  let correction = false, check = '', correctionAngle = null;
  let bendGoal = null;
  let straightLeg = false, pivotOrigin = null, planMessage = '', planError = '', guardMessage = '';
  let lastHealthyAt = 0, updatedAt = -Infinity, lastProgress = null, pausedProgress = null;
  let aligningStart = false, recapturingStart = false, arrival = null, centerWait = null;
  let partial = null, partialStop = null;
  const progress = {driving: {amount: 0, elapsed: 0}, turning: {amount: 0, elapsed: 0}};
  let observation = 0, requestedObservation = -1, approvedObservation = -1;
  let holdReason = '', recoveryScan = null, recoveryPose = null, needsPoseRecovery = false;
  let frameHold = null, lastFrameReview = null, wallEpoch = null;
  // FrameReview.update in correction_clock.py retains an explicit LiDAR
  // review for 3.2 s from its pose timestamp. Its 250 ms settling period
  // starts anew on a lost vote. Keep the wheels braked for that review,
  // including the fresh plan, using one non-renewable monotonic deadline.
  // Unreviewed jumps and wall conflicts keep their own watchdogs.
  const frameReviewWindowMs = 3200;
  function frameBudget(review,clock) {
    if (review?.id==null || !Number.isFinite(review.stamp) || review.stamp>clock) return 2400;
    return Math.max(0, frameReviewWindowMs-(clock-review.stamp));
  }
  let grid = null, awaitingReplan = false;
  let steeringEstimate = null, pivotWait = null, bendWait = null;
  let voiceMotion = null;
  const detourHits = new Map();
  const memoryCell = .08;
  let lastMemoryScan = null;
  let routeCost = null, crossing = null, requestedScan = null;
  let approachRef = null, diversion = null;
  let yielding=null, motionScan=null;
  let viewRequested=false, view=null, viewedGoal=null, drivenGoal=null;
  let passage=false, constrained=false, transit=null, passageEntry=-1;
  // Keep the operator goal and the zero-yaw restriction while replacing
  // only the interim point. No motion is authorized by this state.
  let rejoin=null, passageWatch=null, passageLog=null;
  let passageAhead=null, bendRequested=false;
  // The bend sweep and the steering law must use the same curvature bound.
  const shallowAngle=.16, steeringGain=.75, approachGain=1.9, cruiseLimit=.58;
  const bendLookahead=.15, minBendLength=.30;
  const routeTargets = () => loopToStart && startPose ? [...goals, startPose] : goals;
  function stopRoute(reason) {
    if (!running) return;
    if (directOnly) pauseFollowMotion();
    running = false;
    yielding=motionScan=null;
    guardMessage = reason;
    invalidateRoute();
  }
  function resetProgress(state) {
    state.amount = state.elapsed = state.confirmed = 0;
    state.requiresOdom = false;
    state.requiresWheels = state.wheelMotion = false;
  }
  for (const state of Object.values(progress)) resetProgress(state);
  // A moving target creates many short routes. A camera miss, hold or
  // retarget is not a new Follow session and must not erase safety history.
  function beginFollowSession() {
    if (!directOnly || running) throw new Error('Cannot reset active route');
    for (const state of Object.values(progress)) resetProgress(state);
    lastProgress = pausedProgress = null;
    lastMotionWall = brakeWall = null;
    detourHits.clear();
    lastMemoryScan = null;
    mapId = null;
    invalidateRoute();
  }
  function start(params) {
    if (running) throw new Error('A route is already active');
    batteryHome = null;
    if (![0, 1, 2].includes(params.level) || !Array.isArray(params.goals) || !params.goals.length || params.goals.length > 24 ||
        !params.goals.every(p => Array.isArray(p) && p.length === 2 && p.every(Number.isFinite))) throw new Error('Invalid route');
    voiceMove = params.voiceMove === true;
    axial = side = voiceMotion = null;
    if (voiceMove) {
      const origin = params.startPose;
      if (params.level!==0 || params.goals.length!==1 || params.loopToStart ||
          origin?.length!==3 || !origin.every(Number.isFinite)) throw Error('Invalid voice movement');
      const [x,y,h]=origin, dx=params.goals[0][0]-x, dy=params.goals[0][1]-y;
      const along=dx*Math.cos(h)+dy*Math.sin(h);
      if (Math.abs(dy*Math.cos(h)-dx*Math.sin(h))<1e-6)
        axial={origin:origin.slice(),sign:Math.sign(along),length:Math.abs(along)};
      else if (Math.abs(along)<1e-6) {
        const sign=Math.sign(dy*Math.cos(h)-dx*Math.sin(h));
        side={sign,length:Math.hypot(dx,dy),phase:'out',start:null};
      } else throw Error('Invalid voice axis');
    }
    goals = params.goals.map(p => p.slice());
    loopToStart = Boolean(params.loopToStart);
    nextGoal = params.first ?? 0;
    rejoin=passageWatch=passageLog=passageAhead=null;
    bendRequested=false;
    transit=null;
    exitRequired = false;
    exitAxis = null;
    exitWaitSince = null;
    aligningStart = recapturingStart = false;
    centerWait = null;
    partialStop = null;
    arrival = null;
    if (!directOnly) for (const state of Object.values(progress)) resetProgress(state);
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
    routeCost = crossing = requestedScan = null;
    approachRef = diversion = null;
    yielding=motionScan=null;
    view=null; viewedGoal=drivenGoal=null;
    bendGoal = null;
    steeringEstimate = pivotWait = null;
    running = true;
    holdReason = guardMessage = planMessage = '';
    lastHealthyAt = now();
    lastProgress = pausedProgress = recoveryScan = recoveryPose = null;
    needsPoseRecovery = false;
    frameHold = null;
    wallEpoch = null;
    lastFrameReview = sensorData?.mapping?.frame_review?.id ?? null;
    if (!directOnly) {
      detourHits.clear();
      lastMemoryScan = null;
      // The runner installs its initial telemetry before starting the route.
      if (!voiceMove && pose) rememberObstacles(updatedAt);
    }
    // Only the onboard runner supplies previous, measured returns. Keep them
    // through the first approach, even when they are in a wheel blind spot.
    for (const point of params.priorHits || []) {
      const key = point.map(value => Math.round(value / .02)).join(',');
      detourHits.set('prior:'+key, {point: point.slice(), expires:now()+20000});
    }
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
  function matchesHome(m, target) {
    return Number.isSafeInteger(resetTicket) && resetTicket >= 0 &&
      m?.reset?.ticket === resetTicket && m.reset.pending === false && m.home_ticket === resetTicket &&
      Array.isArray(m.home) && m.home.length === 2 && m.home[0] === target[0] && m.home[1] === target[1];
  }
  // The runner has already braked on the original lease. Change its goal once,
  // keeping the live obstacle memory, map epoch and accumulated stall budget.
  function returnHome(home) {
    const m = sensorData?.mapping, d = sensorData?.drive;
    if (!running || directOnly || voiceMove || batteryHome || routeLevel !== 0 ||
        !Array.isArray(home) || home.length !== 2 || !home.every(Number.isFinite) ||
        !matchesHome(m, home) || sensingIssue() || m.id !== mapId ||
        !d?.armed || d.estop || d.fault || d.level !== 0 || sensorData.ultrasonic_stop ||
        d.rpm?.length !== 2 || !d.rpm.every(v => v === 0) || !(Math.abs(wallClock()-d.rpm_stamp_ms) <= 250) ||
        pose?.length !== 3 || !pose.every(Number.isFinite) ||
        m.odom_pose?.length !== 3 || !m.odom_pose.every(Number.isFinite) || m.odom_stamp_ms !== m.pose_stamp_ms ||
        frameHold || holdReason || needsPoseRecovery || waypointFrameChanged() ||
        (m.frame_review && !(m.frame_review.ok && m.frame_review.settled)) ||
        exitRequired || constrained || transit || now()-lastHealthyAt >= 2400) {
      const reason = 'Low battery · cannot verify a safe return home';
      stopRoute(reason);
      throw new Error(reason);
    }
    batteryHome = home.slice();
    yielding=motionScan=null;
    approachRef=diversion=view=viewedGoal=drivenGoal=null;
    goals = [home.slice()];
    nextGoal = 0;
    startPose = null;
    loopToStart = aligningStart = recapturingStart = straightLeg = usedDetail = false;
    routeCost = crossing = bendGoal = requestedScan = pivotOrigin = pivotWait = null;
    arrival = partialStop = centerWait = steeringEstimate = lastProgress = pausedProgress = null;
    guardMessage = check = '';
    correctionAngle = null;
    planMessage = 'Low battery · checking route home';
    invalidateRoute(); // retire outstanding requests for the old waypoint
    planRoute();
  }
  const verifier = createWaypointPlanner();
  function freshCorrectionData(requireGrid = true) {
    const m = sensorData?.mapping, rpm = sensorData?.drive?.rpm, t = wallClock();
    return !directOnly && routeLevel === 0 && !aligningStart && !exitRequired &&
      Array.isArray(rpm) && rpm.length === 2 && rpm.every(v => Number.isFinite(v) && Math.abs(v)<=14) &&
      Math.abs(rpm[0]-rpm[1]) <= 8 &&
      (!requireGrid || m?.id === mapId) && m?.odom_pose?.length === 3 && m.odom_pose.every(Number.isFinite) &&
      [m.pose_stamp_ms, m.odom_stamp_ms, sensorData.lidar?.stamp*1000].every(stamp =>
        Number.isFinite(stamp) && t-stamp >= -30 && t-stamp <= 300) &&
      Number.isFinite(m.wheel_stamp_ms) && t-m.wheel_stamp_ms >= -30 && t-m.wheel_stamp_ms < 800;
  }
  function recheckCorrection(target) {
    if (!freshCorrectionData() || !grid?.free || grid.free.length !== grid.width * grid.height ||
        awaitingReplan || usedDetail || now()-plannedAt > 350 || !straightLeg || pivotOrigin ||
        legs[0]?.length !== 1 || !Number.isFinite(grid.step) || grid.step < .0099) return false;
    const radius = Math.max(...layout.footprint.map(p => Math.hypot(...p)))+.055;
    const remembered = Array.from(detourHits.values(),hit => hit.point);
    verifier.prepare(grid,true);
    return verifier.checkCorrection({pose,goals:[target],footprint:layout.footprint,radius,obstacles,remembered});
  }
  // Compare map poses at the same wheel position, including heading wrap.
  function frameShift(ref, odom) {
    const rot=ref.pose[2]-ref.odom[2], c=Math.cos(rot), s=Math.sin(rot);
    const dx=odom[0]-ref.odom[0], dy=odom[1]-ref.odom[1];
    return {meters:Math.hypot(pose[0]-ref.pose[0]-c*dx+s*dy, pose[1]-ref.pose[1]-s*dx-c*dy),
      radians:Math.abs(angleDiff(pose[2],odom[2]+rot))};
  }
  function rollingCorrection(target,angle,homeHeading=null,returnLine=false) {
    const prev=lastProgress, arc=prev?.arc, tick=now(), m=sensorData.mapping;
    const home=homeHeading!==null;
    // Only continue a moving, direct Slow leg to the very same waypoint.
    // Never start from rest, turn a constrained exit, or cut a planned corner.
    if (prev?.waypoint!==nextGoal || !prev.odom || !straightLeg || !pivotOrigin ||
        legs[0]?.length!==1 || (home ? distance(target,startPose)>returnGoal.aim+1e-6 :
          distance(target,returnLine ? startPose : goals[nextGoal])>1e-6) ||
        usedDetail || !grid || (grid.id!==undefined && grid.id!==mapId) ||
        !Number.isSafeInteger(m.id) || tick-plannedAt>350 || tick-prev.at>150 ||
        !freshCorrectionData(false) || !pose.every(Number.isFinite) ||
        prev.odom.length!==3 || !prev.odom.every(Number.isFinite) || Math.abs(m.pose_stamp_ms-m.odom_stamp_ms)>50 ||
        !(Math.abs(prev.poseStamp-prev.odomStamp)<=50) || m.pose_stamp_ms<prev.poseStamp ||
        m.odom_stamp_ms<prev.odomStamp || distance(m.odom_pose,prev.odom)>.03 ||
        Math.abs(angleDiff(m.odom_pose[2],prev.odom[2]))>.06 ||
        !(Math.abs(wallClock()-sensorData.drive.rpm_stamp_ms)<=250) ||
        !sensorData.drive.rpm.every(r=>r>0) || sensorData.ultrasonic_stop) return null;
    const d=distance(pose,target), e=Math.abs(angle);
    if (!home && !(d>=.30 && d<=2.5 && e<=.16)) return null;
    const matched=m.id===mapId && !awaitingReplan;
    const change=frameShift(prev,m.odom_pose);
    if (!arc && (!matched || m.pose_stamp_ms===prev.poseStamp)) return null;
    if (arc || home || returnLine) {
      if (change.meters>.03 || change.radians>.03) return null;
    } else if (change.meters<.01 && change.radians<.01) return null;
    // An already checked arc can span a short background grid load only
    // on a stable transform. Never initiate or accelerate on an old grid.
    if (!matched) {
      // Limit the whole handoff (not each tick) to 3 cm of the already
      // checked braking reserve. A second frame change requires a new plan.
      if (!arc || tick-arc.verified.at>250 || m.id<mapId || m.id<arc.latest ||
          (m.id!==mapId && mapId!==arc.grid) || distance(m.odom_pose,arc.verified.odom)>.03) return null;
      const drift=frameShift(arc.verified,m.odom_pose);
      if (drift.meters>.01 || drift.radians>.01) return null;
    }
    const anchor=arc?.anchor ?? {pose:prev.pose,odom:prev.odom};
    const shift=frameShift(anchor,m.odom_pose);
    if (!(shift.meters<=.20 && shift.radians<=.06)) return null;
    const gain=layout.turn_gain ?? followResponse.turnGain, track=layout.wheel_track_m;
    if (!(gain>0 && track>0)) return null;
    const cap=matched ? .58 : Math.min(.58,arc.v);
    let v,w,bow;
    if (home) {
      // Aim through the inner 3 cm of the arrival disk. Close to Home,
      // the bearing to its exact center is very sensitive to map noise.
      // Only steer toward the parking heading if that reduces the miss.
      const along=forwardDelta(pose,startPose);
      const side=(startPose[1]-pose[1])*Math.cos(pose[2])-(startPose[0]-pose[0])*Math.sin(pose[2]);
      if (!(along>.02 && Math.abs(side)<=returnGoal.aim)) return null;
      v=Math.min(cap,Math.max(.22,along*1.9));
      w=homeHeading*side>0 ? -Math.sign(homeHeading)*Math.min(.075,1.7*Math.abs(homeHeading),v*.12/gain) : 0;
      target=robotPoint(along,0,pose);
      // Bound lateral departure from the current heading over the whole
      // approach at the maximum commanded curvature (2 * .12 / track).
      bow=.03+.12*along*along/track;
    } else {
      // Pure pursuit curvature is 2 sin(error) / distance.
      const factor=track*Math.sin(angle)/d;
      if (!(Math.abs(factor)<=.14)) return null;
      v=Math.min(cap,d*1.9);
      w=-v*factor/gain;
      bow=d*.5*Math.tan(e*.5);
    }
    const requestedW = w;
    if (!(Math.abs(w)<=.15) || (!matched &&
        (w*arc.requestedW<0 || Math.abs(w)>Math.abs(arc.requestedW)+.01))) return null;
    // Ease into an already checked forward arc. Never hold steering through
    // a sign change or exceed the current curvature. Keep the raw pose for
    // obstacle checks, replanning, stall detection and arrival.
    if (!home) {
      const prior = arc && arc.w*w>0 ? Math.abs(arc.w) : 0;
      const elapsed = Math.min(50,Math.max(0,tick-prev.at));
      const limit = matched ? prior + elapsed*.0005 : prior;
      if (Math.abs(w)>limit) {
        w = Math.sign(w)*limit;
        // Reserve a further interval of travel for the steering ramp.
        bow += .03;
      }
    }
    const frameMargin=shift.meters+2*distance(pose,target)*Math.sin(shift.radians*.5);
    const radius=Math.max(...layout.footprint.map(p=>Math.hypot(...p)))+.055+.13+bow+frameMargin;
    const memory=[];
    for (const hit of detourHits.values()) if (hit.expires>tick) memory.push(hit.point);
    verifier.prepare(grid,true);
    const raw=bodyHits.map(([x,y])=>robotPoint(x,y,pose));
    if (!verifier.arcClear(pose,target,radius,raw.concat(obstacles),memory)) return null;
    const verified=matched ? {at:tick,pose:pose.slice(),odom:m.odom_pose.slice()} : arc.verified;
    return {v,w,requestedW,anchor,verified,latest:m.id,grid:mapId,returnLine};
  }
  function recheckExit(target) {
    if (!grid?.free || grid.free.length !== grid.width * grid.height ||
        !Number.isFinite(grid.step) || grid.step < .0099 || !pose?.every(Number.isFinite)) return false;
    const remembered = [];
    for (const {point,expires} of detourHits.values()) if (exitRequired || expires > now()) remembered.push(point);
    const radius = Math.max(...layout.footprint.map(p => Math.hypot(...p))) + .055;
    verifier.prepare(grid,true);
    return verifier.checkExit({pose,goals:[target],footprint:layout.footprint,radius,obstacles,remembered});
  }
  // Only continue an already rolling Slow crossing during one grid transfer.
  // Never start, turn, renew or accelerate on a pending revision. Charge
  // elapsed time and wheel travel to the last fully matched observation.
  function passageTransfer(target) {
    const p=lastProgress, proof=p?.passage, m=sensorData.mapping, d=sensorData.drive;
    const tick=now();
    if (!transit || !proof || !constrained || p.goal!==nextGoal || p.mode!=='driving' ||
        !freshCorrectionData(false) || !scanOdom(sensorData) || sensorData.ultrasonic_stop ||
        !Number.isSafeInteger(m.id) || m.id<=mapId || proof.grid!==mapId ||
        (proof.pending!==null && proof.pending!==m.id) || proof.ticket!==m.reset.ticket ||
        distance(proof.target,target)>1e-6 || distance(pose,target)<.15 ||
        !(tick-proof.at>=0 && tick-proof.at<=150 && tick-p.at<=75) ||
        !(m.odom_stamp_ms>=proof.stamp && distance(proof.odom,m.odom_pose)<=.02) ||
        !d.rpm.every(r=>r>0) || !(Math.abs(wallClock()-d.rpm_stamp_ms)<=200)) return null;
    const drift=frameShift(proof,m.odom_pose);
    if (!(drift.meters<=.01 && drift.radians<=.01)) return null;
    return {...proof,pending:m.id};
  }
  function recheckStraight(candidate, target = legs[0]?.[0]) {
    if (directOnly || exitOnly || !straightLeg || legs[0]?.length !== 1 || !candidate?.free || !pose ||
        usedDetail || candidate.step < .0099 || !Number.isFinite(candidate.step) ||
        candidate.width * candidate.height > 640 * 640 ||
        candidate.free.length !== candidate.width * candidate.height) return false;
    // Bound the synchronous sweep. Larger checks stay on the planner worker.
    if (distance(pose, target) / candidate.step > 256) return false;
    const radius = Math.max(...layout.footprint.map(p => Math.hypot(...p))) + .055;
    const remembered = [];
    for (const {point, expires} of detourHits.values()) {
      if (expires <= now()) continue;
      if (distance(point, pose) <= Math.max(radius + .03, point[2] || 0)) return false;
      remembered.push(point);
    }
    verifier.prepare(candidate, true);
    return verifier.checkStraight({pose, goals: [target], radius, footprint: layout.footprint, obstacles, remembered});
  }
  // A new grid may take several ticks to decode. A native free disk on
  // that exact revision can continue one Slow pivot only. Never renew the
  // old center, start from rest or carry this check into forward travel.
  function freshPivot(angle) {
    const {mapping:m,drive,lidar}=sensorData, proof=m.pivot_clearance, t=wallClock();
    const prev=lastProgress, tick=now();
    if (directOnly || voiceMove || routeLevel!==0 || exitRequired || exitOnly || correction ||
        !straightLeg || legs[0]?.length!==1 || partial || !pivotOrigin || !proof ||
        prev?.mode!=='turning' || prev.direction!==Math.sign(angle) || prev.goal!==nextGoal ||
        !(tick-prev.at>=0 && tick-prev.at<=100) || !(tick-plannedAt<=350) ||
        !((m.id>mapId && !awaitingReplan) || (m.id===mapId && awaitingReplan)) ||
        (pivotWait && (m.id!==pivotWait.id || tick-pivotWait.at>350)) ||
        !Number.isSafeInteger(m.id) || proof.id!==m.id || proof.ticket!==resetTicket ||
        proof.scanId!==lidar.id || proof.poseMs!==m.pose_stamp_ms ||
        !Array.isArray(proof.center) || proof.center[0]!==pose[0] || proof.center[1]!==pose[1] ||
        !(proof.gridAgeMs>=0 && proof.gridAgeMs+t-sensorData.clock_ms<=350) ||
        !scanOdom(sensorData) || !prev.odom || !steeringEstimate || sensorData.ultrasonic_stop ||
        ![sensorData.clock_ms,lidar.stamp*1000,m.pose_stamp_ms,m.wheel_stamp_ms,drive.rpm_stamp_ms]
          .every(s=>Number.isFinite(s) && t-s>=0 && t-s<=200) ||
        !Array.isArray(drive.rpm) || drive.rpm.length!==2 || !drive.rpm.every(Number.isFinite) ||
        Math.abs(drive.rpm[0]+drive.rpm[1])>2 || (drive.rpm[1]-drive.rpm[0])*prev.direction<=0 ||
        distance(prev.odom,m.odom_pose)>.01 || distance(pose,pivotWait?.origin || pivotOrigin)>.06)
      return false;
    const shift=frameShift(prev,m.odom_pose);
    const radius=Math.max(...layout.footprint.map(p=>Math.hypot(...p)))+.055+.03;
    if (shift.meters>.06 || shift.radians>.06 || !(proof.radius>=radius-1e-9) ||
        bodyHits.some(p=>Math.hypot(p[0],p[1])<=radius) ||
        obstacles.some(p=>distance(p,pose)<=radius+(p[2]||0))) return false;
    for (const {point,expires} of detourHits.values())
      if (expires>tick && distance(point,pose)<=radius+(point[2]||0)) return false;
    return true;
  }
  // A changed cell farther down the route can invalidate the whole plan
  // while the current approach is still clear. Only continue an existing
  // Slow approach on the NEW grid. Recheck the stopping envelope each tick.
  function bendClear(corner,turn) {
    const ref=bendWait, prev=lastProgress, m=sensorData.mapping, d=sensorData.drive;
    const tick=now();
    if (!awaitingReplan || turn || !ref || ref.bend.target!==corner ||
        prev?.bend?.target!==corner || prev.goal!==nextGoal || prev.mode!=='driving' ||
        !freshCorrectionData() || !scanOdom(sensorData) || sensorData.ultrasonic_stop ||
        !d.rpm.every(v=>v>0) || !(Math.abs(wallClock()-d.rpm_stamp_ms)<=200) ||
        !(tick-ref.at>=0 && tick-ref.at<=150 && tick-prev.at<=75) ||
        !(m.odom_stamp_ms>=ref.odomStamp && distance(ref.odom,m.odom_pose)<=.02) ||
        Math.abs(angleDiff(ref.odom[2],m.odom_pose[2]))>.06 ||
        !(forwardDelta(pose,corner)>.065+.02+.01)) return false;
    const drift=frameShift(ref,m.odom_pose);
    if (!(drift.meters<=.01 && drift.radians<=.01)) return false;
    // Require both the full disk along the centerline and the swept chassis
    // through steering and braking in either direction. Do not inflate cells
    // behind the axle by the steering excursion at the far end of the sweep.
    const reach=.02+.13;
    const radius=Math.max(...layout.footprint.map(p=>Math.hypot(...p)))+.055+.03;
    const live=bodyHits.map(([x,y])=>robotPoint(x,y,pose)).concat(obstacles);
    const memory=Array.from(detourHits.values(),hit=>hit.point);
    verifier.prepare(grid,true);
    return verifier.arcClear(pose,robotPoint(reach,0,pose),radius,live,memory) &&
      verifier.checkApproach({pose,footprint:layout.footprint,obstacles:live,remembered:memory},reach);
  }
  function setGridId(id, nextGrid) {
    if (mapId === id) return;
    if (mapId !== null && id < mapId) stopRoute('Route stopped · map restarted');
    // A coarse free-cell comparison cannot detect changes within a mixed cell.
    // Require a new plan if turning clearance depended on native pixels.
    const current = running && !usedDetail && layout && now() - plannedAt <= 1200 &&
      !holdReason && !bendWait && legs.length;
    // In a committed passage only the first straight segment may run.
    // Its exit and swept footprint are rechecked on every control tick.
    const activeLeg=constrained && transit && current ? legs[0].slice(0,1) : legs[0];
    let carry = current && legClearanceUnchanged(grid, nextGrid, pose, activeLeg,
      Math.max(...layout.footprint.map(p => Math.hypot(...p))) + 0.055);
    // A change inside the broad comparison margin can be outside the actual
    // straight sweep. Revalidate both the sweep and the complete pivot disk.
    if (!carry && current && lastProgress && !awaitingReplan &&
        grid && nextGrid && grid.step === nextGrid.step &&
        grid.origin.every((v,i) => v === nextGrid.origin[i]) && recheckStraight(nextGrid)) {
      carry = true;
      // Never start a new pivot on a carried plan. Continuing a turn also
      // requires current sensor data and an existing nearby pivot approval.
      const continuing = lastProgress.mode === 'turning' && pivotOrigin &&
        distance(pose, pivotOrigin) <= .03 && sensorData.mapping.id === id;
      pivotOrigin = continuing ? pose.slice(0, 2) : null;
    }
    // Keep the current target only as a steering reference. No corner
    // advance, pivot, second revision or restart from a hold is allowed.
    if (!carry && current && !awaitingReplan && lastProgress?.bend && !frameHold &&
        !passage && !transit && !partial && !crossing && !straightLeg && !exitRequired &&
        !correction && !exitOnly && legs[0]?.length>1 && lastProgress.bend.target===legs[0][0] &&
        grid && nextGrid?.free && nextGrid.step===grid.step &&
        grid.origin.every((v,i)=>v===nextGrid.origin[i]) &&
        Number.isSafeInteger(id) && id>mapId && id===sensorData.mapping.id &&
        (nextGrid.id===undefined || nextGrid.id===id)) {
      bendWait=lastProgress;
      pivotOrigin=null;
      carry=true;
    }
    mapId = id;
    grid = nextGrid;
    if (carry) {
      // Reject outstanding replies from the old grid. The retained plan keeps its
      // original expiry while the replacement is being computed.
      generation++;
      pending = false;
      planningAt = -Infinity;
      awaitingReplan = true;
    } else {
      invalidateRoute();
    }
    planRoute();
  }
  function update(data, geometry, coverage) {
    const nextPose = data.mapping?.pose;
    const ticket = data.mapping?.reset?.ticket ?? 0;
    if (running && (data.mapping?.reset?.pending || (resetTicket !== null && ticket !== resetTicket))) stopRoute('Route stopped · map reset');
    if (running && batteryHome && !matchesHome(data.mapping, batteryHome)) stopRoute('Low battery · Home changed');
    if (running && pose && nextPose && (distance(pose, nextPose) > 0.65 || Math.abs(angleDiff(pose[2], nextPose[2])) > 0.8)) stopRoute('Route stopped · pose changed');
    resetTicket = ticket;
    sensorData = data;
    updatedAt = now();
    layout = geometry;
    pose = nextPose || null;
    if (running && !directOnly && !voiceMove)
      steeringEstimate=turnEstimate(steeringEstimate,data.mapping,wallClock());
    const reviewed=data.mapping?.frame_review;
    if (steeringEstimate && reviewed?.ok && reviewed.steering?.length===3 &&
        reviewed.steering.every(Number.isFinite))
      steeringEstimate={...steeringEstimate,pose:reviewed.steering.slice()};
    const hits = layout && data.lidar?.points ? projectScan(data, layout, pose, coverage) : {bodyHits: [], obstacles: []};
    bodyHits = hits.bodyHits;
    obstacles = hits.obstacles;
    observation++;
    if (running && lastProgress?.mode==='driving' && lastProgress.goal===nextGoal &&
        data.drive?.rpm?.length===2 && data.drive.rpm.every(r=>r>0)) drivenGoal=nextGoal;
    // Observe each revolution, even while the planner worker is busy.
    if (pose && (directOnly || (running && !voiceMove))) rememberObstacles(updatedAt,hits.polar);
    if (running && !directOnly && !voiceMove && !side && pose && !batteryHome)
      observeCrossing();
    planRoute();
  }
  function invalidateRoute() {
    generation++;
    if (rejoin) {
      rejoin.ref=null;
      rejoin.ready=false;
      rejoin.reply=null;
    }
    viewRequested=false;
    bendWait=null;
    passage=constrained=false;
    passageEntry=-1;
    pending = false;
    awaitingReplan = false;
    followStep = null;
    plannedBlocker = guardBlocker = null;
    correction = exitOnly = false;
    partial = null;
    legs = [];
    planError = '';
    plannedAt = -Infinity;
    planningAt = -Infinity;
  }
  // A live return blocks immediately. A moving scan can clear memory only
  // with matched wheel odometry and a complete fan around the stored cell.
  function freeSpaceEvidence(polar) {
    const {lidar,drive,mapping:m} = sensorData;
    const stamp=lidar.stamp*1000, prev=lastMemoryScan, clock=wallClock();
    const feedback = drive?.rpm?.length===2 && drive.rpm.every(Number.isFinite) &&
      clock-drive.rpm_stamp_ms>=0 && clock-drive.rpm_stamp_ms<=220;
    const stationary = feedback && drive.rpm.every(r=>r===0);
    const anchor=scanOdom(sensorData);
    lastMemoryScan={id:lidar.id,stamp,pose:pose.slice(),time:m.pose_stamp_ms,ticket:resetTicket,
      stationary,anchor,odom:m.odom_pose,feedback};
    if (!prev || !detourHits.size || !polar || sensingIssue() || m.reset?.pending ||
        prev.ticket!==resetTicket || stamp-prev.stamp<55 || stamp-prev.stamp>180 ||
        clock-stamp<0 || clock-stamp>220 || !(m.pose_stamp_ms>prev.time) ||
        !feedback || (!directOnly && (exitRequired || holdReason || frameHold ||
          !pose.every(Number.isFinite) || !prev.pose.every(Number.isFinite)))) return null;
    const moving = !stationary || (!directOnly && !prev.stationary);
    let travel=0, yaw=0;
    if (moving) {
      if (directOnly || voiceMove || !prev.feedback || !prev.anchor || !anchor ||
          !(lidar.period>=.055 && lidar.period<=.18) || sensorData.ultrasonic_stop ||
          clock-m.pose_stamp_ms>220 || m.pose_stamp_ms>clock+30) return null;
      const predicted=transportPose(prev.pose,prev.odom,m.odom_pose);
      travel=distance(prev.anchor,anchor);
      yaw=Math.abs(angleDiff(prev.anchor[2],anchor[2]));
      if (travel>.05 || yaw>.09 || (travel<.0001 && yaw<.0001) || distance(predicted,pose)>.01 ||
          Math.abs(angleDiff(predicted[2],pose[2]))>.01) return null;
    } else if (distance(prev.pose,pose)>.015 || Math.abs(angleDiff(prev.pose[2],pose[2]))>.025) return null;

    // Scan timestamps refer to revolution midpoint. Interpolate the nearby
    // poses, never extrapolate through unobserved motion.
    const f=Math.max(0,Math.min(1,(stamp-prev.time)/(m.pose_stamp_ms-prev.time)));
    if (!moving && Math.abs(stamp-(prev.time+f*(m.pose_stamp_ms-prev.time)))>50) return null;
    if (lidar.timed && lidar.scan_ticket!==undefined && !anchor) return null;
    const measured=anchor ? scanMapPose(sensorData,pose) : [prev.pose[0]+f*(pose[0]-prev.pose[0]),prev.pose[1]+f*(pose[1]-prev.pose[1]),
      prev.pose[2]+f*angleDiff(pose[2],prev.pose[2])];
    const laser=layout.lidar, origin=robotPoint(laser.x,laser.y,measured);
    // Only beams that survived the chassis filter can establish free space.
    // A nearer, invalid or masked return breaks the fan. Keep both sides of
    // 0° adjacent and conservatively decline a fan crossing the rear seam.
    const valid=new Map(polar);
    const wrap=a=>((a%360+540)%360)-180;
    const rays=[];
    for (const [angle,r,q] of lidar.points) {
      if (!Number.isFinite(angle)) continue;
      const a=wrap(angle);
      const good=valid.get(angle)===r && Number.isFinite(r) && r>=.12 && r<=12 &&
        ((directOnly && q===undefined) || (Number.isFinite(q) && q>0)) &&
        !laser.wheel_masks_deg.some(([lo,hi])=>(a+360)%360>=lo && (a+360)%360<=hi);
      rays.push([a,good?r:0]);
    }
    rays.sort((a,b)=>a[0]-b[0]);
    // A registered sweep can use a metric bound at close range. A fixed
    // angular threshold alone can require millimetre spacing near the axle.
    // Require repeated, independent sweeps and keep the legacy criterion
    // for untimed input, Follow, and any sweep without matched odometry.
    const registered = !moving && !directOnly && !voiceMove && lidar.timed===true &&
      Number.isFinite(lidar.period) && lidar.period>=.055 && lidar.period<=.18 &&
      lidar.scan_ticket===resetTicket && anchor &&
      distance(prev.pose,pose)<.005 && Math.abs(angleDiff(prev.pose[2],pose[2]))<.01;
    // Accumulate only while the complete scan window is stationary.
    // A gap in time, a moving wheel or a registration change resets it.
    const previous = registered ? prev.fans || [] : [];
    const fans = registered ? [...previous.slice(-2),{origin,heading:measured[2],rays}] : [];
    lastMemoryScan.fans = fans;
    // Each scan must see both sides. At different viewpoints project the
    // beams into metres at the cell, never pool raw angles across motion.
    const sweeps = moving || (registered && crossing) ? [...(prev.sweeps || []).slice(-4),
      {origin,heading:measured[2],rays,travel,yaw,stamp:lidar.stamp}] : [];
    lastMemoryScan.sweeps=sweeps;
    // Near a mask boundary the measured endpoint can be visible while part
    // of its bookkeeping bin never is. Require fresh, independent beams on
    // BOTH sides of the actual hit. No timer ever clears a blind return.
    const stable=registered && prev.feedback && prev.stationary &&
      !sensorData.ultrasonic_stop && clock-m.pose_stamp_ms<=220 && m.pose_stamp_ms<=clock+30;
    if (stable) lastMemoryScan.stationaryRun=prev.stationaryRun || {};
    function endpointClear(hit) {
      const point=hit.point, run=lastMemoryScan.stationaryRun;
      if (!run || point[2] || !(lidar.stamp>hit.stamp)) return false;
      const range=distance(origin,point);
      if (!(range>.12 && range<=1.3)) return false;
      const bearing=wrap(laser.yaw_deg+(measured[2]-Math.atan2(point[1]-origin[1],point[0]-origin[0]))*180/Math.PI);
      const span=Math.atan(.01/range)*180/Math.PI;
      if (Math.abs(bearing)+span>=180 || laser.wheel_masks_deg.some(([lo,hi])=>
          (bearing+360)%360>=lo && (bearing+360)%360<=hi)) return false;
      let votes=hit.proof;
      if (!votes || votes.run!==run || distance(votes.origin,origin)>.005 ||
          Math.abs(angleDiff(votes.heading,measured[2]))>.01)
        votes=hit.proof={run,origin,heading:measured[2],samples:[]};
      let left=-Infinity,right=Infinity;
      // Do not count one exact ray as both sides. Invalid samples and
      // nearer objects in the measurement window break the sequence.
      let lo=0,hi=rays.length;
      while(lo<hi) {
        const mid=(lo+hi)>>>1;
        if (rays[mid][0]<bearing-span) lo=mid+1; else hi=mid;
      }
      for (let i=lo;i<rays.length && rays[i][0]<=bearing+span;i++) {
        const [a,r]=rays[i];
        if (!(r>range+memoryCell)) {votes.samples.length=0;return false;}
        if (a<bearing) left=a;
        if (a>bearing) right=Math.min(right,a);
      }
      if (!Number.isFinite(left) && !Number.isFinite(right)) return false;
      const samples=votes.samples;
      while (samples.length && lidar.stamp-samples[0].stamp>1.5) samples.shift();
      samples.push({stamp:lidar.stamp,left,right});
      // Complementary scan phases fill millimetre gaps. A run of only
      // one-sided returns can never release an endpoint near a mask.
      let pairs=0, close=0, spread=false;
      for (const v of samples) {
        if (Number.isFinite(v.left+v.right)) pairs++;
        if (Math.min(bearing-v.left,v.right-bearing)<span/2) close++;
        if ((Number.isFinite(v.left+left) && Math.abs(v.left-left)>.1) ||
            (Number.isFinite(v.right+right) && Math.abs(v.right-right)>.1)) spread=true;
      }
      if (!spread || !Number.isFinite(left+right)) return false;
      if (pairs>=3) return true;
      if (samples.length<6 || close<3) return false;
      const phases=side=>new Set(samples.map(v=>v[side]).filter(Number.isFinite)
        .map(angle=>Math.round(angle*10))).size;
      return Math.max(phases('left'),phases('right'))>=4;
    }
    function cellClear(point,hitStamp) {
      // Cover the entire quantized cell, plus registration uncertainty.
      const dx=Math.round(point[0]/memoryCell)*memoryCell-origin[0];
      const dy=Math.round(point[1]/memoryCell)*memoryCell-origin[1];
      const d=Math.hypot(dx,dy);
      // Include translation and beam sweep during a moving revolution.
      const pad=memoryCell/Math.SQRT2+.025+travel+(d+Math.hypot(laser.x,laser.y))*yaw;
      if (!(d>.12+pad)) return false;
      const angle=wrap(laser.yaw_deg+(measured[2]-Math.atan2(dy,dx))*180/Math.PI);
      const half=Math.asin(pad/d)*180/Math.PI;
      // Dense coverage from this scan needs no history.
      function bracket(samples, center, limit, collect) {
        let i=0;
        while (i+1<samples.length && samples[i+1][0]<center-half) i++;
        if (!samples.length || samples[i][0]>center-half) return false;
        for (;i<samples.length;i++) {
          const [a,r]=samples[i];
          if (r<=d+pad+(collect ? .005 : 0)) return false;
          if (collect) collect.push(a-center);
          if (a>=center+half) return true;
          if (!samples[i+1] || samples[i+1][0]-a>limit) return false;
        }
        return false;
      }
      if (moving || (crossing && sweeps.length===5 && !bracket(rays,angle,1.25))) {
        if (bracket(rays,angle,Math.min(1.25,Math.atan(.02/(d+pad))*180/Math.PI))) return true;
        if (sweeps.length<5 || !(sweeps[0].stamp>hitStamp)) return false;
        const offsets=[];
        let crossed=0, edgeGap=false;
        const cellPad=memoryCell/Math.SQRT2+.025;
        for (const s of sweeps) {
          const x=dx+origin[0]-s.origin[0], y=dy+origin[1]-s.origin[1];
          const range=Math.hypot(x,y);
          const margin=cellPad+s.travel+(range+Math.hypot(laser.x,laser.y))*s.yaw;
          if (range<=.12+margin) return false;
          const bearing=wrap(laser.yaw_deg+(s.heading-Math.atan2(y,x))*180/Math.PI);
          const exact=wrap(laser.yaw_deg+(s.heading-Math.atan2(point[1]-s.origin[1],point[0]-s.origin[0]))*180/Math.PI);
          const pointRange=distance(point,s.origin);
          let nearest=Infinity;
          const span=Math.asin(margin/range)*180/Math.PI;
          const spacing=Math.min(5,180/Math.PI*Math.atan(memoryCell/range));
          let i=0;
          while (i+1<s.rays.length && s.rays[i+1][0]<bearing-span) i++;
          if (!s.rays.length || s.rays[i][0]>bearing-span) return false;
          for (;;i++) {
            const [a,r]=s.rays[i];
            if (r<=range+margin+.005) return false;
            nearest=Math.min(nearest,pointRange*Math.abs(Math.sin((a-exact)*Math.PI/180)));
            offsets.push(range*Math.sin((a-bearing)*Math.PI/180));
            if (a>=bearing+span) break;
            if (!s.rays[i+1]) return false;
            const next=s.rays[i+1][0];
            if (next-a>spacing) {
              // A space between distant returns at the outer edge of the
              // fan need not invalidate five direct views through a hit.
              // Keep the original rule for close, inflated or masked hits.
              const start=(a+360)%360;
              if (!moving || point[2] || pointRange<=.70+margin || next-a>2*spacing ||
                  (a<=exact && exact<=next) ||
                  Math.min(Math.abs(a-exact),Math.abs(next-exact))*Math.PI/180*pointRange<memoryCell/2 ||
                  laser.wheel_masks_deg.some(([lo,hi])=>
                    (start>=lo && start<=hi) || (lo-start+360)%360<=next-a)) return false;
              edgeGap=true;
            }
          }
          if (nearest<=.01) crossed++;
        }
        // With an edge gap, require a direct pass within 1 cm on every
        // sweep AND dense coverage of the central cell and outer margin.
        // This whole window is still just one of three clearance votes.
        if (edgeGap && crossed!==sweeps.length) return false;
        if (!edgeGap && crossed>=4) return true;
        offsets.sort((a,b)=>a-b);
        const inner=edgeGap ? memoryCell/2 : cellPad;
        for(let i=1;i<offsets.length;i++) {
          const lo=offsets[i-1], hi=offsets[i];
          if (lo<inner && hi>-inner && hi-lo>memoryCell/4) return false;
          if (edgeGap && Math.min(cellPad,hi)-Math.max(-cellPad,lo)>memoryCell/2) return false;
        }
        return true;
      }
      if (bracket(rays,angle,1.25)) return true;
      if (fans.length!==3) return false;
      const coverage=[];
      // Require additional angular coverage from independent scan phases.
      // Repeating the same incomplete fan cannot fill its own holes.
      let widest=0;
      for (const fan of fans) {
        if (distance(origin,fan.origin)>.003 || Math.abs(angleDiff(measured[2],fan.heading))>.005) return false;
        const center = wrap(angle+(fan.heading-measured[2])*180/Math.PI);
        const begin=coverage.length;
        if (!bracket(fan.rays,center,5,coverage)) return false;
        for (let j=begin+1;j<coverage.length;j++) widest=Math.max(widest,coverage[j]-coverage[j-1]);
      }
      coverage.sort((a,b)=>a-b);
      const gap = Math.min(widest-.1,3,180/Math.PI*Math.atan((memoryCell/4)/(d+pad)));
      for(let i=1;i<coverage.length;i++) {
        if (coverage[i-1]>=half || coverage[i]<=-half) continue;
        if (coverage[i]-coverage[i-1]>gap) return false;
      }
      return true;
    }
    return hit => {
      if (cellClear(hit.point,hit.stamp)) hit.clearScans=(hit.clearScans||0)+1;
      else hit.clearScans=0;
      return hit.clearScans>=3 || endpointClear(hit);
    };
  }
  function transientHit(point, at) {
    // Keep local waypoint hits through a blind sector, even on a long hold.
    // Outside the rolling window the original six-second reserve still applies.
    const until = at + 6000;
    return directOnly || voiceMove ? {point, expires:until} :
      {point, expires:Infinity, forgetOutsideAfter:until, stamp:sensorData.lidar.stamp};
  }
  function rememberObstacles(at,polar) {
    for (const [cell, hit] of detourHits) {
      if (!exitRequired && (hit.expires < at ||
          (hit.forgetOutsideAfter < at && distance(hit.point,pose)>1.2 && !sensingIssue())))
        detourHits.delete(cell);
    }
    if (directOnly || !voiceMove) {
      const scan=sensorData.lidar;
      if (!Number.isSafeInteger(scan?.id) || scan.id<=0 || !Number.isFinite(scan.stamp) || (lastMemoryScan &&
          (scan.id<=lastMemoryScan.id || scan.stamp*1000<=lastMemoryScan.stamp))) return;
      const clears=freeSpaceEvidence(polar);
      for (const [cell,hit] of detourHits) {
        if (hit.point[3]!=='LiDAR' || (directOnly && hit.point[2]) || cell.startsWith('prior:')) continue;
        if (!clears) {hit.clearScans=0;hit.proof=null;}
        else if (clears(hit)) detourHits.delete(cell);
      }
    }
    for (const point of obstacles) {
      if (point[3] !== 'LiDAR' || distance(point, pose) > 1.2) continue;
      const cell = point.slice(0, 2).map(value => Math.round(value / memoryCell)).join(',');
      if (detourHits.get(cell)?.point[2]) continue;
      detourHits.set(cell, transientHit(point,at));
    }
  }
  // Tracks can request a pause only. The original measurements, including
  // hidden hits, stay in the planner. Never drive on an extrapolated point.
  function observeCrossing() {
    const tick=now(), clock=wallClock();
    const frame=movingFrame(sensorData,pose,clock);
    if (yielding && (yielding.goal!==nextGoal || tick-yielding.last>550)) {
      // Loss of the advisory stream hands back to normal obstacle checks
      // with a new plan, never to an old motion command.
      yielding=null;
      invalidateRoute();
    }
    if (!frame || (motionScan && (frame.id<=motionScan.id || frame.stamp<=motionScan.stamp)) ||
        !scanOdom(sensorData) || sensingIssue() || holdReason || frameHold) return;
    motionScan=frame;
    if (exitRequired || transit || passage || correction || view || aligningStart || recapturingStart) return;
    const end=yielding?.end || legs[0]?.find(p=>distance(pose,p)>.065);
    if (!end || (!yielding && (awaitingReplan || tick-plannedAt>400))) return;
    const heading=Math.atan2(end[1]-pose[1],end[0]-pose[0]);
    if (!yielding && Math.abs(angleDiff(heading,pose[2]))>.45) return;
    const c=Math.cos(heading),s=Math.sin(heading);
    const front=Math.max(...layout.footprint.map(p=>p[0]));
    const side=Math.max(...layout.footprint.map(p=>Math.abs(p[1])));
    const reach=Math.min(distance(end,pose)+front+.12,[.80,1.0,1.22][routeLevel]??.8);
    const conflict=frame.items.find(t=>{
      if ((t.predicted && (!yielding || t.id!==yielding.id)) || t.age*1000+clock-frame.stamp>300) return false;
      const a=c*(t.x-pose[0])+s*(t.y-pose[1]), b=c*(t.y-pose[1])-s*(t.x-pose[0]);
      const along=c*t.vx+s*t.vy, lateral=c*t.vy-s*t.vx;
      const pad=t.radius+.08+Math.min(.07,t.spread);
      if (a < -pad || (a>reach+pad && along>=0)) return false;
      // Intersect the intervals when the measured cluster occupies the
      // upcoming lane. Reject receding and side-by-side traffic.
      const crossing=Math.abs(lateral)>.18 && (b*lateral<0 || Math.abs(b)<=side+pad);
      if (!crossing && along>=-.2) return false;
      let lo=0,hi=.95;
      for(const [p,v,min,max] of [[a,along,-pad,reach+pad],[b,lateral,-side-pad,side+pad]]){
        if(Math.abs(v)<.001){if(p<min || p>max)return false; continue;}
        const ta=(min-p)/v, tb=(max-p)/v;
        lo=Math.max(lo,Math.min(ta,tb));hi=Math.min(hi,Math.max(ta,tb));
      }
      return hi>=lo;
    });
    if (conflict) {
      if (!yielding) {
        yielding={goal:nextGoal,end:end.slice()};
        invalidateRoute();
      }
      Object.assign(yielding,{last:tick,clear:0,id:conflict.id,x:conflict.x,y:conflict.y});
    } else if (yielding) {
      // Three distinct post-crossing worker frames are required even if the
      // next plan appears clear. Only a *new* checked plan can then resume.
      if (++yielding.clear>=3 && tick-yielding.last>=120) {
        yielding=null;
        invalidateRoute();
      }
    }
  }
  function planRoute() {
    if (yielding || (rejoin && (!rejoin.ready || rejoin.reply))) return;
    if (frameHold && !frameHold.ready) return;
    if (side) return; // no waypoint steering or detours for a relative translation
    const targets = routeTargets();
    if (
      !running ||
      mapId === null ||
      // setGridId can run just before update() installs the matching pose
      // and scan. Do not bind the new occupancy to an obsolete observation.
      ((directOnly || batteryHome) && sensorData?.mapping?.id !== mapId) ||
      !layout ||
      !pose ||
      !goals.length ||
      nextGoal >= targets.length ||
      pending ||
      now() - planningAt < (directOnly ? 110 : 200)
    )
      return;
    // Let decide() resolve a lateral correction against this very scan
    // before posting an obsolete endpoint to a fast or synchronous worker.
    if (transit && !rejoin && lastProgress?.passage && passageShift(transit[0])) return;
    // A straight exit already has a fixed endpoint. Re-sweep it locally
    // against a new scan rather than moving that endpoint every worker
    // cycle. This can only sustain a current zero-yaw command. Reaching
    // the endpoint, braking or losing any evidence requires a worker plan.
    const end=exitOnly && exitRequired && legs[0]?.[0];
    const localExit=end && !directOnly && !voiceMove && !batteryHome && routeLevel===0 &&
      !rejoin && !frameHold && !holdReason && !awaitingReplan && !usedDetail &&
      lastProgress?.mode==='driving' && lastProgress.goal===nextGoal &&
      now()-lastProgress.at<=75 && now()-plannedAt<=450 &&
      sensorData.mapping.id===mapId && sensorData.lidar?.id>requestedScan?.id &&
      sensorData.lidar.stamp>requestedScan.stamp && !sensorData.ultrasonic_stop &&
      !sensingIssue() && scanOdom(sensorData) && recheckExit(end);
    // Recheck the old lane on a NEW scan before starting one background
    // search. It can keep going straight under that local check for the
    // usual 450 ms, even if the worker is late. Never renew on a retry.
    const prepareBend=transit?.length>1 && !bendRequested && !rejoin &&
      forwardDelta(pose,transit[0])<=bendLookahead && sensorData.lidar?.id>requestedScan?.id &&
      sensorData.lidar.stamp>requestedScan.stamp && !sensingIssue() &&
      rollingPassage(transit[0]) && openBend(transit[0]);
    pending = true;
    planningAt = now();
    requestedObservation = observation;
    passageAhead=null;
    requestedScan = {id:sensorData?.lidar?.id,stamp:sensorData?.lidar?.stamp};
    if (!directOnly && voiceMove) rememberObstacles(planningAt);
    const radius = Math.max(...layout.footprint.map(([x, y]) => Math.hypot(x, y))) + 0.055;
    if (localExit && verifier.checkPassage({pose,goals:[end],radius,obstacles,
        footprint:layout.footprint,remembered:Array.from(detourHits.values(),h=>h.point)})) {
      acceptPlan({generation,mapId,legs:[[end]],straight:[true],exitOnly:true,
        pivotOrigin:null,exitAxis,adjusted:['Straight to turning space · recheck ahead']});
      return;
    }
    if (prepareBend) {
      bendRequested=true;
      plannedAt=planningAt;
    }
    requestPlan({
      directOnly, generation, exitRequired, exitAxis, scanId:requestedScan.id, allowCorrection:freshCorrectionData(),
      ...(transit && !rejoin ? {transit} : {}),
      ...(prepareBend ? {prepareBend:true} : {}),
      ...(bendGoal===nextGoal && legs[0]?.length>1 && !passage && !transit &&
        !partial && !directOnly && !voiceMove ? {previousBend:legs[0][0]} : {}),
      ...(rejoin ? {straightRecovery:true,allowCorrection:false} : {}),
      allowPartial: !directOnly && !voiceMove && !batteryHome, keepBend: bendGoal === nextGoal,
      mapId,
      pose,
      goals: targets.slice(nextGoal),
      first: nextGoal,
      returnIndex: loopToStart ? goals.length : -1,
      obstacles,
      remembered: Array.from(detourHits.values(), hit => hit.point),
      radius,
      footprint: axial?.sign===-1 ? layout.footprint.map(([x,y])=>[-x,y]) : layout.footprint,
    });
  }
  // Compare the approach and middle of an alternate in map coordinates.
  // Grid revisions can split or merge segments without changing the corridor.
  // These samples are only for comparison, never targets for steering.
  function detourSample(leg, length, partial) {
    function pointAt(remaining) {
      let a=pose;
      for (const b of leg) {
        const d=distance(a,b);
        if (d>0 && d>=remaining)
          return [a[0]+(b[0]-a[0])*remaining/d,a[1]+(b[1]-a[1])*remaining/d];
        remaining-=d;
        a=b;
      }
      return a.slice(0,2);
    }
    return {length,partial:!!partial,approach:pointAt(.75),middle:pointAt(length/2)};
  }
  function sameDetour(a,b) {
    return a && a.partial===b.partial && Math.abs(a.length-b.length)<=Math.max(.5,.10*a.length) &&
      distance(a.approach,b.approach)<.45 && distance(a.middle,b.middle)<1;
  }
  // A shorter partial path can actually lose metres of progress. Compare
  // its remaining gap and approach before allowing a new steering target.
  function reviewApproach(data) {
    if (approachRef?.goal!==nextGoal) approachRef=diversion=null;
    if (directOnly || voiceMove || batteryHome || crossing || exitRequired || data.exitOnly || data.passage ||
        data.correction || data.constrained || data.passageEntry>=0 || data.continuing) {
      approachRef=diversion=null;
      return data;
    }
    const leg=data.legs?.[0];
    if (!leg?.length || data.error) { diversion=null; return data; }
    if (!data.partial || !Number.isFinite(data.partial.offset)) {
      approachRef=diversion=null;
      return data;
    }
    const tick=now(), gap=data.partial.offset, old=approachRef;
    let length=0, a=pose;
    for (const b of leg) {length+=distance(a,b);a=b;}
    const choice=detourSample(leg,length,data.partial);
    const recent=old && (tick-old.at<1500 || distance(pose,old.origin)<.5);
    const worse=recent && (gap-old.gap>Math.max(.5,.10*old.gap) ||
      (gap>=old.gap-.1 && length-old.length>Math.max(1,.20*old.length)));
    if (worse) {
      const scan=requestedScan, age=wallClock()-scan?.stamp*1000;
      const fresh=scan && age>=0 && age<300 && sensorData.mapping.id===mapId &&
        tick-planningAt<=350 && !sensingIssue() && !frameHold && !holdReason;
      if (!fresh || !diversion || !sameDetour(diversion.choice,choice) ||
          scan.stamp-diversion.scan.stamp>=.6) {
        diversion=fresh ? {at:planningAt,choice,scan,votes:1} : null;
      } else if (scan.id>diversion.scan.id && scan.stamp>diversion.scan.stamp) {
        diversion.scan=scan;
        diversion.votes++;
      }
      if (!diversion || diversion.votes<2 || planningAt-diversion.at<3500) {
        // A distant crossing need not stop a rolling robot. Only a new,
        // fully checked forward segment can be used, never the old path.
        const m=sensorData.mapping, d=sensorData.drive;
        const reach=Math.min(1,forwardDelta(pose,old.tip));
        if (diversion && routeLevel===0 && tick-old.at<3500 && lastProgress?.mode==='driving' &&
            lastProgress.goal===nextGoal && tick-lastProgress.at<100 && d.rpm.every(r=>r>0) &&
            freshCorrectionData() && scanOdom(sensorData) && !sensorData.ultrasonic_stop &&
            !m.reset?.pending && !data.usedDetail && data.pivotOrigin && distance(data.pivotOrigin,pose)<.03 &&
            grid?.free && grid.free.length===grid.width*grid.height && reach>=.65 &&
            Math.abs(angleDiff(Math.atan2(old.tip[1]-pose[1],old.tip[0]-pose[0]),pose[2]))<=.16) {
          const target=robotPoint(reach,0,pose), body=layout.footprint;
          const radius=Math.max(...body.map(p=>Math.hypot(...p)))+.055;
          const memory=Array.from(detourHits.values(),h=>h.point);
          verifier.prepare(grid,true);
          if (verifier.arcClear(pose,target,radius+.03,obstacles,memory) &&
              verifier.checkStraight({pose,goals:[target],radius,footprint:body,obstacles,remembered:memory}))
            return {legs:[[target]],straight:[true],pivotOrigin:pose.slice(0,2),
              partial:{...data.partial,offset:distance(target,routeTargets()[nextGoal]),provisional:true},
              adjusted:['Checking for a crossing']};
        }
        return {legs:[],error:'Holding · checking for a crossing'};
      }
    }
    diversion=null;
    approachRef={at:tick,goal:nextGoal,length,gap,origin:pose.slice(),tip:leg[0].slice()};
    return data;
  }
  // A newly obstructed aisle can turn one replan into an entire lap of
  // the floor. Brake first and keep asking for the original waypoint.
  function reviewDetour(data) {
    if (directOnly || voiceMove) return;
    if (routeCost?.goal!==nextGoal) routeCost=crossing=null;
    const leg=data.legs?.[0];
    if (data.exitOnly || data.correction || exitRequired) {
      // Constrained exits and frame recovery have their own stop/recheck rules.
      routeCost=crossing=null;
      return;
    }
    if (!leg?.length || data.error) {
      if (crossing) {crossing.votes=0;crossing.choice=null;}
      return;
    }
    let length=0, a=pose;
    for (const b of leg) {length+=distance(a,b);a=b;}
    const tick=now();
    // Retain the short-route reference through a brief period of no path
    // while stopped. Never count a side switch as more evidence for a detour.
    const committed=routeCost?.choice && distance(pose,routeCost.origin)<.5;
    const original=committed ? routeCost.original : routeCost?.length;
    const recent=routeCost && (tick-routeCost.at<1500 || distance(pose,routeCost.origin)<.5);
    if (!crossing && recent && length-original>Math.max(1,.2*original)) {
      const choice=detourSample(leg,length,data.partial);
      if (committed && sameDetour(routeCost.choice,choice)) return;
      crossing={at:tick,original,votes:0,scan:requestedScan,choice};
      return;
    }
    if (crossing) {
      const s=requestedScan, h=crossing;
      const fresh=s && s.id>h.scan?.id && s.stamp>h.scan?.stamp &&
        wallClock()-s.stamp*1000>=0 && wallClock()-s.stamp*1000<300 &&
        sensorData.mapping?.id===mapId && !sensingIssue() && !frameHold && !holdReason;
      if (!fresh) {h.votes=0;return;}
      const restored=!data.partial && length-h.original<=Math.max(.5,.10*h.original);
      const choice=restored ? null : detourSample(leg,length,data.partial);
      const consistent=s.stamp-h.scan.stamp<.6 && (restored ? h.restored : sameDetour(h.choice,choice));
      if (!consistent) {h.at=planningAt;h.choice=choice;}
      h.votes=consistent ? h.votes+1 : 1;
      h.restored=restored;
      h.scan=s;
      // A persistent blockage may use a freshly checked alternate. The
      // timer alone cannot release the brake or authorize a cached route.
      if (h.votes<2 || (!restored && planningAt-h.at<3500)) return;
      crossing=null;
      if (!restored) {
        routeCost={goal:nextGoal,length,at:tick,origin:pose.slice(),original:h.original,choice};
        return;
      }
    }
    if (!data.partial) routeCost={goal:nextGoal,length,at:tick,origin:pose.slice()};
  }
  function acceptPlan(data) {
    if (!running || data.generation !== generation || data.mapId !== mapId) return;
    if (rejoin) {
      // Worker completion is asynchronous. Consume it only in decide(),
      // after sampling current drive, pose, wall, sonar and LiDAR state.
      if (!pending || !rejoin.ready || rejoin.reply) return false;
      rejoin.reply=data;
      return true;
    }
    if (data.ahead) {
      // A new scan may arrive between the worker reply and the next tick.
      if (!transit || !pending || !data.continuing || !bendRequested || passageAhead) return false;
      passageAhead=data;
      return true;
    }
    if (batteryHome) {
      if (sensorData.mapping.id !== mapId) { invalidateRoute(); return; }
      // Even with partial planning disabled the planner may suggest a
      // nearby stopping spot. Only a complete plan to Home is eligible.
      const leg = data.legs?.[0];
      if (data.error || data.partial || data.exitOnly || data.pendingReturn || data.adjusted?.length ||
          data.legs?.length !== 1 || !Array.isArray(leg) || !leg.length ||
          !leg.every(p => Array.isArray(p) && p.length === 2 && p.every(Number.isFinite)) ||
          leg.at(-1)[0] !== batteryHome[0] || leg.at(-1)[1] !== batteryHome[1]) {
        stopRoute('Low battery · no complete route home');
        return;
      }
    }
    bendWait=null;
    pending = false;
    awaitingReplan = false;
    // Don't latch an exit from an obsolete grid while its replacement is
    // loading. Already committed straight exits remain locked to zero yaw.
    if (!directOnly && !exitRequired && sensorData?.mapping?.id !== mapId &&
        (data.correction || data.exitOnly || (data.straight?.[0] && data.legs?.[0]?.length === 2))) {
      invalidateRoute();
      return;
    }
    if ((exitRequired || transit) && data.pivotOrigin && !data.continuing) {
      // The worker may have planned before a new scan, grid or pose arrived.
      // Never drop the zero-yaw latch based on the worker's older pivot.
      const radius=Math.max(...layout.footprint.map(p=>Math.hypot(...p)))+.055;
      const fresh=grid?.free && pose && sensorData.mapping?.id===mapId &&
        !sensorData.ultrasonic_stop && now()-planningAt<=450 && distance(pose,data.pivotOrigin)<=.03;
      if (fresh) verifier.prepare(grid,true);
      if (!fresh || !verifier.checkPivot({pose,goals:[pose],radius,obstacles,exitRelease:true,
          remembered:Array.from(detourHits.values(),h=>h.point)})) {
        invalidateRoute();
        return false;
      }
    }
    data=reviewApproach(data);
    viewRequested=!batteryHome && data.reobserve===true && !!data.error && !data.legs?.length;
    reviewDetour(data);
    if (crossing) {
      // A proposed diversion must never become a displayed or executable
      // route. Retire the previous leg as well. Preserve the planning cadence
      // and acknowledge a fresh grid review for frame recovery while stopped.
      legs=[];
      partial=null;
      passage=constrained=straightLeg=correction=exitOnly=false;
      pivotOrigin=pivotWait=bendGoal=null;
      plannedBlocker=data.blocker ?? null;
      plannedAt=planningAt;
      planMessage='Holding · checking for a crossing';
      return false;
    }
    passage=data.passage===true && !directOnly && !voiceMove;
    passageEntry=data.passageEntry ?? -1;
    constrained=passage && data.constrained===true;
    if (data.pivotOrigin && !data.continuing) {
      if (transit && passageLog) passageLog={...passageLog,reason:'pivot rechecked',pivot:true,
        revision:mapId,scan:sensorData.lidar.id,ageMs:now()-planningAt};
      transit=null;
      bendRequested=false;
      passageWatch=null;
    }
    legs = data.legs || [];
    if (sensorData?.mapping?.id===mapId) pivotWait=null;
    partial = data.partial || null;
    if (!partial) partialStop = null;
    straightLeg = data.straight?.[0] === true;
    bendGoal = !straightLeg && legs[0]?.length>1 ? nextGoal : null;
    pivotOrigin = data.pivotOrigin;
    correction = data.correction === true;
    exitOnly = data.exitOnly === true;
    // A pose correction can make the goal appear aligned during a constrained
    // exit. Only a fresh clear pivot disk releases the zero-steering limit.
    if (pivotOrigin) {
      exitRequired = false;
      exitAxis = null;
      exitWaitSince = null;
    }
    else if (!directOnly && straightLeg && (exitOnly || legs[0]?.length === 2)) {
      if (!exitRequired) exitAxis=data.exitAxis ?? null;
      exitRequired=true;
    }
    followStep = data.followStep || null;
    plannedBlocker = data.blocker ?? null;
    approvedObservation = requestedObservation;
    usedDetail = data.usedDetail === true;
    plannedAt = planningAt; // Freshness starts with the pose and scan used to request this plan.
    planError = data.error || '';
    planMessage = planError || (loopToStart && nextGoal === goals.length ? 'Returning to start' : 'Navigating to waypoint ' + (nextGoal + 1) + ' of ' + goals.length);
    if (batteryHome) planMessage = 'Low battery · returning home';
    if (data.adjusted?.length) planMessage += ' · ' + data.adjusted.join(' · ');
    if (data.pendingReturn) planMessage += ' · ' + data.pendingReturn;
    return true;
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
  function forwardDelta(a, b) {
    return (b[0] - a[0]) * Math.cos(a[2]) + (b[1] - a[1]) * Math.sin(a[2]);
  }
  // A delayed map->odom correction can span several controller ticks. Compare
  // forward displacement in each frame at matched timestamps. Lateral changes
  // still use the normal swept-path checks and verified rolling correction.
  function waypointFrameChanged() {
    const p=lastProgress, m=sensorData.mapping;
    if (p?.mode!=='driving' || !p.odom || p.poseStamp!==p.odomStamp ||
        !m.odom_pose || m.pose_stamp_ms!==m.odom_stamp_ms || m.pose_stamp_ms<=p.poseStamp) return false;
    const ref=p.anchor && m.pose_stamp_ms-p.anchor.stamp<=150 ? p.anchor : p;
    return Math.abs(forwardDelta(ref.pose,pose)-forwardDelta(ref.odom,m.odom_pose))>.03;
  }
  function watchWaypointFrame(issue) {
    if (directOnly) return;
    const m=sensorData?.mapping, wall=m?.wall_check, review=m?.frame_review;
    // Even an already clear epoch needs a stop and a new plan. The supervisor
    // may have braked between two reads or while a command was in flight.
    const pendingWall=wall!=null && (wall.epoch!==wallEpoch || wall.blocked!==false);
    if (pendingWall && (voiceMove || !Number.isSafeInteger(wall.epoch) || wall.epoch<=0)) {
      stopRoute(voiceMove ? 'Voice move stopped · check position' : 'Route stopped · invalid wall check');
      return;
    }
    if (voiceMove) return;
    const newReview=review?.id!=null && review.id!==lastFrameReview;
    if (!issue && review?.id!=null) lastFrameReview=review.id;
    const changed=!issue && ((newReview && lastProgress) || waypointFrameChanged());
    if (!frameHold && !pendingWall && !changed) return;
    const tick=now(), clock=wallClock();
    if (!frameHold) {
      // Keep accumulated stall time. Neither the jump nor time spent braking
      // is evidence of progress. Repeated corrections cannot buy more drive time.
      if (lastProgress) {
        const mode=lastProgress.mode;
        progress[mode].elapsed+=tick-lastProgress.at;
        if (progress[mode].elapsed>1200) {
          stopRoute('Route stopped · pose did not advance while '+mode);
          return;
        }
      }
      // A localization hold supersedes a pending passage replacement.
      rejoin=null;
      frameHold={at:tick,wall:clock,epoch:pendingWall ? wall.epoch : null,review:review?.id,
        budget:frameBudget(review,clock)};
      lastProgress=pausedProgress=centerWait=arrival=steeringEstimate=pivotWait=null;
      pivotOrigin=null;
      invalidateRoute();
    }
    const h=frameHold;
    if ((pendingWall && wall.epoch!==h.epoch) || (review && review.id!==h.review)) {
      if (pendingWall) h.epoch=wall.epoch;
      if (review) h.review=review.id;
      h.wall=clock;
      h.ref=null;
      h.ready=false;
      invalidateRoute();
    }
    // A changing conflict may invalidate evidence, never extend the deadline.
    if (tick-h.at>=(h.epoch ? 8000 : h.budget)) {
      stopRoute(h.epoch ? 'Route stopped · walls could not be verified' :
                          'Route stopped · map correction could not be verified');
    }
  }
  function recoverWaypointFrame() {
    const h=frameHold, clock=wallClock(), {mapping:m,drive,lidar}=sensorData;
    const review=m.frame_review, wall=m.wall_check;
    guardMessage=h.epoch ? 'Holding · checking position against walls' : 'Holding · checking map correction';
    const fresh=(s,limit=300)=>Number.isFinite(s) && s>h.wall && clock-s>=-30 && clock-s<limit;
    const verified=s=>Number.isFinite(s) && s>h.wall && clock-s>=-30 && clock-s<=350;
    if (h.epoch && (wall?.epoch!==h.epoch || wall.blocked!==false || !verified(wall.checked))) {
      if (h.ready) invalidateRoute();
      h.ref=null;
      h.ready=false;
      return [0,0];
    }
    // Parked wheel reports can be 500 ms apart. Retain the stationary
    // reference between them, but never resume on an aging report.
    const stopped=drive.rpm?.length===2 && drive.rpm.every(v=>v===0) &&
      fresh(drive.rpm_stamp_ms,800) && fresh(m.wheel_stamp_ms,800) &&
      m.odom_pose?.length===3 && m.odom_pose.every(Number.isFinite) &&
      fresh(m.pose_stamp_ms) && m.pose_stamp_ms===m.odom_stamp_ms &&
      fresh(lidar.stamp*1000) && !sensorData.ultrasonic_stop;
    const ref=h.ref;
    if (!stopped || (ref && (distance(pose,ref.pose)>.01 || distance(m.odom_pose,ref.odom)>.01 ||
        Math.abs(angleDiff(pose[2],ref.pose[2]))>.02 || Math.abs(angleDiff(m.odom_pose[2],ref.odom[2]))>.02))) {
      if (h.ready) invalidateRoute();
      h.ref=null;
      h.ready=false;
      return [0,0];
    }
    if (!fresh(drive.rpm_stamp_ms) || !fresh(m.wheel_stamp_ms)) return [0,0];
    if (!ref) {
      h.ref={pose:pose.slice(),odom:m.odom_pose.slice(),stamp:m.pose_stamp_ms,
        wheel:m.wheel_stamp_ms,rpm:drive.rpm_stamp_ms,scan:lidar.id,laser:lidar.stamp};
      return [0,0];
    }
    if (h.review!=null && (review?.id!==h.review || !review.ok || !review.settled || !verified(review.checked))) {
      guardMessage=review?.id===h.review && review.ok && !review.settled && verified(review.checked) ?
        'Holding · confirming stable wall match' : 'Holding · confirming correction against current walls';
      if (h.ready) invalidateRoute();
      h.ready=false;
      return [0,0];
    }
    if (!h.ready) {
      if (!(lidar.id>ref.scan && lidar.stamp>ref.laser && m.pose_stamp_ms>ref.stamp &&
          m.wheel_stamp_ms>ref.wheel && (!h.epoch || drive.rpm_stamp_ms>ref.rpm) && m.id===mapId)) return [0,0];
      h.ready=true;
      invalidateRoute();
      planRoute();
      return [0,0];
    }
    if (m.id!==mapId || awaitingReplan || !Number.isFinite(plannedAt)) return [0,0];
    if (h.epoch) {
      if (planError || !legs.length || now()-plannedAt>1200) return [0,0];
      wallEpoch=h.epoch;
    }
    frameHold=null;
    guardMessage='';
    return false;
  }
  function rollingPassage(target) {
    const p=lastProgress, proof=p?.passage, t=now(), clock=wallClock();
    const {mapping:m,drive:d,lidar:l}=sensorData;
    if (!proof || proof.pending!==null || !passage || !constrained || rejoin || crossing || yielding ||
        view || partial || correction || voiceMove || batteryHome || !grid?.free ||
        grid.free.length!==grid.width*grid.height || !(grid.step>=.0099) || !Number.isFinite(grid.step) ||
        usedDetail || (grid.id!==undefined && grid.id!==mapId) || proof.grid!==mapId ||
        !Number.isSafeInteger(mapId) || proof.ticket!==m.reset?.ticket ||
        awaitingReplan || holdReason || frameHold || pivotWait || bendWait || planError ||
        transit.length<2 || !legs[0] || legs[0].length<2 || distance(legs[0][0],target)>1e-6 ||
        distance(transit.at(-1),routeTargets()[nextGoal])>1e-6 ||
        p.mode!=='driving' || p.goal!==nextGoal || distance(proof.target,target)>1e-6 ||
        !(t-plannedAt>=0 && t-plannedAt<=450 && t-proof.at>=0 && t-proof.at<=75) ||
        !freshCorrectionData() || !scanOdom(sensorData) || sensorData.ultrasonic_stop ||
        !d.rpm.every(r=>r>0) || Math.abs(d.rpm[0]-d.rpm[1])>1 ||
        !(Math.abs(clock-d.rpm_stamp_ms)<=200 && Math.abs(clock-m.wheel_stamp_ms)<=200 &&
          Math.abs(clock-l.stamp*1000)<=200 && m.odom_stamp_ms>=proof.stamp &&
          m.pose_stamp_ms>=p.poseStamp && distance(proof.odom,m.odom_pose)<=.02)) return false;
    const drift=frameShift(proof,m.odom_pose);
    return drift.meters<=.01 && drift.radians<=.01 && forwardDelta(proof.odom,m.odom_pose)>=0 &&
      Math.abs(angleDiff(m.odom_pose[2],proof.odom[2]))<=.01;
  }
  function canJoinBend(ahead) {
    const leg=ahead.legs?.[0], first=leg?.[0], target=transit?.[0];
    if (!target || !first || !bendRequested || !rollingPassage(target) || passageShift(target) ||
        ahead.error || ahead.partial || ahead.pendingReturn || ahead.usedDetail || ahead.adjusted?.length ||
        ahead.passage || ahead.exitOnly || ahead.correction || !ahead.pivotOrigin ||
        !(distance(pose,ahead.pivotOrigin)<=.03 && distance(pose,first)>=minBendLength &&
          distance(leg.at(-1),routeTargets()[nextGoal])<=1e-6 && now()-planningAt<=350)) return false;
    const angle=angleDiff(Math.atan2(first[1]-pose[1],first[0]-pose[0]),pose[2]);
    // Only blend into a forward curve. A pivot or a sharp turn still
    // requires the ordinary end-of-passage check at the actual bend.
    return Math.abs(angle)<=(ahead.straight?.[0] ? .05 : shallowAngle) && openBend(target);
  }
  function openBend(target) {
    if (!grid?.free || !(forwardDelta(pose,target)>.065)) return false;
    const footprint=layout.footprint, radius=Math.max(...footprint.map(p=>Math.hypot(...p)))+.055;
    const remembered=Array.from(detourHits.values(),h=>h.point);
    const live=bodyHits.map(([x,y])=>robotPoint(x,y,pose)).concat(obstacles);
    const q={pose,goals:[target],footprint,radius,obstacles:live,remembered};
    verifier.prepare(grid,true);
    // Enclose all axle positions in a forward cone through the braking
    // horizon. Sweep the whole padded disk on its edges. Its radius exceeds
    // the cone width, so this also covers the interior without charging
    // the lateral excursion at the far end to a point behind the axle.
    const reach=bendLookahead, track=layout.wheel_track_m;
    const gain=Math.max(1,Math.abs(layout.turn_gain ?? followResponse.turnGain));
    const minForward=Math.min(cruiseLimit,minBendLength*approachGain);
    const heading=reach*2*gain*steeringGain*shallowAngle/(minForward*track);
    if (!(heading>0 && heading<=.30) || !verifier.checkPassage(q) || !verifier.checkPivot(q))
      return false;
    const side=reach*Math.tan(heading), a=robotPoint(reach,side,pose), b=robotPoint(reach,-side,pose);
    return verifier.arcClear(pose,a,radius+.03,live,remembered) &&
      verifier.arcClear(pose,b,radius+.03,live,remembered) &&
      verifier.arcClear(a,b,radius+.03,live,remembered);
  }
  function lateralDelta(a,b) {
    return (b[1]-a[1])*Math.cos(a[2])-(b[0]-a[0])*Math.sin(a[2]);
  }
  function passageShift(target) {
    const forward=forwardDelta(pose,target);
    return Math.abs(lateralDelta(pose,target))>.03 && forward>.065 && forward<=localLidarRange;
  }
  // A small map correction can put a temporary bend off the straight
  // line the wheels are already following. Keep the physical heading and
  // at most the remaining authorized travel. Never move the operator pin,
  // renew plan freshness, or chain projections to follow a drifting pose.
  function realignPassage(target,forward,lateral) {
    if (!rollingPassage(target) || lastProgress.passage.realigned ||
        forward/grid.step>256 || Math.abs(lateral)>passageSideGap/2) return false;
    const p=lastProgress, proof=p.passage, t=now(), {mapping:m,lidar:l}=sensorData;
    const travel=forwardDelta(proof.odom,m.odom_pose);
    const prior=forwardDelta(proof.pose,proof.target), remaining=Math.min(forward,prior-travel);
    if (!(remaining>=bendLookahead)) return false;
    const end=robotPoint(remaining,0,pose), footprint=layout.footprint;
    const q={pose,goals:[end],footprint,radius:Math.max(...footprint.map(p=>Math.hypot(...p)))+.055,
      obstacles,remembered:Array.from(detourHits.values(),h=>h.point)};
    verifier.prepare(grid,true);
    if (!verifier.checkPassage(q) ||
        !verifier.checkPassage({...q,pose:proof.pose,goals:[robotPoint(prior,0,proof.pose)]})) return false;
    // Invalidate outstanding replies for the old bend, keeping only the
    // checked, zero-yaw lane. The usual per-command sweep still runs below.
    generation++;
    pending=false;
    planningAt=-Infinity;
    pivotOrigin=null;
    transit=[end,...transit.slice(1)];
    legs=[transit,...legs.slice(1)];
    p.passage={...proof,target:end,realigned:true};
    passageLog={trigger:'alignment',reason:'verified rolling passage',oldTarget:target,target:end,
      lateral,forward:remaining,revision:mapId,scan:l.id,pivot:false,ageMs:t-plannedAt};
    return true;
  }
  function checkTransit() {
    const m=sensorData.mapping, d=sensorData.drive, l=sensorData.lidar;
    const t=now(), clock=wallClock(), target=transit[0];
    const forward=forwardDelta(pose,target);
    const lateral=lateralDelta(pose,target);
    const shifted=passageShift(target);
    const fresh=(stamp,limit=300)=>Number.isFinite(stamp) && clock-stamp>=-30 && clock-stamp<=limit;
    const fail=reason=>{
      check=reason;
      guardMessage='Holding · '+reason;
      passageLog={...passageLog,reason,target,forward,lateral,revision:mapId,scan:l.id};
      return pauseForExitCheck();
    };
    if (passageWatch && m.odom_pose && fresh(m.wheel_stamp_ms) &&
        forwardDelta(passageWatch.odom,m.odom_pose)>.03) passageWatch=null;
    // The old endpoint can also lose its pivot disk while we brake.
    // Reacquire a lane only if a fresh local check rules out pivoting.
    let lostDisk=false;
    if (!rejoin && !shifted && forward<=.065 && forward>=-.065 &&
        m.id===mapId && grid?.free && !pivotOrigin) {
      verifier.prepare(grid,true);
      lostDisk=!verifier.checkPivot({pose,goals:[pose],obstacles,
        remembered:Array.from(detourHits.values(),h=>h.point),
        radius:Math.max(...layout.footprint.map(p=>Math.hypot(...p)))+.055});
    }
    if (!rejoin && (shifted || lostDisk) && routeLevel===0 && !aligningStart && !exitRequired &&
        !crossing && !yielding && !partial && !view && !correction) {
      if (shifted && realignPassage(target,forward,lateral)) return false;
      rejoin={wall:clock,ready:false};
      passageLog={trigger:shifted?'alignment':'turning space changed',oldTarget:target,
        brakeOffset:lateral,forward,lateral,brakeScan:l.id,revision:mapId};
      // Preserve transit until a replacement is independently checked.
      // Drop all outstanding worker replies, including the old steering plan.
      invalidateRoute();
    }
    if (rejoin || passageWatch || !legs.length || sensorData.ultrasonic_stop ||
        (passage && (now()-plannedAt>450 || forward<=.065))) {
      if (!passageWatch && m.odom_pose) passageWatch={at:t,odom:m.odom_pose.slice(),attempts:0};
      if (passageWatch && t-passageWatch.at>=6000) {
        stopRoute('Route stopped · no progress through straight passage');
        return null;
      }
    }
    if (!rejoin) {
      if (sensorData.ultrasonic_stop) return fail('ultrasonic stop');
      return false;
    }
    const r=rejoin;
    const revoke=reason=>{
      if (r.ready || r.ref) invalidateRoute();
      return fail(reason);
    };
    if (!grid?.free || m.id!==mapId || (grid.id!=null && grid.id!==mapId) ||
        m.reset?.pending || m.reset?.ticket!==resetTicket || m.wall_check?.blocked ||
        frameHold || holdReason || sensorData.ultrasonic_stop || !scanOdom(sensorData) ||
        !freshCorrectionData() || !fresh(d.rpm_stamp_ms,800) || !fresh(m.wheel_stamp_ms,800) ||
        !d.rpm.every(v=>v===0) || d.rpm_stamp_ms<=r.wall || m.wheel_stamp_ms<=r.wall ||
        l.stamp*1000<=r.wall) return revoke('confirming stopped passage');
    const ref=r.ref;
    if (ref && (distance(pose,ref.pose)>.01 || distance(m.odom_pose,ref.odom)>.01 ||
        Math.abs(angleDiff(pose[2],ref.pose[2]))>.02 ||
        Math.abs(angleDiff(m.odom_pose[2],ref.odom[2]))>.02 ||
        m.pose_stamp_ms<ref.stamp || l.id<ref.scan || l.stamp<ref.laser))
      return revoke('passage pose changed');
    if (r.ready && t-planningAt>450) return revoke('passage plan expired');
    if (!fresh(d.rpm_stamp_ms) || !fresh(m.wheel_stamp_ms)) return fail('waiting for wheel feedback');
    if (!ref) {
      r.ref={pose:pose.slice(),odom:m.odom_pose.slice(),stamp:m.pose_stamp_ms,scan:l.id,
        laser:l.stamp,wheel:m.wheel_stamp_ms,rpm:d.rpm_stamp_ms};
      return fail('confirming stopped passage');
    }
    if (!r.ready) {
      if (!(l.id>ref.scan && l.stamp>ref.laser && m.pose_stamp_ms>ref.stamp &&
          d.rpm_stamp_ms>ref.rpm && m.wheel_stamp_ms>ref.wheel &&
          t>=(passageWatch?.retryAt??-Infinity))) return fail('confirming stopped passage');
      r.ready=true;
      passageWatch.attempts++;
      planRoute();
    }
    const data=r.reply;
    if (!data) return fail('replanning straight passage');
    const leg=data.legs?.[0], end=leg?.[0], goal=routeTargets()[nextGoal];
    const q={pose,goals:[end],footprint:layout.footprint,obstacles,
      remembered:Array.from(detourHits.values(),hit=>hit.point),
      radius:Math.max(...layout.footprint.map(p=>Math.hypot(...p)))+.055};
    verifier.prepare(grid,true);
    const pivot=data.pivotOrigin && distance(pose,data.pivotOrigin)<=.03 && verifier.checkPivot(q);
    const straight=data.constrained && data.passage && !data.straight?.[0] && !data.pivotOrigin &&
      end && verifier.checkPassage(q);
    // A checked exit stops at the first turning space, without crediting
    // the waypoint. Confirm both earliest and nominal stopping disks again.
    const exit=data.exitOnly && data.straight?.[0] && !data.pivotOrigin &&
      leg?.length===1 && end && recheckExit(end) && verifier.checkPassage(q);
    const complete=goal && leg?.length && !data.adjusted?.length &&
      distance(leg.at(-1),goal)<=1e-6 && (straight || pivot);
    if (data.generation!==generation || data.mapId!==mapId || data.error ||
        data.partial || data.correction || data.usedDetail || !(exit || complete)) {
      passageWatch.retryAt=t+Math.min(1000,200*passageWatch.attempts);
      return revoke('no verified replacement passage');
    }
    passageLog={...passageLog,reason:exit?'straight to turning space':straight?'new straight target':'verified pivot',
      target:end,pivot:!!pivot,attempts:passageWatch.attempts,ageMs:t-planningAt,revision:mapId};
    rejoin=null;
    if (straight) transit=leg;
    if (exit) transit=null; // acceptPlan installs the separate zero-yaw exit latch.
    if (!acceptPlan(data)) return fail('checking replacement route');
    return false;
  }
  function pauseForExitCheck() {
    if (exitRequired) {
      if (exitWaitSince === null) exitWaitSince = now();
      if (now()-exitWaitSince >= 6000) {
        stopRoute('Route stopped · no verified straight exit');
        return null;
      }
    }
    // Position can update while braking for a new grid. Preserve the last
    // drive sample once. A hold itself never clears the stall watchdog.
    if (exitRequired && lastProgress?.mode === 'driving' && lastProgress.odom) {
      pausedProgress = {...lastProgress, exit:true};
    }
    lastProgress = null;
    return [0,0];
  }
  function recordFollowProgress(tick) {
    if (!lastProgress) return;
    const prior = lastProgress, state = progress[prior.mode], m = sensorData.mapping;
    const turn = prior.mode === 'turning';
    const delta = (a,b) => turn ? angleDiff(b[2],a[2])*prior.direction : forwardDelta(a,b);
    state.elapsed += Math.max(0,Math.min(tick,prior.until??tick)-prior.at);
    // SLAM and odometry are sampled asynchronously. Keep separate totals
    // over the same commanded intervals, never credit an unchanged stamp,
    // and never pay a negative SLAM correction back by driving farther.
    if (pose && m.pose_stamp_ms > prior.poseStamp)
      state.amount = Math.max(0,state.amount + delta(prior.pose,pose));
    const odom = m.odom_pose;
    state.requiresOdom ||= !!(prior.odom || odom);
    if (prior.odom && odom && m.odom_stamp_ms > prior.odomStamp &&
        Math.abs(m.odom_stamp_ms-m.pose_stamp_ms) <= 200 &&
        Math.abs(prior.odomStamp-prior.poseStamp) <= 200) {
      state.confirmed = Math.max(0,state.confirmed + delta(prior.odom,odom));
    }
    const drive = sensorData.drive;
    state.requiresWheels ||= Number.isFinite(prior.rpmSample);
    if (drive?.rpm?.length === 2 && drive.rpm_sample_id > prior.rpmSample && drive.rpm_stamp_ms > prior.rpmStamp) {
      const [l,r] = drive.rpm;
      state.wheelMotion ||= (turn ? (r-l)*prior.direction : l+r) > 0;
    }
    if (state.amount >= prior.threshold &&
        (!state.requiresOdom || state.confirmed >= prior.threshold*.5) &&
        (!state.requiresWheels || state.wheelMotion)) resetProgress(state);
    lastProgress = null;
  }
  function checkedMotion(v, w, arc = null) {
    const tick = now();
    const m = sensorData.mapping;
    // A delayed pose can arrive during braking. Count real forward progress
    // across one brief localization hold only after sensor recovery and a new
    // plan. Neither elapsed time nor a wheel reading alone proves movement.
    if (pausedProgress) {
      const prior = pausedProgress;
      pausedProgress = null;
      if (v * prior.linearSign > 0 && tick - prior.at <= 900 && m.odom_pose && prior.odom &&
          m.odom_stamp_ms > prior.odomStamp && m.wheel_sample_id > prior.wheelSample &&
          m.pose_stamp_ms > prior.poseStamp && Math.abs(m.odom_stamp_ms - m.pose_stamp_ms) < 100 &&
          Math.abs(angleDiff(pose[2],prior.pose[2])) < .08 &&
          Math.abs(angleDiff(m.odom_pose[2],prior.odom[2])) < .08) {
        const mapped = prior.linearSign * forwardDelta(prior.pose, pose);
        const rolled = prior.linearSign * forwardDelta(prior.odom, m.odom_pose);
        const agreed = Math.min(mapped, rolled);
        if (Math.abs(mapped - rolled) < .02 && Math.max(mapped, rolled) <= .10) {
          if (agreed >= prior.threshold) {
            progress.driving.amount = progress.driving.elapsed = 0;
          } else if (prior.exit && agreed >= .005) {
            // Two independently corroborated pieces can straddle a map update.
            // Accumulate only the smaller distance and count this interval once.
            progress.driving.amount += agreed;
            if (progress.driving.amount >= prior.threshold)
              progress.driving.amount = progress.driving.elapsed = 0;
          }
        }
      }
    }
    if (directOnly) {
      recordFollowProgress(tick);
      for (const mode of ['driving','turning']) {
        if (progress[mode].elapsed > 1200) {
          console.info('Follow stall',mode,progress[mode],sensorData.drive.rpm,pose,m.odom_pose);
          stopRoute('Route stopped · pose did not advance while ' + mode);
          return null;
        }
      }
    } else if (lastProgress) {
      const previous = side ? lastProgress.odom : lastProgress.pose, previousMode = lastProgress.mode;
      const measured = side ? m.odom_pose : pose;
      const state = progress[previousMode];
      state.elapsed += tick - lastProgress.at;
      if (previousMode === 'turning') {
        state.amount += angleDiff(measured[2], previous[2]) * lastProgress.direction;
      } else if (arc || lastProgress.arc) {
        // A frame correction is neither wheel travel nor a loss of progress.
        // Do not let repeated pose changes reset the stall watchdog.
        if (lastProgress.odom && m.odom_pose && m.odom_stamp_ms>lastProgress.odomStamp)
          state.amount += forwardDelta(lastProgress.odom,m.odom_pose);
      } else {
        state.amount += lastProgress.linearSign * forwardDelta(previous, measured);
      }
      if (state.amount >= lastProgress.threshold) {
        state.amount = state.elapsed = 0;
      } else if (state.elapsed > 1200) {
        stopRoute('Route stopped · pose did not advance while ' + previousMode);
        return null;
      }
    }
    const waypoint = v>0 && !directOnly && !voiceMove && routeLevel===0 && !recapturingStart &&
      straightLeg && pivotOrigin && !correction && !exitRequired && legs[0]?.length===1 ? nextGoal : null;
    const anchor=!directOnly && !voiceMove && v && pose && m.odom_pose && m.pose_stamp_ms===m.odom_stamp_ms ?
      (lastProgress?.anchor && m.pose_stamp_ms-lastProgress.anchor.stamp<150 ? lastProgress.anchor :
        {pose:pose.slice(),odom:m.odom_pose.slice(),stamp:m.pose_stamp_ms}) : null;
    lastProgress = {at: tick, pose: pose.slice(), ...motionMeasure(v,w),anchor,waypoint,arc,goal:nextGoal,
      rpmSample:sensorData.drive.rpm_sample_id, rpmStamp:sensorData.drive.rpm_stamp_ms,
      odom: m.odom_pose?.slice(), odomStamp: m.odom_stamp_ms, poseStamp: m.pose_stamp_ms,
      wheelSample: m.wheel_sample_id};
    return [v, w];
  }
  function motionMeasure(v,w) {
    // Opposing wheel commands primarily turn the axle, even with a
    // positive linear component. Use the drive mixer's steering gain.
    const gain = Math.abs(layout?.turn_gain ?? followResponse.turnGain);
    const pivot = directOnly && !!w && Math.abs(v) <= gain*Math.abs(w);
    const mode = v && !pivot ? 'driving' : 'turning';
    const effort = Math.abs(mode==='driving' ? v : w) * ([1, 2, 5][routeLevel] ?? 1);
    const threshold = mode==='driving' ? (effort<=.30 ? .012 : .023) : (effort<=.30 ? .025 : .045);
    return {mode, threshold, linearSign:Math.sign(v), direction:-Math.sign(w)};
  }
  function followOutput(v,w) {
    if (!directOnly || !lastProgress) return;
    if (!v && !w) return pauseFollowMotion();
    lastMotionWall=wallClock();
    brakeWall=null;
    // Measure the filtered command actually returned to the drive loop.
    Object.assign(lastProgress,motionMeasure(v,w));
  }
  // Called before consuming a new sensor packet. Until the downstream
  // checks finish, the last proposed motion is provisional. Discard just
  // that interval on a brake, retaining all prior stall evidence.
  function confirmFollowOutput(v,w,at,until) {
    if (!directOnly || !lastProgress) return;
    if (!(v || w) || until<=at) {
      lastProgress=null;
      if (lastMotionWall!==null && brakeWall===null) brakeWall=wallClock();
      return;
    }
    Object.assign(lastProgress,motionMeasure(v,w),{at,until});
  }
  function pauseFollowMotion() {
    if (directOnly && lastMotionWall!==null && brakeWall===null) brakeWall=wallClock();
    if (directOnly && lastProgress) {
      // Charge the last issued drive interval exactly once. The next
      // motion cannot inherit time spent stopped waiting for a tile.
      recordFollowProgress(now());
    }
  }
  function stoppedAfterMotion() {
    const d=sensorData?.drive, m=sensorData?.mapping, clock=wallClock();
    return directOnly && lastMotionWall!==null && brakeWall!==null && brakeWall>=lastMotionWall &&
      d?.rpm?.length===2 && d.rpm.every(n=>n===0) && d.rpm_stamp_ms>brakeWall &&
      d.rpm_stamp_ms<=clock && clock-d.rpm_stamp_ms<=200 &&
      m?.pose_stamp_ms>brakeWall && sensorData.lidar?.stamp*1000>brakeWall;
  }
  function followCommand(intent) {
    guardBlocker=null;
    const hit = p => { guardBlocker=describeBlocker(pose,robotPoint(p[0],p[1],pose),'lidar'); };
    function hold(reason) {
      pauseFollowMotion();
      guardMessage = reason;
      return [0,0];
    }
    const wait = 'Holding · waiting for a fresh route';
    if (sensorData.mapping.id!==mapId) return hold(wait);
    if (planError) return hold(planError);
    if (!intent || !followStep || !legs.length || now()-plannedAt > 365) return hold(wait);
    const {kind,origin,d,aim,limited,shortCurve} = followStep;
    if (intent.search && (kind!=='center' || limited || shortCurve)) return hold(wait);
    // An arc is only valid for this exact sensor snapshot. Narrow sweeps
    // must be rechecked with the current body returns before continuing.
    if (limited) {
      // Reserve for the incoming turn (up to 32 RPM differential), then
      // the slower arc through the drive timeout and wheel deceleration.
      const {mapping,lidar,drive} = sensorData, clock = wallClock();
      if (shortCurve && (!intent.continueCurve || !intent.allowApproach || intent.advance<.17 ||
          Math.abs(intent.error)>.14 || Math.abs(drive.rpm?.[0]-drive.rpm?.[1])>14 ||
          clock-Math.min(mapping.pose_stamp_ms,lidar.stamp*1000)>150)) return hold(wait);
      if (approvedObservation!==observation || now()-plannedAt>150 ||
          clock-Math.min(mapping.pose_stamp_ms,lidar.stamp*1000)>220 ||
          drive.rpm?.length!==2 || !drive.rpm.every(n=>Number.isFinite(n) && Math.abs(n)<=24) ||
          Math.abs(drive.rpm[0]-drive.rpm[1])>32 ||
          distance(pose,origin)>.03 || Math.abs(angleDiff(pose[2],origin[2]))>.04) return hold(wait);
    }
    // A bend is a short-lived steering hint within a full sweep grant.
    // Keep the wearer in view and re-evaluate from the current pose.
    const bend=followStep.detour;
    if (bend) {
      const path=intent.pursuit;
      if (!path || kind!=='track' || limited || shortCurve || !intent.allowApproach ||
          !intent.tracking || !intent.tag || !intent.advance || distance(path.target,bend.target)>.18 ||
          Math.abs(intent.observedError)>.35 || now()-plannedAt>150) return hold(wait);
      const to=point=>Math.atan2(point[1]-pose[1],point[0]-pose[0]);
      const direction=to(bend.point), heading=to(path.target);
      // At longer ranges the lateral approach limit binds before the
      // camera angle limit. Leave room to turn back toward the wearer.
      const offset=angleDiff(direction,heading);
      const bound=Math.asin(Math.min(.29,.65/distance(pose,path.target)));
      const error=angleDiff(heading+Math.max(-bound,Math.min(bound,offset)),pose[2]);
      if (!Number.isFinite(error) || distance(bend.point,pose)<.04 ||
          Math.abs(offset)>.35 || Math.abs(error)>.65) return hold(wait);
      intent={...intent,aim:Math.abs(error)>.028?Math.sign(error):0,error,turnCap:Math.min(intent.turnCap,.32)};
    }
    // Medium, open sweep: make small corrections quietly, then reach the
    // available acceleration sooner when the person moves off center.
    const liveTurn = intent.tag && intent.tracking && kind==='track';
    const absError = Math.abs(intent.error);
    const minTurn = liveTurn && !limited && intent.blend ? 1/(followResponse.mediumRPM*followResponse.turnGain) : .075;
    const effort = liveTurn ? Math.max(minTurn,followResponse.fineGain*absError+followResponse.extraGain*Math.max(0,absError-followResponse.fineAngle))
      : kind==='center' && intent.tag && intent.tracking ? Math.max(.075,absError*1.45)
      : Math.max(.16,absError*(intent.tracking ? 1.45 : 1.1));
    const turnLimit=shortCurve ? .20 : liveTurn && !limited ? followTurnMax : intent.tracking ? .38 : .24;
    let steer = intent.aim ? -intent.aim*Math.min(turnLimit,effort) : 0;
    if (kind === 'track' && intent.tracking) {
      if (distance(pose,origin) > .055 || now()-plannedAt > 280) return hold(wait);
      const radius = Math.max(...layout.footprint.map(p=>Math.hypot(...p)))+.055+.13;
      const obstacle=bodyHits.find(p=>Math.hypot(...p)<radius);
      if (obstacle) { hit(obstacle); return hold('Turn blocked · LiDAR'); }
      if (intent.trailGoal || followStep.trailGoal) {
        if (!intent.trailGoal || !followStep.trailGoal || !liveTurn || limited || shortCurve ||
            approvedObservation!==observation || distance(intent.trailGoal,followStep.trailGoal)>.001 ||
            now()-plannedAt>75 || !Number.isFinite(absError)) return hold(wait);
        const yaw=intent.aim ? -intent.aim*Math.min(followResponse.trailYaw,Math.max(.07,absError*1.35)) : 0;
        // Turn first at a sharp corner. The slow approach fades out before
        // the robot can cut across the inside of a recorded bend.
        const speed=followResponse.trailSpeed*Math.max(0,Math.min(1,(.40-absError)/.25));
        return checkedMotion(speed,yaw);
      }
      // Reserve wheel speed for the turn we can actually send this tick.
      // Only a fully checked moving arc can blend the two components.
      const blend = liveTurn && !limited && intent.blend;
      let cap = intent.turnCap ?? .52;
      if (blend && intent.allowApproach && intent.advance >= .17) {
        const previous = Math.sign(blend.prior) === Math.sign(steer) ? Math.abs(blend.prior) : 0;
        const rate = Math.abs(steer) < followResponse.fastSteer ? followResponse.fineRise :
          followResponse.forwardRise / followResponse.turnGain;
        if (steer) steer = Math.sign(steer)*Math.min(Math.abs(steer),previous+rate*blend.dt);
        // Unwinding a curve already accelerates the inner wheel. Spend only
        // the remaining acceleration on forward speed, never defer braking.
        const change = Math.abs(steer-blend.prior)*followResponse.turnGain;
        const rise = Math.max(0, 2*followResponse.forwardRise*blend.dt - change);
        if (blend.speed > 0) cap = Math.min(cap,blend.speed+rise);
        cap = Math.min(cap,blend.cap);
      }
      const v = intent.allowApproach && intent.advance >= .17 ?
        Math.min(shortCurve ? .22 : limited ? .32 : .52, intent.advance, .52-(liveTurn ? followResponse.turnGain : .8)*Math.abs(steer),
          cap) : 0;
      if (!v && !steer) return hold(wait);
      guardMessage = '';
      return checkedMotion(v,steer);
    }
    if (aim !== intent.aim) return hold(wait);
    guardMessage = '';
    if (kind === 'wait') return hold('Waiting for turning room');
    if (kind === 'center') {
      if (!aim || !pivotOrigin || distance(pose,pivotOrigin) > .03) return hold(wait);
      const radius=Math.max(...layout.footprint.map(p=>Math.hypot(...p)))+.055;
      const obstacle=bodyHits.find(p=>Math.hypot(...p)<radius);
      if (obstacle) { hit(obstacle); return hold('Turn blocked · LiDAR'); }
      // Only the final unrestricted in-place search uses the existing
      // Medium pivot limit. Taper over the last ~16° for a clean stop.
      if (intent.search && intent.fullSearch && !intent.advance && !intent.allowApproach)
        steer=-aim*Math.min(followTurnMax,Math.max(.16,2.2*absError));
      return checkedMotion(0,steer);
    }
    if (kind !== 'forward' && kind !== 'advance') return hold(wait);
    if (kind==='forward' && plannedBlocker && approvedObservation!==observation) return hold(wait);
    if (kind === 'advance' && (!intent.allowApproach || !aim || intent.advance < .17)) return hold(wait);
    if (kind === 'forward' && aim && !(intent.tag && intent.tracking && intent.preferStraight &&
        intent.allowApproach && intent.advance>=.17 && Math.abs(intent.error)<=.10)) return hold(wait);
    const dx=pose[0]-origin[0],dy=pose[1]-origin[1], c=Math.cos(origin[2]),s=Math.sin(origin[2]);
    const progress=dx*c+dy*s;
    if (Math.abs(angleDiff(pose[2],origin[2])) > .025 || Math.abs(dy*c-dx*s) > .015 ||
        progress < -.015 || progress >= d-.045 || intent.advance < .10) return hold(wait);
    const obstacle=bodyHits.find(([x,y])=>x>.1 && x<.42 && Math.abs(y)<.28);
    if (obstacle) { hit(obstacle); return hold('Path blocked · LiDAR ahead'); }
    // Forward permission is never steering permission, even if the person
    // changes direction while this reply is in flight.
    const straightCap=kind==='forward' && intent.tag ? (intent.turnCap ?? .52) : .52;
    return checkedMotion(Math.min(straightCap,kind==='advance' ? .32 : .52,Math.max(.22,Math.min(d-progress,intent.advance)*1.9)),0);
  }
  // Only bridge a background grid refresh for the same uninterrupted motion.
  // Never carry a motor command: recompute the entire sweep with live hits.
  function voiceGridReady() {
    if (!grid?.free) return false;
    const m=sensorData.mapping, prev=voiceMotion;
    if (m.id===mapId && !awaitingReplan) return true;
    if (!prev || now()-prev.verifiedAt>350 || now()-prev.at>150 ||
        !Number.isSafeInteger(m.id) || m.id<mapId || m.id<prev.latest ||
        (m.id!==mapId && prev.grid!==mapId) ||
        !prev.odom || m.odom_pose?.length!==3 || !m.odom_pose.every(Number.isFinite) ||
        !(Math.abs(wallClock()-m.odom_stamp_ms)<=350)) return false;
    // Compare the new pose with wheel travel in the last verified frame.
    const rot=prev.pose[2]-prev.odom[2], c=Math.cos(rot), s=Math.sin(rot);
    const dx=m.odom_pose[0]-prev.odom[0], dy=m.odom_pose[1]-prev.odom[1];
    return Math.hypot(pose[0]-prev.pose[0]-c*dx+s*dy,
                      pose[1]-prev.pose[1]-s*dx-c*dy)<=.04 &&
      Math.abs(angleDiff(pose[2],m.odom_pose[2]+rot))<=.08;
  }
  function sideCommand() {
    const m=sensorData.mapping, od=m.odom_pose, rpm=sensorData.drive.rpm;
    const fail=reason=>{stopRoute('Voice move stopped · '+reason);return null};
    const age=wallClock()-m.odom_stamp_ms;
    if (od?.length!==3 || !od.every(Number.isFinite) || !Number.isFinite(age) ||
        age< -30 || age>350 || rpm?.length!==2 || !rpm.every(Number.isFinite))
      return fail('wheel odometry unavailable');
    if (!voiceGridReady()) {guardMessage='Checking clearance';return [0,0];}
    if (!side.start) {
      side.start=od.slice();
      side.heading=od[2]+side.sign*Math.PI/2;
      side.pivot=od.slice();
    }
    const {phase,heading,start,length}=side;
    const turning=phase!=='straight';
    const delta=angleDiff(phase==='back'?start[2]:heading,od[2]);
    const remaining=turning ? length : length-forwardDelta(side.line,od);
    if (turning && distance(side.pivot,od)>.04) return fail('wheel center moved');
    if (!turning && (Math.abs(delta)>.08 || remaining>length+.04 || remaining<-.04 ||
        Math.abs((od[1]-side.line[1])*Math.cos(heading)-(od[0]-side.line[0])*Math.sin(heading))>.05))
      return fail('straight path changed');
    const radius=Math.max(...layout.footprint.map(p=>Math.hypot(...p)))+.055;
    rememberObstacles(now());
    const remembered=Array.from(detourHits.values(),hit=>hit.point);
    const target=robotPoint(Math.max(.06,remaining)*Math.cos(delta),Math.max(.06,remaining)*Math.sin(delta),pose);
    verifier.prepare(grid,true);
    const q={pose,goals:[target],radius,footprint:layout.footprint,obstacles,remembered};
    if (turning && !verifier.checkPivot(q)) return fail('turning space blocked');
    if (phase!=='back' && remaining>.03 && !verifier.checkStraight(q)) return fail('straight path blocked');
    if (!turning && remaining>.03 && !verifier.checkStraight({...q,goals:[robotPoint(remaining+.05,0,pose)]}))
      return fail('path ahead blocked');
    guardMessage=phase==='out'?'Turning 90°':turning?'Returning to original heading':'Driving straight';
    if (turning ? Math.abs(delta)<=Math.min(.026,.032/length) : remaining<=.03) {
      lastProgress=null;
      if (side.settle==null) side.settle=wallClock();
      if (wallClock()-side.settle<150 || m.odom_stamp_ms<=side.settle ||
          !(sensorData.drive.rpm_stamp_ms>side.settle) || rpm.some(r=>r!==0)) return [0,0];
      side.settle=null;
      if (phase==='back') {nextGoal=1;stopRoute('Arrived · original heading restored');return null;}
      if (phase==='out') {side.phase='straight';side.line=od.slice();}
      else {side.phase='back';side.pivot=od.slice();}
      return [0,0];
    }
    side.settle=null;
    if (turning) return checkedMotion(0,-Math.sign(delta)*Math.min(.60,Math.max(.13,Math.abs(delta)*1.4)));
    if (bodyHits.some(([x,y])=>x>.1 && x<.42 && Math.abs(y)<.28)) return fail('LiDAR ahead');
    return checkedMotion(Math.min(.58,Math.max(.15,remaining*1.9)),0);
  }
  function axialCommand() {
    const {origin,sign,length}=axial;
    const remaining=length-sign*forwardDelta(origin,pose);
    const offset=(pose[1]-origin[1])*Math.cos(origin[2])-(pose[0]-origin[0])*Math.sin(origin[2]);
    const stop = reason => { stopRoute('Voice move stopped · '+reason); return null; };
    if (Math.abs(offset)>.04 || Math.abs(angleDiff(pose[2],origin[2]))>.08 ||
        remaining>length+.04 || remaining<=0) return stop('heading or path changed');
    if (!straightLeg || legs[0]?.length!==1 || !voiceGridReady() || now()-plannedAt>650) {
      guardMessage='Checking straight path';
      return pauseForExitCheck();
    }
    const reverse=sign<0;
    let reverseLimit=.35;
    if (reverse) {
      // The tail masks the central rear laser sector. Require fresh rear packets.
      const rear=layout.ultrasonic.filter(s=>Math.cos(s.yaw_deg*Math.PI/180)<0);
      if (rear.length<2) return stop('rear sensors unavailable');
      const missing=[];
      // For a transverse wall project each ray onto the rearward axis.
      // Reserve 10 cm beyond the tail plus travel while polling, expiring
      // commands and braking. This cannot detect objects between beams.
      const tail=Math.min(...layout.footprint.map(([x])=>x));
      const clearance=.10;
      const rpm=sensorData.drive?.rpm;
      const metresPerRPM=layout.wheel_radius_m*2*Math.PI/60;
      if (!(metresPerRPM>0) || rpm?.length!==2 || !rpm.every(Number.isFinite))
        return stop('wheel feedback unavailable');
      const speed=Math.max(...rpm.map(Math.abs))*metresPerRPM;
      axial.echoes ??= new Map();
      for (const sensor of rear) {
        const r=sensorData.ultrasonic?.[sensor.channel];
        if (r?.limit==='near') return stop('obstacle behind');
        const far=r?.state==='out_of_range' && r.limit==='far' &&
          r.meters===null && Number.isSafeInteger(r.raw_um) && r.raw_um>4500000 && r.raw_um<0xffffff;
        const live=r?.state==='live' && Number.isFinite(r.meters);
        if (!far && !live && r?.state!=='no_echo') return stop(sensor.name+' communication or data failure');
        const previous=axial.echoes.get(sensor.channel);
        if (!Number.isSafeInteger(r.id) || r.id<=0 || (previous &&
            (r.id<previous.id || (r.id===previous.id &&
              (r.state!==previous.state || r.meters!==previous.meters || (far && r.raw_um!==previous.raw_um))))))
          return stop(sensor.name+' invalid sample');
        if (!previous || previous.id!==r.id)
          axial.echoes.set(sensor.channel,{id:r.id,at:now(),renewed:!!previous,state:r.state,meters:r.meters,raw_um:far?r.raw_um:null});
        const sample=axial.echoes.get(sensor.channel);
        if (now()-sample.at>950) return stop(sensor.name+' reading stale');
        // A far reply is a completed measurement, not a distance estimate.
        // At startup the first packet may be cached. Observe a new poll first.
        if (far) {
          if (!sample.renewed) missing.push(sensor.name+' awaiting fresh reading');
          continue;
        }
        if (!live) {
          missing.push(sensor.name+' no echo');
          continue;
        }
        const gap=-Math.cos(sensor.yaw_deg*Math.PI/180)*r.meters-(sensor.x-tail);
        // First observation may be cached for up to three seconds.
        // Once refreshed allow one sensor cycle, 500 ms drive expiry,
        // 300 ms braking allowance and 150 ms capture/dispatch latency.
        const horizon=(sample.renewed ? .95 : 3)+.50+.30+.15;
        const allowed=(gap-clearance)/horizon;
        if (!Number.isFinite(allowed) || allowed<=0 || speed>allowed ||
            (allowed<2*metresPerRPM && !sample.renewed)) {
          if (gap>clearance && !sample.renewed && speed===0) {
            missing.push(sensor.name+' awaiting fresh reading');
          }
          else return stop('rear clearance limit');
        }
        reverseLimit=Math.min(reverseLimit,Math.floor(allowed/metresPerRPM)/20);
      }
      if (missing.length) axial.waitSince ??= now();
      if (axial.waitSince!=null && now()-axial.waitSince>=900)
        return stop(axial.missingReason || 'rear reading timed out');
      if (missing.length) {
        axial.missingReason=missing.join(' · ');
        guardMessage='Waiting · '+axial.missingReason;
        lastProgress=null;
        return [0,0];
      }
      axial.waitSince=null;
      if (reverseLimit<.10) return stop('rear stopping margin');
    }
    const footprint=reverse ? layout.footprint.map(([x,y])=>[-x,y]) : layout.footprint;
    const lead=Math.max(...footprint.map(p=>p[0]));
    if (bodyHits.some(([x,y])=>sign*x>0 && sign*x<lead+.30 && Math.abs(y)<.28))
      return stop(reverse?'LiDAR behind':'LiDAR ahead');
    // Recheck the actual heading through the stopping margin, with the long
    // end of the chassis leading in reverse. Never pivot to chase a waypoint.
    const end=robotPoint(sign*(remaining+.05),0,pose);
    verifier.prepare(grid,true);
    const radius=Math.max(...footprint.map(p=>Math.hypot(...p)))+.055;
    const remembered=Array.from(detourHits.values(),hit=>hit.point);
    if (!verifier.checkStraight({pose,goals:[end],radius,footprint,obstacles,remembered}))
      return stop('straight path not clear');
    guardMessage='';
    return checkedMotion(sign*Math.min(reverse ? reverseLimit : .58,Math.max(.15,remaining*1.9)),0);
  }
  function command(intent) {
    if (!voiceMove) return decide(intent);
    const tick=now(), prev=voiceMotion;
    if (prev && prev.observation===observation) {
      voiceMotion=null;
      return [0,0];
    }
    const cmd=decide(intent);
    voiceMotion=null;
    if (!cmd?.some(Boolean)) return cmd;
    const m=sensorData.mapping, axis=cmd[0] ? 0 : 1;
    const matched=m.id===mapId && !awaitingReplan;
    const same=prev && prev.axis===axis && prev.value*cmd[axis]>0 && tick-prev.at<=150;
    if (!matched && !same) {lastProgress=null;return [0,0];}
    // Ramp up over several 20 Hz ticks. Never raise a lower clearance or
    // braking limit, and never increase speed during a grid handoff.
    const dt=same ? Math.min(100,tick-prev.at)/1000 : .05;
    const cap=(same ? Math.abs(prev.value) : 0)+(matched ? dt*2.4 : 0);
    cmd[axis]=Math.sign(cmd[axis])*Math.min(Math.abs(cmd[axis]),cap);
    if (lastProgress) Object.assign(lastProgress,motionMeasure(...cmd));
    voiceMotion={axis,value:cmd[axis],at:tick,observation,latest:m.id,grid:mapId,
      verifiedAt:matched ? tick : prev.verifiedAt,pose:matched ? pose.slice() : prev.pose,
      odom:matched ? m.odom_pose?.slice() : prev.odom};
    return cmd;
  }
  function continueToCenter() {
    // Only extend a verified, moving approach. Never start from rest, cut a
    // corner or chase the center after passing the point of closest approach.
    const prev = lastProgress ?? centerWait?.prior, m = sensorData.mapping, drive = sensorData.drive;
    if (prev?.mode !== 'driving' || prev.linearSign !== 1 || prev.arc || now()-prev.at > 150 ||
        !straightLeg || !pivotOrigin || correction || exitRequired ||
        legs[0]?.length !== 1 || distance(legs[0][0],startPose) > returnGoal.aim + 1e-6 ||
        now()-plannedAt > 350 || !Number.isSafeInteger(m.id) || sensorData.ultrasonic_stop ||
        prev.odom?.length !== 3 || m.odom_pose?.length !== 3 || !Number.isFinite(m.odom_stamp_ms) ||
        m.odom_stamp_ms < prev.odomStamp || m.pose_stamp_ms < prev.poseStamp ||
        Math.abs(m.odom_stamp_ms-m.pose_stamp_ms) > 50 ||
        !(Math.abs(wallClock()-drive.rpm_stamp_ms) <= 250) ||
        drive.rpm?.length !== 2 || !drive.rpm.every(v => v > 0 && v <= 6)) return false;
    // A grid load must not trigger an early pivot. Only carry an already
    // verified crawl through a short handoff, inside its braking reserve.
    // Recheck every live hit and the new grid as soon as it arrives.
    const approved = prev.center;
    if (m.id !== mapId || awaitingReplan) {
      if (centerWait || !approved || now()-approved.at > 150 || m.id < mapId || m.id < approved.latest ||
          (m.id !== mapId && approved.grid !== mapId) ||
          distance(approved.odom,m.odom_pose) > .01) return false;
      const drift = frameShift(approved,m.odom_pose);
      if (drift.meters > .005 || drift.radians > .01) return false;
    }
    const along = forwardDelta(pose,startPose);
    const lateral = Math.abs((startPose[1]-pose[1])*Math.cos(pose[2]) -
                            (startPose[0]-pose[0])*Math.sin(pose[2]));
    // Measured crawl-to-pivot coast is about 0.16 s at 4 RPM. Include the
    // age of this pose, and never drive on past the closest point.
    const speed = (drive.rpm[0]+drive.rpm[1])*Math.PI*layout.wheel_radius_m/60;
    const coast = speed*(.16 + Math.max(0,wallClock()-m.pose_stamp_ms)/1000);
    // Keep the verified 3 cm lateral corridor independent of the 2 cm
    // braking target. Never roll past closest approach to reach the target.
    if (!(along > coast && lateral <= returnGoal.aim)) return false;
    const change = frameShift(prev,m.odom_pose);
    return change.meters <= .01 && change.radians <= .03 &&
      recheckStraight(grid,robotPoint(along,0,pose));
  }

  function settleReturn(inside) {
    const {mapping:m,lidar,drive} = sensorData;
    const tick = now();
    arrival ??= {since:tick};
    arrival.outsideAt = null;
    const odom = m.odom_pose;
    const stopped = drive.rpm?.length === 2 && drive.rpm.every(v => batteryHome ? v === 0 : Math.abs(v) <= 1) &&
      Math.abs(wallClock()-drive.rpm_stamp_ms) <= 250 && odom?.length === 3 &&
      odom.every(Number.isFinite) && Math.abs(m.odom_stamp_ms-m.pose_stamp_ms) <= 50;
    // A change in stopped status, distance classification or odometry resets
    // the evidence window, but never the overall deadline.
    if (!stopped || arrival.inside !== inside || distance(odom,arrival.odom) > .005 ||
        Math.abs(angleDiff(odom[2],arrival.odom[2])) > .01) {
      arrival.inside = stopped ? inside : null;
      arrival.odom = stopped ? odom.slice() : null;
      arrival.odomStamp = m.odom_stamp_ms;
      arrival.pose = m.pose_stamp_ms;
      arrival.scan = lidar.id;
      arrival.stamp = lidar.stamp;
      arrival.wheel = drive.rpm_stamp_ms;
      arrival.at = tick;
    }
    // The sensor timestamp denotes the middle of a revolution. A newer
    // packet may have been acquired entirely before the first stopped RPM.
    const period = lidar.period ?? .14; // conservative bound for older traces
    const firstRay = lidar.stamp*1000 - period*500;
    if (tick-arrival.at >= 200 && stopped && m.pose_stamp_ms > arrival.pose &&
        m.odom_stamp_ms > arrival.odomStamp && m.pose_stamp_ms > arrival.wheel &&
        period >= .06 && period <= .14 && lidar.timed !== false && firstRay > arrival.wheel &&
        lidar.id > arrival.scan && lidar.stamp > arrival.stamp && drive.rpm_stamp_ms > arrival.wheel) {
      arrival = null;
      return true;
    }
    lastProgress = null;
    guardMessage = batteryHome ? 'Confirming Home' : inside ? 'Settling at start' : 'Confirming distance to start';
    return false;
  }

  // One brief look toward an active waypoint can expose a return at a wheel
  // mask. This state has no linear command and cannot erase obstacle memory.
  function observeView() {
    const {drive:d,mapping:m,lidar:s}=sensorData, tick=now(), stamp=wallClock();
    const idle=d.rpm?.length===2 && d.rpm.every(r=>r===0);
    const fresh=freshCorrectionData() && scanOdom(sensorData) && !sensorData.ultrasonic_stop &&
      !m.reset?.pending && !awaitingReplan && grid?.free?.length===grid?.width*grid?.height &&
      m.odom_stamp_ms===m.pose_stamp_ms && [s.stamp*1000,d.rpm_stamp_ms,m.odom_stamp_ms,m.wheel_stamp_ms]
        .every(t=>Number.isFinite(t) && stamp>=t && stamp-t<220);
    function brake() {
      if (view?.active) view={brake:tick};
      else if (!view?.brake) view=null;
      guardMessage='Holding · rechecking turning space';
      lastProgress=null;
      return [0,0];
    }
    if (view?.brake) {
      // Obstacle memory may already be empty; its scan history then stops
      // accumulating. Prove settlement independently of remembered hits.
      if (!fresh || !idle) view.still=null;
      else view.still ??= {at:tick,scan:s.id,rpm:d.rpm_stamp_ms};
      if (view.still && tick-view.still.at>=350 && s.id>view.still.scan &&
          d.rpm_stamp_ms>view.still.rpm && s.stamp*1000>d.rpm_stamp_ms-220) {
        view=null; invalidateRoute(); planRoute();
      }
      return brake();
    }
    if (!fresh || !viewRequested || directOnly || voiceMove || routeLevel!==0 ||
        nextGoal>=goals.length || drivenGoal!==nextGoal || exitRequired || crossing ||
        passage || transit || legs.length || tick-plannedAt>350 || tick-updatedAt>100 ||
        (view && (view.grid!==mapId || tick-view.last>150 || view.observation===observation)))
      return brake();
    const body=layout.footprint, radius=Math.max(...body.map(p=>Math.hypot(...p)))+.055;
    const laser=layout.lidar, pad=memoryCell/Math.SQRT2+.025, degree=Math.PI/180;
    const q={pose,footprint:body,radius,goals:[pose],obstacles,remembered:[]};
    verifier.prepare(grid,true);
    if (!verifier.checkPivot(q) || bodyHits.some(p=>Math.hypot(...p)<=radius+.03)) return brake();
    const goal=goals[nextGoal], bearing=angleDiff(Math.atan2(goal[1]-pose[1],goal[0]-pose[0]),pose[2]);
    const dir=view?.dir ?? Math.sign(bearing);
    let blocked=0;
    for (const {point,stamp:seen} of detourHits.values()) {
      const [x,y,r=0]=point;
      q.remembered.push([x,y,r+pad]);
      if (distance(pose,point)>radius+.03+r) continue;
      if (r || point[3]!=='LiDAR' || !(s.stamp-seen>2)) return brake();
      blocked++;
      if (view?.active) continue;
      // Only if the target side of the bounded turn unmasks the whole fan.
      function masked(h) {
        const [a,b]=robotPoint(laser.x,laser.y,[pose[0],pose[1],h]);
        const span=Math.asin(pad/Math.hypot(x-a,y-b))/degree;
        const theta=(laser.yaw_deg+(h-Math.atan2(y-b,x-a))/degree+720)%360;
        return !Number.isFinite(span) || laser.wheel_masks_deg.some(([lo,hi])=>theta+span>=lo && theta-span<=hi);
      }
      if (!masked(pose[2]) || masked(pose[2]+dir*9*degree)) return brake();
    }
    if (!blocked || bearing*dir<2*degree) return brake();
    if (!view?.active) {
      if (!idle || !lastMemoryScan?.stationaryRun || bearing*dir<12*degree ||
          viewedGoal===nextGoal) return brake();
      view ??= {since:tick,scan:s.id,grid:mapId,dir,pose:pose.slice(),odom:m.odom_pose.slice()};
    }
    view.last=tick; view.observation=observation;
    const yaw=dir*angleDiff(m.odom_pose[2],view.odom[2]);
    const mapped=dir*angleDiff(pose[2],view.pose[2]);
    if (yaw<-.005 || Math.max(yaw,mapped)>=10*degree || Math.abs(yaw-mapped)>.025 ||
        distance(view.pose,pose)>.015 || distance(view.odom,m.odom_pose)>.01 ||
        (view.active && (tick-view.at>2800 || dir*(d.rpm[1]-d.rpm[0])<0))) return brake();
    if (!view.active && (tick-view.since<400 || s.id<=view.scan)) return [0,0];
    if (!verifier.checkViewSweep(q,dir*(11*degree-Math.min(yaw,mapped)))) return brake();
    if (!view.active) {view.active=true; view.at=tick; viewedGoal=nextGoal;}
    guardMessage='Checking side clearance';
    check='verified observation sweep';
    return checkedMotion(0,-dir*.19);
  }

  function decide(intent) {
    check = '';
    correctionAngle = null;
    if (!running) return null;
    const drive = sensorData?.drive;
    if (drive && (!drive.armed || drive.estop || drive.fault || drive.level !== routeLevel)) {
      const reason = drive.estop ? 'E-stop active' : drive.fault ? 'motor fault' : !drive.armed ? 'drive disarmed' : 'drive speed changed';
      stopRoute('Route stopped · ' + reason);
      return null;
    }
    const issue = sensingIssue();
    if (view && (issue || frameHold || holdReason)) {
      view=view.active ? {brake:now()} : view.brake ? view : null;
    }
    // Latch a supervisor brake even when telemetry cannot yet prove a stop.
    watchWaypointFrame(issue);
    if (!running) return null;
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
      if (frameHold) {
        frameHold.ref=null;
        frameHold.ready=false;
        invalidateRoute();
      }
      if (arrival) arrival.inside = null;
      centerWait = null;
      if (!holdReason) {
        pausedProgress = !directOnly && issue === 'localization delayed' && lastProgress?.mode === 'driving' ?
          lastProgress : null;
      } else if (issue !== 'localization delayed') pausedProgress = null;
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
    if (frameHold) {
      const hold=recoverWaypointFrame();
      if (hold!==false) return hold;
    }
    if (directOnly) {
      // Refresh the short local sweep immediately on a corrected pose.
      // Asynchronous planners still hold zero until their reply arrives.
      if (!pending && mapId===sensorData.mapping.id &&
          ((followStep?.detour && (!intent?.pursuit || now()-plannedAt>110 ||
              distance(intent.pursuit.target,followStep.detour.target)>.18)) ||
          (followStep?.kind==='forward' && plannedBlocker && approvedObservation!==observation) ||
          (followStep?.shortCurve && !intent?.continueCurve) ||
          (followStep?.limited && (approvedObservation!==observation || now()-plannedAt>110)) ||
          (followStep?.kind==='track' && (distance(pose,followStep.origin)>.045 || now()-plannedAt>220)))) {
        invalidateRoute();
        planRoute();
      }
      return followCommand(intent);
    }
    if (side) return sideCommand();
    if (passageAhead) {
      const {ahead,...lane}=passageAhead;
      passageAhead=null;
      if (pending && lane.generation===generation && lane.mapId===mapId) {
        const join=canJoinBend(ahead);
        acceptPlan(join ? {...ahead,generation,mapId} : lane);
      }
    }
    if (transit && !voiceMove && !batteryHome) {
      const hold=checkTransit();
      if (hold!==false) return hold;
    }
    if (yielding) {
      guardMessage='Yielding to moving obstacle';
      guardBlocker=describeBlocker(pose,[yielding.x,yielding.y],'moving');
      check='motion track '+yielding.id;
      return pauseForExitCheck();
    }
    if (view || (viewRequested && viewedGoal!==nextGoal && drivenGoal===nextGoal &&
        routeLevel===0 && !voiceMove && nextGoal<goals.length && !crossing)) return observeView();
    if (batteryHome) {
      if (sensorData.mapping.id !== mapId || awaitingReplan || !legs.length || now()-plannedAt > 1200) {
        if (arrival) arrival.inside = null;
        guardMessage = 'Low battery · checking route home';
        return pauseForExitCheck();
      }
      // Dashboard Home has a position but no heading. Use the same arrival
      // radius as Come Home, plus stopped odometry and a post-stop scan.
      const inside = distance(pose, batteryHome) < .15;
      if (arrival && (!inside || now()-arrival.since >= 1200)) {
        stopRoute('Low battery · could not confirm Home');
        return null;
      }
      if (inside) {
        if (!settleReturn(true)) return [0,0];
        nextGoal++;
        stopRoute('Arrived home');
        return null;
      }
    }
    if (crossing) {
      guardMessage='Holding · checking for a crossing';
      return pauseForExitCheck();
    }
    const returning = loopToStart && nextGoal === goals.length;
    if (partial) {
      // Face the approach point, never the blocked target's final heading.
      aligningStart = recapturingStart = false;
      centerWait = null;
      arrival = null;
      const stop = legs[0]?.at(-1);
      if (!stop || now()-plannedAt > 1200) {
        guardMessage = 'Holding · rechecking closest clear stop';
        return pauseForExitCheck();
      }
      if (distance(pose,stop) <= .065) {
        lastProgress = pausedProgress = null;
        const gap = Math.round(distance(pose,routeTargets()[nextGoal])*100);
        const reason = partial.label + ' blocked · stopped ' + gap + ' cm short';
        guardMessage = reason + ' · rechecking';
        // Allow a transient obstacle to clear. Finish explicitly short after
        // fresh, stationary replans instead of waiting for idle disarm.
        const wheels=sensorData.drive;
        if (wheels?.rpm?.length===2 && wheels.rpm.every(r=>r===0) &&
            Math.abs(wallClock()-wheels.rpm_stamp_ms)<220 && sensorData.mapping.id===mapId) {
          partialStop ??= {at:now(), scan:sensorData.lidar.id};
          if (now()-partialStop.at>=3000 && plannedAt>partialStop.at+2500 &&
              sensorData.lidar.id!==partialStop.scan) {
            stopRoute(reason);
            return null;
          }
        } else partialStop = null;
        return [0,0];
      }
      partialStop = null;
    }
    const homeDistance = returning ? distance(pose, startPose) : Infinity;
    const atStart = homeDistance <= returnGoal.radius;
    const headingError = returning ? angleDiff(startPose[2], pose[2]) : 0;
    const headingReady = Math.abs(headingError) <= returnGoal.heading;
    const approachZone = !partial && !headingReady && !aligningStart && !recapturingStart &&
      homeDistance > returnGoal.pivot && homeDistance <= returnGoal.capture;
    // Check the remaining crawl before crossing the arrival boundary. A
    // previously verified crawl can bridge only the short, bounded handoff
    // checked in continueToCenter. Otherwise wait for a current plan.
    const closing = approachZone && continueToCenter();
    if (approachZone && atStart && !closing &&
        (sensorData.mapping.id !== mapId || awaitingReplan || !legs.length)) {
      centerWait ??= {since:now(),prior:lastProgress};
      lastProgress = null;
      guardMessage = 'Holding · rechecking final approach';
      if (now()-centerWait.since >= 1200) {
        stopRoute('Route stopped · final approach unavailable');
        return null;
      }
      return [0,0];
    }
    centerWait = null;
    if (!partial && !closing && homeDistance <= (recapturingStart ? .035 : returnGoal.radius)) {
      aligningStart = true;
      recapturingStart = false;
    }
    const destination = exitOnly ? null : legs[0]?.at(-1);
    const nearMiss = aligningStart && !atStart && homeDistance <= returnGoal.recheck;
    const finalZone = !partial && returning && (atStart || nearMiss);
    if (finalZone && arrival && now()-arrival.since >= 1200) {
      stopRoute('Route stopped · could not confirm return position');
      return null;
    }
    if (finalZone && arrival && !headingReady) {
      // Don't kick the wheels on a single heading fluctuation. A persistent
      // miss must still be corrected before we can report success.
      arrival.inside = null;
      arrival.outsideAt ??= now();
      if (now()-arrival.outsideAt < 200) {
        guardMessage = 'Settling at start';
        lastProgress = null;
        return [0,0];
      }
    }
    if (finalZone && headingReady) {
      if (!settleReturn(atStart)) return running ? [0,0] : null;
      if (nearMiss) {
        // Confirmed outside. Drop the old pivot grant before approaching again.
        aligningStart = false;
        recapturingStart = true;
        invalidateRoute();
        planRoute();
        return [0,0];
      }
    } else if (!finalZone) {
      arrival = null;
    }
    if (aligningStart && homeDistance > returnGoal.recheck) {
      aligningStart = false;
      recapturingStart = true;
    }
    if (!partial && (returning ? atStart && headingReady : destination && distance(pose, destination) < (voiceMove ? .045 : .15))) {
      nextGoal++;
      rejoin=passageWatch=passageLog=null;
      transit=null;
      lastProgress = pausedProgress = null;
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
      return pauseForExitCheck();
    }
    if (axial) return axialCommand();
    // Only the first straight section of an exit is authorized.
    // Replan before the bend. Never jump to the next segment on a stale plan.
    const exit = straightLeg && !pivotOrigin && (exitOnly || legs[0]?.length === 2);
    if (exit) {
      check = distance(pose, legs[0][0]) <= .065 ? 'approaching bend' :
        now()-plannedAt > 450 ? 'exit plan expired' :
        sensorData.mapping.id !== mapId ? 'waiting for grid' :
        !recheckExit(legs[0][0]) ? 'exit geometry' : '';
      if (check) {
        guardMessage = 'Holding · checking turn ahead';
        return pauseForExitCheck();
      }
    }
    const cornerIndex=passage ? 0 :
      legs[0].findIndex((point, i, leg) => distance(pose, point) > 0.065 || i === leg.length - 1);
    // A preview beyond the entrance never grants steering into the gap.
    // Require a new plan from the actual approach pose before entering it.
    if (passageEntry>0 && cornerIndex>=passageEntry) {
      guardMessage='Holding · verifying passage entrance';
      if (!pending) { invalidateRoute(); planRoute(); }
      return pauseForExitCheck();
    }
    const corner=legs[0][cornerIndex];
    if (!corner) { guardMessage = 'Holding · route has no next point'; return [0, 0]; }
    const angle = closing ? 0 : aligningStart ? headingError : angleDiff(Math.atan2(corner[1] - pose[1], corner[0] - pose[0]), pose[2]);
    // A temporary straight prefix may sustain existing forward motion only.
    // Re-test the actual swept corridor on every command, including a scan
    // arriving after acceptance. A brake revokes this prefix immediately.
    if (partial?.provisional) {
      const d=sensorData.drive, age=wallClock()-d.rpm_stamp_ms;
      const rolling=lastProgress?.mode==='driving' && lastProgress.goal===nextGoal &&
        now()-lastProgress.at<100 && d.rpm?.length===2 && d.rpm.every(v=>v>0);
      const fresh=rolling && !lastProgress.arc && !awaitingReplan && !pivotWait && !bendWait &&
        !sensorData.ultrasonic_stop && now()-plannedAt<=350 && age>=0 && age<220 &&
        freshCorrectionData() && scanOdom(sensorData) && Math.abs(angle)<=.025 &&
        straightLeg && legs[0].length===1 && distance(pose,corner)>.35;
      const radius=Math.max(...layout.footprint.map(p=>Math.hypot(...p)))+.055;
      const memory=Array.from(detourHits.values(),h=>h.point);
      if (fresh) verifier.prepare(grid,true);
      if (!fresh || !verifier.arcClear(pose,corner,radius+.03,obstacles,memory) ||
          !verifier.checkStraight({pose,goals:[corner],radius,footprint:layout.footprint,obstacles,remembered:memory})) {
        guardMessage='Holding · checking for a crossing';
        return pauseForExitCheck();
      }
    }
    let turn = aligningStart || Math.abs(angle) > (straightLeg ? .05 : .30);
    if (bendWait && !bendClear(corner,turn)) {
      guardMessage='Holding · waiting for a fresh route';
      return pauseForExitCheck();
    }
    let transfer=null;
    if (passage) {
      const matched=sensorData.mapping.id===mapId;
      if (!matched && !aligningStart) transfer=passageTransfer(corner);
      const ready=grid?.free && (matched || transfer) && now()-plannedAt<=450;
      const footprint=layout.footprint, radius=Math.max(...footprint.map(p=>Math.hypot(...p)))+.055;
      const q={pose,goals:[corner],footprint,radius,obstacles,
        remembered:Array.from(detourHits.values(),hit=>hit.point)};
      if (ready) verifier.prepare(grid,true);
      const laneClear=ready && constrained && verifier.checkPassage(q);
      if (constrained && !aligningStart)
        turn=!transit && !laneClear && Math.abs(angle)>Math.min(.045,.02/distance(pose,corner));
      if (!ready || distance(pose,corner)<=.065 ||
          (turn && (!matched || !pivotOrigin || !verifier.checkPivot(q))) ||
          (!turn && constrained && !laneClear)) {
        check=!ready ? (matched?'passage plan expired':'passage grid changed') :
          forwardDelta(pose,corner)<=.065?'passage end':turn?'pivot blocked':'straight sweep blocked';
        passageLog={...passageLog,target:corner,reason:check,ageMs:now()-plannedAt,revision:mapId,
          pivot:!!pivotOrigin,scan:sensorData.lidar.id};
        guardMessage='Holding · checking passage clearance';
        return pauseForExitCheck();
      }
    }
    // A transition to ordinary waypoint steering must not drop a live
    // stop just because the passage latch was released.
    if ((exit || passage || (!directOnly && !voiceMove)) && sensorData.ultrasonic_stop) {
      guardMessage='Holding · ultrasonic stop';
      return pauseForExitCheck();
    }
    if (pivotWait && (!turn || !freshPivot(angle))) {
      guardMessage='Holding · waiting for verified turning space';
      lastProgress=null;
      return [0,0];
    }
    if (correction) {
      // This is never an unrestricted pivot grant. Freshly validate the
      // sweep, live returns, obstacle memory and full lane on every tick.
      correctionAngle = angle*180/Math.PI;
      if (!recheckCorrection(corner) || bodyHits.some(([x,y]) => x>0 && x<.42 && Math.abs(y)<.28)) {
        check = sensorData.mapping.id !== mapId ? 'waiting for grid' : 'correction recheck';
        guardMessage = 'Holding · checking small turn';
        lastProgress = null;
        return [0,0];
      }
      check = turn ? 'verified small turn' : 'aligned after correction';
      guardMessage = '';
      return turn ? checkedMotion(0,-Math.sign(angle)*.19) : checkedMotion(.30,0);
    }
    const homeApproach=returning && !partial && !aligningStart && !recapturingStart && !atStart &&
      homeDistance<=.42 && headingReady;
    // The final parking direction can be nearly opposite the approach.
    // Steer toward the line of travel while still outside the parking zone.
    // Only a small projected miss on a direct leg qualifies. A return arc
    // uses the same swept clearance and wheel constraints as a waypoint.
    const returnLine=returning && !partial && !aligningStart && !recapturingStart && !closing && !homeApproach &&
      (homeDistance > .42 || (lastProgress?.arc?.returnLine && homeDistance>=.30)) &&
      straightLeg && Math.abs(angle)<=.16 &&
      Math.abs(Math.sin(angle)*homeDistance)<=returnGoal.radius;
    const continueArc=lastProgress?.arc && ((returning && !lastProgress.arc.returnLine) ||
      (Math.abs(angle)>=.025 && distance(pose,corner)>=.30));
    if (!voiceMove && !exit && !passage && (turn || continueArc) && lastProgress?.waypoint===nextGoal &&
        (!returning || homeApproach || returnLine || (continueArc && !atStart))) {
      // Never initiate a curve on an outstanding grid revision. Brake for
      // the handoff without committing to a pivot. Only the next fresh
      // plan can authorize motion while both wheels still roll forward.
      if (returnLine && !lastProgress.arc && (sensorData.mapping.id!==mapId || awaitingReplan)) {
        guardMessage='Holding · checking return path';
        return [0,0];
      }
      const arc=returning && !homeApproach && !returnLine ? null :
        rollingCorrection(corner,angle,homeApproach ? headingError : null,returnLine);
      if (arc) {
        check=homeApproach ? 'verified home approach' : returnLine ? 'verified return arc' : 'verified waypoint arc';
        correctionAngle=angle*180/Math.PI;
        guardMessage='';
        return checkedMotion(arc.v,arc.w,arc);
      }
      if (lastProgress.arc) {
        // Do not swap a revoked curve for an immediate pivot or a previously
        // authorized straight command. Brake and obtain a new route first.
        guardMessage='Holding · checking corrected waypoint path';
        lastProgress=null;
        invalidateRoute();
        planRoute();
        return [0,0];
      }
    }
    if (turn && [...detourHits.values()].some(hit => hit.expires > now() &&
        distance(pose,hit.point) <= Math.max(...layout.footprint.map(p=>Math.hypot(...p)))+.055)) {
      guardMessage = 'Holding · obstacle in turning space';
      lastProgress = null;
      return [0,0];
    }
    if (turn && !pivotWait && (aligningStart || straightLeg || awaitingReplan) && (!pivotOrigin || distance(pose, pivotOrigin) > 0.03)) {
      // A small SLAM correction during an active pivot can move the reported
      // center beyond the old disk. Verify a new full disk and straight leg
      // at the corrected pose. Never extend the old grant or chain corrections.
      const verified = pivotOrigin && !awaitingReplan && lastProgress?.mode === 'turning' &&
        sensorData.mapping.id === mapId && now() - plannedAt <= 350 &&
        distance(pose, pivotOrigin) <= .06 && recheckStraight(grid);
      if (!verified && freshPivot(angle)) {
        pivotWait={id:sensorData.mapping.id,at:now(),origin:pivotOrigin.slice()};
      } else if (!verified) {
        guardMessage = 'Holding · waiting for verified turning space';
        lastProgress = null;
        return [0, 0];
      }
    }
    // Reserve more forward clearance at higher drive speeds.
    const forwardLimit = [0.42, 0.55, 0.70][routeLevel] ?? 0.42;
    const turnClearance = aligningStart ? Math.max(...layout.footprint.map(p => Math.hypot(...p))) + 0.055 : 0.45;
    const inLane = (x,y) => x > (exit ? 0 : .1) && x < forwardLimit &&
      Math.abs(y) < (!exit && straightLeg ? .25 : .28);
    const near = bodyHits.filter(([x,y]) => turn ? Math.hypot(x,y)<turnClearance : inLane(x,y));
    // A clear-looking frame can arrive before a planner reply that predates
    // the hazard. Recheck earlier local hits without refreshing them.
    if (!voiceMove && !turn && !near.length) {
      const c = Math.cos(pose[2]), s = Math.sin(pose[2]);
      for (const {point,stamp} of detourHits.values()) {
        if (stamp === undefined || stamp === sensorData.lidar.stamp) continue;
        const dx = point[0]-pose[0], dy = point[1]-pose[1];
        if (inLane(dx*c+dy*s,dy*c-dx*s)) {
          guardMessage = 'Holding · checking obstacle ahead';
          lastProgress = null;
          return [0,0];
        }
      }
    }
    if (near.length) {
      // Give the planner the same extra forward clearance as the motion guard.
      // Retain close returns briefly as the robot turns through the LiDAR's blind sectors.
      if (!turn) {
        for (const hit of near) {
          const point = robotPoint(...hit, scanMapPose(sensorData,pose));
          const key = point.map(value => Math.round(value / 0.08)).join(',');
          const inflated = [...point, Math.max(forwardLimit, Math.hypot(...hit) + 0.03)];
          if (!voiceMove) inflated.push('LiDAR');
          detourHits.set(key, transientHit(inflated,now()));
        }
        planRoute();
      }
      guardMessage = turn ? 'Holding · obstacle in turning space' : 'Obstacle ahead · finding a detour';
      lastProgress = null;
      return [0, 0];
    }
    guardMessage = '';
    let effort=Math.abs(angle);
    if (turn && !voiceMove && !directOnly && steeringEstimate && lastProgress?.mode==='turning' &&
        lastProgress.goal===nextGoal && lastProgress.direction===Math.sign(angle)) {
      const p=steeringEstimate.pose;
      const filtered=aligningStart ? angleDiff(startPose[2],p[2]) :
        angleDiff(Math.atan2(corner[1]-p[1],corner[0]-p[0]),p[2]);
      // The measured bearing always decides stop, sign and the turn band.
      if (filtered*angle>0) effort+=Math.max(-.025,Math.min(.025,Math.abs(filtered)-effort));
    }
    if (pivotWait) check='verified current pivot disk';
    const steering = -Math.sign(angle) * Math.min(0.64, Math.max(0.19, effort * 1.25));
    const speedRatio = [1, 2, 5][routeLevel] ?? 1;
    if (closing) {
      check = 'verified approach to start';
      const m = sensorData.mapping;
      const verified = m.id === mapId && !awaitingReplan ?
        {at:now(),pose:pose.slice(),odom:m.odom_pose.slice(),grid:mapId} : lastProgress.center;
      const command = checkedMotion(.22 / speedRatio, 0);
      if (command) lastProgress.center = {...verified,latest:m.id};
      return command;
    }
    if (turn) return checkedMotion(0, steering / speedRatio);
    if (constrained) {
      if (!transit) bendRequested=false;
      transit=legs[0];
      const prior=lastProgress?.passage;
      const realigned=!!prior?.realigned && distance(prior.target,corner)<1e-6;
      const v=Math.min(.40,distance(pose,corner)*1.75,transfer?.speed ?? Infinity,
        realigned ? prior.speed : Infinity)/speedRatio;
      const cmd=checkedMotion(v,0), m=sensorData.mapping;
      if (cmd && lastProgress && scanOdom(sensorData) && freshCorrectionData(false)) {
        lastProgress.passage=transfer ? {...transfer,speed:v} : {
          at:now(),speed:v,target:corner.slice(),pose:pose.slice(),odom:m.odom_pose.slice(),
          stamp:m.odom_stamp_ms,grid:mapId,ticket:m.reset.ticket,pending:null,realigned
        };
      }
      return cmd;
    }
    if (exit) {
      exitWaitSince = null;
      return checkedMotion(Math.min(.40, distance(pose, corner)*1.75) / speedRatio, 0);
    }
    const approach = Math.max(0.22, distance(pose, corner) * approachGain) / speedRatio;
    const forward = Math.abs(angle) > shallowAngle ? Math.min(approach, 0.22 / speedRatio) : approach;
    // Ease into a narrow passage if live returns flank the next stretch.
    // Scale both wheels together to preserve the approved curvature. The
    // obstacle stop above always wins, including on a newly arrived scan.
    let speed = Math.min(cruiseLimit, forward);
    let yaw = partial?.provisional ? 0 : -angle * steeringGain / speedRatio;
    if (!voiceMove && !directOnly && steeringEstimate && lastProgress?.mode==='driving' &&
        !straightLeg && !exitRequired && distance(pose,corner)>.30) {
      const p=steeringEstimate.pose;
      const filtered=angleDiff(Math.atan2(corner[1]-p[1],corner[0]-p[0]),p[2]);
      // Only soften an existing steering request. Never change its direction,
      // increase speed, or initiate a turn from a filtered map position.
      if (filtered*angle>0 && Math.abs(filtered)<Math.abs(angle))
        yaw*=Math.max(.85,Math.abs(filtered/angle));
    }
    if (straightLeg && !voiceMove && !directOnly && speed > .22 / speedRatio) {
      const side = Math.max(...layout.footprint.map(p => Math.abs(p[1])));
      let scale = 1;
      for (const [x,y] of bodyHits) {
        const gap = Math.abs(y) - side;
        if (x < 0 || x >= 2*forwardLimit || gap >= preferredSideGap) continue;
        const ahead = Math.max(0,(x-forwardLimit)/forwardLimit);
        const space = Math.max(0,(gap-.031)/(preferredSideGap-.031));
        scale = Math.min(scale,Math.max(ahead,space));
      }
      const cap = .22 / speedRatio + (cruiseLimit - .22 / speedRatio)*scale;
      if (speed > cap) {
        yaw *= cap / speed;
        speed = cap;
      }
    }
    if (bendWait) {
      const cap=lastProgress.bend;
      speed=Math.min(speed,cap.speed);
      yaw=yaw*cap.yaw>0 ? Math.sign(yaw)*Math.min(Math.abs(yaw),Math.abs(cap.yaw)) : 0;
      check='verified local approach';
    }
    // Limit only the increase on the way out of a straight crossing.
    // Preserve the requested curvature. Reductions and stops are immediate.
    const previous=lastProgress?.passage?.speed ?? lastProgress?.passageRamp;
    const ramp=previous!==undefined && routeLevel===0 && !voiceMove && !directOnly &&
      lastProgress.goal===nextGoal && lastProgress.mode==='driving' && !partial && !transit;
    const cap=ramp ? previous+Math.min(.05,Math.max(0,now()-lastProgress.at)/1000) : Infinity;
    const limited=speed>cap;
    if (limited) { yaw*=cap/speed; speed=cap; }
    const cmd=checkedMotion(speed, yaw);
    if (cmd && lastProgress && limited) lastProgress.passageRamp=speed;
    if (cmd && lastProgress && !voiceMove && !directOnly && !straightLeg && !partial &&
        !passage && !transit && cornerIndex===0 && legs[0].length>1 &&
        !aligningStart && !recapturingStart && freshCorrectionData(false) && scanOdom(sensorData))
      lastProgress.bend={target:corner,speed,yaw};
    return cmd;
  }
  function nearbyReturns() {
    const hits = [];
    for (const {point,expires} of detourHits.values()) {
      if (pose && (exitRequired || expires > now()) && distance(pose, point) <= .85) hits.push(point.slice(0,2));
    }
    return hits.slice(-256);
  }
  function occupancy() {
    if (!pose || !mapId || !sensorData?.lidar?.stamp || sensorData.mapping?.reset?.pending) return null;
    const mm = x => Math.round(x*1000)/1000;
    const pack = ([x,y,r]) => [mm(x),mm(y),mm(r||0)];
    return {ticket:resetTicket, scanId:sensorData.lidar.id, mapId,
      stampMs:Math.round(sensorData.lidar.stamp*1000), obstacles:obstacles.map(pack),
      remembered:Array.from(detourHits.values(),hit=>pack(hit.point))};
  }
  return {occupancy, start, beginFollowSession, retarget, returnHome, update, followOutput, confirmFollowOutput, pauseFollowMotion, stoppedAfterMotion, setGridId, acceptPlan, command, stop: stopRoute, nearbyReturns, sensingIssue, status: () => ({
    ...(wallEpoch ? {wallEpoch} : {}),
    ...(batteryHome ? {batteryHome:true} : {}),
    ...(passageLog && (passage || transit || exitRequired || rejoin || passageLog.scan===sensorData?.lidar?.id) ?
      {passageCheck:{...passageLog, generation, resetTicket,
      waiting:!!rejoin,attempts:passageWatch?.attempts??passageLog.attempts??0}} : {}),
    running, yielding:!!yielding, check, correctionAngle, maneuver:followStep?.kind, reason: guardMessage || planMessage, nextGoal, legs, goals, loopToStart, startPose,
    detour:followStep?.detour, blocker:guardBlocker??plannedBlocker, stepMeters:followStep?.d, shortCurve:!!followStep?.shortCurve,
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

// Presentation only. The persistent grid and its highlights come from SLAM.
// Compare successive full-resolution SLAM grids in the same world frame.
// The image starts at the top left, while its origin is at the bottom left.
// Keep the native cells separate from the planner's conservative reduction.
function createFloorHistory() {
  let prev;
  return (pixels, g, epoch) => {
    const {width, height, resolution, origin} = g;
    if (pixels.length !== width*height*4 || !origin || !(resolution > 0)) return null;
    const old = prev && epoch === prev.epoch && g.id > prev.id &&
      resolution === prev.resolution && Math.abs(origin[2] - prev.origin[2]) < 1e-6 ? prev : null;
    let dx = 0, dy = 0;
    if (old) {
      const x = (origin[0]-old.origin[0])/resolution, y = (origin[1]-old.origin[1])/resolution;
      const c = Math.cos(origin[2]), s = Math.sin(origin[2]);
      dx = Math.round(x*c+y*s);
      dy = old.height-height-Math.round(y*c-x*s);
    }
    const grid = new Uint8Array(width * height);
    let known = 0, changed = 0;
    // Bound the cost of painting highlights during large graph optimizations.
    const marks = [];
    let stride = 1;
    for (let y=0; y<height; y++) {
      const row = y * width, py = y+dy;
      const compare = old && py>=0 && py<old.height;
      for (let x=0; x<width; x++) {
        const i = row+x, red = pixels[i*4];
        if (red === 18) continue;
        known++;
        const state = grid[i] = red>=155 ? 1 : 2;
        if (!old) continue;
        const px = x+dx;
        const before = compare && px>=0 && px<old.width ? old.grid[py*old.width+px] : 0;
        if (before === state) continue;
        changed++;
        // Positive for explored floor, negative for a wall. Unknown cells
        // simply return to their original dark background in the new image.
        if ((changed-1)%stride === 0) {
          if (marks.length === 4096) {
            // Thin the full extent evenly rather than cutting off the bottom.
            for (let n=0; n<2048; n++) marks[n] = marks[2*n];
            marks.length = 2048;
            stride *= 2;
          }
          marks.push(state===1 ? i+1 : -i-1);
        }
      }
    }
    prev = {grid, epoch, id:g.id, width, height, resolution, origin};
    return {area:known*resolution*resolution, changed, marks:Int32Array.from(marks)};
  };
}

// For the live floor tint, combine neighboring valid returns from two
// distinct sweeps in odometry space. Do not fill across a masked sector,
// past a foreground return or through a missing sweep.
function observedFloor(previous, rays, x, y, stamp) {
  if (!previous || stamp-previous.stamp>250) return [];
  const shift = Math.hypot(x-previous.x, y-previous.y);
  if (shift>.12) return [];
  const sectors = [];
  let start = -1;
  for (let i=0; i<720; i++) if (Number.isFinite(rays[i])) { start=i; break; }
  if (start<0) return sectors;
  let a = start;
  for (let b=a+1; b<=start+720; b++) {
    if (!Number.isFinite(rays[b%720])) continue;
    if (b-a<=3) {
      let prior = Infinity;
      for (let n=a; n<=b; n++) prior=Math.min(prior,previous.rays[n%720]);
      const range = Math.min(rays[a%720], rays[b%720], prior-shift, 6)-.1;
      if (Number.isFinite(prior) && range>.12) {
        const left=a*Math.PI/360, right=b*Math.PI/360;
        sectors.push([x+range*Math.cos(left),y+range*Math.sin(left),
                      x+range*Math.cos(right),y+range*Math.sin(right)]);
      }
    }
    a=b;
  }
  return sectors;
}

// Consecutive SLAM vertex IDs can span separate trips or a relocalization.
// The graph supplies no traversed edge across such a gap. Keep both points
// but start a new stroke for spans over two metres in the sampled history.
function drawTrailHistory(points, point) {
  const maxSpan = 2;
  for (let i=0; i<points.length; i++) {
    const [x,y] = points[i];
    point(x,y,i>0 && (x-points[i-1][0])**2 + (y-points[i-1][1])**2 <= maxSpan**2);
  }
}

// The Pi is the only producer of confirmed cells. A browser retains just the
// short scan trail and coverage tint, never a private set of black marks.
function createMapDisplay({trackCells = true, scanWorker = false} = {}) {
  const history = [], rays = new Float32Array(720);
  // Bridge the slower optimized graph with actual intervening axle positions.
  // Keep the head in odometry so a map correction moves it with the robot.
  const recent = [];
  let joinedEnd;
  const keepMs = 450;
  // Temporary obstacles live in odometry coordinates, never in a SLAM tile.
  // Each cell gets at most one vote per sweep, even for dense near surfaces.
  const cells = new Map(), cellSize = .04, confirmMs = 1000, maxGapMs = 350, unseenMs = 1500;
  let last, scans = [], lastScan = -Infinity, lastId;
  function reset() {
    last = null;
    history.length = 0;
    recent.length = 0;
    joinedEnd = undefined;
    cells.clear();
    scans = [];
    lastScan = -Infinity;
    lastId = undefined;
  }
  function scanPose(stamp) {
    const i = history.findIndex(r => r.t >= stamp);
    if (i < 0) return null;
    const b = history[i];
    if (b.t === stamp) return b.odom;
    if (!i) return null;
    const a = history[i - 1], f = (stamp - a.t) / (b.t - a.t);
    return [a.odom[0] + f * (b.odom[0] - a.odom[0]),
            a.odom[1] + f * (b.odom[1] - a.odom[1]),
            a.odom[2] + f * angleDiff(b.odom[2], a.odom[2])];
  }
  const bin = (x, y) => (Math.round(Math.atan2(y, x) * 360 / Math.PI) + 720) % 720;
  function updateCells(hits, x, y, stamp, moving) {
    for (const [key, cell] of cells) {
      if (stamp - cell.seen > (cell.confirmed ? unseenMs : maxGapMs)) cells.delete(key);
    }
    for (const [px, py] of hits) {
      const key = Math.round(px / cellSize) + ',' + Math.round(py / cellSize);
      let cell = cells.get(key);
      // Suppress only new background votes under a measured moving cluster.
      // Never clear a confirmed object, a ray or a remembered guard this way.
      if (moving?.some(t=>!t.predicted && (px-t.x)**2+(py-t.y)**2<=(t.radius+.02)**2)) {
        if (cell?.confirmed) { cell.seen=stamp; cell.clear=0; }
        else if (cell) cells.delete(key);
        continue;
      }
      if (!cell) {
        cell = {first:stamp, seen:-Infinity, votes:0, x:px, y:py, clear:0, confirmed:false};
        cells.set(key, cell);
      }
      if (cell.seen === stamp) continue;
      cell.seen = stamp;
      cell.clear = 0;
      cell.votes++;
      cell.x += (px - cell.x) / Math.min(cell.votes, 4);
      cell.y += (py - cell.y) / Math.min(cell.votes, 4);
      if (cell.votes >= 5 && stamp - cell.first >= confirmMs) cell.confirmed = true;
    }
    // Use the nearest beam in a narrow fan so a nearer occluder cannot
    // clear the cell. Unobserved marks age out without asserting free space.
    for (const [key, cell] of cells) {
      if (cell.seen === stamp) continue;
      const dx = cell.x - x, dy = cell.y - y, i = bin(dx, dy);
      const range = Math.min(rays[(i + 719) % 720], rays[i], rays[(i + 1) % 720]);
      const through = Number.isFinite(range) && range > Math.hypot(dx, dy) + .08;
      cell.clear = through ? cell.clear + 1 : 0;
      if (cell.clear >= 2) cells.delete(key);
    }
  }
  function addScan(points, mount, at, stamp, moving) {
    const [x, y] = robotPoint(mount.x, mount.y, at);
    const hits = [];
    rays.fill(Infinity);
    for (const [bx, by] of points) {
      const point = robotPoint(bx, by, at);
      const dx = point[0] - x, dy = point[1] - y, r = Math.hypot(dx, dy);
      if (!Number.isFinite(r) || r < .12 || r > 12) continue;
      const i = bin(dx, dy);
      rays[i] = Math.min(rays[i], r);
      hits.push(point);
    }
    // A farther return through the same angular cell clears an old dot.
    // Missing rays, wheel masks and nearer occluders never count as free.
    for (const sweep of scans) {
      sweep.hits = sweep.hits.filter(([px, py]) => {
        const dx = px - x, dy = py - y, r = rays[bin(dx, dy)];
        return !Number.isFinite(r) || r <= Math.hypot(dx, dy) + .08;
      });
    }
    if (trackCells) updateCells(hits, x, y, stamp, moving);
    const sectors = observedFloor(scans.at(-1), rays, x, y, stamp);
    scans.push({stamp, hits, x, y, sectors, rays:rays.slice()});
    lastScan = stamp;
  }
  function update(data, points, mount, received, networkAge = 0, moving = null) {
    const m = data.mapping, t = m?.pose_stamp_ms, odom = m?.odom_pose, raw = m?.pose;
    const ticket = m?.reset?.ticket, clock = data.clock_ms + networkAge;
    const valid = p => p?.length === 3 && p.every(Number.isFinite);
    if (!valid(raw) || !valid(odom) || m.reset?.pending || !m.wheels_online ||
        !Number.isFinite(t) || !Number.isFinite(clock) || t !== m.odom_stamp_ms ||
        clock - t > 250 || t > clock + 20) return reset();
    // A skipped revolution at 10 Hz can be just over 200 ms. Preserve the
    // worker's vote history within its ordinary gap limit. Never extend
    // publication freshness, pose continuity or the browser's timeout.
    if (last && (last.ticket !== ticket || t < last.t || t - last.t > (scanWorker ? maxGapMs : 200) ||
        received - last.received > (scanWorker ? maxGapMs : 250) || distance(last.odom, odom) > .25 ||
        Math.abs(angleDiff(odom[2], last.odom[2])) > .45)) reset();
    let shown = raw;
    if (last) {
      // Apply all wheel/gyro motion immediately. Ease only the small residual
      // between the odometry prediction and the scan-matched position.
      const h = last.shown[2] - last.odom[2], c = Math.cos(h), s = Math.sin(h);
      const dx = odom[0] - last.odom[0], dy = odom[1] - last.odom[1];
      const ex = last.shown[0] + c*dx - s*dy - raw[0];
      const ey = last.shown[1] + s*dx + c*dy - raw[1];
      const eh = angleDiff(odom[2] + h, raw[2]);
      if (Math.hypot(ex, ey) > .06 || Math.abs(eh) > .07) reset();
      else {
        const decay = Math.exp(-(t - last.t) / 125);
        shown = [raw[0] + ex*decay, raw[1] + ey*decay, raw[2] + eh*decay];
      }
    }
    last = {ticket, t, odom, shown, clock, received};
    if (history.at(-1)?.t !== t) {
      history.push({t, odom});
      if (!recent.length || distance(recent.at(-1), odom) >= .001) {
        recent.push(odom);
        if (recent.length > 240) recent.shift();
      }
    }
    while (history.length > 10 || history[0].t < t - 400) history.shift();
    scans = scans.filter(s => clock - s.stamp < keepMs);
    const stamp = data.lidar?.stamp * 1000;
    const id = data.lidar?.id;
    if (points.length && stamp > lastScan && clock - stamp <= 250 &&
        (id == null || lastId == null || id > lastId)) {
      const at = scanOdom(data) ?? scanPose(stamp);
      if (at) {
        addScan(points, mount, at, stamp, moving);
        lastId = id;
      }
    }
  }
  function poseAt(now) {
    return last && last.clock - last.t + now - last.received <= 250 ? last.shown : null;
  }
  function drawRecent(now, end, point) {
    const shown = poseAt(now);
    if (!shown || !recent.length) return;
    const {odom} = last;
    const h = shown[2] - odom[2], c = Math.cos(h), s = Math.sin(h);
    const joinRadius = .08;
    if (end && end !== joinedEnd) {
      // Only retire samples when a new graph actually reaches them. A
      // delayed graph must not draw a chord across a turn or a tracking gap.
      const dx = end[0] - shown[0], dy = end[1] - shown[1];
      const anchor = [odom[0]+c*dx+s*dy, odom[1]-s*dx+c*dy];
      let best = joinRadius, index = 0;
      for (let i=0; i<recent.length; i++) {
        const d = distance(recent[i], anchor);
        if (d <= best) { best = d; index = i; }
      }
      if (index) recent.splice(0,index);
    }
    joinedEnd = end;
    let started = false;
    for (const [x,y] of recent) {
      const dx = x - odom[0], dy = y - odom[1];
      const wx = shown[0]+c*dx-s*dy, wy = shown[1]+s*dx+c*dy;
      point(wx,wy,started || (!!end && Math.hypot(wx-end[0],wy-end[1]) <= joinRadius));
      started = true;
    }
  }
  function draw(now, point, obstacle) {
    const shown = poseAt(now);
    if (!shown) return;
    const {odom, clock, received} = last;
    const h = shown[2] - odom[2], c = Math.cos(h), s = Math.sin(h);
    for (const sweep of scans) {
      const age = clock - sweep.stamp + now - received;
      if (age >= keepMs) continue;
      const alpha = sweep.stamp === lastScan && age < 200 ? .86 : .45 * (1 - age / keepMs);
      for (const [x, y] of sweep.hits) {
        const dx = x - odom[0], dy = y - odom[1];
        point(shown[0] + c*dx - s*dy, shown[1] + s*dx + c*dy, alpha);
      }
    }
    if (!obstacle) return;
    for (const cell of cells.values()) {
      if (!cell.confirmed || clock - cell.seen + now - received >= unseenMs) continue;
      const dx = cell.x - odom[0], dy = cell.y - odom[1];
      obstacle(shown[0] + c*dx - s*dy, shown[1] + s*dx + c*dy, cellSize);
    }
  }
  function drawFloor(now, sector) {
    const shown = poseAt(now), scan = scans.at(-1);
    if (!shown || !scan || last.clock - scan.stamp + now - last.received > 250) return;
    const {odom} = last;
    const h = shown[2] - odom[2], c = Math.cos(h), s = Math.sin(h);
    const tx = shown[0]-c*odom[0]+s*odom[1], ty = shown[1]-s*odom[0]-c*odom[1];
    const x = tx+c*scan.x-s*scan.y, y = ty+s*scan.x+c*scan.y;
    for (const [a,b,d,e] of scan.sectors)
      sector(x,y,tx+c*a-s*b,ty+s*a+c*b,tx+c*d-s*e,ty+s*d+c*e);
  }
  // If two recent sweeps cannot support a filled sector, show only the
  // actual measured rays from the last sweep. Fade with measurement age.
  // The origin stays at the interpolated capture pose as the robot moves.
  function drawRays(now, ray) {
    const shown = poseAt(now), scan = scans.at(-1);
    if (!shown || !scan || scanWorker) return;
    const age = last.clock - scan.stamp + now - last.received;
    if (age < 0 || age >= keepMs || (scan.sectors.length && age <= 250)) return;
    const alpha = Math.min(1, (keepMs - age) / 250);
    const {odom} = last;
    const h = shown[2] - odom[2], c = Math.cos(h), s = Math.sin(h);
    const tx = shown[0]-c*odom[0]+s*odom[1], ty = shown[1]-s*odom[0]-c*odom[1];
    const x = tx+c*scan.x-s*scan.y, y = ty+s*scan.x+c*scan.y;
    for (const [px,py] of scan.hits)
      ray(x,y,tx+c*px-s*py,ty+s*px+c*py,alpha);
  }
  return {update, poseAt, draw, drawRecent, drawFloor, drawRays, reset};
}

if (typeof module !== 'undefined' && module.exports) {
  module.exports = {turnEstimate, navigationView, projectScan, createFloorHistory, createMapDisplay, tagPersonPoint, createPersonFollower, personProjection, ankleClusters, locatePeople, cameraPeople, smoothPeople, getPeopleMap, createWaypointPlanner, createRouteController, gridFromPixels};
  module.exports.indexWallEdges = indexWallEdges;
  module.exports.drawTrailHistory = drawTrailHistory;
} else if (!globalThis.BOTBOX_ROUTE_LIBRARY && typeof document === 'undefined') {
  const planner = createWaypointPlanner();
  const floorHistory = createFloorHistory();
  let currentId;
  self.onmessage = ({data}) => {
    if (data.pixels) {
      const g = data.geometry;
      planner.prepare(gridFromPixels(data.pixels, g.width, g.height, g));
      currentId = g.id;
      if (data.floorEpoch !== undefined) {
        const floor = floorHistory(data.pixels, g, data.floorEpoch);
        if (floor) self.postMessage({floor, mapId:g.id, epoch:data.floorEpoch}, [floor.marks.buffer]);
      }
    }
    else if (data.map) { planner.prepare(data.map); currentId = data.map.id; }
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
    const heading = find('mapHeading');
    const headingUp = () => heading?.getAttribute('aria-pressed') === 'true';
    const center = { x: 0, y: 0 };
    // One camera transform per frame. All inputs and planner coordinates stay
    // in the original SLAM frame, including when the heading crosses +/- pi.
    let viewYaw = 0, viewCos = 1, viewSin = 0;
    function orient(yaw) {
      viewYaw = yaw;
      viewCos = Math.cos(yaw);
      viewSin = Math.sin(yaw);
    }
    let scale = 76;
    let pose = null;
    let tracked = false;
    let wheelsOnline = false;
    let layout = null;
    let readings = {};
    const overlay = createMapDisplay({trackCells:false});
    let overlayExpiry;
    const displayedPose = () => overlay.poseAt(performance.now()) || pose;
    let tile = null;
    let wantedMap = 0;
    let floorEpoch = 0, pendingSince = null;
    let loadingMap = false;
    let lastMapAttempt = -Infinity;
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
    let sensorData = null, obstacles = [], remembered = [];
    let guardMessage = '', planMessage = '';
    let mapBounds = null,
      zoomBias = 1;
    const now = () => performance.now();
    const followButton = find('followPerson');
    // A Pi session owns all position estimates and motion decisions during Follow.
    let followState=null;
    const following=()=>!!followState;
    let followMessage = '', pendingFollow = null;
    window.addEventListener('demobot-armed', () => { followMessage = ''; routeControls(); });
    function followUI() {
      if (!followButton) return;
      const active = following();
      const caption = active ? 'Stop following' : 'Follow person';
      if (followButton.textContent !== caption) followButton.textContent = caption;
      followButton.setAttribute('aria-pressed', String(active));
      followButton.title = active ? 'Stop following immediately' : 'Follow one person using camera angle and waist-tag range on Medium';
      if (active) {
        homeButton.disabled = run.disabled = edit.disabled = loopButton.disabled = resetButton.disabled = true;
        cancel.disabled = false;
        routeStatus.textContent = followState.reason;
      } else if (followMessage && !running) routeStatus.textContent = followMessage;
    }
    function finishFollowing(message) {
      if (pendingFollow) {
        pendingFollow=null;
        followButton.disabled=false;
        followMessage=message;
        followUI();
      }
      if (!following()) return;
      followState=null;
      window.followDrive.end();
      followMessage=message;
      feed.camera=feed.pending=feed.last=feed.lastFrame=null;
      showPeople('');
      syncPeople();
      routeControls();
      redraw();
    }
    function followReport(data) {
      if (!following()) return;
      followState=data;
      followUI();
      const p=data.target;
      const age=Number.isFinite(data.stamp)?routePacketAge(data.stamp):Infinity;
      if (p && [p.x,p.y,p.radius,p.meters,age].every(Number.isFinite) &&
          age>=-60 && age<460 && data.gridId) {
        const point={...p,uwb:true};
        showPeople('Tag · '+p.meters.toFixed(2)+' m'+(p.estimated?' · Predicted':''),
                   {points:[point],mapId:data.gridId,expires:now()+460-Math.max(0,age)});
      } else showPeople('');
    }
    function followIssue() {
      if (running || routeRequest || !routeLink) return 'Wait for an idle route';
      if (editing) return 'Finish editing waypoints first';
      if (document.hidden) return 'Keep the dashboard visible';
      // During Follow the controller checks pose timing on every drive tick.
      // Keep the startup check here, without cancelling a bounded sensor pause.
      if (!layout || !(following() ? peopleMapReady(tile?.id) : peopleLocalized(tile?.id)))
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
        followState={active:true,reason:'Starting Follow…'};
        peopleEnabled = true;
        peopleToggle.setAttribute('aria-pressed','true');
        peopleRequest?.abort();
        peopleRequest = null;
        feed.last = feed.camera = null;
        feed.lastFrame = null;
        syncPeople();
        followUI();
        await window.followDrive.begin(followReport);
      } catch (e) {
        if (following()) finishFollowing(e.message);
        else {followMessage=e.message;followUI();}
      }
    };
    window.personFollow = {
      active:following,
      cancel:finishFollowing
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
    // Keep completed markers until the next explicit button or voice start.
    // Preview a fresh route from here instead of resuming past the last goal.
    const completedRoute = () => !running && goals.length > 0 && nextGoal === goals.length + Number(loopToStart);
    const firstForStart = () => completedRoute() ? 0 : nextGoal;
    function routeReady() {
      return !window.savedMaps?.navigationBlocked && routeLink && !running && !following() && !pendingFollow &&
        !resetRequest && !sensorData?.mapping?.reset?.pending && tracked && wheelsOnline &&
        Boolean(tile && legs.length && firstForStart() < routeTargets().length);
    }
    function routeControls() {
      const issue = homeIssue();
      homeButton.disabled = Boolean(issue) || routeRequest;
      homeButton.title = issue || 'Return to where mapping started · ' + distance(pose, home).toFixed(1) + ' m away';
      run.disabled = routeRequest || !routeReady();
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
        const replayIssue = completedRoute() && !pending && !legs.length && planMessage;
        const conflict = !running && goals.length && window.savedMaps?.wallConflict ?
          'Waypoint paused · live scan and map disagree' :
          !running && goals.length && window.savedMaps?.navigationBlocked ?
          'Position unverified · verify location before starting' : '';
        routeStatus.textContent = sensorData?.ultrasonic_stop || conflict || replayIssue || guardMessage || planMessage ||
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
      planner.postMessage({mapId: tile.id, pose, obstacles, remembered, radius, footprint: layout.footprint, ...options});
    }
    function planRoute() {
      const targets = routeTargets();
      const first = firstForStart();
      if (
        running ||
        !tile ||
        !layout ||
        !pose ||
        !tracked ||
        !goals.length ||
        first >= targets.length ||
        pending ||
        now() - planningAt < 200
      )
        return;
      pending = true;
      planningAt = now();
      requestPlan({generation, goals: targets.slice(first), first, returnIndex: loopToStart ? goals.length : -1, allowPartial:true});
    }
    planner.onmessage = ({ data }) => {
      if (data.floor) {
        if (data.epoch !== floorEpoch || data.mapId !== tile?.id) return;
        tile.floor = data.floor;
        redraw();
        return;
      }
      if (data.homeCheck) {
        if (homeCheck?.id === data.homeCheck) homeCheck.resolve(data);
        return;
      }
      if (running || data.generation !== generation || data.mapId !== tile?.id) return;
      pending = false;
      legs = data.legs || [];
      planMessage = data.error || (data.partial ? data.partial.label :
        'Route ready · ' + goals.length + ' waypoint' + (goals.length === 1 ? '' : 's'));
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
      // Full floor rasters can be several million pixels. Let the planning
      // worker reduce them, in FIFO order before any plan for this revision.
      planner.postMessage({pixels, geometry, floorEpoch}, [pixels.buffer]);
      if (!running) {
        invalidateRoute();
        planRoute();
      }
    }
    function sense(data) {
      sensorData = data;
      if (!layout) return;
      const hits = projectScan(data, layout, tracked ? pose : null);
      const age = typeof routePacketAge === 'function' ? routePacketAge(data.clock_ms) : 0;
      overlay.update(data, hits.scan, layout.lidar, telemetryAt, Number.isFinite(age) ? Math.max(0, age) : 0);
      ({obstacles, remembered} = navigationView(data,hits.obstacles));
      clearTimeout(overlayExpiry);
      if (overlay.poseAt(telemetryAt) || obstacles.length || remembered.length)
        overlayExpiry = setTimeout(redraw, 260);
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
        goals: goals.map(p => p.slice()), first: firstForStart(), loopToStart, level, startPose: (startPose || pose).slice(),
        mapTicket,
      } : null;
      return {options, count: goals.length, loopToStart, pending: !running && goals.length > 0 && firstForStart() < routeTargets().length && !options};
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
      // The Pi arbitrates ownership during Follow. A missed route poll alone cannot terminate it.
      routeControls();
    });
    window.addEventListener('demobot-route', ({detail: state}) => {
      routeLink = true;
      if (state.running) followMessage = '';
      if (state.running) finishFollowing('Route active');
      // A spoken relative move borrows the route display for one trip.
      // A later page load must never adopt that temporary goal as a draft.
      if (state.voiceMove && !state.running && homeTrip?.id !== state.routeId) {
        latestRouteId = state.routeId;
        if (running) { running = false; invalidateRoute(); planRoute(); }
        routeControls();
        return;
      }
      if (state.voiceMove && state.running && !running && !homeTrip)
        homeTrip = {id: state.routeId, goals, nextGoal, loopToStart, startPose, voice: true};
      // A diversion keeps the route ID. Retain the interrupted draft locally,
      // but never relaunch it or replace it with the temporary Home goal.
      if (state.batteryHome && !homeTrip && running && state.routeId === latestRouteId)
        homeTrip = {id:state.routeId, goals, nextGoal, loopToStart, startPose, battery:true};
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
      // The parked scan check arrives several seconds after the final route event.
      // Only update the matching completion message, without restoring old goals.
      let completion = state.reason;
      if (finished && completion === 'Returned to start' && state.homeCheck) {
        const check = state.homeCheck;
        const detail = check.state === 'agrees' ? 'LiDAR agrees' :
          check.state === 'review' ? 'Check position' : 'LiDAR check inconclusive';
        const offset = Number.isFinite(check.scanCm) ? ' · ' + check.scanCm.toFixed(1) + ' cm from start' : '';
        completion += ' · ' + detail + offset;
        if (!unseen && !running && !editing && guardMessage === state.reason) guardMessage = completion;
      }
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
        guardMessage = state.reason?.startsWith('Arrived') ?
          (homeTrip.voice ? 'Voice move complete' : 'Arrived home') : state.reason || 'Route stopped';
        homeTrip = null;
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
      // A new loop returns to where this run starts. A paused loop keeps its original anchor.
      startPose = finished ? null : state.startPose || null;
      guardMessage = completion || (running ? 'Navigating' : 'Route stopped');
      if (homeTrip?.id && running && !homeTrip.battery)
        guardMessage = (homeTrip.voice ? 'Voice move · ' : 'Coming home · ') + guardMessage;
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
          requestPlan({homeCheck: homeCheck.id, goals: [target], first: 0, returnIndex: -1, allowPartial:true});
        });
        if (!result.legs?.length) throw new Error(result.error || 'No clear route home');
        if (!result.partial && distance(result.legs[0].at(-1), target) > 0.1) throw new Error('Home is blocked · clear the starting spot');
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
      if (routeRequest || !routeReady()) return;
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
      const ticket = resetTicket, selection = goals, first = firstForStart();
      routeRequest = true;
      guardMessage = 'Starting route on BotBox…';
      routeControls();
      try {
        if (window.robotVoice && !await window.robotVoice.revokeMotion()) throw new Error('Voice selection is still active');
        if (!routeReady() || ticket !== resetTicket || goals !== selection || firstForStart() !== first ||
            !canDrive() || stopPending || drive.level !== level)
          throw new Error('Route or drive changed · check before starting');
        await window.robotRoute.start({goals, first, loopToStart, level, startPose: (startPose || pose).slice()});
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
      const target = follow.getAttribute('aria-pressed') === 'true' && displayedPose();
      center.x = target ? target[0] : (x0 + x1) / 2;
      center.y = target ? target[1] : (y0 + y1) / 2;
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
      const dx = x - center.x, dy = y - center.y;
      return [width / 2 + (viewSin*dx - viewCos*dy)*scale,
              height / 2 - (viewCos*dx + viewSin*dy)*scale];
    }

    function drawGrid(width, height) {
      const interval = scale < 42 ? 2 : 1;
      const grid = interval * scale;
      const ox = center.y * scale, oy = center.x * scale;
      const radius = Math.hypot(width, height) / 2;
      ctx.save();
      ctx.translate(width / 2, height / 2);
      ctx.rotate(viewYaw);
      ctx.strokeStyle = '#23343b';
      ctx.lineWidth = 1;
      ctx.beginPath();
      for (let x = ox - Math.ceil((radius + ox) / grid)*grid; x <= radius; x += grid) {
        ctx.moveTo(x, -radius);
        ctx.lineTo(x, radius);
      }
      for (let y = oy - Math.ceil((radius + oy) / grid)*grid; y <= radius; y += grid) {
        ctx.moveTo(-radius, y);
        ctx.lineTo(radius, y);
      }
      ctx.stroke();
      ctx.restore();
    }

    function drawTile(width, height) {
      if (!tile) return;
      const { origin, resolution, image } = tile;
      const [x, y] = screen(origin[0], origin[1], width, height);
      const w = image.width * resolution * scale;
      const h = image.height * resolution * scale;
      ctx.save();
      ctx.translate(x, y);
      ctx.rotate(viewYaw - origin[2] - Math.PI / 2);
      const pitch = resolution * scale;
      ctx.imageSmoothingEnabled = pitch * (window.devicePixelRatio || 1) < 1;
      ctx.drawImage(image, 0, -h, w, h);
      const marks = tile.floor?.marks;
      const fade = 1 - (now()-tile.received)/3000;
      if (marks?.length && fade>0) {
        const size = Math.max(1.35,pitch);
        ctx.globalAlpha = .82*fade;
        for (const wall of [false,true]) {
          ctx.fillStyle = wall ? '#102325' : '#39dab0';
          ctx.beginPath();
          for (const mark of marks) {
            if ((mark<0)!==wall) continue;
            const i = Math.abs(mark)-1;
            ctx.rect((i%image.width+.5)*pitch-size/2, -h+(Math.floor(i/image.width)+.5)*pitch-size/2, size, size);
          }
          ctx.fill();
        }
      }
      // Temporary evidence only. Do not alter the source image, planner
      // pixels, or later sensor overlays. Never reuse an old grid index.
      const local = window.savedMaps?.crossings;
      const age = sensorData?.clock_ms - local?.stamp*1000;
      if (local?.id === tile.id && local?.cells && age >= -20 && age < 950 &&
          now()-telemetryAt < 300 && wheelsOnline) {
        ctx.globalAlpha = 1;
        ctx.fillStyle = '#b1c4c2';
        ctx.beginPath();
        for (const i of local.cells) {
          ctx.rect((i%image.width)*pitch, -(Math.floor(i/image.width)+1)*pitch, pitch, pitch);
        }
        ctx.fill();
      }
      ctx.restore();
    }

    function drawObservedFloor(width, height) {
      if (!tracked || !layout) return;
      const t = now();
      ctx.save();
      ctx.fillStyle = 'rgba(44, 202, 176, .24)';
      ctx.beginPath();
      overlay.drawFloor(t, (x,y,ax,ay,bx,by) => {
        ctx.moveTo(...screen(x,y,width,height));
        ctx.lineTo(...screen(ax,ay,width,height));
        ctx.lineTo(...screen(bx,by,width,height));
        ctx.closePath();
      });
      ctx.fill();
      let opacity = 0;
      ctx.beginPath();
      overlay.drawRays(t, (x,y,ax,ay,alpha) => {
        opacity = alpha;
        ctx.moveTo(...screen(x,y,width,height));
        ctx.lineTo(...screen(ax,ay,width,height));
      });
      if (opacity) {
        ctx.globalAlpha = .23 * opacity;
        ctx.strokeStyle = '#2ccab0';
        ctx.lineWidth = 1;
        ctx.stroke();
      }
      ctx.restore();
    }

    function drawTrail(width, height) {
      ctx.strokeStyle = '#3b9eaa';
      ctx.lineWidth = 2;
      ctx.beginPath();
      function point(x,y,connect) {
        const [sx,sy] = screen(x,y,width,height);
        if (connect) ctx.lineTo(sx,sy);
        else ctx.moveTo(sx,sy);
      }
      drawTrailHistory(trail,point);
      if (tracked) overlay.drawRecent(now(),trail.at(-1),point);
      ctx.stroke();
    }

    function drawScan(width, height) {
      if (!layout) return;
      // Both layers use the same screen-space dot, independent of map zoom.
      function dot(wx, wy, alpha) {
        const [x, y] = screen(wx, wy, width, height);
        if (x < 0 || y < 0 || x > width || y > height) return;
        ctx.globalAlpha = alpha;
        ctx.fillRect(x - 1, y - 1, 2, 2);
      }
      ctx.fillStyle = '#45bda8';
      overlay.draw(now(), dot);
      if (now()-telemetryAt<250 && wheelsOnline) {
        ctx.fillStyle = '#0b1012';
        for (const [x,y] of obstacles) dot(x,y,1);
        for (const [x,y,r] of remembered) {
          dot(x,y,1);
          // A detour can require more room than the sensed contact alone.
          if (r>0) {
            const [sx,sy] = screen(x,y,width,height);
            ctx.beginPath();
            ctx.arc(sx,sy,r*scale,0,Math.PI*2);
            ctx.lineWidth = 1;
            ctx.strokeStyle = 'rgba(13, 27, 32, .6)';
            ctx.stroke();
          }
        }
      }
      // A short amber arrow indicates a measured moving cluster. This
      // overlay is separate from camera person IDs and verified clearance.
      const frame=movingFrame(sensorData,sensorData?.mapping?.pose,
        sensorData?.clock_ms+now()-telemetryAt);
      if (frame?.items.length) {
        ctx.save();
        ctx.globalAlpha=.95; ctx.strokeStyle='#d47900'; ctx.lineWidth=2.2; ctx.lineCap='round';
        for(const t of frame.items) {
          if(t.predicted) continue;
          const [x,y]=screen(t.x,t.y,width,height),[u,v]=screen(t.x+t.vx*.35,t.y+t.vy*.35,width,height);
          const a=Math.atan2(v-y,u-x),len=Math.min(36,Math.max(11,Math.hypot(u-x,v-y)));
          ctx.save();ctx.translate(x,y);ctx.rotate(a);
          ctx.beginPath();ctx.moveTo(0,0);ctx.lineTo(len,0);
          ctx.moveTo(len-5,-4);ctx.lineTo(len,0);ctx.lineTo(len-5,4);ctx.stroke();
          ctx.restore();
        }
        ctx.restore();
      }
      ctx.globalAlpha = 1;
    }

    // People are a display layer only. Their coordinates are already in the map frame.
    const peopleToggle = find('mapPeople'), peopleStatus = find('mapPeopleStatus');
    let peopleVisible = false, peopleEnabled = false, people = null;
    let peopleRequest = null, peopleTimer, peopleExpiry;
    // Scrolling only suspends the display layer. Follow still needs the live feed.
    const peopleActive = () => peopleEnabled && (following() || peopleVisible) && !document.hidden;
    const feed = {history:[], last:null, camera:null, lastFrame:null};
    window.addEventListener('botbox-person-frame', ({detail}) => {
      if (peopleActive() && !following()) feed.camera=detail;
    });
    // A live SLAM pose can support a display-only, robot-relative tag
    // marker while the saved floor remains unverified. Never use this
    // exception for drive authority or to place an ordinary camera guess.
    function peopleMapReady(id, localTag=false) {
      const mapping = sensorData?.mapping;
      return id > 0 && tile && tracked && wheelsOnline && (!window.savedMaps?.navigationBlocked || localTag && !following()) &&
        !resetRequest && !mapping?.reset?.pending && mapping?.id &&
        (id === mapping.id || id === tile.id);
    }
    function peopleLocalized(id, localTag=false) {
      const poseAge = sensorData?.clock_ms - sensorData?.mapping?.pose_stamp_ms + (now() - telemetryAt);
      return peopleMapReady(id,localTag) && poseAge >= -200 && poseAge < 600;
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
      if (following() || !peopleActive() || peopleRequest) return;
      const started = now(), ticket = resetTicket;
      let retrySoon = false;
      const request = peopleRequest = new AbortController();
      const timeout = setTimeout(() => request.abort(), following() ? 350 : 1200);
      try {
        const relative=Boolean(window.savedMaps?.navigationBlocked && !following());
        const {state, points, mapId, ageMs, stamp, oldest, raw, boxCount, detail} = await getPeopleMap(request.signal, feed, layout, following() || relative, relative);
        if (request !== peopleRequest || !peopleActive() || ticket !== resetTicket) return;
        retrySoon = state === 'unchanged' || state === 'camera-gap';
        if (retrySoon || state === 'missed' || state === 'camera-gap') return;
        if (state !== 'ok') {
          const messages = {uwb:'No live tag reading', ambiguous:'Keep only the tag wearer in view', checking:'Checking…', uncertain: 'Location uncertain', unlocalized: 'Waiting for position', calibrating: 'Calibrating'};
          showPeople('People · ' + (messages[state] || 'Unavailable'));
          return;
        }
        const localTag=!!(relative && points?.length===1 && points[0]?.uwb && !following());
        if (!peopleLocalized(mapId,localTag)) return showPeople('People · Waiting for position');
        // Include request latency in the age budget. Expire even if the next fetch stalls.
        const expires = started + 500 - ageMs;
        if (!Number.isFinite(ageMs) || ageMs < 0 || expires <= now()) return showPeople('People · Delayed');
        if (!Array.isArray(points) || !points.every(p => p && Number.isFinite(p.x) &&
            Number.isFinite(p.y) && Number.isFinite(p.radius) && p.radius > 0)) {
          return showPeople('People · Location uncertain');
        }
        const label = points[0]?.uwb ? 'Tag · '+points[0].uwb.meters.toFixed(2)+' m' :
          points.length === 1 ? '1 person' : points.length + ' people';
        showPeople(points.length ? label + (localTag ? ' · Relative to BotBox' : ' · Estimated') : 'No people located', {points, mapId, expires, localTag});
      } catch {
        if (request === peopleRequest) {
          showPeople('People · Unavailable');
        }
      } finally {
        clearTimeout(timeout);
        if (request === peopleRequest) {
          peopleRequest = null;
          if (peopleActive()) {
            const newFrame = feed.camera?.frame > (feed.lastFrame || 0) && routePacketAge(feed.camera.boxes.poseMs) < 240;
            const delay = following() && (retrySoon || newFrame) ? 35 : Math.max(0, (following() ? 110 : 180) - (now() - started));
            peopleTimer = setTimeout(pollPeople, delay);
          }
        }
      }
    }
    function syncPeople() {
      window.botboxUwb?.watch(peopleActive() && !following());
      clearTimeout(peopleTimer);
      if (!peopleActive()) {
        if (document.hidden || !peopleEnabled) finishFollowing(document.hidden ? 'Dashboard hidden' : 'People turned off');
        feed.history.length = 0;
        feed.camera = feed.last = feed.lastFrame = null;
        peopleRequest?.abort();
        peopleRequest = null;
        showPeople('');
      } else if (following()) {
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
        if (!following()) syncPeople();
      }).observe(canvas);
      document.addEventListener('visibilitychange', syncPeople);
    }
    function drawPeople(width, height) {
      if (!people || !peopleActive()) return;
      if (now() >= people.expires) return showPeople('People · Delayed');
      if (!peopleLocalized(people.mapId, people.localTag)) return showPeople('People · Waiting for position');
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
        if (following()) {
          ctx.arc(x, y, 10, 0, Math.PI*2);
          ctx.strokeStyle = '#581137';
          ctx.lineWidth = 2;
          ctx.stroke();
          ctx.beginPath();
        }
        ctx.arc(x, y, point.uwb ? 7 : 5, 0, Math.PI * 2);
        ctx.fillStyle = point.estimated ? '#fab4dd' : '#ff6dca';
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
        const angle = viewYaw - robot[2] - (sensor.yaw_deg * Math.PI) / 180 - Math.PI / 2;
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
      ctx.rotate(viewYaw - robot[2] - Math.PI / 2);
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
      const robot = displayedPose() || [0, 0, 0];
      if (tracked && follow.getAttribute('aria-pressed') === 'true') {
        [center.x, center.y] = robot;
        if (headingUp() && Number.isFinite(robot[2])) orient(robot[2]);
      }
      drawGrid(width, height);
      drawTile(width, height);
      drawObservedFloor(width, height);
      drawTrail(width, height);
      drawRoute(width, height);
      drawHome(width, height);
      if (layout) {
        if (tracked) drawScan(width, height);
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

    function setFollow(on, rotate = false) {
      follow.setAttribute('aria-pressed', String(on));
      heading?.setAttribute('aria-pressed', String(on && rotate));
      // A drag freezes the current view so it won't jump under the pointer.
      // Explicitly returning to the ordinary follow view restores map axes.
      if (!rotate && (on || !manualView)) orient(0);
      if (on) {
        manualView = false;
        const target = displayedPose();
        if (tracked && target) [center.x,center.y] = target;
      }
      redraw();
    }

    // Inverse of screen() using the orientation of the last painted frame.
    function mapPoint(bounds, x, y) {
      const px = (x - bounds.left - bounds.width / 2) / scale;
      const py = (y - bounds.top - bounds.height / 2) / scale;
      return [center.x + viewSin*px - viewCos*py,
              center.y - viewCos*px - viewSin*py];
    }
    function zoom(factor) {
      const min = Math.max(0.1, Math.min(260, fitScale * 0.3));
      const max = Math.max(min, Math.min(260, fitScale * 6));
      scale = Math.max(min, Math.min(max, scale * factor));
      zoomBias = scale / fitScale;
      redraw();
    }
    function moveView(from, to, factor = 1) {
      // While heading up, zoom around the robot. A deliberate pan unlocks it.
      if (headingUp() && (from === to || from.span)) return zoom(factor);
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
    if (heading) heading.onclick = () => setFollow(true, !headingUp());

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
      floorEpoch++;
      obstacles = [];
      remembered = [];
      pendingSince = null;
      overlay.reset();
      orient(0);
      clearTimeout(overlayExpiry);
      lastMapAttempt = -Infinity;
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
      if (!wantedMap || wantedMap === tile?.id || loadingMap || now() - lastMapAttempt < 90)
        return;
      loadingMap = true;
      const ticket = resetTicket, requested = wantedMap;
      lastMapAttempt = now();
      try {
        const response = await fetch('/api/map', { cache: 'no-store', priority:following()?'high':'auto', signal: AbortSignal.timeout(8000) });
        if (!response.ok) return;
        const { png, ...geometry } = await response.json();
        if (ticket !== resetTicket || !wantedMap || resetRequest || geometry.id < requested) return;
        const raw = Uint8Array.fromBase64 ? Uint8Array.fromBase64(png) : Uint8Array.from(atob(png), (c) => c.charCodeAt(0));
        const image = await createImageBitmap(new Blob([raw], { type: 'image/png' }));
        if (ticket !== resetTicket || !wantedMap || resetRequest ||
            image.width !== geometry.width || image.height !== geometry.height) {
          image.close();
          return;
        }
        if (tile && geometry.id < tile.id) {
          clearGoals();
          mapBounds = null;
          manualView = false;
        }
        tile?.image.close();
        tile = { ...geometry, image, received:now() };
        pendingSince = null;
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
      planRoute();
      routeControls();
      wantedMap = nextMap;
      if (!wantedMap || wantedMap === tile?.id) pendingSince = null;
      else pendingSince ??= telemetryAt;
      loadMap();
      const delayed = pendingSince !== null && telemetryAt - pendingSince > 2000;
      const coverage = tile?.floor?.area;
      const mapState = delayed ? 'Map delayed' : !tile ? 'Loading map' :
        Number.isFinite(coverage) ? 'Mapping · ' + coverage.toFixed(2) + ' m²' : 'Mapping';
      status.textContent = reset?.pending
        ? 'Resetting'
        : tracked && wheelsOnline
          ? mapState
          : tracked
            ? 'Wheel feedback delayed'
            : lastPose
              ? 'Pose delayed'
              : 'Waiting for SLAM';
      status.dataset.state = tracked && wheelsOnline && tile && !delayed ? 'live' : 'waiting';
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

// Invert personProjection's calibrated lens model once for both the marker
// and steering. The optical axis and visual center are slightly different.
function cameraRay(imageX) {
  const u=imageX*1280-602;
  let a=u/685;
  for(let i=0;i<4;i++) a=u/(685*(1+.048*a*a));
  return -a;
}
function cameraAim(p) {
  return p.imageYaw+cameraRay(p.imageX)-cameraRay(.5);
}
// Compare angular innovations in meters at the actual range. Do not let
// noisy radial changes masquerade as the arrival of a different person.
function trackDistance(p,q) {
  if (p.uwb && q.uwb && [p.imageX,p.imageYaw,q.imageX,q.imageYaw].every(Number.isFinite)) {
    const r=Math.min(p.uwb.meters,q.uwb.meters);
    return Math.max(.5,r)*Math.abs(angleDiff(cameraAim(p),cameraAim(q)));
  }
  return Math.hypot(p.x-q.x,p.y-q.y);
}

function smoothPeople(last, points, frame, observation, stamp, ticket) {
  const valid = last && ticket === last.ticket && stamp > last.stamp && stamp - last.stamp < 470;
  const shown = [];
  if (valid && frame !== last.frame && observation !== last.observation) {
    const available = new Set(last.points);
    for (const p of points) {
      const distance = q => trackDistance(p,q);
      const prev = [...available].sort((a,b) => distance(a)-distance(b))[0];
      if (!prev || distance(prev) > .18 + (p.uwb ? .0019 : .00155)*(stamp-last.stamp)) continue;
      available.delete(prev);
      // Paired tag range already includes a trailing average. Confirm the
      // detection across frames without adding another positional lag.
      shown.push(p.uwb ? p : {...p, x:.72*p.x+.28*prev.x, y:.72*p.y+.28*prev.y});
    }
  }
  return {points, shown, frame, observation, stamp, ticket};
}


// Camera frames and scans arrive independently. Join on the Pi clock rather
// than the time a video frame finished downloading to a particular browser.
// The camera supplies only a ray. Intersect it with the horizontal UWB
// circle centered at the estimated receiver midpoint (base_link origin).
function tagPersonPoint(boxes, pose, range) {
  if (boxes?.length!==1 || !pose || !range || !(range.meters>0)) return null;
  const [left,,right,,confidence]=boxes[0];
  if (![left,right,confidence,...pose,range.meters].every(Number.isFinite) ||
      left<0 || right>1 || right-left<.04 || confidence<.6) return null;
  const torso=boxes[0].torsoX;
  const imageX=Number.isFinite(torso) && torso>=left && torso<=right ? torso : (left+right)/2;
  const a=cameraRay(imageX);
  const dx=Math.cos(a), dy=Math.sin(a);
  const cx=.080, cy=.017;
  const radial=range.meters**2-(cx*dy-cy*dx)**2;
  if (radial<=0) return null;
  const along=Math.sqrt(radial)-(cx*dx+cy*dy);
  if (!(along>0)) return null;
  const [x,y]=robotPoint(cx+dx*along,cy+dy*along,pose);
  return {x,y,imageX,imageYaw:pose[2],radius:.4+.03*range.meters,uwb:range};
}

// Drop distant background detections only when one standing foreground
// subject clearly dominates. Two plausible wearers still mean no target.
function foregroundBoxes(boxes) {
  if (boxes.length < 2) return boxes;
  const height = b=>b[3]-b[1], width = b=>b[2]-b[0];
  const front = boxes.filter(b=>b[4]>=.60 && width(b)>=.04 && height(b)>=.45)
    .sort((a,b)=>b[4]-a[4])[0];
  if (!front) return boxes;
  const index = boxes.indexOf(front);
  for (let i=0; i<boxes.length; i++) {
    if (i===index) continue;
    const b = boxes[i];
    const overlap = Math.min(front[2],b[2])-Math.max(front[0],b[0]);
    const distant = overlap<-.05 && height(b)<=Math.min(.30,.48*height(front)) && width(b)<=.65*width(front);
    const duplicate = b[4]<.60 && b[4]+.12<front[4] && overlap>=.85*Math.min(width(b),width(front)) &&
      overlap>=.55*Math.max(width(b),width(front)) && Math.abs(b[1]-front[1])<.05 && Math.abs(b[3]-front[3])<.05;
    if (!distant && !duplicate) return boxes;
  }
  return [front];
}

// Keep a separate bearing and apparent-size history for each visible person.
// A tag supplies one distance, never an identity for an arbitrary rectangle.
// Only a confirmed, unambiguous continuation can update the wearer's track.
function associatePeople(feed,boxes,pose,stamp,ticket,range,visualOnly=false,reid=null) {
  if (!feed.identities || feed.identities.ticket!==ticket)
    feed.identities={ticket,wearer:null,others:[],serial:0};
  const tracks=feed.identities;
  tracks.others=tracks.others.filter(p=>stamp-p.stamp<1600);
  if (!boxes.length || visualOnly) feed.appearance?.interrupt(visualOnly?'no tag':'empty');
  if (!boxes.length) return [];
  const r=Math.max(.5,range.positionMeters??range.estimateMeters??range.meters);
  const seen=boxes.map(b=>({b,stamp,r,heading:pose[2]+cameraRay((b[0]+b[2])/2),
    h:b[3]-b[1],w:b[2]-b[0],cropped:b[1]<.02 || b[3]>.98}));
  const usable=p=>p.w>=.04 && p.h>0 && p.b[4]>=.60;
  const update=(prev,p)=>{
    const dt=(stamp-(prev?.stamp??stamp))/1000;
    const limit=2.1/Math.max(.6,Math.min(prev?.r??r,r));
    const observed=dt>0 ? angleDiff(p.heading,prev.heading)/dt : 0;
    const rate=dt>0 && dt<.45 ? prev.rate+(1-Math.exp(-dt/.16))*
      (Math.max(-limit,Math.min(limit,observed))-prev.rate) : 0;
    return {...p,rate,id:prev?.id??++tracks.serial,hits:(prev?.hits??0)+1};
  };
  function score(track,p,wearer) {
    const dt=(stamp-track.stamp)/1000;
    if (dt<=0 || !(p.h>0)) return Infinity;
    const horizon=Math.min(.30,dt);
    const angular=Math.abs(angleDiff(p.heading,track.heading+track.rate*horizon));
    const dist=wearer ? Math.min(track.r,r) : 1;
    const gate=wearer ? Math.min(dt>.45 ? .36 : .48,(.18+1.9*dt)/dist) : Math.min(.26,.065+dt*.70);
    // A standing person's apparent height varies inversely with distance
    // until cropped. Allow a real change in depth without rewarding RF spikes.
    const scale=Math.log(p.h/track.h);
    const depth=wearer && !track.cropped && !p.cropped ? Math.log(track.r/r) : 0;
    const shape=Math.min(Math.abs(scale),Math.abs(scale-depth)+.07);
    if (angular>gate || shape>(wearer ? .25 : .20)) return Infinity;
    return angular/gate+shape/.25;
  }
  const prior=tracks.wearer;
  const enrolled=prior?.hits>=2;
  const basic=foregroundBoxes(boxes);
  let chosen=null, matched=null, continuation=enrolled;
  if (!enrolled && visualOnly) return null;
  if (!enrolled) {
    if (basic.length===1) chosen=seen.find(p=>p.b===basic[0] && usable(p));
    continuation=chosen && prior && stamp-prior.stamp<470 && Number.isFinite(score(prior,chosen,true));
  } else {
    const ranked=seen.filter(usable).map(p=>({p,cost:score(prior,p,true)}))
      .filter(m=>Number.isFinite(m.cost)).sort((a,b)=>a.cost-b.cost);
    const best=ranked[0];
    if (best && (!ranked[1] || ranked[1].cost-best.cost>.55)) {
      const candidate=best.p;
      // Keep a known companion excluded even when the wearer leaves the
      // frame and the companion becomes the only high-confidence box.
      const rival=tracks.others.some(q=>q.hits>=2 &&
        score(q,candidate,false)<Math.max(.55,best.cost+.2));
      if (!rival && best.cost<.60) matched=candidate;
      const separate=seen.every(other=>{
        if (other===candidate) return true;
        if (basic.length===1 && basic[0]===candidate.b) return true;
        const a=candidate.b,b=other.b,gap=Math.max(a[0],b[0])-Math.min(a[2],b[2]);
        // Small weak fragments are common inside a real standing box.
        // A confident nested box, a crossing, or comparable stature stays
        // ambiguous even when the detector lists our track first.
        const tiny=other.h<.35*candidate.h && other.w<.55*candidate.w;
        if (tiny && b[4]<.60) return true;
        if (b[4]<.60 && other.w<.04 && (b[0]===0 || b[2]===1) && gap>.1) return true;
        if (gap<=.005) return false;
        return other.h<.79*candidate.h && other.w<candidate.w*1.10 &&
          (other.h<.50*candidate.h || best.cost<1.12);
      });
      if (!rival && separate && !visualOnly) chosen=candidate;
    }
  }
  if (!visualOnly) {
    // Only the private Follow worker supplies appearance evidence. Resolve
    // competing detections before assigning the single physical tag.
    const decision=feed.appearance?.decide({seen,chosen,prior,continuation,reid,stamp,range,
      // A fresh slant reading can still have no horizontal intersection
      // after height correction. It cannot corroborate an appearance.
      projectable:p=>usable(p) && !!tagPersonPoint([p.b],pose,range),
      consistent:(a,b)=>Number.isFinite(score({...a,rate:0},b,true))});
    if (decision) chosen=decision.chosen;
    if (chosen) {
      tracks.wearer=update(continuation?prior:null,chosen);
      if (decision?.verified) tracks.wearer.verified=true;
    } else if (!enrolled) tracks.wearer=null;
  }
  // One-to-one nearest matches prevent two rectangles from updating the
  // same history. Remember separated rivals beside a firmly matched
  // wearer even when the competing box itself forces a motion pause.
  const reference=chosen||matched;
  const pairs=[];
  for (const q of tracks.others) for (const p of seen) {
    if (p===reference || !usable(p)) continue;
    const cost=score(q,p,false);
    if (Number.isFinite(cost)) pairs.push({q,p,cost});
  }
  const assigned=new Set(), replacements=new Map();
  for (const {q,p} of pairs.sort((a,b)=>a.cost-b.cost)) {
    if (assigned.has(p) || replacements.has(q)) continue;
    assigned.add(p); replacements.set(q,update(q,p));
  }
  tracks.others=tracks.others.map(q=>replacements.get(q)??q);
  if (reference && tracks.wearer.hits>=2) for (const p of seen) {
    const separate=p.b[2]<reference.b[0] || p.b[0]>reference.b[2];
    if (separate && usable(p) && !assigned.has(p)) tracks.others.push(update(null,p));
  }
  tracks.others=tracks.others.sort((a,b)=>b.stamp-a.stamp).slice(0,12);
  if (chosen) return [chosen.b];
  return enrolled ? null : basic;
}

async function getPeopleMap(signal, feed, layout, requireTag=false, localPreview=false) {
  const blocked=()=>window.savedMaps?.navigationBlocked && !(localPreview && requireTag);
  const unavailable = {state:'unavailable'};
  if (!layout || !feed.history.length) return {state:'checking'};
  const head = feed.history.at(-1);
  if (!head.mapping?.pose || !head.mapping?.wheels_online || head.mapping.reset?.pending ||
      blocked()) return {state:'unlocalized'};
  const started = performance.now();
  const queued=feed.pending;
  feed.pending=null;
  const retry=queued && (!feed.authoritative || feed.camera) && queued.ticket===head.mapping.reset?.ticket &&
    routePacketAge(queued.boxes.poseMs)<205 && queued.frame>(feed.lastFrame||0);
  let {frame, boxes, reid, periodMs} = (retry ? queued : feed.camera) || {};
  // Allow the stream one normal delivery interval, then request a
  // fresh detection while there is still time before the motion deadline.
  const tracking = requireTag && !localPreview && window.personFollow?.active();
  const streamWait = tracking ? 150 : 265;
  if (feed.authoritative && boxes && frame<=feed.lastFrame && routePacketAge(boxes.poseMs)>=220)
    return routePacketAge(boxes.poseMs)<350 ? {state:'camera-gap'} : unavailable;
  if (boxes && frame <= feed.lastFrame && (feed.authoritative || routePacketAge(boxes.poseMs) < streamWait))
    return {state:'unchanged'};
  if (!feed.authoritative && !retry && (!boxes || frame <= feed.lastFrame || routePacketAge(boxes.poseMs) > streamWait)) {
    // Map-only views don't have a running video stream. Read one annotated
    // frame, leaving camera visibility and its separate display toggle alone.
    const r = await fetch('/api/camera.jpg', {
      headers:{'X-BotBox-People':'1', ...(tracking ? {'X-BotBox-Bearing':'1'} : {})}, cache:'no-store', priority:tracking?'high':'low', signal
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
    // A busy detector can return a null header. It is not a new observation.
    // Keep the original camera deadline, with no extension or new target.
    if (feed.last && routePacketAge(feed.last.stamp) < 220) return {state:'unchanged'};
    if (feed.last && routePacketAge(feed.last.stamp) < 350) return {state:'camera-gap'};
    return unavailable;
  }
  const stamp = boxes.poseMs;
  if (feed.last && stamp <= feed.last.stamp) return {state:'unchanged'};
  const latest = feed.history.at(-1);
  if (!latest || latest.mapping?.reset?.ticket !== head.mapping.reset?.ticket ||
      latest.mapping?.reset?.pending || blocked()) return {state:'unlocalized'};
  // JPEG arrival is a receipt timestamp. Estimate mid-exposure from the
  // measured capture cadence, independent of the inference and UI rates.
  const period=Number.isFinite(periodMs) && periodMs>=20 && periodMs<=80 ? periodMs : 67;
  const offset=Math.floor(period/2), when=stamp-offset;
  const t = feed.history.reduce((best,cur) =>
    Math.abs(cur.mapping.pose_stamp_ms-when) < Math.abs(best.mapping.pose_stamp_ms-when) ? cur : best);
  let m = t.mapping;
  // Match the active steering envelope and tighten camera timing at higher yaw rates.
  // Allow 2 RPM differential measurement error only on a live tag turn.
  const rpm = t.drive?.rpm;
  const tagTurn = tracking;
  const quick = tagTurn && window.personFollow?.fastTurn?.();
  const differential = quick ? 2*followResponse.turnRPM+2 : tagTurn ? 26 : 20;
  const pivot = rpm?.length === 2 && rpm.every(Number.isFinite) && t.drive.level===1 &&
    Math.abs(rpm[0]-rpm[1])<=differential && rpm.every(n=>Math.abs(n)<=24) &&
    Math.abs(rpm[0]-rpm[1])>8;
  // Wait briefly for matching pose telemetry instead of dropping this frame.
  const poseTolerance = pivot ? 125*Math.min(1,26/differential) : 210;
  if (m.pose_stamp_ms < when-poseTolerance && when-m.pose_stamp_ms < 300 && routePacketAge(stamp)<205) {
    // A request-only client would otherwise fetch a newer frame each retry
    // and chase a consistently late pose forever.
    feed.pending={frame,boxes,reid,periodMs,ticket:latest.mapping.reset?.ticket};
    return {state:'unchanged'};
  }
  // Interpolate only between two timely poses on the same continuous map.
  // Keep the true input timestamps for expiry and turn verification.
  const before=feed.history.findLast(s=>s.mapping.pose_stamp_ms<=when)?.mapping;
  const after=feed.history.find(s=>s.mapping.pose_stamp_ms>=when)?.mapping;
  let oldest = Math.min(m?.pose_stamp_ms,stamp-period);
  if (before?.pose && after?.pose && before.pose_stamp_ms<after.pose_stamp_ms &&
      before.wheels_online && after.wheels_online && before.reset?.ticket===after.reset?.ticket &&
      !before.reset?.pending && !after.reset?.pending &&
      when-before.pose_stamp_ms<=poseTolerance && after.pose_stamp_ms-when<=poseTolerance &&
      distance(before.pose,after.pose)<.30 && Math.abs(angleDiff(after.pose[2],before.pose[2]))<.35) {
    const k=(when-before.pose_stamp_ms)/(after.pose_stamp_ms-before.pose_stamp_ms);
    const interpolate=(a,b)=>[a[0]+k*(b[0]-a[0]),a[1]+k*(b[1]-a[1]),a[2]+k*angleDiff(b[2],a[2])];
    let projected=interpolate(before.pose,after.pose);
    // Do not interpolate a SLAM correction as if it were wheel motion.
    if (tracking && [before,after,latest.mapping].every(row=>row.odom_stamp_ms===row.pose_stamp_ms &&
        row.odom_pose?.length===3 && row.odom_pose.every(Number.isFinite)) &&
        after.pose_stamp_ms-before.pose_stamp_ms<=110 && latest.mapping.pose_stamp_ms>=after.pose_stamp_ms &&
        distance(before.odom_pose,after.odom_pose)<.11 &&
        Math.abs(angleDiff(before.odom_pose[2],after.odom_pose[2]))<.35) {
      const rewound=transportPose(latest.mapping.pose,latest.mapping.odom_pose,
        interpolate(before.odom_pose,after.odom_pose));
      if (distance(rewound,projected)<=.06 && Math.abs(angleDiff(rewound[2],projected[2]))<=.06)
        projected=rewound;
    }
    m={...m,pose:projected};
    oldest=Math.min(oldest,before.pose_stamp_ms);
  }
  const age = routePacketAge(oldest);
  if (!Number.isFinite(age) || age < -60 || age > 460 ||
      Math.abs(m.pose_stamp_ms-when)>poseTolerance || !m.pose || !m.wheels_online || !m.id ||
      m.reset?.ticket !== latest.mapping.reset?.ticket ||
      !Array.isArray(rpm) || rpm.length!==2 || !rpm.every(Number.isFinite) || (!pivot && Math.abs(rpm[0]-rpm[1]) > 8)) {
    feed.last = null;
    return {state:'uncertain',detail:'camera/pose timing or wheel motion'};
  }
  feed.lastFrame = frame;
  // Check world coordinates before committing any identity observations.
  const mapId = latest.mapping.id;
  if (!mapId || !latest.mapping.pose || m.id>mapId || distance(m.pose,latest.mapping.pose)>.30 ||
      Math.abs(angleDiff(m.pose[2],latest.mapping.pose[2]))>.35) return {state:'uncertain',detail:'map or pose changed'};
  const range=window.botboxUwb?.read() || null;
  const detected = boxes.length;
  if (tracking && (!range || range.age>=380 || range.awaitingSample)) {
    // Continue recognizing already known companions during a radio gap.
    // Never update the wearer, emit a point or renew a frame on old range.
    const prior=feed.identities?.wearer;
    if (prior && age<380)
      associatePeople(feed,boxes,m.pose,stamp,m.reset?.ticket,{meters:prior.r},true);
    feed.last=null;
    return {state:'uwb',detail:'no fresh tag reading'};
  }
  if (range && tracking && age<380 && range.age<380 && !range.awaitingSample) {
    boxes=associatePeople(feed,boxes,m.pose,stamp,m.reset?.ticket,range,false,reid);
    if (!boxes) {
      feed.last=null;
      // ReID and geometry can check the *same* exposure while the drive
      // remains stopped. This is never a display point or a confirmed target.
      const pending=feed.appearance?.checking?.(stamp);
      const point=pending && tagPersonPoint([pending.box],m.pose,range);
      if (point && feed.identities?.wearer) {
        point.trackId=feed.identities.wearer.id;
        return {state:'ambiguous',detail:'confirming identity',stamp,oldest,
          checking:{point,number:pending.number}};
      }
      return {state:'ambiguous',detail:detected>1?detected+' competing boxes':'identity uncertain'};
    }
  } else if (range && detected>1) boxes=foregroundBoxes(boxes);
  let points;
  if (requireTag || (range && boxes.length===1)) {
    // There is one physical tag. Never place it on several people or
    // continue a Follow command on an ambiguous detection.
    if (!range || boxes.length>1) {
      feed.last=null;
      return {state:range?'ambiguous':'uwb',detail:range?detected+' competing boxes':'no tag'};
    }
    const point=tagPersonPoint(boxes,m.pose,range);
    if (point) point.exposureOffsetMs=offset;
    if (point && tracking && feed.identities?.wearer?.stamp===stamp) {
      point.trackId=feed.identities.wearer.id;
      if (feed.identities.wearer.verified) point.identityVerified=true;
    }
    if (point && tracking && Number.isFinite(range.estimateMeters)) {
      // The range predictor extrapolates only its first 150 ms. Match the
      // estimate's actual reference time to the camera clock.
      const lag=Math.max(0,range.age-150);
      const age=Math.max(-.15,Math.min(.30,(routePacketAge(when)-lag)/1000));
      const captured=Math.max(0,range.estimateMeters-(range.radialMps||0)*age);
      const aligned=tagPersonPoint(boxes,m.pose,{...range,meters:captured});
      // Filter the aiming point, but preserve the unfiltered capture
      // projection separately as a conservative limit on travel.
      point.rawXY=aligned ? [aligned.x,aligned.y] : [point.x,point.y];
      const position=Number.isFinite(range.positionMeters) ?
        Math.max(0,range.positionMeters-(range.positionMps??0)*age) : captured;
      const filtered=tagPersonPoint(boxes,m.pose,{...range,meters:position}) || aligned;
      if (filtered) {
        point.x=filtered.x; point.y=filtered.y;
        point.captureRange=captured;
      }
    }
    if (boxes.length && !point) {
      feed.last=null;
      return {state:'uncertain',detail:'box width or confidence'};
    }
    points=point?[point]:[];
    // Motor commands check the two sensor clocks independently. A new radio
    // reading cannot renew the camera timestamp or vice versa.
    if (!requireTag || localPreview)
      oldest=Math.min(oldest,Math.floor(stamp + routePacketAge(stamp) - range.age));
  } else {
    // Preserve the old display-only layer when no tag is available.
    const scan = !pivot && t.lidar?.points?.length && Math.abs(t.lidar.stamp*1000-when)<=155
      ? projectScan(t,layout,null).scan : [];
    points = cameraPeople(boxes,boxes.legs,scan,m.pose);
  }
  if (Boolean(feed.last?.points?.[0]?.uwb)!==Boolean(points[0]?.uwb) && points.length)
    feed.last=null;
  if (points[0]?.trackId!=null && feed.last?.points?.[0]?.trackId!==points[0].trackId)
    feed.last=null;
  if (!points.length && feed.last?.shown.length && stamp-feed.last.stamp < 315)
    return {state:'missed',stamp,oldest,mapId,points:[],raw:[],boxCount:boxes.length};
  feed.last = smoothPeople(feed.last,points,frame,stamp,stamp,m.reset?.ticket);
  return {
    state:boxes.length && !feed.last.shown.length ? 'uncertain' : 'ok',
    detail:!boxes.length?'empty frame':!feed.last.shown.length?'confirming bearing':detected>1?'foreground of '+detected:'one person',
    points:feed.last.shown, mapId, stamp, oldest, raw:points, boxCount:boxes.length,
    ageMs:Math.max(0,routePacketAge(oldest)-(performance.now()-started))
  };
}


// Follow uses verified positions. A lost wearer can only be approached on a
// frozen bend in a supervised session with fresh empty camera exposures.
function createPersonFollower({requestPlan, now, wallClock, readRange, allowSearch=false, requireCoverage=false}) {
  let mount, beams, masked;
  // Guard against a fresh timestamp on a one-sided packet. A count alone
  // cannot show whether the next lane or the swinging rear was observed.
  // The planner, sonar stops and full-body collision tests remain separate.
  function visibleLane(turning,entry=null) {
    const scan=current.lidar;
    const age=wallClock()-scan?.stamp*1000;
    if (!beams || !mount || !scan?.id || !(age>=0 && age<200) ||
        (scan.scan_ticket!==undefined && !scanOdom(current))) return false;
    // A front approach covers the forward sector. Turning additionally
    // needs both visible rear arcs. Never infer rays inside wheel masks.
    let run=0;
    for (let deg=-180;deg<180;deg++) {
      const i=(deg+360)%360;
      if (masked[i] || (!turning && Math.abs(deg)>70)) {run=0;continue;}
      run=beams[i] ? 0 : run+1;
      if (run>=12) return false;
    }
    if (!entry) return true;
    // Check actual sight lines to the center and flanks of the short
    // connector. A long UWB reading is not evidence of free floor.
    const direction=Math.atan2(entry[1]-mount.y,entry[0]-mount.x);
    const span=Math.hypot(entry[1]-mount.y,entry[0]-mount.x);
    if (!Number.isFinite(span) || !Number.isFinite(mount.yaw_deg)) return false;
    const middle=mount.yaw_deg-direction*180/Math.PI;
    const half=Math.ceil(Math.atan2(.28,span)*180/Math.PI);
    let gap=0;
    for (let a=Math.floor(middle-half);a<=middle+half;a++) {
      const i=(a+360)%360;
      if (masked[i]) return false;
      if (!beams[i]) { if (++gap>=6) return false; continue; }
      if (beams[i]<span-.10) return false;
      gap=0;
    }
    return true;
  }
  let frontOffset;
  // World coordinates are useful only within one continuous, verified track.
  // A trail suggests a direction. It never certifies that a lane is clear.
  const trail=[];
  let lastFix=null, bias=null;
  function forgetPath() {
    trail.length=0;
    lastFix=bias=null;
  }
  function recordPosition(point,stamp) {
    const m=current.mapping, odom=m.odom_pose, prev=lastFix;
    // A missing appearance vector is not an accepted fix. Keep only
    // the verified prefix for a brief gap. Never use it while unverified.
    if (!point.identityVerified && prev && point.trackId===prev.id &&
        odom?.length===3 && odom.every(Number.isFinite) && wallClock()-stamp<=180 &&
        Math.abs(m.odom_stamp_ms-stamp)<180 &&
        stamp>prev.stamp && stamp-prev.stamp<=220 && hasBearing(point) &&
        sameRangeSource(prev.radio,point.uwb) && freshRange(point.uwb,now()) &&
        distance(prev.xy,[point.x,point.y])<=.12+2.1*(stamp-prev.stamp)/1000) {
      prev.interrupted=true;
      return;
    }
    if (!point.identityVerified || point.trackId==null || !hasBearing(point) ||
        !freshRange(point.uwb,now()) || wallClock()-stamp>180 ||
        odom?.length!==3 || !odom.every(Number.isFinite) ||
        !(Math.abs(m.odom_stamp_ms-stamp)<180)) return forgetPath();
    const xy=[point.x,point.y];
    if (prev) {
      const dt=(stamp-prev.stamp)/1000;
      const predicted=transportPose(prev.pose,prev.odom,odom);
      const residual=distance(lastPose,predicted);
      if (dt<=0 || dt>(prev.interrupted ? .22 : .38) || prev.id!==point.trackId || !sameRangeSource(prev.radio,point.uwb) ||
          distance(prev.xy,xy)>.12+2.1*dt || residual>.06 ||
          Math.abs(angleDiff(lastPose[2]-odom[2],prev.pose[2]-prev.odom[2]))>.045) forgetPath();
    }
    const side=Math.sign(.5-point.imageX);
    const edge=lastFix && !prev.interrupted && stamp-prev.stamp<=150 && Math.abs(.5-point.imageX)>=.30 &&
      side*(prev.imageX-point.imageX)>.005 && side*angleDiff(cameraAim(point),prev.heading)>.005;
    lastFix={xy,stamp,pose:lastPose.slice(),odom:odom.slice(),id:point.trackId,radio:point.uwb,
      imageX:point.imageX,heading:cameraAim(point),edge:edge ? side : 0};
    while (trail.length && stamp-trail[0].stamp>5000) trail.shift();
    if (!trail.length || distance(xy,trail.at(-1).xy)>.075) {
      // Freeze recovery points in odometry so a map revision cannot move
      // the recorded path relative to the wheels.
      trail.push({xy,stamp,at:transportPose(odom,lastPose,[...xy,0])});
      if (trail.length>64) trail.shift();
    }
  }
  function followSpacing(point) {
    return readRange ? frontOffset + followGap.front - followGap.minStep
      : 1.50 + Math.max(0,point.radius-.35);
  }
  let intent = null, lastMode = null, settleAt = null;
  const route = createRouteController({requestPlan:q=>requestPlan({...q,...intent}), now, wallClock, directOnly:true});
  let active = false, target = null, updated = 0, deadline = 0, ticket, waitingGrid = null;
  let reason = '', current, gridId, lastTick, lastPose, segment, lastSeen, locked = false;
  let gap = null, vx = 0, vy = 0;
  let level, forward = null, dropout = null, frameStamp = 0;
  let sensorHold = null, heldForGrid = false;
  let holdingDistance = false, awaitingCamera = false;
  let outputAt = -Infinity, lastSpeed = 0, lastSteer = 0, speedRate=0;
  const stepSeconds=t=>Math.min(followResponse.maxRampStepMs,Math.max(0,t-outputAt))/1000;
  // Shape preferred speed BEFORE asking the planner. Both slew directions
  // are bounded on ordinary changes. The planner, radio, stop and wheel
  // limits may always demand a sharper reduction than this comfort profile.
  function speedRequest(desired,dt,scale=1) {
    const delta=desired-lastSpeed, direction=Math.sign(delta);
    const rateLimit=direction>0 ? followResponse.forwardRise*scale : 1.65;
    const rate=Math.min(rateLimit,Math.max(0,direction*speedRate)+16*dt);
    return lastSpeed+direction*Math.min(Math.abs(delta),rate*dt);
  }
  let bearingRate=0, motionHold=null, lastRange=null, tagBrake=null, pivotReceipt=null;
  const hasBearing=p=>p?.uwb && Number.isFinite(p.imageX) && Number.isFinite(p.imageYaw);
  const freshRange=(r,t)=>r && [r.age,r.at,r.meters,r.near,r.latest].every(Number.isFinite) &&
    !r.awaitingSample && r.age>=0 && r.age<380 && t-r.at<380 && r.at<=t+1;
  const sameRangeSource=(a,b)=>a && b && a.epoch===b.epoch && a.link===b.link &&
    a.spacing===b.spacing && a.height===b.height;
  // Feed-forward shapes a fresh, authorized command only. The gap, planner
  // and drive limits remain independent of this short observation history.
  const samples=[];
  let mediumMps=0, trailTurnRate=0, wearerMps=null, wearerYawRate=null, steeringLead=0;
  function clearVelocity() {
    samples.length=0;
    wearerMps=wearerYawRate=null;
    steeringLead=0;
  }
  function observeVelocity(point, stamp) {
    const m=current.mapping, odom=m.odom_pose, at=m.odom_stamp_ms;
    if (!readRange || !hasBearing(point) || !point.identityVerified || point.trackId==null ||
        !mediumMps || !Array.isArray(odom) || odom.length!==3 || !odom.every(Number.isFinite) ||
        !Number.isFinite(at) || Math.abs(at-stamp)>150 || wallClock()-stamp>150 ||
        !freshRange(point.uwb,now()) || point.uwb.age>150) return clearVelocity();
    const previous=samples.at(-1);
    if (previous && (stamp-previous.stamp>150 || at<previous.at || previous.track!==point.trackId ||
        !sameRangeSource(previous.radio,point.uwb) || dropout || motionHold)) clearVelocity();
    // Use a common odometry frame. A SLAM rotation of the map must not look
    // like a person suddenly crossing the camera or walking away.
    const heading=odom[2]+angleDiff(cameraAim(point),lastPose[2]);
    samples.push({track:point.trackId,stamp,at,odom,heading,radio:point.uwb});
    while (stamp-samples[0].stamp>250) samples.shift();
    const first=samples[0], mid=samples[Math.floor(samples.length/2)];
    wearerMps=wearerYawRate=null;
    if (samples.length<3 || stamp-first.stamp<100 || at-first.at<75) return;
    const dt=(at-first.at)/1000;
    const dx=odom[0]-first.odom[0], dy=odom[1]-first.odom[1];
    if (Math.hypot(dx,dy)>mediumMps*dt+.01) return;
    // Both halves must show movement in the same direction before a
    // lateral trend can add steering. Reject a reversal on the latest ray.
    const a=angleDiff(mid.heading,first.heading), b=angleDiff(heading,mid.heading);
    const rate=(a+b)*1000/(stamp-first.stamp);
    const meters=point.uwb.positionMeters ?? point.uwb.meters;
    if (!Number.isFinite(meters) || meters<.95) return;
    wearerYawRate=a*b>0 && b*angleDiff(heading,samples.at(-2).heading)>0 &&
      Math.abs(rate)*meters<=2 ? rate : 0;
    // UWB gives relative radial speed. Add the robot's own advance, and
    // project the radial and transverse components onto its forward axis.
    const radial=point.uwb.positionMps;
    if (!Number.isFinite(radial) || point.uwb.at<=first.radio.at ||
        point.uwb.block===first.radio.block || point.uwb.approachScale<1) return;
    const forward=(dx*Math.cos(odom[2])+dy*Math.sin(odom[2]))/dt;
    const angle=angleDiff(Math.atan2(point.y-lastPose[1],point.x-lastPose[0]),lastPose[2]);
    wearerMps=forward+radial*Math.cos(angle)-meters*wearerYawRate*Math.sin(angle);
  }
  const observationAge=()=>target ? Math.max(0,wallClock()-lastSeen) : null;
  // A bounded estimate for aiming and display, never a new observation.
  // Pose at exposure determines the ray. Only extrapolate a fraction of
  // a second and never increase the authorized approach distance from it.
  function predictedTarget() {
    if (!hasBearing(target)) return target;
    const age=observationAge(), radio=target.uwb;
    const dt=Math.min(.15,(age+(target.exposureOffsetMs??33))/1000);
    const lead=Math.max(-.20,Math.min(.20,bearingRate*dt));
    const dx=target.x-lastPose[0], dy=target.y-lastPose[1];
    const bearing=Math.atan2(dy,dx)+lead;
    const r=Math.max(0,Math.hypot(dx,dy)+(radio.positionMps??radio.radialMps??0)*dt);
    return {...target,x:lastPose[0]+r*Math.cos(bearing),y:lastPose[1]+r*Math.sin(bearing),
      lead, observedAt:lastSeen, predictionMs:Math.round(1000*dt),
      uncertaintyM:Math.hypot(radio.uncertaintyM||0,.04*r,.5*age/1000)};
  }
  // Brake without forgetting a continuously observed person. Never reuse
  // the revoked plan or launch on a radio-only update after this hold.
  function inhibit(message,coverage=false) {
    clearVelocity();
    cancelSearch(message);
    forgetPath();
    if (!motionHold) route.stop(message);
    motionHold={stamp:lastSeen,message,coverage};
    forward=dropout=segment=intent=null;
    holdingDistance=awaitingCamera=false;
    reason=message;
    return [0,0];
  }
  function dispatch(v,w,at,until,brakeReason) {
    route.confirmFollowOutput(v,w,at,until);
    pivotReceipt=!v && w && until>now() ? {w,at,until} : null;
    if ((v || w) && until>now()) {
      if (v!==lastSpeed) speedRate=0;
      lastSpeed=v;
      lastSteer=w;
      if (forward) forward.speed=Math.min(forward.speed,v);
      return;
    }
    if (search) {
      if ((v || w) && until>at && now()-until<=50) {
        awaitRefresh(search);
        // Back-to-back ticks have no idle interval. Preserve only ramp
        // history, never permission. Any zero output resets it below.
        if (until===now()) return;
      }
      else cancelSearch((v || w) ? 'Search stopped · command expired' :
        brakeReason || 'Search stopped · drive command rejected');
    }
    // Never coast on a rejected proposal. A fresh observation is needed
    // if the hold happened during a detection gap.
    if (dropout) awaitingCamera=true;
    dropout=forward=null;
    lastSpeed=lastSteer=speedRate=0;
  }
  function filteredCommand() {
    heldForGrid = false;
    let result = command();
    if (requireCoverage && (result?.[0] || result?.[1]) && !visibleLane(!!result[1])) {
      const label=result[1]?'Turn paused · incomplete LiDAR coverage':'Path paused · incomplete LiDAR coverage';
      if (search) {
        cancelSearch(label);
        result=[0,0];
      } else result=inhibit(label,true);
    }
    const tick = now();
    const dt = stepSeconds(tick);
    outputAt = tick;
    if (!readRange || !result || (!result[0] && !result[1])) {
      if (readRange) route.pauseFollowMotion();
      lastSpeed = lastSteer = speedRate = 0;
      return result;
    }
    // Limit acceleration, including recovery from a dropped frame. Apply
    // all reductions and clearance limits immediately. Never keep an old
    // steering direction through a zero, reversal or missing detection.
    const [v,w] = result;
    const same = Math.sign(lastSteer) === Math.sign(w);
    // A clear off-center target gets full steering in one control tick.
    // Small changes near center ramp more gently to avoid hunting.
    const rise = Math.abs(w) >= followResponse.fastSteer ? followResponse.fastRise : followResponse.fineRise;
    lastSteer = Math.sign(w)*Math.min(Math.abs(w),(same ? Math.abs(lastSteer) : 0)+rise*dt);
    const applied=Math.min(v,lastSpeed+followResponse.forwardRise*(lastRange?.approachScale??1)*dt);
    speedRate=dt && !dropout ? (applied-lastSpeed)/dt : 0;
    lastSpeed=applied;
    if (forward) forward.speed = lastSpeed;
    route.followOutput(lastSpeed,lastSteer);
    return [lastSpeed,lastSteer];
  }
  function stop(message = 'Following stopped') {
    clearVelocity();
    cancelSearch();
    forgetPath();
    route.stop(message);
    active = false;
    holdingDistance = awaitingCamera = false;
    forward = dropout = gap = intent = sensorHold = null;
    vx = vy = bearingRate = 0;
    motionHold=lastRange=tagBrake=pivotReceipt=null;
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
    if (readRange) {
      frontOffset = Math.max(...geometry.footprint.map(p=>p[0]));
      if (!Number.isFinite(frontOffset) || frontOffset<=0) throw Error('Invalid robot footprint');
      mediumMps=Number.isFinite(geometry.wheel_radius_m) && geometry.wheel_radius_m>0 ?
        Math.PI*2*geometry.wheel_radius_m*followResponse.mediumRPM/60 : 0;
      const track=geometry.wheel_track_m;
      trailTurnRate=Number.isFinite(track) && track>0 ?
        2*mediumMps*followResponse.turnGain*followResponse.trailYaw/track : 0;
    }
    level = data.drive.level;
    mount=geometry.lidar;
    if ((requireCoverage || allowSearch) && mount) {
      beams=new Float32Array(360);
      masked=Array.from(beams,(_,a)=>mount.wheel_masks_deg.some(([lo,hi])=>lo<=a && a<=hi));
    }
    forgetPath();
    route.beginFollowSession();
    motionHold=lastRange=tagBrake=pivotReceipt=null;
    bearingRate=0;
    target = segment = null;
    ticket = m.reset?.ticket;
    lastPose = m.pose;
    updated = lastTick = now();
    recoveryCause=null;
    lastSeen = 0;
    lastMode = settleAt = null;
    waitingGrid = null;
    gridId = id;
    deadline = frameStamp = 0;
    locked = false;
    heldForGrid = false;
    outputAt = lastTick;
    speedRate=0;
    lastSpeed = lastSteer = 0;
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
    route.update(data, geometry, beams?.fill(0));
  }
  function setGrid(id) {
    if (!active || !current) return;
    if (!id || id < gridId) return stop('Position lost');
    if (id !== current.mapping.id) waitingGrid ??= now();
    else waitingGrid = null;
    gridId = id;
    route.setGridId(id);
  }
  // Only a coherent bend, not straight-line loss, a stationary wearer,
  // or a lateral pass in front of the robot, can authorize trail recovery.
  // Require an approach leg followed by an independently measured departure.
  function recordedBend() {
    const ref=lastFix;
    if (!ref || ref.radio.age>=140 || !ref.radio.epoch ||
        Math.min(ref.radio.near,ref.radio.latest,ref.radio.meters)<frontOffset+followGap.front+.15)
      return null;
    if (!(mediumMps>0 && trailTurnRate>0)) return null;
    const rows=trail; // The complete retained track, already bounded by age and identity.
    if (rows.length<6 || ref.stamp-rows.at(-1).stamp>250 ||
        ref.stamp-rows[0].stamp<400) return null;
    const points=rows.map(p=>p.at.slice(0,2));
    const end=transportPose(ref.odom,ref.pose,[...ref.xy,0]).slice(0,2);
    points[points.length-1]=end;
    // Drop points already passed. Keep the rest in capture order, never
    // choose a later point just because it would shorten the route.
    const origin=ref.odom, angle=(a,b)=>Math.atan2(b[1]-a[1],b[0]-a[0]);
    while (points.length && (distance(origin,points[0])<.28 ||
        Math.abs(angleDiff(angle(origin,points[0]),origin[2]))>1.1)) points.shift();
    if (points.length<6) return null;
    for (let i=1;i<points.length;i++) {
      if (distance(points[i-1],points[i])>.28) return null;
    }
    const first=points[0];
    for (let i=3;i<points.length-2;i++) {
      const bend=points[i], incoming=angle(first,bend), outgoing=angle(bend,end);
      const turn=angleDiff(outgoing,incoming);
      if (Math.abs(turn)<.55 || Math.abs(turn)>1.95 ||
          Math.abs(angleDiff(incoming,angle(origin,first)))>.45 ||
          distance(first,bend)<.30 || distance(bend,end)<.25 ||
          distance(end,first)<.45) continue;
      // Reject loops, a single errant fix and paths that double back.
      const follows=(from,to,heading)=>{
        let far=0;
        for (let j=from+1;j<=to;j++) {
          const length=distance(points[from],points[j]);
          const delta=angleDiff(angle(points[from],points[j]),heading);
          const along=length*Math.cos(delta);
          if (along<far-.06 || Math.abs(length*Math.sin(delta))>.14) return false;
          far=Math.max(far,along);
        }
        return true;
      };
      if (!follows(0,i,incoming) || !follows(i,points.length-1,outgoing)) continue;
      // Freeze the budget once. Include the approach to the first fix,
      // then every measured segment. Use fitted leg headings for yaw so
      // jitter between adjacent samples cannot buy more search time.
      const lengths=points.map((p,j)=>distance(p,j ? points[j-1] : origin));
      const meters=lengths.reduce((s,d)=>s+d,0);
      // Bound the unwalked connector separately from the recorded walk.
      // Allow the normal front gap plus at most one additional gap backed
      // by observed wearer displacement. Never let distant detections
      // create a long drive toward the beginning of a short trail.
      const gapMeters=frontOffset+followGap.front;
      const bridge=gapMeters+Math.min(gapMeters,distance(first,bend)+distance(bend,end));
      if (!visibleLane(true)) {
        recoveryCause='Paused · incomplete LiDAR coverage';
        return null;
      }
      const scanPose=scanOdom(current) || current.mapping.odom_pose;
      if (lengths[0]>bridge || scanPose?.length!==3 || !scanPose.every(Number.isFinite) ||
          !visibleLane(false,transportPose([0,0,0],scanPose,[...first,0]))) {
        recoveryCause='Paused · no verified approach to trail';
        return null;
      }
      const approach=angle(origin,first);
      const yaw=Math.abs(angleDiff(approach,origin[2]))+
        Math.abs(angleDiff(incoming,approach))+Math.abs(turn);
      const driveSeconds=meters/(mediumMps*followResponse.trailSpeed);
      const turnSeconds=yaw/trailTurnRate;
      // Reserve settling and 35% for acceleration and steering corrections.
      // The independent drive watchdog still checks every commanded step.
      const budgetMs=Math.ceil(700+1350*(driveSeconds+turnSeconds));
      if (!Number.isSafeInteger(budgetMs)) return null;
      return {points,index:0,dir:Math.sign(turn),ref,travel:0,rotation:0,
        lengths,meters,yaw,budgetMs,passed:0,best:0};
    }
    return null;
  }
  // A verified edge exit without a bend still gets only one in-place
  // look. Neither type of search renews the target or survives an outage.
  let search=null, recoveryCause=null;
  // Do not extend a grant. A successful, expired receipt can leave the
  // trail pending, but only new evidence can authorize another step.
  function awaitRefresh(a) {
    a.refresh ??= {since:now(),stamp:a.stamp,scan:current.lidar.id,radio:lastRange.at};
    a.scan=null;
    route.pauseFollowMotion();
    reason='Paused · refreshing search sensors';
  }
  function cancelSearch(message) {
    if (!search) return;
    search=null;
    route.stop('Waiting for person');
    intent=segment=lastMode=settleAt=null;
    reason=recoveryCause=message || 'Paused · looking for person';
  }
  function emptyExposure(stamp) {
    if (!allowSearch || !readRange || level!==1) return false;
    if (!search) {
      if (!locked || gap || dropout || sensorHold || motionHold || waitingGrid!==null ||
          !lastFix || lastFix.stamp!==lastSeen || stamp-lastSeen>110 ||
          observationAge()>=150 || wallClock()-stamp>=100) return false;
      const path=recordedBend(), dir=path?.dir || lastFix.edge;
      if (recoveryCause) { miss(); return true; }
      if (!dir) return false;
      miss('ambiguous');
      const since=now();
      search={dir,path,stamp,frames:1,first:wallClock(),since,end:since+(path?.budgetMs??1450)};
    } else if (stamp-search.stamp>110 || wallClock()-stamp>=100) cancelSearch('Search stopped · camera delayed');
    else {
      search.frames++;
      search.stamp=stamp;
    }
    return true;
  }
  function searchCommand(t,radio) {
    const a=search, m=current.mapping, d=current.drive, scan=current.lidar, clock=wallClock();
    const brake=msg=>{cancelSearch(msg);return [0,0];};
    const times=[m.pose_stamp_ms,m.odom_stamp_ms,m.pose_received_ms,scan.stamp*1000,d.rpm_stamp_ms];
    const odom=m.odom_pose;
    if (t>=a.end) return brake('Search stopped · deadline reached');
    if (clock-a.stamp>=120 || clock<a.stamp) return brake('Search stopped · camera delayed');
    if (!sameRangeSource(target.uwb,radio) || radio.age>=140) return brake('Search stopped · tag unavailable');
    if (Math.min(radio.near,radio.latest,radio.meters)<1) return brake('Search stopped · tag too close');
    if (!times.every(x=>Number.isFinite(x) && clock>=x && clock-x<200) ||
        odom?.length!==3 || !odom.every(Number.isFinite)) return brake('Search stopped · stale sensors');
    if (!a.pose) {
      if ((a.path || a.sweep) && t-a.since>700) return brake('Search stopped · wheels or sensors not settled');
      reason='Waiting for wheels to stop';
      if (a.frames<3 || t-a.since<220 || Math.min(...times)<=a.first ||
          d.rpm.some(n=>n!==0)) return [0,0];
      a.pose=lastPose.slice();
      a.odom=odom.slice();
      if (a.sweep && !a.sweep.pose) {
        a.sweep.pose=a.pose;
        a.sweep.odom=a.odom;
      }
      if (!a.path && !a.sweep) a.end=Math.min(a.end,t+900);
    }
    a.lease=Math.min(75,a.end-t,120-(clock-a.stamp),140-radio.age,200-(clock-Math.min(...times)));
    if (a.refresh && t-a.refresh.since>120) return brake('Search stopped · refresh timed out');
    if (Math.floor(a.lease)<=12 || (a.refresh && a.stamp===a.refresh.stamp &&
        scan.id===a.refresh.scan && radio.at===a.refresh.radio)) {
      awaitRefresh(a);
      return [0,0];
    }
    a.refresh=null;
    if (a.path) return traceBend(a,odom,radio,brake);
    let dir=a.dir, demand=.18;
    if (a.sweep?.spin) {
      // One complete revolution after the quick sweep has returned to
      // center. Count signed increments, since both pose streams can wrap
      // at +/-pi. Never convert a reversal into additional forward progress.
      const sweep=a.sweep, spin=sweep.spin;
      const step=dir*angleDiff(odom[2],spin.odomYaw??a.odom[2]);
      const mappedStep=dir*angleDiff(lastPose[2],spin.mapYaw??a.pose[2]);
      spin.odomYaw=odom[2];
      spin.mapYaw=lastPose[2];
      spin.angle+=step;
      spin.mapped+=mappedStep;
      const progress=Math.max(spin.angle,spin.mapped);
      if (!Number.isFinite(progress) || distance(odom,sweep.odom)>.03 ||
          distance(lastPose,sweep.pose)>.03 || Math.abs(spin.angle-spin.mapped)>.075 ||
          Math.max(Math.abs(step),Math.abs(mappedStep))>.12 ||
          spin.angle<spin.peak-.035) return brake('Search stopped · rotation mismatch');
      spin.peak=Math.max(spin.peak,spin.angle);
      const left=2*Math.PI-progress;
      // Stop on the first estimate to complete the turn. No second
      // attempt until the wearer has been verified again on a new path.
      if (left<=.01) return brake('Search complete · watching for wearer');
      demand=left;
    } else if (a.sweep) {
      const sweep=a.sweep, goal=sweep.goals[sweep.index];
      const yaw=a.dir*angleDiff(odom[2],sweep.odom[2]);
      const mapped=a.dir*angleDiff(lastPose[2],sweep.pose[2]);
      const sign=sweep.index===1 ? -1 : 1;
      dir*=sign;
      if (distance(odom,sweep.odom)>.03 || distance(lastPose,sweep.pose)>.03 ||
          Math.abs(yaw-mapped)>.075 || Math.max(Math.abs(yaw),Math.abs(mapped))>.47 ||
          dir*angleDiff(odom[2],a.odom[2])<-.035) return brake('Search stopped · sweep mismatch');
      if (sign*(goal-yaw)<=.015 || sign*(goal-mapped)<=.015) {
        if (++sweep.index===sweep.goals.length) {
          // The only entry to a full search is a completed quick look.
          // Start a single fixed deadline, including the brake below.
          sweep.spin={angle:0,mapped:0,peak:0};
          const spinRate=trailTurnRate*followTurnMax/followResponse.trailYaw;
          a.end=t+700+Math.ceil(1250*2*Math.PI/spinRate);
        }
        // Never reverse a motor command until fresh wheel feedback shows
        // a complete stop and a new unrestricted pivot has been granted.
        route.stop('Settling search turn');
        segment=intent=null;
        a.pose=null;
        a.first=clock;
        a.since=t;
        reason='Checking last sighting';
        return [0,0];
      }
    } else for (const [p,ref] of [[lastPose,a.pose],[odom,a.odom]]) {
      const yaw=dir*angleDiff(p[2],ref[2]);
      if (distance(p,ref)>.03 || yaw<-.035 || yaw>=.20) return brake('Search stopped · short look limit');
    }
    intent={search:true,fullSearch:!!a.sweep?.spin,tag:true,tracking:false,advance:0,allowApproach:false,
      error:dir*demand,aim:dir,observedError:dir*demand,turnCap:0};
    if (!segment) {
      segment=lastPose.slice(0,2);
      route.start({goals:[segment],level});
    } else if (a.scan!==scan.id) route.retarget(segment);
    a.scan=scan.id;
    const out=route.command(intent);
    if (!out || !route.status().running) return stop(route.status().reason || 'Search stopped');
    const pivotLimit=intent.fullSearch ? followTurnMax : followResponse.trailYaw;
    if (out[0] || !(out[1]*dir<0) || Math.abs(out[1])>pivotLimit) return brake('Turn blocked · no pivot clearance');
    reason=a.sweep?.spin?'Searching 360° for wearer':'Looking toward last sighting';
    return out;
  }
  function traceBend(a,odom,radio,brake) {
    const path=a.path, {points,ref}=path;
    const predicted=transportPose(ref.pose,ref.odom,odom);
    const prior=path.prior || ref.odom;
    path.travel+=distance(odom,prior);
    path.rotation+=Math.abs(angleDiff(odom[2],prior[2]));
    path.prior=odom.slice();
    const separation=Math.min(radio.near,radio.latest,radio.meters);
    if (path.rotation>path.yaw*1.35+.30 || path.travel>path.meters+.18 ||
        distance(lastPose,predicted)>.075 ||
        Math.abs(angleDiff(lastPose[2],predicted[2]))>.075) return brake('Trail stopped · pose or travel mismatch');
    if (separation<frontOffset+followGap.front+.08) return brake('Trail stopped · tag too close');
    const last=points.length-1;
    // Advance monotonically through nearby fixes. Look ahead a short
    // distance along the polyline without jumping across a bend.
    while (path.index<last && distance(odom,points[path.index])<.14) {
      path.passed+=path.lengths[path.index++];
    }
    const reached=path.index===last && distance(odom,points[last])<.12;
    if (reached) {
      // Only arrival, never a timeout or exhausted travel budget, starts
      // the stationary search. No forward target exists past this point.
      route.stop('Reached end of trail');
      segment=intent=null;
      a.path=a.pose=null;
      a.first=wallClock();
      a.since=now();
      a.sweep={goals:[.40,-.40,0],index:0};
      // Four half-widths of rotation including return, plus brake time.
      a.end=a.since+Math.ceil(3*700+1350*1.60/trailTurnRate);
      reason='Checking last sighting';
      return [0,0];
    }
    const from=path.index ? points[path.index-1] : a.odom;
    const point=points[path.index];
    const heading=Math.atan2(point[1]-from[1],point[0]-from[0]);
    const cross=(odom[1]-from[1])*Math.cos(heading)-(odom[0]-from[0])*Math.sin(heading);
    // Wheel movement alone is insufficient. A growing discrepancy between
    // distance rolled and progress down this particular leg ends recovery.
    const progress=path.passed+path.lengths[path.index]-distance(odom,point);
    path.best=Math.max(path.best,progress);
    if (Math.abs(cross)>.18 || path.best-progress>.12 || path.travel-path.best>.18)
      return brake('Trail stopped · off course');
    let next=path.index, length=distance(odom,point);
    while (next<last && length+distance(points[next],points[next+1])<=.29) {
      length+=distance(points[next],points[next+1]);
      next++;
    }
    // The first fix may be farther away than the local occupancy crop.
    // Check a rolling corridor with the same lookahead as ordinary Follow.
    const goal=transportPose(lastPose,odom,[...points[next],0]).slice(0,2);
    const span=distance(lastPose,goal);
    if (span>.85) for (let j=0;j<2;j++) goal[j]=lastPose[j]+(goal[j]-lastPose[j])*.85/span;
    const error=angleDiff(Math.atan2(goal[1]-lastPose[1],goal[0]-lastPose[0]),lastPose[2]);
    if (!Number.isFinite(error) || Math.abs(error)>1.75) return brake('Trail stopped · heading mismatch');
    const aim=Math.abs(error)>.035?Math.sign(error):0;
    intent={trailGoal:goal,aim,error,observedError:error,tracking:true,tag:true,
      advance:followResponse.trailSpeed,allowApproach:true};
    // Recheck the current scan, remembered obstacles and current map for
    // every command, including when only the pose has changed.
    segment=goal;
    if (!route.status().running) route.start({goals:[goal],level});
    else route.retarget(goal);
    const out=route.command(intent);
    if (!out || !route.status().running) return stop(route.status().reason || 'Trail stopped');
    if (!out[0] && !out[1]) return brake('Path blocked · no clear trail step');
    reason='Following last seen path';
    return out;
  }
  // Waiting preserves the operator's Follow session, never a motion plan.
  function miss(expired=false) {
    clearVelocity();
    cancelSearch(expired==='ambiguous' ? 'Paused · confirming identity' : 'Search stopped · observation interrupted');
    forgetPath();
    if (!active || !locked || sensorHold) return;
    if (!gap) {
      gap = {until:Math.min(dropout?.start ?? now(),deadline)+1000, candidate:null,
        parked:expired===true && holdingDistance && !!readRange && !segment && current.drive.rpm.every(n=>n===0)};
      route.stop('Waiting for person');
      forward = dropout = segment = intent = null;
    }
    holdingDistance = awaitingCamera = false;
    if (expired!==true) gap.parked = false;
    if (expired==='ambiguous') gap.ambiguous=true;
    gap.candidate = null;
    gap.checkingBearing=false;
    reason = recoveryCause || (gap.ambiguous ? 'Paused · confirming identity' : 'Paused · looking for person');
  }
  // Bridge a brief missing detection inside the last approved approach.
  // No new target, timestamp, or steering command comes from a missed frame.
  function coast(emptyStamp) {
    clearVelocity();
    cancelSearch('Search stopped · camera interrupted');
    forgetPath();
    if (route.status().detour) return miss();
    const t = now();
    // Only a single explicit empty exposure can bridge an acknowledged
    // in-place turn. An ambiguous identity, a stalled camera or another
    // miss must brake. Nothing here refreshes the observation or lease.
    if (readRange && active && locked && !gap && !motionHold && !sensorHold && !dropout &&
        target?.identityVerified && target.trackId!=null && emptyStamp>lastSeen &&
        emptyStamp-lastSeen<=70 && observationAge()<100 && pivotReceipt?.until>t &&
        lastMode==='pivot' && !lastSpeed && lastSteer && !intent?.advance &&
        segment && waitingGrid===null && route.status().maneuver==='track') {
      dropout={pivot:true,start:t,pose:lastPose.slice(),id:gridId,steer:lastSteer,
        until:Math.min(deadline,pivotReceipt.until,t+70,t+150-observationAge())};
      return;
    }
    // A deliberate standstill has no forward command to coast. Stay at
    // zero and retain the confirmed association until its original expiry.
    if (active && locked && gap?.parked && t<gap.parkedUntil && !sensorHold &&
        current.drive.rpm.every(n=>n===0)) return;
    if (active && locked && holdingDistance && readRange && !gap && !sensorHold &&
        t < deadline && !segment && current.drive.rpm.every(n=>n===0)) {
      awaitingCamera = true;
      return;
    }
    if (readRange && active && locked && !gap && !sensorHold && t<deadline &&
        (!forward || intent?.advance<.45)) {
      return inhibit('Paused · waiting for camera');
    }
    if (!active || !locked || sensorHold || gap || !forward || t >= deadline ||
        forward.stamp !== lastSeen || t-forward.at > 220 || waitingGrid !== null ||
        !(intent?.advance >= .45) || !['track','forward'].includes(route.status().maneuver))
      return miss();
    dropout ??= {start:t,pose:lastPose.slice(),frames:0};
    // Camera frame rate varies. Bound a tag-backed gap by elapsed time,
    // the original observation expiry and measured travel, not frame count.
    dropout.frames++;
    if (readRange ? t-dropout.start>=followResponse.gapMs : dropout.frames>2) return miss();
    reason = 'Following · last position';
  }
  function observe(points, stamp, oldest, allPoints, boxCount, checking=0) {
    if (!active || sensorHold) return;
    if ((checking || gap?.candidate?.checking) && (waitingGrid!==null || route.sensingIssue()))
      return miss('ambiguous');
    if (checking) {
      // Only a locked, tagged track may accumulate provisional evidence.
      // First revoke any motion plan. A new sequence starts from zero.
      if (!locked || !readRange || !target?.trackId || ![1,2].includes(checking))
        return miss('ambiguous');
      if (checking===1 || gap?.candidate?.checking!==1) miss('ambiguous');
    }
    const t = now(), age = wallClock()-oldest;
    if (locked && !gap && (t >= deadline || stamp-lastSeen > 420 || wallClock()-lastSeen > 450)) miss(true);
    const valid = p => p && [p.x,p.y,p.radius].every(Number.isFinite) && p.radius > 0;
    if (!Number.isSafeInteger(stamp) || !Number.isFinite(oldest) || oldest > stamp ||
        !Number.isFinite(age) || age < -50 || age >= 380 || stamp <= frameStamp ||
        !Array.isArray(points) || !points.every(valid) ||
        (allPoints && (!Array.isArray(allPoints) || !allPoints.every(valid)))) return miss();
    frameStamp = stamp;
    const raw = allPoints || points;
    if (readRange && (boxCount>1 || raw.length>1 || points.length>1)) return miss('ambiguous');
    if (readRange) {
      const radio=readRange();
      if (!freshRange(radio,t) || [...points,...raw].some(p=>!sameRangeSource(p.uwb,radio))) return miss();
      if (locked && !gap && !sameRangeSource(target.uwb,radio)) return miss();
      if (locked && target.trackId!=null && [...points,...raw].some(p=>p.trackId!==target.trackId))
        return miss('ambiguous');
    }
    boxCount ??= raw.length;
    if (!points.length && !raw.length && !boxCount) {
      if (emptyExposure(stamp)) return;
      return coast(stamp);
    }
    cancelSearch('Paused · confirming identity');
    recoveryCause=null;
    const dist = trackDistance;
    const dt = (stamp-lastSeen)/1000;
    let p;
    if (gap) {
      // A pivot can brake before miss() runs. Measure the gap from the
      // last accepted exposure, including those intervening empty frames.
      const nearbyOnly = t <= gap.until && (!hasBearing(target) || dt <= 1);
      const horizon = Math.min(dt,.65);
      const expected = hasBearing(target) ? {...target,imageYaw:target.imageYaw+
        Math.max(-.60,Math.min(.60,bearingRate*horizon))} :
        {x:target.x+vx*horizon,y:target.y+vy*horizon};
      const nearby = q => {
        if (hasBearing(expected)) {
          // After a long absence the old bearing no longer predicts where
          // the wearer can be. Only a fresh multi-frame appearance match to
          // the original wearer may widen that gate. Still require the usual
          // three coherent post-gap measurements and a fresh plan below.
          if (readRange && !nearbyOnly && dt>1 && hasBearing(q) && q.identityVerified &&
              target.trackId!=null && q.trackId===target.trackId) return true;
          if (!hasBearing(q)) return false;
          const residual=Math.abs(angleDiff(cameraAim(q),cameraAim(expected)));
          const errorM=dist(q,expected), traveled=dist(q,target);
          const plausible=errorM<=.26+dt*1.9 && traveled<=.22+dt*2.05;
          const ordinary=residual<=(gap.ambiguous ? .32 : .55) &&
            errorM<(gap.ambiguous ? .65 : 1.4);
          if (ordinary) return !nearbyOnly || plausible;
          // At short range a small sideways step spans a large angle.
          // Widen only AFTER repeated appearance evidence on the original
          // track. Require a physically reachable bearing from both the
          // last measurement and its prediction. No provisional point,
          // alternate identity or stale radio can open this wider region.
          if (checking || !nearbyOnly || !plausible || !q.identityVerified ||
              !readRange || !target.trackId || q.trackId!==target.trackId ||
              !sameRangeSource(q.uwb,target.uwb)) return false;
          const radius=Math.max(.95,Math.min(q.uwb.meters,target.uwb.meters));
          const travelAngle=Math.atan2(.15+1.9*dt,radius);
          return residual<=travelAngle &&
            Math.abs(angleDiff(cameraAim(q),cameraAim(target)))<=travelAngle;
        }
        if (!nearbyOnly) return !gap.ambiguous || dist(q,expected)<.65;
        return dist(q,expected) <= Math.min(.95,.26+dt*.94) &&
          dist(q,target) <= Math.min(1.45,.22+dt*1.6);
      };
      const candidates = raw.filter(nearby);
      if (candidates.length !== 1 || (!nearbyOnly && boxCount !== 1)) {
        miss();
        if (!checking && raw.length===1 && raw[0].identityVerified &&
            target.trackId && raw[0].trackId===target.trackId) {
          gap.checkingBearing=true;
          reason='Paused · checking new bearing';
        }
        return;
      }
      const q = candidates[0];
      if (raw.some(other=>other !== q && dist(q,other)<.90)) return miss();
      gap.checkingBearing=!!q.identityVerified && !checking;
      let prev = gap.candidate;
      // Never widen the reacquisition gate with an unverified point. After
      // long absences, link changes and inconsistent evidence, keep the
      // original independent three-frame check on the newly matched person.
      if (checking && (!nearbyOnly || !hasBearing(q) || q.trackId!==target.trackId ||
          !sameRangeSource(q.uwb,target.uwb) || motionHold)) return miss('ambiguous');
      if (prev?.checking && (!nearbyOnly || prev.checking!==(checking || 3)-1 ||
          (!checking && !q.identityVerified) || prev.q.trackId!==q.trackId ||
          !freshRange(prev.q.uwb,t) || motionHold)) prev=null;
      const delta = stamp-(prev?.stamp ?? 0);
      const count = prev && delta <= 400 && (!readRange || sameRangeSource(prev.q.uwb,q.uwb)) &&
        dist(prev.q,q) <= .16+(readRange ? .0019 : .0016)*delta ? prev.count+1 : 1;
      gap.candidate = {q,stamp,count,checking,nearby:nearbyOnly || (count>1 && prev.nearby)};
      if (checking) {
        reason='Paused · confirming identity';
        return;
      }
      reason = 'Paused · confirming person';
      if (count < (gap.candidate.nearby && !gap.ambiguous ? 2 : 3)) {
        // A fresh, already paired camera bearing and a live tag can
        // independently confirm a stationary hold. Keep the motion lock
        // until a second post-gap observation and a new path check.
        if (gap.parked && nearbyOnly && dt<.47 && points.length===1 && raw.length===1 &&
            boxCount===1 && q.uwb?.epoch===target.uwb?.epoch &&
            current.drive.rpm.every(n=>n===0) && dist(target,q)<.15 &&
            dist(points[0],q)<.10 && Math.abs(q.uwb.meters-target.uwb.meters)<.10 &&
            q.uwb.meters >= .95 && q.uwb.meters < followSpacing(q)+followStartStep &&
            Math.abs(angleDiff(cameraAim(q),lastPose[2]))<=.057) {
          reason = 'Holding distance';
          gap.parkedUntil = t + Math.min(380,460-Math.max(age,0));
        }
        return;
      }
      // The normal display smoother discards ambiguous frames. Its tagged
      // confirmation rule requires two distinct, consistent observations.
      // Three consecutive checked exposures already satisfy a tighter bound
      // above. Only the current verified point can enter the motion planner.
      const joint = !points.length && prev?.checking===2 && count===3 &&
        q.identityVerified && delta>0 && delta<=380 && nearbyOnly;
      const matches = (joint ? [q] : points).filter(other=>dist(q,other)<.23 && nearby(other));
      if (matches.length !== 1) return miss();
      p = matches[0];
      gap = null;
      vx = vy = bearingRate = 0;
    } else {
      if (!points.length) return miss();
      const candidates = locked ? points.filter(q => dist(target,q) <= .15+(hasBearing(q)?1.9:1.6)*dt) : [points[0]];
      if (candidates.length !== 1) return miss();
      p = candidates[0];
      if (points.some(q => q !== p && dist(p,q)<.90) ||
          raw.filter(q => dist(p,q)<.80).length>1 ||
          (dropout && (boxCount !== 1 || raw.length !== 1 || dist(p,raw[0]) >= .23))) return miss();
      if (locked && dt >= .07) {
        vx = .55*vx+.45*(p.x-target.x)/dt;
        vy = .55*vy+.45*(p.y-target.y)/dt;
      }
      if (locked && hasBearing(p) && hasBearing(target) && dt>0) {
        // A time-based low pass keeps the same response at 5 and 15 Hz.
        // Bound sideways speed before applying the short prediction.
        const ceiling=2/Math.max(.8,p.uwb.meters);
        const measured=angleDiff(cameraAim(p),cameraAim(target))/dt;
        const bounded=Math.max(-ceiling,Math.min(ceiling,measured));
        if (bounded*bearingRate<0) bearingRate=0;
        bearingRate+=(1-Math.exp(-dt/.14))*(bounded-bearingRate);
      }
    }
    observeVelocity(p,stamp);
    recordPosition(p,stamp);
    dropout = null;
    awaitingCamera = false;
    target = p;
    recoveryCause=null;
    if (motionHold && stamp>motionHold.stamp) motionHold=null;
    lastSeen = stamp;
    deadline = t+Math.min(380,460-Math.max(age,0));
    locked = true;
  }
  function acceptPlan(data) {
    if (!active || !locked || (gap && !search) || motionHold) return;
    route.acceptPlan(data);
  }
  function command() {
    if (!active) return null;
    steeringLead=0;
    const t = now();
    if (t-lastTick > 320 || t-updated > 270) return stop('Updates delayed');
    const previous = forward;
    forward = null;
    if (locked && !gap && t >= deadline) miss(true);
    lastTick = t;
    const m = current.mapping, d = current.drive;
    if (!current.ros?.online) return stop('ROS offline');
    // Wheel speed arrives on a separate ~500ms poll. Its age budget is
    // independent of the faster scan/pose checks and target deadline.
    const rpmAge = wallClock()-d.rpm_stamp_ms;
    if (!Number.isFinite(d.rpm_stamp_ms) || rpmAge < -100 || rpmAge > 850 ||
        d.rpm?.length !== 2 || !d.rpm.every(Number.isFinite)) return stop('Wheel feedback delayed');
    const clock = wallClock(), scan = current.lidar;
    if (!Number.isFinite(clock)) return stop('Clock unavailable');
    let issue = '';
    for (const [name,stamp] of [['Telemetry',current.clock_ms],['Position',m.pose_stamp_ms],
        ['Position update',m.pose_received_ms],['LiDAR',Number.isFinite(scan?.stamp) ? scan.stamp*1000 : NaN]]) {
      const ms = clock-stamp;
      if (!Number.isFinite(stamp)) { issue ||= name+' missing'; continue; }
      if (ms < -100 || ms >= 1200) return stop(name+' timestamp invalid');
      if (ms >= 430) issue ||= name+' delayed';
    }
    if (!scan?.id || !(scan.points?.length >= 15)) issue ||= 'LiDAR scan incomplete';
    issue ||= route.sensingIssue();
    if (sensorHold && t-sensorHold.since >= 1200) return stop('Follow stopped · '+sensorHold.issue);
    if (issue) {
      if (!sensorHold) {
        cancelSearch('Search stopped · '+issue);
        miss(); // revoke the plan and any coasting permission
        sensorHold = {since:t,issue};
        console.info('Follow paused',issue,{clock,pose:m.pose_stamp_ms,received:m.pose_received_ms,
          scan:scan?.stamp,points:scan?.points?.length,telemetry:current.clock_ms});
      }
      sensorHold.sample = null;
      sensorHold.issue = issue;
      reason = 'Paused · '+issue;
      return [0,0];
    }
    if (sensorHold) {
      const first = sensorHold.sample ??= {id:scan.id,stamp:scan.stamp,pose:m.pose_stamp_ms};
      reason = 'Paused · checking sensors';
      if (scan.id === first.id || scan.stamp <= first.stamp || m.pose_stamp_ms <= first.pose) return [0,0];
      // Require a new observation and a new clearance plan after recovery.
      frameStamp = Math.max(frameStamp,Math.floor(clock));
      sensorHold = null;
      reason = locked ? 'Paused · confirming person' : 'Looking for a person…';
      return [0,0];
    }
    if (waitingGrid !== null) {
      if (search || dropout) {cancelSearch('Search stopped · map changed');miss();}
      if (t-waitingGrid > 1200) return stop('Map delayed');
      if (t-waitingGrid > 450 && readRange) inhibit('Checking map…');
      route.pauseFollowMotion();
      heldForGrid = true;
      reason = 'Checking map…';
      return [0,0];
    }
    // Revalidate the radio independently on every drive tick, even while a
    // camera frame is being reused. A graph replay can never supply this data.
    const liveRange=readRange?.();
    lastRange=liveRange;
    if (readRange && !freshRange(liveRange,t)) return inhibit('Paused · no fresh tag reading');
    if (readRange && (liveRange.near<.95 || liveRange.latest<.95)) {
      // An isolated borderline return always brakes first. Recovery needs
      // fresh camera confirmation of this same wearer after the brake and
      // several new paired radio blocks. Revoke any earlier planner grant.
      if (!tagBrake || tagBrake.hit!==liveRange.lowAt || !sameRangeSource(tagBrake.range,liveRange))
        tagBrake={hit:liveRange.lowAt,range:liveRange,wall:clock,id:target?.trackId};
      if (!liveRange.recovered || liveRange.latest<.95 || liveRange.meters<.95 ||
          !target?.identityVerified || tagBrake.id==null || tagBrake.id!==target.trackId ||
          lastSeen<=tagBrake.wall || observationAge()>=125 || gap || dropout || !locked)
        return inhibit('Paused · tag too close');
    } else tagBrake=null;
    if (motionHold) {
      // A healthy radio does not release a brake. Report what is actually
      // missing now while waiting for a fresh, verified camera match.
      reason=motionHold.coverage && !visibleLane(true) ? motionHold.message :
        gap?.checkingBearing ? 'Paused · checking new bearing' :
        gap?.ambiguous ? 'Paused · confirming identity' :
        gap?.candidate ? 'Paused · confirming person' :
        gap ? 'Paused · looking for person' : 'Paused · waiting for camera';
      return [0,0];
    }
    if (gap?.parkedUntil && t>=gap.parkedUntil) {
      gap.parkedUntil = null;
      reason = 'Paused · looking for person';
    }
    if (search) return searchCommand(t,liveRange);
    if (!locked || gap) return [0,0];
    if (readRange && (!sameRangeSource(target.uwb,liveRange) ||
        !Number.isFinite(target.uwb.at) || target.uwb.at>t+1)) {
      miss();
      reason='Paused · refreshing UWB';
      return [0,0];
    }
    // The estimated trajectory can guide steering, never grant more travel
    // than fresh measured range and the actual observed position permit.
    const predicted=predictedTarget();
    const dx=target.x-lastPose[0], dy=target.y-lastPose[1];
    const located=Math.hypot(dx,dy);
    const bearing = Math.atan2(predicted.y-lastPose[1],predicted.x-lastPose[0]);
    const unfiltered=target.rawXY ?
      Math.hypot(target.rawXY[0]-lastPose[0],target.rawXY[1]-lastPose[1]) : located;
    const r=readRange ? Math.min(located,unfiltered,liveRange.meters,liveRange.estimateMeters??Infinity,
      liveRange.positionMeters??Infinity) : located;
    if (r < .95) {
      if (readRange) return inhibit('Paused · person too close');
      miss();
      reason = 'Paused · person too close';
      return [0,0];
    }
    // The 4.5 m depth limit applies only to the optical depth estimate.
    // Tagged targets still use a local, clearance-checked step of at most .85 m.
    if ((!readRange && located > 4.5) ||
        Math.abs(angleDiff(Math.atan2(dy,dx),lastPose[2])) > (hasBearing(target)?Math.PI/2:.89)) {
      miss();
      return [0,0];
    }
    // Neither a new radio packet nor a change in pose can release a
    // camera hold. Only observe() accepting a new person can do that.
    if (awaitingCamera) {
      reason = 'Holding distance';
      return [0,0];
    }
    holdingDistance = false;
    const floorAngle = angleDiff(bearing,lastPose[2]);
    // Account for rotation since capture. Center the matched camera box,
    // independently of the offset between the lens and the wheel axle.
    const hasImage = Number.isFinite(target.imageX) && Number.isFinite(target.imageYaw);
    const observedError = hasImage ? angleDiff(cameraAim(target),lastPose[2]) : floorAngle;
    // Prediction may bring an ongoing turn to zero, never reverse the
    // robot through the centerline without a real bearing on that side.
    // A consistent crossing can use the remaining prediction horizon to
    // begin turning earlier. Keep the real ray outside the inner deadband,
    // respect reversal and preserve the existing 0.20 rad lead ceiling.
    const velocityFresh = readRange && !dropout && observationAge()<150 && liveRange.age<150 &&
      t-target.uwb.at<150 && clock-m.odom_stamp_ms<150 && clock-m.odom_stamp_ms>=-30;
    const projection=predicted.lead||0;
    const outward=velocityFresh && Math.abs(observedError)>.028 &&
      observedError*wearerYawRate>0 && observedError*projection>=0;
    steeringLead=outward ? Math.sign(observedError)*Math.min(.20-Math.abs(projection),
      Math.abs(wearerYawRate)*Math.max(0,150-predicted.predictionMs)/1000) : 0;
    const error = Math.sign(observedError)*Math.max(0,
      Math.abs(observedError)+Math.sign(observedError)*(projection+steeringLead));
    const aim = Math.abs(error) > (intent?.aim ? .028 : .057) ? Math.sign(error) : 0;
    const spacing = followSpacing(target);
    const projected = r*Math.cos(floorAngle);
    // Keep the 10 cm noise allowance at a distance. Fade it out before
    // the restart band so a lagging average cannot drive through the gap.
    let room = projected;
    if (readRange) {
      const latest = liveRange.latest*Math.cos(floorAngle);
      const allowance = Math.min(.10,Math.max(0,latest-spacing-followStartStep));
      room = Math.min(projected,latest+allowance);
    }
    const budget = Math.min(.85,Math.max(0,room-spacing));
    const observedAngle=angleDiff(Math.atan2(dy,dx),lastPose[2]);
    const approach = approachEnvelope(observedAngle,floorAngle,observedError,error,r);
    const allowApproach = approach.allowed;
    if (dropout?.pivot) {
      const receipt=pivotReceipt, prior=dropout.steer;
      if (t<dropout.until && receipt?.until>t && receipt.w*prior>0 && gridId===dropout.id &&
          !intent.advance && angleDiff(cameraAim(target),lastPose[2])*prior<0 &&
          aim===intent.aim && aim*prior<0 && Math.abs(error)>.075 && liveRange.age<=100 &&
          clock-Math.min(m.pose_stamp_ms,d.rpm_stamp_ms,scan.stamp*1000)<=170 &&
          Math.abs(d.rpm[0]+d.rpm[1])<=2 && (d.rpm[0]-d.rpm[1])*prior>0 &&
          distance(dropout.pose,lastPose)<.01) {
        const motion=route.command({...intent,error,observedError,advance:0,allowApproach:false});
        const state=route.status();
        if (!state.running) return stop(state.reason);
        if (state.maneuver==='track' && motion?.[0]===0 && motion[1]*prior>0) {
          reason='Following · last bearing';
          const cap=Math.abs(prior)*Math.max(0,.85-(t-dropout.start)/100);
          return [0,Math.sign(prior)*Math.min(cap,Math.abs(receipt.w),Math.abs(motion[1]))];
        }
      }
      return inhibit('Paused · waiting for camera');
    }
    if (dropout) {
      // Never start, turn, extend the endpoint or bypass a clearance check
      // based on a missing detection. Reuse the last good command timestamp.
      const remaining = (segment[0]-lastPose[0])*Math.cos(lastPose[2]) +
        (segment[1]-lastPose[1])*Math.sin(lastPose[2]);
      const straight = !aim || (readRange && Math.abs(error)<.14 && route.status().maneuver==='track');
      if (previous && straight && allowApproach && budget >= .40 && remaining > .10 &&
          (!readRange || t-dropout.start<followResponse.gapMs) &&
          distance(dropout.pose,lastPose) < .04 && wallClock()-lastSeen < 390 &&
          ['track','forward'].includes(route.status().maneuver)) {
        const motion = route.command({...intent,aim:0,error:0});
        if (motion?.[0] > 0 && motion[1] === 0) {
          const decay = readRange ? Math.max(0,1-(t-dropout.start)/followResponse.coastDecayMs) : 1;
          const speed = Math.min((level ? .14 : .28)*decay,previous.speed,motion[0]);
          forward = {at:t,stamp:lastSeen,speed};
          return [speed,0];
        }
        const state = route.status();
        if (!state.running) return stop(state.reason);
      }
      miss();
      return [0,0];
    }
    // A previous hold may already have stopped the wheels. Only reuse a
    // fresh measured zero after that brake and after the last movement.
    // Discard the old route before planning from the new, stationary pose.
    if (readRange && lastMode && !settleAt && !lastSpeed && !lastSteer && route.stoppedAfterMotion()) {
      route.stop('Rechecking clearance');
      segment = intent = lastMode = null;
    }
    const movingForward = segment && intent?.advance>0 && (!intent.aim ||
      ['advance','track','forward'].includes(route.status().maneuver));
    const advance = budget >= (movingForward ? followGap.minStep : followStartStep) && allowApproach ? budget : 0;
    if (!aim && !advance) {
      route.stop('Holding distance');
      segment = intent = null;
      holdingDistance = allowApproach;
      reason = allowApproach ? 'Holding distance' : 'Waiting for alignment';
      return [0,0];
    }
    // The short goal follows the moving dot; only a swept-area grant permits
    // simultaneous steering and approach. Straight-only steps keep zero yaw.
    const goal = readRange && advance>0
      ? [lastPose[0]+advance*Math.cos(bearing), lastPose[1]+advance*Math.sin(bearing)]
      : robotPoint(advance,0,lastPose);
    // Don't force a stop-pivot-stop cycle for tiny changes in aim while
    // already driving straight. Check both the observation and prediction
    // so a reversal or stale frame cannot manufacture permission.
    const preferStraight=!!(readRange && hasImage && level===1 && aim && lastMode==='forward' &&
      lastSpeed>0 && lastSteer===0 && !settleAt && observationAge()<150 &&
      allowApproach && advance>=.17 && Math.abs(observedError)<=.10 &&
      Math.abs(observedError+projection+steeringLead)<=.10 &&
      r*Math.max(Math.abs(Math.sin(observedAngle)),Math.abs(Math.sin(floorAngle)))<=.35);
    const continueCurve=!!(readRange && hasImage && level===1 && lastMode==='curve' &&
      lastSpeed>0 && !settleAt && observationAge()<150 && allowApproach && advance>=.17 &&
      (!aim || Math.sign(lastSteer)===-aim) && Math.abs(observedError)<=.14 &&
      Math.abs(observedError+projection+steeringLead)<=.14 && Math.abs(d.rpm[0]-d.rpm[1])<=14 &&
      clock-Math.min(m.pose_stamp_ms,scan.stamp*1000)<=150);
    const changed = !intent || intent.preferStraight!==preferStraight || intent.continueCurve!==continueCurve ||
      intent.advance-advance > .18 || aim !== intent.aim || allowApproach !== intent.allowApproach ||
      Boolean(advance) !== Boolean(intent.advance);
    // Ease down as distance or lateral alignment approaches the allowed
    // boundary. Hard safety limits and every blocked command win immediately.
    const angleLoad=Math.max(Math.abs(floorAngle),Math.abs(error));
    let demand=Math.max(.09,(budget-.10)*.90);
    if (velocityFresh && Number.isFinite(wearerMps) && allowApproach && liveRange.approachScale===1) {
      // Match the person's speed around the middle of the hold/restart
      // band, correcting separation over 1.5 s. Fade back to ordinary
      // pursuit farther away. No gain can expand the measured step.
      const residual=budget-followGap.minStep-followGap.hysteresis/2;
      const match=Math.min(.52,Math.max(2/followResponse.mediumRPM,(wearerMps+residual/1.5)/mediumMps));
      const weight=1-smoothFraction((budget-followStartStep)/followGap.hysteresis);
      demand+=(match-demand)*weight;
    }
    const desired=Math.min(Math.max(.12,.52-1.55*Math.max(0,angleLoad-.11)), demand);
    const dt=stepSeconds(t);
    // Shape normal motion ahead of the cutoff. The final approach check
    // remains instantaneous, including a sudden change of bearing.
    const turnCap=readRange ? Math.min(budget,speedRequest(desired,dt,liveRange?.approachScale)) : .52;
    let blend = null;
    if (readRange && hasImage && level===1) {
      const preferred = blendSpeed(approach.load,budget,aim);
      // Bound the ramp by the remaining angular/lateral headroom as well.
      // This also covers a walk-by that crosses the band in a few frames.
      const limit = aim ? .52*Math.max(0,1.5*(1-approach.load)) : .52;
      blend = {cap:Math.min(limit,speedRequest(preferred,dt,liveRange.approachScale)),
        prior:lastSteer, speed:lastSpeed, dt};
    }
    // Ease only a small, same-direction correction on a fresh confirmed
    // turn. Deadband, reversal and camera loss never inherit a yaw demand.
    let steerError=error;
    if (readRange && aim && aim===intent?.aim && Math.sign(lastSteer)===-aim &&
        observationAge()<150 && Math.abs(error)>followResponse.fineAngle) {
      const reduction=Math.abs(intent.error)-Math.abs(error);
      if (reduction>0) steerError+=aim*Math.min(.035,Math.max(0,reduction-1.1*dt));
    }
    const pursuit=level===1 && advance>0 && allowApproach && lastFix && lastFix.stamp===lastSeen &&
      target.identityVerified && observationAge()<150 && liveRange?.age<150 &&
      sameRangeSource(lastFix.radio,liveRange) && !gap && !dropout && !motionHold ?
      {target:lastFix.xy,trail:trail.map(p=>p.xy),spacing:frontOffset+followGap.front,
        side:bias && t-bias.at<700 ? bias.side : 0} : null;
    intent = {aim, error:steerError, observedError, preferStraight, continueCurve, blend, pursuit,
      advance, allowApproach, tracking:level===1, tag:!!readRange, turnCap};
    if (!segment) {
      route.start({goals:[goal],level});
      segment = goal;
    } else if (route.status().maneuver === 'track') {
      segment = goal;
    } else if (changed || (aim && distance(segment,goal) > .075)) {
      route.retarget(goal);
      segment = goal;
    }
    // The controller uses the live target on each tick inside the approved sweep.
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
    if (state.detour) bias={at:t,side:state.detour.side};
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
    const gentle = readRange && state.maneuver==='track' && Math.abs(error)<.14 && Math.abs(motion[1])<=.20;
    // A shortened corridor cannot inherit the full target's coasting
    // distance. Use the verified endpoint and the same minimum headroom.
    const prefix=state.maneuver==='forward' && state.blocker;
    if (prefix) segment=state.legs[0][0];
    if (!state.detour && (!prefix || state.stepMeters>=.45) &&
        ['track','forward'].includes(state.maneuver) && motion[0]>0 && (!motion[1] || gentle))
      forward = {at:t,stamp:lastSeen,speed:motion[0]};
    lastMode = motion[0] && motion[1] ? 'curve' : mode;
    settleAt = null;
    reason = state.detour ? (state.detour.source==='trail' ? 'Following your path' : 'Following around obstacle') :
      state.maneuver === 'center' ? 'Centering person' :
      state.maneuver === 'advance' ? 'Moving to turning space' : 'Following · ' + r.toFixed(1) + ' m';
    // Use Medium for tracking, retaining the slower turning-space nudge.
    const scale = level ? 2 : 1;
    const cap = state.maneuver === 'advance' ? .32/scale : Math.min(.52,Math.max(.18,budget));
    const turnLimit = readRange && level===1 && state.maneuver==='track' ? followTurnMax : .38;
    return [Math.min(cap,Math.max(0,motion[0])),Math.max(-turnLimit,Math.min(turnLimit,motion[1]))];
  }
  return {start, stop, update, setGrid, observe, miss, coast, dispatch, command:filteredCommand, acceptPlan,
    occupancy:route.occupancy,
    status: () => ({active, target:predictedTarget(), reason, waitingGrid:waitingGrid!==null,
      wearerMps, wearerYawRate, steeringLead,
      maneuver:route.status().maneuver, bearingError:intent?.observedError, steerError:intent?.error,
      recoveryCause, refreshing:!!search?.refresh, searching:!!search?.pose, searchLease:search?.lease??0,
      tracing:!!(search?.pose && search.path), trailProgress:search?.path?.travel,
      trailLength:search?.path?.meters, trailBudgetMs:search?.path?.budgetMs,
      trailRemaining:search?.path ? Math.max(0,search.path.meters-search.path.best) : undefined,
      searchLeg:search?.sweep ? search.sweep.index+1 : undefined,
      searchDegrees:search?.sweep?.spin ? search.sweep.spin.angle*180/Math.PI : undefined,
      trailSize:trail.length, detour:route.status().detour,
      blocker:route.status().blocker,stepMeters:route.status().stepMeters,shortCurve:route.status().shortCurve,
      preferStraight:intent?.preferStraight,
      targetAgeMs:observationAge(),targetValid:!!(active && locked && !gap && !sensorHold &&
        now()<deadline && (!readRange || freshRange(lastRange??target.uwb,now()))),
      motionBlocked:!!(motionHold || (gap && !search?.pose) || sensorHold || waitingGrid!==null),
      readyAfterGrid:active && waitingGrid===null && heldForGrid && !sensorHold && !gap,
      stamp:lastSeen, deadline:dropout?.pivot ? dropout.until : deadline,
      segment, paused:Boolean(motionHold || (gap && !search?.pose) || sensorHold)})};
}
