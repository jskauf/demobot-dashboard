'use strict';
const test = require('node:test');
const assert = require('node:assert/strict');
const {createWaypointPlanner} = require('./web/map.js');
const {footprint} = require('./geometry.json');
const halfWidth = Math.max(...footprint.map(([,y]) => Math.abs(y)));
const radius = Math.max(...footprint.map(p => Math.hypot(...p))) + .055;

function setup() {
  const width=200, step=.04;
  const grid={width, height:width, step, origin:[-4,-4,0], free:new Uint8Array(width*width).fill(1)};
  // A flat obstruction at waypoint 1 keeps the nearest stopping disk fixed
  // while changing which side of the aisle has more room.
  for(let row=0; row<width; row++) grid.free[row*width+175]=0;
  const request={pose:[0,0,0], first:0, returnIndex:-1, goals:[[3,0],[3,1]],
    footprint, radius, allowPartial:true, obstacles:[], remembered:[]};
  const planner=createWaypointPlanner();
  planner.prepare(grid);
  return {grid,request,planner};
}

function clearance(point, path) {
  let gap=Infinity;
  for(let i=1;i<path.length;i++){
    const [x,y]=path[i-1], dx=path[i][0]-x, dy=path[i][1]-y;
    const t=Math.min(1,Math.max(0,((point[0]-x)*dx+(point[1]-y)*dy)/(dx*dx+dy*dy)));
    gap=Math.min(gap, Math.hypot(point[0]-x-t*dx,point[1]-y-t*dy)-halfWidth);
  }
  return gap;
}

for (const [source,description] of [['map','mapped'],['obstacles','live'],['remembered','remembered']]) {
  test('partial approach takes a wider line on either side of a '+description+' obstacle',()=>{
    for (const side of [-1,1]) {
      const {grid,planner,request}=setup();
      const target=planner.plan(request).legs[0].at(-1);
      const point=[1.1,side*.34];
      if (source==='map') {
        const cell=point.map(v=>Math.floor((v+4)/grid.step));
        grid.free[cell[1]*grid.width+cell[0]]=0;
        planner.prepare(grid);
      } else request[source].push([...point,0,'LiDAR']);
      assert.ok(planner.checkStraight({...request,goals:[target]}),'direct route is feasible');
      assert.ok(clearance(point,[request.pose,target])<.18);
      const plan=planner.plan(request);
      assert.ok(plan.partial?.offset>radius);
      assert.deepEqual(plan.straight,[false]);
      assert.ok(clearance(point,[request.pose,...plan.legs[0]])>=.18);
      assert.deepEqual(plan.legs[0].at(-1),target);
      assert.deepEqual(request.goals,[[3,0],[3,1]]);
      assert.equal(plan.legs.length,1,'the obstructed goal still needs a recheck before waypoint 2');
    }
  });
}

test('a blocked waypoint can still be approached straight out of a narrow gap',()=>{
  const {planner,request}=setup();
  const target=planner.plan(request).legs[0].at(-1);
  // Rear corners are already between the posts. Neither side has the
  // preferred clearance, but the padded straight sweep still fits.
  request.remembered=[[-.36,.34],[-.36,-.34]];
  const plan=planner.plan(request);
  assert.ok(plan.partial);
  assert.deepEqual(plan.straight,[true]);
  assert.deepEqual(plan.legs,[[target]]);
  assert.ok(planner.checkStraight({...request,goals:[target]}));
  const blocked={...request,obstacles:[[.9,0]]};
  assert.equal(planner.checkStraight({...blocked,goals:[target]}),false);
  assert.notDeepEqual(planner.plan(blocked).legs,[[target]]);
});
