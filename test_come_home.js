'use strict';
const {test} = require('node:test');
const assert = require('node:assert/strict');
const vm = require('node:vm');
const source = require('node:fs').readFileSync(require.resolve('./web/map.js'), 'utf8');
const layout = require('./geometry.json');

async function fixture({blocked = false, armed = true, legacy = false, finishedMap = null} = {}) {
  const controls = {}, events = {}, starts = [], stopped = [];
  let frame;
  const rotations = [];
  const drawing = new Proxy({rotate(a){rotations.push(a);},measureText(){return {width:40};}},
    {get:(obj,key)=>obj[key] ?? (()=>{})});
  function element(id) {
    return controls[id] ??= {
      dataset: {}, setAttribute(name, value) { this[name] = value; }, getAttribute(name) { return this[name]; },
      querySelector() {}, setPointerCapture() {},
      addEventListener(name, action, options) { this[name] = action; this[name + 'Options'] = options; },
      getBoundingClientRect: () => ({width: 500, height: 500, left: 10, top: 30}),
      getContext: () => id==='slamMap' ? drawing : ({drawImage() {}, getImageData: () => ({
        data: new Uint8Array(200 * 200 * 4).fill(blocked ? 18 : 220),
      })}),
    };
  }
  if (legacy) element('comeHome').dataset.homeSession = '[77,1,1.1,0.5]';
  const emit = (name, detail) => events['demobot-' + name]({detail});
  const context = {
    document: {getElementById: element, createElement: element, readyState: 'complete'},
    performance: {now: () => 5000}, requestAnimationFrame(fn) {frame=fn;}, Path2D:class {}, ResizeObserver: class { observe() {} },
    addEventListener(name, action) { events[name] = action; }, dispatchEvent() {}, CustomEvent: class {},
    Worker: class {
      constructor() {
        this.self = {postMessage: data => this.onmessage({data})};
        vm.runInNewContext(source, {self: this.self});
      }
      postMessage(data) { this.self.onmessage({data}); }
    },
    setTimeout, clearTimeout, AbortSignal, atob, Blob, console,
    createImageBitmap: async () => ({width: 200, height: 200, close() {}}),
    fetch: async url => ({ok: true, json: async () => ({
      '/api/layout': layout, '/api/odometry-input': {gyro: {epoch: 77}},
      '/api/map': {id: 5, width: 200, height: 200, origin: [-2,-2,0], resolution: .02, png: ''},
    })[url]}),
    canDrive: () => armed, drive: {level: 0, rpm: [0,0]}, sentMotion: false,
    stopPending: false, heldDirections: () => new Set(), savedMaps: {navigationBlocked: false},
    robotRoute: {
      start(options) {
        starts.push(JSON.parse(JSON.stringify(options)));
        emit('route', {...options, running: true, routeId: 'home', legs: [options.goals]});
      },
      stop() { stopped.push(true); emit('route', {running: false, routeId: 'home', reason: 'Stopped'}); },
    },
  };
  context.window = context;
  vm.runInNewContext(source, context);
  const tick = (mapping = {}) => emit('telemetry', {
    clock_ms: 1000, lidar: {points: []}, drive: context.drive, ultrasonic: {},
    mapping: {id: 5, pose: [0,0,0], odom_pose: [finishedMap === 3 ? .102 : .4,0,0], pose_stamp_ms: 990, wheels_online: true, reset: {ticket: 1},
      ...legacy ? {} : {home: [1,0], home_ticket: 1}, ...mapping},
  });
  const finished = {running: false, routeId: 'finished', goals: [[0,1]], loopToStart: true,
    mapId: finishedMap, pose: [0,0,0], odomPose: [0.1,0,0], nextGoal: 2, startPose: [0,0,0], reason: 'Returned to start'};
  if (finishedMap) emit('route', finished);
  for (let i = 0; i < 3; i++) { tick(); await new Promise(setImmediate); }
  emit('route', finishedMap ? finished : {running: false, routeId: 'draft', goals: [[0,1]], loopToStart: true});
  return {context, tick, emit, controls, starts, stopped, events,
    paint(){rotations.length=0;frame();return rotations;}};
}

test('home uses the mapping origin and preserves the loop draft and stop command', async () => {
  const {context, controls, starts, stopped} = await fixture();
  assert.equal(controls.comeHome.disabled, false);
  await controls.comeHome.onclick();
  assert.deepEqual(starts, [{goals: [[1,0]], first: 0, loopToStart: false, level: 0, startPose: [0,0,0], homeTicket: 1}]);
  assert.equal(controls.comeHome.disabled, true);
  await controls.comeHome.onclick();
  assert.equal(starts.length, 1);
  await controls.routeStop.onclick();
  assert.equal(stopped.length, 1);
  const selection = context.waypointNavigation.voiceSelection();
  assert.equal(selection.loopToStart, true);
  assert.equal(JSON.stringify(selection.options.goals), '[[0,1]]');
});
test('a battery diversion preserves the interrupted draft without relaunching it', async () => {
  const {context, starts, emit, tick} = await fixture();
  const route = {routeId:'same', running:true, goals:[[0,1],[.8,1]], startPose:[.3,.4,0],
    nextGoal:1, loopToStart:true};
  emit('route',route);
  const home = {routeId:'same', batteryHome:true, goals:[[1,0]], loopToStart:false};
  emit('route',{...home, running:true, nextGoal:0});
  emit('route',{...home, running:false, nextGoal:1, reason:'Arrived home'});
  tick();
  const selection = context.waypointNavigation.voiceSelection();
  assert.deepEqual(JSON.parse(JSON.stringify(selection.options.goals)),route.goals);
  assert.equal(selection.options.first,1);
  assert.equal(selection.loopToStart,true);
  assert.equal(starts.length,0);
});
test('no motion request if disarmed or the planner cannot find a path', async () => {
  for (const setup of [{armed: false}, {blocked: true}]) {
    const {controls, starts} = await fixture(setup);
    await controls.comeHome.onclick();
    assert.match(controls.routeStatus.textContent, setup.blocked ? /unmapped/ : /Arm web/);
    assert.equal(starts.length, 0);
  }
});
test('home cannot carry over a map change, missing pose or unverified map', async () => {
  const {context, controls, tick, starts} = await fixture();
  for (const state of [{pose: null}, {wheels_online: false}, {pose: [1,0,0]}, {reset: {ticket: 2}}]) {
    tick(state);
    assert.equal(controls.comeHome.disabled, true);
    await controls.comeHome.onclick();
  }
  context.savedMaps.navigationBlocked = true;
  tick();
  await controls.comeHome.onclick();
  assert.equal(starts.length, 0);
});
test('an unverified map explains why a draft waypoint cannot start', async () => {
  const {context, controls, tick, starts} = await fixture();
  context.savedMaps.navigationBlocked = true;
  tick();
  assert.equal(controls.routeStart.disabled,true);
  assert.match(controls.routeStatus.textContent,/Position unverified/);
  assert.equal(starts.length,0);
});
test('a map change during the voice handoff cancels dispatch', async () => {
  const {context, tick, controls, starts} = await fixture();
  context.robotVoice = {revokeMotion: () => {tick({reset: {ticket: 2}}); return true; }, discardDraft() {}};
  await controls.comeHome.onclick();
  assert.equal(starts.length, 0);
});
test('running pre-upgrade dashboard uses the scoped starting location', async () => {
  const {controls, starts} = await fixture({legacy: true});
  await controls.comeHome.onclick();
  assert.deepEqual(starts[0].goals, [[1.1,0.5]]);
});

async function gestureFixture() {
  const {controls, context, events, tick, paint, starts} = await fixture();
  const map = controls.slamMap;
  await controls.waypointClear.onclick();
  controls.waypointEdit.onclick();
  const point = (name, pointerId, clientX, clientY) =>
    map[name]({button: 0, pointerId, clientX, clientY, preventDefault() {}});
  const selection = () => context.waypointNavigation.voiceSelection();
  async function readPoint(x, y) {
    point('pointerdown', 1, x, y);
    await point('pointerup', 1, x, y);
    const goal = selection().options.goals[0];
    await controls.waypointClear.onclick();
    return goal;
  }
  return {map, controls, events, point, selection, readPoint, tick, paint, starts};
}

test('heading up keeps robot forward, rotates tile and inverts taps throughout a turn', async () => {
  const {controls, readPoint, tick, paint, starts, map} = await gestureFixture();
  controls.mapHeading.onclick();
  assert.equal(controls.mapFollow['aria-pressed'],'true');
  for (const yaw of [0,.7,Math.PI/2,Math.PI-.001,-Math.PI+.001,-Math.PI/2]) {
    tick({pose:[.2,-.1,yaw]});
    const angles = paint();
    assert.deepEqual(angles,[yaw,yaw-Math.PI/2,-Math.PI/2]);
    const [x,y]=await readPoint(260,167);
    assert(Math.hypot(x-.2-Math.cos(yaw),y+.1-Math.sin(yaw))<1e-7);
    const [a,b]=await readPoint(373,280);
    assert(Math.hypot(a-.2-Math.sin(yaw),b+.1+Math.cos(yaw))<1e-7);
  }
  map.wheel({clientX:355,clientY:255,deltaX:0,deltaY:-75,deltaMode:0,preventDefault(){}});
  assert.equal(controls.mapHeading['aria-pressed'],'true');
  assert.deepEqual(Array.from(await readPoint(260,280)),[.2,-.1]);
  controls.mapHeading.onclick();
  assert.equal(controls.mapFollow['aria-pressed'],'true');
  assert.equal(paint()[0],0);
  assert.equal(starts.length,0);
});

test('wheel zoom stays local to the canvas and preserves the point under the cursor', async () => {
  const {map, events, controls, readPoint} = await gestureFixture();
  assert.equal(events.wheel, undefined);
  assert.equal(map.wheelOptions.passive, false);
  const before = await readPoint(340, 340);
  let prevented = false;
  controls.mapFollow.onclick();
  map.wheel({clientX: 340, clientY: 340, deltaX: 0, deltaY: -140, deltaMode: 0,
    preventDefault() { prevented = true; }});
  assert(prevented);
  assert.equal(controls.mapFollow['aria-pressed'], 'false');
  const after = await readPoint(340, 340);
  assert(Math.hypot(before[0] - after[0], before[1] - after[1]) < 1e-6);
  const center = await readPoint(260, 280);
  assert(Math.abs(center[0]) > 0.1 && Math.abs(center[0]) < Math.abs(before[0]));
});

test('pinch, drag, and canceled touches never create waypoints, and panning survives button zoom', async () => {
  const {point, controls, selection, readPoint} = await gestureFixture();
  point('pointerdown', 1, 210, 280);
  point('pointerdown', 2, 310, 280);
  point('pointermove', 1, 160, 280);
  point('pointermove', 2, 360, 280);
  point('pointerup', 2, 360, 280);
  point('pointermove', 1, 200, 300);
  point('pointerup', 1, 200, 300);
  point('pointerdown', 3, 250, 260);
  point('pointercancel', 3, 250, 260);
  assert.equal(selection().count, 0);
  const center = await readPoint(260, 280);
  assert(Math.abs(center[0] - 20 / 226) < 1e-6);
  assert(Math.abs(center[1] - 40 / 226) < 1e-6);
  controls.mapZoomOut.onclick();
  assert.deepEqual(await readPoint(260, 280), center);
});

test('horizontal two-finger swipe pans without zooming', async () => {
  const {map, readPoint} = await gestureFixture();
  map.wheel({clientX: 260, clientY: 280, deltaX: 55, deltaY: 0, deltaMode: 0, preventDefault() {}});
  const center = await readPoint(260, 280);
  assert(Math.abs(center[1] + 55 / 113) < 1e-6);
});

test('a completed loop received before telemetry restores markers only on its own map and stays stopped', async () => {
  for (const finishedMap of [5, 4, 3]) {
    const {context, controls, starts} = await fixture({finishedMap});
    assert.equal(context.waypointNavigation.voiceSelection().count, finishedMap === 4 ? 0 : 1);
    const replay = context.waypointNavigation.voiceSelection().options;
    assert.equal(replay?.first, finishedMap === 4 ? undefined : 0);
    assert.equal(controls.routeStart.disabled, finishedMap === 4);
    assert.equal(controls.routeStop.disabled, true);
    assert.equal(starts.length, 0);
  }
});

test('a finished route previews from waypoint one and can be explicitly started again', async () => {
  for (const loopToStart of [true, false]) {
    const {context, controls, starts, emit, tick} = await fixture();
    const goals = [[0,1],[.9,1]];
    const state = {routeId:'trip', goals, loopToStart, startPose:[-.75,0,.1]};
    emit('route', {...state, running:true, nextGoal:1});
    const done = {...state, running:false, nextGoal:2+Number(loopToStart), reason:loopToStart?'Returned to start':'Arrived at all 2 waypoints'};
    emit('route',done);
    emit('route',done);
    tick({pose:[.01,.02,0]});
    assert.equal(controls.routeStart.disabled,false);
    assert.equal(controls.routeStop.disabled,true);
    assert.equal(starts.length,0);
    const options = context.waypointNavigation.voiceSelection().options;
    assert.equal(options.first,0);
    assert.equal(options.loopToStart,loopToStart);
    assert.deepEqual(JSON.parse(JSON.stringify(options.goals)),goals);
    await controls.routeStart.onclick();
    await controls.routeStart.onclick();
    assert.deepEqual(starts,[{goals,loopToStart,first:0,level:0,startPose:[.01,.02,0]}]);
  }
});

test('repeat requires a valid preview and a usable drive, and a paused route keeps its progress', async () => {
  for (const setup of [{blocked:true},{armed:false}]) {
    const f = await fixture({...setup,finishedMap:5});
    await f.controls.routeStart.onclick();
    assert.equal(f.starts.length,0);
    if (setup.blocked) assert.equal(f.context.waypointNavigation.voiceSelection().options,null);
  }
  const {context,controls,starts,emit,tick} = await fixture();
  const route = {routeId:'partial', goals:[[0,1],[.8,1]], startPose:[.3,.4,0], nextGoal:1, loopToStart:true};
  emit('route',{...route,running:true});
  emit('route',{...route,running:false,reason:'Route stopped by operator'});
  assert.equal(context.waypointNavigation.voiceSelection().options.first,1);
  context.robotVoice = {revokeMotion:()=>{tick({reset:{ticket:2}});return true;},discardDraft(){}};
  await controls.routeStart.onclick();
  assert.equal(starts.length,0);
});
