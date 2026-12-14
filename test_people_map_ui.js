'use strict';
const {test} = require('node:test');
const assert = require('node:assert/strict');
const vm = require('node:vm');
const fs = require('node:fs');
const source = fs.readFileSync(require.resolve('./web/map.js'), 'utf8');
const html = fs.readFileSync(require.resolve('./web/index.html'), 'utf8');
const settle = () => new Promise(resolve => setImmediate(resolve));
const sample = {state: 'ok', points: [{x: .5, y: -1, radius: .25}], mapId: 7, ageMs: 30};

async function fixture() {
  let time = 1000, frame, intersect, visibility;
  const timers = new Map(), requests = [], nodes = {}, listeners = {}, arcs = [];
  const ctx = new Proxy({
    arc(x, y, radius) { arcs.push([x, y, radius]); },
    getImageData() { return {data: new Uint8Array(40000).fill(177)}; },
  }, {get: (obj, key) => obj[key] ?? (() => {})});
  function element(id) {
    return nodes[id] ??= {
      dataset: {}, addEventListener() {}, setAttribute(k,v) { this[k] = v; }, getAttribute(k) {return this[k];},
      getBoundingClientRect: () => ({width: 448, height: 448}), getContext: () => ctx,
    };
  }
  const context = {
    document: {hidden: false, getElementById: element, createElement: element,
      addEventListener(name, fn) { if (name === 'visibilitychange') visibility = fn; }},
    performance: {now: () => time}, AbortSignal, AbortController, Blob, atob,
    setTimeout(fn, ms) { timers.set(fn, time + ms); return fn; },
    clearTimeout(fn) {timers.delete(fn);},
    requestAnimationFrame(fn) {frame = fn;},
    IntersectionObserver: class {constructor(fn) {intersect = fn;} observe() {}},
    ResizeObserver: class {observe() {}}, Worker: class {postMessage() {}},
    addEventListener(name, fn) { listeners[name] = fn; },
    savedMaps: {navigationBlocked: false},
    createImageBitmap: async () => ({width: 100, height: 100, close() {}}),
    fetch: async url => {
      assert.equal(url, '/api/map');
      return {ok: true, json: async () => ({id: 7, width: 100, height: 100, origin: [-2,-2,0], resolution: .04, png: ''})};
    },
  };
  context.window = context;
  vm.runInNewContext(source, context);
  context.getPeopleMap = signal => new Promise((resolve, reject) => requests.push({signal, resolve, reject}));
  function tick(mapping = {}) {
    listeners['demobot-telemetry']({detail: {clock_ms: time, mapping: {id: 7, reset: {ticket: 1},
      wheels_online: true, pose: [1, 1, 1], pose_stamp_ms: time, ...mapping}}});
  }
  tick();
  await settle();
  return {
    requests, tick, context, button: nodes.mapPeople, status: nodes.mapPeopleStatus,
    visible(isIntersecting) {intersect([{isIntersecting}]);},
    hidden(hidden) {context.document.hidden = hidden; visibility();},
    paint() {arcs.length = 0; frame(); return arcs;},
    advance(ms) {
      time += ms;
      for (const [fn, at] of [...timers]) if (at <= time && timers.delete(fn)) fn();
    },
  };
}

test('people overlay is opt-in, single-flight and canceled on viewport, page or toggle changes', async () => {
  assert.match(html, /id="mapPeople" aria-pressed="false"[^>]*>Show people</);
  const f = await fixture();
  f.visible(true);
  assert.equal(f.requests.length, 0);
  f.button.onclick();
  assert.equal(f.button['aria-pressed'], 'true');
  f.advance(400);
  assert.equal(f.requests.length, 1);
  f.visible(false);
  assert.equal(f.requests[0].signal.aborted, true);
  f.visible(true);
  f.requests[0].resolve(sample);
  await settle();
  assert.deepEqual(f.paint(), []);
  f.hidden(true);
  assert(f.requests[1].signal.aborted);
  f.advance(500);
  assert.equal(f.requests.length, 2);
  f.hidden(false);
  f.button.onclick();
  assert(f.requests[2].signal.aborted);
  assert(f.status.hidden);
  assert.equal(f.button['aria-pressed'], 'false');
});

test('world coordinates and metric uncertainty project through the map, and expire even during a stalled request', async () => {
  const f = await fixture();
  f.visible(true);
  f.button.onclick();
  f.requests[0].resolve(sample);
  await settle();
  assert.deepEqual(f.paint(), [[324,174,25],[324,174,5]]);
  assert.match(f.status.textContent, /1 person/);
  assert.equal(f.context.waypointNavigation.hasRoute(), false);
  f.advance(179);
  assert.equal(f.requests.length, 1);
  f.advance(1);
  assert.equal(f.requests.length, 2);
  f.advance(290);
  assert.deepEqual(f.paint(), []);
  assert.match(f.status.textContent, /Delayed/);
});

test('location loss, reset, and navigation blocking immediately hide dots', async () => {
  for (const change of [{pose: null}, {wheels_online: false}, {reset: {ticket: 2}}, {pose_stamp_ms: 40}, {}]) {
    const f = await fixture();
    f.visible(true);
    f.button.onclick();
    f.requests[0].resolve(sample);
    await settle();
    assert.equal(f.paint().length, 2);
    if (!Object.keys(change).length) f.context.savedMaps.navigationBlocked = true;
    f.tick(change);
    assert.deepEqual(f.paint(), []);
  }
});

test('unavailable, uncertain, stale, foreign and malformed data never appear as positions', async () => {
  const f = await fixture();
  f.visible(true);
  f.button.onclick();
  for (const [change, expected] of [
    [{state: 'unavailable'}, /Unavailable/], [{state: 'uncertain'}, /uncertain/],
    [{state: 'calibrating'}, /Calibrating/], [{state: 'unlocalized'}, /Waiting/],
    [{mapId: 8}, /Waiting/], [{mapId: null}, /Waiting/], [{ageMs: 550}, /Delayed/],
    [{points: [{x: 1, y: NaN, radius: 1}]}, /uncertain/], [{points: []}, /No people/],
  ]) {
    f.tick();
    f.requests.at(-1).resolve({...sample, ...change});
    await settle();
    assert.deepEqual(f.paint(), []);
    assert.match(f.status.textContent, expected);
    f.advance(180);
  }
});
