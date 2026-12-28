'use strict';

const {test} = require('node:test');
const assert = require('node:assert/strict');
const {readFileSync} = require('node:fs');
const {createDriveScheduler} = require('./route_runner.js');

function clock() {
  let time = 0, queued = null;
  function enqueue(fn, ms) {
    assert.equal(queued, null, 'at most one pending wake');
    queued = {fn, at: time + ms};
    return queued;
  }
  function cancel(handle) {
    assert.equal(handle, queued);
    queued = null;
  }
  return {
    now: () => time,
    delay: enqueue, defer: fn => enqueue(fn, 0),
    cancelDelay: cancel, cancelDefer: cancel,
    advance(ms) { time += ms; },
    pending: () => queued,
    fire(offset = 0) {
      const {at, fn} = queued;
      queued = null;
      time = at + offset;
      return fn();
    },
  };
}

async function replay(work, options) {
  const timer = clock(), starts = [];
  const scheduler = createDriveScheduler(async at => {
    starts.push(at);
    await Promise.resolve();
    timer.advance(work[starts.length - 1] ?? 0);
    assert.equal(timer.pending(), null, 'no timer during a read or command');
  }, timer);
  await scheduler.start(options);
  for (let i = 0; i < work.length; i++) await timer.fire();
  scheduler.stop();
  assert.equal(timer.pending(), null);
  assert.equal(starts.length, work.length + 1);
  return starts.slice(1).map((start, i) => start - starts[i]);
}

test('an overrun yields once, then reads fresh input without missed cycles or catch-up bursts', async () => {
  assert.deepEqual(await replay([11,24,25,26,49,50,51,73,202,5]), [25,25,25,26,49,50,51,73,202,25]);
  // Recorded work in BotBox-waypoint-intervals.csv, cycles 1663–1678, including a 170 ms command reply.
  assert.deepEqual(await replay([22,32,29,42,76,154,51,16,52,66,46,202,24,11,10,14]),
                               [25,32,29,42,76,154,51,25,52,66,46,202,25,25,25,25]);
});

test('waypoints run at 40 Hz while spoken distance moves keep their 20 Hz ramp', async () => {
  assert.deepEqual(await replay([5,10,26], {voiceMove:false}), [25,25,26]);
  assert.deepEqual(await replay([5,10,26], {voiceMove:true}), [50,50,50]);
});

test('ordinary wake delay stays on the 25 ms clock, with at most 2 ms recovery per interval', async () => {
  const timer = clock(), starts = [], trace = [];
  const scheduler = createDriveScheduler((at, stamps) => {
    starts.push(at);
    trace.push(stamps);
  }, timer);
  await scheduler.start();
  for (const late of [1,1,5,0,0,0]) await timer.fire(late);
  assert.deepEqual(starts, [0,26,51,80,103,126,150]);
  assert.deepEqual(trace.map(r => r.schedulerDueUs), [0,25000,50000,75000,103000,126000,150000]);
  assert.deepEqual(trace.map(r => r.schedulerStartUs), starts.map(t => t*1000));
  assert.ok(trace.every(r => r.skippedSlots === 0));
  scheduler.stop();
});

test('trace keeps fractional work and wake delay separate', async () => {
  const timer = clock(), trace = [];
  const scheduler = createDriveScheduler((at, stamps) => {
    trace.push(stamps);
    timer.advance(12.345);
  }, timer);
  await scheduler.start();
  await timer.fire();
  assert.equal(trace[0].previousWorkUs, undefined);
  assert.deepEqual(trace[1], {schedulerDueUs:25000, schedulerStartUs:25345,
                              previousWorkUs:12345, skippedSlots:0});
  scheduler.stop();
});

test('a delayed acknowledgement discards missed slots and resets the clock without catch-up', async () => {
  const timer = clock(), starts = [], trace = [];
  let ack;
  const scheduler = createDriveScheduler((at, stamps) => {
    starts.push(at);
    trace.push(stamps);
    if (starts.length === 2) return new Promise(resolve => { ack = resolve; });
  }, timer);
  await scheduler.start();
  const waiting = timer.fire(4);
  timer.advance(115);
  assert.equal(timer.pending(), null);
  ack();
  await waiting;
  await timer.fire();
  await timer.fire();
  assert.deepEqual(starts, [0,29,144,169]);
  assert.equal(trace[2].previousWorkUs, 115000);
  assert.equal(trace[2].skippedSlots, 3);
  assert.equal(trace[3].skippedSlots, 0);
  scheduler.stop();
});

test('voice timing remains start-relative after a late wake', async () => {
  const timer = clock(), starts = [];
  const scheduler = createDriveScheduler(at => starts.push(at), timer);
  await scheduler.start({voiceMove:true});
  await timer.fire(4);
  await timer.fire();
  assert.deepEqual(starts, [0,54,104]);
  scheduler.stop();
});

test('early timers recheck the clock, a missed slot rebases on the actual start', async () => {
  const timer = clock(), starts = [];
  const scheduler = createDriveScheduler(at => starts.push(at), timer);
  await scheduler.start();
  await timer.fire(-0.5);
  assert.deepEqual(starts, [0]);
  await timer.fire(120);
  await timer.fire();
  assert.deepEqual(starts, [0,145.5,170.5]);
  scheduler.stop();
});

test('stop during a delayed reply prevents the next cycle and repeated start cannot overlap', async () => {
  const timer = clock();
  let resolve, calls = 0;
  const scheduler = createDriveScheduler(() => {
    calls++;
    return new Promise(done => { resolve = done; });
  }, timer);
  const reply = scheduler.start();
  timer.advance(230);
  scheduler.start();
  assert.equal(calls, 1);
  assert.equal(timer.pending(), null);
  scheduler.stop();
  resolve();
  await reply;
  assert.equal(timer.pending(), null);
  assert.equal(calls, 1);
});

test('stop cancels either type of wake, even if the callback was already dispatched', async () => {
  for (const duration of [10,150]) {
    const timer = clock(), starts = [];
    const scheduler = createDriveScheduler(at => { starts.push(at); timer.advance(duration); }, timer);
    await scheduler.start();
    const wake = timer.pending();
    scheduler.stop();
    scheduler.stop();
    assert.equal(timer.pending(), null);
    await wake.fn();
    await scheduler.start();
    assert.deepEqual(starts, [0]);
    assert.equal(timer.pending(), null);
  }
});

// Optional full replay: BOTBOX_WAYPOINT_INTERVALS=/path/to/BotBox-waypoint-intervals.csv node --test test_route_schedule.js
if (process.env.BOTBOX_WAYPOINT_INTERVALS) {
  test('replay all 2,065 recorded intervals on the scheduler with no timer jitter', async t => {
    const [head, ...lines] = readFileSync(process.env.BOTBOX_WAYPOINT_INTERVALS, 'utf8').trim().split(/\r?\n/);
    const rows = lines.map(line => line.split(',').map(Number));
    const column = name => rows.map(row => row[head.split(',').indexOf(name)]);
    const simulated = await replay(column('work_ms'));
    assert.equal(simulated.length, 2065);
    assert.deepEqual(simulated, column('work_ms').map(ms => Math.max(25,ms)));
    // The archived prediction was computed with the former 50 ms period.
    assert.deepEqual(await replay(column('work_ms'), {voiceMove:true}), column('model_interval_ms'));
    for (const [key, ms] of [['recorded', column('next_start_interval_ms')], ['idealized', simulated]]) {
      const hz = (1000 * ms.length / ms.reduce((a,b) => a + b)).toFixed(2);
      const p95 = ms.slice().sort((a,b) => a - b)[Math.ceil(ms.length * .95) - 1];
      t.diagnostic(`${key}: ${hz} Hz, p95 ${p95} ms, max ${Math.max(...ms)} ms, ${ms.filter(n => n > 90).length} over 90 ms`);
    }
  });
}

test('the 50 ms limit is strict, includes every gap, and resets per waypoint run', () => {
  const {waypointIntervals} = require('./route_runner.js');
  const count = waypointIntervals(), totals = {};
  count(100000000, totals);
  assert.deepEqual(totals, {});
  count(100049999, totals);
  assert.deepEqual(totals, {controlIntervals:1, controlMaxUs:49999, controlMisses50ms:0});
  count(100099999, totals);
  count(100251682, totals);
  count(100276682, totals);
  assert.deepEqual(totals, {controlIntervals:4, controlMaxUs:151683, controlMisses50ms:2});
  const next = {};
  waypointIntervals()(100300000, next);
  assert.deepEqual(next, {});
});
