'use strict';
const {test} = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const vm = require('node:vm');
const app = fs.readFileSync(require.resolve('./web/app.js'), 'utf8');
const html = fs.readFileSync(require.resolve('./web/index.html'), 'utf8');

function dashboard() {
  let clock = 5000;
  const nodes = {};
  const element = id => {
    assert.ok(html.includes('id="' + id + '"'), id + ' should be in the page');
    return nodes[id] ??= {dataset: {}, children: []};
  };
  const motor = {online:true, armed:false, rpm:[0,0], levels:[], volts:27};
  const context = {
    element, performance:{now:()=>clock}, Date:{now:()=>clock}, document:{hidden:false},
    window:{dispatchEvent(){}}, CustomEvent:class {}, checkCameraQuality(){},
    drive:null, driveOffset:null, driveOffsets:[], driveReceived:0, driveStale:false,
    enabledHere:false, stopPending:false, actionPending:false, commandPending:false,
    directionButtons:[], heldDirections:()=>new Set(), clearDirections(){},
    cameraReceived:0, cameraStream:null, telemetryStream:null, telemetryReceived:0,
    telemetryStamp:0, rangeRows:new Map(), lastScanCount:0, seenTopics:'', lidarRate:'', ultrasonicStop:'',
  };
  const part = (start, end) => app.slice(app.indexOf(start), app.indexOf(end, app.indexOf(start)));
  vm.runInNewContext(part('function display(', 'async function getJSON(')
      + part('let batteryLocked', 'function clearDirections(')
      + part('function observeClock(', 'function connectDrive(')
      + part('function showThermal(', 'const peopleButton =')
      + part('function checkFreshness()', "document.addEventListener("), context);
  return {
    nodes, raw:()=>context.showDrive(motor),
    tick(battery, lag=0) {
      clock += 50;
      context.showTelemetry({clock_ms:clock-lag, battery, drive:motor, ros:{}, ultrasonic:{}});
    },
    wait(ms) { clock += ms; context.checkFreshness(); },
  };
}

const pack = {state:'normal', profile:'8S LiFePO₄', volts:25.78, trend_v_min:-.13,
  auto_return:true, return_v:24.75, warn_v:25.1, critical_v:23.5, message:'Monitoring'};

test('header estimates charge and the details keep measured volts and trend', () => {
  const {nodes:n,tick} = dashboard();
  tick(pack);
  assert.equal(n.battery.textContent, '25.8 V · ≈30%');
  assert.equal(n.batteryVolts.textContent, '25.78 V');
  assert.match(n.battery.title, /Estimated/);
  assert.equal(n.batteryTrend.textContent, '-0.13 V/min');
  assert.equal(n.batteryProfile.textContent, pack.profile);
  assert.equal(n.batteryLimits.textContent, 'Low 25.1 V · Reserve 24.75 V · Critical 23.5 V');
  assert.equal(n.batteryReturn.textContent, 'Slow waypoints only');
  assert.equal(n.batteryAlert.hidden, true);
  tick({...pack, profile:null, auto_return:false, trend_v_min:null});
  assert.equal(n.battery.textContent, '25.8 V');
  assert.equal(n.batteryReturn.textContent, 'Off');
  assert.equal(n.batteryTrend.textContent, '—');
  assert.match(n.batteryLimits.textContent, /Provisional/);
});

test('alert, return and lock follow onboard policy, preserving Stop and ignoring raw acknowledgements', () => {
  const {nodes:n,tick,raw} = dashboard();
  tick({...pack, state:'low'});
  assert.equal(n.batteryAlert.hidden, false);
  assert.equal(n.batteryWarning.textContent, 'Low battery');
  assert.equal(n.arm.disabled, false);
  tick({...pack, state:'reserve', locked:true, returning:true});
  assert.equal(n.batteryWarning.textContent, 'Low battery · Returning home');
  tick({...pack, state:'critical', volts:22.13, locked:true, returning:true});
  raw();
  assert.equal(n.battery.textContent, '22.1 V · ≈5%');
  assert.equal(n.batteryAlert.dataset.state, 'fault');
  assert.match(n.batteryWarning.textContent, /Critical battery/);
  assert.equal(n.arm.disabled, true);
  assert.equal(n.stop.disabled, false);
  tick(pack);
  assert.equal(n.arm.disabled, false);
  assert.equal(n.batteryAlert.hidden, true);
});

test('lost stream, stale CAN voltage and missing policy cannot masquerade as live voltage or a live return', () => {
  const {nodes:n,tick,wait,raw} = dashboard();
  tick();
  assert.equal(n.battery.textContent, '27.0 V · ≈95%');
  assert.equal(n.batteryState.textContent, 'Voltage only');
  tick({...pack, state:'reserve', returning:true, locked:true});
  wait(1900);
  raw();
  assert.equal(n.batteryWarning.textContent, 'Battery data delayed');
  assert.equal(n.batteryMessage.textContent, 'Last reported 25.78 V.');
  assert.equal(n.battery.textContent, '— V');
  assert.equal(n.batteryReturn.textContent, '—');
  assert.equal(n.arm.disabled, true);
  tick(pack, 1850);
  assert.equal(n.arm.disabled, true);
  tick({...pack, state:'stale'});
  assert.equal(n.batteryTrend.textContent, '—');
  assert.equal(n.battery.textContent, '— V');
  tick();
  assert.equal(n.battery.textContent, '— V');
  tick(pack);
  assert.equal(n.battery.textContent, '25.8 V · ≈30%');
});

test('8S charge curve, upper clamp, invalid inputs, deadband and recovery', () => {
  const {nodes:n,tick} = dashboard();
  const read = volts => {tick({...pack,volts}); return n.battery.textContent;};
  for (const [volts, pct] of [[28.72,100],[27.2,100],[26.64,90],[26.4,80],[26,50],
                              [25.6,20],[25.4,20],[24,10],[19.72,0]]) {
    assert.ok(read(volts).endsWith('≈'+pct+'%'));
  }
  assert.equal(read(null),'— V');
  for (const bad of [NaN,0,31]) assert.ok(!read(bad).includes('%'));
  assert.match(read(26), /≈50%/);
  assert.match(read(26.04), /≈50%/);
  assert.match(read(26.05), /≈55%/);
  assert.match(read(26.03), /≈55%/);
  assert.match(read(26.01), /≈50%/);
});
