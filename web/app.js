'use strict';

const element = id => document.getElementById(id);
const directionButtons = [...document.querySelectorAll('[data-dir]')];
const directions = new Set(directionButtons.map(button => button.dataset.dir));
const controllerId = Array.from(crypto.getRandomValues(new Uint8Array(6)), value => value.toString(16).padStart(2, '0')).join('');
const heldKeys = new Set();
const pointers = new Map();
const directionsByActivationKey = new Map();
let drive = null;
let enabledHere = false;
let actionPending = false;
let lastRequest = Promise.resolve();
let commandPending = false;
let sentMotion = false;
let stopPending = false;
let pin = '';
let lidarPoints = [];
let cameraFrame = 0;
let cameraReceived = 0;
let fullCamera = false;
let fastCameraResponses = 0;
let telemetryReceived = 0;
let cameraPixels = '';
let seenTopics = '';

function display(id, text, state) {
  const node = element(id);
  if (node.firstElementChild?.tagName === 'I') {
    node.lastChild.nodeValue = text;
  } else {
    node.textContent = text;
  }
  if (state) node.dataset.state = state;
}

async function getJSON(path, timeout = 1100) {
  const response = await fetch(path, {cache: 'no-store', signal: AbortSignal.timeout(timeout)});
  if (!response.ok) throw new Error('Connection unavailable');
  return response.json();
}

async function driveRequest(action, params = {}) {
  const response = await fetch('/api/drive/' + action, {
    method: 'POST',
    headers: {'Content-Type': 'application/json', 'X-DemoBot-Drive': '1'},
    body: JSON.stringify({id: controllerId, pin, ...params}),
    signal: AbortSignal.timeout(650),
  });
  const result = await response.json();
  if (!response.ok) throw new Error(result.error || 'Drive command failed');
  return result;
}

function heldDirections() {
  return new Set([...heldKeys, ...pointers.values(), ...directionsByActivationKey.values()]);
}

function canDrive() {
  return enabledHere && drive?.online && drive.armed && !drive.estop && !drive.fault && !actionPending;
}

function updateButtons() {
  const held = heldDirections();
  for (const button of directionButtons) {
    button.disabled = !canDrive();
    button.dataset.held = String(held.has(button.dataset.dir) && canDrive());
  }
  element('arm').disabled = !drive?.online || Boolean(drive.estop || drive.fault || enabledHere || actionPending);
  element('arm').textContent = enabledHere ? 'Web controls armed' : 'Arm web controls';
  element('stop').disabled = !drive || stopPending;
}

function showDrive(status) {
  drive = status;
  if (!drive?.online || !drive.armed || drive.estop || drive.fault) {
    enabledHere = false;
    clearDirections();
  }
  if (!status) {
    display('driveState', 'Offline', 'fault');
    display('driveHint', 'Waiting for the motor controller.');
    display('battery', '— V');
    display('wheelSpeed', '— RPM');
    element('speedRow').replaceChildren();
    updateButtons();
    return;
  }

  let [state, tone, hint] = ['Stopped', 'idle', 'Arm web controls, then hold an arrow to drive.'];
  if (!status.online) {
    [state, tone, hint] = ['Offline', 'fault', 'Motor controller is offline.'];
  } else if (status.estop) {
    [state, tone, hint] = ['E-stop', 'fault', 'Release the physical E-stop before arming.'];
  } else if (status.fault) {
    [state, tone, hint] = ['Fault', 'fault', 'Motor controller fault ' + status.fault + '.'];
  } else if (enabledHere) {
    [state, tone, hint] = ['Armed', 'live', 'Hold an arrow to drive. Release to stop moving.'];
  } else if (status.armed) {
    [state, tone, hint] = ['Motor armed', 'waiting', 'Arm web controls to drive from this page.'];
  }
  display('driveState', state, tone);
  display('driveHint', hint);
  display('battery', Number.isFinite(status.volts) ? status.volts.toFixed(1) + ' V' : '— V');
  display('wheelSpeed', status.rpm ? status.rpm.join(' / ') + ' RPM' : '— RPM');

  const row = element('speedRow');
  if (row.children.length !== status.levels.length) {
    row.replaceChildren(...status.levels.map((name, level) => {
      const button = document.createElement('button');
      button.type = 'button';
      button.textContent = name;
      button.addEventListener('click', () => changeSpeed(level));
      return button;
    }));
  }
  Array.from(row.children).forEach((button, level) => {
    button.disabled = !status.online || !enabledHere || actionPending;
    button.setAttribute('aria-pressed', String(level === status.level));
  });
  updateButtons();
}

function clearDirections() {
  heldKeys.clear();
  pointers.clear();
  directionsByActivationKey.clear();
  updateButtons();
}

function tickDrive() {
  if (commandPending || actionPending || stopPending) return;
  const direction = heldDirections();
  let v = 0;
  let w = 0;
  if (canDrive()) {
    v = Number(direction.has('ArrowUp')) - Number(direction.has('ArrowDown'));
    w = Number(direction.has('ArrowRight')) - Number(direction.has('ArrowLeft'));
    const divisor = Math.max(1, Math.abs(v) + Math.abs(w));
    v /= divisor;
    w /= divisor;
  }
  const moving = Boolean(v || w);
  if (!moving && !sentMotion) return;
  sentMotion = moving;
  commandPending = true;
  lastRequest = driveRequest('cmd', {v, w}).then(status => {
    if (moving && status.mine === false) {
      display('driveFeedback', 'Another controller currently has the drive.');
    } else {
      display('driveFeedback', '');
    }
    showDrive(status);
  }).catch(error => {
    enabledHere = false;
    clearDirections();
    display('driveFeedback', error.message);
  }).finally(() => {
    commandPending = false;
    if (sentMotion && (!canDrive() || !heldDirections().size)) tickDrive();
  });
}

async function arm() {
  if (element('arm').disabled) return;
  if (drive.pin && !pin) {
    pin = window.prompt('Enter the DemoBot drive PIN') || '';
    if (!pin) return;
  }
  actionPending = true;
  const stateBefore = drive;
  if (!stateBefore.armed) {
    // Only the operator's explicit Arm action can enable the existing drive service.
    clearDirections();
  }
  showDrive(drive);
  try {
    await lastRequest;
    if (stopPending) return;
    const arming = driveRequest('arm');
    lastRequest = arming.catch(() => {});
    let status = await arming;
    if (stopPending) return;
    for (let attempt = 0; !status.armed && attempt < 8; attempt++) {
      await new Promise(resolve => setTimeout(resolve, 100));
      if (stopPending) return;
      status = await getJSON('/api/drive/status');
    }
    if (stopPending) return;
    if (!status.armed || status.estop || status.fault) throw new Error(status.message || 'Motor controller did not arm');
    enabledHere = true;
    display('driveFeedback', '');
    showDrive(status);
  } catch (error) {
    if (error.message === 'Incorrect drive PIN') pin = '';
    display('driveFeedback', error.message);
  } finally {
    actionPending = false;
    showDrive(drive);
  }
}

async function changeSpeed(level) {
  if (!enabledHere || actionPending || stopPending) return;
  actionPending = true;
  clearDirections();
  const request = lastRequest.then(async () => {
    if (sentMotion) {
      sentMotion = false;
      await driveRequest('cmd', {v: 0, w: 0});
    }
    if (!stopPending) showDrive(await driveRequest('speed', {level}));
  });
  lastRequest = request.catch(error => display('driveFeedback', error.message));
  await lastRequest;
  actionPending = false;
  showDrive(drive);
}

async function stop() {
  if (stopPending) return;
  stopPending = true;
  enabledHere = false;
  sentMotion = false;
  clearDirections();
  try {
    await lastRequest;
    showDrive(await driveRequest('stop'));
    display('driveFeedback', '');
  } catch (error) {
    display('driveFeedback', 'Stop could not be confirmed. ' + error.message);
  } finally {
    stopPending = false;
    updateButtons();
  }
}

function releaseDirections() {
  clearDirections();
  tickDrive();
}

for (const button of directionButtons) {
  const direction = button.dataset.dir;
  button.addEventListener('pointerdown', event => {
    if (!canDrive() || event.button !== 0) return;
    event.preventDefault();
    pointers.set(event.pointerId, direction);
    button.setPointerCapture(event.pointerId);
    updateButtons();
    tickDrive();
  });
  for (const event of ['pointerup', 'pointercancel', 'lostpointercapture']) {
    button.addEventListener(event, pointer => {
      pointers.delete(pointer.pointerId);
      updateButtons();
      tickDrive();
    });
  }
  button.addEventListener('contextmenu', event => event.preventDefault());
}

window.addEventListener('keydown', event => {
  if (event.altKey || event.ctrlKey || event.metaKey || event.isComposing) return;
  const targetIsDirection = Boolean(event.target.dataset?.dir);
  if (event.key === 'Escape' || (event.key === ' ' && !event.target.closest?.('button,select,summary'))) {
    if (!event.repeat && drive) stop();
    event.preventDefault();
    return;
  }
  if (!canDrive() || event.target.closest?.('select, input, textarea')) return;
  if (directions.has(event.key)) {
    if (!event.repeat) heldKeys.add(event.key);
  } else if (targetIsDirection && (event.key === 'Enter' || event.key === ' ')) {
    if (!event.repeat) directionsByActivationKey.set(event.key, event.target.dataset.dir);
  } else {
    return;
  }
  event.preventDefault();
  updateButtons();
  tickDrive();
});
window.addEventListener('keyup', event => {
  const arrow = heldKeys.delete(event.key);
  const button = directionsByActivationKey.delete(event.key);
  if (arrow || button) {
    event.preventDefault();
    updateButtons();
    tickDrive();
  }
});
window.addEventListener('blur', releaseDirections);
window.addEventListener('pagehide', releaseDirections);
document.addEventListener('visibilitychange', () => {
  if (document.hidden) releaseDirections();
});
element('arm').addEventListener('click', arm);
element('stop').addEventListener('click', stop);
setInterval(tickDrive, 100);

const rangeRows = Array.from({length: 5}, (_, channel) => {
  const row = document.createElement('div');
  row.className = 'range-row';
  const name = document.createElement('span');
  name.textContent = 'Channel ' + channel;
  const value = document.createElement('span');
  value.className = 'range-value';
  value.textContent = '—';
  row.append(name, value);
  element('rangeList').append(row);
  return value;
});

function drawLidar() {
  const canvas = element('lidarPlot');
  const ctx = canvas.getContext('2d');
  const {width, height} = canvas.getBoundingClientRect();
  const ratio = window.devicePixelRatio || 1;
  canvas.width = Math.round(width * ratio);
  canvas.height = Math.round(height * ratio);
  ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
  const cx = width / 2;
  const cy = height / 2 + 8;
  const radius = Math.min(width, height) / 2 - 24;
  if (radius <= 0) return;
  const max = Number(element('lidarScale').value);
  const unit = radius / max;
  ctx.lineWidth = 1;
  ctx.strokeStyle = '#31414a';
  ctx.fillStyle = '#a9b6bd';
  ctx.font = '12px system-ui';
  ctx.textAlign = 'left';
  for (let ring = 1; ring <= 4; ring++) {
    const r = radius * ring / 4;
    ctx.beginPath();
    ctx.arc(cx, cy, r, 0, 2 * Math.PI);
    ctx.stroke();
    ctx.fillText((max * ring / 4) + ' m', cx + 5, cy - r + 13);
  }
  ctx.beginPath();
  ctx.moveTo(cx - radius, cy);
  ctx.lineTo(cx + radius, cy);
  ctx.moveTo(cx, cy - radius);
  ctx.lineTo(cx, cy + radius);
  ctx.stroke();
  ctx.textAlign = 'center';
  ctx.fillText('Sensor 0°', cx, cy - radius - 6);
  ctx.fillStyle = '#78ebca';
  for (const [angle, distance] of lidarPoints) {
    if (distance > max) continue;
    const rad = angle * Math.PI / 180;
    ctx.fillRect(cx + Math.sin(rad) * distance * unit - 1, cy - Math.cos(rad) * distance * unit - 1, 2.4, 2.4);
  }
  ctx.fillStyle = '#e6f4f0';
  ctx.beginPath();
  ctx.arc(cx, cy, 3, 0, 2 * Math.PI);
  ctx.fill();
}
new ResizeObserver(drawLidar).observe(element('lidarPlot'));
element('lidarScale').addEventListener('change', drawLidar);

function showThermal(thermal) {
  display('cpuTemp', Number.isFinite(thermal?.cpu_c) ? thermal.cpu_c.toFixed(1) : '—');
  display('imuTemp', Number.isFinite(thermal?.imu_c) ? thermal.imu_c.toFixed(1) : '—');
  const live = Boolean(thermal?.cpu_id || thermal?.imu_id);
  display('thermalState', live ? 'Live' : 'Waiting', live ? 'live' : 'waiting');
}

function showTelemetry(data) {
  window.dispatchEvent(new CustomEvent('demobot-telemetry', {detail: data}));
  display('connection', data ? 'Bot connected' : 'Bot offline', data ? 'live' : 'fault');
  display('rosStatus', data?.ros.online ? 'ROS 2 online' : 'ROS 2 waiting', data?.ros.online ? 'live' : 'waiting');
  if (data.lidar.id) {
    lidarPoints = data.lidar.points;
    drawLidar();
    display('lidarState', lidarPoints.length + ' points');
    const nearest = Math.min(...lidarPoints.map(point => point[1]));
    display('lidarNearest', Number.isFinite(nearest) ? nearest.toFixed(2) + ' m nearest' : '— nearest');
  } else {
    display('lidarState', lidarPoints.length ? 'Last scan · ' + lidarPoints.length + ' points' : 'Waiting for scan');
  }

  let responding = 0;
  rangeRows.forEach((node, channel) => {
    const reading = data?.ultrasonic[String(channel)];
    if (reading?.id && reading.state !== 'unavailable') responding++;
    node.textContent = reading?.state === 'live' ? reading.meters.toFixed(2) + ' m'
      : reading?.state === 'no_echo' ? 'No echo'
      : reading?.state === 'out_of_range' ? 'Out of range' : '—';
    node.dataset.state = reading?.state === 'live' ? 'live' : 'idle';
  });
  display('rangeStatus', responding ? responding + ' responding' : 'Waiting', responding ? 'live' : 'waiting');
  showThermal(data?.thermal);

  const names = data?.ros.topics || [];
  const topicsKey = names.join('\n');
  if (topicsKey !== seenTopics) {
    seenTopics = topicsKey;
    display('topicCount', names.length ? String(names.length) : '');
    element('topics').replaceChildren(...names.map(name => {
      const code = document.createElement('code');
      code.textContent = name;
      return code;
    }));
  }
}

async function loadCamera() {
  try {
    if (document.hidden) return;
    const start = performance.now();
    const full = fullCamera;
    const path = full ? '/api/camera.jpg' : '/api/camera-preview.jpg';
    const response = await fetch(path + '?after=' + cameraFrame, {cache: 'no-store', signal: AbortSignal.timeout(12000)});
    if (!response.ok) throw new Error('Waiting');
    if (response.status === 204) return;
    const frame = Number(response.headers.get('X-Frame-Id'));
    const newPixels = URL.createObjectURL(await response.blob());
    const candidate = new Image();
    candidate.src = newPixels;
    try {
      await candidate.decode();
    } catch (error) {
      URL.revokeObjectURL(newPixels);
      throw error;
    }
    const img = element('cameraImage');
    img.src = newPixels;
    if (cameraPixels) URL.revokeObjectURL(cameraPixels);
    cameraPixels = newPixels;
    cameraFrame = frame;
    cameraReceived = performance.now();
    img.hidden = false;
    element('cameraEmpty').hidden = true;
    display('cameraState', 'Live', 'live');
    display('cameraResolution', full ? '640 × 360' : '320 × 180');
    const elapsed = cameraReceived - start;
    if (full && elapsed > 900) {
      fullCamera = false;
      fastCameraResponses = 0;
    } else if (!full) {
      fastCameraResponses = elapsed < 300 ? fastCameraResponses + 1 : 0;
      fullCamera = fastCameraResponses >= 4;
    }
  } catch {
    fullCamera = false;
    fastCameraResponses = 0;
  } finally {
    setTimeout(loadCamera, 160);
  }
}

function checkFreshness() {
  const now = performance.now();
  if (cameraReceived && now - cameraReceived > 2400) {
    display('cameraState', now - cameraReceived > 12000 ? 'Last frame' : 'Delayed', 'waiting');
  }
  if (telemetryReceived && now - telemetryReceived > 3000) {
    const offline = now - telemetryReceived > 12000;
    display('connection', offline ? 'Bot offline' : 'Connection delayed', offline ? 'fault' : 'waiting');
    display('lidarState', lidarPoints.length ? 'Last scan · ' + lidarPoints.length + ' points' : 'Waiting for scan');
  }
}

async function pollTelemetry() {
  try {
    const data = await getJSON('/api/telemetry', 4700);
    telemetryReceived = performance.now();
    showTelemetry(data);
  } catch {
    if (!telemetryReceived) display('connection', 'Connecting', 'waiting');
    checkFreshness();
  } finally {
    setTimeout(pollTelemetry, 330);
  }
}

async function pollDrive() {
  try {
    const status = await getJSON('/api/drive/status');
    if (!actionPending && !commandPending && !stopPending) showDrive(status);
  } catch {
    showDrive(null);
  } finally {
    setTimeout(pollDrive, 650);
  }
}

setInterval(checkFreshness, 700);
pollTelemetry();
pollDrive();
loadCamera();
