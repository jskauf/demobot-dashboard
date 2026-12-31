'use strict';

const element = id => document.getElementById(id);
const directionButtons = [...document.querySelectorAll('[data-dir]')];
const directions = new Set(directionButtons.map(button => button.dataset.dir));
const controllerId = Array.from(crypto.getRandomValues(new Uint8Array(6)), value => value.toString(16).padStart(2, '0')).join('');
const heldKeys = new Set();
const pointers = new Map();
const directionsByActivationKey = new Map();
let drive = null;
let driveReceived = 0;
let driveStale = false;
let driveSocket = null;
let driveOffset = null;
let driveOffsets = [];
let enabledHere = false;
let webArmSession = null;
let actionPending = false;
let lastRequest = Promise.resolve();
let commandPending = false;
let ultrasonicStop = '';
let sentMotion = false;
let stopPending = false;
let pin = '';
let lidarPoints = [];
let cameraFrame = 0;
let cameraReceived = 0;
let cameraStream = null;
let cameraStreamActivity = 0;
let cameraVisible = false;
let telemetryStream = null;
let telemetryConnecting = 0;
let lastScanCount = 0;
let lidarRate = '';
let telemetryReceived = 0;
let telemetryStamp = 0;
let snapshotClocks = [];
let streamReceived = -Infinity;
let lastClockProbe = -Infinity;
let snapshotPending = false;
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
  const response = await fetch(path, {cache: 'no-store', priority: 'high', signal: AbortSignal.timeout(timeout)});
  if (!response.ok) throw new Error('Connection unavailable');
  return response.json();
}

async function driveRequest(action, params = {}) {
  const response = await fetch('/api/drive/' + action, {
    method: 'POST',
    headers: {'Content-Type': 'application/json', 'X-DemoBot-Drive': '1'},
    body: JSON.stringify({id: controllerId, pin, time_ms: Math.round(Date.now() + (driveOffset || 0)), ...params}),
    signal: AbortSignal.timeout(action === 'cmd' ? 650 : 2200),
  });
  const result = await response.json();
  if (!response.ok) throw new Error(result.error || 'Drive command failed');
  driveReceived = performance.now();
  driveStale = false;
  return result;
}

// The Pi owns an accepted waypoint route. Page lifecycle events only release manual inputs.
let routeRevision = 0;
let routeLink = null;
function setRouteLink(available) {
  if (routeLink === available) return;
  routeLink = available;
  window.dispatchEvent(new CustomEvent('demobot-route-link', {detail: {available}}));
}

async function routeRequest(action, options) {
  const revision = ++routeRevision;
  const response = await fetch('/api/route/' + action, options ? {
    method: 'POST',
    headers: {'Content-Type': 'application/json', 'X-DemoBot-Drive': '1'},
    body: JSON.stringify(options),
    signal: AbortSignal.timeout(4000),
  } : {cache: 'no-store', signal: AbortSignal.timeout(1500)});
  const state = await response.json();
  if (!response.ok) throw new Error(state.error || 'Waypoint service unavailable');
  if (revision === routeRevision) {
    followRouteAt = performance.now();
    setRouteLink(true);
    window.dispatchEvent(new CustomEvent('demobot-route', {detail: state}));
  }
  return state;
}

let routeActions = 0;
async function changeRoute(action, options) {
  window.personFollow?.cancel('Route selected');
  routeActions++;
  try {
    return await routeRequest(action, options);
  } finally {
    routeActions--;
  }
}
window.robotRoute = {
  start: options => changeRoute('start', {...options, id: controllerId, pin}),
  stop: () => changeRoute('stop', {}),
};
async function pollRoute() {
  if (!document.hidden && !routeActions) {
    const revision = routeRevision + 1;
    try { await routeRequest('status'); }
    catch { if (revision === routeRevision) setRouteLink(false); }
  }
  setTimeout(pollRoute, 350);
}

// Listening follows the drive armed by this tab and the operator’s current waypoint selection.
let voiceSession = null;
let voiceStatus = null;
let voiceBusy = false;
let voiceConnected = false;
let voiceError = '';
let voicePollEpoch = 0;
let voicePollTimer = 0;
let voicePollPending = false;
let voiceWanted = false;
let voiceNeedsBinding = false;
let voiceOperatorEpoch = 0;

const voiceStorageKey = 'demobot.onboardVoice.v1';

function readOnboardVoice() {
  try {
    const value = JSON.parse(window.localStorage.getItem(voiceStorageKey));
    if (value && /^[a-z0-9]{8,12}$/.test(value.owner) && /^[a-f0-9]{16,64}$/.test(value.draftId) &&
        /^[a-f0-9]{48}$/.test(value.lease) && ['control', 'test'].includes(value.mode)) return value;
  } catch { /* Site storage can be unavailable in private browsing. */ }
  return null;
}

function clearOnboardVoice(session) {
  if (readOnboardVoice()?.draftId !== session.draftId) return;
  try { window.localStorage.removeItem(voiceStorageKey); } catch {}
}

function recoverOnboardVoice() {
  if (voiceBusy || voiceSession) return;
  const saved = readOnboardVoice();
  if (!saved) return;
  voiceWanted = saved.mode;
  voiceNeedsBinding = false;
  voiceSession = {...saved, onboard: true, restored: true, authorized: false, cancelling: saved.disablePending === true};
}

function authFields(session) {
  return {id: session.owner, draftId: session.draftId, lease: session.lease};
}

async function voiceRequest(action, body, keepalive = false, timeout = action === 'enable' ? 5000 : 1200) {
  const opts = {cache: 'no-store', signal: AbortSignal.timeout(timeout)};
  if (body) Object.assign(opts, {method: 'POST', keepalive,
    headers: {'Content-Type': 'application/json', 'X-DemoBot-Drive': '1'}, body: JSON.stringify(body)});
  const response = await fetch('/api/voice/' + action, opts);
  const state = await response.json();
  if (!response.ok) {
    const error = new Error(state.error || state.reason || 'Voice service unavailable');
    error.status = response.status;
    throw error;
  }
  return state;
}

function voiceCanMove() {
  return canDrive() && !window.savedMaps?.navigationBlocked && !window.waypointNavigation?.isRunning() && [0, 1].includes(drive?.level) &&
    drive.rpm?.length === 2 && drive.rpm.every(rpm => rpm === 0) && (!drive.driver || drive.driver === 'web:' + controllerId) &&
    !heldDirections().size && !sentMotion && !document.hidden;
}

function voiceSelectionChanged() {
  if (voiceWanted === 'control' && !voiceSession?.restored) voiceNeedsBinding = true;
}

function voiceBindingKey(selection) {
  if (!selection) return JSON.stringify([drive.level]);
  const {goals, first, level, loopToStart, mapTicket, startPose} = selection;
  return JSON.stringify([level, goals, first, loopToStart, mapTicket, first ? startPose : null]);
}

function renderVoice() {
  const toggle = element('voiceToggle');
  if (!toggle) return;
  const state = voiceStatus || {};
  const on = Boolean(state.enabled);
  const activeHere = Boolean(voiceSession);
  const otherPage = on && !activeHere;
  const label = {off: 'Off', starting: 'Starting microphone', listening: 'Listening', awake: 'Awake', spinning: 'Turning', moving: 'Moving', error: 'Microphone error'};
  display('voiceState', voiceConnected ? label[state.state] || (on ? 'Listening' : 'Off') : 'Unavailable',
    !voiceConnected || state.state === 'error' ? 'fault' : on ? 'live' : 'idle');
  const testing = activeHere && voiceSession.mode === 'test';
  toggle.disabled = voiceBusy || (!voiceConnected && !activeHere) || otherPage;
  toggle.textContent = activeHere && !testing ? 'Disable voice control' : otherPage ? 'Enabled on another page' : 'Enable voice control';
  toggle.setAttribute('aria-pressed', String(activeHere && !testing));
  const test = element('voiceMicTest');
  if (test) {
    test.hidden = activeHere && !testing || otherPage;
    test.disabled = voiceBusy || !voiceConnected;
    test.textContent = testing ? 'End mic test' : 'Mic test only';
    test.setAttribute('aria-pressed', String(testing));
  }
  const selected = window.waypointNavigation?.voiceSelection?.();
  const count = selected?.count || 0;
  const canAuthorize = voiceCanMove();
  const route = count === 1 ? '1 waypoint' : count + ' waypoints';
  const selection = count ? route + (selected.loopToStart ? ' · loop to start' : '') : 'No waypoints selected';
  const enrolled = voiceSession?.count;
  const savedSelection = enrolled ? enrolled + (enrolled === 1 ? ' waypoint' : ' waypoints') + (voiceSession.loop ? ' · loop to start' : '') : 'Route';
  const routeLabel = state.routeSelected ? (otherPage ? 'Route selected on another page' : savedSelection + ' on BotBox') : selection;
  let detail = on ? 'Listening only' : 'Voice arms the drive. “Hey BotBox” can cause movement.';
  if (on && activeHere && voiceNeedsBinding && canAuthorize) detail = 'Updating voice selection';
  if (state.driveAuthorized) detail = '“Hey BotBox” can move the robot.';
  display('voiceRoute', (count || state.routeSelected || on) ? routeLabel + ' · ' + detail : detail);
  display('voiceFeedback', voiceError);
  for (const [i, name] of ['Left', 'Right'].entries()) {
    const db = voiceConnected && on ? (i ? state.signal?.noiseDb : state.levels?.[0]) : null;
    const available = Number.isFinite(db);
    element('voice' + name).value = available ? Math.max(-96, Math.min(0, db)) : -96;
    display('voice' + name + 'Value', available ? Math.round(db) + ' dBFS' : '—');
  }
  display('voicePhrase', on ? (state.phrase || 'Waiting for speech…') : '—');
  if (element('voiceQuality')) {
    const health = [];
    if (on && state.signal?.clipping) health.push('Mic clipping');
    if (state.audioGaps) health.push(state.audioGaps + (state.audioGaps === 1 ? ' audio gap' : ' audio gaps'));
    if (on && state.recognition?.earlyStop) health.push('Stop detected early');
    else if (on && state.recognition?.endpoint === 'quiet' && Number.isFinite(state.recognition?.endpointMs))
      health.push('Speech end delay ' + state.recognition.endpointMs + ' ms');
    else if (!on && (state.accepted || state.rejected))
      health.push('Last session · ' + (state.accepted || 0) + ' accepted · ' + (state.rejected || 0) + ' rejected');
    display('voiceQuality', voiceConnected ? health.join(' · ') : '');
  }
  const continuity = element('voiceContinuity');
  if (continuity) continuity.textContent = state.persistent || state.supportsOnboardVoice
    ? 'Listens after this tab closes. Press Stop to end listening.'
    : 'Keep this tab visible. Routes continue if you close it.';
  const event = typeof state.lastEvent === 'string' ? state.lastEvent : state.lastEvent?.message;
  display('voiceEvent', [event, state.reason].filter((item, i, items) => item && items.indexOf(item) === i).join(' · '));
}

async function beginVoice(authorizeMotion) {
  if (!voiceWanted || document.hidden) return;
  const authorized = authorizeMotion && voiceWanted === 'control';
  if (authorized && !voiceCanMove()) throw new Error('Voice activation cancelled · drive unavailable');
  const selected = window.waypointNavigation?.voiceSelection?.();
  const route = authorized ? selected?.options : null;
  const session = {draftId: Array.from(crypto.getRandomValues(new Uint8Array(12)), n => n.toString(16).padStart(2, '0')).join(''),
    owner: controllerId, mode: voiceWanted, count: route?.goals.length || 0, loop: Boolean(route?.loopToStart),
    wantsOnboard: Boolean(voiceStatus?.supportsOnboardVoice), onboard: false, lease: null, authorized, binding: authorized ? voiceBindingKey(route) : null, cancelling: false};
  voiceSession = session;
  const body = {id: controllerId, draftId: session.draftId, driveAuthorized: session.authorized};
  if (session.wantsOnboard) body.persistent = true;
  if (session.authorized) Object.assign(body, {pin, level: drive.level}, route || {});
  session.leaseUntil = performance.now() + 1800;
  const result = await voiceRequest('enable', body);
  if (voiceSession !== session || session.cancelling) return;
  session.lease = result.lease;
  if (authorized && !voiceCanMove()) {
    await endVoice();
    throw new Error('Voice activation cancelled · drive unavailable');
  }
  if (session.wantsOnboard) {
    // Save before confirming so a reply lost after the onboard commit is recoverable.
    const {owner, draftId, lease, mode, count, loop} = session;
    try { window.localStorage.setItem(voiceStorageKey, JSON.stringify({owner, draftId, lease, mode, count, loop})); }
    catch { await endVoice(); throw new Error('Allow site storage to keep and manage onboard voice'); }
  }
  let confirmed;
  try { confirmed = await renewVoice(session); }
  catch (error) {
    if (!session.wantsOnboard || (error.status >= 400 && error.status < 500)) throw error;
    session.onboard = true;
    voiceConnected = false;
    voiceError = 'Checking whether BotBox received the voice confirmation…';
    return;
  }
  if (voiceSession !== session || session.cancelling) return;
  session.onboard = Boolean(confirmed.persistent);
  if (session.wantsOnboard && !session.onboard) clearOnboardVoice(session);
  session.authorized = Boolean(confirmed.driveAuthorized);
  voiceStatus = confirmed;
  voiceConnected = true;
  // A fresh grid may briefly leave the local planner without a preview.
  if (authorized && !route && selected?.pending) voiceSelectionChanged();
}

async function renewVoice(session) {
  for (let attempt = 0; attempt < 2; attempt++) {
    const sent = performance.now();
    const remaining = Math.floor(session.leaseUntil - sent);
    if (voiceSession !== session || session.cancelling || document.hidden || remaining < 50) throw new Error('Voice session expired');
    try {
      const state = await voiceRequest('refresh', authFields(session),
        false, Math.min(550, remaining));
      session.leaseUntil = sent + 1800;
      return state;
    } catch (error) {
      if (attempt || (error.status >= 400 && error.status < 500)) throw error;
    }
  }
}

async function endVoice(keepalive = false) {
  const session = voiceSession;
  if (!session) return;
  session.cancelling = true;
  voicePollEpoch++;
  const saved = readOnboardVoice();
  if (saved?.draftId === session.draftId && !saved.disablePending) {
    try { window.localStorage.setItem(voiceStorageKey, JSON.stringify({...saved, disablePending: true})); } catch {}
  }
  const state = await voiceRequest('disable', authFields(session), keepalive);
  clearOnboardVoice(session);
  if (voiceSession === session) {
    voiceSession = null;
    voiceStatus = state;
  }
}

// An edit may proceed only after the robot confirms that the previous motion grant is gone.
async function revokeVoiceMotion() {
  if (voiceBusy && voiceWanted) return false;
  // A reopened page can prepare a draft without replacing the route already stored on BotBox.
  if (voiceSession?.restored && !canDrive()) return true;
  voiceNeedsBinding = false;
  if (!voiceSession?.authorized) return true;
  voiceBusy = true;
  voicePollEpoch++;
  renderVoice();
  let revoked = false;
  try {
    await endVoice();
    revoked = true;
    await beginVoice(false);
    voiceError = '';
  } catch (error) {
    voiceError = (revoked ? 'Microphone restart failed. ' : 'Voice disable unconfirmed. ') + error.message;
  } finally {
    voiceBusy = false;
    renderVoice();
  }
  return revoked;
}

window.robotVoice = {
  selectionChanged: voiceSelectionChanged,
  revokeMotion: revokeVoiceMotion,
  discardDraft() {
    if (voiceSession?.authorized && !voiceSession.restored) {
      voiceWanted = false;
      voiceNeedsBinding = false;
      void endVoice().then(renderVoice).catch(error => {
        voiceError = 'Voice disable unconfirmed. ' + error.message;
        renderVoice();
      });
    }
  },
};
async function prepareVoiceDrive(epoch) {
  const [state, motor] = await Promise.all([getJSON('/api/route/status'), getJSON('/api/drive/status')]);
  if (epoch !== voiceOperatorEpoch || document.hidden || stopPending) throw new Error('Voice activation cancelled');
  if (window.savedMaps?.navigationBlocked) throw new Error('Wait for the saved map position to be verified');
  if (state.running) throw new Error('A waypoint route is already running');
  if (!motor?.online || motor.estop || motor.fault) throw new Error('Drive unavailable · check the Drive card');
  if (![0, 1].includes(motor.level)) throw new Error('Select Slow or Medium for voice control');
  if (!Array.isArray(motor.rpm) || motor.rpm.length !== 2 || motor.rpm.some(rpm => rpm !== 0) ||
      heldDirections().size || sentMotion || actionPending) throw new Error('Park the robot before enabling voice control');
  if (motor.driver && motor.driver !== 'web:' + controllerId) throw new Error('Another controller has the drive');
  showDrive(motor);
  if (!canDrive()) {
    if (!voiceStatus?.supportsVoiceArm) throw new Error('Arm web controls in Drive first');
    const error = await arm(true);
    if (error) throw new Error(error);
  }
  if (epoch !== voiceOperatorEpoch || !voiceCanMove()) throw new Error('Voice activation cancelled · drive unavailable');
}

async function changeVoice(mode = 'control', rebind = false) {
  window.personFollow?.cancel('Voice selected');
  if (voiceBusy) return;
  const epoch = voiceOperatorEpoch;
  voiceBusy = true;
  voicePollEpoch++;
  voiceError = '';
  renderVoice();
  const existingTest = voiceWanted === 'test' ? voiceSession : null;
  try {
    const disabling = !rebind && voiceSession && voiceSession.mode === mode;
    if (!disabling && mode === 'control' && !rebind) await prepareVoiceDrive(epoch);
    if (epoch !== voiceOperatorEpoch) return;
    voiceWanted = disabling ? false : mode;
    voiceNeedsBinding = false;
    if (voiceSession) await endVoice();
    if (voiceWanted && epoch === voiceOperatorEpoch) await beginVoice(mode === 'control');
  } catch (error) {
    voiceError = error.message;
    if (existingTest && voiceSession === existingTest && !existingTest.cancelling &&
        (epoch === voiceOperatorEpoch || (existingTest.onboard && voiceWanted === 'test'))) return;
    voiceWanted = voiceNeedsBinding = false;
    if (voiceSession) {
      try { await endVoice(); } catch { /* Lease expiry also revokes the grant. */ }
    }
  } finally {
    voiceBusy = false;
    renderVoice();
  }
}

async function applyVoiceSelection() {
  if (voiceWanted !== 'control' || !voiceNeedsBinding || voiceBusy || !voiceSession?.lease || voiceSession.cancelling || !voiceCanMove()) return;
  const selected = window.waypointNavigation?.voiceSelection?.();
  if (selected?.pending && !selected.options) return;
  if (voiceSession.binding === voiceBindingKey(selected?.options)) {
    voiceNeedsBinding = false;
    return;
  }
  await changeVoice('control', true);
}

async function pollVoice() {
  if (voicePollPending) return;
  clearTimeout(voicePollTimer);
  voicePollPending = true;
  const epoch = voicePollEpoch;
  if (!document.hidden && !voiceBusy) {
    recoverOnboardVoice();
    const s = voiceSession;
    try {
      const renew = s?.lease && !s.cancelling;
      if (s?.onboard && s.cancelling) await endVoice();
      const state = renew ? (s.onboard ? await voiceRequest('refresh', authFields(s)) : await renewVoice(s)) : await voiceRequest('status');
      if (epoch === voicePollEpoch) {
        voiceConnected = true;
        window.followDrive?.voiceUpdate();
        voiceStatus = state;
        if (s?.onboard && state.persistent) {
          s.authorized = Boolean(state.driveAuthorized);
          voiceError = '';
        }
        if (!state.enabled) {
          if (s) clearOnboardVoice(s);
          voiceSession = null;
          voiceWanted = voiceNeedsBinding = false;
        }
      }
    } catch (error) {
      if (epoch === voicePollEpoch) {
        voiceConnected = false;
        if (s?.onboard && s === voiceSession) {
          if (error.status === 409 || error.status === 403) {
            clearOnboardVoice(s);
            voiceSession = null;
            voiceWanted = voiceNeedsBinding = false;
            voiceError = 'The onboard voice session ended';
          } else voiceError = 'Voice status delayed · reconnecting to BotBox';
        } else if (voiceSession) {
          voiceWanted = voiceNeedsBinding = false;
          // Never renew or automatically recreate a session whose grant was lost.
          voiceSession.cancelling = true;
          try { await endVoice(); } catch { /* Status polling confirms expiry. */ }
        }
      }
    }
    await applyVoiceSelection();
    renderVoice();
  }
  voicePollPending = false;
  voicePollTimer = setTimeout(pollVoice, voiceSession || voiceStatus?.enabled ? 420 : 1200);
}
element('voiceToggle')?.addEventListener('click', () => changeVoice('control'));
element('voiceMicTest')?.addEventListener('click', () => changeVoice('test'));
function leaveVoicePage() {
  // Confirmed onboard listening has no page lease. Only an explicit Stop or Disable revokes it.
  voiceOperatorEpoch++;
  if (voiceSession?.onboard || (voiceSession?.wantsOnboard && voiceSession?.lease)) return;
  voiceWanted = voiceNeedsBinding = false;
  if (voiceSession) void endVoice(true).catch(() => {});
}
window.addEventListener('pagehide', leaveVoicePage);
document.addEventListener('visibilitychange', () => { if (document.hidden) leaveVoicePage(); else void pollVoice(); });

function heldDirections() {
  return new Set([...heldKeys, ...pointers.values(), ...directionsByActivationKey.values()]);
}

function canDrive() {
  return enabledHere && !document.hidden && !driveStale && performance.now() - driveReceived < 2400 && drive?.online && drive.armed && !drive.estop && !drive.fault && !actionPending;
}

let batteryLocked = false;
let batteryReport = null;
let batteryRendered = '';
let lastBatteryReading = '';

// Voltage-only estimate for the specified 8S LiFePO4 pack (see CONTROL.md).
// EcoFlow's 24 V resting curve, not a BMS measurement or a drive input.
// https://energy.ecoflow.com/au/blog/lithium-battery-voltage-chart
const chargeCurve = [[20,0], [24,10], [25.6,20], [25.76,30], [26,50],
                     [26.24,70], [26.4,80], [26.64,90], [27.2,100]];
let lastCharge = null;
function estimateCharge(volts) {
  if (!Number.isFinite(volts) || volts <= 0 || volts > 29.5) return null;
  if (volts <= chargeCurve[0][0]) return 0;
  for (let i = 1; i < chargeCurve.length; ++i) {
    const [v1, p1] = chargeCurve[i];
    if (volts <= v1) {
      const [v0, p0] = chargeCurve[i-1];
      return p0 + (volts-v0) * (p1-p0) / (v1-v0);
    }
  }
  return 100;
}

function showChargeBadge(volts, knownPack = true) {
  const pct = knownPack ? estimateCharge(volts) : null;
  // Five-point steps and a small deadband keep sag from flickering at boundaries.
  if (pct === null) lastCharge = null;
  else if (lastCharge === null || Math.abs(lastCharge-pct) >= 3.5)
    lastCharge = 5 * Math.round(pct / 5);
  const label = Number.isFinite(volts) ? volts.toFixed(1) + ' V' : '— V';
  const badge = element('battery');
  const text = lastCharge === null ? label : label + ' · ≈' + lastCharge + '%';
  if (badge.textContent !== text) {
    badge.textContent = text;
    badge.title = lastCharge === null ? 'Charge estimate unavailable' :
      'Estimated from 8S LiFePO₄ voltage. Charging can read high and driving can read low.';
  }
}

// Only public telemetry carries the onboard policy. A command acknowledgement
// can contain raw volts but must never clear a warning or a drive lock.
function showBattery(data, delayed = false) {
  if (data?.battery && !delayed) {
    batteryReport = data.battery;
    if (batteryLocked !== Boolean(batteryReport.locked)) {
      batteryLocked = Boolean(batteryReport.locked);
      updateButtons();
    }
  }
  const b = batteryReport || {};
  const legacy = !batteryReport && data?.drive?.online && Number.isFinite(data.drive.volts);
  const stale = delayed || (batteryReport && !data?.battery) || b.state === 'stale' || data?.drive?.online === false;
  const state = stale ? 'stale' : legacy ? 'legacy' : b.state || 'unknown';
  const volts = stale ? null : legacy ? data.drive.volts : b.volts;
  const value = Number.isFinite(volts) ? volts.toFixed(2) + ' V' : '— V';
  if (Number.isFinite(volts)) lastBatteryReading = value;
  const trend = !stale && Number.isFinite(b.trend_v_min) ? b.trend_v_min.toFixed(2) + ' V/min' : '—';
  const signature = [state, value, trend, b.message, b.returning, b.locked, b.profile, b.auto_return,
                     b.warn_v, b.return_v, b.critical_v].join('|');
  if (signature === batteryRendered) return;
  batteryRendered = signature;

  const returning = !stale && b.returning && state !== 'critical';
  const status = returning ? 'Returning home' : ({
    low: 'Low battery', reserve: 'Battery reserve', critical: 'Critical battery',
    normal: 'Normal', stale: 'Battery data delayed', legacy: 'Voltage only',
  })[state] || 'Waiting';
  const warn = stale || returning || batteryLocked || ['low', 'reserve', 'critical'].includes(state);
  const tone = state === 'critical' || (batteryLocked && !returning && !stale) ? 'fault'
    : !warn && state === 'normal' ? 'live' : 'waiting';
  showChargeBadge(volts, legacy || (b.profile === '8S LiFePO₄' && state !== 'unknown'));
  element('batteryLink').dataset.state = tone;
  display('batteryVolts', value);
  display('batteryTrend', trend);
  display('batteryState', status, tone);
  display('batteryProfile', b.profile || (batteryReport ? 'Pack unconfirmed' : ''));
  display('batteryReturn', !batteryReport || stale ? '—' : b.auto_return ? 'Slow waypoints only' : 'Off');
  display('batteryMessage', stale ? (lastBatteryReading ? 'Last reported ' + lastBatteryReading + '.' : 'Waiting for fresh battery data.')
    : legacy ? 'Battery monitoring unavailable.' : b.message || 'Waiting for a voltage reading.');
  const limits = [['Low', b.warn_v], ['Reserve', b.return_v], ['Critical', b.critical_v]]
    .filter(([, v]) => Number.isFinite(v)).map(([name, v]) => name + ' ' + Number(v.toFixed(2)) + ' V');
  display('batteryLimits', (!b.profile && limits.length ? 'Provisional · ' : '') + limits.join(' · '));
  const alert = element('batteryAlert');
  alert.hidden = !warn;
  alert.dataset.state = tone;
  const warning = returning ? 'Low battery · Returning home'
    : batteryLocked && !stale ? status + ' · Arming blocked' : status;
  if (element('batteryWarning').textContent !== warning) display('batteryWarning', warning);
  display('batteryReading', stale ? '' : value);
}

function updateButtons() {
  const held = heldDirections();
  for (const button of directionButtons) {
    button.disabled = !canDrive();
    button.dataset.held = String(held.has(button.dataset.dir) && canDrive());
  }
  element('arm').disabled = batteryLocked || driveStale || !drive?.online || Boolean(drive.estop || drive.fault || enabledHere || actionPending);
  element('arm').textContent = enabledHere ? 'Web controls armed' : 'Arm web controls';
  element('stop').disabled = !drive || stopPending;
}

function showDrive(status) {
  drive = status;
  if (!drive?.online || !drive.armed || drive.estop || drive.fault || (enabledHere && drive.web_arm_session !== webArmSession)) {
    enabledHere = false;
    clearDirections();
  }
  if (!status) {
    display('driveState', 'Offline', 'fault');
    display('driveHint', 'Waiting for the motor controller.');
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
  } else if (ultrasonicStop) {
    [state, tone, hint] = ['Proximity stop', 'waiting', ultrasonicStop];
  } else if (batteryLocked && !status.armed) {
    [state, tone, hint] = ['Battery lock', 'fault', 'Check battery status before arming.'];
  } else if (enabledHere) {
    [state, tone, hint] = ['Armed', 'live', 'Hold an arrow to drive. Release to stop moving.'];
  } else if (status.armed) {
    [state, tone, hint] = ['Motor armed', 'waiting', 'Arm web controls to drive from this page.'];
  }
  display('driveState', state, tone);
  display('driveHint', hint);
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
    button.disabled = !canDrive();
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

function observeClock(clock) {
  if (!Number.isFinite(clock)) return;
  const now = Date.now();
  driveOffsets = driveOffsets.filter(sample => now - sample[0] < 8000);
  driveOffsets.push([now, clock - now]);
  driveOffset = Math.max(...driveOffsets.map(sample => sample[1]));
}

function connectDrive() {
  if (document.hidden || driveSocket) return;
  let socket;
  try {
    socket = new WebSocket('ws://' + location.hostname + ':8092/drive');
  } catch {
    return;
  }
  driveSocket = socket;
  let opened = false;
  socket.onopen = () => { opened = true; };
  socket.onmessage = event => {
    const packet = JSON.parse(event.data);
    observeClock(packet.clock_ms);
    if (packet.error) {
      window.personFollow?.cancel(packet.error);
      if (packet.error.startsWith('Ultrasonic stop')) clearDirections();
      display('driveFeedback', packet.error);
      return;
    }
    if (!packet.status) return;
    driveReceived = performance.now();
    driveStale = false;
    if (!actionPending && !stopPending) showDrive(packet.status);
    if (packet.status.mine === false && sentMotion) {
      window.personFollow?.cancel('Drive in use');
      display('driveFeedback', 'Another controller currently has the drive.');
    } else if (enabledHere) {
      display('driveFeedback', '');
    }
  };
  socket.onclose = () => {
    driveSocket = null;
    window.personFollow?.cancel('Drive link lost');
    if (opened && sentMotion) {
      driveStale = true;
      sentMotion = false;
      clearDirections();
      display('driveFeedback', 'Drive link disconnected. Waiting for fresh motor status.');
    }
    if (!document.hidden) setTimeout(connectDrive, 500);
  };
}

let followRouteAt = -Infinity, followVoiceAt = -Infinity;
let piFollow = null;
async function followPost(action, data, timeout=350) {
  const reply = await fetch('/api/follow/'+action, {
    method:'POST',headers:{'Content-Type':'application/json','X-DemoBot-Drive':'1'},
    body:JSON.stringify(data),priority:'high',cache:'no-store',keepalive:action==='stop',
    signal:AbortSignal.timeout(timeout)
  });
  const result = await reply.json();
  if (!reply.ok) throw new Error(result.error || 'Follow unavailable');
  return result;
}
function endPiFollow() {
  const session=piFollow;
  if (!session) return;
  piFollow=null;
  clearInterval(session.timer);
  // The Pi will brake and retire this key even if this last message is lost.
  const warn=()=>{if(!piFollow) display('driveFeedback','Follow stop unconfirmed. Check the drive.');};
  void followPost('stop',{key:session.key},700).then(state=>{
    if(state.brakeAck===false || state.active)warn();
  }).catch(warn);
}
async function superviseFollow(s) {
  if (s!==piFollow || !s.started || s.pending) return;
  const issue=window.followDrive.issue();
  if (issue) return window.personFollow.cancel(issue);
  const beat=++s.beat;
  s.pending=beat;
  try {
    // The existing protocol names its motion-enable bit "focused".
    // Only a visible, connected page with a valid arm session gets here.
    const status=await followPost('beat',{key:s.key,beat,focused:!document.hidden,
      sent:Math.round(Date.now()+driveOffset)},240);
    if (piFollow!==s || beat!==s.beat) return;
    if (!status.active) return window.personFollow.cancel(status.reason || 'Following stopped');
    s.last=performance.now();
    s.update(status);
  } catch(e) {
    if (piFollow===s && beat===s.beat && (performance.now()-s.last>=300 || e.name!=='TimeoutError'))
      window.personFollow.cancel(e.name==='TimeoutError'?'Follow supervision delayed':e.message);
  } finally {
    if (s.pending===beat) s.pending=0;
  }
}
window.followDrive = {
  medium: () => changeSpeed(1, true),
  async begin(update) {
    if (piFollow) throw Error('Follow already active');
    const s=piFollow={key:Array.from(crypto.getRandomValues(new Uint8Array(16)),v=>v.toString(16).padStart(2,'0')).join(''),
      beat:0,started:false,update};
    try {
      const status=await followPost('start',{key:s.key,arm:webArmSession,id:controllerId,pin,
        spacing:Number(element('uwbSpacing').value),height:Math.abs(Number(element('uwbTagHeight').value)-Number(element('uwbBoardHeight').value))},1000);
      if (piFollow!==s) return;
      if (!status.active) throw Error(status.reason || 'Follow unavailable');
      s.started=true;
      s.last=performance.now();
      s.timer=setInterval(()=>superviseFollow(s),100);
      void superviseFollow(s);
    } catch(e) {
      if (piFollow===s) {
        endPiFollow();
        throw e;
      }
    }
  },
  end:endPiFollow,
  voiceUpdate() { followVoiceAt = performance.now(); },
  issue(start = false) {
    const t = performance.now();
    if (!canDrive() || !webArmSession || drive.web_arm_session !== webArmSession || stopPending)
      return 'Arm web controls first';
    if (!start && drive.level !== 1) return 'Follow requires Medium';
    if (drive.driver && drive.driver !== 'web:' + controllerId) return 'Drive already in use';
    if (start && (sentMotion || drive.rpm?.length !== 2 || !drive.rpm.every(r => r === 0))) return 'Park before following';
    if (heldDirections().size || commandPending || actionPending) return 'Manual control active';
    if (ultrasonicStop) return ultrasonicStop;
    if (!start) {
      if (driveOffset===null || t-telemetryReceived>850) return 'Follow supervision delayed';
      if (routeActions || window.waypointNavigation?.isRunning() || voiceStatus?.enabled || voiceWanted) return 'Another mode selected';
      return '';
    }
    if (driveSocket?.readyState !== WebSocket.OPEN || driveOffset === null || driveSocket.bufferedAmount ||
        t-driveReceived > 550 || t-telemetryReceived > 300) return 'Drive link delayed';
    if (!routeLink || routeActions || t-followRouteAt > 1250 || window.waypointNavigation?.isRunning()) return 'Route unavailable';
    if (!voiceConnected || t-followVoiceAt > 2700 || voiceStatus?.enabled || voiceSession || voiceBusy || voiceWanted)
      return 'Check voice control is off';
    return '';
  },
};

function tickDrive() {
  if (commandPending || actionPending || stopPending) return;
  const direction = heldDirections();
  if (window.personFollow?.active()) {
    const issue = window.followDrive.issue();
    if (issue || direction.size) window.personFollow.cancel(issue || 'Manual control');
    else return; // All Follow wheel targets originate on the Pi.
  }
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
  if (driveSocket?.readyState === WebSocket.OPEN && driveOffset !== null) {
    if (moving && driveSocket.bufferedAmount) return;
    sentMotion = moving;
    const stamp = Math.round(Date.now() + driveOffset);
    driveSocket.send(JSON.stringify({id: controllerId, pin, v, w, time_ms: stamp}));
    return;
  }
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
    if (!error.message.startsWith('Ultrasonic stop')) driveStale = true;
    clearDirections();
    display('driveFeedback', error.name === 'TimeoutError' ? 'Drive link paused. Waiting for fresh motor status.' : error.message);
  }).finally(() => {
    commandPending = false;
    if (sentMotion && (!canDrive() || !heldDirections().size)) tickDrive();
  });
}

async function arm(forVoice = false) {
  const epoch = voiceOperatorEpoch;
  const interrupted = () => stopPending || (forVoice === true && (epoch !== voiceOperatorEpoch || document.hidden));
  if (element('arm').disabled) return 'Drive cannot be armed from this page';
  if (drive.pin && !pin) {
    pin = window.prompt('Enter the DemoBot drive PIN') || '';
    if (!pin) return 'Drive PIN is required';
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
    if (interrupted()) return 'Drive was stopped';
    const arming = driveRequest('arm', forVoice === true ? {voice: true} : {});
    lastRequest = arming.catch(() => {});
    let status = await arming;
    if (interrupted()) return 'Drive was stopped';
    const session = status.web_arm_session;
    for (let attempt = 0; (!status.armed || status.web_arm_session !== session) && attempt < 8; attempt++) {
      await new Promise(resolve => setTimeout(resolve, 100));
      if (interrupted()) return 'Drive was stopped';
      status = await getJSON('/api/drive/status');
    }
    if (interrupted()) return 'Drive was stopped';
    if (!status.armed || status.estop || status.fault) throw new Error(status.message || 'Motor controller did not arm');
    if (!session || status.web_arm_session !== session) throw new Error('Motor armed, but web control was not confirmed. Press Stop.');
    webArmSession = session;
    enabledHere = true;
    if (window.personFollow) window.dispatchEvent(new CustomEvent('demobot-armed'));
    voiceSelectionChanged();
    display('driveFeedback', '');
    showDrive(status);
  } catch (error) {
    if (error.message === 'Incorrect drive PIN') pin = '';
    display('driveFeedback', error.message);
    return error.message;
  } finally {
    actionPending = false;
    showDrive(drive);
  }
}

async function changeSpeed(level, forFollow = false) {
  if (!forFollow) window.personFollow?.cancel('Speed changed');
  if (!canDrive() || stopPending || !await revokeVoiceMotion()) return;
  actionPending = true;
  clearDirections();
  const request = lastRequest.then(async () => {
    if (sentMotion) {
      sentMotion = false;
      await driveRequest('cmd', {v: 0, w: 0});
    }
    if (!stopPending) {
      showDrive(await driveRequest('speed', {level}));
      voiceSelectionChanged();
    }
  });
  lastRequest = request.catch(error => display('driveFeedback', error.message));
  await lastRequest;
  actionPending = false;
  showDrive(drive);
}

async function stop() {
  if (stopPending) return;
  stopPending = true;
  window.personFollow?.cancel('Following stopped');
  voiceOperatorEpoch++;
  voiceWanted = voiceNeedsBinding = false;
  if (voiceSession) void endVoice().catch(() => {});
  enabledHere = false;
  sentMotion = false;
  clearDirections();
  try {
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
  window.personFollow?.cancel('Following stopped');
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
window.addEventListener('blur', () => {
  // Blur releases manual keys. A visible Follow page keeps supervising the Pi.
  clearDirections();
  tickDrive();
});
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
  name.dataset.channel = channel;
  name.textContent = 'Sensor ' + (channel + 1);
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
  if (canvas.width !== Math.round(width * ratio)) canvas.width = Math.round(width * ratio);
  if (canvas.height !== Math.round(height * ratio)) canvas.height = Math.round(height * ratio);
  ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
  ctx.clearRect(0, 0, width, height);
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

window.addEventListener('demobot-lidar-view', ({ detail: points }) => {
  lidarPoints = points;
  lastScanCount = points.length;
  drawLidar();
  display('lidarState', points.length + ' returns' + lidarRate);
  const nearest = points.reduce((best, point) => Math.min(best, point[1]), Infinity);
  display('lidarNearest', Number.isFinite(nearest) ? nearest.toFixed(2) + ' m nearest' : '— nearest');
});

function showThermal(thermal) {
  display('cpuTemp', Number.isFinite(thermal?.cpu_c) ? thermal.cpu_c.toFixed(1) : '—');
  display('imuTemp', Number.isFinite(thermal?.imu_c) ? thermal.imu_c.toFixed(1) : '—');
  const live = Boolean(thermal?.cpu_id || thermal?.imu_id);
  display('thermalState', live ? 'Live' : 'Waiting', live ? 'live' : 'waiting');
}

function showTelemetry(data) {
  const received = performance.now();
  if (data.clock_ms <= telemetryStamp && received - telemetryReceived < 5000) return;
  // Check the previous gap before a buffered burst resets the receipt time.
  if (telemetryReceived) checkCameraQuality(received);
  telemetryStamp = data.clock_ms;
  telemetryReceived = received;
  observeClock(data.clock_ms);
  const rpm = data.lidar?.measuredRpm;
  lidarRate = Number.isFinite(rpm) ? ' · ' + (rpm / 60).toFixed(1) + ' Hz' : '';
  showBattery(data, Date.now() + driveOffset - data.clock_ms > 1800);
  ultrasonicStop = data.ultrasonic_stop || '';
  if (data.drive) {
    driveReceived = performance.now();
    driveStale = false;
    if (!actionPending && !commandPending && !stopPending) showDrive(data.drive);
  }
  window.dispatchEvent(new CustomEvent('demobot-telemetry', {detail: data}));
  display('connection', data ? 'Bot connected' : 'Bot offline', data ? 'live' : 'fault');
  display('rosStatus', data?.ros.online ? 'ROS 2 online' : 'ROS 2 waiting', data?.ros.online ? 'live' : 'waiting');
  let responding = 0;
  let echoes = 0;
  let busErrors = 0;
  rangeRows.forEach((node, channel) => {
    const reading = data?.ultrasonic[String(channel)];
    if (reading?.id && reading.state !== 'unavailable') responding++;
    if (reading?.state === 'live') echoes++;
    if (reading?.reason === 'i2c') busErrors++;
    node.textContent = reading?.state === 'live' ? reading.meters.toFixed(2) + ' m'
      : reading?.state === 'no_echo' ? 'No echo'
      : reading?.state === 'out_of_range' ? 'Out of range'
      : reading?.reason === 'i2c' ? 'I²C error' : '—';
    node.dataset.state = reading?.state === 'live' ? 'live' : 'idle';
  });
  const rangeStatus = responding ? echoes + ' of 5 measuring distance' : busErrors ? 'I²C error' : 'Waiting';
  display('rangeStatus', rangeStatus, echoes ? 'live' : busErrors ? 'fault' : 'waiting');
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

const peopleButton = element('cameraPeople');
let peopleEnabled = Boolean(peopleButton);
let boxesExpiry;

// Both streams are display-only. Keep a healthy HD connection open across
// arming, waypoint transitions and parking. Motion still gets tighter limits.
let cameraQuality = 'hd';
let healthySince = null;
let pacedPreview = false;
let snapshotHealth = 0;
let lastSnapshotCheck = 0;
let limitedHD = false;
let videoRetryAt = 0;
let previousMediumStall = -Infinity;
function noteCameraChange(cause) {
  element('cameraResolution').title = cause;
}
let frameWindow = 0, frameCount = 0, displayedFPS = '';

function videoOnTime(stamp, now, recent) {
  if (!Number.isFinite(stamp) || stamp <= 0 || driveOffset === null) return true;
  // Read the capture time, since a tunnel can buffer a video stream even
  // when the separate drive and telemetry connections are healthy.
  const age = Date.now() + driveOffset - stamp;
  if (age <= 250) {
    recent.late = 0;
    return true;
  }
  // The SSH producer has its own bounded window and reduces the image
  // size in place. Drain stale packets without reopening a TCP connection.
  if (recent.paced) {
    if (!recent.late++) recent.since = now;
    if (now - recent.since < 1300) return true;
    reduceCameraQuality();
    noteCameraChange('Video delayed by ' + Math.round(age) + ' ms');
    resetCameraStream();
    return false;
  }
  // A single delayed TCP read may release a burst of old JPEGs. Drain
  // them without decoding. Count sustained delay in wall time as well.
  if (!recent.late++) {
    recent.since = now;
    recent.initialAge = age;
  }
  // At a lower bitrate give the stream time to catch up. A 400 ms
  // network stall followed by timely frames should cost only the gap.
  // No late image reaches the decoder, even during this grace period.
  const sustainedMs = cameraQuality === 'medium' ? 450 : limitedHD ? 260 : 85;
  const catchingUp = age + 40 < recent.initialAge;
  if (recent.late < 3 || now - recent.since < sustainedMs ||
      (catchingUp && now - recent.since < 600)) return true;
  if (cameraQuality === 'hd' && !limitedHD) limitedHD = true;
  else if (cameraQuality === 'medium') {
    // Re-open once at the lowest streaming rate before resorting to
    // snapshots. The independent telemetry limits still apply immediately.
    if (now - previousMediumStall < 5000) reduceCameraQuality();
    previousMediumStall = now;
  } else reduceCameraQuality();
  noteCameraChange('Video delayed by ' + Math.round(age) + ' ms');
  videoRetryAt = now + (cameraQuality === 'snapshot' ? 0 : 10000);
  healthySince = null;
  resetCameraStream();
  return false;
}

function videoStats(now, width, height) {
  if (!frameWindow || now - cameraReceived > 1500) {
    frameWindow = now;
    frameCount = 0;
    displayedFPS = '';
  } else {
    frameCount++;
  }
  if (now - frameWindow >= 2000) {
    displayedFPS = ' · ' + (frameCount * 1000 / (now - frameWindow)).toFixed(1) + ' FPS';
    frameWindow = now;
    frameCount = 0;
  }
  display('cameraResolution', width + ' × ' + height + displayedFPS);
}
function drivingView() {
  return enabledHere || Boolean(window.waypointNavigation?.isRunning());
}

function reduceCameraQuality() {
  healthySince = null;
  cameraQuality = cameraQuality === 'hd' ? 'medium' : 'snapshot';
}

function checkCameraQuality(now) {
  if (document.hidden || !cameraVisible) return;
  const active = drivingView();
  const packetAge = telemetryStamp && driveOffset !== null ? Date.now() + driveOffset - telemetryStamp : 0;
  const lag = Math.max(now - telemetryReceived, packetAge);
  const previous = cameraQuality;
  // Recover on evidence of fresh frames and timely sensor packets.
  // A mild jitter sample reduces progress instead of restarting a long
  // timer. The original hard telemetry limits always override recovery.
  const recovering = pacedPreview && previous === 'snapshot';
  if (recovering && lag < 500) {
    const elapsed = Math.min(100, Math.max(0, now-lastSnapshotCheck));
    const fresh = cameraReceived && now-cameraReceived < 950 && telemetryReceived;
    snapshotHealth = fresh && lag <= 300 ? snapshotHealth + elapsed :
      fresh ? Math.max(0, snapshotHealth - elapsed) : 0;
    lastSnapshotCheck = now;
    if (snapshotHealth >= 1000 && now >= videoRetryAt) {
      // The paced sender always restarts small and probes upward itself.
      cameraQuality = 'hd';
      limitedHD = false;
      snapshotHealth = 0;
      healthySince = null;
    }
  } else if (lag >= (active ? 850 : 1500)) {
    cameraQuality = 'snapshot';
    healthySince = null;
  } else if (lag >= (active ? 500 : 750)) {
    if (cameraQuality === 'hd') reduceCameraQuality();
    healthySince = null;
  } else if ((cameraQuality !== 'hd' || limitedHD) && now >= videoRetryAt) {
    // Require actual frames as well as timely telemetry before stepping up.
    if (!telemetryReceived || lag > 300 || !cameraReceived || now - cameraReceived > 1000) {
      healthySince = null;
    } else {
      healthySince ??= now;
      if (now - healthySince >= 3000) {
        if (cameraQuality === 'hd') {
          limitedHD = false;
          if (cameraStream) resetCameraStream();
        } else {
          cameraQuality = cameraQuality === 'snapshot' ? 'medium' : 'hd';
        }
        healthySince = null;
      }
    }
  }
  if (!recovering || lag >= 500) {
    snapshotHealth = lastSnapshotCheck = 0;
  }
  if (previous !== cameraQuality && cameraStream) {
    if (lag >= 500) noteCameraChange('Telemetry delayed by ' + Math.round(lag) + ' ms');
    resetCameraStream();
  }
}

function parsePersonBoxes(json) {
  try {
    const boxes = Array.isArray(json) ? json : JSON.parse(json);
    if (!Array.isArray(boxes)) return null;
    const rectangles = boxes.filter(box => Array.isArray(box) && box.length === 5 &&
      box.every(n => Number.isFinite(n) && n >= 0 && n <= 1) &&
      box[0] < box[2] && box[1] < box[3]);
    const meta = boxes.at(-1);
    if (Number.isSafeInteger(meta?.poseMs) && Array.isArray(meta.legs) &&
        meta.legs.length === rectangles.length && boxes.length === rectangles.length + 1) {
      rectangles.poseMs = meta.poseMs;
      rectangles.legs = meta.legs;
    }
    return rectangles;
  } catch { return null; }
}

function unpackCameraFrame(payload, annotated, frame, stamp) {
  if (!annotated) return {jpeg: payload, boxes: null};
  const size = payload[0] * 256 + payload[1];
  if (payload.length < 3 || size + 2 >= payload.length) throw new Error('Invalid camera metadata');
  if (!size) return {jpeg: payload.subarray(2), boxes: undefined};
  const json = new TextDecoder().decode(payload.subarray(2, 2 + size));
  const jpeg = payload.subarray(2 + size);
  if (!json.startsWith('{')) return {jpeg, boxes: parsePersonBoxes(json)};
  // A display overlay can arrive after its source image. Preserve the
  // actual camera ID and timestamp when forwarding it to the map.
  try {
    const source = JSON.parse(json);
    const boxes = parsePersonBoxes(source.boxes);
    if (!boxes || !Number.isSafeInteger(source.frame) || source.frame < 1 ||
        !(source.frame <= frame) || !Number.isSafeInteger(source.stamp) ||
        !(stamp >= source.stamp && stamp - source.stamp <= 200) ||
        (boxes.poseMs !== undefined && boxes.poseMs !== source.stamp) ||
        (driveOffset !== null && Date.now() + driveOffset - source.stamp > 300))
      return {jpeg, boxes: null};
    boxes.sourceFrame = source.frame;
    return {jpeg, boxes};
  } catch { return {jpeg, boxes: null}; }
}

function renderPersonBoxes(boxes = null) {
  if (!peopleButton) return;
  clearTimeout(boxesExpiry);
  const overlay = element('personBoxes');
  overlay.replaceChildren();
  const count = element('peopleCount');
  if (!peopleEnabled || !boxes) {
    count.textContent = '–';
    return;
  }
  count.textContent = String(boxes.length);
  // All camera modes use an uncropped 16:9 image. Percentages track its size.
  for (const [x0, y0, x1, y1, score] of boxes) {
    const box = document.createElement('span');
    box.className = 'person-box';
    box.style.left = x0 * 100 + '%';
    box.style.top = y0 * 100 + '%';
    box.style.width = (x1 - x0) * 100 + '%';
    box.style.height = (y1 - y0) * 100 + '%';
    const label = document.createElement('span');
    label.className = 'person-label';
    label.textContent = 'Person ' + Math.round(score * 100) + '%';
    label.style.left = 'clamp(0px, ' + x0 * 100 + '%, 100% - 6rem)';
    label.style.top = y0 * 100 + '%';
    if (y0 > 0.15) label.style.transform = 'translateY(-100%)';
    overlay.append(box, label);
  }
  boxesExpiry = setTimeout(() => renderPersonBoxes(), drivingView() ? 500 : 1000);
}

function resetCameraStream() {
  renderPersonBoxes();
  cameraStream?.abort();
}

if (peopleButton) peopleButton.onclick = () => {
  peopleEnabled = !peopleEnabled;
  peopleButton.setAttribute('aria-pressed', String(peopleEnabled));
  resetCameraStream();
  if (!cameraStream) connectCamera();
};

async function showCameraFrame(frame, jpeg, boxes, signal) {
  if (!signal.aborted && !document.hidden && cameraVisible && boxes?.poseMs && typeof window !== 'undefined' && window.dispatchEvent)
    window.dispatchEvent(new CustomEvent('botbox-person-frame', {detail: {frame: boxes.sourceFrame ?? frame, boxes}}));
  const newPixels = URL.createObjectURL(new Blob([jpeg], {type: 'image/jpeg'}));
  const candidate = new Image();
  candidate.src = newPixels;
  try {
    await candidate.decode();
  } catch {
    URL.revokeObjectURL(newPixels);
    return;
  }
  if (signal.aborted || document.hidden || !cameraVisible) {
    URL.revokeObjectURL(newPixels);
    return;
  }
  const img = element('cameraImage');
  img.src = newPixels;
  if (cameraPixels) URL.revokeObjectURL(cameraPixels);
  cameraPixels = newPixels;
  cameraFrame = frame;
  const now = performance.now();
  videoStats(now, candidate.naturalWidth, candidate.naturalHeight);
  cameraReceived = now;
  if (boxes !== undefined) renderPersonBoxes(boxes);
  img.hidden = false;
  element('cameraEmpty').hidden = true;
  display('cameraState', 'Live', 'live');
}

async function connectCamera() {
  if (document.hidden || !cameraVisible || cameraStream) return;
  checkCameraQuality(performance.now());
  const controller = new AbortController();
  cameraStream = controller;
  cameraStreamActivity = performance.now();
  const started = cameraStreamActivity;
  const options = {cache: 'no-store', priority: 'low', signal: controller.signal,
    headers: peopleEnabled ? {'X-BotBox-People': '1'} : {}};
  let retryDelay = 550;
  const snapshot = cameraQuality === 'snapshot';
  try {
    if (snapshot) {
      const response = await fetch('/api/camera-preview.jpg?after=' + cameraFrame, options);
      if (!response.ok) throw new Error('Camera preview unavailable');
      if (response.status !== 204) {
        const boxes = parsePersonBoxes(response.headers.get('X-Person-Boxes'));
        const stamp = Number(response.headers.get('X-Capture-Ms'));
        const jpeg = await response.arrayBuffer();
        if (stamp > 0 && driveOffset !== null && Date.now()+driveOffset-stamp > 250) return;
        await showCameraFrame(Number(response.headers.get('X-Frame-Id')), jpeg, boxes, controller.signal);
      }
      // One low-priority frame in flight. Leave bandwidth for drive and telemetry
      // when the last frame took a long time or sensor packets have gone quiet.
      const finished = performance.now();
      const elapsed = finished - started;
      if (finished - telemetryReceived < 200 && elapsed < 200) {
        const period = drivingView() ? 125 : 250;
        retryDelay = Math.max(15, period - elapsed, 2 * elapsed);
      }
      return;
    }
    const path = cameraQuality === 'medium' ? '/api/camera-stream?driving=1' : '/api/camera-stream';
    options.headers['X-BotBox-Video'] = '2';
    options.headers['X-BotBox-Overlay'] = 'async';
    if (limitedHD) options.headers['X-BotBox-Limit'] = '1';
    const response = await fetch(path, options);
    const timed = response.headers.get('X-BotBox-Video') === '2';
    pacedPreview = timed && response.headers.get('X-BotBox-Paced') === '1';
    const recent = {late: 0, paced: pacedPreview};
    const annotated = response.headers.get('X-BotBox-People') === '1';
    if (!response.ok || !response.body) throw new Error('Camera stream unavailable');
    const reader = response.body.getReader();
    let pending = new Uint8Array(0);
    while (true) {
      const {value, done} = await reader.read();
      if (done) {
        if (!controller.signal.aborted) reduceCameraQuality();
        break;
      }
      cameraStreamActivity = performance.now();
      const bytes = new Uint8Array(pending.length + value.length);
      bytes.set(pending);
      bytes.set(value, pending.length);
      const view = new DataView(bytes.buffer);
      let offset = 0;
      let newest;
      while (bytes.length - offset >= 8) {
        const id = view.getUint32(offset);
        const size = view.getUint32(offset + 4);
        if (size > 1_000_000) throw new Error('Invalid camera frame');
        if (bytes.length - offset - 8 < size) break;
        if (size) newest = {id, payload: bytes.subarray(offset + 8, offset + 8 + size)};
        offset += size + 8;
      }
      pending = bytes.slice(offset);
      if (newest && newest.id !== cameraFrame) {
        if (timed) {
          if (controller.signal.aborted) return;
          const stamp = newest.stamp = new DataView(newest.payload.buffer, newest.payload.byteOffset, newest.payload.length).getFloat64(0);
          if (!videoOnTime(stamp, performance.now(), recent)) return;
          if (recent.late) continue;
          newest.payload = newest.payload.subarray(8);
        }
        const {jpeg, boxes} = unpackCameraFrame(newest.payload, annotated, newest.id, newest.stamp);
        await showCameraFrame(newest.id, jpeg, boxes, controller.signal);
      }
    }
  } catch {
    if (!controller.signal.aborted) {
      noteCameraChange('Camera stream interrupted');
      reduceCameraQuality();
    }
    renderPersonBoxes();
    // The most recent frame stays visible until the camera reconnects.
  } finally {
    const cancelled = controller.signal.aborted;
    controller.abort();
    cameraStream = null;
    if (!document.hidden && cameraVisible) setTimeout(connectCamera, cancelled ? 0 : retryDelay);
  }
}

new IntersectionObserver(([entry]) => {
  cameraVisible = entry.isIntersecting;
  if (cameraVisible) connectCamera();
  else resetCameraStream();
}).observe(element('cameraImage').parentElement);

function connectTelemetry() {
  if (telemetryStream || document.hidden) return;
  telemetryConnecting = performance.now();
  streamReceived = -Infinity;
  const stream = new EventSource('/api/live');
  telemetryStream = stream;
  stream.onmessage = event => {
    if (telemetryStream !== stream) return;
    try {
      const data = JSON.parse(event.data);
      if (data.clock_ms > telemetryStamp) streamReceived = performance.now();
      showTelemetry(data);
    } catch {
      // Ignore an incomplete message and keep displaying the most recent data.
    }
  };
}

// A snapshot is generated between sending the request and receiving its response.
// This gives an upper bound on packet age even when streamed events are buffered.
function routePacketAge(stamp) {
  const now = performance.now();
  snapshotClocks = snapshotClocks.filter(sample => now - sample.sent < 8000);
  if (snapshotClocks.length) return now + Math.min(...snapshotClocks.map(sample => sample.upper)) - stamp;
  return driveOffset === null ? Infinity : Date.now() + driveOffset - stamp;
}

async function refreshRouteTelemetry() {
  if (document.hidden) return;
  connectTelemetry();
  if (!enabledHere || !window.waypointNavigation?.hasRoute()) {
    lastClockProbe = -Infinity;
    return;
  }
  const sent = performance.now();
  // Keep the 20 Hz event stream during a route. Polling alone skips an
  // entire 100 ms slot whenever the previous request is still in flight.
  // Sample the clock periodically, or provide fallback data during a gap.
  const timely = () => performance.now() - streamReceived < 240 &&
    routePacketAge(telemetryStamp) < 240;
  if (snapshotPending || (timely() && sent - lastClockProbe < 2000)) return;
  const stream = telemetryStream;
  lastClockProbe = sent;
  snapshotPending = true;
  try {
    const data = await getJSON('/api/telemetry', 600);
    if (document.hidden || telemetryStream !== stream) return;
    const received = performance.now();
    snapshotClocks = snapshotClocks.filter(sample => received - sample.sent < 8000);
    snapshotClocks.push({sent, upper: data.clock_ms - sent + 2});
    if (!timely()) showTelemetry(data);
  } catch {
    connectTelemetry();
  } finally {
    snapshotPending = false;
  }
}

function checkFreshness() {
  const now = performance.now();
  if (cameraReceived && now - cameraReceived > 1600) {
    display('cameraState', now - cameraReceived > 9000 ? 'Last frame' : 'Delayed', 'waiting');
  }
  if (telemetryReceived && now - telemetryReceived > 1800) {
    showBattery(null, true);
    const offline = now - telemetryReceived > 9000;
    display('connection', offline ? 'Bot offline' : 'Connection delayed', offline ? 'fault' : 'waiting');
    display('lidarState', lastScanCount ? 'Last scan · ' + lastScanCount + ' points' : 'Waiting for scan');
  }
  if (driveReceived && now - driveReceived > 2400 && !driveStale) {
    driveStale = true;
    releaseDirections();
    display('driveState', 'Link delayed', 'waiting');
    display('driveHint', 'Waiting for fresh motor status.');
  }
  if (!document.hidden && cameraStream && !cameraStream.signal.aborted && now - cameraStreamActivity > 5600) {
    reduceCameraQuality();
    resetCameraStream();
  }
  if (!document.hidden && telemetryStream && now - Math.max(telemetryConnecting, streamReceived) > 5200) {
    telemetryStream.close();
    telemetryStream = null;
    connectTelemetry();
  }
}
document.addEventListener('visibilitychange', () => {
  if (document.hidden) {
    resetCameraStream();
    driveSocket?.close();
    telemetryStream?.close();
    telemetryStream = null;
  } else {
    driveStale = true;
    driveReceived = 0;
    updateButtons();
    connectTelemetry();
    connectCamera();
    connectDrive();
  }
});

async function pollDrive() {
  try {
    if (performance.now() - driveReceived < 1300 && driveReceived) return;
    const status = await getJSON('/api/drive/status', 2200);
    driveReceived = performance.now();
    driveStale = false;
    if (!actionPending && !commandPending && !stopPending) showDrive(status);
  } catch {
    checkFreshness();
  } finally {
    setTimeout(pollDrive, 750);
  }
}

pollRoute();
if (element('voiceToggle')) pollVoice();
setInterval(checkFreshness, 700);
setInterval(() => checkCameraQuality(performance.now()), 200);
setInterval(refreshRouteTelemetry, 100);
connectTelemetry();
connectDrive();
pollDrive();
connectCamera();

// A shared Mac-side sampler reads passive counters, independently of drive
// telemetry. These indicators are for display only.
function wifiStatus(sample, rtt) {
  if (!sample || sample.unavailable) return ['No fresh data', 'waiting'];
  if (!sample.connected) return ['Disconnected', 'fault'];
  if (rtt >= 500) return ['High latency', 'fault'];
  if (sample.signal != null && sample.signal <= -75) return ['Weak signal', 'fault'];
  if (sample.failed >= 1) return ['Send failures', 'waiting'];
  if (rtt >= 150) return ['Elevated latency', 'waiting'];
  if (sample.signal == null) return ['Signal unknown', 'waiting'];
  return sample.signal <= -67 ? ['Fair signal', 'waiting'] : ['Good', 'live'];
}

function wifiRate(value, link=false) {
  if (!Number.isFinite(value)) return '—';
  if (!link && value > 0 && value < 1) return Math.round(value*1000) + ' kbps';
  return Number(value.toFixed(link ? 1 : 2)) + ' Mbps';
}

function monitorWifi() {
  const card = element('wifiHealth');
  if (!card) return;
  const history = [];
  function plot(id, key, min, max, color, now) {
    const canvas=element(id);
    const w=canvas.clientWidth, h=canvas.clientHeight;
    if (!w || !h) return;
    const scale=Math.min(2,window.devicePixelRatio || 1);
    canvas.width=Math.round(w*scale);
    canvas.height=Math.round(h*scale);
    const ctx=canvas.getContext('2d');
    ctx.scale(scale,scale);
    ctx.strokeStyle='#273943';
    ctx.lineWidth=1;
    for (const y of [3,h/2,h-3]) {
      ctx.beginPath();ctx.moveTo(0,y);ctx.lineTo(w,y);ctx.stroke();
    }
    ctx.strokeStyle=ctx.fillStyle=color;
    ctx.lineWidth=1.8;
    ctx.lineJoin='round';
    let last;
    for (const row of history) {
      if (!Number.isFinite(row[key])) {last=null;continue;}
      const x=3+(w-6)*(1-(now-row.time)/60000);
      const y=h-3-(h-6)*Math.max(0,Math.min(1,(row[key]-min)/(max-min)));
      if (last && row.time-last.time<2500) {
        ctx.beginPath();ctx.moveTo(last.x,last.y);ctx.lineTo(x,y);ctx.stroke();
      }
      last={x,y,time:row.time};
    }
    if (last) {ctx.beginPath();ctx.arc(last.x,last.y,2.6,0,2*Math.PI);ctx.fill();}
  }
  function render(data) {
    const now=performance.now();
    const [status,tone]=wifiStatus(data?.wifi,data?.rtt);
    const s=data?.wifi?.connected ? data.wifi : {};
    const band=s.frequency>=5925?'6 GHz':s.frequency>=4900?'5 GHz':s.frequency?'2.4 GHz':'';
    display('wifiNetwork',[s.ssid,band].filter(Boolean).join(' · '));
    display('wifiState',status,tone);
    display('wifiSignal',Number.isFinite(s.signal)?s.signal+' dBm':'—');
    display('wifiLatency',Number.isFinite(data?.rtt)?data.rtt+' ms':'—');
    for (const key of ['Tx','Rx','TxLink','RxLink']) {
      display('wifi'+key,wifiRate(s[key[0].toLowerCase()+key.slice(1)],key.endsWith('Link')));
    }
    display('wifiFailures','Failed sends/s  '+(Number.isFinite(s.failed)?Number(s.failed.toFixed(1)):'—'));
    history.push({time:now,signal:s.signal,rtt:data?.rtt});
    while(history.length && history[0].time<now-60000) history.shift();
    plot('wifiSignalLine','signal',-90,-30,'#78ebca',now);
    plot('wifiLatencyLine','rtt',0,Math.max(150,...history.map(row=>row.rtt||0)),'#82baff',now);
  }
  let pending=false;
  async function sample() {
    if (document.hidden || pending) return;
    pending=true;
    try {
      const result=await fetch('/api/wifi-health',{cache:'no-store',priority:'low',
        headers:{'X-BotBox-Wifi':'1'},signal:AbortSignal.timeout(950)});
      if (result.status===404) {card.hidden=true;clearInterval(timer);return;}
      const data=result.status===200?await result.json():null;
      render(data?.age<=2500?data:null);
    } catch {render(null);}
    finally {pending=false;}
  }
  const timer=setInterval(sample,1000);
  document.addEventListener('visibilitychange',sample);
  sample();
}
monitorWifi();
