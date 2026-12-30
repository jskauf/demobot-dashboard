'use strict';

function savedMapPose(tile, position, heading) {
  const [ox, oy, yaw] = tile.origin;
  const [u, v] = position;
  const x = u * tile.resolution;
  const y = (tile.height - v) * tile.resolution;
  const dx = heading[0] - u, dy = v - heading[1];
  if (Math.hypot(dx, dy) * tile.resolution < .08) return null;
  const direction = yaw + Math.atan2(dy, dx);
  return [ox + Math.cos(yaw) * x - Math.sin(yaw) * y,
          oy + Math.sin(yaw) * x + Math.cos(yaw) * y,
          Math.atan2(Math.sin(direction), Math.cos(direction))];
}

// Existing dashboard processes require unique snapshot names. A revision
// references its predecessor so old graphs stay recoverable but appear only once.
const revisionPrefix = '@botbox-rev:';
function mapList(data) {
  if (data.versionedSaves) return data.maps;
  const entries = new Map(data.maps.map(row => [row.id, row]));
  const replaced = new Set();
  const rows = data.maps.map(row => {
    if (row.backup || !row.name.startsWith(revisionPrefix)) return row;
    const seen = new Set();
    let parent = row;
    while (parent.name.startsWith(revisionPrefix)) {
      if (seen.has(parent.id)) return row;
      seen.add(parent.id);
      const id = parent.name.slice(revisionPrefix.length);
      parent = entries.get(id);
      if (!parent || parent.backup || !/^[0-9a-f]{32}$/.test(id)) return row;
    }
    replaced.add(row.name.slice(revisionPrefix.length));
    return {...row, name: parent.name};
  });
  return rows.filter(row => !replaced.has(row.id));
}

function mountSavedMaps() {
  const el = id => document.getElementById(id);
  const banner = el('savedMapBanner'), retry = el('savedMapRetry');
  const search = el('savedMapSearch'), searchNote = el('searchNote');
  const form = el('savedMapSaveForm'), newMap = el('savedMapNew');
  const choice = el('savedMapChoice'), name = el('savedMapName'), save = el('savedMapSave');
  let state = null, available = false, sending = '', feedback = '', querying = false, revision = 0, timer;
  let routeRunning = false, listing = '', drive = null;
  const access = window.savedMaps = {navigationBlocked: false};

  async function api(path, body) {
    const options = {cache: 'no-store', signal: AbortSignal.timeout(body ? 5000 : 4000)};
    if (body) Object.assign(options, {method: 'POST', headers: {'Content-Type': 'application/json', 'X-DemoBot-Map': '1'}, body: JSON.stringify(body)});
    const response = await fetch(path, options);
    const data = await response.json();
    if (!response.ok) throw new Error(data.error || ('Map request failed (' + response.status + ')'));
    return data;
  }

  const stopScan = el('savedMapStop');
  let scanKey = '', requestedId = '', heartbeat;
  function cancelScan(key) {
    void fetch('/api/maps/cancel', {method:'POST', keepalive:true,
      headers:{'Content-Type':'application/json','X-DemoBot-Map':'1'},
      body:JSON.stringify({scanKey:key})}).catch(()=>{});
  }
  function endScan(cancel = false) {
    const key = scanKey;
    scanKey = '';
    clearInterval(heartbeat);
    stopScan.hidden = true;
    if (key && cancel) cancelScan(key);
  }
  function startScan(key, searching) {
    let pending = false;
    scanKey = key;
    stopScan.textContent = searching ? 'Stop search' : 'Stop scan';
    stopScan.hidden = false;
    heartbeat = setInterval(async () => {
      if (scanKey !== key || pending) return;
      if (document.hidden) { endScan(true); return; }
      pending = true;
      try {
        const reply = await api('/api/maps/heartbeat',{scanKey:key});
        if (!reply.active && !sending && scanKey === key) endScan();
      } catch {
        if (scanKey === key) endScan(true);
      } finally { pending = false; }
    }, 200);
  }
  stopScan.onclick = () => endScan(true);
  el('stop').addEventListener('click', () => endScan(true));
  window.addEventListener('keydown', event => {
    if (event.key === 'Escape' || (event.key === ' ' && !event.target?.closest?.('button,select,summary')))
      endScan(true);
  });
  window.addEventListener('pagehide', () => endScan(true));
  document.addEventListener('visibilitychange', () => { if (document.hidden) endScan(true); });

  function updateAccess(blocked) {
    if (access.navigationBlocked === blocked) return;
    access.navigationBlocked = blocked;
    window.dispatchEvent(new Event('demobot-map-access'));
  }

  function showForm(open) {
    form.hidden = !open;
    newMap.setAttribute('aria-expanded', String(open));
    if (open) name.focus();
  }

  function render() {
    const op = state?.operation || {};
    const maps = (state?.maps || []).filter(m => !m.backup).sort((a,b) => b.savedMs - a.savedMs);
    const signature = JSON.stringify(maps.map(m => [m.id, m.name]));
    if (listing !== signature) {
      listing = signature;
      const placeholder = new Option(maps.length ? 'Saved maps' : 'No saved maps', '');
      placeholder.disabled = true;
      choice.replaceChildren(placeholder, ...maps.map(m => new Option(m.name, m.id)));
      choice.value = '';
    }
    const check = state?.localization;
    const busy = Boolean(sending) || op.state === 'working';
    if (scanKey && available && !busy) endScan();
    const locked = busy || !available || routeRunning;
    choice.disabled = locked || !maps.length;
    const active = maps.find(m => m.id === state?.activeId);
    newMap.disabled = locked || Boolean(state?.navigationBlocked || (state?.activeId && !active));
    newMap.title = active ? 'Update ' + active.name : 'Save a new map';
    if (active && !form.hidden) showForm(false);
    save.disabled = newMap.disabled || Boolean(active) || !name.value.trim();
    const target = maps.find(m => m.id === op.id);
    // A background startup check is not a user request to start a turn.
    // Keep navigation blocked, but only offer retries for this page's selection.
    const uncertain = op.state === 'needs_seed' && target && requestedId === op.id &&
      (op.autoLocate || op.autoScan || op.search);
    retry.hidden = !uncertain || busy;
    retry.disabled = locked || Boolean(drive?.estop);
    searchNote.hidden = search.hidden = retry.hidden || op.searchReady !== true ||
      !state?.navigationBlocked || op.id !== state.selectedId;
    search.disabled = search.hidden || retry.disabled || !drive?.online || drive.armed !== false ||
      Boolean(drive.fault || drive.driver || drive.pin) ||
      drive.rpm?.[0] !== 0 || drive.rpm?.[1] !== 0;
    let text = '';
    if (busy) text = (sending || op.action) === 'save' ? 'Saving map…' :
      (!sending && (op.continuous || op.autoLocate || op.autoScan || op.search) && op.message || 'Checking position…');
    else if (feedback) text = feedback;
    else if (!available) text = 'Saved maps unavailable';
    else if (state?.driftConfirmed && !uncertain) {
      text = op.continuous ? 'Position uncertain · select map for a 360° scan' :
        'Position drift · park and disarm to verify';
    }
    else if (op.state === 'error') {
      const diagnostic = /^(Wall verification failed|Restored pose could not be verified|Fresh scans|Recovery needs localization)/.test(op.message || '');
      text = diagnostic ? (requestedId === op.id ? 'Position unverified' : '') : op.message || 'Map unavailable';
    }
    else if (uncertain) {
      // The running service can still have an old manual-position prompt cached.
      const reason = (op.scanReason || op.message || '')
        .replace(/^360° scan inconclusive\..*$/, '360° scan complete · No reliable map match')
        .replace(/^Too little evidence of nearby occlusion.*$/, 'Position unverified · Live scans didn’t confirm the saved walls')
        .replace(/^Incomplete 360° view\..*$/, 'Incomplete 360° view')
        .replace(/^Several map positions fit the scan.*$/, 'Multiple positions match the scan');
      text = drive?.estop ? 'Scan paused · E-stop signal active' :
        reason.startsWith('Scan paused. Check drive') ? 'Position unverified · Retry scan' :
        /^(Wall verification failed|Fresh scans|Fresh LiDAR|Too few|Too little|No reliable|No free|Multiple positions|Live scan|Distant walls|Distant scans|Too much of the live view)/.test(reason)
          ? 'Position unverified' : reason || 'Position unverified';
    }
    else if (check?.wallConflict) {
      const count = Number.isInteger(check.hits) && check.known > 0 ?
        ' · ' + check.hits + '/' + check.known + ' returns match' : '';
      text = 'Live LiDAR · position uncertain' + count + ' · select map to relocalize';
    }
    else if (state?.navigationBlocked) text = '';
    else if (active && check) {
      const detail = check.ambiguous ? 'Select map for a 360° scan' :
        check.state === 'unavailable' ? 'Waiting for LiDAR' :
        check.state === 'unknown' ? 'Exploring' :
        check.drift ? 'Rechecking position…' :
        check.state === 'agree' ? 'Position verified' : 'Checking walls…';
      text = active.name + ' · ' + detail;
    }
    else if (active) text = active.name + (op.state !== 'done' ? '' :
      op.action === 'save' ? ' · Saved' : op.action === 'load' ? ' · Position verified' : '');
    const savedAt = el('mapLastSaved');
    if (savedAt) {
      savedAt.hidden = !available || busy || state?.navigationBlocked || !active || !Number.isFinite(active.savedMs);
      if (!savedAt.hidden && savedAt.dataset.saved !== String(active.savedMs)) {
        const time = new Date(active.savedMs);
        savedAt.dateTime = time.toISOString();
        savedAt.dataset.saved = String(active.savedMs);
        savedAt.textContent = ' · Saved ' + time.toLocaleTimeString([], {hour:'numeric',minute:'2-digit'});
      }
    }
    if (banner.textContent !== text) banner.textContent = text;
    banner.dataset.state = feedback || op.state === 'error' ? 'fault' : state?.navigationBlocked || busy ? 'waiting' : '';
  }

  function schedule(delay) {
    clearTimeout(timer);
    timer = setTimeout(refresh, delay);
  }

  async function refresh() {
    if (querying) return;
    const generation = revision;
    querying = true;
    try {
      const data = await api('/api/maps');
      if (generation !== revision) return;
      if (!Array.isArray(data.maps) || !data.operation || typeof data.navigationBlocked !== 'boolean') {
        throw new Error('Invalid saved map status');
      }
      drive = data.operation.state === 'needs_seed' ? await api('/api/drive/status').catch(() => null) : null;
      if (generation !== revision) return;
      state = {...data, maps: mapList(data)};
      available = true;
      access.wallConflict = Boolean(data.localization?.wallConflict);
      access.crossings = access.wallConflict ? data.localCrossings : null;
      updateAccess(Boolean(sending === 'load' || data.navigationBlocked));
    } catch {
      if (generation === revision) available = false;
    } finally {
      querying = false;
      render();
      schedule(generation !== revision ? 0 : access.wallConflict && available ? 400 :
        (access.navigationBlocked || state?.operation?.state === 'working') ? 1000 : state?.activeId ? 2000 : 5000);
    }
  }

  // Only a visible operator selection can prepare a turn. Use the dashboard's
  // existing drive client and verify the same telemetry the turn reads.
  async function prepareScan(key) {
    const until = Date.now() + 1800;
    function check() {
      if (key !== scanKey || document.hidden || routeRunning || stopPending || actionPending ||
          window.personFollow?.active() || Date.now() >= until) throw new Error('Scan cancelled');
    }
    function parked(d) {
      if (d?.estop) throw new Error('Scan paused · E-stop signal active');
      if (!d?.online || d.fault || d.pin || ![0,1,2].includes(d.level)) throw new Error('Check drive status');
      if (d.armed !== false || d.driver || d.rpm?.length !== 2 || !d.rpm.every(r=>r===0))
        throw new Error('Press Stop and park before loading a map');
    }
    const snapshot = async () => {
      const [t,route,voice] = await Promise.all(['telemetry','route/status','voice/status'].map(
        path => getJSON('/api/'+path,700)));
      check();
      if (route?.running !== false || voice?.enabled !== false || t.mapping?.reset?.pending)
        throw new Error('Wait for an idle drive and disable voice control');
      parked(t.drive);
      const age = t.clock_ms - t.drive.rpm_stamp_ms;
      if (!(age >= 0 && age < 900)) throw new Error('Waiting for fresh wheel speeds');
      return t.drive.level;
    };
    check();
    if (await snapshot() !== 0) {
      check();
      const result = await driveRequest('speed',{level:0});
      check();
      parked(result);
      if (result.level !== 0) throw new Error('Slow speed unavailable');
      // The hardware status cache follows the speed reply by one poll.
      for (let i=0;i<4;i++) {
        await new Promise(resolve=>setTimeout(resolve,160));
        check();
        if (await snapshot() === 0) return;
      }
      throw new Error('Slow speed not confirmed');
    }
  }

  async function submit(action, body) {
    if (sending || !available || state?.operation?.state === 'working' || routeRunning) return;
    sending = action;
    feedback = '';
    ++revision;
    if (action === 'load') updateAccess(true);
    render();
    try {
      if (action === 'load') {
        await prepareScan(body.scanKey);
        if (scanKey !== body.scanKey || document.hidden || routeRunning) return;
      }
      if (action === 'save' && body.id) {
        const fresh = await api('/api/maps');
        const active = mapList(fresh).find(row => !row.backup && row.id === fresh.activeId);
        if (routeRunning || fresh.navigationBlocked || fresh.operation.state === 'working' ||
            !active || active.id !== body.id || active.savedMs !== body.savedMs)
          throw new Error('Map changed · check the map and save again');
        if (!fresh.versionedSaves) body.name = revisionPrefix + active.id;
      }
      const reply = await api('/api/maps/' + action, body);
      // Stop or pagehide can beat a load request to the server. Cancel that
      // same key again when it is acknowledged, without granting a new lease.
      if (action === 'load' && body.scanKey && scanKey !== body.scanKey) cancelScan(body.scanKey);
      if (reply.operation && Array.isArray(reply.maps)) state = reply;
      else if (reply.state) state = {...state, operation: reply};
      if (action === 'save') { name.value = ''; showForm(false); }
    } catch (error) {
      endScan(true);
      feedback = error.message;
    } finally {
      sending = '';
      available = false;
      ++revision;
      render();
      await refresh();
    }
  }

  // Map input must never activate keyboard driving. Escape still reaches Stop.
  for (const control of [choice, form, retry, search, stopScan]) {
    control.addEventListener('keydown', event => {
      if (event.key !== 'Escape') event.stopPropagation();
    });
  }
  choice.onchange = () => {
    const id = choice.value;
    // Reset so choosing the same map again retries localization.
    choice.value = '';
    locate(id, 'auto');
  };
  function locate(id, mode) {
    if (!id || choice.disabled || scanKey) return;
    showForm(false);
    if (document.hidden) return;
    const key = Array.from(crypto.getRandomValues(new Uint8Array(16)), b=>b.toString(16).padStart(2,'0')).join('');
    requestedId = id;
    startScan(key, mode === 'search');
    const body = {id, scanKey:key};
    if (mode === 'auto') body.autoLocate = true;
    if (mode === 'search') body.search = true;
    void submit('load', body);
  }
  newMap.onclick = () => {
    if (newMap.disabled || !state) return;
    const active = state.maps.find(row => !row.backup && row.id === state.activeId);
    if (active) return submit('save', {id: active.id, savedMs: active.savedMs});
    feedback = '';
    showForm(form.hidden);
    render();
  };
  el('savedMapCancel').onclick = () => { showForm(false); feedback = ''; render(); };
  retry.onclick = () => {
    if (!retry.disabled && !retry.hidden) locate(state.operation.id, 'scan');
  };
  search.onclick = () => {
    if (!search.disabled && !search.hidden) locate(state.operation.id, 'search');
  };
  name.oninput = render;
  form.onsubmit = event => {
    event.preventDefault();
    if (save.disabled) return;
    if (name.value.trim().startsWith(revisionPrefix)) {
      feedback = 'Choose another map name';
      render();
      return;
    }
    void submit('save', {name: name.value.trim()});
  };
  window.addEventListener('demobot-route', ({detail}) => {
    const running = Boolean(detail.running);
    if (running && scanKey) endScan(true);
    if (routeRunning !== running) { routeRunning = running; render(); }
  });
  void refresh();
}

if (typeof module !== 'undefined' && module.exports) module.exports = {savedMapPose, mountSavedMaps};
else mountSavedMaps();
