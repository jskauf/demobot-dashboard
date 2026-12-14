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
  const banner = el('savedMapBanner'), pickPose = el('savedMapPickPose');
  const form = el('savedMapSaveForm'), newMap = el('savedMapNew');
  const choice = el('savedMapChoice'), name = el('savedMapName'), save = el('savedMapSave');
  const seed = el('savedMapSeed'), hint = el('savedMapSeedHint'), canvas = el('savedMapPreview');
  const seedLoad = el('savedMapSeedLoad'), ctx = canvas.getContext('2d');
  let state = null, available = false, sending = '', feedback = '', querying = false, revision = 0, timer;
  // Only open the preview in the tab that requested this load.
  let requestedMap = '', checkingHint = false;
  let chosenSeed = '', preview = null, previewId = '', pendingPreview = false, previewRequest = 0;
  let position = null, heading = null, cursor = null, routeRunning = false, listing = '';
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
  let scanKey = '', heartbeat;
  function endScan(cancel = false) {
    const key = scanKey;
    scanKey = '';
    clearInterval(heartbeat);
    stopScan.hidden = true;
    if (key && cancel) {
      void fetch('/api/maps/cancel', {method:'POST', keepalive:true,
        headers:{'Content-Type':'application/json','X-DemoBot-Map':'1'},
        body:JSON.stringify({scanKey:key})}).catch(()=>{});
    }
  }
  function startScan(key) {
    let pending = false;
    scanKey = key;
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
  window.addEventListener('pagehide', () => endScan(true));
  document.addEventListener('visibilitychange', () => { if (document.hidden) endScan(true); });

  function updateAccess(blocked) {
    if (access.navigationBlocked === blocked) return;
    access.navigationBlocked = blocked;
    window.dispatchEvent(new Event('demobot-map-access'));
  }

  function resetPreview() {
    ++previewRequest;
    pendingPreview = false;
    previewId = '';
    preview?.image.close();
    preview = position = heading = cursor = null;
    seed.hidden = true;
    el('savedMapMode').hidden = true;
  }

  function renderPreview() {
    if (!preview) return;
    const {image} = preview;
    ctx.drawImage(image, 0, 0);
    const unit = Math.max(1, canvas.width / Math.max(100, canvas.getBoundingClientRect().width));
    function point(p, color) {
      ctx.beginPath();
      ctx.arc(...p, 4 * unit, 0, 2 * Math.PI);
      ctx.fillStyle = color;
      ctx.fill();
      ctx.lineWidth = 2 * unit;
      ctx.strokeStyle = '#10161b';
      ctx.stroke();
    }
    if (position && heading) {
      ctx.beginPath();
      ctx.moveTo(...position);
      ctx.lineTo(...heading);
      ctx.strokeStyle = '#0274d0';
      ctx.lineWidth = 3 * unit;
      ctx.stroke();
      point(heading, '#4d9dff');
    }
    if (position) point(position, '#78ebca');
    if (cursor) point(cursor, '#f2cb82');
    const instruction = !position ? (checkingHint ? 'No match. Tap BotBox’s location again.' : 'Tap where BotBox is.') :
      !heading ? 'Tap a point straight ahead of BotBox.' : 'Check the position with LiDAR.';
    if (hint.textContent !== instruction) hint.textContent = instruction;
    el('savedMapSeedReset').hidden = !position;
    seedLoad.hidden = !heading;
    seedLoad.disabled = !position || !heading || !available || Boolean(sending) || state?.operation?.state === 'working' || routeRunning;
    el('savedMapSeedReset').disabled = !position;
  }

  async function getPreview(id) {
    if (previewId === id) return;
    resetPreview();
    const rev = previewRequest;
    previewId = id;
    pendingPreview = true;
    seed.hidden = false;
    const mode = el('savedMapMode');
    mode.textContent = (state.maps.find(m => m.id === id)?.name || 'Map') + ' · Preview';
    mode.hidden = false;
    canvas.hidden = true;
    seedLoad.hidden = el('savedMapSeedReset').hidden = true;
    seedLoad.disabled = true;
    el('savedMapSeedReset').disabled = true;
    hint.textContent = 'Loading the saved floor map…';
    try {
      const tile = await api('/api/maps/preview?id=' + encodeURIComponent(id));
      if (rev !== previewRequest) return;
      if (!Number.isFinite(tile.resolution) || tile.resolution <= 0 || !Array.isArray(tile.origin) ||
          tile.origin.length !== 3 || !tile.origin.every(Number.isFinite)) throw new Error('Invalid saved map geometry');
      const bytes = Uint8Array.from(atob(tile.png), c => c.charCodeAt(0));
      const image = await createImageBitmap(new Blob([bytes], {type: 'image/png'}));
      if (rev !== previewRequest) { image.close(); return; }
      if (image.width !== tile.width || image.height !== tile.height) {
        image.close();
        throw new Error('Saved map dimensions do not match');
      }
      canvas.width = tile.width;
      canvas.height = tile.height;
      canvas.hidden = false;
      preview = {tile, image};
      renderPreview();
    } catch (error) {
      if (rev === previewRequest) {
        hint.textContent = 'Saved preview unavailable · ' + error.message;
      }
    } finally {
      if (rev === previewRequest) pendingPreview = false;
    }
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
    const uncertain = op.state === 'needs_seed' && target;
    if (requestedMap && !busy && available) {
      if (uncertain && op.id === requestedMap && !routeRunning) chosenSeed = requestedMap;
      requestedMap = '';
    }
    if (chosenSeed && (!uncertain || chosenSeed !== op.id || busy || routeRunning)) chosenSeed = '';
    pickPose.hidden = !uncertain || busy || Boolean(chosenSeed);
    if (!pickPose.hidden) pickPose.textContent = 'Locate on ' + target.name;
    pickPose.disabled = locked;
    let text = '';
    if (busy) text = (sending || op.action) === 'save' ? 'Saving map…' :
      (!sending && op.autoScan && op.message || 'Checking position…');
    else if (feedback) text = feedback;
    else if (!available) text = 'Saved maps unavailable';
    else if (op.state === 'error') text = op.message || 'Map unavailable';
    else if (uncertain) text = op.scanReason || (chosenSeed ? '' : 'LiDAR couldn’t confirm the position.');
    else if (state?.navigationBlocked) text = op.message || 'Waiting for position';
    else if (active) text = active.name + (op.state !== 'done' ? '' :
      op.action === 'save' ? ' · Saved' : op.action === 'load' ? ' · Position verified' : '');
    if (banner.textContent !== text) banner.textContent = text;
    banner.dataset.state = feedback || op.state === 'error' ? 'fault' : state?.navigationBlocked || busy ? 'waiting' : '';
    if (chosenSeed) {
      if (!pendingPreview) void getPreview(chosenSeed);
      renderPreview();
    } else if (previewId || !seed.hidden) resetPreview();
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
      state = {...data, maps: mapList(data)};
      available = true;
      updateAccess(Boolean(sending === 'load' || data.navigationBlocked));
    } catch {
      if (generation === revision) available = false;
    } finally {
      querying = false;
      render();
      schedule(generation !== revision ? 0 : (access.navigationBlocked || state?.operation?.state === 'working') ? 1000 : 5000);
    }
  }

  async function submit(action, body) {
    if (sending || !available || state?.operation?.state === 'working' || routeRunning) return;
    requestedMap = '';
    checkingHint = Boolean(body.seed);
    sending = action;
    chosenSeed = '';
    feedback = '';
    ++revision;
    if (action === 'load') updateAccess(true);
    render();
    try {
      if (action === 'save' && body.id) {
        const fresh = await api('/api/maps');
        const active = mapList(fresh).find(row => !row.backup && row.id === fresh.activeId);
        if (routeRunning || fresh.navigationBlocked || fresh.operation.state === 'working' ||
            !active || active.id !== body.id || active.savedMs !== body.savedMs)
          throw new Error('Map changed · check the map and save again');
        if (!fresh.versionedSaves) body.name = revisionPrefix + active.id;
      }
      const reply = await api('/api/maps/' + action, body);
      if (reply.operation && Array.isArray(reply.maps)) state = reply;
      else if (reply.state) state = {...state, operation: reply};
      if (action === 'save') { name.value = ''; showForm(false); }
      else requestedMap = body.id;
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

  function pick(point) {
    if (!preview || sending || state?.operation?.state === 'working') return;
    if (!position || heading) { position = point; heading = null; }
    else if (savedMapPose(preview.tile, position, point)) heading = point;
    else { hint.textContent = 'Choose a heading point farther from the robot center.'; return; }
    cursor = null;
    renderPreview();
  }
  canvas.tabIndex = 0;
  canvas.onclick = event => {
    const rect = canvas.getBoundingClientRect();
    if (event.detail !== 0 && rect.width && rect.height) pick([(event.clientX - rect.left) * canvas.width / rect.width, (event.clientY - rect.top) * canvas.height / rect.height]);
  };
  canvas.onkeydown = event => {
    if (!preview) return;
    const deltas = {ArrowLeft:[-1,0], ArrowRight:[1,0], ArrowUp:[0,-1], ArrowDown:[0,1]};
    if (!deltas[event.key] && event.key !== 'Enter' && event.key !== ' ') return;
    event.preventDefault();
    cursor ||= (heading || position || [canvas.width / 2, canvas.height / 2]).slice();
    if (deltas[event.key]) {
      const step = event.shiftKey ? 1 : Math.max(1, Math.round(.1 / preview.tile.resolution));
      cursor = cursor.map((v, i) => Math.min((i ? canvas.height : canvas.width) - .5, Math.max(.5, v + deltas[event.key][i] * step)));
      renderPreview();
    } else pick(cursor);
  };
  // Map input must never activate keyboard driving. Escape still reaches Stop.
  for (const control of [choice, form, seed]) {
    control.addEventListener('keydown', event => {
      if (event.key !== 'Escape') event.stopPropagation();
    });
  }
  choice.onchange = () => {
    const id = choice.value;
    // Reset so choosing the same map again retries localization.
    choice.value = '';
    if (!id || choice.disabled) return;
    showForm(false);
    if (document.hidden) return;
    const key = Array.from(crypto.getRandomValues(new Uint8Array(16)), b=>b.toString(16).padStart(2,'0')).join('');
    startScan(key);
    void submit('load', {id,scanKey:key});
  };
  newMap.onclick = () => {
    if (newMap.disabled || !state) return;
    const active = state.maps.find(row => !row.backup && row.id === state.activeId);
    if (active) return submit('save', {id: active.id, savedMs: active.savedMs});
    feedback = '';
    chosenSeed = '';
    showForm(form.hidden);
    render();
  };
  el('savedMapCancel').onclick = () => { showForm(false); feedback = ''; render(); };
  pickPose.onclick = () => {
    if (pickPose.disabled || pickPose.hidden) return;
    showForm(false);
    feedback = '';
    checkingHint = false;
    chosenSeed = state.operation.id;
    render();
  };
  el('savedMapSeedCancel').onclick = () => { chosenSeed = ''; requestedMap = ''; render(); };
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
  el('savedMapSeedReset').onclick = () => { position = heading = cursor = null; renderPreview(); };
  seedLoad.onclick = () => {
    if (seedLoad.disabled || !preview || previewId !== chosenSeed) return;
    const pose = savedMapPose(preview.tile, position, heading);
    if (pose) void submit('load', {id: chosenSeed, seed: pose});
  };
  window.addEventListener('demobot-route', ({detail}) => {
    const running = Boolean(detail.running);
    if (routeRunning !== running) { routeRunning = running; render(); }
  });
  void refresh();
}

if (typeof module !== 'undefined' && module.exports) module.exports = {savedMapPose, mountSavedMaps};
else mountSavedMaps();
