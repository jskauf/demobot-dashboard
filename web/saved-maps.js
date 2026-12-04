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

function mountSavedMaps() {
  const el = id => document.getElementById(id);
  const dialog = el('savedMapsDialog'), banner = el('savedMapBanner'), message = el('savedMapMessage');
  const choice = el('savedMapChoice'), name = el('savedMapName'), save = el('savedMapSave'), load = el('savedMapLoad');
  const seed = el('savedMapSeed'), hint = el('savedMapSeedHint'), canvas = el('savedMapPreview');
  const seedLoad = el('savedMapSeedLoad'), ctx = canvas.getContext('2d');
  let state = null, available = false, sending = '', feedback = '', querying = false, revision = 0, timer;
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

  function updateAccess(blocked) {
    if (access.navigationBlocked === blocked) return;
    access.navigationBlocked = blocked;
    window.dispatchEvent(new Event('demobot-map-access'));
  }

  function resetPreview() {
    ++previewRequest;
    pendingPreview = false;
    previewId = '';
    preview = position = heading = cursor = null;
    seed.hidden = true;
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
    hint.textContent = !position ? 'Tap the robot’s center on the saved map.' : !heading ? 'Tap a point ahead of the robot to set its heading.' : 'Check this pose against the live LiDAR scan.';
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
    canvas.hidden = true;
    seedLoad.disabled = true;
    el('savedMapSeedReset').disabled = true;
    hint.textContent = 'Loading the saved floor map…';
    try {
      const tile = await api('/api/maps/preview?id=' + encodeURIComponent(id));
      const image = new Image();
      image.src = 'data:image/png;base64,' + tile.png;
      await image.decode();
      if (rev !== previewRequest) return;
      if (image.naturalWidth !== tile.width || image.naturalHeight !== tile.height ||
          !Number.isFinite(tile.resolution) || tile.resolution <= 0 || !Array.isArray(tile.origin) ||
          tile.origin.length !== 3 || !tile.origin.every(Number.isFinite)) throw new Error('Invalid saved map geometry');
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

  function render() {
    const op = state?.operation || {};
    const maps = state?.maps || [];
    const signature = JSON.stringify(maps.map(m => [m.id, m.name, m.backup, m.savedMs]));
    if (listing !== signature) {
      listing = signature;
      const selected = choice.value;
      choice.replaceChildren(...maps.map(m => {
        const date = Number.isFinite(m.savedMs) ? new Date(m.savedMs).toLocaleString(undefined, {month:'short', day:'numeric', hour:'numeric', minute:'2-digit'}) : '';
        return new Option([m.name, m.backup && 'Backup', date].filter(Boolean).join(' · '), m.id);
      }));
      if (!maps.length) choice.add(new Option('No saved maps', ''));
      if (maps.some(m => m.id === selected)) choice.value = selected;
      else if (op.state === 'needs_seed' && maps.some(m => m.id === op.id)) choice.value = op.id;
    }
    const busy = Boolean(sending) || op.state === 'working';
    choice.disabled = busy || !available || !maps.length;
    save.disabled = busy || !available || routeRunning || !name.value.trim();
    load.disabled = busy || !available || routeRunning || !choice.value;
    el('savedMapPickPose').disabled = load.disabled;
    const active = maps.find(m => m.id === state?.activeId);
    let text = active ? 'Saved map · ' + active.name : '';
    let health = '';
    if (sending === 'load' || (op.action === 'load' && op.state === 'working')) {
      text = op.state === 'working' && op.message || 'Checking robot position against the saved map…';
      health = 'waiting';
    } else if (state?.navigationBlocked) {
      text = op.message || 'Waiting for a verified map position';
      health = 'waiting';
    } else if (op.state === 'needs_seed') {
      text = 'Map match uncertain · open Saved maps to set the robot pose';
      health = 'waiting';
    } else if (active && op.action === 'load' && op.state === 'done' && active.id === op.id) {
      text = active.name + ' · Position verified on load';
    }
    if (!available && state && (text || state.navigationBlocked)) {
      text = 'Saved map status delayed';
      health = 'waiting';
    }
    banner.textContent = text;
    banner.hidden = !text;
    banner.dataset.state = health;
    message.textContent = feedback || (!available && !sending ? 'Saved map status unavailable' : '') || (routeRunning ? 'Stop the route to save or load a map.' : op.message) ||
      (active ? 'Current map · ' + active.name : 'Park BotBox before saving or loading.');
    message.dataset.state = feedback || op.state === 'error' ? 'fault' : '';
    if (dialog.open && !busy && choice.value && (choice.value === chosenSeed || (op.state === 'needs_seed' && choice.value === op.id))) {
      if (!pendingPreview) void getPreview(choice.value);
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
      state = data;
      available = true;
      updateAccess(Boolean(sending === 'load' || data.navigationBlocked));
    } catch {
      if (generation === revision) available = false;
    } finally {
      querying = false;
      render();
      schedule(generation !== revision ? 0 : (dialog.open || access.navigationBlocked || state?.operation?.state === 'working') ? 1000 : 5000);
    }
  }

  async function submit(action, body) {
    if (sending || !available || state?.operation?.state === 'working' || routeRunning) return;
    sending = action;
    chosenSeed = '';
    feedback = '';
    ++revision;
    if (action === 'load') updateAccess(true);
    render();
    try {
      const reply = await api('/api/maps/' + action, body);
      if (reply.operation && Array.isArray(reply.maps)) state = reply;
      else if (reply.state) state = {...state, operation: reply};
      if (action === 'save') name.value = '';
    } catch (error) {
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
  el('savedMapsOpen').onclick = () => { feedback = ''; dialog.showModal(); render(); void refresh(); };
  el('savedMapsClose').onclick = () => dialog.close();
  // Map names and pose-picker keys stay inside the modal. Escape still reaches the dashboard Stop shortcut.
  dialog.addEventListener('keydown', event => { if (event.key !== 'Escape') event.stopPropagation(); });
  dialog.addEventListener('close', () => { chosenSeed = ''; resetPreview(); });
  choice.onchange = () => { feedback = ''; chosenSeed = ''; resetPreview(); render(); };
  el('savedMapPickPose').onclick = () => { if (!load.disabled) { chosenSeed = choice.value; render(); } };
  name.oninput = render;
  el('savedMapSaveForm').onsubmit = event => {
    event.preventDefault();
    if (!save.disabled) void submit('save', {name: name.value.trim()});
  };
  load.onclick = () => { if (!load.disabled) void submit('load', {id: choice.value}); };
  el('savedMapSeedReset').onclick = () => { position = heading = cursor = null; renderPreview(); };
  seedLoad.onclick = () => {
    if (seedLoad.disabled || !preview || previewId !== choice.value) return;
    const pose = savedMapPose(preview.tile, position, heading);
    if (pose) void submit('load', {id: choice.value, seed: pose});
  };
  window.addEventListener('demobot-route', ({detail}) => {
    const running = Boolean(detail.running);
    if (routeRunning !== running) { routeRunning = running; render(); }
  });
  void refresh();
}

if (typeof module !== 'undefined' && module.exports) module.exports = {savedMapPose, mountSavedMaps};
else mountSavedMaps();
