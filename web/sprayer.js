'use strict';

// No saved enable state. A tab can only renew a hold that began here.
(() => {
  const el = id => document.getElementById(id);
  const enable = el('sprayerEnable'), stop = el('sprayerStop');
  const state = el('sprayerState'), message = el('sprayerMessage');
  const pumps = [1, 2].map(n => ({
    input: el('spraySpeed' + n), value: el('sprayValue' + n),
    applied: el('sprayApplied' + n), button: el('sprayHold' + n), contact: null
  }));
  let session = '', generation = 0, seq = 0, pending = false, feedback = null;
  let received = 0, timer, renewing = false, notice = '';
  const held = () => pumps.some(p => p.contact !== null);
  const fresh = () => feedback && performance.now() - received < 500;
  const ready = () => session && fresh() && feedback.ready && !feedback.reason;
  const post = async (body, keepalive = false) => {
    const response = await fetch('/api/sprayer', {
      method:'POST', cache:'no-store', keepalive, signal:AbortSignal.timeout(keepalive ? 1200 : 450),
      headers:{'Content-Type':'application/json', 'X-DemoBot-Drive':'1'}, body:JSON.stringify(body)
    });
    const result = await response.json();
    if (!response.ok) throw new Error(result.error || 'Sprayer request declined');
    return result;
  };

  function render() {
    const f = feedback;
    enable.disabled = Boolean(!f?.online || f.reason || f.enabled || pending || session);
    state.textContent = !f?.online ? 'Offline' : f.errors || (f.faults & ~1) ? 'Fault' :
      f.applied?.some(Boolean) ? 'Outputs active' : !session && f.enabled ? 'In use' :
      session ? (f.ready ? 'Ready' : 'Checking') : 'Connected';
    state.dataset.state = !f?.online ? 'waiting' : f.reason ? 'fault' : 'live';
    message.textContent = notice || f?.reason || (!f?.online ? 'Waiting for sprayer' : session ?
      'Release to stop. Each valve follows its pump.' : 'Set a speed and enable while parked.');
    el('sprayerBus').textContent = f?.online ?
      'CAN · v' + f.version + (f.errors ? ' · EFLG 0x' + f.errors.toString(16) :
        f.faults & 1 ? ' · Idle timeout' :
        Number.isInteger(f.sequence) ? ' · Seq ' + f.sequence + ' · Count ' + f.commands : '') :
      'CAN · 500 kbps';
    pumps.forEach((p, i) => {
      p.value.textContent = p.input.value + '%';
      p.applied.textContent = !f?.online ? 'No feedback' : f.applied[i] ?
        'Output ' + f.applied[i] + '% · valve commanded open' : 'Output off · valve commanded closed';
      p.button.disabled = !ready() || Number(p.input.value) === 0;
      p.button.dataset.held = String(p.contact !== null);
    });
  }

  function cancel(reason = '', force = false) {
    const shouldStop = force || session || pending;
    ++generation;
    session = '';
    pending = renewing = false;
    for (const p of pumps) p.contact = null;
    notice = reason;
    render();
    if (shouldStop) {
      const id = generation;
      void post({action:'stop'}, true).catch(() => {
        if (id === generation) { notice = 'Stop unconfirmed · check sprayer'; render(); }
      });
    }
  }

  async function poll() {
    clearTimeout(timer);
    const id = generation;
    try {
      const r = await fetch('/api/sprayer', {cache:'no-store',signal:AbortSignal.timeout(600)});
      if (!r.ok) throw new Error();
      const f = await r.json();
      if (id !== generation) return;
      feedback = f;
      if (notice === 'Sprayer link unavailable') notice = '';
      received = performance.now();
      if (session && (!f.enabled || f.reason || (held() && !f.ready))) {
        cancel(f.reason || 'Sprayer disabled');
      }
      render();
    } catch {
      if (id === generation) {
        feedback = null;
        cancel('Sprayer link unavailable');
      }
    } finally {
      if (id === generation || !session) {
        clearTimeout(timer);
        timer = setTimeout(poll, session ? 150 : feedback?.online ? 800 : 1800);
      }
    }
  }

  enable.addEventListener('click', async () => {
    if (enable.disabled || document.hidden) return;
    const pin = feedback.pin ? window.prompt('Enter the DemoBot drive PIN') : '';
    if (pin === null) return;
    const id = ++generation;
    pending = true;
    notice = '';
    render();
    try {
      const result = await post({action:'enable',pin});
      if (id !== generation || document.hidden) {
        if (id === generation) cancel();
        return;
      }
      session = result.session;
      seq = 0;
    } catch (e) {
      if (id === generation) notice = e.message;
    } finally {
      if (id === generation) {
        pending = false;
        void poll();
      }
    }
  });

  async function send(change = false) {
    if (!session || (renewing && !change)) return;
    if (document.hidden || !fresh() || (held() && !ready())) {
      cancel('Control link expired');
      return;
    }
    const id = generation, order = ++seq;
    const speeds = pumps.map(p => p.contact === null ? 0 : Number(p.input.value));
    renewing = true;
    try {
      await post({action:'hold',session,seq:order,speeds,
        timeMs:Math.floor(feedback.clockMs + performance.now() - received)});
    } catch (e) {
      if (id === generation && order === seq) cancel(e.message);
    } finally {
      if (id === generation && order === seq) renewing = false;
    }
  }

  for (const p of pumps) {
    function release(contact) {
      if (contact !== p.contact || contact === null) return;
      p.contact = null;
      render();
      void send(true);
    }
    function press(contact) {
      if (p.button.disabled || p.contact !== null || !ready()) return;
      p.contact = contact;
      render();
      void send(true);
    }
    p.input.value = '0';
    p.input.addEventListener('input', () => {
      if (!Number(p.input.value)) release(p.contact);
      render();
    });
    p.button.addEventListener('pointerdown', e => {
      if (e.button !== 0 || p.button.disabled) return;
      e.preventDefault();
      p.button.setPointerCapture(e.pointerId);
      press(e.pointerId);
    });
    for (const event of ['pointerup','pointercancel','lostpointercapture']) {
      p.button.addEventListener(event, e => release(e.pointerId));
    }
    p.button.addEventListener('keydown', e => {
      if (e.key !== ' ' && e.key !== 'Enter') return;
      e.preventDefault();
      if (!e.repeat) press(e.key);
    });
    p.button.addEventListener('keyup', e => release(e.key));
    p.button.addEventListener('blur', () => {
      if (typeof p.contact === 'string') release(p.contact);
    });
  }
  stop.addEventListener('click', () => cancel('', true));
  el('stop').addEventListener('click', () => cancel());
  window.addEventListener('keydown', e => { if (e.key === 'Escape') cancel(); });
  window.addEventListener('pagehide', () => cancel());
  window.addEventListener('blur', () => { if (session || pending) cancel(); });
  document.addEventListener('visibilitychange', () => {
    if (document.hidden && (session || pending)) cancel();
  });
  setInterval(() => {
    if (session && !fresh()) {
      feedback = null;
      cancel('Control link expired');
    }
    else if (held()) void send();
  }, 80);
  render();
  void poll();
})();
