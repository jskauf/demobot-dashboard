'use strict';

(() => {
  const find = id => document.getElementById(id);
  const canvas = find('slamMap');
  const ctx = canvas.getContext('2d');
  const status = find('mapStatus');
  const detail = find('mapDetail');
  const follow = find('mapFollow');
  const center = {x: 0, y: 0};
  let scale = 76;
  let pose = null;
  let tracked = false;
  let wheelsOnline = false;
  let layout = null;
  let readings = {};
  let scan = [];
  let tile = null;
  let wantedMap = 0;
  let loadingMap = false;
  let trail = [];
  let drag = null;

  function screen(x, y, width, height) {
    return [width / 2 - (y - center.y) * scale, height / 2 - (x - center.x) * scale];
  }

  function robotPoint(x, y, robot) {
    const [rx, ry, heading] = robot;
    return [rx + Math.cos(heading) * x - Math.sin(heading) * y, ry + Math.sin(heading) * x + Math.cos(heading) * y];
  }

  function drawGrid(width, height) {
    const interval = scale < 42 ? 2 : 1;
    const grid = interval * scale;
    const [ox, oy] = screen(0, 0, width, height);
    ctx.strokeStyle = '#23343b';
    ctx.lineWidth = 1;
    ctx.beginPath();
    for (let x = ((ox % grid) + grid) % grid; x <= width; x += grid) {
      ctx.moveTo(x, 0);
      ctx.lineTo(x, height);
    }
    for (let y = ((oy % grid) + grid) % grid; y <= height; y += grid) {
      ctx.moveTo(0, y);
      ctx.lineTo(width, y);
    }
    ctx.stroke();
  }

  function drawTile(width, height) {
    if (!tile) return;
    const {origin, resolution, image} = tile;
    const [x, y] = screen(origin[0], origin[1], width, height);
    const w = image.width * resolution * scale;
    const h = image.height * resolution * scale;
    ctx.save();
    ctx.translate(x, y);
    ctx.rotate(-origin[2] - Math.PI / 2);
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(image, 0, -h, w, h);
    ctx.restore();
  }

  function drawTrail(width, height) {
    if (trail.length < 2) return;
    ctx.strokeStyle = '#3b9eaa';
    ctx.lineWidth = 2;
    ctx.beginPath();
    trail.forEach(([x, y], i) => {
      const [sx, sy] = screen(x, y, width, height);
      if (i) ctx.lineTo(sx, sy);
      else ctx.moveTo(sx, sy);
    });
    ctx.stroke();
  }

  function drawScan(robot, width, height) {
    if (!layout) return;
    const lidar = layout.lidar;
    const sensorYaw = lidar.yaw_deg * Math.PI / 180;
    ctx.fillStyle = '#43a794';
    ctx.globalAlpha = .68;
    for (const [angle, distance] of scan) {
      if (distance < .12) continue;
      const theta = sensorYaw - angle * Math.PI / 180;
      const world = robotPoint(lidar.x + Math.cos(theta) * distance, lidar.y + Math.sin(theta) * distance, robot);
      const [x, y] = screen(...world, width, height);
      if (x >= 0 && y >= 0 && x <= width && y <= height) ctx.fillRect(x - 1, y - 1, 2, 2);
    }
    ctx.globalAlpha = 1;
  }

  function shortLabel(sensor, reading) {
    const name = {'Front left': 'FL', 'Front center': 'FC', 'Front right': 'FR', 'Rear left': 'RL', 'Rear right': 'RR'}[sensor.name];
    if (reading?.state === 'live') return name + ' ' + reading.meters.toFixed(2) + ' m';
    if (reading?.state === 'no_echo') return name + ' no echo';
    if (reading?.state === 'out_of_range') return name + ' out of range';
    return name + ' —';
  }

  function drawSonar(robot, width, height) {
    const labels = [];
    for (const sensor of layout.ultrasonic) {
      const start = screen(...robotPoint(sensor.x, sensor.y, robot), width, height);
      const reading = readings[sensor.channel];
      const live = reading?.state === 'live';
      const angle = -robot[2] - sensor.yaw_deg * Math.PI / 180 - Math.PI / 2;
      const ray = (live ? reading.meters : .28) * scale;
      const fan = Math.min(ray, .85 * scale);
      const cos = Math.cos(angle);
      const sin = Math.sin(angle);

      ctx.fillStyle = live ? 'rgba(255, 177, 65, .30)' : 'rgba(135, 151, 160, .17)';
      ctx.beginPath();
      ctx.moveTo(...start);
      ctx.arc(...start, fan, angle - .35, angle + .35);
      ctx.closePath();
      ctx.fill();
      ctx.strokeStyle = live ? '#ce791c' : '#8b9da1';
      ctx.lineWidth = live ? 1.8 : 1;
      ctx.beginPath();
      ctx.moveTo(...start);
      ctx.lineTo(start[0] + ray * cos, start[1] + ray * sin);
      ctx.stroke();
      if (live) {
        ctx.fillStyle = '#fee08d';
        ctx.beginPath();
        ctx.arc(start[0] + ray * cos, start[1] + ray * sin, 3.5, 0, Math.PI * 2);
        ctx.fill();
        ctx.stroke();
      }
      ctx.fillStyle = live ? '#f8c872' : '#a7b8b8';
      ctx.beginPath();
      ctx.arc(...start, 3.4, 0, Math.PI * 2);
      ctx.fill();

      // Stagger the front labels so they remain readable while following the bot.
      const reach = sensor.name === 'Front center' ? 47 : 35;
      const shift = sensor.yaw_deg === 0 && sensor.y ? Math.sign(sensor.y) * 54 : 0;
      const textX = start[0] + cos * reach - sin * shift;
      const textY = start[1] + sin * reach + cos * shift;
      labels.push({x: textX, y: textY, live, text: shortLabel(sensor, reading)});
    }
    return labels;
  }

  function drawLabels(labels, width, height) {
    ctx.font = '600 12px system-ui';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    for (const {x, y, live, text} of labels) {
      const size = ctx.measureText(text).width + 14;
      const sx = Math.max(size / 2 + 3, Math.min(width - size / 2 - 3, x));
      const sy = Math.max(12, Math.min(height - 12, y));
      ctx.fillStyle = '#172229';
      ctx.beginPath();
      ctx.roundRect(sx - size / 2, sy - 10, size, 20, 5);
      ctx.fill();
      ctx.fillStyle = live ? '#ffd397' : '#c0cbcd';
      ctx.fillText(text, sx, sy);
    }
  }

  function drawRobot(robot, width, height) {
    const [x, y] = screen(robot[0], robot[1], width, height);
    const length = Math.max(26, layout.body_length_m * scale);
    const span = Math.max(20, layout.body_width_m * scale);
    ctx.save();
    ctx.translate(x, y);
    ctx.rotate(-robot[2] - Math.PI / 2);
    ctx.fillStyle = '#10292c';
    ctx.strokeStyle = '#69f1cc';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.roundRect(-length / 2, -span / 2, length, span, Math.min(8, span / 4));
    ctx.fill();
    ctx.stroke();
    ctx.fillStyle = '#69f1cc';
    ctx.beginPath();
    ctx.moveTo(length * .27, 0);
    ctx.lineTo(-length * .12, -span * .22);
    ctx.lineTo(-length * .12, span * .22);
    ctx.closePath();
    ctx.fill();
    ctx.restore();
  }

  function redraw() {
    const {width, height} = canvas.getBoundingClientRect();
    if (!width || !height) return;
    const ratio = window.devicePixelRatio || 1;
    if (canvas.width !== Math.round(width * ratio) || canvas.height !== Math.round(height * ratio)) {
      canvas.width = Math.round(width * ratio);
      canvas.height = Math.round(height * ratio);
    }
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    ctx.clearRect(0, 0, width, height);
    drawGrid(width, height);
    drawTile(width, height);
    drawTrail(width, height);
    if (layout) {
      const robot = pose || [0, 0, 0];
      drawScan(robot, width, height);
      drawRobot(robot, width, height);
      const labels = drawSonar(robot, width, height);
      drawLabels(labels, width, height);
    }
    const ruler = scale > 120 ? .5 : scale < 45 ? 2 : 1;
    ctx.fillStyle = '#101b23';
    ctx.fillRect(9, height - 27, ruler * scale + 18, 20);
    ctx.strokeStyle = '#c3d3d1';
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(17, height - 12);
    ctx.lineTo(17 + ruler * scale, height - 12);
    ctx.stroke();
    ctx.font = '11px system-ui';
    ctx.textAlign = 'left';
    ctx.fillStyle = '#d4e1dd';
    ctx.fillText(ruler + ' m', 17, height - 20);
  }

  function setFollow(on) {
    follow.setAttribute('aria-pressed', String(on));
    if (on && pose) [center.x, center.y] = pose;
    redraw();
  }

  function zoom(factor) {
    scale = Math.max(14, Math.min(260, scale * factor));
    redraw();
  }

  find('mapZoomOut').onclick = () => zoom(1 / 1.3);
  find('mapZoomIn').onclick = () => zoom(1.3);
  follow.onclick = () => setFollow(follow.getAttribute('aria-pressed') !== 'true');
  find('mapFit').onclick = () => {
    if (!tile) return;
    const [x, y, yaw] = tile.origin;
    const w = tile.width * tile.resolution;
    const h = tile.height * tile.resolution;
    center.x = x + (Math.cos(yaw) * w - Math.sin(yaw) * h) / 2;
    center.y = y + (Math.sin(yaw) * w + Math.cos(yaw) * h) / 2;
    const view = canvas.getBoundingClientRect();
    const mapWidth = Math.abs(Math.sin(yaw) * w) + Math.abs(Math.cos(yaw) * h);
    const mapHeight = Math.abs(Math.cos(yaw) * w) + Math.abs(Math.sin(yaw) * h);
    scale = Math.min(170, (view.width - 44) / mapWidth, (view.height - 44) / mapHeight);
    setFollow(false);
  };
  canvas.addEventListener('pointerdown', event => {
    if (event.button !== 0) return;
    if (event.pointerType !== 'touch') event.preventDefault();
    canvas.setPointerCapture(event.pointerId);
    drag = {id: event.pointerId, x: event.clientX, y: event.clientY};
    canvas.dataset.dragging = 'true';
    setFollow(false);
  });
  canvas.addEventListener('pointermove', event => {
    if (drag?.id !== event.pointerId) return;
    center.x += (event.clientY - drag.y) / scale;
    center.y += (event.clientX - drag.x) / scale;
    drag.x = event.clientX;
    drag.y = event.clientY;
    redraw();
  });
  for (const name of ['pointerup', 'pointercancel', 'lostpointercapture']) {
    canvas.addEventListener(name, event => {
      if (drag?.id === event.pointerId) {
        drag = null;
        canvas.dataset.dragging = 'false';
      }
    });
  }

  async function loadMap() {
    if (!wantedMap || wantedMap === tile?.id || loadingMap) return;
    loadingMap = true;
    try {
      const response = await fetch('/api/map', {cache: 'no-store', signal: AbortSignal.timeout(8000)});
      if (!response.ok) return;
      const {png, ...geometry} = await response.json();
      const raw = Uint8Array.from(atob(png), c => c.charCodeAt(0));
      const image = await createImageBitmap(new Blob([raw], {type: 'image/png'}));
      if (tile && geometry.id < tile.id) trail = [];
      tile?.image.close();
      tile = {...geometry, image};
    } catch {
      // Keep the last successfully received map while the connection recovers.
    } finally {
      loadingMap = false;
      redraw();
    }
  }

  window.addEventListener('demobot-telemetry', ({detail: data}) => {
    const lastPose = pose;
    readings = data.ultrasonic;
    scan = data.lidar.points;
    tracked = Boolean(data.mapping?.pose);
    wheelsOnline = data.mapping?.wheels_online === true;
    if (tracked) {
      pose = data.mapping.pose;
      if (follow.getAttribute('aria-pressed') === 'true') [center.x, center.y] = pose;
      const last = trail[trail.length - 1];
      if (!last || Math.hypot(last[0] - pose[0], last[1] - pose[1]) > .08) {
        trail.push(pose);
        if (trail.length > 1400) trail.shift();
      }
    }
    const nextMap = data.mapping?.id || 0;
    if (!nextMap && wantedMap && !tracked) {
      tile?.image.close();
      tile = null;
      trail = [];
    }
    wantedMap = nextMap;
    loadMap();
    status.textContent = tracked && wheelsOnline ? 'Mapping' : (tracked ? 'Wheel feedback delayed' : (lastPose ? 'Pose delayed' : 'Waiting for SLAM'));
    status.dataset.state = tracked && wheelsOnline ? 'live' : 'waiting';
    detail.textContent = tracked ? 'Pose ' + pose[0].toFixed(2) + ', ' + pose[1].toFixed(2) + ' m · ' + Math.round(pose[2] * 180 / Math.PI) + '°' : 'Waiting for map pose';
    redraw();
  });

  async function loadLayout() {
    try {
      const response = await fetch('/api/layout', {signal: AbortSignal.timeout(5000)});
      if (!response.ok) throw new Error('Layout unavailable');
      layout = await response.json();
      redraw();
    } catch {
      setTimeout(loadLayout, 2500);
    }
  }
  new ResizeObserver(redraw).observe(canvas);
  loadLayout();
})();
