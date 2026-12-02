// One function per screen. Each gets the <div id="view"> element and fills it.
import {
  $, esc, pad, clamp, hhmmss, level, cfg, auth, S, P, C, save, activeMap, scored, roomBy,
  DOCK, DEFAULT_ROOMS, startAuto, stopCleaning, returnHome, manual,
  analyzeDirt, applyPrediction, DIRT_TYPES, getDoc, addDoc, deleteDoc,
  hardwareMode, tune, simOn, withTimeout, paired, pairRobot, unpairRobot, cmd,
  robotSched, pushSchedules, robotMap,
} from './core.js';
import { lidarCloud, clearLidarMap, lidarStats } from './core.js';
import { signOut } from 'https://www.gstatic.com/firebasejs/10.12.5/firebase-auth.js';
import { priorityLabel } from './priority.js';
import { addScan, bounds, castRoom, mappedArea, nearest, poseMm, scanPoints, CELL_MM } from './lidarmap.js';
import { byTimeOfDay, SLOTS } from './schedule.js';

const go = (r) => { location.hash = r; };
const tag = (t, c) => `<span class="tag ${c}">${esc(t)}</span>`;
const bar = (v, color = 'var(--blue)') => `<div class="bar"><i style="width:${clamp(v)}%;background:${color}"></i></div>`;
let pending = null;   // map image waiting to be named + saved
let schedForm = null; // last values typed into the Schedule form, kept across redraws
let raf = 0;

/* ------------------------------------------------------------ map drawing */
function fit(cv, h) {
  const dpr = Math.min(devicePixelRatio || 1, 2);
  cv.style.height = h + 'px';
  cv.width = cv.clientWidth * dpr;
  cv.height = h * dpr;
  const ctx = cv.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  return [ctx, cv.clientWidth, h];
}

function drawHouse(cv, { h = 280, path = false, labels = true } = {}) {
  const [ctx, W, H] = fit(cv, h);
  const m = activeMap();
  ctx.clearRect(0, 0, W, H);
  ctx.fillStyle = '#f8fafc';
  ctx.fillRect(0, 0, W, H);

  const paint = () => {
    if (labels || !m) {
      for (const r of S.rooms) {
        const x = r.x * W, y = r.y * H, w = r.w * W, hh = r.h * H;
        const d = clamp(r.dirtLevel) / 100;
        ctx.fillStyle = m ? `rgba(220,38,38,${d * 0.18})` : `rgba(148,163,184,${0.10 + d * 0.22})`;
        ctx.fillRect(x, y, w, hh);
        ctx.strokeStyle = '#94a3b8';
        ctx.lineWidth = 1.5;
        ctx.strokeRect(x, y, w, hh);
        if (labels) {
          ctx.fillStyle = '#334155';
          ctx.font = '600 11px Segoe UI, sans-serif';
          ctx.fillText(r.name, x + 8, y + 18);
        }
      }
    }
    if (path && (S.robot.path || []).length > 1) {
      ctx.strokeStyle = '#2563eb';
      ctx.lineWidth = 2;
      ctx.setLineDash([5, 4]);
      ctx.beginPath();
      S.robot.path.forEach(([px, py], i) => (i ? ctx.lineTo(px * W, py * H) : ctx.moveTo(px * W, py * H)));
      ctx.stroke();
      ctx.setLineDash([]);
    }
    // dock
    ctx.fillStyle = '#16a34a';
    ctx.fillRect(DOCK.x * W - 14, DOCK.y * H - 8, 28, 8);
    // robot
    const rx = (S.robot.x ?? DOCK.x) * W, ry = (S.robot.y ?? DOCK.y) * H;
    ctx.fillStyle = '#0f172a';
    ctx.beginPath(); ctx.arc(rx, ry, 9, 0, 7); ctx.fill();
    ctx.fillStyle = '#38bdf8';
    ctx.beginPath(); ctx.arc(rx, ry, 3.5, 0, 7); ctx.fill();
  };

  if (m?.image) {
    const img = new Image();
    img.onload = () => {
      const s = Math.min(W / img.width, H / img.height);
      ctx.drawImage(img, (W - img.width * s) / 2, (H - img.height * s) / 2, img.width * s, img.height * s);
      paint();
    };
    img.src = m.image;
  } else paint();
}

// ------------------------------------------------------------- LiDAR views
// Two things the Map screen has to answer: "is the LiDAR working" (live radar,
// robot-centric) and "what has it found" (room map, world-frame, accumulated).

const SIM_CLOUD = new Map();   // demo cloud, so the screen isn't blank without hardware

// When no real returns have arrived, cast the active room's own rectangle so the
// screen shows the shape a real scan makes. Fixed in the world frame, never around
// the robot: a room that follows the robot smears instead of building up.
function fakeRoom() {
  const r = roomBy(S.robot.room) || { x: 0.3, y: 0.3, w: 0.4, h: 0.4 };
  const hw = S.robot.houseW || 8000, hh = S.robot.houseH || 6000;
  const box = {
    x0: (r.x - 0.5) * hw, x1: (r.x + r.w - 0.5) * hw,
    y0: (0.97 - r.y - r.h) * hh, y1: (0.97 - r.y) * hh,
  };
  return { box, objects: [
    { x: box.x0 + (box.x1 - box.x0) * 0.62, y: box.y0 + (box.y1 - box.y0) * 0.30, r: 260 },
    { x: box.x0 + (box.x1 - box.x0) * 0.25, y: box.y0 + (box.y1 - box.y0) * 0.70, r: 180 },
  ] };
}

const liveScan = () => {
  const s = S.robot.scan;
  return s?.length && s.some((v) => v > 0) ? s : null;
};

// Accumulated cloud in world mm, plus the robot's pose in the same frame.
function cloudNow() {
  const [x, y] = poseMm(S.robot.x ?? 0.5, S.robot.y ?? 0.97, S.robot.houseW, S.robot.houseH);
  const live = liveScan();
  if (live) return { cloud: lidarCloud, px: x, py: y, scan: live, live: true };
  // Docked outside every room: scan from just inside the nearest one instead of
  // casting from a spot with no walls around it.
  const { box, objects } = fakeRoom();
  const px = clampTo(x, box.x0 + 300, box.x1 - 300), py = clampTo(y, box.y0 + 300, box.y1 - 300);
  const scan = castRoom(px, py, S.robot.heading || 0, box, objects);
  addScan(SIM_CLOUD, scan, px, py, S.robot.heading || 0);
  return { cloud: SIM_CLOUD, px, py, scan, live: false };
}
const clampTo = (v, lo, hi) => Math.min(hi, Math.max(lo, v));

// The boustrophedon laid over the map: RED where the robot still has to go, GREEN
// where it has already swept. Derived from the map itself - lanes one cleaning width
// apart across whatever floor has been found - so the plan appears as soon as there
// is a room to plan in, and fills in green cell by cell as the robot drives it.
function drawLanePlan(ctx, m, ox, oy, k) {
  const step = Math.max(2, Math.round((m.laneMm || 220) / m.cell));
  const cellAt = (ix, iy) => m.g[iy * m.w + ix];
  const cx = (ix) => ox + (ix + 0.5) * k;
  const cy = (iy) => oy + (m.h - 1 - iy + 0.5) * k;     // grid row 0 is the low world Y

  ctx.lineWidth = Math.max(2, k * 0.55);
  ctx.lineCap = 'round';
  const run = (ixA, ixB, iy, done) => {
    ctx.strokeStyle = done ? '#22c55e' : '#ef4444';
    ctx.globalAlpha = done ? 0.95 : 0.6;
    ctx.beginPath();
    ctx.moveTo(cx(ixA), cy(iy));
    ctx.lineTo(cx(ixB), cy(iy));
    ctx.stroke();
  };

  let dir = 1;
  for (let iy = 0; iy < m.h; iy += step) {
    let x0 = -1, x1 = -1;                                // the floor in this row
    for (let ix = 0; ix < m.w; ix++) {
      const c = cellAt(ix, iy);
      if (c === '-' || c === '*') { if (x0 < 0) x0 = ix; x1 = ix; }
    }
    if (x0 < 0 || x1 - x0 < 2) continue;                 // no real lane here
    const from = dir > 0 ? x0 : x1, to = dir > 0 ? x1 : x0;
    let start = from, was = cellAt(from, iy) === '*';
    for (let ix = from; dir > 0 ? ix <= to : ix >= to; ix += dir) {
      const done = cellAt(ix, iy) === '*';
      if (done !== was) { run(start, ix, iy, was); start = ix; was = done; }
    }
    run(start, to, iy, was);
    dir = -dir;                                          // next lane runs back the other way
  }
  ctx.globalAlpha = 1;
}

// The robot's own occupancy grid, drawn cell by cell. This is the map it actually
// navigates on - built at the pose it corrected by matching each scan against the
// map, so it does not smear the way a pure odometry replay does.
//   '.' never seen   '-' floor   '*' floor already cleaned   '#' wall
// Cell-index box around everything seen plus the robot, so a 3 x 3 m room fills the
// canvas instead of sitting as a speck in the middle of the 8 x 6 m grid.
function seenBox(m) {
  const rx = Math.floor((m.x - m.x0) / m.cell), ry = Math.floor((m.y - m.y0) / m.cell);
  let x0 = rx, x1 = rx, y0 = ry, y1 = ry;
  for (let iy = 0; iy < m.h; iy++) {
    for (let ix = 0; ix < m.w; ix++) {
      if (m.g[iy * m.w + ix] === '.') continue;
      if (ix < x0) x0 = ix; if (ix > x1) x1 = ix; if (iy < y0) y0 = iy; if (iy > y1) y1 = iy;
    }
  }
  const pad = 4, side = Math.max(x1 - x0 + 1, y1 - y0 + 1, 20) + pad * 2;
  return { bx: (x0 + x1 + 1) / 2 - side / 2, by: (y0 + y1 + 1) / 2 - side / 2, side };
}

function drawGrid(cv, m) {
  const [ctx, W, H] = fit(cv, 360);
  const box = seenBox(m);
  const k = Math.min(W, H) / box.side;           // square cells, whatever the canvas
  // Cell (ix, iy) is drawn at (ox + ix*k, oy + (h-1-iy)*k). Grid row 0 is the LOW
  // world Y and canvas Y grows downward, so rows are flipped or the room is mirrored.
  // Chosen so the box's centre lands on the canvas centre.
  const ox = W / 2 - (box.bx + box.side / 2) * k;
  const oy = H / 2 - (m.h - (box.by + box.side / 2)) * k;
  const bg = ctx.createRadialGradient(W / 2, H / 2, 10, W / 2, H / 2, Math.max(W, H) * 0.7);
  bg.addColorStop(0, '#1e1b4b'); bg.addColorStop(1, '#0b1020');
  ctx.fillStyle = bg;
  ctx.fillRect(0, 0, W, H);

  const paint = { '-': '#334155', '*': '#10b981', '#': '#38bdf8' };
  for (let iy = 0; iy < m.h; iy++) {
    for (let ix = 0; ix < m.w; ix++) {
      const ch = m.g[iy * m.w + ix];
      const c = paint[ch];
      if (!c) continue;                          // never seen: leave it dark
      ctx.fillStyle = c;
      ctx.shadowBlur = ch === '#' ? 6 : 0;
      ctx.shadowColor = '#38bdf8';
      ctx.fillRect(ox + ix * k, oy + (m.h - 1 - iy) * k, Math.ceil(k), Math.ceil(k));
    }
  }
  ctx.shadowBlur = 0;

  drawLanePlan(ctx, m, ox, oy, k);

  const px = (x) => ox + ((x - m.x0) / m.cell) * k;
  const py = (y) => oy + (m.h - (y - m.y0) / m.cell) * k;     // world y -> canvas, same frame as the cells

  // The route the robot has driven this run, recorded on the robot itself (so it
  // survives a reload of this page), ending at where it is now.
  if ((m.route || []).length > 1) {
    ctx.strokeStyle = '#f472b6';
    ctx.lineWidth = 2;
    ctx.lineJoin = 'round';
    ctx.beginPath();
    m.route.forEach(([x, y], i) => (i ? ctx.lineTo(px(x), py(y)) : ctx.moveTo(px(x), py(y))));
    ctx.lineTo(px(m.x), py(m.y));
    ctx.stroke();
  }

  if (m.seeking) {                               // where it is heading next
    ctx.strokeStyle = '#facc15';
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.arc(px(m.seekX), py(m.seekY), 7, 0, 7);
    ctx.moveTo(px(m.x), py(m.y));
    ctx.lineTo(px(m.seekX), py(m.seekY));
    ctx.stroke();
  }

  ctx.fillStyle = '#16a34a';                     // dock, at the world origin
  ctx.fillRect(px(0) - 4, py(0) - 3, 8, 6);

  const th = ((m.th || 0) * Math.PI) / 180;
  ctx.fillStyle = '#e2e8f0';
  ctx.beginPath(); ctx.arc(px(m.x), py(m.y), 5, 0, 7); ctx.fill();
  ctx.strokeStyle = '#facc15';
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(px(m.x), py(m.y));
  ctx.lineTo(px(m.x + Math.cos(th) * 350), py(m.y + Math.sin(th) * 350));
  ctx.stroke();

  ctx.fillStyle = '#94a3b8';
  ctx.font = '11px Segoe UI, sans-serif';
  ctx.fillRect(12, H - 18, (1000 / m.cell) * k, 2);
  ctx.fillText('1 m', 12, H - 24);
}

// The robot's grid, kept between repaints. The Map screen repaints on every 1.5 s
// telemetry push; fetching the grid afresh each time meant the browser's own point
// cloud was drawn first and the robot's grid a moment later - two different maps
// flickering on one canvas. Now the last grid is drawn straight away and refreshed
// in the background, at most every 2.5 s.
let lastGrid = null, gridAt = 0, gridBusy = false;

// The room the LiDAR has built so far: every revolution replayed into one frame,
// so walls and furniture stay on screen after the beam has moved past them.
function drawRoomMap(cv, { cloud, px, py, scan }, nearMm) {
  const [ctx, W, H] = fit(cv, 340);
  const b = bounds(cloud, px, py);
  const k = Math.min(W, H) / b.side;                 // one scale for both axes: no oval rooms
  const ox = (W - b.side * k) / 2, oy = (H - b.side * k) / 2;
  const X = (wx) => ox + (wx - b.x0) * k;
  const Y = (wy) => oy + (b.y0 + b.side - wy) * k;   // world +Y is up, canvas +Y is down

  ctx.fillStyle = '#0b1220';
  ctx.fillRect(0, 0, W, H);

  ctx.strokeStyle = '#1e293b';
  ctx.lineWidth = 1;
  for (let g = Math.ceil(b.x0 / 1000) * 1000; g < b.x0 + b.side; g += 1000) {
    ctx.beginPath(); ctx.moveTo(X(g), 0); ctx.lineTo(X(g), H); ctx.stroke();
  }
  for (let g = Math.ceil(b.y0 / 1000) * 1000; g < b.y0 + b.side; g += 1000) {
    ctx.beginPath(); ctx.moveTo(0, Y(g)); ctx.lineTo(W, Y(g)); ctx.stroke();
  }

  // Confirmed structure vs a single hit vs something close enough to stop for.
  for (const c of cloud.values()) {
    const close = c.mm <= nearMm;
    ctx.fillStyle = close ? '#f87171' : c.n >= 3 ? '#7dd3fc' : '#38bdf877';
    const r = close ? 2.6 : c.n >= 3 ? 2 : 1.4;
    ctx.fillRect(X(c.x) - r, Y(c.y) - r, r * 2, r * 2);
  }

  // The revolution happening right now, drawn as beams over the map it is adding to.
  {
    ctx.strokeStyle = '#22c55e33';
    ctx.beginPath();
    for (const [x, y] of scanPoints(scan, px, py, S.robot.heading || 0)) {
      ctx.moveTo(X(px), Y(py)); ctx.lineTo(X(x), Y(y));
    }
    ctx.stroke();
  }

  // Dock sits at the world origin — that is where odometry is zeroed on every run.
  ctx.fillStyle = '#16a34a';
  ctx.fillRect(X(0) - 5, Y(0) - 3, 10, 6);

  const th = ((S.robot.heading || 0) * Math.PI) / 180;
  ctx.fillStyle = '#e2e8f0';
  ctx.beginPath(); ctx.arc(X(px), Y(py), 6, 0, 7); ctx.fill();
  ctx.strokeStyle = '#facc15';
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(X(px), Y(py));
  ctx.lineTo(X(px + Math.cos(th) * 400), Y(py + Math.sin(th) * 400));
  ctx.stroke();

  ctx.fillStyle = '#94a3b8';
  ctx.font = '11px Segoe UI, sans-serif';
  ctx.fillRect(12, H - 18, 1000 * k, 2);
  ctx.fillText('1 m', 12, H - 24);
}

// Live radar: this revolution only, robot at the centre, 4 m out.
function drawRadar(ctx, W, H, scan, sweep, nearMm) {
  const cx = W / 2, cy = H / 2, R = Math.min(W, H) / 2 - 16;
  const k = R / 4000;                                 // 4 m to the outer ring
  ctx.fillStyle = '#0b1220';
  ctx.fillRect(0, 0, W, H);

  ctx.strokeStyle = '#1e293b';
  ctx.fillStyle = '#475569';
  ctx.font = '10px Segoe UI, sans-serif';
  for (let m = 1; m <= 4; m++) {
    ctx.beginPath(); ctx.arc(cx, cy, m * 1000 * k, 0, 7); ctx.stroke();
    ctx.fillText(m + ' m', cx + 3, cy - m * 1000 * k - 3);
  }

  // The stop radius, so "too close" is something you can see rather than read.
  ctx.strokeStyle = '#f8717155';
  ctx.beginPath(); ctx.arc(cx, cy, nearMm * k, 0, 7); ctx.stroke();

  // Bearings are negated throughout: canvas Y grows downwards, so without this the
  // whole picture is mirrored and an obstacle on the left is drawn on the right.
  const step = (2 * Math.PI) / scan.length;
  scan.forEach((mm, i) => {
    if (!mm) return;
    const a = -i * step, d = Math.min(mm, 4000) * k;
    ctx.fillStyle = mm <= nearMm ? '#f87171' : mm < 1500 ? '#fbbf24' : '#38bdf8';
    ctx.beginPath();
    ctx.moveTo(cx, cy);
    ctx.arc(cx, cy, d, a - step / 2, a + step / 2);
    ctx.closePath();
    ctx.globalAlpha = 0.55;
    ctx.fill();
    ctx.globalAlpha = 1;
    ctx.fillRect(cx + Math.cos(a) * d - 1.5, cy + Math.sin(a) * d - 1.5, 3, 3);
  });

  ctx.strokeStyle = '#22c55e';
  ctx.lineWidth = 1.5;
  ctx.beginPath(); ctx.moveTo(cx, cy);
  ctx.lineTo(cx + Math.cos(-sweep) * R, cy + Math.sin(-sweep) * R);
  ctx.stroke();

  ctx.fillStyle = '#e2e8f0';
  ctx.beginPath(); ctx.arc(cx, cy, 5, 0, 7); ctx.fill();
  ctx.fillStyle = '#94a3b8';
  ctx.fillText('nose', cx + R - 26, cy - 5);
}

/* ---------------------------------------------------------------- helpers */
function shrink(file, max = 1000) {
  return new Promise((res, rej) => {
    const img = new Image();
    img.onload = () => {
      let q = 0.75, url;
      do {
        const s = Math.min(1, max / img.width);
        const c = document.createElement('canvas');
        c.width = Math.round(img.width * s); c.height = Math.round(img.height * s);
        c.getContext('2d').drawImage(img, 0, 0, c.width, c.height);
        url = c.toDataURL('image/jpeg', q);
        max -= 200; q -= 0.1;                      // Firestore docs cap at 1 MB
      } while (url.length > 9e5 && max > 300);
      URL.revokeObjectURL(img.src);
      res(url);
    };
    img.onerror = rej;
    img.src = URL.createObjectURL(file);
  });
}

const bigButton = (el, { icon, title, note, label, cls, onclick }) => {
  el.innerHTML = `<div class="card center">
    <div style="font-size:52px">${icon}</div>
    <h3 style="font-size:16px;color:var(--ink)">${esc(title)}</h3>
    <p class="hint" style="max-width:420px">${esc(note)}</p>
    <button class="btn ${cls}" id="go" style="min-width:200px">${esc(label)}</button>
    <a href="#dashboard" class="hint">Cancel</a></div>`;
  $('#go').onclick = onclick;
};

/* -------------------------------------------------------------- dashboard */
function dashboard(el) {
  const r = S.robot, top = scored()[0];
  const dirt = S.rooms.length ? Math.round(S.rooms.reduce((a, b) => a + b.dirtLevel, 0) / S.rooms.length) : 0;
  const pred = S.rooms.length ? Math.round(S.rooms.reduce((a, b) => a + b.predictedDirt, 0) / S.rooms.length) : 0;
  // Stale "Online" from an old session must not show when nothing is driving the data.
  const online = r.mcu === 'Online' && (paired() || simOn());
  el.innerHTML = `
  ${paired() ? '' : `<div class="card row" style="margin-bottom:14px;border-color:#fcd34d;background:#fffbeb">
    <span><b>No robot connected.</b> <span class="hint">${simOn() ? 'Showing simulated data. ' : ''}Enter your robot's Machine ID and password to control it.</span></span>
    <a class="btn" href="#pair" style="text-decoration:none;white-space:nowrap">CONNECT ROBOT</a></div>`}
  <div class="grid g4">
    <div class="card"><h3>Robot Status</h3><div class="big" style="color:${online ? 'var(--green)' : 'var(--red)'}">${online ? 'ONLINE' : 'OFFLINE'}</div><span class="hint">${esc(r.status || '')}</span></div>
    <div class="card"><h3>Current Room</h3><div class="big">${esc(r.room || '—')}</div><span class="hint">${esc(r.nav || '')}</span></div>
    <div class="card"><h3>Battery</h3><div class="big">${Math.round(r.battery ?? 0)}% 🔋</div>${bar(r.battery, 'var(--green)')}</div>
    <div class="card"><h3>Cleaning Progress</h3><div class="big">${Math.round(r.progress ?? 0)}%</div>${bar(r.progress)}</div>
  </div>
  <div class="grid g3" style="margin-top:14px">
    <div class="card" style="grid-column:span 2"><h3>Home Map</h3><canvas id="cv"></canvas></div>
    <div class="card"><h3>Quick Info</h3>
      <div class="kv"><span>Mode</span><b>${esc(r.mode || 'ADAPTIVE')}</b></div>
      <div class="kv"><span>Wi-Fi</span>${tag(r.wifi || '—', 't-green')}</div>
      <div class="kv"><span>Bluetooth</span>${tag(r.bluetooth || '—', 't-blue')}</div>
      <div class="kv"><span>Sensors</span>${tag(r.sensors || '—', 't-green')}</div>
      <div class="kv"><span>ESP32</span>${tag(r.mcu || '—', online ? 't-green' : 't-red')}</div>
      <div class="kv"><span>AI engine</span>${tag(cfg.ai ? 'Groq ready' : 'Offline mode', cfg.ai ? 't-green' : 't-amber')}</div>
    </div>
  </div>
  <div class="grid g4" style="margin-top:14px">
    <div class="card"><h3>Current Dirt Level</h3><div class="big">${dirt}%</div>${tag(...level(dirt))}</div>
    <div class="card"><h3>Predicted Dirt</h3><div class="big">${pred}%</div>${tag(...level(pred))}</div>
    <div class="card"><h3>Highest Priority Room</h3><div class="big" style="color:var(--blue)">${esc(top?.name || '—')}</div><span class="hint">score ${top?.score ?? 0}</span></div>
    <div class="card"><h3>Navigation Status</h3><div class="big">${esc(r.nav || 'Idle')}</div><span class="hint">x ${(r.x ?? 0).toFixed(2)} · y ${(r.y ?? 0).toFixed(2)}</span></div>
  </div>
  <div class="grid g3" style="margin-top:14px">
    <button class="btn" id="b1">START CLEANING</button>
    <button class="btn blue" id="b2">ADD MAP</button>
    <button class="btn violet" id="b3">VIEW MAP</button>
  </div>`;
  drawHouse($('#cv'), { h: 230, path: r.status === 'CLEANING' });
  $('#b1').onclick = () => go('start');
  $('#b2').onclick = () => go('addmap');
  $('#b3').onclick = () => go('map');
}

/* --------------------------------------------------------- map add / save */
function addmap(el) {
  el.innerHTML = `<div class="card">
    <h3>Upload floor plan image of your home (JPG / PNG)</h3>
    <div class="drop" id="drop">
      <div style="font-size:38px">⬆</div>
      <div>Drag &amp; drop your map here</div><div class="hint">or</div>
      <button class="btn" id="pick">CHOOSE FILE</button>
      <input type="file" id="file" accept="image/png,image/jpeg" hidden>
    </div>
    <ul class="hint" style="margin:14px 0 0;padding-left:18px">
      <li>Make sure the image is clear and top view</li>
      <li>Supported format: JPG, PNG</li>
      <li>Recommended size: 1000x1000 px or above</li>
    </ul>
    <div id="msg"></div></div>`;

  const load = async (file) => {
    if (!file || !/^image\/(png|jpeg)$/.test(file.type)) { $('#msg').innerHTML = '<div class="err" style="margin-top:12px">Please choose a JPG or PNG image.</div>'; return; }
    $('#msg').innerHTML = '<div class="hint" style="margin-top:12px">Processing…</div>';
    pending = await shrink(file);
    go('preview');
  };
  const d = $('#drop');
  $('#pick').onclick = () => $('#file').click();
  $('#file').onchange = (e) => load(e.target.files[0]);
  d.ondragover = (e) => { e.preventDefault(); d.classList.add('over'); };
  d.ondragleave = () => d.classList.remove('over');
  d.ondrop = (e) => { e.preventDefault(); d.classList.remove('over'); load(e.dataTransfer.files[0]); };
}

function preview(el) {
  if (!pending) return go('addmap');
  el.innerHTML = `<div class="card">
    <img src="${pending}" class="thumb" style="height:320px;object-fit:contain">
    <div style="margin-top:14px">
      <label class="hint">Map Name</label>
      <input id="nm" value="My Home Map" maxlength="40">
    </div>
    <div class="row" style="margin-top:14px;justify-content:flex-end">
      <button class="btn ghost" id="cancel">CANCEL</button>
      <button class="btn" id="ok">SAVE MAP</button>
    </div></div>`;
  $('#cancel').onclick = () => { pending = null; go('addmap'); };
  $('#ok').onclick = async (e) => {
    e.target.disabled = true;
    const ref = await addDoc(C('maps'), { name: $('#nm').value.trim() || 'Home Map', image: pending, createdAt: Date.now() });
    await save(P('state', 'settings'), { activeMap: ref.id });
    pending = null;
    go('homemap');
  };
}

function homemap(el) {
  const m = activeMap();
  el.innerHTML = `<div class="grid g3">
    <div class="card" style="grid-column:span 2">
      <h3>${m ? esc(m.name) : 'Default layout (no map uploaded)'}</h3>
      <canvas id="cv"></canvas>
      <div class="row" style="margin-top:12px;justify-content:flex-start">
        <button class="btn blue" id="add">ADD MAP</button>
        ${m ? '<button class="btn ghost" id="del">Delete this map</button>' : ''}
      </div>
    </div>
    <div class="card"><h3>Saved Maps</h3>${S.maps.length ? S.maps.map((x) => `
      <div class="kv"><span>${esc(x.name)}</span>
        <button class="btn ghost" data-use="${x.id}" style="padding:4px 10px;font-size:12px">${x.id === m?.id ? 'Active' : 'Use'}</button></div>`).join('')
      : '<p class="hint">No maps yet. Upload one with “Add Map”.</p>'}
    </div></div>`;
  drawHouse($('#cv'), { h: 340 });
  $('#add').onclick = () => go('addmap');
  const del = $('#del');
  if (del) del.onclick = async () => { await deleteDoc(P('maps', m.id)); await save(P('state', 'settings'), { activeMap: null }); };
  el.querySelectorAll('[data-use]').forEach((b) => { b.onclick = () => save(P('state', 'settings'), { activeMap: b.dataset.use }); });
}

/* ------------------------------------------------------- cleaning control */
// Brushes and suction run only in auto clean (or from the Manual page's own switch),
// so Start means exactly one thing: clean the room lane by lane.
function start(el) {
  el.innerHTML = `<div class="card center">
    <div style="font-size:52px">🧹</div>
    <h3 style="font-size:16px;color:var(--ink)">Auto clean — lane by lane</h3>
    <p class="hint" style="max-width:460px">Like a robot vacuum: drives a straight lane to the wall, U-turns one
      brush-width over, runs the next lane back, and repeats across the room. Then it crosses to any patch the
      map says it missed, and returns to the dock.</p>
    <p class="hint" style="max-width:460px">The brushes start first (slowly) and the wheels follow a second later.
      Suction runs only while the wheels are moving.</p>
    <button class="btn violet" id="auto" style="min-width:240px">START AUTO CLEAN</button>
    <div id="m" class="hint"></div>
    <p class="hint">Want the brushes while you drive it yourself? Use the <a href="#manual">Manual Control</a> page.</p>
    <a href="#dashboard" class="hint">Cancel</a></div>`;
  $('#auto').onclick = async (e) => {
    e.target.disabled = true;
    const r = await startAuto();
    if (r.ok) return go('cleaning');
    $('#m').innerHTML = `<span style="color:var(--red)">✗ ${esc(r.reason || 'robot did not answer')}</span>`;
    e.target.disabled = false;
  };
}

const stop = (el) => bigButton(el, {
  icon: '⏹', title: 'Robot will stop immediately.',
  note: 'The current cleaning session ends where the robot stands. It stays put until you start again or send it home.',
  label: 'STOP NOW', cls: 'red', onclick: async () => { await stopCleaning(); go('dashboard'); },
});

const home = (el) => bigButton(el, {
  icon: '🏠', title: 'Robot will return to the charging station.',
  note: 'Navigation switches to dock-seeking and charging resumes on arrival.',
  label: 'RETURN HOME', cls: 'violet', onclick: async () => { await returnHome(); go('dashboard'); },
});

function cleaning(el) {
  const r = S.robot;
  const room = roomBy(r.room);
  const dirt = Math.round(room?.dirtLevel ?? 0);
  el.innerHTML = `<div class="grid g3">
    <div class="card"><h3>Current Room</h3><div class="big">${esc(r.room || '—')}</div></div>
    <div class="card"><h3>Progress</h3><div class="big">${Math.round(r.progress ?? 0)}%</div>${bar(r.progress)}</div>
    <div class="card"><h3>Status</h3><div class="big" style="color:var(--green)">${esc(r.status || '')}</div><span class="hint">${esc(r.nav || '')}</span></div>
  </div>
  <div class="grid g3" style="margin-top:14px">
    <div class="card" style="grid-column:span 2"><h3>Live path</h3><canvas id="cv"></canvas></div>
    <div class="card">
      <div class="kv"><span>Dirt Found</span><b>${dirt}% ${tag(...level(dirt))}</b></div>
      <div class="kv"><span>Time Elapsed</span><b>${hhmmss(r.elapsed || 0)}</b></div>
      <div class="kv"><span>Area Cleaned</span><b>${r.area ?? 0} m²</b></div>
      <div class="kv"><span>Battery</span><b>${Math.round(r.battery ?? 0)}% 🔋</b></div>
      <div class="kv"><span>Queue</span><b>${esc((r.queue || []).join(' → ') || '—')}</b></div>
      <div class="stack" style="margin-top:12px">
        <button class="btn red" id="s">STOP</button>
        <button class="btn violet" id="h">RETURN HOME</button>
      </div>
    </div></div>`;
  drawHouse($('#cv'), { h: 300, path: true });
  $('#s').onclick = () => stopCleaning().then(() => go('dashboard'));
  $('#h').onclick = () => returnHome().then(() => go('dashboard'));
}

function manualScreen(el) {
  el.innerHTML = `<div class="card center">
    <h3 style="color:var(--ink);font-size:15px">Control the robot manually</h3>
    <div class="pad">
      <span></span><button data-d="forward">↑</button><span></span>
      <button data-d="left">←</button><button data-d="stop" class="stopb">■</button><button data-d="right">→</button>
      <span></span><button data-d="backward">↓</button><span></span>
    </div>
    <p class="hint">Forward · Left · Stop · Right · Backward — each press is sent straight to the ESP32.</p>
    <p class="hint">🎙 Or press <b>Voice</b> (top right) and say <b>forward</b>, <b>back</b>, <b>left</b>, <b>right</b>, <b>stop</b>, <b>start cleaning</b> or <b>go home</b>.</p>
    <button class="btn ${S.robot.brushOn ? 'red' : ''}" id="brush" style="min-width:220px">🧹 BRUSHES ${S.robot.brushOn ? 'OFF' : 'ON'}</button>
    <p class="hint" style="margin-top:-6px">Brushes: <b>${S.robot.brushOn ? 'running (slow)' : 'off'}</b> — in manual mode they run only when you switch them on here.</p>
    <canvas id="cv" style="max-width:520px"></canvas>
    <div class="hint" id="last">Last command: ${esc(S.robot.command || 'none')}</div></div>`;
  drawHouse($('#cv'), { h: 220 });
  $('#brush').onclick = async (e) => {
    const want = !S.robot.brushOn;
    e.target.disabled = true;
    const r = await cmd('brush:' + (want ? 'on' : 'off'), { brushOn: want });
    if (!r.ok) S.robot.brushOn = !want;            // cmd() set it optimistically; undo
    manualScreen(el);                              // redraw the button, then report
    const last = $('#last');
    last.textContent = r.ok ? `✓ Brushes ${want ? 'on' : 'off'}` : `✗ Not delivered (${r.reason || 'robot did not answer'})`;
    last.style.color = r.ok ? 'var(--green)' : 'var(--red)';
  };
  el.querySelectorAll('[data-d]').forEach((b) => {
    b.onclick = async () => {
      const last = $('#last');
      last.textContent = `Sending manual:${b.dataset.d}…`;
      const r = await manual(b.dataset.d);
      // Name the machine that answered. A 200 only proves *something* replied, and
      // the mock robot (npm run mock) answers just as cheerfully as the real one —
      // without this you read "delivered" while the actual robot never moved.
      last.textContent = r.ok
        ? `✓ ${S.settings.machineId || 'Robot'} at ${S.settings.robotUrl || '?'} received manual:${b.dataset.d}`
        : `✗ Not delivered (${r.reason || 'robot did not answer'}) — check Connect Robot`;
      last.style.color = r.ok ? 'var(--green)' : 'var(--red)';
    };
  });
}

/* ------------------------------------------------------------ AI analysis */
async function ai(el) {
  const a = S.analysis || (S.analysis = await withTimeout(getDoc(P('state', 'analysis')), 4000).then((d) => d.data() || null).catch(() => null));
  const top = scored()[0] || {};
  const ring = (v) => `<svg viewBox="0 0 42 42" width="120" height="120">
      <circle cx="21" cy="21" r="16" fill="none" stroke="#e2e8f0" stroke-width="5"/>
      <circle cx="21" cy="21" r="16" fill="none" stroke="${v >= 70 ? '#dc2626' : v >= 45 ? '#f59e0b' : '#16a34a'}" stroke-width="5"
        stroke-dasharray="${(v / 100 * 100.5).toFixed(1)} 100.5" stroke-linecap="round" transform="rotate(-90 21 21)"/>
      <text x="21" y="23" text-anchor="middle" font-size="8" font-weight="700" fill="#0f172a">${Math.round(v)}%</text></svg>`;

  el.innerHTML = `
  ${cfg.ai ? '' : '<div class="err" style="margin-bottom:12px">GROQ_API_KEY is not set in app/.env — predictions fall back to an offline heuristic and image analysis is disabled.</div>'}
  <div class="grid g2">
    <div class="card"><h3>Detected Dirt</h3>
      ${a?.image ? `<img class="thumb" src="${a.image}" style="height:180px;object-fit:cover">` : '<div class="drop" style="padding:44px">No floor photo analysed yet</div>'}
      <div class="kv" style="margin-top:10px"><span>Detected</span><b>${esc(a?.type || '—')}</b></div>
      <div class="kv"><span>Confidence</span><b>${a ? a.confidence + '%' : '—'}</b></div>
      <div class="kv"><span>Dirt Level</span><b>${a ? a.dirtLevel + '%' : '—'}</b></div>
      <div class="kv"><span>Status</span><b>${a ? tag(...level(a.dirtLevel)) : '—'}</b></div>
      ${a?.note ? `<p class="hint">${esc(a.note)}</p>` : ''}
      <input type="file" id="file" accept="image/*" capture="environment" hidden>
      <button class="btn" id="shot" style="width:100%;margin-top:10px">${a ? 'ANALYSE ANOTHER PHOTO' : 'CAPTURE / UPLOAD FLOOR PHOTO'}</button>
      <p class="hint" style="margin-top:6px">Classes: ${DIRT_TYPES.join(', ')}</p>
    </div>
    <div class="card"><h3>Prediction</h3>
      <div class="kv"><span>Room</span><b>${esc(top.name || '—')}</b></div>
      <div style="text-align:center;margin:10px 0">${ring(top.predictedDirt || 0)}<div class="hint">Predicted Dirt Level</div></div>
      <div class="kv"><span>Lifestyle Usage</span><b>${Math.round(top.lifestyleUsage || 0)}%</b></div>
      ${bar(top.lifestyleUsage || 0, 'var(--purple)')}
      <p class="hint" style="margin-top:8px">${esc(top.reason || 'High usage — more dirt expected')}</p>
      <button class="btn violet" id="pred" style="width:100%;margin-top:10px">REFRESH LIFESTYLE PREDICTION</button>
      <div id="pm"></div>
    </div>
  </div>
  <div class="card" style="margin-top:14px"><h3>Per-room prediction</h3>
    <table><thead><tr><th>Room</th><th>Detected dirt</th><th>Predicted dirt</th><th>Lifestyle usage</th><th>Why</th></tr></thead>
    <tbody>${scored().map((r) => `<tr><td><b>${esc(r.name)}</b></td><td>${Math.round(r.dirtLevel)}%</td>
      <td>${Math.round(r.predictedDirt)}%</td><td>${Math.round(r.lifestyleUsage)}%</td>
      <td class="hint">${esc(r.reason || '—')}</td></tr>`).join('')}</tbody></table></div>`;

  $('#shot').onclick = () => (cfg.ai ? $('#file').click() : null);
  $('#file').onchange = async (e) => {
    const f = e.target.files[0];
    if (!f) return;
    const btn = $('#shot');
    btn.disabled = true; btn.innerHTML = '<span class="spin"></span> Analysing…';
    try {
      const image = await shrink(f, 640);
      const res = { ...(await analyzeDirt(image)), image };
      S.analysis = res;
      await save(P('state', 'analysis'), res);
      const room = roomBy(S.robot.room) || S.rooms[0];
      if (room) await save(P('rooms', room.id), { dirtLevel: res.dirtLevel });
      ai(el);
    } catch (err) {
      btn.disabled = false; btn.textContent = 'CAPTURE / UPLOAD FLOOR PHOTO';
      el.insertAdjacentHTML('afterbegin', `<div class="err">${esc(err.message)}</div>`);
    }
  };
  $('#pred').onclick = async (e) => {
    e.target.disabled = true; e.target.innerHTML = '<span class="spin"></span> Thinking…';
    try { await applyPrediction(); $('#pm').innerHTML = '<div class="ok" style="margin-top:10px">Prediction updated.</div>'; }
    catch (err) { $('#pm').innerHTML = `<div class="err" style="margin-top:10px">${esc(err.message)}</div>`; }
    e.target.disabled = false; e.target.textContent = 'REFRESH LIFESTYLE PREDICTION';
  };
}

/* ------------------------------------------------------------------- maps */
function lidar(el) {
  const r = S.robot;
  const nearMm = r.autoStopMm || 250;
  const view = cloudNow();
  const { scan, live } = view;
  const hits = scan.filter((v) => v > 0);
  const near = nearest(scan);
  const pkt = (r.lidarPackets || 0) + (r.lidarBad || 0);
  const errPc = pkt ? ((r.lidarBad || 0) * 100) / pkt : 0;
  const hz = r.lidarHz || lidarStats.hz || 0;
  const spinning = live && r.lidarOk !== false;

  el.innerHTML = `<div class="grid g3">
    <div class="card" style="grid-column:span 2">
      <h3>Room map <span id="mapsrc" class="hint">— reading from robot…</span></h3>
      <canvas id="cvmap"></canvas>
      <p class="hint" style="margin-top:8px">
        <b style="color:#ef4444">▬</b> lane still to clean &nbsp;
        <b style="color:#22c55e">▬</b> lane already swept &nbsp;
        <b style="color:#7dd3fc">■</b> wall &nbsp;
        <b style="color:#1e293b">■</b> floor found &nbsp;
        <b style="color:#eab308">▬</b> heading &nbsp; <b style="color:#16a34a">▬</b> dock &nbsp;
        <b style="color:#facc15">○</b> next target.
        The robot builds this itself from LiDAR revolutions and matches each new scan
        against it to correct its position, so the map does not drift the way raw
        odometry does. Run <b>Auto Clean</b> and it fills in lane by lane.</p>
    </div>
    <div class="card">
      <h3>LiDAR performance</h3>
      <div class="kv"><span>Sensor</span>${live ? tag('YDLIDAR X2', 't-green') : tag('Simulated', 't-amber')}</div>
      <div class="kv"><span>Motor</span>${spinning ? tag('Spinning', 't-green') : live ? tag('Stalled', 't-red') : tag('—', 't-gray')}</div>
      <div class="kv"><span>Spin rate</span><b>${live ? hz.toFixed(1) + ' Hz' : '—'}</b></div>
      ${live ? bar((hz / 7) * 100, hz >= 5 ? 'var(--green)' : 'var(--amber)') : ''}
      <div class="kv"><span>Packets</span><b>${live ? (r.lidarPackets || 0).toLocaleString() + ' ok' : '—'}</b></div>
      <div class="kv"><span>Checksum errors</span><b style="color:${errPc > 2 ? 'var(--red)' : 'inherit'}">${live ? (r.lidarBad || 0) + ` (${errPc.toFixed(1)}%)` : '—'}</b></div>
      <div class="kv"><span>Revolutions</span><b>${live ? (r.lidarRevs || 0).toLocaleString() : '—'}</b></div>
      <div class="kv"><span>Returns this sweep</span><b>${hits.length} / ${scan.length} sectors</b></div>
      ${bar((hits.length / scan.length) * 100)}
      <div class="kv"><span>Nearest object</span><b>${near ? `${near.mm} mm @ ${near.deg > 0 ? near.deg.toFixed(0) + '° left' : near.deg < 0 ? (-near.deg).toFixed(0) + '° right' : 'dead ahead'}` : 'nothing in range'}</b></div>
      <div class="kv"><span>Range seen</span><b>${hits.length ? `${Math.min(...hits)} – ${Math.max(...hits)} mm` : '—'}</b></div>
      <div class="kv"><span>Mapped</span><b>${mappedArea(view.cloud).toFixed(1)} m² · ${view.cloud.size.toLocaleString()} cells</b></div>
      <div class="kv"><span>Cell size</span><b>${CELL_MM} mm</b></div>
      <button class="btn ghost" id="clr" style="width:100%;margin-top:10px">CLEAR ROOM MAP</button>
      <h3 style="margin-top:16px">LiDAR direction</h3>
      <div class="kv"><span>Angles</span><b>${r.lidarCw ? 'clockwise → mirrored (X2 standard)' : 'used as-is'}</b></div>
      <p class="hint" style="margin:6px 0">Check once: hold your hand ~20 cm from the robot's <b>left</b> side. On the live
        sweep (nose to the right) it must appear at the <b>top</b>. If it shows at the bottom, press Mirror. That clears the
        map and the body mask, so learn the body again afterwards.</p>
      <button class="btn ghost" id="mirror" style="width:100%" ${paired() ? '' : 'disabled'}>MIRROR LIDAR</button>
      <h3 style="margin-top:16px">Robot's own body (vacuum motor)</h3>
      <div class="kv"><span>Ignored bearings</span><b>${live ? (r.lidarMasked ? `${r.lidarMasked} × 5° — only out to the motor's range` : tag('Not learnt', 't-amber')) : '—'}</b></div>
      <p class="hint" style="margin:6px 0">Put the robot on open floor, ~40 cm from walls and furniture. It spins slowly for 10 s and learns what never moves with it — the vacuum motor. Objects further out on the same bearing still count.</p>
      <div class="grid g2" style="gap:8px">
        <button class="btn violet" id="learn" ${paired() ? '' : 'disabled'}>LEARN BODY (10 s)</button>
        <button class="btn ghost" id="forget" ${paired() ? '' : 'disabled'}>FORGET</button>
      </div>
    </div>

    <div class="card" style="grid-column:span 2">
      <h3>Live 360° sweep — what the LiDAR sees right now</h3>
      <canvas id="cv"></canvas>
      <p class="hint" style="margin-top:8px">Robot at the centre, nose to the right. Red inside ${nearMm} mm, amber under 1.5 m.
        ${live ? '' : 'No returns from the robot yet — this is a simulated room. Connect the ESP32 and turn the simulator off in Settings for real ranges.'}</p>
    </div>
    <div class="card"><h3>Pose &amp; navigation</h3>
      <div class="kv"><span>Robot pose</span><b>${(r.x ?? 0).toFixed(2)}, ${(r.y ?? 0).toFixed(2)}</b></div>
      <div class="kv"><span>Heading</span><b>${Math.round(r.heading ?? 0)}°</b></div>
      <div class="kv"><span>Plan phase</span><b>${r.planPhase ?? '—'} · ${r.lanes || 0} lanes</b></div>
      <div class="kv"><span>Floor covered</span><b id="cov">—</b></div>
      <div class="kv"><span>Pose corrections</span><b>${r.mapFixes ?? 0}</b></div>
      <div class="kv"><span>Blocked by</span><b>${esc(r.blockedBy || 'nothing')}</b></div>
      <div class="kv"><span>ToF left / right</span><b>${r.tofL ?? '—'} / ${r.tofR ?? '—'} mm</b></div>
      <div class="kv"><span>Line trackers</span><b>${live ? `L ${r.lineL ? 'edge' : 'floor'} · R ${r.lineR ? 'edge' : 'floor'}` : '—'}</b></div>
      <div class="kv"><span>Stop distance</span><b>${nearMm} mm</b></div>
      <div class="kv"><span>Sensors</span>${tag(r.sensors || 'OK', (r.sensors || 'OK') === 'OK' ? 't-green' : 't-red')}</div>
    </div></div>`;

  // Draw the browser-side reconstruction immediately so the screen is never blank,
  // then replace it with the robot's own grid once that arrives. The robot's map is
  // the authoritative one: it is built at the pose the robot corrected by matching
  // each scan against the map, where this reconstruction can only replay whatever
  // odometry claimed at the time, drift included.
  const showGrid = (m) => {
    const src = $('#mapsrc');
    if (!src) return;                                     // screen moved on
    src.textContent = `— built by the robot · ${m.coverage}% of ${(m.free * m.cell * m.cell / 1e6).toFixed(1)} m² floor cleaned · ${m.fixes} pose fixes`;
    drawGrid($('#cvmap'), m);
    const cov = $('#cov');
    if (cov) cov.innerHTML = `<b>${m.coverage}%</b> · ${m.cleaned}/${m.free} cells`
      + (m.seeking ? ' · <span style="color:var(--amber)">crossing to an uncleaned area</span>' : '');
  };
  if (lastGrid && paired()) showGrid(lastGrid);
  else drawRoomMap($('#cvmap'), view, nearMm);
  if (paired() && !gridBusy && Date.now() - gridAt > 2500) {
    gridBusy = true;
    robotMap().then((r) => {
      gridBusy = false;
      gridAt = Date.now();
      if (r.ok && r.map && r.map.g) { lastGrid = r.map; showGrid(lastGrid); return; }
      const src = $('#mapsrc');
      if (src && !lastGrid) src.textContent = live ? '— browser reconstruction (robot map unavailable)' : '— simulated';
    });
  }
  const [ctx, W, H] = fit($('#cv'), 300);
  let sweep = 0;
  const frame = () => {
    drawRadar(ctx, W, H, scan, sweep, nearMm);
    sweep += 0.06;
    raf = requestAnimationFrame(frame);
  };
  frame();

  // Clears the robot's map too. "reset" also zeroes the pose, so do it at the dock.
  $('#clr').onclick = async () => {
    clearLidarMap(); SIM_CLOUD.clear(); lastGrid = null;
    if (paired()) await cmd('reset');
    lidar(el);
  };
  // The robot reports progress in its nav text ("Learning…", then "Masked N sectors…").
  $('#learn').onclick = async () => {
    if (!confirm('The robot will spin in place for 10 seconds. Is it on open floor?')) return;
    const r = await cmd('cal:mask');
    if (!r.ok) alert(`Not delivered (${r.reason || 'robot did not answer'})`);
  };
  $('#mirror').onclick = async () => {
    const r = await tune('lidarcw', S.robot.lidarCw ? 0 : 1);
    if (!r.ok) return alert(`Not delivered (${r.reason || 'robot did not answer'})`);
    lastGrid = null; clearLidarMap(); SIM_CLOUD.clear();
  };
  $('#forget').onclick = async () => {
    const r = await tune('maskclear', 1);
    if (!r.ok) alert(`Not delivered (${r.reason || 'robot did not answer'})`);
  };
}

/* --------------------------------------------------------------- priority */
function priority(el) {
  const rows = scored();
  el.innerHTML = `<div class="card">
    <h3>Rooms sorted by priority — dirt 40% · predicted 30% · lifestyle 20% · time since clean 10%</h3>
    <table><thead><tr><th>#</th><th>Room</th><th>Dirt Level</th><th>Lifestyle Usage</th><th>Predicted Dirt</th><th>Last cleaned</th><th>Score</th><th>Priority</th></tr></thead>
    <tbody>${rows.map((r, i) => `<tr>
      <td>${i + 1}</td><td><b>${esc(r.name)}</b></td>
      <td>${Math.round(r.dirtLevel)}%</td><td>${Math.round(r.lifestyleUsage)}%</td><td>${Math.round(r.predictedDirt)}%</td>
      <td class="hint">${r.lastCleaned ? Math.round(r.hoursSinceClean) + ' h ago' : 'never'}</td>
      <td><b>${r.score}</b></td><td>${tag(priorityLabel(r.score), level(r.score)[1])}</td></tr>`).join('')}</tbody></table>
    <div class="row" style="margin-top:14px;justify-content:flex-start">
      <button class="btn" id="go">CLEAN IN THIS ORDER</button>
      <button class="btn violet" id="rp">REFRESH PREDICTION</button>
    </div><div id="m"></div></div>`;
  $('#go').onclick = async () => { await startAuto(); go('cleaning'); };
  $('#rp').onclick = async (e) => {
    e.target.disabled = true; e.target.innerHTML = '<span class="spin"></span> Thinking…';
    try { await applyPrediction(); } catch (err) { $('#m').innerHTML = `<div class="err" style="margin-top:10px">${esc(err.message)}</div>`; }
    e.target.disabled = false; e.target.textContent = 'REFRESH PREDICTION';
  };
}

/* --------------------------------------------------------------- schedule */
function schedule(el) {
  const d = new Date();
  const ordered = byTimeOfDay(S.schedules);   // same order pushSchedules uses
  const nextRun = S.robot.nextRunMin;
  const when = (min) => (min == null || min < 0 ? 'nothing scheduled'
    : min < 60 ? `in ${min} min`
    : `in ${Math.floor(min / 60)} h ${min % 60} min`);

  el.innerHTML = `<div class="grid g2">
    <div class="card"><h3>Schedule New Cleaning</h3>
      <div class="stack">
        <label class="hint">Date<input type="date" id="d" value="${esc(schedForm?.d || d.toISOString().slice(0, 10))}"></label>
        <label class="hint">Time<input type="time" id="t" value="${esc(schedForm?.t || '18:00')}"></label>
        <label class="hint">Repeat<select id="r">${['Once', 'Daily', 'Weekly'].map((o) => `<option${o === (schedForm?.r || 'Daily') ? ' selected' : ''}>${o}</option>`).join('')}</select></label>
        <label class="hint">Mode<select id="m"><option>Adaptive</option><option>Standard</option><option>Turbo</option><option>Eco</option></select></label>
        <button class="btn" id="add">ADD SCHEDULE</button>
      </div><div id="msg"></div>
      <p class="hint" style="margin-top:10px">Saved on the robot itself, so a run starts on time
        even with this app and your laptop switched off. At the scheduled minute the robot
        starts a full <b>automatic clean</b>: brushes on, and it drives itself.</p>
    </div>
    <div class="card"><h3>Robot Clock</h3>
      <div class="kv"><span>Robot time</span><b>${esc(S.robot.clock || '--:--')}</b>
        ${S.robot.clockOk === false ? tag('not synced', 't-amber') : tag('NTP synced', 't-green')}</div>
      <div class="kv"><span>Next run</span><b>${when(nextRun)}</b></div>
      <div class="kv"><span>Armed on the robot</span><b id="armed">reading…</b></div>
      <div class="kv"><span>Time zone</span><b>UTC${(S.robot.tz ?? 330) >= 0 ? '+' : ''}${Math.floor((S.robot.tz ?? 330) / 60)}:${String(Math.abs((S.robot.tz ?? 330) % 60)).padStart(2, '0')}</b></div>
      <div class="row" style="justify-content:flex-start;margin-top:8px">
        <button class="btn ghost" id="sync">PUSH SCHEDULE TO ROBOT</button>
        <button class="btn ghost" id="tz">SET TIME ZONE FROM THIS PC</button>
      </div>
      <div id="rmsg" class="hint"></div>
      <h3 style="margin-top:16px">Scheduled List</h3>
      ${ordered.length ? `<table><tbody>${ordered.map((s, i) => `<tr${i >= SLOTS ? ' style="opacity:.5"' : ''}>
        <td>${esc(new Date(s.at).toLocaleTimeString([], { hour: '2-digit', minute: '2-digit' }))}</td>
        <td>${esc(s.repeat)}</td><td>${esc(s.mode)}</td>
        <td>${i >= SLOTS ? tag('no slot', 't-red')
             : tag(s.enabled === false ? 'Paused' : 'Active', s.enabled === false ? 't-gray' : 't-green')}</td>
        <td><button class="btn ghost" data-tog="${s.id}" style="padding:3px 8px;font-size:12px">${s.enabled === false ? '\u25B6' : '\u23F8'}</button>
            <button class="btn ghost" data-del="${s.id}" style="padding:3px 8px;font-size:12px">\uD83D\uDDD1</button></td></tr>`).join('')}</tbody></table>
        ${ordered.length > SLOTS ? `<p class="hint" style="color:var(--red)">The robot has only ${SLOTS} slots. The ${ordered.length - SLOTS} greyed row${ordered.length - SLOTS > 1 ? 's are' : ' is'} saved here but will never run — delete one to make room.</p>` : ''}`
      : '<p class="hint">No schedules yet.</p>'}
    </div></div>`;

  // What the ROBOT actually holds, which is the only thing that makes a run happen.
  // The list below comes from Firestore and will happily show a schedule that never
  // reached the hardware - exactly the failure a silent push race produced.
  const showArmed = async () => {
    const b = $('#armed');
    if (!b) return;
    const r = await robotSched();
    if (!r.ok) { b.textContent = r.reason || 'robot did not answer'; return; }
    const on = (r.slots || []).filter((x) => x.en);
    b.innerHTML = on.length
      ? esc(on.map((x) => `${pad(x.h)}:${pad(x.m)}${x.d ? ' (weekly)' : ''}`).join(', '))
      : '<span style="color:var(--red)">nothing — the robot will not start on its own</span>';
  };
  showArmed();

  // Every change re-pushes the whole list, so the robot never keeps a stale slot.
  const sync = async (note, list) => {
    const r = await pushSchedules(list);
    $('#rmsg').innerHTML = r.ok
      ? `<span style="color:var(--green)">\u2713 ${esc(note)} \u2014 robot updated</span>`
      : `<span style="color:var(--red)">\u2717 ${esc(r.reason || 'robot did not answer')}</span>`;
    await showArmed();
  };

  // This screen is deliberately NOT in app.js's live-repaint set, because robot
  // telemetry fires a repaint every 1.5 s and would wipe the half-filled date and
  // time fields. The cost was that a schedule you had just added never appeared in
  // the list either: the Firestore snapshot arrived and nothing redrew. So every
  // change updates S.schedules here and redraws once, itself.
  const applyLocal = async (next, note) => {
    S.schedules = next;
    schedule(el);              // redraw the list from the new state first...
    await sync(note, next);    // ...so the push result lands on the fresh DOM
  };

  // Remember the form as it is typed, so a repaint triggered by the schedule list
  // changing underneath restores what you had rather than the 18:00 default.
  ['d', 't', 'r'].forEach((k) => {
    const i = $('#' + k);
    if (i) i.oninput = () => { schedForm = { d: $('#d').value, t: $('#t').value, r: $('#r').value }; };
  });

  $('#add').onclick = async () => {
    const at = new Date(`${$('#d').value}T${$('#t').value}`).getTime();
    if (!at) return ($('#msg').innerHTML = '<div class="err" style="margin-top:10px">Pick a valid date and time.</div>');
    schedForm = { d: $('#d').value, t: $('#t').value, r: $('#r').value };   // survive the redraw
    // The robot has a fixed number of slots. Accepting a seventh schedule stored it
    // in Firestore and then dropped it from both the list and the push: invisible,
    // never run, and still reported as "added successfully".
    if (S.schedules.length >= SLOTS) {
      return ($('#msg').innerHTML = `<div class="err" style="margin-top:10px">All ${SLOTS} robot slots are in use. Delete one below before adding another.</div>`);
    }
    const item = { at, repeat: $('#r').value, mode: $('#m').value, enabled: true };
    $('#msg').innerHTML = '<span class="hint">Saving…</span>';
    let ref;
    // A Firestore write against an unreachable project never settles, so an
    // unguarded await here left the button dead with nothing on screen at all.
    try { ref = await withTimeout(addDoc(C('schedules'), item), 8000); }
    catch (e) { $('#msg').innerHTML = `<div class="err" style="margin-top:10px">${esc(e.message)}</div>`; return; }
    await applyLocal([...S.schedules.filter((x) => x.id !== ref.id), { id: ref.id, ...item }], 'Schedule added');
  };
  $('#sync').onclick = () => sync('Pushed');
  $('#tz').onclick = async () => {
    const tz = -new Date().getTimezoneOffset();      // JS gives minutes behind UTC
    const r = await tune('tz', tz);
    $('#rmsg').innerHTML = r.ok
      ? `<span style="color:var(--green)">\u2713 Robot time zone set to UTC${tz >= 0 ? '+' : ''}${tz} min</span>`
      : `<span style="color:var(--red)">\u2717 ${esc(r.reason || 'robot did not answer')}</span>`;
  };
  el.querySelectorAll('[data-del]').forEach((b) => {
    b.onclick = async () => {
      const id = b.dataset.del;
      try { await withTimeout(deleteDoc(P('schedules', id)), 8000); }
      catch (e) { $('#rmsg').innerHTML = `<span style="color:var(--red)">${esc(e.message)}</span>`; return; }
      await applyLocal(S.schedules.filter((x) => x.id !== id), 'Schedule removed');
    };
  });
  el.querySelectorAll('[data-tog]').forEach((b) => {
    b.onclick = async () => {
      const s = S.schedules.find((x) => x.id === b.dataset.tog);
      const enabled = s.enabled === false;
      try { await withTimeout(save(P('schedules', s.id), { enabled }), 8000); }
      catch (e) { $('#rmsg').innerHTML = `<span style="color:var(--red)">${esc(e.message)}</span>`; return; }
      await applyLocal(S.schedules.map((x) => (x.id === s.id ? { ...x, enabled } : x)), 'Schedule updated');
    };
  });
}

/* ---------------------------------------------------------------- battery */
function battery(el) {
  const b = clamp(S.robot.battery ?? 0);
  const charging = S.robot.status === 'DOCKED' && b < 100;
  el.innerHTML = `<div class="grid g2">
    <div class="card center">
      <div class="batt"><i style="height:${Math.max(b, 3)}%"></i></div>
      <div class="big">${Math.round(b)}%</div>
      ${tag(b > 60 ? 'Good' : b > 25 ? 'Moderate' : 'Low', b > 60 ? 't-green' : b > 25 ? 't-amber' : 't-red')}
    </div>
    <div class="card"><h3>Battery Information</h3>
      <div class="kv"><span>Voltage</span><b>${(9.6 + (b / 100) * 3).toFixed(1)} V</b></div>
      <div class="kv"><span>Current</span><b>${S.robot.status === 'CLEANING' ? '1.2' : charging ? '0.8' : '0.2'} A</b></div>
      <div class="kv"><span>Temperature</span><b>${(26 + (S.robot.status === 'CLEANING' ? 6 : 2)).toFixed(0)} °C</b></div>
      <div class="kv"><span>Health</span>${tag(b > 20 ? 'Good' : 'Check', b > 20 ? 't-green' : 't-amber')}</div>
      <div class="kv"><span>Charging Status</span>${tag(charging ? 'Charging (wireless)' : b >= 100 ? 'Full' : 'Not Charging', charging ? 't-blue' : 't-gray')}</div>
      <div class="kv"><span>Auto-return below</span><b>${S.settings.lowBattery ?? 15}%</b></div>
      <button class="btn violet" id="h" style="width:100%;margin-top:12px">RETURN HOME &amp; CHARGE</button>
    </div></div>`;
  $('#h').onclick = () => returnHome();
}

/* ---------------------------------------------------------------- history */
function history(el) {
  el.innerHTML = `<div class="card"><h3>Previous cleaning sessions</h3>
    ${S.history.length ? `<table><thead><tr><th>Date</th><th>Time</th><th>Room(s) Cleaned</th><th>Area (m²)</th><th>Minutes</th><th>Battery Used</th><th>Status</th></tr></thead>
      <tbody>${S.history.map((h) => `<tr><td>${esc(h.date)}</td><td>${esc(h.time)}</td><td>${esc(h.rooms)}</td>
        <td>${h.area}</td><td>${h.minutes}</td><td>${h.battery}%</td><td>${tag(h.status, 't-green')}</td></tr>`).join('')}</tbody></table>`
      : '<p class="hint">No sessions yet — run a cleaning cycle and it lands here.</p>'}
    ${S.history.length ? '<button class="btn ghost" id="clr" style="margin-top:12px">Clear history</button>' : ''}</div>`;
  const c = $('#clr');
  if (c) c.onclick = async () => { for (const h of S.history) await deleteDoc(P('history', h.id)); };
}

/* --------------------------------------------------------------- hardware */
let hwTab = 'Wi-Fi';
const lineLine = () => (S.robot.lineRawL == null
  ? 'Line sensor readings appear once a robot is connected.'
  : `Line sensors — left ${S.robot.lineRawL ? 'DROP' : 'floor'} · right ${S.robot.lineRawR ? 'DROP' : 'floor'}`
    + `${S.robot.lineOn === false ? ' (ignored)' : ''}${S.robot.avoidStreak ? ' · avoid streak ' + S.robot.avoidStreak : ''}`);
const stepsLine = () => (S.robot.stepsL == null
  ? 'Step counters appear once a robot is connected.'
  : `Step counters — left ${S.robot.stepsL}${S.robot.movingL ? ' (moving)' : ''} · right ${S.robot.stepsR}${S.robot.movingR ? ' (moving)' : ''}`);
function hardware(el) {
  const h = S.hardware;
  const tabs = ['Wi-Fi', 'Robot', 'System', 'Notifications'];
  const panes = {
    'Wi-Fi': `<div class="kv"><span>Wi-Fi Status</span>${tag(S.robot.wifi || 'Connected', 't-green')}</div>
      <label class="hint">Network Name<input id="ssid" value="${esc(h.ssid || '')}"></label>
      <label class="hint">IP Address<input id="ip" value="${esc(h.ip || '')}"></label>
      <label class="hint">Signal Strength (${h.signal ?? 0}%)<input type="range" min="0" max="100" id="signal" value="${h.signal ?? 0}"></label>`,
    Robot: `<label class="hint">Robot Name<input id="name" value="${esc(h.name || '')}"></label>
      <label class="hint">Cleaning speed (${h.speed ?? 87}% = ${(h.speed ?? 87) * 3} mm/s)<input type="range" id="speed" min="10" max="100" value="${h.speed ?? 87}"></label>
      <label class="hint">Manual / forward speed (${h.manual ?? 300} mm/s)<input type="range" id="manual" min="30" max="400" step="10" value="${h.manual ?? 300}"></label>
      <label class="hint">Acceleration (${h.accel ?? 900} mm/s²) — keep it high: a slow ramp lingers where the steppers buzz<input type="range" id="accel" min="50" max="1200" step="50" value="${h.accel ?? 900}"></label>
      <label class="hint">Main brush speed (${h.brushPct ?? 47}%) — below ~40% the robot runs it at 40% anyway, or the motor stalls and whines; 0 = off<input type="range" id="brushPct" min="0" max="100" value="${h.brushPct ?? 47}"></label>
      <label class="hint">Side brush speed (${h.sidePct ?? 43}%)<input type="range" id="sidePct" min="0" max="100" value="${h.sidePct ?? 43}"></label>
      <label class="hint">ToF stop distance (cm)<input type="number" id="tofStop" min="3" max="60" value="${h.tofStop ?? 12}"></label>
      <div class="kv" style="margin-top:8px"><span><b>Motor direction</b><br><span class="hint">Lift the robot, press a wheel test, and tick the box if that wheel spins <i>backwards</i>. Saved on the robot.</span></span></div>
      <label class="kv"><span>Left motor reversed</span><input type="checkbox" data-inv="invl" ${S.robot.invL ? 'checked' : ''} style="width:auto"></label>
      <label class="kv"><span>Right motor reversed</span><input type="checkbox" data-inv="invr" ${S.robot.invR ? 'checked' : ''} style="width:auto"></label>
      <div class="row" style="justify-content:flex-start">
        <button type="button" class="btn ghost" data-test="left">Test left wheel</button>
        <button type="button" class="btn ghost" data-test="right">Test right wheel</button>
        <button type="button" class="btn ghost" data-test="brush">Test brushes (4 s)</button>
      </div>
      <label class="kv" style="margin-top:8px"><span><b>Cliff (line) sensors fitted</b><br><span class="hint">Untick if you have no line sensors. GPIO34/35 have no pull-ups, so unconnected pins read as a drop and the robot circles instead of driving.</span></span>
        <input type="checkbox" data-inv="line" ${S.robot.lineOn === false ? '' : 'checked'} style="width:auto"></label>
      <label class="kv"><span>Invert cliff sensor reading<br><span class="hint">Use if it says DROP while the robot sits on the floor.</span></span>
        <input type="checkbox" data-inv="linelow" ${S.robot.lineActiveLow === false ? '' : 'checked'} style="width:auto"></label>
      <label class="kv"><span><b>Start Cleaning also runs the vacuum</b><br><span class="hint">Untick to make Start Cleaning brush-motors only. The vacuum runs only in auto cleaning, never in manual. Relay IN goes to GPIO23 (D23), not GPIO2.</span></span>
        <input type="checkbox" data-inv="vac" ${S.robot.vacWithStart === false ? '' : 'checked'} style="width:auto"></label>
      <label class="kv"><span><b>Obstacle avoidance</b><br><span class="hint">Off = cleaning just drives, ignoring ToF, LiDAR and cliff sensors. Use it to prove the sensors are the problem.</span></span>
        <input type="checkbox" data-inv="avoid" ${S.robot.avoidOn === false ? '' : 'checked'} style="width:auto"></label>
      <div class="hint">${lineLine()}</div>
      <div class="hint" style="color:${S.robot.blockedBy ? 'var(--red)' : 'var(--mut)'}">${S.robot.blockedBy
        ? 'Blocked by: ' + esc(S.robot.blockedBy) : 'Nothing blocking the robot right now.'}</div>
      <div class="hint" id="steps">${stepsLine()}</div>
      <p class="hint" style="margin:0"><b>Both wheels must drive the robot forward</b> when tested. If they spin opposite
        ways the robot turns in circles instead of moving; if both are backwards, forward and backward are swapped.
        A wheel that only buzzes is wiring or A4988 current (Vref), not the firmware.</p>`,
    System: `<div class="kv"><span>Link</span>${hardwareMode()
        ? tag(S.robot.mcu === 'Online' ? 'Connected to ESP32' : 'ESP32 not responding', S.robot.mcu === 'Online' ? 't-green' : 't-red')
        : tag('Simulated (no robot connected / simulator on)', 't-amber')}</div>
      ${S.robot.mcu === 'Online' ? `
      <div class="kv"><span>Reported IP</span><b>${esc(S.robot.ip || '—')}</b></div>
      <div class="kv"><span>Wi-Fi RSSI</span><b>${S.robot.rssi ?? '—'} dBm</b></div>
      <div class="kv"><span>Uptime</span><b>${hhmmss(S.robot.uptime || 0)}</b></div>
      <div class="kv"><span>Free heap</span><b>${Math.round((S.robot.heap || 0) / 1024)} KB</b></div>
      <div class="kv"><span>Battery (measured)</span><b>${S.robot.voltage ?? '—'} V</b></div>
      <div class="kv"><span>Worst loop gap</span><b>${S.robot.loopMaxMs ?? '—'} ms</b><span class="hint">&nbsp;(&gt;50 ms = something is blocking, e.g. I2C timeouts)</span></div>
      <div class="kv"><span>Stepper ENABLE pin</span><b>${S.robot.stepperEnPin == null ? '—' : S.robot.stepperEnPin < 0 ? 'not wired' : 'GPIO' + S.robot.stepperEnPin}</b></div>
      ${S.robot.fault ? `<div class="kv"><span>Fault</span>${tag(S.robot.fault, 't-red')}</div>` : ''}` : ''}
      <div class="kv"><span>MCU</span><b>ESP32 (esp32dev)</b></div>
      <div class="kv"><span>Firmware</span><b>${esc(S.robot.fw || h.firmware || '—')}</b></div>
      <div class="kv"><span>Drive</span><b>2 × stepper + A4988/DRV8825 drivers</b></div>
      <div class="kv"><span>Brush / vacuum motor</span><b>L298N + relay</b></div>
      <div class="kv"><span>Range sensors</span><b>2 × VL53L0X ToF</b></div>
      <div class="kv"><span>Line trackers</span><b>2 × IR single-line</b></div>
      <div class="kv"><span>Charging</span><b>Wireless module</b></div>
      <div class="kv"><span>Command channel</span><b>HTTP + robot login, via this app's server${S.settings.robotUrl ? ' → ' + esc(S.settings.robotUrl) : ''}</b></div>`,
    Notifications: ['notifyDone:Cleaning finished', 'notifyLow:Low battery', 'notifyStuck:Robot stuck / lifted']
      .map((x) => { const [k, t] = x.split(':'); return `<label class="kv"><span>${t}</span><input type="checkbox" id="${k}" ${h[k] ? 'checked' : ''} style="width:auto"></label>`; }).join(''),
  };
  el.innerHTML = `<div class="card">
    <div class="tabs">${tabs.map((t) => `<button data-t="${t}" class="${t === hwTab ? 'on' : ''}">${t}</button>`).join('')}</div>
    <div class="stack" style="max-width:520px">${panes[hwTab]}</div>
    <button class="btn" id="save" style="margin-top:16px">SAVE CHANGES</button><div id="m"></div></div>`;
  el.querySelectorAll('[data-t]').forEach((b) => { b.onclick = () => { hwTab = b.dataset.t; hardware(el); }; });
  // Direction flips apply immediately — calibrating by pressing Save each time is painful.
  el.querySelectorAll('[data-inv]').forEach((c) => {
    c.onchange = async () => {
      const r = await tune(c.dataset.inv, c.checked ? 1 : 0);
      const what = { invl: 'Left motor', invr: 'Right motor', line: 'Cliff sensors', linelow: 'Cliff polarity', avoid: 'Obstacle avoidance', vac: 'Vacuum with Start Cleaning' }[c.dataset.inv];
      const how = c.dataset.inv === 'vac' ? (c.checked ? 'on' : 'off — Start Cleaning is brush motors only')
        : c.dataset.inv === 'avoid' ? (c.checked ? 'on' : 'off — the robot will not dodge anything')
        : c.dataset.inv === 'linelow' ? (c.checked ? 'LOW = drop' : 'HIGH = drop')
        : c.dataset.inv === 'line'
        ? (c.checked ? 'in use' : 'switched off')
        : (c.checked ? 'reversed' : 'normal');
      $('#steps').textContent = r.ok
        ? `✓ ${what} ${how} — saved on the robot`
        : `✗ Not delivered (${r.reason || 'robot did not answer'})`;
      if (!r.ok) c.checked = !c.checked;
    };
  });
  el.querySelectorAll('[data-test]').forEach((b) => {
    b.onclick = async () => {
      const r = await cmd('test:' + b.dataset.test);
      if (!r.ok) { $('#steps').textContent = `✗ Not delivered (${r.reason || 'robot did not answer'})`; return; }
      // This screen isn't live-rendered (it has inputs), so tick the counters by hand
      // while the ~3 s test runs; the poller refreshes S.robot every 1.5 s.
      const t0 = Date.now();
      const iv = setInterval(() => {
        const o = document.getElementById('steps');
        if (!o || Date.now() - t0 > 7000) return clearInterval(iv);
        o.textContent = stepsLine();
      }, 500);
    };
  });
  $('#save').onclick = async () => {
    const out = {};
    el.querySelectorAll('input').forEach((i) => {
      out[i.id] = i.type === 'checkbox' ? i.checked : i.type === 'number' || i.type === 'range' ? +i.value : i.value;
    });
    await save(P('state', 'hardware'), out);
    let note = 'Saved.';
    if (hardwareMode()) {
      // Percentages in the UI, firmware units on the wire.
      const pushes = [];
      // Brush speeds are separate: shaking is almost always the main brush spinning too fast.
      if (out.brushPct !== undefined) pushes.push(tune('brush', Math.round(out.brushPct * 2.55)));
      if (out.sidePct !== undefined) pushes.push(tune('side', Math.round(out.sidePct * 2.55)));
      if (out.speed !== undefined) pushes.push(tune('cruise', Math.round(out.speed * 3)));   // % -> mm/s
      if (out.manual !== undefined) pushes.push(tune('manual', out.manual));
      if (out.accel !== undefined) pushes.push(tune('accel', out.accel));
      if (out.tofStop !== undefined) pushes.push(tune('tofstop', Math.round(out.tofStop * 10)));
      const results = await Promise.all(pushes);
      const failed = results.find((r) => !r.ok);
      note = failed ? `Saved, but the robot did not accept it (${failed.reason || 'no reply'}).` : 'Saved and pushed to the robot.';
    }
    $('#m').innerHTML = `<div class="${note.startsWith('Saved and') || note === 'Saved.' ? 'ok' : 'err'}" style="margin-top:12px">${esc(note)}</div>`;
  };
}

/* --------------------------------------------------------------- settings */
function settings(el) {
  const s = S.settings;
  el.innerHTML = `<div class="card" style="max-width:560px"><div class="stack">
    <label class="kv"><span>Simulate robot telemetry<br><span class="hint">Turn off once the ESP32 reports for real</span></span>
      <input type="checkbox" id="sim" ${simOn() ? 'checked' : ''} style="width:auto"></label>
    <div class="kv"><span>Robot<br><span class="hint">${paired() ? esc(s.machineId) + ' · ' + esc(s.robotUrl) : 'Not connected'}</span></span>
      <a class="btn ghost" href="#pair" style="padding:6px 12px;text-decoration:none">${paired() ? 'Manage' : 'Connect'}</a></div>
    <label class="hint">Auto-return below battery %<input type="number" id="low" min="5" max="50" value="${s.lowBattery ?? 15}"></label>
    <label class="hint">Cleaning mode<select id="mode">${['ADAPTIVE', 'STANDARD', 'TURBO', 'ECO'].map((m) => `<option ${S.robot.mode === m ? 'selected' : ''}>${m}</option>`).join('')}</select></label>
    <button class="btn" id="save">SAVE SETTINGS</button>
    <button class="btn ghost" id="notif">Enable browser notifications</button>
    <button class="btn ghost" id="reset">Reset rooms to defaults</button>
    <button class="btn red" id="out">Sign out (${esc(S.email || '')})</button>
    <p class="hint">AI: ${cfg.ai ? 'Groq key loaded from .env' : 'no GROQ_API_KEY in .env'} · Backend: Firebase project ${esc(cfg.firebase.projectId)}</p>
  </div><div id="m"></div></div>`;
  $('#save').onclick = async () => {
    await save(P('state', 'settings'), { simulation: $('#sim').checked, lowBattery: +$('#low').value });
    await save(P('state', 'robot'), { mode: $('#mode').value });
    $('#m').innerHTML = '<div class="ok" style="margin-top:12px">Saved.</div>';
  };
  $('#notif').onclick = () => Notification.requestPermission();
  $('#reset').onclick = async () => {
    for (const r of S.rooms) await deleteDoc(P('rooms', r.id));
    for (const r of DEFAULT_ROOMS) await addDoc(C('rooms'), { ...r, lastCleaned: null });
    $('#m').innerHTML = '<div class="ok" style="margin-top:12px">Rooms reset.</div>';
  };
  $('#out').onclick = () => signOut(auth);
}

/* ---------------------------------------------------------- connect robot */
function pair(el) {
  const s = S.settings;
  const linked = paired();
  const live = linked && hardwareMode() && S.robot.mcu === 'Online';
  el.innerHTML = `<div class="grid g2">
    <div class="card">
      ${linked ? `<h3>Connected robot</h3>
        <div class="kv"><span>Machine ID</span><b>${esc(s.machineId)}</b></div>
        <div class="kv"><span>Link</span><b>${s.robotUrl ? esc(s.robotUrl) : 'robot reports in by itself'}</b></div>
        <div class="kv"><span>Link</span>${tag(live ? 'Online' : (S.robot.nav || 'Offline'), live ? 't-green' : 't-red')}</div>
        <button class="btn red" id="unpair" style="margin-top:12px">DISCONNECT</button>
        <h3 style="margin-top:22px">Connect a different robot</h3>` : '<h3>Connect your robot</h3>'}
      <form id="f" class="stack">
        <label class="hint">Machine ID<input id="id" required placeholder="VAC-XXXXXX" autocomplete="username"
          autocapitalize="characters" spellcheck="false" style="text-transform:uppercase"></label>
        <label class="hint">Password<input id="key" type="password" required autocomplete="current-password" placeholder="Robot password"></label>
        <input id="url" type="hidden" value="">
        <button class="btn" type="submit" id="go">CONNECT ROBOT</button>
      </form>
      <div id="msg" style="margin-top:12px"></div>
    </div>
    <div class="card"><h3>Where do I find these?</h3>
      <div class="stack hint">
        <p style="margin:0">Every robot has its own <b>Machine ID</b> (like <code>VAC-XXXXXX</code>) and <b>password</b>,
          built into its firmware. Look for the sticker under the robot.</p>
        <p style="margin:0">Lost the sticker? Plug the robot into a PC by USB and open the serial monitor at 115200 baud.
          It prints both every time it starts.</p>
        <p style="margin:0">The robot must be <b>switched on</b> and connected to Wi-Fi. It reports in to this
          app by itself, so you never need an IP address &mdash; the Machine ID and password are enough,
          wherever the robot is.</p>
      </div>
    </div></div>`;

  $('#f').onsubmit = async (e) => {
    e.preventDefault();
    const btn = $('#go'), msg = $('#msg');
    btn.disabled = true;
    btn.innerHTML = '<span class="spin"></span> Searching your network…';
    msg.innerHTML = '';
    const r = await pairRobot($('#id').value.trim().toUpperCase(), $('#key').value, $('#url').value.trim());
    btn.disabled = false;
    btn.textContent = 'CONNECT ROBOT';
    if (!r.ok) {
      msg.innerHTML = `<div class="err">${esc(r.reason)}</div>`;
      if (r.auth) $('#key').select();
      return;
    }
    msg.innerHTML = `<div class="ok">✓ Connected to <b>${esc(r.id)}</b> at ${esc(r.url)}. Opening the dashboard…</div>`
      + (r.warning ? `<div class="err" style="margin-top:8px">${esc(r.warning)}</div>` : '');
    setTimeout(() => go('dashboard'), r.warning ? 4000 : 1200);
  };
  const u = $('#unpair');
  if (u) u.onclick = async () => { await unpairRobot(); pair(el); };
}

export const cancelAnim = () => cancelAnimationFrame(raf);
export const SCREENS = {
  dashboard, addmap, preview, homemap, start, stop, home, cleaning,
  manual: manualScreen, ai, map: lidar, priority, schedule, battery, history, hardware, settings, pair,
};
