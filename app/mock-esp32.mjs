// Stands in for the ESP32, speaking exactly what src/main.cpp serves.
import http from 'node:http';
import { castRoom } from './public/lidarmap.js';

// Same pairing credentials scheme as the firmware (include/secrets.h).
const MACHINE_ID = 'VAC-MOCK01', MACHINE_PASS = 'mockpass123';
const AUTH = 'Basic ' + Buffer.from(`${MACHINE_ID}:${MACHINE_PASS}`).toString('base64');

let mode = 'DOCKED', nav = 'Docked', battery = 87, progress = 0, elapsed = 0, area = 0;
let x = 0.5, y = 0.97, heading = 0, manualDir = 'stop';
let brush = 200, side = 170, cruise = 180, tofstop = 120;
const slots = Array.from({ length: 6 }, () => ({ en: 0, h: 0, m: 0, d: 0, o: 0 }));
let planPhase = 0, lanes = 0, lidarOk = true, tz = 330;
let invL = false, invR = true, lineActiveLow = true, avoidOn = true, blockedBy = '', lineOn = true, lineRawL = 0, lineRawR = 0, avoidStreak = 0;   // motor direction, like the firmware NVS values
let stepsL = 0, stepsR = 0, testL = 0, testR = 0;   // raw step counters, like the firmware

setInterval(() => {
  if (testL) { const d = Math.min(400, testL); stepsL += d; testL -= d; }
  if (testR) { const d = Math.min(400, testR); stepsR -= d; testR -= d; }   // right is mirrored
  if (mode === 'CLEANING' || mode === 'MANUAL') { stepsL += 400; stepsR -= 400; }
  if (mode === 'CLEANING') {
    progress = Math.min(100, progress + 2); elapsed += 1; area = +(area + 0.4).toFixed(1);
    battery = Math.max(0, battery - 0.1); heading = (heading + 7) % 360;
    x = Math.min(0.95, x + 0.01); y = Math.max(0.1, y - 0.012);
    if (progress >= 100) { mode = 'RETURNING'; nav = 'Cleaning complete — returning'; }
  } else if (mode === 'RETURNING') {
    x += (0.5 - x) * 0.2; y += (0.97 - y) * 0.2;
    if (Math.hypot(0.5 - x, 0.97 - y) < 0.02) { mode = 'DOCKED'; nav = 'Docked'; progress = 0; }
  } else if (mode === 'MANUAL') {
    const d = { forward: [0.012, 0], backward: [-0.012, 0], left: [0, 0], right: [0, 0] }[manualDir] || [0, 0];
    heading = (heading + (manualDir === 'left' ? 12 : manualDir === 'right' ? -12 : 0) + 360) % 360;
    x = Math.min(0.98, Math.max(0.02, x + d[0] * Math.cos((heading * Math.PI) / 180)));
    y = Math.min(0.98, Math.max(0.02, y - d[0] * Math.sin((heading * Math.PI) / 180)));
  } else if (mode === 'DOCKED') battery = Math.min(100, battery + 0.2);
}, 1000);

// A room the LiDAR can actually discover: 4.2 x 3.4 m of wall plus three objects.
// Same cast the app falls back to, so mock and no-hardware demo agree.
const HOUSE_W = 8000, HOUSE_H = 6000;
const ROOM = { x0: -1600, x1: 2600, y0: -700, y1: 2700 };
const OBJECTS = [{ x: 900, y: 1400, r: 260 }, { x: -700, y: 400, r: 180 }, { x: 2000, y: 2100, r: 320 }];

// Robot pose in mm, exactly as src/main.cpp normalises it for /state.
const scan = () => castRoom((x - 0.5) * HOUSE_W, (0.97 - y) * HOUSE_H, heading, ROOM, OBJECTS)
  .map((mm) => (mm ? Math.max(0, Math.round(mm + (Math.random() - 0.5) * 18)) : 0));   // the real sensor is noisy

http.createServer((req, res) => {
  const u = new URL(req.url, 'http://x');
  const json = (o) => { res.writeHead(200, { 'content-type': 'application/json' }); res.end(JSON.stringify(o)); };

  // Public, like the firmware: lets the app find this robot by ID.
  if (u.pathname === '/info') return json({ id: MACHINE_ID, model: 'AI Adaptive Vacuum (mock)', fw: '1.0.0' });
  if (req.headers.authorization !== AUTH) {
    res.writeHead(401, { 'www-authenticate': `Basic realm="AI Vacuum ${MACHINE_ID}"`, 'content-type': 'application/json' });
    return res.end(JSON.stringify({ ok: false, error: 'wrong machine id or password' }));
  }

  if (u.pathname === '/state') return json({
    status: mode, nav, battery: Math.round(battery), voltage: +(9.6 + battery / 100 * 3).toFixed(2),
    progress: Math.round(progress), elapsed, area, x: +x.toFixed(4), y: +y.toFixed(4), heading,
    tofL: 430, tofR: 512, lineL: 0, lineR: 0, vacuum: mode === 'CLEANING',
    lidarPackets: 12043, lidarBad: 7, sensors: 'OK', fault: '',
    rssi: -58, ssid: 'Home_Network_5G', ip: '127.0.0.1', uptime: Math.floor(process.uptime()),
    heap: 210344, fw: '1.0.0', scan: scan(), houseW: HOUSE_W, houseH: HOUSE_H,
    stepsL, stepsR, invL, invR, lineOn, lineActiveLow, avoidOn, blockedBy,
    planPhase, lanes, lidarOk, lidarRevs: Math.floor(process.uptime() * 7), autoStopMm: 250,
    clock: new Date().toTimeString().slice(0, 8), clockOk: true, tz,
    nextRunMin: nextRunMin(), lineRawL, lineRawR, avoidStreak, movingL: testL > 0 || mode === 'CLEANING' || mode === 'MANUAL', movingR: testR > 0 || mode === 'CLEANING' || mode === 'MANUAL',
  });

  if (u.pathname === '/cmd') {
    const c = u.searchParams.get('c') || '';
    if (c === 'start') { mode = 'CLEANING'; nav = 'Moving'; progress = 0; area = 0; elapsed = 0; }
    else if (c === 'stop') { mode = 'IDLE'; nav = 'Stopped'; }
    else if (c === 'home' || c === 'dock') { mode = 'RETURNING'; nav = 'Returning to dock'; }
    else if (c === 'auto') { mode = 'CLEANING'; nav = 'Auto cleaning'; planPhase = 0; lanes = 0; }
    else if (c === 'test:brush') { mode = 'IDLE'; nav = 'Brush test (4 s)'; }
    else if (c === 'test:left') { mode = 'IDLE'; testL = 1200; nav = 'Motor test: left wheel'; }
    else if (c === 'test:right') { mode = 'IDLE'; testR = 1200; nav = 'Motor test: right wheel'; }
    else if (c.startsWith('manual:')) { manualDir = c.slice(7); mode = manualDir === 'stop' ? 'IDLE' : 'MANUAL'; nav = 'Manual: ' + manualDir; }
    return json({ ok: true, cmd: c, status: mode });
  }

  if (u.pathname === '/sched') {
    const q = u.searchParams;
    if (q.has('clear')) slots.forEach((s) => Object.assign(s, { en: 0, h: 0, m: 0, d: 0, o: 0 }));
    else if (q.has('i')) {
      const i = +q.get('i');
      if (i < 0 || i >= slots.length) return json({ ok: false, error: 'slot out of range' });
      slots[i] = { en: +q.get('en') ? 1 : 0, h: +q.get('h') || 0, m: +q.get('m') || 0,
                   d: (+q.get('d') || 0) & 0x7f, o: +q.get('o') ? 1 : 0 };
    }
    return json({ ok: true, clock: new Date().toTimeString().slice(0, 8), clockOk: true, tz,
                  nextRunMin: nextRunMin(), slots: slots.map((s, i) => ({ i, ...s })) });
  }

  if (u.pathname === '/set') {
    const k = u.searchParams.get('k'), v = Number(u.searchParams.get('v'));
    const t = { brush: () => (brush = v), side: () => (side = v), cruise: () => (cruise = v), tofstop: () => (tofstop = v), invl: () => (invL = v !== 0), invr: () => (invR = v !== 0), line: () => (lineOn = v !== 0), linelow: () => (lineActiveLow = v !== 0), avoid: () => (avoidOn = v !== 0),
      tz: () => (tz = v) }[k];
    if (!t) return json({ ok: false, error: 'unknown key' });
    t();
    return json({ ok: true, [k]: v });
  }

  res.writeHead(404); res.end('not found');
}).listen(8080, '127.0.0.1', () => console.log(`mock ESP32 on http://127.0.0.1:8080  —  Machine ID ${MACHINE_ID}, password ${MACHINE_PASS}`));

// Minutes until the next armed slot, mirroring the firmware's own calculation.
function nextRunMin() {
  const now = new Date();
  const nowKey = now.getHours() * 60 + now.getMinutes();
  let best = -1;
  for (let d = 0; d < 8; d++) {
    const wday = (now.getDay() + d) % 7;
    for (const s of slots) {
      if (!s.en) continue;
      if (s.d && !(s.d & (1 << wday))) continue;
      const delta = d * 1440 + s.h * 60 + s.m - nowKey;
      if (delta < 0) continue;
      if (best < 0 || delta < best) best = delta;
    }
    if (best >= 0) break;
  }
  return best;
}
