// Firebase + Groq + robot state. Everything screens need, in one place.
import { initializeApp } from 'https://www.gstatic.com/firebasejs/10.12.5/firebase-app.js';
import { getAuth } from 'https://www.gstatic.com/firebasejs/10.12.5/firebase-auth.js';
import {
  getFirestore, doc, collection, getDoc, setDoc, addDoc, updateDoc, deleteDoc,
  onSnapshot, query, orderBy, limit,
} from 'https://www.gstatic.com/firebasejs/10.12.5/firebase-firestore.js';
import { priorityScore } from './priority.js';
import { addScan, poseMm } from './lidarmap.js';
import { schedToSlot, byTimeOfDay, SLOTS } from './schedule.js';

export { doc, collection, getDoc, setDoc, addDoc, updateDoc, deleteDoc, onSnapshot, query, orderBy, limit };
export { schedToSlot, byTimeOfDay, SLOTS };

export const $ = (s, r = document) => r.querySelector(s);
export const esc = (s) => String(s ?? '').replace(/[&<>"']/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));
export const pad = (n) => String(n).padStart(2, '0');
export const clamp = (n, a = 0, b = 100) => Math.min(b, Math.max(a, Number(n) || 0));
export const hhmmss = (s) => `${pad(Math.floor(s / 3600))}:${pad(Math.floor(s / 60) % 60)}:${pad(Math.floor(s) % 60)}`;
export const level = (n) => (n >= 70 ? ['HIGH', 't-red'] : n >= 45 ? ['MEDIUM', 't-amber'] : ['LOW', 't-green']);

export const cfg = await fetch('/api/config').then((r) => r.json()).catch(() => null);
export const ready = !!(cfg && cfg.firebase && cfg.firebase.apiKey);

const fb = ready ? initializeApp(cfg.firebase) : null;
export const auth = ready ? getAuth(fb) : null;
export const db = ready ? getFirestore(fb) : null;

/* --------------------------------------------------------------- app state */
export const DEFAULT_ROOMS = [
  { name: 'Kitchen', x: 0.63, y: 0.52, w: 0.35, h: 0.44, dirtLevel: 85, lifestyleUsage: 95, predictedDirt: 88 },
  { name: 'Living Room', x: 0.30, y: 0.04, w: 0.44, h: 0.44, dirtLevel: 70, lifestyleUsage: 80, predictedDirt: 75 },
  { name: 'Hall', x: 0.30, y: 0.52, w: 0.31, h: 0.44, dirtLevel: 45, lifestyleUsage: 70, predictedDirt: 55 },
  { name: 'Bedroom', x: 0.02, y: 0.16, w: 0.26, h: 0.50, dirtLevel: 30, lifestyleUsage: 40, predictedDirt: 35 },
];
export const DOCK = { x: 0.5, y: 0.97 };
export const S = {
  uid: null, email: '', robot: {}, rooms: [], maps: [], schedules: [],
  history: [], hardware: {}, settings: {}, analysis: null,
};

// Accumulated LiDAR point cloud, world mm. Lives in memory only: it is thousands of
// points refreshed twice a second, which is exactly what a 1 MB Firestore doc and a
// free-tier write quota are not for.
export const lidarCloud = new Map();
export const clearLidarMap = () => { lidarCloud.clear(); lidarStats.hz = 0; };
export const lidarStats = { hz: 0, revs: 0, at: 0 };

export const P = (...p) => doc(db, 'users', S.uid, ...p);
export const C = (...p) => collection(db, 'users', S.uid, ...p);
export const save = (ref, data) => setDoc(ref, data, { merge: true });

export const hoursSince = (ts) => (ts ? (Date.now() - ts) / 3.6e6 : 24);
export const scored = () => S.rooms
  .map((r) => {
    const h = hoursSince(r.lastCleaned);
    return { ...r, hoursSinceClean: h, score: priorityScore({ ...r, hoursSinceClean: h }) };
  })
  .sort((a, b) => b.score - a.score);
export const roomBy = (name) => S.rooms.find((r) => r.name === name) || S.rooms[0];
export const activeMap = () => S.maps.find((m) => m.id === S.settings.activeMap) || S.maps[0];

let onData = () => {};
export const setOnData = (fn) => { onData = fn; };
let onError = () => {};
export const setOnError = (fn) => { onError = fn; };

const FIRESTORE_DOWN = 'Cannot reach Cloud Firestore — robot control still works, but history, maps, schedules and settings won’t save. Firebase console → Firestore Database → Create database, publish app/firestore.rules, then reload.';
// A Firestore call against a project with no database never settles — it retries forever.
// Without this the whole boot hangs silently after a successful sign-in.
export const withTimeout = (p, ms = 12000) =>
  Promise.race([p, new Promise((_, rej) => setTimeout(() => rej(new Error(FIRESTORE_DOWN)), ms))]);

/* ------------------------------------------------------------ seed + sync */
export async function seed() {
  const snap = await withTimeout(getDoc(P('state', 'robot'))).catch((e) => {
    throw new Error(/permission|denied|not been used|disabled/i.test(e.message) ? FIRESTORE_DOWN : e.message);
  });
  if (snap.exists()) return;
  await save(P('state', 'robot'), {
    status: 'DOCKED', mode: 'ADAPTIVE', room: 'Charging Station', battery: 87, progress: 0,
    elapsed: 0, area: 0, x: DOCK.x, y: DOCK.y, path: [], nav: 'Idle', queue: [], qi: 0, command: 'none',
    wifi: 'Connected', bluetooth: 'Available', sensors: 'OK', mcu: 'Online',
  });
  await save(P('state', 'hardware'), {
    ssid: 'Home_Network_5G', ip: '192.168.1.50', signal: 85, name: 'Vacuum-01',
    speed: 60, suction: 80, tofStop: 12, firmware: 'v1.0.0',
    notifyDone: true, notifyLow: true, notifyStuck: true,
  });
  await save(P('state', 'settings'), { lowBattery: 15 });
  for (const r of DEFAULT_ROOMS) await addDoc(C('rooms'), { ...r, lastCleaned: null });
}

let unsubs = [];
export function stopListening() { unsubs.forEach((u) => u()); unsubs = []; }
export function listen() {
  const sub = (ref, fn) => unsubs.push(onSnapshot(ref, fn, (e) => {
    console.warn('firestore:', e.message);
    onError(e.code === 'permission-denied'
      ? 'Firestore rejected the read. Publish app/firestore.rules in the Firebase console.'
      : FIRESTORE_DOWN);
  }));
  const list = (key) => (s) => { S[key] = s.docs.map((d) => ({ id: d.id, ...d.data() })); onData(); };
  sub(P('state', 'robot'), (d) => { S.robot = d.data() || {}; onData(); });
  sub(P('state', 'hardware'), (d) => { S.hardware = d.data() || {}; onData(); });
  sub(P('state', 'settings'), (d) => { S.settings = d.data() || {}; onData(); });
  sub(C('rooms'), list('rooms'));
  sub(C('maps'), list('maps'));
  sub(C('schedules'), list('schedules'));
  sub(query(C('history'), orderBy('ts', 'desc'), limit(30)), list('history'));
}

/* ----------------------------------------------------------- robot control */
// The ESP32 will poll/subscribe to this same `command` field once the firmware exists.
export async function cmd(name, extra = {}) {
  // Robot first: Stop has to reach the hardware even when Firestore is down —
  // a Firestore write with no backend never settles, so awaiting it first
  // meant no command ever left the browser.
  const sent = paired()
    ? fetch('/api/robot', {
      method: 'POST', headers: { 'content-type': 'application/json', ...robotHeaders() },
      body: JSON.stringify({ cmd: name }),
    }).then((r) => r.json()).catch((e) => ({ ok: false, reason: e.message }))
    : Promise.resolve({ ok: false, reason: 'no robot connected' });
  const patch = { command: name, commandAt: Date.now(), ...extra };
  Object.assign(S.robot, patch);
  onData();
  save(P('state', 'robot'), patch).catch(() => {});
  return sent;
}

// Push the Hardware screen's sliders down to the firmware's runtime tunables.
export async function tune(k, v) {
  if (!paired()) return { ok: false, reason: 'no robot connected' };
  return fetch(`/api/robot/set?k=${encodeURIComponent(k)}&v=${encodeURIComponent(v)}`, { headers: robotHeaders() })
    .then((r) => r.json()).catch((e) => ({ ok: false, reason: e.message }));
}

/* ------------------------------------------------------------ robot pairing */
// Saved by the Connect Robot screen into the user's settings doc (owner-only per
// firestore.rules). The Node server turns these headers into the robot's login.
// A robot that checks in to the server has no address here at all, so an ID and a
// password are the whole pairing. robotUrl survives only for a robot on old firmware
// being reached across the LAN.
export const paired = () => !!(S.settings.machineId && S.settings.machineKey);
const robotHeaders = () => ({
  'x-robot-url': S.settings.robotUrl || '',
  'x-robot-id': S.settings.machineId || '',
  'x-robot-key': S.settings.machineKey || '',
});
const pairCall = (body) => fetch('/api/robot/pair', {
  method: 'POST', headers: { 'content-type': 'application/json' }, body: JSON.stringify(body),
}).then((r) => r.json()).catch((e) => ({ ok: false, reason: e.message }));

// Find the machine on the LAN by ID, prove the password, remember the pairing.
export async function pairRobot(id, key, url) {
  const r = await pairCall({ id, key, url });
  if (!r.ok) return r;
  const link = { machineId: r.id, machineKey: key, robotUrl: r.url, simulation: false };
  Object.assign(S.settings, link);          // live this session even if the save lags
  linkFails = 0;
  await withTimeout(save(P('state', 'settings'), link), 8000)
    .catch((e) => { r.warning = 'Connected for this session, but saving to your account failed: ' + e.message; });
  return r;
}

export async function unpairRobot() {
  const link = { machineId: '', machineKey: '', robotUrl: '' };
  Object.assign(S.settings, link);
  Object.assign(S.robot, { mcu: 'Offline', nav: 'No robot connected' });
  onData();
  await save(P('state', 'settings'), link).catch(() => {});
}

// Hotspots and routers hand out new IPs; look for the same machine ID again.
// Only meaningful for a LAN robot whose DHCP lease moved; one that checks in to the
// server is found by ID every time and has no address to go stale.
async function rediscover() {
  const { machineId: id, machineKey: key, robotUrl: old } = S.settings;
  if (!old) return;
  const r = await pairCall({ id, key });
  if (r.ok && r.url !== old) {
    S.settings.robotUrl = r.url;
    save(P('state', 'settings'), { robotUrl: r.url }).catch(() => {});
  }
}

// Brushes + vacuum only. The wheels belong to Manual Control, so starting the
// brushes never overrides where you are driving.
export async function startCleaning() {
  const queue = scored().map((r) => r.name);
  return cmd('start', {
    brushOn: true, nav: 'Brushes on', progress: 0, elapsed: 0, area: 0, path: [],
    queue, qi: 0, room: queue[0] || 'Kitchen', startedAt: Date.now(), startBattery: S.robot.battery ?? 100,
  });
}

// Opt-in: the robot drives itself and dodges obstacles.
export const startAuto = (extra = {}) => cmd('auto', { status: 'CLEANING', nav: 'Auto cleaning', progress: 0, elapsed: 0, area: 0, path: [], ...extra });

// The robot's own map. Authoritative: it is built at the pose the robot corrected
// against the map itself, where lidarmap.js can only replay whatever odometry
// claimed at the time. Fetched on demand by the Map screen.
export async function robotMap() {
  if (!paired()) return { ok: false, reason: 'no robot connected' };
  return fetch('/api/robot/map', { headers: robotHeaders() })
    .then((r) => r.json()).catch((e) => ({ ok: false, reason: e.message }));
}

/* --------------------------------------------------------- robot scheduling */
// The robot owns the schedule: it has NTP time and keeps the slots in flash, so a
// run starts even with this app closed. These calls just mirror the app's list on
// to it. Firestore stays the record the UI reads.
export async function robotSched(params = {}) {
  if (!paired()) return { ok: false, reason: 'no robot connected' };
  const qs = new URLSearchParams(params).toString();
  return fetch('/api/robot/sched' + (qs ? '?' + qs : ''), { headers: robotHeaders() })
    .then((r) => r.json()).catch((e) => ({ ok: false, reason: e.message }));
}

// Push the whole list. Slots are positional, so every slot is written every time —
// that way a deleted schedule actually disappears from the robot too.
// `list` defaults to the synced state, but callers that have just changed something
// pass the list they know they made: S.schedules only updates when Firestore's
// snapshot listener fires, and waiting a fixed 400 ms for that raced it. When the
// snapshot was slow the OLD list went to the robot, the new slot never arrived, and
// the app still reported success.
export async function pushSchedules(list = S.schedules) {
  if (!paired()) return { ok: false, reason: 'no robot connected' };
  const slots = byTimeOfDay(list).slice(0, SLOTS);   // same order the screen shows
  let last = { ok: true };
  for (let i = 0; i < SLOTS; i++) {
    const slot = slots[i] ? schedToSlot(slots[i]) : { en: 0, h: 0, m: 0, d: 0, o: 0 };
    last = await robotSched({ i, ...slot });
    if (!last.ok) return last;
  }
  return last;
}
export const stopCleaning = () => cmd('stop', { status: 'IDLE', nav: 'Stopped' });
export const returnHome = () => cmd('home', { status: 'RETURNING', nav: 'Returning to dock' });
export const manual = (dir) => cmd('manual:' + dir, { manualDir: dir, status: dir === 'stop' ? 'IDLE' : 'MANUAL' });

/* ------------------------------------------------------ simulation engine */
// ponytail: fabricates telemetry so every screen is usable before the hardware
// exists. Firmware will write these exact fields; kill it from Settings then.
setInterval(simTick, 1500);
setInterval(checkSchedules, 20000);
let ticks = 0;
async function simTick() {
  if (!S.uid || !simOn() || !S.robot.status) return;
  const r = { ...S.robot };
  ticks++;
  const step = (tx, ty, sp = 0.045) => {
    const dx = tx - r.x, dy = ty - r.y, d = Math.hypot(dx, dy);
    if (d < sp) { r.x = tx; r.y = ty; return true; }
    r.x += (dx / d) * sp; r.y += (dy / d) * sp;
    return false;
  };

  if (r.status === 'CLEANING') {
    const room = roomBy(r.room);
    if (!room) return;
    step(room.x + room.w * (0.2 + Math.random() * 0.6), room.y + room.h * (0.2 + Math.random() * 0.6));
    r.path = [...(r.path || []), [+r.x.toFixed(3), +r.y.toFixed(3)]].slice(-300);
    r.progress = clamp((r.progress || 0) + 2.2);
    r.elapsed = (r.elapsed || 0) + 1.5;
    r.area = +((r.area || 0) + 0.55).toFixed(1);
    r.battery = clamp((r.battery ?? 100) - 0.14);
    r.nav = 'Moving';
    const per = 100 / Math.max((r.queue || []).length || 1, 1);
    const qi = Math.min(Math.floor(r.progress / per), Math.max((r.queue || []).length - 1, 0));
    if (qi !== r.qi) {
      const done = S.rooms.find((x) => x.name === r.queue[r.qi]);
      if (done) save(P('rooms', done.id), { lastCleaned: Date.now(), dirtLevel: clamp(done.dirtLevel * 0.2) });
      r.qi = qi;
      r.room = r.queue[qi];
    }
    if (r.battery <= (S.settings.lowBattery ?? 15)) { r.status = 'RETURNING'; r.nav = 'Low battery — returning'; }
    else if (r.progress >= 100) {
      const last = S.rooms.find((x) => x.name === r.queue[r.qi]);
      if (last) save(P('rooms', last.id), { lastCleaned: Date.now(), dirtLevel: clamp(last.dirtLevel * 0.2) });
      r.status = 'RETURNING'; r.nav = 'Cleaning complete — returning';
      await logSession(r);
    }
  } else if (r.status === 'RETURNING') {
    if (step(DOCK.x, DOCK.y, 0.07)) {
      r.status = 'DOCKED'; r.room = 'Charging Station'; r.nav = 'Docked'; r.progress = 0; r.path = [];
    }
  } else if (r.status === 'MANUAL') {
    const d = { forward: [0, -0.03], backward: [0, 0.03], left: [-0.03, 0], right: [0.03, 0] }[r.manualDir] || [0, 0];
    r.x = clamp(r.x + d[0], 0.02, 0.98); r.y = clamp(r.y + d[1], 0.02, 0.98);
    r.battery = clamp((r.battery ?? 100) - 0.05);
    r.nav = 'Manual';
  } else {
    // Parked: one write every ~15 s instead of every tick, so a demo doesn't eat the
    // Firestore free-tier quota overnight.
    if (ticks % 10) return;
    if (r.status === 'DOCKED') r.battery = clamp((r.battery ?? 0) + 3.5);
    r.nav = r.status === 'DOCKED' ? (r.battery >= 100 ? 'Charged' : 'Charging') : 'Idle';
    if (S.rooms.length) {
      const room = S.rooms[Math.floor(Math.random() * S.rooms.length)];
      save(P('rooms', room.id), { dirtLevel: clamp(room.dirtLevel + 2) });
    }
  }
  r.mcu = 'Online';
  await save(P('state', 'robot'), r);
}

/* -------------------------------------------------------- hardware bridge */
// With the simulator off and a robot URL set, poll the ESP32 through the Node
// proxy and mirror its telemetry into Firestore. The board stays dumb: no
// Firebase credentials, no token refresh, no clock. Cost: telemetry only flows
// while this page is open.
// ponytail: if you need history while nobody is watching, move this loop onto
// the ESP32 with the Firestore REST API and a service account.
setInterval(pollRobot, 1500);
let linkFails = 0;
let polling = false;

// One answer for "is the simulator driving?" shared by the sim loop, the poller and
// Settings: the user's explicit choice if they made one, otherwise "no robot paired".
export const simOn = () => S.settings.simulation ?? !paired();
export const hardwareMode = () => !simOn() && paired();

function roomAt(x, y) {
  const r = S.rooms.find((q) => x >= q.x && x <= q.x + q.w && y >= q.y && y <= q.y + q.h);
  return r ? r.name : 'Charging Station';
}

// Spin rate from the firmware's revolution counter. A YDLIDAR X2 turns at ~7 Hz;
// a number well under that means the motor is being starved or the belt slipped.
function lidarHz(revs) {
  const now = Date.now();
  if (revs == null) return 0;
  if (lidarStats.at && revs >= lidarStats.revs) {
    const dt = (now - lidarStats.at) / 1000;
    if (dt >= 1) {
      const hz = (revs - lidarStats.revs) / dt;
      lidarStats.hz = lidarStats.hz ? lidarStats.hz * 0.6 + hz * 0.4 : hz;   // smooth the poll jitter
      lidarStats.revs = revs; lidarStats.at = now;
    }
  } else { lidarStats.revs = revs; lidarStats.at = now; }
  return +lidarStats.hz.toFixed(1);
}

async function pollRobot() {
  if (!S.uid || !hardwareMode() || polling) return;
  polling = true;
  try {
    const d = await fetch('/api/robot/state', { headers: robotHeaders() }).then((r) => r.json());
    if (!d.ok) throw Object.assign(new Error(d.reason || 'no reply'), { auth: !!d.auth });
    const t = d.state;
    const prev = S.robot;
    const x = clamp(t.x, 0, 1), y = clamp(t.y, 0, 1);
    const room = roomAt(x, y);

    const next = {
      status: t.status, nav: t.nav || '', battery: clamp(t.battery), progress: clamp(t.progress),
      elapsed: Math.round(t.elapsed || 0), area: +(t.area || 0).toFixed(1), x, y, room,
      heading: t.heading, voltage: t.voltage, tofL: t.tofL, tofR: t.tofR,
      lineL: t.lineL, lineR: t.lineR, vacuum: t.vacuum, vacuumWanted: !!t.vacuumWanted, scan: t.scan || [],
      sensors: t.sensors || 'OK', fault: t.fault || '', mcu: 'Online',
      wifi: t.ssid ? 'Connected' : 'Disconnected', rssi: t.rssi, ip: t.ip,
      fw: t.fw, uptime: t.uptime, heap: t.heap,
      stepsL: t.stepsL ?? null, stepsR: t.stepsR ?? null, movingL: !!t.movingL, movingR: !!t.movingR,
      invL: !!t.invL, invR: !!t.invR, brushOn: !!t.brushOn, lineOn: t.lineOn !== false, lineActiveLow: t.lineActiveLow !== false, avoidOn: t.avoidOn !== false, blockedBy: t.blockedBy || '', vacWithStart: t.vacWithStart !== false, stepperEnPin: t.stepperEnPin ?? null, loopMaxMs: t.loopMaxMs ?? null,
      planPhase: t.planPhase ?? null, lanes: t.lanes ?? 0, lidarOk: !!t.lidarOk, lidarRevs: t.lidarRevs ?? 0,
      lidarPackets: t.lidarPackets ?? 0, lidarBad: t.lidarBad ?? 0, lidarHz: lidarHz(t.lidarRevs),
      houseW: t.houseW ?? 8000, houseH: t.houseH ?? 6000,
      clock: t.clock || '', clockOk: !!t.clockOk, tz: t.tz ?? null, nextRunMin: t.nextRunMin ?? null,
      autoStopMm: t.autoStopMm ?? null,
      manualMmps: t.manualMmps ?? null, accelMmps2: t.accelMmps2 ?? null, brushNow: t.brushPwm ?? null,
      lineRawL: t.lineRawL ?? null, lineRawR: t.lineRawR ?? null, avoidStreak: t.avoidStreak ?? 0,
      path: t.status === 'CLEANING'
        ? [...(prev.path || []), [+x.toFixed(3), +y.toFixed(3)]].slice(-300)
        : (t.status === 'DOCKED' ? [] : prev.path || []),
    };
    // Show it now; mirroring to Firestore is best-effort. Awaiting it would freeze
    // this poller for good (via `polling`) whenever Firestore is unreachable.
    S.robot = { ...prev, ...next };
    // Fold this revolution into the room map before anything repaints.
    if (Array.isArray(t.scan) && t.scan.some((v) => v > 0)) {
      const [px, py] = poseMm(x, y, next.houseW, next.houseH);
      addScan(lidarCloud, t.scan, px, py, t.heading || 0);
    }
    if (t.status === 'DOCKED' && prev.status === 'RETURNING') clearLidarMap();   // new run, new map
    onData();
    save(P('state', 'robot'), next).catch(() => {});

    // The robot doesn't know the floor plan, so the app credits the room it was in.
    if (t.status === 'CLEANING' && room !== 'Charging Station') {
      const r = S.rooms.find((q) => q.name === room);
      if (r && r.dirtLevel > 5) save(P('rooms', r.id), { dirtLevel: clamp(r.dirtLevel - 1), lastCleaned: Date.now() });
    }
    // Session log on the CLEANING -> not-CLEANING edge.
    if (prev.status === 'CLEANING' && t.status !== 'CLEANING') {
      logSession({ ...next, queue: prev.queue || [room], startBattery: prev.startBattery ?? next.battery }).catch(() => {});
      notify('Cleaning finished');
    }
    if (t.fault) notify('Robot fault: ' + t.fault);
    linkFails = 0;
  } catch (e) {
    linkFails++;
    if (linkFails === 3 || (e.auth && linkFails === 1)) {
      const lost = {
        mcu: 'Offline',
        nav: e.auth ? 'Robot rejected the saved password — reconnect it' : 'Link lost — ' + String(e.message).slice(0, 60),
      };
      Object.assign(S.robot, lost);
      onData();
      save(P('state', 'robot'), lost).catch(() => {});
    }
    // Offline (not rejected): after 3 misses and then every ~30 s, hunt for it by ID.
    if (!e.auth && linkFails % 20 === 3) await rediscover();
  } finally {
    polling = false;
  }
}

async function logSession(r) {
  const d = new Date();
  await addDoc(C('history'), {
    ts: Date.now(),
    date: `${pad(d.getDate())}-${pad(d.getMonth() + 1)}-${d.getFullYear()}`,
    time: d.toLocaleTimeString([], { hour: '2-digit', minute: '2-digit' }),
    rooms: (r.queue || []).join(', '),
    area: Math.round(r.area || 0),
    battery: Math.max(1, Math.round((r.startBattery ?? 100) - r.battery)),
    minutes: Math.round((r.elapsed || 0) / 60),
    status: 'Completed',
  });
}

// Fires a scheduled run when its date+time passes. Daily/Weekly reschedule themselves.
async function checkSchedules() {
  // A paired robot owns its own schedule: it has NTP, keeps the slots in flash, and
  // fires `auto` (checkSchedule() in main.cpp) so the wheels actually run. This loop
  // is the simulator's stand-in. It used to fire for real hardware as well and sent
  // `start`, which is brushes-and-vacuum only — the firmware leaves mode at IDLE and
  // loop() halts the wheels. A scheduled run then looked alive, brushes spinning,
  // while autoStep() never ran once, so nothing was ever steered around.
  if (!S.uid || hardwareMode()) return;
  if (S.robot.status === 'CLEANING' || S.robot.status === 'RETURNING') return;
  const now = Date.now();
  for (const s of S.schedules) {
    if (s.enabled === false || !s.at || s.at > now || now - s.at > 3.6e6) continue;
    await save(P('state', 'robot'), { mode: s.mode || 'ADAPTIVE' });
    const queue = scored().map((r) => r.name);
    await startAuto({
      brushOn: true, queue, qi: 0, room: queue[0] || 'Kitchen',
      startedAt: Date.now(), startBattery: S.robot.battery ?? 100,
    });
    notify(`Scheduled cleaning started (${s.mode || 'Adaptive'})`);
    const next = { Daily: 864e5, Weekly: 6048e5 }[s.repeat];
    if (next) await save(P('schedules', s.id), { at: s.at + next });
    else await deleteDoc(P('schedules', s.id));
  }
}

export function notify(msg) {
  if (!S.hardware.notifyDone || typeof Notification === 'undefined') return;
  if (Notification.permission === 'granted') new Notification('AI Vacuum Cleaner', { body: msg });
}

/* ------------------------------------------------------------------ Groq */
export async function groq(messages, opt = {}) {
  const res = await fetch('/api/ai', {
    method: 'POST', headers: { 'content-type': 'application/json' },
    body: JSON.stringify({ messages, ...opt }),
  });
  const d = await res.json();
  if (!res.ok) throw new Error(d.error || 'AI request failed');
  return d.text || '';
}

const parseJson = (t) => {
  try { return JSON.parse(t); } catch { /* model wrapped it in prose */ }
  const m = t.match(/\{[\s\S]*\}/);
  if (m) return JSON.parse(m[0]);
  throw new Error('AI returned unparseable output');
};

export const DIRT_TYPES = ['Dust', 'Food crumbs', 'Sand', 'Paper pieces', 'Hair', 'Plastic', 'Liquid', 'Clean floor'];

export async function analyzeDirt(dataUrl) {
  const text = await groq([{
    role: 'user',
    content: [
      { type: 'text', text: `You inspect floor photos for a robot vacuum. Pick exactly one label from: ${DIRT_TYPES.join(', ')}. Reply with ONLY JSON: {"type":"...","confidence":0-100,"dirtLevel":0-100,"note":"short reason"}` },
      { type: 'image_url', image_url: { url: dataUrl } },
    ],
  }], { vision: true });
  const j = parseJson(text);
  return {
    type: DIRT_TYPES.includes(j.type) ? j.type : String(j.type || 'Dust'),
    confidence: clamp(j.confidence), dirtLevel: clamp(j.dirtLevel),
    note: String(j.note || '').slice(0, 160), at: Date.now(),
  };
}

function heuristic(part) {
  // ponytail: offline fallback when GROQ_API_KEY is unset — same shape, dumber brain.
  const bias = { morning: { Kitchen: 25, 'Dining Room': 20 }, afternoon: { 'Living Room': 20 }, evening: { Hall: 25, Entrance: 20 } }[part] || {};
  return S.rooms.map((r) => ({
    name: r.name,
    predictedDirt: clamp(r.dirtLevel * 0.6 + r.lifestyleUsage * 0.25 + (bias[r.name] || 0)),
    lifestyleUsage: r.lifestyleUsage,
    reason: `offline estimate (${part} usage)`,
  }));
}

export async function predictRooms() {
  const now = new Date();
  const part = now.getHours() < 12 ? 'morning' : now.getHours() < 17 ? 'afternoon' : 'evening';
  if (!cfg.ai) return heuristic(part);
  const rooms = S.rooms.map((r) => ({
    name: r.name, dirtLevel: Math.round(r.dirtLevel), lifestyleUsage: Math.round(r.lifestyleUsage),
    hoursSinceCleaned: Math.round(hoursSince(r.lastCleaned)),
  }));
  const recent = S.history.slice(0, 8).map((h) => `${h.date} ${h.time}: ${h.rooms}`);
  const text = await groq([
    { role: 'system', content: 'You model household lifestyle patterns for an adaptive robot vacuum. Answer with JSON only.' },
    { role: 'user', content: `Now: ${now.toLocaleString()} (${part}, ${now.toLocaleDateString([], { weekday: 'long' })}).
Rooms: ${JSON.stringify(rooms)}
Recent cleaning sessions: ${JSON.stringify(recent)}
Typical household pattern: mornings the kitchen and dining area are used heavily, afternoons the living room is occupied, evenings the hall and entrance take the most foot traffic.
Predict how dirty each room becomes over the next few hours and how heavily it is used.
Return {"rooms":[{"name":"...","predictedDirt":0-100,"lifestyleUsage":0-100,"reason":"under 12 words"}]}` },
  ], { json: true });
  return (parseJson(text).rooms || []).filter((x) => x && x.name);
}

export async function applyPrediction() {
  const preds = await predictRooms();
  for (const p of preds) {
    const room = S.rooms.find((r) => r.name.toLowerCase() === String(p.name).toLowerCase());
    if (!room) continue;
    await save(P('rooms', room.id), {
      predictedDirt: clamp(Math.round(p.predictedDirt)),
      lifestyleUsage: clamp(Math.round(p.lifestyleUsage ?? room.lifestyleUsage)),
      reason: String(p.reason || '').slice(0, 120),
    });
  }
  return preds;
}
