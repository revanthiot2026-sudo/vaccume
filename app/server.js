import 'dotenv/config';
import express from 'express';
import os from 'node:os';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const dir = path.dirname(fileURLToPath(import.meta.url));
// The .env ships with an obvious placeholder; don't advertise AI until it's replaced.
const hasGroqKey = () => !!process.env.GROQ_API_KEY && !/x{6,}/i.test(process.env.GROQ_API_KEY);
const app = express();
app.use(express.json({ limit: '12mb' }));
app.use(express.static(path.join(dir, 'public')));

// Firebase web config is public by design; kept in .env so there is one source of truth.
app.get('/api/config', (_req, res) => res.json({
  firebase: {
    apiKey: process.env.FIREBASE_API_KEY || '',
    authDomain: process.env.FIREBASE_AUTH_DOMAIN || '',
    projectId: process.env.FIREBASE_PROJECT_ID || '',
    storageBucket: process.env.FIREBASE_STORAGE_BUCKET || '',
    messagingSenderId: process.env.FIREBASE_MESSAGING_SENDER_ID || '',
    appId: process.env.FIREBASE_APP_ID || '',
  },
  ai: hasGroqKey(),
}));

// Groq proxy — the API key never reaches the browser.
// ponytail: bound to HOST (localhost by default). Verify a Firebase ID token with
// firebase-admin before exposing this port to the network.
app.post('/api/ai', async (req, res) => {
  if (!hasGroqKey()) return res.status(503).json({ error: 'Set a real GROQ_API_KEY in app/.env' });
  const { messages, vision, json } = req.body || {};
  if (!Array.isArray(messages) || !messages.length) return res.status(400).json({ error: 'messages[] required' });
  const body = {
    model: vision ? process.env.GROQ_VISION_MODEL : process.env.GROQ_TEXT_MODEL,
    messages,
    temperature: 0.2,
    max_tokens: 800,
  };
  if (json && !vision) body.response_format = { type: 'json_object' };
  try {
    const r = await fetch('https://api.groq.com/openai/v1/chat/completions', {
      method: 'POST',
      headers: { authorization: `Bearer ${process.env.GROQ_API_KEY}`, 'content-type': 'application/json' },
      body: JSON.stringify(body),
    });
    const data = await r.json();
    if (!r.ok) return res.status(r.status).json({ error: data?.error?.message || 'Groq request failed' });
    res.json({ text: data.choices?.[0]?.message?.content ?? '' });
  } catch (e) {
    res.status(502).json({ error: String(e.message || e) });
  }
});

/* -------------------------------------------------------------- robot link */
// The browser names its paired robot in x-robot-* headers; this server adds the
// robot's Basic-auth login and makes the call. No CORS, and the password never
// lands in a URL or a log line.
const clean = (u) => {
  const s = String(u || '').trim().replace(/\/+$/, '');
  return s && !/^https?:\/\//i.test(s) ? 'http://' + s : s;
};
const basic = (id, key) => 'Basic ' + Buffer.from(`${id}:${key}`).toString('base64');

/* ------------------------------------------------------------ device relay */
// The robot lives on a home LAN behind NAT. A server in a datacentre can never
// reach into that, so once this app is deployed the direction has to invert: the
// robot POSTs its telemetry here and collects any pending command in the reply.
// That is also why pairing needs no address - the robot finds the server, and the
// server already knows which machines have checked in.
//
// State is in memory on purpose. A restart loses it and every robot re-appears
// within a couple of seconds on its next check-in; persisting it would only serve
// stale telemetry to the UI after a deploy.
const devices = new Map();          // machineId -> { key, state, map, sched, at, queue }
const DEVICE_STALE_MS = 15000;      // no check-in for this long = offline

const device = (id) => devices.get(String(id || '').toUpperCase());
const deviceLive = (d) => !!d && Date.now() - d.at < DEVICE_STALE_MS;

// Robots check in here. `key` is the machine password, and the first check-in for a
// machine ID claims it: there is no pre-shared list, the password IS the shared
// secret between the robot and whoever pairs with it.
app.post('/api/device/checkin', (req, res) => {
  const id = String(req.body?.id || '').toUpperCase();
  const key = String(req.body?.key || '');
  if (!id || !key) return res.status(400).json({ ok: false, error: 'id and key required' });

  let d = devices.get(id);
  if (!d) { d = { key, queue: [], at: 0 }; devices.set(id, d); }
  if (d.key !== key) return res.status(401).json({ ok: false, error: 'wrong password' });

  if (req.body.state) d.state = req.body.state;
  if (req.body.map) d.map = req.body.map;
  if (req.body.sched) d.sched = req.body.sched;
  d.at = Date.now();

  // One instruction per check-in keeps the reply small and the ordering obvious.
  const want = d.map ? '' : 'map';
  if (d.queue.length) return res.json({ ok: true, cmd: d.queue.shift(), want });

  // Nothing queued: hold the reply up to `hold` ms (the robot opts in; old firmware
  // sends none and gets the old immediate answer). A button pressed meanwhile goes out
  // on THIS response via enqueue(), instead of waiting for the next check-in - which
  // is what made every manual command and schedule change take 2-3 s.
  const hold = Math.min(Math.max(Number(req.body.hold) || 0, 0), 2000);
  if (!hold) return res.json({ ok: true, cmd: null, want });
  if (d.waiter) d.waiter.reply(null);            // a newer check-in replaces an old hold
  const w = {
    reply(cmd) {
      clearTimeout(w.timer);
      if (d.waiter === w) d.waiter = null;
      if (!res.headersSent) res.json({ ok: true, cmd, want });
    },
  };
  w.timer = setTimeout(() => w.reply(null), hold);
  d.waiter = w;
  // res, not req: req 'close' can fire as soon as the body has been read.
  res.on('close', () => { if (d.waiter === w) { clearTimeout(w.timer); d.waiter = null; } });
});

// Queue something for the robot to do on its next check-in. Commands are fire and
// forget: the robot's own /state is the record of what actually happened.
function enqueue(req, item) {
  const d = device(req.get('x-robot-id'));
  if (!deviceLive(d)) return null;
  if (d.key !== req.get('x-robot-key')) return null;
  if (d.queue.length > 16) d.queue.shift();      // a robot that stopped collecting
  d.queue.push(item);
  if (d.waiter) d.waiter.reply(d.queue.shift()); // robot is waiting right now: send it
  return d;
}

// Read whatever the robot last sent, if it is still checking in.
function relayRead(req, field) {
  const d = device(req.get('x-robot-id'));
  if (!deviceLive(d) || d.key !== req.get('x-robot-key')) return null;
  return d[field] ?? null;
}

async function robotCall(req, pathAndQuery, ms = 2500) {
  const url = clean(req.get('x-robot-url')), id = req.get('x-robot-id'), key = req.get('x-robot-key');
  if (!url || !id || !key) return { ok: false, reason: 'no robot connected' };
  try {
    const r = await fetch(url + pathAndQuery, { headers: { authorization: basic(id, key) }, signal: AbortSignal.timeout(ms) });
    if (r.status === 401) return { ok: false, auth: true, reason: 'robot rejected the machine ID or password' };
    const body = await r.json().catch(() => ({}));
    return r.ok ? { ok: true, body } : { ok: false, reason: `robot returned ${r.status}` };
  } catch (e) {
    return { ok: false, reason: String(e.message || e) };
  }
}

// Every robot route below prefers the relay and falls back to reaching across the
// LAN, so a robot on old firmware keeps working from a laptop on the same Wi-Fi
// while a deployed copy of this app talks to one that checks in.
app.get('/api/robot/state', async (req, res) => {
  const relayed = relayRead(req, 'state');
  if (relayed) return res.json({ ok: true, state: relayed, via: 'relay' });
  const r = await robotCall(req, '/state');
  res.json(r.ok ? { ok: true, state: r.body } : r);
});

// The occupancy + coverage grid the robot has built. Roughly 5 KB, and it changes
// far more slowly than telemetry, so the Map screen fetches it on its own cadence
// rather than it riding along with every /state poll.
app.get('/api/robot/map', async (req, res) => {
  const relayed = relayRead(req, 'map');
  if (relayed) return res.json({ ok: true, map: relayed, via: 'relay' });
  const r = await robotCall(req, '/map', 6000);
  res.json(r.ok ? { ok: true, map: r.body } : r);
});

// One runtime tuning value (brush | side | cruise | tofstop).
app.get('/api/robot/set', async (req, res) => {
  const { k, v } = req.query;
  if (!k || v === undefined) return res.status(400).json({ ok: false, reason: 'k and v required' });
  if (enqueue(req, `set:${k}:${v}`)) return res.json({ ok: true, [k]: Number(v), via: 'relay' });
  const r = await robotCall(req, `/set?k=${encodeURIComponent(k)}&v=${encodeURIComponent(v)}`);
  res.json(r.ok ? { ok: true, ...r.body } : r);
});

// Read or write the robot's own schedule. Query string is passed straight through
// (i, en, h, m, d, o, clear) — the robot validates it.
app.get('/api/robot/sched', async (req, res) => {
  const qs = new URLSearchParams(req.query).toString();
  const cached = relayRead(req, 'sched');
  if (cached) {
    // Writing a slot is queued; reading answers from what the robot last sent, so
    // the Schedule screen still shows what is really armed in the robot's flash.
    if (qs) enqueue(req, 'sched:' + qs);
    return res.json({ ok: true, ...cached, via: 'relay' });
  }
  const r = await robotCall(req, '/sched' + (qs ? '?' + qs : ''), 4000);
  res.json(r.ok ? { ok: true, ...r.body } : r);
});

app.post('/api/robot', async (req, res) => {
  const c = String(req.body?.cmd || '');
  const d = enqueue(req, 'cmd:' + c);
  if (d) return res.json({ ok: true, cmd: c, status: d.state?.status || '', via: 'relay' });
  const r = await robotCall(req, `/cmd?c=${encodeURIComponent(c)}`, 3000);
  res.json(r.ok ? { ok: true, ...r.body } : r);
});

// Every host on each of this PC's local IPv4 /24 networks.
function lanHosts() {
  const hosts = new Set();
  for (const list of Object.values(os.networkInterfaces())) {
    for (const a of list || []) {
      if (a.family !== 'IPv4' || a.internal || a.address.startsWith('169.254.')) continue;
      const net = a.address.split('.').slice(0, 3).join('.');
      for (let i = 1; i < 255; i++) if (`${net}.${i}` !== a.address) hosts.add(`http://${net}.${i}`);
    }
  }
  return [...hosts];
}

// Resolves to the base URL of the robot whose public /info reports `id`, or null.
// Scans each local /24 in bounded batches: probing all 253 hosts at once made the
// real robot's reply take ~1.4 s against a 1.5 s timeout, so pairing failed at
// random. 48 at a time keeps replies under ~300 ms and a full miss under ~5 s.
// A bigger subnet, or a robot on another network, needs the optional address
// field on the Connect screen.
async function findRobot(id, hint) {
  const probe = async (base, ms) => {
    const r = await fetch(base + '/info', { signal: AbortSignal.timeout(ms) });
    const j = await r.json();
    if (String(j.id).toUpperCase() !== id) throw new Error('different device');
    return base;
  };
  if (hint) {
    try { return await probe(hint, 2500); } catch { /* moved or wrong — fall through to the scan */ }
  }
  const hosts = lanHosts();
  let next = 0, found = null;
  await Promise.all(Array.from({ length: 48 }, async () => {
    while (!found && next < hosts.length) {
      const base = hosts[next++];
      try { found = await probe(base, 900); } catch { /* nothing there */ }
    }
  }));
  return found;
}

// Pairing: find the robot by machine ID, then prove the password against /state.
app.post('/api/robot/pair', async (req, res) => {
  const id = String(req.body?.id || '').trim().toUpperCase();
  const key = String(req.body?.key || '');
  if (!id || !key) return res.status(400).json({ ok: false, reason: 'Enter the machine ID and password.' });

  // A robot that checks in needs no address at all - the server already has it.
  const d = device(id);
  if (deviceLive(d)) {
    if (d.key !== key) return res.json({ ok: false, auth: true, reason: `Found ${id}, but the password is wrong.` });
    return res.json({ ok: true, id, url: '', via: 'relay', state: d.state || {} });
  }
  if (d) return res.json({ ok: false, notFound: true,
    reason: `${id} has not checked in for ${Math.round((Date.now() - d.at) / 1000)} s. Check it is powered on and has Wi-Fi.` });

  // Otherwise fall back to hunting for it on this machine's own network, which only
  // works when the app and the robot are on the same LAN.
  const url = await findRobot(id, clean(req.body?.url));
  if (!url) {
    return res.json({ ok: false, notFound: true,
      reason: `No robot with ID ${id} answered on your network. Check it is powered on and on the same Wi-Fi as this PC.` });
  }
  try {
    const r = await fetch(url + '/state', { headers: { authorization: basic(id, key) }, signal: AbortSignal.timeout(3000) });
    if (r.status === 401) return res.json({ ok: false, auth: true, reason: `Found ${id}, but the password is wrong.` });
    if (!r.ok) return res.json({ ok: false, reason: `Robot answered ${r.status}.` });
    res.json({ ok: true, id, url, state: await r.json() });
  } catch (e) {
    res.json({ ok: false, reason: String(e.message || e) });
  }
});

const port = process.env.PORT || 3000;
// Loopback locally, every interface when deployed. A container that binds 127.0.0.1
// is unreachable from outside itself, so a platform deploy would come up "healthy"
// and answer nothing. RAILWAY_ENVIRONMENT is set by Railway on every deploy.
const deployed = !!(process.env.RAILWAY_ENVIRONMENT || process.env.RAILWAY_PROJECT_ID);
const host = process.env.HOST || (deployed ? '0.0.0.0' : '127.0.0.1');
app.listen(port, host, () => console.log(`Vacuum app → http://localhost:${port}`));
// Windows can resolve "localhost" to ::1 first, and a server on 127.0.0.1 alone then
// answers "refused". Also bind IPv6 loopback - still this machine only.
if (host === '127.0.0.1') app.listen(port, '::1').on('error', () => {});
