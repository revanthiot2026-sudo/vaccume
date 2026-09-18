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

app.get('/api/robot/state', async (req, res) => {
  const r = await robotCall(req, '/state');
  res.json(r.ok ? { ok: true, state: r.body } : r);
});

// The occupancy + coverage grid the robot has built. Roughly 5 KB, and it changes
// far more slowly than telemetry, so the Map screen fetches it on its own cadence
// rather than it riding along with every /state poll.
app.get('/api/robot/map', async (req, res) => {
  const r = await robotCall(req, '/map', 6000);
  res.json(r.ok ? { ok: true, map: r.body } : r);
});

// One runtime tuning value (brush | side | cruise | tofstop).
app.get('/api/robot/set', async (req, res) => {
  const { k, v } = req.query;
  if (!k || v === undefined) return res.status(400).json({ ok: false, reason: 'k and v required' });
  const r = await robotCall(req, `/set?k=${encodeURIComponent(k)}&v=${encodeURIComponent(v)}`);
  res.json(r.ok ? { ok: true, ...r.body } : r);
});

// Read or write the robot's own schedule. Query string is passed straight through
// (i, en, h, m, d, o, clear) — the robot validates it.
app.get('/api/robot/sched', async (req, res) => {
  const qs = new URLSearchParams(req.query).toString();
  const r = await robotCall(req, '/sched' + (qs ? '?' + qs : ''), 4000);
  res.json(r.ok ? { ok: true, ...r.body } : r);
});

app.post('/api/robot', async (req, res) => {
  const r = await robotCall(req, `/cmd?c=${encodeURIComponent(req.body?.cmd || '')}`, 3000);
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
const host = process.env.HOST || '127.0.0.1';
app.listen(port, host, () => console.log(`Vacuum app → http://${host}:${port}`));
