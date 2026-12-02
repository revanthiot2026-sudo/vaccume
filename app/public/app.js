// Login + shell + router.
import { $, esc, cfg, ready, auth, S, seed, listen, stopListening, setOnData, setOnError, manual, startAuto, returnHome } from './core.js';
import { SCREENS, cancelAnim } from './screens.js';
import { supported as voiceOk, listening, toggleVoice, setVoiceHandlers, parseCommand } from './voice.js';
import {
  onAuthStateChanged, signInWithEmailAndPassword, createUserWithEmailAndPassword,
  sendPasswordResetEmail, setPersistence, browserLocalPersistence, browserSessionPersistence,
  GoogleAuthProvider, signInWithPopup, signOut,
} from 'https://www.gstatic.com/firebasejs/10.12.5/firebase-auth.js';

const app$ = $('#app');

if (!ready) {
  app$.innerHTML = `<div class="card" style="max-width:560px">
    <h3>Setup needed</h3>
    <p>Fill in the Firebase web config in <b>app/.env</b>, then restart <code>npm start</code>.</p>
    <p class="hint">Firebase console → Project settings → Your apps → Web app. Also enable
    <b>Authentication → Email/Password</b> and create a <b>Cloud Firestore</b> database.</p></div>`;
  throw new Error('firebase config missing');
}

/* ------------------------------------------------------------------ login */
function renderLogin(mode = 'login', msg = '') {
  app$.className = '';
  app$.innerHTML = `<div class="login">
    <div class="art"><div class="bot"></div></div>
    <div class="form"><form class="box" id="f">
      <h1>AI-Based<br>Adaptive Vacuum Cleaner</h1>
      <p class="sub">Smart Cleaning | Intelligent Living</p>
      <p class="sub" style="margin-bottom:4px">${mode === 'login' ? 'Sign in to continue' : 'Create your account'}</p>
      ${msg ? `<div class="${msg[0] === '✓' ? 'ok' : 'err'}">${esc(msg)}</div>` : ''}
      <input id="em" type="email" placeholder="Enter email" autocomplete="username" required>
      <input id="pw" type="password" placeholder="Enter password" autocomplete="current-password" required minlength="6">
      <div class="row">
        <label class="hint"><input type="checkbox" id="rm" checked style="width:auto"> Remember me</label>
        <a href="#" id="fp" class="hint">Forgot Password?</a>
      </div>
      <button class="btn" type="submit">${mode === 'login' ? 'LOGIN' : 'REGISTER'}</button>
      <div class="or"><span>or</span></div>
      <button class="btn ghost gbtn" type="button" id="gg">
        <svg viewBox="0 0 48 48" width="18" height="18" aria-hidden="true">
          <path fill="#4285F4" d="M45.1 24.5c0-1.6-.1-3.1-.4-4.5H24v8.5h11.8c-.5 2.7-2 5-4.4 6.6v5.5h7.1c4.1-3.8 6.6-9.4 6.6-16.1z"/>
          <path fill="#34A853" d="M24 46c5.9 0 10.9-2 14.5-5.4l-7.1-5.5c-2 1.3-4.5 2.1-7.4 2.1-5.7 0-10.6-3.9-12.3-9.1H4.3v5.7C7.9 41 15.4 46 24 46z"/>
          <path fill="#FBBC05" d="M11.7 28.1c-.4-1.3-.7-2.7-.7-4.1s.2-2.8.7-4.1v-5.7H4.3A22 22 0 0 0 2 24c0 3.6.9 6.9 2.3 9.8l7.4-5.7z"/>
          <path fill="#EA4335" d="M24 10.8c3.2 0 6.1 1.1 8.4 3.3l6.3-6.3C34.9 4.2 29.9 2 24 2 15.4 2 7.9 7 4.3 14.2l7.4 5.7c1.7-5.2 6.6-9.1 12.3-9.1z"/>
        </svg>
        Continue with Google
      </button>
      <p class="sub hint">${mode === 'login' ? "Don't have an account?" : 'Already registered?'}
        <a href="#" id="sw">${mode === 'login' ? 'Register' : 'Login'}</a></p>
    </form></div></div>`;

  $('#gg').onclick = async () => {
    const btn = $('#gg');
    btn.disabled = true;
    try {
      await setPersistence(auth, $('#rm').checked ? browserLocalPersistence : browserSessionPersistence);
      await signInWithPopup(auth, new GoogleAuthProvider());
    } catch (err) {
      btn.disabled = false;
      const m = {
        'auth/popup-closed-by-user': '',                       // user changed their mind — not an error
        'auth/cancelled-popup-request': '',
        'auth/popup-blocked': 'Your browser blocked the popup — allow popups for this site and retry.',
        'auth/operation-not-allowed': 'Enable Google in Firebase console → Authentication → Sign-in method.',
        'auth/unauthorized-domain': `Open the app at http://localhost:${location.port} instead of ${location.hostname}, or add ${location.hostname} under Firebase → Authentication → Settings → Authorized domains.`,
      }[err.code];
      if (m !== '') renderLogin(mode, m || err.message);
    }
  };

  $('#sw').onclick = (e) => { e.preventDefault(); renderLogin(mode === 'login' ? 'register' : 'login'); };
  $('#fp').onclick = async (e) => {
    e.preventDefault();
    const em = $('#em').value.trim();
    if (!em) return renderLogin(mode, 'Type your email first, then press Forgot Password.');
    try { await sendPasswordResetEmail(auth, em); renderLogin(mode, '✓ Reset link sent to ' + em); }
    catch (err) { renderLogin(mode, err.message); }
  };
  $('#f').onsubmit = async (e) => {
    e.preventDefault();
    const em = $('#em').value.trim(), pw = $('#pw').value;
    e.target.querySelector('button').disabled = true;
    try {
      await setPersistence(auth, $('#rm').checked ? browserLocalPersistence : browserSessionPersistence);
      if (mode === 'login') await signInWithEmailAndPassword(auth, em, pw);
      else await createUserWithEmailAndPassword(auth, em, pw);
    } catch (err) {
      renderLogin(mode, err.code === 'auth/invalid-credential' ? 'Wrong email or password.'
        : err.code === 'auth/email-already-in-use' ? 'That email is already registered — sign in instead.'
        : err.message);
    }
  };
}

/* ----------------------------------------------------------------- router */
const NAV = [
  ['dashboard', '▦', 'Dashboard', ''], ['pair', '⌁', 'Connect Robot', ''], ['start', '◉', 'Start Cleaning', ''], ['stop', '■', 'Stop', 'danger'],
  ['home', '⌂', 'Return Home', 'violet'], ['manual', '⇅', 'Manual Control', 'warn'], ['ai', '◈', 'AI Analysis', 'violet'],
  ['map', '⊞', 'Map', ''], ['homemap', '▤', 'Home Map', ''], ['priority', '☰', 'Cleaning Priority', 'warn'],
  ['schedule', '▣', 'Schedule', ''], ['battery', '▮', 'Battery', ''], ['history', '◷', 'History', 'warn'],
  ['hardware', '⚙', 'Hardware', 'warn'], ['settings', '⚒', 'Settings', ''],
];
// Screens that must repaint when Firestore pushes new data (no live inputs to clobber).
const LIVE = new Set(['dashboard', 'cleaning', 'map', 'homemap', 'priority', 'battery', 'history']);

// Schedule cannot be in that set - robot telemetry lands every 1.5 s and would wipe
// the half-typed date and time. But leaving it out entirely meant it drew once, before
// Firestore had answered, and never again: the list sat frozen on "No schedules yet"
// while the Add button read the live data and refused with "all 6 slots are in use".
// So: repaint that screen only when the schedule list itself actually changes.
let schedSig = null;
function schedulesChanged() {
  const sig = S.schedules
    .map((x) => `${x.id}:${x.at}:${x.enabled !== false}:${x.repeat}:${x.mode}`)
    .sort().join('|');
  if (sig === schedSig) return false;
  schedSig = sig;
  return true;
}
const TITLE = { addmap: 'Add / Upload Home Map', preview: 'Preview Your Map', cleaning: 'Cleaning In Progress', map: 'Map (LiDAR / SLAM)', pair: 'Connect Robot' };

let route = location.hash.slice(1) || 'dashboard';
let bootError = '';
addEventListener('hashchange', () => { route = location.hash.slice(1) || 'dashboard'; render(); });

function render(dataOnly = false) {
  if (!S.uid) return;
  if (dataOnly) {
    if (!(route === 'schedule' ? schedulesChanged() : LIVE.has(route))) return;
  } else if (route === 'schedule') {
    schedulesChanged();                     // prime, so the next push is a real diff
  }
  cancelAnim();
  const title = TITLE[route] || NAV.find((n) => n[0] === route)?.[2] || 'Dashboard';
  app$.className = '';
  app$.innerHTML = `<div class="shell">
    <nav class="side">
      <div class="brand"><span>🤖</span><span>AI VACUUM CLEANER</span></div>
      ${NAV.map(([k, i, t, c]) => `<a href="#${k}" class="${route === k ? 'on ' + c : ''}"><span>${i}</span><span>${t}</span></a>`).join('')}
      <div class="spacer"></div>
      <a href="#addmap" class="addmap"><span>＋</span><span>Add Map</span></a>
    </nav>
    <main class="main">
      <div class="top"><h2>${esc(title)}</h2>
        <div class="meta"><button id="mic" class="mic${listening() ? ' live' : ''}" title="${voiceOk ? 'Voice control: say forward, back, left, right, stop, start cleaning, go home' : 'Voice needs Chrome or Edge'}">🎙<span>${listening() ? 'Listening' : 'Voice'}</span></button><span id="clock"></span><span title="notifications">🔔</span><span title="${esc(S.email || '')}">👤</span></div></div>
      ${bootError ? `<div class="err" style="margin-bottom:14px">${esc(bootError)}
        <button class="btn ghost" id="signout" style="margin-left:10px;padding:4px 10px;font-size:12px">Sign out</button></div>` : ''}
      <div id="view"></div>
    </main></div>`;
  clock();
  const out = $('#signout');
  if (out) out.onclick = () => signOut(auth);
  $('#mic').onclick = toggleVoice;
  (SCREENS[route] || SCREENS.dashboard)($('#view'));
}

/* ------------------------------------------------------------------ voice */
// The toast lives outside #app so the 1.5 s telemetry repaints cannot wipe it.
const toast = document.body.appendChild(document.createElement('div'));
toast.className = 'toast';
let toastT;
function say(msg, kind = '') {
  toast.textContent = msg;
  toast.className = 'toast show ' + kind;
  clearTimeout(toastT);
  toastT = setTimeout(() => { toast.className = 'toast'; }, 2600);
}
const VOICE_RUN = {
  clean: async () => { const r = await startAuto(); location.hash = 'cleaning'; return r; },
  home: returnHome,
};
setVoiceHandlers(async (cmd, heard) => {
  say(`🎙 "${heard}" → ${cmd}`);
  const r = await (VOICE_RUN[cmd] || (() => manual(cmd)))();
  if (r && r.ok === false) say(`✗ ${cmd} not delivered (${r.reason || 'robot did not answer'})`, 'bad');
}, (state, text) => {
  const b = document.getElementById('mic');
  if (b) { b.classList.toggle('live', listening()); b.lastChild.textContent = listening() ? 'Listening' : 'Voice'; }
  if (state === 'on') say('🎙 Listening — say "forward", "left", "stop"…');
  if (state === 'error') say('✗ ' + text, 'bad');
  if (state === 'heard' && !parseCommand(text)) say(`🎙 "${text}" — not a command`, 'bad');
});

function clock() {
  const c = document.getElementById('clock');
  if (c) c.textContent = new Date().toLocaleTimeString([], { hour: '2-digit', minute: '2-digit' });
}
setInterval(clock, 1000);

/* ------------------------------------------------------------------- boot */
setOnData(() => render(true));
setOnError((msg) => { if (bootError !== msg) { bootError = msg; render(); } });

onAuthStateChanged(auth, async (user) => {
  stopListening();
  bootError = '';
  if (!user) { S.uid = null; return renderLogin(); }
  S.uid = user.uid;
  S.email = user.email;
  render();                       // show the app first — never block the UI on the backend
  try {
    await seed();
    listen();
    render();
  } catch (e) {
    bootError = e.message;
    render();
  }
});
