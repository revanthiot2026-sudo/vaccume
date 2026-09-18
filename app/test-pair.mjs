// Pairing + robot auth check. Needs `npm start` and `npm run mock` running.
//   npm run test:pair
import assert from 'node:assert/strict';

const APP = 'http://127.0.0.1:3000';
const MOCK = 'http://127.0.0.1:8080';
const post = (path, body, headers = {}) => fetch(APP + path, {
  method: 'POST', headers: { 'content-type': 'application/json', ...headers }, body: JSON.stringify(body),
}).then((r) => r.json());
const get = (path, headers = {}) => fetch(APP + path, { headers }).then((r) => r.json());

// 1. Unknown machine ID -> not found (hint points at the mock, which reports a different ID)
let r = await post('/api/robot/pair', { id: 'VAC-NOPE00', key: 'x', url: MOCK });
assert.equal(r.ok, false);
assert.equal(r.notFound, true, 'wrong ID must read as "not found", not "wrong password"');

// 2. Right ID, wrong password -> auth failure
r = await post('/api/robot/pair', { id: 'VAC-MOCK01', key: 'wrong', url: MOCK });
assert.equal(r.ok, false);
assert.equal(r.auth, true, 'wrong password must be reported as such');

// 3. Right ID (any case, stray spaces) + right password -> paired, with telemetry
r = await post('/api/robot/pair', { id: '  vac-mock01 ', key: 'mockpass123', url: '127.0.0.1:8080' });
assert.equal(r.ok, true, r.reason);
assert.equal(r.id, 'VAC-MOCK01');
assert.equal(r.url, MOCK);
assert.ok(r.state && typeof r.state.status === 'string');

const H = { 'x-robot-url': MOCK, 'x-robot-id': 'VAC-MOCK01', 'x-robot-key': 'mockpass123' };

// 4. Paired calls work: telemetry, command, tuning
assert.equal((await get('/api/robot/state', H)).ok, true);
r = await post('/api/robot', { cmd: 'manual:stop' }, H);
assert.equal(r.ok, true);
assert.equal(r.status, 'IDLE');
assert.equal((await get('/api/robot/set?k=cruise&v=900', H)).ok, true);

// 5. No pairing -> refused before touching the robot; wrong key -> robot refuses
assert.equal((await get('/api/robot/state')).ok, false);
r = await get('/api/robot/state', { ...H, 'x-robot-key': 'stolen?' });
assert.equal(r.ok, false);
assert.equal(r.auth, true);

// 6. The robot itself rejects anything without the login, but /info stays public
assert.equal((await fetch(MOCK + '/cmd?c=start')).status, 401);
assert.equal((await fetch(MOCK + '/info').then((x) => x.json())).id, 'VAC-MOCK01');

console.log('pairing + robot auth ok');
