import assert from 'node:assert/strict';
import { priorityScore, priorityLabel, sortByPriority } from './public/priority.js';

const kitchen = { dirtLevel: 85, predictedDirt: 88, lifestyleUsage: 95, hoursSinceClean: 24 };
const bedroom = { dirtLevel: 30, predictedDirt: 35, lifestyleUsage: 40, hoursSinceClean: 24 };

assert.equal(priorityScore(kitchen), 89);
assert.equal(priorityScore(bedroom), 41);
assert.ok(priorityScore(kitchen) > priorityScore(bedroom), 'dirtier + busier room must rank higher');

// bounds
assert.equal(priorityScore({}), 10);                       // recency defaults to a full day
assert.equal(priorityScore({ dirtLevel: 100, predictedDirt: 100, lifestyleUsage: 100, hoursSinceClean: 99 }), 100);
assert.equal(priorityScore({ dirtLevel: -50, hoursSinceClean: -5 }), 0);
assert.equal(priorityScore({ dirtLevel: 'nope' }), 10);    // junk input is not NaN

// a room cleaned minutes ago loses the recency slice
assert.ok(priorityScore({ ...kitchen, hoursSinceClean: 0 }) < priorityScore(kitchen));

assert.equal(priorityLabel(70), 'HIGH');
assert.equal(priorityLabel(69), 'MEDIUM');
assert.equal(priorityLabel(45), 'MEDIUM');
assert.equal(priorityLabel(44), 'LOW');

assert.deepEqual(sortByPriority([bedroom, kitchen]).map((r) => r.score), [89, 41]);

console.log('priority scoring ok');

/* ------------------------------------------------------- LiDAR room mapping */
import { addScan, bounds, castRoom, mappedArea, nearest, poseMm, scanPoints, CELL_MM, MAX_CELLS } from './public/lidarmap.js';

// Pose recovery must invert the firmware's own normalisation (src/main.cpp handleState).
assert.deepEqual(poseMm(0.5, 0.97, 8000, 6000), [0, 0]);              // dock is the origin
assert.deepEqual(poseMm(1.0, 0.97, 8000, 6000), [4000, 0]);
assert.deepEqual(poseMm(0.5, 0.47, 8000, 6000).map(Math.round), [0, 3000]);   // +Y is "up" the map

// Sector 0 is straight ahead, and bearings rotate with the robot, not against it.
const ahead = scanPoints([1000], 0, 0, 0);
assert.deepEqual(ahead[0].map(Math.round), [1000, 0, 1000]);
assert.deepEqual(scanPoints([1000], 0, 0, 90)[0].map(Math.round), [0, 1000, 1000]);
assert.deepEqual(scanPoints([0, 1000], 0, 0, 0)[0].map(Math.round), [-1000, 0, 1000]); // 2 sectors => sector 1 is 180 deg
assert.equal(scanPoints([0, 0, 0], 0, 0, 0).length, 0, 'no echo must not become a point at the robot');

// The whole point of the feature: two revolutions from two places keep both rooms' worth.
const cloud = new Map();
const wall = Array.from({ length: 72 }, () => 2000);
addScan(cloud, wall, 0, 0, 0);
const afterFirst = cloud.size;
assert.ok(afterFirst > 40, 'a full sweep should land dozens of cells, got ' + afterFirst);
addScan(cloud, wall, 5000, 0, 0);
assert.ok(cloud.size > afterFirst, 'driving somewhere new must add to the map, not replace it');

// Re-seeing a cell counts it, never duplicates it.
const one = new Map();
addScan(one, [1000], 0, 0, 0);
addScan(one, [1000], 0, 0, 0);
assert.equal(one.size, 1);
assert.equal([...one.values()][0].n, 2);

// Cells inside one grid square merge; a cell apart stays apart.
const grid = new Map();
addScan(grid, [1000], 0, 0, 0);
addScan(grid, [1000 + CELL_MM / 4], 0, 0, 0);
assert.equal(grid.size, 1, 'sub-cell jitter must not inflate the map');
addScan(grid, [1000 + CELL_MM * 2], 0, 0, 0);
assert.equal(grid.size, 2);

// Bounded memory: a robot left running overnight must not grow the cloud forever.
const big = new Map();
for (let i = 0; i < MAX_CELLS + 500; i++) big.set('k' + i, { x: i * 1000, y: 0, mm: 100, n: 1, t: 0 });
addScan(big, [1000], 0, 0, 0);
assert.ok(big.size <= MAX_CELLS, 'cloud must stay capped, got ' + big.size);

// Square window, so a round room is drawn round on any canvas.
const b = bounds(new Map([['a', { x: 0, y: 0 }], ['b', { x: 3000, y: 100 }]]), 0, 0);
assert.ok(b.side >= 3000 && b.x0 <= 0 && b.y0 <= 0);
assert.equal(+mappedArea(new Map([['a', {}], ['b', {}]])).toFixed(4), +((2 * CELL_MM ** 2) / 1e6).toFixed(4));

// Nearest return, reported the way a person reads it: + is left, - is right.
assert.deepEqual(nearest([900, 400, 0, 0]), { mm: 400, deg: 90 });
assert.deepEqual(nearest([900, 0, 0, 400]), { mm: 400, deg: -90 });
assert.equal(nearest([0, 0, 0]), null);

// Ray-cast: a robot in the middle of a 2x2 m box sees 1 m of wall on every axis.
const box = { x0: -1000, x1: 1000, y0: -1000, y1: 1000 };
const walls = castRoom(0, 0, 0, box, [], 4);
assert.deepEqual(walls, [1000, 1000, 1000, 1000]);
// Off-centre, the near wall is nearer and the far wall further, by the same amount.
assert.deepEqual(castRoom(400, 0, 0, box, [], 4), [600, 1000, 1400, 1000]);
// Turning the robot turns what each sector sees, it does not move the room.
assert.deepEqual(castRoom(400, 0, 90, box, [], 4), [1000, 1400, 1000, 600]);
// An object in the way shortens that bearing and nothing else.
const withObj = castRoom(0, 0, 0, box, [{ x: 500, y: 0, r: 100 }], 4);
assert.equal(withObj[0], 400, 'object surface, not its centre');
assert.deepEqual(withObj.slice(1), [1000, 1000, 1000]);
// An object behind the robot is not reported in front of it.
assert.equal(castRoom(0, 0, 0, box, [{ x: -500, y: 0, r: 100 }], 4)[0], 1000);

// The room the cast describes must survive being driven through: same walls found
// from three different spots, which is exactly what the app's room map relies on.
const room = new Map();
for (const [px, py] of [[0, 0], [600, 300], [-600, -400]]) addScan(room, castRoom(px, py, 0, box), px, py, 0);
const rx = [...room.values()].map((c) => c.x), ry = [...room.values()].map((c) => c.y);
assert.ok(Math.min(...rx) < -940 && Math.max(...rx) > 940, 'walls land on the walls, x');
assert.ok(Math.min(...ry) < -940 && Math.max(...ry) > 940, 'walls land on the walls, y');
assert.ok(Math.max(...rx) <= 1001 && Math.min(...rx) >= -1001, 'and nothing outside them');

console.log('lidar room mapping ok');

/* ------------------------------------------------- schedule -> robot slot */
import { schedToSlot, byTimeOfDay, SLOTS } from './public/schedule.js';

const at = (h, m, day = 17) => new Date(2026, 8, day, h, m).getTime();   // 17 Sep 2026 = Thursday

// The firmware stores hour+minute+weekday mask, never a date, so 16:50 has to
// survive as exactly 16:50 or the robot silently never fires.
assert.deepEqual(schedToSlot({ at: at(16, 50), repeat: 'Daily' }), { en: 1, h: 16, m: 50, d: 0, o: 0 });
assert.deepEqual(schedToSlot({ at: at(0, 5), repeat: 'Daily' }), { en: 1, h: 0, m: 5, d: 0, o: 0 });
assert.deepEqual(schedToSlot({ at: at(23, 59), repeat: 'Daily' }), { en: 1, h: 23, m: 59, d: 0, o: 0 });

// d = 0 means every day; Weekly sets the bit for that weekday (bit0 = Sunday).
assert.equal(schedToSlot({ at: at(16, 50), repeat: 'Weekly' }).d, 1 << 4);   // Thursday
assert.equal(schedToSlot({ at: at(16, 50), repeat: 'Weekly', }).o, 0);
assert.equal(schedToSlot({ at: at(16, 50), repeat: 'Once' }).o, 1);

// A paused schedule must disarm the slot, not just grey out in the UI.
assert.equal(schedToSlot({ at: at(16, 50), repeat: 'Daily', enabled: false }).en, 0);
assert.equal(schedToSlot({ at: at(16, 50), repeat: 'Daily', enabled: true }).en, 1);

// Which six reach the robot must not depend on the order Firestore returns docs in.
const mixed = [at(16, 51), at(11, 21), at(17, 20), at(13, 33), at(16, 22), at(11, 39), at(15, 42)]
  .map((t, i) => ({ id: 's' + i, at: t, repeat: 'Daily' }));
const order = byTimeOfDay(mixed).map((s) => new Date(s.at).getHours() * 60 + new Date(s.at).getMinutes());
assert.deepEqual(order, [...order].sort((a, b) => a - b), 'sorted by time of day');
assert.equal(byTimeOfDay(mixed).length, mixed.length, 'sorting must not drop any');
assert.deepEqual(mixed.map((s) => s.id), ['s0','s1','s2','s3','s4','s5','s6'], 'and must not mutate the input');

// Seven schedules, six slots: the one that falls off has to be the latest, every
// time. Before this it was whichever Firestore happened to return seventh.
const dropped = byTimeOfDay(mixed).slice(SLOTS);
assert.equal(dropped.length, 1);
assert.equal(new Date(dropped[0].at).getHours(), 17, 'the 17:20 is the overflow');

console.log('schedule slot conversion ok');

/* ------------------------------------------------------------ voice commands */
import { parseCommand } from './public/voice.js';
for (const [said, want] of [
  ['forward', 'forward'], ['Go forward', 'forward'], ['go', 'forward'], ['move ahead', 'forward'],
  ['back', 'backward'], ['go backwards', 'backward'], ['reverse', 'backward'],
  ['turn left', 'left'], ['Right!', 'right'],
  ['stop', 'stop'], ['please stop now', 'stop'],
  ['start cleaning', 'clean'], ['stop cleaning', 'stop'],
  ['go home', 'home'], ['go back home', 'home'], ['return to dock', 'home'],
  ['hello there', null], ['', null],
]) assert.equal(parseCommand(said), want, `"${said}"`);
console.log('voice commands ok');
