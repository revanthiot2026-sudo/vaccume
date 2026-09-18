// World-frame LiDAR accumulation. Pure maths, no DOM — app/test.js exercises it.
//
// The firmware only ever reports the LAST revolution: 72 sectors of 5 degrees,
// millimetres, relative to the robot's nose. Drawn on its own that is a thin
// 72-point outline that erases itself every spin. Replaying each revolution into
// a world-frame grid instead means driving through a room leaves the room behind:
// walls, furniture legs, the lot.

export const CELL_MM = 40;        // grid the cloud is quantised to (~ a chair leg)
export const MAX_CELLS = 8000;    // oldest cells fall off the end; ~13 m^2 of detail

// Robot pose in mm, recovered from the normalised x/y the firmware reports.
// Mirrors src/main.cpp: nx = 0.5 + poseX/houseW, ny = 0.97 - poseY/houseH.
export const poseMm = (x, y, houseW = 8000, houseH = 6000) =>
  [(x - 0.5) * houseW, (0.97 - y) * houseH];

// One revolution -> [x_mm, y_mm, range_mm] in the world frame.
// Sector i looks (i * 360/sectors) degrees CCW from the nose; the planner adds
// exactly that to the pose heading (planner.h, PH_ESCAPE), so this matches.
export function scanPoints(scan, px, py, headingDeg) {
  const th = (headingDeg * Math.PI) / 180;
  const out = [];
  for (let i = 0; i < scan.length; i++) {
    const mm = scan[i];
    if (!mm) continue;                              // no echo in this sector
    const a = th + (i * 2 * Math.PI) / scan.length;
    out.push([px + Math.cos(a) * mm, py + Math.sin(a) * mm, mm]);
  }
  return out;
}

// Fold a revolution into `cloud` (a Map). Re-seeing a cell bumps its hit count and
// moves it to the young end, so the eviction below drops stale cells, not walls
// the robot keeps confirming.
export function addScan(cloud, scan, px, py, headingDeg, now = Date.now()) {
  let fresh = 0;
  for (const [x, y, mm] of scanPoints(scan, px, py, headingDeg)) {
    const k = `${Math.round(x / CELL_MM)},${Math.round(y / CELL_MM)}`;
    const was = cloud.get(k);
    if (was) cloud.delete(k); else fresh++;
    cloud.set(k, { x, y, mm, n: (was ? was.n : 0) + 1, t: now });
  }
  while (cloud.size > MAX_CELLS) cloud.delete(cloud.keys().next().value);
  return fresh;
}

// Square world window covering the cloud and the robot, so the drawing scale is
// uniform: a round room has to look round, whatever shape the canvas is.
export function bounds(cloud, px = 0, py = 0, pad = 500) {
  let x0 = px, x1 = px, y0 = py, y1 = py;
  for (const c of cloud.values()) {
    if (c.x < x0) x0 = c.x; if (c.x > x1) x1 = c.x;
    if (c.y < y0) y0 = c.y; if (c.y > y1) y1 = c.y;
  }
  const side = Math.max(x1 - x0, y1 - y0, 1000) + pad * 2;
  const cx = (x0 + x1) / 2, cy = (y0 + y1) / 2;
  return { x0: cx - side / 2, y0: cy - side / 2, side };
}

// Floor area the scan has actually touched, m^2.
export const mappedArea = (cloud) => (cloud.size * CELL_MM * CELL_MM) / 1e6;

// Nearest return and its bearing relative to the nose, for the "what is in my way"
// readout. Returns null when the revolution came back empty.
export function nearest(scan) {
  let mm = 0, i = -1;
  for (let k = 0; k < scan.length; k++) if (scan[k] && (!mm || scan[k] < mm)) { mm = scan[k]; i = k; }
  if (i < 0) return null;
  let deg = (i * 360) / scan.length;
  if (deg > 180) deg -= 360;                        // -180..180, 0 = straight ahead
  return { mm, deg };
}

// Ray-cast one revolution against a world-fixed room: axis-aligned walls plus round
// objects, all in mm. Used by the mock ESP32 and by the app's no-hardware fallback,
// so what you see without a robot is the shape of what you see with one.
// The room must stay put in the world frame — a room drawn relative to the robot
// smears into a blur the moment it drives, which is the opposite of the point.
export function castRoom(px, py, headingDeg, room, objects = [], sectors = 72, maxMm = 8000) {
  const th = (headingDeg * Math.PI) / 180;
  const out = [];
  for (let i = 0; i < sectors; i++) {
    const a = th + (i * 2 * Math.PI) / sectors, c = Math.cos(a), s = Math.sin(a);
    let d = maxMm;
    for (const [n, edge, from] of [[c, room.x0, px], [c, room.x1, px], [s, room.y0, py], [s, room.y1, py]]) {
      if (Math.abs(n) < 1e-9) continue;
      const t = (edge - from) / n;
      if (t > 0 && t < d) d = t;
    }
    for (const o of objects) {
      const ex = o.x - px, ey = o.y - py, along = ex * c + ey * s;
      if (along <= 0) continue;
      const perp = Math.abs(ex * s - ey * c);
      if (perp < o.r) d = Math.min(d, along - Math.sqrt(o.r * o.r - perp * perp));
    }
    out.push(d < 20 || d >= maxMm ? 0 : Math.round(d));
  }
  return out;
}
