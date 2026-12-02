#pragma once
// Occupancy + coverage grid, and scan-to-map localisation. Pure C++ so
// `pio test` can exercise all of it off the robot.
//
// This is the job a ROS 2 stack splits between slam_toolbox and Nav2's costmap:
// build a map of the room from LiDAR returns while driving, and correct the
// dead-reckoned pose by matching each new scan against what is already mapped.
// Those packages want a Linux box and hundreds of megabytes. This is the same two
// jobs sized for an ESP32: one byte per 100 mm cell, 4.8 KB for an 8 x 6 m house.
//
// Odometry alone drifts without limit - these wheels are open-loop steppers with no
// encoders, so a slipped step is invisible. Matching the scan against the map pulls
// the pose back onto the walls the robot has already seen, which is what stops a
// coverage pattern from smearing into nonsense after a few minutes.

#include <stdint.h>
#include <string.h>
#include <math.h>

#ifndef GRID_PI
#define GRID_PI 3.14159265358979323846f
#endif

static const int16_t GRID_CELL_MM = 100;
static const int16_t GRID_W = 80;                      // 8 m across
static const int16_t GRID_H = 60;                      // 6 m deep
static const int32_t GRID_X0 = -(GRID_W / 2) * GRID_CELL_MM;   // dock sits at (0,0)
static const int32_t GRID_Y0 = -(GRID_H / 2) * GRID_CELL_MM;

enum : uint8_t {
  CELL_KNOWN    = 1 << 0,   // the LiDAR has seen through or into this cell
  CELL_OCCUPIED = 1 << 1,   // something returned from it
  CELL_CLEANED  = 1 << 2,   // the brush head has passed over it
};
// Bits 3-7: wall evidence, 0..31. A return adds HIT, a beam passing through takes
// MISS away, and CELL_OCCUPIED is simply "evidence >= OCC_AT". Without this a wall,
// once drawn, could never be erased: one bad scan mid-turn left a ghost wall in the
// middle of the room for the rest of the run, and the planner steered round it.
static const uint8_t EV_SHIFT = 3, EV_MAX = 31, EV_HIT = 6, EV_MISS = 1, EV_OCC_AT = 6;

class GridMap {
 public:
  uint8_t cell[GRID_W * GRID_H];

  GridMap() { clear(); }
  void clear() { memset(cell, 0, sizeof cell); }

  static bool inside(int ix, int iy) { return ix >= 0 && ix < GRID_W && iy >= 0 && iy < GRID_H; }
  static int ixOf(float xmm) { return (int)floorf((xmm - GRID_X0) / GRID_CELL_MM); }
  static int iyOf(float ymm) { return (int)floorf((ymm - GRID_Y0) / GRID_CELL_MM); }

  uint8_t get(int ix, int iy) const { return inside(ix, iy) ? cell[iy * GRID_W + ix] : 0; }
  uint8_t atMm(float xmm, float ymm) const { return get(ixOf(xmm), iyOf(ymm)); }

  bool occupiedAt(float xmm, float ymm) const { return atMm(xmm, ymm) & CELL_OCCUPIED; }
  bool knownAt(float xmm, float ymm) const { return atMm(xmm, ymm) & CELL_KNOWN; }

  // ------------------------------------------------------------------ building
  // Fold one revolution in at the given pose. Every cell the beam passes through is
  // floor; the cell it stops in is wall. A sector with no echo clears the space in
  // front of it out to `noEchoMm` only (0 = out to maxMm): "no echo" also means glass,
  // black furniture, or a bearing masked off as the robot's own body, and clearing
  // 8 m of floor along it drew open floor straight through the walls.
  //
  // Two passes: all the misses first, then all the hits, so a beam grazing a corner
  // cannot erase a wall cell another beam of the SAME scan has just hit.
  void integrate(float px, float py, float th, const uint16_t* sector, int n,
                 uint16_t maxMm, uint16_t noEchoMm = 0) {
    if (n <= 0) return;
    if (!noEchoMm) noEchoMm = maxMm;
    for (int pass = 0; pass < 2; pass++) {
      for (int i = 0; i < n; i++) {
        const float a = th + (i * 2.0f * GRID_PI) / n;
        const uint16_t mm = sector[i];
        const bool hit = mm > 0 && mm < maxMm;
        const float r = hit ? (float)mm : (float)noEchoMm;
        const float ex = px + cosf(a) * r, ey = py + sinf(a) * r;
        if (pass == 0) trace(px, py, ex, ey, hit);
        else if (hit) addEvidence(ixOf(ex), iyOf(ey), EV_HIT);
      }
    }
  }

  // The brush head sweeps a band, not a point. Anything known to be floor inside
  // that band counts as cleaned.
  void markCleaned(float px, float py, uint16_t widthMm) {
    const int r = widthMm / 2 / GRID_CELL_MM;
    const int cx = ixOf(px), cy = iyOf(py);
    for (int dy = -r; dy <= r; dy++) {
      for (int dx = -r; dx <= r; dx++) {
        if (dx * dx + dy * dy > r * r) continue;
        const int ix = cx + dx, iy = cy + dy;
        if (!inside(ix, iy)) continue;
        uint8_t& c = cell[iy * GRID_W + ix];
        if ((c & CELL_KNOWN) && !(c & CELL_OCCUPIED)) c |= CELL_CLEANED;
      }
    }
  }

  // ------------------------------------------------------------------ progress
  int freeCells() const { return count(CELL_KNOWN, CELL_OCCUPIED); }
  int cleanedCells() const { return count(CELL_KNOWN | CELL_CLEANED, CELL_OCCUPIED); }

  // Percentage of the floor found so far that has been driven over. Honest about
  // its own denominator: a room only half explored reports against what it knows.
  int coverage() const {
    const int f = freeCells();
    return f ? (int)((cleanedCells() * 100L) / f) : 0;
  }

  // -------------------------------------------------------------- navigation
  // Nearest mapped floor that has not been driven over yet, in mm. This is what
  // turns a blind back-and-forth into something that finishes a room: when a lane
  // run dead-ends, go to whatever is still dirty rather than giving up. `minMm`
  // skips cells the robot is practically standing on, which would otherwise be
  // picked as the goal over and over without ever moving.
  bool nearestUncleaned(float px, float py, float& gx, float& gy, float minMm = 250) const {
    long best = -1;
    int bx = 0, by = 0;
    const long minD2 = (long)minMm * (long)minMm;
    for (int iy = 0; iy < GRID_H; iy++) {
      for (int ix = 0; ix < GRID_W; ix++) {
        const uint8_t c = cell[iy * GRID_W + ix];
        if (!(c & CELL_KNOWN) || (c & CELL_OCCUPIED) || (c & CELL_CLEANED)) continue;
        const float cx = cellX(ix), cy = cellY(iy);
        const float dx = cx - px, dy = cy - py;
        const long d2 = (long)(dx * dx + dy * dy);
        if (d2 < minD2) continue;
        if (best < 0 || d2 < best) { best = d2; bx = ix; by = iy; }
      }
    }
    if (best < 0) return false;
    gx = cellX(bx);
    gy = cellY(by);
    return true;
  }

  static float cellX(int ix) { return GRID_X0 + (ix + 0.5f) * GRID_CELL_MM; }
  static float cellY(int iy) { return GRID_Y0 + (iy + 0.5f) * GRID_CELL_MM; }

  // ------------------------------------------------------------- localisation
  // How many of this scan's endpoints land on something already mapped as wall.
  int score(float px, float py, float th, const uint16_t* sector, int n, uint16_t maxMm) const {
    int hits = 0;
    for (int i = 0; i < n; i++) {
      const uint16_t mm = sector[i];
      if (!mm || mm >= maxMm) continue;
      const float a = th + (i * 2.0f * GRID_PI) / n;
      if (occupiedAt(px + cosf(a) * mm, py + sinf(a) * mm)) hits++;
    }
    return hits;
  }

  // Search a small window around the dead-reckoned pose for the pose that puts the
  // most of this scan onto known walls. Applies the correction only when it is
  // clearly better than doing nothing, so a sparse or wrong map cannot drag the
  // robot off a pose that odometry had right.
  //
  // Returns true and nudges px/py/th when a better fit was found.
  bool localise(float& px, float& py, float& th,
                const uint16_t* sector, int n, uint16_t maxMm,
                int minHits = 12, int margin = 3) const {
    const int base = score(px, py, th, sector, n, maxMm);
    int best = base;
    float bx = px, by = py, bth = th;
    for (int dxi = -1; dxi <= 1; dxi++) {
      for (int dyi = -1; dyi <= 1; dyi++) {
        for (int dti = -2; dti <= 2; dti++) {
          if (!dxi && !dyi && !dti) continue;
          const float cx = px + dxi * (float)GRID_CELL_MM;
          const float cy = py + dyi * (float)GRID_CELL_MM;
          const float cth = th + dti * (2.0f * GRID_PI / 180.0f);   // 2 degree steps
          const int sc = score(cx, cy, cth, sector, n, maxMm);
          if (sc > best) { best = sc; bx = cx; by = cy; bth = cth; }
        }
      }
    }
    if (best < minHits || best < base + margin) return false;
    px = bx; py = by; th = bth;
    return true;
  }

  // Same search, but the per-sector unit vectors are built once instead of once per
  // candidate pose. Scoring 45 candidates naively costs 45 x n sin/cos calls inside
  // a 50 ms loop that also has to serve HTTP; rotating a precomputed vector costs 2.
  static const int LOC_MAX_N = 128;
  bool localiseFast(float& px, float& py, float& th,
                    const uint16_t* sector, int n, uint16_t maxMm,
                    int minHits = 12, int margin = 3) const {
    if (n <= 0 || n > LOC_MAX_N) return false;
    float cs[LOC_MAX_N], sn[LOC_MAX_N];
    for (int i = 0; i < n; i++) {
      const float a = (i * 2.0f * GRID_PI) / n;
      cs[i] = cosf(a); sn[i] = sinf(a);
    }
    const int base = rotScore(px, py, cosf(th), sinf(th), sector, n, maxMm, cs, sn);
    int best = base;
    float bx = px, by = py, bth = th;
    for (int dxi = -1; dxi <= 1; dxi++) {
      for (int dyi = -1; dyi <= 1; dyi++) {
        for (int dti = -2; dti <= 2; dti++) {
          if (!dxi && !dyi && !dti) continue;
          const float cx = px + dxi * (float)GRID_CELL_MM;
          const float cy = py + dyi * (float)GRID_CELL_MM;
          const float cth = th + dti * (2.0f * GRID_PI / 180.0f);
          const int sc = rotScore(cx, cy, cosf(cth), sinf(cth), sector, n, maxMm, cs, sn);
          if (sc > best) { best = sc; bx = cx; by = cy; bth = cth; }
        }
      }
    }
    if (best < minHits || best < base + margin) return false;
    px = bx; py = by; th = bth;
    return true;
  }

 private:
  // cos(th + phi) = cos th cos phi - sin th sin phi, and likewise for sin.
  int rotScore(float px, float py, float cth, float sth,
               const uint16_t* sector, int n, uint16_t maxMm,
               const float* cs, const float* sn) const {
    int hits = 0;
    for (int i = 0; i < n; i++) {
      const uint16_t mm = sector[i];
      if (!mm || mm >= maxMm) continue;
      const float dx = cs[i] * cth - sn[i] * sth;
      const float dy = sn[i] * cth + cs[i] * sth;
      if (occupiedAt(px + dx * mm, py + dy * mm)) hits++;
    }
    return hits;
  }

  int count(uint8_t want, uint8_t reject) const {
    int n = 0;
    for (int i = 0; i < GRID_W * GRID_H; i++) {
      const uint8_t c = cell[i];
      if ((c & want) == want && !(c & reject)) n++;
    }
    return n;
  }

  // +delta = evidence of a wall, -delta = a beam saw through it. Keeps CELL_OCCUPIED
  // in step, so everything else reads the map exactly as before.
  void addEvidence(int ix, int iy, int delta) {
    if (!inside(ix, iy)) return;
    uint8_t& c = cell[iy * GRID_W + ix];
    int ev = (c >> EV_SHIFT) + delta;
    ev = ev < 0 ? 0 : ev > EV_MAX ? EV_MAX : ev;
    c = (uint8_t)((c & (CELL_KNOWN | CELL_CLEANED)) | CELL_KNOWN | (ev << EV_SHIFT) |
                  (ev >= EV_OCC_AT ? CELL_OCCUPIED : 0));
  }

  // Bresenham in cell space: free along the line. The far end is left to the caller
  // (a hit there is evidence of a wall, added in integrate's second pass).
  void trace(float x0mm, float y0mm, float x1mm, float y1mm, bool hit) {
    int x0 = ixOf(x0mm), y0 = iyOf(y0mm);
    const int x1 = ixOf(x1mm), y1 = iyOf(y1mm);
    const int dx = abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
    const int dy = -abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
    int err = dx + dy;
    for (int guard = 0; guard < GRID_W + GRID_H; guard++) {
      if (x0 == x1 && y0 == y1) break;
      addEvidence(x0, y0, -EV_MISS);
      const int e2 = 2 * err;
      if (e2 >= dy) { err += dy; x0 += sx; }
      if (e2 <= dx) { err += dx; y0 += sy; }
    }
    if (!hit) addEvidence(x1, y1, -EV_MISS);
  }
};
