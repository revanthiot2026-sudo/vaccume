#pragma once
// YDLIDAR X2 packet parser. Pure C++ so `pio test -e native` can exercise it off-board.
//
// Frame layout (little-endian):
//   PH  0xAA 0x55   header. PH is the 16-bit value 0x55AA and every field here is
//                     little-endian, so the LOW byte 0xAA arrives first. Syncing on
//                     0x55,0xAA instead reads a real X2 stream as pure noise: not one
//                     frame in 1.17 M bytes, with packets AND bad both stuck at 0.
//   CT  1 byte      packet type: bit0 = 1 -> zero/start packet
//   LSN 1 byte      number of sample points in this packet
//   FSA 2 bytes     start angle, degrees = (FSA >> 1) / 64
//   LSA 2 bytes     end angle,   degrees = (LSA >> 1) / 64
//   CS  2 bytes     checksum: XOR of every other 16-bit word in the frame
//   Si  2 bytes ea. distance in mm = raw / 4
//
// Angles between FSA and LSA are linearly interpolated across the LSN samples.

#include <stdint.h>
#include <string.h>

static const int LIDAR_SECTORS = 72;          // 5 degrees per sector
static const uint16_t LIDAR_NO_ECHO = 0;

class YDLidar {
 public:
  uint16_t sector[LIDAR_SECTORS];             // nearest return per sector, mm (0 = no echo)
  uint32_t packets = 0, bad = 0, revs = 0;
  // Returns closer than this are the robot's own body (the mounting posts sit at
  // ~40 mm) and must not count as obstacles.
  uint16_t minRange = 20;
  // Where the robot's nose sits in the LiDAR's own frame. Every query below is
  // relative to the nose, so remounting the sensor -- or reversing which end of the
  // chassis leads, which is the same thing to the sensor -- is one number here
  // instead of a sign change scattered through the planner. Must be a multiple of 5.
  int16_t frontDeg = 0;
  // The X2 reports angles increasing CLOCKWISE seen from above (YDLIDAR's own SDK
  // inverts them for ROS). Everything here - sectors, the planner's "left", the map -
  // is counter-clockwise, so the firmware sets this and angles are mirrored as they
  // arrive. Left at false, the scan is a mirror image: obstacles on the left read as
  // right, and every turn rotates the map the wrong way, doubling every wall.
  bool clockwise = false;

  // Sectors that look out at the robot's own body. A LiDAR bolted to a chassis sees
  // parts of that chassis - here the dust canister sitting behind it - at a fixed
  // bearing and a fixed range on every single revolution. Left in, that is a
  // permanent obstacle the planner steers around and can never escape, and a wall
  // the map draws through the middle of the room. minRange only hides what is nearer
  // than the mounting posts.
  // Per sector, a range cutoff rather than a yes/no: returns at or inside it are the
  // body (here the vacuum motor sitting behind the LiDAR) and are dropped, anything
  // further out on the same bearing - past the edge of the motor - is still a real
  // obstacle. Blanking the whole bearing made a blind wedge behind the robot.
  uint16_t maskMm[LIDAR_SECTORS] = {0};        // 0 = not masked
  static const uint16_t MASK_MARGIN_MM = 60;   // vibration / beam-width slack past the body

  YDLidar() { clear(); }

  // Sector k in the ROBOT's frame: k * 5 degrees counter-clockwise from the nose.
  // `sector` is in the sensor's own frame; this folds frontDeg in, so the map, the
  // app and the planner all agree on where the nose is.
  uint16_t robotSector(int k) const {
    return sector[(((k + frontDeg / 5) % LIDAR_SECTORS) + LIDAR_SECTORS) % LIDAR_SECTORS];
  }
  void robotScan(uint16_t* out) const {
    for (int k = 0; k < LIDAR_SECTORS; k++) out[k] = robotSector(k);
  }

  void clearMask() { memset(maskMm, 0, sizeof maskMm); }
  int maskedCount() const {
    int n = 0;
    for (int i = 0; i < LIDAR_SECTORS; i++) if (maskMm[i]) n++;
    return n;
  }

  // --- learning the mask ---------------------------------------------------
  // Call beginMask(), let a few seconds of revolutions go by, then endMask(). The
  // robot's own body is the thing that returns a SHORT range in the SAME sector on
  // every revolution without that range ever moving. Real obstacles come and go, and
  // their range changes as the robot does. Spin the robot in place while learning
  // (the firmware does): the chassis turns WITH the sensor and stays put in its frame,
  // the room sweeps past, so even a wall it was parked beside cannot pass as body.
  void beginMask() {
    calRevs_ = 0;
    for (int i = 0; i < LIDAR_SECTORS; i++) { calSeen_[i] = 0; calMin_[i] = 0xFFFF; calMax_[i] = 0; }
    calibrating_ = true;
  }

  // Returns how many sectors were masked. `maxMm` is how far out the robot's own
  // body can possibly be; `spread` how much the range may wander and still count as
  // fixed; `pct` how many revolutions it has to appear in.
  int endMask(uint16_t maxMm = 350, uint16_t spread = 40, uint8_t pct = 80) {
    calibrating_ = false;
    if (calRevs_ < 5) return -1;                       // not enough to judge
    int n = 0;
    for (int i = 0; i < LIDAR_SECTORS; i++) {
      if ((uint32_t)calSeen_[i] * 100 < (uint32_t)calRevs_ * pct) continue;  // intermittent
      if (calMax_[i] > maxMm) continue;                                      // too far away
      if (calMax_[i] - calMin_[i] > spread) continue;                        // it moves
      maskMm[i] = calMax_[i] + MASK_MARGIN_MM;
      n++;
    }
    return n;
  }
  uint16_t calRevs() const { return calRevs_; }
  void clear() {
    for (int i = 0; i < LIDAR_SECTORS; i++) sector[i] = acc_[i] = LIDAR_NO_ECHO;
  }

  // Feed one received byte. Returns true when a full valid packet was consumed.
  bool feed(uint8_t b) {
    if (n_ == 0) { if (b != 0xAA) return false; buf_[n_++] = b; return false; }
    if (n_ == 1) { if (b != 0x55) { n_ = 0; return feed(b); } buf_[n_++] = b; return false; }

    buf_[n_++] = b;
    if (n_ < 10) return false;                       // header not complete yet

    const uint8_t lsn = buf_[3];
    const size_t need = 10 + (size_t)lsn * 2;
    if (need > sizeof(buf_)) { n_ = 0; bad++; return false; }
    if (n_ < need) return false;

    const bool ok = parse(need);
    n_ = 0;
    if (ok) packets++; else bad++;
    return ok;
  }

  // Bearing of the widest run of sectors that are all clear of `clearMm`, searched
  // over the forward half only (never plan an escape straight backwards into a wall
  // the LiDAR cannot see well). Returns the run's range; sets deg to its centre.
  uint16_t bestGap(uint16_t clearMm, float* deg) const {
    int bestLen = 0, bestMid = 0;
    uint16_t bestMin = 0;
    int len = 0, minMm = 0;
    // -90..+90 degrees, i.e. 36 sectors centred on straight ahead.
    for (int k = -18; k <= 18; k++) {
      const int i = (((k + frontDeg / 5) % LIDAR_SECTORS) + LIDAR_SECTORS) % LIDAR_SECTORS;
      const uint16_t v = sector[i];
      const bool clear = (v == LIDAR_NO_ECHO) || v >= clearMm;
      if (clear) {
        if (!len) minMm = v ? v : 8000;
        else if (v && v < minMm) minMm = v;
        len++;
        if (len > bestLen) { bestLen = len; bestMid = k - len / 2; bestMin = minMm; }
      } else {
        len = 0;
      }
    }
    if (deg) *deg = bestLen ? bestMid * 5.0f : 0.0f;
    return bestLen ? (bestMin ? bestMin : 8000) : 0;
  }

  // How many 5-degree sectors across a forward arc are returning closer than `mm`.
  // This is the difference between something the robot can steer past and something
  // it has to back away from: a chair leg blocks one or two sectors, a wall or a
  // sofa blocks the lot, and no amount of leaning gets you round the second kind.
  int blockedCount(int half_deg, uint16_t mm) const {
    int n = 0;
    for (int d = -half_deg; d <= half_deg; d += 5) {
      const int i = (((d + frontDeg) % 360) + 360) % 360 / 5;
      const uint16_t v = sector[i];
      if (v != LIDAR_NO_ECHO && v < mm) n++;
    }
    return n;
  }

  // Nearest obstacle within +/- half_deg of `centre_deg` (0 = straight ahead).
  uint16_t nearest(int centre_deg, int half_deg) const {
    uint16_t best = 0;
    for (int d = centre_deg - half_deg; d <= centre_deg + half_deg; d += 5) {
      int i = (((d + frontDeg) % 360) + 360) % 360 / 5;
      uint16_t v = sector[i];
      if (v != LIDAR_NO_ECHO && (best == 0 || v < best)) best = v;
    }
    return best;
  }

 private:
  uint8_t buf_[10 + 160 * 2];
  size_t n_ = 0;
  // Returns from the revolution in progress. At the next start-of-revolution packet
  // this becomes `sector` and is cleared, so anything that moved away is forgotten
  // within two revolutions instead of haunting the map forever.
  uint16_t acc_[LIDAR_SECTORS];
  // Mask calibration, only touched between beginMask() and endMask().
  bool calibrating_ = false;
  uint16_t calRevs_ = 0;
  uint16_t calSeen_[LIDAR_SECTORS], calMin_[LIDAR_SECTORS], calMax_[LIDAR_SECTORS];

  static uint16_t rd16(const uint8_t* p) { return (uint16_t)p[0] | ((uint16_t)p[1] << 8); }

  bool parse(size_t len) {
    const uint8_t lsn = buf_[3];
    const uint16_t cs_expect = rd16(&buf_[8]);

    // Checksum: XOR of all 16-bit words with the CS field itself replaced by PH.
    uint16_t cs = 0;
    cs ^= rd16(&buf_[0]);                 // PH
    cs ^= rd16(&buf_[2]);                 // CT | LSN
    cs ^= rd16(&buf_[4]);                 // FSA
    for (size_t i = 0; i < lsn; i++) cs ^= rd16(&buf_[10 + i * 2]);
    cs ^= rd16(&buf_[6]);                 // LSA
    if (cs != cs_expect) return false;

    if (buf_[2] & 0x01) {                 // CT bit0: first packet of a new revolution
      memcpy(sector, acc_, sizeof sector);
      if (calibrating_) {
        calRevs_++;
        for (int i = 0; i < LIDAR_SECTORS; i++) {
          const uint16_t v = sector[i];
          if (!v) continue;
          calSeen_[i]++;
          if (v < calMin_[i]) calMin_[i] = v;
          if (v > calMax_[i]) calMax_[i] = v;
        }
      }
      for (int i = 0; i < LIDAR_SECTORS; i++) acc_[i] = LIDAR_NO_ECHO;
      revs++;
    }
    if (lsn == 0) return true;            // start packet carries no samples

    const float fsa = (rd16(&buf_[4]) >> 1) / 64.0f;
    float lsa = (rd16(&buf_[6]) >> 1) / 64.0f;
    if (lsa < fsa) lsa += 360.0f;         // wrapped past zero
    const float dstep = (lsn > 1) ? (lsa - fsa) / (lsn - 1) : 0.0f;

    for (size_t i = 0; i < lsn; i++) {
      const uint16_t raw = rd16(&buf_[10 + i * 2]);
      if (raw == 0) continue;             // no echo on this beam
      const uint16_t mm = raw / 4;
      if (mm < minRange || mm > 8000) continue;   // own body, or beyond the X2's range
      float a = fsa + dstep * i;
      while (a >= 360.0f) a -= 360.0f;
      while (a < 0.0f) a += 360.0f;
      if (clockwise && a > 0.0f) a = 360.0f - a;  // mirror into counter-clockwise
      const int s = (int)(a / 5.0f) % LIDAR_SECTORS;
      if (mm <= maskMm[s]) continue;      // the robot's own body: never an obstacle
      // Nearest wins, in both the live map and the revolution being collected.
      if (sector[s] == LIDAR_NO_ECHO || mm < sector[s]) sector[s] = mm;
      if (acc_[s] == LIDAR_NO_ECHO || mm < acc_[s]) acc_[s] = mm;
    }
    return true;
  }
};
