// Off-board check for the YDLIDAR X2 packet parser:  pio test -e native
#include <unity.h>
#include <vector>
#include "ydlidar.h"

static void push16(std::vector<uint8_t>& v, uint16_t x) {
  v.push_back(x & 0xFF);
  v.push_back(x >> 8);
}

// Build a well-formed frame with a correct checksum.
static std::vector<uint8_t> frame(float fsaDeg, float lsaDeg, const std::vector<uint16_t>& mm, uint8_t ct = 0x00) {
  const uint16_t fsa = (uint16_t)(fsaDeg * 64) << 1;
  const uint16_t lsa = (uint16_t)(lsaDeg * 64) << 1;
  std::vector<uint8_t> f;
  push16(f, 0x55AA);                          // PH 0x55AA -> 0xAA then 0x55 on the wire
  f.push_back(ct);                            // CT (bit0 = start of revolution)
  f.push_back((uint8_t)mm.size());            // LSN
  push16(f, fsa);
  push16(f, lsa);
  push16(f, 0);                               // CS placeholder
  for (uint16_t d : mm) push16(f, d * 4);     // raw = mm * 4

  uint16_t cs = 0;
  cs ^= (uint16_t)(f[0] | (f[1] << 8));
  cs ^= (uint16_t)(f[2] | (f[3] << 8));
  cs ^= fsa;
  for (size_t i = 0; i < mm.size(); i++) cs ^= (uint16_t)(f[10 + i * 2] | (f[11 + i * 2] << 8));
  cs ^= lsa;
  f[8] = cs & 0xFF;
  f[9] = cs >> 8;
  return f;
}

static bool feedAll(YDLidar& l, const std::vector<uint8_t>& f) {
  bool ok = false;
  for (uint8_t b : f) ok |= l.feed(b);
  return ok;
}

void test_parses_valid_frame(void) {
  YDLidar l;
  // Four samples spread from 0 to 15 degrees -> sectors 0, 1, 2, 3.
  TEST_ASSERT_TRUE(feedAll(l, frame(0.0f, 15.0f, {1000, 1200, 1400, 1600})));
  TEST_ASSERT_EQUAL_UINT32(1, l.packets);
  TEST_ASSERT_EQUAL_UINT32(0, l.bad);
  TEST_ASSERT_EQUAL_UINT16(1000, l.sector[0]);
  TEST_ASSERT_EQUAL_UINT16(1200, l.sector[1]);
  TEST_ASSERT_EQUAL_UINT16(1400, l.sector[2]);
  TEST_ASSERT_EQUAL_UINT16(1600, l.sector[3]);
}

void test_rejects_bad_checksum(void) {
  YDLidar l;
  auto f = frame(0.0f, 15.0f, {1000, 1200, 1400, 1600});
  f[8] ^= 0xFF;                                // corrupt the checksum
  TEST_ASSERT_FALSE(feedAll(l, f));
  TEST_ASSERT_EQUAL_UINT32(0, l.packets);
  TEST_ASSERT_EQUAL_UINT32(1, l.bad);
  TEST_ASSERT_EQUAL_UINT16(LIDAR_NO_ECHO, l.sector[0]);   // nothing was committed
}

void test_resyncs_after_garbage(void) {
  YDLidar l;
  std::vector<uint8_t> noise = {0x12, 0x55, 0x34, 0x00, 0xFF};   // includes a false 0x55
  feedAll(l, noise);
  TEST_ASSERT_TRUE(feedAll(l, frame(90.0f, 105.0f, {500, 500, 500, 500})));
  TEST_ASSERT_EQUAL_UINT16(500, l.sector[18]);   // 90 deg / 5
}

void test_keeps_nearest_per_sector(void) {
  YDLidar l;
  // Two samples inside the same 5-degree sector: the closer one must win.
  feedAll(l, frame(0.0f, 2.0f, {2000, 800}));
  TEST_ASSERT_EQUAL_UINT16(800, l.sector[0]);
}

void test_wraps_past_zero(void) {
  YDLidar l;
  // 355 -> 5 degrees crosses the wrap point.
  feedAll(l, frame(355.0f, 5.0f, {900, 900, 900}));
  TEST_ASSERT_EQUAL_UINT16(900, l.sector[71]);   // 355 deg
  TEST_ASSERT_EQUAL_UINT16(900, l.sector[0]);    // 0 deg
}

void test_drops_out_of_range_and_no_echo(void) {
  YDLidar l;
  feedAll(l, frame(0.0f, 15.0f, {0, 5, 9000, 1500}));
  TEST_ASSERT_EQUAL_UINT16(LIDAR_NO_ECHO, l.sector[0]);   // raw 0 = no echo
  TEST_ASSERT_EQUAL_UINT16(LIDAR_NO_ECHO, l.sector[1]);   // 5 mm, below min range
  TEST_ASSERT_EQUAL_UINT16(LIDAR_NO_ECHO, l.sector[2]);   // 9 m, beyond the X2
  TEST_ASSERT_EQUAL_UINT16(1500, l.sector[3]);
}

void test_nearest_scans_a_window(void) {
  YDLidar l;
  feedAll(l, frame(0.0f, 15.0f, {1000, 1200, 400, 1600}));
  TEST_ASSERT_EQUAL_UINT16(400, l.nearest(10, 10));   // sector 2 sits in this window
  TEST_ASSERT_EQUAL_UINT16(1000, l.nearest(0, 0));    // straight ahead only
  TEST_ASSERT_EQUAL_UINT16(0, l.nearest(180, 5));     // nothing behind us
}

void test_revolution_drops_old_returns(void) {
  YDLidar l;
  feedAll(l, frame(0.0f, 15.0f, {1000, 1200, 1400, 1600}));      // rev A: something ahead
  TEST_ASSERT_EQUAL_UINT16(1000, l.sector[0]);
  feedAll(l, frame(90.0f, 95.0f, {500, 500}, 0x01));               // rev B starts: A becomes the map
  TEST_ASSERT_EQUAL_UINT16(1000, l.sector[0]);                     // still there (from rev A)
  feedAll(l, frame(90.0f, 95.0f, {500, 500}, 0x01));               // rev C starts: B (no sector 0) becomes the map
  TEST_ASSERT_EQUAL_UINT16(LIDAR_NO_ECHO, l.sector[0]);            // the thing ahead moved away
  TEST_ASSERT_EQUAL_UINT16(500, l.sector[18]);
  TEST_ASSERT_EQUAL_UINT32(2, l.revs);
}

void test_min_range_masks_own_body(void) {
  YDLidar l;
  l.minRange = 100;
  feedAll(l, frame(0.0f, 5.0f, {40, 300}));                         // 40 mm = mounting post
  TEST_ASSERT_EQUAL_UINT16(LIDAR_NO_ECHO, l.sector[0]);
  TEST_ASSERT_EQUAL_UINT16(300, l.sector[1]);
}

// Remounting the LiDAR (or reversing which end of the chassis leads) must move the
// whole frame together, not just one query: a nose at 180 deg means the sector the
// planner is told is "straight ahead" is the one physically behind the old front.
void test_nose_bearing_rotates_the_whole_frame(void) {
  YDLidar l;
  l.sector[0] = 500;                          // something at the LiDAR's own 0 deg
  l.sector[36] = 1500;                        // and something opposite it
  TEST_ASSERT_EQUAL_UINT16(500, l.nearest(0, 0));
  l.frontDeg = 180;                           // nose now points the other way
  TEST_ASSERT_EQUAL_UINT16(1500, l.nearest(0, 0));
  TEST_ASSERT_EQUAL_UINT16(500, l.nearest(180, 0));

  // A gap behind the old front is reported as dead ahead once the nose moves.
  YDLidar g;
  for (int i = 0; i < LIDAR_SECTORS; i++) g.sector[i] = 300;
  for (int i = 34; i <= 38; i++) g.sector[i] = 4000;   // opening at ~180 deg
  g.frontDeg = 180;
  float deg = 99;
  TEST_ASSERT_TRUE(g.bestGap(1000, &deg) > 0);
  TEST_ASSERT_TRUE(deg > -20.0f && deg < 20.0f);
}

// Measuring how WIDE the thing in front is, which is what decides between steering
// past it and backing away from it.
void test_counts_how_much_of_the_forward_arc_is_blocked(void) {
  YDLidar l;
  for (int i = 0; i < LIDAR_SECTORS; i++) l.sector[i] = 4000;   // open room
  TEST_ASSERT_EQUAL(0, l.blockedCount(30, 500));

  l.sector[0] = 200;                              // one sector: a chair leg
  l.sector[1] = 200;
  TEST_ASSERT_EQUAL(2, l.blockedCount(30, 500));

  for (int k = -6; k <= 6; k++) {                 // the whole +/-30 arc: a wall
    const int i = ((k % LIDAR_SECTORS) + LIDAR_SECTORS) % LIDAR_SECTORS;
    l.sector[i] = 200;
  }
  TEST_ASSERT_EQUAL(13, l.blockedCount(30, 500));
  TEST_ASSERT_EQUAL(0, l.blockedCount(30, 150));  // nothing inside 150 mm

  // It follows the nose bearing like every other query.
  YDLidar b;
  for (int i = 0; i < LIDAR_SECTORS; i++) b.sector[i] = 4000;
  b.sector[36] = 200;
  TEST_ASSERT_EQUAL(0, b.blockedCount(10, 500));
  b.frontDeg = 180;
  TEST_ASSERT_EQUAL(1, b.blockedCount(10, 500));
}

// --- the robot's own body ------------------------------------------------
// A masked bearing must drop the robot's body from every query the planner makes,
// or the chassis stays an obstacle it can never escape - but only out to the body's
// own range: something further out on the same bearing is still in the way.
void test_a_masked_sector_drops_the_body_but_not_what_is_beyond_it(void) {
  YDLidar l;
  feedAll(l, frame(0.0f, 15.0f, {1000, 1200, 1400, 1600}));
  TEST_ASSERT_EQUAL_UINT16(1200, l.sector[1]);

  YDLidar m;
  m.maskMm[1] = 1300;                                     // body out to 1.3 m here
  feedAll(m, frame(0.0f, 15.0f, {1000, 1200, 1400, 1600}));
  TEST_ASSERT_EQUAL_UINT16(LIDAR_NO_ECHO, m.sector[1]);   // 1200: the body, dropped
  TEST_ASSERT_EQUAL_UINT16(1000, m.sector[0]);            // neighbours untouched
  TEST_ASSERT_EQUAL_UINT16(1400, m.sector[2]);
  TEST_ASSERT_EQUAL(1, m.maskedCount());

  YDLidar f;
  f.maskMm[1] = 200;                                      // body only out to 200 mm
  feedAll(f, frame(0.0f, 15.0f, {1000, 1200, 1400, 1600}));
  TEST_ASSERT_EQUAL_UINT16(1200, f.sector[1]);            // a real wall behind it: kept

  m.clearMask();
  TEST_ASSERT_EQUAL(0, m.maskedCount());
}

// The learner has to tell the chassis apart from the room: same sector, short, and
// never moving, versus anything that changes as the robot spins.
void test_mask_learns_the_fixed_short_return_and_not_the_room(void) {
  YDLidar l;
  l.beginMask();
  for (int rev = 0; rev < 20; rev++) {
    // sector 0: the vacuum motor, 180 mm, rock steady every revolution
    // sector 2: a wall at 2 m that drifts as the robot turns
    // sector 4: something close but intermittent - a passing chair leg
    feedAll(l, frame(0.0f, 25.0f,
      {180, 0, (uint16_t)(2000 + rev * 15), 0, (uint16_t)(rev % 4 ? 0 : 200), 0}, 0x01));
  }
  const int n = l.endMask();
  TEST_ASSERT_EQUAL(1, n);
  TEST_ASSERT_EQUAL_UINT16(180 + YDLidar::MASK_MARGIN_MM, l.maskMm[0]);  // the motor
  TEST_ASSERT_EQUAL_UINT16(0, l.maskMm[2]);     // the wall: too far, and it moves
  TEST_ASSERT_EQUAL_UINT16(0, l.maskMm[4]);     // the chair leg: not on every sweep
}

void test_mask_refuses_to_guess_from_too_few_revolutions(void) {
  YDLidar l;
  l.beginMask();
  feedAll(l, frame(0.0f, 5.0f, {180, 180}, 0x01));
  TEST_ASSERT_EQUAL(-1, l.endMask());           // says so rather than masking blind
  TEST_ASSERT_EQUAL(0, l.maskedCount());
}

// A masked bearing must not be reported as the nearest thing, nor close a gap.
void test_masking_frees_the_planner_queries_too(void) {
  YDLidar l;
  for (int i = 0; i < LIDAR_SECTORS; i++) l.sector[i] = 4000;
  l.sector[0] = 180;                            // the canister, dead ahead
  TEST_ASSERT_EQUAL_UINT16(180, l.nearest(0, 5));
  TEST_ASSERT_EQUAL(1, l.blockedCount(10, 500));

  // Masking is applied as returns arrive, so clear the stale value the way a real
  // revolution would and check the queries no longer see it.
  l.maskMm[0] = 240;
  l.sector[0] = LIDAR_NO_ECHO;
  TEST_ASSERT_EQUAL_UINT16(4000, l.nearest(0, 5));
  TEST_ASSERT_EQUAL(0, l.blockedCount(10, 500));
}

void test_best_gap_points_at_the_opening(void) {
  YDLidar l;
  // Wall everywhere ahead except a doorway around +30 degrees (sectors 5-8).
  for (int k = -18; k <= 18; k++) {
    const int i = ((k % LIDAR_SECTORS) + LIDAR_SECTORS) % LIDAR_SECTORS;
    l.sector[i] = (k >= 5 && k <= 8) ? 4000 : 300;
  }
  float deg = -999;
  const uint16_t r = l.bestGap(1000, &deg);
  TEST_ASSERT_TRUE(r >= 1000);
  TEST_ASSERT_FLOAT_WITHIN(12.0f, 30.0f, deg);     // roughly toward the doorway
}

static int runAll() {
  UNITY_BEGIN();
  RUN_TEST(test_parses_valid_frame);
  RUN_TEST(test_rejects_bad_checksum);
  RUN_TEST(test_resyncs_after_garbage);
  RUN_TEST(test_keeps_nearest_per_sector);
  RUN_TEST(test_wraps_past_zero);
  RUN_TEST(test_drops_out_of_range_and_no_echo);
  RUN_TEST(test_nearest_scans_a_window);
  RUN_TEST(test_revolution_drops_old_returns);
  RUN_TEST(test_min_range_masks_own_body);
  RUN_TEST(test_nose_bearing_rotates_the_whole_frame);
  RUN_TEST(test_a_masked_sector_drops_the_body_but_not_what_is_beyond_it);
  RUN_TEST(test_mask_learns_the_fixed_short_return_and_not_the_room);
  RUN_TEST(test_mask_refuses_to_guess_from_too_few_revolutions);
  RUN_TEST(test_masking_frees_the_planner_queries_too);
  RUN_TEST(test_counts_how_much_of_the_forward_arc_is_blocked);
  RUN_TEST(test_best_gap_points_at_the_opening);
  return UNITY_END();
}

#ifdef ARDUINO
// On-board run:  pio test -e esp32dev
#include <Arduino.h>
void setup() { delay(2000); runAll(); }
void loop() {}
#else
// Host run:  pio test -e native   (needs a host g++ — MinGW-w64 on Windows)
int main(int, char**) { return runAll(); }
#endif
