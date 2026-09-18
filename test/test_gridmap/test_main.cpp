// Occupancy grid + scan-to-map localisation:  pio test -e esp32dev
#include <unity.h>
#include "gridmap.h"

static const uint16_t MAXMM = 8000;
static const int N = 72;

// Ray-cast a rectangular room, the way a real LiDAR revolution would see it.
struct Room { float x0, x1, y0, y1; };
static void scanRoom(uint16_t* out, const Room& r, float px, float py, float th) {
  for (int i = 0; i < N; i++) {
    const float a = th + (i * 2.0f * GRID_PI) / N;
    const float c = cosf(a), s = sinf(a);
    float d = MAXMM;
    const float edge[4][3] = {{c, r.x0, px}, {c, r.x1, px}, {s, r.y0, py}, {s, r.y1, py}};
    for (int e = 0; e < 4; e++) {
      if (fabsf(edge[e][0]) < 1e-6f) continue;
      const float t = (edge[e][1] - edge[e][2]) / edge[e][0];
      if (t > 0 && t < d) d = t;
    }
    out[i] = (uint16_t)d;
  }
}

static const Room ROOM = { -1500, 1500, -1000, 1000 };   // 3 x 2 m

// A beam ending exactly on a cell boundary marks whichever side float rounding puts
// it on, so pinning a wall to one cell index makes a flaky test out of correct code.
// Ask whether the wall is where it should be to within a cell.
static bool wallNear(const GridMap& g, float x, float y) {
  for (int dx = -1; dx <= 1; dx++)
    for (int dy = -1; dy <= 1; dy++)
      if (g.occupiedAt(x + dx * GRID_CELL_MM, y + dy * GRID_CELL_MM)) return true;
  return false;
}

// Nothing may ever be both wall and cleaned floor, wherever the boundaries fall.
static bool anyWallMarkedCleaned(const GridMap& g) {
  for (int i = 0; i < GRID_W * GRID_H; i++)
    if ((g.cell[i] & CELL_OCCUPIED) && (g.cell[i] & CELL_CLEANED)) return true;
  return false;
}

void test_new_map_knows_nothing(void) {
  GridMap g;
  TEST_ASSERT_EQUAL(0, g.freeCells());
  TEST_ASSERT_EQUAL(0, g.cleanedCells());
  TEST_ASSERT_EQUAL(0, g.coverage());
  TEST_ASSERT_FALSE(g.knownAt(0, 0));
}

void test_a_scan_maps_walls_where_the_walls_are(void) {
  GridMap g;
  uint16_t scan[N];
  scanRoom(scan, ROOM, 0, 0, 0);
  g.integrate(0, 0, 0, scan, N, MAXMM);

  TEST_ASSERT_TRUE(g.knownAt(0, 0));                  // stood here, so it is floor
  TEST_ASSERT_FALSE(g.occupiedAt(0, 0));
  TEST_ASSERT_TRUE(g.knownAt(1000, 0));               // open floor short of the wall
  TEST_ASSERT_FALSE(g.occupiedAt(1000, 0));

  TEST_ASSERT_TRUE(wallNear(g, 1500, 0));             // all four walls, found
  TEST_ASSERT_TRUE(wallNear(g, -1500, 0));
  TEST_ASSERT_TRUE(wallNear(g, 0, 1000));
  TEST_ASSERT_TRUE(wallNear(g, 0, -1000));
  TEST_ASSERT_FALSE(wallNear(g, 0, 0));               // and nothing invented mid-room
  TEST_ASSERT_FALSE(wallNear(g, 600, 300));

  TEST_ASSERT_FALSE(g.knownAt(2500, 0));              // nothing seen beyond the wall
}

void test_cleaning_marks_floor_but_never_walls(void) {
  GridMap g;
  uint16_t scan[N];
  scanRoom(scan, ROOM, 0, 0, 0);
  g.integrate(0, 0, 0, scan, N, MAXMM);

  const int before = g.cleanedCells();
  g.markCleaned(0, 0, 500);
  TEST_ASSERT_TRUE(g.cleanedCells() > before);
  TEST_ASSERT_TRUE(g.atMm(0, 0) & CELL_CLEANED);

  // Sweeping right along every wall must clean the floor beside them and never
  // tick a wall cell off as done - otherwise coverage counts walls as cleaned.
  for (int y = -1000; y <= 1000; y += 50) { g.markCleaned(1500, (float)y, 600); g.markCleaned(-1500, (float)y, 600); }
  for (int x = -1500; x <= 1500; x += 50) { g.markCleaned((float)x, 1000, 600); g.markCleaned((float)x, -1000, 600); }
  TEST_ASSERT_FALSE(anyWallMarkedCleaned(g));
  TEST_ASSERT_TRUE(g.cleanedCells() > before);
}

void test_coverage_counts_floor_not_the_whole_grid(void) {
  GridMap g;
  uint16_t scan[N];
  scanRoom(scan, ROOM, 0, 0, 0);
  g.integrate(0, 0, 0, scan, N, MAXMM);

  TEST_ASSERT_EQUAL(0, g.coverage());
  TEST_ASSERT_TRUE(g.freeCells() > 100);              // a 3x2 m room at 100 mm cells
  TEST_ASSERT_TRUE(g.freeCells() < GRID_W * GRID_H);  // ... and not the whole grid

  // Drive the whole room and coverage has to reach 100, not overshoot it.
  for (int y = -900; y <= 900; y += 100)
    for (int x = -1400; x <= 1400; x += 100) g.markCleaned((float)x, (float)y, 200);
  TEST_ASSERT_EQUAL(100, g.coverage());
}

// --- the SLAM half: does a scan pull a drifted pose back onto the map? ---
void test_scan_matching_corrects_drifted_odometry(void) {
  GridMap g;
  uint16_t scan[N];
  scanRoom(scan, ROOM, 0, 0, 0);
  g.integrate(0, 0, 0, scan, N, MAXMM);

  // The robot really is at the origin, but odometry thinks it slipped 100 mm.
  float px = 100, py = 0, th = 0;
  const int bad = g.score(px, py, th, scan, N, MAXMM);
  const int good = g.score(0, 0, 0, scan, N, MAXMM);
  TEST_ASSERT_TRUE(good > bad);                       // the true pose fits better

  TEST_ASSERT_TRUE(g.localise(px, py, th, scan, N, MAXMM));
  TEST_ASSERT_TRUE(fabsf(px) < 100.0f);               // pulled back toward zero
  TEST_ASSERT_TRUE(g.score(px, py, th, scan, N, MAXMM) >= good - 2);
}

void test_scan_matching_refuses_when_there_is_no_map(void) {
  GridMap g;                                          // nothing mapped at all
  uint16_t scan[N];
  scanRoom(scan, ROOM, 0, 0, 0);
  float px = 100, py = 0, th = 0;
  TEST_ASSERT_FALSE(g.localise(px, py, th, scan, N, MAXMM));
  TEST_ASSERT_EQUAL_FLOAT(100.0f, px);                // pose left exactly alone
  TEST_ASSERT_EQUAL_FLOAT(0.0f, py);
}

void test_scan_matching_leaves_a_pose_that_is_already_right(void) {
  GridMap g;
  uint16_t scan[N];
  scanRoom(scan, ROOM, 0, 0, 0);
  g.integrate(0, 0, 0, scan, N, MAXMM);
  float px = 0, py = 0, th = 0;
  g.localise(px, py, th, scan, N, MAXMM);             // may or may not nudge
  TEST_ASSERT_TRUE(fabsf(px) <= (float)GRID_CELL_MM); // but never wanders off
  TEST_ASSERT_TRUE(fabsf(py) <= (float)GRID_CELL_MM);
}

void test_map_survives_driving_around(void) {
  GridMap g;
  uint16_t scan[N];
  // Three vantage points in the same room must agree on where the walls are.
  const float spot[3][2] = {{0, 0}, {800, 400}, {-900, -500}};
  for (int i = 0; i < 3; i++) {
    scanRoom(scan, ROOM, spot[i][0], spot[i][1], 0);
    g.integrate(spot[i][0], spot[i][1], 0, scan, N, MAXMM);
  }
  TEST_ASSERT_TRUE(g.occupiedAt(1450, 0));
  TEST_ASSERT_TRUE(g.occupiedAt(-1450, 0));
  TEST_ASSERT_FALSE(g.occupiedAt(0, 0));              // the middle stayed floor
  TEST_ASSERT_FALSE(g.occupiedAt(800, 400));
}

// --- the navigation half: where should it go next? ---
void test_finds_the_nearest_patch_still_dirty(void) {
  GridMap g;
  uint16_t scan[N];
  scanRoom(scan, ROOM, 0, 0, 0);
  g.integrate(0, 0, 0, scan, N, MAXMM);

  // Clean everything except a patch off to the +x side.
  for (int y = -900; y <= 900; y += 50)
    for (int x = -1400; x <= 1400; x += 50) {
      if (x > 900 && y > 400) continue;                 // leave this corner dirty
      g.markCleaned((float)x, (float)y, 100);
    }

  float gx = 0, gy = 0;
  TEST_ASSERT_TRUE(g.nearestUncleaned(0, 0, gx, gy));
  TEST_ASSERT_TRUE(gx > 800.0f);                        // it is the corner we left
  TEST_ASSERT_TRUE(gy > 300.0f);
}

void test_says_so_when_the_whole_floor_is_done(void) {
  GridMap g;
  uint16_t scan[N];
  scanRoom(scan, ROOM, 0, 0, 0);
  g.integrate(0, 0, 0, scan, N, MAXMM);
  for (int y = -900; y <= 900; y += 50)
    for (int x = -1400; x <= 1400; x += 50) g.markCleaned((float)x, (float)y, 150);

  float gx = 0, gy = 0;
  TEST_ASSERT_FALSE(g.nearestUncleaned(0, 0, gx, gy));
  TEST_ASSERT_EQUAL(100, g.coverage());
}

void test_never_picks_a_goal_it_is_standing_on(void) {
  GridMap g;
  uint16_t scan[N];
  scanRoom(scan, ROOM, 0, 0, 0);
  g.integrate(0, 0, 0, scan, N, MAXMM);        // nothing cleaned at all yet
  float gx = 0, gy = 0;
  TEST_ASSERT_TRUE(g.nearestUncleaned(0, 0, gx, gy, 250));
  TEST_ASSERT_TRUE(sqrtf(gx * gx + gy * gy) >= 250.0f);   // far enough to drive to
}

// The fast path is an optimisation, not a different algorithm: it has to agree.
void test_fast_localiser_matches_the_plain_one(void) {
  GridMap g;
  uint16_t scan[N];
  scanRoom(scan, ROOM, 0, 0, 0);
  g.integrate(0, 0, 0, scan, N, MAXMM);

  float ax = 100, ay = 0, ath = 0;
  float bx = 100, by = 0, bth = 0;
  const bool moved = g.localise(ax, ay, ath, scan, N, MAXMM);
  TEST_ASSERT_EQUAL(moved, g.localiseFast(bx, by, bth, scan, N, MAXMM));
  TEST_ASSERT_FLOAT_WITHIN(1.0f, ax, bx);
  TEST_ASSERT_FLOAT_WITHIN(1.0f, ay, by);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, ath, bth);
}

static int runAll() {
  UNITY_BEGIN();
  RUN_TEST(test_new_map_knows_nothing);
  RUN_TEST(test_a_scan_maps_walls_where_the_walls_are);
  RUN_TEST(test_cleaning_marks_floor_but_never_walls);
  RUN_TEST(test_coverage_counts_floor_not_the_whole_grid);
  RUN_TEST(test_scan_matching_corrects_drifted_odometry);
  RUN_TEST(test_scan_matching_refuses_when_there_is_no_map);
  RUN_TEST(test_scan_matching_leaves_a_pose_that_is_already_right);
  RUN_TEST(test_map_survives_driving_around);
  RUN_TEST(test_finds_the_nearest_patch_still_dirty);
  RUN_TEST(test_says_so_when_the_whole_floor_is_done);
  RUN_TEST(test_never_picks_a_goal_it_is_standing_on);
  RUN_TEST(test_fast_localiser_matches_the_plain_one);
  return UNITY_END();
}

#ifdef ARDUINO
#include <Arduino.h>
void setup() { delay(2000); runAll(); }
void loop() {}
#else
int main(int, char**) { return runAll(); }
#endif
