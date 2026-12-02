// Coverage planner check:  pio test -e native   (or -e esp32dev on the board)
#include <unity.h>
#include "planner.h"

static SensorView clearAhead() {
  SensorView s;
  s.frontMm = 3000; s.frontLeftMm = 3000; s.frontRightMm = 3000;
  s.tofLeftMm = 800; s.tofRightMm = 800;
  s.bestGapMm = 3000; s.bestGapDeg = 0;
  return s;
}

// Runs the planner until it leaves `from`, so tests read as "get it into state X".
// Feeds odometry forward at the speed the planner asked for.
static float runUntilPhaseChanges(Planner& p, SensorView& s, float& heading,
                                  float travelled, int maxTicks = 4000) {
  const PlanPhase from = p.phase();
  const float dt = 0.02f;                       // 20 ms ticks, as in loop()
  for (int i = 0; i < maxTicks && p.phase() == from; i++) {
    Motion m = p.step(s, heading, travelled);
    travelled += (fabsf(m.l) + fabsf(m.r)) * 0.5f * dt;
    heading += ((m.r - m.l) / 175.0f) * dt;      // WHEEL_BASE_MM
    while (heading > PLANNER_PI) heading -= 2 * PLANNER_PI;
    while (heading < -PLANNER_PI) heading += 2 * PLANNER_PI;
  }
  return travelled;
}

static void tick(Planner& p, const SensorView& s, float& heading, float& travelled);   // below

void test_drives_straight_down_a_clear_lane(void) {
  Planner p; p.begin(0);
  SensorView s = clearAhead();
  Motion m = p.step(s, 0, 0);
  TEST_ASSERT_EQUAL_FLOAT(p.cfg.cruiseMmps, m.l);
  TEST_ASSERT_EQUAL_FLOAT(p.cfg.cruiseMmps, m.r);
  TEST_ASSERT_EQUAL(PH_LANE, p.phase());
}

void test_obstacle_ahead_starts_a_lane_change(void) {
  Planner p; p.begin(0);
  SensorView s = clearAhead();
  s.frontMm = 100;                               // inside minTurnMm: no room to steer
  Motion m = p.step(s, 0, 0);
  TEST_ASSERT_EQUAL(PH_BACKUP, p.phase());
  TEST_ASSERT_TRUE(m.l < 0 && m.r < 0);          // reversing
  TEST_ASSERT_EQUAL('F', p.blockedReason());
}

void test_cliff_reverses_even_with_clear_front(void) {
  Planner p; p.begin(0);
  SensorView s = clearAhead();
  s.cliffLeft = true;
  Motion m = p.step(s, 0, 0);
  TEST_ASSERT_EQUAL(PH_BACKUP, p.phase());
  TEST_ASSERT_TRUE(m.l < 0 && m.r < 0);
  TEST_ASSERT_EQUAL('C', p.blockedReason());
  TEST_ASSERT_TRUE(Planner::emergency(s, p.cfg));
}

// A cliff sensor wired to a floating pin reads "drop" forever. Before the cap in
// PH_BACKUP that reversed the robot across the room without end, because the STUCK
// path only counts failed escapes and backup never reached it.
void test_a_lying_cliff_sensor_gives_up_instead_of_reversing_forever(void) {
  Planner p; p.begin(0);
  SensorView s = clearAhead();
  s.cliffRight = true;                       // stuck on, never clears
  float travelled = 0;
  for (int i = 0; i < 2000 && p.phase() != PH_STUCK; i++) {
    Motion m = p.step(s, 0, travelled);
    travelled += fabsf((m.l + m.r) * 0.5f) * 0.02f;
  }
  TEST_ASSERT_EQUAL(PH_STUCK, p.phase());
  Motion m = p.step(s, 0, travelled);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, m.l);        // and it stays stopped
  TEST_ASSERT_EQUAL_FLOAT(0.0f, m.r);
  TEST_ASSERT_TRUE(travelled < 1000.0f);     // gave up within a metre, not a room
}

// --- steering past obstacles instead of reversing for them --------------------
void test_clear_lane_runs_dead_straight(void) {
  Planner p; p.begin(0);
  Motion m = p.step(clearAhead(), 0, 0);
  TEST_ASSERT_EQUAL_FLOAT(m.l, m.r);           // equal wheels = no curve
  TEST_ASSERT_TRUE(m.l > 0);
}

void test_obstacle_ahead_is_driven_around_not_reversed_from(void) {
  Planner p; p.begin(0);
  SensorView s = clearAhead();
  s.frontMm = 300;                             // inside veerMm, outside minTurnMm
  s.bestGapMm = 2000; s.bestGapDeg = 30;       // opening to the left
  Motion m = p.step(s, 0, 0);
  TEST_ASSERT_EQUAL(PH_LANE, p.phase());       // still cleaning, did NOT back off
  TEST_ASSERT_TRUE(m.l > 0 && m.r > 0);        // still going forward
  TEST_ASSERT_TRUE(m.r > m.l);                 // leaning left, toward the gap
}

void test_it_leans_away_from_the_side_the_object_is_on(void) {
  Planner p; p.begin(0);
  SensorView s = clearAhead();
  s.frontMm = 300; s.bestGapMm = 0;            // no LiDAR gap: fall back to quarters
  s.frontLeftMm = 300; s.frontRightMm = 2500;  // tight on the left
  Motion left = p.step(s, 0, 0);
  TEST_ASSERT_TRUE(left.l > left.r);           // object left -> steer right

  Planner q; q.begin(0);
  s.frontLeftMm = 2500; s.frontRightMm = 300;  // tight on the right
  Motion right = q.step(s, 0, 0);
  TEST_ASSERT_TRUE(right.r > right.l);         // object right -> steer left
}

void test_a_low_object_on_the_bumper_tof_steers_the_other_way(void) {
  Planner p; p.begin(0);
  SensorView s = clearAhead();                 // LiDAR sees nothing: object is low
  s.tofLeftMm = 80;                            // inside tofAvoidMm, on the left
  Motion m = p.step(s, 0, 0);
  TEST_ASSERT_EQUAL(PH_AVOID, p.phase());
  TEST_ASSERT_TRUE(m.l > 0 && m.r < 0);        // turning right on the spot
}

// LiDAR silent and one ToF down - as on the robot at times: the one that works still
// turns it away, immediately, instead of it driving on into the object.
void test_one_tof_alone_turns_it_away_at_once(void) {
  Planner p; p.begin(0);
  SensorView s = clearAhead();
  s.frontMm = 0;
  s.tofRightMm = 0;
  s.tofLeftMm = 90;
  Motion m = p.step(s, 0, 0);
  TEST_ASSERT_EQUAL(PH_AVOID, p.phase());
  TEST_ASSERT_TRUE(m.l > 0 && m.r < 0);
}

// Wall or big object: both forward ToFs see it. Turning on the spot cannot clear it -
// back off, then turn round.
void test_both_tofs_seeing_a_wall_backs_off_for_a_u_turn(void) {
  Planner p; p.begin(0);
  p.cfg.escapeOnBlock = false;
  SensorView s = clearAhead();
  s.frontMm = 0;
  s.tofLeftMm = 80; s.tofRightMm = 90;
  p.step(s, 0, 0);
  TEST_ASSERT_EQUAL(PH_BACKUP, p.phase());
}

// Further off than tofAvoidMm the ToFs do nothing: straight on, no early swerving.
void test_tof_beyond_the_trigger_distance_keeps_it_straight(void) {
  Planner p; p.begin(0);
  SensorView s = clearAhead();
  s.tofRightMm = 300;
  Motion m = p.step(s, 0, 0);
  TEST_ASSERT_EQUAL(PH_LANE, p.phase());
  TEST_ASSERT_EQUAL_FLOAT(m.l, m.r);
}

// The whole manoeuvre: object on the right -> turn left until that sensor is clear and
// a little past, then drive straight on the new heading.
void test_avoid_turns_until_clear_then_follows_the_new_heading(void) {
  Planner p; p.begin(0);
  p.cfg.escapeOnBlock = false;
  SensorView s = clearAhead();
  float heading = 0, travelled = 0;
  s.tofRightMm = 80;
  p.step(s, heading, travelled);
  TEST_ASSERT_EQUAL(PH_AVOID, p.phase());
  for (int i = 0; i < 400 && p.phase() == PH_AVOID; i++) {
    if (heading > 0.2f) s.tofRightMm = 8190;     // turned off it: sensor clears
    tick(p, s, heading, travelled);
  }
  TEST_ASSERT_EQUAL(PH_LANE, p.phase());
  TEST_ASSERT_TRUE(heading > 0.3f);              // turned LEFT, away from it
  const float h = heading;
  Motion m = p.step(s, heading, travelled);
  TEST_ASSERT_TRUE(m.l > 0 && m.r > 0);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, m.l, m.r);     // straight on the new heading, not back
  TEST_ASSERT_EQUAL_FLOAT(h, heading);
}

// A wall on the LiDAR with an opening off to the left: back off, turn to the opening
// and follow it (not a blind U-turn).
void test_lidar_wall_backs_off_then_follows_the_open_gap(void) {
  Planner p; p.begin(0);
  p.cfg.escapeOnBlock = false;
  SensorView s = clearAhead();
  float heading = 0, travelled = 0;
  s.frontMm = 200; s.frontBlocked = 9;           // wall across the front
  travelled = runUntilPhaseChanges(p, s, heading, travelled);
  TEST_ASSERT_EQUAL(PH_BACKUP, p.phase());
  s.bestGapMm = 3000; s.bestGapDeg = 90;         // open to the left
  travelled = runUntilPhaseChanges(p, s, heading, travelled);
  TEST_ASSERT_EQUAL(PH_ESCAPE, p.phase());
  s.frontMm = 3000; s.frontBlocked = 0; s.bestGapDeg = 0;
  travelled = runUntilPhaseChanges(p, s, heading, travelled);
  TEST_ASSERT_EQUAL(PH_LANE, p.phase());
  TEST_ASSERT_FLOAT_WITHIN(0.2f, PLANNER_PI / 2, heading);   // now heading into the gap
}

void test_the_closer_it_gets_the_harder_it_leans(void) {
  Planner p; p.begin(0);
  SensorView s = clearAhead();
  s.bestGapMm = 2000; s.bestGapDeg = 45;
  s.frontMm = 420;
  const float faint = p.step(s, 0, 0).r - p.step(s, 0, 0).l;
  s.frontMm = 160;
  const float hard = p.step(s, 0, 0).r - p.step(s, 0, 0).l;
  TEST_ASSERT_TRUE(hard > faint);
}

// The case that walked the robot into things: an object dead ahead, sitting between
// the two ToF sensors so neither of them sees it, far enough out that the old
// minTurnMm test said nothing. Wide enough that leaning cannot clear it.
void test_backs_off_from_a_wide_object_neither_tof_can_see(void) {
  Planner p; p.begin(0);
  SensorView s = clearAhead();
  s.tofLeftMm = 800; s.tofRightMm = 800;         // both ToFs see clear air past it
  s.frontMm = 200;                               // inside stopMm, outside minTurnMm
  s.frontBlocked = 7;                            // ~35 degrees of it: wider than the robot
  Motion m = p.step(s, 0, 0);
  TEST_ASSERT_EQUAL(PH_BACKUP, p.phase());
  TEST_ASSERT_TRUE(m.l < 0 && m.r < 0);          // reversing, not leaning into it
}

// ... but a chair leg at the same distance is still something to drive around,
// or the robot would reverse from every crumb of furniture and never cover a room.
void test_a_narrow_object_at_the_same_range_is_still_driven_around(void) {
  Planner p; p.begin(0);
  SensorView s = clearAhead();
  s.frontMm = 200;
  s.frontBlocked = 2;                            // 10 degrees: a table leg
  s.bestGapMm = 2500; s.bestGapDeg = 40;
  Motion m = p.step(s, 0, 0);
  TEST_ASSERT_EQUAL(PH_LANE, p.phase());         // still cleaning
  TEST_ASSERT_TRUE(m.l > 0 && m.r > 0);          // still going forward
  TEST_ASSERT_TRUE(m.r > m.l);                   // leaning toward the gap
}

void test_too_close_to_steer_falls_back_to_reversing(void) {
  Planner p; p.begin(0);
  SensorView s = clearAhead();
  s.frontMm = 80;                              // inside minTurnMm: no room to turn
  Motion m = p.step(s, 0, 0);
  TEST_ASSERT_EQUAL(PH_BACKUP, p.phase());
  TEST_ASSERT_TRUE(m.l < 0 && m.r < 0);
}

void test_completes_a_full_serpentine_lane_change(void) {
  Planner p; p.begin(0);
  p.cfg.escapeOnBlock = false;                 // coverage mode, not escape mode
  SensorView s = clearAhead();
  float heading = 0, travelled = 0;

  s.frontMm = 100;                                        // end of lane 1, too close to steer
  travelled = runUntilPhaseChanges(p, s, heading, travelled);   // LANE -> BACKUP
  TEST_ASSERT_EQUAL(PH_BACKUP, p.phase());

  s.frontMm = 3000;                                       // clear once reversed
  travelled = runUntilPhaseChanges(p, s, heading, travelled);   // BACKUP -> TURN_A
  TEST_ASSERT_EQUAL(PH_TURN_A, p.phase());
  TEST_ASSERT_EQUAL_UINT8(1, p.lanes());

  travelled = runUntilPhaseChanges(p, s, heading, travelled);   // TURN_A -> SHIFT
  TEST_ASSERT_EQUAL(PH_SHIFT, p.phase());
  TEST_ASSERT_FLOAT_WITHIN(0.25f, PLANNER_PI / 2, fabsf(heading));   // turned ~90 deg

  travelled = runUntilPhaseChanges(p, s, heading, travelled);   // SHIFT -> TURN_B
  TEST_ASSERT_EQUAL(PH_TURN_B, p.phase());

  travelled = runUntilPhaseChanges(p, s, heading, travelled);   // TURN_B -> LANE
  TEST_ASSERT_EQUAL(PH_LANE, p.phase());
  // Facing back down the room: ~180 deg from where lane 1 ran.
  TEST_ASSERT_FLOAT_WITHIN(0.35f, PLANNER_PI, fabsf(heading));
}

// What the default now does when something stops it: back off, turn to face the
// opening, and drive forward again - not two 90 degree turns and a sideways crawl.
void test_blocked_reverses_then_turns_to_open_space_and_drives_on(void) {
  Planner p; p.begin(0);
  SensorView s = clearAhead();
  float heading = 0, travelled = 0;

  s.frontMm = 90;                              // too close to steer past
  travelled = runUntilPhaseChanges(p, s, heading, travelled);
  TEST_ASSERT_EQUAL(PH_BACKUP, p.phase());

  s.bestGapMm = 3000; s.bestGapDeg = 60;       // clear space off to the left
  travelled = runUntilPhaseChanges(p, s, heading, travelled);
  TEST_ASSERT_EQUAL(PH_ESCAPE, p.phase());     // straight to the escape turn

  s.frontMm = 3000;                            // it has turned away from the wall
  travelled = runUntilPhaseChanges(p, s, heading, travelled);
  TEST_ASSERT_EQUAL(PH_LANE, p.phase());       // ... and drives forward again
  Motion m = p.step(s, heading, travelled);
  TEST_ASSERT_TRUE(m.l > 0 && m.r > 0);
  TEST_ASSERT_TRUE(heading > 0.3f);            // genuinely turned, ~60 deg left
}

// One 20 ms tick of the loop, feeding odometry back the way the robot does.
static void tick(Planner& p, const SensorView& s, float& heading, float& travelled) {
  Motion m = p.step(s, heading, travelled);
  travelled += (fabsf(m.l) + fabsf(m.r)) * 0.5f * 0.02f;
  heading += ((m.r - m.l) / 175.0f) * 0.02f;
  while (heading > PLANNER_PI) heading -= 2 * PLANNER_PI;
  while (heading < -PLANNER_PI) heading += 2 * PLANNER_PI;
}

// Run a clear lane, hit the end of the room, and complete the whole lane change.
// Returns the heading the lane itself was driven at.
static float runOneLane(Planner& p, SensorView& s, float& heading, float& travelled) {
  s.frontMm = 3000;
  for (int i = 0; i < 200 && p.phase() == PH_LANE; i++) tick(p, s, heading, travelled);
  const float laneHeading = heading;

  s.frontMm = 90;                                   // wall at the end of the room
  for (int i = 0; i < 400 && p.phase() == PH_LANE; i++) tick(p, s, heading, travelled);
  // Back off, turn, shift across, turn again. Only the reverse sees the wall.
  for (int i = 0; i < 8000 && p.phase() != PH_LANE; i++) {
    s.frontMm = (p.phase() == PH_BACKUP) ? 90 : 3000;
    tick(p, s, heading, travelled);
  }
  return laneHeading;
}

// Lane 1 north, U-turn, lane 2 south one width over, U-turn the OTHER way, lane 3
// north one width over again. Turning the same way twice would send it back up the
// lane it just did, which is the difference between covering a room and pacing.
void test_u_turns_alternate_so_it_marches_across_the_room(void) {
  Planner p; p.begin(0);
  p.cfg.escapeOnBlock = false;                      // lane coverage, not escape
  SensorView s = clearAhead();
  float heading = 0, travelled = 0;

  const float h0 = runOneLane(p, s, heading, travelled);
  const float h1 = runOneLane(p, s, heading, travelled);
  const float h2 = runOneLane(p, s, heading, travelled);

  // Consecutive lanes are driven in opposite directions: each change is a U-turn.
  float t1 = fabsf(h1 - h0);
  if (t1 > PLANNER_PI) t1 = 2 * PLANNER_PI - t1;
  float t2 = fabsf(h2 - h1);
  if (t2 > PLANNER_PI) t2 = 2 * PLANNER_PI - t2;
  TEST_ASSERT_TRUE(t1 > 2.0f);                      // ~180 degrees
  TEST_ASSERT_TRUE(t2 > 2.0f);

  // ... and lane 3 runs back along lane 1's direction, not off at right angles,
  // which is what happens if both U-turns go the same way.
  float back = fabsf(h2 - h0);
  if (back > PLANNER_PI) back = 2 * PLANNER_PI - back;
  TEST_ASSERT_TRUE(back < 1.0f);
}

void test_boxed_in_gives_up_instead_of_grinding(void) {
  Planner p; p.begin(0);
  p.cfg.maxEscapes = 2;
  SensorView s = clearAhead();
  float heading = 0, travelled = 0;

  // Every direction blocked: the shift always fails, so escapes accumulate.
  for (int i = 0; i < 3000 && p.phase() != PH_STUCK; i++) {
    s.frontMm = 100;
    Motion m = p.step(s, heading, travelled);
    travelled += (fabsf(m.l) + fabsf(m.r)) * 0.5f * 0.02f;
    heading += ((m.r - m.l) / 175.0f) * 0.02f;
  }
  TEST_ASSERT_EQUAL(PH_STUCK, p.phase());
  Motion m = p.step(s, heading, travelled);
  TEST_ASSERT_EQUAL_FLOAT(0, m.l);                 // stopped, not thrashing
  TEST_ASSERT_EQUAL_FLOAT(0, m.r);
}

void test_hugs_away_from_a_near_wall(void) {
  Planner p; p.begin(0);
  SensorView s = clearAhead();
  s.tofLeftMm = 80;                                // close on the left
  Motion m = p.step(s, 0, 0);
  TEST_ASSERT_TRUE(m.l > m.r);                     // turns right, away from it
  Planner q; q.begin(0);
  s = clearAhead();
  s.tofRightMm = 80;
  m = q.step(s, 0, 0);
  TEST_ASSERT_TRUE(m.r > m.l);
}

void test_stopped_when_complete(void) {
  Planner p; p.begin(0);
  p.markComplete();
  Motion m = p.step(clearAhead(), 0, 0);
  TEST_ASSERT_EQUAL_FLOAT(0, m.l);
  TEST_ASSERT_EQUAL_FLOAT(0, m.r);
}

void test_tof_alone_still_governs_when_lidar_is_silent(void) {
  Planner p; p.begin(0);
  SensorView s = clearAhead();
  s.frontMm = 0;                                   // LiDAR sending nothing at all
  s.tofLeftMm = 90;                                // but the ToF sees a leg
  Motion m = p.step(s, 0, 0);
  TEST_ASSERT_EQUAL(PH_AVOID, p.phase());          // turns away on the spot
  TEST_ASSERT_TRUE(m.l > 0);
  TEST_ASSERT_TRUE(m.l > m.r);                     // leg on the left -> turn right

  Planner q; q.begin(0);
  s.tofLeftMm = 90; s.tofRightMm = 90;             // pinched both sides: no way past
  m = q.step(s, 0, 0);
  TEST_ASSERT_EQUAL(PH_BACKUP, q.phase());
  TEST_ASSERT_TRUE(m.l < 0 && m.r < 0);
}

// Lane mode drives the lane on the heading it started with: knocked 15 degrees off,
// it steers back rather than carrying on in a new direction.
void test_lane_mode_steers_back_onto_the_lane_heading(void) {
  Planner p; p.begin(0);
  p.cfg.escapeOnBlock = false;
  SensorView s = clearAhead();
  Motion m = p.step(s, 0.26f, 0);              // drifted ~15 deg left
  TEST_ASSERT_EQUAL(PH_LANE, p.phase());
  TEST_ASSERT_TRUE(m.l > m.r);                  // so it turns right, back onto the lane
  m = p.step(s, -0.26f, 0);                     // drifted right
  TEST_ASSERT_TRUE(m.r > m.l);
  m = p.step(s, 0, 0);                          // on heading: dead straight
  TEST_ASSERT_EQUAL_FLOAT(m.l, m.r);
}

// Lane mode: a WALL on the LiDAR ends the lane (back off -> U-turn); a narrow thing
// like a chair leg is steered round, not U-turned from.
void test_lane_mode_u_turns_at_a_wall_but_steers_round_a_leg(void) {
  Planner p; p.begin(0);
  p.cfg.escapeOnBlock = false;
  SensorView s = clearAhead();
  s.frontMm = 240; s.frontBlocked = 1;          // narrow, at stopMm
  s.bestGapMm = 2000; s.bestGapDeg = 40;
  Motion m = p.step(s, 0, 0);
  TEST_ASSERT_EQUAL(PH_LANE, p.phase());        // still cleaning
  TEST_ASSERT_TRUE(m.r > m.l);                  // going round it, toward the gap

  s.frontBlocked = 9;                           // the same range, but a wall
  p.step(s, 0, 0);
  TEST_ASSERT_EQUAL(PH_BACKUP, p.phase());      // -> back off, then U-turn
}

// One ToF: a real turn to the free side (the inner wheel reverses when close).
void test_one_tof_turns_to_the_free_side(void) {
  Planner p; p.begin(0);
  p.cfg.escapeOnBlock = false;
  SensorView s = clearAhead();
  s.tofRightMm = 90;                            // object on the right
  Motion m = p.step(s, 0, 0);
  TEST_ASSERT_EQUAL(PH_AVOID, p.phase());
  TEST_ASSERT_TRUE(m.r > 0 && m.l < 0);         // pivoting left, away from it

  Planner q; q.begin(0);
  q.cfg.escapeOnBlock = false;
  s = clearAhead();
  s.tofLeftMm = 90;                             // object on the left
  m = q.step(s, 0, 0);
  TEST_ASSERT_TRUE(m.l > 0 && m.r < 0);         // pivoting right
}

// Both ToFs on the same thing ahead: no swerve on the approach (the two sides cancel),
// then back off for the U-turn once it is inside stopMm.
void test_both_tofs_approach_straight_then_u_turn(void) {
  Planner p; p.begin(0);
  p.cfg.escapeOnBlock = false;
  SensorView s = clearAhead();
  s.tofLeftMm = 350; s.tofRightMm = 350;
  Motion m = p.step(s, 0, 0);
  TEST_ASSERT_EQUAL(PH_LANE, p.phase());
  TEST_ASSERT_EQUAL_FLOAT(m.l, m.r);            // straight at it
  s.tofLeftMm = 90; s.tofRightMm = 95;
  p.step(s, 0, 0);
  TEST_ASSERT_EQUAL(PH_BACKUP, p.phase());
}

static int runAll() {
  UNITY_BEGIN();
  RUN_TEST(test_drives_straight_down_a_clear_lane);
  RUN_TEST(test_obstacle_ahead_starts_a_lane_change);
  RUN_TEST(test_clear_lane_runs_dead_straight);
  RUN_TEST(test_obstacle_ahead_is_driven_around_not_reversed_from);
  RUN_TEST(test_it_leans_away_from_the_side_the_object_is_on);
  RUN_TEST(test_a_low_object_on_the_bumper_tof_steers_the_other_way);
  RUN_TEST(test_one_tof_alone_turns_it_away_at_once);
  RUN_TEST(test_both_tofs_seeing_a_wall_backs_off_for_a_u_turn);
  RUN_TEST(test_tof_beyond_the_trigger_distance_keeps_it_straight);
  RUN_TEST(test_avoid_turns_until_clear_then_follows_the_new_heading);
  RUN_TEST(test_lidar_wall_backs_off_then_follows_the_open_gap);
  RUN_TEST(test_the_closer_it_gets_the_harder_it_leans);
  RUN_TEST(test_backs_off_from_a_wide_object_neither_tof_can_see);
  RUN_TEST(test_a_narrow_object_at_the_same_range_is_still_driven_around);
  RUN_TEST(test_too_close_to_steer_falls_back_to_reversing);
  RUN_TEST(test_cliff_reverses_even_with_clear_front);
  RUN_TEST(test_a_lying_cliff_sensor_gives_up_instead_of_reversing_forever);
  RUN_TEST(test_completes_a_full_serpentine_lane_change);
  RUN_TEST(test_blocked_reverses_then_turns_to_open_space_and_drives_on);
  RUN_TEST(test_u_turns_alternate_so_it_marches_across_the_room);
  RUN_TEST(test_boxed_in_gives_up_instead_of_grinding);
  RUN_TEST(test_hugs_away_from_a_near_wall);
  RUN_TEST(test_stopped_when_complete);
  RUN_TEST(test_tof_alone_still_governs_when_lidar_is_silent);
  RUN_TEST(test_lane_mode_steers_back_onto_the_lane_heading);
  RUN_TEST(test_lane_mode_u_turns_at_a_wall_but_steers_round_a_leg);
  RUN_TEST(test_one_tof_turns_to_the_free_side);
  RUN_TEST(test_both_tofs_approach_straight_then_u_turn);
  return UNITY_END();
}

#ifdef ARDUINO
#include <Arduino.h>
void setup() { delay(2000); runAll(); }
void loop() {}
#else
int main(int, char**) { return runAll(); }
#endif
