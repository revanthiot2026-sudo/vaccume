#pragma once
// Autonomous coverage planner — pure logic, no Arduino calls, so `pio test` can
// drive it off-board with synthetic sensor data.
//
// Pattern: boustrophedon (serpentine), the same lawnmower pattern most robot
// vacuums use. Drive a straight lane until something blocks the way, back off,
// turn 90 degrees, shift across by one lane width, turn 90 degrees again, and
// run the next lane in the opposite direction.
//
//   lane 1  >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>> |
//                                          shift   v
//   lane 2  <<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<
//   v shift
//   lane 3  >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>
//
// When a lane cannot be started because the shift is also blocked, the planner
// gives up on the pattern and escapes toward the widest gap the LiDAR can see.

#include <stdint.h>
#include <math.h>

#ifndef PLANNER_PI
#define PLANNER_PI 3.14159265358979323846f
#endif

// Everything the planner is allowed to know about the world.
struct SensorView {
  uint16_t frontMm = 0;        // nearest LiDAR return in the forward cone (0 = nothing)
  uint16_t frontLeftMm = 0;    // LiDAR ~20-60 deg left
  uint16_t frontRightMm = 0;   // LiDAR ~20-60 deg right
  uint16_t tofLeftMm = 0;      // side ToF (0 = sensor absent / no reading)
  uint16_t tofRightMm = 0;
  bool cliffLeft = false;
  bool cliffRight = false;
  uint16_t bestGapMm = 0;      // range of the widest opening
  float bestGapDeg = 0;        // its bearing, -180..180, 0 = straight ahead
  uint8_t frontBlocked = 0;    // 5-degree sectors across the forward arc that are close
};

// Wheel velocities in mm/s, + = forward.
struct Motion {
  float l = 0, r = 0;
};

enum PlanPhase : uint8_t {
  PH_LANE,        // running a cleaning lane
  PH_BACKUP,      // reversing away from what blocked us
  PH_TURN_A,      // first 90 deg of the lane change
  PH_SHIFT,       // crossing to the next lane
  PH_TURN_B,      // second 90 deg; now facing back down the room
  PH_ESCAPE,      // boxed in: rotate toward the widest gap
  PH_STUCK,       // give up, tell the human
  PH_COMPLETE,    // covered the target area
  PH_AVOID        // one ToF saw something close: turning away from it on the spot
};

struct PlannerCfg {
  float cruiseMmps = 180;
  float turnMmps = 120;
  uint16_t stopMm = 250;       // obstacle distance that ends a lane
  uint16_t cliffStopMm = 0;    // unused placeholder; cliffs are boolean
  float laneWidthMm = 220;     // how far to shift between lanes
  float backupMm = 120;        // how far to reverse after a block
  uint8_t maxEscapes = 6;      // consecutive failed lane changes before STUCK
  // What to do once the reverse is done. true: turn toward open space and drive on
  // -- reverse, change direction, go forward. false: the serpentine lane change
  // (turn 90, shift one lane width, turn 90 back), which covers a room more evenly
  // but shuffles through two turns and a sideways crawl at every obstacle.
  bool escapeOnBlock = true;
  // Steering around obstacles rather than stopping for them. Reversing and turning
  // 90 degrees for every chair leg is slow and reads as the robot going in circles;
  // leaning past it keeps the lane straight and the robot moving forward.
  uint16_t veerMm = 450;       // start leaning away at this range
  uint16_t minTurnMm = 120;    // inside this there is no room to steer: reverse
  float veerGain = 0.6f;       // how hard to lean. 0 = never steer, straight on
  // ToF trigger. Closer than this on ONE ToF: turn away from it on the spot, at once,
  // until it is clear, then drive on in the new direction. On BOTH: back off and turn
  // round. Live-tunable (/set?k=tofavoid).
  uint16_t tofAvoidMm = 100;
  // Sectors of the forward arc that must be blocked before the robot stops trying to
  // steer round and backs off instead. The arc is +/-30 degrees, so 13 sectors wide:
  // 1-2 is a chair leg the veer will clear, 5 is something as wide as the robot.
  uint8_t wallSectors = 5;
  // Lanes hold the heading they started on, like a real robot vacuum's. Without it
  // nothing pulled the robot back after a lean or a slipped step, so "straight" lanes
  // came out as arcs and neighbouring lanes crossed or left stripes. Bias per radian
  // of error, capped at holdMax so it corrects, not swerves.
  float holdGain = 1.5f;
  float holdMax = 0.5f;
};

class Planner {
 public:
  PlannerCfg cfg;

  void begin(float headingRad) {
    phase_ = PH_LANE;
    turnLeft_ = true;
    escapes_ = 0;
    lanes_ = 0;
    segStart_ = 0;
    targetHeading_ = headingRad;
    blockedReason_ = 0;
  }

  PlanPhase phase() const { return phase_; }
  uint8_t lanes() const { return lanes_; }
  uint8_t escapes() const { return escapes_; }

  // Immediate danger: a cliff, or something practically touching the front.
  // Checked before anything else and on every tick.
  static bool emergency(const SensorView& s, const PlannerCfg& c) {
    if (s.cliffLeft || s.cliffRight) return true;
    if (s.frontMm && s.frontMm < c.stopMm / 3) return true;
    return false;
  }

  // travelledMm: distance covered since the last call to resetSegment(), used to
  // measure the backup and the lane shift. headingRad: current pose heading.
  Motion step(const SensorView& s, float headingRad, float travelledMm) {
    const bool cliff = s.cliffLeft || s.cliffRight;
    // The side ToFs point forward-ish and are the only obstacle sense if the LiDAR
    // is silent, so they stop the robot too — not just the LiDAR cone.
    const bool frontBlocked = (s.frontMm && s.frontMm < cfg.stopMm) ||
                              (s.tofLeftMm && s.tofLeftMm < cfg.stopMm) ||
                              (s.tofRightMm && s.tofRightMm < cfg.stopMm);

    switch (phase_) {
      case PH_LANE: {
        // Reverse only when there is genuinely no room to steer out of it. Anything
        // further off than minTurnMm gets driven around, not backed away from.
        // Close on ONE side is normal - that is a wall, and the answer is to lean
        // away and keep going. Only reverse when the way forward is shut.
        //
        // The width test is what stops the robot walking into things it cannot lean
        // past. Without it the ONLY reverse trigger was something inside minTurnMm
        // (120 mm), so a wide object dead ahead - one sitting between the two ToFs,
        // where neither of them can see it - was handed to the veer steering, which
        // leaned at it all the way in and never backed off.
        //
        // The ToFs face FORWARD on this robot and are its only eyes when the LiDAR is
        // silent. These tests used to read the LiDAR alone (plus "both ToFs under
        // 120 mm"), so with no LiDAR an object seen by one ToF was only leaned at, and
        // the robot drove straight into it. Now either ToF counts as "ahead".
        auto near = [](uint16_t d, uint16_t lim) { return d && d < lim; };
        const bool tofL = near(s.tofLeftMm, cfg.tofAvoidMm), tofR = near(s.tofRightMm, cfg.tofAvoidMm);
        const bool tooClose = near(s.frontMm, cfg.minTurnMm);
        // Wide = a wall or big object: the LiDAR sees it across many sectors, or BOTH
        // ToFs see it at once. Turning on the spot cannot clear that - back off, then
        // head for open space (or turn round). Anything narrower on the LiDAR (a chair
        // leg) is driven round by steerAlongLane() instead.
        const bool tooWide  = (near(s.frontMm, cfg.stopMm) && s.frontBlocked >= cfg.wallSectors) ||
                              (tofL && tofR);
        const bool cornered = tooClose || tooWide;
        if (cliff || cornered) {
          blockedReason_ = cliff ? 'C' : 'F';
          enter(PH_BACKUP, travelledMm, headingRad);
          return {-cfg.turnMmps, -cfg.turnMmps};
        }
        // ONE ToF: turn away from that side right now. Left sensor -> turn right,
        // right sensor -> turn left.
        if (tofL || tofR) {
          avoidLeft_ = tofR;
          avoidFrom_ = headingRad;
          enter(PH_AVOID, travelledMm, headingRad);
          return pivot(avoidLeft_);
        }
        // A decent clear run means it is not boxed in any more, so stop counting
        // down to STUCK. Without this the escapes only ever accumulate.
        if (travelledMm - segStart_ >= cfg.laneWidthMm) escapes_ = 0;
        return steerAlongLane(s, headingRad);
      }

      case PH_BACKUP: {
        // A cliff sensor that never clears used to reverse the robot forever: this
        // returned "keep retreating" unconditionally, and the STUCK path below only
        // counts failed *escapes*, so it was unreachable from here. The robot drove
        // backwards across the room until it hit something. Past a few backup
        // lengths the floor is not the problem, the sensor is — stop and name it.
        if (cliff) {
          if (travelledMm - segStart_ >= cfg.backupMm * 4) { phase_ = PH_STUCK; return {0, 0}; }
          return {-cfg.turnMmps, -cfg.turnMmps};
        }
        if (travelledMm - segStart_ >= cfg.backupMm) {
          lanes_++;
          // The LiDAR sees an opening off to one side: pick that direction and follow
          // it, whichever mode. (Not one roughly straight ahead - that is where the
          // thing it just backed away from is.)
          if (s.bestGapMm && fabsf(s.bestGapDeg) > 20.0f) {
            if (++escapes_ >= cfg.maxEscapes) { phase_ = PH_STUCK; return {0, 0}; }
            targetHeading_ = wrap(headingRad + s.bestGapDeg * PLANNER_PI / 180.0f);
            enter(PH_ESCAPE, travelledMm, headingRad);
            return turnToward(headingRad);
          }
          if (cfg.escapeOnBlock) {
            // Reversed far enough: face open space and drive on.
            if (++escapes_ >= cfg.maxEscapes) { phase_ = PH_STUCK; return {0, 0}; }
            targetHeading_ = wrap(headingRad + escapeBearing(s));
            enter(PH_ESCAPE, travelledMm, headingRad);
          } else {
            // A boustrophedon needs the U-turn to alternate: left at one end of the
            // room, right at the other. Picking the side from the ToFs every time
            // (as this did) turns the robot straight back into the lane it has just
            // finished. Only the FIRST turn chooses, by whichever side has room.
            if (lanes_ <= 1 && s.tofLeftMm && s.tofRightMm) turnLeft_ = s.tofLeftMm > s.tofRightMm;
            else turnLeft_ = !turnLeft_;
            targetHeading_ = wrap(headingRad + (turnLeft_ ? PLANNER_PI / 2 : -PLANNER_PI / 2));
            enter(PH_TURN_A, travelledMm, headingRad);
          }
          return turnToward(headingRad);
        }
        return {-cfg.turnMmps, -cfg.turnMmps};
      }

      case PH_TURN_A: {
        if (facing(headingRad)) {
          enter(PH_SHIFT, travelledMm, headingRad);
          return {cfg.cruiseMmps, cfg.cruiseMmps};
        }
        return turnToward(headingRad);
      }

      case PH_SHIFT: {
        if (cliff || frontBlocked) {
          // Cannot cross to the next lane: the room ends here, or furniture is in
          // the way. Try to escape rather than grinding against it.
          if (++escapes_ >= cfg.maxEscapes) { phase_ = PH_STUCK; return {0, 0}; }
          enter(PH_ESCAPE, travelledMm, headingRad);
          targetHeading_ = wrap(headingRad + s.bestGapDeg * PLANNER_PI / 180.0f);
          return turnToward(headingRad);
        }
        if (travelledMm - segStart_ >= cfg.laneWidthMm) {
          targetHeading_ = wrap(headingRad + (turnLeft_ ? PLANNER_PI / 2 : -PLANNER_PI / 2));
          enter(PH_TURN_B, travelledMm, headingRad);
          return turnToward(headingRad);
        }
        return {cfg.cruiseMmps, cfg.cruiseMmps};
      }

      case PH_TURN_B: {
        if (facing(headingRad)) {
          escapes_ = 0;                       // a clean lane change resets the count
          enter(PH_LANE, travelledMm, headingRad);
          return {cfg.cruiseMmps, cfg.cruiseMmps};
        }
        return turnToward(headingRad);
      }

      case PH_AVOID: {
        // Turning on the spot, away from what one ToF saw. Done once that sensor is
        // clear and we have turned a little past it (~20 deg); then drive on, holding
        // the NEW heading. Still not clear after ~120 deg: it is bigger than it looked
        // - back off and turn round instead.
        if (cliff) { blockedReason_ = 'C'; enter(PH_BACKUP, travelledMm, headingRad); return {-cfg.turnMmps, -cfg.turnMmps}; }
        const uint16_t seen = avoidLeft_ ? s.tofRightMm : s.tofLeftMm;
        const bool clear = !seen || seen > cfg.tofAvoidMm * 2;
        const float turned = fabsf(wrap(headingRad - avoidFrom_));
        if (clear && turned > 0.35f) {
          targetHeading_ = headingRad;
          enter(PH_LANE, travelledMm, headingRad);
          return {cfg.cruiseMmps, cfg.cruiseMmps};
        }
        if (turned > 2.1f) {
          blockedReason_ = 'F';
          enter(PH_BACKUP, travelledMm, headingRad);
          return {-cfg.turnMmps, -cfg.turnMmps};
        }
        return pivot(avoidLeft_);
      }

      case PH_ESCAPE: {
        if (cliff) return {-cfg.turnMmps, -cfg.turnMmps};
        if (facing(headingRad)) {
          enter(PH_LANE, travelledMm, headingRad);
          return {cfg.cruiseMmps, cfg.cruiseMmps};
        }
        return turnToward(headingRad);
      }

      case PH_STUCK:
      case PH_COMPLETE:
      default:
        return {0, 0};
    }
  }

  void markComplete() { phase_ = PH_COMPLETE; }
  char blockedReason() const { return blockedReason_; }

 private:
  PlanPhase phase_ = PH_LANE;
  bool turnLeft_ = true;
  bool avoidLeft_ = false;     // PH_AVOID: turning left (object was on the right)
  float avoidFrom_ = 0;        // heading when the avoid turn began
  uint8_t escapes_ = 0, lanes_ = 0;
  float segStart_ = 0, targetHeading_ = 0;
  char blockedReason_ = 0;

  void enter(PlanPhase p, float travelledMm, float) {
    phase_ = p;
    segStart_ = travelledMm;
  }

  static float wrap(float a) {
    while (a > PLANNER_PI) a -= 2 * PLANNER_PI;
    while (a < -PLANNER_PI) a += 2 * PLANNER_PI;
    return a;
  }

  float headingError(float headingRad) const { return wrap(targetHeading_ - headingRad); }
  bool facing(float headingRad) const { return fabsf(headingError(headingRad)) < 0.12f; }  // ~7 deg

  // Which way out: the widest opening the LiDAR found, else away from the tighter
  // side, else simply the other way from last time so it cannot rock in place.
  float escapeBearing(const SensorView& s) {
    if (s.bestGapMm && fabsf(s.bestGapDeg) > 5.0f) return s.bestGapDeg * PLANNER_PI / 180.0f;
    if (s.tofLeftMm && s.tofRightMm && s.tofLeftMm != s.tofRightMm) turnLeft_ = s.tofLeftMm > s.tofRightMm;
    else turnLeft_ = !turnLeft_;
    return turnLeft_ ? PLANNER_PI / 2 : -PLANNER_PI / 2;
  }

  // Spin on the spot. Left = counter-clockwise: right wheel forward, left back.
  Motion pivot(bool left) const {
    return left ? Motion{-cfg.turnMmps, cfg.turnMmps} : Motion{cfg.turnMmps, -cfg.turnMmps};
  }

  Motion turnToward(float headingRad) const {
    return headingError(headingRad) > 0 ? Motion{-cfg.turnMmps, cfg.turnMmps}
                                        : Motion{cfg.turnMmps, -cfg.turnMmps};
  }

  // 0 at `far`, 1 at `near` or closer. One shape for every "how hard do I lean".
  static float urgency(uint16_t dist, uint16_t near, uint16_t far) {
    if (!dist || dist >= far || far <= near) return 0.0f;
    return dist <= near ? 1.0f : (float)(far - dist) / (float)(far - near);
  }

  // Straight down the lane while it is clear; lean past whatever is ahead as it
  // closes. bias: +1 = hard left, -1 = hard right, 0 = dead straight.
  Motion steerAlongLane(const SensorView& s, float headingRad) const {
    // Default: steer back onto the lane's heading.
    float bias = headingError(headingRad) * cfg.holdGain;
    bias = bias > cfg.holdMax ? cfg.holdMax : bias < -cfg.holdMax ? -cfg.holdMax : bias;

    // LiDAR ahead (something narrow - a wall is a U-turn, see PH_LANE): lean toward
    // the widest opening it can find.
    const float fu = urgency(s.frontMm, cfg.minTurnMm, cfg.veerMm);
    if (fu > 0) {
      float dir;
      if (s.bestGapMm) {
        dir = s.bestGapDeg / 45.0f;
      } else {                                   // no clear run: use the quarters
        const uint16_t L = s.frontLeftMm ? s.frontLeftMm : 8000;
        const uint16_t R = s.frontRightMm ? s.frontRightMm : 8000;
        dir = (L > R) ? 1.0f : -1.0f;
      }
      dir = dir > 1.0f ? 1.0f : dir < -1.0f ? -1.0f : dir;
      bias = dir * fu;
    }

    // The ToFs act on their own, crisply, in PH_LANE/PH_AVOID (turn away at
    // tofAvoidMm) - no gradual lean here, so the robot runs straight until then.
    const float turn = cfg.cruiseMmps * cfg.veerGain * bias;
    return {cfg.cruiseMmps - turn, cfg.cruiseMmps + turn};
  }
};
