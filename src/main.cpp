// AI-Based Adaptive Vacuum Cleaner — ESP32 firmware.
//
// Exposes a small HTTP API on the LAN; the web app polls it through the Node
// proxy and mirrors telemetry into Firestore. No Firebase credentials live here.
//
//   GET /info           public: {"id": MACHINE_ID, ...} — lets the app find this robot by ID
//   GET /state          telemetry JSON (drives every screen in the app)
//   GET /scan           72 x 5-degree LiDAR sectors, mm
//   GET /map            the occupancy + coverage grid the robot has built
//   GET /cloud?url=..   where to report in to, so a deployed app can reach it
//   cmd=cal:mask        learn which LiDAR bearings look at the robot's own body
//   GET /cmd?c=...      start (brushes+vacuum only) | stop (everything) | auto (drive itself)
//                       home | dock | manual:forward|backward|left|right|stop
//   GET /set?k=..&v=..  runtime tuning: brush, side, cruise, manual, turn, accel, autostop,
//                       tofstop, invl, invr, line, linelow, avoid, vac, tz
//   GET /sched          list / write the on-board cleaning schedule
//   GET /               human-readable status page
//
// Everything except /info needs HTTP Basic auth: user MACHINE_ID, password
// MACHINE_PASS (include/secrets.h). The app's Connect Robot screen asks for both.

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <VL53L0X.h>
#include <FastAccelStepper.h>
#include <Preferences.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>

#include "config.h"
#include "secrets.h"
#include "ydlidar.h"
#include "gridmap.h"
#include "planner.h"
#include <time.h>

// --------------------------------------------------------------------- state
enum Mode { IDLE, CLEANING, RETURNING, MANUAL, DOCKED, FAULT };
static const char* MODE_NAME[] = {"IDLE", "CLEANING", "RETURNING", "MANUAL", "DOCKED", "FAULT"};

Mode mode = DOCKED;
String navText = "Docked";
String faultText = "";

// Step pulses come from the ESP32's pulse hardware, not from loop(). With
// AccelStepper, loop() had to call runSpeed() every ~1 ms; Wi-Fi, the web server
// and the ToF reads regularly held it for tens of ms, so the wheels stuttered and
// stalled. Here nothing in loop() can starve a motor.
FastAccelStepperEngine engine;
FastAccelStepper* left = nullptr;
FastAccelStepper* right = nullptr;
VL53L0X tofL, tofR;
bool tofLok = false, tofRok = false;
uint16_t tofBadL = 0, tofBadR = 0;   // consecutive unusable I2C reads per sensor
YDLidar lidar;
// The room the robot has mapped, and which of it has been driven over. Built from
// LiDAR revolutions as it goes; the pose is matched back against it so open-loop
// stepper odometry cannot drift away unchecked.
GridMap gmap;
uint32_t mapRev = 0;          // last revolution folded into the map
uint32_t mapFixes = 0;        // times the scan match moved the pose
WebServer server(80);

// Pose in mm from the dock, heading in radians (0 = +X).
float poseX = 0, poseY = 0, poseTh = 0;
long lastL = 0, lastR = 0;
float areaM2 = 0;
uint32_t runStartMs = 0, elapsedS = 0;
uint16_t distL = 0, distR = 0;
bool lineL = false, lineR = false;
bool vacuumOn = false;        // the relay is energised right now
bool vacuumWanted = false;    // ... and the run asked for suction at all
bool vacActiveLow = RELAY_ACTIVE_LOW;   // which level closes this particular board
uint32_t vacTestUntil = 0;              // relay pin square-wave test, see test:vac
uint32_t maskCalUntil = 0;              // learning which sectors are the robot itself
bool brushOn = false;      // brushes/vacuum run independently of the wheels
String manualDir = "stop";

// Runtime-tunable (the app's Hardware screen can push these via /set).
int brushPwm = BRUSH_PWM, sidePwm = SIDE_BRUSH_PWM, tofStopMm = TOF_STOP_MM;
float cruiseMmps = CRUISE_MMPS;
float manualMmps = MANUAL_MMPS;
float accelMmps2 = ACCEL_MMPS2;

// Brush PWM is ramped instead of switched on hard: a standing start on two BO
// motors is a current spike on the same battery the stepper drivers feed from,
// and the wheels lose torque exactly when the brushes bite.
int brushTgtA = 0, brushTgtB = 0, brushNowA = 0, brushNowB = 0;

// Motor direction, kept in flash so the robot stays calibrated across reboots.
Preferences prefs;
bool invL = INVERT_LEFT_DEFAULT, invR = INVERT_RIGHT_DEFAULT;
// Two independent mounting facts, not one. Tying them together meant correcting the
// ToF handedness silently spun the LiDAR's idea of "ahead" round to face backwards.
bool lidarFlipped = LIDAR_FLIPPED_DEFAULT;   // LiDAR 0 deg faces the robot's back
bool sidesSwapped = SIDES_SWAPPED_DEFAULT;   // ToF/cliff "left" is on the right
bool lineOn = LINE_SENSORS_FITTED;
bool lineActiveLow = LINE_ACTIVE_LOW;   // which level means "drop" — depends on the module
bool avoidOn = true;                    // obstacle avoidance during cleaning
bool vacWithStart = true;               // Start Cleaning also fires the vacuum relay

// Line sensors are debounced: a single noisy sample (the brush motors starting is
// enough) used to trigger the avoid manoeuvre and spin the robot in circles.
bool lineRawL = false, lineRawR = false;
uint8_t lineCntL = 0, lineCntR = 0;
uint8_t avoidStreak = 0;          // consecutive avoids with no clear run between
uint32_t freeSince = 0;
uint32_t brushTestUntil = 0;

// --- autonomy ---
Planner planner;
float travelledMm = 0;              // absolute distance driven, for the planner
bool lidarOk = false;
// Raw bytes off UART2, counted before the parser sees them. packets/bad only move
// once a 0x55 0xAA header is found, so without this a dead wire and a wrong baud
// rate look identical from the app: both sit at zero.
uint32_t lidarBytes = 0;
// Where the robot reports in, and how that is going. Empty = LAN only.
String cloudUrl = CLOUD_URL;
uint32_t cloudOk = 0, cloudFail = 0;
int cloudCode = 0;                   // last HTTP status, surfaced in /state
// Single command handed from the network core to the driving core. One slot is
// enough: the server sends at most one per check-in and loop() collects it in ms.
static char cloudPending[64] = {0};
static volatile bool cloudHasCmd = false;
uint16_t veerMm = VEER_MM, minTurnMm = MIN_TURN_MM;
// Turn speed was the one wheel speed with no runtime knob, so a robot whose
// weaker motor cannot manage it stalls on every turn no matter how far `cruise`
// is wound down - and turning is where a stepper needs the most torque.
float turnMmps = TURN_MMPS;
// true: blocked -> reverse, turn toward open space, drive on.
// false: the serpentine lane change, which covers a room more evenly.
bool escapeOnBlock = false;
uint8_t wallSectors = 5;      // forward sectors blocked before backing off
float veerGain = VEER_GAIN;
uint8_t lidarRaw[32] = {0};    // newest 32 bytes off the wire, for /state
uint32_t lidarRawI = 0;
uint32_t lidarBaud = 115200;   // X2 is 115200; X3/X4 are 128000
uint32_t lastRevMs = 0, lastRevCount = 0;
int autoStopMm = AUTO_STOP_MM;
int tzMinutes = TZ_MINUTES;         // local time offset, for the schedule clock
bool clockOk = false;
// One run per minute, with the latch released as soon as that minute passes.
// This used to be a bare `lastFiredKey` holding the minute a run last STARTED, and
// nothing ever cleared it: a daily schedule fired once and was silently dead from
// then on, because the next day the key matched again and checkSchedule() returned
// before it ever looked at the slots.
struct MinuteLatch {
  int minute = -1;
  bool fired = false;
  bool blocked(int key) {                    // already started something this minute?
    if (key != minute) { minute = key; fired = false; }
    return fired;
  }
  void mark() { fired = true; }
} schedLatch;

struct Sched { uint8_t en = 0, hh = 0, mm = 0, days = 0, once = 0; };  // days: bit0=Sun..bit6=Sat, 0 = daily
Sched scheds[SCHED_MAX];

uint32_t loopMaxUs = 0, loopMaxUsLast = 0, lastLoopUs = 0;   // worst gap between loop() passes

// Avoidance sub-state
uint32_t avoidUntil = 0;
float avoidL = 0, avoidR = 0;

// ------------------------------------------------------------------ actuators
// Arduino-ESP32 core 3.x: ledcAttach(pin, freq, bits) and ledcWrite(pin, duty).
// 4 kHz, not 20: the L298N switches slowly, so at 20 kHz a low duty cycle mostly
// vanishes in transition time and the motor cannot start. A little whine is the price.
#define PWM_HZ   4000
#define PWM_BITS 8

uint32_t brushKickUntil = 0;

void brushes(bool on) {
  digitalWrite(PIN_IN1, on ? HIGH : LOW);
  digitalWrite(PIN_IN2, LOW);
  digitalWrite(PIN_IN3, on ? HIGH : LOW);
#if PIN_IN4 >= 0
  digitalWrite(PIN_IN4, LOW);
#endif
  const bool wasOff = (brushTgtA == 0 && brushTgtB == 0);
  brushTgtA = on ? brushPwm : 0;
  brushTgtB = on ? sidePwm : 0;
  if (!on) {                       // stopping is immediate
    brushNowA = brushNowB = 0;
    brushKickUntil = 0;
    ledcWrite(PIN_ENA, 0);
    ledcWrite(PIN_ENB, 0);
  } else if (wasOff) {
    // Kick-start: a DC motor through an L298N will not break static friction at a
    // low duty cycle (the driver drops ~2 V and eats short pulses). Full power for
    // 200 ms gets it turning, then brushRamp() eases down to the quiet speed.
    brushNowA = brushNowB = 255;
    ledcWrite(PIN_ENA, 255);
    ledcWrite(PIN_ENB, 255);
    brushKickUntil = millis() + 200;
  }
}

// Call often: after the kick, walks the brush PWM toward its target so the motors
// settle over ~0.7 s instead of jumping.
void brushRamp() {
  if (brushKickUntil && millis() < brushKickUntil) return;
  brushKickUntil = 0;
  const int STEP = 4;
  if (brushNowA != brushTgtA) { brushNowA += constrain(brushTgtA - brushNowA, -STEP, STEP); ledcWrite(PIN_ENA, brushNowA); }
  if (brushNowB != brushTgtB) { brushNowB += constrain(brushTgtB - brushNowB, -STEP, STEP); ledcWrite(PIN_ENB, brushNowB); }
}

// The relay itself.
static void vacuumRelay(bool on) {
  if (on == vacuumOn) return;                 // never re-drive a relay needlessly
  vacuumOn = on;
  digitalWrite(PIN_VAC_RELAY, (vacActiveLow ? !on : on) ? HIGH : LOW);
}

// Drive the pin to the de-energised level for the CURRENT polarity. Used when the
// polarity setting changes, so the relay follows immediately instead of staying
// stuck in whatever state the old setting left it in.
static void vacuumReassert() {
  const bool on = vacuumOn;
  vacuumOn = !on;                             // force vacuumRelay past its no-op guard
  vacuumRelay(on);
}

// Asking for suction. Whether the relay actually closes is decided by
// vacuumFollowWheels() - switching it off here is immediate, switching it on only
// arms it.
void vacuum(bool on) {
  vacuumWanted = on;
  if (!on) vacuumRelay(false);
}

// Suction follows the wheels. It used to be energised for the whole run: the motor
// roared away while the robot sat parked, docked, or stuck, flattening the battery
// and picking up nothing. VAC_HOLD_MS rides through the brief stops inside a lane
// change so the relay is not cycled dozens of times a minute.
void vacuumFollowWheels() {
  static uint32_t stillSince = 0;
  const bool moving = (left && left->isRunning()) || (right && right->isRunning());
  if (moving) stillSince = 0;
  else if (!stillSince) stillSince = millis();
  const bool settling = stillSince && (millis() - stillSince) < VAC_HOLD_MS;
  vacuumRelay(vacuumWanted && (moving || settling));
}

// Wheel speed in mm/s -> step pulses per second.
static inline float mmToSteps(float mm) { return mm * STEPS_PER_REV / (WHEEL_DIA_MM * PI); }

// Both A4988 EN pins are tied to one GPIO, and FastAccelStepper drives an enable
// pin per stepper with no idea another stepper uses the same one (enableOutputs /
// disableOutputs just write the pin). With setAutoEnable on both, whichever wheel
// stops first pulls EN high 300 ms later and cuts power to the other one mid-move
// -- intermittently, depending on which stopped when. Owned here instead: on while
// either wheel is commanded, off once both have been still for a moment.
static uint32_t stepperIdleAt = 0;

void steppersOn() {
#if PIN_STEPPER_EN >= 0
  digitalWrite(PIN_STEPPER_EN, LOW);          // A4988 EN is active LOW
  stepperIdleAt = 0;
#endif
}

// Called from loop(). Keeps the 300 ms hold-off that stops a quick tap chattering
// the drivers, and the de-energise-at-rest that stops L298N noise creeping them.
void stepperPower() {
#if PIN_STEPPER_EN >= 0
  if ((left && left->isRunning()) || (right && right->isRunning())) { stepperIdleAt = 0; return; }
  if (!stepperIdleAt) { stepperIdleAt = millis(); return; }
  if (millis() - stepperIdleAt > 300) digitalWrite(PIN_STEPPER_EN, HIGH);
#endif
}

// Velocity control: ramp this wheel to `mmps` (+ forward, 0 = ramp to a stop).
// Reversing decelerates through zero first — the library handles the profile.
static void wheel(FastAccelStepper* s, float mmps) {
  if (!s) return;
  s->setAcceleration((int32_t)mmToSteps(accelMmps2));
  const float sps = fabsf(mmToSteps(mmps));
  if (sps < 1.0f) { s->stopMove(); return; }
  steppersOn();                        // EN low before the first pulse, not after
  s->setSpeedInHz((uint32_t)sps);
  if (mmps > 0) s->runForward(); else s->runBackward();
}

// Both wheels in mm/s, + forward. Behaviours call this every 20 ms with the same
// numbers, so only a *change* reaches the motors — re-issuing a move each tick
// would keep restarting the ramp.
float cmdL = NAN, cmdR = NAN;
void drive(float l, float r) {
  if (l == cmdL && r == cmdR) return;
  cmdL = l; cmdR = r;
  // Which physical motor is on the robot's LEFT depends on which end of the chassis
  // leads. Reversing the drive direction moved the wheel wired as "left" onto the
  // right of travel, and this did not follow: every turn came out mirrored, so the
  // planner steered into obstacles instead of away, and - worse - updateOdometry()
  // computed the heading from (dr - dl) with the wrong sign, so the pose span round
  // the wrong way and every scan was folded into the map at a wrong angle.
  const float toL = sidesSwapped ? r : l;
  const float toR = sidesSwapped ? l : r;
  wheel(left, invL ? -toL : toL);
  wheel(right, invR ? -toR : toR);
}
void halt() { drive(0, 0); }

// Odometry counts in "robot forward" space, so re-baseline it whenever a direction
// flag flips — otherwise the pose jumps by the whole distance travelled so far.
// Raw counters read back in the robot's own frame: same swap as drive().
static void wheelCounts(long& l, long& r) {
  const long a = left->getCurrentPosition() * (invL ? -1 : 1);
  const long b = right->getCurrentPosition() * (invR ? -1 : 1);
  l = sidesSwapped ? b : a;
  r = sidesSwapped ? a : b;
}

void syncOdom() {
  if (!left || !right) return;
  wheelCounts(lastL, lastR);
}

void setInvert(bool leftMotor, bool on) {
  halt();
  if (leftMotor) invL = on; else invR = on;
  prefs.putBool(leftMotor ? "invl" : "invr", on);
  syncOdom();
  cmdL = cmdR = NAN;                 // force the next drive() through, cache is stale
}

void cleaningLoad(bool on) { brushes(on); vacuum(on); }

// ------------------------------------------------------------------- odometry
void updateMap();                    // defined below, called from the sensor tick
bool driveTo(float tx, float ty, const char* what);   // point navigator, defined below

void updateOdometry() {
  const float MM_PER_STEP = (WHEEL_DIA_MM * PI) / STEPS_PER_REV;
  if (!left || !right) return;
  long l, r;
  wheelCounts(l, r);
  float dl = (l - lastL) * MM_PER_STEP;
  float dr = (r - lastR) * MM_PER_STEP;
  lastL = l; lastR = r;
  if (dl == 0 && dr == 0) return;

  float d = (dl + dr) * 0.5f;
  poseTh += (dr - dl) / WHEEL_BASE_MM;
  while (poseTh > PI) poseTh -= TWO_PI;
  while (poseTh < -PI) poseTh += TWO_PI;
  poseX += d * cosf(poseTh);
  poseY += d * sinf(poseTh);

  travelledMm += fabsf(d);

  // Swept area: only count forward travel while actually cleaning.
  if (mode == CLEANING && d > 0) areaM2 += (d * 0.001f) * 0.25f;   // 250 mm cleaning width
}

// -------------------------------------------------------------------- sensors
// readRangeContinuousMillimeters() spins in a while() until the sensor has a new
// sample — up to 50 ms each, every call. Only read once the sample is already there.
static bool tofReady(VL53L0X& t) { return (t.readReg(VL53L0X::RESULT_INTERRUPT_STATUS) & 0x07) != 0; }

// A cliff has to persist for several samples before we believe it.
static void debounceLine(bool raw, bool& stable, uint8_t& cnt) {
  if (raw == stable) { cnt = 0; return; }
  if (++cnt >= LINE_STABLE_READS) { stable = raw; cnt = 0; }
}

// A VL53L0X reads back 0xFFFF when the I2C transfer itself fails, and the driver
// does not always flag that as a timeout. 0xFFFF is not a distance: passed straight
// through it tells the planner "65 metres of clear air" from a sensor that has gone
// silent, so the robot drives into exactly the low obstacles the ToFs exist to catch.
// Long unshielded I2C runs next to switching motors produce this constantly.
static const uint16_t TOF_MAX_MM    = 8190;   // the part's own out-of-range value
static const uint16_t TOF_BLANK_AT  = 5;      // failures in a row before we stop trusting it
static const uint16_t TOF_REVIVE_AT = 100;    // ... and before we power-cycle it (~5 s)

// Pull the sensor's XSHUT low and bring it back up. It boots at 0x29; the other
// sensor has already been moved to 0x30/0x31, so there is no clash on the bus.
static bool tofRevive(VL53L0X& t, int xshut, uint8_t addr) {
  digitalWrite(xshut, LOW);
  delay(5);
  digitalWrite(xshut, HIGH);
  delay(5);
  t.setTimeout(250);
  if (!t.init()) return false;
  t.setAddress(addr);
  t.startContinuous(50);
  return true;
}

// `bad` counts only real failures: a sensor that simply has no new measurement yet
// is normal and must not count, or a healthy sensor gets blanked every few ticks.
//
// A sensor that has dropped off the bus is polled RARELY, not every tick. Reading a
// device that is not there costs an I2C timeout each time - milliseconds of stalled
// loop, and a Wire error logged 18 times a second, which is what the first version
// of this did to a robot with one ToF unplugged.
static void tofSample(VL53L0X& t, bool& ok, uint16_t& out, uint16_t& bad, int xshut, uint8_t addr) {
  if (!ok) {                                   // known dead: retry occasionally, quietly
    if (++bad < TOF_REVIVE_AT) return;
    bad = 0;
    ok = tofRevive(t, xshut, addr);
    if (!ok) out = 0;
    return;
  }
  // 0xFF back from the status register is a failed transfer, not a status: the
  // low bits would read as "measurement ready" and send us on to read garbage.
  const uint8_t st = t.readReg(VL53L0X::RESULT_INTERRUPT_STATUS);
  if (st == 0xFF) { if (++bad >= TOF_BLANK_AT) { out = 0; ok = false; bad = 0; } return; }
  if (!(st & 0x07)) return;                    // measurement still in flight
  const uint16_t v = t.readRangeContinuousMillimeters();
  if (!t.timeoutOccurred() && v <= TOF_MAX_MM) { bad = 0; out = v; return; }
  if (++bad >= TOF_BLANK_AT) { out = 0; ok = false; bad = 0; }
}

void readSensors() {
  tofSample(tofL, tofLok, distL, tofBadL, PIN_TOF_L_XSHUT, 0x30);
  tofSample(tofR, tofRok, distR, tofBadR, PIN_TOF_R_XSHUT, 0x31);
  lineRawL = (digitalRead(PIN_LINE_L) == LOW) == lineActiveLow;
  lineRawR = (digitalRead(PIN_LINE_R) == LOW) == lineActiveLow;
  debounceLine(lineRawL, lineL, lineCntL);
  debounceLine(lineRawR, lineR, lineCntR);
}

float batteryVolts() {
#if PIN_BATT_ADC < 0
  return 0;
#else
  // 64 samples smooths the ESP32's noisy SAR ADC; 3.3 V ref over 12 bits.
  uint32_t acc = 0;
  for (int i = 0; i < 64; i++) acc += analogRead(PIN_BATT_ADC);
  return (acc / 64.0f) * (3.3f / 4095.0f) * BATT_DIVIDER;
#endif
}

int batteryPercent() {
  float v = batteryVolts();
  if (v <= 0.5f) return 0;                       // divider not wired
  float p = (v - BATT_EMPTY_V) / (BATT_FULL_V - BATT_EMPTY_V) * 100.0f;
  return (int)constrain(p, 0.0f, 100.0f);
}

// ------------------------------------------------------------------ behaviour
// Anything closer than this on either ToF, a lidar return dead ahead, or a line
// sensor over a drop, triggers a back-up-and-turn.
bool cliff() { return lineOn && (lineL || lineR); }

// Sensors as the robot experiences them, not as they happen to be wired. The ToF
// and cliff pairs are on fixed pins; when the chassis leads with the other end they
// are on the opposite sides of travel, and anything that picks a direction from them
// (which way to swerve, which way to escape) has to read them through here.
static inline uint16_t tofLeft()   { return sidesSwapped ? distR : distL; }
static inline uint16_t tofRight()  { return sidesSwapped ? distL : distR; }
static inline bool cliffLeftSide()  { return sidesSwapped ? lineR : lineL; }
static inline bool cliffRightSide() { return sidesSwapped ? lineL : lineR; }

// Says *which* sensor stopped the robot. Without this, a single lying sensor is
// indistinguishable from a firmware bug — you just see the robot shuffling.
char blockedBy[48] = "";

bool blocked() {
  blockedBy[0] = '\0';
  if (!avoidOn) return false;
  if (cliff()) {
    snprintf(blockedBy, sizeof blockedBy, "cliff sensor %s",
             lineL && lineR ? "both" : cliffLeftSide() ? "left" : "right");
    return true;
  }
  if (tofLeft()  && tofLeft()  < tofStopMm) { snprintf(blockedBy, sizeof blockedBy, "ToF left %u mm", tofLeft()); return true; }
  if (tofRight() && tofRight() < tofStopMm) { snprintf(blockedBy, sizeof blockedBy, "ToF right %u mm", tofRight()); return true; }
  const uint16_t ahead = lidar.nearest(0, 15);
  if (ahead && ahead < tofStopMm) { snprintf(blockedBy, sizeof blockedBy, "LiDAR ahead %u mm", ahead); return true; }
  return false;
}

// Something is permanently in the way (or a sensor is lying). Spinning on the spot
// forever is useless and looks like a bug, so stop and say why.
void stopStuck() {
  mode = IDLE; halt(); cleaningLoad(false);
  avoidUntil = 0; avoidStreak = 0; freeSince = 0;
  navText = "Stuck";
  faultText = String("Stopped: ") + (blockedBy[0] ? blockedBy : "a sensor") +
              " keeps blocking the robot. Fix or switch that sensor off in Hardware -> Robot.";
  Serial.println(faultText);
}

void startAvoid() {
  // Back off, then turn toward whichever side has more room.
  bool turnRight = (tofLeft() < tofRight()) || cliffLeftSide();
  avoidL = turnRight ? turnMmps : -turnMmps;
  avoidR = turnRight ? -turnMmps : turnMmps;
  avoidUntil = millis() + 900;
  freeSince = 0;
  drive(-turnMmps, -turnMmps);
  navText = "Avoiding obstacle";
}

// Everything the planner is allowed to see, assembled from the real sensors.
SensorView buildView() {
  SensorView v;
  if (!avoidOn) return v;            // avoidance switched off: report a clear world
  // The LiDAR is rotated by lidar.frontDeg, so its queries already speak the robot's
  // frame. The ToF and cliff pairs are wired to fixed pins, so they swap here.
  v.frontMm      = lidar.nearest(0, 20);
  v.frontLeftMm  = lidar.nearest(45, 20);
  v.frontRightMm = lidar.nearest(-45, 20);
  v.tofLeftMm    = tofLeft();
  v.tofRightMm   = tofRight();
  v.cliffLeft    = lineOn && cliffLeftSide();
  v.cliffRight   = lineOn && cliffRightSide();
  v.bestGapMm    = lidar.bestGap(autoStopMm * 3, &v.bestGapDeg);
  v.frontBlocked = (uint8_t)lidar.blockedCount(30, autoStopMm);   // how wide is it
  return v;
}

static const char* PHASE_NAME[] = {"Cleaning lane", "Backing off", "Turning",
                                   "Changing lane", "Turning", "Finding a way out",
                                   "Stuck", "Finished"};

// Crossing the room to somewhere the map says is still dirty, instead of running
// lanes. seekTries stops a patch that cannot actually be reached (behind a chair
// leg, say) from being chased forever.
bool seeking = false;
float seekX = 0, seekY = 0;
uint8_t seekTries = 0;
static const uint8_t SEEK_MAX = 8;

void autoStep() {
  planner.cfg.cruiseMmps = lidarOk ? cruiseMmps : cruiseMmps * 0.5f;   // half speed on ToF alone
  planner.cfg.turnMmps   = turnMmps;
  planner.cfg.stopMm     = autoStopMm;
  planner.cfg.laneWidthMm = LANE_WIDTH_MM;
  planner.cfg.veerMm     = veerMm;
  planner.cfg.minTurnMm  = minTurnMm;
  planner.cfg.veerGain   = veerGain;
  planner.cfg.wallSectors = wallSectors;
  planner.cfg.escapeOnBlock = escapeOnBlock;

  if (seeking) {
    if (!driveTo(seekX, seekY, "Crossing to an uncleaned area")) return;
    seeking = false;
    planner.begin(poseTh);                 // arrived: start running lanes from here
    return;
  }

  const SensorView v = buildView();
  const Motion m = planner.step(v, poseTh, travelledMm);

  if (planner.phase() == PH_STUCK) {
    // Lanes have run out where the robot is standing. That is not the same as the
    // room being finished - ask the map whether there is floor left anywhere.
    if (seekTries < SEEK_MAX && gmap.nearestUncleaned(poseX, poseY, seekX, seekY)) {
      seeking = true;
      seekTries++;
      avoidStreak = 0;
      halt();
      navText = "Crossing to an uncleaned area";
      return;
    }
    if (gmap.coverage() >= 60) {           // enough of the floor done to call it
      mode = RETURNING; cleaningLoad(false);
      navText = "Room covered - returning";
      return;
    }
    stopStuck();
    return;
  }
  drive(m.l, m.r);
  navText = String(PHASE_NAME[planner.phase()]) +
            (lidarOk ? "" : " (no LiDAR - slow)") +
            " [lane " + String(planner.lanes() + 1) + "]";
}

// Head for a point in the world, dodging whatever gets in the way. Used both to
// return to the dock and to reach the next patch of floor the map says is dirty.
// Returns true on arrival.
bool driveTo(float tx, float ty, const char* what) {
  if (avoidUntil) {
    const uint32_t now = millis();
    if (now < avoidUntil - 600) return false;
    if (now < avoidUntil) { drive(avoidL, avoidR); return false; }
    avoidUntil = 0;
  }
  if (blocked()) { startAvoid(); return false; }

  const float dx = tx - poseX, dy = ty - poseY;
  if (sqrtf(dx * dx + dy * dy) < 120.0f) { halt(); return true; }

  float err = atan2f(dy, dx) - poseTh;
  while (err > PI) err -= TWO_PI;
  while (err < -PI) err += TWO_PI;
  if (fabsf(err) > 0.25f) drive(err > 0 ? -turnMmps : turnMmps, err > 0 ? turnMmps : -turnMmps);
  else drive(cruiseMmps, cruiseMmps);
  navText = what;
  return false;
}

void returningStep() {
  if (!driveTo(0, 0, "Returning to dock")) return;
  mode = DOCKED;
  navText = "Docked";
  cleaningLoad(false);
}

void manualStep() {
  float l = 0, r = 0;
  if (manualDir == "forward")       { l = manualMmps;  r = manualMmps; }
  else if (manualDir == "backward") { l = -manualMmps; r = -manualMmps; }
  else if (manualDir == "left")     { l = -turnMmps;   r = turnMmps; }
  else if (manualDir == "right")    { l = turnMmps;    r = -turnMmps; }
  // Manual still respects the cliff sensors — a drop is not a user preference.
  // Decide first, drive once: drive() then halt() in one tick would start and stop
  // the motors 50 times a second.
  const bool edge = cliff() && l > 0 && r > 0;
  if (edge) { l = r = 0; navText = "Edge detected"; }
  else navText = "Manual: " + manualDir;
  drive(l, r);
}

// ------------------------------------------------------------------ mapping
// One map update per LiDAR revolution. Localise against what is already mapped
// BEFORE folding the new scan in, or the scan is matched against itself and any
// drift is quietly baked into the map as a smeared wall.
void updateMap() {
  if (!lidarOk || lidar.revs == mapRev) return;
  mapRev = lidar.revs;

  // Only correct once there is enough map to correct against, and only while
  // driving - a stationary robot has nothing to drift.
  if (mode == CLEANING || mode == RETURNING) {
    if (gmap.freeCells() > 200 && gmap.localiseFast(poseX, poseY, poseTh, lidar.sector, LIDAR_SECTORS, 8000)) {
      mapFixes++;
      syncOdom();                  // the wheels have not moved; only our idea of where they are
    }
  }
  gmap.integrate(poseX, poseY, poseTh, lidar.sector, LIDAR_SECTORS, 8000);
  if (mode == CLEANING && brushOn) gmap.markCleaned(poseX, poseY, LANE_WIDTH_MM);
}

// -------------------------------------------------------------------- command
void applyCommand(const String& c) {
  if (c == "start") {
    // Brushes and vacuum ONLY. The wheels are the manual buttons' business — driving
    // from here is what kept overriding manual control.
    brushOn = true;
    brushes(true);
    vacuum(vacWithStart);
    runStartMs = millis(); areaM2 = 0; faultText = "";
    if (mode == DOCKED) mode = IDLE;
    if (mode != MANUAL) navText = "Brushes on";
  } else if (c == "stop") {
    // Stop means stop: brushes, vacuum and wheels.
    brushOn = false;
    mode = IDLE; halt(); cleaningLoad(false); navText = "Stopped"; avoidUntil = 0;
  } else if (c == "auto") {
    // Opt-in autonomous cleaning: drives itself and dodges obstacles.
    mode = CLEANING; runStartMs = millis(); areaM2 = 0; avoidUntil = 0;
    avoidStreak = 0; freeSince = 0; faultText = "";
    planner.begin(poseTh);
    gmap.clear(); mapFixes = 0; seeking = false; seekTries = 0;
    brushOn = true; cleaningLoad(true); navText = "Auto cleaning";
  } else if (c == "home" || c == "dock") {
    mode = RETURNING; avoidUntil = 0; navText = "Returning to dock";
  } else if (c.startsWith("manual:")) {
    manualDir = c.substring(7);
    mode = (manualDir == "stop") ? IDLE : MANUAL;
    if (mode == IDLE) { halt(); navText = "Stopped"; }
  } else if (c == "test:left" || c == "test:right") {
    // One wheel alone, forward, ramped, a fixed 1200 raw steps. Raw steps on purpose:
    // it ignores STEPS_PER_REV, so how far the wheel turns reveals the A4988 microstep
    // setting (~6 turns = full step, ~3/8 turn = 1/16). A wheel that buzzes but won't
    // turn here is wiring or driver current (Vref), not firmware.
    mode = IDLE; avoidUntil = 0;
    halt();
    const bool isLeft = (c == "test:left");
    const bool useFirst = sidesSwapped ? !isLeft : isLeft;   // robot's side, not the wiring's
    FastAccelStepper* s = useFirst ? left : right;
    if (s) {
      steppersOn();
      s->setSpeedInHz(MOTOR_TEST_SPS);
      s->setAcceleration(MOTOR_TEST_SPS * 2);
      s->move((useFirst ? invL : invR) ? -1200 : 1200);   // "forward" for that wheel
    }
    navText = isLeft ? "Motor test: left wheel" : "Motor test: right wheel";
  } else if (c == "brush:on" || c == "brush:off") {
    brushOn = (c == "brush:on");
    brushes(brushOn);
    if (mode == DOCKED) mode = IDLE;
  } else if (c == "vac:on" || c == "vac:off") {
    vacuum(c == "vac:on");
    if (mode == DOCKED) mode = IDLE;
  } else if (c == "test:brush") {
    // Brushes only, wheels still. If the line sensors start flickering while this
    // runs, the L298N is coupling noise into their wiring.
    mode = IDLE; halt();
    brushes(true);
    brushTestUntil = millis() + 4000;
    navText = "Brush test (4 s)";
  } else if (c == "cal:mask") {
    // Learn which bearings look at the robot's own body. Stand it somewhere with a
    // bit of space, run this, and anything that returns the same short range on
    // every revolution for the next few seconds is the chassis, not the room.
    mode = IDLE; halt();
    lidar.clearMask();
    lidar.beginMask();
    maskCalUntil = millis() + 8000;
    navText = "Learning the robot's own outline (8 s)";
  } else if (c == "test:vac") {
    // Square wave on the relay pin, bypassing every bit of vacuum logic. Watch the
    // relay (and the board's own LED) against this: if it does not follow, the pin
    // is not the problem and the fault is downstream in the relay module.
    mode = IDLE; halt();
    vacTestUntil = millis() + 12000;
    navText = "Relay pin test: 2 s HIGH, 2 s LOW, 3 times";
  } else if (c == "reset") {
    poseX = poseY = poseTh = 0; areaM2 = 0; travelledMm = 0; lidar.clear();
    gmap.clear(); mapFixes = 0;
  }
}

// ------------------------------------------------------------------ schedule
// The robot keeps its own copy of the schedule in flash and its own clock from
// NTP, so a run starts on time even with the phone and laptop switched off.
// The app is a remote control, not a dependency.
// The mask is a property of how this robot is built, so it belongs in flash rather
// than being relearned on every power-up.
void saveMask() { prefs.putBytes("lmask", lidar.maskedSector, LIDAR_SECTORS); }
void loadMask() {
  if (prefs.getBytesLength("lmask") == LIDAR_SECTORS)
    prefs.getBytes("lmask", lidar.maskedSector, LIDAR_SECTORS);
}

void loadSchedules() {
  prefs.getBytes("sched", scheds, sizeof(scheds));
  tzMinutes = prefs.getInt("tz", TZ_MINUTES);
}
void saveSchedules() { prefs.putBytes("sched", scheds, sizeof(scheds)); }

void startNtp() {
  // Non-blocking; clockOk flips once a real time actually arrives.
  configTime(tzMinutes * 60, 0, "pool.ntp.org", "time.google.com", "time.cloudflare.com");
}

String localClock() {
  if (!clockOk) return "--:--";
  time_t t = time(nullptr);
  struct tm lt;
  localtime_r(&t, &lt);
  char b[16];
  snprintf(b, sizeof b, "%02d:%02d:%02d", lt.tm_hour, lt.tm_min, lt.tm_sec);
  return String(b);
}

// Minutes until the next enabled slot fires, or -1 if none.
int minutesToNextRun() {
  if (!clockOk) return -1;
  time_t t = time(nullptr);
  struct tm lt;
  localtime_r(&t, &lt);
  const int nowKey = lt.tm_hour * 60 + lt.tm_min;
  int best = -1;
  for (int d = 0; d < 8; d++) {                    // today, then the next 7 days
    const int wday = (lt.tm_wday + d) % 7;
    for (int i = 0; i < SCHED_MAX; i++) {
      const Sched& sc = scheds[i];
      if (!sc.en) continue;
      if (sc.days && !(sc.days & (1 << wday))) continue;
      const int delta = d * 1440 + sc.hh * 60 + sc.mm - nowKey;
      if (delta < 0) continue;                     // already gone today
      if (best < 0 || delta < best) best = delta;
    }
    if (best >= 0) break;
  }
  return best;
}

void checkSchedule() {
  if (!clockOk) return;
  if (mode == CLEANING || mode == RETURNING) return;      // already busy
  time_t t = time(nullptr);
  struct tm lt;
  localtime_r(&t, &lt);
  const int key = lt.tm_hour * 60 + lt.tm_min;
  if (schedLatch.blocked(key)) return;                    // at most one shot a minute
  for (int i = 0; i < SCHED_MAX; i++) {
    const Sched& sc = scheds[i];
    if (!sc.en) continue;
    if (sc.days && !(sc.days & (1 << lt.tm_wday))) continue;
    if (sc.hh * 60 + sc.mm != key) continue;
    schedLatch.mark();
    // `once` was stored and sent by the app but never read here, so a one-shot
    // schedule quietly behaved as a daily one. Disarm the slot as it fires.
    if (sc.once) { scheds[i].en = 0; saveSchedules(); }
    Serial.printf("Schedule %d fired at %s\n", i, localClock().c_str());
    applyCommand("auto");
    return;
  }
}

// ------------------------------------------------------------------- HTTP API
// Built once, served two ways: over the LAN by the handlers below, and posted up to
// the cloud by cloudCheckin(). One formatter, so the two paths cannot drift.
String stateJson();
String mapJson();
String schedJson();
bool applySchedQuery(const String& qs);
void cloudTask(void*);
void runPendingCloudCommand();

void sendJson(const String& s) {
  server.sendHeader("Access-Control-Allow-Origin", "*");   // harmless; the Node proxy doesn't need it
  server.send(200, "application/json", s);
}

void handleState() { sendJson(stateJson()); }
void handleMap()   { sendJson(mapJson()); }
void handleSched() {
  String qs;
  for (int i = 0; i < server.args(); i++) qs += (i ? "&" : "") + server.argName(i) + "=" + server.arg(i);
  if (!applySchedQuery(qs)) return sendJson("{\"ok\":false,\"error\":\"slot out of range\"}");
  sendJson(schedJson());
}

// Wraps a route so it only runs for the owner. A 401 carries WWW-Authenticate,
// so a browser opening http://<robot>/ gets its native login prompt.
// ponytail: Basic auth over plain LAN HTTP — fine behind your router, not on the
// open internet. Put it behind TLS (or a VPN) before exposing the port.
WebServer::THandlerFunction guarded(void (*handler)()) {
  return [handler] {
    if (!server.authenticate(MACHINE_ID, MACHINE_PASS)) {
      server.requestAuthentication(BASIC_AUTH, "AI Vacuum " MACHINE_ID,
                                   "{\"ok\":false,\"error\":\"wrong machine id or password\"}");
      return;
    }
    handler();
  };
}

// Public on purpose: the ID is a username, not a secret. The app scans the LAN
// for the /info that answers with the ID the user typed.
void handleInfo() {
  sendJson("{\"id\":\"" MACHINE_ID "\",\"model\":\"AI Adaptive Vacuum\",\"fw\":\"" FW_VERSION "\"}");
}

// Progress is how much of the floor the robot has actually mapped AND driven over,
// not odometry distance multiplied by a guessed cleaning width. The old sum counted
// a robot spinning on the spot as progress, and had no idea when a room was done.
int progressPercent() {
  if (mode != CLEANING) return 0;
  return gmap.coverage();
}

String stateJson() {
  // Normalise the pose into the 0..1 space the web app's map uses.
  float nx = constrain(0.5f + poseX / HOUSE_W_MM, 0.0f, 1.0f);
  float ny = constrain(0.97f - poseY / HOUSE_H_MM, 0.0f, 1.0f);

  String j = "{";
  j += "\"status\":\"" + String(MODE_NAME[mode]) + "\"";
  j += ",\"nav\":\"" + navText + "\"";
  j += ",\"battery\":" + String(batteryPercent());
  j += ",\"voltage\":" + String(batteryVolts(), 2);
  j += ",\"progress\":" + String(progressPercent());
  j += ",\"elapsed\":" + String(elapsedS);
  j += ",\"area\":" + String(areaM2, 1);
  j += ",\"x\":" + String(nx, 4) + ",\"y\":" + String(ny, 4);
  j += ",\"heading\":" + String(poseTh * 180.0f / PI, 1);
  // The app needs the mm-per-map-unit scale to turn the scan below into a room map.
  j += ",\"houseW\":" + String((int)HOUSE_W_MM) + ",\"houseH\":" + String((int)HOUSE_H_MM);
  j += ",\"tofL\":" + String(distL) + ",\"tofR\":" + String(distR);
  j += ",\"lineL\":" + String(lineL ? 1 : 0) + ",\"lineR\":" + String(lineR ? 1 : 0);
  j += ",\"vacuum\":" + String(vacuumOn ? "true" : "false");
  j += ",\"vacuumWanted\":" + String(vacuumWanted ? "true" : "false");
  j += ",\"vacActiveLow\":" + String(vacActiveLow ? "true" : "false");
  j += ",\"vacPinLevel\":" + String(digitalRead(PIN_VAC_RELAY));
  j += ",\"brushOn\":" + String(brushOn ? "true" : "false");
  j += ",\"lidarPackets\":" + String(lidar.packets) + ",\"lidarBad\":" + String(lidar.bad);
  // Raw step counters: if one wheel doesn't turn while its counter climbs, the
  // firmware is doing its job and the fault is wiring or that A4988.
  j += ",\"stepsL\":" + String(left ? left->getCurrentPosition() : 0);
  j += ",\"stepsR\":" + String(right ? right->getCurrentPosition() : 0);
  j += ",\"movingL\":" + String(left && left->isRunning() ? "true" : "false");
  j += ",\"movingR\":" + String(right && right->isRunning() ? "true" : "false");
  j += ",\"invL\":" + String(invL ? "true" : "false");
  j += ",\"invR\":" + String(invR ? "true" : "false");
  j += ",\"lineOn\":" + String(lineOn ? "true" : "false");
  j += ",\"lineActiveLow\":" + String(lineActiveLow ? "true" : "false");
  j += ",\"avoidOn\":" + String(avoidOn ? "true" : "false");
  j += ",\"vacWithStart\":" + String(vacWithStart ? "true" : "false");
  j += ",\"stepperEnPin\":" + String(PIN_STEPPER_EN);
  j += ",\"loopMaxMs\":" + String(loopMaxUsLast / 1000.0f, 1);
  j += ",\"planPhase\":" + String((int)planner.phase());
  j += ",\"lanes\":" + String(planner.lanes());
  j += ",\"lidarOk\":" + String(lidarOk ? "true" : "false");
  j += ",\"lidarRevs\":" + String(lidar.revs);
  j += ",\"mapFree\":" + String(gmap.freeCells()) + ",\"mapCleaned\":" + String(gmap.cleanedCells());
  j += ",\"mapCoverage\":" + String(gmap.coverage()) + ",\"mapFixes\":" + String(mapFixes);
  j += ",\"cloudOk\":" + String(cloudOk) + ",\"cloudFail\":" + String(cloudFail) + ",\"cloudCode\":" + String(cloudCode);
  j += ",\"lidarBytes\":" + String(lidarBytes) + ",\"lidarBaud\":" + String(lidarBaud);
  j += ",\"lidarMasked\":" + String(lidar.maskedCount());
  j += ",\"lidarRaw\":\"";
  for (int i = 0; i < 32; i++) { char h[4]; snprintf(h, sizeof h, "%02X", lidarRaw[(lidarRawI + i) & 31]); j += h; }
  j += "\"";
  j += ",\"autoStopMm\":" + String(autoStopMm);
  j += ",\"frontBlocked\":" + String(lidar.blockedCount(30, autoStopMm)) + ",\"wallSectors\":" + String(wallSectors);
  j += ",\"veerMm\":" + String(veerMm) + ",\"minTurnMm\":" + String(minTurnMm) + ",\"veerGain\":" + String(veerGain, 2);
  j += ",\"clock\":\"" + localClock() + "\"";
  j += ",\"clockOk\":" + String(clockOk ? "true" : "false");
  j += ",\"tz\":" + String(tzMinutes);
  j += ",\"nextRunMin\":" + String(minutesToNextRun());
  j += ",\"turnMmps\":" + String(turnMmps, 0) + ",\"lidarFlipped\":" + String(lidarFlipped ? "true" : "false") + ",\"sidesSwapped\":" + String(sidesSwapped ? "true" : "false") + ",\"escapeOnBlock\":" + String(escapeOnBlock ? "true" : "false");
  j += ",\"manualMmps\":" + String(manualMmps, 0) + ",\"accelMmps2\":" + String(accelMmps2, 0);
  j += ",\"brushPwm\":" + String(brushNowA) + ",\"sidePwm\":" + String(brushNowB);
  j += ",\"blockedBy\":\"" + String(blockedBy) + "\"";
  j += ",\"lineRawL\":" + String(lineRawL ? 1 : 0) + ",\"lineRawR\":" + String(lineRawR ? 1 : 0);
  j += ",\"avoidStreak\":" + String(avoidStreak);
  j += ",\"tofBadL\":" + String(tofBadL) + ",\"tofBadR\":" + String(tofBadR);
  j += ",\"sensors\":\"" + String(tofLok && tofRok ? "OK" : tofLok || tofRok ? "1 ToF down" : "ToF down") + "\"";
  j += ",\"fault\":\"" + faultText + "\"";
  j += ",\"rssi\":" + String(WiFi.RSSI());
  j += ",\"ssid\":\"" + WiFi.SSID() + "\"";
  j += ",\"ip\":\"" + WiFi.localIP().toString() + "\"";
  j += ",\"uptime\":" + String(millis() / 1000);
  j += ",\"heap\":" + String(ESP.getFreeHeap());
  j += ",\"fw\":\"" FW_VERSION "\"";
  j += ",\"scan\":[";
  for (int i = 0; i < LIDAR_SECTORS; i++) { if (i) j += ','; j += String(lidar.sector[i]); }
  j += "]}";
  return j;
}

void handleScan() {
  String j = "{\"sectors\":" + String(LIDAR_SECTORS) + ",\"degPerSector\":5,\"mm\":[";
  for (int i = 0; i < LIDAR_SECTORS; i++) { if (i) j += ','; j += String(lidar.sector[i]); }
  j += "]}";
  sendJson(j);
}

// The map itself, one character per 100 mm cell. Polled by the app's Map screen
// rather than folded into /state: 4800 cells is far too much to ship twice a second
// alongside telemetry, and the map changes much more slowly than the pose does.
//   '.' never seen   '-' floor   '*' floor already cleaned   '#' wall
String mapJson() {
  String j;
  j.reserve(GRID_W * GRID_H + 256);
  j = "{\"w\":" + String(GRID_W) + ",\"h\":" + String(GRID_H) +
      ",\"cell\":" + String(GRID_CELL_MM) +
      ",\"laneMm\":" + String(LANE_WIDTH_MM) +
      ",\"x0\":" + String(GRID_X0) + ",\"y0\":" + String(GRID_Y0) +
      ",\"coverage\":" + String(gmap.coverage()) +
      ",\"free\":" + String(gmap.freeCells()) +
      ",\"cleaned\":" + String(gmap.cleanedCells()) +
      ",\"fixes\":" + String(mapFixes) +
      ",\"x\":" + String(poseX, 0) + ",\"y\":" + String(poseY, 0) +
      ",\"th\":" + String(poseTh * 180.0f / PI, 1) +
      ",\"seeking\":" + String(seeking ? "true" : "false") +
      ",\"seekX\":" + String(seekX, 0) + ",\"seekY\":" + String(seekY, 0) +
      ",\"g\":\"";
  for (int i = 0; i < GRID_W * GRID_H; i++) {
    const uint8_t c = gmap.cell[i];
    char ch = '.';
    if (c & CELL_KNOWN) ch = (c & CELL_OCCUPIED) ? '#' : ((c & CELL_CLEANED) ? '*' : '-');
    j += ch;
  }
  j += "\"}";
  return j;
}

void handleCmd() {
  String c = server.arg("c");
  applyCommand(c);
  sendJson("{\"ok\":true,\"cmd\":\"" + c + "\",\"status\":\"" + MODE_NAME[mode] + "\"}");
}

// Split from the route so a tuning change can arrive either from the LAN or as a
// "set:key:value" instruction handed down on a cloud check-in.
void applySet(const String& k, float v) {
  if (k == "brush") { brushPwm = (int)constrain(v, 0, 255); prefs.putInt("brush", brushPwm); }
  else if (k == "side") { sidePwm = (int)constrain(v, 0, 255); prefs.putInt("side", sidePwm); }
  else if (k == "cruise") cruiseMmps = constrain(v, 30, 400);   // mm/s
  else if (k == "manual") manualMmps = constrain(v, 30, 400);   // mm/s
  else if (k == "accel") accelMmps2 = constrain(v, 50, 2000);   // mm/s^2
  else if (k == "tofstop") tofStopMm = (int)constrain(v, 30, 600);
  else if (k == "autostop") autoStopMm = (int)constrain(v, 80, 900);
  else if (k == "lidarflip") { lidarFlipped = v != 0; prefs.putBool("lflip", lidarFlipped);
                               lidar.frontDeg = lidarFlipped ? 180 : 0; }
  else if (k == "sideswap")  { sidesSwapped = v != 0; prefs.putBool("sswap", sidesSwapped); }
  else if (k == "turn") turnMmps = constrain(v, 20, 400);
  else if (k == "wallsectors") wallSectors = (uint8_t)constrain(v, 1, 13);
  else if (k == "serpentine") { escapeOnBlock = (v == 0); prefs.putBool("serp", !escapeOnBlock); }
  else if (k == "veer") veerMm = (uint16_t)constrain(v, 100, 2000);
  else if (k == "minturn") minTurnMm = (uint16_t)constrain(v, 40, 500);
  else if (k == "veergain") veerGain = constrain(v, 0.0f, 1.0f);
  else if (k == "lidarbaud") {
    lidarBaud = (uint32_t)constrain(v, 9600, 256000);
    Serial2.updateBaudRate(lidarBaud);
    lidarBytes = 0; lidar.packets = lidar.bad = lidar.revs = 0; lidar.clear();
  }
  else if (k == "tz") { tzMinutes = (int)constrain(v, -720, 840); prefs.putInt("tz", tzMinutes); startNtp(); }
  else if (k == "invl") setInvert(true, v != 0);
  else if (k == "invr") setInvert(false, v != 0);
  else if (k == "line") { lineOn = v != 0; prefs.putBool("line", lineOn); if (!lineOn) faultText = ""; }
  else if (k == "maskclear") { lidar.clearMask(); saveMask(); }
  else if (k == "vaclow") { vacActiveLow = v != 0; prefs.putBool("vaclow", vacActiveLow); vacuumReassert(); }
  else if (k == "vac") { vacWithStart = v != 0; prefs.putBool("vac", vacWithStart); if (brushOn) vacuum(vacWithStart); }
  else if (k == "avoid") { avoidOn = v != 0; prefs.putBool("avoid", avoidOn); avoidUntil = 0; avoidStreak = 0; faultText = ""; }
  else if (k == "linelow") { lineActiveLow = v != 0; prefs.putBool("linelow", lineActiveLow); lineCntL = lineCntR = 0; faultText = ""; }
  else return sendJson("{\"ok\":false,\"error\":\"unknown key\"}");
  // Re-apply live: the brushes now run independently of the driving mode, so
  // keying off CLEANING alone left the speed sliders doing nothing.
  if (brushOn || mode == CLEANING) brushes(true);
}

void handleSet() {
  applySet(server.arg("k"), server.arg("v").toFloat());
  sendJson("{\"ok\":true,\"" + server.arg("k") + "\":" + server.arg("v") + "}");
}

// GET /sched                          -> list slots + clock
// GET /sched?i=0&en=1&h=18&m=30&d=127 -> write slot 0 (d = weekday bitmask, 0 = daily)
// GET /sched?clear=1                  -> wipe every slot
// One field out of a query string: "i=0&en=1&h=16" -> qArg(qs,"h") == "16". The
// cloud hands schedule writes down as a query string, exactly as the LAN route
// receives them, so both paths drive the same code below.
static String qArg(const String& qs, const char* key) {
  const String k = String(key) + "=";
  int i = qs.startsWith(k) ? 0 : qs.indexOf("&" + k);
  if (i < 0) return String("");
  if (i) i++;
  const int a = i + k.length();
  const int b = qs.indexOf('&', a);
  return b < 0 ? qs.substring(a) : qs.substring(a, b);
}
static bool qHas(const String& qs, const char* key) {
  const String k = String(key) + "=";
  return qs.startsWith(k) || qs.indexOf("&" + k) >= 0;
}

// Apply a schedule write. False only for a slot index out of range.
bool applySchedQuery(const String& qs) {
  if (qHas(qs, "clear")) {
    for (int i = 0; i < SCHED_MAX; i++) scheds[i] = Sched();
    saveSchedules();
  } else if (qHas(qs, "i")) {
    const int i = qArg(qs, "i").toInt();
    if (i < 0 || i >= SCHED_MAX) return false;
    scheds[i].en   = qArg(qs, "en").toInt() ? 1 : 0;
    scheds[i].hh   = (uint8_t)constrain(qArg(qs, "h").toInt(), 0, 23);
    scheds[i].mm   = (uint8_t)constrain(qArg(qs, "m").toInt(), 0, 59);
    scheds[i].days = (uint8_t)(qArg(qs, "d").toInt() & 0x7F);
    scheds[i].once = qArg(qs, "o").toInt() ? 1 : 0;
    saveSchedules();
  }
  return true;
}

// Formatting only - reads no arguments, so it is safe to post on a timer.
String schedJson() {
  String j = "{\"ok\":true,\"clock\":\"" + localClock() + "\",\"clockOk\":" +
             (clockOk ? "true" : "false") + ",\"tz\":" + String(tzMinutes) +
             ",\"nextRunMin\":" + String(minutesToNextRun()) + ",\"slots\":[";
  for (int i = 0; i < SCHED_MAX; i++) {
    if (i) j += ',';
    j += "{\"i\":" + String(i) + ",\"en\":" + String(scheds[i].en) +
         ",\"h\":" + String(scheds[i].hh) + ",\"m\":" + String(scheds[i].mm) +
         ",\"d\":" + String(scheds[i].days) +
         ",\"o\":" + String(scheds[i].once) + "}";
  }
  j += "]}";
  return j;
}

void handleRoot() {
  String h = "<meta name=viewport content='width=device-width,initial-scale=1'>";
  h += "<h2>Vacuum " FW_VERSION "</h2><pre>";
  h += "status   " + String(MODE_NAME[mode]) + "\nnav      " + navText;
  h += "\nbattery  " + String(batteryPercent()) + "% (" + String(batteryVolts(), 2) + " V)";
  h += "\npose     " + String(poseX, 0) + ", " + String(poseY, 0) + " mm  " + String(poseTh * 57.3f, 0) + " deg";
  h += "\ntof      L " + String(distL) + "  R " + String(distR) + " mm";
  h += "\nline     L " + String(lineL) + "  R " + String(lineR);
  h += "\nlidar    " + String(lidar.packets) + " ok / " + String(lidar.bad) + " bad";
  h += "\nip       " + WiFi.localIP().toString() + "  rssi " + String(WiFi.RSSI());
  h += "</pre><p><a href='/cmd?c=start'>start</a> | <a href='/cmd?c=stop'>stop</a> | "
       "<a href='/cmd?c=home'>home</a> | <a href='/state'>/state</a></p>";
  server.send(200, "text/html", h);
}

// ---------------------------------------------------------------------- setup
// Prints every device that ACKs on the bus. A VL53L0X shows up at 0x29 before it is
// re-addressed; nothing at all means power, SDA/SCL or pull-ups, not the sensor.
void scanI2C(const char* when) {
  Serial.printf("I2C scan (%s):", when);
  int found = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) { Serial.printf(" 0x%02X", a); found++; }
  }
  Serial.println(found ? "" : " nothing responded");
}

void setupToF() {
  // Both sensors boot at 0x29. Hold both in reset, bring them up one at a time
  // and re-address the first before releasing the second.
  pinMode(PIN_TOF_L_XSHUT, OUTPUT);
  pinMode(PIN_TOF_R_XSHUT, OUTPUT);
  digitalWrite(PIN_TOF_L_XSHUT, LOW);
  digitalWrite(PIN_TOF_R_XSHUT, LOW);
  delay(20);

  scanI2C("both in reset");          // expect nothing here

  digitalWrite(PIN_TOF_L_XSHUT, HIGH);
  delay(20);
  scanI2C("left released");          // expect 0x29
  tofL.setTimeout(250);
  if ((tofLok = tofL.init())) { tofL.setAddress(0x30); tofL.startContinuous(50); }
  Serial.printf("ToF left  : %s\n", tofLok ? "ok @0x30" : "NOT FOUND");

  digitalWrite(PIN_TOF_R_XSHUT, HIGH);
  delay(20);
  tofR.setTimeout(250);
  if ((tofRok = tofR.init())) { tofR.setAddress(0x31); tofR.startContinuous(50); }
  Serial.printf("ToF right : %s\n", tofRok ? "ok @0x31" : "NOT FOUND");

  scanI2C("final");
  if (!tofLok && !tofRok) faultText = "No ToF sensors on the I2C bus — check 3V3, SDA 21, SCL 22, XSHUT 4/13";
  else if (!tofLok) faultText = "Left ToF not found (XSHUT GPIO4)";
  else if (!tofRok) faultText = "Right ToF not found (XSHUT GPIO13)";
}

void setup() {
  Serial.begin(115200);

  prefs.begin("vac", false);
  cloudUrl = prefs.getString("cloud", CLOUD_URL);
  escapeOnBlock = !prefs.getBool("serp", true);
  lidarFlipped = prefs.getBool("lflip", LIDAR_FLIPPED_DEFAULT);
  sidesSwapped = prefs.getBool("sswap", SIDES_SWAPPED_DEFAULT);
  lidar.frontDeg = lidarFlipped ? 180 : 0;
  invL = prefs.getBool("invl", INVERT_LEFT_DEFAULT);
  invR = prefs.getBool("invr", INVERT_RIGHT_DEFAULT);
  lineOn = prefs.getBool("line", LINE_SENSORS_FITTED);
  lineActiveLow = prefs.getBool("linelow", LINE_ACTIVE_LOW);
  avoidOn = prefs.getBool("avoid", true);
  vacWithStart = prefs.getBool("vac", true);
  vacActiveLow = prefs.getBool("vaclow", RELAY_ACTIVE_LOW);
  loadSchedules();
  loadMask();
  brushPwm = prefs.getInt("brush", BRUSH_PWM);
  sidePwm = prefs.getInt("side", SIDE_BRUSH_PWM);
  Serial.printf("Motor direction: left %s, right %s\n", invL ? "inverted" : "normal", invR ? "inverted" : "normal");

  // Drive the relay pin to its de-energised level immediately. On a strapping pin
  // the sooner this happens the better: the pad is an input until now, held by
  // whatever the relay board does to it.
  // De-energise as early as possible: until this runs the pad is an input, held at
  // whatever the relay board does to it.
  pinMode(PIN_VAC_RELAY, OUTPUT);
  vacuumWanted = false;
  vacuumOn = true;                     // force the driver past its no-op guard
  vacuumRelay(false);

  pinMode(PIN_IN1, OUTPUT); pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_IN3, OUTPUT);
#if PIN_IN4 >= 0
  pinMode(PIN_IN4, OUTPUT);
#endif
  if (!ledcAttach(PIN_ENA, PWM_HZ, PWM_BITS) || !ledcAttach(PIN_ENB, PWM_HZ, PWM_BITS))
    faultText = "LEDC attach failed";
  brushes(false);

  pinMode(PIN_LINE_L, INPUT);
  pinMode(PIN_LINE_R, INPUT);
#if PIN_BATT_ADC >= 0
  // One read first: core 3.x only lets you set attenuation on an already-initialised
  // analog channel, otherwise it logs "Pin is not configured as analog channel".
  analogRead(PIN_BATT_ADC);
  analogSetPinAttenuation(PIN_BATT_ADC, ADC_11db);
#endif

#if PIN_STEPPER_EN >= 0
  pinMode(PIN_STEPPER_EN, OUTPUT);
  digitalWrite(PIN_STEPPER_EN, HIGH);        // active LOW: start de-energised
#endif
  engine.init();
  left = engine.stepperConnectToPin(PIN_L_STEP);
  right = engine.stepperConnectToPin(PIN_R_STEP);
  for (FastAccelStepper* s : {left, right}) {
    if (!s) continue;
    s->setDirectionPin(s == left ? PIN_L_DIR : PIN_R_DIR);
    // The enable line is deliberately NOT handed to the library -- see steppersOn().
    s->setAutoEnable(false);
  }
  if (!left || !right) {
    faultText = String("Stepper init failed on ") + (!left ? "left (GPIO" + String(PIN_L_STEP) + ")" : "right (GPIO" + String(PIN_R_STEP) + ")");
    Serial.println(faultText);
  }
  halt();

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  // 100 kHz, not 400. The ToF wiring runs past the motor drivers, and at 400 kHz the
  // bus corrupted often enough that the left sensor returned 0xFFFF on every read.
  // Slower edges survive that; the reads are tiny and the loop polls at 50 ms anyway.
  Wire.setClock(100000);
  setupToF();

  if (cloudUrl.length() > 8) {
    xTaskCreatePinnedToCore(cloudTask, "cloud", 8192, nullptr, 1, nullptr, 0);
    Serial.println("Cloud check-in: " + cloudUrl);
  }

  Serial2.begin(lidarBaud, SERIAL_8N1, PIN_LIDAR_RX, -1);

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);                // sleep adds seconds of latency to /state
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.printf("Connecting to %s", WIFI_SSID);
  for (int i = 0; i < 60 && WiFi.status() != WL_CONNECTED; i++) { delay(500); Serial.print('.'); }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) { startNtp(); Serial.printf("Ready: http://%s/\n", WiFi.localIP().toString().c_str()); }
  else {
    faultText = "WiFi not connected";
    // Say *why*: a phone hotspot that flipped to 5 GHz simply vanishes for the ESP32.
    Serial.println("WiFi failed. Networks this ESP32 can see (it is 2.4 GHz only):");
    bool seen = false;
    int n = WiFi.scanNetworks();
    for (int i = 0; i < n; i++) {
      Serial.printf("  %-32s %4d dBm  ch %d\n", WiFi.SSID(i).c_str(), (int)WiFi.RSSI(i), (int)WiFi.channel(i));
      if (WiFi.SSID(i) == WIFI_SSID) seen = true;
    }
    Serial.println(seen ? "  -> \"" WIFI_SSID "\" is visible: WIFI_PASS in secrets.h is probably wrong."
                        : "  -> \"" WIFI_SSID "\" is not visible: set the hotspot/router to 2.4 GHz.");
    Serial.println("  Retrying every 10 s.");
    WiFi.begin(WIFI_SSID, WIFI_PASS);  // the scan interrupted the attempt
  }
  // Printed on every boot so the owner can always recover them over USB.
  Serial.println("Connect in the app with:");
  Serial.println("  Machine ID : " MACHINE_ID);
  Serial.println("  Password   : " MACHINE_PASS);

  server.on("/info", handleInfo);
  server.on("/", guarded(handleRoot));
  server.on("/state", guarded(handleState));
  server.on("/scan", guarded(handleScan));
  server.on("/map", guarded(handleMap));
  server.on("/cloud", guarded([]() {
    if (server.hasArg("url")) { cloudUrl = server.arg("url"); prefs.putString("cloud", cloudUrl); }
    sendJson("{\"ok\":true,\"url\":\"" + cloudUrl + "\",\"ok_count\":" + String(cloudOk) +
             ",\"fail\":" + String(cloudFail) + ",\"code\":" + String(cloudCode) + "}");
  }));
  server.on("/cmd", guarded(handleCmd));
  server.on("/set", guarded(handleSet));
  server.on("/sched", guarded(handleSched));
  server.onNotFound([] { server.send(404, "text/plain", "not found"); });
  server.begin();
}

// ------------------------------------------------------------ cloud check-in
// The robot posts what it knows and carries out whatever comes back. This is the
// only way a deployed app can reach a robot on a home network: the connection has
// to start from inside. Pairing then needs no address at all, because the server
// already knows which machines have reported in.
// The reply is {"ok":true,"cmd":"cmd:auto"} or "cmd":null. One field is not worth a
// JSON parser: find it and take what lies between the quotes.
static void runCloudCommand(const String& body) {
  const int k = body.indexOf("\"cmd\":\"");
  if (k < 0) return;                            // null or absent: nothing queued
  const int a = k + 7, b = body.indexOf('"', a);
  if (b <= a) return;
  const String c = body.substring(a, b);
  // Do NOT act on it here: this runs on the network core, and applyCommand() moves
  // motors and changes mode. Hand it to loop() and let the driving core do it.
  if (cloudHasCmd) return;                      // previous one not collected yet
  strncpy(cloudPending, c.c_str(), sizeof cloudPending - 1);
  cloudPending[sizeof cloudPending - 1] = ' ';
  cloudHasCmd = true;
}

// Run on the driving core, from loop().
void runPendingCloudCommand() {
  if (!cloudHasCmd) return;
  const String c(cloudPending);
  cloudHasCmd = false;
  const int i = c.indexOf(':');
  if (i <= 0) return;
  const String kind = c.substring(0, i), rest = c.substring(i + 1);
  if (kind == "cmd") { applyCommand(rest); Serial.println("cloud cmd: " + rest); }
  else if (kind == "set") {
    const int j = rest.indexOf(':');
    if (j > 0) { applySet(rest.substring(0, j), rest.substring(j + 1).toFloat()); Serial.println("cloud set: " + rest); }
  } else if (kind == "sched") { applySchedQuery(rest); Serial.println("cloud sched: " + rest); }
}

void cloudCheckin() {
  if (cloudUrl.length() < 8 || WiFi.status() != WL_CONNECTED) return;
  static uint32_t tick = 0;

  String body;
  body.reserve(GRID_W * GRID_H + 2048);
  body = "{\"id\":\"" MACHINE_ID "\",\"key\":\"" MACHINE_PASS "\",\"state\":";
  body += stateJson();
  body += ",\"sched\":" + schedJson();       // six tiny records: send every time
  if (tick % CLOUD_MAP_EVERY == 0) body += ",\"map\":" + mapJson();
  body += "}";
  tick++;

  WiFiClientSecure tls;
  WiFiClient plain;
  tls.setInsecure();                           // no cert store on a 4 MB part
  HTTPClient http;
  const bool secure = cloudUrl.startsWith("https");
  const String url = cloudUrl + "/api/device/checkin";
  if (!(secure ? http.begin(tls, url) : http.begin(plain, url))) { cloudFail++; return; }
  http.setTimeout(5000);
  http.addHeader("Content-Type", "application/json");
  cloudCode = http.POST(body);
  if (cloudCode == 200) { cloudOk++; runCloudCommand(http.getString()); }
  else cloudFail++;
  http.end();
}

// The POST above takes well over a second - TLS handshake plus a round trip to a
// datacentre - and loop() is what reads the sensors and runs the avoidance. Calling
// it from there made loopMaxMs 1632: at cruise the robot covered 290 mm with its
// eyes shut, every check-in. The ESP32 has two cores and Arduino only uses one, so
// the network lives on the other.
void cloudTask(void*) {
  for (;;) {
    cloudCheckin();
    vTaskDelay(pdMS_TO_TICKS(CLOUD_PERIOD_MS));
  }
}

// ----------------------------------------------------------------------- loop
void loop() {
  // No stepping here any more — the pulse hardware does it (see `engine`).
  while (Serial2.available()) {
    const uint8_t b = (uint8_t)Serial2.read();
    lidarBytes++;
    lidarRaw[lidarRawI++ & 31] = b;
    lidar.feed(b);
  }

  static uint32_t tSensor = 0, tBehave = 0, tNet = 0, tSec = 0;
  uint32_t now = millis();

  // blocked() also refreshes blockedBy, so the app can show what is in the way
  // even while parked — otherwise you only learn the cause mid-manoeuvre.
  if (now - tSensor >= 50)  { tSensor = now; readSensors(); updateOdometry(); blocked(); updateMap(); }

  if (now - tBehave >= 20) {
    tBehave = now;
    brushRamp();
    stepperPower();
    if (vacTestUntil) {
      // Drive the pad directly. No polarity, no gating - just a level you can watch.
      if (millis() < vacTestUntil) {
        digitalWrite(PIN_VAC_RELAY, ((vacTestUntil - millis()) / 2000) % 2 ? HIGH : LOW);
      } else {
        vacTestUntil = 0;
        vacuumOn = !vacuumOn;               // force the driver to re-assert
        vacuumRelay(!vacuumOn);
        navText = "Idle";
      }
    } else vacuumFollowWheels();
    switch (mode) {
      case CLEANING:  autoStep(); break;
      case RETURNING: returningStep(); break;
      case MANUAL:    manualStep(); break;
      default:        halt(); break;
    }
    // Low battery ends the run regardless of what it was doing.
    int b = batteryPercent();
    if (b > 0 && b <= 15 && (mode == CLEANING || mode == MANUAL)) {
      mode = RETURNING; cleaningLoad(false); navText = "Low battery — returning";
    }
    if (mode == CLEANING && progressPercent() >= 100) {
      mode = RETURNING; cleaningLoad(false); navText = "Cleaning complete — returning";
    }
  }

  {
    const uint32_t nowUs = micros(), gap = nowUs - lastLoopUs;
    lastLoopUs = nowUs;
    if (lastLoopUs && gap > loopMaxUs) loopMaxUs = gap;
  }

  if (now - tSec >= 1000) {
    tSec = now;
    loopMaxUsLast = loopMaxUs; loopMaxUs = 0;
    // A LiDAR that stopped spinning must never read as "nothing in the way".
    if (lidar.revs != lastRevCount) { lastRevCount = lidar.revs; lastRevMs = now; }
    lidarOk = lastRevMs && (now - lastRevMs) < 3000;
    if (!clockOk && time(nullptr) > 1700000000) {
      clockOk = true;
      Serial.printf("Clock synced: %s (UTC%+d min)\n", localClock().c_str(), tzMinutes);
    }
    checkSchedule();
    if (mode == CLEANING) elapsedS = (now - runStartMs) / 1000;
  }

  if (maskCalUntil && millis() > maskCalUntil) {
    maskCalUntil = 0;
    const int n = lidar.endMask();
    if (n < 0) { faultText = "Mask calibration saw too few LiDAR revolutions"; navText = "Idle"; }
    else {
      saveMask();
      navText = "Masked " + String(n) + " sectors as the robot's own body";
      Serial.println(navText);
    }
  }

  if (brushTestUntil && millis() > brushTestUntil) {
    brushTestUntil = 0;
    if (!brushOn) { brushes(false); navText = "Idle"; }   // leave cleaning brushes running
  }

  if (now - tNet >= 5) { tNet = now; server.handleClient(); }

  runPendingCloudCommand();          // whatever the network core collected

  // Rejoin whenever the hotspot drops, restarts or changes band — no power cycle.
  // The app finds the robot again by Machine ID even if the IP changed.
  static uint32_t tWifi = 0;
  static bool wifiUp = WiFi.status() == WL_CONNECTED;
  if (now - tWifi >= 10000) {
    tWifi = now;
    bool up = WiFi.status() == WL_CONNECTED;
    if (up && !wifiUp) {
      Serial.printf("WiFi back: http://%s/\n", WiFi.localIP().toString().c_str());
      if (faultText == "WiFi not connected") faultText = "";
    }
    if (!up) WiFi.begin(WIFI_SSID, WIFI_PASS);
    wifiUp = up;
  }
}
