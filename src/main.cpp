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
#include <esp_rom_gpio.h>      // /diag raw mode reclaims a STEP pin from MCPWM
#include <soc/gpio_sig_map.h>
// Crash recorder, via the Arduino core's own panic hook: note WHERE it crashed (pc +
// the first backtrace frames) in RTC memory, which survives the restart, so the next
// boot reports it in /state ("crash") - readable through the app from anywhere, with
// no USB cable watching. Decode with addr2line on the matching firmware.elf. Only
// plain stores here: this runs mid-crash.
static const int CRASH_BT = 8;
RTC_NOINIT_ATTR uint32_t crashMagic, crashCore, crashPc, crashBt[CRASH_BT], crashBtN;
String crashInfo;                    // filled at boot from the above, reported in /state
static void IRAM_ATTR onPanic(arduino_panic_info_t* info, void*) {
  crashCore = info->core;
  crashPc = (uint32_t)info->pc;
  crashBtN = info->backtrace_len < CRASH_BT ? info->backtrace_len : CRASH_BT;
  for (uint32_t i = 0; i < crashBtN; i++) crashBt[i] = info->backtrace[i];
  crashMagic = 0xC0DEDEAD;
}
#include <Preferences.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>

#include "config.h"
#include "secrets.h"
#include "ydlidar.h"
#include "gridmap.h"
#include "planner.h"
#include <time.h>
#include <esp_system.h>

// Why the chip last restarted, and how many brownouts so far. A robot whose motors
// "just stop after a few seconds" is very often an ESP32 browning out when a motor
// starts and the supply sags: it reboots, and every output comes back up OFF.
const char* resetWhy = "?";
uint32_t brownouts = 0;
static const char* resetName(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON:  return "power-on";
    case ESP_RST_BROWNOUT: return "BROWNOUT (supply voltage dropped)";
    case ESP_RST_PANIC:    return "crash (panic)";
    case ESP_RST_INT_WDT:  return "watchdog (interrupts)";
    case ESP_RST_TASK_WDT: return "watchdog (task)";
    case ESP_RST_WDT:      return "watchdog (other)";
    case ESP_RST_SW:       return "software restart";
    case ESP_RST_EXT:      return "reset button";
    default:               return "other";
  }
}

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
bool lidarCw = LIDAR_CLOCKWISE_DEFAULT;      // LiDAR angles run clockwise (X2: yes)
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
// Who turned the brushes off, and the last command received - reported in /state so
// "they stop by themselves" can be traced instead of guessed.
String lastCmd, brushOffWhy;

// --- autonomy ---
Planner planner;
float travelledMm = 0;              // absolute distance driven, for the planner
bool lidarOk = false;
// Use the LiDAR for driving and mapping at all? Off = ToF-only automation, whatever the
// LiDAR is doing (powered, silent, sending garbage). Saved; /set?k=lidar&v=0|1.
bool lidarOn = LIDAR_USE_DEFAULT;
static inline bool lidarLive() { return lidarOn && lidarOk; }
// Raw bytes off UART2, counted before the parser sees them. packets/bad only move
// once a 0x55 0xAA header is found, so without this a dead wire and a wrong baud
// rate look identical from the app: both sit at zero.
uint32_t lidarBytes = 0;
// Where the robot reports in, and how that is going. Empty = LAN only.
String cloudUrl = CLOUD_URL;
uint32_t cloudOk = 0, cloudFail = 0;
int cloudCode = 0;                   // last HTTP status, surfaced in /state
volatile uint32_t cloudLastMs = 0;   // how long the last check-in took (incl. server hold)
// Single command handed from the network core to the driving core. One slot is
// enough: the server sends at most one per check-in and loop() collects it in ms.
static char cloudPending[64] = {0};
static volatile bool cloudHasCmd = false;
// The check-in body is built HERE, on the loop core, never on the network core.
// stateJson() reads navText, faultText and friends - Arduino Strings that loop()
// reassigns all the time. Building it from the cloud task meant one core copying a
// String while the other freed its buffer: heap corruption, then a hang until the
// watchdog rebooted the robot with every motor off ("stops by itself after a few
// seconds"). The cloud task now asks, loop() builds, and only the finished copy
// crosses between cores, under a lock.
static SemaphoreHandle_t cloudLock = nullptr;
static String cloudBody;
static volatile bool cloudWantBody = false, cloudBodyReady = false;
uint16_t veerMm = VEER_MM, minTurnMm = MIN_TURN_MM;
uint16_t tofAvoidMm = TOF_AVOID_MM;   // one ToF this close: turn away; both: back off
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

uint32_t brushKickUntil = 0, brushKickBAt = 0, brushKickBUntil = 0;
uint32_t brushSettleAt = 0;      // auto mode holds the wheels until then

void brushes(bool on) {
  digitalWrite(PIN_IN1, on ? HIGH : LOW);
  digitalWrite(PIN_IN2, LOW);
  digitalWrite(PIN_IN3, on ? HIGH : LOW);
#if PIN_IN4 >= 0
  digitalWrite(PIN_IN4, LOW);
#endif
  const bool wasOff = (brushTgtA == 0 && brushTgtB == 0);
  // 0 = that brush disabled; anything else at least BRUSH_MIN_PWM, or it stalls and whines.
  brushTgtA = (on && brushPwm) ? max(brushPwm, BRUSH_MIN_PWM) : 0;
  brushTgtB = (on && sidePwm) ? max(sidePwm, BRUSH_MIN_PWM) : 0;
  if (!on) {                       // stopping is immediate
    brushNowA = brushNowB = 0;
    brushKickUntil = brushKickBAt = brushKickBUntil = brushSettleAt = 0;
    ledcWrite(PIN_ENA, 0);
    ledcWrite(PIN_ENB, 0);
  } else if (wasOff) {
    // Kick-start: a DC motor through an L298N will not break static friction at a
    // low duty cycle (the driver drops ~2 V and eats short pulses). A short kick gets
    // it turning, then brushRamp() eases down to the slow speed. Main brush first,
    // side brush BRUSH_KICK_GAP_MS later, so the two inrush currents never add up.
    const uint32_t now = millis();
    brushNowA = BRUSH_KICK_PWM;
    ledcWrite(PIN_ENA, brushNowA);
    brushKickUntil = now + BRUSH_KICK_MS;
    brushNowB = 0;
    ledcWrite(PIN_ENB, 0);
    brushKickBAt = now + BRUSH_KICK_GAP_MS;
    brushSettleAt = now + BRUSH_SETTLE_MS;
  }
}

// Call often: after the kick, walks the brush PWM toward its target so the motors
// settle over ~0.7 s instead of jumping.
void brushRamp() {
  const uint32_t now = millis();
  // Runs the tick after brushes(false), by which time the caller has set navText to
  // its reason ("Stuck", "Stopped", "Docked", "Low battery"...).
  static bool wasOn = false;
  const bool isOn = brushTgtA || brushTgtB;
  if (wasOn && !isOn) brushOffWhy = navText + " @" + String(now / 1000) + "s, last cmd: " + lastCmd;
  wasOn = isOn;
  const int STEP = 4;
  if (brushKickBAt && now >= brushKickBAt) {          // second motor's turn to kick
    brushKickBAt = 0;
    if (brushTgtB) { brushNowB = BRUSH_KICK_PWM; ledcWrite(PIN_ENB, brushNowB); brushKickBUntil = now + BRUSH_KICK_MS; }
  }
  if (brushKickUntil && now >= brushKickUntil) brushKickUntil = 0;
  if (brushKickBUntil && now >= brushKickBUntil) brushKickBUntil = 0;
  if (!brushKickUntil && brushNowA != brushTgtA) {
    brushNowA += constrain(brushTgtA - brushNowA, -STEP, STEP); ledcWrite(PIN_ENA, brushNowA);
  }
  if (!brushKickBAt && !brushKickBUntil && brushNowB != brushTgtB) {
    brushNowB += constrain(brushTgtB - brushNowB, -STEP, STEP); ledcWrite(PIN_ENB, brushNowB);
  }
}

// Put the relay pin at a logic level. On an active-LOW 5 V relay module, "HIGH" must
// be a released pin, not 3.3 V: IN drives an optocoupler LED tied to 5 V, and a
// 3.3 V HIGH still leaves ~1.7 V across it - enough to keep the relay ON. That is why
// the relay stayed on at both levels. Released (input), no current flows and it drops
// out; LOW pulls it in. Active-HIGH boards are driven push-pull as usual.
static void relayPin(bool high) {
  if (vacActiveLow && high) { pinMode(PIN_VAC_RELAY, INPUT); return; }
  pinMode(PIN_VAC_RELAY, OUTPUT);
  digitalWrite(PIN_VAC_RELAY, high ? HIGH : LOW);
}

// The relay itself.
static void vacuumRelay(bool on) {
  if (on == vacuumOn) return;                 // never re-drive a relay needlessly
  vacuumOn = on;
  relayPin(vacActiveLow ? !on : on);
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
  // Auto mode only: not for "start" (brushes), manual driving, vac:on, or the trip home.
  vacuumRelay(vacuumWanted && mode == CLEANING && (moving || settling));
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
  float sps = fabsf(mmToSteps(mmps));
  // ponytail: snap out of the full-step resonance band (see MIN_STEP_HZ). Costs the
  // planner some steering precision - a gentle veer comes out wider or as a pivot.
  if (sps < MIN_STEP_HZ * 0.5f) sps = 0;
  else if (sps < MIN_STEP_HZ) sps = MIN_STEP_HZ;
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

// The route driven, for the app's map: a point every ROUTE_STEP_MM. When it is full
// every other point is dropped, so a long run stays whole, just coarser.
static const int ROUTE_MAX = 200, ROUTE_STEP_MM = 80;
int16_t routeX[ROUTE_MAX], routeY[ROUTE_MAX];
int routeN = 0;

static void routeAdd() {
  if (routeN) {
    const float dx = poseX - routeX[routeN - 1], dy = poseY - routeY[routeN - 1];
    if (dx * dx + dy * dy < (float)ROUTE_STEP_MM * ROUTE_STEP_MM) return;
  }
  if (routeN == ROUTE_MAX) {
    for (int i = 0; i < ROUTE_MAX / 2; i++) { routeX[i] = routeX[i * 2]; routeY[i] = routeY[i * 2]; }
    routeN = ROUTE_MAX / 2;
  }
  routeX[routeN] = (int16_t)poseX;
  routeY[routeN] = (int16_t)poseY;
  routeN++;
}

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
  if (mode == CLEANING || mode == RETURNING || mode == MANUAL) routeAdd();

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

// I2C bus clear. A glitch on SCL (motor or LiDAR noise) can leave a sensor stuck in the
// middle of a byte, holding SDA LOW and waiting for clocks that never come. Then every
// read returns 0x00, random addresses seem to answer, and XSHUT does not help - these
// modules stay powered through XSHUT, so their I2C logic stays stuck. Wire.begin()
// never cleared it either. The standard cure: clock SCL by hand until the sensor lets
// go of SDA, send a STOP, then restart the I2C driver. Done before every ToF start-up
// and every recovery attempt.
uint32_t i2cClears = 0, i2cStuckSda = 0;     // how often; how often SDA really was stuck

static void i2cBusClear() {
  Wire.end();
  pinMode(PIN_I2C_SDA, INPUT_PULLUP);
  pinMode(PIN_I2C_SCL, OUTPUT_OPEN_DRAIN);
  digitalWrite(PIN_I2C_SCL, HIGH);
  delayMicroseconds(10);
  i2cClears++;
  if (digitalRead(PIN_I2C_SDA) == LOW) i2cStuckSda++;
  for (int i = 0; i < 9; i++) {                // up to 9 clocks finish any byte + ACK
    digitalWrite(PIN_I2C_SCL, LOW);  delayMicroseconds(10);
    digitalWrite(PIN_I2C_SCL, HIGH); delayMicroseconds(10);
  }
  pinMode(PIN_I2C_SDA, OUTPUT_OPEN_DRAIN);     // STOP: SDA rises while SCL is high
  digitalWrite(PIN_I2C_SDA, LOW);  delayMicroseconds(10);
  digitalWrite(PIN_I2C_SCL, HIGH); delayMicroseconds(10);
  digitalWrite(PIN_I2C_SDA, HIGH); delayMicroseconds(10);
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(100000);
}

// These ToF modules do NOT reset to 0x29 when XSHUT goes low: XSHUT takes them off the
// bus, but they come back at whatever address they had. So "release XSHUT, init at
// 0x29" fails, and worse - if both sensors ever answered together, one setAddress()
// moved BOTH, and they stayed stuck at the same address for good (the right one hid
// behind the left at 0x30 and was "not found" at any address of its own).
//
// So never assume where a sensor is. With only one sensor released, find the VL53L0X
// wherever it answers (model-ID register 0xC0 reads 0xEE), move it home to 0x29, and
// set it up at its own address from there.
static uint8_t tofFind(uint8_t skip) {
  bool at29 = false;
  for (uint8_t a = 0x08; a < 0x78; a++) {
    if (a == skip) continue;
    Wire.beginTransmission(a);
    if (Wire.endTransmission() != 0) continue;
    if (a == 0x29) at29 = true;
    // A few tries: right after XSHUT a sensor can ACK before its registers read back.
    // Register read exactly as the VL53L0X library does it: write the register index
    // and STOP, then read. A repeated start (endTransmission(false)) read back 0x00 on
    // a freshly reset sensor at 0x29, so it was "not found" after every restart.
    for (int t = 0; t < 3; t++) {
      Wire.beginTransmission(a);
      Wire.write(0xC0);
      Wire.endTransmission();
      if (Wire.requestFrom(a, (uint8_t)1) == 1 && Wire.read() == 0xEE) return a;
      delay(5);
    }
  }
  // Something answers at the factory address but would not show its ID: let init()
  // decide - it checks the model ID itself and fails cleanly if it is not a VL53L0X.
  return at29 ? 0x29 : 0;
}

// `skip` = the address the OTHER sensor is parked at (it must stay put).
static bool tofBringUp(VL53L0X& t, uint8_t target, uint8_t skip) {
  t = VL53L0X();                               // a fresh object talks to 0x29
  const uint8_t at = tofFind(skip);
  if (!at) return false;
  if (at != 0x29) {                            // move it home first
    Wire.beginTransmission(at);
    Wire.write(0x8A);                          // I2C_SLAVE_DEVICE_ADDRESS
    Wire.write(0x29);
    Wire.endTransmission();
    delay(2);
  }
  // A freshly powered VL53L0X drives its I2C pads in 1V8 mode. The library switches
  // to 2V8 only AFTER reading the model ID - and on this bus that read fails in 1V8
  // mode, so init() gave up before ever switching: every sensor fresh from power-off
  // was "not found", while ones still set up from before (already 2V8) always worked.
  // Switch first; it is a plain write, which works even when reads do not.
  Wire.beginTransmission(0x29);
  Wire.write(0x89);                            // VHV_CONFIG_PAD_SCL_SDA__EXTSUP_HV
  Wire.write(0x01);                            // 2V8 I/O
  Wire.endTransmission();
  delay(2);
  t.setTimeout(250);
  if (!t.init()) return false;
  t.setAddress(target);
  t.startContinuous(50);
  return true;
}

static bool tofRevive(VL53L0X& t, int xshut, uint8_t addr) {
  i2cBusClear();                               // a stuck bus is the usual reason it died
  digitalWrite(xshut, LOW);
  delay(5);
  digitalWrite(xshut, HIGH);
  delay(50);
  return tofBringUp(t, addr, addr == 0x30 ? 0x31 : 0x30);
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

void setupToF();
void readSensors() {
  if (!tofLok && !tofRok) {
    // Both gone (sensor rail glitch, loose 3V3/GND/SDA/SCL): after a power blip both sit
    // at 0x29 with XSHUT high, so reviving them one at a time just collides. Redo the
    // full staggered start instead, ~every 5 s, and only while parked.
    distL = distR = 0;
    if (++tofBadL >= TOF_REVIVE_AT && (mode == IDLE || mode == DOCKED)) { tofBadL = tofBadR = 0; setupToF(); }
  } else {
    tofSample(tofL, tofLok, distL, tofBadL, PIN_TOF_L_XSHUT, 0x30);
    tofSample(tofR, tofRok, distR, tofBadR, PIN_TOF_R_XSHUT, 0x31);
  }
  if (tofLok && tofRok && faultText.indexOf("ToF") >= 0) faultText = "";   // recovered
  lineRawL = (digitalRead(PIN_LINE_L) == LOW) == lineActiveLow;
  lineRawR = (digitalRead(PIN_LINE_R) == LOW) == lineActiveLow;
  debounceLine(lineRawL, lineL, lineCntL);
  debounceLine(lineRawR, lineR, lineCntR);
}

float batteryVolts() {
#if PIN_BATT_ADC < 0
  return 0;
#else
  // 64 samples smooths the ESP32's noisy SAR ADC. analogReadMilliVolts applies the
  // chip's factory (eFuse) calibration; raw counts x 3.3/4095 does not, and the
  // ESP32's ADC is far from linear - it read a healthy pack as nearly flat.
  uint32_t acc = 0;
  for (int i = 0; i < 64; i++) acc += analogReadMilliVolts(PIN_BATT_ADC);
  return (acc / 64.0f) / 1000.0f * BATT_DIVIDER;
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
  const uint16_t ahead = lidarLive() ? lidar.nearest(0, 15) : 0;   // stale sectors lie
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
  v.tofLeftMm    = tofLeft();
  v.tofRightMm   = tofRight();
  v.cliffLeft    = lineOn && cliffLeftSide();
  v.cliffRight   = lineOn && cliffRightSide();
  // The LiDAR only counts while it is switched on AND live. Its sectors keep their last
  // values when it stops sending, so a LiDAR that sent a few revolutions and went quiet
  // left phantom walls the robot kept reacting to. Otherwise: ToF-only automation.
  if (!lidarLive()) return v;
  // The LiDAR is rotated by lidar.frontDeg, so its queries already speak the robot's frame.
  v.frontMm      = lidar.nearest(0, 20);
  v.frontLeftMm  = lidar.nearest(45, 20);
  v.frontRightMm = lidar.nearest(-45, 20);
  v.bestGapMm    = lidar.bestGap(autoStopMm * 3, &v.bestGapDeg);
  // How wide is it. Counted at 1.5x the stop distance: a flat wall at exactly stopMm is
  // only that close dead ahead (it is further off at an angle), so at 1x it read as a
  // 1-sector "chair leg" and got steered at instead of U-turned from.
  v.frontBlocked = (uint8_t)lidar.blockedCount(30, autoStopMm * 3 / 2);
  return v;
}

static const char* PHASE_NAME[] = {"Cleaning lane", "Backing off", "Turning",
                                   "Changing lane", "Turning", "Finding a way out",
                                   "Stuck", "Finished", "Turning away"};

// Crossing the room to somewhere the map says is still dirty, instead of running
// lanes. seekTries stops a patch that cannot actually be reached (behind a chair
// leg, say) from being chased forever.
bool seeking = false;
float seekX = 0, seekY = 0;
uint8_t seekTries = 0;
static const uint8_t SEEK_MAX = 8;

void autoStep() {
  // Full speed on ToF-only automation (LiDAR switched off); half speed only when the
  // LiDAR is meant to be in use but has gone quiet, i.e. the robot lost a sense it expects.
  planner.cfg.cruiseMmps = (lidarOn && !lidarOk) ? cruiseMmps * 0.5f : cruiseMmps;
  planner.cfg.turnMmps   = turnMmps;
  planner.cfg.stopMm     = autoStopMm;
  planner.cfg.laneWidthMm = LANE_WIDTH_MM;
  planner.cfg.veerMm     = veerMm;
  planner.cfg.minTurnMm  = minTurnMm;
  planner.cfg.veerGain   = veerGain;
  planner.cfg.wallSectors = wallSectors;
  planner.cfg.escapeOnBlock = escapeOnBlock;
  planner.cfg.tofAvoidMm = tofAvoidMm;

  // Let the brushes spin up before the wheels start: their start-up current is
  // what was stalling the steppers when both began at once.
  if (brushSettleAt && millis() < brushSettleAt) { halt(); navText = "Starting brushes"; return; }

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
//
// The scan goes in in the ROBOT's frame (lidar.robotScan folds the mount angle in);
// the raw sensor-frame sectors put the whole map 180 degrees out on a flipped mount.
//
// Revolutions taken while the robot is spinning are skipped. One revolution takes
// ~150 ms, an in-place turn covers ~10 degrees in that time, so the scan is smeared
// round an arc and a straight wall goes in as a curved one, a few cells thick.
float mapLastTh = NAN;
void updateMap() {
  if (!lidarLive() || lidar.revs == mapRev) return;
  mapRev = lidar.revs;
  float turned = isnan(mapLastTh) ? 0 : poseTh - mapLastTh;
  while (turned > PI) turned -= TWO_PI;
  while (turned < -PI) turned += TWO_PI;
  mapLastTh = poseTh;
  if (fabsf(turned) > 0.07f) return;                 // > ~4 degrees this revolution

  static uint16_t scan[LIDAR_SECTORS];
  lidar.robotScan(scan);
  // Only correct once there is enough map to correct against, and only while
  // driving - a stationary robot has nothing to drift.
  if (mode == CLEANING || mode == RETURNING) {
    if (gmap.freeCells() > 200 && gmap.localiseFast(poseX, poseY, poseTh, scan, LIDAR_SECTORS, 8000)) {
      mapFixes++;
      syncOdom();                  // the wheels have not moved; only our idea of where they are
    }
  }
  gmap.integrate(poseX, poseY, poseTh, scan, LIDAR_SECTORS, 8000, 1500);
  if (mode == CLEANING && brushOn) gmap.markCleaned(poseX, poseY, LANE_WIDTH_MM);
}

// -------------------------------------------------------------------- command
void loadMask();
void applyCommand(const String& c) {
  lastCmd = c + " @" + String(millis() / 1000) + "s";
  // Any other command (stop above all) ends a mask calibration that is spinning the
  // robot - without saving a half-learnt mask.
  if (maskCalUntil && c != "cal:mask") { maskCalUntil = 0; lidar.endMask(); lidar.clearMask(); loadMask(); }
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
    routeN = 0;                                  // a fresh route on the map for this run
    planner.begin(poseTh);
    gmap.clear(); mapFixes = 0; seeking = false; seekTries = 0;
    brushOn = true; cleaningLoad(true); navText = "Auto cleaning";
  } else if (c == "home" || c == "dock") {
    // Brushes belong to auto cleaning (or the manual page's own switch), not the trip home.
    brushOn = false; cleaningLoad(false);
    mode = RETURNING; avoidUntil = 0; navText = "Returning to dock";
  } else if (c.startsWith("manual:")) {
    // Taking over from auto ends its cleaning: brushes and suction stop with it. In
    // manual they run only when the Manual page's Brushes button turns them on.
    if (mode == CLEANING || mode == RETURNING) { brushOn = false; cleaningLoad(false); }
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
    // Learn which bearings look at the robot's own body. The robot spins slowly in
    // place for 10 s: the vacuum motor turns with the LiDAR and returns the same short
    // range on every revolution, while the room sweeps past and does not.
    mode = IDLE; halt(); brushOn = false; cleaningLoad(false);
    lidar.clearMask();
    lidar.beginMask();
    maskCalUntil = millis() + 10000;
    navText = "Learning the robot's own outline - spinning (10 s)";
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
// "lmask2": per-sector ranges. The old "lmask" held 1-byte flags and is ignored.
void saveMask() { prefs.putBytes("lmask2", lidar.maskMm, sizeof lidar.maskMm); }
void loadMask() {
  if (prefs.getBytesLength("lmask2") == sizeof lidar.maskMm)
    prefs.getBytes("lmask2", lidar.maskMm, sizeof lidar.maskMm);
}

void loadSchedules() {
  prefs.getBytes("sched", scheds, sizeof(scheds));
  tzMinutes = prefs.getInt("tz", TZ_MINUTES);
}
void saveSchedules() { prefs.putBytes("sched", scheds, sizeof(scheds)); }

void startNtp() {
  // Non-blocking; clockOk flips once a real time actually arrives.
  //
  // Servers by IP ADDRESS, not name. With names, SNTP keeps a DNS lookup pending; every
  // cloud check-in's hostByName() clears the DNS cache, which fires SNTP's pending
  // callback on the CLOUD task without the lwIP core lock -> "assert failed:
  // udp_new_ip_type ... Required to lock TCPIP core" -> panic, the robot restarting
  // every minute or so (and the ToFs coming back confused). Decoded from a crash
  // backtrace: cloudCheckin -> hostByName -> dns_clear_cache -> sntp_request -> udp_new.
  // time.google.com (216.239.35.0/.4) and time.cloudflare.com (162.159.200.1).
  configTime(tzMinutes * 60, 0, "216.239.35.0", "162.159.200.1", "216.239.35.4");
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
  j += ",\"brushOffWhy\":\"" + brushOffWhy + "\",\"lastCmd\":\"" + lastCmd + "\"";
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
  j += ",\"lidarOn\":" + String(lidarOn ? "true" : "false");
  j += ",\"i2cClears\":" + String(i2cClears) + ",\"i2cStuckSda\":" + String(i2cStuckSda);
  j += ",\"lidarRevs\":" + String(lidar.revs);
  j += ",\"mapFree\":" + String(gmap.freeCells()) + ",\"mapCleaned\":" + String(gmap.cleanedCells());
  j += ",\"mapCoverage\":" + String(gmap.coverage()) + ",\"mapFixes\":" + String(mapFixes);
  j += ",\"cloudOk\":" + String(cloudOk) + ",\"cloudFail\":" + String(cloudFail) + ",\"cloudCode\":" + String(cloudCode);
  j += ",\"cloudLastMs\":" + String(cloudLastMs);
  j += ",\"lidarBytes\":" + String(lidarBytes) + ",\"lidarBaud\":" + String(lidarBaud);
  j += ",\"lidarMasked\":" + String(lidar.maskedCount());
  j += ",\"lidarRaw\":\"";
  for (int i = 0; i < 32; i++) { char h[4]; snprintf(h, sizeof h, "%02X", lidarRaw[(lidarRawI + i) & 31]); j += h; }
  j += "\"";
  j += ",\"autoStopMm\":" + String(autoStopMm);
  j += ",\"frontBlocked\":" + String(lidar.blockedCount(30, autoStopMm)) + ",\"wallSectors\":" + String(wallSectors);
  j += ",\"veerMm\":" + String(veerMm) + ",\"minTurnMm\":" + String(minTurnMm) + ",\"veerGain\":" + String(veerGain, 2);
  j += ",\"tofAvoidMm\":" + String(tofAvoidMm);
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
  j += ",\"resetWhy\":\"" + String(resetWhy) + "\",\"brownouts\":" + String(brownouts);
  j += ",\"crash\":\"" + crashInfo + "\"";
  j += ",\"lidarCw\":" + String(lidarCw ? "true" : "false");
  // Robot frame: index k is k*5 degrees counter-clockwise from the nose, which is what
  // the app's radar and map assume.
  j += ",\"scan\":[";
  for (int i = 0; i < LIDAR_SECTORS; i++) { if (i) j += ','; j += String(lidar.robotSector(i)); }
  j += "]}";
  return j;
}

void handleScan() {
  String j = "{\"sectors\":" + String(LIDAR_SECTORS) + ",\"degPerSector\":5,\"mm\":[";
  for (int i = 0; i < LIDAR_SECTORS; i++) { if (i) j += ','; j += String(lidar.robotSector(i)); }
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
      ",\"seekX\":" + String(seekX, 0) + ",\"seekY\":" + String(seekY, 0) + ",\"route\":[";
  for (int i = 0; i < routeN; i++) j += String(i ? ",[" : "[") + routeX[i] + "," + routeY[i] + "]";
  j += "],\"g\":\"";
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

// GET /diag                              -> how each stepper is set up in software
// GET /diag?raw=l|r&hz=300&n=600&dir=0|1 -> bit-bang that driver's STEP/DIR pins
//   directly, bypassing FastAccelStepper and its MCPWM/PCNT hardware. Smooth here but
//   buzzing in the normal wheel test = library side. Buzzing here too = not software.
//   Reboots afterwards to hand the pins back to the library.
static String stepperInfo(FastAccelStepper* s, int step, int dir, bool inv) {
  if (!s) return "null";
  return String("{\"step\":") + step + ",\"dir\":" + dir + ",\"inverted\":" + (inv ? "true" : "false") +
         ",\"driver\":\"" + s->driverTypeString() + "\",\"pos\":" + String(s->getCurrentPosition()) +
         ",\"running\":" + (s->isRunning() ? "true" : "false") + "}";
}

// /diag?short=1 : are any two stepper control wires touching? Drives each pin in turn
// while the others float on a weak pull, then the opposite way. A pin that follows the
// driven one is wired to it. A wheel may twitch a step or two. Reboots afterwards.
static void diagShort() {
  const int pins[] = {PIN_L_STEP, PIN_L_DIR, PIN_R_STEP, PIN_R_DIR, PIN_STEPPER_EN};
  const int N = sizeof pins / sizeof pins[0];
  mode = IDLE; halt();
  if (left) left->forceStop();
  if (right) right->forceStop();
  delay(50);
  for (int p : pins) esp_rom_gpio_connect_out_signal(p, SIG_GPIO_OUT_IDX, false, false);
  String j = "{\"ok\":true,\"pins\":[25,26,27,14,17],\"links\":[";
  bool first = true;
  for (int a = 0; a < N; a++) {
    for (int b = 0; b < N; b++) if (b != a) pinMode(pins[b], INPUT_PULLDOWN);
    pinMode(pins[a], OUTPUT); digitalWrite(pins[a], HIGH); delay(2);
    bool hi[8]; for (int b = 0; b < N; b++) hi[b] = digitalRead(pins[b]);
    for (int b = 0; b < N; b++) if (b != a) pinMode(pins[b], INPUT_PULLUP);
    digitalWrite(pins[a], LOW); delay(2);
    for (int b = 0; b < N; b++) {
      if (b == a) continue;
      const bool lo = !digitalRead(pins[b]);
      if (hi[b] || lo) {
        j += String(first ? "" : ",") + "{\"driven\":" + pins[a] + ",\"follows\":" + pins[b] +
             ",\"high\":" + (hi[b] ? "true" : "false") + ",\"low\":" + (lo ? "true" : "false") + "}";
        first = false;
      }
    }
  }
  sendJson(j + "],\"reboot\":true}");
  delay(300);
  ESP.restart();
}

void handleDiag() {
  if (server.hasArg("short")) { diagShort(); return; }
  if (server.hasArg("xmap")) {
    // Every address that answers, for each XSHUT combination. Two sensors stuck at the
    // same address show up as: that address answers with ONLY the left on, and ALSO
    // with ONLY the right on.
    pinMode(PIN_TOF_L_XSHUT, OUTPUT); pinMode(PIN_TOF_R_XSHUT, OUTPUT);
    auto scanAll = [](bool l, bool r) {
      digitalWrite(PIN_TOF_L_XSHUT, l); digitalWrite(PIN_TOF_R_XSHUT, r);
      delay(30);
      String s = "[";
      bool first = true;
      for (uint8_t a = 0x08; a < 0x78; a++) {
        Wire.beginTransmission(a);
        if (Wire.endTransmission() == 0) { s += String(first ? "" : ",") + "\"0x" + String(a, HEX) + "\""; first = false; }
      }
      return s + "]";
    };
    String j = "{\"bothOff\":" + scanAll(LOW, LOW) + ",\"onlyLeftGPIO4\":" + scanAll(HIGH, LOW) +
               ",\"onlyRightGPIO13\":" + scanAll(LOW, HIGH) + ",\"bothOn\":" + scanAll(HIGH, HIGH) + "}";
    sendJson(j);
    return;
  }
  if (server.hasArg("power")) {
    // Are the ToF boards powered? Each breakout pulls XSHUT/SDA/SCL up to its OWN VIN
    // (~10k). Released with only the ESP32's weak pull-DOWN (~45k): HIGH = something
    // powered is pulling up (board has VIN); LOW = no pull-up = board unpowered.
    // GPIO15 too: a connected, powered LiDAR TX DRIVES its idle line high, so it reads
    // 1 even against the pull-down; an unconnected line reads 0.
    Wire.end();
    Serial2.end();
    const int pins[] = {PIN_TOF_L_XSHUT, PIN_TOF_R_XSHUT, PIN_I2C_SDA, PIN_I2C_SCL, PIN_LIDAR_RX};
    String j = "{";
    for (int p : pins) {
      gpio_reset_pin((gpio_num_t)p);
      gpio_set_direction((gpio_num_t)p, GPIO_MODE_INPUT);
      gpio_set_pull_mode((gpio_num_t)p, GPIO_PULLDOWN_ONLY);
    }
    delay(20);
    for (int p : pins)
      j += String(p == PIN_TOF_L_XSHUT ? "" : ",") + "\"gpio" + String(p) + "\":" + String(gpio_get_level((gpio_num_t)p));
    // Restore: XSHUT driven high (sensors on), I2C back up, full re-init next tick.
    pinMode(PIN_TOF_L_XSHUT, OUTPUT); digitalWrite(PIN_TOF_L_XSHUT, HIGH);
    pinMode(PIN_TOF_R_XSHUT, OUTPUT); digitalWrite(PIN_TOF_R_XSHUT, HIGH);
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
    Wire.setClock(100000);
    Serial2.begin(lidarBaud, SERIAL_8N1, PIN_LIDAR_RX, -1);
    tofLok = tofRok = false; tofBadL = TOF_REVIVE_AT;
    sendJson(j + "}");
    return;
  }
  if (server.hasArg("bb")) {
    // Bit-banged I2C address probe on SDA/SCL, with the Wire driver shut down: does
    // anything ACK when the ESP32's I2C peripheral is not involved at all? Then the
    // driver is re-created and scanned again, to see whether a restart revives it.
    Wire.end();
    // swap=1 tries SDA on GPIO22 and SCL on GPIO21, in case the two are crossed.
    const bool swap = server.arg("bb") == "swap";
    const gpio_num_t SDA_ = (gpio_num_t)(swap ? PIN_I2C_SCL : PIN_I2C_SDA);
    const gpio_num_t SCL_ = (gpio_num_t)(swap ? PIN_I2C_SDA : PIN_I2C_SCL);
    for (gpio_num_t p : {SDA_, SCL_}) {
      gpio_reset_pin(p);
      gpio_set_direction(p, GPIO_MODE_INPUT_OUTPUT_OD);
      gpio_set_pull_mode(p, GPIO_PULLUP_ONLY);
      gpio_set_level(p, 1);
    }
    auto sda = [&](int v) { gpio_set_level(SDA_, v); delayMicroseconds(10); };
    auto scl = [&](int v) { gpio_set_level(SCL_, v); delayMicroseconds(10); };
    auto probe = [&](uint8_t addr) {
      sda(1); scl(1); sda(0); scl(0);                        // START
      const uint8_t b = addr << 1;                           // write
      for (int i = 7; i >= 0; i--) { sda((b >> i) & 1); scl(1); scl(0); }
      sda(1); scl(1);
      const bool ack = gpio_get_level(SDA_) == 0;            // device pulls SDA low
      scl(0); sda(0); scl(1); sda(1);                        // STOP
      return ack;
    };
    String j = "{\"idleSDA\":" + String(gpio_get_level(SDA_)) + ",\"idleSCL\":" + String(gpio_get_level(SCL_)) + ",\"bitbangAck\":[";
    bool first = true;
    for (uint8_t a = 0; a < 128; a++) if (probe(a)) { j += String(first ? "" : ",") + "\"0x" + String(a, HEX) + "\""; first = false; }
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
    Wire.setClock(100000);
    j += "],\"wireAfterRestart\":[";
    first = true;
    for (uint8_t a = 1; a < 127; a++) {
      Wire.beginTransmission(a);
      if (Wire.endTransmission() == 0) { j += String(first ? "" : ",") + "\"0x" + String(a, HEX) + "\""; first = false; }
    }
    tofLok = tofRok = false; tofBadL = TOF_REVIVE_AT;
    sendJson(j + "]}");
    return;
  }
  if (server.hasArg("pins")) {
    // Raw pad levels, sampled ~200 ms each, without reconfiguring anything. A LiDAR
    // that is sending makes GPIO15 toggle thousands of times; an idle UART line sits
    // HIGH; a dead/shorted one sits LOW. XSHUT pins should sit HIGH (sensors on).
    const int pins[] = {PIN_LIDAR_RX, PIN_TOF_L_XSHUT, PIN_TOF_R_XSHUT, PIN_I2C_SDA, PIN_I2C_SCL};
    String j = "{";
    for (int p : pins) {
      // gpio_get_level reads the pad register directly. digitalRead refuses pins a
      // peripheral owns (UART on 15, I2C on 21/22) and returns 0 after logging.
      uint32_t hi = 0, n = 0, edges = 0;
      int last = gpio_get_level((gpio_num_t)p);
      const uint32_t t0 = micros();
      while (micros() - t0 < 200000) {
        const int v = gpio_get_level((gpio_num_t)p);
        if (v != last) edges++;
        last = v; hi += v; n++;
      }
      j += String(p == PIN_LIDAR_RX ? "" : ",") + "\"gpio" + String(p) + "\":{\"highPct\":" +
           String(hi * 100 / (n ? n : 1)) + ",\"edges\":" + String(edges) + ",\"samples\":" + String(n) + "}";
    }
    j += ",\"lidarBytes\":" + String(lidarBytes) + ",\"uart2Ok\":" + String((bool)Serial2 ? "true" : "false") + "}";
    sendJson(j);
    return;
  }
  if (server.hasArg("idclk")) {
    // D4 sensor alone, model-ID registers at several bus speeds. Expect EE/AA/10.
    // Correct only at a low speed = slow edges / loaded bus, not a dead sensor.
    pinMode(PIN_TOF_L_XSHUT, OUTPUT); pinMode(PIN_TOF_R_XSHUT, OUTPUT);
    digitalWrite(PIN_TOF_R_XSHUT, LOW); digitalWrite(PIN_TOF_L_XSHUT, HIGH);
    delay(30);
    String j = "{";
    const uint32_t clks[] = {100000, 50000, 10000};
    for (uint32_t c : clks) {
      Wire.setClock(c);
      j += "\"" + String(c / 1000) + "kHz\":[";
      for (uint8_t r = 0xC0; r <= 0xC2; r++) {
        Wire.beginTransmission(0x29); Wire.write(r); const uint8_t e = Wire.endTransmission(false);
        const int v = (Wire.requestFrom((uint8_t)0x29, (uint8_t)1) == 1) ? Wire.read() : -1;
        j += String(r == 0xC0 ? "" : ",") + "\"" + String(v, HEX) + (e ? "/e" + String(e) : "") + "\"";
      }
      j += c == 10000 ? "]" : "],";
    }
    Wire.setClock(100000);
    tofLok = tofRok = false; tofBadL = TOF_REVIVE_AT;
    sendJson(j + "}");
    return;
  }
  if (server.hasArg("xshut")) {
    // Does each XSHUT actually switch its sensor off? For each combination of the two
    // XSHUT pins, report whether 0x29 answers and what its model-ID register reads
    // (0xEE = exactly one VL53L0X; garbage = two talking at once; none = both off).
    auto probe = [](bool l, bool r) {
      digitalWrite(PIN_TOF_L_XSHUT, l); digitalWrite(PIN_TOF_R_XSHUT, r);
      delay(30);
      Wire.beginTransmission(0x29);
      if (Wire.endTransmission() != 0) return String("\"none\"");
      Wire.beginTransmission(0x29); Wire.write(0xC0); Wire.endTransmission(false);
      const int id = (Wire.requestFrom((uint8_t)0x29, (uint8_t)1) == 1) ? Wire.read() : -1;
      return String(id);
    };
    pinMode(PIN_TOF_L_XSHUT, OUTPUT); pinMode(PIN_TOF_R_XSHUT, OUTPUT);
    String j = "{\"bothLow\":" + probe(LOW, LOW) + ",\"onlyD4High\":" + probe(HIGH, LOW) +
               ",\"onlyD13High\":" + probe(LOW, HIGH) + ",\"bothHigh\":" + probe(HIGH, HIGH) + "}";
    tofLok = tofRok = false; tofBadL = TOF_REVIVE_AT;    // let readSensors() redo the full start
    sendJson(j);
    return;
  }
  if (server.hasArg("i2c")) {
    // Who answers on the bus right now. 0x30/0x31 = both ToF re-addressed and fine;
    // 0x29 = a sensor that reset and lost its address; nothing = power/SDA/SCL.
    String j = "{\"tofL\":" + String(tofLok ? "true" : "false") + ",\"tofR\":" + String(tofRok ? "true" : "false") + ",\"found\":[";
    bool first = true;
    for (uint8_t a = 1; a < 127; a++) {
      Wire.beginTransmission(a);
      if (Wire.endTransmission() != 0) continue;
      // Register 0xC0 is the VL53L0X model ID and always reads 0xEE on one.
      Wire.beginTransmission(a); Wire.write(0xC0); Wire.endTransmission(false);
      const int id = (Wire.requestFrom(a, (uint8_t)1) == 1) ? Wire.read() : -1;
      j += String(first ? "" : ",") + "{\"addr\":\"0x" + String(a, HEX) + "\",\"reg0xC0\":" + String(id) +
           ",\"vl53l0x\":" + (id == 0xEE ? "true" : "false") + "}";
      first = false;
    }
    sendJson(j + "]}");
    return;
  }
  if (!server.hasArg("raw")) {
    sendJson("{\"left\":" + stepperInfo(left, PIN_L_STEP, PIN_L_DIR, invL) +
             ",\"right\":" + stepperInfo(right, PIN_R_STEP, PIN_R_DIR, invR) +
             ",\"enPin\":" + String(PIN_STEPPER_EN) + ",\"sidesSwapped\":" + (sidesSwapped ? "true" : "false") + "}");
    return;
  }
  const bool isL = server.arg("raw") == "l";
  const int step = isL ? PIN_L_STEP : PIN_R_STEP, dir = isL ? PIN_L_DIR : PIN_R_DIR;
  const uint32_t hz = constrain(server.arg("hz").toInt() ?: 300, 50, 2000);
  const uint32_t n = constrain(server.arg("n").toInt() ?: 600, 1, (long)hz * 10);   // max ~10 s
  const bool d = server.arg("dir") == "1";
  const uint32_t from = server.hasArg("from") ? constrain(server.arg("from").toInt(), 20, (long)hz) : hz / 4;
  sendJson(String("{\"ok\":true,\"raw\":\"") + (isL ? "left" : "right") + "\",\"step\":" + step +
           ",\"dir\":" + dir + ",\"dirLevel\":" + d + ",\"from\":" + from + ",\"hz\":" + hz + ",\"n\":" + n + ",\"reboot\":true}");
  delay(100);                                  // let the reply leave before blocking

  mode = IDLE; halt();
  if (left) left->forceStop();
  if (right) right->forceStop();
  delay(50);
  esp_rom_gpio_connect_out_signal(step, SIG_GPIO_OUT_IDX, false, false);   // take STEP back from MCPWM
  pinMode(step, OUTPUT); digitalWrite(step, LOW);
  pinMode(dir, OUTPUT);  digitalWrite(dir, d ? HIGH : LOW);
  steppersOn();
  delay(20);
  for (uint32_t i = 0; i < n; i++) {
    // ponytail: linear ramp from `from` (default hz/4) over the first 100 steps
    const uint32_t f = i < 100 ? from + (hz - from) * i / 100 : hz;
    digitalWrite(step, HIGH); delayMicroseconds(5);
    digitalWrite(step, LOW);  delayMicroseconds(1000000 / f - 5);
    if ((i & 63) == 0) yield();
  }
  delay(300);
  ESP.restart();
}

// Split from the route so a tuning change can arrive either from the LAN or as a
// "set:key:value" instruction handed down on a cloud check-in.
void applySet(const String& k, float v) {
  if (k == "brush") { brushPwm = (int)constrain(v, 0, 255); prefs.putInt("brush3", brushPwm); }
  else if (k == "side") { sidePwm = (int)constrain(v, 0, 255); prefs.putInt("side3", sidePwm); }
  else if (k == "cruise") cruiseMmps = constrain(v, 30, 400);   // mm/s
  else if (k == "manual") manualMmps = constrain(v, 30, 400);   // mm/s
  else if (k == "accel") accelMmps2 = constrain(v, 50, 2000);   // mm/s^2
  else if (k == "tofstop") tofStopMm = (int)constrain(v, 30, 600);
  else if (k == "autostop") autoStopMm = (int)constrain(v, 80, 900);
  else if (k == "lidarflip") { lidarFlipped = v != 0; prefs.putBool("lflip", lidarFlipped);
                               lidar.frontDeg = lidarFlipped ? 180 : 0; }
  else if (k == "lidar") { lidarOn = v != 0; prefs.putBool("lidar", lidarOn); }
  else if (k == "lidarcw") {
    // Mirroring changes which sector every return lands in, so the learnt body mask
    // and the map built so far are both in the old frame: drop them.
    lidarCw = v != 0; prefs.putBool("lcw", lidarCw); lidar.clockwise = lidarCw;
    lidar.clearMask(); saveMask(); lidar.clear(); gmap.clear(); mapFixes = 0;
  }
  else if (k == "sideswap")  { sidesSwapped = v != 0; prefs.putBool("sswap", sidesSwapped); }
  else if (k == "turn") turnMmps = constrain(v, 20, 400);
  else if (k == "wallsectors") wallSectors = (uint8_t)constrain(v, 1, 13);
  else if (k == "serpentine") { escapeOnBlock = (v == 0); prefs.putBool("serp", !escapeOnBlock); }
  else if (k == "veer") veerMm = (uint16_t)constrain(v, 100, 2000);
  else if (k == "minturn") minTurnMm = (uint16_t)constrain(v, 40, 500);
  else if (k == "tofavoid") tofAvoidMm = (uint16_t)constrain(v, 40, 600);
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
  i2cBusClear();                     // free a sensor left stuck mid-byte (see i2cBusClear)
  // One sensor on the bus at a time, each found wherever it is (see tofBringUp).
  pinMode(PIN_TOF_L_XSHUT, OUTPUT);
  pinMode(PIN_TOF_R_XSHUT, OUTPUT);
  digitalWrite(PIN_TOF_L_XSHUT, LOW);
  digitalWrite(PIN_TOF_R_XSHUT, LOW);
  delay(20);
  scanI2C("both off");               // expect nothing here

  // LEFT first, then the right with the left's XSHUT (GPIO4) still HIGH. On this
  // robot the right sensor only answers while GPIO4 is high as well (bus map: GPIO13
  // alone -> nothing, both -> 0x29 + 0x30). Bringing the right up first with GPIO4
  // held low - as one version did - meant it was never found at boot.
  digitalWrite(PIN_TOF_L_XSHUT, HIGH);
  delay(30);
  scanI2C("left only");
  tofLok = tofBringUp(tofL, 0x30, 0);
  Serial.printf("ToF left  : %s\n", tofLok ? "ok @0x30" : "NOT FOUND");

  digitalWrite(PIN_TOF_R_XSHUT, HIGH);
  delay(50);
  scanI2C("both on");
  tofRok = tofBringUp(tofR, 0x31, tofLok ? 0x30 : 0);
  Serial.printf("ToF right : %s\n", tofRok ? "ok @0x31" : "NOT FOUND");

  scanI2C("final");
  if (!tofLok && !tofRok) faultText = "No ToF sensors on the I2C bus — check 3V3, SDA 21, SCL 22, XSHUT 4/13";
  else if (!tofLok) faultText = "Left ToF not found (XSHUT GPIO4)";
  else if (!tofRok) faultText = "Right ToF not found (XSHUT GPIO13)";
}

void setup() {
  // L298N inputs LOW first, before anything slow: until now they float, and a
  // floating L298N input reads HIGH - a brush that spins the moment power comes on.
  pinMode(PIN_IN1, OUTPUT); digitalWrite(PIN_IN1, LOW);
  pinMode(PIN_IN2, OUTPUT); digitalWrite(PIN_IN2, LOW);
  pinMode(PIN_IN3, OUTPUT); digitalWrite(PIN_IN3, LOW);
  pinMode(PIN_ENA, OUTPUT); digitalWrite(PIN_ENA, LOW);
  pinMode(PIN_ENB, OUTPUT); digitalWrite(PIN_ENB, LOW);
  Serial.begin(115200);

  prefs.begin("vac", false);
  cloudUrl = prefs.getString("cloud", CLOUD_URL);
  escapeOnBlock = !prefs.getBool("serp", true);
  lidarFlipped = prefs.getBool("lflip", LIDAR_FLIPPED_DEFAULT);
  sidesSwapped = prefs.getBool("sswap", SIDES_SWAPPED_DEFAULT);
  lidar.frontDeg = lidarFlipped ? 180 : 0;
  lidarCw = prefs.getBool("lcw", LIDAR_CLOCKWISE_DEFAULT);
  lidarOn = prefs.getBool("lidar", LIDAR_USE_DEFAULT);
  lidar.clockwise = lidarCw;
  invL = prefs.getBool("invl", INVERT_LEFT_DEFAULT);
  invR = prefs.getBool("invr", INVERT_RIGHT_DEFAULT);
  lineOn = prefs.getBool("line", LINE_SENSORS_FITTED);
  lineActiveLow = prefs.getBool("linelow", LINE_ACTIVE_LOW);
  avoidOn = prefs.getBool("avoid", true);
  vacWithStart = prefs.getBool("vac", true);
  vacActiveLow = prefs.getBool("vaclow", RELAY_ACTIVE_LOW);
  loadSchedules();
  loadMask();
  // "brush3"/"side3": new keys so the stall-level speeds saved under "brush2"/"side2"
  // are dropped and the working defaults take over.
  brushPwm = prefs.getInt("brush3", BRUSH_PWM);
  sidePwm = prefs.getInt("side3", SIDE_BRUSH_PWM);
  {
    const esp_reset_reason_t why = esp_reset_reason();
    resetWhy = resetName(why);
    if (crashMagic == 0xC0DEDEAD && crashBtN <= CRASH_BT) {
      char b[24];
      snprintf(b, sizeof b, "core%lu pc=0x%08lx bt=", (unsigned long)crashCore, (unsigned long)crashPc);
      crashInfo = b;
      for (uint32_t i = 0; i < crashBtN; i++) { snprintf(b, sizeof b, "%s0x%08lx", i ? " " : "", (unsigned long)crashBt[i]); crashInfo += b; }
      Serial.println("Last crash: " + crashInfo);
    }
    crashMagic = 0;                            // report each crash once
    set_arduino_panic_handler(onPanic, nullptr);
    brownouts = prefs.getUInt("bo", 0);
    if (why == ESP_RST_BROWNOUT) prefs.putUInt("bo", ++brownouts);
    Serial.printf("Reset reason: %s (brownouts so far: %u)\n", resetWhy, (unsigned)brownouts);
  }
  Serial.printf("Motor direction: left %s, right %s\n", invL ? "inverted" : "normal", invR ? "inverted" : "normal");

  // De-energise as early as possible. No pinMode(OUTPUT) first: that drives the pin
  // LOW for a moment, which is ON for an active-LOW relay. relayPin() picks the mode.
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
    cloudLock = xSemaphoreCreateMutex();
    // Priority 0, level with core 0's idle task: a long TLS handshake now time-slices
    // with it instead of starving it, and starving it is what trips the watchdog.
    xTaskCreatePinnedToCore(cloudTask, "cloud", 8192, nullptr, 0, nullptr, 0);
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
  server.on("/diag", guarded(handleDiag));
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

// Loop core: build the check-in body when the cloud task has asked for one.
void buildCloudBody() {
  if (!cloudWantBody || !cloudLock) return;
  static uint32_t tick = 0;
  String body;
  body.reserve(GRID_W * GRID_H + 2048);
  // hold: let the server keep this check-in open up to CLOUD_HOLD_MS, so a command
  // clicked in the app meanwhile comes back on this reply instead of the next one.
  body = "{\"id\":\"" MACHINE_ID "\",\"key\":\"" MACHINE_PASS "\",\"hold\":" + String(CLOUD_HOLD_MS) + ",\"state\":";
  body += stateJson();
  body += ",\"sched\":" + schedJson();       // six tiny records: send every time
  if (tick % CLOUD_MAP_EVERY == 0) body += ",\"map\":" + mapJson();
  body += "}";
  tick++;
  xSemaphoreTake(cloudLock, portMAX_DELAY);
  cloudBody = body;
  cloudBodyReady = true;
  cloudWantBody = false;
  xSemaphoreGive(cloudLock);
}

void cloudCheckin() {
  if (cloudUrl.length() < 8 || WiFi.status() != WL_CONNECTED) return;

  // Ask loop() for a body and wait for it (it runs every few ms).
  cloudBodyReady = false;
  cloudWantBody = true;
  for (int i = 0; i < 100 && !cloudBodyReady; i++) vTaskDelay(pdMS_TO_TICKS(10));
  if (!cloudBodyReady) { cloudWantBody = false; return; }   // loop busy: try next time
  xSemaphoreTake(cloudLock, portMAX_DELAY);
  const String body = cloudBody;
  cloudBodyReady = false;
  xSemaphoreGive(cloudLock);

  // A fresh connection per check-in. Reusing one kept-alive TLS connection (to save the
  // handshake) coincided with the robot crashing ("panic") - the ESP32's TLS client is
  // fragile when the server closes a reused connection - and a crash restarts the
  // ESP32 but not the ToFs, which then came back stuck. The server-side hold below
  // still delivers a clicked command on the waiting reply.
  WiFiClientSecure tls;
  WiFiClient plain;
  tls.setInsecure();                           // no cert store on a 4 MB part
  HTTPClient http;
  const bool secure = cloudUrl.startsWith("https");
  const String url = cloudUrl + "/api/device/checkin";
  if (!(secure ? http.begin(tls, url) : http.begin(plain, url))) { cloudFail++; return; }
  http.setTimeout(CLOUD_HOLD_MS + 5000);       // the server may hold the reply CLOUD_HOLD_MS
  http.addHeader("Content-Type", "application/json");
  const uint32_t t0 = millis();
  cloudCode = http.POST(body);
  cloudLastMs = millis() - t0;
  if (cloudCode == 200) { cloudOk++; runCloudCommand(http.getString()); }
  else cloudFail++;
  http.end();
}

// The POST above takes well over a second - TLS handshake plus a round trip to a
// datacentre - and loop() is what reads the sensors and runs the avoidance. Calling
// it from there made loopMaxMs 1632: at cruise the robot covered 290 mm with its
// eyes shut, every check-in. The ESP32 has two cores and Arduino only uses one, so
// the network lives on the other.
//
// Backs off to once a minute after 5 failures in a row: a server that answers 404 or
// is unreachable made this redo a full TLS handshake every 1.5 s for nothing, and a
// slow handshake starved core 0's idle task until the watchdog rebooted the robot.
void cloudTask(void*) {
  uint32_t lastFail = 0, streak = 0;
  for (;;) {
    lastFail = cloudFail;
    cloudCheckin();
    streak = (cloudFail != lastFail) ? streak + 1 : 0;
    // Straight back in while the server is holding replies (it answered after a long
    // hold): that is what keeps a click-to-robot delay down to one round trip. A quick
    // empty answer means a server without the hold - then pace it, don't hammer it.
    const bool held = cloudLastMs >= CLOUD_HOLD_MS / 2;
    // 200 ms, not 20: each check-in is a full TLS handshake again, and back-to-back
    // handshakes would keep core 0 busy enough to starve its idle task (watchdog).
    vTaskDelay(pdMS_TO_TICKS(streak >= 5 ? 60000 : held ? 200 : CLOUD_PERIOD_MS));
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
        relayPin(((vacTestUntil - millis()) / 2000) % 2);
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
      default:
        // Mask calibration spins in place at half turn speed; idle otherwise.
        if (maskCalUntil) drive(-turnMmps / 2, turnMmps / 2); else halt();
        break;
    }
    // Low battery ends the run regardless of what it was doing.
    int b = batteryPercent();
    // Low for 20 s straight, not one sample: a motor starting sags the pack for a
    // moment, and acting on that dip switched the brushes off and sent the robot
    // home seconds into every run on a part-charged battery.
    static uint32_t lowSince = 0;
    if (b > 0 && b <= 15) { if (!lowSince) lowSince = millis(); }
    else lowSince = 0;
    if (lowSince && millis() - lowSince > 20000 && (mode == CLEANING || mode == MANUAL)) {
      mode = RETURNING; cleaningLoad(false); brushOn = false; navText = "Low battery — returning";
      lowSince = 0;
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
    halt();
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
  buildCloudBody();                  // ... and what it should send next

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

  // A power-on where the supply was still settling can leave the radio unable to join
  // at all: retrying never helps, only a full restart does (which is why unplugging and
  // replugging "fixed" it). So restart ourselves after 60 s without Wi-Fi - but only
  // while parked, never in the middle of a clean or a manual drive.
  static uint32_t wifiDownSince = 0;
  if (WiFi.status() == WL_CONNECTED) wifiDownSince = 0;
  else if (!wifiDownSince) wifiDownSince = now ? now : 1;
  else if (now - wifiDownSince > 60000 && (mode == IDLE || mode == DOCKED)) {
    Serial.println("No WiFi for 60 s - restarting to reinitialise the radio");
    delay(100);
    ESP.restart();
  }
}
