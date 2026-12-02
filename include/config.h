#pragma once
// ---------------------------------------------------------------------------
// Pin map — matches the wiring table. Change here, nowhere else.
// ---------------------------------------------------------------------------
#define PIN_L_STEP      25
#define PIN_L_DIR       26
#define PIN_R_STEP      27
#define PIN_R_DIR       14

#define PIN_ENA         18   // L298N channel A enable (PWM) — main/roller brush
#define PIN_IN1         19
#define PIN_IN2         32
#define PIN_IN3         33
#define PIN_IN4         -1   // freed for the vacuum relay, see PIN_VAC_RELAY below.
                             // Tie the L298N's IN4 to GND: it was only ever LOW.
#define PIN_ENB          5   // L298N channel B enable (PWM) — side brush

#define PIN_I2C_SDA     21
#define PIN_I2C_SCL     22
#define PIN_TOF_L_XSHUT  4
#define PIN_TOF_R_XSHUT 13

#define PIN_LINE_L      34   // input-only pins: no internal pull-up, sensor must drive them
#define PIN_LINE_R      35

// Was GPIO2. That is a strapping pin: it must be LOW or floating to enter the
// bootloader, and a relay board's pulled-up IN line held it high - which is why
// flashing failed whenever everything was plugged in. NOT GPIO12 either: that is
// MTDI, read at reset to pick the flash voltage, and a pull-up there stops the chip
// reading its own flash at all. GPIO23 is neither, and was doing nothing: it drove
// the L298N's IN4, which the firmware only ever wrote LOW.
//   -> tie the L298N's IN4 pin to GND on the motor board, and put the relay here.
#define PIN_VAC_RELAY   23
#define PIN_LIDAR_RX    15   // YDLIDAR X2 TX -> ESP32 GPIO15 (UART2 RX, TX unused)

// Both A4988 EN pins tied together -> this GPIO. The driver output stage is switched
// OFF whenever the wheels are not commanded, so noise from the L298N can no longer
// creep the motors. Costs holding torque at rest. -1 = not wired (drivers always on).
#define PIN_STEPPER_EN  17   // board label "TX2". Serial2 (LiDAR) is RX-only, so 17 is free.

// Battery divider. GPIO36/39 are free input-only ADC pins; set to -1 if not wired
// and the firmware reports 0 instead of a fake number.
#define PIN_BATT_ADC    36
#define BATT_DIVIDER    5.7f   // (R1+R2)/R2 — measure yours and put the real ratio here
#define BATT_FULL_V     12.6f
#define BATT_EMPTY_V     9.6f

// ---------------------------------------------------------------------------
// Calibration. Every one of these is a real-world number — measure, don't trust.
// ---------------------------------------------------------------------------
// Steps per wheel revolution = 200 x the A4988 microstep setting (MS1/MS2/MS3):
//   all three unconnected/LOW -> full step -> 200      all three HIGH -> 1/16 -> 3200
// Not sure? Run the Hardware screen's motor test: 1200 steps is ~6 wheel turns at
// full step and ~3/8 of a turn at 1/16.
// 200 = full step. Chosen because the wheels spun fast in the air and stalled on
// the floor with 3200: the drivers are at full step, so 3200 made every speed 16x
// too high (~700 RPM, where a NEMA17 on 12 V has almost no torque left).
// If you later wire MS1/MS2/MS3 to 5V for smoother 1/16 stepping, set 3200 again.
#define STEPS_PER_REV      200.0f
#define WHEEL_DIA_MM        66.0f
#define WHEEL_BASE_MM      175.0f  // centre-to-centre between the two drive wheels
// Which way each motor has to spin for the robot to go FORWARD. Depends on how the
// motors are mounted and which way round each coil pair is plugged in, so it can only
// be found on the real chassis. These are just the power-on defaults: the app's
// Hardware screen flips them live and the robot remembers the choice (NVS).
// Both flipped together on 2026-09-16: the chassis drives the other way round, so
// what the firmware calls forward had to become the opposite rotation on each motor.
// NVS wins over these, so they only matter on a fresh board or after an NVS erase;
// the live values are set from the app (Hardware) or /set?k=invl|invr.
#define INVERT_LEFT_DEFAULT   1
#define INVERT_RIGHT_DEFAULT  0
// Reversing which end of the chassis leads moves the wheels but not the sensors.
// These were one flag, which was wrong: where the LiDAR's zero degrees points and
// which side each ToF is bolted to are separate facts, and on this robot they
// disagree. Both are live-tunable (/set?k=lidarflip|sideswap).
//   LIDAR_FLIPPED: 1 = the LiDAR's 0 deg faces the BACK of the robot
//   SIDES_SWAPPED: 1 = the ToF/cliff pair wired "left" sits on the right of travel
#define LIDAR_FLIPPED_DEFAULT 0
// Drive and map with the LiDAR at all? 0 = ToF-only automation (the LiDAR may be powered
// but is ignored). Saved on the robot; switch live with /set?k=lidar&v=1.
#define LIDAR_USE_DEFAULT    0
// The YDLIDAR X2 numbers its angles CLOCKWISE. 1 = mirror them into the robot's
// counter-clockwise frame. If an object held on the robot's LEFT shows on the RIGHT
// of the app's radar, flip it (/set?k=lidarcw, or the Map screen button).
#define LIDAR_CLOCKWISE_DEFAULT 1
// 0 since 2026-11-08: tested on the robot, the D4 ToF and the GPIO25 wheel are both on
// the LEFT. With 1 the ToFs and the wheels were both swapped - turns still came out
// right, but the robot's heading ran mirrored against the LiDAR and the map.
#define SIDES_SWAPPED_DEFAULT 0

// Wheel speeds in mm/s, converted to steps with STEPS_PER_REV — so they stay right
// whatever the microstep jumpers are. Robot vacuums run ~150-300 mm/s.
// The drivers run FULL STEP (MS1-3 open), and a NEMA17 at full step has a resonance
// band around 100-200 steps/s: the rotor bounces between steps, loses its place, and
// the wheel jerks forward, backward or just buzzes - "the motors do as they like".
// 1 step = 66*pi/200 = 1.04 mm here, so these sit ABOVE that band (212-289 steps/s),
// and ACCEL is quick so a start or stop crosses the band in a fraction of a second.
// The wheel test (400 steps/s) turned cleanly while 125 steps/s did not.
// Want slow, smooth wheels? Jumper MS1-MS3 to 5V on both A4988s (1/16 step, no
// resonance) and set STEPS_PER_REV to 3200 - then any speed is fine.
#define CRUISE_MMPS        260.0f  // cleaning      (250 steps/s)
#define TURN_MMPS          220.0f  // each wheel, opposite directions (212 steps/s)
#define MANUAL_MMPS        300.0f  //               (289 steps/s)
#define ACCEL_MMPS2        900.0f
// Floor for EVERY wheel command, whoever sends it (app sliders, half speed without
// LiDAR, mask calibration, the planner's inner wheel on a veer). Below half of it the
// wheel stops instead; between half and full it runs AT the floor. Without this,
// those slower requests landed back in the resonance band and the wheels just buzzed.
// Set 0 if you switch to 1/16 microstepping.
#define MIN_STEP_HZ        210.0f
#define MOTOR_TEST_SPS     400    // raw steps/s for the per-wheel test (no STEPS_PER_REV)

#define TOF_STOP_MM        120     // obstacle closer than this -> avoid
#define TOF_SIDE_MM        200
#define LINE_ACTIVE_LOW      1     // 1 = sensor pulls LOW over a drop/black edge
// Are cliff/line sensors actually fitted? GPIO34/35 are input-only with no internal
// pull-ups, so unconnected pins float and read as "drop", which makes the robot
// avoid forever. Power-on default only — the app's Hardware screen flips it live.
#define LINE_SENSORS_FITTED  0     // removed 2026-11-08: unwired pins read "drop" and blocked forward
#define LINE_STABLE_READS    3     // 3 x 50 ms of agreement before a cliff is believed
#define AVOID_STREAK_MAX     6     // consecutive avoids before declaring itself stuck
// Which level closes the relay. Most 1-channel boards are active LOW, but plenty of
// them are not, and getting this backwards is invisible in software: the firmware
// says "off" while the coil is energised, so the vacuum runs permanently. Live-
// changeable with /set?k=vaclow&v=0|1 - if the relay is on when the app says off,
// flip it. 0 = HIGH closes the relay, 1 = LOW closes it.
// 1 is also the safe boot state for the common opto board: it parks the pin HIGH,
// which is de-energised. Setting this to 0 on such a board energises the relay the
// moment the robot powers up and releases it only while driving - backwards.
#define RELAY_ACTIVE_LOW     1
// Suction only runs while the wheels do - a robot standing still picks nothing up,
// and the vacuum motor is the biggest single draw on the pack. This is how long it
// keeps running after the wheels stop: long enough to ride through the brief pauses
// in a lane change without the relay chattering, which is what wears one out.
#define VAC_HOLD_MS       1500

// Brush power, 0-255. Kept modest on purpose: the BO motors share the battery with
// the stepper drivers, so every amp they take is torque the wheels lose. Raise it
// from the app (Hardware -> Vacuum suction) only as far as the wheels tolerate.
// Deliberately slow: a sweeping brush flings dirt away when it spins fast, and every
// amp the brushes draw sags the supply the stepper drivers run on.
// 55/50 was too low: after the L298N's ~2.5 V drop that left ~2 V at the motor, so
// the brush ran a few turns off the kick, stalled, and the stalled motor whined at the
// 4 kHz PWM (the "buzzer"). ~120 leaves ~4.5 V, enough for a BO motor to keep turning.
#define BRUSH_PWM          120     // running speed at 4 kHz; kick-start handles starting
#define SIDE_BRUSH_PWM     110
// Floor for any non-zero brush speed, whatever the app slider says. Below this the
// motor stalls and sings instead of turning. Raise it if a brush still stalls.
#define BRUSH_MIN_PWM      100
// Kick-start: enough to break static friction, then down to the slow speed. It used
// to be full power on BOTH motors at once, a current spike that sagged the supply
// and stalled the steppers. Now softer, shorter, and one motor at a time.
#define BRUSH_KICK_PWM     170
#define BRUSH_KICK_MS      150
#define BRUSH_KICK_GAP_MS  300     // second brush kicks this long after the first
#define BRUSH_SETTLE_MS   1200     // wheels wait this long after the brushes start

// House envelope in mm — used to normalise odometry into the 0..1 map space the
// web app draws in. Set it to your actual floor plan bounds.
#define HOUSE_W_MM        8000.0f
#define HOUSE_H_MM        6000.0f
#define TARGET_AREA_M2      35.0f  // area that counts as a 100% cleaning run

// ---------------------------------------------------------------------------
// Autonomy
// ---------------------------------------------------------------------------
#define AUTO_STOP_MM       250     // obstacle distance that ends a cleaning lane
// Steering around obstacles instead of reversing for them. VEER_MM is where the
// lean starts: it has to be far enough out that the robot is already turning by the
// time it arrives, so it scales with CRUISE_MMPS. At 180 mm/s, 450 mm is ~2.5 s of
// warning. MIN_TURN_MM is the point where steering can no longer save it and it has
// to reverse. All three are live-tunable from the app (/set?k=veer|minturn|veergain).
// ToF trigger: an object closer than this on ONE ToF -> turn away from it on the spot
// at once (left/D4 sensor -> turn right, right/D13 -> turn left) and drive on in the
// new direction; on BOTH -> back off and turn round. Live: /set?k=tofavoid.
#define TOF_AVOID_MM       100
#define VEER_MM            450
#define MIN_TURN_MM        120
#define VEER_GAIN          0.6f
#define LANE_WIDTH_MM      220     // sideways shift between lanes ~= cleaning width
#define SCHED_MAX            6     // schedule slots kept on the robot
#define TZ_MINUTES         330     // local time offset (330 = IST). App can change it.

// ---------------------------------------------------------------------------
// Cloud check-in
// ---------------------------------------------------------------------------
// Where the robot reports in. A home LAN sits behind NAT, so a deployed app can
// never open a connection inwards - the robot has to reach out. Leave this empty
// and the robot is LAN-only, exactly as before. Set it to your Railway URL (no
// trailing slash) and the app works from anywhere, with no IP to configure.
// Live-changeable: /set is no use for a string, so use /cloud?url=https://...
#define CLOUD_URL         "https://app-production-ce655.up.railway.app"
#define CLOUD_PERIOD_MS   1500    // gap between check-ins when the server does NOT hold
// The server holds an idle check-in open this long and answers the moment a command
// arrives, so the robot reports ~1/s and a click reaches it in one round trip.
#define CLOUD_HOLD_MS     1000
#define CLOUD_MAP_EVERY   4       // ... and how often that carries the 5 KB map

#define FW_VERSION "1.2.0"
