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
#define PIN_STEPPER_EN  16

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
#define SIDES_SWAPPED_DEFAULT 1

// Wheel speeds in mm/s, converted to steps with STEPS_PER_REV — so they stay right
// whatever the microstep jumpers are. Robot vacuums run ~150-300 mm/s.
#define CRUISE_MMPS        180.0f  // cleaning
#define TURN_MMPS          120.0f  // each wheel, opposite directions, spinning in place
#define MANUAL_MMPS        150.0f
// Every speed change is ramped at this rate. A stepper told to jump straight to
// speed can't follow: it stalls and buzzes instead of turning.
#define ACCEL_MMPS2        400.0f
#define MOTOR_TEST_SPS     400     // raw steps/s for the per-wheel test (no STEPS_PER_REV)

#define TOF_STOP_MM        120     // obstacle closer than this -> avoid
#define TOF_SIDE_MM        200
#define LINE_ACTIVE_LOW      1     // 1 = sensor pulls LOW over a drop/black edge
// Are cliff/line sensors actually fitted? GPIO34/35 are input-only with no internal
// pull-ups, so unconnected pins float and read as "drop", which makes the robot
// avoid forever. Power-on default only — the app's Hardware screen flips it live.
#define LINE_SENSORS_FITTED  1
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
#define BRUSH_PWM           85     // running speed at 4 kHz; kick-start handles starting
#define SIDE_BRUSH_PWM      75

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
#define CLOUD_URL         "https://vacuum-robot-production.up.railway.app"
#define CLOUD_PERIOD_MS   1500    // how often to report in
#define CLOUD_MAP_EVERY   4       // ... and how often that carries the 5 KB map

#define FW_VERSION "1.2.0"
