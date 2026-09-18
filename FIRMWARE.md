# ESP32 firmware

`src/main.cpp` — pins in [`include/config.h`](include/config.h), LiDAR parser in
[`include/ydlidar.h`](include/ydlidar.h), Wi-Fi credentials in `include/secrets.h`.

## How the app and the robot talk

```
browser  ──HTTP──▶  Node server (app/)  ──HTTP──▶  ESP32 on your LAN
   │                                                    │
   └──── Firestore (telemetry mirror, history) ◀─────────┘
```

The ESP32 holds **no Firebase credentials** — no service account, no token refresh,
no clock sync on the board. It serves a plain JSON API; the browser polls it through
the Node proxy every 1.5 s and writes the result into Firestore as the signed-in user.

The proxy exists so the browser never hits CORS or Chrome's private-network rules
when reaching a LAN IP.

**Trade-off:** telemetry only flows while the web app is open. If you need history
recorded while nobody is watching, move that loop onto the ESP32 with the Firestore
REST API and a service account.

### Pairing — Machine ID + password

Each robot has a fixed **Machine ID** and **password** in `include/secrets.h`
(`MACHINE_ID`, `MACHINE_PASS`). They are printed on the serial console at every boot —
put them on a sticker under the robot.

In the app, **Connect Robot** asks for both. The Node server then probes every host on
this PC's local networks for the public `GET /info` that answers with that ID, checks the
password against `/state`, and saves the pairing (ID, password, address) to the user's
Firestore settings. Nobody types an IP. If the robot's IP changes later, the app finds it
again by ID after ~5 s offline.

Every route except `/info` requires **HTTP Basic auth** (user = Machine ID, password =
Machine password). Opening `http://<robot-ip>/` in a browser shows a login prompt.
Change `MACHINE_PASS` and reflash to revoke every paired app. Basic auth over plain LAN
HTTP is fine behind your router — do not port-forward the robot to the internet.

### API

| Route | Auth | Purpose |
|---|---|---|
| `GET /info` | public | `{"id": MACHINE_ID, "model", "fw"}` — lets the app find the robot |
| `GET /state` | ✓ | Full telemetry JSON — drives every screen |
| `GET /scan` | ✓ | 72 LiDAR sectors × 5°, millimetres |
| `GET /cmd?c=` | ✓ | `start` · `stop` · `home` · `manual:forward\|backward\|left\|right\|stop` · `reset` |
| `GET /set?k=&v=` | ✓ | Runtime tuning: `brush` `side` `cruise` `tofstop` |
| `GET /` | ✓ | Human-readable status page |

## Build and flash

```bash
cp include/secrets.example.h include/secrets.h   # Wi-Fi + Machine ID/password
pio run -e esp32dev                              # build
pio run -e esp32dev -t upload                    # flash
pio device monitor                               # prints IP, Machine ID, password
```

Use VS Code's PlatformIO core (`~/.platformio/penv/Scripts/pio.exe`) — a second `pio`
install on PATH makes the two auto-clean each other's build folder mid-compile.

**The ESP32 is 2.4 GHz only.** Phone hotspots often default to 5 GHz, and then the
network simply does not exist for the robot. If Wi-Fi fails, the boot log lists every
network the robot can see and says whether yours is missing (→ switch the hotspot to
2.4 GHz / "Maximize Compatibility" on iPhone) or visible (→ wrong `WIFI_PASS`). The
firmware keeps retrying every 10 s, so fixing the hotspot needs no power cycle.

Then in the app: **Connect Robot** → Machine ID + password → Connect.

## Testing without the board

```bash
cd app && npm run mock      # fake ESP32 on http://127.0.0.1:8080 (VAC-MOCK01 / mockpass123)
npm run test:pair           # pairing + auth checks (needs npm start and the mock running)
```

On Connect Robot, enter `VAC-MOCK01` / `mockpass123` and open *"Robot not found
automatically?"* → `127.0.0.1:8080` (the mock listens on localhost, not the LAN). It
speaks the same protocol as the firmware, so the whole app→proxy→robot→Firestore path runs.

## Autonomous cleaning

`auto` (app: **Start Cleaning → AUTO CLEAN**, or a schedule firing) hands the wheels
to the coverage planner in [`include/planner.h`](include/planner.h). It drives a
boustrophedon — the lawnmower pattern:

```
lane 1  >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>  |
                                  shift  v
lane 2  <<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<
v shift
lane 3  >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>
```

Phases: `LANE` → (blocked) `BACKUP` → `TURN_A` → `SHIFT` → `TURN_B` → `LANE`, with
`ESCAPE` when a lane change is itself blocked and `STUCK` after `maxEscapes` failures
in a row. Turns are closed-loop on the odometry heading, not timed.

The planner is pure logic with no Arduino calls, so it can be tested off-board. It
never reads a sensor directly: `buildView()` in `main.cpp` assembles a `SensorView`
and that is all the planner sees.

| Sensor | Job in autonomy |
|---|---|
| LiDAR | forward cone (±20°) ends a lane; `bestGap()` picks the escape bearing |
| ToF left/right | near-field stop, and wall-following nudges to keep a lane straight |
| Line sensors | cliff stop — reverses even when the front is clear |
| Odometry | lane length, 90° turns, shift distance |

Safety rules that are not negotiable in the code: a cliff reverses regardless of
everything else; the side ToFs stop the robot on their own, so a **silent LiDAR
cannot read as "clear"** (it also drops to half speed and says so); and boxing the
robot in makes it stop and report rather than grind.

## Scheduling — the robot owns the clock

Schedules live in the robot's flash (NVS) and fire from its own NTP-synced clock, so
a run starts on time with the app closed and the laptop off. The app is a remote
control, not a dependency.

```
GET /sched                            list slots + clock + minutes to next run
GET /sched?i=0&en=1&h=6&m=30&d=62&o=0 write slot 0
GET /sched?clear=1                    wipe all slots
```

`d` is a weekday bitmask, bit0 = Sunday … bit6 = Saturday; `0` means every day.
`o=1` is one-shot: the slot disarms itself after it fires. Six slots. `/set?k=tz&v=`
sets the local offset in minutes (default 330 = IST); the app can push the browser's
own offset.

The app's Schedule screen writes to Firestore for display and then mirrors all six
slots to the robot on every add, delete or pause — positional writes, so a deleted
schedule really disappears from the robot.

## Unit test — LiDAR packet parser

The YDLIDAR frame decoder (checksum, angle interpolation, wrap past 0°, sector
binning) is the one piece of firmware logic that fails silently when wrong, so it has
a test:

```bash
pio test -e native      # needs a host g++ (MinGW-w64 on Windows)
pio test -e esp32dev    # or run it on the board itself
```

There is a second suite, `test_planner`, covering the coverage planner: clear-lane
driving, obstacle and cliff reactions, a full serpentine lane change, the boxed-in
give-up, wall-following nudges, and ToF-only stopping when the LiDAR is silent.

Both suites **compile clean but have not been executed** — this machine has no host
C++ compiler, only PlatformIO's cross-compilers, and running them on the board means
flashing a test binary. Run one of the above before trusting autonomous driving.

## Wiring notes that will bite you

* **GPIO2 (vacuum relay) is a strapping pin.** It must be LOW at boot to flash. Most
  1-channel relay boards are active-LOW, so an idle-HIGH `IN` is what you want — but
  the pin floats for a few ms before `setup()` runs and the relay may click on. Add a
  10 kΩ pull-up from `IN` to 3V3 if that bothers your motor. Set `RELAY_ACTIVE_LOW 0`
  in `config.h` if yours is active-HIGH.
* **GPIO34/35 (line sensors) are input-only with no internal pull-ups.** Your IR module
  must actively drive them. Flip `LINE_ACTIVE_LOW` if the logic reads inverted.
* **Both VL53L0X boot at address 0x29.** `setupToF()` holds both in reset via XSHUT,
  brings up the left one, re-addresses it to 0x30, then releases the right one to 0x31.
  Both XSHUT lines must be wired or you get one sensor and a fault message.
* **YDLIDAR X2 on GPIO15.** UART2's default RX is 16, so the firmware remaps it:
  `Serial2.begin(115200, SERIAL_8N1, 15, -1)`. TX is unused — the X2 only talks.
  GPIO15 is a strapping pin too, but a harmless one here: pulled LOW at reset it only
  silences the ROM boot log. The X2's TX idles HIGH, so boot is unaffected either way.
* **Steppers and the ESP32 need separate supplies.** Common ground, but do not run
  A4988 motor power through the board's 5 V rail.

## Calibration — every one of these is a real-world number

In `config.h`. The defaults are plausible, not measured on *your* chassis:

| Constant | What to do |
|---|---|
| `STEPS_PER_REV` | 200 × your A4988 microstep setting (3200 = 1/16) |
| `WHEEL_DIA_MM`, `WHEEL_BASE_MM` | Measure. Odometry drift comes straight from these |
| `MIRROR_RIGHT` | Set 0 if the robot spins instead of driving forward |
| `BATT_DIVIDER` | Measure your divider's actual ratio, don't trust the resistor markings |
| `HOUSE_W_MM`, `HOUSE_H_MM` | Your floor plan bounds — this maps odometry into the app's 0..1 map |
| `TARGET_AREA_M2` | Area that counts as a 100% run |
| `TOF_STOP_MM` | Raise it if the robot clips furniture, lower it if it stops at nothing |

Odometry is dead-reckoning only — it drifts. `GET /cmd?c=reset` zeroes the pose when
the robot is back on the dock.

## What the firmware does not do

Full SLAM. The ESP32 streams LiDAR sectors and the app draws them; there is no loop
closure or persistent occupancy grid on the board. Room boundaries live in the app
(Firestore `rooms`), and the app credits whichever room the robot's coordinates fall
inside.

So autonomy is **systematic coverage, not mapped coverage**. The robot runs a
serpentine and reacts to what it sees, but it does not know which parts of the room
it has already visited, cannot plan a route to a named room, and has no way back to
an exact dock position — `home` drives toward odometry zero, which drifts. Coverage
is judged by area swept (`TARGET_AREA_M2`), not by a map.

Odometry drift is the honest limit here: wheel slip accumulates, so after a long run
the reported position is approximate. That is fine for the serpentine (it only needs
relative turns) and poor for docking.
