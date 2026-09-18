# AI Adaptive Vacuum Cleaner — web app

Control panel for the ESP32 robot. Firebase does auth + storage, Groq does the AI,
the firmware is not written yet so a simulator supplies telemetry.

## Run

```bash
cd app
npm install
# put your keys in .env  (copied from .env.example)
npm start          # http://127.0.0.1:3000
npm test           # priority-scoring self-check
```

## Firebase setup (5 minutes)

1. Create a project at console.firebase.google.com.
2. **Authentication → Sign-in method → Email/Password → Enable.**
3. **Firestore Database → Create database** (production mode is fine).
4. **Firestore → Rules** → paste `firestore.rules` → Publish.
5. **Project settings → Your apps → Web (`</>`)** → copy the config values into `.env`.
6. Restart `npm start`, open the app, hit **Register**.

## Groq setup

Get a key at console.groq.com → `GROQ_API_KEY` in `.env`. Without it the app still runs:
image analysis is disabled and dirt prediction falls back to a time-of-day heuristic.

The key never reaches the browser — the page calls `/api/ai` and the server signs the request.

## Screens

Login · Dashboard · Add Map · Map Preview & Save · Start Cleaning · Cleaning In Progress ·
Stop · Return Home · Manual Control · AI Analysis · Map (LiDAR/SLAM) · Cleaning Priority ·
Schedule · Battery · History · Hardware · Settings

## Data model (Firestore)

```
users/{uid}/state/robot       status, mode, room, battery, progress, x, y, path[], command, queue[]
users/{uid}/state/hardware    ssid, ip, signal, speed, suction, tofStop, notify*
users/{uid}/state/settings    simulation, lowBattery, activeMap, machineId, machineKey, robotUrl
users/{uid}/state/analysis    last camera dirt classification
users/{uid}/rooms/{id}        name, x, y, w, h, dirtLevel, predictedDirt, lifestyleUsage, lastCleaned
users/{uid}/maps/{id}         name, image (data URL), createdAt
users/{uid}/schedules/{id}    at, repeat, mode, enabled
users/{uid}/history/{id}      ts, date, time, rooms, area, minutes, battery, status
```

## Hooking up the ESP32

The firmware is written — see [FIRMWARE.md](../FIRMWARE.md). Flash it, then open
**Connect Robot** and enter the robot's **Machine ID** and **password** (from
`include/secrets.h`, also printed on the serial console at boot). The server finds the
robot on your network by ID — no IP to type — checks the password, and saves the pairing
to your account. From then on the browser polls `/state` through the Node proxy every
1.5 s and mirrors it into Firestore; commands and Hardware-screen tuning go back the same
way, each carrying the robot's login. If the robot's IP changes, the app re-finds it by ID.

No board yet? `npm run mock` fakes one (`VAC-MOCK01` / `mockpass123`, address
`127.0.0.1:8080`). `npm run test:pair` checks pairing and auth against it.

Priority order is `priorityScore()` in `public/priority.js`: dirt 40%, predicted dirt 30%,
lifestyle usage 20%, time since last clean 10%.
