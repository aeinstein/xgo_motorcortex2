# Web UI

`https://<rider>/` – nginx + PHP on the Rider, live data over WebSockets. Everything shown here is drawn in the browser; the Rider only sends JPEG frames and status. The UI is German by default, **EN** in the header switches it; the screenshots show the English labels with the German ones in brackets. Full reference with every control: [Web interface](../web-interface.md).

![Overview](../screenshots/web-overview.png)

## Header

![Header](../screenshots/web-header.png)

| Item | Meaning |
|---|---|
| Pills | connection, mode, state (balancing / lying), battery (green ≥ 40 %, yellow ≥ 20 %, red below), recording, Wi-Fi (dBm, ↓/↑ kB/s) |
| DE / EN | UI language (browser only) |
| ⤓ Sit down (Absetzen) | set down (254); shown only while balancing |
| ⤒ Jump up (Aufspringen) | action 253 (confirm); shown only while lying |
| ↑ Stand up (Aufstehen) | action 255; shown only while lying |
| ▶ / ■ Start / stop vision | camera and image processing on / off |
| ● Record (Aufzeichnen) | toggle, white on red while on: raw recording (JPEG + `meta.jsonl`) while balancing, input for [FloorNet training](advanced/floornet-training.md) |
| ⚙ Settings (Einstellungen) | all parameters of `config.toml`, with backup and restart |
| ☾ Rest (Ruhe) | sleep mode: set down, pipeline off, CPU clock down, sleeping eyes; only **Wake** (Wecken) ends it |
| **STOP** | standstill, mode `idle` |

## Camera

![Camera and camera bar](../screenshots/web-camera.png)

| Item | Meaning |
|---|---|
| Image | live camera with overlay: magenta = floor boundary (FloorNet), cyan = horizon from IMU pitch, bars at the bottom = free space per sector, blue = drive command, dashed line = image centre |
| D-pad | hold to drive by hand (also arrow keys / WASD); switches to **Manual** |
| Camera settings (camera icon on the image shows / hides them) | exposure, gain (auto or fixed), brightness / contrast / saturation (ISP: also affects FloorNet and recordings), hue (browser only) |
| Image toggles (top right on the image) | ⇕ *Pin image to IMU pitch*, ⟲ *Level roll*, ↝ *Planner path* (orange: planned path from the room map projected onto the floor in the image) and ⌖ *Image centre*, blue = on: done in the browser, no cost on the Pi |
| Camera values (left, below pitch / roll) | actual shutter time and gain |
| IMU overlay | IMU values of the shown frame, in the image: pitch and roll (top left), heading (top centre), pitch rate and age (bottom left) |

## Mode, floor model, vision

![Mode, floor model, vision](../screenshots/web-mode.png)

| Item | Meaning |
|---|---|
| Mode bar (second header row, with target and floor model) | Idle · Manual · Follow · Explore · Home · Patrol · Pet · Approach, see [Behaviours](behaviours.md) |
| Target | class for Follow / Approach (from the YOLO model) |
| Speed (Tempo) | after Approach (on narrow screens it wraps behind the floor model): 25 / 50 / 75 / 100 %, scales every drive and turn command of all modes until xgonav restarts |
| Floor model (Bodenmodell) | pick a FloorNet from `models/floornet/`, **Activate** switches without restart (idle / manual only) |
| Runtime info (Laufzeit Infos) | collapsible (open by default, remembered in `localStorage` `xgonav.laufzeit`); recording status and free space stay visible in the header line; status tiles (fps, loop time, FloorNet ms) |

## Attitude (Lage)

![3D attitude](../screenshots/web-lage.png)

| Item | Meaning |
|---|---|
| 3D model | CAD model rotated by IMU roll, pitch, yaw; wheels turn with the encoders; drag to orbit, double-click resets |
| History | roll and pitch (left axis, 0° centred), yaw (right axis, −180..+180°), last 10 s, updated with every IMU packet |
| Camera height | vertical slider: body height, shown as camera height in mm |
| Roll | roll setpoint −20..20° |
| ⚖ Re-level | levelling pulse after standing up (icon next to the roll 0 button) |

## Sound radar (Schallradar)

![Sound radar](../screenshots/web-radar.png)

Direction of sound from the two microphones (modes `idle`, `pet`): ray = sound, length = loudness, fades in 12 s. Rays turn with the Rider (IMU yaw), so they keep pointing at the source. Front and back cannot be told apart. Reference: [Audio](../audio.md).

## Samples

Voice samples learned in mode `pet` ([Audio](../audio.md#voice-samples-xgonavstimmepy-mode-pet)), read from disk only when the card is opened or on Reload. Learned: number, length, times heard, last heard; ▶ parrot version in the browser, raw recording in the browser, 🔊 parrot version on the Rider's speaker, ✕ delete. Upload: choose any audio file and press Upload; the browser converts it (16 kHz mono, at most 3 s), the Rider filters it like a learned voice. Tick *already edited* for a finished sample: 48 kHz, at most 8 s, played unchanged. 📌 protects a voice from being replaced (click again to release); uploaded ones start protected, only ✕ deletes a protected one. Candidates (heard once): ▶, ✕. Voice commands (pet mode): per command *Learn*, then say the word three times towards the Rider; ✕ deletes the templates; the status line shows the last attempt with its distance ([Audio](../audio.md#voice-commands-xgonavstimmepy-mode-pet)). Collapsed by default.

## Extras

![Extras](../screenshots/web-drive.png)

Manual (Anleitung), Diagram (Schaubild), ESP restart (only while lying), Shut down (Herunterfahren, confirm); firmware actions 1–6, the four LEDs (colour pickers, all off, strobe), LED brightness (persistent), display emotions.

## Room map (Raumkarte)

![Room map](../screenshots/web-map.png)

| Item | Meaning |
|---|---|
| Map | occupancy grid (grey unknown, light free, dark occupied, green path, cyan plan, blue start, red Rider); drag to pan, wheel to zoom, double-click follows the Rider |
| Above the map | Save, Lock map, Reset; view 3 / 6 / 10 / 16 / 24 m |
| Start · Pose | Start here (set the start point), find position (after he was moved: looks around until he recognises a place), discard pose |
| Route · Zones | Set route (click patrol points), No-go zone, Delete zones |

No-go zones drift with the pose: **no replacement for a physical barrier.**

## History (Verlauf)

![History](../screenshots/web-history.png)

CPU load per core with temperature and clock, Wi-Fi throughput and signal, battery over 2 h (stored in the browser).

## Settings (Einstellungen)

![Settings](../screenshots/web-settings.png)

Every parameter of [Configuration](../configuration.md), grouped as Hardware · Wahrnehmung (perception) · Karten (maps) · Verhalten (behaviour) · Ausgabe (output); help text comes from the code (German). Search by key or text, *only set in config.toml* filters. Only changed lines are written, a backup is made before every save (*Backups* restores one), *Default* removes a line. Takes effect after **Save and restart**.

## Pipeline diagram (Schaubild)

![Schaubild](../screenshots/schaubild.png)

Static page: stages, threads, C++ / Python parts, inputs and consumers of the image pipeline.
