# Display and emotions

## Display daemon `st7789_server`

| Item | Value |
|---|---|
| Source | `st7789/` (libdriver/st7789), build in `st7789/project/riderpi` |
| Panel | 2", ST7789, 320×240 |
| Input | FIFO `/tmp/lcd0`, raw RGB565, 153 600 bytes per frame; `/proc/xgonav/augen`, eye generator commands ([below](#eye-generator-in-the-display-daemon)) |
| Start | `deploy/rc.local` (or `st7789_display.service` via `make install` — not both) |
| Permissions | `/tmp/lcd0` group `video`, g+w |
| Throughput | > 40 fps (measured) |
| No network | `wlan0` without IPv4 (checked every 2 s): Wi-Fi symbol with red slash (24×24 px, top right) over every frame; redrawn on change, also on a static image (2026-11-27; until 2026-11-28 never shown: `bild_da` was never set and frames bypassed `anzeigen()`). Hotspot counts as network |

```
make -C st7789/project/riderpi && sudo cp st7789/project/riderpi/st7789_server /usr/bin/
```

## xgonav overlay on the LCD (`xgonav/lcd.py`)

| Item | Value |
|---|---|
| Camera overlay | `--robot proc` and `output.lcd_fifo` ≠ `""` (`--no-lcd` disables) |
| Always (`--robot proc`) | WiFi setup (QR eyes), via `emotion.fifo` if `lcd_fifo` = `""`; FIFO closed otherwise; WiFi setup end → emotion `cute` |
| `pet` eyes | eye generator only (text lines, [below](#eye-generator-in-the-display-daemon)), no frames |
| Rate | `output.lcd_fps` = 15 (no measurable main-loop cost on CM4) |
| Pauses | while an emotion is playing (`/tmp/lcd0.owner` non-empty, < 10 s old) |

## Emotion player (`tools/emotion.sh`)

```
tools/emotion.sh play NAME [COLOUR]   # e.g. play sleep, play like rot (without COLOUR the current one stays)
```

| Item | Value |
|---|---|
| Way | one line `ausdruck NAME` (before it `farbe COLOUR 0.2`) to `/proc/xgonav/augen` once the daemon reads (`# leser 1`, waits ≤ 5 s); only names in `/tmp/lcd0.augen.namen`; waits until the daemon clears `/tmp/lcd0.owner` (≤ 10 s) |
| No generator | exit 1, nothing shown; no pre-rendered frames since 2026-11-28 (user: no fallback paths) |
| Callers | `rc.local` (`aufwachen`), `api.php` and `mcp.php` (web/MCP, `sleep` before shutdown and sleep mode), `tools/sprech.php` (`cute` after the intercom image) |
| Ownership | during an expression the daemon writes its PID to `/tmp/lcd0.owner`; a newer owner (intercom image, `tools/sprech.php`, [web-interface.md](web-interface.md#intercom-websocket)) aborts it |
| `/tmp/lcd0.owner` | created by `rc.local`: root, group `video`, 0664 (`fs.protected_regular`) |

## Eye model (`tools/eyes.py`)

Reference of the eye generator, PC only: `augen_ausdruck.c` is ported line by line from `EMOTIONS`, `tests/test_augen.py`
compares parameters and raster. Change an expression in both. Stylized eyes only, one colour on black (antialiased).

```
python tools/eyes.py --preview DIR [--only NAME]... [--farbe rot | --color R,G,B]
python tools/eyes.py --list
```

Eye colours per person ([faces.md](faces.md)): `PALETTE` (`rot`, `rosa`, `gelb`, `gruen`, `lila`; the daemon knows the
same names). While pet recognises a person with an eye colour (and `[pet] eye_hold_s` = 20 s after), xgonav sends
`farbe NAME` to the generator, for living eyes and expressions.

| Item | Value |
|---|---|
| Length | 55–110 frames at 25 fps (2.2–4.4 s) |
| Loop | first and last frame = neutral eyes (except `sleep`: ends closed) |
| Color | default turquoise `0,225,210` |
| `--preview DIR` | contact sheet `<Name>.png` and `<Name>.mp4` per emotion |
| Runtime | ~7 s on a PC for all 15; needs only numpy + OpenCV |

| Emotion | Eyes |
|---|---|
| `Angry` | lids slanted down toward the center, trembling, two pulses |
| `angst` | wide eyes, small pupils darting left/right, worried lids (inner corners up), trembling (fear of the dark) |
| `aufwachen` | eyes start closed, open halfway, close again, open fully, look left and right, one blink (boot) |
| `cute` | larger soft rounded eyes move closer, head tilt, two gentle bobs, happy squint (lower lid arches up, filled) with tilt to the other side, slow blink |
| `doubt` | one eye raised, other squinted, glance right then left |
| `embarrassed` | darting glances left/right, then trembling `> <` |
| `grievance` | pleading: worried lids (inner corners up), medium pupils looking up and slightly inward, small glint, quivering lower lid, tear |
| `hate` | eye roll upward, then narrowed frowning slits, side glance |
| `laugh` | filled laughing arcs (lower lid arches up), two bursts of hops, wider and flatter on each landing, slight head wobble |
| `like` | heart eyes beating |
| `rem` | REM phase in sleep mode: the closed eyes of `sleep` (flat bar) jump left and right in quick saccades (0.1 s) and hold, slightly higher to the side; starts and ends in the last frame of `sleep` (6 s) |
| `sad` | lids drooping outward, eyes sink, slow blink |
| `shy` | smaller half-closed eyes looking down/aside, one glance back |
| `sleep` | lids get heavy, two jerks awake, then the eyes close to a flat bar below the centre (like a blink, lids level), one slow breath |
| `surprised` | eyes pop to large circles (overshoot), double blink |
| `vertigo` | rotating spirals circling in opposite phase |

## Eye generator in the display daemon

Same model as `tools/eyes.py`, drawn live by `st7789_server` (2026-11-28). xgonav, `tools/emotion.sh` and the web UI
send text lines, nothing is pre-rendered for it. On the Rider since 2026-11-28, checked lying (expressions, pet eyes, cost); not seen while driving.

| Item | Value |
|---|---|
| Source | `st7789/project/riderpi/src/augen.c` (raster), `augen_ausdruck.c` (the 16 expressions, ported line by line), `augen_leben.c` (autonomous layer, commands), `augen.h` (ABI 2) |
| Input | `/proc/xgonav/augen` (kernel module `xgonav-proc`, [driver.md](driver.md#xgonav-proc-procxgonav)), one command per line (< 128 bytes, ≤ 1024 per write, all or nothing). Reading it shows the current state. The daemon reads `/proc/xgonav/augen_strom` and gets the stored state first, also after its own restart. FIFO `/tmp/lcd0.augen` until 2026-12-22 |
| Names | `/tmp/lcd0.augen.namen`: expressions the daemon knows (`emotion.sh` uses the generator only for these); `/tmp/lcd0.augen.symbole`: symbols |
| Raster | signed distance per pixel inside the eye rectangles, coverage `clamp(0.65 − d)` (cv2 LINE_AA draws ~0.15 px larger), strokes +0.1 px; sampled at (i + 0.375, j + 0.375) like INTER_AREA of the 4× mask |
| Match with `tools/eyes.py` | mean ≤ 0.13 %, area ≤ 2 %, summed ≤ 2 % (kimmy 2026-11-28) |
| Frame rate | 25 fps while something moves (expression, saccade, blink, colour fade), 10 fps while only breathing, without breathing only at the next blink or microsaccade (≤ 1 s), none when off |
| SPI | only the union of old and new eye rectangle (window of `st7789_basic_draw_picture_16bits`) |
| Cost | raster per frame: kimmy 0.16–0.4 ms; CM4 at 1.5 GHz 1.2–3.4 ms (mean 2.1 ms, living eyes 1.4 ms), at the idle clock (600–700 MHz, ondemand) ~5 ms. Daemon CPU on the Rider 2026-11-28 (idle clock): off 0 %, living eyes without breathing 1.7 %, with breathing 5.6 % (10 fps), expressions back to back 16 % of a core; pet lying with image processing (1.5 GHz) 4.1 %. `/tmp/lcd0.augen.stat` every 10 s: frames/s, µs raster, µs SPI, pixels |
| Priority | raw frames on `/tmp/lcd0` win: generator pauses 0.5 s after the last one and while another PID owns `/tmp/lcd0.owner` (< 10 s old). During an expression the daemon writes its own PID there (xgonav pauses its output, a newer player aborts the expression) and discards raw frames |
| Off | `[emotion] augen = ""`: no eyes, no emotions. Without the module or the daemon the display shows no eyes (no fallback since 2026-11-28) |

| Command | Effect |
|---|---|
| `an` / `aus` | living eyes on (pet) / off, last frame stays; `aus` puts gaze, vergence and lid back to the centre (otherwise later expressions kept the last gaze, Rider 2026-11-28) |
| `ausdruck NAME [STRENGTH]` | expression once; with `an` blended over the living eyes (0.15 s in/out, gaze kept), otherwise as pre-rendered (`sleep` ends closed) |
| `blick X Y` | −1..1; X > 0 = right in the image (eye moves 34 px, eye on that side 10 % wider), Y > 0 = down (22 px); change > 0.15 = saccade (30–110 ms, 50 % blink above 0.5), smaller follows (τ 0.12 s) |
| `nah M` | distance of the fixated target (m, 0 = off); below 0.6 m the eyes move together (up to 9 px each) |
| `lid L [S]` | base lid 0 open .. 1 shut, transition S s |
| `farbe RRGGBB\|NAME [S]` | colour, cross-fade S s (default 0.3); names `tuerkis`, `rot`, `rosa`, `gelb`, `gruen`, `lila` |
| `rate N` / `blinzeln` | blinks per minute (0 = none; random, ≥ 1.2 s apart, 10 % double blinks) / one blink now |
| `atmen 0\|1` | breathing ±0.8 px at 0.25 Hz |
| `abbrechen` | end the running expression |
| `gross S` | eye size 0.7..1.3 (τ 0.1 s) |
| `traeg X Y` | kick −1..1 for a damped spring (3 Hz, damping 0.35, 12 px at 1): the eyes slosh and settle within ~0.5 s |
| `symbol NAME [S] [blase]` | symbol above the right eye for S s (default 1.5, 0.3..30): `frage`, `ruf`, `zzz`, `note`, `tropfen`, `akku`, `herz`; pops in 0.12 s, fades 0.25 s, `zzz`/`note` drift up; `blase` draws a thought bubble around it; `symbol aus` removes it. Eye colour (one colour table), not tilted with the eyes; also over an expression without living eyes |
| `sprich S [HZ]` | for S s the eye height pulses 7 % at HZ (default 5, 1..12): own voice |
| `akku an` / `akku puls` / `akku aus` | battery symbol permanently above the eyes (`puls`: opacity pulses, 1.2 s); an event symbol goes first, then it is back. `pet` sends `an` from stage hungrig, `puls` below `[pet] akku_puls` 30 % (`PetBrain.augen_akku`; user 2026-12-03, deployed, not seen yet) |
| `brille an` / `brille aus` | sunglasses over the eyes (two filled lenses, bridge, temple stubs; eye colour): slide in from the top in 0.4 s, eyes behind fade out, a reflection (two slanted stripes cut out of the lenses) stays on them and sweeps once across every 6–10 s (0.6 s); off: slide up in 0.3 s. A state, kept across `aus` and without living eyes; expressions run hidden behind them. Sent by xgonav while image processing is stopped (`[emotion] brille`, default on; not in rest mode). Since 2026-12-03 (ABI 3) |

Since 2026-12-03 (ABI 2): `gross`, `traeg`, `symbol`, `sprich`, and squinting below 0.25 m (vergence up to 1.8×). Symbols have no
counterpart in `tools/eyes.py` (no expression uses them). Tested on kimmy (`tests/test_augen.py`), not yet seen on the Rider.

Always on: microsaccades every 1–3 s (≤ 1.4 px).

pet with the generator: `PetBrain.augen_ziel` = (x, y, lid, distance, rate) per control step, `lcd.py` sends only
changes (≤ 24 lines/s). x stepless from the bearing (no hysteresis); y: standing person with head above the image
−0.6, close (< 1.5 m) −0.3, otherwise −0.1, animal on the floor 0.3 (< 1 m) / 0.15; lid 0.5 when fixating
(`eyes_fix_lid` / 4) and when dozing or lying (rate 6/min), 1 in `nap`/set down (rate 0), `lugen` opens over
`eyes_open_s`; awake rate 15/min. Person colour (`gruss.json` `augen`) as `farbe NAME`. Leaving pet, Wi-Fi setup,
sleep mode → `aus`.

pet, eye extras since 2026-12-03 (`[pet] symbole`, `augen_gross`, `augen_traeg`, `stimmungsfarbe`, `blick_vor_s`, `traum`; unit tests only):

| Extra | Rule | Cost on the Pi |
|---|---|---|
| Symbols | `doubt` → `frage` 1.8 s, `surprised`/`vertigo` → `ruf`, dozing → `zzz` 4 s, hungry (begging, rumbling) → `akku` 3 s, stuck on a planned path → `tropfen`, dum-di-dum → `note` | one line per event |
| Size | 1 + 0.12 × joy − 0.18 × fright, + 0.08 with an animal in view, + 0.08 below brightness 40, − 0.05 above 190; 0.8..1.25 in steps of 0.02 | one line per change |
| Slosh | speed change > 0.12 m/s or yaw-rate change > 0.6 rad/s against a 0.3 s mean (wheel odometry only): `traeg`, against the acceleration (braking = down, left turn starting = left in the image), ≤ 1 per 0.4 s | a few floats per control step |
| Mood colour | without a person's colour: towards blue below mood 0.5 (up to 60 %), towards white with fright (up to 50 %), sent as `RRGGBB` in 5 % steps; at rest exactly turquoise | one line per step change |
| Gaze leads | turning towards a sound starts `blick_vor_s` 0.2 s after the gaze jumped | 0 |
| Dream | REM phase in sleep mode: with 50 % per `rem` round a thought bubble with something from the day (`herz` after `like`/`cute`, `note`, `ruf`, `akku`; last 6) | one line per ~6 s in the phase |

| Test / tool | Content |
|---|---|
| `tests/test_augen.py` | needs `libxgoaugen.so` (`XGONAV_AUGENLIB`) or gcc, skipped on the Windows PC: parameters of all 16 expressions equal `tools/eyes.py`, raster vs `render()`, LUT, autonomous layer (blink rate, saccade, lid, vergence, blending, commands) |
| `tests/test_augen_zeilen.py` | lines of `xgonav/augen.py`, `Emotions` via the generator |
| `python tools/augen_vergleich.py DIR` | contact sheet Python / C / difference per expression |
| `make -C st7789/project/riderpi augen-lib` | builds `libxgoaugen.so` |

## Automatic emotions

| Emotion | Trigger | Source |
|---|---|---|
| `aufwachen` | boot (eyes closed, open with a blink, look left and right, end neutral) | `rc.local` |
| `sleep` | shutdown from web UI (before `poweroff`, timeout 10 s) | `api.php` |
| `sleep` | sleep mode (web **Ruhe**); closed eyes stay on the display; xgonav plays only `rem` meanwhile (REM phase) | `api.php` |
| `rem` | any sleep mode: REM phase, see [inner life](#inner-life-and-battery-xgonavinnenpy-2026-11-28) | `xgonav/app.py` |
| `surprised` | person appears after ≥ `gap_s` (5 s) without person | `xgonav/emotion.py` |
| `doubt` | mode `follow`, no person for `lost_s` (2 s); once per loss | `xgonav/emotion.py` |
| `embarrassed` | other modes, no person for `lost_s`; once per loss | `xgonav/emotion.py` |
| `shy` | battery ≤ `battery_low` (20 %), repeated every 300 s | `xgonav/emotion.py` |

- xgonav emotions only with `--robot proc` and `emotion.enabled`.

## Sounds

| Item | Value |
|---|---|
| Found | `freude.wav` (3 rising chirps, 0.5 s) when a person appears |
| Lost | `trauer.wav` (2 falling "wah", 1.1 s) after `lost_s` (2 s) without person |
| Hungry / exhausted (pet) | `pet_knurren_<n>.wav` (growling noise 150–700 Hz with tremolo, 0.9 s), `pet_gaehnen_<n>.wav` (rising, long falling with vibrato, 1.4 s); threat: `pet_grollen_<n>.wav` (spitting hiss 2–6 kHz with 5 ms attack, no tone, 0.3 s, saturated, gain 1.0); see [inner life](#inner-life-and-battery-xgonavinnenpy-2026-11-28) |
| Fall | `pet_schrei_<n>.wav` (scream, 0.9 s) when firmware state goes 1 → 0 (tilt/fall fault); all modes, also with pipeline stopped |
| Back up | `pet_aufrappeln_<n>.wav` (effortful rise + 2 chirps, 0.8 s) on the next balancing (1) after a fall, whoever triggered the stand-up; in `pet` also after a faint |
| Mapping / searching | `pet_dudeln_<n>.wav` (cheerful "dum-di-dum-di-dum", 3 melodies, ~0.9 s) in `[emotion] dudeln_modes` (explore, patrol, home) and in `pet` while searching or roaming; first after `dudeln_start_s` 1.5 s, then every `dudeln_s` 25 s ±30 %; skipped while another sound plays (`emotion.Dudler`) |
| Independent of | display (plays even while an emotion runs), mode |
| Set down (254) | no scream |
| Files | `tools/sounds.py DIR` (numpy only); `deploy/install.sh` → `/opt/xgonav/sounds` |
| Playback | `aplay` (ALSA default, `emotion.sound_device`), WM8960 speaker; volume `Speaker Playback Volume` 112 with class-D boost 0 (`docs/audio.md`, mixer) |
| Off | `[emotion] sound = false` |
- Pipeline stopped → person unknown → battery trigger only.
- Emotion already playing → trigger waits (not interrupted).
- Manual: web UI → Extras → Emotionen (`POST api.php?a=emotion&name=..`).

## Fear of the dark (`xgonav/dunkel.py`)

| Item | Value |
|---|---|
| Active | `[dunkel] modes` (explore, patrol, home, follow, approach, pet), balancing only; overrides the mode after `safety()`, before the arc check |
| Brightness | mean of every 8th pixel (80×60), `check_hz` 4; RiderPi raw runs 2026-11-13: evening room light 11–28, under furniture / lights off 2–5 |
| Dark | < `dark_level` 7 for `dark_s` 2 s → stand, emotion `angst` + sound `pet_angst_<n>.wav` (3 shaky "ee", long wavering fall), `fright_s` 1.5 s |
| Search light | turn on the spot 180° (back), then +90° (right), then +180° (left); after each turn wait `settle_s` 1.5 s (auto exposure), light = ≥ `light_level` 11 |
| Light found | sound `kichern`, the mode continues |
| Dark zone | at each fright in `zone_modes` (explore): rectangle ahead of the map pose, `zone_w_m` 2.0 wide, `zone_d_m` 3.0 deep, starting `zone_ahead_m` 0.10 in front; blocked like a no-go zone (frontier, planner, arc check, all modes) for `zone_s` 600 s, `MapExplore.neu_planen()` drops goal and path. Memory only (`GridMap.dark_zones`), gone after map reset/load, sleep mode or restart; violet in the map image. `zone_s = 0`: off |
| No light | stop, emotion `sleep`, set down (254), sleep mode (`set_ruhe`), CPU governor via `sudo xgo-ruhe on` (rule `deploy/sudoers-xgonav-ruhe`, also for `aeinstein`) |
| Repeated | `max_events` 3 frights within `events_window_s` 300 s → gives up at once (without dark zone, explore drives back into the dark area) |
| Simulator | `tests/sim_run.py explore 120 --wheels --dunkel 3.5,3,6,6[,rest]`: dark zone, light from camera position and 1.5 m ahead |

## Mode `pet` (`xgonav/pet.py`)

Started by hand (web UI „Haustier“, `--mode pet`). Not run on the Rider yet, see [limitations.md](limitations.md).

| Trigger | Reaction |
|---|---|
| person > 3 m | notices, chirp |
| person 1.5–3 m | turns toward, tilts head (roll), `doubt`; a drive command (v ≠ 0, not turning) sets roll back to 0 and levels once (`Robot.request_level`, 2026-11-22) |
| person < 1.5 m | `cute`, trill, wiggle |
| button D short, alone, released within `kraul_max_s` 1 s (`kraul_taste`; awake and lying; since 2026-12-03, unit tests only) | petted: `cute`, symbol `herz`, purr (`schnurren`), trust + `kraul_trust` 0.01, counts as company, wakes from dozing; lockout 2 s |
| knock on the head: knock counter of the firmware in the stream changed (`[pet] klaps`; only while the detector is armed = standing or lying still; ignored while an own sound plays; awake and lying; since 2026-12-03, unit tests only). Handling and carrying also count in the firmware, so a knock is accepted `klaps_warte_s` 0.8 s later and only if at most `klaps_unruhe_n` 40 stream samples within ± 0.8 s exceeded 0.10 g (`Robot.klopf_unruhe`, one read of `koerper_log` per event) and not within `klaps_sperre_s` 2 s after a firmware state change or the lift guard. Measured 2026-12-03: at rest ≤ 0.09 g; lying light 0.29–0.59 g, hard 1.08–1.46 g; balancing the ±2 g sensor range caps the strength at ~1.0 g; real knocks ≤ 27 samples, lifting ≥ 68 | light: `cute`, symbol `herz`, `kichern`, trust + `klaps_trust` 0.01, LEDs pulse. Hard (≥ `klaps_hart_g` 0.8 g, lying only): `grievance`, `wimmern`, trust − `klaps_trust`, red LED flash. Lockout 1 s |
| lifted: lift guard of the firmware active (stream, `[pet] hochheben`; since 2026-12-03, unit tests only) | `surprised` + `quiek`; back on the floor `seufzen`, with `[pet] schuetteln` firmware action 7 (shake) |
| joy outburst with `[pet] huepfen` | firmware action 8 (joy hop) instead of wiggling; floor geometry ignored for 1.5 s |
| standing still, brightness from ≥ `zu_hell` 60 to ≤ `zu_dunkel` 15 between two samples (4 Hz) (`zuhalten`; since 2026-12-03, unit tests only) | eyes covered: `doubt` + `frage`, `horch`; bright again within `zu_s` 6 s: `laugh`, `kichern`, trust + 0.01. Fear of the dark waits meanwhile; lockout 10 s |
| `sports ball` or `teddy bear` in view, no animal or person (`spielzeug`; since 2026-12-03, unit tests only) | `cute`, `quiek`, gaze follows, eyes larger; no approach (nudging is an open user decision); repeat `animal_repeat_s` |
| person < 3 m and cat in view at once (`eifersucht`, every `eifersucht_repeat_s` 120 s) | jealous: `grievance`, `wimmern` |
| awake, alone, no task, mood ≥ 0.5, on average every `summen_s` 240 s / (0.5 + `gespraechig`) | hums (`summen`, gain 0.3), symbol `note` |
| awake, alone, on average every `hicks_s` 1800 s | hiccups: 3–5 × `hicks` 1.2–2 s apart, eyes blink each time |
| after waking up, with `niesen_p` 0.2 | sneeze (`niesen`) 3–5 s later |
| stood up by himself (faint, voice command „auf“), after `settle_s` (`strecken`; since 2026-12-03, unit tests only, moves the body: watch the first time) | stretches for `strecken_s` 3 s: `strecken_mm` 15 mm higher (≤ `height_max_mm`) for 80 % of the time, leans left then right (`roll_deg`), eyes `aufwachen`, yawn; afterwards base height, roll 0 (levels at the next drive) |
| awake, no target, task or motion for 2 s, `atmen_mm` > 0 (default 0 = off; since 2026-12-03, unit tests only) | breathing: height ± `atmen_mm` at `atmen_hz` 0.25 Hz × (1 + arousal), never below `duck_mm`. Leg servos step 0.3–0.5 mm per tick (firmware session 2026-12-03), smoothness not measured |
| tone of voice ([audio.md](audio.md), since 2026-12-03, unit tests only): whistle / praise / scolding | whistle: comes like the command „komm“ (lying: `doubt`); praise: `cute`, trill, wiggle, trust +; scolding: `shy`, whimper, ducks, trust − |
| person < ~0.5 m | `shy`, ducks; names in `nah_ok` (Kerk) never |
| person < ~0.5 m, trust < `drohen_trust` 0.2 | threatens: body to max height, `Angry`, `grollen`; blind backwards up to `drohen_abstand_m` 1.0 m, at most `drohen_m` 0.5 m (wheels needed); every `drohen_cooldown_s` 10 s; unit tests only (2026-11-30) |
| box top free and < 1.9 m (kneeling, sitting, child) | `cute` (`like` only greets known faces, [faces.md](faces.md)) |
| person approaching > ~1 m/s within 1.6 m | `surprised`, squeak, duck, optional jerk back |
| person gone < 3 s and back | `laugh`, giggle |
| person gone > 3 s | looks after them, `doubt`, searches (below), `sad` if not found |
| wheels move without a drive command | `embarrassed`, „hey“ |
| nobody for 30 s (`roam_after_s`, again every 45 s) | roams (below) |
| nobody for 60 s / 180 s / 600 s | sighs / dozes, detector 1 Hz, roaming ends / sets down, `idle` |
| cat | turns toward, `like`, coo; optional creep up to 0.8 m |
| dog within 2 m (priority over all) | keeps looking, `grievance`, whimper, duck, optional jerk back |
| dog < 0.5 m or hard scare (with `faint`) | faint, see below |

Eyes (eye generator, [above](#eye-generator-in-the-display-daemon): stepless, with vertical gaze, vergence and own blinks): follow the bearing of the target; once the same person has been fixated for `eyes_fix_s` (1.5 s, gaze arrived) the lids narrow to slits (`eyes_fix_lid` 2, 2026-11-22). Priority: dog, cat, person. Trust (0..1) shifts thresholds; repeated scares weaken (habituation).

### Search and roam

Tasks inside state `wach`; any person/cat/dog in view ends them (search: `cute` + found sound; roam: `surprised`). Position from wheels and heading (`World.yaw`), independent of the room map; reset on stand-up.

| Task | Sequence |
|---|---|
| follow (any person in view whose box is not wider than tall; no trust threshold; 2026-11-22) | the routine of mode `follow` (`behaviors.Follow` inside `Pet`): `behavior.follow_dist_m` 0.9 m, a recognised face `follow_bekannt_m` 0.5 m, speed, never backwards (stands still when she comes closer, 2026-12-02), heights, detector at its full rate; lost → drives to the last place and looks around (map), without map turns to the last side. Ends when follow waits (`lost_home`: then home), animal in view, she sits/lies, no drive allowed (`follow_m`, battery, floor); new start after `follow_repeat_s`. Person lying/sitting (box wider than tall): no following, turns toward her, trust grows, babbles every `wide_babble_s` 6 s with head tilt. Simulator (`--scene zwei`) and unit tests only |
| search (person gone > `gone_s`, or lost while following) | drive to `seek_stop_m` (0.4 m) short of the last foot-point position (planner with room map), at most `seek_m` → look around → `sad`, lost sound. Sound is ignored while driving there and looking around; afterwards he stays and listens (normal hearing), no drive home (`lost_home` false, 2026-11-22) |
| roam (nobody for `roam_after_s`) | look around, note free space per view → leg of `roam_leg_m` (0.4 m) toward the freest view within `roam_radius_m` (1.0 m) of the stand-up spot (none: back toward it) → look around → … until `roam_m` is used up; new budget after each encounter |
| look around | `look_steps` (4) views, `look_step_deg` (90°) apart, `look_pause_s` (1.5 s) standing still each (detector, floor model); eyes sweep. Turning only, on by default (`look`, needs `gestures`) |

Driving (`seek_m`, `roam_m`, `roam_radius_m`: 0 = off, −1 = no limit; RiderPi default −1 since 2026-11-13, simulator 0 / 0 / 1.0 m) only forward at `drive_v` (0.12, sim 0.08), with wheels, valid floor model + local map, battery ≥ `roam_battery` (40 %). With room map and a planned path (since 2026-11-23, before: call search only) the path is driven by `PathFollower` like `home` (narrow passages, push, replanning); stops on: remaining distance within coast (~0.9 s × speed), budget, time-out, radius, stuck after two replans. Without path (no room map): straight to the spot; additionally stops on arc check of the local map blocked (`path_blocked`, computed only while driving), centre free space < half `roam_free_min`, no progress for 2.5 s. Three failed legs end roaming. Foot points > 5 m (occluded) are ignored, distances capped at 3.5 m. Steps are seen too late by the floor model: never near stairs. Pi cost: arithmetic per control step, plus one arc check per control step while driving.

### Hearing (sound direction, [audio.md](audio.md#sound-direction-xgonavortungpy))

Input: reports of `xgonav/ortung.py` (≈ 1 per second of sound, direction folded to the front). Direction counts only while balancing and only if the 1 s window began after his own last movement. `[pet] hear = false` turns all of it off. **Unit tests only, not run on the Rider** (2026-11-13).

| Situation | Reaction |
|---|---|
| sound from the side, nobody in view | eyes move there, sound `horch`, turns to it at once (`look_w`; a sound near the front needs two reports, with `hear_seek` one), listens `hear_listen_s` (3.5 s). After a listen he turns again only after `hear_repeat_s` (6 s), unless the sound comes from ≥ `hear_side_deg` (45°) to the left or right (2026-11-14). Again from the side → the source was behind: turns by the remainder (180° − reading); at most `hear_turns` (3). From the front → done. Silence → `doubt`, then searches (`hear_seek`, below) |
| sound while roaming (he turns and drives almost all the time, no direction then) | stops roaming, stands and listens; the next report gives the direction |
| target appears while turning | `surprised`, found sound; then talks back (below) |
| come here: a person in view farther than `come_stop_m` + 0.3 m speaks (`come_events` = 1 report, a short call is enough) | happy sound, drives toward the person and stops `come_stop_m` (0.4 m since 2026-11-22, was 0.8) short, following while they move; no planner path → straight toward her, at most 30 s; at most `come_m` per time (RiderPi −1 = no limit, simulator 0), again after `come_repeat_s` (8 s). Ends when the person is lost for 1 s (then the normal search) or the arc is blocked |
| calling: voice keeps coming from the front (`call_events` = 3 reports), nobody in view | searches there like "search": drives at most `call_m` (RiderPi −1 = no limit, then one 3 m leg per call; never more than `seek_m`; simulator 0) with the same conditions as every pet drive, then looks around (finds someone standing exactly behind). Again after `call_repeat_s` (45 s) at the earliest |
| heard, then silence, nobody in view (`hear_seek`, 2026-11-19) | direction known (turned to it, or voice from the front, one report is enough): searches there like calling. Unknown (stopped while roaming, then silence): looks around once, listening `hear_listen_s` per view; a report during a view → turns there, listens, drives there. Silence all round → search ends (`sad`). Lockout `call_repeat_s` |
| driving in pet with the room map (search, calling, back to start) | the planner gives the path (like home); the Bahnprüfung still brakes. Calling goal: if the room map shows a wall within 1 m ahead and more room behind, he searches behind (front and back sound the same); the goal ends before the wall. No path, or a detour over 1.5× the straight line → the other direction |
| call without usable direction, room map with confirmed pose (`call_openings` 4, 2026-11-22) | calls from another room arrive at ~0° whatever his heading (reverb, mics 4 mm apart). Instead of driving straight: next opening of the room map (border to unknown, `frontier.next_goal` in the planner thread, visited ones excluded, none with a path shorter than `call_min_m` 0.3 m; if he had turned toward the sound, openings off that direction cost `call_dir_s_per_deg` 0.1 s/° extra, 2026-11-22) → drive there with the path follower of `home` (tight spots, push, replanning; gives up only after two replans while stuck, time from the path length) → look around and listen (`hear_listen_s` standing per view, levels) → a person found there: drives to her like "come here" (no second call needed) → `call_louder_db` (3 dB) louder than so far = louder, either way on to the next opening; after `call_openings` openings or none left he stays and listens. Sound is not used while driving. Unit tests only |
| search over, nobody found (`seek_home`, off since 2026-11-22; for a vanished person only with `lost_home`) | drives back to the map start **only with a start image** (2026-11-22; the start is set on every stand-up and set-down, see [mapping](mapping.md#start-image-check-xgonavstartbildpy-startbild)). The drive is `home`'s (planner, pre-point, straight final run, measurement against the start image, pose correction). Without anchor or confirmed pose he stays where he is |
| suddenly loud (`hear_startle_db` = 20 dB) after `hear_quiet_s` (8 s) of silence, nobody in view | `surprised`, squeak, ducks 0.6 s, turns fast (`turn_w`). No retreat, no faint |
| dozing, two reports in a row | wakes: `surprised`, `horch`, detector back to `active_hz` |
| lying after a faint | air is not clear while someone speaks (last report < `clear_s`): eyes stay shut, no stand-up |
| lying (set down from outside), two reports | `doubt`, `horch` (direction is useless lying down) |
| talking back: person in view (or just found by listening) speaks ≥ `talk_min_events` (2) reports, then pauses `talk_pause_s` (1.6 s) | sound `brabbeln`, head tilt; at most every `talk_repeat_s` (7 s); with `parrot_p` (0.5) a learned voice sample instead, ≥ `parrot_repeat_s` (30 s) apart ([audio.md](audio.md#voice-samples-xgonavstimmepy-mode-pet)) |
| a voice sample gets confirmed (same phrase twice within 1 min while a person is in view, balancing or lying) or a confirmed one is recognized | parrots it after `parrot_delay_s` (0.2 s), budgie-filtered, every time |

Pi cost: a few comparisons per control step; the sound direction itself as in [audio.md](audio.md).

### Faint

`vertigo`, set down, eyes shut `nap_s` (10 s) → eyes open slowly over `eyes_open_s` (3 s) while looking left and right → anyone in view: eyes shut again, wait → nobody in view for `clear_s` (2.5 s): wake-up sound `standup_warn_s` (1.5 s) → stand up (253), `cute` + get-up sound → `settle_s` (6 s) without gestures. A fall (state 0) in `pet` shows `vertigo`; the scream comes from `xgonav/emotion.py`.

It stands up by itself only if all hold:

| Condition | Otherwise |
|---|---|
| set down by itself (external set-down, fall, started lying) | stays down |
| still in mode `pet` (`POST /stop`, any mode change, web action 254) | stand-up cancelled |
| IMU within `nap_tilt_deg` (5°) and wheels within `nap_moved_m` (1 cm) of the resting pose; `state` unchanged and not 0/250/251/252; all three known | stays down |
| no detection in the image, any class among person/cat/dog, any confidence | waits; gives up after `nap_max_s` (60 s) |
| battery known and > `battery_low`, and battery stage not exhausted/empty | as above |
| fewer than `faint_max` (3) faints in 10 min | scare instead of faint |

One attempt only.

### Inner life and battery (`xgonav/innen.py`, 2026-11-28)

Simulator and unit tests only, not run on the Rider. Drives only shift the existing times, speed, gestures, eyes and
height: with a full battery, by day and rested every factor is exactly 1 (behaviour as before).

| Battery (median 60 s, stage up only 3 points above the limit) | Stage | Behaviour |
|---|---|---|
| ≥ 60 % | munter | energy 1, as before |
| 40–60 % | gesetzt | energy 0.85 |
| 25–40 % | hungrig | energy 0.6; battery symbol permanently above the eyes, pulsing below 30 %; status line says `hungrig`; drives as usual (`roam_battery` 0 since 2026-12-03, user: always drive off so that it reaches the start; before 40 = no driving); person in view (zone mitte/nah/knien): begs (`grievance`, `wimmern`, head tilt) every `bettel_repeat_s` 120 s; alone: stomach growl (`knurren`, rebuilt 2026-12-03: one long growl 1.3 s, 400–1600 Hz, full level; the old one was inaudible on the Rider) every `knurr_repeat_s` 180 s; detector at `doze_hz` without a target; nobody around for `timeout_s` (scaled): sleep mode instead of `idle` (user 2026-11-28) |
| 10–25 % | erschoepft | `sad` + yawn (`gaehnen`); with start image and farther than 0.3 m from the start: drives home like `home` (allowed down to 10 %, nothing in view interrupts it, at most 180 s), then sets down and sleep mode; without: closes the eyes, after 2.5 s sets down and sleep mode. Lying: sleep mode. No faint, no stand-up |
| < 10 % | leer | `sleep` + sigh, at once set down and sleep mode |

| Drive | Source | Effect |
|---|---|---|
| energy | stage factor (1 / 0.85 / 0.6 / 0.35 / 0.15) × (1 − tiredness) × night factor | roaming after `roam_after_s` / (energy × (0.5 + `verspielt`)), also its repeat; dozing and set-down after `doze_s`, `timeout_s` × (0.3 + 0.7 E); speed (`drive_v`, path follower, time limits) and gestures × (0.6 + 0.4 E); eyelid at least min(0.35, (0.8 − E) / 2); blink rate 15 × (0.6 + 0.4 E) + 8 × arousal; base height − `hoehe_muede_mm` × (1 − E), never below `duck_mm`; dum-di-dum only while E ≥ 0.6 (off below 0.55) |
| tiredness | driven metres + 0.1 m per rad turned, decays with 30 min | 0 up to `muede_ab_m` (20 m), 0.4 at `muede_m` (60 m) |
| night | local time (Rider only, `App.uhr`) between `nacht_von` and `nacht_bis` (22–7) | energy × `nacht_energie` (0.7) |
| longing | rises without a person in view over `gesellig_s` (600 s) × (0.5 + `anhaenglich`), falls within 20 s with a person near | ≥ `gesellig_freude` (0.6) and a person (no known face) after ≥ 20 s alone: reunion joy (`cute`, `traellern`, wiggle), longing back to 0.3 |
| arousal | fright + joy (decays 10 s) | blink rate |
| mood | 0.45 E + 0.35 (1 − longing) + 0.2 trust − 0.5 fright, smoothed 60 s | `info` only |
| curiosity | time alone / scaled `roam_after_s` | `info`; at 1 (wants to roam but may not): glances twice as often |

Sleep mode from pet (`App._pet_ruhe`): leaves pet first (height, roll back), then like the fear of the dark (sleep eyes,
`set_ruhe`, `xgo-ruhe`). Charging watch (`innen.Ladewaechter`, every loop pass, also in sleep mode); since 2026-11-29 charging is detected in
every mode and every sleep mode (log only since 2026-11-30, no sound), waking only for a sleep mode pet started itself (a wake-up from web/MCP or a mode change forgets it):

| Event | Reaction |
|---|---|
| battery (smoothed) ≥ 2 points above its minimum of the last 10 min, at the earliest 5 min after driving or a load change (sleep mode, image processing, stand-up/set-down) | log line once per charge, any mode, no sound (user 2026-11-30: lip smack removed; before: purr) |
| any sleep mode, every `schnarch_s` 10 s (±30 %) | quiet snore (`schnarchen`, gain 0.225 instead of 0.6, user 2026-11-29: 50 % louder than 0.15); skipped while another sound plays; not during a REM phase |
| any sleep mode, `rem_ab_s` 300 s after falling asleep, then every `rem_s` 900 s (±30 %), for `rem_dauer_s` 30 s (user 2026-11-30, times own choice) | REM phase: eyes `rem` repeated without gap (closed eyes move left and right), quiet mumbling (`murmeln`, gain 0.15) every `rem_murmel_s` 10 s (±30 %), no snoring |
| battery ≥ `laden_wach` (90 %), pet's own sleep mode | sleep mode off, eyes `aufwachen`, yawn, image processing on, mode `pet` lying (never stands up by itself) |

`/status` → `pet`: `akku` {wert, stufe, laedt}, `energie`, `muede`, `gesellig`, `erregung`, `stimmung`, `neugier`.
Pi cost: a few float operations per control step, a median of ≤ 60 values once a second; in sleep mode one
`aplay` of ≤ 2.6 s every ~10 s; REM phase: the daemon draws `rem` 30 s every ~15 min.

### Memory (`xgonav/gedaechtnis.py`, 2026-11-28)

Unit tests only, not run on the Rider. Per learned person ([faces.md](faces.md)), in `[pet] gedaechtnis`
(`/var/lib/xgonav/gedaechtnis.json`, written at most once a minute and on exit; `""` = RAM only, simulator and tests).
The app holds one object for all modes, so it survives mode changes; the file survives restarts. Times are wall clock
(`App.wanduhr`, Rider only); a clock running backwards counts as 0 absence.

| Item | Behaviour |
|---|---|
| greeting by absence | never seen: full; ≥ `greet_kurz_s` (5 min) only their sound; ≥ `greet_voll_s` (1 h) emotion + sound; ≥ `greet_ausbruch_s` (8 h) full, 2.5 s later `laugh` + `traellern` + wiggle (awake, no task; lying without wiggle); each stage counts one encounter |
| trust per counterpart | `PetBrain.trust` stays the working value; the target decides whose it is: name → stored (start `trust_bekannt` 1.0, a startle by that person lowers it for good, calm nearness raises it), stranger → per track from `trust_fremd` (0.1, RAM only), anyone else and animals → session value from `trust_start` (0.3). The greeting no longer sets trust to 1.0 |
| stranger | face seen, no name matched ≥ `fremd_n` (2) times (`Track.fremd_n`): trust 0.1 (more distance, startles sooner), `doubt` once per track |

`/status` → `pet.vertrauen_von` (name, `fremd` or null). Web card „Gesichter“: last seen, encounters, current trust (editable).
Pi cost: one dict access per named person and control step, a JSON of a few hundred bytes at most once a minute.
