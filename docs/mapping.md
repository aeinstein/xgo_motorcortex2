# Odometry and maps

## Odometry (`xgonav/wheels.py`, `App._odom_ds`)

| Quantity | Source |
|---|---|
| Distance | wheel encoders (`/proc/XGORider/wheels_log`) if fresh (`odom.max_age_s` 0.3 s), else command × `robot.vx_limit` × dt |
| Heading (behaviors, local map, room map) | one dead-reckoning step (`xgonav/odomfusion.py`, since 2026-11-19): IMU heading at frame time, else wheels, else ego-motion; wheels checked against IMU (`[odom] contra_*`), contradiction = slip unless the camera, when its possible error is small against the contradiction, sides with the wheels (then wheels for `imu_doubt_s`, window made up); camera heading is biased during forward drive, never a witness there. Status `odom` (`kurs`, `strecke`, `abw_deg`, `schlupf`, `widersprueche`, `imu_zweifel`, `vorschlag`) |

Encoders: 1024 ticks/rev, 60 mm wheel, track 90 mm, left = 11, right = 21, both positive forward.
int32 overflow and ESP32 restarts handled (`max_jump_ticks` 2048). Firmware R-1.1.3 has no encoders → command fallback.
Status JSON: `odom.src` = `räder` | `befehl`, `odom.m` = total distance.

## Short-term local map (`xgonav/localmap.py`)

| Item | Value |
|---|---|
| Frame | robot (x forward, y left, m), origin = wheel axle; floor points shifted forward by `camera.cam_fwd_mm` |
| Input | floor-boundary points from the free-space estimator |
| Motion | distance from wheel odometry; heading from the dead-reckoning step (same as the room map); during slip the distance comes from the wheel matching the IMU turn |
| Lifetime | `map.max_age_s` = 4 s |
| Range | 2.5 m |
| Averaging | `map.mittel_n` 10 (since 2026-12-25): per ray the boundary distance is averaged with the remembered points of the same direction closer than max(`mittel_min_m` 0.04, `mittel_quad` 0.10 · d²) into one point (last ~10 measurements); 0 = every measurement is its own point |
| Why | run 20261225-143311, wall distance vs. the same wall seen from < 0.8 m: median within ±5 cm up to 2.4 m, single measurement ±5 cm at 1 m, ±30 cm at 2.2 m. Clearing removed only the points that were too near, so a wall moved backwards while approaching. Replay old → averaged: wall thickness 19–32 → 3–5 cm, farthest point +12…+19 → +2…+3 cm behind the wall (0.4–2 m), ~2000 → ~120 points |
| Confirmation | point blocks only with ≥ `map.confirm` observations within `confirm_radius_m` (RiderPi: 3 within 0.08 m) or averaged from as many |
| Use | `App._arc_check()`: each command checked as an arc, forward and reverse |
| Purpose | obstacles that left the ±31° (sim) / ±45° (RiderPi) field of view |

## Room map (`xgonav/gridmap.py`)

| Item | Value |
|---|---|
| Type | occupancy grid, log-odds |
| Frame | world, origin = start pose (wheel axle), x forward, y left at start; rays start `camera.cam_fwd_mm` ahead of the pose |
| Size | 16 m × 16 m, 0.05 m cells, start in the centre |
| Rays | every 2nd of 160 floor-model columns |
| Free | up to boundary − (0.10 m + 0.05 × d²); `l_free` −0.4; occupied cells reduced only ×0.5 |
| Occupied | at boundary ± `hit_band_quad` × d² along the ray (0.05; sim 0 = one cell), `l_occ` +0.5: two hits until shown as occupied |
| Clamp | −3.0 .. +3.5; shown as free/occupied beyond ±0.7 |
| Range | since 2026-11-24 an ellipse in the camera frame: 2.5 m ahead (`max_range_m`, `free_range_m`), at most 1 m sideways (`side_range_m`), ~1.3 m along the ray at the image edge; before: hits 0.15–`max_range_m` 1.5 m (1.25 until 2026-11-14), free rays to `free_range_m` 1.5 m (RiderPi 1.1 m from 2026-11-06 to 2026-11-14) (one image row at 2 m is ~40 cm; a step was seen as floor from > 1 m on 2026-11-06, simulator with 1.1: floor known 0.43–0.83, occupied precision 0.84–0.92); "free to horizon" columns mark free up to 1.5 m only; both limits are distances along the ray since 2026-11-23 (before: forward distance, so up to 1.44× farther at the image edge) |
| Confirmation | off since 2026-11-14 (`confirm_dr_m` 0: with FloorNet one sighting is enough; not driven). Before: `confirm_dr_m` (RiderPi 0.2 m, ± `confirm_cells` 2): occupied only after hits on the same spot from two ranges ≥ 0.2 m apart. RiderPi 2026-11-08: the window sill mirrored in the tiles was entered at 0.56 m from the start and 0.82 m from 0.72 m further on (d = D·h_cam/(h_edge + h_cam)), i.e. a second wall. Simulator explore 120 s: walls 82 % → 73 %, precision 0.90 → 0.93, 0 collisions. Tried and dropped the same day: hits only up to 0.7 m (walls 25 %, explore ended early) and a half-resolution edge band (the 4 cm test compares a mean over the segment, so resolution hardly matters; tape at 0.98 m unchanged) |
| Braking | points the path check brakes for count as confirmed and occupied at once (`grid.mark_blocking`). RiderPi 2026-11-11: the Rider braked for obstacles the map never showed (1382 unconfirmed cells, 1192 occupied). FloorNet's free rays erase them again (chair legs, cabinet edges: floor visible behind) |
| Brake spots | full brake already in tight mode: hit points + `grid.brake_block_r_m` 0.18 m blocked for planner and goal search for `grid.brake_block_s` 300 s, not erased by free rays; replan at once. Not on every full brake: in front of the 25 cm door (sim `spalt`) it brakes with the normal radius first and then passes in tight mode; storing those cells closed the door (known floor 43 instead of 82 %). Red circles in `/map.png`, count `grid.bremsstellen` in `/status` |
| Pitch, pose | pitch of the captured image (`FreeSpace.pitch_dev`); pose (`.pose`) at capture time, not of the later frame the result arrives in: pose of the last control step plus the motion up to the image (`App._bildpose`, local map `_bildodo`): IMU heading since 2026-12-01, wheel distance since 2026-12-22 (before: one frame late, median 0.6–2.5 cm along the driving direction in seven recorded drives) |
| Filter | only while balancing, below `max_turn_dps` 60 °/s (40 until 2026-11-23: curves in explore at ~50 °/s left passed frontiers unknown, they were visited twice; offline 60 adds 13–15 % observations, double-wall cells +2–3 %; the pause after a fast turn, `turn_settle_s`, was removed 2026-11-17; offline still `tools/map_replay.py` variant `ruhe=S`); the rate is the dead-reckoning heading at the control step in which the result arrives, not at capture |
| Driven path | `driven_free_r_m` 0.10 m around the path counts as free |
| Unknown | columns without measurable floor (`known_from`; FloorNet reports none) stay unknown |
| Thread | `GridWorker` (cores = `cpu.freespace_cpus`), the pose handed to the floor model is passed along |
| Use | display; path planning for modes `home` and `explore` |
| Drift | no correction (no markers); drifts over time |

### Rendering (`/map.png`)

| Colour | Meaning |
|---|---|
| grey | unknown |
| light | free |
| dark | occupied |
| green line | path |
| cyan line | planned path (`home`) |
| orange ring with cross | expected position of a lost target (`follow`, following in `pet`): where it should have gone (`behavior.lost_lead_s`) |
| blue circle + line | start point and start heading |
| red triangle | Rider pose |
| yellow dots | short-term map (`localmap.py`) points, drawn only, never entered; gone once that map forgets them (`map.max_age_s`) or the pipeline stops |
| orange-red dots | of those, the confirmed ones (`map.confirm`): the arc check brakes for them |
| blue bar | 1 m scale |

Parameters: `px` 120..960 (default 480), `view` 1..16 m (default `grid.view_m` 6), `cx`, `cy` centre in map metres (default Rider pose).
Reset: web „Zurücksetzen“ or `POST /map/reset` (empty map, pose 0, start 0).
Status JSON `grid`: `pose [x m, y m, yaw °]`, `start [x m, y m, yaw °]`, `zum_start_m`, `belegt_m2`, `frei_m2`, `updates`, `ms`, `verworfen`; top level `plan_ms`.

### Start point

| Item | Value |
|---|---|
| Default | map origin (pose at xgonav start) |
| Set | web „Start hier“ or `POST /map/start` → start = current pose (x, y, heading) |
| Reset | `/map/reset` → 0 |

### Persistence

| Item | Value |
|---|---|
| File | `grid.file` (npz: log-odds float16, resolution, size, start, driven path); empty = off |
| Save | every `grid.save_every_s` (60 s) if changed, in the `GridWorker` thread; on exit; web „Speichern“ / `POST /map/save` |
| After reboot | `grid.boot_reset`: empty map; old file moved to `<file>.vorher` |
| Write | `<file>.tmp` + rename (atomic) |
| Load | at xgonav start if the file exists; resolution/size mismatch → ignored with warning |
| Pose after load | **= start point**. No relocalisation: place the Rider on the start point (same heading) before starting xgonav. With `[reloc] enabled`: pose = pose at the last save, state "unknown" until confirmed |

### Return to start (`--mode home`, `xgonav/planner.py`)

| Item | Value |
|---|---|
| Planner | A* (8-neighbour) on map cells, search area = pose, start, driven path + `home.margin_m` |
| Blocked | occupied cells (`> l_show`) inflated by `home.squeeze_m` 0.09 m (direct neighbours); cells within `home.inflate_m` 0.23 m cost `squeeze_cost` 20 more (not on the driven path), so the path squeezes through only if there is no other way. Cleared within `inflate_m` around pose and goal (drift), except the confirmed local-map points themselves (since 2026-11-24: he had planned through a table leg 10 cm ahead). Local-map points block every cell whose centre is closer than `home.merk_r_m` 0.08 m, from their true coordinates (`planner.merk_maske`, like the arc check in tight spots), not their cell plus `squeeze_m`: on the 5 cm grid a 15 cm gap between chair and table legs looked like 20 cm. Now 15 cm is closed, 25 cm open, wherever the gap lies on the grid |
| Narrowest gap | 25 cm clear width (Rider 11.5 cm wide per CAD): planner needs ≥ 3 free cells in the middle, path check in a tight spot `map.radius_tight_m` 0.08 m needs ≥ 16 cm between confirmed points. Simulator scene `spalt` 2026-11-11: passed without contact, ≤ 2 cm off centre, when the map showed the gap open; in 1 of 6 runs the map drew it 10 cm wide and it was skipped. **Not driven on the Rider** |
| Cost | 1 + `clear_cost` near obstacles + `unknown_cost` for unknown cells; line-of-sight shortcut only if not more expensive (maximum and sum) |
| Thread | `PlannerWorker` (cores = `cpu.freespace_cpus`); replan every `replan_s` 2 s and after 3 s without 5 cm progress |
| Path keeping | current path kept while free and ≤ `keep_factor` × new + 0.3 m; dropped after getting stuck |
| Local obstacles | confirmed `LocalMap` points within `localmap_reach_m` 2.0 m (1.0 until 2026-11-24: he planned from 2 m towards a passage camera and local map already saw closed) (what `_arc_check` brakes for) are blocked for planning (`use_localmap`). Explore (since 2026-11-23): the best of the top 4 frontier groups that is reachable with them wins; a group reachable only without them (room map alone, e.g. through chair legs only the local map knows) is taken last and counts as tight (`tight_max`), but only if that path does not cross a local-map point (`explore.ziel_sicht`, since 2026-11-24) |
| Following | pure pursuit, lookahead 0.5 m, `home.kp_turn` 1.5/s; turn in place only above 75° error until below 25°, otherwise drive the curve at ≥ 30 % speed |
| Tight spot | occupied map cell within `tight_m` 0.21 m of the pose or of the path up to 0.45 m ahead (normal paths keep 0.23 m): lookahead 0.2 m, speed × 0.6, turn in place above 30° until below 10°, path check with `map.radius_tight_m` 0.08 m instead of 0.18 m, and aim at the middle between the nearest confirmed `LocalMap` points left and right ahead (the room map places a narrow gap centimetres off), unless the path turns a corner within `tight_center_knick_m` 0.5 m (since 2026-11-24: he aimed straight at the gap middle into a cabinet while the path went left round its corner). Cost on the Pi: four 11 × 11 cell windows per control step while following a path |
| Goal | within `arrive_m` 0.15 m, then turn to start heading (`align_heading`), status „am Start angekommen“, stands. With `[startbild]` and no matching start image: „am Start laut Karte, nicht bestätigt (…)“ and a log warning (since 2026-12-25; he had reported arrival ~1.4 m off) |
| Failure | `max_fail` 3 consecutive plans without path → stop, „kein Weg zum Start“ |
| Safety | `safety()` and `_arc_check()` apply as in `explore` |
| Requires | `freespace.enabled`, `grid.enabled`, running pipeline |
| Accuracy | limited by map drift: arrives at the *map* start; real error = pose error. With `[startbild]` the pose is measured against the start image at the end (below) |

### Start image check (`xgonav/startbild.py`, `[startbild]`)

| Item | Value |
|---|---|
| Anchor | grey image + SIFT features while the Rider stands at the start point (≤ 3 cm, ≤ 5°, not turning); once per start point, only after the roll calibration after stand-up (`Robot.levelled`); dropped when the start is set anew, on set-down/fall (may be carried) and when the pose becomes unknown (2026-11-22) |
| Start point | set on every stand-up (once standing still 1 s after the roll calibration) and set-down, in every mode, never on a mode change (`App._start_tick`, 2026-11-22); not with a locked map or unknown pose; "Start hier" in the web as before |
| Ending of `home` | path to a pre-point 0.30 m in front of the start → turn to start heading → wait there for a pending map correction (`warte_s`, at most 10 s) → straight backwards onto the start (grey image every 4 cm) → stand 0.5 s → measure → if > 4 cm left: turn to the start, drive (once) → turn to the start heading within `end_deg` 2° (stop on overshoot or after 8 s) |
| Measurement | own thread on `cpu.render_cpus`: end image vs. images 0.1–0.3 m earlier, triangulated with the odometry of the straight run (mm-exact over decimetres); anchor matched to these 3D points; anchor pose solved for x, y, heading plus small pitch/roll residuals, camera height fixed (124 mm measured); cross-check free 6-DOF PnP |
| Camera model | undistorted image, f from hfov, principal point image centre, tilt + `pitch_dev`, IMU roll (without it the 3D points were rotated by the end roll, +2.3° in run 20261119-144940), lens `cam_fwd` ahead of the axle |
| Gate | ≥ `min_inl` 30 consistent matches, correction ≤ 0.5 m / 15°, pitch/roll residual ≤ 1°, 6-DOF within 5 cm; otherwise no correction, status says why |
| Correction | `GridMap.shift_pose(k)` with k ∘ measured anchor pose = anchor pose at the start; behaviour heading shifted by the same angle |
| Web | colour copy of the anchor frame (once per anchor), `GET /startbild.jpg` (JPEG once per anchor, on request), status `startbild.bild` = anchor number (0 = none); shown below the room map, hidden without anchor |
| Offline | `tools/start_abgleich.py` (same code on recordings). Run 20261119-144940 (37 m): end measured 8.0 cm forward / 10.2 cm left / −4.8°, user with folding rule 5 / 11 cm, odometry −3 / +2 cm. Short pairs of the same run (odometry nearly exact): accepted ones within 1.8 cm |
| Simulator | `tests/sim_run.py home 120 --wheels --rider --yaw-scale 1.01 --set startbild.enabled=True`: true distance to the start at the end 6.5 cm (without: 22 cm), map heading error 0.9° (3.5°) |
| Rider | run 2026-11-19 161006: measured 19 cm / −5.1°, 131 matches, 11.4 s on the CM4; end ~1 cm ahead of the start (user), but turned −9.5° (old 10° tolerance) → `end_deg` |
| Cost on the Pi | nothing while driving; ~1 ms grey image for the anchor and every 4 cm of the straight run; measurement SIFT on 1 + 5 images while standing (0.25 s on the PC, CM4 not measured) |

### Recognised places (`xgonav/wiedersehen.py`, `[wiedersehen]`)

Stage 1: measures and reports only; map, pose and driving are untouched. Off by default, on on the Rider since 2026-12-23, driven once on 2026-12-24 (25 m, no raw recording): error grew to +4.6° after 114 s, start/end image compared on the PC 5.0°. Stage 2 (redraw, below) is a separate switch.

| Item | Value |
|---|---|
| Purpose | the heading drifts while driving (~3.5° after 80 s in run 20261222-152221); seeing the same place again shows how much |
| Place | grey image with pose, pitch and roll where none is stored yet; after getting up only once he has levelled and stands still (or drives off); dropped on set-down, unknown or confirmed pose, new map, start image correction (kept for `orten` below, except on a new map) |
| Measurement | SIFT on both images, rays levelled with IMU pitch/roll, planar motion: heading difference, direction of travel and a small pitch/roll residual (0.4°), robust Gauss-Newton. Error = heading difference of the map − of the images, + = map turned too far left |
| Output | log line `Wiedersehen: …` per comparison, `/status` `wiedersehen` (`stellen`, `vergleiche`, `gut`, `letztes`) |
| Limits | needs a similar viewing direction (≤ 20°): on the way back it recognises nothing until it looks the old way again. In run 152221 the first comparison came after 92 s |
| Offline | `tools/wiedersehen_replay.py` (same class). Run 152221: +3.1…+3.8° (bundle adjustment of the same images 3.4–3.6°). Turn test 160705: −1.6° after two left turns (door/window bearings −1.5°) |
| Simulator | `tests/sim_run.py home 80 --wheels --imu --yaw-scale 1.01 --set wiedersehen.enabled=True`. The rendered yaw jitter (±0.8°) is not in `SimImu` and shows up as measurement error |
| Cost on the Pi | main loop: a few comparisons per control step, at most one grey image (~1 ms) per `takt_s`. Own process (one thread, lowest priority): 0.5–0.9 s per comparison lying, 0.75–0.85 s while driving (twice 1.5 s) |

#### Redraw (stage 2, `xgonav/nachzeichnen.py`, `[wiedersehen] zeichnen`)

Off by default, on on the Rider since 2026-12-24. First run 20261224-122401 (explore, home, 75 s): redrawn three times (+0.9°, −2.4°, −2.1°), about 1° left at the end according to the replay; a swap during the final straight left him standing 3 cm before the start (fixed). Second run 20261224-123808: +1.7°, −1.6°, −1.8°, arrived; the last swap fell into the final straight. Swap 9–16 ms, control steps at most 109 ms apart; on the way home ~25 s of circling around the pre-point at the wall behind the start (now in front of the start, `[startbild] rueckwaerts`). Third run 20261224-130319: backwards onto the start without circling, but the redraw (−4.2°, 0.19 m) finished only after arrival and the start image (0.16 m, −4.3°) was rejected (pitch 1.1°, limit 1.0°): ~0.15–0.19 m beside the start. Hence `[startbild] warte_s` and `max_lage_deg` 1.5. Fourth run 20261224-132503 with both: waited ~3 s at the pre-point, redraw −2.8° / 0.12 m, pre-point driven once more, backwards onto the start; the start image then accepted 2 cm / −0.8° (197 matches).

| Item | Value |
|---|---|
| Log | every observation and every other map change with time and raw pose, plus the raw track; standing: every 8th observation. The map as it was before stays as the base |
| Distribution | the heading drifts like a random walk while turning, right more than left (`links_anteil`), hardly on straights (`weg_anteil`): rooms stay straight, the map bends at the turns. Weaving within ±3° does not count. From seven runs on 2026-12-24: ~1.1° per 180° right, ~0.3° left, 0.03 ± 0.1° per metre straight. All measurements together give the most likely error over time. A measurement that does not fit is rejected |
| Stuck | caught on a chair leg (Rider 2026-12-25) the heading jumped 5–7° within 15 s with hardly any turning, and three correct measurements were rejected. Since then two rejected measurements against different places that show the same jump (within 1.5° or 30 %) count if he stayed within 0.25 m for at least 5 s during their common time; the error is put into that time. Unit tests only |
| Redraw | track integrated again with the corrected heading, all observations drawn into a second map, in the map thread in portions of 12 between the live observations, with a pause as long as the portion; the old map stays valid until then |
| Swap | main loop: grid, pose, track, wall lines at once. The beginning of the run stays in place, the Rider jumps. Path, goals, blocked places and dark zones move along, then a new plan |
| Not done | locked map, route or no-go zones present, mode `patrol`, fixed test track, while measuring at the start image |
| Starts over | confirmed or unknown pose, start image correction, new map, set-down, log full (`max_beob`) |
| Output | log line `Karte neu gezeichnet: …`, `/status` `wiedersehen.karte` |
| Offline | `tools/wiedersehen_replay.py DIR --config rider.toml --netz floornet.bin --karte OUT.png` (left as driven, right redrawn). Run 152221: −3.6°, next comparison +0.2°; 153453: −2.7°; turn test 160705: +1.6° after turning left, −1.4° after turning back |
| Simulator | `explore 65`, IMU heading 1 % too large: error at the end 6.3° → 2.7°, position 0.47 → 0.20 m (one run each) |
| Cost on the Pi | drawing ~0.34 ms per observation (measured 2026-12-22) + wall lines ~1 ms (from 2.8 ms, every 3rd), so ~1.5 s per 1000 observations, spread over the map thread; main loop at the swap ≤ 8 observations plus copying the grid (9–16 ms, in the log); measured in the first run: 0.5 s for 293, 2.5 s for 850 observations; ~1 KB memory per observation |

#### Position from remembered places (`xgonav/orten.py`, mode `orten`)

Since 2026-12-24. On the Rider: running correction after `explore` 21 → 10 cm; first `orten` (kitchen) found nothing because the places there had 0–22 3D points. With the outline search the same place was found (20:11, 445 supporting pairs, outline on the map's corner, 68 s). Faster since then (preselection of places, USAC instead of RANSAC, turning while computing), not run on the Rider.

| Item | Value |
|---|---|
| Purpose | set down anywhere he has driven before: find the pose in the map. Locked map (patrol): keep the pose from drifting |
| Archive | the places of a drive are kept on set-down and when the map is locked: SIFT features and 3D points triangulated between places 0.1–1.2 m apart. Newer places replace older ones at the same spot. File `<grid.file>.orte.npz`, bound to `map_id`; maps from before have none |
| Taking over | the first 3 images of a drive are checked against the archive: surely recognised somewhere else (> 0.6 m / 15°) = he was carried without being told, the drive is not taken over |
| Measurement | image against all places, best 4: free pose (`solvePnPRansac`), then planar with fixed camera height. Accepted with ≥ 25 consistent points and if pitch, roll and height of the free pose fit the IMU and the body height; 14–24 points only if a second image agrees (0.3 m, 6°) |
| Outline | nothing sure after the turn: floor boundary of the whole turn searched in the whole map (`reloc.suche_global`). The shape alone often fits two places; accepted is the one supported by the images (≥ 60 pairs on places within 1.5 m, same relative heading ±15° and same side ±45°, needs no 3D points), another place at most 30 % of that, at most 0.2 m of play along the walls |
| Outline offline 2026-12-24 | 20 s windows of one drive in the map of another: 249 accepted, none > 0.6 m off, median 18 cm; 44 of 168 windows where no single image was enough. Thresholds were chosen on the same drives. Shape alone: up to 4 of 21 wrong. Kitchen turn at 19:18 (not found on the Rider before this was added): found |
| Mode `orten` | web *Position bestimmen*, MCP `modus`: stands, looks, turns on by `ort_schritt_deg` while the image is computed, one turn at most, ends in `idle`. The map is not written meanwhile. Found: pose jumps, map entries made at the wrong place since getting up are removed, start point = where he got up (locked map: unchanged). Not found: pose stays unknown. Cancelled: everything as before |
| Afterwards | `/status` `grid.geortet`; patrol may start from there without standing on the start point (until set-down) |
| Locked map | every `ort_takt_s` an image against the places nearby, half of the deviation is applied. Not on the final straight of `home`, not on the test track |
| Not done | no running correction while the map is still being written (there the redraw works); no automatic search after getting up |
| Limits | only where he has looked in a similar direction before. **Light matters**: midday drive against evening drive ~5 % of single images instead of 45–60 % |
| Offline 2026-12-24 | images of one drive located in another one without prior knowledge, same evening: 125 of 283 surely, median 13–15 cm (including the distortion between both maps), worst 41 cm. Patrol 20261224-180203 with the places of its first 90 s: heading error of the rest median 3.1° → 0.6°, last minute 3.5° → 0.2°, position 32 → 16 cm |
| Simulator | explore 60 s, set down, moved 2.1 m / 169°: found after 11 s (8 images), 0.23 m / 2.3° left |
| Cost on the Pi | main loop: a few comparisons, one grey image (~1 ms) per measurement. Own process (lowest priority): 0.13 s per image on the GPU host; after set-down once ~0.5 s per new place for features and 3D points. Measured 2026-12-24 with 51 places: 1.6 s per image in mode `orten` (alone on the CPU, lying; 3.2–4.7 s in the first successful run before the speed-up), 1.4 s for the running correction. Outline: once 1.1 s; while turning ~1 ms per floor boundary |

### Route and patrol (`xgonav/route.py`, mode `patrol`)

| Item | Value |
|---|---|
| Map lock | set when `explore` ends or `patrol` starts, `POST /map/lock`; locked: observations and the driven path do not change the map, the pose still moves. `explore` refuses a locked map |
| Map id | `map_id` in the npz; a route file with another id is ignored |
| Route file | `<grid.file>.route.json`: points, `loop`, zones, written atomically together with the map |
| Point check | on known floor, outside `inflate_m`, reachable from the start, outside zones; otherwise the route is rejected with a message |
| No-go zones | polygons in map coordinates. Planner and frontier never enter them plus `inflate_m`, `_arc_check` stops an arc that would come within `map.radius_m` 0.18 m (moving away stays allowed). All modes except manual. They drift with the pose: **no replacement for a physical barrier** |
| Dark zones | `GridMap.dark_zones`: rectangles set by fear of the dark during explore (`docs/display-emotions.md`), same effect as no-go zones via `GridMap.all_zones()`, expire after `[dunkel] zone_s`, never saved, not editable; violet in the map image, `dunkelzonen` in the map stats |
| Patrol | points in order without stopping: the path from the current point to the next but one is planned ahead (`planner.plan_danach`, once per point), within `reach_m` 0.25 m he switches to it. `[patrol] pause_s` > 0: stand that long at each point instead (1.5 until 2026-12-24). No way onward, or the last point of a non-loop route: stop there. Stuck: replan, then back up and skip the point; contact, `max_fail` plans without a way or `point_timeout_s` 90 s: skip. No point reached in a lap, or end of a non-loop route: to the start |
| Near enough | stuck within `home.near_m` 0.5 m of a target counts as arrived: the path check clearance can make a free target unreachable |
| Start | only standing and with user confirmation that the Rider is at the start point: the pose jumps to the start, which removes drift. Battery ≥ 40 %. Back at 30 %, set down at 15 % (action 254) |
| Status JSON | `patrol`: `zustand`, `punkt`, `von`, `runde`, `erreicht`, `ausgelassen`, `ende`; `grid`: `gesperrt`, `map_id`, `route`, `zonen` |

### Mapping a room (`--mode explore`, `xgonav/frontier.py`)

| Item | Value |
|---|---|
| Start | one full turn at `explore.scan_w` |
| Speed | `explore.v` 0.60 × `max_v` × tempo (since 2026-11-27, before 0.80: wheels up to 1.07 m/s, then 0.50; RiderPi 0.30 absolute, ≈ 54 cm/s at `vx_limit` 1.8); accelerating and slowing down × `explore.accel_faktor` 0.25 when starting from standstill (until the target speed; = 0.45 m/s², 0.5 until 2026-12-25), while moving additionally × `explore.fahrt_faktor` 1.0 (still 0.45 m/s², since 2026-12-02, driven the same day, good: rocked when speeding up slightly before; full brake of the path check always full); turning on the spot (turn value and heading-target rate) × `explore.dreh_faktor` 0.5, steering while driving unchanged to goals and back to the start (`home.v` 0.30); factors of `robot.max_v` like every speed (since 2026-11-23, before explore could exceed `max_v`). Tight spots × `home.tight_v`, wander at `behavior.cruise_v`. Slows down towards the path end unless the next goal is already planned. RiderPi 2026-11-11: two runs at 0.30, no contact |
| Frontier | reachable free cell next to unknown; groups ≥ `min_cluster_m` 0.4 m. Only when none of those is left: groups close to obstacles (within `home.inflate_m`, e.g. the mouth of a 25 cm gap, 3–5 cells) ≥ `squeeze_cluster_m` 0.15 m with ≥ `min_unknown_m2` 0.05 m² of connected unknown behind. Reachability from the room map only, the local map only shapes the path. Since 2026-11-24 (RiderPi: goal behind a bin only the local map knew): the goal must be visible from its stop point (straight line free in room map and local map, `ziel_sicht`), and the path to it uses known floor only (`weg_bekannt`; otherwise it led through another opening into the unknown and to the spot from behind). The fallback path without the local map must pass every confirmed local-map point by `merk_abstand_m` 0.08 m (= `map.radius_tight_m`; it had planned into a 10 cm slot between a box and a door, where the arc check braked). Cells within that distance of confirmed local-map points do not count as unknown, so a hole in a drawn wall that the local map sees as wall is no frontier (since 2026-11-24, RiderPi: corner of a niche). Cost on the Pi: ≤ 8 lines per goal search in the planner thread, nothing per frame |
| Choice | nearest first: smallest drive time + turn time (bearing to the spot / `turn_dps`; 15 since 2026-11-14 so that straight ahead wins: 90° weigh like 2.1 m of driving, 40 before and in the simulator); unknown area within `gain_radius_m` counts as at most `gain_bonus_s` 3 s less (full from `gain_ref_m2` 2 m²). The goal stays until reached or gone and moves with its group, no switching by score. Until 2026-11-11 area / time: on the RiderPi four trips of 3.5–9.6 m across known floor |
| Near the goal | within `roll_m` 1.0 m: replan every `roll_every_s` 0.4 s, alternating between following the receding frontier and planning the goal after this one (from the goal, without its frontier). On arrival with the frontier in view (± `pass_view_deg` 40°) and that plan ≤ `pass_age_s` 3 s old: drives on without stopping. Every goal change is logged (`Erkunden: ...`) |
| Tight-only goals | compete with the others at `tight_penalty_s` 3 s extra (since 2026-11-15; before and in the simulator, -1: only when no goal with clearance is left, which made him turn around for a goal behind him while a tight spot lay straight ahead); at most `tight_max` 10 per run (3 until 2026-11-15 and in the simulator: holes in drawn walls look like gaps; RiderPi 2026-11-15 left 10 spots behind tight places with 3) |
| Speed | path follower brakes by the `home.end_*` profile before the first local-map obstacle along the path or on the command arc (up to 2.5 m) and before sharp corners (`home.free_slow`), not only by the arc check |
| Arrival | stops `standoff_m` before the frontier, turns towards it, `settle_s`; no new goal within `avoid_r_m` 0.3 m of the spot |
| Driven ground | cells within `driven_free_r_m` of the driven path stay passable for the planner despite occupied specks and `inflate_m`; obstacles the local map sees now still block |
| Contact | command > 0.08 but < 2 cm movement in 2.5 s (normal start-up takes up to 1.8 s): treated as contact, back up and block the goal at once. Wheel slip hides it |
| Stuck | no 5 cm progress or 10° turn in 3 s: replan without the old path; again, or `goal_timeout_s`: back up 0.8 s, block the goal. Stuck within `gap_block_s` 2 s after driving in a tight spot or gap (follower "eng"/"Lücke"): block at once (since 2026-11-23; replanning led through the same gap between chair legs that only the local map knew). Then the confirmed local-map points within `gap_mark_r_m` 0.6 m are entered as occupied in the room map (like `grid.mark_blocking`, own thread). No goal left: `wander_s` reactive driving, at most `max_wander` times, then stop |
| End | nothing reachable, < `min_growth_m2` new floor in `no_growth_s`, `max_s`, or `min_battery`. Then save and drive to the start (`return_home`). Arrived there after a way home of at least `recheck_min_m` 1 m, it searches once more (new floor was seen on the way; at most `recheck_max` 3 times per run, 0 = off) and only then reports the map as done |
| Status JSON | `explore`: `zustand`, `stellen`, `gesperrt`, `befreit`, `ziel`, `ende` |
| Without room map | `explore` drives reactively (`Explore`), as `approach` does while searching |

Measuring: `tools/map_eval.py record` stores simulator observations, `eval` replays them through `GridMap` in seconds, with `--set grid.x=a,b` sweeps and `--rays` (boundary error per distance).

### Simulator quality (`tests/sim_run.py explore`)

Reported per run: `praezision_15cm` (occupied cells within 15 cm of a true wall/box), `abdeckung_10cm` (wall/box points ≤ 2 m from the driven path with an occupied cell within 10 cm), `pose_fehler_m`, `kurs_fehler_deg`.
Also `waende_10cm` (all walls), `boden_bekannt` (true floor known as free), `frei_aussen_m2` (free cells outside the room).

| 2026-11-05 (`--wheels --kanten --fs-thread --dyn --rider`) | Reactive, 90 s, before | Frontier, to „Karte fertig“ |
|---|---|---|
| Occupied cells ≤ 15 cm from truth | 0.46 | 0.95–0.97 |
| Walls ≤ 10 cm | 0.36 | 0.87–0.94 |
| Floor known | 0.67 (after fixes) | 0.89–0.92 |
| Free outside the room | ~9 m² | 0.13–0.37 m² |
| Duration, distance | never finished | 150–250 s, 27–44 m |
| Collisions | 0 of 8 | 0 of 6 (one room, two rooms) |

Largest single cause: distances were computed from the pitch of a later frame (threaded floor model). Boundary error at 0.5–0.75 m, p10/p90: −0.19/+0.17 m before, −0.11/−0.02 m after.
With 8 phantom spots (`--phantoms 8`, two rooms): 0 collisions in 4 runs, 3 complete, 1 ended early and reported an unreached spot.

2026-11-06, `free_range_m` 1.1, driven ground passable, `avoid_r_m` 0.3 (one room, two rooms, with and without 8 phantoms): 12 of 12 to „Karte fertig“, 0 collisions, 142–204 s, 24–36 m, floor known 0.78–0.88, walls 0.77–0.94, occupied precision 0.86–0.94, free outside 0.01–0.07 m².

Tried and dropped 2026-11-06: weak hits beyond `max_range_m` (up to 1.75–2.25 m, +0.1–0.2 per image). RiderPi recordings: obstacles in the map 3–13 s earlier (median), little added. Simulator (18 runs): occupied precision 0.64–0.84, and in the two-room scene 7 of 9 runs saw at most 0.69 of the floor, 5 of them about 0.40; 0 collisions.

## Wall lines (`xgonav/wandlinien.py`, `[linien]`, default off)

Long straight lines from the wall hits, meant as anchors for the pose (user decision 2026-12-02: lines are the truth
for walls, no right-angle assumption, a correction moves only the pose, tolerance ±5 cm, length ≥ 50 cm). Runs in the
room-map thread, per observation, before the observation is entered.

| Stage | Key | What | State |
|---|---|---|---|
| 1 | `enabled` | form lines, draw them in `/map.png`, log residuals; pose and grid untouched | simulator + unit tests, not on the RiderPi |
| 2 | `pose` | track the pose on the lines (point-to-line, no sliding along a wall) | not built |
| 3 | `raster` | grid cells of walls drawn from the lines | not built |

| Step | Rule |
|---|---|
| pieces | hits of one image up to `range_m`, ordered by bearing; split at non-hits, gaps > `gap_m` and at the point of largest deviation (`tol_m`); piece ≥ `seg_min_m`, ≥ `seg_min_pts` rays; no pooling over images |
| match | fixed line with angle ≤ `tor_deg`, offset ≤ `tor_m`, overlap ≥ `overlap_m`, seen from the same side; two lines nearly equally close: piece unused (`mehrdeutig`) |
| candidate → fixed | length ≥ `min_len_m`, `fest_n` sightings from different standpoints (≥ 5 cm or 5° apart) spanning `fest_basis_m`; until then its position is the mean of all counted sightings. A fixed line never moves, it only grows along itself. Before 2026-12-02 (5 sightings, 0.2 m travelled): one line of drive 20261202-171146 was fixed ~4° off, 15 cm after 2 m |
| occupancy | 5 cm bins along the line, set only where wall was seen (doors stay open) |
| clearing | free ray reaching > `durch_m` behind a bin, or the rider driving through: bin removed |
| candidates | dropped after 30 s without sighting, not saved |

- Display: fixed lines magenta, candidates thin violet. `/status` → `grid.linien`: `fest`, `kandidaten`, `laenge_m`,
  `paare`, `mehrdeutig`, `rest_deg` / `rest_cm` (mean, rms of piece vs. line), `ms`, `ms_max`.
- Saved in the map file (`lin_par`, `lin_bel`, `lin_off`, `lin_v`); maps without these keys load with no lines.
- Simulator 2026-12-02 (`explore 60 --scene zwei`): 10 fixed lines, 20 m, residual −0.5° mean / 2.8° rms,
  −0.3 cm / 6 cm; 0.74 ms per observation on the PC (Python). CM4: 7.9 ms per observation in Python (too slow, C++ needed).
- Recorded drive 20261202-171146 (explore, `lens_roll_deg` 0.85), replayed on the PC: 15 fixed lines, 28 m, residual
  +0.7° mean / 4.0° rms, +3.5 cm / 8.5 cm; frontal −1 cm, sideways and oblique +5 cm (pieces closer than the line;
  cause open). Stable against shifting the pose time by ±40 ms (+3.8…+4.4 cm); with the earlier rule the same shift
  changed the mean from +4.8 to +1.4 cm.
- Gate before stage 2: the line angle depends on roll and pitch (camera 0.128 m high: frontal wall at 1 m ≈ 7.8° per
  1° roll error); the mean residual angle on recorded drives decides.

## Pose state (`[reloc] enabled`, default off)

Built 2026-11-11, simulator and unit tests only; not installed on the Rider.

| Item | Behaviour |
|---|---|
| Pose becomes unknown | xgonav start with a loaded map; balancing -> not balancing (set down, fall, rest mode); balancing > `blind_s` (2 s) without fresh wheel data; web "Pose verwerfen". Never on an empty map |
| While unknown | nothing is entered into the map, driven path not recorded, driven ground not cleared; pose keeps integrating (display, hollow triangle). `home`, `patrol`, `explore` refuse to start and end if running. `manual`, `follow`, `approach`, `pet`, `idle` stay allowed |
| Valid again | web "Steht am Startpunkt" (pose jumps to the start point), "Pose stimmt" (shown pose kept), mode `orten` (works without `[reloc]`), patrol start with confirmation, `/map/reset`. Only while balancing: standing up rolls ~24 cm |
| Not done | keep-out zones are checked at the wrong place while the pose is unknown (web shows a note); buttons are not greyed out, xgonav answers 409 |
| Cost on the Pi | two comparisons per control step |

## Map matching (`xgonav/reloc.py`)

Running matching is wired into the app with `[reloc] track = true` (default on since 2026-11-12; RiderPi: off since 2026-11-14): `reloc.Nachfuehrung` runs in the `GridWorker` thread for every observation entered into the room map, never in the image loop. A correction shifts the map pose rigidly (`GridMap.shift_pose`, at most `max_step_m` 0.08 m / `max_step_deg` 3° per match) and the poses of queued observations. Locked map: the map itself is the reference; while mapping: a map state ≥ `ref_age_s` old. Status: `grid.abgleich` (`abgleiche`, `angenommen`, `korrektur_m`, `korrektur_deg`, `haelt`, `zuletzt`, `unsicher`, `ms_max`). The global search (start pose) is still offline only. **Not driven.** Tools (same class): `tools/map_replay.py` (variant `abgleich=1`), `tools/reloc_eval.py`, `tools/map_eval.py reloc` (`docs/testing.md`).

| Part | What |
|---|---|
| Scan | floor boundary points of the last seconds in the robot frame (`ScanPuffer`), same rays as `GridMap.add_freespace`; hits weighted 1 / (1 + (d / 0.8 m)²), samples on the free rays |
| Field | from a map state: closeness to the nearest wall (sigma 0.10 m); hits on known free floor and free samples through walls cost |
| `abgleich_lokal` | window ±0.30 m, ±8° around the odometry pose, one `cv2.matchTemplate` per heading. Corridor (pose slides along one direction): corrects across and heading only |
| `suche_global` | whole map, 3° / 0.10 m, best 8 refined; accepted only if unique |
| "unsure" | too little wall, too little known area, does not fit, slides, ambiguous, peak at the window border |
| While mapping | reference = map state at least 12 s old; nothing is entered while the remaining correction exceeds 0.10 m / 3° |

Measured 2026-11-11 (PC; boundary from FloorNet `floornet_s3.bin`, 8 raw recordings, simulator with drift 3 % distance, 2 % turn, 0.1 °/s):

| Case | Result |
|---|---|
| Simulator, second drive against the finished map of the first | mean pose error 0.56 -> 0.25 m (`raum`), 0.78 -> 0.13 m (`zwei`) |
| Simulator, global search, 15 s pieces of the second drive | 4 right, 0 wrong, 18 unsure of 22 (square rooms: corners look alike); 30 s pieces in `raum`: 7 right, 0 wrong, 5 unsure |
| Real recordings, matching while mapping | cells between double walls 1949 -> 1532 over 8 drives (explore6: 472 -> 286, end pose moved 0.76 m; measured drift of that drive 0.75 m); part of the drop is observations not entered |
| Real recordings, global search, piece cut out | 5 right, 9 wrong, 98 unsure of 112: explore sees most places once, the rest of the map does not know the piece |
| Real recordings, global search, piece kept in the map (upper bound) | 32 right, 4 wrong (all explore6, wheel heading), 76 unsure |
| Time on the PC | field 2 ms, local match 3 ms, global search 42-75 ms; not measured on the Pi |

Known weakness: in front of a single wall the position along the wall is not observable; in a synthetic test the match was accepted there (not flagged as sliding) and pulled the pose up to 0.18 m along the wall until a corner came into view.

Open: two drives through the same room in one map frame (real test of the global search), timing on the Pi, a RiderPi drive with `track`.
