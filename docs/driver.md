# Kernel driver `xgo-drv`

| Item | Value |
|---|---|
| Source | `kernel_module/`, `constants.h` |
| Base | [aeinstein/xgo_motorcortex](https://github.com/aeinstein/xgo_motorcortex) `c3c888c` + patches 0001, 0002, 0004 + wheel/raw_reg extensions + stream |
| UART | `/dev/ttyAMA0`, 115200 8N1, to ESP32 |
| Tested on | RiderPi CM4, kernel 6.6.74+rpt-rpi-v8, firmware R-1.1.3 and R-1.1.6 |

```
make -C kernel_module && sudo make -C kernel_module install
sudo modprobe -r xgo-buttons xgo-leds xgo-akku xgo-bluetooth xgo-drv; sudo modprobe -a xgo-buttons xgo-leds xgo-akku xgo-bluetooth   # loads xgo-drv too
cat /proc/XGORider/serial_stats; cat /proc/XGORider/imu
```

## Patches

| Patch | Change |
|---|---|
| 0001 | memory bugs in proc handlers fixed; `settings/motion_timeout_ms` (kernel watchdog, default 0 = off) |
| 0002 | synchronous reads (`completion` instead of `msleep(200)`); IMU thread → `imu`, `imu_log`, `serial_stats`; UART raw mode in `rc.local` |
| 0003 | `settings/force_yaw` (pulsed heading hold): **removed 2026-11-17**, was never tested on the Rider. xgonav writes `force_yaw = 0` only if an old driver still has the entry |
| 0004 | `roll` = roll angle in degrees (reg 0x36); old function (roll balance, 0x61) → `roll_balance` |
| later | wheel encoders (combined register 0x0d) → `wheels`, `wheels_log`; `raw_reg` diagnostics; `calibration` sends bytes 0/1 (was ASCII, inverted); `pitch_calibration` |
| stream | IMU/wheel stream of firmware patch 02-pi-interface (2026-11-08): `settings/imu_stream_hz`, frames type 0x14 → `imu_log`/`wheels_log` with the firmware's sample time; polling only as fallback |
| 2026-11-17 | read paths for firmware without register 0x0d removed (IMU modes 0/1/2, old wheel register, `settings/wheel_hz`); `yaw` from the stream; `force_yaw` removed; dead code removed (`xgo-lcd.c`, `xgo-lcd.h`). **Not installed on the Rider** |
| 2026-11-25 | drive frame of firmware patch 08-velocity: `vel`, `vel_limits` (text ↔ bytes in `xgo-vel.h`, shared with the driver test); installed on the Rider 2026-11-25, `vel_limits` with 7 fields (14 bytes) |

## IMU / wheel read path (auto-detected at load)

| Path | Register | Content | Firmware |
|---|---|---|---|
| Stream | type 0x14 (see below) | roll, pitch, yaw + wheel ticks with the firmware's sample time | R-1.1.6 + firmware patch 02-pi-interface |
| Polling (only without stream) | 0x0d | roll, pitch, yaw (float) + left/right ticks (int32) + t_ms (uint32), 24 B, at `imu_hz` | R-1.1.6 + firmware patch 02-pi-interface |

- Detection of 0x0d at load compares against fresh single-register reads (roll/pitch within 2°, yaw within 10°).
- Firmware without 0x0d: IMU and wheels only via the stream, warning in the kernel log. The older read paths (single registers 0x62–0x64, 12-byte block from 0x62, 0x65, old wheel register) were removed 2026-11-17.
- `serial_stats`: `imu_block` = 3 (0x0d can be polled) or 0; `wheels` = wheel ticks available (0x0d or stream seen).
- Timestamp: CLOCK_MONOTONIC, end of reply minus transfer time ((n + 8) × 10 bits at 115200). Firmware patch 02-pi-interface: a 0x0d reply comes from a snapshot renewed every 10 ms, so the value can be up to 10 ms older than this.

## IMU/wheel stream (firmware patch 02-pi-interface)

| Item | Value |
|---|---|
| Enable | `settings/imu_stream_hz` > 0: the IMU thread writes register 0x11 = rate every second (firmware stops after 5 s without a byte from the Pi and after an ESP restart); 0 writes 0 once |
| Frame | `55 00 22 14 11` + 26 B + checksum `00 AA`: seq u16, t_us u32 (`micros()` right after the IMU read), roll/pitch/yaw float, ticks wheel 11/21 s32 (little endian); firmware with caps bit5 (2026-11-27): `55 00 24 14 11` + 28 B, + body height u16 = (leg A + B)/2 in height-byte scale × 100 (12800 = byte 128), 0xFFFF = unknown (lying). Driver accepts both |
| Rates | firmware: 0..250 Hz, divider of its IMU read (~333 Hz on the RiderPi), intervals at 100 Hz 9–12 ms |
| Time | offset = receive time − 34 B transfer (2.95 ms) − t_us; minimum taken immediately when lower, window minimum every ~2 s (follows ESP clock drift); t_us unwrapped (71 min overflow), ESP restart resets the offset |
| Logs | each frame → one `imu_log` and one `wheels_log` sample (`fw_ms` = t_us / 1000); 28 B frames also the newest `body_height`; 33 B frames (caps bit6) also one `koerper_log` sample. Accepted payload lengths: 26, 28, 33 (`MAX_DATA_LEN` 40 since 2026-12-03, before that 33 B frames were dropped by the parser) |
| Polling | skipped while the stream is active: last frame younger than max(200 ms, 2.5 send intervals) (fixed 200 ms until 2026-11-17); otherwise 0x0d (firmware without stream, stream lost). Emulator, `--wheels --combo --stream=5`, 20 s: 11 polled samples between 100 stream frames (start-up before the first frame only), 17–18 before |
| Heading | `/proc/XGORider/yaw` is set from every frame (whole degrees, truncated like register 0x68, only while balancing); register 0x68 is polled only without stream (saves ~5 requests/s) |
| Stats | `serial_stats`: `stream`, `stream_gaps` (seq gaps = frames dropped by the firmware), `stream_hz`, `stream_active`, `stream_offset_us` |
| Userspace | xgonav `[imu] stream_hz` writes the setting at start; `imu_log` format unchanged |

## `/proc/XGORider`

| File | Mode | Format / range | Register |
|---|---|---|---|
| `speed_x` | w | u8 0..255, 128 = stop; arms motion watchdog | 0x30 |
| `speed_z` | w | u8 0..255, 128 = stop; arms watchdog | 0x32 |
| `vel` | rw | write one drive frame (firmware patch 08-velocity): `V A J W ALPHA JW` = mm/s, mm/s² (≥ 0), mm/s³, °/s (one decimal), °/s², °/s³ (0 = no limit), or `acc A J W ALPHA JW` = acceleration mode (A signed, up to ±v_max); arms the motion watchdog (it writes 128 to 0x30/0x32, which also ends the frame path). Read = firmware state, fresh from the ESP32: `active accel_mode watchdog_fired limits_set v w v_max w_max timeout_ms` (e.g. `1 0 0 1 250 -12.3 500 90.0 300`); old firmware: `Fehler <n>`. Without `vel_limits` the firmware drops every frame | 0x1a |
| `vel_limits` | rw | write `V_MAX W_MAX TIMEOUT_MS UNIT_UM KI_E4 IMAX_CENTI KV_E4` → 14 bytes (firmware patch 08-velocity): v_max in firmware speed units, °/s with one decimal, firmware watchdog ms (0 = off), µm/s per firmware unit, integral gain × 10000, its limit in 0.01° (both 0 = console value), pitch feed-forward per unit of measured speed × 10000 (0 = off); xgonav writes it at start and every 2 s. Read = last written text | 0x1b |
| `height` | rw | u8 0..255 (web UI min 43); read: last written value, empty until first write; not reset when the firmware stands up at 128 | 0x35 |
| `roll` | rw | int −20..20 °, mapped linearly to 0..255; read: last written value, empty until first write | 0x36 |
| `roll_balance` | w | 0/1 | 0x61 |
| `action` | w | u8; R-1.1.6+patch: 1..6 actions, 233/234 Pi up / shutting down, 235 Pi off (sent by the driver, see below), 237 restart the ESP32 (firmware patch 05-actions, refused while balancing), 253 stand up from lying, 254 disarm/emergency stop, 255 arm, 0 = no action | 0x3e |
| `leds/0`..`leds/3` | w | `#RRGGBB`; own module [`xgo-leds`](#xgo-leds) | 0x69..0x6c |
| `battery` | r | %; own module [`xgo-akku`](#xgo-akku) | 0x01 |
| `state` | r | firmware state: 1 = balancing, 254 = lying (set down by action 254, LEDs orange), 0 = fallen (tilt, LEDs red; with firmware patch 05-actions stays until a command, also upright), 253 = ready (disarmed, starts when upright), 250 = low battery, 251 = actuator fault, 252 = other fault; names in `robot.FW_ZUSTAND` | |
| `yaw` | r | integer degrees, only updated while balancing; from the stream, without stream from register 0x68 every `sleep_ms_on_loop` | |
| `buttons` | r | bit mask, 1 = pressed: A = 1 (GPIO 17), B = 2 (22), C = 4 (23), D = 8 (24); own module [`xgo-buttons`](#xgo-buttons), interrupt instead of polling. **A+B held 200 ms = `orderly_poweroff`**. C+D held 3 s = Wi-Fi setup ([wifi-setup.md](wifi-setup.md)). D short and alone = petting in mode `pet` (`[pet] kraul_taste`) | |
| `imu` | r | `seq t_ns roll pitch yaw` (millidegrees), newest sample | |
| `imu_log` | r | last 128 samples, oldest first | |
| `wheels` | r | `seq t_ns ticks_left ticks_right fw_ms` (fw_ms only with 0x0d) | |
| `wheels_log` | r | last 64 samples | |
| `body_height` | r | `t_ns height` of the newest stream sample: actual body height (leg A + B)/2 incl. curve lean, height-byte scale × 100; empty without height in the stream (old firmware), while lying or when the stream stopped. xgonav uses only this once it has seen a value (`ProcRobot.height_mm`) | 0x11 |
| `koerper` | r | `seq t_ns knock_n knock_strength lift flags peak` of the newest stream sample (33 B frames, caps bit6; since 2026-12-03, driver deployed, firmware 9b15400a flashed): knock counter, strength of the last knock (0.01 g), lift guard (bit7 active, bit0–6 trips mod 128), flags (bit0 knock detector armed, bit1 LED effect running), peak of \| \|a\| − rest mean \| since the previous frame (0.01 g). Empty with older firmware or a stopped stream | 0x11 |
| `koerper_log` | r | last 256 such samples, oldest first (2.5 s at 100 Hz; recording for the knock thresholds) | 0x11 |
| `akku` | r | module `xgo-akku`: `mV adc_raw percent valid`, read from the ESP32 on every read (caps bit7); empty with older firmware | 0x1d |
| `led_effekt` | w | module `xgo-leds`: `effect r g b period repeats mask` (7 numbers 0..255; effect 0 off, 1 pulse, 2 glow, 3 chase, 4 flash; period in 10 ms; repeats 0 = until effect 0; mask bit0–3, 0 = all); contract in `ARBEITSPLAN.md` | 0x13 |
| `serial_stats` | r | `frames bad timeouts unsolicited imu_seq imu_hz imu_block wheels wheel_seq stream stream_gaps stream_hz stream_active stream_offset_us` (one per line; `tunnel_*` and `pi_ip` moved to `ble_stats`) | |
| `raw_reg` | rw, root | write `"0x0b 16"` (addr, len), read `"0x0b 16: 00 11 .."`; read-only diagnostics | any |
| `lift` | r | lift-guard log of firmware patch 03-diagnostics, read from the ESP32 on every open, format as `raw_reg` (`"0x19 32: .."`, layout `firmware/README.md`); old firmware: `Fehler <n>`. xgonav reads it once after a fall (`robot.lift_text`) | 0x19 |
| `ble_stats` | r | module `xgo-bluetooth`: `tunnel_rx tunnel_drop tunnel_tx pi_ip` (one per line): records from the ESP32, dropped (ring full), frames sent, last reported address | |
| `ble` | rw, root | own module [`xgo-bluetooth`](#xgo-bluetooth); BLE tunnel of firmware patch 01-ble ([ble.md](ble.md)). Blocking read (no `poll`) = one record: byte 0 kind (0 data, 1 BLE connected, 2 disconnected) + ≤ 23 bytes, buffer ≥ 24 bytes; returns 0 when the module unloads. Write = bytes to the BLE client, sent in 23-byte chunks every 4 ms. Reader: `xgo-ble` | 0x17, frames type 0x15 |

### `/proc/XGORider/settings`

| File | Default | Range / effect |
|---|---|---|
| `motion_timeout_ms` | 0 (off) | 0..60000; no `speed_x`/`speed_z` write for this long → stop |
| `imu_hz` | 50 | 0..200, 0 = off; polling rate of 0x0d, used only without stream |
| `imu_stream_hz` | 0 | 0..250; > 0 = firmware stream (02-pi-interface), polling only as fallback |
| `led_brightness` | −1 (never written) | module `xgo-leds`; 0..255: global LED multiplier n/256 of firmware patch 06-leds (reg 0x12; firmware default 32). Sent once on write; the firmware forgets it on an ESP restart, the file then still shows the last written value. Older firmware ignores it |
| `ip_dev` | `wlan0` | module `xgo-bluetooth`; network interface (name ≤ 15 characters) whose first IPv4 is reported to the ESP32 for BLE (firmware patch 01-ble, reg 0x18): every 3 s and at once after a write here; `0.0.0.0` without address. Older firmware ignores it |
| `low_batt_level` | 8 | module `xgo-akku`; 0..100 %, 0 = never |
| `shutdown_on_low_batt` | 1 | module `xgo-akku`; battery < level → `orderly_poweroff` |
| `sleep_ms_on_loop` | 200 | main loop sleep (state; yaw polling only without stream) |
| `verbose` | 0 | bitmask: 1 serial, 4 proc, 8 main |
| `calibration` | — | write 1 = start leg calibration (motors limp), 0 = **save** zero points to flash |
| `pitch_calibration` | — | write 1: firmware balances in place, stores pitch trim (reg 0x09); Rider must balance |

## Pi off signal (action 235)

| When | Sent by | Value |
|---|---|---|
| module load | driver (`send_pi_on`) | 233: clears 234/235 |
| shutdown starts (systemd stops units) | `xgo-shutdown-led.service` | 234: LEDs blue |
| last moment: reboot notifier, priority `INT_MIN` | driver (`xgo_reboot_notify` → `send_pi_off`) | 235 on poweroff, halt **and** reboot |

- Notifier runs in `kernel_shutdown_prepare()` before `device_shutdown()`: userspace gone, filesystems unmounted, UART still up. Driver waits 20 ms for the 9 bytes to leave.
- After 235 the send queue refuses all writes (`-ESHUTDOWN`); read requests still pass. 235 is always the last write.
- Firmware (patch 06-leds): sets down like 254 (wheels off, legs limp), IMU stream off, LEDs blink blue 3× then off. Cleared by 233, arm/stand-up (255/253), ESP restart. Accepted at low battery.
- No signal on `emergency_restart` (SysRq b), panic, power loss. Kernel log of the notifier is not in the journal (already unmounted): check on the ESP32 USB console (`pi off: stop, imu stream off, leds`).
- Pi cost: none at runtime.

## UART raw mode (required)

`deploy/rc.local`:
```
stty -F /dev/ttyAMA0 115200 cs8 -cstopb -parenb -brkint -imaxbel -opost -onlcr -isig -icanon -iexten \
  -echo -echoe -echok -echoctl -echoke -ixon -ixoff -icrnl -inlcr -igncr -istrip min 0 time 1
```
- Without `-ixon -icrnl`: a random 0x13 (XOFF) byte in an ESP32 reply stops the transmitter; all serial traffic hangs (fast IMU polling: after ~1 s).
- Live fix without reload: `termios.tcflow(fd, TCOON)` + `tcsetattr(..., TCSANOW, ...)` from Python; `stty` itself hangs (waits for output drain).

## ESP32 protocol assumptions

- Replies carry the requested address.
- Writes are not acknowledged.
- Internal update rate of firmware attitude values unknown.
- `serial_stats` counts timeouts and unsolicited frames.

## Userspace test

```
driver-test/run.sh kernel_module [seconds=6] [imu_hz=50] [--wheels --combo] [--stream[=HZ] | --stream-off] [--tunnel] [--faults]
```
Always checked (`PIOFFTEST`): 233 is the first action, 235 the last write while other threads keep writing, writes after it return `-ESHUTDOWN`.
`--tunnel` (firmware patch 01-ble): the emulator sends data through the BLE tunnel (frames type 0x15), the harness echoes it via register 0x17; checked complete and in order next to polling and stream (2026-11-20 with `--stream --faults`: 892 bytes in 45 records, none dropped).
Compiles the real `xgo-serial.c` and IMU code against `kshim.h`, runs it against `esp32_emu.py`. Without `--wheels --combo` the emulator has no 0x0d and the driver does not poll IMU/wheels (stream only).
Result (polling 0x0d): 49 Hz at target 50, pitch error 0.06° median, parser recovers from drops, noise bytes, bad checksums.
Stream (emulator with its own ESP clock, 40 ppm, 0–8 ms send delay): 100 Hz without gaps, timestamp error −0.25 ms median (polling 0x0d: −1.3 ms), 0 unsolicited; with `--faults` gaps counted, polling only for the other registers; `--stream-off` falls back to polling.

## `xgo-buttons`

Separate module (`kernel_module/xgo-buttons/`) since 2026-12-23, before that part of `xgo-drv` (polled every `sleep_ms_on_loop`). Installed on the Rider 2026-12-23 (kernel 6.6.74), A, B, C, D pressed one by one: right bits, two interrupts per press; A+B shut the Pi down cleanly; loaded by `rc.local` after the restart.

| Item | Value |
|---|---|
| Entry | `/proc/XGORider/buttons`, same path and format as before |
| Depends on | `xgo-drv`, only for the directory (`kernel_module/xgo-api.h`); `modprobe xgo-buttons` loads both, `xgo-drv` alone cannot be unloaded while it is in use |
| GPIO | chip `pinctrl-bcm2711`, lines 17, 22, 23, 24, active low, claimed by the module |
| Read | interrupt on both edges, 20 ms debounce; nothing runs without a press, also fast in sleep mode (before: 1 s) |
| Power off | exactly A+B for `aus_ms` (module parameter, default 200, `/sys/module/xgo_buttons/parameters/aus_ms`) |

## `xgo-leds`

Separate module (`kernel_module/xgo-leds/`) since 2026-12-23, before that part of `xgo-drv`. Installed on the Rider since 2026-12-23; checked lying: effect start, stop and repeats via the stream flag, brightness and colours accepted, invalid input rejected. Colours and LED positions confirmed by the user while balancing, loaded by a cold start (lying after 254, amber hides the user colours).

| Item | Value |
|---|---|
| Entries | `/proc/XGORider/leds/0..3`, `led_effekt`, `settings/led_brightness`; same paths and formats as before |
| Depends on | `xgo-drv`: directories and `xgo_write()` |
| Errors | a write after the Pi started to power off returns `ESHUTDOWN` (before: silently dropped) |
| Reload | `led_brightness` reads −1 again until the next write; the LEDs keep their state |
| Without it | xgonav drives as before, no LED effects or brightness |
| Test | `tests/test_xgo_leds.py`: text → bytes (`leds-text.h`) in userspace (Linux, gcc) |

## `xgo-akku`

Separate module (`kernel_module/xgo-akku/`) since 2026-12-23, before that part of `xgo-drv`. On the Rider since 2026-12-24 (loaded, values and settings checked while lying; power-off and cold start not tested).

| Item | Value |
|---|---|
| Entries | `/proc/XGORider/battery`, `akku`, `settings/low_batt_level`, `settings/shutdown_on_low_batt`; same paths and formats as before |
| Depends on | `xgo-drv`: directories and `xgo_read()` |
| Read | `battery` every 2 s, also in sleep mode (before: every 10th main loop round, 2 s awake, 10 s in sleep mode); deferrable timer, does not wake an idle core. `akku` on every open |
| Pi cost | awake as before; sleep mode one 1-byte request per 2 s instead of per 10 s |
| **Without it** | **no power-off at low battery**, no `battery` (xgonav: battery unknown, `pet` does not drive off or stand up by itself) |
| Reload | level and switch return to 8 / 1, `battery` reads 100 until the first answer |
| Test | `tests/test_xgo_akku.py`: reply → text, level, power-off decision (`akku-text.h`) in userspace (Linux, gcc) |

## `xgo-bluetooth`

Separate module (`kernel_module/xgo-bluetooth/`) since 2026-12-24, before that part of `xgo-drv`. On the Rider since 2026-12-24; checked lying: address read back from the ESP32 (`wlan0`, `lo`, missing interface), invalid names rejected, module unloaded and reloaded with `xgo-ble` running. Tunnel with a real BLE client and cold start not tested. Pi side of the BLE service running on the ESP32 ([ble.md](ble.md)); does not use the Bluetooth chip of the Pi. Named differently from the service `xgo-ble`, which reads `/proc/XGORider/ble`.

| Item | Value |
|---|---|
| Entries | `/proc/XGORider/ble`, `settings/ip_dev`: same paths and formats as before; new `ble_stats` (lines `tunnel_*`, `pi_ip`, before in `serial_stats`) |
| Depends on | `xgo-drv`: directories, `xgo_write()`, `xgo_tunnel_empfang()` |
| Changed | address change reaches the ESP32 within 3 s (before: next main loop round, 0.2–1 s); no `poll` on `ble` (nobody used it; a waiter could outlive the module); a write after the Pi started to power off returns `ESHUTDOWN` |
| Pi cost | one 12-byte frame every 3 s as before; address lookup every 3 s instead of every 200 ms |
| Reload | `xgo-ble` may keep running: its read returns 0, it reopens every 2 s; `ip_dev` returns to `wlan0` |
| Without it | no Wi-Fi setup or xgonav commands over BLE, BLE shows IP `0.0.0.0`; `CMD` and `CON` work (firmware only); tunnel frames count as `unsolicited` |
| Test | `tests/test_xgo_bluetooth.py`: record ring, chunking (`tunnel.h`) in userspace (Linux, gcc); `driver-test/run.sh … --tunnel` |

## `xgo-ortung`

Sound direction in the kernel (`kernel_module/xgo-ortung/`, on the Rider since 2026-12-24; checked lying down: recording, second `an` refused, off after `kill -9`, unload while `ton` is being read, no lost blocks; **not checked**: direction while balancing, own sounds (`taub`), voice commands, cold start). Method, limits, calibration: [audio.md](audio.md#sound-direction-xgonavortungpy).

| Item | Value |
|---|---|
| `/proc/xgonav/ortung` read | line 1: state as `name value` pairs (`an fehler bloecke meldungen schwach pegel ruhe taub ton verloren ueberlauf`); then the last 12 results, oldest first: `nr t_ns angle_mdeg delay_ns quality_permille level_cdB blocks duration_ms` (`t_ns` CLOCK_MONOTONIC, angle > 0 left) |
| `/proc/xgonav/ortung` write | one command per line: `an [CARD]` (default `wm8960soundcard`), `aus`, `taub 0\|1` (own sound playing), `NAME NUMBER` (settings, `ort_wert` in `ortung-kern.h`) |
| Microphone off | when the file that wrote `an` is closed, so also after a crash of xgonav; `echo an > …` therefore switches it off again at once |
| `/proc/xgonav/ton` | audio for voice commands and parroting: one record per read (32 bytes `t_ns level floor deaf` as u64, then 1024 stereo samples s16), one reader, 32 records buffered; returns 0 when recording is off |
| Access | root and group `audio` (module parameter `gid`, default 29): this is the microphone |
| Unload | `rmmod xgo-ortung`; `modprobe -r` also removes `xgonav-proc` if nothing else uses it |
| Depends on | `xgonav-proc` (directory, `xgonav-api.h`), `snd-pcm`; not on `xgo-drv` |
| Arithmetic | integers only (`ortung-kern.h`): FFT 32 bit, sums 64 bit. Tables from `tools/ortung_tabellen.py` (block, rate, band, search range, beta fixed at build time) |
| Test | `tests/test_xgo_ortung.py`: same code in userspace against numpy, same sounds: delay ±0.01 µs, angle ±0.3°, same number of results; full scale and digital silence without overflow (UBSan) |
| Without it | no hearing in `pet`, no voice commands, no sound radar (`ortung.fehler` in `/status`); driving unaffected |

## Interface for the modules (`xgo-api.h`)

`xgo-drv` is the core: serial link to the ESP32 and the directories. Topics move out one by one (buttons, LEDs, battery, Bluetooth so far); IMU/wheels and drive are still inside.

| Symbol | Meaning |
|---|---|
| `xgo_proc_dir`, `xgo_proc_settings` | `/proc/XGORider`, `/proc/XGORider/settings` |
| `xgo_write(reg, data, len)` | write an ESP32 register; may sleep, not acknowledged; 0 or negative error |
| `xgo_read(reg, data, len, timeout_ms)` | read exactly len bytes; sleeps until the reply, one request at a time; 0 or negative error (`-ETIMEDOUT`: no reply, unknown register), data then unchanged |
| `xgo_tunnel_empfang(f)` | receiver for BLE tunnel frames, called in the serial reader thread (short, never `xgo_read`); one at a time (`-EBUSY`), NULL = off, afterwards f no longer runs |

## `xgonav-proc`: `/proc/xgonav`

Separate module (`kernel_module/xgonav-proc/`), independent of `xgo-drv`: no hardware, no computing, only passes data between xgonav, services and web UI. One source file per topic. Installed on the Rider 2026-12-22 (kernel 6.6.74), checked lying: expression from the web user, daemon restart keeps the state, reload while the daemon runs. Loaded by `rc.local` after a power cycle of the Pi 2026-12-23, daemon reading.

```
make -C kernel_module/xgonav-proc && sudo make -C kernel_module/xgonav-proc install && sudo modprobe xgonav-proc
cat /proc/xgonav/augen; echo "ausdruck like" > /proc/xgonav/augen
```

| File | Mode | Content |
|---|---|---|
| `augen` | rw 0666 | write: eye commands ([display-emotions.md](display-emotions.md#eye-generator-in-the-display-daemon)); a line ≥ 128 bytes, control or non-ASCII characters or > 1024 bytes → `EINVAL`, nothing taken. Read: `# leser 0\|1 verworfen N`, then the stored state as command lines |
| `augen_strom` | r 0400 | display daemon only, one reader (`EBUSY`): blocking byte stream, first the state, then every command |

- State (last line per command kept): `an`/`aus`, `farbe`, `rate`, `atmen`, `lid`, `nah`, `gross`, `blick`, `akku`, `brille`; `aus` drops `blick`, `nah`, `lid`, `gross`. A new state command belongs in `augen_halt_name` (`augen-zustand.h`), others need no module change.
- Everything else is an event: dropped and counted (`verworfen`) without a reader.
- Ring 4096 bytes; on overflow it restarts with the full state, only events get lost.
- Loaded by `rc.local` before the display daemon. Reload works live: the daemon reopens within 2 s, xgonav on its next change.
- `augen-zustand.h` has no kernel calls; `tests/test_xgonav_proc.py` tests it in userspace (Linux, gcc).
