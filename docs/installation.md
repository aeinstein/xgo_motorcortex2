# Installation

Target: Raspberry Pi OS Bookworm 64-bit on the RiderPi CM4. Run from the repo root.

## One step

```
sudo ./deploy/install-all.sh [--no-driver] [--no-display] [--no-web]
```

| Step | Action |
|---|---|
| Driver | builds `kernel_module/` as the calling user, installs `xgo-drv`, `xgo-buttons`, `xgo-leds`, `xgo-akku`, `xgo-bluetooth`, `xgonav-proc` and `xgo-ortung`; needs `/lib/modules/$(uname -r)/build` (`linux-headers-$(uname -r)`) |
| Display | builds `st7789/project/riderpi`, installs `/usr/bin/st7789_server`; warns if `st7789_display.service` is enabled |
| rc.local | installs `/etc/rc.local` and `rc-local.service` |
| xgonav | runs `deploy/install.sh` |
| Web | `apt-get install nginx php8.2-fpm php8.2-cli`, php-fpm pool, nginx site, `www-data` → group `video`, sudoers rule, restarts php-fpm and nginx, installs and starts `xgonav-live.service` (`tools/live.php`) and `xgonav-sprech.service` (`tools/sprech.php`) |

Behaviour:
- Files in `/etc` that differ are backed up as `*.bak-<timestamp>`.
- The nginx site is enabled only if certificate and key exist (`/etc/xgonav/tls/fullchain.crt`, `privkey.key`; copied once from the old `rc_server/riderpi` folder if only that exists). Then `sites-enabled/default` is removed and legacy `stunnel4`, `rc-control` are disabled if still present.
- Does **not** start xgonav, does **not** reload the driver. Both take effect after reboot / manual start.

## Kernel

| Item | Value |
|---|---|
| Version | stays on `6.6.74+rpt-rpi-v8` |
| Pin | `sudo cp deploy/apt-pin-kernel /etc/apt/preferences.d/xgonav-kernel` (blocks the `linux-*-rpi-*` meta packages and 6.12) |
| Why | on 6.12.115 `wm8960-soundcard` (DKMS) does not build, which aborts the kernel setup; `xgo-drv` is neither built nor tested there |
| After `apt upgrade` | check imports as the service user: `sudo -u aeinstein /opt/xgonav/venv/bin/python -c "import picamera2"` (the service also uses `~/.local`, root does not) |

## Boot config (`/boot/firmware/config.txt`)

HDMI is off (2026-11-25): headless, display on SPI. With HDMI audio the ALSA card order changed between boots (`hw:0,0` became HDMI, sound direction failed).

| Line | Value |
|---|---|
| `dtoverlay=vc4-kms-v3d`, `max_framebuffers=2` | commented out (no DRM, no `vc4-hdmi` cards; camera, ISP and HW-JPEG do not need it) |
| `display_auto_detect` | `0` |
| `dtparam=audio` | `off` (`snd_bcm2835`) |
| Check after reboot | `cat /proc/asound/cards` → only `wm8960soundcard` |

Pi Bluetooth is off (2026-12-03): the BCM43455 shares its 2.4 GHz antenna between WLAN and Bluetooth. In one boot the WLAN firmware loaded before the Bluetooth patch; WLAN then needed 3 association attempts and stayed at 5.5–11 Mbit/s, ping 0.2–2.9 s at −51 dBm until reboot (other boots: patch first, 54 Mbit/s, ~25 ms). BLE of the Rider runs on the ESP32 (`docs/ble.md`), the Pi Bluetooth is not used.

| Line / unit | Value |
|---|---|
| `dtoverlay=miniuart-bt` | replaced by `dtoverlay=disable-bt` (`ttyAMA0` to the ESP32 unchanged) |
| `knrbt=off` | removed (typo, had no effect) |
| `bluetooth.service`, `hciuart.service` | `systemctl disable --now` |
| Check after reboot | `hciconfig` → no `hci0`; `iw dev wlan0 link` → bitrate ≥ 24 Mbit/s |

## Manual steps

```
sudo make -C kernel_module && sudo make -C kernel_module install
make -C st7789/project/riderpi && sudo cp st7789/project/riderpi/st7789_server /usr/bin/
sudo cp deploy/rc.local /etc/rc.local && sudo cp deploy/rc-local.service /etc/systemd/system/
sudo ./deploy/install.sh
sudo apt-get install -y nginx php8.2-fpm php8.2-cli
sudo cp deploy/php-fpm-xgonav.conf /etc/php/8.2/fpm/pool.d/xgonav.conf    # listen.owner = nginx user
sudo cp deploy/nginx-xgonav.conf /etc/nginx/sites-available/xgonav
sudo ln -s ../sites-available/xgonav /etc/nginx/sites-enabled/
sudo rm /etc/nginx/sites-enabled/default
sudo usermod -aG video www-data
sudo install -m 0440 deploy/sudoers-xgonav-poweroff /etc/sudoers.d/xgonav-poweroff && sudo visudo -c
sudo install -m 0755 deploy/xgo-ruhe /usr/local/sbin/xgo-ruhe
sudo install -m 0644 deploy/nm-wifi-powersave.conf /etc/NetworkManager/conf.d/xgonav-wifi-powersave.conf && sudo systemctl reload NetworkManager
sudo install -m 0440 deploy/sudoers-xgonav-ruhe /etc/sudoers.d/xgonav-ruhe && sudo visudo -c
sudo install -m 0755 deploy/xgo-wlan /usr/local/sbin/xgo-wlan
sudo install -m 0440 deploy/sudoers-xgonav-wlan /etc/sudoers.d/xgonav-wlan && sudo visudo -c
sudo nginx -t && sudo systemctl restart php8.2-fpm nginx
sudo cp deploy/xgonav-live.service /etc/systemd/system/ && sudo systemctl daemon-reload && sudo systemctl enable --now xgonav-live
sudo cp deploy/xgonav-sprech.service /etc/systemd/system/ && sudo systemctl daemon-reload && sudo systemctl enable --now xgonav-sprech
```

Reload driver without reboot (set UART flags first, see [driver.md](driver.md)):
```
sudo modprobe -r xgo-buttons xgo-leds xgo-akku xgo-bluetooth xgo-drv; sudo modprobe -a xgo-buttons xgo-leds xgo-akku xgo-bluetooth
cat /proc/XGORider/serial_stats
```

Update order from a state before 2026-11-17: xgonav first, then the driver. The old xgonav writes `settings/force_yaw` (removed from the driver) without checking and does not start otherwise. Remove the dropped keys from `/opt/xgonav/config.toml` ([configuration.md](configuration.md), Removed 2026-11-17).

## `deploy/install.sh`

| Item | Value |
|---|---|
| apt packages | `python3-opencv python3-numpy python3-picamera2 python3-venv`; for the C++ core `g++ make pkg-config libopencv-dev libcamera-dev` |
| venv | `/opt/xgonav/venv`, `--system-site-packages`, `onnxruntime>=1.16` |
| Copied | `xgonav/`, `tools/`, `web/` → `/opt/xgonav/`; `models/*.onnx`, `models/*_ncnn/` (no overwrite) |
| C++ core | `make -C /opt/xgonav/xgonav/native` → `libxgofast.so` (failure → Python ego-motion, warning) |
| Object and face recognition | `tools/build_ncnn.sh` (ncnn 20261020, static, → `/opt/ncnn`; once, ~10 min on the CM4), then `make -C /opt/xgonav/xgonav/native seh` → `libxgoseh.so` (failure → YOLO via onnxruntime, no faces) |
| Camera library | `make -C /opt/xgonav/xgonav/native cam` → `libxgocam.so` (libcamera directly; failure → picamera2). No stable libcamera ABI: rebuild after `apt upgrade` |
| Config | `deploy/config.example.toml` → `/opt/xgonav/config.toml` only if missing |
| Sounds | `tools/sounds.py /opt/xgonav/sounds` |
| User | `$SUDO_USER` (default `pi`) owns `/opt/xgonav`, added to group `video` |
| Unit | `/etc/systemd/system/xgonav.service` (not enabled) |

## systemd unit `xgonav.service`

| Key | Value |
|---|---|
| ExecStart | `/opt/xgonav/venv/bin/python -m xgonav --config /opt/xgonav/config.toml` |
| User / Group | install user / `video` |
| Requires | `rc-local.service` |
| Restart | `on-failure`, 3 s |
| MemoryMax | 1200M |
| Nice | -5 |

```
sudo systemctl enable --now xgonav
```

## Web permissions (`www-data`)

| Need | Grant |
|---|---|
| Emotions → `/tmp/lcd0` | group `video` |
| Shutdown | `/etc/sudoers.d/xgonav-poweroff`: `www-data ALL=(root) NOPASSWD: /usr/bin/systemctl poweroff` |
| Sleep mode | `/usr/local/sbin/xgo-ruhe` (governor, Wi-Fi power save), `/etc/sudoers.d/xgonav-ruhe`: `www-data` may run only `xgo-ruhe on` / `xgo-ruhe off` |
| Wi-Fi setup | `/usr/local/sbin/xgo-wlan` (NetworkManager), `/etc/sudoers.d/xgonav-wlan`: `www-data` and `aeinstein` (xgonav) may run `connect`/`status`/`scan`; the hotspot is opened only by `xgo-wlan-auto.service` (root) ([wifi-setup.md](wifi-setup.md)) |
| LEDs, actions, height, roll | `/proc/XGORider/*` is mode 0666 |

## nginx (`deploy/nginx-xgonav.conf`)

| Location | Target |
|---|---|
| `:80` | redirect to https |
| `/` | `/opt/xgonav/web/` (PHP via php-fpm, `geschichte/` static) |
| `/xgonav/…` | rewritten internally to `/…` (old links) |
| `/ws`, `/frame`, `/map.png` | proxied to xgonav `127.0.0.1:8088` |
| `/live` | WebSocket, proxied to `xgonav-live` `127.0.0.1:8089` |
| `/sprech` | WebSocket, proxied to `xgonav-sprech` `127.0.0.1:8090` (intercom, mode manual) |

## YOLO model (PC/GPU server only, not on the Pi)

```
./tools/export_model.sh [yolo11n] [256]    # -> models/yolo11n_256_ncnn/ + models/yolo11n_256.onnx (opset 12)
scp -r models/yolo11n_256_ncnn models/yolo11n_256.onnx root@<rider>:/opt/xgonav/models/
```

`VENV=<dir>` reuses an existing venv with ultralytics; on Windows/Git Bash set `PYTHON=python`.
Missing `model` → `fallback_model`; both missing → detector disabled (warning in log).

## Before driving

- Body height ≥ minimum + 10 mm (web UI: u8 ≥ 43).
