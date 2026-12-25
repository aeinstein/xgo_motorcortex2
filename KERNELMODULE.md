# Kernelmodule: Bestand und Arbeitsplan

Stand 2026-12-24. Ziel (Nutzer): Standardaufgaben, die heute in Python laufen, in den Kernel verlagern, als einzeln
ladbare und einzeln wartbare Module. `xgo-drv` wird nicht weiter zerlegt. Technik je Modul: `docs/driver.md`.

## Schritte

| Schritt | Modul | Stand | Commit |
|---|---|---|---|
| 1 | `xgonav-proc` (Augen) | am Rider, Kaltstart geprüft | `de5900b` |
| 2 | `xgo-buttons` | am Rider, Tasten und Kaltstart geprüft | `20c4257` |
| 3a | `xgo-leds`, `xgo_write` | am Rider, Farben und Kaltstart geprüft | `4167021` |
| 3b | `xgo-akku`, `xgo_read` | am Rider, liegend geprüft | `1164392` |
| 3c | `xgo-bluetooth`, `xgo_tunnel_empfang` | am Rider, liegend geprüft | `752bdb9` |
| 4 | `xgo-ortung`: Aufnahme und Schallrichtung statt `arecord`, Python-Thread und C++ | am Rider seit 2026-12-24, liegend geprüft (0,25–0,46 % eines Kerns) | |

## Offene Prüfungen

- [ ] Kaltstart: `lsmod | grep xgo` zeigt auch `xgo_akku` und `xgo_bluetooth`
- [ ] Tunnel mit einem echten Handy (`RiderKerk`, Characteristic `…4503`, `1 wlan status` + Zeilenumbruch)
- [ ] `xgo-ortung` am Rider: Richtung mit Testton balancierend, eigene Töne ausblenden, Sprachbefehle, Kaltstart
- [ ] Herunterfahren bei leerem Akku (`xgo-akku`) nie erlebt

## 1. Kernelmodule (`kernel_module/`)

Pfade ohne führendes `/proc` liegen unter `/proc/XGORider/`.

| Modul | Funktion | Einträge |
|---|---|---|
| `xgo-buttons` | Tasten, A+B = herunterfahren | `buttons` |
| `xgo-leds` | Farben, Effekte, Helligkeit | `leds/0..3`, `led_effekt`, `settings/led_brightness` |
| `xgo-akku` | Prozent, Spannung, Herunterfahren bei leerem Akku | `battery`, `akku`, `settings/low_batt_level`, `settings/shutdown_on_low_batt` |
| `xgo-bluetooth` | Tunnel zum Handy, IP an den ESP32 | `ble`, `ble_stats`, `settings/ip_dev` |
| `xgonav-proc` | Augenbefehle an den Display-Daemon | `/proc/xgonav/augen` |
| `xgo-ortung` | Mikrofone aufnehmen, Schallrichtung rechnen, Ton an xgonav weiterreichen | `/proc/xgonav/ortung`, `/proc/xgonav/ton` |
| `xgo-drv` (Kern) | serielle Verbindung zum ESP32, Schnittstelle für die Module (`xgo-api.h`), dazu die nächste Tabelle | |

Noch in `xgo-drv`:

| Thema | Einträge |
|---|---|
| IMU und Räder | `imu`, `imu_log`, `yaw`, `wheels`, `wheels_log`, `settings/imu_hz`, `settings/imu_stream_hz` |
| Klopfen, Hochheben, gemessene Körperhöhe | `koerper`, `koerper_log`, `body_height`, `lift` |
| Fahren und Haltung | `speed_x`, `speed_z`, `vel`, `vel_limits`, `height`, `roll`, `roll_balance`, `action`, `settings/motion_timeout_ms` |
| Zustand, Kalibrierung, Diagnose | `state`, `settings/calibration`, `settings/pitch_calibration`, `serial_stats`, `raw_reg`, `settings/verbose`, `settings/sleep_ms_on_loop` |
| „Pi ist aus“ an den ESP32 (Aktion 235) | ohne Eintrag |

## 2. C++ im Userspace (`xgonav/native/`), aufgerufen aus Python

| Datei | Funktion |
|---|---|
| `camfast` | Kamera direkt über libcamera, schaltet die Verstärkung um |
| `linsefast` | Bild entzerren |
| `egofast` | Eigenbewegung aus dem Bild |
| `floornet` | Bodennetz |
| `freifast` | Freiraum aus den Zeilen des Bodennetzes: Rand, Glätten, Roll, Sektoren |
| `trackfast` | Erkennungen den Spuren des Trackers zuordnen |
| `gridfast` | Beobachtungen in die Raumkarte eintragen |
| `navfast` | Wegplanung, Erkundungsziele, Merkkarte, Bahnprüfung, Wandabstand, Zielpunkt des Wegfolgers |
| `jpegfast` | JPEG im Hardware-Kodierer |
| `stimmfast` | Stimmproben und Sprachbefehle vergleichen |
| `sehfast` | Objekterkennung (YOLO), Gesichter finden, ausrichten, Merkmale, mit den angelernten vergleichen (ncnn); am Rider seit 2026-12-24 |

## 3. C im Userspace

| Programm | Funktion |
|---|---|
| `st7789_server` (`st7789/`) | Display und Augengenerator |
| `xgo-ble` (`deploy/xgo-ble/`) | wertet Bluetooth-Anfragen aus (WLAN, Befehle an xgonav) |

## 4. Python (`xgonav/`)

| Bereich | Dateien |
|---|---|
| Ablauf | `app`, `config`, `affinity` |
| Verhalten und Sicherheit | `behaviors`, `pet`, `innen`, `gedaechtnis`, `dunkel` |
| Ansteuerung | `robot`, `fahrrahmen` |
| Lage und Weg | `imu`, `wheels`, `odomfusion`, `geometry` |
| Sehen | `tracker`*, `detector`*, `gesicht`* |
| Karte | `gridmap`*, `route`, `reloc`, `startbild`, `wandlinien`, `wiedersehen` |
| Ton und Ausdruck | `ortung` (schaltet und liest `xgo-ortung`), `stimme`*, `babbel`, `emotion`, `augen`, `lcd` |
| Dienste | `web`, `wlan`, `rawrec` |
| steuern vor allem C++ (Abschnitt 2) | `camera`, `egomotion`, `floornet`, `freespace`, `planner`, `frontier`, `localmap`, `jpeg`, `fastlib`, `navfast`, `sehfast` |

\* teils in C++. Nur für den PC: `sim`.

## 5. Sonstiges

| Sprache | Funktion |
|---|---|
| PHP (`web/`) | Weboberfläche, Live-Daten, Gegensprechen, MCP-Server |
| Shell (`deploy/`, `tools/`) | WLAN (`xgo-wlan`, `xgo-roam`), Ruhemodus (`xgo-ruhe`), Töne und Emotionen (`emotion.sh`) |

## Bleibt außerhalb des Kernels

Bildverarbeitung, Karte, Planung, Verhalten, Auswerten von Bluetooth-Texten: brauchen Gleitkommarechnung, große
Bibliotheken oder andere Programme, und ein Fehler dort würde den ganzen Pi mitreißen statt nur einen Dienst.
