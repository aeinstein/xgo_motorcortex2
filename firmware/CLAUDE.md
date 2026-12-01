# CLAUDE.md – firmware/

Details, Register und Holzwege: `README.md`.

## Zweck

`firmware/` baut die ESP32-Firmware R-1.1.6 aus der Referenz `LuwuDynamics/xgorider2_rl` plus 8 Themen-Patches in `firmware/patches/`. Am RiderPi läuft die Env `rider2-firmware`.

## Befehle

```bash
firmware/build.sh [rider2-firmware]   # bauen (PlatformIO, flasht NICHT) -> firmware/out/app0.bin, reproduzierbar
firmware/tests/run.sh [filter]        # Host-Tests (g++, nach build.sh); am PC kein g++: auf kimmy (~/fwtest)
```

## Regeln

- Firmware nie selbst flashen.
- Nur app0 (`0x10000`), niemals `0x310000–0x32ffff` (Beinnullpunkte, BLE-Name, Pitch-Trim) oder spiffs.
- Kein Vollbackup (`read-flash`) vor dem Flashen: der Nutzer hat rund 30 Sicherungen.
- Am echten Rider: Bewegungen nur mit Zustimmung und Beobachtung durch den Nutzer, Körperhöhe nie unter Minimum + 10 mm.
- Ein Thema = ein Patch. Änderungen gehen in den passenden Patch (im Build-Klon ändern, Patch neu erzeugen), kein neuer Patch je Fix. Jeder Patch muss für sich auf die vorigen bauen. Verworfenes kommt als eine Zeile unter „Holzwege“ in `README.md`, kein Verlauf in den Patches oder Kommentaren.

## Patches

| Patch | Inhalt | Register / Aktionen |
|---|---|---|
| 01-ble | eigener BLE-Dienst `RiderKerk`, Tunnel zum Pi, Konsole an den Kanal der Zeile | 0x17 schreiben, 0x18 |
| 02-pi-interface | Lage + Räder in einem Schnappschuss, IMU-/Radstrom mit Körperhöhe (28 Byte, seit 2026-11-27) | 0x0d, 0x11 |
| 03-diagnostics | Reglergrößen, IMU-Rohsummen, Hebeschutz-Protokoll | 0x0e, 0x15, 0x19 |
| 04-attitude | Lagefusion als Richtungsvektor, alle Kreisel-Nullpunkte, Startkalibrierung nur im Stillstand, Ausgleich 2,05° | |
| 05-actions | Not-Aus, Aufstehen, Neustart, Aktionstabelle, Akku-Warnung hebt sich auf, kein Selbststart nach Sturz | 254, 253, 237 |
| 06-leds | Helligkeit, Lauflicht beim Kalibrieren, LEDs Sache des Clients, Blau beim Herunterfahren, Pi aus (absetzen, IMU-Strom aus, blinken, dann dunkel) | 0x12, 234/233, 235 |
| 07-balance | Positionshalten beim Drehen, Roll-Trimm, Roll halten, Fahr-Integral, Einlegen in Kurven (aus, Schräglage vor Höhe) | 232/231 |
| 08-velocity | Fahrrahmen in mm/s und °/s, Sollwertgenerator, Krümmungsbetrieb, Kursziel, absolutes Kursziel (bit5, 5 Byte; geflasht 2026-11-26, nicht gefahren), Geschwindigkeits- und Drehratenregler, Kleinfahrt (Halten mit wanderndem Haltepunkt unter 20 E, Ausblenden nach Radtempo, Kursziel ohne Sprung), Mindestzeit 0,3 s je Tempowechsel, Auslauf 0,2 s vor dem Zieltempo (a fällt linear auf 0) | 0x1a, 0x1b |

## Stand am Rider

Geflasht 2026-12-01 die Serie 01–08 mit Auslauf 0,2 s vor dem Zieltempo (SHA 9fdfe3be…; gefahren 2026-12-01 (auslauf1, gegen brems1): Anfahren auf 54 E Soll-Nick fällt am Ende in ~0,3 s statt ~0,15 s, ohne Unterschwingen (min 0,05° statt −1,85°), Räder ohne Überschießen (41 statt 56,5 E, danach 33–37 E statt 44 E); Stopp aus 54 E ohne Rückrollen (Räder min −1 statt −22 E, Soll-Nick danach +1,3 statt +3,9°), Spitze −10° unverändert; Stopp aus 27 E unverändert), davor 2026-11-30 die Serie 01–08 mit Mindestzeit 0,3 s je Tempowechsel (SHA e706255e…; gefahren 2026-11-30 (brems1): Stopp aus 27 E Nick −4,4..+1,6° statt −14..+7°, Räder −10..39 E statt −81..70 E, aus 56 E −8,5..+2,7°), davor 2026-11-30 Kleinfahrt bis 20 E, Ausblenden nach Radtempo (SHA 2ccf7431…; gefahren 2026-11-30 (kriech2): 10 E → 10,5 ± 2,3 E, 14 E → 14,0 ± 3,4 E ohne Stillstand, 11 E aus dem Stand fährt sofort an; 4 E schwellt noch mit ~2 Hz, 32 % der Zeit Stillstand, ohne Ruck), davor 2026-11-30 Kleinfahrt bis 10 E (SHA ecf9ab07…; kriech1: 11 E stand ~3 s, dann Überschwingen auf 20 E), davor 2026-11-28 die Serie 01–08 mit Aktion 235 „Pi aus“ (SHA 542b8a4e…; `!shutdown pi` an USB: Stopp 253 → 254 gesehen, Strom kommt bei laufendem Pi nach ≤ 1 s zurück, weil der Treiber die Rate jede Sekunde neu schreibt; Blinken nicht gesehen; `!shutdown off` „shutdown leds off“; echtes Herunterfahren nicht geprüft), davor 2026-11-27 die Serie 01–08 mit Beinweg bis zur Servogrenze (SHA 5a80b9ea…; Höhentest 128→255 ohne Abbruch, body_height bei 255 24974, Roll ±0,2°), davor 2026-11-27 mit Körperhöhe im IMU-Strom, Schräglage vor Höhe ohne Winkel- und Ratengrenze, Balance mit echter Beinhöhe (SHA 8cb3eebb…, Höhentest: 255 Abbruch), davor 2026-11-27 mit Führungsgröße und geglätteter Vorsteuerung gegen den Anfahrruck (SHA fb87ffe4…; Handfahrt vom Nutzer: „war gut“, ohne Aufzeichnung; Strecke mit Halt nicht nachgemessen), davor 2026-11-27 mit Einlegen per Vorsteuerung aufs Beinziel und kLeanTau 0,08 s (SHA 33376e06…), davor 2026-11-26 mit absolutem Kursziel (0x1a bit5, 0x1b 18 Byte, caps 0x17; SHA c7a97230…), davor 2026-11-25 mit Krümmungsbetrieb, Kursziel und Tempo-Regler P 0,11 + 0,04 im ±40-Band (kp 0,15) + Vorsteuerung −kf·v_soll + Integral ab Rampenende (Band 40, ki 0,06) und Kurs-PID hält während des Kursziels, mit Integral beim Halten im Stand, Strecke mit Halt, Nachlauf 0,25 s × v_ist (SHA 33c685ea…, Stufen 1–3 aus ARBEITSPLAN.md Punkt 5), davor ede94cd8… (Nachlauf als Integral: vorwärts 5–6 cm zu früh, rückwärts 9 cm zu weit, runde9), davor 81cb3335… (ohne Strecke), davor 3c9f6fc0… (Halten ohne Integral: 1,4–2,2° Rest), davor 5abeb9a6… (Kursziel 2–4 % kurz), davor ec493c66… (kp 0,11, ki 0,1: vorwärts langsames Pendeln), davor 2a3c9422… (Integral 0,6 s nach der Rampe, ki 0,05, Band 20: vorwärts 0,62–0,78 ×), davor f287c1a9… (kp 0,3 im ±20-Band: steht auf, schwingt beim Fahren mit 2,5 Hz), davor 4aabe9f6… (gefährlich beim Aufstehen: kp 0,3 auf den ganzen Fehler, Sturz 2026-11-25), davor 2a7f213d… (nur Krümmung), davor 12556176… (Commit e93e525, Tempo nur über Soll − Ist: kv raus, kp 0,3, ki 0,15, i_max 8° in der Firmware, ki/i_max/kv aus 0x1b ignoriert); Rückfallstand `out/app0_0035neu.bin` (0001–0035, SHA ef2a2894…). Tempo-Regelung, Krümmungsbetrieb und Kursziel **noch nicht gefahren**. Diese Werte vorher im RAM per `!velctl` (USB, DTR/RTS aus) gefahren: +46 Spitze 1,09 ×, +69 0,98–1,04 ×, −46 sauber; −69 1,00 ×. Kursziel trifft im Generator, IMU-Kurs blieb mit 5abeb9a6 2–4 % kurz (Original-Logik gab den Kurs im Stand auf); mit 3c9f6fc0 1,4–2,2° kurz (P unter der Reibungsschwelle); 81cb3335 gefahren (runde8, 2 s Kursziel-Nachlauf): IMU-Kurs 2 s nach der Ankunft 88,6/−88,9/179,9/−179,0° bei Soll ±90/±180, kein Aufschaukeln. Stufen 0–2 gefahren; 3 (Strecke mit Halt, bit3, 15 Byte, caps bit2, Lese-Flag bit7) mit ede94cd8 gefahren (Halt zu früh/zu spät), mit 33c685ea geflasht, noch nicht gefahren; 4 (Strom 0x16) offen. Byte-Vertrag: Kopfkommentar `velocity_cmd.h` + ARBEITSPLAN.md Punkt 5, Änderungen an beiden Stellen und an die xgonav-Sitzung melden; Prüfvektoren `tests/vectors/*.csv` neu schreiben (`XGO_VECTORS=1 firmware/tests/run.sh velocity_cmd` auf kimmy). Einlegen in Kurven (232) 2026-11-26 gefahren mit 33c685ea/c7a97230 (Fahrt 201922): Vorzeichen stimmt, Roll ~700 ms hinter dem Soll; mit Vorsteuerung aufs Beinziel und kLeanTau 0,08 statt 0,25 s geflasht 2026-11-27 (SHA 33376e06…), nicht gefahren. Anfahrruck (Handfahrt 20261127-080241: Soll-Nick sprang mit a ohne Ruck um ~10°, fiel am Rampenende weg, Räder krochen nach): Führungsgröße v_ref höchstens 40 Einheiten vor den Rädern und Vorsteuerung atan(a/g) mit 0,08 s geglättet, Byte-Vertrag unverändert, SHA fb87ffe4…, geflasht 2026-11-27, von Hand gefahren („war gut“, keine Daten); Nachlauf kDistCoastS mit dem neuen Regler nicht nachgemessen. Einlegen ohne feste 6°-Grenze (Fahrt 20261127-084257: nötig ~15°, gekappt auf 6°), Schräglage vor Höhe (Bein am Anschlag -> Höhe rückt zur Mitte, Grenze nur Mechanik 24,7°, Nutzer 2026-11-27), ohne Ratenbegrenzung (nur Tiefpass 0,08 s), Balance und Nick-Ausgleich mit der echten Beinhöhe (A + B) / 2: geflasht mit 8cb3eebb… (2026-11-27), nicht gefahren. Höhentest 2026-11-27 (Fahrt 100426): 128..245 und 128..55 gut, 255 Abbruch (Reglerausgang ungültig): mit Nullpunkt B 934 läuft servo_b über 1023; behoben in 07 (Beinweg je Bein bis zur Servogrenze, auch beim Einlegen), geflasht 2026-11-27, SHA 5a80b9ea…, Höhe 255 gefahren ohne Abbruch. `/proc/XGORider/height` ist nur der im Treiber gemerkte Sollwert; seit SHA 8cb3eebb… (geflasht 2026-11-27; Treiber 55aa962 legt sie in /proc/XGORider/body_height) meldet der IMU-Strom die gestellte Beinhöhe (A + B) / 2 (Byte × 100, 0xFFFF liegend, caps bit5).

## Schnittstelle zum Pi

- Treiber `xgo-drv` liest Lage und Räder aus dem Strom (0x11) oder, ohne Strom, aus 0x0d; `/proc/XGORider/wheels` (1024 Ticks/Umdrehung, Rad 11 = links), `/proc/XGORider/lift` (0x19), Fahrrahmen über `vel`/`vel_limits` (0x1a/0x1b).
- BLE: Der Treiber meldet die IPv4 von `wlan0` alle 3 s auf 0x18 und reicht den Tunnel als `/proc/XGORider/ble` (nur root) an `xgo-ble` weiter (`docs/ble.md`). Aktion 254 über BLE direkt geschrieben hält xgonav nicht an: vorher `nav POST /stop` über den Tunnel.
- `api.php` schreibt `action` direkt nach `/proc`; wer 254 schreibt, ohne vorher `POST /stop` zu rufen, lässt ihn nach einer Ohnmacht (Modus `pet`) wieder aufspringen.
- Körperhöhe: Nach jedem Aufstehen nimmt die Firmware ihre Mittelstellung 128 (≈ 90 mm), `/proc` zeigt dann noch den alten Wert (`robot.FW_HEIGHT_STANDUP_U8`); gefahren wird nur u8 55..200.
