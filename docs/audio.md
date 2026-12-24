# Audio (speaker and microphones)

Sound card `wm8960soundcard` (WM8960 codec, I²S), ALSA device `hw:CARD=wm8960soundcard,DEV=0` (by name, not number; HDMI is off, see [installation.md](installation.md#boot-config-bootfirmwareconfigtxt)), playback and capture. Sounds played by xgonav: [display-emotions.md](display-emotions.md#sounds).
Intercom with the browser (mode manual, 8 kHz mono both ways, `plughw:CARD=wm8960soundcard,DEV=0`): [web-interface.md](web-interface.md#intercom-websocket).

## Microphones

Measured 2026-11-13 on the RiderPi, quiet room.

| Item | Value |
|---|---|
| Count | 2 microphones, stereo (left = `LINPUT1`, right = `RINPUT1`) |
| Record | `arecord -D hw:CARD=wm8960soundcard,DEV=0 -f S16_LE -r 48000 -c 2 out.wav` (works while pipewire/wireplumber run as `aeinstein`) |
| Silence | both channels ≈ −27 dBFS noise at full gain, no zero samples; channels uncorrelated (0.09) |
| Noise spectrum | 50–66 % below 200 Hz (hum / structure-borne), ~28 % above 12 kHz, whine at 15.9 kHz in both channels |
| Own speaker (`freude.wav`, 1.0–1.8 kHz) | +43 dB (×145) over silence on both channels, L/R correlation 0.99, same level |
| Placement | close together: equal level and near-identical signal from the own speaker; direction at best coarse |

## Sound direction (`xgonav/ortung.py`)

Recorded and computed in the kernel by module [`xgo-ortung`](driver.md#xgo-ortung) (on the Rider since 2026-12-24, checked lying down; before: `arecord`, Python thread, C++); `xgonav/ortung.py` switches it, passes `[ortung]` and reads the results. The numpy version there is the reference for the tests and evaluates recordings on the PC.

Time difference left/right from the phase of the cross spectrum (GCC-PHAT, 300–2000 Hz), angle from `asin(c·(τ − tau_offset) / mic_dist_m)`. The microphones are acoustically only ≈ 4 mm apart (τ ≤ ±11 µs, one sample = 21 µs): usable only averaged over ≈ 1 s, i.e. for speech and steady sounds, not for a single clap.

| Item | Value |
|---|---|
| Output | `GET /status` → `ortung.letzter`: `winkel_deg` (0 = centre, > 0 left), `tau_us`, `guete` 0..1, `pegel_db`, `alter_s`; `ortung.verlauf` (last sounds, for the radar card in the web page, [web-interface.md](web-interface.md)); in code `app.ortung.last` (`Schall`) |
| Limits | two microphones: left/right only, front and back are the same (a source at 150° reads as 30°) |
| Active | `[ortung] modes` (`idle`, `pet`), never in sleep mode or during Wi-Fi setup; the microphones are open only then (device opens once: `arecord` by hand fails meanwhile; mode `manual` frees it) |
| Gate | per 1024-sample block (21 ms) one level value (band ≈ 0.7–3.5 kHz) against a tracked noise floor: opens at `on_db = 9`, stays open down to `off_db = 3`, pauses ≤ `hang_blocks` (0.25 s) do not end a sound. A steady sound is followed for ≈ 15 s, then counts as silence (`noise_up`) |
| Estimate | open gate: one FFT per block (both channels as one complex signal), cross spectrum summed over ≤ 47 blocks (1 s), weighted `|S|^-0.8`, tested against 41 delays within ±17 µs, parabola at the peak; sounds < 0.5 s dropped |
| Own sounds | ignored while `aplay` from xgonav runs and `nachhall_s = 0.3` after; xgonav tells the module (`taub 1`) within 50 ms; sounds started elsewhere (web, `rc.local`) are not |
| Cost | one kernel thread, one wake-up per 21 ms block; Python only looks 20×/s (`pet` while listening for voice: also once per block, reads `/proc/xgonav/ton`). CM4 2026-12-24, whole kernel thread including capture: 0.25 % of a core without results (53 µs per block), 0.46 % in `pet` with a steady sound. Before (C++ core, 600 MHz, 2026-11-13): 39 µs per quiet block, 146 µs per FFT block, 211 µs per estimate, plus `arecord` and the pipe. Nothing in the frame loop |
| Tools | `python tools/ortung.py live` on the Rider (xgonav in sleep mode or a mode outside `[ortung] modes`), `tools/ortung.py wav file.wav` for a stereo recording; test tone for a phone: band noise 300–2000 Hz, 1.5 s on / 0.5 s off |

### Calibration 2026-11-13 (balancing, test tone 1 m ahead, turned on the spot in 8 steps)

`τ = 11.2 µs · sin(angle) − 2.2 µs`, residual 0.6 µs (300–2000 Hz, 1 s windows) → `mic_dist_m = 0.0038`, `tau_offset_us = -2.2`. Scatter per estimate: 0.13 s ±6 µs, 0.5 s ±3 µs, 1 s ±1–2 µs, 2 s ±0.7–1.3 µs.

| Source at | −1° | −44° | −97° | −150° | +162° | +119° | +71° | +22° |
|---|---|---|---|---|---|---|---|---|
| expected (front/back folded) | −1° | −44° | −83° | −30° | +18° | +61° | +71° | +22° |
| reported, median of 9–10 | +2° | −56° | −90° | −32° | +21° | +57° | +60° | +23° |

Same code on the recordings **set down** with the TV 2–3 m away (smooth, sloping walls): 90° left +15°, 45° left +16°, ahead +14°, 90° right −24°. Lying down only "right" stands out; use the direction while balancing.

Above 2 kHz the channels are not phase-true: at 3.5–4.5 kHz the phase sits at ≈ ±165° whatever the direction (coherence 0.4–0.7). With the first band (500–5000 Hz, 0.13 s windows) this produced apparent delays of −80…−100 µs for every source; those angles meant nothing.

## Voice samples (`xgonav/stimme.py`, mode `pet`)

The pet learns phrases it hears repeatedly and parrots them back, filtered to sound like a budgie. Not yet tried on the Rider (2026-11-19).

| Item | Value |
|---|---|
| Capture | on the `[ortung]` stream (`Ortung.horcher`), only in `pet` (balancing or lying) while a person is in view or gone ≤ `[pet] parrot_listen_s` (3 s); never during own sounds (+ `nachhall_s`) |
| VAD | ortung level vs. noise floor: opens `vad_on_db` 6, ends after `vad_hang_s` 0.6 s below `vad_off_db` 4 (hang-over; 0.3 s split phrases); `vad_pre_s` 0.3 s pre-roll; 0.3–3 s (cut at `max_s`; 0.6 s lost short phrases like "Komm her") |
| Features | 48 kHz stereo → 16 kHz mono (FIR 7 kHz), 13 MFCC per 10 ms, edges more than `trim_db` 12 dB below the loudest frame trimmed (with 20 dB the noise of pre-roll/hang-over stayed in), mean removed; rejected if < `voiced_min` 0.4 of the frames within `laut_db` 10 dB of the loudest are voiced: flatness 300–3000 Hz < `flat_max` 0.3 **and** pitch 70–400 Hz (autocorrelation from the power spectrum, window-corrected) > `per_min` 0.5. Rider 2026-11-19 (kettle running): speech 0.45–1.0, kettle alone 0.12–0.29, running water 0.0–0.26 (with flatness only and 0.3, water noise got learned) |
| Match | DTW (Sakoe-Chiba 25 %, length ratio ≤ 1.6), cost per step ≤ `match_dist` 8. Labelled recording on the Rider (3 phrases × 5, kettle running, `tools/stimme.py strom`): same phrase 5.1–8.2, different phrases ≥ 8.8, mostly 9.5–12. Windows TTS: same phrase other rate 2–4, other phrases ≥ 14 |
| Learning | no match → candidate (≤ `pool_n` 30); a candidate not confirmed within `kandidat_max_min` 1 min is deleted (thread checks every 5 s); match with a candidate → confirmed (louder take kept), filtered, parroted after `parrot_delay_s` 0.2 s (after the 0.6 s hang-over: ≈ 0.9 s after the end of speech); match with a confirmed one → parroted again, every time. At `max_confirmed` 30 a new confirmation replaces the confirmed sample heard least often (tie: longest not heard), never an uploaded one; all 30 uploaded → nothing is confirmed (`lerne` → `voll`); counts in `bestaetigt/zaehler.json` |
| Upload | card **Samples**: any audio file, the browser decodes it, mixes to mono, resamples to 16 kHz and cuts to `max_s` 3 s (`OfflineAudioContext`), sends WAV int16; `Stimmen.hochladen` queues it as confirmed without the voiced check (gate, budgie filter, features like a learned one), not parroted right away. Option *already edited* (`fertig=1`): 48 kHz, ≤ 8 s, stored unchanged as `NN.wav`, `NN_roh.wav` = downsampled to 16 kHz (list, features). Uploaded samples are fixed (`bestaetigt/fest.json`, user 2026-11-23): never replaced, only ✕ deletes them; any confirmed sample can be fixed or released with 📌 (`POST a=stimme_fest&name=NN&an=0|1` → xgonav `POST /stimme/fest`, `Stimmen.festsetzen`); with a free slot it takes that, else it replaces the learned one heard least often, all fixed → 409 |
| Budgie filter | noise gate first (`gate_db` 12 below the loudest frame, `knee_db` 6, silent edges cut; without it 57–86 % of a sample was kettle noise and sounded like gurgling water), `pitch_st` +12 semitones at the same tempo (WSOLA: stretch ×2 with 30 ms pieces matched by cross-correlation ±10 ms, then play ×2 faster; formants move up too), ×`speed` 1.0 (user: not faster), vibrato 25 Hz ±0.3 ms, high-pass 1 kHz + low-pass 5 kHz, tanh drive 2, peak −3 dB, 10 ms fades; once per confirmation |
| Playback | when talking back (`brabbeln`) a learned sample instead with `parrot_p` 0.5, ≥ `parrot_repeat_s` 30 s apart, least played first (sound `stimme:NN`) |
| Files | `[stimme] dir` (`/opt/xgonav/stimmen`): `kandidaten/<time>.wav` (16 kHz raw), `bestaetigt/NN_roh.wav`, `NN.wav` (48 kHz filtered), `fest.json` (uploaded or protected NN); delete the directory to forget everything |
| Web | card **Samples**: `api.php?a=stimmen` lists the files (disk only, works without xgonav), `a=stimme_wav&name=NN\|<time>&roh=0\|1` serves one WAV for the browser; `POST a=stimme_spielen&name=NN` → xgonav `POST /stimme/spielen` (sound `stimme:NN`, sound location ignores it), `POST a=stimme_loeschen&name=…` → xgonav `POST /stimme/loeschen` (`Stimmen.loeschen`: files + memory + counts; 400 bad name, 404 missing), `POST a=stimme_hochladen&fertig=0|1` (body WAV, ≤ 1000 KB) → xgonav `POST /stimme/hochladen`; list field `fest`. Cost on the Pi only on request (upload: gate + filter + features of ≤ 3 s once, C++ core, web thread) |
| Status | `GET /status` → `ortung.stimme` (`aufnahme`, `bestaetigt`, `kandidaten`, `voll`, `fest`, `segmente`, `verworfen`, `wieder`); pet info `nachgeplappert`, `proben` |
| Cost | per 21 ms block only while capturing: a few comparisons and keeping the block; per utterance C++ core `native/stimmfast.cpp` in thread `stimme` (CM4: 3 s features ≈ 21 ms before the pitch check, DTW ≈ 2 ms per sample); filter once per confirmation (≈ 6 ms per s). numpy fallback equal to rounding (1e-13). Nothing in the frame loop |
| Tools | `python tools/stimme.py sittich in.wav out.wav [--set speed=1.8]`, `vergleich a.wav b.wav …` (distance table), `lernen *.wav` (whole flow in a temp dir), `strom long.wav [--aus dir]` (cut a long 48 kHz stereo recording like on the Rider, distance table; record in mode `manual`: `arecord -D hw:CARD=wm8960soundcard,DEV=0 -f S16_LE -r 48000 -c 2 -d 120 x.wav`) |

## Voice commands (`xgonav/stimme.py`, mode `pet`)

Stage 1 (2026-12-01): speaker-dependent keyword matching against own templates, same features and DTW as the voice samples. Unit tests only, not tried on the Rider; `befehl_dist` is an estimate.

| Item | Value |
|---|---|
| Commands | fixed list `stimme.BEFEHLE`: `komm`, `stopp`, `platz`, `auf`, `heim`, `schlaf`; the spoken word is whatever was trained |
| Training | card **Samples** → *Learn* (`POST a=befehl_anlernen&name=…` → xgonav `POST /befehl/anlernen`, only while sound location runs: modes `[ortung] modes`): the next `befehl_n` 3 utterances that pass the voiced check within `befehl_anlern_s` 30 s become the templates; none → old templates stay. ✕ deletes them (`a=befehl_loeschen`); ▶1…▶n play a template in the browser (`GET a=befehl_wav&name=…&k=…`, read from disk, xgonav not involved) |
| Listening | in `pet` always once templates exist (`Stimmen.befehle_an`, also without a person in view); utterances captured only for commands are never parroted or learned |
| Match | per command the smallest DTW distance over its templates; recognised if ≤ `befehl_dist` 7.0 and the next other command ≥ `befehl_abstand` 1.0 further; recognised utterances do not go into parroting. Pet takes it within `BEFEHL_ALTER_S` 3 s |
| Actions (`PetBrain._befehl`) | `komm`: person in view → task `kommen` (same budget/floor checks), none → search like being called (`_hear_call`); `stopp`: end task, stand; `platz`: set down (state `ab` → `nap`), stays down until `auf`; `auf`: only from its own lying (`nap`/`lugen`/`warnen`, i.e. after `platz` or a faint) and only if the nap checks pass (nobody moved or lifted it, IMU/wheels/state known, battery); never after a fall or being set down from outside; `heim`: to the start like after a search (needs start image); `schlaf`: from any state, yawn, then after `SCHLAF_GAEHN_S` 2.5 s set down + sleep mode via `App._pet_ruhe` like an exhausted battery, but treated as a user sleep mode: the charge watchdog never wakes it, only the user (web/MCP). Not possible → `doubt`. For `BEFEHL_TAUB_S` 3 s after a command sound reports are ignored (otherwise it turns towards the speaker) |
| Files | `[stimme] dir`/`befehle/<command>_<k>.wav` (16 kHz raw) |
| Web | `GET /befehle` (templates per command, training state, last attempt with distance and runner-up); pet info `befehle`, `befehl`, `platz`; status `ortung.stimme.befehle` |
| Cost | in `pet` the VAD runs on every block (a few comparisons, as while parroting); per utterance features + DTW against ≤ 5 × 3 templates in thread `stimme` (CM4 ≈ 2 ms each, ~30 ms total). Nothing in the frame loop |

## Tone of voice (`stimme.tonfall`, mode `pet`)

Since 2026-12-03. Unit tests with synthetic tones only (C++ equal to numpy on kimmy); never heard on the Rider, all thresholds estimated.

| Item | Value |
|---|---|
| When | mode `pet`, `[stimme] ton`: the recorder listens all the time (also without a person in view and without command templates); one extra FFT pass per finished utterance in the thread `stimme` |
| Core | `st_kontur` (`stimmfast.cpp`, ABI 6) / `_PyKern.kontur`: per 10 ms frame pitch (autocorrelation, lag 40..228 = 400..70 Hz, shortest lag reaching 90 % of the maximum, 0 = unvoiced or quiet), energy, strongest spectral line from 312 Hz, its share of the energy in ±3 bins |
| Whistle | share ≥ `pfiff_anteil` 0.6 between `pfiff_lo` 900 and `pfiff_hi` 4000 Hz for ≥ `pfiff_s` 0.5 s, wandering ≤ `pfiff_st` 3 semitones → like the command „komm“ |
| Praise | median pitch ≥ `lob_hz` 260 Hz, 10th–90th percentile ≥ `lob_st` 5 semitones, ≥ `lob_s` 0.6 s → `cute`, trill, wiggle, trust + `[pet] lob_trust` 0.02 |
| Scolding | median ≤ `tadel_hz` 170 Hz, ≤ `tadel_s` 0.8 s, ≥ `tadel_laut` 1.8 × the usual loudness (running mean of utterance RMS) → `shy`, whimper, ducks 1.5 s, trust − `tadel_trust` 0.02 |
| Melody | up to 12 semitone values relative to the median, kept by pet for the tone echo (`PetBrain.melodie`) |
| Limits | pitch above 400 Hz is not measured (children, squealing); a pure tone gives the autocorrelation subharmonics, so frames with a dominant line do not count as voice; after a recognised voice command pet ignores the tone for 3 s |
| Status | `GET /status` → `stimme.ton` (last: `art`, `dauer`, `hz`, `laut`), `stimme.toene`; `pet.gelobt`, `getadelt`, `pfiffe` |

## Babble (`xgonav/babbel.py`, mode `pet`)

Since 2026-12-03. Unit tests only, never heard on the Rider.

| Item | Value |
|---|---|
| What | the sound `brabbeln` (joining in, person sitting on the floor) is generated per utterance instead of played from `pet_brabbeln_*.wav`; all other sounds stay files |
| Synthesis | additive: harmonics of the pitch up to 5 kHz (≤ 16), weighted by two formant resonances per vowel (a e i o u, 35 % diphthongs), 22.05 kHz mono; syllable 0.11–0.20 s × tempo, last one 1.4× longer, onset from 6 % below, vibrato |
| Mood (`babbel.stimmung_von`, from the inner life) | fright > 0.4 `angst` (400 Hz, fast, vibrato 6 % at 9 Hz), energy < 0.5 `muede` (235 Hz, 1.8× slower, falling), mood < 0.4 `traurig` (255 Hz, slow, falling 7 semitones), joy > 0.4 or mood > 0.8 `froh` (430 Hz, fast, rising), else `neutral` (340 Hz), 30 % of those as `frage` (last syllable rises 6 semitones) |
| Tone echo | joining in within `[pet] echo_s` 8 s after an utterance with a measured melody (`[stimme] ton`): the syllables follow its contour (±9 semitones), syllable count from its length (2..6); `[pet] tonfall_echo` |
| Playback | thread `babbel` in `emotion.Emotions`: synthesis, file `[emotion] babbel_datei` (`/dev/shm`, RAM), `aplay`; `klingt()` is true meanwhile (sound direction and voice recorder look away); a second request while one is being generated is dropped. `babbel_datei = ""`: files as before |
| Eyes | `sprich S HZ` to the eye generator: the eyes pulse at the syllable rate |
| Cost on the Pi | per utterance one synthesis outside the control step: PC ~7 ms including the file, CM4 not measured (estimated 30–60 ms); numpy only, no C++ part |
| Not built | a permanently open ALSA output (PET-IDEEN B6): it must not hold the device (intercom uses `plughw:`); first check on the Rider whether the default device mixes |

## Mixer state (as found, not changed)

| Control | Value |
|---|---|
| `Capture` | 63/63 (+30 dB), on, both channels |
| `Left/Right Boost Mixer L/RINPUT1` | on |
| `Left Input Mixer Boost` | on |
| `Left Input Boost Mixer LINPUT1` | 3/3 (+29 dB) |
| `ADC PCM` | 195/255 (0 dB) |

Read with `amixer -c wm8960soundcard sget <control>`; note the values before changing any of them.

Speaker (changed 2026-11-21, user listening test):

| Control | Was | Now | Why |
|---|---|---|---|
| `Speaker AC Volume` / `Speaker DC Volume` (class-D boost, 0–5) | 4 / 4 | 0 / 0 | boost 4 distorted speech badly at any level (also quiet); tones/emotions hid it. Boost 1 better, only boost 0 was really intelligible |
| `Speaker Playback Volume` | 104 at runtime (109 in the state file) | 112 | 108 compensated the −4.4 dB of the lower boost, voice was still too quiet: +4 dB (emotions too) |

Boot: `/usr/bin/wm8960-soundcard` links `/var/lib/alsa/asound.state` → `/etc/wm8960-soundcard/wm8960_asound.state` and runs `alsactl restore`, so the values live in that file (backup `….bak-boost-20261121-2303`). `alsactl store` would replace the link with a plain file, which the next boot deletes. `alsactl restore` also sets `Capture` to the file's 39; at runtime it is 63 (set at boot outside this repo, probably wireplumber) — set it back with `amixer -c 0 cset name='Capture Volume' 63,63`.
