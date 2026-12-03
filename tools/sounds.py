"""Geräusche für xgonav erzeugen (WAV, 22050 Hz, mono, 16 bit):
  freude.wav – freudig: drei aufsteigende, hüpfende Zwitscher-Töne (Person erkannt)
  trauer.wav – traurig: zwei fallende "Wah"-Töne mit Vibrato, der zweite lang (Person verloren)
  pet_<Ereignis>_<n>.wav – Modus pet (xgonav/pet.py), je Ereignis drei Tonhöhen

  python tools/sounds.py [ZIELVERZEICHNIS]      # Standard: sounds/
Nur numpy und die Standardbibliothek, läuft auch auf dem Rider.
"""
from __future__ import annotations

import os
import sys
import wave

import numpy as np

RATE = 22050


def _env(n: int, attack: float = 0.01, release: float = 0.08) -> np.ndarray:
    """Hüllkurve: weich ein- und ausblenden (kein Knacken)."""
    t = np.arange(n) / RATE
    dur = n / RATE
    e = np.ones(n)
    a = t < attack
    e[a] = t[a] / attack
    r = t > dur - release
    e[r] = np.clip((dur - t[r]) / release, 0.0, 1.0)
    return e


def _tone(f0: float, f1: float, dur: float, vib_hz: float = 0.0, vib_depth: float = 0.0,
          harm: float = 0.25) -> np.ndarray:
    """Ton mit Frequenzverlauf f0 -> f1 (exponentiell), optional Vibrato, etwas Oberton."""
    n = int(dur * RATE)
    t = np.arange(n) / RATE
    f = f0 * (f1 / f0) ** (t / dur)
    if vib_hz:
        f = f * (1.0 + vib_depth * np.sin(2 * np.pi * vib_hz * t))
    ph = 2 * np.pi * np.cumsum(f) / RATE
    y = np.sin(ph) + harm * np.sin(2 * ph) + 0.5 * harm * np.sin(3 * ph)
    return y * _env(n)


def _silence(dur: float) -> np.ndarray:
    return np.zeros(int(dur * RATE))


def freude() -> np.ndarray:
    # C6 -> E6 -> G6, jeweils kurz nach oben gezogen ("hüpfend"), letzter Ton etwas länger
    parts = []
    for f, d in ((1047, 0.09), (1319, 0.09), (1568, 0.18)):
        parts += [_tone(f, f * 1.12, d, harm=0.2), _silence(0.035)]
    return np.concatenate(parts)


def trauer() -> np.ndarray:
    # zwei fallende "Wah": G4 -> E4, dann E4 -> B3 lang mit langsamem Vibrato
    return np.concatenate([
        _tone(392, 330, 0.28, vib_hz=5.0, vib_depth=0.01, harm=0.35),
        _silence(0.06),
        _tone(330, 247, 0.75, vib_hz=5.5, vib_depth=0.02, harm=0.35),
    ])


# ---- Modus pet: je Ereignis Varianten (Faktor k auf die Tonhöhe), damit es nicht mechanisch klingt
def traellern(k: float) -> np.ndarray:
    parts = []
    for f, d in ((1319, 0.07), (1568, 0.07), (1319, 0.07), (1760, 0.20)):
        parts += [_tone(f * k, f * k * 1.06, d, vib_hz=18.0, vib_depth=0.015, harm=0.2), _silence(0.02)]
    return np.concatenate(parts)


def quiek(k: float) -> np.ndarray:
    return np.concatenate([_tone(1400 * k, 3200 * k, 0.09, harm=0.3), _tone(3200 * k, 2500 * k, 0.11, vib_hz=30.0,
                                                                            vib_depth=0.03, harm=0.3)])


def kichern(k: float) -> np.ndarray:
    parts = []
    for f in (1500, 1600, 1700, 1600, 1500):
        parts += [_tone(f * k, f * k * 0.92, 0.055, harm=0.25), _silence(0.04)]
    return np.concatenate(parts)


def seufzen(k: float) -> np.ndarray:
    return _tone(620 * k, 300 * k, 0.8, vib_hz=4.0, vib_depth=0.008, harm=0.4)


def wimmern(k: float) -> np.ndarray:
    return np.concatenate([_tone(880 * k, 700 * k, 0.32, vib_hz=9.0, vib_depth=0.03, harm=0.3), _silence(0.05),
                           _tone(800 * k, 560 * k, 0.5, vib_hz=9.0, vib_depth=0.04, harm=0.3)])


def knurren(k: float) -> np.ndarray:
    """Magenknurren (pet, Akku hungrig): ein langer Knurrer (1,3 s; Nutzer 2026-12-03: aus zwei mach einen). Nutzer 2026-12-03: das alte (150–700 Hz, 0,9 s)
    war am Rider so leise wie das Atmen im Schlaf, der kleine Lautsprecher gibt so tief kaum etwas wieder. Jetzt
    Rauschen 400–1600 Hz über einem fallenden, reinen Ton (ohne Obertöne und ohne Übersteuern, Nutzer 2026-12-03),
    hartes Rollen mit 24 Hz, voller Pegel (GAIN 1,0)."""
    def knurrer(dur: float, f0: float, f1: float, seed: int) -> np.ndarray:
        n = int(dur * RATE)
        t = np.arange(n) / RATE
        rauschen = _band(n, 400 * k, 1600 * k, seed)
        f = f0 * (f1 / f0) ** (t / dur)
        ph = 2 * np.pi * np.cumsum(f) / RATE
        ton = np.sin(ph)                                                   # reiner Ton (Nutzer: ohne Obertöne)
        rollen = 0.25 + 0.75 * (0.5 + 0.5 * np.sin(2 * np.pi * 24.0 * t + 2.0 * np.sin(2 * np.pi * 2.3 * t))) ** 2
        y = (0.7 * rauschen / max(1e-9, float(np.abs(rauschen).max())) + 0.6 * ton) * rollen
        return y * _env(n, 0.03, 0.12)
    return knurrer(1.3, 360 * k, 240 * k, int(k * 1000))


def grollen(k: float) -> np.ndarray:
    """Drohen (pet, Person ohne Vertrauen zu nah, Nutzer 2026-11-30: kurz, laut, aggressiv, wie ein Fauchen):
    Spuckstoß (5 ms Einsatz) aus Zischen 2–6 kHz, wo der kleine Lautsprecher am lautesten ist, ohne Ton (Nutzer:
    der Ton soll weg); 0,3 s, zum Schluss stark übersteuert (tanh), damit es voll laut bleibt."""
    n = int(0.3 * RATE)
    t = np.arange(n) / RATE
    zisch = _band(n, 2000 * k, min(6000 * k, 0.45 * RATE), int(k * 1000) + 11)
    stoss = 1.0 + 0.8 * np.exp(-t / 0.04)                    # Spuckstoß am Anfang
    huelle = np.minimum(1.0, t / 0.005) * np.clip((0.3 - t) / 0.05, 0.0, 1.0) * stoss
    y = zisch * huelle
    return np.tanh(3.0 * y / max(1e-9, float(np.abs(y).max())))


def gaehnen(k: float) -> np.ndarray:
    """Gähnen (pet, erschöpft und beim Aufwachen nach dem Laden): steigt an, fällt lang mit Vibrato."""
    return np.concatenate([_tone(420 * k, 760 * k, 0.45, vib_hz=5.0, vib_depth=0.01, harm=0.6),
                           _tone(760 * k, 330 * k, 0.95, vib_hz=5.5, vib_depth=0.025, harm=0.6)])


def gurren(k: float) -> np.ndarray:
    return np.concatenate([_tone(520 * k, 780 * k, 0.22, vib_hz=26.0, vib_depth=0.05, harm=0.35), _silence(0.03),
                           _tone(780 * k, 980 * k, 0.28, vib_hz=26.0, vib_depth=0.05, harm=0.35)])


def _band(n: int, f_lo: float, f_hi: float, seed: int) -> np.ndarray:
    """Rauschen im Band f_lo..f_hi, auf 1 normiert (gleich bei jedem Erzeugen)."""
    rng = np.random.default_rng(seed)
    spec = np.fft.rfft(rng.standard_normal(n))
    f = np.fft.rfftfreq(n, 1.0 / RATE)
    spec[(f < f_lo) | (f > f_hi)] = 0.0
    y = np.fft.irfft(spec, n)
    return y / max(1e-9, float(np.abs(y).max()))


def schnarchen(k: float) -> np.ndarray:
    """Leises Schnarchen im Ruhemodus (Nutzer 2026-11-29): Einatmen als rasselndes Rauschen 150–700 Hz mit ~28 Hz
    Flattern (Gaumensegel), kurze Pause, Ausatmen als weiches Hauchen 500–1800 Hz. Leise über GAIN."""
    n_ein, n_aus = int(1.3 * RATE), int(1.0 * RATE)
    t = np.arange(n_ein) / RATE
    flattern = 0.45 + 0.55 * np.abs(np.sin(np.pi * 28.0 * k * t))
    an = np.sin(np.pi * t / t[-1]) ** 1.5                     # schwillt an und ab
    ein = _band(n_ein, 150 * k, 700 * k, int(k * 1000)) * flattern * an
    ein += 0.35 * _tone(170 * k, 200 * k, 1.3, harm=0.8)[:n_ein] * flattern * an
    t2 = np.arange(n_aus) / RATE
    aus = 0.45 * _band(n_aus, 500 * k, 1800 * k, int(k * 1000) + 1) * np.sin(np.pi * t2 / t2[-1]) ** 2
    return np.concatenate([ein, _silence(0.25), aus])


def hey(k: float) -> np.ndarray:
    return np.concatenate([_tone(700 * k, 1000 * k, 0.09, harm=0.4), _silence(0.02), _tone(1000 * k, 640 * k, 0.14, harm=0.4)])


def ohnmacht(k: float) -> np.ndarray:
    return _tone(1800 * k, 150 * k, 1.0, vib_hz=7.0, vib_depth=0.02, harm=0.3)


def aufwachen(k: float) -> np.ndarray:
    """Warnung vor dem Aufspringen, muss gut zu hören sein und dauert standup_warn_s."""
    parts = []
    for f in (500, 700, 950, 1250):
        parts += [_tone(f * k, f * k * 1.1, 0.25, harm=0.3), _silence(0.08)]
    return np.concatenate(parts)


def schrei(k: float) -> np.ndarray:
    """Sturz (alle Modi): Aufschrei, steil hoch, gehalten mit Zittern, am Ende abfallend."""
    return np.concatenate([
        _tone(700 * k, 2300 * k, 0.10, harm=0.55),
        _tone(2300 * k, 2050 * k, 0.50, vib_hz=12.0, vib_depth=0.045, harm=0.55),
        _tone(2050 * k, 800 * k, 0.28, vib_hz=12.0, vib_depth=0.03, harm=0.5),
    ])


def aufrappeln(k: float) -> np.ndarray:
    """Wieder auf den Rädern: angestrengtes, wackliges Hochdrücken, dann zwei kurze Töne „geschafft“."""
    return np.concatenate([
        _tone(240 * k, 330 * k, 0.30, vib_hz=13.0, vib_depth=0.06, harm=0.55),
        _tone(330 * k, 460 * k, 0.22, vib_hz=13.0, vib_depth=0.05, harm=0.55),
        _silence(0.07),
        _tone(820 * k, 1000 * k, 0.08, harm=0.3), _silence(0.03),
        _tone(1000 * k, 1350 * k, 0.14, harm=0.3),
    ])


def angst(k: float) -> np.ndarray:
    """Dunkelangst: drei kurze, zittrige „ii“, dann ein langes, wackelndes „iiuuh“ nach unten."""
    parts = []
    for f in (1250, 1180, 1100):
        parts += [_tone(f * k, f * k * 0.9, 0.12, vib_hz=16.0, vib_depth=0.05, harm=0.35), _silence(0.05)]
    parts.append(_tone(1050 * k, 650 * k, 0.5, vib_hz=14.0, vib_depth=0.06, harm=0.35))
    return np.concatenate(parts)


# „Dum-di-dum-di-dum“ beim Kartieren, Suchen, Streifen (emotion.Dudler, alle Modi): tiefes, federndes
# „dum“ und kurzes, hohes „di“; je Variante eine andere Melodie (k wählt sie, wie die Tonhöhe der anderen)
_DUDEL = {1.0: (523, 784, 659, 784, 1047),       # C5 G5 E5 G5 C6
          0.92: (392, 587, 494, 587, 784),       # G4 D5 B4 D5 G5
          1.09: (659, 523, 587, 494, 784)}       # E5 C5 D5 B4 G5


def dudeln(k: float) -> np.ndarray:
    parts = []
    noten = _DUDEL.get(k, _DUDEL[1.0])
    for i, f in enumerate(noten):
        if i % 2 == 0:                            # dum: kurz eingedellt, dann federnd nach oben
            d = 0.24 if i == len(noten) - 1 else 0.14
            parts += [_tone(f * 0.94, f, 0.03, harm=0.4), _tone(f, f * 1.03, d, vib_hz=7.0, vib_depth=0.01, harm=0.4)]
        else:                                     # di: kurz und hell
            parts += [_tone(f, f * 1.08, 0.075, harm=0.2)]
        parts.append(_silence(0.035))
    return np.concatenate(parts)


def horch(k: float) -> np.ndarray:
    """Hat etwas gehört: kurzes, fragendes „hm?“ nach oben."""
    return np.concatenate([_tone(520 * k, 560 * k, 0.10, harm=0.35), _silence(0.03),
                           _tone(600 * k, 980 * k, 0.20, vib_hz=12.0, vib_depth=0.01, harm=0.3)])


def brabbeln(k: float) -> np.ndarray:
    """Mitreden: ein paar Silben mit Satzmelodie, am Ende je nach Variante fragend oder feststellend."""
    silben = {1.0: ((700, 820), (900, 760), (640, 700), (820, 1000), (980, 1250)),
              0.92: ((820, 700), (640, 760), (900, 880), (760, 620), (700, 520))}.get(
        k, ((760, 900), (880, 700), (700, 820), (940, 760), (620, 700), (840, 1100)))
    parts = []
    for i, (a, b) in enumerate(silben):
        parts += [_tone(a * k, b * k, 0.09 + 0.03 * (i % 2), vib_hz=14.0, vib_depth=0.012, harm=0.35),
                  _silence(0.035 + 0.02 * (i % 3 == 1))]
    return np.concatenate(parts)


def murmeln(k: float) -> np.ndarray:
    """REM-Phase im Ruhemodus (Nutzer 2026-11-30: „er brabbelt ganz leise“): wie brabbeln, aber tiefer, langsam
    und verschliffen (Silben gleiten ineinander, kaum Oberton, weich ein- und ausgeblendet, unregelmäßige Pausen),
    leise über GAIN."""
    rng = np.random.default_rng(int(k * 1000) + 41)          # gleich bei jedem Erzeugen
    parts = []
    for i in range(int(rng.integers(4, 7))):
        a = 520 * k * (1 + 0.12 * rng.standard_normal())
        b = a * (0.8 + 0.35 * rng.random())
        d = 0.14 + 0.10 * rng.random()
        n = int(d * RATE)
        parts += [_tone(a, b, d, vib_hz=6.0, vib_depth=0.02, harm=0.12) * _env(n, 0.04, 0.07)]
        parts.append(_silence(0.02 + (0.25 * rng.random() if rng.random() < 0.3 else 0.03 * rng.random())))
    return np.concatenate(parts[:-1])


def schnurren(k: float) -> np.ndarray:
    """Gekrault: tiefes Schnurren, ein Grundton um 55 Hz, mit ~24 Hz zerhackt, schwillt zweimal an und ab."""
    dur = 1.6
    n = int(dur * RATE)
    t = np.arange(n) / RATE
    ph = 2 * np.pi * 55.0 * k * t
    y = np.sin(ph) + 0.6 * np.sin(2 * ph) + 0.4 * np.sin(3 * ph) + 0.25 * np.sin(5 * ph)
    hack = 0.55 + 0.45 * np.sign(np.sin(2 * np.pi * 24.0 * t)) * np.abs(np.sin(2 * np.pi * 24.0 * t)) ** 0.5
    atem = 0.55 + 0.45 * np.sin(2 * np.pi * t / 0.8 - np.pi / 2) ** 2
    return (y * hack + 0.15 * _band(n, 150, 600, 7)) * atem * _env(n, 0.08, 0.2)


def niesen(k: float) -> np.ndarray:
    """Nach dem Aufwachen: kurz einatmen („hi“), dann „tschi“ aus Rauschen mit einem hohen Quiekser."""
    ein = _tone(700 * k, 1100 * k, 0.16, harm=0.2) * 0.5
    n = int(0.22 * RATE)
    t = np.arange(n) / RATE
    tschi = _band(n, 2500, 7000, 11) * np.exp(-t / 0.07) * 1.4 + _tone(2400 * k, 1500 * k, 0.22, harm=0.3) * np.exp(-t / 0.05)
    return np.concatenate([ein, _silence(0.07), tschi * _env(n, 0.004, 0.08)])


def summen(k: float) -> np.ndarray:
    """Beim Warten: ein paar gesummte Töne („hm-hm-hmm“), weich, fast ohne Oberton."""
    parts = []
    for f, d in ((392, 0.26), (440, 0.22), (392, 0.24), (330, 0.42)):
        n = int(d * RATE)
        parts += [_tone(f * k, f * k * 1.01, d, vib_hz=5.0, vib_depth=0.012, harm=0.08) * _env(n, 0.05, 0.1), _silence(0.05)]
    return np.concatenate(parts[:-1])


def hicks(k: float) -> np.ndarray:
    """Schluckauf: ein einzelner Hickser, kurz hochgerissen und abgeschnitten."""
    return np.concatenate([_tone(420 * k, 1500 * k, 0.09, harm=0.3), _tone(1500 * k, 1300 * k, 0.04, harm=0.3)])


# Varianten-Töne pet_<Ereignis>_<n>.wav; schrei, aufrappeln, dudeln und angst kommen in allen Modi
PET = {"traellern": traellern, "quiek": quiek, "kichern": kichern, "seufzen": seufzen, "wimmern": wimmern,
       "gurren": gurren, "hey": hey, "ohnmacht": ohnmacht, "aufwachen": aufwachen,
       "schrei": schrei, "aufrappeln": aufrappeln, "dudeln": dudeln, "angst": angst,
       "horch": horch, "brabbeln": brabbeln, "knurren": knurren, "grollen": grollen, "gaehnen": gaehnen, "schnarchen": schnarchen,
       "murmeln": murmeln, "schnurren": schnurren, "niesen": niesen, "summen": summen, "hicks": hicks}
VARIANTS = (1.0, 0.92, 1.09)
GAIN = {"schnarchen": 0.225, "murmeln": 0.15, "grollen": 1.0, "knurren": 1.0, "summen": 0.3, "schnurren": 0.5}          # leiser als die anderen (0,6), soll niemanden wecken; Schnarchen Nutzer 2026-11-29: 50 % lauter als 0,15


def write(path: str, y: np.ndarray, gain: float = 0.6) -> None:
    y = y / max(1e-9, float(np.abs(y).max())) * gain
    pcm = (y * 32767).astype("<i2")
    with wave.open(path, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(RATE)
        w.writeframes(pcm.tobytes())


def main() -> None:
    out = sys.argv[1] if len(sys.argv) > 1 else "sounds"
    os.makedirs(out, exist_ok=True)
    for name, fn in (("freude.wav", freude), ("trauer.wav", trauer)):
        p = os.path.join(out, name)
        y = fn()
        write(p, y)
        print(f"{p}: {len(y) / RATE:.2f} s")
    for name, fn in PET.items():
        for i, k in enumerate(VARIANTS, 1):
            write(os.path.join(out, f"pet_{name}_{i}.wav"), fn(k), GAIN.get(name, 0.6))
    print(f"{len(PET) * len(VARIANTS)} Töne für den Modus pet")


if __name__ == "__main__":
    main()
