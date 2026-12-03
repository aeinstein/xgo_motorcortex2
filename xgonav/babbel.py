"""Babbelsprache für den Modus pet (PET-IDEEN B1–B3): Silben aus Vokal-Formanten statt fertiger Töne.

Jede Äußerung wird neu gewürfelt (Silbenzahl, Vokale, Längen), die Stimmung setzt Tonhöhe, Tempo und Verlauf, und
beim Mitreden kann sie die Melodie des eben Gehörten nachsingen (Tonfall-Echo, stimme.tonfall "kontur").

Additive Synthese: Obertöne des Grundtons, gewichtet mit zwei Formant-Resonanzen (kein rekursives Filter, alles
numpy-Vektoren). Kosten am Pi: je Äußerung einmal ~1 s Ton mit 22 kHz und ≤ 16 Obertönen, gerechnet im eigenen
Thread von emotion.Emotions (nie im Regelschritt); am PC ~7 ms samt Datei, CM4 nicht gemessen (geschätzt 30–60 ms).
Nur numpy, kein C++-Gegenstück: läuft selten und nicht in der Bildschleife.
"""
from __future__ import annotations

import math
import os
import wave

import numpy as np

RATE = 22050
# Vokal -> (F1, F2) in Hz; etwas höher als bei Erwachsenen (kleines Wesen)
VOKALE = {"a": (950.0, 1500.0), "e": (600.0, 2300.0), "i": (380.0, 2800.0), "o": (600.0, 1050.0), "u": (420.0, 850.0)}
# Stimmung -> Grundton Hz, Tempo (Faktor auf die Silbenlänge), Verlauf in Halbtönen über die Äußerung (Anfang, Ende),
# Vibrato-Tiefe (Anteil), Vibrato Hz, Silben (von, bis)
STIMMUNGEN = {
    "neutral": (340.0, 1.0, (0.0, -1.0), 0.012, 5.5, (2, 5)),
    "froh": (430.0, 0.8, (-1.0, 4.0), 0.015, 6.5, (3, 6)),
    "traurig": (255.0, 1.5, (2.0, -5.0), 0.010, 4.5, (2, 3)),
    "angst": (400.0, 0.75, (0.0, 2.0), 0.060, 9.0, (2, 4)),
    "muede": (235.0, 1.8, (0.0, -3.0), 0.008, 4.0, (1, 3)),
    "frage": (350.0, 1.0, (-1.0, 0.0), 0.012, 5.5, (2, 4)),       # letzte Silbe steigt (unten)
}
FRAGE_ST = 6.0                       # so viele Halbtöne steigt die letzte Silbe einer Frage


def _silbe(rng, f0a: float, f0b: float, dur: float, v1: str, v2: str, vib: float, vib_hz: float,
           t0: float) -> np.ndarray:
    n = max(8, int(dur * RATE))
    u = np.arange(n) / n
    t = t0 + np.arange(n) / RATE
    f0 = f0a * (f0b / f0a) ** u * (1.0 + vib * np.sin(2.0 * np.pi * vib_hz * t))
    f0 = f0 * (1.0 - 0.06 * np.exp(-u * n / (0.02 * RATE)))          # Ansatz: kurz von unten (wie b/d/m)
    ph = 2.0 * np.pi * np.cumsum(f0) / RATE
    (a1, a2), (b1, b2) = VOKALE[v1], VOKALE[v2]
    F1, F2 = a1 + (b1 - a1) * u, a2 + (b2 - a2) * u                  # Vokal gleitet (Diphthong, wenn v1 != v2)
    H = int(min(16, max(1, 5000.0 // max(f0a, f0b))))
    y = np.zeros(n)
    for h in range(1, H + 1):
        f = h * f0
        g = (1.0 / np.sqrt((1.0 - (f / F1) ** 2) ** 2 + (f / (F1 * 5.0)) ** 2)
             + 0.6 / np.sqrt((1.0 - (f / F2) ** 2) ** 2 + (f / (F2 * 7.0)) ** 2))
        y += np.sin(h * ph) * g / h
    att, rel = min(n // 3, int(0.015 * RATE)), min(n // 2, int(0.045 * RATE))
    env = np.ones(n)
    env[:att] = np.arange(att) / max(att, 1)
    env[n - rel:] = np.arange(rel, 0, -1) / max(rel, 1)
    env *= 1.0 + 0.05 * rng.standard_normal()                        # Silben ungleich laut
    return y * env


def synth(stimmung: str = "neutral", kontur=(), dauer: float = 0.0, seed: int = 0) -> tuple[np.ndarray, float]:
    """Eine Äußerung: (Abtastwerte -1..1 mit RATE, Silben je Sekunde). kontur: Melodie in Halbtönen relativ zum
    Median (Tonfall-Echo), dauer: Länge des Gehörten in s (bestimmt die Silbenzahl)."""
    f_base, tempo, (st_a, st_b), vib, vib_hz, (n_lo, n_hi) = STIMMUNGEN.get(stimmung, STIMMUNGEN["neutral"])
    rng = np.random.default_rng(seed)
    kontur = [float(k) for k in kontur]
    if kontur:
        n = int(min(6, max(2, round(max(dauer, 0.4) / 0.24))))
        ziel = np.interp(np.linspace(0, len(kontur) - 1, n + 1), np.arange(len(kontur)), kontur)
        ziel = np.clip(ziel, -9.0, 9.0)
    else:
        n = int(rng.integers(n_lo, n_hi + 1))
        ziel = np.linspace(st_a, st_b, n + 1) + rng.normal(0.0, 1.2, n + 1)
    if stimmung == "frage":
        ziel[-1] = ziel[-2] + FRAGE_ST
    f_base *= 2.0 ** (rng.normal(0.0, 0.6) / 12.0)                   # jede Äußerung etwas anders hoch
    vok = list(VOKALE)
    teile, t0 = [], 0.0
    for i in range(n):
        d = (0.11 + 0.09 * rng.random()) * tempo * (1.4 if i == n - 1 else 1.0)   # letzte Silbe länger
        v1 = vok[int(rng.integers(len(vok)))]
        v2 = vok[int(rng.integers(len(vok)))] if rng.random() < 0.35 else v1
        s = _silbe(rng, f_base * 2.0 ** (ziel[i] / 12.0), f_base * 2.0 ** (ziel[i + 1] / 12.0), d, v1, v2, vib,
                   vib_hz, t0)
        pause = np.zeros(int((0.025 + 0.05 * rng.random()) * tempo * RATE))
        teile += [s, pause]
        t0 += (len(s) + len(pause)) / RATE
    y = np.concatenate(teile[:-1])
    mx = float(np.abs(y).max())
    y = y / mx if mx > 0 else y
    return y, n / max(len(y) / RATE, 1e-3)


def schreibe(pfad: str, y: np.ndarray, gain: float = 0.5) -> None:
    """16 bit mono; erst .tmp, dann umbenennen (aplay sieht nie eine halbe Datei)."""
    pcm = np.clip(np.round(y * gain * 32767.0), -32768, 32767).astype("<i2")
    tmp = pfad + ".tmp"
    with wave.open(tmp, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(RATE)
        w.writeframes(pcm.tobytes())
    os.replace(tmp, pfad)


def stimmung_von(fright: float, energie: float, stimmung: float, freude: float) -> str:
    """Stimmung der Stimme aus dem Innenleben (pet): Angst vor müde vor traurig vor froh."""
    if fright > 0.4:
        return "angst"
    if energie < 0.5:
        return "muede"
    if stimmung < 0.4:
        return "traurig"
    if freude > 0.4 or stimmung > 0.8:
        return "froh"
    return "neutral"


def grundton(y: np.ndarray) -> float:
    """Mittlerer Grundton (Hz) aus der Autokorrelation, für Tests."""
    n = min(len(y), RATE // 2)
    seg = y[:n] - y[:n].mean()
    r = np.correlate(seg, seg, "full")[n - 1:]
    lo, hi = int(RATE / 700.0), int(RATE / 120.0)
    return RATE / (lo + int(np.argmax(r[lo:hi]))) if hi < len(r) else math.nan
