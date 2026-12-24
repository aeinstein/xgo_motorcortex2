"""Schallrichtung aus den zwei Mikrofonen (Stereo, WM8960): Laufzeitunterschied links/rechts aus der Phase
des Kreuzspektrums (GCC-PHAT im Band f_lo..f_hi), daraus der Winkel.

Ablauf je Block (block Abtastwerte, 21 ms bei 48 kHz):
  Pegel (Kern.level, eine Addition je Abtastwert) gegen den nachgeführten Ruhepegel -> Tor
  Tor zu:  sonst nichts
  Tor auf: Block ins Kreuzspektrum (eine FFT), nach window_blocks oder wenn das Tor länger als hang_blocks
           zu war: Laufzeit suchen -> Schall(winkel_deg, tau_us, guete), nur ab min_blocks und min_quality
Die Mikrofone liegen akustisch nur ~4 mm auseinander (Laufzeit höchstens +-11 us, ein Abtastwert sind 21 us):
brauchbar wird die Richtung erst über ~1 s gemittelt, also für Sprache und Dauergeräusche, nicht für ein Klatschen.
Gleichbleibender Lärm hebt den Ruhepegel (noise_up) und schließt das Tor nach einigen Sekunden wieder.
Eigene Töne (aplay) werden über `stumm` ausgeblendet, dazu nachhall_s danach.

Am Rider nimmt das Kernelmodul xgo-ortung auf und rechnet (kernel_module/xgo-ortung, ganzzahlig, /proc/xgonav/ortung);
hier wird es nur ein- und ausgeschaltet, eingestellt und gelesen. Das Rechnen in dieser Datei (feed, numpy) ist die
Vorlage, gegen die tests/test_xgo_ortung.py das Modul prüft, und wertet Aufnahmen am PC aus (tools/ortung.py wav).
Stimmproben (stimme.Stimmen, Modus pet) hängen als `horcher` am Tonstrom des Moduls (/proc/xgonav/ton).

Zwei Mikrofone trennen nur links/rechts: vorn und hinten sind nicht zu unterscheiden, der Winkel gilt gegen
die Querachse (0 = Mitte, > 0 links wie w > 0). mic_dist_m und tau_offset_us stammen aus einer Messreihe im
Stehen (docs/audio.md); liegend und mit Wänden in der Nähe weicht die linke Seite ab.

Kosten am Pi: ein Kernel-Faden je Tonblock; hier ein Thread, der 20-mal je Sekunde nachsieht, mit horcher je Block einmal.
"""
from __future__ import annotations

import logging
import math
import os
import threading
import time
from collections import deque
from dataclasses import dataclass
from typing import Callable

import numpy as np

from .config import OrtungCfg

log = logging.getLogger(__name__)

PROC = "/proc/xgonav/ortung"
TON = "/proc/xgonav/ton"
TON_KOPF = 32                        # t_ns, Pegel, Ruhepegel, taub (je u64), dann der Block
SCHALL_MPS = 343.0
VERLAUF_N, VERLAUF_S = 12, 15.0      # so viele Meldungen, höchstens so alt, stehen im Status


class _PyKern:
    """Pegel, Kreuzspektrum, Laufzeitsuche. pcm: int16, Form (n, 2). Im Kernel dasselbe in ortung-kern.h."""
    name = "numpy"

    def __init__(self, n: int, rate: float, f_lo: float, f_hi: float, tau_max: float, ns: int, beta: float):
        self.n, self.ns, self.beta, self.tau_max = n, ns, beta, tau_max
        k0 = max(1, math.ceil(f_lo * n / rate))
        k1 = min(n // 2 - 1, math.floor(f_hi * n / rate))
        if n < 8 or n & (n - 1) or k1 < k0 or ns < 1:
            raise ValueError("ortung: Blocklänge (Zweierpotenz) oder Band ungültig")
        self.k0, self.k1 = k0, k1
        self.win = 0.5 - 0.5 * np.cos(2.0 * np.pi * np.arange(n) / n)
        self.taus = tau_max * (np.arange(2 * ns + 1) - ns) / ns
        ph = 2.0 * np.pi * np.outer(self.taus, np.arange(k0, k1 + 1) * rate / n)
        self.stc, self.sts = np.cos(ph), np.sin(ph)
        self.reset()

    def reset(self) -> None:
        self.s = np.zeros(self.k1 - self.k0 + 1, np.complex128)
        self.blocks = 0

    @staticmethod
    def level(pcm: np.ndarray, dec: int) -> float:
        dec = max(1, dec)
        m = len(pcm) // dec
        s = pcm[:m * dec].sum(axis=1, dtype=np.int64).reshape(m, dec).sum(axis=1)
        if m < 2:
            return 0.0
        d = np.diff(s)
        return float((d * d).sum()) / (m - 1)

    def add(self, pcm: np.ndarray) -> None:
        x = np.fft.rfft(pcm[:self.n].astype(np.float64) * self.win[:, None], axis=0)
        self.s += x[self.k0:self.k1 + 1, 0] * np.conj(x[self.k0:self.k1 + 1, 1])
        self.blocks += 1

    def solve(self) -> tuple[int, float, float]:
        """(Blöcke, Laufzeit s, Güte); leert den Speicher."""
        blocks, s = self.blocks, self.s
        self.reset()
        m = np.abs(s)
        ok = m > 0
        if blocks == 0 or not ok.any():
            return blocks, 0.0, 0.0
        w = np.zeros_like(s)
        w[ok] = s[ok] * m[ok] ** -self.beta
        norm = float(np.abs(w).sum())
        r = self.stc @ w.real + self.sts @ w.imag
        best = int(np.argmax(r))
        off, peak = 0.0, float(r[best])
        if 0 < best < len(r) - 1:
            den = r[best - 1] - 2.0 * r[best] + r[best + 1]
            if den < 0.0:
                off = 0.5 * (r[best - 1] - r[best + 1]) / den
                peak = float(r[best] - 0.25 * (r[best - 1] - r[best + 1]) * off)
        return blocks, float(self.tau_max * (best - self.ns + off) / self.ns), peak / norm


@dataclass(frozen=True)
class Schall:
    t: float                 # monoton, s (Ende des ausgewerteten Fensters)
    winkel_deg: float        # 0 = Mitte (vorn oder hinten), > 0 links, < 0 rechts
    tau_us: float            # Laufzeitunterschied, > 0: links zuerst
    guete: float             # 0..1
    pegel_db: float          # über dem Ruhepegel
    blocks: int
    dauer_s: float = 1.0     # Zeit vom ersten gesammelten Block bis zur Meldung (Pausen eingerechnet)


class Ortung:
    """Tor, Sammeln und Auswerten. feed() rechnet hier (Tests, Aufnahmen); am Rider rechnet das
    Kernelmodul, solange set_active(True) gilt, ein Thread liest mit."""

    def __init__(self, cfg, stumm: Callable[[], bool] | None = None):
        self.cfg, self._stumm = cfg, stumm
        self.tau_lim = cfg.mic_dist_m / SCHALL_MPS
        self.kern = _PyKern(cfg.block, cfg.rate, cfg.f_lo, cfg.f_hi, self.tau_lim * cfg.tau_margin,
                            cfg.steer_steps, cfg.phat_beta)
        self.dec = max(1, round(cfg.rate / 8000.0))          # Tor-Band etwa 0,7..3,5 kHz
        self._on = 10.0 ** (cfg.on_db / 10.0)
        self._off = 10.0 ** (min(cfg.off_db, cfg.on_db) / 10.0)
        self.noise: float | None = None
        self._warm = cfg.warm_blocks
        self._n = 0                                          # gesammelte Blöcke
        self._gap = 0                                        # Blöcke mit geschlossenem Tor seit dem letzten offenen
        self._t0 = 0.0                                       # Beginn des laufenden Sammelns
        self._peak = 0.0
        self._next_t = 0.0                                   # frühestens dann wieder sammeln
        self._mute_until = 0.0
        self.last: Schall | None = None                      # wird ersetzt, nie verändert
        self.verlauf: deque = deque(maxlen=VERLAUF_N)        # letzte Meldungen für die Anzeige (Radar im Web)
        self.n_events = self.n_schwach = 0
        self.fehler: str | None = None
        self._want = threading.Event()
        self._ende = False
        self._nr = 0                                         # letzte übernommene Meldung des Moduls
        self._thread: threading.Thread | None = None
        self.horcher = None                                  # stimme.Stimmen: bekommt Blöcke, solange es aufnimmt

    # ------------------------------------------------------------------ Rechnen
    def feed(self, pcm: np.ndarray, now: float) -> list[Schall]:
        """pcm: int16 (n, 2), n ein Vielfaches von block. now: Zeit am Ende des Stücks."""
        c, out = self.cfg, []
        nb = len(pcm) // c.block
        for i in range(nb):
            s = self._block(pcm[i * c.block:(i + 1) * c.block], now - (nb - 1 - i) * c.block / c.rate)
            if s is not None:
                out.append(s)
        return out

    def _block(self, pcm: np.ndarray, now: float) -> Schall | None:
        c = self.cfg
        lvl = self.kern.level(pcm, self.dec)
        if self.noise is None:
            self.noise = lvl
        if self._warm > 0:                                   # Ruhepegel lernen, noch nichts melden
            self._warm -= 1
            self.noise += 0.2 * (lvl - self.noise)
            return None
        offen = lvl > self.noise * (self._off if self._n else self._on) and lvl > c.min_level
        self.noise += (c.noise_up if lvl > self.noise else c.noise_down) * (lvl - self.noise)
        h = self.horcher
        if h is not None and h.horcht:                       # Stimmproben/Befehle (pet): Pegel ist schon gerechnet
            h.block(pcm, lvl, self.noise, now, self._ist_stumm(now))
        if offen and self._n == 0 and (now < self._next_t or self._ist_stumm(now)):
            return None
        if offen:
            if self._n == 0:
                self._t0 = now - c.block / c.rate
            self.kern.add(pcm)
            self._n += 1
            self._gap = 0
            self._peak = max(self._peak, lvl)
            if self._n < c.window_blocks:
                return None
        if self._n == 0:
            return None
        if not offen:
            self._gap += 1
            if self._gap <= c.hang_blocks:                   # kurze Pause: weiter sammeln
                return None
        n, peak = self._n, self._peak
        self._n, self._peak, self._gap = 0, 0.0, 0
        if n < c.min_blocks or self._ist_stumm(now):
            self.kern.reset()
            return None
        _, tau, guete = self.kern.solve()
        self._next_t = now + c.min_interval_s
        if guete < c.min_quality:
            self.n_schwach += 1
            return None
        tau = c.sign * (tau - c.tau_offset_us * 1e-6)
        sinus = max(-1.0, min(1.0, tau / self.tau_lim))
        s = Schall(t=now, winkel_deg=math.degrees(math.asin(sinus)), tau_us=tau * 1e6, guete=guete,
                   pegel_db=10.0 * math.log10(peak / max(self.noise, 1e-9)), blocks=n, dauer_s=now - self._t0)
        self.last = s
        self.verlauf.append(s)
        self.n_events += 1
        return s

    def _ist_stumm(self, now: float) -> bool:
        if self._stumm is not None and self._stumm():
            self._mute_until = now + self.cfg.nachhall_s
        return now < self._mute_until

    def status(self, now: float | None = None) -> dict:
        s = self.last
        now = time.monotonic() if now is None else now
        return {"aktiv": self._want.is_set(), "kern": "kernel" if self._thread is not None else self.kern.name, "fehler": self.fehler, "n": self.n_events,
                "schwach": self.n_schwach,
                # [Alter s, Winkel °, Güte, Pegel dB], älteste zuerst
                "verlauf": [[round(now - v.t, 2), round(v.winkel_deg, 1), round(v.guete, 2), round(v.pegel_db, 1)]
                            for v in list(self.verlauf) if now - v.t <= VERLAUF_S],
                "letzter": None if s is None else {"alter_s": round(now - s.t, 2), "winkel_deg": round(s.winkel_deg, 1),
                                                   "tau_us": round(s.tau_us, 1), "guete": round(s.guete, 2),
                                                   "pegel_db": round(s.pegel_db, 1)},
                "stimme": self.horcher.status() if self.horcher is not None else None}

    # ------------------------------------------------------------------ Kernelmodul (nur am Rider)
    def set_active(self, on: bool) -> None:
        """An: das Modul nimmt auf und rechnet. Aus: Mikrofon zu, der Thread schläft (kein Aufwachen)."""
        if on == self._want.is_set():
            return
        if on:
            self._want.set()
            if self._thread is None:
                self._thread = threading.Thread(target=self._run, name="ortung", daemon=True)
                self._thread.start()
        else:
            self._want.clear()

    def close(self) -> None:
        self._ende = True
        self._want.set()

    def einstellungen(self) -> str:
        """[ortung] als Anweisungen für das Modul (Namen: ort_wert in ortung-kern.h)."""
        c = self.cfg
        werte = {"on_db10": c.on_db * 10, "off_db10": c.off_db * 10, "min_pegel": c.min_level,
                 "fenster": c.window_blocks, "min_bloecke": c.min_blocks, "pause": c.hang_blocks,
                 "warm": c.warm_blocks, "guete": c.min_quality * 1e3, "nachhall_ms": c.nachhall_s * 1e3,
                 "abstand_ms": c.min_interval_s * 1e3, "hoch": c.noise_up * 1e6, "runter": c.noise_down * 1e6,
                 "laufzeit_max_ns": self.tau_lim * 1e9, "versatz_ns": c.tau_offset_us * 1e3, "seite": c.sign}
        return "".join(f"{k} {round(v)}\n" for k, v in werte.items())

    def _run(self) -> None:
        c, d = self.cfg, OrtungCfg()
        fest = [k for k in ("rate", "block", "f_lo", "f_hi", "steer_steps", "phat_beta") if getattr(c, k) != getattr(d, k)]
        if fest or abs(c.mic_dist_m * c.tau_margin - d.mic_dist_m * d.tau_margin) > 1e-9:
            log.warning("Ortung: %s wirkt nicht, steht fest im Kernelmodul (tools/ortung_tabellen.py)",
                        ", ".join(fest) or "Suchbereich mic_dist_m x tau_margin")
        karte = c.device.partition("CARD=")[2].partition(",")[0]
        while not self._ende:
            self._want.wait()
            if self._ende:
                break
            try:
                # Das Mikrofon ist an, solange diese Datei offen ist (auch nach einem Absturz ist es also aus)
                fd = os.open(PROC, os.O_WRONLY)
                try:
                    os.write(fd, self.einstellungen().encode())
                    os.write(fd, f"an {karte}\n".encode())
                    log.info("Ortung an (Kernelmodul, %s)", karte or "Vorgabe")
                    self.fehler = None
                    self._mitlesen(fd)
                finally:
                    os.close(fd)
                log.info("Ortung aus")
            except Exception as e:                           # darf nie etwas anderes stören
                self.fehler = "Kernelmodul xgo-ortung fehlt" if isinstance(e, FileNotFoundError) else str(e)
                log.warning("Ortung: %s, neuer Versuch in %.0f s", self.fehler, c.retry_s)
                time.sleep(c.retry_s)

    def _mitlesen(self, fd: int) -> None:
        taub, ton, naechste = False, None, 0.0
        n = TON_KOPF + self.cfg.block * 4
        try:
            while self._want.is_set() and not self._ende:
                now = time.monotonic()
                s = self._ist_stumm(now)
                if s != taub:
                    os.write(fd, b"taub 1\n" if s else b"taub 0\n")
                    taub = s
                if now >= naechste:
                    naechste = now + 0.1
                    with open(PROC) as f:
                        self._uebernehmen(f.read())
                h = self.horcher
                if h is None or not h.horcht:
                    if ton is not None:
                        os.close(ton)
                        ton = None
                    time.sleep(0.05)
                    continue
                if ton is None:
                    ton = os.open(TON, os.O_RDONLY)
                satz = os.read(ton, n)                       # wartet auf den nächsten Block, GIL frei
                if len(satz) == n:
                    t_ns, lvl, ruhe, still = (int(v) for v in np.frombuffer(satz, "<u8", 4))
                    h.block(np.frombuffer(satz, "<i2", offset=TON_KOPF).reshape(-1, 2), float(lvl), float(ruhe),
                            t_ns * 1e-9, bool(still) or s)
                else:
                    naechste = 0.0                           # Aufnahme aus: Grund lesen
                    time.sleep(0.05)
        finally:
            if ton is not None:
                os.close(ton)

    def _uebernehmen(self, text: str) -> None:
        """Ausgabe von /proc/xgonav/ortung: neue Meldungen übernehmen. OSError, wenn die Aufnahme abgebrochen ist."""
        kopf, *zeilen = text.splitlines()
        w = kopf.split()
        k = dict(zip(w[::2], w[1::2]))
        if k["an"] == "0":
            raise OSError(-int(k["fehler"]), "Aufnahme abgebrochen (%s)" % os.strerror(-int(k["fehler"])))
        self.n_schwach = int(k["schwach"])
        for z in zeilen:
            nr, t_ns, winkel, lauf, guete, pegel, bloecke, dauer = (int(v) for v in z.split())
            if self._nr < nr <= int(k["meldungen"]):
                self._nr = nr
                s = Schall(t=t_ns * 1e-9, winkel_deg=winkel / 1e3, tau_us=lauf / 1e3, guete=guete / 1e3,
                           pegel_db=pegel / 1e2, blocks=bloecke, dauer_s=dauer / 1e3)
                self.last = s
                self.verlauf.append(s)
                self.n_events += 1
