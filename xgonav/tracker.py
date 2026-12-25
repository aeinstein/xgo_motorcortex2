"""Multi-Objekt-Tracker mit Ego-Motion-Kompensation.

Jeder Frame: Kamerabewegung (A) auf alle Tracks anwenden, dann Eigenbewegung
des Objekts vorhersagen (Alpha-Beta-Filter ~ stationärer Kalman). Kommen
Detektionen (verzögert, bereits per Ego-Motion auf den aktuellen Frame
verschoben), werden sie per IoU zugeordnet. So bleiben Tracks stabil, obwohl
das Bild wackelt und der Detektor nur ein paar FPS schafft.

Die Zuordnung rechnet am Rider native/trackfast.cpp (TrackKern), bitgleich zu Tracker._zuordnen hier: beide Wege gleich ändern (tests/test_trackfast.py).
"""
from __future__ import annotations

import ctypes
import itertools
import math
from dataclasses import dataclass, field

import numpy as np

from . import fastlib
from .config import TrackerCfg
from .egomotion import warp_box

_ids = itertools.count(1)
_TRK_ABI = 1          # = kTrkAbi in native/trackfast.cpp


def iou(a, b) -> float:
    x1, y1 = max(a[0], b[0]), max(a[1], b[1])
    x2, y2 = min(a[2], b[2]), min(a[3], b[3])
    inter = max(0.0, x2 - x1) * max(0.0, y2 - y1)
    ua = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / ua if ua > 0 else 0.0


@dataclass
class Track:
    cls: str
    cx: float
    cy: float
    w: float
    h: float
    conf: float
    t_seen: float
    id: int = field(default_factory=lambda: next(_ids))
    vx: float = 0.0       # px/s Eigenbewegung im Bild (ohne Kamerabewegung)
    vy: float = 0.0
    vs: float = 0.0       # relative Größenänderung 1/s (Annäherung > 0)
    hits: int = 1
    clip: tuple = (False, False, False, False)  # links, oben, rechts, unten am Bildrand abgeschnitten
    # Breite der letzten Detektion (px), ungeglättet; 0 = links oder rechts am Bildrand abgeschnitten. w selbst ist
    # geglättet und zwischen Detektionen vorhergesagt: Sein Nachziehen sah für pet wie Annäherung aus (2026-11-13)
    w_meas: float = 0.0
    # Gesicht erkannt (gesicht.py): der Name bleibt am Track, bis er verloren geht; danach prüft der Detektor ihn nicht
    # mehr (Rechenzeit). Ein anderer erkannter Name ersetzt ihn.
    who: str | None = None
    who_sim: float | None = None
    fremd_n: int = 0                  # Gesichtsprüfungen ohne Treffer, solange kein Name (pet: fremd ab [pet] fremd_n)

    @property
    def box(self):
        return (self.cx - self.w / 2, self.cy - self.h / 2, self.cx + self.w / 2, self.cy + self.h / 2)

    def set_box(self, b) -> None:
        self.cx, self.cy = (b[0] + b[2]) / 2, (b[1] + b[3]) / 2
        self.w, self.h = b[2] - b[0], b[3] - b[1]

    def vis_box(self, W: int, H: int):
        x1, y1, x2, y2 = self.box
        return (max(0.0, x1), max(0.0, y1), min(float(W), x2), min(float(H), y2))

    def lost_s(self, now: float) -> float:
        return now - self.t_seen


class TrackKern:
    """Zuordnung und Korrektur im C++-Kern, ein Aufruf für alle Spuren."""

    def __init__(self, lib):
        # PyDLL: Der Aufruf dauert wenige µs; das GIL dafür abzugeben hieße, danach auf andere Threads zu warten
        self._lib = lib = ctypes.PyDLL(None, handle=lib._handle)
        d, i, p = ctypes.c_double, ctypes.c_int, ctypes.c_void_p
        lib.trk_zuordnen.restype = None
        lib.trk_zuordnen.argtypes = [p, i, p, i, d, d, d, d, d]

    @classmethod
    def neu(cls, cfg: TrackerCfg) -> "TrackKern | None":
        """None ohne Bibliothek, bei falscher ABI-Nummer oder [tracker] native = false: dann rechnet Python."""
        lib = fastlib.load() if cfg.native else None
        return cls(lib) if fastlib.check_abi(lib, "trk_abi", _TRK_ABI) else None

    def zuordnen(self, tracks: list[Track], dets, W: int, H: int, iou_match: float, now: float, lag: float) -> dict[int, int]:
        """Korrigiert die getroffenen Spuren. -> {Spur: Erkennung}"""
        nr: dict[str, int] = {}
        z, dz = [], []
        for t in tracks:
            z += (t.cx, t.cy, t.w, t.h, t.vx, t.vy, t.vs, t.t_seen, t.conf, nr.setdefault(t.cls, len(nr)), -1, 0, 0)
        for d in dets:
            dz += (*d.box, d.conf, nr.setdefault(d.cls, len(nr)))
        buf = (ctypes.c_double * len(z))(*z)
        self._lib.trk_zuordnen(buf, len(tracks), (ctypes.c_double * len(dz))(*dz), len(dets), W, H, iou_match, now, lag)
        z, paare = buf[:], {}
        for k, t in enumerate(tracks):
            s = z[13 * k:13 * k + 13]
            if s[10] < 0:
                continue
            t.cx, t.cy, t.w, t.h, t.vx, t.vy, t.vs, t.t_seen, t.conf = s[:9]
            c = int(s[11])
            t.clip, t.w_meas = (bool(c & 1), bool(c & 2), bool(c & 4), bool(c & 8)), s[12]
            paare[k] = int(s[10])
        return paare


class Tracker:
    ALPHA = 0.6   # Positions-Gewicht der Messung
    BETA = 0.15

    def __init__(self, cfg: TrackerCfg, frame_size: tuple[int, int]):
        self.cfg = cfg
        self.W, self.H = frame_size
        self.tracks: list[Track] = []
        self.kern = TrackKern.neu(cfg)

    def predict(self, A: np.ndarray, dt: float) -> None:
        """Kamerabewegung + Objektbewegung auf alle Tracks anwenden."""
        for tr in self.tracks:
            b = warp_box(A, tr.box)
            tr.set_box(b)
            if dt > 0:
                tr.cx += tr.vx * dt
                tr.cy += tr.vy * dt
                k = math.exp(min(max(tr.vs * dt, -0.2), 0.2))
                tr.w *= k
                tr.h *= k
            # Geschwindigkeiten langsam abklingen lassen (ohne Messung)
            tr.vx *= 0.97
            tr.vy *= 0.97
            tr.vs *= 0.97

    def update(self, dets, now: float, lag: float = 0.0) -> None:
        """dets: Detection-Liste, bereits in Koordinaten des aktuellen Frames.
        lag: Alter der Detektionen in s (Objektbewegung seitdem wird ergänzt)."""
        paare = {}
        if self.tracks and dets:
            paare = (self.kern.zuordnen(self.tracks, dets, self.W, self.H, self.cfg.iou_match, now, lag)
                     if self.kern is not None else self._zuordnen(dets, now, lag))
        for ti, di in paare.items():
            tr, d = self.tracks[ti], dets[di]
            if getattr(d, "who", None):
                tr.who, tr.who_sim = d.who, d.who_sim
            elif tr.who is None and getattr(d, "who_sim", None) is not None:
                tr.fremd_n += 1                  # Gesicht gesehen, keinem Namen ähnlich genug
            tr.hits += 1
        used_d = set(paare.values())
        for di, d in enumerate(dets):
            if di not in used_d:
                tr = Track(d.cls, 0, 0, 0, 0, d.conf, now)
                tr.set_box(d.box)
                tr.clip = self._clip_flags(d.box)
                tr.w_meas = 0.0 if (tr.clip[0] or tr.clip[2]) else tr.w
                tr.who, tr.who_sim = getattr(d, "who", None), getattr(d, "who_sim", None)
                tr.fremd_n = 1 if tr.who is None and tr.who_sim is not None else 0
                self.tracks.append(tr)
        self.prune(now)

    def _zuordnen(self, dets, now: float, lag: float) -> dict[int, int]:
        pairs = []
        for ti, tr in enumerate(self.tracks):
            for di, d in enumerate(dets):
                if d.cls != tr.cls:
                    continue
                db = self._shift(d.box, tr, lag)
                s = iou(tr.vis_box(self.W, self.H), db)
                if s < self.cfg.iou_match:
                    # Fallback bei schneller Bewegung: Zentrumsabstand relativ zur Größe
                    dcx, dcy = (db[0] + db[2]) / 2 - tr.cx, (db[1] + db[3]) / 2 - tr.cy
                    rel = math.sqrt(dcx * dcx + dcy * dcy) / max(tr.h, tr.w, 1.0)
                    dh = abs((db[3] - db[1]) - tr.h) / max(tr.h, 1.0)
                    if rel < 0.5 and dh < 0.5:
                        s = 0.01 + 0.2 * (0.5 - rel)
                    else:
                        continue
                pairs.append((s, ti, di))
        pairs.sort(reverse=True)
        paare, used_d = {}, set()
        for s, ti, di in pairs:
            if ti in paare or di in used_d:
                continue
            paare[ti] = di
            used_d.add(di)
            self._correct(self.tracks[ti], dets[di], now, lag)
        return paare

    def prune(self, now: float) -> None:
        keep = []
        for tr in self.tracks:
            if tr.lost_s(now) > self.cfg.max_lost_s:
                continue
            if tr.cx < -tr.w or tr.cx > self.W + tr.w or tr.cy < -tr.h or tr.cy > self.H + tr.h:
                continue
            if tr.w < 2 or tr.h < 2:
                continue
            keep.append(tr)
        self.tracks = keep

    def confirmed(self, now: float, cls: str | None = None) -> list[Track]:
        return [t for t in self.tracks
                if t.hits >= self.cfg.min_hits and (cls is None or t.cls == cls)]

    def get(self, tid: int | None) -> Track | None:
        for t in self.tracks:
            if t.id == tid:
                return t
        return None

    # ------------------------------------------------------------------
    def _clip_flags(self, b):
        mx, my = 0.03 * self.W, 0.03 * self.H   # Randzone: durch Wackeln unsicher
        return (b[0] <= mx, b[1] <= my, b[2] >= self.W - mx, b[3] >= self.H - my)

    @staticmethod
    def _shift(box, tr: Track, lag: float):
        dx, dy = tr.vx * lag, tr.vy * lag
        return (box[0] + dx, box[1] + dy, box[2] + dx, box[3] + dy)

    def _correct(self, tr: Track, d, now: float, lag: float) -> None:
        flags = self._clip_flags(d.box)
        b = list(self._shift(d.box, tr, lag))
        pb = tr.box
        # abgeschnittene Kante: Vorhersage behalten, solange sie jenseits des Rands liegt
        if flags[0]: b[0] = min(b[0], pb[0])
        if flags[1]: b[1] = min(b[1], pb[1])
        if flags[2]: b[2] = max(b[2], pb[2])
        if flags[3]: b[3] = max(b[3], pb[3])
        tr.clip = flags
        mcx, mcy = (b[0] + b[2]) / 2, (b[1] + b[3]) / 2
        mw, mh = b[2] - b[0], b[3] - b[1]
        tr.w_meas = 0.0 if (flags[0] or flags[2]) else mw
        dt = max(0.05, now - tr.t_seen)
        # Skalierungsrate aus einer unbeschnittenen Ausdehnung
        rs = None
        if not (flags[0] or flags[2]) and tr.w > 2 and mw > 2:
            rs = math.log(mw / tr.w)
        elif not (flags[1] or flags[3]) and tr.h > 2 and mh > 2:
            rs = math.log(mh / tr.h)
        ex, ey = mcx - tr.cx, mcy - tr.cy
        tr.cx += self.ALPHA * ex
        tr.cy += self.ALPHA * ey
        tr.w += self.ALPHA * (mw - tr.w)
        tr.h += self.ALPHA * (mh - tr.h)
        tr.vx += self.BETA * ex / dt
        tr.vy += self.BETA * ey / dt
        if rs is not None:
            tr.vs += self.BETA * rs / dt
        # Plausibilitätsgrenzen
        lim = 2.0 * self.W
        tr.vx = min(max(tr.vx, -lim), lim)
        tr.vy = min(max(tr.vy, -lim), lim)
        tr.vs = min(max(tr.vs, -1.5), 1.5)
        tr.conf = 0.5 * tr.conf + 0.5 * d.conf
        tr.t_seen = now
