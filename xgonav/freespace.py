"""Freiraum vor dem Rider aus der Bodengrenze von FloorNet.

FloorNet (floornet.py, C++-Kern) liefert je Netzspalte die Vollbildzeile, an der der Boden endet. Hier wird daraus
FreeSpace: je Spalte der Arbeitsauflösung ([freespace] width) der Anteil der Strecke bis zum Horizont, der frei ist,
um den Roll der Kamera geradegedreht, dazu Sektoren für safety(). Das Netz rechnet im eigenen Thread
(FreeSpaceWorker), wahlweise über die letzten Ausgaben beruhigt (floornet.ZeilenGlaetter). Am Rider macht der C++-Kern
alles nach dem Netz in einem Aufruf (native/freifast.cpp, FreiKern); Python rechnet dasselbe für PC und Simulator.

Es gibt keinen Ersatzweg: Fehlt das Netz oder fällt es aus, ist der Rider blind (FreeSpaceWorker.blind), dann
steht safety() still. Im Simulator liefert sim.SimFloorNet dieselben Zeilen aus der Ground Truth.
"""
from __future__ import annotations

import ctypes
import logging
import math
import threading
import time
from dataclasses import dataclass, field

import numpy as np

from . import fastlib
from .affinity import pin_thread
from .config import FreespaceCfg
from .geometry import CamGeometry

log = logging.getLogger(__name__)

_FREI_ABI = 1


@dataclass
class FreeSpace:
    sectors: list[float] = field(default_factory=list)  # 0 = blockiert direkt vor uns, 1 = frei bis Horizont
    columns: np.ndarray | None = None                   # pro Spalte, gleiche Normierung
    horizon_row: float = 0.0                            # in Arbeitsauflösung
    valid: bool = False
    # je Spalte, gleiche Normierung wie columns: darunter ist nichts messbar, dort gilt "unbekannt".
    # None = überall messbar (FloorNet). Die Karten können damit umgehen.
    known_from: np.ndarray | None = None
    # Nick (rad) und Kartenpose (x, y, th) der Aufnahme. Das Netz rechnet im eigenen Thread: das Ergebnis kommt
    # 1-3 Bilder später an, Entfernungen aus dem Nick dieses späteren Bildes streuen um Dezimeter (Nicken ±3° bei
    # 2,5 Hz). None = nicht bekannt (Tests).
    pitch_dev: float | None = None
    pose: tuple | None = None
    # Wegsumme der Merkkarte (LocalMap.odo) zur Aufnahme; None = Ergebnis gilt für die aktuelle Pose
    odo: tuple | None = None
    # Grenzzeile je Netzspalte (Vollbild), aus der columns stammt
    net_rows: np.ndarray | None = None
    # Mit net_smooth_n: Ausgabe des Netzes vor dem Glätten über die Zeit (net_rows ist dann die geglättete)
    net_rows_raw: np.ndarray | None = None
    src: str = "net"

    @property
    def center(self) -> float:
        if not self.sectors:
            return 1.0
        n = len(self.sectors)
        return min(self.sectors[n // 2 - (n % 2 == 0): n // 2 + 1])


def net_to_columns(rows: np.ndarray, horizon: float, H: int, W: int, scale: float) -> np.ndarray:
    """Grenzzeilen des Netzes (Vollbild) -> FreeSpace.columns (W Spalten, 0 = direkt vor uns, 1 = bis zum Horizont).
    Umkehrung von Zeile = H - Wert * (H - Horizont). Jede Spalte nimmt die Netzspalte, in der sie liegt: Glätten
    würde Grenzen erfinden."""
    idx = ((np.arange(W) + 0.5) * len(rows) / W).astype(int)
    return np.clip((H - np.asarray(rows, np.float32)[idx] / scale) / max(1.0, H - horizon), 0.0, 1.0).astype(np.float32)


def roll_columns(columns: np.ndarray, horizon: float, H: int, W: int, cx: float, roll_deg: float) -> np.ndarray:
    """Bodengrenze um den Roll der Kamera gedreht: Bei Roll liegt die Grenze je Spalte um (Spalte - Mitte) *
    tan(Roll) Zeilen falsch (cx = Bildmitte in Spalten der Arbeitsauflösung). Spalten ohne Treffer (frei bis zum
    Horizont) und unbekannte bleiben. Wie tools/map_replay.roll_spalten."""
    cols = np.asarray(columns, np.float32).copy()
    span = max(1.0, H - horizon)
    u = (np.arange(len(cols)) + 0.5) * (W / len(cols)) - cx
    with np.errstate(invalid="ignore"):
        hit = cols < 0.98
    cols[hit] = np.clip(cols[hit] - u[hit] * (math.tan(math.radians(roll_deg)) / span), 0.0, 0.979)
    return cols


def _p20(a: np.ndarray) -> float:
    """20-%-Quantil mit linearer Interpolation (wie np.percentile, aber ohne dessen Overhead).
    NaN-Spalten (unbekannt) zählen nicht; ganz unbekannt = 0.0 (nicht als frei melden)."""
    a = a[np.isfinite(a)]
    if not len(a):
        return 0.0
    s = np.sort(a)
    pos = 0.2 * (len(s) - 1)
    lo = int(pos)
    hi = min(lo + 1, len(s) - 1)
    return float(s[lo]) + float(s[hi] - s[lo]) * (pos - lo)      # unabhängig von der numpy-Fassung in double


def column_runs(columns) -> list[tuple[int, int]]:
    """Zusammenhängende Bereiche bekannter Spalten (Start, Ende exklusiv) – zum Zeichnen der
    Bodengrenze, die an unbekannten (NaN-)Spalten unterbrochen wird."""
    ok = np.isfinite(np.asarray(columns, float))
    runs, i, n = [], 0, len(ok)
    while i < n:
        if ok[i]:
            j = i
            while j < n and ok[j]:
                j += 1
            runs.append((i, j))
            i = j
        else:
            i += 1
    return runs


class FreeSpaceEstimator:
    """Rechnet Grenzzeilen des Netzes in FreeSpace der Arbeitsauflösung um (W x H, Faktor scale zum Vollbild).
    Die Konstanten W, H, scale nutzen auch die Karten."""

    def __init__(self, cfg: FreespaceCfg, full_size: tuple[int, int], geo: CamGeometry | None = None):
        self.cfg = cfg
        self.geo = geo
        self.W = cfg.width
        self.H = int(round(full_size[1] * cfg.width / full_size[0]))
        self.scale = full_size[0] / cfg.width
        self._edges_x: dict[int, np.ndarray] = {}
        self.rand_px = max(0, int(cfg.rand_rechts_px))   # rechter Bildrand ohne echten Inhalt (Vollbild-Pixel)

    def horizon(self, pitch_dev: float = 0.0) -> float:
        """Horizontzeile in Arbeitsauflösung, auf 20..80 % der Bildhöhe begrenzt."""
        hz_full = self.geo.horizon_row(pitch_dev) if self.geo else self.H * self.scale / 2
        return min(max(float(hz_full / self.scale), self.H * 0.2), self.H * 0.8)

    def ohne_rand(self, rows: np.ndarray) -> np.ndarray:
        """Netzzeilen, im rechten Rand NaN (unbekannt: weder Wand noch frei, keine Linie im Overlay). Ganze
        Netzspalten: auch die angeschnittene stützt sich auf den Rand."""
        rows = np.asarray(rows, np.float32)
        if self.rand_px:
            rows = rows.copy()
            rows[self.rand_ab(len(rows)):] = np.nan
        return rows

    def rand_ab(self, n: int) -> int:
        """Erste von n Netzspalten, die zum rechten Rand gehört (n = kein Rand)."""
        return max(0, int(n * (1.0 - self.rand_px / (self.W * self.scale)))) if self.rand_px else n

    def kanten(self, n: int) -> np.ndarray:
        """Spaltengrenzen der n Sektoren (konstant je Sektorzahl)."""
        ex = self._edges_x.get(n)
        if ex is None:
            ex = self._edges_x[n] = np.linspace(0, self.W, n + 1).astype(np.int32)
        return ex

    def from_net(self, rows: np.ndarray, pitch_dev: float = 0.0, roll_deg: float = 0.0) -> FreeSpace:
        """FreeSpace aus den Grenzzeilen des Netzes. roll_deg: Roll der Kamera zur Bildzeit."""
        fs = FreeSpace([1.0] * self.cfg.sectors, None, self.horizon(pitch_dev), True, None, pitch_dev)
        self.adopt_net(fs, rows, roll_deg)
        return fs

    def adopt_net(self, fs: FreeSpace, rows: np.ndarray, roll_deg: float = 0.0) -> None:
        """columns und sectors aus den Zeilen des Netzes (auch für Auswertungen auf Aufnahmen). roll_deg: Roll der
        Kamera zur Bildzeit (imu.imu_frame().roll_deg), die Grenze wird damit geradegedreht."""
        rows = self.ohne_rand(rows)
        fs.columns = net_to_columns(rows, fs.horizon_row, self.H, self.W, self.scale)
        if roll_deg and self.geo is not None:
            fs.columns = roll_columns(fs.columns, fs.horizon_row, self.H, self.W, self.geo.cx / self.scale, roll_deg)
        n = len(fs.sectors)
        ex = self.kanten(n)
        fs.sectors = [_p20(fs.columns[ex[i]:ex[i + 1]]) for i in range(n)]
        fs.known_from = None
        fs.net_rows = rows
        fs.src = "net"


class _FreiJob(ctypes.Structure):            # = FreiJob in native/freifast.cpp
    _fields_ = [(n, ctypes.c_int32) for n in ("n", "w", "nsek", "rand_ab", "glatt_n", "mit_pose")] + \
               [(n, ctypes.c_double) for n in ("h", "scale", "horizont", "roll_tan", "roll_cx", "half_h", "f", "cx",
                                               "tilt", "cam_h", "cam_fwd", "x", "y", "th", "pitch", "t")]


class FreiKern:
    """Alles nach dem Netz in einem Aufruf des C++-Kerns (native/freifast.cpp): Rand, Glätten, Spalten, Roll, Sektoren.
    Gleiches Ergebnis wie ZeilenGlaetter + FreeSpaceEstimator.from_net."""

    def __init__(self, lib, est: FreeSpaceEstimator, glatt_n: int = 0):
        self._lib, self.est, self.glatt_n = lib, est, int(glatt_n)
        self._vn = ctypes.c_int32(0)         # gefüllte Einträge im Verlauf
        self._verlauf = self._vmeta = None   # letzte Ausgaben und ihre (x, y, th, pitch, t), neueste zuerst
        lib.frei_schritt.restype = ctypes.c_int
        lib.frei_schritt.argtypes = [ctypes.POINTER(_FreiJob), *[ctypes.c_void_p] * 3, ctypes.POINTER(ctypes.c_int32),
                                     *[ctypes.c_void_p] * 4]

    @classmethod
    def neu(cls, est: FreeSpaceEstimator, glatt_n: int = 0) -> "FreiKern | None":
        """None ohne Bibliothek, bei falscher ABI-Nummer oder [freespace] native = false: dann rechnet Python."""
        lib = fastlib.load() if est.cfg.native else None
        return cls(lib, est, glatt_n) if fastlib.check_abi(lib, "frei_abi", _FREI_ABI) else None

    def reset(self) -> None:
        self._vn.value = 0

    def schritt(self, netz: np.ndarray, pose, pitch_dev: float, t: float, roll_deg: float = 0.0) -> FreeSpace:
        """Zeilen des Netzes -> FreeSpace. ValueError bei ungültigen Zeilen."""
        est, geo = self.est, self.est.geo
        netz = np.ascontiguousarray(netz, np.float32)
        n, nsek = len(netz), est.cfg.sectors
        if self._verlauf is None or self._verlauf.shape[1] != n:
            k = max(1, self.glatt_n - 1)
            self._verlauf, self._vmeta = np.empty((k, n), np.float32), np.empty((k, 5))
            self._vn.value = 0
        hor = est.horizon(pitch_dev)
        j = _FreiJob(n=n, w=est.W, nsek=nsek, rand_ab=est.rand_ab(n), glatt_n=self.glatt_n,
                     mit_pose=int(pose is not None and geo is not None), h=est.H, scale=est.scale, horizont=hor,
                     pitch=pitch_dev, t=t)
        if geo is not None:
            j.half_h, j.f, j.cx, j.tilt = geo.H / 2, geo.f, geo.cx, math.radians(geo.tilt_deg)
            j.cam_h, j.cam_fwd = geo.cam_h, geo.cam_fwd
            j.roll_tan, j.roll_cx = math.tan(math.radians(roll_deg)), geo.cx / est.scale
        if pose is not None:
            j.x, j.y, j.th = pose
        rows, spalten, sek = np.empty(n, np.float32), np.empty(est.W, np.float32), np.empty(nsek)
        if self._lib.frei_schritt(ctypes.byref(j), netz.ctypes.data, self._verlauf.ctypes.data, self._vmeta.ctypes.data,
                                  ctypes.byref(self._vn), est.kanten(nsek).ctypes.data, rows.ctypes.data,
                                  spalten.ctypes.data, sek.ctypes.data) != 0:
            raise ValueError("FloorNet liefert ungültige Zeilen")
        return FreeSpace(sek.tolist(), spalten, hor, True, None, pitch_dev, net_rows=rows,
                         net_rows_raw=netz if self.glatt_n > 1 else None)


class FreeSpaceWorker:
    """FloorNet in eigenem Thread, nach dem Muster des DetectorWorker: offer() legt den neuesten Auftrag ab (ein
    älterer, noch nicht begonnener wird ersetzt), poll() holt das neueste fertige Ergebnis. Ohne Thread
    (threaded = false, Simulator und Tests) rechnet compute() im Aufrufer.

    net: Objekt mit run(bgr) -> Grenzzeile je Netzspalte (Vollbild), FloorNet oder sim.SimFloorNet. None oder ein
    Fehler im Netz: blind, ab dann kein Ergebnis mehr (safety() steht still)."""

    def __init__(self, est: FreeSpaceEstimator, net, cpus=None, net_smooth_n: int = 0):
        self.est = est
        self.net = net
        self.blind = net is None
        self._net_lock = threading.Lock()  # set_net tauscht das Netz nie während run
        self.kern = FreiKern.neu(est, net_smooth_n)      # C++; None = Python
        self.smooth = None                 # Kante über die Zeit beruhigen (Python-Weg)
        if net_smooth_n > 1 and self.kern is None:
            from .floornet import ZeilenGlaetter
            self.smooth = ZeilenGlaetter(net_smooth_n)
        self.net_ms = 0.0                  # gleitendes Mittel der Rechenzeit
        self.cpus = list(cpus or [])
        self._cond = threading.Condition()
        self._job = None
        self._result: FreeSpace | None = None
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self.busy = False

    def start(self) -> None:
        self._thread = threading.Thread(target=self._run, name="freespace", daemon=True)
        self._thread.start()

    def close(self) -> None:
        self._stop.set()
        with self._cond:
            self._cond.notify_all()
        if self._thread:
            self._thread.join(timeout=2)
        if self.net is not None and hasattr(self.net, "close") and not (self._thread and self._thread.is_alive()):
            self.net.close()

    def set_net(self, net):
        """Netz tauschen (Bodenmodell aus dem Web wechseln): wartet ein laufendes run ab, dann gilt das neue Netz
        ab dem nächsten Auftrag, das Glätten beginnt neu. Gibt das alte Netz zurück (der Aufrufer schließt es)."""
        with self._net_lock:
            alt, self.net = self.net, net
            self.blind = net is None
            self.reset()
        return alt

    def reset(self) -> None:
        """Glätten neu beginnen (nach Kamerastart, Aufstehen, geänderter Belichtung)."""
        for g in (self.kern, self.smooth):
            if g is not None:
                g.reset()

    @staticmethod
    def job(bgr, pitch_dev: float, pose=None, t: float | None = None, roll_deg: float = 0.0, odo=None) -> tuple:
        """pose: Kartenpose zum Bild, wird dem Ergebnis mitgegeben. t: Aufnahmezeit (s, monoton), für das Glätten.
        roll_deg: Roll der Kamera zur Bildzeit. odo: Wegsumme der Merkkarte zum Bild (FreeSpace.odo)."""
        return (bgr, pitch_dev, pose, time.monotonic() if t is None else t, roll_deg, odo)

    def offer(self, *a, **k) -> None:
        """Auftrag für den Thread, Argumente wie job()."""
        with self._cond:
            self._job = self.job(*a, **k)
            self._cond.notify()

    def poll(self) -> FreeSpace | None:
        with self._cond:
            r, self._result = self._result, None
            return r

    def _run(self) -> None:
        if self.cpus:
            pin_thread(self.cpus, "Bodenmodell")
        while not self._stop.is_set():
            with self._cond:
                while self._job is None and not self._stop.is_set():
                    self._cond.wait(0.1)
                if self._stop.is_set():
                    return
                job, self._job = self._job, None
            self.busy = True
            fs = self.compute(job)
            self.busy = False
            if fs is not None:
                with self._cond:
                    self._result = fs

    def _python(self, roh: np.ndarray, pose, pitch_dev: float, t: float, roll_deg: float) -> FreeSpace:
        """Wie FreiKern.schritt, für PC und Simulator; beide Wege gleich ändern (tests/test_freifast.py)."""
        if not np.isfinite(roh).all():
            raise ValueError("FloorNet liefert ungültige Zeilen")
        rows = self.est.ohne_rand(roh)              # vor dem Glätten: sonst wandert der Rand beim Drehen ins Bild
        if self.smooth is not None:
            rows = self.smooth.glaetten(rows, pose, pitch_dev, t, self.est.geo)
        fs = self.est.from_net(rows, pitch_dev, roll_deg)
        if self.smooth is not None:
            fs.net_rows_raw = roh
        return fs

    def compute(self, job: tuple) -> FreeSpace | None:
        """Ein Auftrag (job()): Netz rechnen, glätten, in FreeSpace umrechnen. None, wenn blind."""
        if self.net is None:
            return None
        bgr, pitch_dev, pose, t, roll_deg, odo = job
        t0 = time.perf_counter()
        with self._net_lock:
            if self.net is None:
                return None
            try:
                rows = np.asarray(self.net.run(bgr), np.float32)
                if self.kern is not None:
                    fs = self.kern.schritt(rows, pose, pitch_dev, t, roll_deg)
                else:
                    fs = self._python(rows, pose, pitch_dev, t, roll_deg)
                fs.pose, fs.odo = pose, odo
            except Exception:
                log.exception("FloorNet fehlgeschlagen: blind, der Rider fährt nicht mehr selbst")
                self.net = None
                self.blind = True
                return None
        ms = (time.perf_counter() - t0) * 1000
        self.net_ms = 0.8 * self.net_ms + 0.2 * ms if self.net_ms else ms
        return fs
