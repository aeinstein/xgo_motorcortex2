"""Wiedererkannte Stellen: Wie weit liegt der Kurs der Raumkarte daneben? Misst und meldet.

Der Kurs (Gier der IMU) läuft beim Fahren langsam weg, nach 80 s Bogenfahrt um ~3,5° (Fahrt 20261222-152221). Steht
der Rider später wieder etwa am selben Ort und schaut in dieselbe Richtung, sieht er dieselben Dinge. Aus dem
Bildpaar folgt die Drehung zwischen beiden Blicken; der Unterschied zur Drehung laut Karte ist der Kursfehler, der
sich seitdem angesammelt hat. Hier bleiben Karte und Pose unberührt: Das Ergebnis steht im Log und in GET /status
(wiedersehen). Mit [wiedersehen] zeichnen verteilt nachzeichnen.py den Fehler und zeichnet die Karte neu (Stufe 2).

  Stelle     Graubild mit Pose, Nick und Roll, wo es noch keine gibt (neu_m, neu_deg).
  Vergleich  höchstens alle takt_s und erst nach weg_m oder weg_deg Bewegung: aktuelles Bild gegen die beste Stelle,
             die älter als alter_s ist, näher als dist_m liegt und höchstens win_deg anders schaut.
  Messung    SIFT-Merkmale beider Bilder, Strahlen mit Nick und Roll der IMU in Lotrichtung gedreht. Die Kamera
             bewegt sich eben: gesucht sind Kursunterschied und Richtung des Wegs, dazu ein kleiner Nick-/Roll-Rest
             (REST_DEG, sonst bis 1,8° daneben). Erst Raster, dann Gauß-Newton mit robuster Grenze.

Nachgerechnet am PC (2026-12-22, zwei Fahrten, tools/wiedersehen_replay.py): am selben Ort (< 0,3 m, < 15°) ~0,1°,
bei 0,3–0,8 m ~0,6° (ein Raum); ab ~20° Blickunterschied unbrauchbar. In die Gegenrichtung erkennt er nichts.

Rechenzeit: Gerechnet wird in einem eigenen Prozess (python -m xgonav.wiedersehen, ein Faden, niedrigste Priorität,
[cpu] freespace_cpus). In einem Faden von xgonav hielte die Rechnung die Python-Sperre und die OpenCV-Fäden der
Bildschleife auf. In der Bildschleife: ein paar Vergleiche je Regelschritt und höchstens alle takt_s ein Graubild
(~1 ms). Je Vergleich am CM4 0,5–0,9 s (SIFT 425 ms je Bild, Zuordnung 81 ms, gemessen im Liegen ohne Bildverarbeitung).
Speicher im Prozess: 0,3 MB je Stelle, nach dem ersten Vergleich ~0,14 MB.
"""
from __future__ import annotations

import logging
import math
import os
import pickle
import queue
import subprocess
import sys
import threading
import time
from dataclasses import dataclass, field

import cv2
import numpy as np

from .mathe import wrap
from .orten import Archiv, Lage

log = logging.getLogger(__name__)

REST_DEG = 0.4          # erlaubter Nick-/Roll-Rest der IMU zwischen beiden Bildern (1 sigma)
VOR_DEG = 3.0           # Vorgabe des Kursfehlers (1 sigma): hält die Rechnung, wenn das Bild ihn nicht festlegt
RAUSCH = 0.0015         # Winkelrauschen eines Merkmals (rad), ~0,5 px
TREFFER = 0.004         # Strahl passt (rad), ~1,2 px
SCHNELL_M_S, SCHNELL_DPS = 1.0, 300.0   # schneller fährt und dreht er nicht: mehr ist ein Sprung der Pose


@dataclass
class Blick:
    """Ein Bild mit seiner Kameralage. pose = (x, y, Kurs rad) der Raumkarte zur Bildzeit."""
    t: float
    pose: tuple
    pitch_dev: float                 # Nick gegen die Referenzlage (rad, + = schaut höher)
    roll_deg: float                  # IMU-Roll (+ = rechts tief)
    f: float
    cx: float
    cy: float
    tilt_deg: float
    rand_px: int = 0                 # rechter Bildrand, der nicht zählt ([freespace] rand_rechts_px)
    cam_h: float = 0.12              # Kamera über dem Boden und vor der Radachse (m), nur für orten.py
    cam_fwd: float = 0.0


@dataclass
class Messung:
    ok: bool
    grund: str
    t: float = 0.0                   # Bildzeit des neuen Blicks
    alter_s: float = 0.0             # so alt war die Stelle
    kursfehler_deg: float | None = None   # Karte minus Bild seit der Stelle, + = Karte zu weit links gedreht
    treffer: int = 0
    paare: int = 0
    sigma_deg: float | None = None
    dist_m: float = 0.0
    blick_deg: float = 0.0
    ms: float = 0.0
    t_alt: float = 0.0               # Bildzeit der Stelle
    bild_deg: float = 0.0            # Drehung seit der Stelle laut Bild (gilt unabhängig von der Karte)


# ---------------------------------------------------------------- Rechnung (läuft im eigenen Prozess)
def merkmale(gray: np.ndarray, n: int, rand_px: int = 0) -> tuple[np.ndarray, np.ndarray]:
    """SIFT: Bildpunkte (N x 2) und Deskriptoren (N x 128, u8: SIFT liefert ganze Zahlen 0..255). Ausgelassen: rechter
    Rand und die untersten 40 Zeilen (Boden direkt vor den Rädern)."""
    g = cv2.createCLAHE(3, (8, 8)).apply(gray)
    h, w = g.shape
    m = np.zeros_like(g)
    m[4:h - 40, 4:w - max(4, rand_px + 6)] = 255
    kp, d = cv2.SIFT_create(n, contrastThreshold=0.01).detectAndCompute(g, m)
    if d is None or not len(kp):
        return np.zeros((0, 2)), np.zeros((0, 128), np.uint8)
    return np.array([k.pt for k in kp], float), d.astype(np.uint8)


def zuordnen(da: np.ndarray, db: np.ndarray, ratio: float = 0.8) -> tuple[np.ndarray, np.ndarray]:
    """Eindeutige Paare (Indizes in a und b), jedes Merkmal von b höchstens einmal."""
    if len(da) < 2 or len(db) < 2:
        return np.zeros(0, int), np.zeros(0, int)
    best = {}
    for p in cv2.BFMatcher(cv2.NORM_L2).knnMatch(da.astype(np.float32), db.astype(np.float32), k=2):
        if len(p) == 2 and p[0].distance < ratio * p[1].distance:
            m = p[0]
            if m.trainIdx not in best or m.distance < best[m.trainIdx].distance:
                best[m.trainIdx] = m
    return (np.array([m.queryIdx for m in best.values()], int), np.array([m.trainIdx for m in best.values()], int))


def strahlen(b: Blick, uv: np.ndarray) -> np.ndarray:
    """Bildpunkte -> Einheitsstrahlen (x vor, y links, z hoch), Nick und Roll herausgerechnet, Kurs nicht.
    Kameramodell wie startbild.kamera()."""
    e = math.radians(b.tilt_deg) + b.pitch_dev
    ro = math.radians(b.roll_deg)
    z = np.array([math.cos(e), 0.0, math.sin(e)])
    x = np.array([0.0, -1.0, 0.0])
    y = np.cross(z, x)
    x, y = math.cos(ro) * x + math.sin(ro) * y, -math.sin(ro) * x + math.cos(ro) * y
    v = np.c_[(uv[:, 0] - b.cx) / b.f, (uv[:, 1] - b.cy) / b.f, np.ones(len(uv))] @ np.stack([x, y, z])
    return v / np.linalg.norm(v, axis=1)[:, None]


def _rest(a: np.ndarray, b: np.ndarray, psi, phi, rx=0.0, ry=0.0) -> np.ndarray:
    """Winkelabstand (rad) jedes Strahlpaars von der Epipolarebene. psi: Kursunterschied, phi: Richtung des Wegs,
    rx/ry: Lagerest; alle (S, 1), Ergebnis (S, N)."""
    bx, by, bz = b[:, 0] + ry * b[:, 2], b[:, 1] - rx * b[:, 2], b[:, 2] + rx * b[:, 1] - ry * b[:, 0]
    c, s = np.cos(psi), np.sin(psi)
    x, y = c * bx - s * by, s * bx + c * by
    tx, ty = np.cos(phi), np.sin(phi)
    n = (a[:, 1] * bz - a[:, 2] * y) * tx + (a[:, 2] * x - a[:, 0] * bz) * ty
    # Nahe der Wegrichtung (Epipol) ist jeder Abstand klein; durch den Sinus geteilt, aber begrenzt
    return n / np.maximum(np.sqrt(np.maximum(1.0 - (a[:, 0] * tx + a[:, 1] * ty) ** 2, 0.0)), 0.08)


def kurs_aus_paaren(a: np.ndarray, b: np.ndarray, vor: float, weit_deg: float) -> tuple[float, int, float]:
    """Kursunterschied (rad) aus Strahlpaaren (a alt, b neu), Zahl der Treffer, Unsicherheit (rad).
    vor: Kursunterschied laut Karte (rad), gesucht wird ±weit_deg darum."""
    # grob: Kurs in 0,3°, Wegrichtung in 6°
    psi = vor + np.radians(np.arange(-weit_deg, weit_deg + 0.01, 0.3))
    phi = np.radians(np.arange(0.0, 180.0, 6.0))
    guete = np.array([(1.0 / (1.0 + (_rest(a, b, psi[:, None], p) / 0.006) ** 2) ** 2).sum(1) for p in phi])
    start = psi[np.unravel_index(guete.argmax(), guete.shape)[1]]
    # fein: Gauß-Newton über (Kurs, Wegrichtung, zwei Lagereste) aus 12 Wegrichtungen zugleich
    q = np.zeros((12, 4))
    q[:, 0], q[:, 1] = start, np.radians(np.arange(0, 180, 15.0))
    vorg = np.array([1 / math.radians(VOR_DEG) ** 2, 1e-3, 1 / math.radians(REST_DEG) ** 2, 1 / math.radians(REST_DEG) ** 2])
    H = None

    def res(p):
        return _rest(a, b, p[:, :1], p[:, 1:2], p[:, 2:3], p[:, 3:4])
    for it in range(12):
        r = res(q)
        g = max(0.0025, 0.006 * 0.6 ** it)
        w = 1.0 / (1.0 + (r / g) ** 2) ** 2 / RAUSCH ** 2
        J = np.stack([(res(q + d) - r) / 1e-6 for d in np.eye(4) * 1e-6], 2)
        H = np.einsum("snk,sn,snl->skl", J, w, J) + np.diag(vorg)
        grad = np.einsum("snk,sn->sk", J, w * r)
        ab = q.copy()
        ab[:, 0] -= vor
        ab[:, 1] = 0.0
        q -= np.clip(np.linalg.solve(H, (grad + vorg * ab)[..., None])[..., 0], -0.1, 0.1)
    r = res(q)
    k = int((1.0 / (1.0 + (r / 0.0025) ** 2) ** 2).sum(1).argmax())
    return float(q[k, 0]), int((np.abs(r[k]) < TREFFER).sum()), float(math.sqrt(np.linalg.inv(H[k])[0, 0]))


class Rechner:
    """Bilder und Merkmale der Stellen, Vergleich. Läuft im eigenen Prozess (main), in Werkzeugen und Tests direkt."""

    def __init__(self, cfg):
        self.cfg = cfg
        self._st: dict[int, list] = {}       # Nummer -> [Blick, Graubild | None, Punkte, Deskriptoren]
        self.archiv = Archiv(cfg)            # Stellen früherer Fahrten auf dieser Karte (orten.py)

    def merken(self, nr: int, gray: np.ndarray, b: Blick) -> None:
        self._st[nr] = [b, gray, None, None]

    def leer(self) -> None:
        self._st.clear()

    def karte(self, map_id: str, datei: str) -> Lage:
        self.archiv.karte(map_id, datei)
        return Lage("archiv", True, archiv=len(self.archiv.orte))

    def uebernehmen(self, posen: dict) -> Lage:
        """Die Fahrt ist zu Ende oder die Karte gesperrt: Stellen ins Archiv, mit ihrer letzten Pose."""
        self.posen(posen)
        neu = [tuple(self._st[nr]) for nr in sorted(posen) if nr in self._st]
        self._st.clear()
        grund = self.archiv.uebernehmen(neu)
        return Lage("archiv", not grund, grund=grund, treffer=len(neu), archiv=len(self.archiv.orte))

    def orten(self, gray: np.ndarray, b: Blick, nahe) -> Lage:
        return self.archiv.orten(gray, b, nahe)

    def umriss(self, karte: tuple, rc, scan, pose: tuple, stuetzen: list) -> Lage:
        return self.archiv.umriss(karte, rc, scan, pose, stuetzen)

    def arbeit(self) -> bool:
        return self.archiv.arbeit()

    def posen(self, neu: dict) -> None:
        """Die Karte wurde neu gezeichnet: neue Pose je Stelle (nur Vorgabe der Suche)."""
        for nr, p in neu.items():
            if nr in self._st:
                self._st[nr][0].pose = p

    def vergleich(self, nr: int, gray: np.ndarray, b: Blick) -> Messung:
        t0 = time.perf_counter()
        c, s = self.cfg, self._st.get(nr)
        if s is None:
            return Messung(False, "Stelle fehlt", b.t)
        a = s[0]
        if s[2] is None:                     # Merkmale erst beim ersten Wiedersehen; das Graubild ist dann übrig
            s[2], s[3] = merkmale(s[1], c.features, a.rand_px)
            s[1] = None
        uv, d = merkmale(gray, c.features, b.rand_px)
        ia, ib = zuordnen(s[3], d)
        vor = wrap(b.pose[2] - a.pose[2])
        m = Messung(False, "", b.t, b.t - a.t, t_alt=a.t, paare=len(ia), blick_deg=math.degrees(vor),
                    dist_m=math.hypot(b.pose[0] - a.pose[0], b.pose[1] - a.pose[1]))
        if len(ia) < c.min_treffer:
            m.grund = "zu wenig Paare"
        else:
            psi, m.treffer, sig = kurs_aus_paaren(strahlen(a, s[2][ia]), strahlen(b, uv[ib]), vor, c.max_deg)
            m.kursfehler_deg, m.sigma_deg = math.degrees(wrap(vor - psi)), math.degrees(sig)
            m.bild_deg = math.degrees(psi)
            if m.treffer < c.min_treffer or m.treffer < c.min_anteil * len(ia):
                m.grund = "zu wenig Treffer"
            elif m.sigma_deg > c.max_sigma_deg:
                m.grund = "zu unsicher"
            elif abs(m.kursfehler_deg) > c.max_deg - 0.5:
                m.grund = "am Rand des Suchbereichs"
            else:
                m.ok, m.grund = True, "gemessen"
        m.ms = 1000 * (time.perf_counter() - t0)
        return m


ANTWORT = ("vergleich", "karte", "uebernehmen", "orten", "umriss")      # diese Aufträge liefern eine Messung oder Lage


# ---------------------------------------------------------------- Anbindung an xgonav
class Prozess:
    """Rechner im eigenen Prozess. Ein Faden reicht Aufträge durch, die Bildschleife wartet nie. Der Prozess startet
    beim ersten Auftrag und endet, wenn seine Eingabe schließt (auch wenn xgonav abstürzt)."""

    def __init__(self, cfg, cpus=None):
        self.cfg, self.cpus = cfg, list(cpus or [])
        self.fehler: str | None = None
        self._q: queue.Queue = queue.Queue(maxsize=4)
        self._out: queue.Queue = queue.Queue()
        self._orte: queue.Queue = queue.Queue()
        self._p: subprocess.Popen | None = None
        self._th: threading.Thread | None = None
        self._zu = False

    def auftrag(self, art: str, *args) -> bool:
        if self.fehler is not None or self._zu:
            return False
        if self._th is None:
            self._th = threading.Thread(target=self._run, name="wiedersehen", daemon=True)
            self._th.start()
        try:
            self._q.put_nowait((art,) + args)
        except queue.Full:
            return False
        return True

    def poll(self) -> Messung | None:
        try:
            return self._out.get_nowait()
        except queue.Empty:
            return None

    def poll_ort(self) -> Lage | None:
        try:
            return self._orte.get_nowait()
        except queue.Empty:
            return None

    def _run(self) -> None:
        try:
            wurzel = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
            env = dict(os.environ, PYTHONPATH=os.pathsep.join(filter(None, [wurzel, os.environ.get("PYTHONPATH")])))
            for k in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS"):
                env[k] = "1"
            self._p = p = subprocess.Popen([sys.executable, "-m", "xgonav.wiedersehen"], stdin=subprocess.PIPE,
                                           stdout=subprocess.PIPE, env=env)
            _senden(p.stdin, (self.cfg, self.cpus))
            while True:
                job = self._q.get()
                if job is None:
                    break
                _senden(p.stdin, job)
                if job[0] in ANTWORT:
                    e = pickle.load(p.stdout)
                    (self._out if isinstance(e, Messung) else self._orte).put(e)
        except (OSError, EOFError, ValueError, pickle.PickleError) as e:
            if not self._zu:
                self.fehler = "Rechenprozess beendet (%s)" % (e or type(e).__name__)
                log.error("Wiedersehen: %s, bis zum Neustart aus", self.fehler)
        finally:
            if self._p is not None:
                try:
                    self._p.stdin.close()
                except OSError:
                    pass

    def close(self) -> None:
        """Beenden, ohne auf eine laufende Rechnung zu warten: Es ist der eigene Prozess, er hält nichts Bleibendes."""
        self._zu = True
        try:
            self._q.put_nowait(None)
        except queue.Full:
            pass
        if self._p is not None:
            self._p.terminate()
            try:
                self._p.wait(timeout=2)
            except subprocess.TimeoutExpired:
                self._p.kill()
        if self._th is not None:
            self._th.join(timeout=1)


class Direkt:
    """Dieselbe Schnittstelle ohne Prozess (Werkzeuge, Tests): Der Vergleich ist sofort fertig."""
    fehler = None

    def __init__(self, cfg):
        self.r, self._out, self._orte = Rechner(cfg), [], []

    def auftrag(self, art: str, *args) -> bool:
        e = getattr(self.r, art)(*args)
        if e is not None:
            (self._out if isinstance(e, Messung) else self._orte).append(e)
        return True

    def poll(self) -> Messung | None:
        return self._out.pop(0) if self._out else None

    def poll_ort(self) -> Lage | None:
        return self._orte.pop(0) if self._orte else None

    def close(self) -> None:
        pass


@dataclass
class _Stelle:
    nr: int
    t: float
    pose: tuple


@dataclass
class Wiedersehen:
    """Auswahl in der Bildschleife: wann eine Stelle gemerkt und wann verglichen wird."""
    cfg: object
    rechner: object
    stellen: list = field(default_factory=list)
    n: int = 0                               # Vergleiche
    n_ok: int = 0
    letzte: Messung | None = None            # letzter Vergleich
    letzte_ok: Messung | None = None         # letzte gültige Messung

    def __post_init__(self):
        self._nr = 0
        self._t = -1e9
        self._pose: tuple | None = None      # (t, x, y, Kurs) des letzten Schritts
        self._karte = None
        self._verglichen: tuple | None = None
        self._offen = False                  # Vergleich läuft
        self._gen = 0
        self._gen_offen = 0
        self._voll = False
        self.archiv_n = 0                    # Stellen im Archiv (orten.py), laut letzter Antwort
        self.ort_offen = False               # Lagebestimmung läuft
        self._archiv_karte: str | None = None
        self._nachholen: list = []           # Aufträge, für die in der Warteschlange kein Platz war

    # ---- Archiv (orten.py) -------------------------------------------------------------------------------------
    def _sicher(self, *job) -> None:
        """Auftrag, der nicht verloren gehen darf: sonst beim nächsten antwort()."""
        if self._nachholen or not self.rechner.auftrag(*job):
            self._nachholen.append(job)

    def karte_setzen(self, map_id: str, datei: str) -> None:
        """Je Regelschritt (ein Vergleich): Das Archiv gehört zu genau dieser Karte."""
        if map_id != self._archiv_karte:
            if self._karte is not None and self._karte != map_id:
                self.leer("andere Karte", behalten=False)
                self._karte = map_id
            self._archiv_karte, self.archiv_n = map_id, 0
            self._sicher("karte", map_id, datei)

    def orten(self, gray, blick, nahe) -> bool:
        if self.ort_offen or self._nachholen or not self.rechner.auftrag("orten", gray, blick, nahe):
            return False
        self.ort_offen = True
        return True

    def umriss(self, *a) -> bool:
        """Bodengrenze rundum in der Karte suchen (orten.Archiv.umriss); Antwort wie bei orten()."""
        if self.ort_offen or not self.rechner.auftrag("umriss", *a):
            return False
        self.ort_offen = True
        return True

    def antwort(self) -> Lage | None:
        """Je Regelschritt: Nachgeholtes abschicken; fertige Lagebestimmung oder None."""
        while self._nachholen and self.rechner.auftrag(*self._nachholen[0]):
            self._nachholen.pop(0)
        l = self.rechner.poll_ort()
        if l is None:
            return None
        self.archiv_n = l.archiv
        if l.art == "ort":
            self.ort_offen = False
            return l
        if not l.ok:
            log.warning("Orte: %d Stellen nicht ins Archiv übernommen: %s", l.treffer, l.grund)
        else:
            log.info("Orte: %d Stellen im Archiv%s", l.archiv, ", %d neu" % l.treffer if l.treffer else "")
        return None

    def leer(self, grund: str, behalten: bool = True) -> None:
        """Die Stellen dieser Fahrt sind vorbei: Ihre Posen passen nicht mehr zu den künftigen. behalten: In der Karte
        stimmen sie noch, ab ins Archiv."""
        if self.stellen:
            behalten = behalten and self._archiv_karte is not None
            log.info("Wiedersehen: %d Stellen %s (%s)", len(self.stellen), "ins Archiv" if behalten else "verworfen", grund)
            if behalten:
                self._sicher("uebernehmen", {s.nr: s.pose for s in self.stellen})
            else:
                self._leeren_offen = not self.rechner.auftrag("leer")
        self.stellen, self._verglichen, self._voll = [], None, False
        if self.bei_leer is not None:
            self.bei_leer()
        self._pose = None
        self._gen += 1                       # Ergebnis eines noch laufenden Vergleichs gilt nicht mehr

    def vergessen(self, grund: str) -> None:
        """Wie leer(), aber aus einem fremden Faden (Web): gilt ab dem nächsten schritt()."""
        self._vergessen = grund

    def versetzt(self, pose_bei, t: float, pose: tuple) -> None:
        """Die Karte wurde neu gezeichnet: Stellen und eigene Pose mitnehmen. pose_bei(t) = neue Pose zur Zeit t."""
        for s in self.stellen:
            s.pose = pose_bei(s.t)
        self._pose = (t,) + tuple(pose)
        self._verglichen = tuple(pose)
        self.rechner.auftrag("posen", {s.nr: s.pose for s in self.stellen})

    bei_leer = None                          # App: Mitschreiben zum Neuzeichnen beginnt dann auch neu
    _vergessen = None
    _leeren_offen = False                    # Warteschlange war voll: Bilder der alten Stellen noch im Prozess

    def _lage(self, pose: tuple) -> list:
        """Je Stelle Abstand (m), Unterschied der Blickrichtung (Grad) und die Stelle selbst."""
        return [(math.hypot(pose[0] - s.pose[0], pose[1] - s.pose[1]),
                 abs(math.degrees(wrap(pose[2] - s.pose[2]))), s) for s in self.stellen]

    def _kandidat(self, t: float, pose: tuple, lage: list):
        """Stelle, mit der hier verglichen werden soll, oder None (keine, hier schon verglichen, Vergleich läuft)."""
        c, v = self.cfg, self._verglichen
        if self._offen or not (v is None or math.hypot(pose[0] - v[0], pose[1] - v[1]) >= c.weg_m
                               or abs(wrap(pose[2] - v[2])) >= math.radians(c.weg_deg)):
            return None
        # nah und gleiche Blickrichtung zählt am meisten; sonst die ältere (mehr angesammelter Fehler)
        kand = [(d / c.dist_m + w / c.win_deg - min(1.0, (t - s.t) / 60.0), s.nr, s) for d, w, s in lage
                if d < c.dist_m and w < c.win_deg and t - s.t > c.alter_s]
        return min(kand)[2] if kand else None

    def steht_aus(self, t: float, pose: tuple) -> bool:
        """Läuft ein Vergleich, oder kommt an dieser Pose gleich noch einer? (home wartet darauf am Vorpunkt)"""
        return self.rechner.fehler is None and (self._offen or self._kandidat(t, pose, self._lage(pose)) is not None)

    def schritt(self, t: float, pose: tuple, rate_dps: float, karte, bild) -> Messung | None:
        """Je Regelschritt, nur balancierend und mit gültiger Pose. pose zur Bildzeit; karte: Kennung der Raumkarte;
        bild(): (Graubild, Blick) des aktuellen Bilds oder None (zu dunkel), nur bei Bedarf gerufen. Rückgabe: ein
        fertiger Vergleich."""
        c = self.cfg
        erg = self._ergebnis()
        if self._vergessen is not None:
            grund, self._vergessen = self._vergessen, None
            self.leer(grund)
        if self._karte != karte:
            self.leer("andere Karte", behalten=False)
            self._karte = karte
        # Sprung = mehr, als er in der Zeit seit dem letzten Schritt gefahren sein kann (Schritte können aussetzen:
        # Fahrt 20261222-152221, 2,4 s Lücke mit 133° Drehung)
        p0, self._pose = self._pose, (t,) + tuple(pose)
        if p0 is not None:
            dt = max(0.0, t - p0[0])
            if (math.hypot(pose[0] - p0[1], pose[1] - p0[2]) > c.sprung_m + SCHNELL_M_S * dt
                    or abs(wrap(pose[2] - p0[3])) > math.radians(c.sprung_deg + SCHNELL_DPS * dt)):
                self.leer("Pose gesprungen")
                self._pose = (t,) + tuple(pose)
        if t - self._t < c.takt_s or rate_dps > c.max_rate_dps or self.rechner.fehler is not None:
            return erg
        if self._leeren_offen:
            self._leeren_offen = not self.rechner.auftrag("leer")
            return erg
        lage = self._lage(pose)
        neu = not self._voll and not any(d < c.neu_m and w < c.neu_deg for d, w, _ in lage)
        alt = self._kandidat(t, pose, lage)
        if not neu and alt is None:
            return erg
        self._t = t
        b = bild()
        if b is None:
            return erg
        gray, blick = b
        if alt is not None and self.rechner.auftrag("vergleich", alt.nr, gray, blick):
            self._verglichen, self._offen, self._gen_offen = pose, True, self._gen
        if neu and self.rechner.auftrag("merken", self._nr, gray, blick):
            self.stellen.append(_Stelle(self._nr, t, pose))
            self._nr += 1
            if len(self.stellen) >= c.max_stellen:
                self._voll = True
                log.warning("Wiedersehen: %d Stellen gemerkt, keine weiteren", len(self.stellen))
        return erg

    def _ergebnis(self) -> Messung | None:
        m = self.rechner.poll()
        if m is None:
            return None
        self._offen = False
        if self._gen_offen != self._gen:
            return None
        self.n += 1
        self.letzte = m
        if m.ok:
            self.n_ok += 1
            self.letzte_ok = m
            log.info("Wiedersehen: Kurs der Karte %+.1f° ±%.1f° daneben seit %.0f s (%d von %d Paaren, %.2f m, %+.0f° "
                     "Blick, %.0f ms)", m.kursfehler_deg, m.sigma_deg, m.alter_s, m.treffer, m.paare, m.dist_m,
                     m.blick_deg, m.ms)
        else:
            log.info("Wiedersehen: keine Messung, %s (Stelle %.0f s alt, %d von %d Paaren, %.2f m, %+.0f° Blick, "
                     "%.0f ms)", m.grund, m.alter_s, m.treffer, m.paare, m.dist_m, m.blick_deg, m.ms)
        return m

    def info(self) -> dict:
        m = self.letzte_ok
        return {"stellen": len(self.stellen), "archiv": self.archiv_n, "voll": self._voll, "vergleiche": self.n, "gut": self.n_ok,
                "fehler": self.rechner.fehler, "grund": None if self.letzte is None else self.letzte.grund,
                "ms": None if self.letzte is None else round(self.letzte.ms),
                "letztes": None if m is None else {
                    "t": round(m.t, 1), "kursfehler_deg": round(m.kursfehler_deg, 2), "sigma_deg": round(m.sigma_deg, 2),
                    "alter_s": round(m.alter_s), "treffer": m.treffer, "dist_m": round(m.dist_m, 2),
                    "blick_deg": round(m.blick_deg, 1)}}

    def close(self) -> None:
        self.rechner.close()


def _senden(f, x) -> None:
    pickle.dump(x, f, protocol=pickle.HIGHEST_PROTOCOL)
    f.flush()


def main() -> int:
    """Rechenprozess: Aufträge von stdin, Messungen nach stdout, beide als pickle vom eigenen Elternprozess."""
    ein, aus = sys.stdin.buffer, sys.stdout.buffer
    cfg, cpus = pickle.load(ein)
    cv2.setNumThreads(1)
    if hasattr(os, "nice"):
        os.nice(19)
    if cpus and hasattr(os, "sched_setaffinity"):
        try:
            os.sched_setaffinity(0, set(cpus))
        except OSError:
            pass
    r = Rechner(cfg)
    q: queue.Queue = queue.Queue()

    def lesen() -> None:
        while True:
            try:
                q.put(pickle.load(ein))
            except (EOFError, OSError):
                q.put(None)
                return
    threading.Thread(target=lesen, daemon=True).start()
    fehler = (cv2.error, np.linalg.LinAlgError, ValueError, IndexError)     # ein schlechtes Bild beendet nichts
    zu_tun = True
    while True:
        try:
            job = q.get(block=not zu_tun)
        except queue.Empty:                          # nichts gefragt: Vorarbeit am Archiv, ein Stück (< 1 s) nach dem anderen
            try:
                zu_tun = r.arbeit()
            except fehler as e:
                print("Orte: Vorarbeit abgebrochen: %s" % e, file=sys.stderr, flush=True)
                zu_tun = False
            continue
        if job is None:
            return 0
        art, *args = job
        zu_tun = zu_tun or art in ("karte", "uebernehmen")
        try:
            e = getattr(r, art)(*args)
        except fehler as x:
            if art not in ANTWORT:
                raise
            e = Messung(False, "Fehler: %s" % x, args[2].t) if art == "vergleich" else \
                Lage("ort" if art in ("orten", "umriss") else "archiv", grund="Fehler: %s" % x, archiv=len(r.archiv.orte),
                     t=args[1].t if art == "orten" else 0.0, alt=tuple(args[1].pose) if art == "orten" else None)
        if art in ANTWORT:
            _senden(aus, e)


if __name__ == "__main__":
    # Unter dem Paketnamen weiter, damit pickle auf beiden Seiten dieselben Klassen meint
    from xgonav.wiedersehen import main as _main
    try:
        sys.exit(_main())
    except (KeyboardInterrupt, BrokenPipeError):
        pass
