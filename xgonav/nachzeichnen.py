"""Kursfehler rückwirkend verteilen und die Raumkarte neu zeichnen ([wiedersehen] zeichnen, Stufe 2).

wiedersehen.py misst an wiedererkannten Stellen, wie weit der Kurs der Karte seit der alten Stelle weggelaufen ist.
Erkannt wird oft erst nach über einer Minute; bis dahin liegt der Fehler schon in der Karte (doppelte Wände). Die
Pose nur ab jetzt zu korrigieren hilft ihr nicht. Deshalb:

  Mitschreiben  Jede Beobachtung und jede andere Änderung der Karte mit Zeit und roher Pose (Koppelnavigation ohne
                Korrekturen), dazu die rohe Bahn. Im Stand nur jede STEHT_N-te Beobachtung.
  Verteilen     Der Kurs läuft als Irrfahrt weg, beim Drehen, rechts mehr als links (links_anteil), auf Geraden fast
                nicht (weg_anteil), im Stand nicht: Räume bleiben in sich gerade, geknickt wird an den Wenden. Alle Messungen zusammen ergeben den wahrscheinlichsten Verlauf c(t) (Gauß-Prozess, eine kleine
                Gleichung je Messung). Eine Messung, die nicht dazu passt, wird verworfen.
                Nachgerechnet 2026-12-24 an sieben Fahrten, eine lange Messung bekannt, die übrigen vorhergesagt: im
                Mittel 0,40° daneben (Verteilung über Weg und Drehwinkel wie vorher: 0,45°; nur nach Drehwinkel ohne
                Richtung: 0,51°).
  Zeichnen      Die Bahn wird mit dem korrigierten Kurs neu aufsummiert, alle Beobachtungen kommen mit den neuen
                Posen in eine zweite Karte. Das läuft im Thread der Raumkarte in kleinen Portionen zwischen den
                laufenden Beobachtungen; die alte Karte gilt bis zum Tausch.
  Tauschen      In der Hauptschleife: Raster, Pose, Weg, Wandlinien. Der Anfang der Fahrt bleibt, wo er war, der
                Rider springt. Wer sich Kartenpunkte gemerkt hat, bekommt den Sprung k (Behavior.karte_korrigiert).

Was vor dem Mitschreiben in der Karte stand (geladen, frühere Fahrt), bleibt als Grundlage unverändert. Springt die Pose
von außen (Startbild, bestätigt, neue Karte) oder ist der Speicher voll, beginnt das Mitschreiben neu.
Alle Methoden mit dem Lock der Karte aufrufen, außer zeichne() (Thread der Raumkarte).
"""
from __future__ import annotations

import copy
import logging
import math
import threading
import time

import numpy as np

from .freespace import FreeSpace
from .mathe import pose_compose, wrap
from .wandlinien import Wandlinien

log = logging.getLogger(__name__)

STEHT_N = 8              # im Stand nur jede so vielte Beobachtung (die Zellen sind nach wenigen gesättigt)
STEHT_AB = 16            # nach so vielen am selben Fleck
DREH_TOT = math.radians(3.0)   # Pendeln und Lenken auf der Geraden bis ±3° zählt nicht als Drehung
LINIEN_N = 3             # Wandlinien aus jeder so vielten Beobachtung (~3 ms je Stück am CM4)
PORTION = 12             # Beobachtungen je Portion (~4 ms am CM4, mit Wandlinien ~16 ms)
REST_MAX = 8             # höchstens so viele zeichnet die Hauptschleife beim Tausch selbst nach
MESSUNGEN_MAX = 100
# Klemmen (Rider 2026-12-25 am Stuhlbein: 5-7° in 15 s, dabei kaum gedreht): Zwei verworfene Messungen, die denselben
# Fehler zeigen, gelten, wenn er in der gemeinsamen Zeit an einer Stelle festhing; der Fehler entstand dann dort.
KLEMM_S = 5.0            # so lange mindestens ...
KLEMM_R = 0.25           # ... in diesem Umkreis (m)
KLEMM_DEG = 5.0          # so weit kann der Kurs beim Klemmen springen (1 sigma)
SIGMA_M = (0.2, 0.8)     # Messfehler (Grad) = 0,2 + 0,8 je m Abstand zur alten Stelle (Nachspiel 2026-12-22)
GLEICH = (0.01, math.radians(0.1))   # Startpunkt: kleinere Änderungen weglassen (sonst verfiele das Startbild)


def umkehr(k: tuple) -> tuple:
    c, s = math.cos(k[2]), math.sin(k[2])
    return -c * k[0] - s * k[1], s * k[0] - c * k[1], -k[2]


class Verlauf:
    """Rohe Bahn und korrigierte Bahn: rechnet rohe Posen zu ihrer Zeit in die neue Karte um."""

    def __init__(self, spur: np.ndarray, c: np.ndarray):
        self.t, self.x, self.y, self.th = spur[:, 0], spur[:, 1], spur[:, 2], spur[:, 3]
        self.c = c
        cm = 0.5 * (c[1:] + c[:-1])
        dx, dy = np.diff(self.x), np.diff(self.y)
        co, si = np.cos(cm), np.sin(cm)
        self.nx = self.x[0] + np.concatenate([[0.0], np.cumsum(co * dx + si * dy)])
        self.ny = self.y[0] + np.concatenate([[0.0], np.cumsum(-si * dx + co * dy)])

    def starr(self, t: float) -> tuple:
        """Starre Verschiebung roh -> neu, die zur Zeit t gilt (vor und nach der Bahn: Rand)."""
        j = int(np.searchsorted(self.t, t))
        if j <= 0 or j >= len(self.t):
            j = min(max(j, 0), len(self.t) - 1)
            c, x, y, nx, ny = (float(a[j]) for a in (self.c, self.x, self.y, self.nx, self.ny))
        else:
            f = (t - self.t[j - 1]) / max(self.t[j] - self.t[j - 1], 1e-9)
            c, x, y, nx, ny = (float(a[j - 1] + f * (a[j] - a[j - 1]))
                               for a in (self.c, self.x, self.y, self.nx, self.ny))
        co, si = math.cos(c), math.sin(c)
        return nx - co * x - si * y, ny + si * x - co * y, -c


class _Lauf:
    """Eine Neuzeichnung: Verlauf, Zielkarte, wie weit sie ist."""

    def __init__(self, verlauf: Verlauf, buch: list, ziel):
        self.verlauf, self.buch, self.ziel = verlauf, buch, ziel
        self.i = self.n_beob = 0
        self.ms = 0.0
        self.zu = False                  # übernommen: die Karte gehört jetzt der Hauptschleife
        self.lock = threading.Lock()

    def portion(self, n: int) -> bool:
        """Nächste n Einträge zeichnen; True = Buch zu Ende."""
        with self.lock:
            if self.zu:
                return True
            t0 = time.perf_counter()
            z = self.ziel
            for e in self.buch[self.i:self.i + n]:
                self.i += 1
                k = self.verlauf.starr(e[1])
                if e[0] == "b":
                    _, t, pose, hoehe, pitch, fs = e
                    p = pose_compose(k, pose)
                    z.geo.body_height_mm = hoehe
                    self.n_beob += 1
                    if z.linien is not None and self.n_beob % LINIEN_N == 0:
                        z.linien.schritt(z, t, p, fs, pitch)
                    z.add_freespace(fs, pitch, p)
                elif e[0] == "s":
                    x, y, _ = pose_compose(k, (e[2], e[3], 0.0))
                    z._clear_disk(x, y, e[4])
                else:                                            # "h": Hindernispunkte der Bahnprüfung
                    c, s = math.cos(k[2]), math.sin(k[2])
                    q = e[2]
                    z.mark_blocking(np.column_stack([k[0] + c * q[:, 0] - s * q[:, 1], k[1] + s * q[:, 0] + c * q[:, 1]]))
            self.ms += 1000 * (time.perf_counter() - t0)
            return self.i >= len(self.buch)


class Nachzeichner:
    def __init__(self, cfg, gm):
        self.cfg, self.gm = cfg, gm
        self.t = 0.0                     # Zeit des letzten Regelschritts (Bildzeit)
        self.n = 0                       # Neuzeichnungen
        self.verworfen = 0               # Messungen, die nicht zum Verlauf passten
        self.letztes: dict | None = None
        self._neu = True
        self._beginnen()

    # ---- Mitschreiben (Aufrufer hält das Lock der Karte) ----------------------------------------------------
    def neu_beginnen(self) -> None:
        """Die Pose sprang von außen oder die Karte ist eine andere: Bisheriges bleibt, wie es ist."""
        self._neu = True
        self.lauf = None

    def _beginnen(self) -> None:
        gm = self.gm
        self._neu = False
        self.T = (0.0, 0.0, 0.0)         # roh -> Karte, gilt ab der letzten Neuzeichnung
        self._Tinv = (0.0, 0.0, 0.0)
        self.buch: list = []
        self._basis = None               # Karte vor dem ersten Eintrag
        self.n_getauscht = 0             # Neuzeichnungen seit Beginn des Mitschnitts
        self._pfad = list(gm.path)
        self._spur = np.empty((256, 6))  # t, x, y, th, Gewicht, Bewegung (beide aufsummiert)
        self._th_ref = 0.0               # Kurs, dem th um höchstens DREH_TOT vorausläuft
        self._ns = 0
        self._mess: list = []            # (t_alt, t_neu, Kursfehler rad, sigma rad)
        self._offen: list = []           # verworfene: (Messung, Rest rad)
        self._klemmt: tuple | None = None   # (x, y, Gewicht je s): hängt dort noch
        self._verl: Verlauf | None = None
        self._pruefen = False
        self._start: tuple | None = None  # (t, roher Startpunkt), falls im Mitschnitt gesetzt
        self._steht, self._steht_w = 0, -1.0
        self.lauf: _Lauf | None = None

    def _vor(self) -> None:
        """Vor jeder Änderung der Karte: neu beginnen, falls fällig; Grundlage sichern."""
        if self._neu or len(self.buch) >= self.cfg.max_beob:
            voll = not self._neu
            self._beginnen()
            if voll:
                self.voll = True
                log.info("Karte neu zeichnen: %d Beobachtungen mitgeschrieben, beginne neu", self.cfg.max_beob)
        if self._basis is None:
            gm = self.gm
            self._basis = {"lo": gm.lo.copy()}
            if gm.conf is not None:
                self._basis.update(rmin=gm.rmin.copy(), rmax=gm.rmax.copy(), conf=gm.conf.copy())
            if gm.linien is not None:
                self._basis["linien"] = gm.linien.zustand()

    voll = False                         # App: Speicher war voll, auch die Stellen vergessen

    def roh(self, pose: tuple) -> tuple:
        return pose_compose(self._Tinv, pose)

    def beobachtung(self, t: float, pose: tuple, pitch: float, fs) -> None:
        self._vor()
        g = float(self._spur[self._ns - 1, 5]) if self._ns else 0.0
        if g - self._steht_w > 0.02:
            self._steht, self._steht_w = 0, g
        self._steht += 1
        if self._steht > STEHT_AB and self._steht % STEHT_N:
            return
        v = FreeSpace(columns=np.asarray(fs.columns, np.float32), horizon_row=fs.horizon_row, valid=True,
                      known_from=None if fs.known_from is None else np.asarray(fs.known_from, np.float32))
        self.buch.append(("b", t, self.roh(pose), self.gm.geo.body_height_mm, float(pitch), v))

    def scheibe(self, x: float, y: float, r: float) -> None:
        self._vor()
        x, y, _ = self.roh((x, y, 0.0))
        self.buch.append(("s", self.t, x, y, r))

    def hindernis(self, pts: np.ndarray) -> None:
        self._vor()
        k = self._Tinv
        c, s = math.cos(k[2]), math.sin(k[2])
        p = np.asarray(pts, float)
        self.buch.append(("h", self.t, np.column_stack([k[0] + c * p[:, 0] - s * p[:, 1], k[1] + s * p[:, 0] + c * p[:, 1]])))

    def zuruecknehmen(self) -> bool:
        """Alles seit Beginn des Mitschnitts aus der Karte nehmen: Er stand woanders als gedacht (Modus orten).
        Aufrufer hält das Lock der Karte."""
        b, gm = self._basis, self.gm
        if b is None or self.n_getauscht:
            return False
        gm.lo = b["lo"].copy()
        if gm.conf is not None:
            gm.rmin, gm.rmax, gm.conf = (b[k].copy() for k in ("rmin", "rmax", "conf"))
        if gm.linien is not None:
            gm.linien.laden(b["linien"])
        self._basis = None
        self.neu_beginnen()
        return True

    def karte_vorher(self) -> np.ndarray:
        """Log-Odds ohne das, was seit Beginn des Mitschnitts dazukam (zuruecknehmen() nähme es heraus)."""
        return self.gm.lo if self._basis is None or self.n_getauscht else self._basis["lo"]

    def startpunkt(self, start: tuple) -> None:
        if not self._neu:
            self._start = (self.t, self.roh(start))

    def schritt(self, t: float, pose: tuple) -> None:
        """Je Regelschritt: Bahn weiterschreiben (Punkt alle 5 mm, 0,3° oder 1 s). Kosten: ein paar Vergleiche."""
        if self._neu:
            self._beginnen()
        self.t = t
        x, y, th = self.roh(pose)
        s, n = self._spur, self._ns
        if n:
            a = s[n - 1]
            d, w = math.hypot(x - a[1], y - a[2]), abs(th - a[3])
            if d < 0.005 and w < 0.005 and t - a[0] < 1.0 or t <= a[0]:
                return
            g, b = a[4], a[5]
            if d >= 0.005 or w >= 0.005:                 # im Stand zittert die Pose um Millimeter: das ist kein Weg
                ref = min(max(self._th_ref, th - DREH_TOT), th + DREH_TOT)
                dreh, self._th_ref = (ref - self._th_ref) / (math.pi / 2), ref
                g += (self.cfg.links_anteil * dreh if dreh > 0 else -dreh) + self.cfg.weg_anteil * d
                b += d + w / (math.pi / 2)
            if self._klemmt is not None:
                if math.hypot(x - self._klemmt[0], y - self._klemmt[1]) > KLEMM_R:
                    self._klemmt = None
                else:
                    g += self._klemmt[2] * (t - a[0])
        else:
            g = b = 0.0
            self._th_ref = th
        if n == len(s):
            self._spur = s = np.concatenate([s, np.empty_like(s)])
        s[n] = (t, x, y, th, g, b)
        self._ns = n + 1

    # ---- Verteilen ------------------------------------------------------------------------------------------
    def messung(self, m) -> bool:
        """Gültige Messung aus wiedersehen.py aufnehmen; False = passt nicht zum bisherigen Verlauf. Bestätigt sie eine
        frühere, die auch nicht passte, und er klemmte dazwischen, gelten beide."""
        rest = self._aufnehmen(m)
        if rest is None or rest == 0.0:
            return rest is not None
        self.verworfen += 1
        for o in reversed(self._offen):
            if self._klemmen(m, rest, *o):
                self._offen.remove(o)
                auf = [self._aufnehmen(k) == 0.0 for k in (o[0], m)]
                self.verworfen -= sum(auf)
                log.info("Karte neu zeichnen: Kurssprung %+.1f° beim Klemmen, zweimal gemessen, übernommen",
                         math.degrees(rest))
                return auf[1]
        self._offen = self._offen[-5:] + [(m, rest)]
        log.warning("Karte neu zeichnen: Messung passt nicht zum Verlauf (%+.1f° Rest), verworfen", math.degrees(rest))
        return False

    def _klemmen(self, m, rest: float, m0, rest0: float) -> bool:
        """Zeigen beide Messungen denselben Kurssprung, und hing er in der gemeinsamen Zeit fest? Dann darf der Kurs dort
        springen: Gewicht über die ganze Zeit an dieser Stelle, auch weiter, solange er noch hängt."""
        if (rest * rest0 <= 0.0 or abs(rest - rest0) > max(math.radians(1.5), 0.3 * max(abs(rest), abs(rest0)))
                or abs(m.t - m0.t) < 0.5 or abs(m.t_alt - m0.t_alt) < 0.5):
            return False
        s = self._spur[:self._ns]
        i, j = np.searchsorted(s[:, 0], [max(m.t_alt, m0.t_alt), min(m.t, m0.t)])
        best = None
        for p in range(i, j, max(1, (j - i) // 40)):
            weg = np.hypot(s[:, 1] - s[p, 1], s[:, 2] - s[p, 2]) > KLEMM_R
            vor, nach = np.flatnonzero(weg[:p]), np.flatnonzero(weg[p:])
            a, b = (int(vor[-1]) + 1 if len(vor) else 0), (p + int(nach[0]) - 1 if len(nach) else len(s) - 1)
            if best is None or s[b, 0] - s[a, 0] > best[0]:
                best = (float(s[b, 0] - s[a, 0]), a, b, p, not len(nach))
        if best is None or best[0] < KLEMM_S:
            return False
        dauer, a, b, p, noch = best
        je_s = (KLEMM_DEG / self.cfg.drift_deg) ** 2 / dauer
        s[:, 4] += je_s * (np.clip(s[:, 0], s[a, 0], s[b, 0]) - s[a, 0])
        self._klemmt = (float(s[p, 1]), float(s[p, 2]), je_s) if noch else None
        return True

    def _aufnehmen(self, m) -> float | None:
        """0,0 = aufgenommen, sonst der Rest (rad), der nicht zum Verlauf passt; None = älter als der Mitschnitt."""
        s = self._spur[:self._ns]
        if self._neu or self._ns < 2 or m.t_alt < s[0, 0] - 0.5:
            return None
        th = np.interp([m.t_alt, m.t], s[:, 0], s[:, 3])
        e = wrap(float(th[1] - th[0]) - math.radians(m.bild_deg))
        sig = math.radians(math.hypot(SIGMA_M[0] + SIGMA_M[1] * m.dist_m, m.sigma_deg or 0.0))
        g = np.interp([m.t_alt, m.t], s[:, 0], s[:, 4])
        q = math.radians(self.cfg.drift_deg) ** 2
        c = self._loesen(self._mess, g)
        rest = e - float(c[1] - c[0])
        if abs(rest) > max(math.radians(1.0), 4.0 * math.sqrt(sig * sig + q * float(g[1] - g[0]))):
            return rest
        self._mess.append((m.t_alt, m.t, e, sig))
        if len(self._mess) > MESSUNGEN_MAX:
            self._mess.remove(min(self._mess, key=lambda a: a[1] - a[0]))
        self._pruefen = True
        return 0.0

    def _loesen(self, mess: list, g: np.ndarray) -> np.ndarray:
        """Wahrscheinlichster Kursfehler c (rad) an den Stellen g (aufsummiertes Gewicht), 0 am Anfang."""
        if not mess:
            return np.zeros(len(g))
        s = self._spur[:self._ns]
        ga = np.interp([a[0] for a in mess], s[:, 0], s[:, 4])
        gb = np.interp([a[1] for a in mess], s[:, 0], s[:, 4])
        q = math.radians(self.cfg.drift_deg) ** 2
        K = q * np.maximum(0.0, np.minimum(gb[:, None], gb) - np.maximum(ga[:, None], ga))
        al = np.linalg.solve(K + np.diag([a[3] ** 2 for a in mess]), np.array([a[2] for a in mess]))
        return q * ((np.clip(np.asarray(g)[:, None], ga, gb) - ga) @ al)

    def anfangen(self) -> bool:
        """Neuzeichnung beginnen, wenn sich der Verlauf um mehr als ab_deg geändert hat."""
        if not self._pruefen or self.lauf is not None or self._neu or self._basis is None:
            return False
        self._pruefen = False
        s = self._spur[:self._ns].copy()
        c = self._loesen(self._mess, s[:, 4])
        alt = np.interp(s[:, 0], self._verl.t, self._verl.c) if self._verl is not None else np.zeros(len(s))
        if np.abs(c - alt).max() < math.radians(self.cfg.zeichnen_ab_deg):
            return False
        gm = self.gm
        z = copy.copy(gm)
        z._lock = threading.RLock()
        z.nach, z.locked, z.pose_ok, z.updates = None, False, True, 0
        z.geo = copy.copy(gm.geo)
        z.lo = self._basis["lo"].copy()
        if gm.conf is not None:
            z.rmin, z.rmax, z.conf = (self._basis[k].copy() for k in ("rmin", "rmax", "conf"))
        if gm._lib is not None:
            z._stamp, z._gen = np.zeros_like(gm._stamp), 0
        if gm.linien is not None:
            z.linien = Wandlinien(gm.linien.cfg)
            z.linien.laden(self._basis["linien"])
        self.lauf = _Lauf(Verlauf(s, c), self.buch, z)
        return True

    # ---- Zeichnen (Thread der Raumkarte) --------------------------------------------------------------------
    def zeichne(self) -> bool:
        """Eine Portion; False = nichts zu tun. Ohne Lock der Karte."""
        l = self.lauf
        return l is not None and l.i < len(l.buch) and not l.portion(PORTION)

    # ---- Tauschen (Hauptschleife, mit Lock der Karte) -------------------------------------------------------
    def fertig(self) -> bool:
        l = self.lauf
        return l is not None and len(l.buch) - l.i <= REST_MAX

    def tauschen(self) -> tuple:
        """Fertige Karte übernehmen. Rückgabe: Sprung k (alte Kartenpose -> neue)."""
        gm, l = self.gm, self.lauf
        while not l.portion(PORTION):
            pass
        with l.lock:
            l.zu = True
        vorher = (gm.x, gm.y)
        z, v = l.ziel, l.verlauf
        T = v.starr(math.inf)
        k = pose_compose(T, self._Tinv)
        gm.lo = z.lo
        if gm.conf is not None:
            gm.rmin, gm.rmax, gm.conf = z.rmin, z.rmax, z.conf
        if gm.linien is not None:
            gm.linien = z.linien
        gm.x, gm.y, gm.th = pose_compose(k, (gm.x, gm.y, gm.th))
        self.T, self._Tinv, self._verl = T, umkehr(T), v
        self.n_getauscht += 1
        # Weg aus der korrigierten Bahn, danach der starre Rest
        s = self._spur[:self._ns]
        rest = s[s[:, 0] > v.t[-1]]
        c, si = math.cos(T[2]), math.sin(T[2])
        px = np.concatenate([v.nx, T[0] + c * rest[:, 1] - si * rest[:, 2]])
        py = np.concatenate([v.ny, T[1] + si * rest[:, 1] + c * rest[:, 2]])
        weg = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(px), np.diff(py)))])
        i = np.unique(np.searchsorted(weg, np.arange(0.0, weg[-1], 0.05)))
        gm.path = (self._pfad + list(zip(px[i].tolist(), py[i].tolist())) + [(gm.x, gm.y)])[-5000:]
        if self._start is not None:
            neu = pose_compose(v.starr(self._start[0]), self._start[1])
            a = gm.start
            if math.hypot(neu[0] - a[0], neu[1] - a[1]) > GLEICH[0] or abs(wrap(neu[2] - a[2])) > GLEICH[1]:
                gm.start = neu
        if len(gm.brems):
            b = gm.brems.copy()
            ck, sk = math.cos(k[2]), math.sin(k[2])
            b[:, 0], b[:, 1] = (k[0] + ck * gm.brems[:, 0] - sk * gm.brems[:, 1],
                                k[1] + sk * gm.brems[:, 0] + ck * gm.brems[:, 1])
            gm.brems = b
        gm.plan, gm.erwartet = [], None
        gm.updates += 1
        gm.stand += 1                    # Beobachtungen mit einer Pose von vorher gelten nicht mehr
        gm._stats = None
        self.lauf = None
        self.n += 1
        self.letztes = {"t": round(self.t, 1), "messungen": len(self._mess), "beobachtungen": l.n_beob,
                        "kurs_deg": round(math.degrees(k[2]), 2),
                        "sprung_m": round(math.hypot(gm.x - vorher[0], gm.y - vorher[1]), 2), "ms": round(l.ms)}
        return k

    def pose_bei(self, t: float) -> tuple:
        """Pose in der jetzigen Karte zur Zeit t (für die gemerkten Stellen)."""
        s = self._spur[:self._ns]
        p = tuple(float(np.interp(t, s[:, 0], s[:, i])) for i in (1, 2, 3))
        return pose_compose(self._verl.starr(t) if self._verl is not None else self.T, p)

    def info(self) -> dict:
        l = self.lauf
        return {"n": self.n, "beobachtungen": len(self.buch), "messungen": len(self._mess), "verworfen": self.verworfen,
                "laeuft": None if l is None else round(l.i / max(1, len(l.buch)), 2), "letztes": self.letztes}
