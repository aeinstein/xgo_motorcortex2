"""Position in der Raumkarte aus einem Bild: Wo steht der Rider, nachdem er getragen wurde?

Beim Kartieren merkt sich wiedersehen.py Bilder mit ihrer Pose (Stellen). Hier bleiben sie erhalten, wenn er abgesetzt
oder die Karte gesperrt wird: das Archiv, gespeichert neben der Karte (<grid.file>.orte.npz, gleiche map_id).

  3D-Punkte  Merkmale (SIFT), die zwei Stellen in 0,1..1,2 m Abstand gemeinsam sehen, werden trianguliert.
  Suche      Das neue Bild gegen alle Stellen (oder nur die nahen), die besten KANDIDATEN nach Zahl der Paare.
  Lage       Merkmale mit 3D-Punkt: freie Lage (solvePnPRansac, 6 Freiheitsgrade), davon aus eben mit fester
             Kamerahöhe (startbild.eben_lage). Angenommen, wenn genug Punkte stimmen und Nick, Roll und Höhe der freien
             Lage zur IMU und zur Körperhöhe passen: Das prüft unabhängig, denn die Suche kennt sie nicht.
  Umriss     Modus orten, nach der Umdrehung nichts sicher: Bodengrenze rundum in der ganzen Karte suchen
             (reloc.suche_global). Die Form allein passt oft an zwei Orten; angenommen wird der, in dessen Nähe die Stellen
             liegen, zu denen seine Bilder passen (Stützen: ohne 3D-Punkte, nur Blickgeometrie; gleicher Blickwinkel und
             gleiche Seite der Stelle).

Benutzt vom Modus orten (App._orten_tick, irgendwo abgesetzt) und bei gesperrter Karte laufend gegen die Drift
([wiedersehen] ort_laufend). Rechnet im Prozess von wiedersehen.py, nie in der Bildschleife.

Nachgerechnet 2026-12-24 auf kimmy: Bilder einer Fahrt in den Stellen einer anderen, ohne Vorwissen. Gleicher Abend:
45–60 % der Einzelbilder geortet, im Median 4–15 cm daneben (samt dem, was beide Karten gegeneinander verzogen sind),
ab 25 stimmigen Punkten von 227 keines über 0,6 m. Andere Beleuchtung (mittags gegen abends): nur ~5 %.
Umriss mit Stützen, 20 s Fahrt in der Karte einer anderen: 249 angenommen, keine über 0,6 m daneben (Median 18 cm); wo kein
Bild allein genügte, 44 von 168. Dieselben Fahrten legten die Schwellen fest.
"""
from __future__ import annotations

import logging
import math
import os
import time
import zipfile
from dataclasses import dataclass, replace

import cv2
import numpy as np

from . import startbild as sbm
from . import reloc
from .mathe import pose_compose, wrap

log = logging.getLogger(__name__)

KANDIDATEN = 4                   # so viele Stellen je Bild genau nachrechnen
VORWAHL_N, VORWAHL_SCHRITT = 16, 3 # mehr Stellen: erst mit jedem 3. Merkmal vergleichen, die besten 16 ganz
NACHBARN = 6                     # 3D-Punkte einer Stelle aus höchstens so vielen anderen
BASIS_M = (0.1, 1.2)             # Abstand zweier Stellen fürs Triangulieren
BASIS_DEG = 30.0
MIN_PAARE = 12
HOEHE_M = 0.06                   # freie Lage: Kamera höchstens so weit neben der bekannten Höhe
FREI_M = 0.15                    # freie und ebene Lage höchstens so weit auseinander
PX = 3.0                         # Punkt stimmt
STUETZE_N, STUETZE_ANTEIL = 20, 0.3   # Bild passt zu einer Stelle: Paare einer gemeinsamen Blickgeometrie (Zufall: ~11)
# Ort laut Umriss höchstens so weit von dieser Stelle, Kurs und (ab SEITE_AB_M) Richtung zur Stelle wie im Bild
STUETZE_M, STUETZE_DEG, SEITE_DEG, SEITE_AB_M = 1.5, 15.0, 45.0, 0.5
UMRISS_STUETZEN = 60             # so viele Paare müssen den Ort stützen, und
UMRISS_RIVALE = 0.3              # ein zweiter Ort höchstens diesen Anteil davon
UMRISS_SPIEL_M = 0.2             # so weit darf er sich längs der Wände verschieben lassen (1 sigma)
UMRISS_GUT = 0.8                 # Form mindestens so gut wie dieser Anteil der besten
PRUEFEN_N = 3                    # Übernahme: so viele Bilder der Fahrt gegen das Archiv halten
PRUEFEN_M, PRUEFEN_DEG = 0.6, 15.0


@dataclass
class Lage:
    """Antwort des Rechenprozesses auf orten/uebernehmen/laden."""
    art: str                         # "ort" | "archiv"
    ok: bool = False
    schwach: bool = False            # stimmig, aber zu wenig Punkte für sich allein
    grund: str = ""
    t: float = 0.0                   # Bildzeit
    alt: tuple | None = None         # Pose, mit der das Bild kam
    pose: tuple | None = None        # gemessene Pose in der Karte (x, y, Kurs rad)
    treffer: int = 0
    archiv: int = 0                  # Stellen im Archiv
    ms: float = 0.0
    stuetzen: tuple = ()             # nicht sicher geortet: (Pose der Stelle, Paare, Drehung, Richtung oder None)


@dataclass
class _Ort:
    blick: object                    # wiedersehen.Blick, pose in der Raumkarte
    gray: np.ndarray | None          # bis die Merkmale berechnet sind
    uv: np.ndarray | None = None
    d: np.ndarray | None = None
    idx: np.ndarray | None = None    # Merkmale mit 3D-Punkt
    X: np.ndarray | None = None


def _norm(d: np.ndarray) -> np.ndarray:
    f = d.astype(np.float32)
    return f / np.maximum(np.linalg.norm(f, axis=1), 1e-6)[:, None]


def paare(fa: np.ndarray, fb: np.ndarray, ratio: float = 0.8) -> tuple[np.ndarray, np.ndarray]:
    """Eindeutige Paare (Indizes a, b) normierter Deskriptoren wie wiedersehen.zuordnen, als eine Matrixmultiplikation."""
    leer = np.zeros(0, int)
    if len(fa) < 2 or len(fb) < 2:
        return leer, leer
    s = fa @ fb.T
    j = s.argmax(1)
    z = np.arange(len(fa))
    best = s[z, j]
    s[z, j] = -1.0
    # Abstand² = 2 - 2 s
    ok = (1.0 - best) < ratio * ratio * (1.0 - s.max(1))
    ia, ib = z[ok], j[ok]
    o = np.argsort(-best[ok], kind="stable")            # je Merkmal von b nur das beste Paar
    _, k = np.unique(ib[o], return_index=True)
    return ia[o][k], ib[o][k]


class Archiv:
    """Stellen einer Karte mit Merkmalen und 3D-Punkten. Läuft im Rechenprozess (in Tests und Werkzeugen direkt)."""

    def __init__(self, cfg):
        self.cfg = cfg
        self.orte: list[_Ort] = []
        self.map_id: str | None = None
        self.datei = ""
        self.neu = False                             # ungesichert

    # ---- Bestand ---------------------------------------------------------------------------------------------
    def karte(self, map_id: str, datei: str = "") -> None:
        """Andere Karte: von vorn, aus der Datei, wenn sie dazugehört."""
        self.datei = datei
        if map_id == self.map_id:
            return
        self.map_id, self.orte, self.neu = map_id, [], False
        if datei and os.path.exists(datei):
            try:
                self._laden(datei)
            except (OSError, ValueError, KeyError, EOFError, zipfile.BadZipFile) as e:
                self.orte = []
                log.warning("Orte: %s nicht geladen: %s", datei, e)

    def uebernehmen(self, neue: list) -> str:
        """Stellen einer Fahrt [(Blick, Graubild | None, Punkte, Deskriptoren)] aufnehmen; ältere an derselben Stelle
        weichen (das Licht ist jetzt so). Rückgabe: Grund einer Ablehnung oder "". Abgelehnt wird die ganze Fahrt, wenn
        ihre ersten Bilder im Archiv sicher woanders liegen: Er wurde getragen und niemand hat es ihm gesagt."""
        from .wiedersehen import merkmale
        c, dazu = self.cfg, []
        for b, gray, uv, d in neue:
            dazu.append(_Ort(b, gray, uv, d))
        if self.orte:
            for o in dazu[:PRUEFEN_N]:
                if o.d is None:
                    o.uv, o.d = merkmale(o.gray, c.features, o.blick.rand_px)
                    o.gray = None
                l = self._suchen(o.blick, o.uv, _norm(o.d), None)
                if l.ok:
                    p, q = o.blick.pose, l.pose
                    if math.hypot(p[0] - q[0], p[1] - q[1]) > PRUEFEN_M or abs(wrap(p[2] - q[2])) > math.radians(PRUEFEN_DEG):
                        return "Fahrt begann woanders als gedacht (%.1f m daneben)" % math.hypot(p[0] - q[0], p[1] - q[1])
                    break
        for o in dazu:
            p = o.blick.pose
            self.orte = [a for a in self.orte if math.hypot(a.blick.pose[0] - p[0], a.blick.pose[1] - p[1]) >= c.neu_m
                         or abs(wrap(a.blick.pose[2] - p[2])) >= math.radians(c.neu_deg)]
            self.orte.append(o)
        del self.orte[:-c.ort_max]                   # voll: die ältesten weichen
        for o in self.orte:                          # neue Nachbarn: 3D-Punkte neu
            if any(self._nachbar(o, n) for n in dazu):
                o.X = o.idx = None
        self.neu = True
        return ""

    # ---- im Hintergrund --------------------------------------------------------------------------------------
    def arbeit(self) -> bool:
        """Ein Stück Vorarbeit (Merkmale oder 3D-Punkte einer Stelle, dann sichern); False = nichts zu tun."""
        for o in self.orte:
            if o.d is None:
                self._merkmale(o)
                return True
        for o in self.orte:
            if o.X is None:
                self._punkte(o)
                return True
        if self.neu:
            self.neu = False
            if self.datei:
                self._sichern(self.datei)
            return True
        return False

    def _merkmale(self, o: _Ort) -> None:
        from .wiedersehen import merkmale
        if o.d is None:
            o.uv, o.d = merkmale(o.gray, self.cfg.features, o.blick.rand_px)
            o.gray = None

    @staticmethod
    def _nachbar(a: _Ort, b: _Ort) -> bool:
        p, q = a.blick.pose, b.blick.pose
        return (a is not b and BASIS_M[0] < math.hypot(p[0] - q[0], p[1] - q[1]) < BASIS_M[1]
                and abs(wrap(p[2] - q[2])) < math.radians(BASIS_DEG))

    def _punkte(self, o: _Ort) -> None:
        """3D-Punkte (Karten-KS) der Merkmale aus den Nachbarn, Median je Merkmal (wie startbild.tiefe)."""
        self._merkmale(o)
        p, f = o.blick.pose, _norm(o.d)              # nicht aufheben: 0,5 MB je Stelle
        nb = sorted((abs(math.hypot(p[0] - n.blick.pose[0], p[1] - n.blick.pose[1]) - 0.5), i)
                    for i, n in enumerate(self.orte) if self._nachbar(o, n))
        idx, X = [], []
        for _, i in nb[:NACHBARN]:
            n = self.orte[i]
            self._merkmale(n)
            ia, ib = paare(f, _norm(n.d))
            if len(ia) >= MIN_PAARE:
                x, ok = sbm.triangulieren(n.blick, o.blick, n.uv[ib], o.uv[ia])
                idx.append(ia[ok])
                X.append(x[ok])
        if not idx:
            o.idx, o.X = np.zeros(0, int), np.zeros((0, 3))
            return
        idx, X = np.concatenate(idx), np.concatenate(X)
        o.idx = np.unique(idx)
        o.X = np.array([np.median(X[idx == i], 0) for i in o.idx]).reshape(-1, 3)

    # ---- Orten -----------------------------------------------------------------------------------------------
    def orten(self, gray: np.ndarray, blick, nahe: tuple | None = None) -> Lage:
        """Wo entstand das Bild? nahe = (m, Grad): nur Stellen so nah an blick.pose, sonst im ganzen Archiv."""
        from .wiedersehen import merkmale
        t0 = time.perf_counter()
        if not self._auswahl(blick, nahe):
            l = Lage("ort", grund="keine Stelle in der Nähe" if self.orte else "keine gemerkten Stellen")
        else:
            uv, d = merkmale(gray, self.cfg.features, blick.rand_px)
            l = self._suchen(blick, uv, _norm(d), nahe)
        l.t, l.alt, l.archiv = blick.t, tuple(blick.pose), len(self.orte)
        l.ms = 1000 * (time.perf_counter() - t0)
        return l

    def _auswahl(self, b, nahe: tuple | None) -> list:
        if nahe is None:
            return self.orte
        p = b.pose
        return [o for o in self.orte if math.hypot(o.blick.pose[0] - p[0], o.blick.pose[1] - p[1]) < nahe[0]
                and abs(wrap(o.blick.pose[2] - p[2])) < math.radians(nahe[1])]

    def _suchen(self, b, uv: np.ndarray, f: np.ndarray, nahe: tuple | None) -> Lage:
        c, kand, orte = self.cfg, [], self._auswahl(b, nahe)
        for o in orte:
            self._merkmale(o)
        if len(orte) > 1.5 * VORWAHL_N:
            n = [len(paare(_norm(o.d[::VORWAHL_SCHRITT]), f)[0]) for o in orte]
            orte = [orte[i] for i in np.argsort(-np.array(n), kind="stable")[:VORWAHL_N]]
        for i, o in enumerate(orte):
            ia, ib = paare(_norm(o.d), f)
            if len(ia) >= MIN_PAARE:
                kand.append((len(ia), i, o, ia, ib))
        best = Lage("ort", grund="nichts wiedererkannt")
        for _, _, o, ia, ib in sorted(kand, key=lambda k: -k[0])[:KANDIDATEN]:
            if o.X is None:
                self._punkte(o)
            w = np.searchsorted(o.idx, ia)
            m = (w < len(o.idx)) & (o.idx[np.minimum(w, len(o.idx) - 1)] == ia) if len(o.idx) else np.zeros(len(ia), bool)
            if m.sum() < MIN_PAARE:
                continue
            l = self._lage(b, o.X[w[m]], uv[ib[m]])
            if l is not None and (l.ok, l.schwach, l.treffer) > (best.ok, best.schwach, best.treffer):
                best = l
                if l.treffer >= 2 * c.ort_treffer and l.ok:
                    break                            # eindeutig, der Rest ändert nichts mehr
        if not best.ok and nahe is None:
            best.stuetzen = self._stuetzen(b, uv, kand)
        return best

    @staticmethod
    def _stuetzen(b, uv: np.ndarray, kand: list) -> tuple:
        """Stellen, zu denen das Bild geometrisch passt, auch ohne 3D-Punkte (Entfernung unbekannt)."""
        z = []
        for _, _, o, ia, ib in sorted(kand, key=lambda k: -k[0])[:KANDIDATEN]:
            q = o.blick
            pa = np.column_stack([(o.uv[ia][:, 0] - q.cx) / q.f, (o.uv[ia][:, 1] - q.cy) / q.f])
            pb = np.column_stack([(uv[ib][:, 0] - b.cx) / b.f, (uv[ib][:, 1] - b.cy) / b.f])
            E, m = cv2.findEssentialMat(pa, pb, np.eye(3), cv2.USAC_DEFAULT, 0.999, 1.5 / b.f)
            n = 0 if m is None or E is None else int(m.sum())   # USAC: am CM4 ~40 ms statt 300-550 mit RANSAC
            if n >= STUETZE_N and n >= STUETZE_ANTEIL * len(ia) and E.shape == (3, 3):
                _, R, t, _ = cv2.recoverPose(E, pa, pb, np.eye(3), mask=m)
                c, v = -R.T @ t.ravel(), R[2]        # Weg und Blick im Kamera-KS der Stelle (x rechts, z vorn)
                z.append((tuple(q.pose), n, math.atan2(-v[0], v[2]),
                          math.atan2(-c[0], c[2]) if math.hypot(c[0], c[2]) > 0.5 else None))
        return tuple(z)

    def umriss(self, karte: tuple, rc, scan, pose: tuple, stuetzen: list) -> Lage:
        """Ort aus dem Umriss rundum. karte = (Log-Odds, m je Zelle, l_show); scan im KS von pose; stuetzen =
        [(Lage.stuetzen-Eintrag, Pose beim Bild)], Bild und pose im selben KS der Koppelnavigation."""
        t0 = time.perf_counter()
        l = Lage("ort", alt=tuple(pose), archiv=len(self.orte))
        feld = reloc.Feld(*karte, rc)
        e = reloc.suche_global(feld, scan, rc)
        if not e.kandidaten:
            l.grund = "Umriss: " + (e.grund or "passt nicht")
        else:
            orte = []
            for g, x, y, grad in e.kandidaten:
                k = reloc.korrektur(pose, (x, y, math.radians(grad)))
                n = 0
                for (s, paare_n, dreh, seite), alt in stuetzen:
                    p = pose_compose(k, alt)
                    d = math.hypot(p[0] - s[0], p[1] - s[1])
                    if (d < STUETZE_M and abs(wrap(p[2] - s[2] - dreh)) < math.radians(STUETZE_DEG)
                            and (seite is None or d < SEITE_AB_M or abs(wrap(
                                math.atan2(p[1] - s[1], p[0] - s[0]) - s[2] - seite)) < math.radians(SEITE_DEG))):
                        n += paare_n
                orte.append((n, float(g), (float(x), float(y), math.radians(grad))))
            gut = [o for o in orte if o[1] >= UMRISS_GUT * max(o[1] for o in orte)]
            gut.sort(key=lambda o: (-o[0], -o[1]))
            n, g, p = gut[0]
            f = reloc.abgleich_lokal(feld, scan, p, rc, min_bekannt=rc.global_known_frac)
            zweit = max([o[0] for o in gut[1:]], default=0)
            l.treffer = n
            text = "Umriss: %d Orte, Form %.2f, %d Paare stützen" % (len(orte), g, n)
            if n < UMRISS_STUETZEN:
                l.grund = text + " (zu wenig)"
            elif zweit > UMRISS_RIVALE * n:
                l.grund = text + ", anderen Ort %d (mehrdeutig)" % zweit
            elif not (f.ok or f.grund == "gleitet") or f.streu_m > UMRISS_SPIEL_M:
                l.grund = text + ", " + (f.grund or "gleitet")
            else:
                l.ok = l.schwach = True
                l.pose, l.grund = tuple(float(v) for v in f.pose), text
        l.ms = 1000 * (time.perf_counter() - t0)
        return l

    def _lage(self, b, X: np.ndarray, uv: np.ndarray) -> Lage | None:
        c = self.cfg
        ok, rv, tv, inl = cv2.solvePnPRansac(X, uv, sbm.kamera(b)[0], None, reprojectionError=5.0, iterationsCount=300,
                                             confidence=0.999, flags=cv2.SOLVEPNP_EPNP)
        if not ok or inl is None or len(inl) < 8:
            return None
        R, _ = cv2.Rodrigues(rv)
        C = (-R.T @ tv).ravel()
        th = math.atan2(R[2][1], R[2][0])
        frei = (C[0] - b.cam_fwd * math.cos(th), C[1] - b.cam_fwd * math.sin(th), th)
        try:
            q, e = sbm.eben_lage(replace(b, pose=frei), X, uv)
        except np.linalg.LinAlgError:
            return None
        if q is None:
            return None
        n = int((e < PX).sum())
        l = Lage("ort", treffer=n, pose=(float(q[0]), float(q[1]), wrap(float(q[2]))))
        if (abs(math.degrees(q[3])) > c.ort_lage_deg or abs(math.degrees(q[4])) > c.ort_lage_deg
                or abs(C[2] - b.cam_h) > HOEHE_M or math.hypot(q[0] - frei[0], q[1] - frei[1]) > FREI_M):
            l.grund = "Lage passt nicht zu IMU und Höhe"
        elif n < c.ort_schwach or n < 0.4 * len(X):
            l.grund = "zu wenig stimmige Punkte (%d)" % n
        else:
            l.schwach, l.ok = True, n >= c.ort_treffer
            l.grund = "%d Punkte" % n
        return l

    # ---- Datei -----------------------------------------------------------------------------------------------
    BLICK = ("t", "pitch_dev", "roll_deg", "f", "cx", "cy", "tilt_deg", "rand_px", "cam_h", "cam_fwd")

    def _sichern(self, datei: str) -> None:
        o = self.orte
        n = [len(a.d) for a in o]
        m = [len(a.idx) for a in o]
        tmp = datei + ".tmp"
        try:
            with open(tmp, "wb") as fh:
                np.savez(fh, map_id=self.map_id, n=n, m=m, pose=np.array([a.blick.pose for a in o]).reshape(-1, 3),
                         blick=np.array([[getattr(a.blick, k) for k in self.BLICK] for a in o], float),
                         uv=np.concatenate([a.uv for a in o] + [np.zeros((0, 2))]).astype(np.float32),
                         d=np.concatenate([a.d for a in o] + [np.zeros((0, 128), np.uint8)]),
                         idx=np.concatenate([a.idx for a in o] + [np.zeros(0, int)]).astype(np.uint16),
                         X=np.concatenate([a.X for a in o] + [np.zeros((0, 3))]).astype(np.float32))
            os.replace(tmp, datei)
            log.info("Orte: %d Stellen gesichert (%s)", len(o), datei)
        except OSError as e:
            log.warning("Orte: nicht gesichert (%s): %s", datei, e)

    def _laden(self, datei: str) -> None:
        from .wiedersehen import Blick
        with np.load(datei) as z:
            if str(z["map_id"]) != self.map_id:
                return
            n, m = np.concatenate([[0], np.cumsum(z["n"])]).astype(int), np.concatenate([[0], np.cumsum(z["m"])]).astype(int)
            pose, bl, uv, d, idx, X = (z[k] for k in ("pose", "blick", "uv", "d", "idx", "X"))
        for i in range(len(pose)):
            w = dict(zip(self.BLICK, (float(v) for v in bl[i])))
            w["rand_px"] = int(w["rand_px"])
            self.orte.append(_Ort(Blick(pose=tuple(float(v) for v in pose[i]), **w), None,
                                  uv[n[i]:n[i + 1]].astype(float), d[n[i]:n[i + 1]],
                                  idx[m[i]:m[i + 1]].astype(int), X[m[i]:m[i + 1]].astype(float)))
