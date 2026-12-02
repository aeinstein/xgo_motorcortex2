"""Wandlinien: lange Geraden aus den Wandtreffern der Bodengrenze, als Anker für die Pose in der Raumkarte.

Je Beobachtung (im Thread der Raumkarte, nie in der Bildschleife):
  A. Stücke: Die Treffer eines Bildes (nach Peilung geordnet, bis range_m) werden in gerade Stücke zerlegt
     (Abweichung <= tol_m, keine Lücke > gap_m). Kein Sammeln über mehrere Bilder: Nick und Roll verschieben ein
     Bild starr, gemischte Bilder ergäben ein dickes Band.
  B. Zuordnen: Jedes Stück sucht seine feste Linie (Winkel, Abstand quer, Überlappung längs, gleiche Sichtseite).
     Stufe 1 ([linien] enabled) protokolliert nur Restwinkel und Restabstand je Paar; die Pose bleibt.
  C. Pflegen: Ungematchte Stücke sammeln sich in Kandidaten. Ein Kandidat mittelt seine Lage aus allen Sichtungen
     von verschiedenen Standorten (SICHT_M / SICHT_DEG weiter als die letzte); fest wird er ab min_len_m, fest_n
     solchen Sichtungen und fest_basis_m Abstand zwischen den Standorten (eine Linie aus wenigen Bildern von einer
     Stelle lag bis 4° schief: 15 cm nach 2 m, Fahrt 20261202-171146). Feste Linien bewegen sich nicht mehr (sonst wandert der Anker mit der Drift), sie wachsen
     nur längs. Belegt ist eine Linie nur dort, wo Wand gesehen wurde (Fächer von 5 cm): Türen bleiben offen;
     schaut ein Freistrahl durch ein Fach oder fährt der Rider hindurch, wird es geräumt.

Keine Rechtwinkel-Annahme, jede Linie gilt nur gegen ihre eigene frühere Lage (Nutzer 2026-12-02).
Stand: Stufe 1, nur Unit-Tests; Pose nachführen (pose) und Raster aus Linien (raster) folgen.
"""
from __future__ import annotations

import math
import threading
import time
from collections import deque
from dataclasses import dataclass

import numpy as np

from .mathe import to_world

FACH = 0.05            # Länge eines Belegungsfachs längs der Linie (m)
BEL_MAX = 8            # Sättigung der Belegung je Fach
KAND_ALT_S = 30.0      # Kandidaten ohne Sichtung verfallen
KAND_STUECKE = 200     # so viele Stücke merkt sich ein Kandidat (nur für die Belegung beim Festmachen)
SICHT_M = 0.05         # eine Sichtung zählt und geht in die Lage ein, wenn der Standort so weit von der letzten liegt
SICHT_DEG = 5.0        # oder der Kurs so weit gedreht ist (sonst bestimmt langes Stehen die Lage)
NAH_M = 0.5            # Überlappung: so weit über das belegte Ende hinaus gilt ein Stück noch als dieselbe Linie
WACHS_M = 4.0          # eine Sichtung verlängert eine Linie höchstens so weit
DURCH_FAHR_M = 0.2     # Durchfahren räumt die Fächer so weit um die Stelle
BILD_S = 0.5           # Anzeige höchstens so oft neu aufbauen


@dataclass
class Stueck:
    """Gerades Stück der Bodengrenze eines Bildes: Endpunkte (m), Punktzahl, mittlere Strahllänge."""
    ax: float
    ay: float
    bx: float
    by: float
    n: int
    d: float

    @property
    def laenge(self) -> float:
        return math.hypot(self.bx - self.ax, self.by - self.ay)


def _fit(px, i: int, j: int):
    """Ausgleichsgerade (senkrechte Abstände) durch die Punkte i..j (einschließlich) aus den Präfixsummen
    (px: Zeilen 1, x, y, xx, xy, yy; cumsum summiert der Reihe nach wie eine C-Schleife). Rückgabe: Mitte, Richtung."""
    n = px[0][j + 1] - px[0][i]
    mx, my = (px[1][j + 1] - px[1][i]) / n, (px[2][j + 1] - px[2][i]) / n
    sxx = (px[3][j + 1] - px[3][i]) / n - mx * mx
    sxy = (px[4][j + 1] - px[4][i]) / n - mx * my
    syy = (px[5][j + 1] - px[5][i]) / n - my * my
    th = 0.5 * math.atan2(2.0 * sxy, sxx - syy)
    return mx, my, math.cos(th), math.sin(th)


def stuecke(x: np.ndarray, y: np.ndarray, sel: np.ndarray, d: np.ndarray, cfg) -> list[Stueck]:
    """Gerade Stücke aus den Punkten einer Beobachtung. x, y: Punkte je Strahl in Strahlreihenfolge; sel: Strahl ist
    ein Treffer in Reichweite; d: Strahllänge. Ketten enden an Nicht-Treffern und an Lücken > gap_m; jede Kette wird
    am Punkt der größten Abweichung von der Sehne geteilt, bis jedes Teil in tol_m liegt, Nachbarn werden wieder
    vereint, wenn die gemeinsame Ausgleichsgerade in tol_m bleibt."""
    out: list[Stueck] = []
    n = len(x)
    if n < 2:
        return out
    x = np.where(sel, x, 0.0)
    y = np.where(sel, y, 0.0)
    eins = np.ones(n)
    pre = [np.concatenate(([0.0], np.cumsum(a))) for a in (eins, x, y, x * x, x * y, y * y)]
    schritt = np.hypot(np.diff(x), np.diff(y))
    bruch = ~sel[1:] | ~sel[:-1] | (schritt > cfg.gap_m)
    grenzen = np.flatnonzero(bruch)
    anf = 0
    for g in list(grenzen) + [n - 1]:
        i, j = anf, int(g)
        anf = int(g) + 1
        if j - i + 1 < cfg.seg_min_pts or not sel[i]:
            continue
        # teilen (Sehne), ohne Rekursion
        teile, stapel = [], [(i, j)]
        while stapel:
            a, b = stapel.pop()
            if b - a < 2:
                teile.append((a, b))
                continue
            ux, uy = x[b] - x[a], y[b] - y[a]
            ln = math.hypot(ux, uy)
            if ln < 1e-9:
                teile.append((a, b))
                continue
            dev = np.abs((x[a + 1:b] - x[a]) * uy - (y[a + 1:b] - y[a]) * ux) / ln
            m = int(np.argmax(dev))
            if dev[m] > cfg.tol_m:
                stapel.append((a + 1 + m, b))
                stapel.append((a, a + 1 + m))
            else:
                teile.append((a, b))
        teile.sort()
        # Nachbarn vereinen, wenn die gemeinsame Gerade passt
        k = 0
        while k + 1 < len(teile):
            a, b = teile[k][0], teile[k + 1][1]
            if _abw(x, y, pre, a, b) <= cfg.tol_m:
                teile[k:k + 2] = [(a, b)]
                k = max(0, k - 1)
            else:
                k += 1
        for a, b in teile:
            if b - a + 1 < cfg.seg_min_pts:
                continue
            mx, my, tx, ty = _fit(pre, a, b)
            sa = (x[a] - mx) * tx + (y[a] - my) * ty
            sb = (x[b] - mx) * tx + (y[b] - my) * ty
            if abs(sb - sa) < cfg.seg_min_m:
                continue
            out.append(Stueck(mx + sa * tx, my + sa * ty, mx + sb * tx, my + sb * ty, b - a + 1,
                              float(np.mean(d[a:b + 1]))))
    return out


def _abw(x, y, pre, a: int, b: int) -> float:
    """Größte senkrechte Abweichung der Punkte a..b von ihrer Ausgleichsgeraden."""
    mx, my, tx, ty = _fit(pre, a, b)
    return float(np.max(np.abs((x[a:b + 1] - mx) * ty - (y[a:b + 1] - my) * tx)))


class Linie:
    """Eine Wandlinie im Karten-KS. Ursprung (ox, oy), Richtung (tx, ty), Normale (nx, ny) zur Sichtseite.
    Kandidat: Lage aus den Momenten aller gezählten Sichtungen (nach Länge gewichtet), teile nur für die Belegung
    beim Festmachen. Fest: Lage eingefroren, bel = Belegung je Fach ab s0 (m längs ab Ursprung)."""
    __slots__ = ("ox", "oy", "tx", "ty", "nx", "ny", "s0", "bel", "fest", "sicht", "t_zuletzt", "teile",
                 "smin", "smax", "mom", "ea", "eb", "ort", "box", "t_sicht")

    def __init__(self, st: Stueck, rx: float, ry: float, th: float, t: float):
        self.teile = [(st.ax, st.ay, st.bx, st.by)]
        self.fest = False
        self.sicht = 1
        self.t_zuletzt = self.t_sicht = t
        self.bel = None
        self.s0 = 0.0
        self.nx = self.ny = 0.0
        self.mom = [0.0] * 6                       # Summen w, w·x, w·y, w·x², w·x·y, w·y²
        self.ea, self.eb = (st.ax, st.ay), (st.bx, st.by)      # äußerste Punkte längs
        self.ort = (rx, ry, th)                    # Standort der letzten gezählten Sichtung
        self.box = [rx, ry, rx, ry]                # Rahmen um die Standorte der gezählten Sichtungen
        self._summe(st)
        self._lage(rx, ry)
        self._spanne(st)

    def _summe(self, st: Stueck) -> None:
        w = math.hypot(st.bx - st.ax, st.by - st.ay)
        m = self.mom
        for x, y in ((st.ax, st.ay), (st.bx, st.by), (0.5 * (st.ax + st.bx), 0.5 * (st.ay + st.by))):
            m[0] += w
            m[1] += w * x
            m[2] += w * y
            m[3] += w * x * x
            m[4] += w * x * y
            m[5] += w * y * y

    def _lage(self, rx: float | None = None, ry: float | None = None) -> None:
        """Lage aus den Momenten (Endpunkte und Mitte jedes gezählten Stücks, nach Länge gewichtet)."""
        sw, swx, swy, sxx, sxy, syy = self.mom
        mx, my = swx / sw, swy / sw
        th = 0.5 * math.atan2(2.0 * (sxy / sw - mx * my), (sxx / sw - mx * mx) - (syy / sw - my * my))
        tx, ty = math.cos(th), math.sin(th)
        nx, ny = -ty, tx
        if rx is not None:                         # Normale zeigt zur Seite, von der die Wand gesehen wird
            if (rx - mx) * nx + (ry - my) * ny < 0:
                nx, ny = -nx, -ny
        elif nx * self.nx + ny * self.ny < 0:
            nx, ny = -nx, -ny
        self.ox, self.oy, self.tx, self.ty, self.nx, self.ny = mx, my, tx, ty, nx, ny

    def _spanne(self, st: Stueck) -> None:
        """Spanne längs aus den bisherigen äußersten Punkten und dem neuen Stück (in der aktuellen Lage)."""
        pk = (self.ea, self.eb, (st.ax, st.ay), (st.bx, st.by))
        s = [(x - self.ox) * self.tx + (y - self.oy) * self.ty for x, y in pk]
        i, j = s.index(min(s)), s.index(max(s))
        self.ea, self.eb, self.smin, self.smax = pk[i], pk[j], s[i], s[j]

    def basis(self) -> float:
        """Abstand der Standorte, von denen die Linie gezählt gesehen wurde (Diagonale ihres Rahmens, m)."""
        return math.hypot(self.box[2] - self.box[0], self.box[3] - self.box[1])

    def dazu(self, st: Stueck, t: float, rx: float = 0.0, ry: float = 0.0, th: float = 0.0) -> None:
        self.t_zuletzt = t
        if self.fest:
            self.sicht += 1
            self.belegen(st)
            return
        self.teile.append((st.ax, st.ay, st.bx, st.by))
        if len(self.teile) > KAND_STUECKE:
            del self.teile[0]
        ox, oy, oth = self.ort
        neu = (math.hypot(rx - ox, ry - oy) >= SICHT_M
               or abs((th - oth + math.pi) % (2.0 * math.pi) - math.pi) >= math.radians(SICHT_DEG))
        if neu or t == self.t_sicht:               # zweites Stück desselben Bildes gehört zur selben Sichtung
            if neu:
                self.sicht += 1
                self.ort, self.t_sicht = (rx, ry, th), t
                b = self.box
                b[0], b[1], b[2], b[3] = min(b[0], rx), min(b[1], ry), max(b[2], rx), max(b[3], ry)
            self._summe(st)
            self._lage()
        self._spanne(st)

    def festmachen(self) -> None:
        """Lage einfrieren, Belegung aus den gesammelten Stücken."""
        self.fest = True
        self.s0 = math.floor(self.smin / FACH) * FACH
        self.bel = np.zeros(max(1, int(math.ceil((self.smax - self.s0) / FACH))), np.int8)
        teile, self.teile = self.teile, []
        for ax, ay, bx, by in teile:
            self.belegen(Stueck(ax, ay, bx, by, 0, 0.0))

    def belegen(self, st: Stueck) -> bool:
        """Fächer unter dem Stück um 1 erhöhen (gesättigt), die Linie wächst dabei längs. False: nichts geändert."""
        sa = (st.ax - self.ox) * self.tx + (st.ay - self.oy) * self.ty
        sb = (st.bx - self.ox) * self.tx + (st.by - self.oy) * self.ty
        if sa > sb:
            sa, sb = sb, sa
        if sa < self.smin - WACHS_M or sb > self.smax + WACHS_M:
            return False
        i0 = int(math.floor((sa - self.s0) / FACH))
        i1 = int(math.floor((sb - self.s0) / FACH))
        if i0 < 0:
            self.bel = np.concatenate((np.zeros(-i0, np.int8), self.bel))
            self.s0 += i0 * FACH
            i1 -= i0
            i0 = 0
        if i1 >= len(self.bel):
            self.bel = np.concatenate((self.bel, np.zeros(i1 + 1 - len(self.bel), np.int8)))
        teil = self.bel[i0:i1 + 1]
        np.minimum(teil + 1, BEL_MAX, out=teil)
        self._enden()
        return True

    def _enden(self) -> None:
        idx = np.flatnonzero(self.bel > 0)
        if len(idx):
            self.smin, self.smax = self.s0 + idx[0] * FACH, self.s0 + (idx[-1] + 1) * FACH
        else:
            self.smin = self.smax = self.s0

    def laenge(self) -> float:
        return float(np.count_nonzero(self.bel > 0)) * FACH if self.fest else self.smax - self.smin

    def abschnitte(self) -> list[tuple[float, float, float, float]]:
        """Belegte Abschnitte als Strecken (x1, y1, x2, y2); Kandidat: seine ganze Spanne."""
        if not self.fest:
            runs = [(self.smin, self.smax)]
        else:
            b = np.concatenate(([0], (self.bel > 0).astype(np.int8), [0]))
            d = np.diff(b)
            runs = [(self.s0 + a * FACH, self.s0 + e * FACH) for a, e in zip(np.flatnonzero(d == 1),
                                                                           np.flatnonzero(d == -1))]
        return [(self.ox + a * self.tx, self.oy + a * self.ty, self.ox + e * self.tx, self.oy + e * self.ty)
                for a, e in runs]


class Wandlinien:
    """Linienliste einer Raumkarte. Geändert wird nur im Thread, der schritt() ruft (GridWorker oder Regelschritt
    ohne Thread); Anzeige und Speichern lesen fertige Kopien (bild, zustand())."""

    def __init__(self, cfg):
        self.cfg = cfg
        self._lock = threading.Lock()
        self.ms = 0.0
        self.ms_max = 0.0
        self.reset()

    def reset(self) -> None:
        with self._lock:
            self.linien: list[Linie] = []
            self.weg = 0.0
            self._pos: tuple | None = None
            self._par = None                       # feste Linien als Feld (für die Zuordnung), None = neu bauen
            self.bild = (np.zeros((0, 4)), np.zeros((0, 4)))   # (feste Abschnitte, Kandidaten) für render
            self._bild_t = 0.0
            self._bild_alt = True
            self._verfall_t = 0.0
            self.paare = 0
            self.mehrdeutig = 0
            self._rest = np.zeros(4)               # Summe dth, dth², dq, dq² (Grad, m)
            self.protokoll: deque = deque(maxlen=4000)   # (t, dth_deg, dq_m, d_m, laenge_m, frontal) je Paar

    # ---- Zuordnung ------------------------------------------------------------------------------------------
    def _feste(self):
        if self._par is None:
            f = [l for l in self.linien if l.fest]
            self._par = (f, np.array([(l.nx, l.ny, l.nx * l.ox + l.ny * l.oy, l.tx, l.ty, l.ox, l.oy, l.smin, l.smax)
                                      for l in f], float).reshape(-1, 9))
        return self._par

    def _passt(self, st: Stueck, rx: float, ry: float, P: np.ndarray):
        """Je Linie (Zeilen von P): Abstand quer (m, Mittel der Beträge beider Endpunkte) oder inf, wenn das Stück
        nicht zu ihr gehört (Winkel, Abstand, Überlappung, Sichtseite)."""
        cfg = self.cfg
        ux, uy = st.bx - st.ax, st.by - st.ay
        ln = math.hypot(ux, uy)
        da = P[:, 0] * st.ax + P[:, 1] * st.ay - P[:, 2]
        db = P[:, 0] * st.bx + P[:, 1] * st.by - P[:, 2]
        cw = np.abs(P[:, 3] * ux + P[:, 4] * uy) / ln
        sa = (st.ax - P[:, 5]) * P[:, 3] + (st.ay - P[:, 6]) * P[:, 4]
        sb = (st.bx - P[:, 5]) * P[:, 3] + (st.by - P[:, 6]) * P[:, 4]
        ueber = np.minimum(np.maximum(sa, sb), P[:, 8] + NAH_M) - np.maximum(np.minimum(sa, sb), P[:, 7] - NAH_M)
        seite = P[:, 0] * rx + P[:, 1] * ry - P[:, 2]
        ok = ((cw >= math.cos(math.radians(cfg.tor_deg))) & (np.maximum(np.abs(da), np.abs(db)) <= cfg.tor_m)
              & (ueber >= cfg.overlap_m) & (seite > 0))
        return np.where(ok, 0.5 * (np.abs(da) + np.abs(db)), np.inf), da, db

    def _zuordnen(self, st: Stueck, rx: float, ry: float, linien: list, P: np.ndarray):
        """Beste Linie für das Stück: (Index, da, db); -1 = keine, -2 = mehrdeutig (zwei Linien fast gleich nah)."""
        if not len(P):
            return -1, 0.0, 0.0
        q, da, db = self._passt(st, rx, ry, P)
        k = int(np.argmin(q))
        if not math.isfinite(q[k]):
            return -1, 0.0, 0.0
        if len(q) > 1:
            z = float(np.partition(q, 1)[1])
            if z - q[k] < 2.0 * self.cfg.tol_m:
                self.mehrdeutig += 1
                return -2, 0.0, 0.0
        return k, float(da[k]), float(db[k])

    # ---- eine Beobachtung -----------------------------------------------------------------------------------
    def schritt(self, gm, t: float, pose: tuple, fs, pitch_dev: float):
        """Eine Beobachtung verarbeiten. Rückgabe: Korrektur k der Pose oder None (Stufe 1: immer None)."""
        if fs is None or fs.columns is None or not gm.pose_ok:
            return None
        t0 = time.perf_counter()
        cfg = self.cfg
        _, bear, dist, free_len, start, ok, hit = gm._rays(fs, pitch_dev)
        cb, sb = np.cos(bear), np.sin(bear)
        off = gm.geo.cam_fwd
        with np.errstate(invalid="ignore"):
            sel = hit & (dist <= cfg.range_m)
        d = np.where(sel, dist, 0.0)
        ss = stuecke(off + d * cb, d * sb, sel, d, cfg)
        x0, y0, th = pose
        c, s = math.cos(th), math.sin(th)
        fx, fy = x0 + off * c, y0 + off * s                    # Kamerafußpunkt in der Karte
        with self._lock:
            if self._pos is not None:
                dw = math.hypot(x0 - self._pos[0], y0 - self._pos[1])
                if dw < 1.0:
                    self.weg += dw
                    if not gm.locked:
                        self._durchfahren(self._pos, (x0, y0))
            self._pos = (x0, y0)
            pflegen = not gm.locked
            for st in ss:
                (ax, bx), (ay, by) = to_world(pose, np.array([st.ax, st.bx]), np.array([st.ay, st.by]))
                w = Stueck(float(ax), float(ay), float(bx), float(by), st.n, st.d)
                feste, P = self._feste()
                k, da, db = self._zuordnen(w, fx, fy, feste, P)
                if k >= 0:
                    l = feste[k]
                    self._rest_merken(t, w, l, da, db, c, s)
                    if pflegen:
                        l.dazu(w, t)
                        P[k, 7], P[k, 8] = l.smin, l.smax
                        self._bild_alt = True
                    continue
                if not pflegen or k == -2:          # mehrdeutig: weder messen noch pflegen noch neu anlegen
                    continue
                kand = [k for k in self.linien if not k.fest]
                Pk = np.array([(k.nx, k.ny, k.nx * k.ox + k.ny * k.oy, k.tx, k.ty, k.ox, k.oy, k.smin, k.smax)
                               for k in kand], float).reshape(-1, 9)
                k, _, _ = self._zuordnen(w, fx, fy, kand, Pk)
                if k >= 0:
                    l = kand[k]
                    l.dazu(w, t, fx, fy, th)
                    if (l.smax - l.smin >= cfg.min_len_m and l.sicht >= cfg.fest_n
                            and l.basis() >= cfg.fest_basis_m):
                        l.festmachen()
                        self._par = None
                elif k == -1 and len(self.linien) < cfg.max_linien:
                    self.linien.append(Linie(w, fx, fy, th, t))
                self._bild_alt = True
            if pflegen:
                self._durchsicht(fx, fy, th, bear, free_len, ok)
                if t - self._verfall_t > 1.0:
                    self._verfall_t = t
                    n = len(self.linien)
                    self.linien = [l for l in self.linien if l.fest or t - l.t_zuletzt <= KAND_ALT_S]
                    self._bild_alt |= len(self.linien) != n
            if self._bild_alt and t - self._bild_t >= BILD_S:
                self._bild_bauen(t)
        ms = (time.perf_counter() - t0) * 1000
        self.ms = 0.9 * self.ms + 0.1 * ms if self.ms else ms
        self.ms_max = max(0.98 * self.ms_max, ms)
        return None

    def _rest_merken(self, t: float, w: Stueck, l: Linie, da: float, db: float, c: float, s: float) -> None:
        """Restwinkel (Stück gegen Linie, Grad, links +) und Restabstand quer (m, + = zur Sichtseite) eines Paars."""
        ux, uy = w.bx - w.ax, w.by - w.ay
        if ux * l.tx + uy * l.ty < 0:
            ux, uy = -ux, -uy
        dth = math.degrees(math.atan2(l.tx * uy - l.ty * ux, l.tx * ux + l.ty * uy))
        dq = 0.5 * (da + db)
        self.paare += 1
        self._rest += (dth, dth * dth, dq, dq * dq)
        self.protokoll.append((t, dth, dq, w.d, w.laenge, abs(l.nx * c + l.ny * s)))

    def _durchsicht(self, fx: float, fy: float, th: float, bear, free_len, ok) -> None:
        """Freistrahlen, die durch ein belegtes Fach einer festen Linie schauen (mehr als durch_m dahinter frei),
        bauen es ab: offene Tür, verrücktes Möbel."""
        cfg = self.cfg
        feste, P = self._feste()
        if not len(P):
            return
        h = P[:, 0] * fx + P[:, 1] * fy - P[:, 2]
        sf = (fx - P[:, 5]) * P[:, 3] + (fy - P[:, 6]) * P[:, 4]
        nah = np.flatnonzero((h > 0) & (h < cfg.range_m) & (sf > P[:, 7] - cfg.range_m) & (sf < P[:, 8] + cfg.range_m))
        if not len(nah):
            return
        ux, uy = np.cos(th + bear), np.sin(th + bear)
        frei = np.where(ok, free_len, -1.0)
        for k in nah:
            l = feste[k]
            nu = l.nx * ux + l.ny * uy
            with np.errstate(divide="ignore", invalid="ignore"):
                r = np.where(nu < -1e-6, -h[k] / nu, np.inf)
            durch = (r > 0.15) & (r <= cfg.range_m) & (frei > r + cfg.durch_m)
            if not durch.any():
                continue
            sx = (fx + r[durch] * ux[durch] - l.ox) * l.tx + (fy + r[durch] * uy[durch] - l.oy) * l.ty
            i = np.unique(np.floor((sx - l.s0) / FACH).astype(np.int64))
            i = i[(i >= 0) & (i < len(l.bel))]
            i = i[l.bel[i] > 0]
            if len(i):
                l.bel[i] -= 1
                l._enden()
                P[k, 7], P[k, 8] = l.smin, l.smax
                self._bild_alt = True

    def _durchfahren(self, a: tuple, b: tuple) -> None:
        """Fährt der Rider durch eine feste Linie, ist dort keine Wand: Fächer um die Stelle räumen."""
        feste, P = self._feste()
        if not len(P):
            return
        ha = P[:, 0] * a[0] + P[:, 1] * a[1] - P[:, 2]
        hb = P[:, 0] * b[0] + P[:, 1] * b[1] - P[:, 2]
        for k in np.flatnonzero((ha > 0) != (hb > 0)):
            l = feste[k]
            f = ha[k] / (ha[k] - hb[k])
            sx = (a[0] + f * (b[0] - a[0]) - l.ox) * l.tx + (a[1] + f * (b[1] - a[1]) - l.oy) * l.ty
            i0 = max(0, int(math.floor((sx - DURCH_FAHR_M - l.s0) / FACH)))
            i1 = min(len(l.bel), int(math.floor((sx + DURCH_FAHR_M - l.s0) / FACH)) + 1)
            if i1 > i0 and l.bel[i0:i1].any():
                l.bel[i0:i1] = 0
                l._enden()
                P[k, 7], P[k, 8] = l.smin, l.smax
                self._bild_alt = True

    # ---- Anzeige, Status, Speichern -------------------------------------------------------------------------
    def _bild_bauen(self, t: float) -> None:
        f = [a for l in self.linien if l.fest for a in l.abschnitte()]
        k = [a for l in self.linien if not l.fest for a in l.abschnitte()]
        self.bild = (np.array(f, float).reshape(-1, 4), np.array(k, float).reshape(-1, 4))
        self._bild_t, self._bild_alt = t, False

    def info(self) -> dict:
        n = max(1, self.paare)
        s = self._rest
        fest = [l for l in self.linien if l.fest]
        return {"fest": len(fest), "kandidaten": len(self.linien) - len(fest),
                "laenge_m": round(sum(l.laenge() for l in fest), 2), "paare": self.paare,
                "mehrdeutig": self.mehrdeutig,
                "rest_deg": [round(float(s[0]) / n, 2), round(math.sqrt(s[1] / n), 2)],        # Mittel, quadr. Mittel
                "rest_cm": [round(100 * float(s[2]) / n, 1), round(100 * math.sqrt(s[3] / n), 1)],
                "ms": round(self.ms, 2), "ms_max": round(self.ms_max, 2)}

    def rest_gruppen(self) -> dict:
        """Restwinkel und -abstand der letzten Paare nach Lage der Wand: frontal (Normale längs der Blickrichtung),
        seitlich, schräg; je Gruppe Anzahl, Mittel und quadratisches Mittel (Grad, cm). Für die Auswertung
        aufgezeichneter Fahrten: Ein Mittel ungleich null ist ein systematischer Fehler (Roll, Nick)."""
        p = np.array(self.protokoll, float).reshape(-1, 6)
        out = {}
        for name, m in (("frontal", p[:, 5] > 0.8), ("schraeg", (p[:, 5] <= 0.8) & (p[:, 5] >= 0.4)),
                        ("seitlich", p[:, 5] < 0.4), ("nah <0,8 m", p[:, 3] < 0.8), ("fern >=0,8 m", p[:, 3] >= 0.8)):
            q = p[m]
            if len(q):
                out[name] = {"n": int(len(q)), "grad": [round(float(q[:, 1].mean()), 2),
                                                        round(float(np.sqrt((q[:, 1] ** 2).mean())), 2)],
                             "cm": [round(float(100 * q[:, 2].mean()), 1),
                                    round(float(100 * np.sqrt((q[:, 2] ** 2).mean())), 1)]}
        return out

    def zustand(self) -> dict:
        """Feste Linien für die Kartendatei (npz-Schlüssel); Kandidaten werden nicht gespeichert."""
        with self._lock:
            f = [l for l in self.linien if l.fest]
            par = np.array([(l.ox, l.oy, l.tx, l.ty, l.nx, l.ny, l.s0, l.sicht) for l in f], np.float64).reshape(-1, 8)
            bel = np.concatenate([l.bel for l in f]) if f else np.zeros(0, np.int8)
            off = np.cumsum([0] + [len(l.bel) for l in f]).astype(np.int64)
        return {"lin_v": 1, "lin_par": par, "lin_bel": bel, "lin_off": off}

    def laden(self, d) -> None:
        """Linien aus einer Kartendatei übernehmen (d: geöffnete npz oder dict); ohne die Schlüssel leer."""
        self.reset()
        if "lin_par" not in getattr(d, "files", d):
            return
        par, bel, off = np.asarray(d["lin_par"], float), np.asarray(d["lin_bel"], np.int8), np.asarray(d["lin_off"])
        with self._lock:
            for k, p in enumerate(par):
                l = Linie.__new__(Linie)
                l.ox, l.oy, l.tx, l.ty, l.nx, l.ny, l.s0 = (float(v) for v in p[:7])
                l.sicht, l.fest, l.t_zuletzt, l.teile = int(p[7]), True, 0.0, []
                l.bel = bel[int(off[k]):int(off[k + 1])].copy()
                l._enden()
                self.linien.append(l)
            self._par = None
            self._bild_bauen(0.0)
