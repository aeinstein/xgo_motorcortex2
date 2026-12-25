"""Kurzzeit-Hinderniskarte im Roboter-KS (Ursprung Radachse) + Bahnprüfung.

Die Kamera sieht nur ±31°. Beim Drehen um eine Ecke verschwindet das
Hindernis aus dem Bild, ist aber noch da. Deshalb werden die Bodengrenzen aus
der Freiraumschätzung als Punkte (x vorn, y links, Meter) gespeichert, mit der
Eigenbewegung (Kurs aus Ego-Motion, Strecke aus Fahrbefehl) mitgeführt und
nach einigen Sekunden vergessen.

Mitdrehen, Eintragen (freiräumen, ausdünnen, vergessen), Bestätigen und die Bahnprüfung rechnet der
C++-Kern (native/navfast.cpp), wenn gebaut; die numpy-Wege hier liefern dasselbe. Änderungen in beiden machen.
"""
from __future__ import annotations

import dataclasses
import math

import numpy as np

from . import navfast
from .freespace import FreeSpace
from .geometry import CamGeometry
from .mathe import arc_step


class LocalMap:
    def __init__(self, geo: CamGeometry, fs_width: int, fs_height: int,
                 max_age_s: float = 6.0, max_range_m: float = 2.5, radius_m: float = 0.18,
                 confirm: int = 1, confirm_radius_m: float = 0.08, native: bool = True, mittel_n: int = 0,
                 mittel_quad: float = 0.10, mittel_min_m: float = 0.04):
        self.geo = geo
        self._lib = navfast.lib() if native else None
        self.backend = "c++" if self._lib is not None else "python"
        self.fw, self.fh = fs_width, fs_height
        self.max_age = max_age_s
        self.max_range = max_range_m
        self.radius = radius_m
        self.confirm = max(1, int(confirm))
        self.confirm_radius = confirm_radius_m
        self.pts = np.zeros((0, 2))
        self._conf = np.zeros(0, np.int8)   # je Punkt: -1 ungeprüft, 0 unbestätigt, 1 bestätigt
        self._conf_t = None                 # gilt für dieses self.t (neu bei jeder Änderung der Punktmenge)
        self._conf_ok = None                # (t, reach, Weg bei der Prüfung): _conf gilt für alle Punkte, die damals
                                            # innerhalb reach lagen; move() ändert den Abstand höchstens um |ds|
        self._moved = 0.0                   # Summe |ds| aus move()
        self._r_pts, self._r = None, np.zeros(0)   # Abstand je Punkt, gilt für dieses self.pts (nie verändert, nur ersetzt)
        self.t = np.zeros(0)
        self.obs = np.zeros(0, np.int64)     # Nummer der Beobachtung, aus der der Punkt stammt
        self._obs_n = 0
        self.cnt = np.zeros(0)               # Messungen je Punkt (gedeckelt), mit mittel_n > 0 mehr als 1
        self.mittel_n, self.mittel_quad, self.mittel_min = max(0, int(mittel_n)), mittel_quad, mittel_min_m
        # Eigene Wegsumme (x, y, th) aus move(): Pose der Aufnahme merken (FreeSpace.odo), damit ein Ergebnis aus
        # dem Bodenmodell-Thread dort eingetragen wird, wo es gesehen wurde, nicht 1-3 Bilder später
        self.odo = (0.0, 0.0, 0.0)

    def move(self, ds: float, dyaw: float) -> None:
        """Roboter fuhr ds Meter vor und drehte um dyaw (rad, links +)."""
        x, y, th = self.odo
        self.odo = (x + ds * math.cos(th), y + ds * math.sin(th), th + dyaw)
        if not len(self.pts):
            return
        self._moved += abs(ds)
        c, s = math.cos(-dyaw), math.sin(-dyaw)
        if self._lib is not None:
            self.pts, self._r = navfast.move(self._lib, self.pts, ds, c, s)
            self._r_pts = self.pts
            return
        # ausgeschrieben statt Matrixprodukt: BLAS rundet je nach Rechner anders, so rechnet auch der C++-Kern
        px, py = self.pts[:, 0] - ds, self.pts[:, 1]
        self.pts = np.column_stack([px * c - py * s, px * s + py * c])

    @staticmethod
    def rebase(pts: np.ndarray, frm, to) -> np.ndarray:
        """Punkte im Roboter-KS der Pose frm (x, y, th der Wegsumme) -> Roboter-KS der Pose to."""
        dth = frm[2] - to[2]
        c0, s0 = math.cos(-to[2]), math.sin(-to[2])
        ex, ey = frm[0] - to[0], frm[1] - to[1]
        dx, dy = ex * c0 - ey * s0, ex * s0 + ey * c0
        c, s = math.cos(dth), math.sin(dth)
        px, py = pts[:, 0], pts[:, 1]
        return np.column_stack([px * c - py * s + dx, px * s + py * c + dy])

    def add_freespace(self, fs: FreeSpace, now: float, pitch_dev: float) -> None:
        """Bodengrenzen eintragen. Spalten mit NaN gelten als verdeckt (unbekannt). Mit fs.odo (Wegsumme zur
        Aufnahme) wird im KS der Aufnahme eingetragen und freigeräumt, danach zurück ins aktuelle KS."""
        if fs is None or fs.columns is None:
            return
        self._conf_ok = None           # Punkte werden hin- und zurückgerechnet, auch ohne neue Punkte
        odo = getattr(fs, "odo", None)
        if odo is not None and tuple(odo) != self.odo:
            jetzt = self.odo
            if len(self.pts):
                self.pts = self.rebase(self.pts, jetzt, odo)
            self.odo = tuple(odo)
            try:
                self._add(fs, now, pitch_dev)
            finally:
                self.odo = jetzt
                if len(self.pts):
                    self.pts = self.rebase(self.pts, odo, jetzt)
            return
        self._add(fs, now, pitch_dev)

    def _add(self, fs: FreeSpace, now: float, pitch_dev: float) -> None:
        sc = self.geo.W / self.fw
        span = self.fh - fs.horizon_row
        self._zahl()
        if self._lib is not None:
            # Geometrie, Freiräumen, Anhängen (ausgedünnt) und Vergessen in einem Aufruf im C++-Kern
            # (gleiches Ergebnis wie unten)
            self.pts, self.t, self.obs, self.cnt = navfast.add(
                self._lib, self.pts, self.t, self.obs, self.cnt, fs.columns, fs.known_from, dict(
                obs_n=self._obs_n, cap=self.MAX_POINTS, sc=sc, cx=self.geo.cx, f=self.geo.f, cam_fwd=self.geo.cam_fwd,
                max_range=self.max_range, far_range=self.max_range * 1.5, max_age=self.max_age, now=now,
                lim=self.MIN_SPACING ** 2, mittel_n=self.mittel_n, mittel_tol=self.mittel_quad,
                mittel_min=self.mittel_min, geo=navfast.geo_row(self.geo, self.fh, span, sc, pitch_dev)))
            self._obs_n += 1
            return
        cols = np.asarray(fs.columns, float)
        # Entfernung, ab der die Spalte überhaupt etwas weiß (known_from, FloorNet: None; darunter
        # ist nichts messbar). Spalten ohne messbaren Boden gelten als verdeckt.
        known_from = None
        if fs.known_from is not None:
            kf = np.asarray(fs.known_from, float)
            cols = np.where(kf >= 0.98, np.nan, cols)
            known_from = self.geo.ground_dist_np((self.fh - kf * span) * sc, pitch_dev)
        # Entfernung der Bodengrenze je Spalte (NaN: am/über dem Horizont oder verdeckt)
        dist = self.geo.ground_dist_np((self.fh - cols * span) * sc, pitch_dev)
        self._clear_seen(cols, dist, sc, pitch_dev, known_from)
        idx = np.arange(0, len(cols), 2)
        v, d = cols[idx], dist[idx]
        with np.errstate(invalid="ignore"):
            ok = (v < 0.98) & np.isfinite(d) & (d <= self.max_range)
        if ok.any():
            i, d = idx[ok], d[ok]
            x_full = (i + 0.5) * sc
            cnt = np.ones(len(d))
            if self.mittel_n and len(self.pts):
                d, cnt = self._mitteln(d, (self.geo.cx - x_full) / self.geo.f, sc)
            y = d * (self.geo.cx - x_full) / self.geo.f       # d * tan(Peilung)
            # Ursprung = Radachse: d zählt ab Kamerafußpunkt, der cam_fwd davor liegt
            new_pts = np.column_stack([d + self.geo.cam_fwd, y])
            keep = self._thin(new_pts)
            new_pts = new_pts[keep]
            self.pts = np.vstack([self.pts, new_pts])
            self.t = np.concatenate([self.t, np.full(len(new_pts), now)])
            self.obs = np.concatenate([self.obs, np.full(len(new_pts), self._obs_n, np.int64)])
            self.cnt = np.concatenate([self.cnt, cnt[keep]])
        self._obs_n += 1
        self._prune(now)

    def _zahl(self) -> np.ndarray:
        """Messungen je Punkt; wurden die Punkte von außen gesetzt, zählt jeder als eine."""
        if len(self.cnt) != len(self.pts):
            self.cnt = np.ones(len(self.pts))
        return self.cnt

    def _mitteln(self, d: np.ndarray, ta: np.ndarray, sc: float) -> tuple[np.ndarray, np.ndarray]:
        """Mittelwert der Entfernung je Strahl ([map] mittel_n). d: neue Entfernung nach vorn, ta: tan(Peilung).
        Die einzelne Entfernung streut mit dem Quadrat (±5 cm bei 1 m, ±30 cm bei 2,2 m), im Mittel stimmt sie
        (Fahrt 20261225-143311). Lagen alle Messungen einzeln in der Karte, löschte das Freiräumen nur die zu nahen,
        und die Wand wanderte beim Zufahren nach hinten. Deshalb: alte Punkte derselben Richtung, die näher als
        max(mittel_min, mittel_quad · d²) an der neuen Messung liegen, und die Messung werden ein Punkt.
        Rückgabe: Entfernung und Zahl der Messungen je Strahl; die verwendeten alten Punkte fallen weg."""
        x, y = self.pts[:, 0] - self.geo.cam_fwd, self.pts[:, 1]
        tol = np.maximum(self.mittel_min, self.mittel_quad * d * d)
        nah = ((x > 0.05) & (np.abs(x - d[:, None]) < tol[:, None])
               & (np.abs(y - x * ta[:, None]) < np.maximum(0.02, 1.5 * sc / self.geo.f * x)))
        # cumsum statt sum: der Reihe nach addiert wie im C++-Kern
        sw = np.cumsum(nah * self.cnt, axis=1)[:, -1]
        sx = np.cumsum(nah * (self.cnt * x), axis=1)[:, -1]
        anz = nah.sum(axis=1)
        h = anz > 0
        w = np.minimum(sw[h] / anz[h], float(self.mittel_n))
        d, cnt = d.copy(), np.ones(len(d))
        d[h] = (w * (sx[h] / sw[h]) + d[h]) / (w + 1.0)
        cnt[h] = w + 1.0
        rest = ~nah.any(axis=0)
        self.pts, self.t, self.obs, self.cnt = self.pts[rest], self.t[rest], self.obs[rest], self.cnt[rest]
        return d, cnt

    def _clear_seen(self, cols: np.ndarray, dist: np.ndarray, sc: float, pitch_dev: float,
                    known_from: np.ndarray | None = None) -> None:
        """Alte Punkte entfernen, wo die neue Beobachtung freien Boden zeigt.

        Ohne Freiräumen bleiben falsch (zu nah) geschätzte Grenzen bis max_age liegen
        und rücken beim Vorwärtsfahren in die Bahn. Ein Punkt wird nur gelöscht, wenn er
        im Sichtfeld liegt, jenseits der unteren Bildkante, und deutlich vor der jetzt
        gemessenen Grenze dieser Spalte (Toleranz wächst mit der Entfernung, weil die
        Bodenentfernung bei Nickfehlern quadratisch schlechter wird). known_from: je
        Spalte die Entfernung, ab der der Boden messbar ist; davor wird nichts gelöscht."""
        if not len(self.pts):
            return
        n = len(cols)
        known = np.isfinite(cols)                       # NaN = verdeckt -> nichts löschen
        with np.errstate(invalid="ignore"):
            free = known & ((cols >= 0.98) | ~np.isfinite(dist))   # frei bis zum Horizont
        rng = np.where(free, self.max_range, np.minimum(dist, self.max_range))
        rng[~known] = np.nan
        near = self.geo.ground_dist(self.geo.H - 1, pitch_dev) or 0.0
        # Spalte und Entfernungen gelten ab Kamera, die Punkte ab Radachse
        x, y = self.pts[:, 0] - self.geo.cam_fwd, self.pts[:, 1]
        ahead = x > 1e-3
        col = np.full(len(x), -1)
        xf = self.geo.cx - self.geo.f * y[ahead] / x[ahead]
        col[ahead] = np.floor(xf / sc).astype(int)
        inside = ahead & (col >= 1) & (col < n - 1)   # Randspalten auslassen
        r = np.full(len(x), np.nan)
        r[inside] = rng[col[inside]]
        lo = np.full(len(x), near)
        if known_from is not None:
            kf = np.where(np.isfinite(known_from), known_from, np.inf)   # NaN: nie messbar
            lo[inside] = np.maximum(near, kf[col[inside]])
        with np.errstate(invalid="ignore"):
            drop = inside & np.isfinite(r) & (x > lo) & (x < r - (0.1 + 0.15 * r))
        if drop.any():
            self.pts, self.t, self.obs, self.cnt = self.pts[~drop], self.t[~drop], self.obs[~drop], self.cnt[~drop]

    def _prune(self, now: float) -> None:
        if not len(self.pts):
            return
        keep = (now - self.t < self.max_age) & (np.hypot(self.pts[:, 0], self.pts[:, 1]) < self.max_range * 1.5)
        if len(keep) > self.MAX_POINTS:
            keep[: len(keep) - self.MAX_POINTS] = False
        self.pts, self.t, self.obs, self.cnt = self.pts[keep], self.t[keep], self.obs[keep], self.cnt[keep]

    @staticmethod
    def _distinct(near: np.ndarray, obs: np.ndarray) -> np.ndarray:
        """Je Zeile von near: Anzahl verschiedener obs-Werte unter den markierten Spalten."""
        if not near.shape[1]:
            return np.zeros(near.shape[0], np.int32)
        _, oid = np.unique(obs, return_inverse=True)
        onehot = np.zeros((len(obs), oid.max() + 1), np.float32)
        onehot[np.arange(len(obs)), oid] = 1.0
        return ((near.astype(np.float32) @ onehot) > 0).sum(axis=1).astype(np.int32)

    MIN_SPACING = 0.02   # m zwischen benachbarten Punkten einer Beobachtung
    MAX_POINTS = 3000    # mehr merkt sich die Karte nicht (die ältesten fallen weg)

    @classmethod
    def _thin(cls, pts: np.ndarray) -> list:
        """Nahe Grenzpunkte liegen nur Millimeter auseinander (jede 2. Bildspalte); für den
        Sicherheitsradius genügt ein Abstand von MIN_SPACING. Rückgabe: Nummern der Punkte, die bleiben."""
        if len(pts) < 2:
            return list(range(len(pts)))
        # Python-Floats statt numpy-Einzelzugriffe (gleiche Schleife, ~10x schneller)
        xs, ys = pts[:, 0].tolist(), pts[:, 1].tolist()
        lim = cls.MIN_SPACING ** 2
        keep = [0]
        qx, qy = xs[0], ys[0]
        for i in range(1, len(xs)):
            x, y = xs[i], ys[i]
            dx, dy = x - qx, y - qy
            if dx * dx + dy * dy >= lim:                # Produkte statt ** 2: rundet wie der C++-Kern
                keep.append(i)
                qx, qy = x, y
        return keep

    CONF_SPARE_M = 0.10   # _conf_bis: so viel weiter voraus mitbestätigen

    def _dist(self) -> np.ndarray:
        """Abstand je Punkt zum Rider, einmal je Lage der Punkte (move/add ersetzen self.pts)."""
        if self._r_pts is not self.pts:
            self._r_pts, self._r = self.pts, np.hypot(self.pts[:, 0], self.pts[:, 1])
        return self._r

    def _conf_bis(self, reach: float):
        """Sorgt dafür, dass _conf für alle Punkte innerhalb reach gilt (1 bestätigt, 0 nicht, sonst -1 ungeprüft),
        und liefert es; None, wenn jeder Punkt zählt (confirm <= 1). Je Lage der Punkte nur einmal gerechnet."""
        if self.confirm <= 1:
            return None
        # Das Ergebnis je Punkt ändert sich nur mit der Punktmenge: move() verschiebt alle gleich. Der
        # Regelschritt fragt mehrmals je Takt, am RiderPi kostete das bei ~2000 Punkten ~27 ms CPU.
        if self._conf_t is not self.t or len(self._conf) != len(self.pts):
            self._conf_t, self._conf = self.t, np.full(len(self.pts), -1, np.int8)
            self._conf_ok = None
        ok = self._conf_ok
        if ok is not None and ok[0] is self.t and reach + (self._moved - ok[2]) <= ok[1]:
            return self._conf
        reach += self.CONF_SPARE_M    # Reserve: die nächsten Regelschritte (Fahrt, kleinerer reach) prüfen nicht neu
        r = self._dist()
        need = (r < reach) & (self._conf < 0)
        if need.any():
            nb = r < r[need].max() + self.confirm_radius
            if self._lib is not None:
                navfast.confirm(self._lib, self.pts, self.obs, need, nb, self.confirm_radius, self.confirm, self._conf)
            else:
                C, P, O = self.pts[need], self.pts[nb], self.obs[nb]
                near = ((C[:, None, :] - P[None, :, :]) ** 2).sum(-1) < self.confirm_radius ** 2
                self._conf[need] = self._distinct(near, O) >= self.confirm
            if self.mittel_n:                       # ein gemittelter Punkt steht selbst für mehrere Bilder
                self._conf[need & (self._zahl() >= self.confirm)] = 1
        self._conf_ok = (self.t, reach, self._moved)
        return self._conf

    def confirmed_points(self, reach: float = math.inf) -> np.ndarray:
        """Punkte innerhalb reach, in deren Nähe Beobachtungen aus mindestens `confirm`
        Bildern liegen. Fehlalarme des Bodenmodells (Reflexe, Fugen) flackern, echte
        Hindernisse nicht. Exakt gezählt, aber nur im Nahbereich; die Punktdichte begrenzt
        add_freespace (MIN_SPACING), sonst wüchse der Aufwand quadratisch."""
        if not len(self.pts):
            return self.pts
        cand = self._dist() < reach
        if self.confirm <= 1 or not cand.any():
            return self.pts[cand]
        return self.pts[cand & (self._conf_bis(reach) == 1)]

    def confirmed_later(self, reach: float):
        """Funktion, die confirmed_points(reach) für den jetzigen Stand rechnet, ohne Zwischenspeicher: für den
        Planer-Thread. Die Arrays werden nie verändert, nur ersetzt, und die Rechnung bremst die Hauptschleife nicht."""
        pts, obs, confirm, rad, lib = self.pts, self.obs, self.confirm, self.confirm_radius, self._lib
        oft = self._zahl() >= confirm if self.mittel_n else np.zeros(len(pts), bool)

        def run() -> np.ndarray:
            if not len(pts):
                return pts
            r = np.hypot(pts[:, 0], pts[:, 1])
            cand = r < reach
            if confirm <= 1 or not cand.any():
                return pts[cand]
            nb = r < reach + rad
            if lib is not None:
                conf = np.zeros(len(pts), np.int8)
                navfast.confirm(lib, pts, obs, cand, nb, rad, confirm, conf)
                return pts[(conf == 1) | (oft & cand)]
            C, P = pts[cand], pts[nb]
            near = ((C[:, None, :] - P[None, :, :]) ** 2).sum(-1) < rad ** 2
            return C[(LocalMap._distinct(near, obs[nb]) >= confirm) | oft[cand]]
        return run

    def arc_clearance(self, v_mps: float, w_rads: float, horizon_s: float = 1.0, steps: int = 10,
                      radius: float | None = None, hit_out: list | None = None) -> float:
        """Freie Strecke (m) entlang des Bogens, bevor ein (bestätigter) Punkt näher als radius kommt.
        Punkte, die schon jetzt innerhalb von radius liegen (z. B. Schrankseite neben dem Rider),
        blockieren nur, wenn die Bahn ihnen noch näher kommt – sonst käme der Rider nie wieder weg.
        radius: statt des eigenen (Engstelle, [map] radius_tight_m). hit_out: bekommt die Punkte (N x 2,
        Rider-KS), die die Bahn sperren."""
        if abs(v_mps) < 1e-3:
            return math.inf
        radius = self.radius if radius is None else radius
        reach = abs(v_mps) * horizon_s + radius
        if self._lib is not None:      # Auswahl der Punkte und Prüfung in einem Aufruf
            if not len(self.pts):
                return math.inf
            s, near = navfast.arc(self._lib, self.pts, self._dist(), self._conf_bis(reach), reach, v_mps, w_rads,
                                  horizon_s, steps, radius, ESCAPE_TOL_M)
            if near is not None and hit_out is not None:
                hit_out.append(self.pts[near])
            return s
        pts = self.confirmed_points(reach)
        if not len(pts):
            return math.inf
        lim = np.minimum(radius, np.hypot(pts[:, 0], pts[:, 1]) - ESCAPE_TOL_M)
        x = y = th = 0.0
        dt = horizon_s / steps
        s = 0.0
        for _ in range(steps):
            x, y, th = arc_step(x, y, th, v_mps, w_rads, dt)
            s += abs(v_mps) * dt
            near = np.hypot(pts[:, 0] - x, pts[:, 1] - y) < lim
            if near.any():
                if hit_out is not None:
                    hit_out.append(pts[near])
                return s
        return math.inf

    PATH_STEP_M = 0.05   # path_clearance: Abstand der Abtastpunkte entlang des Wegs

    def path_clearance(self, path: np.ndarray, radius: float | None = None, hit_out: list | None = None) -> float:
        """Freie Strecke (m) entlang eines Wegs (Polylinie N x 2 im Rider-KS, beginnt meist bei 0, 0), bevor ein
        bestätigter Punkt näher als radius kommt; inf, wenn bis max_range alles frei ist. Abgetastet alle
        PATH_STEP_M; Punkte schon im Radius sperren wie bei arc_clearance erst, wenn der Weg ihnen näher kommt.
        Für das Tempo des Wegfolgers: Die Bahnprüfung schaut nur bis zum Bremsabstand voraus und kann dann nur
        noch voll bremsen, die Merkkarte kennt das Hindernis aber bis max_range."""
        path = np.asarray(path, np.float64).reshape(-1, 2)
        if len(path) < 2:
            return math.inf
        radius = self.radius if radius is None else radius
        if self._lib is not None:      # Abtasten, Auswahl der Punkte und Prüfung in einem Aufruf
            if not len(self.pts):
                return math.inf
            # alle Abtastpunkte liegen höchstens max_range entlang des Wegs vom ersten Punkt entfernt
            conf = self._conf_bis(math.hypot(path[0, 0], path[0, 1]) + self.max_range + radius + 1e-6)
            s, near = navfast.path(self._lib, self.pts, self._dist(), conf, path, self.PATH_STEP_M, self.max_range,
                                   radius, ESCAPE_TOL_M)
            if near is not None and hit_out is not None:
                hit_out.append(self.pts[near])
            return s
        # wie lmap_path im C++-Kern ausgeschrieben (np.hypot = libm wie dort)
        seg = np.hypot(np.diff(path[:, 0]), np.diff(path[:, 1]))
        cum = np.concatenate([[0.0], np.cumsum(seg)]).tolist()
        total = min(cum[-1], self.max_range)
        if total < self.PATH_STEP_M:
            return math.inf
        m, n, j = int(total / self.PATH_STEP_M), len(path), 0
        P = path.tolist()
        smp = np.empty((m, 2))
        for k in range(m):
            s = (k + 1) * self.PATH_STEP_M
            while j + 1 < n and cum[j + 1] <= s:
                j += 1
            if j == n - 1 or cum[j] == s:
                smp[k] = P[j]
            else:
                d = cum[j + 1] - cum[j]
                smp[k] = ((P[j + 1][0] - P[j][0]) / d * (s - cum[j]) + P[j][0],
                          (P[j + 1][1] - P[j][1]) / d * (s - cum[j]) + P[j][1])
        pts = self.confirmed_points(float(np.hypot(smp[:, 0], smp[:, 1]).max()) + radius)
        if not len(pts):
            return math.inf
        lim = np.minimum(radius, np.hypot(pts[:, 0], pts[:, 1]) - ESCAPE_TOL_M)
        for k in range(m):
            near = np.hypot(pts[:, 0] - smp[k, 0], pts[:, 1] - smp[k, 1]) < lim
            if near.any():
                if hit_out is not None:
                    hit_out.append(pts[near])
                return (k + 1) * self.PATH_STEP_M
        return math.inf

    def gap_center(self, ahead_m: float = 0.45, side_m: float = 0.30, max_width_m: float = 0.5) -> tuple | None:
        """Mitte (x, y im Rider-KS) zwischen dem nächsten bestätigten Punkt links und rechts voraus, None wenn
        eine Seite fehlt oder die Lücke breiter als max_width_m ist. Für die Durchfahrt enger Stellen: Die
        Merkkarte misst die Kanten jetzt, die Raumkarte liegt dort um Zentimeter daneben."""
        p = self.confirmed_points(ahead_m + side_m)
        if not len(p):
            return None
        p = p[(p[:, 0] > 0.0) & (p[:, 0] < ahead_m) & (np.abs(p[:, 1]) < side_m)]
        le, ri = p[p[:, 1] > 0], p[p[:, 1] <= 0]
        if not len(le) or not len(ri):
            return None
        a, b = le[np.argmin(le[:, 1])], ri[np.argmax(ri[:, 1])]
        if a[1] - b[1] > max_width_m:
            return None
        return float((a[0] + b[0]) / 2), float((a[1] + b[1]) / 2)


MOVABLE = {"person", "dog", "cat", "bird", "horse", "sports ball", "bicycle", "car"}
ESCAPE_TOL_M = 0.01   # arc_clearance: Punkt im Radius blockiert erst, wenn die Bahn ihm >1 cm näher kommt


def mask_movable(free: FreeSpace, objects, W: int, H: int) -> FreeSpace:
    """Nur für die Raumkarte: Spalten unter beweglichen Objekten ausblenden, sonst hinterlässt z. B. eine
    verfolgte Person eine Geisterspur. Die Merkkarte (Bahnprüfung) bekommt das unmaskierte Bodenmodell:
    Erkennungen fließen nie in Freiraum oder Bahnprüfung ein (Nutzer 2026-11-13).
    NaN = verdeckt: dort wird weder eingetragen noch freigeräumt.
    objects: Folge von (Klasse, (x1, y1, x2, y2)) in Vollbild-Pixeln."""
    mov = [box for cls, box in objects if cls in MOVABLE]
    if not mov:
        return free
    cols = free.columns.copy()
    sc = W / len(cols)
    for x1, _, x2, _ in mov:
        x1, x2 = max(0.0, x1), min(float(W), x2)
        cols[max(0, int(x1 / sc) - 1): int(x2 / sc) + 2] = np.nan
    return dataclasses.replace(free, columns=cols)
