#!/usr/bin/env python3
"""Wiedererkannte Stellen (xgonav/wiedersehen.py) an einer Rohaufnahme nachspielen. Nur am PC, liest nur.

    python tools/wiedersehen_replay.py FAHRT [--config rider/config.toml] [--set wiedersehen.takt_s=1] [--ab 18]

Bild für Bild dieselbe Klasse wie am Rider, mit Pose, Nick und Roll der Aufnahme; der Vergleich ist hier sofort fertig
(am Rider 0,5–0,9 s später). Je Vergleich eine Zeile: Kursfehler der Karte seit der alten Stelle, + = zu weit links.
Mit --karte BILD.png zusätzlich die Raumkarte (FloorNet, braucht den C++-Kern): links wie gefahren, rechts mit
[wiedersehen] zeichnen (xgonav/nachzeichnen.py), dazu belegte Zellen, Tausche und Rechenzeit.
Unterschied zur App: Die Pose ist die der Aufnahme nach dem Regelschritt, --ab überspringt den Anfang (Sekunden).
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from replay_raw import set_param  # noqa: E402
from xgonav.config import Config  # noqa: E402
from xgonav.geometry import CamGeometry  # noqa: E402
from xgonav.mathe import pose_compose  # noqa: E402
from xgonav.wiedersehen import Blick, Direkt, Messung, Wiedersehen  # noqa: E402


class Karten:
    """Zwei Raumkarten zur selben Fahrt: gm[0] wie gefahren, gm[1] mit Neuzeichnen."""

    def __init__(self, fahrt: str, cfg: Config, netz: str, ab: float):
        import map_replay as mr
        from xgonav.gridmap import GridMap
        from xgonav.nachzeichnen import Nachzeichner
        from xgonav.wandlinien import Wandlinien
        self.mr, self.cfg = mr, cfg
        f = self.f = mr.lade(fahrt, cfg, netz=netz, ganz=True)
        self.idx = {round(float(t), 4): i for i, t in enumerate(f["t"])}
        t0 = f["t"][0]
        self.views = {i: v for i, v in f["views"].items() if f["t"][i] - t0 >= ab}
        self.gm = [GridMap(cfg.grid, f["geo"], f["fw"], f["fh"]) for _ in range(2)]
        if cfg.linien.enabled:
            for g in self.gm:
                g.linien = Wandlinien(cfg.linien)
        self.nach = self.gm[1].nach = Nachzeichner(cfg.wiedersehen, self.gm[1])
        self.erst = True

    def bild(self, t: float, pose: tuple, erg, ws) -> None:
        """Ein Bild der Fahrt: beide Karten weiterführen, bei einer Messung neu zeichnen."""
        i = self.idx.get(round(t, 4))
        if i is None:
            return
        for g in self.gm:
            p = pose_compose(self.nach.T, pose) if g is self.gm[1] else pose
            g.x, g.y, g.th = p
            if self.erst:
                g.path = [p[:2]]
            elif math.hypot(p[0] - g.path[-1][0], p[1] - g.path[-1][1]) > 0.05:
                g.path.append(p[:2])
                g._clear_disk(p[0], p[1], g.cfg.driven_free_r_m)
        self.erst = False
        self.nach.schritt(t, self.gm[1].pose())
        if i in self.views and self.f["rate_rad"][i] <= self.cfg.grid.max_turn_dps:
            self.mr.setze_hoehe(self.f["geo"], self.f["hoehe"], i)
            for g in self.gm:
                if g.linien is not None:
                    g.linien.schritt(g, t, g.pose(), self.views[i], float(self.f["pitch"][i]))
                g.add_freespace(self.views[i], float(self.f["pitch"][i]), g.pose(), t)
        if erg is not None and erg.ok:
            self.nach.messung(erg)
        if self.nach.anfangen():
            k = self.nach.tauschen()
            ws.versetzt(self.nach.pose_bei, t, self.gm[1].pose())
            print("         neu gezeichnet: Kurs %+.2f°, %s" % (math.degrees(k[2]), self.nach.letztes))

    def fertig(self, bild: str) -> None:
        teile = []
        for name, g in zip(("wie gefahren", "neu gezeichnet"), self.gm):
            zellen, zw = self.mr.doppelt(g)
            print("%-15s belegt %d, Zwischenzellen %d" % (name, zellen, zw))
            p = np.array(g.path)
            m = (p.min(0) + p.max(0)) / 2
            k = float(max(p.max(0) - p.min(0)) + 4.0)
            teile.append(g.render(900, k, (float(m[0]), float(m[1])))[0])
        cv2.imwrite(bild, np.hstack([teile[0], np.full((900, 8, 3), 90, np.uint8), teile[1]]))


def spiele(fahrt: str, cfg: Config, ab: float = 0.0, bis: float = 1e9,
           karten: Karten | None = None) -> tuple[list[Messung], Wiedersehen, float]:
    """Alle Vergleiche der Fahrt, die Auswahl am Ende und die Zeit des ersten Bilds."""
    d = Path(fahrt)
    ms = [json.loads(z) for z in open(d / "meta.jsonl", encoding="utf-8")]
    geo = CamGeometry.from_cfg(cfg)
    imu = np.array(sorted(p for m in ms for p in m.get("imu") or []), float)
    dv = (cfg.imu.time_offset_ms or 0.0) / 1000.0
    ws, aus, t0, vor = Wiedersehen(cfg.wiedersehen, Direkt(cfg.wiedersehen)), [], ms[0]["t"], None
    for m in ms:
        t = m["t"]
        if not ab <= t - t0 <= bis or not (d / m["file"]).exists():
            continue
        if not m.get("balancing") or m.get("pose") is None or m.get("pitch_dev") is None:
            ws.leer("liegt oder ohne Pose")
            vor = None
            continue
        x, y, g = m["pose"]
        pose = (float(x), float(y), math.radians(g))
        rate = 0.0 if vor is None or t <= vor[0] else abs(math.degrees(pose[2] - vor[1])) / (t - vor[0])
        vor = (t, pose[2])

        def bild():
            gray = cv2.imread(str(d / m["file"]), 0)
            if gray is None or float(gray[::8, ::8].mean()) < cfg.wiedersehen.hell:
                return None
            roll = float(np.interp(t + dv, imu[:, 0], imu[:, 1])) if cfg.imu.use_roll and len(imu) else 0.0
            return gray, Blick(t, pose, float(m["pitch_dev"]), roll, geo.f, geo.cx, geo.H / 2, geo.tilt_deg,
                               cfg.freespace.rand_rechts_px)
        roh = pose
        if karten is not None:
            pose = pose_compose(karten.nach.T, pose)       # die App sieht die korrigierte Karte
        e = ws.schritt(t, pose, rate, "fahrt", bild)
        if karten is not None:
            karten.bild(t, roh, e, ws)
        if e is not None:
            aus.append(e)
    e = ws._ergebnis()
    return aus + ([e] if e is not None else []), ws, t0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("fahrt")
    ap.add_argument("--config", default=None)
    ap.add_argument("--set", action="append", default=[], metavar="ABSCHNITT.SCHLÜSSEL=WERT")
    ap.add_argument("--ab", type=float, default=0.0)
    ap.add_argument("--bis", type=float, default=1e9)
    ap.add_argument("--karte", metavar="BILD.png")
    ap.add_argument("--netz", default="", help="FloorNet-Gewichte (Standard: [freespace] net)")
    a = ap.parse_args()
    cfg = Config.load(a.config)
    for s in a.set:
        set_param(cfg, s)
    karten = Karten(a.fahrt, cfg, a.netz, a.ab) if a.karte else None
    erg, ws, t0 = spiele(a.fahrt, cfg, a.ab, a.bis, karten)
    for m in erg:
        k = "   -  " if m.kursfehler_deg is None else "%+6.2f" % m.kursfehler_deg
        print("%6.1f s  Stelle %5.1f s alt  Kursfehler %s° ±%.2f  %3d/%3d Paare  %.2f m %+5.1f°  %4.0f ms  %s" % (
            m.t - t0, m.alter_s, k, m.sigma_deg or 0.0, m.treffer, m.paare, m.dist_m, m.blick_deg, m.ms, m.grund))
    print("%d Stellen, %d Vergleiche, %d gültig" % (len(ws.stellen), len(erg), sum(m.ok for m in erg)))
    if karten is not None:
        karten.fertig(a.karte)
    return 0


if __name__ == "__main__":
    sys.exit(main())
