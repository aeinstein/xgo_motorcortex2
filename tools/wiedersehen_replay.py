#!/usr/bin/env python3
"""Wiedererkannte Stellen (xgonav/wiedersehen.py) an einer Rohaufnahme nachspielen. Nur am PC, liest nur.

    python tools/wiedersehen_replay.py FAHRT [--config rider/config.toml] [--set wiedersehen.takt_s=1] [--ab 18]

Bild für Bild dieselbe Klasse wie am Rider, mit Pose, Nick und Roll der Aufnahme; der Vergleich ist hier sofort fertig
(am Rider 0,5–0,9 s später). Je Vergleich eine Zeile: Kursfehler der Karte seit der alten Stelle, + = zu weit links.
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
from xgonav.wiedersehen import Blick, Direkt, Messung, Wiedersehen  # noqa: E402


def spiele(fahrt: str, cfg: Config, ab: float = 0.0, bis: float = 1e9) -> tuple[list[Messung], Wiedersehen, float]:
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
        e = ws.schritt(t, pose, rate, "fahrt", bild)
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
    a = ap.parse_args()
    cfg = Config.load(a.config)
    for s in a.set:
        set_param(cfg, s)
    erg, ws, t0 = spiele(a.fahrt, cfg, a.ab, a.bis)
    for m in erg:
        k = "   -  " if m.kursfehler_deg is None else "%+6.2f" % m.kursfehler_deg
        print("%6.1f s  Stelle %5.1f s alt  Kursfehler %s° ±%.2f  %3d/%3d Paare  %.2f m %+5.1f°  %4.0f ms  %s" % (
            m.t - t0, m.alter_s, k, m.sigma_deg or 0.0, m.treffer, m.paare, m.dist_m, m.blick_deg, m.ms, m.grund))
    print("%d Stellen, %d Vergleiche, %d gültig" % (len(ws.stellen), len(erg), sum(m.ok for m in erg)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
