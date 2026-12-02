"""Wandlinien (xgonav/wandlinien.py), Stufe 1: Stücke aus einem Bild, Linien bilden und pflegen."""
import math
import os
import sys
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from xgonav.config import LinienCfg  # noqa: E402
from xgonav.wandlinien import FACH, Wandlinien, stuecke  # noqa: E402

OFF = 0.036
BEAR = np.radians(np.linspace(45.0, -45.0, 80))


class Welt:
    """Ersatz für GridMap: Strahlen gegen Wandstrecken (x1, y1, x2, y2) im Karten-KS, wie GridMap._rays."""

    def __init__(self, waende, rausch=0.0, seed=1):
        self.waende = list(waende)
        self.geo = SimpleNamespace(cam_fwd=OFF)
        self.pose_ok, self.locked = True, False
        self.pose = (0.0, 0.0, 0.0)
        self.rausch = rausch
        self.rng = np.random.default_rng(seed)

    def _rays(self, fs, pitch_dev):
        x, y, th = self.pose
        fx, fy = x + OFF * math.cos(th), y + OFF * math.sin(th)
        dist = np.full(len(BEAR), np.inf)
        for j, b in enumerate(BEAR):
            ux, uy = math.cos(th + b), math.sin(th + b)
            for x1, y1, x2, y2 in self.waende:
                ex, ey = x2 - x1, y2 - y1
                den = ux * ey - uy * ex
                if abs(den) < 1e-12:
                    continue
                r = ((x1 - fx) * ey - (y1 - fy) * ex) / den
                s = ((x1 - fx) * uy - (y1 - fy) * ux) / den
                if r > 0.05 and 0.0 <= s <= 1.0:
                    dist[j] = min(dist[j], r)
        if self.rausch:
            dist = dist + self.rng.uniform(-self.rausch, self.rausch, len(dist))
        hit = dist <= 2.5
        free_len = np.where(hit, dist - 0.1, 2.5)
        start = np.full(len(BEAR), 0.15)
        return np.arange(len(BEAR)), BEAR, np.where(hit, dist, np.inf), free_len, start, free_len > start, hit


FS = SimpleNamespace(columns=np.zeros(1))


def fahre(wl, welt, posen, t0=0.0):
    for k, p in enumerate(posen):
        welt.pose = p
        wl.schritt(welt, t0 + k / 12.0, p, FS, 0.0)
    wl._bild_bauen(0.0)


def punkte(welt, pose):
    welt.pose = pose
    _, bear, dist, _, _, _, hit = welt._rays(FS, 0.0)
    sel = hit & (dist <= 1.5)
    d = np.where(sel, dist, 0.0)
    return OFF + d * np.cos(bear), d * np.sin(bear), sel, d


def test_stuecke_wand_ecke_luecke():
    cfg = LinienCfg()
    # frontale Wand in 1 m: ein Stück, gerade, ~1,9 m (bis 1,5 m Strahl)
    ss = stuecke(*punkte(Welt([(1.0, -3, 1.0, 3)]), (0, 0, 0)), cfg)
    assert len(ss) == 1 and ss[0].laenge > 1.5
    assert abs(ss[0].ax - 1.0) < 1e-6 and abs(ss[0].bx - 1.0) < 1e-6
    # Ecke: zwei Stücke, rechtwinklig
    ss = stuecke(*punkte(Welt([(1.0, -3, 1.0, 0.3), (1.0, 0.3, -1, 0.3)]), (0, 0, 0)), cfg)
    assert len(ss) == 2
    w = [math.atan2(s.by - s.ay, s.bx - s.ax) for s in ss]
    assert abs(abs(math.remainder(w[0] - w[1], math.pi)) - math.pi / 2) < math.radians(2)
    # Türöffnung 0,6 m in der Wand: zwei Stücke, keines überbrückt die Lücke
    ss = stuecke(*punkte(Welt([(1.0, -3, 1.0, -0.3), (1.0, 0.3, 1.0, 3)]), (0, 0, 0)), cfg)
    assert len(ss) == 2
    assert all(min(s.ay, s.by) >= 0.25 or max(s.ay, s.by) <= -0.25 for s in ss)


def test_stuecke_rauschen_und_rundes():
    cfg = LinienCfg()
    ss = stuecke(*punkte(Welt([(1.0, -3, 1.0, 3)], rausch=0.02), (0, 0, 0)), cfg)
    assert len(ss) == 1 and ss[0].laenge > 1.4
    # runder Kübel (Radius 0,15 m) wird kein Stück
    kreis = [(1.0 + 0.15 * math.cos(a), 0.15 * math.sin(a), 1.0 + 0.15 * math.cos(a + 0.2), 0.15 * math.sin(a + 0.2))
             for a in np.arange(0, 2 * math.pi, 0.2)]
    assert stuecke(*punkte(Welt(kreis), (0, 0, 0)), cfg) == []


def test_linie_wird_fest_und_bleibt_liegen():
    cfg = LinienCfg()
    welt = Welt([(1.0, -3, 1.0, 3)], rausch=0.02)
    wl = Wandlinien(cfg)
    fahre(wl, welt, [(0.0, 0.0, 0.0)] * 10)
    assert wl.info()["fest"] == 0                       # im Stand nie fest (fest_weg_m)
    fahre(wl, welt, [(0.0, 0.03 * k, 0.0) for k in range(1, 40)], t0=1.0)
    i = wl.info()
    assert i["fest"] == 1 and i["laenge_m"] > 2.0 and i["paare"] > 10
    l = [x for x in wl.linien if x.fest][0]
    lage = (l.ox, l.oy, l.tx, l.ty)
    assert abs(abs(l.tx)) < 0.02 and abs(l.nx * l.ox + l.ny * l.oy - (-1.0 if l.nx < 0 else 1.0) * 1.0) < 0.02
    assert l.nx < 0                                       # Normale zeigt zum Rider (Sichtseite)
    assert abs(i["rest_deg"][0]) < 1.0 and abs(i["rest_cm"][0]) < 1.5
    fahre(wl, welt, [(0.0, 1.2 - 0.03 * k, 0.0) for k in range(40)], t0=5.0)
    assert (l.ox, l.oy, l.tx, l.ty) == lage              # fest = eingefroren
    assert len(wl.bild[0]) == 1


def test_tuer_bleibt_offen_und_andere_seite_ist_eigene_linie():
    cfg = LinienCfg()
    welt = Welt([(1.0, -3, 1.0, -0.3), (1.0, 0.3, 1.0, 3)])
    wl = Wandlinien(cfg)
    fahre(wl, welt, [(0.0, -0.6 + 0.03 * k, 0.0) for k in range(41)])
    ab = wl.bild[0]
    assert len(ab) >= 2                                  # zwei Abschnitte (oder zwei Linien), Öffnung frei
    for x1, y1, x2, y2 in ab:
        assert min(y1, y2) >= 0.25 or max(y1, y2) <= -0.25
    n = wl.info()["fest"]
    # dieselbe Wand von hinten gesehen: eigene Linien, die vorhandenen bleiben unberührt
    fahre(wl, welt, [(2.0, -0.6 + 0.03 * k, math.pi) for k in range(41)], t0=10.0)
    assert wl.info()["fest"] > n
    assert any(l.nx > 0 for l in wl.linien if l.fest) and any(l.nx < 0 for l in wl.linien if l.fest)


def test_durchsicht_und_durchfahren_raeumen():
    cfg = LinienCfg()
    welt = Welt([(1.0, -3, 1.0, 3)])
    wl = Wandlinien(cfg)
    fahre(wl, welt, [(0.0, 0.03 * k, 0.0) for k in range(20)])
    assert wl.info()["fest"] == 1
    welt.waende = [(1.0, -3, 1.0, -0.4), (1.0, 0.4, 1.0, 3)]     # Tür geht auf
    fahre(wl, welt, [(0.0, 0.03 * (k % 5), 0.0) for k in range(40)], t0=3.0)
    l = [x for x in wl.linien if x.fest][0]
    s = (np.arange(len(l.bel)) + 0.5) * FACH + l.s0
    y = l.oy + s * l.ty
    assert not (l.bel[np.abs(y) < 0.3] > 0).any() and (l.bel[np.abs(y) > 0.5] > 0).any()
    # durch eine belegte Stelle fahren räumt sie
    wl2 = Wandlinien(cfg)
    welt2 = Welt([(1.0, -3, 1.0, 3)])
    fahre(wl2, welt2, [(0.0, 0.03 * k, 0.0) for k in range(20)])
    welt2.waende = []
    fahre(wl2, welt2, [(0.9, 0.2, 0.0), (1.1, 0.2, 0.0)], t0=3.0)
    l2 = [x for x in wl2.linien if x.fest][0]
    y2 = l2.oy + ((np.arange(len(l2.bel)) + 0.5) * FACH + l2.s0) * l2.ty
    assert not (l2.bel[np.abs(y2 - 0.2) < 0.15] > 0).any()


def test_gesperrte_karte_pflegt_nicht_und_kandidaten_verfallen():
    cfg = LinienCfg()
    welt = Welt([(1.0, -3, 1.0, 3)])
    wl = Wandlinien(cfg)
    welt.locked = True
    fahre(wl, welt, [(0.0, 0.03 * k, 0.0) for k in range(20)])
    assert wl.linien == []
    welt.locked = False
    fahre(wl, welt, [(0.0, 0.0, 0.0)] * 3)
    assert wl.info()["kandidaten"] == 1
    welt.waende = []
    fahre(wl, welt, [(0.0, 0.0, 0.0)] * 3, t0=40.0)
    assert wl.linien == []


def test_speichern_laden(tmp_path):
    cfg = LinienCfg()
    welt = Welt([(1.0, -3, 1.0, -0.3), (1.0, 0.3, 1.0, 3)])
    wl = Wandlinien(cfg)
    fahre(wl, welt, [(0.0, -0.6 + 0.03 * k, 0.0) for k in range(41)])
    p = str(tmp_path / "k.npz")
    np.savez_compressed(p, lo=np.zeros(1), **wl.zustand())
    neu = Wandlinien(cfg)
    with np.load(p) as d:
        neu.laden(d)
    assert neu.info()["fest"] == wl.info()["fest"] and neu.info()["laenge_m"] == wl.info()["laenge_m"]
    assert np.allclose(neu.bild[0], wl.bild[0])
    alt = Wandlinien(cfg)
    alt.laden({"lo": np.zeros(1)})                       # Karte ohne Linien (älter)
    assert alt.linien == []
