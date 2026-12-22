"""Wiedererkannte Stellen (xgonav/wiedersehen.py): Rechnung, Auswahl, Rechenprozess, Anbindung an die App."""
import dataclasses
import math
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from xgonav import wiedersehen as ws  # noqa: E402
from xgonav.config import Config, WiedersehenCfg  # noqa: E402

F, CX, CY, TILT = 310.0, 320.0, 240.0, 5.18


def blick(t=0.0, pose=(0.0, 0.0, 0.0), nick=0.0, roll=0.0):
    return ws.Blick(t, pose, math.radians(nick), roll, F, CX, CY, TILT)


def seh(b, wahr, P):
    """Punkte P (N x 3, Welt) im Bild eines Blicks an der wahren Lage (x, y, Kurs)."""
    achsen = ws.strahlen(dataclasses.replace(b, f=1.0, cx=0.0, cy=0.0), np.array([[0.0, 0.0]]))[0]
    e, ro = math.asin(achsen[2]), math.radians(b.roll_deg)
    z = np.array([math.cos(e), 0, math.sin(e)])
    x = np.array([0, -1.0, 0])
    y = np.cross(z, x)
    x, y = math.cos(ro) * x + math.sin(ro) * y, -math.sin(ro) * x + math.cos(ro) * y
    c, s = math.cos(wahr[2]), math.sin(wahr[2])
    d = (P - [wahr[0], wahr[1], 0.12]) @ np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
    k = np.c_[d @ x, d @ y, d @ z]
    return np.c_[CX + F * k[:, 0] / k[:, 2], CY + F * k[:, 1] / k[:, 2]], k[:, 2]


@pytest.mark.parametrize("weg", [(0.0, 0.0), (0.3, 0.1), (-0.1, 0.4)])
@pytest.mark.parametrize("fehler", [-3.0, 0.0, 3.5])
def test_kurs_aus_paaren(weg, fehler):
    """Bekannter Wegversatz und Kurs, 0,5 px Rauschen, ein Viertel falsche Paare, 0,2° Lagefehler der IMU."""
    rng = np.random.default_rng(1)
    P = np.c_[rng.uniform(1.0, 5.0, 400), rng.uniform(-4, 4, 400), rng.uniform(0, 2, 400)]
    a, b = blick(nick=1.0, roll=-0.8), blick(nick=-1.5, roll=0.5)
    gedreht = math.radians(7.0)
    ua, za = seh(a, (0, 0, 0), P)
    ub, zb = seh(b, (*weg, gedreht), P)
    ok = (za > .3) & (zb > .3) & np.all((ua > 0) & (ua < [610, 440]), 1) & np.all((ub > 0) & (ub < [610, 440]), 1)
    ua, ub = ua[ok] + rng.normal(0, .35, (ok.sum(), 2)), ub[ok] + rng.normal(0, .35, (ok.sum(), 2))
    k = rng.random(len(ub)) < .25
    ub[k] = rng.uniform([0, 0], [610, 440], (k.sum(), 2))
    b.pitch_dev += math.radians(0.2)
    psi, n, sig = ws.kurs_aus_paaren(ws.strahlen(a, ua), ws.strahlen(b, ub), gedreht + math.radians(fehler), 8.0)
    assert math.degrees(psi) == pytest.approx(7.0, abs=0.35)
    assert n > .5 * len(ua) and math.degrees(sig) < 0.4


def _bilder(dreh_deg):
    """Struktur in der Ferne, einmal geradeaus und einmal um dreh_deg nach links gedreht gesehen."""
    rng = np.random.default_rng(2)
    t = cv2.resize(rng.integers(0, 255, (60, 160), np.uint8), (1600, 600), interpolation=cv2.INTER_CUBIC)
    v, u = np.mgrid[0:480, 0:640]
    uv = np.c_[u.ravel(), v.ravel()].astype(float)
    r = ws.strahlen(blick(), uv)

    def bild(g):
        az = np.arctan2(r[:, 1], r[:, 0]) + math.radians(g)
        el = np.arcsin(r[:, 2])
        return cv2.remap(t, (800 - 500 * az).reshape(480, 640).astype(np.float32),
                         (300 - 350 * el).reshape(480, 640).astype(np.float32), cv2.INTER_LINEAR)
    return bild(0.0), bild(dreh_deg)


def test_rechner_vorzeichen_und_bildrand():
    """Karte glaubt 10° links gedreht, das Bild sagt 7°: Kurs der Karte +3° daneben. Zweiter Vergleich ohne Graubild."""
    a, b = _bilder(7.0)
    r = ws.Rechner(WiedersehenCfg())
    r.merken(0, a, blick(1.0))
    for _ in range(2):
        m = r.vergleich(0, b, blick(80.0, (0.0, 0.0, math.radians(10.0))))
        assert m.ok, m.grund
        assert m.kursfehler_deg == pytest.approx(3.0, abs=0.3) and m.alter_s == 79.0
        assert r._st[0][1] is None and r._st[0][3].dtype == np.uint8        # Graubild frei, Deskriptoren klein
    assert ws.merkmale(a, 1000, 26)[0][:, 0].max() < 640 - 26               # rechter Rand zählt nicht
    leer = r.vergleich(0, np.full((480, 640), 90, np.uint8), blick(81.0))
    assert not leer.ok and leer.kursfehler_deg is None
    assert not r.vergleich(7, b, blick(81.0)).ok                             # unbekannte Stelle: kein Absturz


class Falsch:
    """Rechner-Ersatz: merkt sich Aufträge, liefert auf Kommando."""
    fehler = None

    def __init__(self):
        self.j, self.out, self.voll = [], [], False

    def auftrag(self, art, *a):
        if self.voll:
            return False
        self.j.append((art,) + a[:1])
        return True

    def poll(self):
        return self.out.pop(0) if self.out else None


def _auswahl(**kw):
    f = Falsch()
    w = ws.Wiedersehen(dataclasses.replace(WiedersehenCfg(), **kw), f)
    n = [0]

    def bild():
        n[0] += 1
        return None, None
    return w, f, n, lambda t, x, g=0.0, rate=0.0, karte="k": w.schritt(t, (x, 0.0, math.radians(g)), rate, karte, bild)


def test_auswahl_merken_und_vergleichen():
    w, f, n, s = _auswahl()
    f.j.clear()
    s(0.0, 0.0)
    assert f.j == [("merken", 0)]
    s(1.0, 0.5)                                    # Takt 2 s
    assert n[0] == 1
    s(2.1, 0.5)
    assert f.j[-1] == ("merken", 1)
    s(4.2, 0.55)                                   # nahe an Stelle 1, aber zu jung
    assert len(f.j) == 2 and n[0] == 2             # und kein Graubild umsonst
    s(20.0, 0.05, rate=40.0)                       # dreht: nichts
    assert len(f.j) == 2
    s(20.1, 0.05)
    assert f.j[-1] == ("vergleich", 0)
    s(22.2, 0.3)                                   # der erste läuft noch
    assert len(f.j) == 3
    f.out.append(ws.Messung(True, "gemessen", 20.1, 20.1, 1.5, 80, 100, 0.1))
    assert s(22.3, 0.05).ok and w.info()["letztes"]["kursfehler_deg"] == 1.5
    for t in (24.4, 26.5, 28.6):                   # steht: kein zweiter Vergleich am selben Fleck
        s(t, 0.05)
    assert [j[0] for j in f.j].count("vergleich") == 1
    s(31.0, 0.05, g=10)                            # gedreht: neuer Blick
    assert [j[0] for j in f.j].count("vergleich") == 2
    s(33.1, 0.05, g=170)                           # Gegenrichtung: neue Stelle, kein Vergleich
    assert f.j[-1][0] == "merken"


def test_auswahl_verwirft_bei_sprung_nicht_bei_luecke():
    w, f, n, s = _auswahl()
    s(0.0, 0.0)
    s(2.4, 0.4, g=133)                             # Lücke in den Regelschritten (Fahrt 20261222-152221)
    assert len(w.stellen) == 2
    s(2.44, 0.8, g=133)                            # 40 cm in einem Schritt: Pose gesprungen
    assert not w.stellen and f.j[-1] == ("leer",)
    s(5.0, 0.8, g=133)
    assert len(w.stellen) == 1
    s(7.1, 0.8, g=133, karte="neu")
    assert len(w.stellen) == 1 and f.j[-2:] == [("leer",), ("merken", w.stellen[0].nr)]
    w.vergessen("Pose bestätigt")
    assert len(w.stellen) == 1                     # aus fremdem Faden: erst im nächsten Schritt
    s(7.2, 0.8, g=133)
    assert not w.stellen


def test_auswahl_altes_ergebnis_und_volle_warteschlange():
    w, f, n, s = _auswahl(max_stellen=2)
    s(0.0, 0.0)
    s(10.0, 0.1)
    assert f.j[-1] == ("vergleich", 0)
    w.leer("Test")
    f.out.append(ws.Messung(True, "gemessen", 10.0, 10.0, 9.9))
    assert s(10.1, 0.1) is None and w.n == 0       # gehörte zu verworfenen Stellen
    s(12.2, 0.1)
    f.voll = True
    w.leer("Test")
    s(14.5, 0.1)
    assert not w.stellen
    f.voll = False
    s(14.6, 0.1)                                   # erst leeren, dann wieder merken
    assert f.j[-1] == ("leer",) and not w.stellen
    s(14.7, 0.1)
    s(17.0, 0.6)
    s(19.5, 1.2)
    assert len(w.stellen) == 2 and w.info()["voll"]


def test_rechenprozess():
    """Der echte Prozess: Hin- und Rückweg, Ende mit close(), Absturz wird gemeldet und hält nichts auf."""
    a, b = _bilder(7.0)
    p = ws.Prozess(WiedersehenCfg())
    try:
        t0 = time.monotonic()
        assert p.auftrag("merken", 0, a, blick(1.0))
        assert p.auftrag("vergleich", 0, b, blick(80.0, (0.0, 0.0, math.radians(10.0))))
        assert time.monotonic() - t0 < 0.2                       # wartet nicht auf den Prozess
        m = None
        while m is None and time.monotonic() - t0 < 60:
            m = p.poll()
            time.sleep(0.02)
        assert m is not None and m.ok and m.kursfehler_deg == pytest.approx(3.0, abs=0.3)
        assert p.fehler is None
        p._p.kill()
        p._p.wait(5)
        for _ in range(100):
            p.auftrag("vergleich", 0, b, blick(81.0))
            if p.fehler:
                break
            time.sleep(0.05)
        assert p.fehler and not p.auftrag("merken", 1, a, blick(2.0))
    finally:
        p.close()
    q = ws.Prozess(WiedersehenCfg())
    q.auftrag("merken", 0, a, blick(1.0))
    while q._p is None:
        time.sleep(0.01)
    q.close()
    assert q._p.poll() is not None and q.fehler is None


def test_app_misst_nur():
    """Aus = nichts angelegt. An: merkt Stellen, Pose und Karte bleiben gleich; liegend und bei Startbild-Korrektur leer."""
    from types import SimpleNamespace
    from xgonav.app import App
    from xgonav.robot import SimRobot
    from xgonav.sim import SimFloorNet, SimWorld
    assert Config().wiedersehen.enabled is False

    def app(an):
        cfg = Config.neutral()
        cfg.output.web_port = 0
        cfg.detector.enabled = False
        cfg.wiedersehen.enabled = an
        robot = SimRobot(cfg.robot)
        world = SimWorld(cfg.camera, robot, None, start=(1.0, 1.5, 0.0))
        return App(cfg, robot, world, imu=None, floor_net=SimFloorNet(world))
    assert app(False).wiedersehen is None
    a = app(True)
    f = Falsch()
    a.wiedersehen.rechner.close()
    a.wiedersehen.rechner = f
    fr = SimpleNamespace(bgr=np.full((480, 640, 3), 90, np.uint8), t=5.0)
    w = SimpleNamespace(balancing=True, pose=a.gridmap.pose())
    vor = (a.gridmap.pose(), a.gridmap.lo.copy())
    a._wiedersehen_tick(fr, w, 0.0, 0.0, 0.04)
    assert f.j[-1] == ("merken", 0) and len(a.wiedersehen.stellen) == 1
    assert a.gridmap.pose() == vor[0] and np.array_equal(a.gridmap.lo, vor[1])
    w.balancing = False
    a._wiedersehen_tick(fr, w, 0.0, 0.0, 0.04)
    assert not a.wiedersehen.stellen
    w.balancing, fr.bgr, fr.t = True, np.zeros((480, 640, 3), np.uint8), 9.0
    a._wiedersehen_tick(fr, w, 0.0, 0.0, 0.04)
    assert not a.wiedersehen.stellen                              # zu dunkel
