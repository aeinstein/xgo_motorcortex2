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

    def poll_ort(self):
        return None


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


# ---- Stufe 2: Kursfehler verteilen, Karte neu zeichnen (xgonav/nachzeichnen.py) ----

def _karte(**kw):
    from xgonav.freespace import CamGeometry
    from xgonav.gridmap import GridMap
    from xgonav.nachzeichnen import Nachzeichner
    cfg = Config.neutral()
    for k, v in kw.items():
        setattr(cfg.wiedersehen, k, v)
    gm = GridMap(cfg.grid, CamGeometry(640, 480, 91.0, 0.0, 43.0, 85.0), 160, 120)
    gm.nach = Nachzeichner(cfg.wiedersehen, gm)
    return gm


def _sicht(i=0):
    from xgonav.freespace import FreeSpace
    z = np.full(160, 85.0, np.float32)
    z[40:80] = 80.0 + i % 5
    return FreeSpace(columns=z, horizon_row=45.0, valid=True)


def _fahre(gm, faktor, n=400):
    """Kreis (3 m Umfang je 200 Schritte); gemessener Kurs = wahrer Kurs * faktor. Liefert die wahren Posen."""
    wahr, x, y, th = [], 0.0, 0.0, 0.0
    gm.nach.schritt(0.0, gm.pose())
    for i in range(1, n + 1):
        d = 2 * math.pi / 200
        gm.move(0.015, d * faktor)
        th += d
        x, y = x + 0.015 * math.cos(th - d / 2), y + 0.015 * math.sin(th - d / 2)
        gm.nach.schritt(0.04 * i, gm.pose())
        if i % 3 == 0:
            gm.add_freespace(_sicht(i), 0.0)
        wahr.append((x, y, th))
    return wahr


def _mess(gm, wahr, i, j, falsch=0.0):
    return ws.Messung(True, "gemessen", 0.04 * j, 0.04 * (j - i), t_alt=0.04 * i, sigma_deg=0.1,
                      bild_deg=math.degrees(wahr[j - 1][2] - (wahr[i - 1][2] if i else 0.0)) + falsch)


def _zeichne(gm):
    assert gm.nach.anfangen()
    while gm.nach.zeichne():
        pass
    assert gm.nach.fertig()
    return gm.nach.tauschen()


def test_nachzeichnen_gleiche_bahn_gleiche_karte():
    """Ohne Kursänderung gezeichnet ergibt der Mitschnitt genau die Karte, die schon da ist, samt Grundlage davor."""
    gm = _karte(zeichnen_ab_deg=0.0)
    gm.lo[100:110, 100:110] = 2.0                                  # stand schon in der Karte
    wahr = _fahre(gm, 1.0)
    vor = gm.lo.copy()
    gm.nach._pruefen = True
    k = _zeichne(gm)
    assert k == pytest.approx((0, 0, 0), abs=1e-9)
    assert np.abs(gm.lo - vor).max() < 1e-3 and gm.pose() == pytest.approx(wahr[-1], abs=0.02)


def test_nachzeichnen_verteilt_den_fehler():
    """2 % zu viel Kurs über zwei Kreise = 14,4°: eine Messung am Ende bringt Pose, Weg und Karte auf die wahre Bahn."""
    gut, gm = _karte(), _karte(drift_deg=10.0)
    _fahre(gut, 1.0)
    wahr = _fahre(gm, 1.02)
    alt = np.abs(gm.lo - gut.lo).sum()
    assert math.degrees(gm.th - wahr[-1][2]) == pytest.approx(14.4, abs=0.1)
    assert gm.nach.messung(_mess(gm, wahr, 0, 400))
    k = _zeichne(gm)
    assert math.degrees(k[2]) == pytest.approx(-14.4, abs=0.5)
    assert math.degrees(gm.th - wahr[-1][2]) == pytest.approx(0.0, abs=0.5)
    assert math.hypot(gm.x - wahr[-1][0], gm.y - wahr[-1][1]) < 0.03
    assert np.abs(gm.lo - gut.lo).sum() < 0.4 * alt
    p = gm.nach.pose_bei(0.04 * 200)                              # unterwegs, ohne Messung dort
    assert p == pytest.approx(wahr[199], abs=0.03)
    assert gm.stand == 1 and gm.start == (0.0, 0.0, 0.0)
    # Zweite Messung passt schon: nichts mehr zu zeichnen
    assert gm.nach.messung(_mess(gm, wahr, 100, 400)) and not gm.nach.anfangen()


def test_nachzeichnen_fehler_sitzt_in_der_wende():
    """3 m hin, 180° rechts, 3 m zurück, 180° links, 3 m hin, mit etwas Schlingern: Der Fehler von 3° landet fast ganz in
    der Rechtswende, jede Gerade bleibt in sich gerade. Im Stand zählt nichts, auf der Geraden gilt er nicht als stehend."""
    gm = _karte()
    na, t, th, marken = gm.nach, 0.0, 0.0, []
    na.schritt(t, gm.pose())
    for stueck in (0, -1, 0, 1, 0):
        marken.append(t)
        for i in range(200 if stueck == 0 else 60):
            t += 0.04
            neu = math.radians(2.0) * math.sin(i / 5) - math.radians(2.0) * math.sin((i - 1) / 5) if stueck == 0 else stueck * math.pi / 60
            gm.move(0.015 if stueck == 0 else 0.0, neu)
            na.schritt(t, gm.pose())
            if i % 3 == 0:
                gm.add_freespace(_sicht(i), 0.0, t=t)
    marken.append(t)
    assert sum(e[0] == "b" for e in na.buch) > 0.9 * (600 + 120) / 3
    s = na._spur[:na._ns]
    e = math.radians(3.0)
    assert na.messung(ws.Messung(True, "gemessen", t, t, t_alt=0.0, sigma_deg=0.1, bild_deg=math.degrees(s[-1, 3] - s[0, 3] - e)))
    c = np.degrees(np.interp(marken, s[:, 0], na._loesen(na._mess, s[:, 4])))
    d = np.diff(c)
    assert c[-1] == pytest.approx(3.0, abs=0.2)
    assert d[1] > 0.85 * c[-1] and 0.0 < d[3] < 0.12 * c[-1] and max(abs(d[[0, 2, 4]])) < 0.1


def test_nachzeichnen_weiterfahren_waehrenddessen():
    """Was beim Zeichnen dazukommt, ist nach dem Tausch dabei; Beobachtungen mit Pose von vorher werden verworfen."""
    gm = _karte(drift_deg=10.0)
    wahr = _fahre(gm, 1.02)
    gm.nach.messung(_mess(gm, wahr, 0, 400))
    assert gm.nach.anfangen() and gm.nach.zeichne()
    vor = len(gm.nach.buch)
    gm.move(0.0, 0.3)
    gm.nach.schritt(17.0, gm.pose())
    gm.add_freespace(_sicht(), 0.0, stand=gm.stand)
    assert len(gm.nach.buch) == vor + 1
    alt = gm.stand
    while gm.nach.zeichne():
        pass
    gm.nach.tauschen()
    assert gm.nach.letztes["beobachtungen"] == sum(e[0] == "b" for e in gm.nach.buch)
    lo = gm.lo.copy()
    gm.add_freespace(_sicht(), 0.0, stand=alt)
    assert np.array_equal(lo, gm.lo)


def test_nachzeichnen_verwirft_falsche_messung_und_beginnt_neu():
    gm = _karte()
    wahr = _fahre(gm, 1.0)
    assert not gm.nach.messung(_mess(gm, wahr, 300, 400, falsch=40.0)) and gm.nach.verworfen == 1
    assert not gm.nach.anfangen()
    gm.shift_pose((1.0, 0.0, 0.0))                                 # Startbild-Korrektur
    assert not gm.nach.messung(_mess(gm, wahr, 0, 400))
    gm.nach.schritt(20.0, gm.pose())
    assert not gm.nach.buch and gm.nach._ns == 1


def _klemmfahrt(klemmt=True):
    """3 m vor; hängt 40 s fest und pendelt dabei ±2°, der Kurs springt bei 10 s um 5° und bei 25 s um 2° nach rechts;
    2 m weiter. klemmt=False: dieselben Sprünge während der Fahrt. Rückgabe: Karte, Messung(t_alt, t)."""
    gm, t, fehler = _karte(), 0.0, []
    na = gm.nach
    na.schritt(0.0, gm.pose())
    f = 0.0
    for i in range(1, 25 * 65):
        t = i / 25
        fest = 15.0 <= t < 55.0
        neu = -math.radians(5.0) * (i == 25 * 25) - math.radians(2.0) * (i == 25 * 40)
        f += neu
        pendel = math.radians(2.0) * (math.sin(i / 8) - math.sin((i - 1) / 8)) if fest else 0.0
        gm.move(0.0 if fest and klemmt else 0.008, pendel + neu)
        na.schritt(t, gm.pose())
        if i % 5 == 0:
            gm.add_freespace(_sicht(i), 0.0, t=t)
        fehler.append((t, f))
    fehler = np.array(fehler)
    s = na._spur[:na._ns]

    def mess(alt, neu, falsch=0.0):
        th, e = (np.interp([alt, neu], q[:, 0], q[:, k]) for q, k in ((s, 3), (fehler, 1)))
        return ws.Messung(True, "gemessen", neu, neu - alt, t_alt=alt, sigma_deg=0.05,
                          bild_deg=math.degrees((th[1] - th[0]) - (e[1] - e[0])) + falsch)
    return gm, mess


def test_nachzeichnen_klemmen_zwei_messungen():
    """Rider 2026-12-25 am Stuhlbein: Die erste Messung des Kurssprungs wartet, die zweite bestätigt sie; der Fehler
    liegt dort, wo er hing, und der zweite kleine Sprung passt danach auch."""
    gm, mess = _klemmfahrt()
    na = gm.nach
    assert na.messung(mess(16.0, 24.0))
    assert not na.messung(mess(17.0, 30.0)) and na.verworfen == 1 and not na.anfangen()
    assert na.messung(mess(20.0, 34.0)) and na.verworfen == 0 and len(na._mess) == 3
    assert na.messung(mess(19.0, 45.0))
    s = na._spur[:na._ns]
    c = np.degrees(np.interp([14.0, 24.0, 34.0, 45.0, 64.0], s[:, 0], na._loesen(na._mess, s[:, 4])))
    assert c == pytest.approx([0.0, 0.0, -5.0, -7.0, -7.0], abs=0.6)
    assert math.degrees(_zeichne(gm)[2]) == pytest.approx(7.0, abs=0.6)


def test_nachzeichnen_klemmen_haengt_noch():
    """Er hängt beim Bestätigen noch: Was danach dort dazukommt, zählt auch; nach dem Losfahren nicht mehr."""
    gm, mess = _klemmfahrt()
    na, n = gm.nach, None
    s = na._spur[:na._ns].copy()
    n = int(np.searchsorted(s[:, 0], 36.0))
    na._ns, na.t = n, 36.0
    a, b = mess(17.0, 30.0), mess(20.0, 34.0)
    assert not na.messung(a) and na.messung(b) and na._klemmt is not None
    for p in s[n:]:
        na.schritt(p[0], (p[1], p[2], p[3]))
    assert na._klemmt is None
    g = np.interp([36.0, 54.0, 60.0, 64.0], na._spur[:na._ns, 0], na._spur[:na._ns, 4])
    assert g[1] - g[0] > 10.0 and g[3] - g[2] < 0.1


@pytest.mark.parametrize("fall", ["fährt", "uneinig", "gleiche Stelle"])
def test_nachzeichnen_klemmen_nur_bestaetigt(fall):
    """Ohne Klemmen, mit verschiedenen Fehlern oder zweimal gegen dieselbe Stelle gemessen gilt der Sprung nicht."""
    gm, mess = _klemmfahrt(klemmt=fall != "fährt")
    na = gm.nach
    assert not na.messung(mess(17.0, 30.0))
    assert not na.messung(mess(17.0 if fall == "gleiche Stelle" else 20.0, 34.0, falsch=4.0 if fall == "uneinig" else 0.0))
    assert na.verworfen == 2 and not na._mess and not na.anfangen()


def test_nachzeichnen_voller_speicher():
    gm = _karte(max_beob=50)
    _fahre(gm, 1.0)
    assert gm.nach.voll and len(gm.nach.buch) <= 50


def test_heimfahrt_schlussfahrt_nach_tausch():
    """Karte springt auf der Schlussfahrt: geradeaus weiter zum Start, nicht zurück zum Vorpunkt (Rider 2026-12-24)."""
    from xgonav.behaviors import Home
    cfg = Config.neutral()
    for phase in ("dreh", "gerade"):
        h = Home(cfg.behavior, cfg.robot, cfg.home)
        h.phase, h.pending = phase, True
        h.karte_korrigiert((0.02, 0.01, 0.04))
        assert h.phase == phase and not h.pending


def test_app_erste_stelle_und_neuzeichnen():
    """Nach dem Aufspringen erst merken, wenn er ausgeschwungen hat; nach dem Tausch springt der Weg des Verhaltens mit,
    bei gesperrter Karte bleibt alles."""
    from types import SimpleNamespace
    from xgonav.app import App
    from xgonav.behaviors import MapExplore
    from xgonav.mathe import pose_compose
    from xgonav.robot import SimRobot
    from xgonav.sim import SimFloorNet, SimWorld
    cfg = Config.neutral()
    cfg.output.web_port = 0
    cfg.detector.enabled = False
    cfg.wiedersehen.enabled = cfg.wiedersehen.zeichnen = True
    cfg.wiedersehen.drift_deg = 10.0
    robot = SimRobot(cfg.robot)
    world = SimWorld(cfg.camera, robot, None, start=(1.0, 1.5, 0.0))
    a = App(cfg, robot, world, imu=None, floor_net=SimFloorNet(world))
    a.wiedersehen.rechner.close()
    a.wiedersehen.rechner = Falsch()
    gm = a.gridmap
    fr = SimpleNamespace(bgr=np.full((480, 640, 3), 90, np.uint8), t=0.0)
    w = SimpleNamespace(balancing=True, pose=gm.pose(), goal=gm.start)
    a._start_due = 1.0
    a._wiedersehen_tick(fr, w, 0.0, 0.0, 0.04)
    assert not a.wiedersehen.stellen
    a._start_due, fr.t = None, 0.01
    a._wiedersehen_tick(fr, w, 0.0, 0.0, 0.04)
    assert len(a.wiedersehen.stellen) == 1
    wahr = _fahre(gm, 1.02)
    if a.grid_worker is not None:                                  # hier von Hand zeichnen
        a.grid_worker.close()
        a.grid_worker = None
    a.behavior = MapExplore(cfg.behavior, cfg.robot, cfg.home, cfg.explore)
    b = a.behavior
    vor = gm.pose()
    b.f.set_path([vor[:2], (vor[0] + 1.0, vor[1])])
    b.goal, b.blocked_goals = (vor[0] + 1.0, vor[1]), [(2.0, 2.0)]
    fr.t, w.pose = 16.0, vor
    gm.locked = True
    a._nachzeichnen_tick(fr, w, _mess(gm, wahr, 0, 400))
    assert gm.pose() == vor
    gm.locked = False
    a._nachzeichnen_tick(fr, w, None)
    assert w.pose == gm.pose() and gm.pose()[2] == pytest.approx(wahr[-1][2], abs=0.02)
    # Das Ziel liegt vor ihm wie vorher
    d = gm.th - vor[2]
    assert b.goal == pytest.approx((gm.x + math.cos(d), gm.y + math.sin(d)), abs=1e-6)
    assert b.f.path[-1] == pytest.approx(b.goal, abs=1e-6) and b.blocked_goals[0] != (2.0, 2.0)
    assert pose_compose((0, 0, 0), a.wiedersehen.stellen[0].pose) == pytest.approx((0, 0, 0), abs=0.01)
