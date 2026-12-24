"""Position aus gemerkten Stellen (xgonav/orten.py): Rechnung im gezeichneten Raum, Archiv, Prozess, Modus und App."""
import math
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from xgonav import orten, startbild as sbm, wiedersehen as ws  # noqa: E402
from xgonav.config import Config, WiedersehenCfg  # noqa: E402
from xgonav.mathe import wrap  # noqa: E402

F, CX, CY, TILT, CAM_H, FWD = 310.0, 320.0, 240.0, 5.18, 0.121, 0.03


def blick(pose, t=0.0, nick=0.0, roll=0.0):
    return ws.Blick(t, tuple(pose), math.radians(nick), roll, F, CX, CY, TILT, 26, CAM_H, FWD)


class Raum:
    """Rechteckiger Raum mit zufällig gemusterten Wänden und Boden, 1 m = 40 Musterpunkte."""

    def __init__(self, saat=1, x=(-1.5, 3.5), y=(-1.5, 1.5)):
        r = np.random.default_rng(saat)
        self.x, self.y = x, y
        self.tex = [cv2.GaussianBlur(cv2.resize(r.integers(0, 255, (60, 160), np.uint8), None, fx=5, fy=5,
                                                interpolation=cv2.INTER_NEAREST), (0, 0), 1.0) for _ in range(5)]

    def bild(self, b, wahr=None):
        """Ansicht an der Pose wahr (sonst b.pose) mit Nick und Roll des Blicks."""
        K, R, C = sbm.kamera(b, wahr)
        v, u = np.mgrid[0:480, 0:640]
        d = np.c_[(u.ravel() - CX) / F, (v.ravel() - CY) / F, np.ones(u.size)] @ R
        best, aus = np.full(len(d), 1e9), np.zeros(len(d), np.float32)
        for i, (achse, wert) in enumerate(((0, self.x[0]), (0, self.x[1]), (1, self.y[0]), (1, self.y[1]), (2, 0.0))):
            with np.errstate(divide="ignore", invalid="ignore"):
                s = (wert - C[achse]) / d[:, achse]
            m = np.isfinite(s) & (s > 1e-3) & (s < best)
            p = C + np.where(m, s, 0.0)[:, None] * d
            a, c = (p[:, 1], p[:, 2]) if achse == 0 else (p[:, 0], p[:, 2]) if achse == 1 else (p[:, 0], p[:, 1])
            t = cv2.remap(self.tex[i], ((a + 5) * 100).astype(np.float32).reshape(480, 640) % 800,
                          ((c + 3) * 100).astype(np.float32).reshape(480, 640) % 300, cv2.INTER_LINEAR).ravel()
            best[m], aus[m] = s[m], t[m]
        return aus.reshape(480, 640).astype(np.uint8)


FAHRT = [(0.0, 0.0, 0), (0.35, 0.1, 0), (0.7, -0.1, 10), (1.0, 0.0, 15), (1.3, 0.1, 0)]


def fahrt(raum, versatz=(0.0, 0.0, 0.0), posen=FAHRT):
    """Stellen einer Fahrt; die Karte glaubt sie um versatz neben den wahren Posen."""
    z = []
    for i, (x, y, g) in enumerate(posen):
        p = (x + versatz[0], y + versatz[1], math.radians(g + versatz[2]))
        z.append((blick(p, i), raum.bild(blick(p), (x, y, math.radians(g))), None, None))
    return z


@pytest.fixture(scope="module")
def archiv(tmp_path_factory):
    a = orten.Archiv(WiedersehenCfg())
    a.karte("k", str(tmp_path_factory.mktemp("o") / "raum.npz.orte.npz"))
    assert a.uebernehmen(fahrt(Raum())) == ""
    while a.arbeit():
        pass
    return a


def test_paare_wie_zuordnen():
    r = Raum()
    da, db = (ws.merkmale(r.bild(blick(p)), 600)[1] for p in ((0, 0, 0), (0.2, 0.1, 0.1)))
    ia, ib = orten.paare(orten._norm(da), orten._norm(db))
    ja, jb = ws.zuordnen(da, db)
    neu, alt = set(zip(ia.tolist(), ib.tolist())), set(zip(ja.tolist(), jb.tolist()))
    assert len(alt) > 50 and len(neu ^ alt) <= 0.03 * len(alt)
    assert len(orten.paare(np.zeros((0, 128), np.float32), orten._norm(db))[0]) == 0


@pytest.mark.parametrize("wahr", [(0.5, 0.25, 8), (0.9, -0.3, -12), (0.15, 0.0, 20)])
def test_ortet_ohne_vorwissen(archiv, wahr):
    """Irgendwo abgesetzt, die Karte glaubt etwas ganz anderes; die IMU liegt 0,3° daneben."""
    p = (wahr[0], wahr[1], math.radians(wahr[2]))
    g = Raum().bild(blick(p, nick=1.0, roll=0.7), p)
    l = archiv.orten(g, blick((-7.0, 4.0, 2.0), 9.0, nick=1.3, roll=0.7))
    assert l.ok, l.grund
    assert l.pose[:2] == pytest.approx(p[:2], abs=0.05) and math.degrees(wrap(l.pose[2] - p[2])) == pytest.approx(0, abs=1.0)
    assert l.t == 9.0 and l.alt == (-7.0, 4.0, 2.0) and l.archiv == len(FAHRT)


def test_kein_treffer(archiv):
    """Fremder Raum, Gegenrichtung, falsche Lage der IMU, nichts in der Nähe: nie eine sichere Lage."""
    p = (0.5, 0.0, 0.0)
    assert not archiv.orten(Raum(saat=7).bild(blick(p)), blick(p)).schwach
    assert not archiv.orten(Raum().bild(blick((0.5, 0.0, math.pi))), blick(p)).schwach
    l = archiv.orten(Raum().bild(blick(p)), blick(p, roll=4.0))
    assert not l.ok and "IMU" in l.grund
    l = archiv.orten(Raum().bild(blick(p)), blick((5.0, 0.0, 0.0)), (1.5, 35.0))
    assert not l.ok and "Nähe" in l.grund and l.ms < 20
    assert archiv.orten(Raum().bild(blick(p)), blick((0.6, 0.1, 0.1)), (1.5, 35.0)).ok


def _raumkarte():
    """Zwei gleiche Zimmer (3 x 2 m mit Nische) nebeneinander: Der Umriss passt zweimal."""
    from xgonav.config import RelocCfg
    from xgonav.reloc import Scan
    n, res = 240, 0.05
    lo = np.zeros((n, n), np.float32)

    def kasten(x0, x1, y0, y1, wert):
        lo[int(round(y0 / res)) + n // 2:int(round(y1 / res)) + n // 2, int(round(x0 / res)) + n // 2:int(round(x1 / res)) + n // 2] = wert
    for x in (-4.0, 1.0):
        kasten(x - 0.1, x + 3.1, -1.1, 1.1, 3.0)
        kasten(x, x + 3.0, -1.0, 1.0, -3.0)
        kasten(x + 0.0, x + 0.6, 0.4, 1.0, 3.0)
    s = np.arange(0, 1, 0.02)[:, None]
    ecken = [(0, -1), (3, -1), (3, 1), (0.6, 1), (0.6, 0.4), (0, 0.4), (0, -1)]
    P = np.concatenate([np.array(a) + s * (np.array(b, float) - a) for a, b in zip(ecken, ecken[1:])])
    p = P - (1.2, -0.2)                                                  # Rider im Zimmer bei (1.2, -0.2), Blick +x
    return (lo, res, 0.5), RelocCfg(), Scan(p, np.ones(len(p)), p * 0.6)


def test_umriss_bilder_entscheiden():
    karte, rc, scan = _raumkarte()
    a = orten.Archiv(WiedersehenCfg())
    alt = (7.0, 7.0, 0.0)

    def frage(*st):
        return a.umriss(karte, rc, scan, alt, [(s, alt) for s in st])
    l = frage()
    assert not l.ok and "Orte" in l.grund and "zu wenig" in l.grund    # Form allein genügt nie
    rechts = ((3.0, -0.2, 0.0), 70, 0.0, math.pi)                        # Stelle 0,8 m vor ihm, er steht dahinter
    l = frage(rechts)
    assert l.ok and (*l.pose[:2], wrap(l.pose[2])) == pytest.approx((2.2, -0.2, 0.0), abs=0.06), l.grund
    l = frage(((-2.0, -0.2, 0.0), 70, 0.0, math.pi))
    assert l.ok and (*l.pose[:2], wrap(l.pose[2])) == pytest.approx((-2.8, -0.2, 0.0), abs=0.06)
    assert "mehrdeutig" in frage(rechts, ((-2.0, -0.2, 0.0), 40, 0.0, math.pi)).grund
    assert not frage(((3.0, -0.2, 0.0), 70, 0.0, 0.0)).ok                # falsche Seite der Stelle
    assert not frage(((3.0, -0.2, 0.0), 70, 0.5, math.pi)).ok            # falscher Blickwinkel
    assert not frage(((3.0, -0.2, 0.0), 40, 0.0, math.pi)).ok            # zu wenig Paare


def test_stuetzen_ohne_3d_punkte():
    """Bild passt zu einer Stelle ohne Nachbarn: Drehung und Seite stimmen, eine sichere Lage gibt es nicht."""
    r, a = Raum(), orten.Archiv(WiedersehenCfg())
    a.karte("k")
    a.uebernehmen(fahrt(r, posen=[(0.0, 0.0, 0)]))
    p = (0.7, 0.3, math.radians(10))
    l = a.orten(r.bild(blick(p)), blick((5.0, 5.0, 0.0)))
    assert not l.ok and len(l.stuetzen) == 1
    s, n, dreh, seite = l.stuetzen[0]
    assert s == (0.0, 0.0, 0.0) and n >= 20 and math.degrees(dreh) == pytest.approx(10, abs=4)
    assert math.degrees(seite) == pytest.approx(math.degrees(math.atan2(0.3, 0.7)), abs=15)
    assert not a.orten(Raum(saat=7).bild(blick(p)), blick(p)).stuetzen


def test_datei_nur_fuer_diese_karte(archiv):
    b = orten.Archiv(WiedersehenCfg())
    b.karte("k", archiv.datei)
    assert len(b.orte) == len(FAHRT) and not b.arbeit() or all(o.d is not None and o.X is not None for o in b.orte)
    p = (0.5, 0.25, 0.1)
    l = b.orten(Raum().bild(blick(p)), blick((0, 0, 0)))
    assert l.ok and l.pose[:2] == pytest.approx(p[:2], abs=0.05)
    c = orten.Archiv(WiedersehenCfg())
    c.karte("andere", archiv.datei)
    assert not c.orte and c.orten(np.zeros((480, 640), np.uint8), blick(p)).archiv == 0
    kaputt = Path(archiv.datei).with_name("kaputt.npz")
    kaputt.write_bytes(b"PK\x03\x04 nichts")
    c.karte("k", str(kaputt))
    assert not c.orte


def test_uebernehmen_prueft_die_fahrt():
    """Getragen und losgefahren, ohne dass es ihm jemand sagte: Diese Stellen lägen falsch in der Karte."""
    a = orten.Archiv(WiedersehenCfg())
    a.karte("k")
    a.uebernehmen(fahrt(Raum()))
    assert "woanders" in a.uebernehmen(fahrt(Raum(), (1.5, 0.0, 0.0), FAHRT[1:4])) and len(a.orte) == len(FAHRT)
    # richtig fortgesetzt: gleiche Stelle ersetzt, neue dazu
    assert a.uebernehmen(fahrt(Raum(), posen=[(0.35, 0.12, 2), (0.5, 0.3, 90)])) == ""
    assert len(a.orte) == len(FAHRT) + 1 and a.orte[-2].blick.pose[1] == 0.12
    b = orten.Archiv(WiedersehenCfg(ort_max=3))
    b.karte("k")
    b.uebernehmen(fahrt(Raum()))
    assert [o.blick.t for o in b.orte] == [2, 3, 4]


def test_prozess(tmp_path):
    """Der echte Prozess: Fahrt ins Archiv, Vorarbeit und Sichern von selbst, orten; ein zweiter Prozess lädt es."""
    r, datei = Raum(), str(tmp_path / "karte.npz.orte.npz")
    p = (0.5, 0.25, 0.1)

    def warte(w, was, s=60):
        t0 = time.monotonic()
        while time.monotonic() - t0 < s:
            l = w.antwort()
            if was(l):
                return l
            time.sleep(0.02)
        raise AssertionError("keine Antwort")
    w = ws.Wiedersehen(WiedersehenCfg(neu_m=0.05), ws.Prozess(WiedersehenCfg()))
    try:
        w.karte_setzen("k", datei)
        for i, (b, g, _, _) in enumerate(fahrt(r)):
            w.schritt(3.0 * i, b.pose, 0.0, "k", lambda: (g, b))
            time.sleep(0.05)
        n = len(w.stellen)
        assert n >= 4
        w.leer("liegt")
        warte(w, lambda l: w.archiv_n == n)
        t0 = time.monotonic()
        while not Path(datei).exists() and time.monotonic() - t0 < 60:
            time.sleep(0.05)
        assert Path(datei).exists() and w.orten(r.bild(blick(p)), blick((0, 0, 0)), None)
        assert not w.orten(r.bild(blick(p)), blick((0, 0, 0)), None)          # eine nach der anderen
        l = warte(w, lambda l: l is not None)
        assert l.ok and l.pose[:2] == pytest.approx(p[:2], abs=0.05) and not w.ort_offen
    finally:
        w.close()
    w = ws.Wiedersehen(WiedersehenCfg(), ws.Prozess(WiedersehenCfg()))
    try:
        w.karte_setzen("k", datei)
        warte(w, lambda l: w.archiv_n == n)
        w.karte_setzen("neu", datei)
        warte(w, lambda l: w.archiv_n == 0)
    finally:
        w.close()


def test_auftrag_geht_nicht_verloren():
    """Warteschlange voll: Die Fahrt kommt später ins Archiv, in der richtigen Reihenfolge."""
    class R:
        fehler, voll, j = None, True, []

        def auftrag(self, *a):
            if not self.voll:
                self.j.append(a[0])
            return not self.voll

        def poll_ort(self):
            return None
    r = R()
    w = ws.Wiedersehen(WiedersehenCfg(), r)
    w.karte_setzen("k", "")
    w.stellen = [ws._Stelle(0, 0.0, (0, 0, 0))]
    w.leer("liegt")
    assert not w.stellen and not w.orten(None, None, None)
    r.voll = False
    w.antwort()
    assert r.j == ["karte", "uebernehmen"] and w.orten(None, None, None)


# ---- Verhalten und App ----

def test_modus_dreht_weiter():
    from xgonav.behaviors import Orten
    cfg = Config.neutral()
    b = Orten(cfg.behavior, cfg.robot, cfg.home, 30.0)
    t = yaw = 0.0
    bilder = offen = 0
    gedreht = set()
    for _ in range(24 * 120):
        t += 1 / 24
        c = b.step(SimpleNamespace(t=t, yaw=yaw))
        assert c.v == 0.0
        yaw += 2.0 * c.w / 24 * cfg.robot.vyaw_limit_dps / 57.3
        if b.want_bild and not offen:                # wie die App: erst wenn die vorige Antwort da ist
            assert c.w == 0.0
            bilder += 1
            b.bild_da()
            offen = 40                               # die Antwort kommt 1,7 s später, er dreht schon
        if offen:
            offen -= 1
            gedreht.add(bilder if c.w > 0 else 0)
            if not offen:
                b.ergebnis(False)
        if b.ende:
            break
    assert b.ende == "nicht gefunden" and bilder == 12 and len(gedreht - {0}) == 11 and math.degrees(yaw) == pytest.approx(330, abs=45)


def test_modus_im_dunkeln():
    """Kein helles Bild: je Blick nur kurz warten, am Ende nicht gefunden."""
    from xgonav.behaviors import Orten
    cfg = Config.neutral()
    b = Orten(cfg.behavior, cfg.robot, cfg.home, 30.0)
    t = yaw = 0.0
    while b.ende is None and t < 200:
        t += 1 / 24
        c = b.step(SimpleNamespace(t=t, yaw=yaw))
        yaw += 2.0 * c.w / 24 * cfg.robot.vyaw_limit_dps / 57.3
        b.dunkel = b.want_bild
    assert b.ende == "nicht gefunden" and t < 80


def test_vorauswahl(monkeypatch):
    """Viele Stellen: Die richtigen kommen durch die Vorauswahl."""
    r, a = Raum(), orten.Archiv(WiedersehenCfg())
    a.karte("k")
    a.uebernehmen(fahrt(r))
    a.uebernehmen([(blick((50.0 + 3 * i, 0.0, 0.0), 9 + i), Raum(saat=30 + i).bild(blick((0.0, 0.0, 0.0))), None, None)
                   for i in range(6)])
    monkeypatch.setattr(orten, "VORWAHL_N", 5)
    p = (0.5, 0.25, 0.1)
    l = a.orten(r.bild(blick(p)), blick((0, 0, 0)))
    assert l.ok and l.pose[:2] == pytest.approx(p[:2], abs=0.05) and l.archiv == 11


class Antworten:
    """Rechner-Ersatz für die App: liefert vorbereitete Lagen."""
    fehler = umriss = None

    def __init__(self):
        self.lagen, self.out, self.j = [], [], []

    def auftrag(self, art, *a):
        self.j.append((art,) + a)
        if art == "karte":
            self.out.append(orten.Lage("archiv", True, archiv=9))
        elif art == "umriss":
            l = self.umriss or orten.Lage("ort", grund="Umriss: passt nicht")
            l.alt = tuple(a[3])
            self.out.append(l)
        elif art == "orten":
            l = self.lagen.pop(0) if self.lagen else orten.Lage("ort", grund="nichts wiedererkannt")
            l = l(tuple(a[1].pose)) if callable(l) else l
            l.alt, l.archiv = tuple(a[1].pose), 9
            self.out.append(l)
        return True

    def poll(self):
        return None

    def poll_ort(self):
        return self.out.pop(0) if self.out else None

    def close(self):
        pass


def lage(x, y, g, n=40):
    return orten.Lage("ort", ok=n >= 25, schwach=True, grund="%d Punkte" % n, pose=(x, y, math.radians(g)), treffer=n)


@pytest.fixture
def app():
    from xgonav.app import App
    from xgonav.robot import SimRobot
    from xgonav.sim import SimFloorNet, SimWorld
    cfg = Config.neutral()
    cfg.output.web_port = 0
    cfg.detector.enabled = False
    cfg.wiedersehen.enabled = cfg.wiedersehen.zeichnen = True
    robot = SimRobot(cfg.robot)
    world = SimWorld(cfg.camera, robot, None, start=(1.0, 1.5, 0.0))
    a = App(cfg, robot, world, imu=None, floor_net=SimFloorNet(world))
    a.wiedersehen.rechner.close()
    a.wiedersehen.rechner = Antworten()
    a.gridmap.lo[200:220, 200:220] = 2.0
    fr = SimpleNamespace(bgr=np.full((480, 640, 3), 90, np.uint8), t=0.0)
    w = SimpleNamespace(balancing=True, pose=a.gridmap.pose(), goal=a.gridmap.start, t=0.0, yaw=0.0)

    def lauf(n):
        for _ in range(n):
            fr.t += 0.05
            w.t, w.pose, w.goal = fr.t, a.gridmap.pose(), a.gridmap.start
            a._apply_pending_mode()
            if a.behavior.name == "orten":
                c = a.behavior.step(w)
                w.yaw += 0.1 * (c.w > 0)
                a.gridmap.move(0.0, 0.1 * (c.w > 0))
            a._wiedersehen_tick(fr, w, 0.0, 0.0, 0.05)
    a.lauf, a.w = lauf, w
    yield a


def test_app_findet_sich(app):
    a, gm = app, app.gridmap
    a._auf_pose = gm.pose()
    a.set_mode("orten")
    a.wiedersehen.rechner.lagen = [orten.Lage("ort", grund="nichts"), lage(2.0, -1.0, 90)]
    a.lauf(5)
    assert a.mode == "orten" and not gm.pose_ok
    a.lauf(100)
    assert a.mode == "idle" and gm.pose_ok and a.geortet
    x, y, th = gm.pose()
    assert (x, y) == pytest.approx((2.0, -1.0), abs=0.01) and 90 <= math.degrees(wrap(th)) < 100     # dreht während der Rechnung
    # Startpunkt: dort, wo er aufgesprungen ist (vor dem Weiterdrehen um 30°), in der richtigen Lage
    assert gm.start[:2] == pytest.approx((2.0, -1.0), abs=0.01) and math.degrees(wrap(gm.start[2])) == pytest.approx(60, abs=8)


def test_app_schwache_nur_zu_zweit(app):
    """Zwei Bilder mit wenigen Punkten: Erst die zweite Lage am selben Ort zählt, auch wenn er dazwischen weiterdrehte."""
    from xgonav.mathe import pose_compose
    a, gm, r = app, app.gridmap, app.wiedersehen.rechner

    def schwach(k):
        return lambda alt: lage(*pose_compose(k, alt)[:2], math.degrees(pose_compose(k, alt)[2]), 18)
    a.set_mode("orten")
    r.lagen = [schwach((2.0, 0.0, 1.0)), schwach((-1.0, 1.0, 0.0))]
    while r.lagen:
        a.lauf(1)
    a.lauf(2)
    assert a.mode == "orten" and not gm.pose_ok
    r.lagen = [schwach((2.05, 0.05, 1.03))]
    while r.lagen:
        a.lauf(1)
    a.lauf(3)
    assert a.mode == "idle" and a.geortet and gm.pose()[:2] == pytest.approx((2.05, 0.05), abs=1e-6)


def test_app_nicht_gefunden_und_abbruch(app):
    a, gm = app, app.gridmap
    a.set_mode("orten")
    a.lauf(1200)
    assert a.mode == "idle" and not gm.pose_ok and "nicht gefunden" in a.pose_grund
    gm.set_pose_ok(True)
    a.pose_grund = ""
    vor = gm.pose()
    a.set_mode("orten")
    a.lauf(3)
    a.set_mode("idle")
    a.lauf(2)
    assert a.mode == "idle" and gm.pose_ok and gm.pose() == vor and not a.geortet


def test_app_umriss_nach_der_umdrehung(app):
    """Kein Bild sicher: Bodengrenze der ganzen Umdrehung und passende Stellen gehen in die Suche, ihre Lage gilt."""
    a, gm = app, app.gridmap
    a.set_mode("orten")
    a.lauf(1)
    r = a.wiedersehen.rechner
    r.lagen = [orten.Lage("ort", grund="nichts", stuetzen=(((2.0, -1.0, 0.0), 70, 0.1, None),)) for _ in range(2)]
    r.umriss = orten.Lage("ort", ok=True, schwach=True, grund="Umriss", pose=(2.0, -1.0, 0.5), treffer=140)
    a._orten_scan.add(0.0, gm.pose(), np.array([[1.0, 0.2]]), np.ones(1), np.zeros((0, 2)))
    a.lauf(1200)
    u = [j for j in r.j if j[0] == "umriss"]
    assert len(u) == 1 and u[0][3].n == 1 and u[0][5][0][0][1] == 70 and len(u[0][5]) == 2
    assert a.mode == "idle" and a.geortet and gm.pose_ok and gm.pose()[:2] == pytest.approx((2.0, -1.0), abs=1e-6)


def test_app_falsche_eintraege_zurueck(app):
    """Vor dem Orten stand er am falschen Ort in der Karte: Was er dort eintrug, verschwindet."""
    a, gm = app, app.gridmap
    vor = gm.lo.copy()
    a.lauf(3)
    gm._clear_disk(0.0, 0.0, 0.3)
    assert not np.array_equal(gm.lo, vor)
    a.set_mode("orten")
    a.wiedersehen.rechner.lagen = [lage(2.0, -1.0, 90)]
    a.lauf(60)
    assert a.geortet and np.array_equal(gm.lo, vor)


def test_app_gesperrt_fuehrt_nach(app):
    """Streife: halbe Abweichung je Bild, Ausreißer verworfen, Karte und Startpunkt unberührt."""
    a, gm, r = app, app.gridmap, app.wiedersehen.rechner
    gm.locked = True
    vor = (gm.lo.copy(), gm.start)
    r.lagen = [lage(0.2, 0.1, 4)]
    a.lauf(100)
    assert gm.pose() == pytest.approx((0.1, 0.05, math.radians(2)), abs=1e-6)
    r.lagen = [lage(3.0, 0.0, 0)]
    a.lauf(100)                                      # steht: kein neues Bild
    assert len(r.lagen) == 1
    gm.move(0.3, 0.0)
    q = gm.pose()
    a.lauf(100)
    assert not r.lagen and gm.pose() == q            # 2,6 m daneben: Fehlmessung
    assert np.array_equal(gm.lo, vor[0]) and gm.start == vor[1]
    assert [j[3] for j in r.j if j[0] == "orten"][0] == (1.5, 35.0)


def test_app_streife_nach_orten(app):
    """Geortet darf die Streife ohne Startplatz beginnen, die Pose bleibt; nach dem Absetzen wieder nur mit Bestätigung."""
    from xgonav.app import ModeNotAllowed
    a, gm = app, app.gridmap
    gm.route = [(0.5, 0.0), (1.0, 0.0)]
    a.robot.state.battery = 90
    with pytest.raises(ModeNotAllowed):
        a.set_mode("patrol")
    a.geortet = True
    gm.set_pose((0.7, 0.2, 0.3))
    a.set_mode("patrol")
    assert gm.locked and gm.pose() == (0.7, 0.2, 0.3)
    a.set_mode("patrol", confirmed=True)
    assert gm.pose() == gm.start
