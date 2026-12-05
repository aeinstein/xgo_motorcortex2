"""Innenleben des Modus pet (xgonav/innen.py): Akku glätten und in Stufen, Laden erkennen, Triebe und ihre Faktoren,
Ladewächter; dazu App: Ruhemodus aus pet und Aufwachen nach dem Laden (Simulator)."""
import dataclasses
import os
import sys
import threading
import time

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from xgonav.config import Config, PetCfg  # noqa: E402
from xgonav.innen import Akku, Innenleben, Ladewaechter, nachts  # noqa: E402


def speise(akku, t0, t1, wert, dt=0.5, faehrt=False):
    t = t0
    while t < t1:
        akku.update(t, wert(t) if callable(wert) else wert, faehrt)
        t += dt
    return t


def test_akku_median_und_stufen_mit_hysterese():
    a = Akku(PetCfg())
    t = speise(a, 0.0, 70.0, 100)                        # Fenster (60 s) voll
    assert a.wert == 100 and a.stufe == "munter"
    t = speise(a, t, t + 25.0, 39)                       # weniger als die halbe Minute: Median noch 100
    assert a.stufe == "munter"
    t = speise(a, t, t + 40.0, 39)
    assert a.wert == 39 and a.stufe == "hungrig"
    t = speise(a, t, t + 70.0, 41)                       # über 40, aber unter 40 + 3: bleibt hungrig
    assert a.stufe == "hungrig"
    speise(a, t, t + 70.0, 43)
    assert a.stufe == "gesetzt"


def test_akku_springt_mehrere_stufen_und_kennt_unbekannt():
    a = Akku(PetCfg())
    speise(a, 0.0, 5.0, 20)
    assert a.stufe == "erschoepft"                       # erster Wert: gleich die passende Stufe
    a.update(10.0, 0)
    a.update(11.0, None)                                 # 0 und None: unbekannt, nichts ändert sich
    assert a.wert == 20 and a.stufe == "erschoepft"
    b = Akku(PetCfg())
    speise(b, 0.0, 70.0, 100)
    speise(b, 70.0, 140.0, 8)
    assert b.stufe == "leer"


def test_akku_laden_nur_in_ruhe():
    a = Akku(PetCfg())
    t = speise(a, 0.0, 400.0, 20)                        # ruhig, Wert steht
    assert not a.laedt
    t = speise(a, t, t + 300.0, lambda t: 20 + (t - 400.0) / 60.0)   # steigt um 1 Punkt je Minute
    assert a.laedt
    speise(a, t, t + 1.0, 25, faehrt=True)               # Fahrt bzw. Lastwechsel: nichts erkannt
    assert not a.laedt


def test_laden_nicht_gleich_nach_dem_absetzen():
    """Last fällt weg, die Spannung erholt sich: in den ersten Minuten kein Laden."""
    a = Akku(PetCfg())
    speise(a, 0.0, 30.0, 20, faehrt=True)
    speise(a, 30.0, 200.0, lambda t: 20 + min(3, (t - 30.0) / 20.0))
    assert not a.laedt


def test_faktoren_genau_eins_bei_voller_energie():
    i = Innenleben(PetCfg())
    i.update(0.05, "munter", 0.0, 0.0, False, False, 0.0, 0.3, None)
    assert i.energie == 1.0
    assert i.f_zeit() == 1.0 and i.f_streifen() == 1.0 and i.f_tempo() == 1.0
    assert i.lid_muede() == 0.0 and i.hoehe_minus() == 0.0 and i.rate() == 15.0 and i.dudeln_ok


def test_energie_akku_muede_nacht():
    i = Innenleben(PetCfg())
    i.update(0.05, "hungrig", 0.0, 0.0, False, False, 0.0, 0.3, 12.0)
    assert i.energie == pytest.approx(0.6)
    assert i.f_zeit() == pytest.approx(0.72) and i.f_tempo() == pytest.approx(0.84)
    assert i.lid_muede() == pytest.approx(0.1) and i.rate() == pytest.approx(15 * 0.84)
    i.update(0.05, "munter", 0.0, 0.0, False, False, 0.0, 0.3, 23.5)
    assert i.energie == pytest.approx(0.7)
    for _ in range(600):                                 # 60 m gefahren
        i.update(0.1, "munter", 0.1, 0.0, False, False, 0.0, 0.3, None)
    assert i.muede == pytest.approx(0.4, abs=0.01) and i.energie == pytest.approx(0.6, abs=0.01)
    assert nachts(23.0, 22, 7) and nachts(6.5, 22, 7) and not nachts(12.0, 22, 7) and nachts(14.0, 13, 15)


def test_geselligkeit_steigt_allein_faellt_bei_gesellschaft():
    i = Innenleben(PetCfg())
    for _ in range(3000):                                # 300 s allein
        i.update(0.1, "munter", 0.0, 0.0, False, False, 0.0, 0.3, None)
    assert i.gesellig == pytest.approx(0.8, abs=0.01)
    for _ in range(100):                                 # 10 s jemand weiter weg: bleibt
        i.update(0.1, "munter", 0.0, 0.0, True, False, 0.0, 0.3, None)
    assert i.gesellig == pytest.approx(0.8, abs=0.01)
    for _ in range(200):                                 # 20 s jemand nah: weg
        i.update(0.1, "munter", 0.0, 0.0, True, True, 0.0, 0.3, None)
    assert i.gesellig == 0.0
    i.wiedersehen()
    assert i.gesellig == 0.3 and i.freude == 1.0


def test_dudeln_mit_hysterese():
    i = Innenleben(PetCfg())
    i.energie = 0.58
    assert i.dudeln_ok                                   # noch über 0,55
    i.energie = 0.5
    assert not i.dudeln_ok
    i.energie = 0.58
    assert not i.dudeln_ok                               # erst ab 0,6 wieder
    i.energie = 0.6
    assert i.dudeln_ok


def test_ladewaechter():
    w = Ladewaechter(PetCfg())
    t, akt = 0.0, []
    while t < 400.0:
        akt += w.update(t, 20, ruhe=True)
        t += 1.0
    assert akt == []                                     # Akku steht: kein Laden, nichts
    w.einschlafen()
    while t < 4000.0:
        akt += w.update(t, int(20 + (t - 400.0) / 50.0), ruhe=True)
        t += 1.0
        if "wecken" in akt:
            break
    assert akt == ["laden", "wecken"] and not w.schlaf
    w.einschlafen()
    w.vergessen()                                        # Nutzer hat geweckt
    assert w.update(t + 1.0, 95, ruhe=True) == []


def test_ladewaechter_meldet_in_jedem_modus():
    """Laden wird in jedem Modus erkannt (nur Log, seit 2026-11-30 ohne Ton); wecken nur im Ruhemodus von pet."""
    w = Ladewaechter(PetCfg())
    t, akt = 0.0, []
    last = (False, True, False)                          # wach, Bildverarbeitung an, liegt
    while t < 2500.0:
        akt += w.update(t, int(20 + t / 50.0), ruhe=False, last=last)
        t += 1.0
    assert akt == ["laden"]                             # einmal je Ladung, kein Wecken (nicht eingeschläfert)
    # Lastwechsel (Bildverarbeitung aus) und Fahrt: Erkennung beginnt neu, Ladung endet -> nächste meldet wieder
    akt = []
    for _ in range(5):
        akt += w.update(t, 70, ruhe=False, faehrt=True, last=last)
        t += 1.0
    assert not w.akku.laedt
    last = (True, False, False)                          # Nutzer: Ruhemodus
    while t < 6000.0:
        akt += w.update(t, int(70 + (t - 2505.0) / 200.0), ruhe=True, last=last)
        t += 1.0
    assert akt == ["laden"]


def test_ladewaechter_lastwechsel_ist_kein_laden():
    """Bildverarbeitung aus: Last sinkt, die Anzeige springt hoch; das ist kein Laden."""
    w = Ladewaechter(PetCfg())
    t, akt = 0.0, []
    while t < 400.0:
        akt += w.update(t, 50, ruhe=False, last=(False, True, False))
        t += 1.0
    while t < 1500.0:
        akt += w.update(t, 53, ruhe=True, last=(True, False, False))   # Sprung beim Wechsel, danach konstant
        t += 1.0
    assert akt == []


def test_app_pet_ruhe_und_aufwachen():
    """Simulator: pet bei leerem Akku -> absetzen, Ruhemodus; geladen -> wach, Bildverarbeitung an, pet liegend."""
    from xgonav.app import App
    from xgonav.robot import SimRobot
    from xgonav.sim import SimFloorNet, SimWorld
    cfg = Config.neutral()
    cfg.output.web_port = 0
    cfg.detector.enabled = False
    cfg.ruhe.tick_s = 0.2
    cfg.pet = dataclasses.replace(cfg.pet, akku_median_s=1.0)
    robot = SimRobot(cfg.robot)
    akku = {"v": 8}
    robot.akku_fn = lambda: akku["v"]
    world = SimWorld(cfg.camera, robot, None, start=(1.0, 1.5, 0.0))
    app = App(cfg, robot, world, imu=None, floor_net=SimFloorNet(world))
    app.imu = None
    th = threading.Thread(target=app.run, kwargs={"duration": 12.0}, daemon=True)
    th.start()
    time.sleep(1.0)
    app.set_mode("pet")
    for _ in range(40):
        time.sleep(0.1)
        if app.ruhe:
            break
    assert app.ruhe and app.lade.schlaf and not app.pipeline_on and app.mode == "idle"
    akku["v"] = 95                                       # geladen
    for _ in range(40):
        time.sleep(0.1)
        if not app.ruhe and app.mode == "pet":
            break
    assert not app.ruhe and app.pipeline_on and app.mode == "pet" and not app.lade.schlaf
    app.stop()
    th.join(timeout=5)


def test_schnarchen_im_ruhemodus():
    """Nutzer 2026-11-29: im Ruhemodus leise schnarchen; beim Laden seit 2026-11-30 kein anderer Ton (Schmatzen raus)."""
    import types
    from xgonav.app import App
    toene = []
    app = types.SimpleNamespace(cfg=Config.neutral(), ruhe=False, lade=Ladewaechter(PetCfg()), _schnarch_t=None,
                                _rem_bis=-1e18, emotions=types.SimpleNamespace(express=lambda k, n, urgent=False: toene.append(n)))
    tick = lambda t: App._schnarch_tick(app, t)                       # noqa: E731
    c = app.cfg.pet
    for t in range(0, 100):
        tick(float(t))
    assert toene == []                                                 # wach: nichts
    app.ruhe = True
    for t in range(100, 400):
        tick(float(t))
    n = len(toene)
    assert set(toene) == {"schnarchen"} and 300 / (1.3 * c.schnarch_s) - 1 <= n <= 300 / (0.7 * c.schnarch_s) + 1
    app.lade.akku.laedt = True
    toene.clear()
    for t in range(400, 700):
        tick(float(t))
    assert set(toene) == {"schnarchen"}
    app.ruhe = False
    toene.clear()
    for t in range(700, 800):
        tick(float(t))
    assert toene == [] and app._schnarch_t is None


def test_rem_phase_im_ruhemodus():
    """Nutzer 2026-11-30: REM-Phase im Ruhemodus, geschlossene Augen hin und her (Ausdruck rem), leise murmeln;
    in der Phase kein Schnarchen."""
    import types
    from xgonav.app import App
    ereignisse = []
    emo = types.SimpleNamespace(play=lambda n: ereignisse.append((t_jetzt[0], "augen", n)),
                                express=lambda k, n, urgent=False: ereignisse.append((t_jetzt[0], k, n)))
    app = types.SimpleNamespace(cfg=Config.neutral(), ruhe=False, lade=Ladewaechter(PetCfg()), _schnarch_t=None,
                                _rem_ab=None, _rem_bis=-1e18, _rem_aug_t=-1e18, _rem_mur_t=-1e18,
                                emotions=emo, REM_AUGEN_S=App.REM_AUGEN_S, _traum=[])
    c = app.cfg.pet
    t_jetzt = [0.0]

    def lauf(von, bis):
        for t in range(von, bis):
            t_jetzt[0] = float(t)
            App._rem_tick(app, float(t))
            App._schnarch_tick(app, float(t))

    lauf(0, 1000)
    assert ereignisse == []                                            # wach: nichts
    app.ruhe = True
    lauf(1000, 1000 + 3600)
    rem = [t for t, k, n in ereignisse if n == "rem"]
    assert rem and rem[0] == 1000 + c.rem_ab_s                        # erste Phase nach rem_ab_s
    phasen = [rem[0]] + [b for a, b in zip(rem, rem[1:]) if b - a > c.rem_dauer_s]
    assert 3600 / (1.3 * c.rem_s) - 1 <= len(phasen) <= 3600 / (0.7 * c.rem_s) + 1
    for p in phasen:                                                   # lückenlos, nur innerhalb der Phase
        in_p = [t for t in rem if p <= t < p + c.rem_dauer_s]
        assert all(b - a == App.REM_AUGEN_S for a, b in zip(in_p, in_p[1:]))
        assert len(in_p) >= c.rem_dauer_s / App.REM_AUGEN_S - 1
        mur = [t for t, k, n in ereignisse if n == "murmeln" and p <= t < p + c.rem_dauer_s]
        assert 2 <= len(mur) <= c.rem_dauer_s / (0.7 * c.rem_murmel_s) + 1
        assert not [t for t, k, n in ereignisse if n == "schnarchen" and p <= t < p + c.rem_dauer_s]
    assert all(any(p <= t < p + c.rem_dauer_s for p in phasen) for t, k, n in ereignisse if n == "murmeln")
    assert any(n == "schnarchen" for t, k, n in ereignisse)            # außerhalb der Phasen weiter
    app.ruhe = False
    ereignisse.clear()
    lauf(4600, 6000)
    assert ereignisse == [] and app._rem_ab is None


def test_app_schlaf_befehl_weckt_nicht_beim_laden():
    """„schlaf“ führt über App._pet_ruhe in den Ruhemodus, aber wie ein Ruhemodus des Nutzers: Laden weckt nicht."""
    from xgonav.app import App
    from xgonav.pet import SCHLAF_GRUND
    from xgonav.robot import SimRobot
    from xgonav.sim import SimFloorNet, SimWorld
    cfg = Config.neutral()
    cfg.output.web_port = 0
    cfg.detector.enabled = False
    cfg.ruhe.tick_s = 0.2
    cfg.pet = dataclasses.replace(cfg.pet, akku_median_s=1.0)
    robot = SimRobot(cfg.robot)
    akku = {"v": 60}
    robot.akku_fn = lambda: akku["v"]
    world = SimWorld(cfg.camera, robot, None, start=(1.0, 1.5, 0.0))
    app = App(cfg, robot, world, imu=None, floor_net=SimFloorNet(world))
    app.imu = None
    th = threading.Thread(target=app.run, kwargs={"duration": 8.0}, daemon=True)
    th.start()
    time.sleep(1.0)
    app.set_mode("pet")
    time.sleep(0.5)
    app.behavior.want_ruhe = SCHLAF_GRUND
    for _ in range(40):
        time.sleep(0.1)
        if app.ruhe:
            break
    assert app.ruhe and not app.lade.schlaf and app.mode == "idle"
    akku["v"] = 95
    time.sleep(3.0)
    assert app.ruhe and app.mode == "idle"
    app.stop()
    th.join(timeout=5)


def test_traumblase_in_der_rem_phase():
    """Traum: In der REM-Phase erscheint ab und zu eine Gedankenblase mit etwas vom Tag; ohne Erlebtes keine."""
    import types
    from xgonav.app import App, TRAUM_ZU
    assert TRAUM_ZU[("emotion", "like")] == "herz"
    for traum, erwartet in (([], False), (["herz"], True)):
        ereignisse = []
        emo = types.SimpleNamespace(play=lambda n: ereignisse.append(("augen", n)),
                                    express=lambda k, n, urgent=False: ereignisse.append((k, n)))
        app = types.SimpleNamespace(cfg=Config.neutral(), ruhe=True, _rem_ab=None, _rem_bis=-1e18, _rem_aug_t=-1e18,
                                    _rem_mur_t=-1e18, emotions=emo, REM_AUGEN_S=App.REM_AUGEN_S, _traum=traum)
        for t in range(0, 7200):
            App._rem_tick(app, float(t))
        blasen = [n for k, n in ereignisse if k == "symbol"]
        assert bool(blasen) == erwartet
        assert all(n == "herz 5.0 blase" for n in blasen)
        if erwartet:                                                   # nur zusammen mit den REM-Augen, nicht jedes Mal
            rem = [i for i, e in enumerate(ereignisse) if e == ("augen", "rem")]
            assert all(ereignisse[i - 1] == ("augen", "rem") for i, e in enumerate(ereignisse) if e[0] == "symbol")
            assert len(blasen) < len(rem)


def test_auto_ruhe_liegt_ohne_verbindung():
    """Nutzer 2026-12-05: liegt er 5 min und hat so lange keine Verbindung, Ruhemodus (wie „schlaf“, Laden weckt nie)."""
    import types
    from xgonav.app import App, OHNE_VERBINDUNG
    gruende = []
    app = types.SimpleNamespace(cfg=Config.neutral(), ruhe=False, wlan=None, verbunden_t=0.0, _liegt_seit=None,
                                robot=types.SimpleNamespace(state=types.SimpleNamespace(balancing=True)),
                                _pet_ruhe=gruende.append)
    tick = lambda t: App._auto_ruhe_tick(app, t)                      # noqa: E731
    assert app.cfg.ruhe.auto_s == 300.0
    for t in range(0, 1000, 10):                                       # balanciert: nie
        tick(float(t))
    assert gruende == []
    app.robot.state.balancing = False                                  # liegt ab 1000 s
    tick(1000.0)
    tick(1290.0)
    assert gruende == []
    app.verbunden_t = 1200.0                                           # Browser fragt bei 1200 s
    tick(1310.0)
    tick(1499.0)
    assert gruende == []
    tick(1500.0)                                                       # 5 min nach der letzten Anfrage
    assert gruende == [OHNE_VERBINDUNG]
    app.cfg.ruhe.auto_s = 0.0                                          # aus
    gruende.clear()
    app._liegt_seit = None
    tick(5000.0)
    tick(9000.0)
    assert gruende == []
