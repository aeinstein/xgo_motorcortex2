"""Augengenerator des Display-Daemons (st7789/project/riderpi/src/augen*.c) gegen tools/eyes.py.

Prüft: Ausdrücke (Parameter wie die Python-Funktionen), Raster (Abdeckung deckungsgleich mit render(), nicht
bitgleich: Kantenglättung über Abstand statt 4-fach Überabtasten), autonome Ebene (Lidschlag, Sakkade, Lid,
Vergenz, Befehle). Braucht libxgoaugen.so (XGONAV_AUGENLIB) oder gcc; am Windows-PC übersprungen.
"""
import ctypes
import math
import os
import sys

import numpy as np
import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "tools"))

import augenlib  # noqa: E402
import eyes  # noqa: E402

LIB = augenlib.laden()
pytestmark = pytest.mark.skipif(LIB is None, reason="libxgoaugen.so fehlt und kein gcc")


def _zeiten(T, n):
    return [T * i / (n - 1) for i in range(n)]


def test_abi_und_namen():
    assert LIB.augen_abi() == augenlib.ABI
    namen = [LIB.augen_ausdruck_name(i).decode() for i in range(LIB.augen_ausdruck_n())]
    assert namen == list(eyes.EMOTIONS)
    for i, n in enumerate(namen):
        assert LIB.augen_ausdruck_dauer(i) == pytest.approx(eyes.EMOTIONS[n][1])
    assert LIB.augen_ausdruck_index(b"gibtsnicht") == -1


@pytest.mark.parametrize("name", list(eyes.EMOTIONS))
def test_ausdruck_parameter_wie_eyes(name):
    """Jeder Ausdruck liefert dieselben Parameter wie die Python-Funktion (float statt double)."""
    fn, T = eyes.EMOTIONS[name]
    for t in _zeiten(T, 41):
        gl, pl, pr = fn(t, T)
        b = augenlib.ausdruck(LIB, name, t)
        for k in ("tilt", "gx", "gy"):
            assert getattr(b, k) == pytest.approx(gl.get(k, 0.0), abs=2e-3), (name, t, k)
        for seite, p in (("l", pl), ("r", pr)):
            a = getattr(b, seite)
            for f in augenlib.FELDER:
                assert getattr(a, f) == pytest.approx(float(p[f]), rel=1e-3, abs=2e-3), (name, t, seite, f)
            assert augenlib.ART_NAME[a.kind] == p["kind"], (name, t, seite)


@pytest.mark.parametrize("name", list(eyes.EMOTIONS))
def test_raster_deckungsgleich(name):
    """Abdeckung aus denselben Parametern wie tools/eyes.py render(): je Bild im Mittel < 0,5 %, summiert < 8 %
    der Augenfläche (ein geschlossenes Auge ist nur 7 px hoch, dort zählen die halb bedeckten Randzeilen viel),
    Fläche um höchstens 3 % verschieden. Gemessen 2026-11-28 (kimmy): im Mittel höchstens 0,13 %, summiert höchstens
    2 %, Fläche höchstens 2 %."""
    fn, T = eyes.EMOTIONS[name]
    schlecht = []
    for t in _zeiten(T, 7):
        frame = fn(t, T)
        py = eyes.render(frame)
        c = augenlib.raster(LIB, augenlib.aus_python(frame))
        d = np.abs(py - c)
        flaeche = max(1.0, float(py.sum()))
        rel, bias = float(d.sum()) / flaeche, float((py - c).sum()) / flaeche
        if d.mean() > 0.005 or rel > 0.08 or abs(bias) > 0.03:
            schlecht.append((round(t, 2), round(float(d.mean()), 4), round(rel, 3), round(bias, 3)))
    assert not schlecht, f"{name}: (t, mittlere Abweichung, summiert, Flächenfehler) {schlecht}"


def test_raster_nur_im_rechteck():
    """augen_raster schreibt nur im zurückgegebenen Rechteck; draußen ist auch Python leer."""
    b = augenlib.ausdruck(LIB, "grievance", 2.0)          # mit Träne
    a = np.full((240, 320), 7, np.uint8)
    r = LIB.augen_raster(ctypes.byref(b), a.ctypes.data_as(ctypes.POINTER(ctypes.c_uint8)))
    innen = np.zeros_like(a, bool)
    innen[r.y0:r.y1 + 1, r.x0:r.x1 + 1] = True
    assert (a[~innen] == 7).all()
    fn, T = eyes.EMOTIONS["grievance"]
    assert eyes.render(fn(2.0, T))[~innen].max() < 0.02


def test_lut_wie_eyes():
    lut = (ctypes.c_uint16 * 256)()
    LIB.augen_lut(0, 225, 210, lut)
    alpha = np.linspace(0, 1, 256, dtype=np.float32).reshape(16, 16)
    erwartet = np.frombuffer(eyes.to_rgb565(eyes.to_bgr(alpha, (0, 225, 210))), np.uint16)
    assert np.abs(np.array(lut[:], np.int32) - erwartet.astype(np.int32)).max() <= 0x0821   # je Kanal ±1 Stufe


# ---------------------------------------------------------------- autonome Ebene

class Leben:
    def __init__(self, seed=1):
        self.p = LIB.leben_neu(seed)
        self.t = 0.0

    def __del__(self):
        LIB.leben_frei(self.p)

    def befehl(self, zeile):
        return LIB.leben_befehl(self.p, zeile.encode(), self.t)

    def bild(self, dt=0.04):
        self.t += dt
        b = augenlib.Bild()
        art = LIB.leben_bild(self.p, self.t, ctypes.byref(b))
        return art, b


def test_aus_zeichnet_nichts_und_ausdruck_wie_vorgerendert():
    le = Leben()
    assert le.bild()[0] == 0
    assert le.befehl("ausdruck cute")
    t0 = le.t
    T = eyes.EMOTIONS["cute"][1]
    letztes = None
    while True:
        art, b = le.bild()
        if art == 0:
            break
        letztes = (le.t, b)
        ref = augenlib.ausdruck(LIB, "cute", min(le.t - t0, T))
        assert b.l.w == pytest.approx(ref.l.w) and b.tilt == pytest.approx(ref.tilt)
    tl, b = letztes
    assert tl - t0 >= T                                        # letztes Bild genau am Ende
    ende = augenlib.ausdruck(LIB, "cute", T)
    assert b.l.dy == pytest.approx(ende.l.dy) and b.l.mix == pytest.approx(ende.l.mix)


def test_befehle():
    le = Leben()
    for z in ("an", "aus", "blick 0.5 -0.2", "nah 0.4", "lid 0.3", "lid 0.3 2", "farbe rot", "farbe #102030 1",
              "rate 20", "blinzeln", "atmen 0", "ausdruck like", "ausdruck like 0.5", "abbrechen",
              "gross 1.2", "traeg 0.5 -0.3", "symbol frage", "symbol zzz 4", "symbol herz 3 blase", "symbol aus",
              "sprich 1.2", "sprich 1.2 6"):
        assert le.befehl(z), z
    for z in ("", "quatsch", "ausdruck gibtsnicht", "blick a b", "farbe 12345", "lid", "blick 1",
              "symbol", "symbol gibtsnicht", "symbol frage x", "gross", "traeg 1", "sprich", "sprich 0"):
        assert not le.befehl(z), z


def test_farbe_blendet_ueber():
    le = Leben()
    rgb = (ctypes.c_uint8 * 3)()
    LIB.leben_farbe(le.p, 0.0, rgb)
    assert tuple(rgb) == (0, 225, 210)
    le.befehl("farbe rot 1")
    LIB.leben_farbe(le.p, 0.5, rgb)
    assert 100 < rgb[0] < 160
    LIB.leben_farbe(le.p, 1.5, rgb)
    assert tuple(rgb) == tuple(eyes.PALETTE["rot"])


def test_lidschlag_rate():
    le = Leben(seed=7)
    le.befehl("an")
    le.befehl("rate 15")
    n, zu = 0, False
    for _ in range(int(600 / 0.04)):
        _, b = le.bild()
        jetzt_zu = b.l.blink > 0.6
        n += jetzt_zu and not zu
        zu = jetzt_zu
    assert 11 <= n / 10 <= 21               # 15/min + 10 % Doppelblinzler, über 10 min (gemessen 14–17)


def test_ohne_rate_kein_lidschlag_und_lid_folgt():
    le = Leben()
    le.befehl("an")
    le.befehl("rate 0")
    le.befehl("lid 0.5")
    werte = [le.bild()[1].l.blink for _ in range(50)]           # 2 s
    assert werte[-1] == pytest.approx(0.5, abs=0.01)
    assert max(werte) <= 0.5 + 1e-3


def test_sakkade_springt_kleines_folgt():
    le = Leben()
    le.befehl("an")
    le.befehl("rate 0")
    le.bild()
    le.befehl("blick 0.8 0")
    _, b = le.bild(0.04)
    _, b = le.bild(0.04)                                       # 80 ms: Sprung (≤ 62 ms) ist durch
    assert b.l.dx == pytest.approx(34 * 0.8, abs=2.0)
    le.befehl("blick 0.85 0")                                  # kleine Änderung: weich
    _, b = le.bild(0.04)
    assert 34 * 0.8 - 2 < b.l.dx < 34 * 0.85 + 0.5
    for _ in range(20):
        _, b = le.bild(0.04)
    assert b.l.dx == pytest.approx(34 * 0.85, abs=2.0)
    assert b.l.w < b.r.w                                       # Auge in Blickrichtung (rechts) breiter


def test_vergenz():
    le = Leben()
    le.befehl("an")
    le.befehl("rate 0")
    le.befehl("nah 0.3")
    for _ in range(40):
        _, b = le.bild()
    assert b.l.dx - b.r.dx == pytest.approx(2 * 9 * (0.3 / 0.45), abs=1.5)


def test_aus_setzt_blick_zurueck():
    """Am Rider 2026-11-28: Nach einem Test mit Blick nach links standen alle folgenden Ausdrücke links."""
    le = Leben()
    le.befehl("an")
    le.befehl("rate 0")
    le.befehl("blick -0.5 0.2")
    le.befehl("nah 0.3")
    le.befehl("lid 0.5")
    for _ in range(30):
        le.bild()
    le.befehl("aus")
    le.befehl("an")
    _, b = le.bild()
    assert abs(b.l.dx) < 1.5 and abs(b.r.dx) < 1.5 and abs(b.l.dy) < 1.5 and b.l.blink == pytest.approx(0.0)


def test_steht_ohne_atmen():
    """Ohne Atmen und ohne Bewegung meldet leben_bild 3 (steht): der Daemon zeichnet erst beim nächsten Ereignis."""
    le = Leben()
    le.befehl("an")
    le.befehl("rate 0")
    le.befehl("atmen 0")
    arten = [le.bild()[0] for _ in range(100)]
    assert arten[-1] == 3 and arten.count(3) > 50
    le.befehl("atmen 1")
    assert le.bild()[0] in (1, 2)


def test_ausdruck_ueber_lebenden_augen():
    le = Leben()
    le.befehl("an")
    le.befehl("rate 0")
    le.befehl("blick -0.5 0")
    for _ in range(10):
        le.bild()
    le.befehl("ausdruck like")
    t0 = le.t
    T = eyes.EMOTIONS["like"][1]
    while le.t - t0 < T / 2:
        art, b = le.bild()
    assert art == 1 and augenlib.ART_NAME[b.l.kind] == "heart"
    ref = augenlib.ausdruck(LIB, "like", le.t - t0)
    assert b.l.dx == pytest.approx(ref.l.dx - 34 * 0.5, abs=2.5)   # Blick bleibt dazu
    while LIB.leben_ausdruck_laeuft(le.p, le.t):
        art, b = le.bild()
    art, b = le.bild()
    assert art in (1, 2) and b.l.mix == pytest.approx(0.0)


def _ruhig():
    le = Leben()
    for z in ("an", "rate 0", "atmen 0"):
        le.befehl(z)
    for _ in range(100):
        art, b = le.bild()
    assert art == 3
    return le, b


def test_symbol_namen_und_raster():
    namen = [LIB.augen_symbol_name(i).decode() for i in range(1, LIB.augen_symbol_n() + 1)]
    assert namen == ["frage", "ruf", "zzz", "note", "tropfen", "akku", "herz"]
    assert LIB.augen_symbol_index(b"gibtsnicht") == 0
    b = augenlib.Bild()
    LIB.bild_neutral(ctypes.byref(b))
    ohne = augenlib.raster(LIB, b)
    flaechen = []
    for i, name in enumerate(namen, 1):
        assert LIB.augen_symbol_index(name.encode()) == i
        b.sym, b.sym_x, b.sym_y, b.sym_sc, b.sym_a, b.sym_blase = i, 276.0, 44.0, 1.0, 1.0, 0.0
        a = np.zeros((augenlib.H, augenlib.W), np.uint8)
        r = LIB.augen_raster(ctypes.byref(b), a.ctypes.data_as(ctypes.POINTER(ctypes.c_uint8)))
        mit = a.astype(np.float32) / 255.0
        d = mit - ohne
        assert d.min() >= -1e-6                                 # nur dazu, die Augen bleiben
        ys, xs = np.nonzero(d > 0.5)
        assert 60 < len(xs) < 1500, name                        # ein kleines, gefülltes Zeichen
        assert xs.min() >= 276 - 46 and xs.max() <= 319 and ys.min() >= 0 and ys.max() <= 44 + 46, name
        assert r.x1 >= xs.max() and r.y0 <= ys.min(), name      # Begrenzung schließt das Symbol ein
        flaechen.append(len(xs))
        b.sym_blase = 1.0
        blase = augenlib.raster(LIB, b)
        assert (blase - mit).sum() > 150, name                  # Ring und Bläschen kommen dazu
        b.sym_a = 0.5
        halb = augenlib.raster(LIB, b)
        assert halb[ys, xs].max() <= 0.52
    assert len(set(flaechen)) == len(flaechen)                  # verschiedene Formen


def test_symbol_kommt_und_geht():
    le, b = _ruhig()
    assert b.sym == 0
    le.befehl("symbol frage 1.0")
    art, b = le.bild()
    assert art == 1 and b.sym == LIB.augen_symbol_index(b"frage") and 0 < b.sym_a < 1
    for _ in range(8):
        art, b = le.bild()                                      # 0,36 s: steht
    assert art == 3 and b.sym_a == pytest.approx(1.0) and b.sym_sc == pytest.approx(1.25)
    assert LIB.leben_naechstes(le.p, le.t) == pytest.approx(le.t - 0.36 + 1.0 - 0.25, abs=0.05)
    for _ in range(13):
        art, b = le.bild()                                      # 0,88 s: blendet aus
    assert art == 1 and 0 < b.sym_a < 1
    for _ in range(6):
        art, b = le.bild()
    assert b.sym == 0 and art == 3
    le.befehl("symbol zzz 5")                                   # zzz wandert: bleibt in Bewegung
    for _ in range(25):
        art, b = le.bild()
    assert art == 1 and b.sym_y < 44.0
    le.befehl("symbol aus")
    le.bild()
    assert le.bild()[1].sym == 0


def test_symbol_ueber_ausdruck_ohne_lebende_augen():
    """Traumblase über den REM-Augen im Ruhemodus (lebende Augen aus)."""
    le = Leben()
    le.befehl("symbol herz 3 blase")
    assert le.bild()[0] == 0                                    # ohne Ausdruck weiter nichts
    le.befehl("ausdruck rem")
    le.befehl("symbol herz 3 blase")
    for _ in range(10):
        art, b = le.bild()
    assert art == 1 and b.sym == LIB.augen_symbol_index(b"herz") and b.sym_blase == 1.0


def test_gross_folgt():
    le, b = _ruhig()
    assert b.l.sc == pytest.approx(1.0)
    le.befehl("gross 1.25")
    art, b1 = le.bild()
    assert art == 1 and 1.0 < b1.l.sc < 1.25
    for _ in range(40):
        art, b = le.bild()
    assert b.l.sc == pytest.approx(1.25, abs=0.005) and b.r.sc == b.l.sc and art == 3
    le.befehl("gross 5")
    for _ in range(40):
        _, b = le.bild()
    assert b.l.sc == pytest.approx(1.3, abs=0.005)              # begrenzt


def test_traeg_schwingt_aus():
    le, b0 = _ruhig()
    le.befehl("traeg 1 0")
    xs = [le.bild()[1].l.dx - b0.l.dx for _ in range(60)]       # 2,4 s
    assert 5.0 < max(xs) < 14.0                                 # schlägt in Stoßrichtung aus
    assert min(xs) < -0.5                                       # und schwingt zurück über die Mitte
    assert abs(xs[-1]) < 1.6                                    # ausgeschwungen (Rest: Mikrosakkaden)
    assert 3 in [le.bild()[0] for _ in range(10)]               # danach steht das Bild wieder
    le.befehl("traeg 0 -1")
    ys = [le.bild()[1].l.dy - b0.l.dy for _ in range(10)]
    assert min(ys) < -5.0
    art, b = le.bild(0.2)                                       # großer Zeitschritt: bleibt stabil
    assert abs(b.l.dy - b0.l.dy) < 14.0


def test_sprich_pulsiert():
    le, b0 = _ruhig()
    le.befehl("sprich 1.0 5")
    hs = []
    for _ in range(24):
        art, b = le.bild()
        assert art == 1
        hs.append(b.l.h)
    assert min(hs) < 96.0 * 0.95 and max(hs) == pytest.approx(96.0, abs=0.5)
    wechsel = sum(1 for a, c in zip(hs, hs[1:]) if (a < 95.0) != (c < 95.0))
    assert 6 <= wechsel <= 12                                   # ~5 Silben in 1 s
    for _ in range(3):
        art, b = le.bild()
    assert b.l.h == pytest.approx(96.0) and art == 3


def test_schielen_ganz_nah():
    le = Leben()
    for z in ("an", "rate 0", "nah 0.15"):
        le.befehl(z)
    for _ in range(40):
        _, b = le.bild()
    voll = 2 * 9 * 1.0                                          # Vergenz allein bei 0,15 m
    assert b.l.dx - b.r.dx == pytest.approx(voll * (1 + 0.8 * (0.10 / 0.15)), abs=1.5)


def test_kosten_bericht(capsys):
    """Nur Bericht: Rasterzeit je Bild am Rechner, der den Test laufen lässt."""
    import time
    lut = (ctypes.c_uint16 * 256)()
    LIB.augen_lut(0, 225, 210, lut)
    bild = np.zeros(320 * 240, np.uint16)
    zeiger = bild.ctypes.data_as(ctypes.POINTER(ctypes.c_uint16))
    for name, t in (("aufwachen", 4.4), ("like", 1.4), ("vertigo", 1.2), ("grievance", 1.5)):
        b = augenlib.ausdruck(LIB, name, t)
        t0 = time.perf_counter()
        for _ in range(50):
            r = LIB.augen_raster565(ctypes.byref(b), lut, zeiger)
        us = (time.perf_counter() - t0) / 50 * 1e6
        with capsys.disabled():
            print(f"\n  {name:10s} {us:7.0f} µs  {(r.x1 - r.x0 + 1) * (r.y1 - r.y0 + 1)} px")
    assert math.isfinite(us)


def _brille_bild(brille=1.0, y=0.0, glanz=-1.0):
    b = augenlib.Bild()
    LIB.bild_neutral(ctypes.byref(b))
    b.brille, b.brille_y, b.brille_glanz = brille, y, glanz
    return b


def test_brille_raster():
    """Sonnenbrille: zwei gefüllte Gläser mit Steg, die Augen dahinter sind weg, auch groß und zur Seite geschaut."""
    b = _brille_bild()
    a = np.zeros((augenlib.H, augenlib.W), np.uint8)
    r = LIB.augen_raster(ctypes.byref(b), a.ctypes.data_as(ctypes.POINTER(ctypes.c_uint8)))
    voll = a > 127
    ys, xs = np.nonzero(voll)
    assert (r.x0, r.x1) == (17, 303) and r.y0 <= ys.min() and r.y1 >= ys.max()
    assert xs.min() < 30 and xs.max() > 290 and 70 <= ys.min() <= 74 and 154 <= ys.max() <= 158
    assert voll[116, 50:150].all() and voll[116, 170:270].all()         # Gläser gefüllt
    assert not voll[116, 154:166].any() and voll[93, 152:168].all()     # Lücke, darüber der Steg
    assert (voll ^ voll[:, ::-1]).sum() < 100                           # ohne Glanz spiegelgleich (bis auf den Abtastversatz)
    assert 15000 < voll.sum() < 19000
    for dx, sc in ((34.0, 1.3), (-34.0, 1.3)):                          # Augen dahinter egal
        c = _brille_bild()
        c.l.dx = c.r.dx = dx
        c.l.sc = c.r.sc = sc
        c.l.dy = c.r.dy = 22.0
        assert np.array_equal(augenlib.raster(LIB, c) > 0.5, voll)
    halb = augenlib.raster(LIB, _brille_bild(0.5, -85.0))               # beim Aufsetzen: Augen halb, Brille höher
    assert halb[150, 98] == pytest.approx(0.5, abs=0.01) and halb[116 - 85, 98] == 1.0
    g = augenlib.raster(LIB, _brille_bild(glanz=0.5)) > 0.5             # Glanzstreifen: ausgespart, nur im Glas
    weg = voll & ~g
    assert 500 < weg.sum() < 3500 and not (g & ~voll).any()
    assert not weg[:, 152:168].any()
    ohne = _brille_bild(0.0)
    ohne.brille_y, ohne.brille_glanz = -50.0, 0.5                       # ohne Brille: die Augen wie immer
    neutral = augenlib.Bild()
    LIB.bild_neutral(ctypes.byref(neutral))
    assert np.array_equal(augenlib.raster(LIB, ohne), augenlib.raster(LIB, neutral))


def test_akku_symbol_dauernd_und_pulsierend():
    """akku an: Akku-Symbol steht, bis akku aus; ein Ereignis-Symbol hat Vorrang, danach steht es wieder; puls:
    Deckung pulsiert, der Daemon zeichnet weiter."""
    akku, herz = LIB.augen_symbol_index(b"akku"), LIB.augen_symbol_index(b"herz")
    le = Leben()
    le.befehl("an")
    assert le.befehl("akku an") and not le.befehl("akku vielleicht")
    for _ in range(10):
        art, b = le.bild()
    assert b.sym == akku and b.sym_a == pytest.approx(1.0)
    for _ in range(100):                                                # 4 s später steht es noch
        art, b = le.bild()
    assert b.sym == akku and b.sym_a == pytest.approx(1.0)
    le.befehl("symbol herz 0.5")
    assert le.bild()[1].sym == herz
    for _ in range(20):
        art, b = le.bild()
    assert b.sym == akku and b.sym_a == pytest.approx(1.0)              # Herz vorbei: Akku wieder da
    le.befehl("akku puls")
    werte = [le.bild() for _ in range(60)]
    a = [b.sym_a for _, b in werte]
    assert all(art == 1 for art, _ in werte) and all(b.sym == akku for _, b in werte)
    assert min(a) < 0.35 and max(a) > 0.95
    le.befehl("akku aus")
    assert le.bild()[1].sym == 0
    le.befehl("akku an")                                                # ohne lebende Augen: nach "akku aus" + "aus"
    le.bild()                                                          # bliebe das letzte Bild mit Symbol stehen
    le.befehl("akku aus")
    le.befehl("aus")
    art, b = le.bild()
    assert art == 1 and b.sym == 0                                     # einmal ohne Symbol zeichnen
    assert le.bild()[0] == 0                                           # danach wieder Ruhe


def test_brille_kommt_bleibt_und_geht():
    le = Leben()
    assert le.bild()[0] == 0
    assert le.befehl("brille an") and not le.befehl("brille vielleicht")
    art, b = le.bild()
    assert art == 1 and 0 < b.brille < 1 and b.brille_y < -100          # gleitet von oben herein
    for _ in range(10):
        art, b = le.bild()                                              # 0,44 s: sitzt, wippt nach
    assert art == 1 and b.brille == pytest.approx(1.0) and abs(b.brille_y) < 6
    for _ in range(12):
        art, b = le.bild()                                              # 0,92 s: steht
    assert art == 3 and b.brille_y == 0.0 and b.brille_glanz == pytest.approx(0.35)
    assert LIB.leben_naechstes(le.p, le.t) == pytest.approx(1.2 + 0.04, abs=0.01)   # erster Durchlauf
    glanz = []
    for _ in range(25):
        art, b = le.bild()
        if art == 1:
            glanz.append(b.brille_glanz)
    assert 13 <= len(glanz) <= 16 and max(glanz) > 0.9 and min(glanz) < 0.1     # einmal herum
    assert art == 3 and b.brille_glanz == pytest.approx(0.35)
    n = LIB.leben_naechstes(le.p, le.t)
    assert 5.0 < n - le.t < 10.5                                        # bis zum nächsten Glanz schläft der Daemon
    le.befehl("aus")                                                    # "aus" nimmt sie nicht ab
    assert le.bild()[0] == 3
    le.befehl("ausdruck like")                                          # Ausdruck läuft dahinter
    art, b = le.bild()
    assert art == 1 and b.brille == pytest.approx(1.0) and augenlib.ART_NAME[b.l.kind] == "heart"
    le.befehl("abbrechen")
    le.befehl("brille aus")
    art, b = le.bild()
    assert art == 1 and 0 < b.brille < 1 and b.brille_y < 0
    for _ in range(8):
        art, b = le.bild()
    assert b.brille == 0.0
    assert le.bild()[0] == 0                                            # wieder nichts zu zeichnen


def test_brille_ueber_lebenden_augen():
    le, b = _ruhig()
    le.befehl("brille an")
    for _ in range(25):
        art, b = le.bild()
    assert art == 3 and b.brille == pytest.approx(1.0)
    le.befehl("brille aus")
    for _ in range(10):
        art, b = le.bild()
    assert art == 3 and b.brille == 0.0 and b.l.w == pytest.approx(78.0, abs=0.5)
