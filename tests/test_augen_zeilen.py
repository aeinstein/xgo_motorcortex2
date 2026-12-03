"""xgonav/augen.py: Zeilen an den Augengenerator im Display-Daemon (nur Geändertes) und Emotions über ihn.
Statt des FIFO eine gewöhnliche Datei (läuft auch am Windows-PC)."""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from xgonav.augen import Augen  # noqa: E402
from xgonav.config import EmotionCfg  # noqa: E402
from xgonav.emotion import Emotions  # noqa: E402


def _zeilen(pfad, ab=0):
    with open(pfad, encoding="ascii") as f:
        return f.read().splitlines()[ab:]


def test_leben_sendet_nur_geaendertes(tmp_path):
    f = tmp_path / "augen"
    f.write_text("")
    a = Augen(str(f))
    assert a.ok
    assert a.leben(0.0, 0.0, 0.0, 0.0, 15.0, None)
    assert _zeilen(f) == ["an", "farbe tuerkis 0.4", "rate 15.0", "lid 0.000", "nah 0.00", "blick 0.000 0.000"]
    n = len(_zeilen(f))
    a.leben(0.01, 0.0, 0.01, 0.01, 15.0, None)               # unter den Schwellen
    assert _zeilen(f, n) == []
    a.leben(0.3, -0.2, 0.5, 0.4, 6.0, "rot")
    assert _zeilen(f, n) == ["farbe rot 0.4", "rate 6.0", "lid 0.500", "nah 0.40", "blick 0.300 -0.200"]
    n = len(_zeilen(f))
    a.aus()
    assert _zeilen(f, n) == ["aus", "farbe tuerkis"]
    n = len(_zeilen(f))
    a.aus()
    assert _zeilen(f, n) == []
    a.leben(0.3, -0.2, 0.5, 0.4, 6.0, None)
    assert _zeilen(f, n)[0] == "an"


def test_aus_nach_neustart_farbe_standard(tmp_path):
    """Nach einem Neustart weiß xgonav nicht, welche Farbe der Daemon hat (vorher z. B. rot): aus() schickt Türkis."""
    f = tmp_path / "augen"
    f.write_text("")
    a = Augen(str(f))
    a.aus()
    assert _zeilen(f) == ["aus", "farbe tuerkis"]
    n = len(_zeilen(f))
    a.aus()
    assert _zeilen(f, n) == []


def test_ausdruck_mit_farbe(tmp_path):
    f = tmp_path / "augen"
    f.write_text("")
    a = Augen(str(f))
    assert a.ausdruck("like", "rosa")
    assert a.ausdruck("cute")
    assert _zeilen(f) == ["farbe rosa 0.2", "ausdruck like", "farbe tuerkis 0.2", "ausdruck cute"]


def test_ohne_daemon_nicht_verfuegbar(tmp_path):
    a = Augen(str(tmp_path / "fehlt"))
    assert not a.ok
    assert not a.leben(0, 0, 0, 0, 15, None)
    assert not a.ausdruck("cute")


class _Generator:
    def __init__(self, ok=True):
        self.ok_, self.calls = ok, []

    def ausdruck(self, name, farbe=None):
        self.calls.append((name, farbe))
        return self.ok_


def test_emotions_nur_ueber_generator(tmp_path):
    g = _Generator()
    cfg = EmotionCfg(sound=False)
    e = Emotions(cfg, str(tmp_path / "lcd0"), augen=g)
    assert e.enabled
    e.farbe = "gelb"
    e.play("cute")
    assert g.calls == [("cute", "gelb")]
    g.ok_ = False
    e.play("like")                                             # Daemon weg: nichts, kein Rückfallweg
    assert g.calls[-1] == ("like", "gelb")
    e2 = Emotions(cfg, str(tmp_path / "lcd0"))
    assert not e2.enabled                                      # ohne Generator: aus
    e2.play("cute")                                            # tut nichts


def test_groesse_und_ereignisse(tmp_path):
    """gross nur, wenn sie einmal von 1 abwich; Symbol/Trägheit/Silbentakt als einzelne Zeilen über Emotions."""
    f = tmp_path / "augen"
    f.write_text("")
    a = Augen(str(f))
    assert a.ok
    a.leben(0.0, 0.0, 0.0, 0.0, 15.0, None, 1.0)
    assert not [z for z in _zeilen(f) if z.startswith("gross")]
    n = len(_zeilen(f))
    a.leben(0.0, 0.0, 0.0, 0.0, 15.0, "3c8cff", 1.12)
    assert _zeilen(f, n) == ["farbe 3c8cff 0.4", "gross 1.12"]
    n = len(_zeilen(f))
    a.leben(0.0, 0.0, 0.0, 0.0, 15.0, "3c8cff", 1.13)          # unter der Schwelle
    a.leben(0.0, 0.0, 0.0, 0.0, 15.0, "3c8cff", 1.0)
    assert _zeilen(f, n) == ["gross 1.00"]
    n = len(_zeilen(f))
    e = Emotions(EmotionCfg(sound=False), str(tmp_path / "lcd0"), augen=a)
    e.express("symbol", "frage 1.8")
    e.express("traeg", "0.50 -1.00", True)
    e.express("sprich", "1.2 5")
    e.express("blinzeln", "")
    assert _zeilen(f, n) == ["symbol frage 1.8", "traeg 0.50 -1.00", "sprich 1.2 5", "blinzeln"]
    e2 = Emotions(EmotionCfg(sound=False), str(tmp_path / "lcd0"))
    e2.express("symbol", "frage 1.8")                          # ohne Generator: nichts


def test_daemon_neustart_sendet_alles_neu(tmp_path):
    """Der Daemon schreibt beim Start <fifo>.namen: ändert sich die Marke, kennt er nichts mehr (2026-12-03: nach
    dem Tausch des Daemons blieben die Augen aus, xgonav schickte nur Änderungen)."""
    f = tmp_path / "augen"
    f.write_text("")
    namen = tmp_path / "augen.namen"
    namen.write_text("neutral\n")
    a = Augen(str(f))
    assert a.ok
    a.leben(0.0, 0.0, 0.0, 0.0, 15.0, None)
    n = len(_zeilen(f))
    a._next_marke = 0.0
    a.leben(0.0, 0.0, 0.0, 0.0, 15.0, None)                  # Marke gleich: nichts
    assert _zeilen(f, n) == []
    st = os.stat(namen)
    os.utime(namen, ns=(st.st_atime_ns, st.st_mtime_ns + 5_000_000_000))
    a._next_marke = 0.0
    a.leben(0.0, 0.0, 0.0, 0.0, 15.0, None)
    assert _zeilen(f, n)[0] == "an" and len(_zeilen(f, n)) == 6


def test_akku_symbol_nur_bei_aenderung(tmp_path):
    f = tmp_path / "augen"
    f.write_text("")
    (tmp_path / "augen.namen").write_text("neutral" + chr(10))
    a = Augen(str(f))
    for z in ("aus", "an", "an", "puls", "puls", "aus"):
        a.akku(z)
    assert _zeilen(f) == ["akku an", "akku puls", "akku aus"]


def test_brille_nur_bei_aenderung(tmp_path):
    f = tmp_path / "augen"
    f.write_text("")
    namen = tmp_path / "augen.namen"
    namen.write_text("neutral\n")
    a = Augen(str(f))
    assert a.ok
    a.brille(False)
    a.brille(False)
    a.brille(True)
    a.brille(True)
    assert _zeilen(f) == ["brille aus", "brille an"]
    st = os.stat(namen)                                       # Daemon neu gestartet: Brille wieder auf
    os.utime(namen, ns=(st.st_atime_ns, st.st_mtime_ns + 5_000_000_000))
    a._next_marke = 0.0
    a.brille(True)
    assert _zeilen(f, 2) == ["brille an"]
