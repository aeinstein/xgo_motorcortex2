"""Linsen-Testmuster für den Stiftplotter (tools/linsenmuster.py)."""
import os
import re
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "tools"))

import linsenmuster as L  # noqa: E402


def test_muster_im_blatt_und_auf_dem_gitter():
    for fmt, rahmen in (("A0", (550.0, 400.0)), ("A1", (400.0, 250.0))):
        z, g = L.muster(fmt, datum="2026-12-02")
        assert (g["gx"], g["gy"]) == rahmen
        W, H = L.FORMATE[fmt]
        for p in z:
            for x, y in p:
                assert abs(x) <= W / 2 - 15.0 + 1e-6 and abs(y) <= H / 2 - 15.0 + 1e-6
        stufen = set()
        for senkrecht, p, a, b, stufe in L.rasterlinien(g):
            assert p % L.FEIN == 0 and a < b
            assert stufe == 0 or (a % L.FEIN == 0 and b % L.FEIN == 0)      # Achsen: um die Mitte unterbrochen
            stufen.add(stufe)
            if stufe == 1:                                # 12,5 mm nur in den Ecken
                j = 0 if senkrecht else 1
                assert abs(p) > g["b12"][j] and min(abs(a), abs(b)) >= g["b12"][1 - j]
        assert stufen == {0, 1, 2, 4}


def test_drei_formate_gleiche_zuege():
    z, g = L.muster("A1", datum="2026-12-02")
    n = len(z)
    pdf = L.pdf(z, g, 0.35)
    assert pdf.startswith(b"%PDF-1.4") and pdf.count(b" S\n") + pdf.count(b" S\nendstream") >= n
    assert b"/MediaBox [0 0 %.3f %.3f]" % (841 * L.MM_PT, 594 * L.MM_PT) in pdf
    svg = L.svg(z, g, 0.35)
    assert svg.count("<polyline") == n and 'width="841mm" height="594mm"' in svg
    plt = L.hpgl(z, g)
    assert plt.count("PD") == n and plt.startswith("IN;SP1;")
    zahlen = [int(v) for v in re.findall(r"-?\d+", plt.split("SP1;", 1)[1].rsplit("PU;", 1)[0])]
    assert min(zahlen) >= 0 and max(zahlen[0::2]) <= 841 * 40 and max(zahlen[1::2]) <= 594 * 40
    mitte = L.hpgl(z, g, mitte=True)
    assert "-" in mitte


def test_strichschrift_kennt_alle_zeichen():
    assert len(L.text("-500 mm", 0.0, 0.0, 4.0)) > 5
    for c in "RASTER RAHMEN LINSE OBEN A0 A1 12,5 mm x 0123456789-":
        assert c in L.SCHRIFT
