#!/usr/bin/env python3
"""Testmuster zum Vermessen der Linse, für einen Stiftplotter (nur Linien): DIN A0 und A1 quer, je als PDF,
SVG und HP-GL.

  python tools/linsenmuster.py muster/                 # linsenmuster_A0.{pdf,svg,plt}, linsenmuster_A1.{…}
  python tools/linsenmuster.py muster/ --stift 0.35 --linie 2 --vorschau

Aufbau (mm, Ursprung = Blattmitte): Raster 50 mm über das ganze Blatt, außen Zwischenlinien 25 mm, in den vier
Ecken 12,5 mm (dort verzeichnet die Linse am meisten). Alle Kreuzungen liegen auf einem 12,5-mm-Gitter. Jede
Linie ist ein Band aus parallelen Stiftstrichen (ein einzelner Strich ist für die Kamera zu dünn): Achsen
1,67 x, Raster 50 mm 1 x, 25 mm 0,67 x, 12,5 mm 0,5 x --linie. Mittelpunkt: drei Ringe und ein feines Fadenkreuz.
Richtungsmarken: schraffiertes Quadrat oben rechts neben dem Mittelpunkt, Ring rechts oben (unterscheidet auch
ein gespiegeltes Bild). Beschriftung in Strichschrift: Abstand vom Mittelpunkt an beiden Achsen alle 100 mm.
Maßkontrolle: Die äußersten Linien bilden einen Rahmen, dessen Maß (Linienmitte zu Linienmitte) im Muster steht.

HP-GL: 40 Einheiten je mm, Ursprung unten links am Blatt (Plotter mit Ursprung in der Mitte: --hpgl-mitte).
Braucht keine Bibliothek (--vorschau: OpenCV).
"""
from __future__ import annotations

import argparse
import datetime
import math
import os
import sys

FORMATE = {"A0": (1189.0, 841.0), "A1": (841.0, 594.0)}
FEIN = 12.5                                   # kleinstes Raster (mm); 25 = 2 x, 50 = 4 x
MM_PT = 72.0 / 25.4

# Strichschrift: Zeichen auf einem Feld 4 breit, 6 hoch; Vorschub 5,5
_Z5 = [[(4, 6), (0, 6), (0, 3), (4, 3), (4, 0), (0, 0)]]
_Z0 = [[(0, 0), (4, 0), (4, 6), (0, 6), (0, 0)]]
SCHRIFT = {
    "0": _Z0, "O": _Z0, "5": _Z5, "S": _Z5,
    "1": [[(1, 5), (2, 6), (2, 0)]],
    "2": [[(0, 6), (4, 6), (4, 3), (0, 3), (0, 0), (4, 0)]],
    "3": [[(0, 6), (4, 6), (4, 0), (0, 0)], [(1, 3), (4, 3)]],
    "4": [[(0, 6), (0, 3), (4, 3)], [(4, 6), (4, 0)]],
    "6": [[(4, 6), (0, 6), (0, 0), (4, 0), (4, 3), (0, 3)]],
    "7": [[(0, 6), (4, 6), (2, 0)]],
    "8": [[(0, 0), (4, 0), (4, 6), (0, 6), (0, 0)], [(0, 3), (4, 3)]],
    "9": [[(0, 0), (4, 0), (4, 6), (0, 6), (0, 3), (4, 3)]],
    "-": [[(0.5, 3), (3.5, 3)]],
    ",": [[(2, 0.6), (1.4, -1)]],
    "m": [[(0, 0), (0, 4)], [(0, 3.4), (0.6, 4), (1.6, 4), (2, 3.4), (2, 0)], [(2, 3.4), (2.6, 4), (3.6, 4), (4, 3.4), (4, 0)]],
    "x": [[(0.5, 0), (3.5, 4)], [(0.5, 4), (3.5, 0)]],
    "A": [[(0, 0), (0, 4), (2, 6), (4, 4), (4, 0)], [(0, 2.5), (4, 2.5)]],
    "B": [[(0, 0), (0, 6), (3, 6), (4, 5), (4, 4), (3, 3), (0, 3)], [(3, 3), (4, 2), (4, 1), (3, 0), (0, 0)]],
    "E": [[(4, 6), (0, 6), (0, 0), (4, 0)], [(0, 3), (3, 3)]],
    "H": [[(0, 0), (0, 6)], [(4, 0), (4, 6)], [(0, 3), (4, 3)]],
    "I": [[(2, 0), (2, 6)]],
    "L": [[(0, 6), (0, 0), (4, 0)]],
    "M": [[(0, 0), (0, 6), (2, 3), (4, 6), (4, 0)]],
    "N": [[(0, 0), (0, 6), (4, 0), (4, 6)]],
    "R": [[(0, 0), (0, 6), (3, 6), (4, 5), (4, 4), (3, 3), (0, 3)], [(2, 3), (4, 0)]],
    "T": [[(0, 6), (4, 6)], [(2, 6), (2, 0)]],
    " ": [],
}


def text(s: str, x: float, y: float, h: float) -> list[list[tuple[float, float]]]:
    """Strichschrift: Text s, unten links bei (x, y), Großbuchstabenhöhe h (mm)."""
    k = h / 6.0
    out = []
    for i, c in enumerate(s):
        for zug in SCHRIFT[c]:
            out.append([(x + (i * 5.5 + px) * k, y + py * k) for px, py in zug])
    return out


def _versaetze(breite: float, stift: float) -> list[float]:
    """Strichmitten quer über ein Band der Breite breite, so dicht, dass sich die Striche überlappen."""
    frei = breite - stift
    if frei <= 1e-9:
        return [0.0]
    n = int(math.ceil(frei / (stift * 0.85))) + 1
    return [-frei / 2 + frei * i / (n - 1) for i in range(n)]


def band(p: float, a: float, b: float, breite: float, stift: float, senkrecht: bool) -> list[tuple[float, float]]:
    """Linie bei p (x, wenn senkrecht) von a bis b als ein Zickzack-Zug über die Bandbreite."""
    zug = []
    for i, v in enumerate(_versaetze(breite, stift)):
        e = (a, b) if i % 2 == 0 else (b, a)
        zug += [(p + v, e[0]), (p + v, e[1])] if senkrecht else [(e[0], p + v), (e[1], p + v)]
    return zug


def kreis(cx: float, cy: float, r: float) -> list[tuple[float, float]]:
    n = max(24, int(2 * math.pi * r / 0.8))
    return [(cx + r * math.cos(2 * math.pi * i / n), cy + r * math.sin(2 * math.pi * i / n)) for i in range(n + 1)]


def ring(cx: float, cy: float, r: float, breite: float, stift: float) -> list[list[tuple[float, float]]]:
    return [kreis(cx, cy, r + v) for v in _versaetze(breite, stift)]


def geometrie(fmt: str, rand: float, linie: float) -> dict:
    """Maße des Musters: Rahmen (äußerste Linien) gx/gy, Beginn der Zonen 25 mm (b25) und 12,5 mm (b12)."""
    W, H = FORMATE[fmt]
    hw, hh = W / 2 - rand - linie / 2, H / 2 - rand - linie / 2
    gx, gy = 50.0 * math.floor(hw / 50.0), 50.0 * math.floor(hh / 50.0)
    b25 = (50.0 * math.ceil(0.6 * gx / 50.0), 50.0 * math.ceil(0.6 * gy / 50.0))
    b12 = (max(b25[0], 50.0 * math.ceil(0.7 * gx / 50.0)), max(b25[1], 50.0 * math.ceil(0.7 * gy / 50.0)))
    return {"W": W, "H": H, "gx": gx, "gy": gy, "b25": b25, "b12": b12}


def rasterlinien(g: dict) -> list[tuple[bool, float, float, float, int]]:
    """Alle Rasterlinien als (senkrecht, Lage, von, bis, Stufe); Stufe 4 = 50 mm, 2 = 25 mm, 1 = 12,5 mm,
    0 = Achse. Achsen sind um den Mittelpunkt (±35 mm) unterbrochen."""
    out = []
    for senkrecht in (True, False):
        gp, gq = (g["gx"], g["gy"]) if senkrecht else (g["gy"], g["gx"])       # entlang p verteilt, Länge ±gq
        j = 0 if senkrecht else 1
        b25p, b25q, b12p, b12q = g["b25"][j], g["b25"][1 - j], g["b12"][j], g["b12"][1 - j]
        for k in range(-int(gp / FEIN), int(gp / FEIN) + 1):
            p = k * FEIN
            if k == 0:
                out += [(senkrecht, 0.0, -gq, -35.0, 0), (senkrecht, 0.0, 35.0, gq, 0)]
            elif k % 4 == 0:
                out.append((senkrecht, p, -gq, gq, 4))
            elif k % 2 == 0:
                if abs(p) > b25p:
                    out.append((senkrecht, p, -gq, gq, 2))
                else:
                    out += [(senkrecht, p, -gq, -b25q, 2), (senkrecht, p, b25q, gq, 2)]
            elif abs(p) > b12p:
                out += [(senkrecht, p, -gq, -b12q, 1), (senkrecht, p, b12q, gq, 1)]
    return out


def muster(fmt: str, rand: float = 15.0, stift: float = 0.5, linie: float = 3.0, datum: str = "") -> tuple[list, dict]:
    """Polylinien (mm, Ursprung Blattmitte, y nach oben) und die Maße."""
    g = geometrie(fmt, rand, linie)
    faktor = {0: 5.0 / 3.0, 4: 1.0, 2: 2.0 / 3.0, 1: 0.5}
    z: list[list[tuple[float, float]]] = []
    for senkrecht, p, a, b, stufe in rasterlinien(g):
        z.append(band(p, a, b, max(stift, linie * faktor[stufe]), stift, senkrecht))
    # Mittelpunkt: Ringe, feines Fadenkreuz, Punkt
    for r in (10.0, 20.0, 30.0):
        z += ring(0.0, 0.0, r, linie, stift)
    z += [[(-35.0, 0.0), (35.0, 0.0)], [(0.0, -35.0), (0.0, 35.0)]]
    z += [kreis(0.0, 0.0, r) for r in (0.3, 0.8, 1.3)]
    # Richtungsmarken: schraffiertes Quadrat (25, 75), Ring (75, 25)
    q = []
    for i, v in enumerate(_versaetze(20.0, stift)):
        e = (65.0, 85.0) if i % 2 == 0 else (85.0, 65.0)
        q += [(25.0 + v, e[0]), (25.0 + v, e[1])]
    z.append(q)
    z += ring(75.0, 25.0, 10.0, linie, stift)
    z += text("OBEN", -40.0, 72.0, 5.0)
    # Achsbeschriftung alle 100 mm, im Feld rechts über der Kreuzung
    for j, (gp, b25) in enumerate(((g["gx"], g["b25"][0]), (g["gy"], g["b25"][1]))):
        for k in range(-int(gp / 100.0), int(gp / 100.0) + 1):
            p = k * 100.0
            if k == 0 or abs(p) >= gp:
                continue
            h = 3.0 if abs(p) >= b25 else 5.0
            s = "%d mm" % p
            z += text(s, p + 5.0, 6.0, h) if j == 0 else text(s, 6.0, p + 5.0, h)
    # Raster-Einheiten, Rahmenmaß, Titel
    z += text("RASTER 50 mm", -97.0, -30.0, 4.0)
    for sx, sy in ((1, 1), (-1, -1)):
        x0 = g["b25"][0] if sx > 0 else -g["b25"][0] - 25.0
        y0 = 25.0 if sy > 0 else -50.0
        if g["b25"][0] < g["gx"]:
            z += text("25 mm", x0 + 4.0, y0 + 10.0, 3.5)
        x1 = g["b12"][0] - 25.0 if sx > 0 else -g["b12"][0]          # im 25-mm-Feld neben der Eckzone
        y1 = g["b12"][1] if sy > 0 else -g["b12"][1] - 25.0
        if g["b12"][0] < g["gx"] and g["b12"][1] < g["gy"]:
            z += text("12,5 mm", x1 + 3.5, y1 + 10.0, 2.5)
    z += text("LINSE " + fmt, -97.0, -75.0, 5.0)
    z += text(datum or datetime.date.today().isoformat(), -97.0, -88.0, 4.0)
    z += text("RAHMEN", 53.0, -72.0, 4.0)
    z += text("%d x %d mm" % (2 * g["gx"], 2 * g["gy"]), 53.0, -84.0, 3.5)
    return ordnen(z), g


def ordnen(z: list) -> list:
    """Reihenfolge mit kurzen Leerwegen: immer der Zug, dessen Anfang oder Ende am nächsten liegt."""
    rest = [list(p) for p in z if len(p) > 1]
    out, pos = [], (0.0, 0.0)
    while rest:
        best, bi, dreh = 1e18, 0, False
        for i, p in enumerate(rest):
            for d, e in ((False, p[0]), (True, p[-1])):
                a = (e[0] - pos[0]) ** 2 + (e[1] - pos[1]) ** 2
                if a < best:
                    best, bi, dreh = a, i, d
        p = rest.pop(bi)
        if dreh:
            p.reverse()
        out.append(p)
        pos = p[-1]
    return out


def stiftweg(z: list) -> tuple[float, float]:
    """(gezeichnet, Leerweg) in m."""
    unten = sum(math.dist(p[i], p[i + 1]) for p in z for i in range(len(p) - 1))
    leer = sum(math.dist(z[i][-1], z[i + 1][0]) for i in range(len(z) - 1))
    return unten / 1000.0, leer / 1000.0


def pdf(z: list, g: dict, stift: float) -> bytes:
    W, H = g["W"], g["H"]
    c = ["1 J 1 j 0 G %.3f w" % (stift * MM_PT)]
    for p in z:
        c.append(" ".join("%.2f %.2f %s" % ((x + W / 2) * MM_PT, (y + H / 2) * MM_PT, "m" if i == 0 else "l")
                          for i, (x, y) in enumerate(p)) + " S")
    inhalt = "\n".join(c).encode("ascii")
    objs = [b"<< /Type /Catalog /Pages 2 0 R >>", b"<< /Type /Pages /Count 1 /Kids [3 0 R] >>",
            b"<< /Type /Page /Parent 2 0 R /MediaBox [0 0 %.3f %.3f] /Contents 4 0 R /Resources << >> >>"
            % (W * MM_PT, H * MM_PT),
            b"<< /Length %d >>\nstream\n" % len(inhalt) + inhalt + b"\nendstream"]
    out = bytearray(b"%PDF-1.4\n%\xe2\xe3\xcf\xd3\n")
    offs = []
    for i, b in enumerate(objs, 1):
        offs.append(len(out))
        out += b"%d 0 obj\n" % i + b + b"\nendobj\n"
    xref = len(out)
    out += b"xref\n0 %d\n0000000000 65535 f \n" % (len(objs) + 1)
    for o in offs:
        out += b"%010d 00000 n \n" % o
    out += b"trailer\n<< /Size %d /Root 1 0 R >>\nstartxref\n%d\n%%%%EOF\n" % (len(objs) + 1, xref)
    return bytes(out)


def svg(z: list, g: dict, stift: float) -> str:
    W, H = g["W"], g["H"]
    o = ['<?xml version="1.0" encoding="UTF-8"?>',
         '<svg xmlns="http://www.w3.org/2000/svg" width="%gmm" height="%gmm" viewBox="0 0 %g %g">' % (W, H, W, H),
         '<g fill="none" stroke="#000" stroke-width="%g" stroke-linecap="round" stroke-linejoin="round">' % stift]
    for p in z:
        o.append('<polyline points="%s"/>' % " ".join("%.2f,%.2f" % (x + W / 2, H / 2 - y) for x, y in p))
    o += ["</g>", "</svg>", ""]
    return "\n".join(o)


def hpgl(z: list, g: dict, mitte: bool = False) -> str:
    """HP-GL, 40 Einheiten je mm; Ursprung unten links am Blatt (mitte: Blattmitte)."""
    dx, dy = (0.0, 0.0) if mitte else (g["W"] / 2, g["H"] / 2)
    o = ["IN;SP1;"]
    for p in z:
        q = ["%d,%d" % (round((x + dx) * 40), round((y + dy) * 40)) for x, y in p]
        o.append("PU%s;PD%s;" % (q[0], ",".join(q[1:])))
    o.append("PU;SP0;")
    return "\n".join(o) + "\n"


def vorschau(z: list, g: dict, stift: float, pfad: str, px_mm: float = 3.0) -> None:
    import cv2
    import numpy as np
    W, H = g["W"], g["H"]
    img = np.full((int(H * px_mm), int(W * px_mm)), 255, np.uint8)
    for p in z:
        pts = np.array([[(x + W / 2) * px_mm * 16, (H / 2 - y) * px_mm * 16] for x, y in p]).round().astype(np.int32)
        cv2.polylines(img, [pts], False, 0, max(1, int(round(stift * px_mm))), cv2.LINE_AA, 4)
    cv2.imwrite(pfad, img)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("ordner")
    ap.add_argument("--format", action="append", choices=sorted(FORMATE), help="Standard: A0 und A1")
    ap.add_argument("--rand", type=float, default=15.0, help="unbedruckter Blattrand (mm)")
    ap.add_argument("--stift", type=float, default=0.5, help="Strichbreite des Stifts (mm)")
    ap.add_argument("--linie", type=float, default=3.0, help="Bandbreite der 50-mm-Linien (mm)")
    ap.add_argument("--hpgl-mitte", action="store_true", help="HP-GL-Ursprung in der Blattmitte")
    ap.add_argument("--vorschau", action="store_true", help="zusätzlich PNG (braucht OpenCV)")
    a = ap.parse_args()
    os.makedirs(a.ordner, exist_ok=True)
    for fmt in a.format or sorted(FORMATE):
        z, g = muster(fmt, a.rand, a.stift, a.linie)
        basis = os.path.join(a.ordner, "linsenmuster_" + fmt)
        with open(basis + ".pdf", "wb") as f:
            f.write(pdf(z, g, a.stift))
        with open(basis + ".svg", "w", encoding="utf-8", newline="\n") as f:
            f.write(svg(z, g, a.stift))
        with open(basis + ".plt", "w", encoding="ascii", newline="\n") as f:
            f.write(hpgl(z, g, a.hpgl_mitte))
        if a.vorschau:
            vorschau(z, g, a.stift, basis + ".png")
        unten, leer = stiftweg(z)
        print("%s: Blatt %g x %g mm, Rahmen %g x %g mm, 25 mm ab ±%g/±%g, 12,5 mm ab ±%g/±%g; %d Züge, "
              "Stiftweg %.0f m + %.0f m leer" % (basis, g["W"], g["H"], 2 * g["gx"], 2 * g["gy"], g["b25"][0],
                                               g["b25"][1], g["b12"][0], g["b12"][1], len(z), unten, leer))
    return 0


if __name__ == "__main__":
    sys.exit(main())
