#!/usr/bin/env python3
"""Tabellen des Kernelmoduls xgo-ortung erzeugen (der Kernel hat kein cos und keine Gleitkommazahlen).

  python tools/ortung_tabellen.py > kernel_module/xgo-ortung/ortung-tabellen.h

Blocklänge, Band, Suchbereich und beta stehen damit fest im Modul; nach einer Änderung in [ortung] neu erzeugen und das
Modul neu bauen (tests/test_ortung.py vergleicht mit den Defaults). Alle anderen Werte setzt xgonav zur Laufzeit."""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from xgonav.config import Config  # noqa: E402
from xgonav.ortung import SCHALL_MPS  # noqa: E402

Q30 = 1 << 30


def feld(name, werte, dim=""):
    zeilen = [werte[i:i + 10] for i in range(0, len(werte), 10)]
    return f"static const s32 {name}{dim} = {{\n" + "".join("\t" + " ".join(f"{w}," for w in z) + "\n" for z in zeilen) + "};\n"


def text(c) -> str:
    n, ns = c.block, c.steer_steps
    k0, k1 = max(1, math.ceil(c.f_lo * n / c.rate)), min(n // 2 - 1, math.floor(c.f_hi * n / c.rate))
    tau_max = c.mic_dist_m / SCHALL_MPS * c.tau_margin
    ph = [[2 * math.pi * k * c.rate / n * tau_max * (i - ns) / ns for k in range(k0, k1 + 1)] for i in range(2 * ns + 1)]

    def matrix(name, f):
        return (f"static const s32 {name}[2 * ORT_NS + 1][ORT_NB] = {{\n"
                + "".join("\t{ " + ", ".join(str(round(f(p) * Q30)) for p in z) + " },\n" for z in ph) + "};\n")
    return ("/* Erzeugt von tools/ortung_tabellen.py aus den Defaults in xgonav/config.py, nicht von Hand ändern.\n"
            " * Alle Werte mit 30 Nachkommabits. */\n#ifndef ORTUNG_TABELLEN_H\n#define ORTUNG_TABELLEN_H\n\n"
            f"#define ORT_RATE {c.rate}\n#define ORT_BLOCK {n}\n#define ORT_DEC {max(1, round(c.rate / 8000))}"
            "              /* Abtastwerte je Summe für den Pegel */\n"
            f"#define ORT_K0 {k0}              /* Band {c.f_lo:g}..{c.f_hi:g} Hz */\n#define ORT_NB {k1 - k0 + 1}\n"
            f"#define ORT_NS {ns}              /* Laufzeit-Schritte je Seite bis ORT_TAU_MAX_PS */\n"
            f"#define ORT_TAU_MAX_PS {round(tau_max * 1e12)}LL\n"
            f"#define ORT_EXP {round((1 - c.phat_beta) * 65536)}          /* 1 - beta, 16 Nachkommabits */\n"
            "#define ORT_SIN_N 360\n#define ORT_SIN_MGRAD 250\n\n"
            "/* cos(2 pi i / ORT_BLOCK) */\n"
            + feld("ort_cos", [round(math.cos(2 * math.pi * i / n) * Q30) for i in range(n)], "[ORT_BLOCK]")
            + "/* sin(i * 0,25 Grad) */\n"
            + feld("ort_sin", [round(math.sin(math.radians(i / 4)) * Q30) for i in range(361)], "[ORT_SIN_N + 1]")
            + "/* 2^-(2^-(i + 1)) */\n"
            + feld("ort_pow2_tab", [round(2 ** -(2.0 ** -(i + 1)) * Q30) for i in range(16)], "[16]")
            + "/* cos und sin(2 pi f_k tau_i) */\n" + matrix("ort_stc", math.cos) + matrix("ort_sts", math.sin)
            + "\n#endif\n")


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8", newline="\n")
    sys.stdout.write(text(Config().ortung))
