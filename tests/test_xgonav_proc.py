"""Kernelmodul xgonav-proc: Zustand und Befehlsstrom der Augen (kernel_module/xgonav-proc/augen-zustand.h) im
Userspace, derselbe Code wie im Modul. Nur unter Linux mit gcc (Rider, GPU-Rechner)."""
import ctypes
import os
import shutil
import subprocess
import sys

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

pytestmark = pytest.mark.skipif(not sys.platform.startswith("linux") or shutil.which("gcc") is None,
                                reason="braucht Linux und gcc")

HUELLE = r"""
#include <stdlib.h>
#include <string.h>
#include "augen-zustand.h"
void *neu(void) { return calloc(1, sizeof(struct augen_zustand)); }
int schreiben(void *z, const char *s, unsigned n)
{ char *b = malloc(n + 1); memcpy(b, s, n); int r = augen_schreiben(z, b, n); free(b); return r; }
int lesen(void *z, char *b, unsigned n) { return augen_lesen(z, b, n); }
int an(void *z) { return augen_leser_an(z); }
void aus(void *z) { augen_leser_aus(z); }
int verworfen(void *z) { return ((struct augen_zustand *)z)->verworfen; }
"""


@pytest.fixture(scope="module")
def lib(tmp_path_factory):
    d = tmp_path_factory.mktemp("proc")
    (d / "h.c").write_text(HUELLE)
    subprocess.run(["gcc", "-O1", "-g", "-Wall", "-Wextra", "-Werror", "-Wno-sign-compare", "-shared", "-fPIC",
                    "-fsanitize=undefined", "-fno-sanitize-recover", "-I",
                    os.path.join(ROOT, "kernel_module", "xgonav-proc"), str(d / "h.c"), "-o", str(d / "h.so")], check=True)
    L = ctypes.CDLL(str(d / "h.so"))
    L.neu.restype = ctypes.c_void_p
    return L


class Modul:
    def __init__(self, L):
        self.L, self.z = L, ctypes.c_void_p(L.neu())

    def w(self, s):
        b = s.encode("utf-8")
        return self.L.schreiben(self.z, b, len(b))

    def r(self, n=8192):
        b = ctypes.create_string_buffer(n)
        k = self.L.lesen(self.z, b, n)
        return b.raw[:k].decode()


@pytest.fixture
def m(lib):
    return Modul(lib)


def test_neuer_leser_bekommt_den_zustand(m):
    assert m.w("blick 0.1 0.2\nan\nfarbe rot 0.4\n") == 0
    m.w("blick 0.300 -0.200\nausdruck like")                      # ohne Leser: Ereignis verworfen, Blick gemerkt
    assert m.L.verworfen(m.z) == 1
    assert m.L.an(m.z) == 0 and m.L.an(m.z) == -1                 # nur ein Leser
    assert m.r() == "an\nfarbe rot 0.4\nblick 0.300 -0.200\n"     # der Modus zuerst
    m.w("ausdruck cute\nlid 0.5\n")
    assert m.r(5) + m.r() == "ausdruck cute\nlid 0.5\n"           # in Stücken, Reihenfolge wie geschrieben
    m.L.aus(m.z)
    m.L.an(m.z)
    assert m.r() == "an\nfarbe rot 0.4\nlid 0.5\nblick 0.300 -0.200\n"


def test_aus_setzt_zurueck_wie_im_daemon(m):
    m.w("an\nblick 1 1\nnah 0.5\nlid 0.5\ngross 1.1\nrate 6\nakku puls\naus\n")
    m.L.an(m.z)
    assert m.r() == "aus\nrate 6\nakku puls\n"


def test_ungueltiges_ganz_verworfen(m):
    for s in ("an\n" + "x" * 128 + "\n", "an\nblick \x01\n", "an\nfarbe türkis\n"):
        assert m.w(s) == -1
    assert m.w("\n\n   \n") == 0
    assert m.w("  lid\t0.5 \r\n") == 0
    assert m.w("y" * 127) == 0
    m.L.an(m.z)
    assert m.r() == "lid 0.5\n"


def test_ueberlauf_behaelt_den_zustand(m):
    m.L.an(m.z)
    m.w("an\nfarbe rot\n")
    assert m.r(1) == "a"                                          # Leser steht mitten in einer Zeile
    for i in range(1000):
        m.w("blick 0.%03d 0\nsymbol herz 1.5\n" % i)
    s = m.r()
    zeilen = s.split("\n")
    assert zeilen[0] == "" and zeilen[1:3] == ["an", "farbe rot"]
    assert [z for z in zeilen if z.startswith("blick")][-1] == "blick 0.999 0"
    assert set(z.split(" ")[0] for z in zeilen[1:-1]) == {"an", "farbe", "blick", "symbol"} and zeilen[-1] == ""
    assert m.L.verworfen(m.z) > 0
    m.w("blinzeln")
    assert m.r() == "blinzeln\n"
