"""Kernelmodul xgo-bluetooth: Ring der Datensätze und Zerlegen der Antwort (kernel_module/xgo-bluetooth/tunnel.h) im
Userspace, derselbe Code wie im Modul. Nur unter Linux mit gcc (Rider, GPU-Rechner)."""
import ctypes
import os
import random
import shutil
import subprocess
import sys

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

pytestmark = pytest.mark.skipif(not sys.platform.startswith("linux") or shutil.which("gcc") is None,
                                reason="braucht Linux und gcc")

HUELLE = r"""
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
typedef uint8_t u8;
#include "constants.h"
#include "tunnel.h"
static struct tunnel_ring r;
void leeren(void) { memset(&r, 0, sizeof(r)); }
int rein(const u8 *s, size_t n) { return ring_rein(&r, s, n); }
size_t raus(u8 *s) { return ring_raus(&r, s); }
size_t rahmen(const u8 *d, size_t n, u8 *o) { return tunnel_rahmen(d, n, o); }
"""


@pytest.fixture(scope="module")
def bib(tmp_path_factory):
    d = tmp_path_factory.mktemp("bluetooth")
    (d / "h.c").write_text(HUELLE)
    subprocess.run(["gcc", "-O1", "-g", "-Wall", "-Wextra", "-Werror", "-shared", "-fPIC", "-fsanitize=undefined",
                    "-fno-sanitize-recover", "-I", ROOT, "-I", os.path.join(ROOT, "kernel_module", "xgo-bluetooth"),
                    str(d / "h.c"), "-o", str(d / "h.so")], check=True)
    b = ctypes.CDLL(str(d / "h.so"))
    b.rein.argtypes = [ctypes.c_char_p, ctypes.c_size_t]
    b.raus.restype = b.rahmen.restype = ctypes.c_size_t
    b.rahmen.argtypes = [ctypes.c_char_p, ctypes.c_size_t, ctypes.c_char_p]
    return b


@pytest.fixture
def lib(bib):
    bib.leeren()
    return bib


def raus(lib):
    o = ctypes.create_string_buffer(24)         # XGO_TUNNEL_MAX, so groß wie in ble_read
    n = lib.raus(o)
    return o.raw[:n]


def test_ring_reihenfolge_ueber_den_rand(lib):
    # viele Umläufe mit wechselnden Längen: vollständig, in Reihenfolge, Längen bleiben
    z = random.Random(1)
    soll = []
    for _ in range(20000):
        if z.random() < 0.52:
            s = bytes(z.randrange(256) for _ in range(z.randint(1, 24)))
            if lib.rein(s, len(s)):
                soll.append(s)
        else:
            assert raus(lib) == (soll.pop(0) if soll else b"")
    while soll:
        assert raus(lib) == soll.pop(0)
    assert raus(lib) == b""


def test_ring_voll(lib):
    # 4096 Byte, je Satz 25: der 164. passt nicht mehr, die alten bleiben unversehrt
    saetze = [bytes([0]) + bytes([i]) * 23 for i in range(163)]
    assert all(lib.rein(s, 24) for s in saetze)
    assert not lib.rein(b"\1" * 24, 24)
    assert lib.rein(b"\2" * 20, 20)             # die letzten 21 Byte sind noch frei
    assert not lib.rein(b"\1", 1)
    assert [raus(lib) for _ in range(164)] == saetze + [b"\2" * 20]
    assert raus(lib) == b""


@pytest.mark.parametrize("n", [1, 22, 23, 24, 46, 47, 4096])
def test_rahmen(lib, n):
    daten = bytes(i % 251 for i in range(n))
    zurueck, weg = b"", 0
    while weg < n:
        o = ctypes.create_string_buffer(24)
        k = lib.rahmen(daten[weg:], n - weg, o)
        assert 1 <= k <= 23 and o.raw[0] == 0
        zurueck += o.raw[1:1 + k]
        weg += k
    assert zurueck == daten
