"""Kernelmodul xgo-ortung: ganzzahliger Rechenkern (kernel_module/xgo-ortung/ortung-kern.h) im Userspace gegen den
Python-Weg (xgonav/ortung.py, numpy) an denselben Tönen. Nur unter Linux mit gcc (Rider, GPU-Rechner)."""
import ctypes
import os
import shutil
import subprocess
import sys

import numpy as np
import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from test_ortung import RATE, _pcm, _quelle, _rauschen  # noqa: E402
from xgonav.config import Config  # noqa: E402
from xgonav.ortung import SCHALL_MPS, Ortung  # noqa: E402

pytestmark = pytest.mark.skipif(not sys.platform.startswith("linux") or shutil.which("gcc") is None,
                                reason="braucht Linux und gcc")

# fls64 und int_sqrt64 wie im Kernel
HUELLE = r"""
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
typedef uint8_t u8; typedef uint32_t u32; typedef uint64_t u64;
typedef int16_t s16; typedef int32_t s32; typedef int64_t s64;
#define S32_MIN INT32_MIN
static int fls64(u64 x) { return x ? 64 - __builtin_clzll(x) : 0; }
static u32 int_sqrt64(u64 x)
{ u64 b, m, y = 0; if (x <= 1) return x; m = 1ULL << ((fls64(x) - 1) & ~1ULL);
  while (m) { b = y + m; y >>= 1; if (x >= b) { x -= b; y += m; } m >>= 2; } return y; }
#include "ortung-kern.h"
struct ort *neu(void) { struct ort *o = malloc(sizeof(*o)); ort_init(o); return o; }
int wert(struct ort *o, const char *n, s64 v) { return ort_wert(o, n, v); }
void taub(struct ort *o, int an) { o->taub = an; }
u64 pegel(const s16 *p) { return ort_pegel(p); }
double ruhe(struct ort *o) { return o->ruhe / 65536.0; }
unsigned schwach(struct ort *o) { return o->schwach; }
u64 faktor(u32 db10) { return ort_faktor(db10); }
s32 asin_mgrad(s64 x) { return ort_asin(x); }
/* n Blöcke; out: je Meldung 6 Zahlen */
int lauf(struct ort *o, const s16 *p, int n, u64 t0, double *out)
{ int i, k = 0;
  for (i = 0; i < n; i++) {
    if (!ort_block(o, p + 2 * ORT_BLOCK * i, t0 + (i + 1) * (u64)ORT_BLOCK * 1000000000 / ORT_RATE)) continue;
    const struct ort_meldung *m = &o->m[(o->meldungen - 1) % ORT_MELDUNGEN];
    double z[6] = { m->t_ns / 1e9, m->winkel_mgrad / 1e3, m->laufzeit_ns / 1e3, m->guete / 1e3, m->pegel_cdb / 1e2, m->bloecke };
    memcpy(out + 6 * k++, z, sizeof(z));
  }
  return k; }
"""


@pytest.fixture(scope="module")
def lib(tmp_path_factory):
    d = tmp_path_factory.mktemp("ortung")
    (d / "h.c").write_text(HUELLE)
    subprocess.run(["gcc", "-O2", "-g", "-Wall", "-Wextra", "-Werror", "-shared", "-fPIC", "-fsanitize=undefined",
                    "-fno-sanitize-recover", "-I", os.path.join(ROOT, "kernel_module", "xgo-ortung"),
                    str(d / "h.c"), "-o", str(d / "h.so")], check=True)
    b = ctypes.CDLL(str(d / "h.so"))
    p = ctypes.c_void_p
    b.neu.restype = p
    b.wert.argtypes = [p, ctypes.c_char_p, ctypes.c_int64]
    b.taub.argtypes = [p, ctypes.c_int]
    b.pegel.argtypes, b.pegel.restype = [p], ctypes.c_uint64
    b.ruhe.argtypes, b.ruhe.restype = [p], ctypes.c_double
    b.schwach.argtypes = [p]
    b.faktor.restype = ctypes.c_uint64
    b.asin_mgrad.argtypes = [ctypes.c_int64]
    b.lauf.argtypes = [p, p, ctypes.c_int, ctypes.c_uint64, p]
    return b


def c_lauf(lib, o, pcm, t0=0.0):
    n = len(pcm) // 1024
    pcm = np.ascontiguousarray(pcm[:n * 1024])
    out = np.zeros((n, 6))
    return out[:lib.lauf(o, pcm.ctypes.data, n, int(t0 * 1e9), out.ctypes.data)]


def vergleichen(lib, pcm, n_min=1):
    py = Ortung(Config.neutral().ortung)
    n = len(pcm) // 1024
    a = py.feed(pcm[:n * 1024], n * 1024 / RATE)
    o = lib.neu()
    b = c_lauf(lib, o, pcm)
    assert len(a) == len(b) >= n_min and py.n_schwach == lib.schwach(o)
    for s, z in zip(a, b):
        assert abs(s.t - z[0]) < 1e-6 and s.blocks == z[5]
        assert abs(s.tau_us - z[2]) < 0.01 and abs(s.guete - z[3]) < 0.002
        assert abs(s.winkel_deg - z[1]) < 0.3 and abs(s.pegel_db - z[4]) < 0.03, (s, z)
    assert abs(lib.ruhe(o) / py.noise - 1) < 1e-3
    return a


@pytest.mark.parametrize("pegel", [150.0, 1500.0, 6000.0, 11000.0])
@pytest.mark.parametrize("winkel", [-80.0, -30.0, 0.0, 45.0, 90.0])
def test_gleich_wie_python(lib, winkel, pegel):
    rng = np.random.default_rng(int(winkel) + 100)
    c = Config.neutral().ortung
    tau = c.mic_dist_m / SCHALL_MPS * np.sin(np.radians(winkel)) + c.tau_offset_us * 1e-6
    b = 1024
    x = _rauschen(rng, 200 * b) * (pegel / 6000.0)
    x[50 * b:190 * b] += _quelle(rng, 140 * b, tau, pegel)
    a = vergleichen(lib, _pcm(x), 2)
    assert abs(np.median([s.winkel_deg for s in a]) - winkel) < 12.0


def test_sprache_mit_pausen_und_dauerlaerm(lib):
    rng = np.random.default_rng(5)
    b = 1024
    x = _rauschen(rng, 1500 * b) * 0.1
    for k in range(60):                                  # Silben wechselnder Länge, Lautstärke und Richtung
        a, n = (60 + 12 * k) * b, int(rng.integers(3, 12)) * b
        x[a:a + n] += _quelle(rng, n, rng.uniform(-13e-6, 9e-6), rng.uniform(300, 5000))
    x[900 * b:] += _quelle(rng, 600 * b, 4e-6, 2000.0)   # Dauerlärm: das Tor schließt wieder
    vergleichen(lib, _pcm(x), 5)


def test_uebersteuert_und_stumm(lib):
    """Vollausschlag darf nirgends überlaufen (UBSan), digitale Stille nicht durch null teilen."""
    b = 1024
    k = np.arange(200 * b)
    x = np.where((k // 40) % 2, 32767, -32768).astype(np.int16)   # 600 Hz Rechteck
    x[:50 * b] = 0
    pcm = np.stack([x, np.roll(x, 1)], axis=1)
    assert len(c_lauf(lib, lib.neu(), pcm)) >= 1
    c_lauf(lib, lib.neu(), np.zeros((100 * b, 2), np.int16))
    o = lib.neu()
    assert lib.wert(o, b"fenster", 200) == 0
    x[50 * b:] = -32768
    c_lauf(lib, o, np.tile(pcm, (2, 1)))


def test_unabhaengige_kanaele_verworfen(lib):
    rng = np.random.default_rng(4)
    x = _rauschen(rng, 200 * 1024)
    x[50 * 1024:120 * 1024] *= 6.0
    vergleichen(lib, _pcm(x), 0)


def test_taub(lib):
    rng = np.random.default_rng(6)
    b = 1024
    x = _rauschen(rng, 200 * b)
    x[50 * b:190 * b] += _quelle(rng, 140 * b, 5e-6, 8000.0)
    pcm = _pcm(x)
    o = lib.neu()
    lib.taub(o, 1)
    assert len(c_lauf(lib, o, pcm)) == 0
    lib.taub(o, 0)                                       # noch 0,3 s Nachhall, dann wieder da
    assert len(c_lauf(lib, o, pcm, 200 * b / RATE)) >= 1


def test_einstellungen(lib):
    o = lib.neu()
    assert lib.wert(o, b"on_db10", 120) == 0 and lib.wert(o, b"seite", -1) == 0
    for name, v in ((b"on_db10", -1), (b"on_db10", 601), (b"fenster", 0), (b"fenster", 201), (b"seite", 0), (b"quatsch", 1)):
        assert lib.wert(o, name, v) < 0, name
    for db in (0, 30, 90, 200, 600):
        assert abs(lib.faktor(db) / 65536 / 10 ** (db / 100) - 1) < 1e-3
    for x in np.linspace(-1.2, 1.2, 97):
        soll = np.degrees(np.arcsin(np.clip(x, -1, 1)))
        assert abs(lib.asin_mgrad(int(x * 2 ** 30)) / 1000 - soll) < 0.05


def test_pegel_gleich(lib):
    rng = np.random.default_rng(7)
    for lsb in (1.0, 100.0, 10000.0):
        p = np.ascontiguousarray(_pcm(rng.normal(0, lsb, (1024, 2))))
        assert lib.pegel(p.ctypes.data) == int(Ortung(Config.neutral().ortung).kern.level(p, 6))
