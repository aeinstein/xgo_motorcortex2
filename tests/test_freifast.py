"""Freiraum aus den Netzzeilen im C++-Kern (xgonav/native/freifast.cpp) gegen freespace.py/floornet.py, bitgleich.

Nimmt libxgofast.so (XGONAV_FASTLIB), sonst wird freifast.cpp allein mit g++ gebaut; ohne beides übersprungen."""
import ctypes
import math
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from xgonav import fastlib, freespace  # noqa: E402
from xgonav.config import Config  # noqa: E402
from xgonav.floornet import NCOLS  # noqa: E402
from xgonav.freespace import FreeSpaceEstimator, FreeSpaceWorker, FreiKern  # noqa: E402
from xgonav.geometry import CamGeometry  # noqa: E402

# Mit AVX-512 rechnet numpy arctan2/tan selbst, im letzten Bit anders als die libm (siehe test_navfast.py)
_x = np.linspace(-3.0, 3.0, 4001)
LIBM = (np.array_equal(np.tan(_x), [math.tan(v) for v in _x])
        and np.array_equal(np.arctan2(_x, 310.0), [math.atan2(v, 310.0) for v in _x]))


@pytest.fixture(scope="module")
def lib(tmp_path_factory):
    L = fastlib.load()
    if L is not None and hasattr(L, "frei_abi"):
        return L
    if not shutil.which("g++"):
        pytest.skip("C++-Kern nicht gebaut und kein g++")
    so = tmp_path_factory.mktemp("frei") / "frei.so"
    subprocess.run(["g++", "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror", "-ffp-contract=off", "-fPIC", "-shared",
                    str(ROOT / "xgonav" / "native" / "freifast.cpp"), "-o", str(so)], check=True)
    return ctypes.CDLL(str(so))


class _Netz:
    def __init__(self):
        self.rows = None

    def run(self, _):
        return self.rows


def _paar(lib, n, geo, **kw):
    cfg = Config().freespace
    for k, v in kw.items():
        setattr(cfg, k, v)
    cfg.native = False
    w = []
    for _ in range(2):
        w.append(FreeSpaceWorker(FreeSpaceEstimator(cfg, (640, 480), geo), _Netz(), net_smooth_n=n))
    w[1].kern, w[1].smooth = FreiKern(lib, w[1].est, n), None
    assert w[0].kern is None and lib.frei_abi() == freespace._FREI_ABI
    return w


def _gleich(a, b):
    if LIBM:
        return np.array_equal(a, b, equal_nan=True)
    return np.allclose(a, b, rtol=0, atol=1e-4, equal_nan=True)


def _vergleich(w, rows, *a):
    fs = []
    for x in w:
        x.net.rows = rows.copy()
        fs.append(x.compute(FreeSpaceWorker.job(None, *a)))
    p, c = fs
    assert not w[0].blind and not w[1].blind
    assert p.columns.dtype == c.columns.dtype == np.float32 and p.net_rows.dtype == c.net_rows.dtype
    assert _gleich(p.net_rows, c.net_rows) and _gleich(p.columns, c.columns) and _gleich(p.sectors, c.sectors)
    assert (p.horizon_row, p.pitch_dev, p.pose, p.odo, p.valid, p.src) == (c.horizon_row, c.pitch_dev, c.pose, c.odo,
                                                                           c.valid, c.src)
    assert (p.net_rows_raw is None) == (c.net_rows_raw is None)
    return p


@pytest.mark.parametrize("n", [0, 2, 3, 4, 6])
@pytest.mark.parametrize("rand", [0, 26])
def test_fahrt_wie_python(lib, n, rand):
    """Zufällige Fahrten: Drehen, Nicken, Rollen, wechselnde Kamerahöhe, Zacken, Pausen, Posensprünge, ohne Pose."""
    rng = np.random.default_rng(100 * n + rand)
    geo = CamGeometry.from_cfg(Config())
    w = _paar(lib, n, geo, rand_rechts_px=rand)
    x = y = th = t = 0.0
    geglaettet = 0
    basis = 300 + 60 * np.sin(np.arange(NCOLS) / 9.0)
    for k in range(400):
        t += 1 / 12 if rng.random() > 0.03 else 0.7
        dreh, v = rng.normal(0, 0.12), rng.uniform(-0.01, 0.04)
        th += dreh
        x, y = x + v * math.cos(th), y + v * math.sin(th)
        if rng.random() < 0.02:
            x += 0.5
        geo.body_height_mm = 85.0 + 10 * math.sin(k / 30)
        basis = np.clip(np.roll(basis, int(rng.integers(-2, 3))) + rng.normal(0, 3, NCOLS), 215, 479)
        rows = basis.astype(np.float32)
        rows[rng.integers(0, NCOLS, 4)] = rng.uniform(215, 479, 4)
        pose = None if rng.random() < 0.03 else (x, y, th)
        fs = _vergleich(w, rows, rng.normal(0, 0.04), pose, t, rng.normal(0, 2.0) if k % 5 else 0.0, (1.0, 2.0, 3.0))
        geglaettet += not np.array_equal(fs.net_rows[:70], rows[:70])
        if k == 200:
            for q in w:
                q.reset()
    # n = 2: bei zwei gültigen Werten fällt der ältere weg, es bleibt immer die aktuelle Ausgabe
    assert geglaettet > 300 if n > 2 else geglaettet == 0


def test_ohne_geometrie_und_alles_rand(lib):
    rows = np.linspace(215, 479, NCOLS, dtype=np.float32)
    _vergleich(_paar(lib, 3, None), rows, 0.0, (0.0, 0.0, 0.0), 1.0, 2.0)
    fs = _vergleich(_paar(lib, 3, CamGeometry.from_cfg(Config()), rand_rechts_px=640), rows, 0.0, (0.0, 0.0, 0.0), 1.0)
    assert fs.sectors == [0.0] * 5                             # ganz unbekannt gilt nicht als frei


def test_ungueltige_zeilen_machen_blind(lib):
    for wert in (np.nan, np.inf):
        w = _paar(lib, 3, CamGeometry.from_cfg(Config()))[1]
        w.net.rows = np.full(NCOLS, 300.0, np.float32)
        w.net.rows[7] = wert
        assert w.compute(FreeSpaceWorker.job(None, 0.0)) is None and w.blind


def test_layout_und_auswahl(monkeypatch):
    assert ctypes.sizeof(freespace._FreiJob) == 152 and freespace._FreiJob.h.offset == 24
    monkeypatch.setattr(fastlib, "load", lambda *a: None)
    w = FreeSpaceWorker(FreeSpaceEstimator(Config().freespace, (640, 480)), _Netz(), net_smooth_n=3)
    assert w.kern is None and w.smooth is not None             # ohne Kern rechnet Python
