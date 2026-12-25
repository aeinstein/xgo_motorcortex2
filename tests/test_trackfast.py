"""Tracker im C++-Kern (xgonav/native/trackfast.cpp) gegen den Python-Weg in tracker.py, bitgleich.

Nimmt libxgofast.so (XGONAV_FASTLIB), sonst wird trackfast.cpp allein mit g++ gebaut; ohne beides übersprungen."""
import ctypes
import dataclasses
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from xgonav import fastlib, tracker  # noqa: E402
from xgonav.config import TrackerCfg  # noqa: E402
from xgonav.detector import Detection  # noqa: E402
from xgonav.tracker import Tracker, TrackKern  # noqa: E402


@pytest.fixture(scope="module")
def lib(tmp_path_factory):
    L = fastlib.load()
    if L is not None and hasattr(L, "trk_abi"):
        return L
    if not shutil.which("g++"):
        pytest.skip("C++-Kern nicht gebaut und kein g++")
    so = tmp_path_factory.mktemp("track") / "track.so"
    subprocess.run(["g++", "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror", "-ffp-contract=off", "-fPIC", "-shared",
                    str(ROOT / "xgonav" / "native" / "trackfast.cpp"), "-o", str(so)], check=True)
    return ctypes.CDLL(str(so))


def _paar(lib, **kw):
    py, cc = (Tracker(TrackerCfg(native=False, **kw), (640, 480)) for _ in range(2))
    assert py.kern is None and lib.trk_abi() == tracker._TRK_ABI
    cc.kern = TrackKern(lib)
    return py, cc


def _stand(tr):
    ids = {t.id: k for k, t in enumerate(tr.tracks)}       # Kennungen zählen über alle Tracker
    return [{**dataclasses.asdict(t), "id": ids[t.id]} for t in tr.tracks]


@pytest.mark.parametrize("seed", range(6))
def test_wie_python(lib, seed):
    """Wackelnde Kamera, laufende Personen und Möbel, auch halb aus dem Bild, mit Ausfällen und Fehlalarmen."""
    rng = np.random.default_rng(seed)
    py, cc = _paar(lib)
    n = int(rng.integers(1, 9))
    c, v = rng.uniform((-40, 100), (680, 400), (n, 2)), rng.normal(0, 90, (n, 2))
    g, kl = rng.uniform((25, 40), (220, 420), (n, 2)), rng.choice(["person", "chair", "dog"], n)
    now, treffer, gross = 0.0, 0, 0
    for bild in range(400):
        dt = 0.0 if bild % 97 == 0 else float(rng.uniform(0.03, 0.06))
        now += dt
        A = np.eye(3) + rng.normal(0, (0.004, 0.004, 4.0), (3, 3))
        A[2] = (rng.normal(0, 1e-5), rng.normal(0, 1e-5), 1.0)
        c += v * dt
        if bild % 60 == 59:
            v = rng.normal(0, 90, (n, 2))
        for t in (py, cc):
            t.predict(A, dt)
        if bild % 5 == 0:
            dets = [Detection(tuple(np.clip([*(c[i] - g[i] / 2 + rng.normal(0, 4, 2)), *(c[i] + g[i] / 2 + rng.normal(0, 4, 2))],
                                            0, (640, 480, 640, 480)).tolist()), str(kl[i]), float(rng.uniform(0.35, 1)),
                              *((None, None), (None, 0.2), ("Kerk", 0.6))[int(rng.integers(0, 3))])
                    for i in range(n) if rng.random() < 0.8]
            dets += [Detection((*p, *(p + rng.uniform(5, 90))), "person", 0.4)
                     for p in rng.uniform(0, 380, (int(rng.integers(0, 3)), 2)).tolist() for p in [np.array(p)]]
            lag = float(rng.uniform(0, 0.3))
            for t in (py, cc):
                t.update(dets, now, lag)
        else:
            for t in (py, cc):
                t.prune(now)
        a, b = _stand(py), _stand(cc)
        assert a == b, bild
        gross = max(gross, len(a))
        treffer += sum(t["hits"] > 1 for t in a)
    assert treffer > 100 and gross >= n


def test_eindeutig_und_gleichstand(lib):
    """Zwei gleiche Erkennungen auf einer Spur: genau eine trifft, die andere wird eine neue Spur."""
    d = Detection((100, 100, 200, 300), "person", 0.9)
    for tr in _paar(lib):
        tr.update([d], 0.0)
        tr.update([d, dataclasses.replace(d, conf=0.5)], 0.1)
        assert [t.hits for t in tr.tracks] == [2, 1]
        assert tr.tracks[0].conf == 0.7                    # bei Gleichstand gewinnt die spätere, wie bisher
        tr.update([dataclasses.replace(d, cls="dog")], 0.2)
        assert [t.cls for t in tr.tracks] == ["person", "person", "dog"]


def test_leer(lib):
    for tr in _paar(lib):
        tr.predict(np.eye(3), 0.04)
        tr.update([], 0.0)
        tr.update([Detection((100, 100, 200, 300), "person", 0.9)], 0.0)
        tr.update([], 0.1)
        assert len(tr.tracks) == 1 and tr.tracks[0].hits == 1


def test_abschalten():
    assert Tracker(TrackerCfg(native=False), (640, 480)).kern is None
