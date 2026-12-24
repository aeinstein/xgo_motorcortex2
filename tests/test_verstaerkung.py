"""Verstärkung umschalten im Kamera-Kern (xgonav/native/verstaerkung.h, bild_werte in linsefast.cpp). Braucht g++."""
import ctypes
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from xgonav import camera  # noqa: E402
from xgonav.config import CameraCfg, Config  # noqa: E402

NATIVE = ROOT / "xgonav" / "native"
PROBE = """
#include "verstaerkung.h"
extern "C" void* neu(const GainCfg* g) { auto* s = new GainSwitch; s->cfg = *g; return s; }
extern "C" double schritt(void* s, double t, double m, double a, double ist, double soll) {
    double z = 0;
    return static_cast<GainSwitch*>(s)->schritt(t, m, a, ist, soll, &z) ? z : -1.0;   // -1 = bleibt
}
"""


@pytest.fixture(scope="module")
def kern(tmp_path_factory):
    if not shutil.which("g++"):
        pytest.skip("kein g++")
    d = tmp_path_factory.mktemp("gain")
    (d / "probe.cpp").write_text(PROBE, encoding="utf-8")
    subprocess.run(["g++", "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror", "-fPIC", "-shared", f"-I{NATIVE}",
                    str(d / "probe.cpp"), str(NATIVE / "linsefast.cpp"), "-o", str(d / "probe.so")], check=True)
    lib = ctypes.CDLL(str(d / "probe.so"))
    dbl, vp = ctypes.c_double, ctypes.c_void_p
    lib.neu.restype, lib.neu.argtypes = vp, [vp]
    lib.schritt.restype, lib.schritt.argtypes = dbl, [vp] + [dbl] * 5
    lib.bild_werte.restype = None
    lib.bild_werte.argtypes = [vp] + [ctypes.c_int] * 4 + [vp, vp]
    return lib


def _schalter(kern, **kw):
    cfg = CameraCfg(**{"gain_switch": True, "analogue_gain": 16.0, **kw})
    s = kern.neu(ctypes.byref(camera.gain_cfg(cfg, 4.0)))

    def u(t, m, a, ist, soll):
        z = kern.schritt(s, t, m, a, ist, soll)
        return None if z < 0 else z
    return u


def test_umschalten(kern):
    """Hell bei 16 -> Automatik, Automatik am Anschlag und dunkel -> 16; Sperre, Handwert ruht."""
    u = _schalter(kern)
    assert u(0.0, 110, 0.0, 16.0, 16.0) is None                    # normal hell: bleibt
    assert u(1.0, 110, 0.06, 16.0, 16.0) is None                   # ausgefressen, erst 2 s abwarten
    assert u(2.9, 110, 0.06, 16.0, 16.0) is None
    assert u(3.0, 110, 0.06, 16.0, 16.0) == 0.0                    # -> Automatik
    assert u(4.0, 60, 0.0, 8.0, 0.0) is None and u(7.0, 60, 0.0, 8.0, 0.0) is None   # Sperre 5 s
    assert u(8.5, 60, 0.0, 8.0, 0.0) is None
    assert u(10.5, 60, 0.0, 8.0, 0.0) == 16.0                      # am Anschlag und dunkel -> fest
    assert u(20.0, 125, 0.0, 16.0, 16.0) is None
    assert u(22.0, 125, 0.0, 16.0, 16.0) == 0.0                    # Mittel zu hell
    for t in range(30, 60):
        assert u(float(t), 85, 0.0, 8.0, 0.0) is None              # Auto bei 8 mit 85: kein Flattern
        assert u(float(t), 60, 0.0, 5.0, 0.0) is None              # nicht am Anschlag: bleibt Automatik
    assert u(70.0, 200, 0.5, 4.0, 4.0) is None and u(80.0, 200, 0.5, 4.0, 4.0) is None   # Handwert: ruht


def test_unterbrochen_und_aus(kern):
    u = _schalter(kern)
    assert u(0.0, 130, 0.0, 16.0, 16.0) is None and u(1.5, 100, 0.0, 16.0, 16.0) is None
    assert u(2.5, 130, 0.0, 16.0, 16.0) is None                    # Bedingung war weg: neu zählen
    assert u(4.5, 130, 0.0, 16.0, 16.0) == 0.0
    aus = _schalter(kern, gain_switch=False)
    assert all(aus(float(t), 250, 1.0, 16.0, 16.0) is None for t in range(10))


def test_bild_werte_wie_numpy(kern):
    rng = np.random.default_rng(5)
    m, a = ctypes.c_double(), ctypes.c_double()
    for h, w, rand in ((480, 640, 0), (480, 640, 32), (61, 83, 5)):
        voll = rng.integers(0, 256, (h, w * 3 + rand), np.uint8)   # mit Zeilenrand (stride > 3 w)
        img = voll[:, :w * 3].reshape(h, w, 3) if rand == 0 else np.lib.stride_tricks.as_strided(
            voll, (h, w, 3), (voll.strides[0], 3, 1))
        s = img[::8, ::8]
        kern.bild_werte(voll.ctypes.data, w, h, voll.strides[0], 250, ctypes.byref(m), ctypes.byref(a))
        assert m.value == pytest.approx(s.mean(), abs=1e-9)
        assert a.value == pytest.approx((s.max(axis=2) >= 250).mean(), abs=1e-12)


def test_gain_cfg_layout():
    assert ctypes.sizeof(camera._GainCfg) == 72 and camera._GainCfg.sat.offset == 64
    g = camera.gain_cfg(CameraCfg(analogue_gain=0.0, gain_switch=True), 4.0)
    assert g.fest == 16.0 and g.mess_s == 0.25 and g.an == 1       # Start mit Automatik: fest bleibt 16
    assert camera.gain_cfg(Config.neutral().camera, 4.0).an == 0


class _Lib:
    """cam_get mit einem Umschalten im ersten Bild."""
    def __init__(self):
        self.n = 0

    def cam_get(self, h, ms, out, stride, md):
        m = md._obj
        m.ts_ns, m.gain, m.luma, m.hell, m.wechsel = 10**9 + self.n, 16.0, 146.04, 0.085, int(self.n == 0)
        self.n += 1
        return 1

    def cam_gain_soll(self, h):
        return 0.0


def test_python_zieht_sollwert_nach():
    import time
    src = camera.PiCameraSource(CameraCfg(width=16, height=16, analogue_gain=16.0))
    src._nlib, src._nat, src._meta, src._lens_id, src._zeiten_t = _Lib(), 1, camera._CamMeta(), None, time.monotonic()
    assert src._grab_native() and src.gain == 0.0
    assert src._latest.meta["luma"] == 146.0 and src._latest.meta["gain"] == 16.0
    src.cfg.analogue_gain = 4.0                                    # Handwert; ohne Wechsel rührt ihn niemand an
    assert src._grab_native() and src.gain == 4.0
