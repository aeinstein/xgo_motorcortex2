"""Anbindung an native/libxgoseh.so (sehfast.cpp, ncnn): YOLO, YuNet und MobileFaceNet in C++.

Bauen: tools/build_ncnn.sh, dann `make -C xgonav/native seh`. XGONAV_SEHLIB lädt eine andere Datei. Fehlt die
Bibliothek, nimmt der Detektor das ONNX-Modell ([detector] fallback_model), die Gesichtserkennung ist aus.
Ein Objekt nie aus zwei Threads zugleich aufrufen; während jedes Aufrufs ist das GIL frei."""
from __future__ import annotations

import ctypes
import os

import numpy as np

from . import fastlib

_ABI = 2
MAX_BOXEN = 300
MAX_GESICHTER = 5            # wie top_k von cv2.FaceDetectorYN bisher
SEITE = 112
MERKMALE = 512

_P, _I, _F, _D, _S = ctypes.c_void_p, ctypes.c_int, ctypes.c_float, ctypes.c_double, ctypes.c_char_p
_SIG = {
    "yolo_new": (_P, [_S, _S, _I, _I]),
    "yolo_free": (None, [_P]),
    "yolo_run": (_I, [_P, _P, _I, _I, _I, _I, _P, _F, _F, _P, _I]),
    "yolo_post": (_I, [_P, _I, _I, _P, _F, _F, _D, _I, _I, _I, _I, _P, _I]),
    "ges_new": (_P, [_S, _S, _S, _S, _F, _I]),
    "ges_free": (None, [_P]),
    "ges_finden": (_I, [_P, _P, _I, _I, _I, _P, _I]),
    "ges_ausrichten": (_I, [_P, _I, _I, _I, _P, _P]),
    "ges_merkmal": (_I, [_P, _P, _P]),
    "ges_pruefen": (_I, [_P, _P, _I, _I, _I, _P, _D, _P, _I, _P]),
}


def lib():
    """Bibliothek mit gesetzten Signaturen oder None (Grund im Log)."""
    L = fastlib.load(fastlib.SEH_PATH)
    if not fastlib.check_abi(L, "seh_abi", _ABI, fastlib.SEH_PATH):
        return None
    for name, (res, arg) in _SIG.items():
        f = getattr(L, name)
        f.restype, f.argtypes = res, arg
    return L


def _bibliothek():
    L = lib()
    if L is None:
        raise RuntimeError(f"{fastlib.SEH_PATH} fehlt oder passt nicht (make -C xgonav/native seh)")
    return L


def _dateien(ordner: str) -> tuple[bytes, bytes]:
    """Exportordner (model.ncnn.param/.bin) oder direkt die .param -> beide Pfade."""
    param = ordner if ordner.endswith(".param") else os.path.join(ordner, "model.ncnn.param")
    binf = param[:-6] + ".bin"
    for f in (param, binf):
        if not os.path.isfile(f):
            raise FileNotFoundError(f)
    return os.fsencode(param), os.fsencode(binf)


def _bild(bgr: np.ndarray) -> np.ndarray:
    """uint8 BGR mit dichten Pixeln; Zeilen dürfen Abstand haben (Ausschnitte ohne Kopie)."""
    if bgr.dtype != np.uint8 or bgr.ndim != 3 or bgr.shape[2] != 3 or not bgr.size:
        raise ValueError(f"BGR-Bild erwartet, nicht {bgr.shape} {bgr.dtype}")
    if bgr.strides[1:] != (3, 1) or bgr.strides[0] < 3 * bgr.shape[1]:
        bgr = np.ascontiguousarray(bgr)
    return bgr


class Yolo:
    def __init__(self, ordner: str, seite: int, threads: int, klassen: int, erlaubt: set[int] | None):
        self._h = None
        self._lib = _bibliothek()
        self._nc = klassen
        self._erlaubt = None
        if erlaubt is not None:
            self._erlaubt = np.zeros(klassen, np.uint8)
            self._erlaubt[sorted(erlaubt)] = 1
        self._out = np.empty((MAX_BOXEN, 6), np.float32)
        self._h = self._lib.yolo_new(*_dateien(ordner), seite, threads)
        if not self._h:
            raise RuntimeError(f"NCNN-Modell {ordner} nicht ladbar")

    def __call__(self, bgr: np.ndarray, conf: float, iou: float) -> np.ndarray:
        """-> (n, 6): x1, y1, x2, y2 im Vollbild, Konfidenz, Klasse; stärkste zuerst."""
        bgr = _bild(bgr)
        h, w = bgr.shape[:2]
        n = self._lib.yolo_run(self._h, bgr.ctypes.data, w, h, bgr.strides[0], self._nc,
                               None if self._erlaubt is None else self._erlaubt.ctypes.data, conf, iou,
                               self._out.ctypes.data, MAX_BOXEN)
        if n < 0:
            raise RuntimeError("YOLO: " + ("Ausgabe passt nicht zur Klassenzahl" if n == -2 else "Rechnen fehlgeschlagen"))
        return self._out[:n].copy()

    def __del__(self):
        if self._h:
            self._lib.yolo_free(self._h)
            self._h = None


class Gesichtsnetze:
    """YuNet (finden) und MobileFaceNet (Merkmale)."""

    def __init__(self, finder: str, netz: str, conf: float, threads: int):
        self._h = None
        self._lib = _bibliothek()
        self._h = self._lib.ges_new(*_dateien(finder), *_dateien(netz), conf, threads)
        if not self._h:
            raise RuntimeError(f"NCNN-Modell {finder} oder {netz} nicht ladbar")

    def finden(self, bgr: np.ndarray) -> list[tuple]:
        """-> [((x, y, w, h), Punkte 5×2, Güte)] in Koordinaten von bgr, bestes zuerst."""
        bgr = _bild(bgr)
        h, w = bgr.shape[:2]
        out = np.empty((MAX_GESICHTER, 15), np.float32)
        n = self._lib.ges_finden(self._h, bgr.ctypes.data, w, h, bgr.strides[0], out.ctypes.data, MAX_GESICHTER)
        if n < 0:
            raise RuntimeError("YuNet: Rechnen fehlgeschlagen")
        return [(tuple(float(v) for v in f[:4]), f[4:14].reshape(5, 2).copy(), float(f[14])) for f in out[:n]]

    def merkmal(self, al: np.ndarray) -> np.ndarray:
        """Ausgerichteter Ausschnitt 112×112 -> 512 Merkmale (nicht normiert)."""
        al = np.ascontiguousarray(al)
        if al.shape != (SEITE, SEITE, 3) or al.dtype != np.uint8:
            raise ValueError(f"112x112 BGR erwartet, nicht {al.shape} {al.dtype}")
        out = np.empty(MERKMALE, np.float32)
        if not self._lib.ges_merkmal(self._h, al.ctypes.data, out.ctypes.data):
            raise RuntimeError("MobileFaceNet: Rechnen fehlgeschlagen")
        return out

    def pruefen(self, bgr: np.ndarray, box, min_px: float, bekannt: np.ndarray) -> tuple[int, float] | None:
        """Personenbox im Vollbild -> (Zeile des ähnlichsten in bekannt, Kosinus); None = kein brauchbares Gesicht.
        bekannt: (n, 512) float32, dicht, normiert."""
        bgr = _bild(bgr)
        h, w = bgr.shape[:2]
        sim = ctypes.c_float()
        i = self._lib.ges_pruefen(self._h, bgr.ctypes.data, w, h, bgr.strides[0], (_D * 4)(*box), min_px,
                                  bekannt.ctypes.data, len(bekannt), ctypes.byref(sim))
        if i < -1:
            raise RuntimeError("Gesicht nicht ausrichtbar" if i == -3 else "Gesichtsprüfung: Rechnen fehlgeschlagen")
        return None if i < 0 else (i, sim.value)

    def ausrichten(self, bgr: np.ndarray, punkte: np.ndarray) -> np.ndarray | None:
        return ausrichten(self._lib, bgr, punkte)

    def __del__(self):
        if self._h:
            self._lib.ges_free(self._h)
            self._h = None


def ausrichten(L, bgr: np.ndarray, punkte: np.ndarray) -> np.ndarray | None:
    """5 Punkte im Bild -> 112×112-Ausschnitt in ArcFace-Lage; None = nicht ausrichtbar."""
    bgr = _bild(bgr)
    p = np.ascontiguousarray(punkte, np.float32).reshape(5, 2)
    out = np.empty((SEITE, SEITE, 3), np.uint8)
    h, w = bgr.shape[:2]
    ok = np.isfinite(p).all() and L.ges_ausrichten(bgr.ctypes.data, w, h, bgr.strides[0], p.ctypes.data, out.ctypes.data)
    return out if ok else None
