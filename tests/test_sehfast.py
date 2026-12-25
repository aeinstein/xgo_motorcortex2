"""Objekt- und Gesichtserkennung in C++ (xgonav/native/sehfast.cpp) gegen die früheren Wege über cv2 und das
Python-Paket ncnn. Ohne gebaute Bibliothek übersprungen (make -C xgonav/native seh; XGONAV_SEHLIB=<Datei>)."""
import sys
from pathlib import Path

import cv2
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from xgonav import sehfast  # noqa: E402
from xgonav.config import DetectorCfg, GesichtCfg  # noqa: E402
from xgonav.detector import COCO, YoloNcnn, YoloOnnx  # noqa: E402
from xgonav.gesicht import SEITE, VORLAGE, Gesichter, GesichtFehler, kopf_box  # noqa: E402

L = sehfast.lib()
pytestmark = pytest.mark.skipif(L is None, reason="libxgoseh.so nicht gebaut (make -C xgonav/native seh)")
M = ROOT / "models"
YOLO, YUNET, NETZ, YUNET_ONNX = (M / "yolo11n_256_ncnn", M / "yunet_ncnn", M / "mobilefacenet_ncnn",
                                 M / "face_detection_yunet_2023mar.onnx")


def braucht(*pfade):
    return pytest.mark.skipif(not all(p.exists() for p in pfade), reason="Modelle fehlen")


def _bild(rng, h, w):
    """Weiche Flächen mit Kanten und Rauschen."""
    b = cv2.resize(rng.integers(0, 256, (h // 24 + 2, w // 24 + 2, 3), np.uint8), (w, h), interpolation=cv2.INTER_CUBIC)
    for _ in range(6):
        x, y = int(rng.integers(0, w)), int(rng.integers(0, h))
        cv2.rectangle(b, (x, y), (x + w // 4, y + h // 3), tuple(int(v) for v in rng.integers(0, 256, 3)), -1)
    return cv2.add(b, rng.integers(0, 12, b.shape, np.uint8))


def _ref_yolo(klassen, conf=0.35):
    y = YoloOnnx.__new__(YoloOnnx)
    y.cfg = DetectorCfg(conf=conf, classes=klassen)
    y._set_names(COCO)
    return y


# ---------------------------------------------------------------- YOLO
@pytest.mark.parametrize("klassen", [[], ["person", "chair", "couch", "dog"]])
def test_yolo_auswertung_wie_python(klassen):
    rng = np.random.default_rng(3)
    y = _ref_yolo(klassen)
    maske = np.zeros(80, np.uint8)
    maske[sorted(y.allowed or [])] = 1
    treffer = 0
    for _ in range(60):
        n = 1344
        out = np.zeros((84, n), np.float32)
        out[:2] = rng.uniform(10, 246, (2, n))
        out[2:4] = rng.uniform(5, 120, (2, n))
        out[4:] = rng.uniform(0, 0.3, (80, n))
        hot = rng.choice(n, 120, replace=False)
        for _ in range(2):
            out[4 + rng.choice([0, 0, 0, 16, 56, 57, 60], 120), hot] = rng.uniform(0.3, 0.95, 120)
        ref = y._post(out[None], 0.4, 0, 32, 640, 480)
        z = np.empty((300, 6), np.float32)
        m = L.yolo_post(out.ctypes.data, n, 80, maske.ctypes.data if klassen else None, 0.35, 0.45, 0.4, 0, 32, 640,
                        480, z.ctypes.data, 300)
        assert [(COCO[int(d[5])], tuple(d[:4].tolist()), float(d[4])) for d in z[:m]] == \
               [(d.cls, tuple(float(v) for v in d.box), d.conf) for d in ref]
        treffer += m
    assert treffer > 500


@braucht(YOLO)
def test_yolo_netz_wie_python_ncnn():
    """Dasselbe ncnn aus Python: gleiche Boxen (niedrige Schwelle, damit auch Prüfbilder Treffer haben)."""
    ncnn = pytest.importorskip("ncnn")
    cfg = DetectorCfg(model=str(YOLO), conf=0.02, classes=[])
    neu, ref = YoloNcnn(cfg), _ref_yolo([], 0.02)
    net = ncnn.Net()
    net.opt.num_threads, net.opt.lightmode = 2, True
    assert net.load_param(str(YOLO / "model.ncnn.param")) == 0 and net.load_model(str(YOLO / "model.ncnn.bin")) == 0
    rng = np.random.default_rng(5)
    treffer = 0
    for h, w in ((480, 640), (480, 640), (720, 1280), (300, 200)):
        b = _bild(rng, h, w)
        r, nw, nh, px, py = ref_box = neu._letterbox(w, h)
        m = ncnn.Mat.from_pixels_resize(b, ncnn.Mat.PixelType.PIXEL_BGR2RGB, w, h, nw, nh)
        m = ncnn.copy_make_border(m, py, 256 - nh - py, px, 256 - nw - px, ncnn.BorderType.BORDER_CONSTANT, 114.0)
        m.substract_mean_normalize([], [1 / 255.0] * 3)
        ex = net.create_extractor()
        ex.input("in0", m)
        _, out = ex.extract("out0")
        soll, ist = ref._post(np.asarray(out)[None], r, px, py, w, h), neu(b)
        assert [d.cls for d in ist] == [d.cls for d in soll], ref_box
        assert np.allclose([d.box for d in ist], [d.box for d in soll], atol=0.05)
        assert np.allclose([d.conf for d in ist], [d.conf for d in soll], atol=1e-3)
        treffer += len(ist)
    assert treffer > 0


@braucht(YOLO)
def test_yolo_ausschnitt_ohne_kopie():
    neu = YoloNcnn(DetectorCfg(model=str(YOLO), conf=0.02, classes=[]))
    b = _bild(np.random.default_rng(6), 480, 640)
    assert neu(b[40:400, 30:500]) == neu(b[40:400, 30:500].copy())


# ---------------------------------------------------------------- Ausrichten
def test_ausrichten_wie_opencv():
    """LMEDS samt Zufallsfolge und warpAffine nachgebaut: die gespeicherten Merkmale (.npy) bleiben gültig."""
    rng = np.random.default_rng(7)
    b = _bild(rng, 300, 320)
    gleich, schlimm = 0, 0
    for i in range(200):
        s, a = rng.uniform(0.3, 2.5), rng.uniform(-0.6, 0.6)
        R = s * np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
        p = (VORLAGE @ R.T + rng.uniform(-20, 150, 2) + rng.normal(0, 2.0 * s, (5, 2))).astype(np.float32)
        A, _ = cv2.estimateAffinePartial2D(p, VORLAGE, method=cv2.LMEDS)
        ref = cv2.warpAffine(b, A, (SEITE, SEITE), borderValue=0)
        d = np.abs(sehfast.ausrichten(L, b, p).astype(int) - ref)
        gleich += d.max() <= 1
        schlimm = max(schlimm, float(d.mean()))
    assert gleich >= 196 and schlimm < 0.5, (gleich, schlimm)


def test_ausrichten_bildet_vorlage_ab():
    muster = np.zeros((SEITE, SEITE, 3), np.uint8)
    cv2.circle(muster, (38, 52), 6, (255, 255, 255), -1)
    cv2.rectangle(muster, (40, 85), (72, 95), (0, 0, 255), -1)
    gross = np.zeros((400, 400, 3), np.uint8)              # dasselbe Muster doppelt so groß, verschoben
    gross[50:50 + 2 * SEITE, 30:30 + 2 * SEITE] = cv2.resize(muster, None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST)
    al = sehfast.ausrichten(L, gross, VORLAGE * 2 + (30, 50))
    assert np.mean(np.abs(al.astype(int) - muster)) < 8


def test_ausrichten_unbrauchbar():
    b = np.zeros((50, 50, 3), np.uint8)
    assert sehfast.ausrichten(L, b, np.full((5, 2), 7.0)) is None        # alle Punkte aufeinander
    assert sehfast.ausrichten(L, b, np.full((5, 2), np.nan)) is None


# ---------------------------------------------------------------- YuNet und MobileFaceNet
@braucht(YUNET, NETZ, YUNET_ONNX)
@pytest.mark.skipif(not hasattr(cv2, "FaceDetectorYN") or int(cv2.__version__.split(".")[1]) < 8, reason="OpenCV < 4.8")
@pytest.mark.parametrize("hw", [(320, 320), (200, 151), (90, 60), (480, 640), (417, 333)])
def test_yunet_wie_opencv(hw):
    """Niedrige Schwelle: auch Prüfbilder ohne Gesicht geben Kandidaten."""
    netze = sehfast.Gesichtsnetze(str(YUNET), str(NETZ), 0.02, 2)
    alt = cv2.FaceDetectorYN.create(str(YUNET_ONNX), "", (320, 320), 0.02, 0.3, 5)
    rng = np.random.default_rng(hw[0])
    treffer = 0
    for _ in range(4):
        b = _bild(rng, *hw)
        k = min(1.0, 320 / max(hw))
        img = b if k == 1 else cv2.resize(b, (round(hw[1] * k), round(hw[0] * k)), interpolation=cv2.INTER_AREA)
        alt.setInputSize((img.shape[1], img.shape[0]))
        _, ref = alt.detect(img)
        ref = np.empty((0, 15)) if ref is None else ref
        ist = netze.finden(b)
        assert len(ist) == len(ref)
        for (box, p, g), f in zip(ist, ref):
            assert np.allclose(box, f[:4] / k, atol=0.5) and np.allclose(p.ravel(), f[4:14] / k, atol=0.5)
            assert g == pytest.approx(float(f[14]), abs=5e-3)
        treffer += len(ist)
    assert treffer > 0


@braucht(YUNET, NETZ)
def test_merkmal_wie_python_ncnn():
    ncnn = pytest.importorskip("ncnn")
    netze = sehfast.Gesichtsnetze(str(YUNET), str(NETZ), 0.7, 2)
    net = ncnn.Net()
    net.opt.lightmode = True
    assert net.load_param(str(NETZ / "model.ncnn.param")) == 0 and net.load_model(str(NETZ / "model.ncnn.bin")) == 0
    al = _bild(np.random.default_rng(9), SEITE, SEITE)
    m = ncnn.Mat.from_pixels(al, ncnn.Mat.PixelType.PIXEL_BGR2RGB, SEITE, SEITE)
    m.substract_mean_normalize([127.5] * 3, [1 / 127.5] * 3)
    ex = net.create_extractor()
    ex.input("in0", m)
    _, out = ex.extract("out0")
    a, b = np.asarray(out).ravel(), netze.merkmal(al)
    assert float(a @ b / np.linalg.norm(a) / np.linalg.norm(b)) > 0.99999


@braucht(YUNET, NETZ)
def test_gesichter_mit_echten_netzen(tmp_path):
    g = Gesichter(GesichtCfg(model=str(NETZ), det_model=str(YUNET), dir=str(tmp_path)))
    assert g.start()
    v = g._merkmal(np.full((SEITE, SEITE, 3), 128, np.uint8))
    assert v.shape == (512,) and abs(float(np.linalg.norm(v)) - 1.0) < 1e-4
    with pytest.raises(GesichtFehler):
        g.anlernen(np.full((300, 300, 3), 128, np.uint8), "leer")     # graues Bild: kein Gesicht


@braucht(YUNET, NETZ)
def test_pruefen_wie_python(tmp_path):
    """ges_pruefen (ein Aufruf) gegen den Python-Weg; niedrige Schwelle, damit auch Prüfbilder Gesichter haben."""
    g = Gesichter(GesichtCfg(model=str(NETZ), det_model=str(YUNET), dir=str(tmp_path), det_conf=0.02, min_face_px=12.0))
    assert g.start()
    rng = np.random.default_rng(11)
    z = rng.normal(0, 1, (9, 512)).astype(np.float32)
    z /= np.linalg.norm(z, axis=1, keepdims=True)
    assert g.pruefen(_bild(rng, 480, 640), (0, 0, 300, 400)) is None                     # niemand angelernt
    treffer, namen = 0, set()
    for i in range(40):
        b = _bild(rng, 480, 640)
        if i % 5 == 0:                                      # andere Namen: Tafel neu
            g.merkmale = {"A": z[:4], "B": z[4:5], "C": z[5:]} if i % 10 else {"D": z[2:]}
        x, y = rng.uniform(-30, 500), rng.uniform(-30, 300)
        box = (x, y, x + rng.uniform(5, 400), y + rng.uniform(5, 450))
        soll = g._pruefen_python(b, box)
        if soll is not None and i % 3 == 0:                 # diese Person „anlernen“: sicher erkannt
            x1, y1, x2, y2 = kopf_box(box, 640, 480)
            aus = b[y1:y2, x1:x2]
            f = max((f for f in g._finden(aus) if f[0][2] >= 12.0), key=lambda f: f[0][2] * f[0][3])
            v = g._merkmal(g._ausrichten(aus, f[1]))
            g.merkmale = {**g.merkmale, "Neu": v[None]}
            soll = g._pruefen_python(b, box)
        ist = g.pruefen(b, box)
        assert (ist is None) == (soll is None), i
        if soll is not None:
            assert ist[0] == soll[0] and ist[1] == pytest.approx(soll[1], abs=1e-4)
            treffer += 1
            namen.add(ist[0])
    assert treffer > 10 and {None, "Neu"} <= namen


def test_fehlende_modelle(tmp_path):
    with pytest.raises(FileNotFoundError):
        sehfast.Yolo(str(tmp_path), 256, 1, 80, None)
    (tmp_path / "model.ncnn.param").write_text("kaputt")
    (tmp_path / "model.ncnn.bin").write_bytes(b"")
    with pytest.raises(RuntimeError):
        sehfast.Yolo(str(tmp_path), 256, 1, 80, None)
    assert not Gesichter(GesichtCfg(det_model=str(tmp_path / "fehlt"), dir=str(tmp_path))).start()
