// Objekterkennung (YOLO) und Gesichtserkennung (YuNet + MobileFaceNet) über ncnn, eigene Bibliothek libxgoseh.so
// (make -C xgonav/native seh). Anbindung: xgonav/sehfast.py; Aufrufer: detector.YoloNcnn und gesicht.Gesichter.
//
// Braucht nur ncnn, kein OpenCV: Das System-OpenCV am Rider (4.6) kann YuNet nicht laden. Was früher cv2 rechnete
// (NMSBoxes, FaceDetectorYN, INTER_AREA, estimateAffinePartial2D mit LMEDS, warpAffine), ist hier wie in OpenCV 4.10
// nachgebaut, damit Boxen und schon gespeicherte Gesichtsmerkmale gleich bleiben (tests/test_sehfast.py vergleicht).
//
// Nicht wiedereintrittsfähig je Handle: Der Aufrufer ruft ein Handle nie aus zwei Threads zugleich auf.
#include <algorithm>
#include <array>
#include <climits>
#include <cfloat>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <vector>

#include "net.h"

static const int kSehAbi = 2;

#define API extern "C" __attribute__((visibility("default")))

namespace {

bool lade(ncnn::Net& net, const char* param, const char* bin, int threads) {
    net.opt.num_threads = std::max(1, threads);
    net.opt.use_vulkan_compute = false;
    net.opt.lightmode = true;
    return net.load_param(param) == 0 && net.load_model(bin) == 0 && !net.input_indexes().empty() &&
           !net.output_indexes().empty();
}

// ---------------------------------------------------------------- NMS wie cv::dnn::NMSBoxes
template <class T>
struct Kasten { T x, y, w, h; };

template <class T>
float ueberlappung(const Kasten<T>& a, const Kasten<T>& b) {
    const double fa = double(a.w * a.h), fb = double(b.w * b.h);
    if (fa + fb <= double(std::numeric_limits<T>::epsilon())) return 1.f;
    const T x1 = std::max(a.x, b.x), y1 = std::max(a.y, b.y);
    const T w = std::min(a.x + a.w, b.x + b.w) - x1, h = std::min(a.y + a.h, b.y + b.h) - y1;
    const double s = w > 0 && h > 0 ? double(w * h) : 0.0;
    return 1.f - float(1.0 - s / (fa + fb - s));
}

template <class T>
std::vector<int> nms(const std::vector<Kasten<T>>& k, const std::vector<float>& conf, float min_conf, float iou,
                     size_t top = SIZE_MAX) {
    std::vector<int> folge, bleibt;
    for (size_t i = 0; i < conf.size(); i++)
        if (conf[i] > min_conf) folge.push_back(int(i));
    std::stable_sort(folge.begin(), folge.end(), [&](int a, int b) { return conf[a] > conf[b]; });
    if (folge.size() > top) folge.resize(top);
    for (int i : folge) {
        bool frei = true;
        for (int j : bleibt)
            if (ueberlappung(k[i], k[j]) > iou) { frei = false; break; }
        if (frei) bleibt.push_back(i);
    }
    return bleibt;
}

// ---------------------------------------------------------------- YOLO
struct Yolo {
    ncnn::Net net;
    int ein = 0, aus = 0, seite = 256;
};

// v8/v11: out = (4 + nc) Zeilen x n Spalten. Eine Box zählt, wenn ihre beste Klasse über ALLE erlaubt ist und
// >= conf. Schreibt x1, y1, x2, y2, Konfidenz, Klasse je Treffer; Rückgabe: Anzahl.
int auswerten(const float* out, int n, int nc, const uint8_t* erlaubt, float conf, float iou, double r, int px, int py,
              int w0, int h0, float* ziel, int max) {
    std::vector<float> best(n, -FLT_MAX);
    for (int c = 0; c < nc; c++) {                    // erst nur die erlaubten Klassen, zeilenweise (Cache)
        if (erlaubt && !erlaubt[c]) continue;
        const float* z = out + size_t(4 + c) * n;
        for (int i = 0; i < n; i++) best[i] = z[i] > best[i] ? z[i] : best[i];
    }
    const float rf = float(r);
    std::vector<Kasten<float>> xy;
    std::vector<Kasten<double>> versetzt;             // klassenweise NMS über einen Versatz je Klasse
    std::vector<float> confs;
    std::vector<int> cls;
    for (int i = 0; i < n; i++) {
        if (!(best[i] >= conf)) continue;
        int c = 0;
        float v = out[size_t(4) * n + i];
        for (int k = 1; k < nc; k++) {
            const float s = out[size_t(4 + k) * n + i];
            if (s > v) v = s, c = k;
        }
        if (erlaubt && !erlaubt[c]) continue;
        const float cx = out[i], cy = out[n + i], w = out[size_t(2) * n + i], h = out[size_t(3) * n + i];
        const Kasten<float> k{(cx - w / 2 - float(px)) / rf, (cy - h / 2 - float(py)) / rf, w / rf, h / rf};
        xy.push_back(k);
        versetzt.push_back({double(float(double(k.x) + c * 4096.0)), double(float(double(k.y) + c * 4096.0)),
                            double(k.w), double(k.h)});
        confs.push_back(v);
        cls.push_back(c);
    }
    int m = 0;
    for (int i : nms(versetzt, confs, conf, iou)) {
        if (m >= max) break;
        const auto& k = xy[i];
        float* z = ziel + 6 * m++;
        z[0] = std::max(0.f, k.x);
        z[1] = std::max(0.f, k.y);
        z[2] = std::min(float(w0), k.x + k.w);
        z[3] = std::min(float(h0), k.y + k.h);
        z[4] = confs[i];
        z[5] = float(cls[i]);
    }
    return m;
}

// ---------------------------------------------------------------- Verkleinern wie cv::resize INTER_AREA
struct Anteil { int s, d; float a; };

std::vector<Anteil> anteile(int von, int nach) {
    const double m = double(von) / nach;
    std::vector<Anteil> t;
    for (int d = 0; d < nach; d++) {
        const double f1 = d * m, f2 = f1 + m, breite = std::min(m, von - f1);
        int s2 = std::min(int(std::floor(f2)), von - 1), s1 = std::min(int(std::ceil(f1)), s2);
        if (s1 - f1 > 1e-3) t.push_back({s1 - 1, d, float((s1 - f1) / breite)});
        for (int s = s1; s < s2; s++) t.push_back({s, d, float(1.0 / breite)});
        if (f2 - s2 > 1e-3) t.push_back({s2, d, float(std::min(std::min(f2 - s2, 1.0), breite) / breite)});
    }
    return t;
}

void verkleinern(const uint8_t* q, int w, int h, int stride, uint8_t* z, int nw, int nh) {
    if (w == 2 * nw && h == 2 * nh) {
        for (int y = 0; y < nh; y++) {
            const uint8_t *a = q + size_t(2 * y) * stride, *b = a + stride;
            for (int x = 0; x < nw; x++, a += 6, b += 6)
                for (int c = 0; c < 3; c++) *z++ = uint8_t((a[c] + a[c + 3] + b[c] + b[c + 3] + 2) >> 2);
        }
        return;
    }
    const auto tx = anteile(w, nw), ty = anteile(h, nh);
    std::vector<float> zeile(size_t(3) * nw), summe(size_t(3) * nw, 0.f);
    int d = 0;
    auto raus = [&] {
        uint8_t* o = z + size_t(3) * nw * d;
        for (size_t i = 0; i < summe.size(); i++)
            o[i] = uint8_t(std::min(255L, std::max(0L, std::lrintf(summe[i]))));
        std::fill(summe.begin(), summe.end(), 0.f);
    };
    for (const auto& v : ty) {
        if (v.d != d) raus(), d = v.d;
        const uint8_t* s = q + size_t(v.s) * stride;
        std::fill(zeile.begin(), zeile.end(), 0.f);
        for (const auto& u : tx)
            for (int c = 0; c < 3; c++) zeile[3 * u.d + c] += s[3 * u.s + c] * u.a;
        for (size_t i = 0; i < summe.size(); i++) summe[i] += v.a * zeile[i];
    }
    raus();
}

// ---------------------------------------------------------------- Gesicht
constexpr int kSeite = 112, kMerkmale = 512, kFinderMax = 320;
// ArcFace-Vorlage der 5 Punkte im 112x112-Bild, wie gesicht.VORLAGE
const float kVorlage[5][2] = {{38.2946f, 51.6963f}, {73.5318f, 51.5014f}, {56.0252f, 71.7366f},
                              {41.5493f, 92.3655f}, {70.7299f, 92.2041f}};

struct Gesicht {
    ncnn::Net finder, netz;
    float conf = 0.7f;
    int ein = 0, aus = 0;
    std::vector<uint8_t> klein;
};

float sigmoid(float v) { return 1.f / (1.f + std::exp(-v)); }

// Ähnlichkeitstransformation [a -b tx; b a ty] von q nach z. Kleinste Quadrate über die Punkte in idx (2 Punkte: genau).
bool aehnlichkeit(const float (*q)[2], const float (*z)[2], const std::vector<int>& idx, double M[6]) {
    double mx = 0, my = 0, ux = 0, uy = 0;
    const double n = double(idx.size());
    for (int i : idx) mx += q[i][0], my += q[i][1], ux += z[i][0], uy += z[i][1];
    mx /= n, my /= n, ux /= n, uy /= n;
    double s = 0, a = 0, b = 0;
    for (int i : idx) {
        const double x = q[i][0] - mx, y = q[i][1] - my, u = z[i][0] - ux, v = z[i][1] - uy;
        s += x * x + y * y;
        a += x * u + y * v;
        b += x * v - y * u;
    }
    if (!(s > 0)) return false;
    a /= s, b /= s;
    M[0] = a, M[1] = -b, M[2] = ux - a * mx + b * my;
    M[3] = b, M[4] = a, M[5] = uy - b * mx - a * my;
    return true;
}

// Wie cv::estimateAffinePartial2D(..., LMEDS): dieselbe Zufallsfolge, kleinster Median, dann kleinste Quadrate über
// die Punkte, die dazu passen.
bool lmeds(const float (*q)[2], const float (*z)[2], double M[6]) {
    uint64_t rng = ~0ull;
    auto zufall = [&] {
        rng = uint64_t(uint32_t(rng)) * 4164903690u + uint32_t(rng >> 32);
        return int(uint32_t(rng) % 5u);
    };
    float err[5];
    auto fehler = [&](const double* m) {
        for (int i = 0; i < 5; i++) {
            const float a = float(m[0]) * q[i][0] + float(m[1]) * q[i][1] + float(m[2]) - z[i][0];
            const float b = float(m[3]) * q[i][0] + float(m[4]) * q[i][1] + float(m[5]) - z[i][1];
            err[i] = a * a + b * b;
        }
    };
    double best = DBL_MAX, m[6];
    for (int lauf = 0; lauf < 13; lauf++) {            // RANSACUpdateNumIters(0.99, 0.45, 2 Punkte)
        const int i = zufall();
        int j = zufall();
        while (j == i) j = zufall();
        if (!aehnlichkeit(q, z, {i, j}, m)) continue;
        fehler(m);
        std::nth_element(err, err + 2, err + 5);
        if (err[2] < best) best = err[2], std::copy(m, m + 6, M);
    }
    if (best == DBL_MAX) return false;
    const double sigma = std::max(2.5 * 1.4826 * (1 + 5. / 3) * std::sqrt(best), 0.001);
    fehler(M);
    std::vector<int> passt;
    for (int i = 0; i < 5; i++)
        if (err[i] <= float(sigma * sigma)) passt.push_back(i);
    return passt.size() >= 2 && aehnlichkeit(q, z, passt, M);
}

// Kopfbereich einer Personenbox (x1, y1, x2, y2) wie gesicht.kopf_box; false = zu klein oder außerhalb
bool kopf(const double* b, int W, int H, int k[4]) {
    const double w = b[2] - b[0], h = b[3] - b[1];
    if (w < 8 || h < 8) return false;
    const double kh = h < 1.5 * w ? std::min(h, std::max(0.5 * h, w)) : 0.5 * h, rand = 0.1 * w;
    k[0] = int(std::max(0.0, b[0] - rand)), k[1] = int(std::max(0.0, b[1] - rand));
    k[2] = int(std::min(double(W), b[2] + rand)), k[3] = int(std::min(double(H), b[1] + kh));
    return k[2] - k[0] >= 8 && k[3] - k[1] >= 8;
}

float skalar(const float* a, const float* b) {        // 8 Teilsummen, damit der Übersetzer NEON nehmen kann
    float s[8] = {};
    for (int i = 0; i < kMerkmale; i += 8)
        for (int j = 0; j < 8; j++) s[j] += a[i + j] * b[i + j];
    return ((s[0] + s[4]) + (s[1] + s[5])) + ((s[2] + s[6]) + (s[3] + s[7]));
}

int ganz(double v) { return int(std::lrint(std::min(double(INT_MAX), std::max(double(INT_MIN), v)))); }

// Wie cv::warpAffine (INTER_LINEAR, Rand 0): Festkomma, Lage auf 1/32 Pixel.
void drehen(const uint8_t* q, int w, int h, int stride, const double* M, uint8_t* z) {
    double D = M[0] * M[4] - M[1] * M[3];
    D = D != 0 ? 1. / D : 0;
    const double a = M[4] * D, b = -M[1] * D, c = -M[3] * D, d = M[0] * D;
    const double tx = -a * M[2] - b * M[5], ty = -c * M[2] - d * M[5];
    auto punkt = [&](int x, int y, int k) -> int {
        return x >= 0 && y >= 0 && x < w && y < h ? q[size_t(y) * stride + 3 * x + k] : 0;
    };
    for (int y = 0; y < kSeite; y++) {
        const int64_t X0 = ganz((b * y + tx) * 1024) + 16, Y0 = ganz((d * y + ty) * 1024) + 16;
        for (int x = 0; x < kSeite; x++) {
            const int64_t X = (X0 + ganz(a * x * 1024)) >> 5, Y = (Y0 + ganz(c * x * 1024)) >> 5;
            const int fx = int(X & 31), fy = int(Y & 31);
            const int sx = int(std::clamp<int64_t>(X >> 5, -2, w)), sy = int(std::clamp<int64_t>(Y >> 5, -2, h));
            for (int k = 0; k < 3; k++)
                *z++ = uint8_t(((punkt(sx, sy, k) * (32 - fx) + punkt(sx + 1, sy, k) * fx) * (32 - fy) +
                                (punkt(sx, sy + 1, k) * (32 - fx) + punkt(sx + 1, sy + 1, k) * fx) * fy + 512) >> 10);
        }
    }
}

}  // namespace

API int seh_abi() { return kSehAbi; }

// ---------------------------------------------------------------- YOLO
API void* yolo_new(const char* param, const char* bin, int seite, int threads) {
    auto y = std::make_unique<Yolo>();
    if (seite < 32 || !lade(y->net, param, bin, threads)) return nullptr;
    y->ein = y->net.input_indexes()[0];
    y->aus = y->net.output_indexes()[0];
    y->seite = seite;
    return y.release();
}

API void yolo_free(void* h) { delete static_cast<Yolo*>(h); }

// Nur die Auswertung (Tests gegen detector._YoloBase._post)
API int yolo_post(const float* out, int n, int nc, const uint8_t* erlaubt, float conf, float iou, double r, int px,
                  int py, int w0, int h0, float* ziel, int max) {
    return auswerten(out, n, nc, erlaubt, conf, iou, r, px, py, w0, h0, ziel, max);
}

// Bild BGR -> Treffer (6 float je Treffer), -1 = Rechnen fehlgeschlagen, -2 = Ausgabe passt nicht zu nc Klassen
API int yolo_run(void* hd, const uint8_t* bgr, int w0, int h0, int stride, int nc, const uint8_t* erlaubt, float conf,
                 float iou, float* ziel, int max) {
    auto* y = static_cast<Yolo*>(hd);
    const int s = y->seite;
    const double r = std::min(double(s) / w0, double(s) / h0);
    const int nw = int(std::nearbyint(w0 * r)), nh = int(std::nearbyint(h0 * r));
    const int px = (s - nw) / 2, py = (s - nh) / 2;
    ncnn::Mat m = ncnn::Mat::from_pixels_resize(bgr, ncnn::Mat::PIXEL_BGR2RGB, w0, h0, stride, nw, nh), voll, out;
    ncnn::copy_make_border(m, voll, py, s - nh - py, px, s - nw - px, ncnn::BORDER_CONSTANT, 114.f, y->net.opt);
    const float norm[3] = {1 / 255.f, 1 / 255.f, 1 / 255.f};
    voll.substract_mean_normalize(nullptr, norm);
    ncnn::Extractor ex = y->net.create_extractor();
    if (ex.input(y->ein, voll) != 0 || ex.extract(y->aus, out) != 0 || out.empty()) return -1;
    if (out.dims != 2 || out.h != 4 + nc) return -2;
    return auswerten(out, out.w, nc, erlaubt, conf, iou, r, px, py, w0, h0, ziel, max);
}

// ---------------------------------------------------------------- Gesichter
API void* ges_new(const char* f_param, const char* f_bin, const char* n_param, const char* n_bin, float conf,
                  int threads) {
    auto g = std::make_unique<Gesicht>();
    if (!lade(g->finder, f_param, f_bin, threads) || !lade(g->netz, n_param, n_bin, threads)) return nullptr;
    g->conf = conf;
    g->ein = g->netz.input_indexes()[0];
    g->aus = g->netz.output_indexes()[0];
    return g.release();
}

API void ges_free(void* h) { delete static_cast<Gesicht*>(h); }

// Gesichter im Bild, 15 float je Gesicht: x, y, w, h, 5 Punkte (x, y), Güte; Bildkoordinaten. -1 = Fehler.
API int ges_finden(void* hd, const uint8_t* bgr, int w0, int h0, int stride, float* ziel, int max) {
    auto* g = static_cast<Gesicht*>(hd);
    const double k = std::min(1.0, double(kFinderMax) / std::max(w0, h0));
    int w = w0, h = h0;
    if (k < 1) {
        w = std::max(1, int(std::nearbyint(w0 * k)));
        h = std::max(1, int(std::nearbyint(h0 * k)));
        g->klein.resize(size_t(3) * w * h);
        verkleinern(bgr, w0, h0, stride, g->klein.data(), w, h);
        bgr = g->klein.data();
        stride = 3 * w;
    }
    const int W = (w + 31) / 32 * 32, H = (h + 31) / 32 * 32;
    ncnn::Mat m = ncnn::Mat::from_pixels(bgr, ncnn::Mat::PIXEL_BGR, w, h, stride), voll;
    ncnn::copy_make_border(m, voll, 0, H - h, 0, W - w, ncnn::BORDER_CONSTANT, 0.f, g->finder.opt);
    ncnn::Extractor ex = g->finder.create_extractor();
    if (ex.input("in0", voll) != 0) return -1;
    std::vector<std::array<float, 15>> alle;
    std::vector<Kasten<int>> kasten;
    std::vector<float> guete;
    static const char* const namen[3][4] = {{"cls8", "obj8", "bbox8", "kps8"}, {"cls16", "obj16", "bbox16", "kps16"},
                                            {"cls32", "obj32", "bbox32", "kps32"}};
    for (int s = 0; s < 3; s++) {
        const int schritt = 8 << s, sp = W / schritt, zn = H / schritt;
        ncnn::Mat o[4];
        for (int i = 0; i < 4; i++)
            if (ex.extract(namen[s][i], o[i]) != 0 || o[i].w != sp || o[i].h != zn) return -1;
        if (o[2].c != 4 || o[3].c != 10) return -1;
        for (int y = 0; y < zn; y++)
            for (int x = 0; x < sp; x++) {
                const float v = std::sqrt(sigmoid(o[0].row(y)[x]) * sigmoid(o[1].row(y)[x]));
                if (v < g->conf) continue;
                auto b = [&](int c) { return o[2].channel(c).row(y)[x]; };
                auto p = [&](int c) { return o[3].channel(c).row(y)[x]; };
                const float cx = (x + b(0)) * schritt, cy = (y + b(1)) * schritt;
                const float bw = std::exp(b(2)) * schritt, bh = std::exp(b(3)) * schritt;
                std::array<float, 15> f;
                f[0] = cx - bw / 2.f, f[1] = cy - bh / 2.f, f[2] = bw, f[3] = bh, f[14] = v;
                for (int i = 0; i < 5; i++)
                    f[4 + 2 * i] = (p(2 * i) + x) * schritt, f[5 + 2 * i] = (p(2 * i + 1) + y) * schritt;
                alle.push_back(f);
                kasten.push_back({int(f[0]), int(f[1]), int(f[2]), int(f[3])});
                guete.push_back(v);
            }
    }
    int n = 0;
    const float zurueck = float(1.0 / k);
    for (int i : nms(kasten, guete, g->conf, 0.3f, 5)) {
        if (n >= max) break;
        float* z = ziel + 15 * n++;
        for (int j = 0; j < 14; j++) z[j] = alle[i][j] * zurueck;
        z[14] = alle[i][14];
    }
    return n;
}

// 5 Punkte (x, y) im Bild -> 112x112-Ausschnitt in ArcFace-Lage. 0 = nicht ausrichtbar.
API int ges_ausrichten(const uint8_t* bgr, int w, int h, int stride, const float* punkte, uint8_t* ziel) {
    double M[6];
    if (!lmeds(reinterpret_cast<const float(*)[2]>(punkte), kVorlage, M)) return 0;
    drehen(bgr, w, h, stride, M, ziel);
    return 1;
}

// Ausgerichteter Ausschnitt (112x112 BGR, dicht) -> 512 Merkmale, nicht normiert. 0 = Fehler.
API int ges_merkmal(void* hd, const uint8_t* al, float* ziel) {
    auto* g = static_cast<Gesicht*>(hd);
    ncnn::Mat m = ncnn::Mat::from_pixels(al, ncnn::Mat::PIXEL_BGR2RGB, kSeite, kSeite), out;
    const float mittel[3] = {127.5f, 127.5f, 127.5f}, norm[3] = {1 / 127.5f, 1 / 127.5f, 1 / 127.5f};
    m.substract_mean_normalize(mittel, norm);
    ncnn::Extractor ex = g->netz.create_extractor();
    if (ex.input(g->ein, m) != 0 || ex.extract(g->aus, out) != 0) return 0;
    out = out.reshape(int(out.total()));
    if (out.w != kMerkmale) return 0;
    std::memcpy(ziel, out.data, sizeof(float) * kMerkmale);
    return 1;
}

// Eine Person prüfen (gesicht.Gesichter.pruefen): Kopf ausschneiden, Gesicht finden, ausrichten, Merkmal, Vergleich
// mit n angelernten Merkmalen (n x 512, normiert). -> Zeile des ähnlichsten, sim = Kosinus dazu; -1 = kein
// brauchbares Gesicht, -2 = Rechnen fehlgeschlagen, -3 = nicht ausrichtbar.
API int ges_pruefen(void* hd, const uint8_t* bgr, int w, int h, int stride, const double* box, double min_px,
                    const float* bekannt, int n, float* sim) {
    int k[4];
    if (n < 1 || !kopf(box, w, h, k)) return -1;
    const uint8_t* aus = bgr + size_t(k[1]) * stride + 3 * k[0];
    const int aw = k[2] - k[0], ah = k[3] - k[1];
    constexpr int kMax = 5;                               // wie sehfast.MAX_GESICHTER
    float f[kMax * 15];
    const int gefunden = ges_finden(hd, aus, aw, ah, stride, f, kMax);
    if (gefunden < 0) return -2;
    const float* g = nullptr;                             // das größte ab min_px Breite
    for (int i = 0; i < gefunden; i++) {
        const float* c = f + 15 * i;
        if (c[2] >= min_px && (!g || double(c[2]) * c[3] > double(g[2]) * g[3])) g = c;
    }
    if (!g) return -1;
    for (int i = 4; i < 14; i++)
        if (!std::isfinite(g[i])) return -3;
    uint8_t al[kSeite * kSeite * 3];
    float v[kMerkmale];
    if (!ges_ausrichten(aus, aw, ah, stride, g + 4, al)) return -3;
    if (!ges_merkmal(hd, al, v)) return -2;
    const float norm = std::sqrt(skalar(v, v));
    if (norm > 0)
        for (float& x : v) x /= norm;
    int best = 0;
    *sim = -FLT_MAX;
    for (int i = 0; i < n; i++) {
        const float s = skalar(bekannt + size_t(i) * kMerkmale, v);
        if (s > *sim) *sim = s, best = i;
    }
    return best;
}
