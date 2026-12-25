// Zuordnung des Trackers (Anbindung: tracker.TrackKern): Erkennungen den Spuren zuordnen und diese korrigieren, ein
// Aufruf je Ergebnis des Detektors. Bitgleich zu Tracker._zuordnen (tests/test_trackfast.py): gleiche Reihenfolge der
// Rechenschritte, double, log aus der libm. Braucht kein OpenCV. Die Vorhersage je Bild bleibt in Python: bei den
// üblichen 1 bis 3 Spuren am CM4 schneller als der Aufruf hierher (10 statt 21 µs bei einer).
//
// Hier gibt es keinen Zustand: Die Spuren (Name, Kennung, Treffer, Gesicht) gehören Python, übergeben werden nur
// ihre Zahlen, eine Zeile double je Spur.

#include "xgo.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <tuple>
#include <vector>

namespace {
constexpr int kTrkAbi = 1;              // bei Änderung der Zeilen oder Funktionen erhöhen (tracker.py prüft das)
constexpr double kAlpha = 0.6, kBeta = 0.15;      // wie Tracker.ALPHA, BETA

// Zeile je Spur und je Erkennung
enum { CX, CY, B, H, VX, VY, VS, T_SEEN, CONF, KLASSE, DET, CLIP, W_MEAS, kSpur };
enum { X1, Y1, X2, Y2, D_CONF, D_KLASSE, kDet };

double klemm(double v, double lo, double hi) { return std::min(std::max(v, lo), hi); }

struct Box { double v[4]; };

Box box_von(const double* s) {
    return {{s[CX] - s[B] / 2, s[CY] - s[H] / 2, s[CX] + s[B] / 2, s[CY] + s[H] / 2}};
}

Box verschoben(const double* d, const double* s, double lag) {
    const double dx = s[VX] * lag, dy = s[VY] * lag;
    return {{d[X1] + dx, d[Y1] + dy, d[X2] + dx, d[Y2] + dy}};
}

double iou(const Box& p, const Box& q) {
    const double *a = p.v, *b = q.v;
    const double x1 = std::max(a[0], b[0]), y1 = std::max(a[1], b[1]);
    const double x2 = std::min(a[2], b[2]), y2 = std::min(a[3], b[3]);
    const double inter = std::max(0.0, x2 - x1) * std::max(0.0, y2 - y1);
    const double ua = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter;
    return ua > 0 ? inter / ua : 0.0;
}

void korrigieren(double* s, const double* d, double W, double Hoehe, double now, double lag) {
    const double mx = 0.03 * W, my = 0.03 * Hoehe;         // Randzone wie Tracker._clip_flags
    const bool l = d[X1] <= mx, o = d[Y1] <= my, r = d[X2] >= W - mx, u = d[Y2] >= Hoehe - my;
    Box b = verschoben(d, s, lag);
    const Box p = box_von(s);
    if (l) b.v[0] = std::min(b.v[0], p.v[0]);              // abgeschnittene Kante: Vorhersage jenseits des Rands gilt
    if (o) b.v[1] = std::min(b.v[1], p.v[1]);
    if (r) b.v[2] = std::max(b.v[2], p.v[2]);
    if (u) b.v[3] = std::max(b.v[3], p.v[3]);
    s[CLIP] = (l ? 1 : 0) + (o ? 2 : 0) + (r ? 4 : 0) + (u ? 8 : 0);
    const double mcx = (b.v[0] + b.v[2]) / 2, mcy = (b.v[1] + b.v[3]) / 2;
    const double mw = b.v[2] - b.v[0], mh = b.v[3] - b.v[1];
    s[W_MEAS] = l || r ? 0.0 : mw;
    const double dt = std::max(0.05, now - s[T_SEEN]);
    bool mit_rs = true;                                    // Skalierungsrate aus einer unbeschnittenen Ausdehnung
    double rs = 0.0;
    if (!(l || r) && s[B] > 2 && mw > 2) rs = std::log(mw / s[B]);
    else if (!(o || u) && s[H] > 2 && mh > 2) rs = std::log(mh / s[H]);
    else mit_rs = false;
    const double ex = mcx - s[CX], ey = mcy - s[CY];
    s[CX] += kAlpha * ex;
    s[CY] += kAlpha * ey;
    s[B] += kAlpha * (mw - s[B]);
    s[H] += kAlpha * (mh - s[H]);
    s[VX] += kBeta * ex / dt;
    s[VY] += kBeta * ey / dt;
    if (mit_rs) s[VS] += kBeta * rs / dt;
    const double lim = 2.0 * W;
    s[VX] = klemm(s[VX], -lim, lim);
    s[VY] = klemm(s[VY], -lim, lim);
    s[VS] = klemm(s[VS], -1.5, 1.5);
    s[CONF] = 0.5 * s[CONF] + 0.5 * d[D_CONF];
    s[T_SEEN] = now;
}
}  // namespace

extern "C" {

XGO_API int trk_abi(void) { return kTrkAbi; }

// Tracker.update ohne neue Spuren: m Erkennungen (je kDet double) den n Spuren (je kSpur double) zuordnen und die
// Treffer korrigieren. DET = Nummer der Erkennung oder -1.
XGO_API void trk_zuordnen(double* z, int n, const double* det, int m, double W, double Hoehe, double iou_match,
                          double now, double lag) {
    std::vector<std::tuple<double, int, int>> paare;
    for (int t = 0; t < n; ++t) {
        double* s = z + t * kSpur;
        s[DET] = -1;
        const Box b = box_von(s);
        const Box sicht{{std::max(0.0, b.v[0]), std::max(0.0, b.v[1]), std::min(W, b.v[2]), std::min(Hoehe, b.v[3])}};
        for (int i = 0; i < m; ++i) {
            const double* d = det + i * kDet;
            if (d[D_KLASSE] != s[KLASSE]) continue;
            const Box db = verschoben(d, s, lag);
            double g = iou(sicht, db);
            if (g < iou_match) {
                // schnelle Bewegung: Zentrumsabstand relativ zur Größe
                const double dx = (db.v[0] + db.v[2]) / 2 - s[CX], dy = (db.v[1] + db.v[3]) / 2 - s[CY];
                const double rel = std::sqrt(dx * dx + dy * dy) / std::max(std::max(s[H], s[B]), 1.0);
                const double dh = std::abs((db.v[3] - db.v[1]) - s[H]) / std::max(s[H], 1.0);
                if (!(rel < 0.5 && dh < 0.5)) continue;
                g = 0.01 + 0.2 * (0.5 - rel);
            }
            paare.emplace_back(g, t, i);
        }
    }
    std::sort(paare.begin(), paare.end(), std::greater<>());
    std::vector<char> belegt(m, 0);
    for (const auto& [g, t, i] : paare) {
        (void)g;
        double* s = z + t * kSpur;
        if (s[DET] >= 0 || belegt[i]) continue;
        belegt[i] = 1;
        korrigieren(s, det + i * kDet, W, Hoehe, now, lag);
        s[DET] = i;
    }
}

}  // extern "C"
