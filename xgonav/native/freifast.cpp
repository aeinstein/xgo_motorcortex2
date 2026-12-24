// Freiraum aus den Grenzzeilen von FloorNet, ein Aufruf je Netzbild (Anbindung: freespace.FreiKern): rechten Rand
// ausblenden, über die letzten Ausgaben beruhigen (floornet.ZeilenGlaetter), in Spalten der Arbeitsauflösung
// umrechnen, um den Roll geradedrehen, Sektoren. Bitgleich zu freespace.py/floornet.py (tests/test_freifast.py):
// gleiche Reihenfolge der Rechenschritte, float und double wie dort, atan2/tan aus der libm. Braucht kein OpenCV.
//
// Der Verlauf (letzte Ausgaben) gehört dem Aufrufer; hier gibt es keinen Zustand und keinen Speicher zu verwalten.

#include "xgo.h"

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <vector>

namespace {
constexpr int kFreiAbi = 1;             // bei Änderung von FreiJob oder Funktionen erhöhen (freespace.py prüft das)
constexpr double kPi = 3.14159265358979323846;
constexpr double kMaxDt = 0.5;          // wie ZeilenGlaetter.MAX_DT, MAX_SPRUNG_M, MAX_SPRUNG_RAD, MIN_VOR_M
constexpr double kMaxSprungM = 0.3, kMaxSprungRad = 0.6, kMinVorM = 0.03;
constexpr double kFullW = 640.0;
constexpr float kNaNf = std::numeric_limits<float>::quiet_NaN();
}  // namespace

extern "C" {

struct FreiJob {              // = freespace._FreiJob
    int32_t n, w, nsek;       // Netzspalten, Spalten der Arbeitsauflösung, Sektoren
    int32_t rand_ab;          // ab dieser Netzspalte unbekannt (n = aus)
    int32_t glatt_n;          // Ausgaben, über die beruhigt wird (<= 1: aus)
    int32_t mit_pose;         // 0 = keine Pose oder Geometrie: nicht beruhigen, Verlauf vergessen
    double h, scale, horizont;            // Höhe der Arbeitsauflösung, Faktor zum Vollbild, Horizontzeile
    double roll_tan, roll_cx;             // tan(Roll), Bildmitte in Arbeitsspalten; roll_tan 0 = nicht drehen
    double half_h, f, cx, tilt, cam_h, cam_fwd;
    double x, y, th, pitch, t;            // Pose der Radachse, Nicken (rad) und Zeit (s) des Bildes
};
static_assert(sizeof(FreiJob) == 24 + 16 * 8, "FreiJob passt nicht zu freespace._FreiJob");

XGO_API int frei_abi(void) { return kFreiAbi; }

}  // extern "C"

namespace {

// Eine frühere Ausgabe (Zeilen r, meta = x, y, th, pitch, t) in das aktuelle Bild: ZeilenGlaetter.umrechnen
void umrechnen(const FreiJob& j, const float* r, const double* meta, float* out, std::vector<double>& x1,
               std::vector<double>& r1) {
    const double breite = kFullW / j.n;
    const double c0 = std::cos(meta[2]), s0 = std::sin(meta[2]), c1 = std::cos(j.th), s1 = std::sin(j.th);
    const double beta_min = 0.5 * (kPi / 180.0);
    x1.clear();
    r1.clear();
    for (int i = 0; i < j.n; ++i) {
        const double beta = std::atan2(static_cast<double>(r[i]) - j.half_h, j.f) - j.tilt - meta[3];
        if (!(beta > beta_min)) continue;                      // auch NaN
        const double vor = j.cam_h / std::tan(beta);
        const double links = vor * (j.cx - (i + 0.5) * breite) / j.f;
        const double wx = meta[0] + (vor + j.cam_fwd) * c0 - links * s0;
        const double wy = meta[1] + (vor + j.cam_fwd) * s0 + links * c0;
        const double dx = wx - j.x, dy = wy - j.y;
        const double vor1 = dx * c1 + dy * s1 - j.cam_fwd;
        const double links1 = -dx * s1 + dy * c1;
        if (!(vor1 > kMinVorM)) continue;
        x1.push_back(j.cx - j.f * links1 / vor1);
        r1.push_back(j.half_h + j.f * std::tan(std::atan2(j.cam_h, vor1) + j.tilt + j.pitch));
    }
    for (int i = 0; i < j.n; ++i) {                            // nächstgelegener alter Punkt, bei Gleichstand der erste
        const double x = (i + 0.5) * breite;
        double best = std::numeric_limits<double>::infinity();
        size_t bj = 0;
        for (size_t k = 0; k < x1.size(); ++k) {
            const double d = std::fabs(x1[k] - x);
            if (d < best) { best = d; bj = k; }
        }
        out[i] = best <= breite ? static_cast<float>(r1[bj]) : kNaNf;
    }
}

double wrap(double a) {                                        // mathe.wrap
    double m = std::fmod(a + kPi, 2 * kPi);
    if (m < 0) m += 2 * kPi;
    return m - kPi;
}

// ZeilenGlaetter.glaetten: rows wird durch die beruhigten Zeilen ersetzt, die Ausgabe selbst kommt in den Verlauf.
void glaetten(const FreiJob& j, float* rows, float* verlauf, double* vmeta, int32_t* vn) {
    if (!j.mit_pose) { *vn = 0; return; }
    const int n = j.n;
    if (*vn > 0) {
        const double* p = vmeta;
        if (j.t - p[4] > kMaxDt || j.t < p[4] || std::hypot(j.x - p[0], j.y - p[1]) > kMaxSprungM ||
            std::fabs(wrap(j.th - p[2])) > kMaxSprungRad)
            *vn = 0;
    }
    const int alt = *vn;
    static thread_local std::vector<float> m, w;
    static thread_local std::vector<double> x1, r1;
    m.assign(static_cast<size_t>(alt + 1) * n, kNaNf);
    std::copy(rows, rows + n, m.begin());
    for (int k = 0; k < alt; ++k)
        if (j.t - vmeta[5 * k + 4] <= kMaxDt)
            umrechnen(j, verlauf + static_cast<size_t>(k) * n, vmeta + 5 * k, &m[static_cast<size_t>(k + 1) * n], x1, r1);
    const int bleibt = std::min(alt, j.glatt_n - 2);           // neueste Ausgabe nach vorn, die älteste fällt heraus
    std::memmove(verlauf + n, verlauf, sizeof(float) * n * bleibt);
    std::memmove(vmeta + 5, vmeta, sizeof(double) * 5 * bleibt);
    std::copy(rows, rows + n, verlauf);
    const double neu[5] = {j.x, j.y, j.th, j.pitch, j.t};
    std::copy(neu, neu + 5, vmeta);
    *vn = bleibt + 1;
    if (!alt) return;
    for (int i = 0; i < n; ++i) {                              // Median; bei gerader Zahl fällt der älteste Wert weg
        w.clear();
        for (int k = 0; k <= alt; ++k) {
            const float v = m[static_cast<size_t>(k) * n + i];
            if (std::isfinite(v)) w.push_back(v);
        }
        if (w.empty()) { rows[i] = kNaNf; continue; }
        if (w.size() % 2 == 0) w.pop_back();
        std::sort(w.begin(), w.end());
        rows[i] = w[(w.size() - 1) / 2];
    }
}

// 20-%-Quantil der bekannten Spalten (freespace._p20), ganz unbekannt = 0
double p20(const float* a, int n) {
    static thread_local std::vector<float> s;
    s.clear();
    for (int i = 0; i < n; ++i)
        if (std::isfinite(a[i])) s.push_back(a[i]);
    if (s.empty()) return 0.0;
    std::sort(s.begin(), s.end());
    const double pos = 0.2 * static_cast<double>(s.size() - 1);
    const size_t lo = static_cast<size_t>(pos), hi = std::min(lo + 1, s.size() - 1);
    const float d = s[hi] - s[lo];
    return static_cast<double>(s[lo]) + static_cast<double>(d) * (pos - static_cast<double>(lo));
}

}  // namespace

extern "C" {

// netz: n Zeilen des Netzes. verlauf (glatt_n - 1) x n, vmeta (glatt_n - 1) x 5, vn: gefüllte Einträge, neueste zuerst
// (bei glatt_n <= 1 ungenutzt). kanten: nsek + 1 Spaltengrenzen. Ausgabe: rows n, spalten w, sektoren nsek.
// Rückgabe 0, -1 = das Netz lieferte unendliche oder ungültige Zeilen (dann ist nichts geschrieben).
XGO_API int frei_schritt(const FreiJob* jp, const float* netz, float* verlauf, double* vmeta, int32_t* vn,
                         const int32_t* kanten, float* rows, float* spalten, double* sektoren) {
    const FreiJob& j = *jp;
    for (int i = 0; i < j.n; ++i)
        if (!std::isfinite(netz[i])) return -1;
    std::copy(netz, netz + j.n, rows);
    for (int i = j.rand_ab; i < j.n; ++i) rows[i] = kNaNf;     // vor dem Glätten: sonst wandert der Rand ins Bild
    if (j.glatt_n > 1) {
        glaetten(j, rows, verlauf, vmeta, vn);
        for (int i = j.rand_ab; i < j.n; ++i) rows[i] = kNaNf; // und danach: alte Punkte können in den Rand gedreht sein
    }
    const double span = std::max(1.0, j.h - j.horizont), k = j.roll_tan / span;
    const float hf = static_cast<float>(j.h), sf = static_cast<float>(j.scale), spf = static_cast<float>(span);
    for (int i = 0; i < j.w; ++i) {
        const float r = rows[static_cast<int>((i + 0.5) * j.n / j.w)];
        float v = (hf - r / sf) / spf;                         // NaN bleibt NaN
        v = v < 0.0f ? 0.0f : v > 1.0f ? 1.0f : v;
        if (j.roll_tan != 0.0 && v < 0.98f) {                  // frei bis zum Horizont und unbekannt bleiben
            const double g = static_cast<double>(v) - ((i + 0.5) - j.roll_cx) * k;
            v = static_cast<float>(g < 0.0 ? 0.0 : g > 0.979 ? 0.979 : g);
        }
        spalten[i] = v;
    }
    for (int i = 0; i < j.nsek; ++i) sektoren[i] = p20(spalten + kanten[i], kanten[i + 1] - kanten[i]);
    return 0;
}

}  // extern "C"
