// Host-Test 08-velocity: Geschwindigkeitsregler des Fahrrahmens (control/rider_motion.h VelocityControl).
// Prüft am Regler: aus = Byteweg bitgleich (auch mit Fahr-Integral), Vorsteuerung atan(a·unit_mm/g), P allein auf
// Soll − Ist (Original-P + kp − 0,11 bis ±kVelBand beim Fahren, Original-P beim Halten, gleicher Fehler = gleicher
// Soll-Nick in beiden Richtungen, großer Fehler beim Aufschwung nur Original-P + 3,8°), Integral mit geklemmtem Fehler,
// Integral (Vorzeichen, Grenze, Anti-Windup, freeze, sofort nach der Rampe (a = 0), Abklingen beim Halten und
// nach dem Ende ohne Sprung), Rest des Fahr-Integrals klingt ab; die Integral-Tests setzen vel_settled vorab (settle()).
// Dazu ein geschlossener Kreis mit einem Fahrmodell, das die Messfahrten 2026-11-25 nachbildet (NICHT der echte
// Rider): Tempo in Firmware-Einheiten (3,9 mm/s), Beschleunigung g·tan(Nick − Last − Bedarf(v)) mit Nick-Bedarf
// 0,8° − 0,05°·v (damit läuft der Original-P auf ~1,8 × Soll, mit dem alten kv 0,025 rückwärts ~1,3 ×), Nick folgt
// dem Soll-Nick mit 0,1 s. Damit: beide Richtungen, Steigung ±2°, am Ende am Soll, kein Aufschaukeln.
// Aufruf: firmware/tests/run.sh test_velocity_ctrl
#include "control/rider_motion.h"
#include "velocity_cmd.h"
#include <cmath>
#include <cstdio>

using namespace rider::control;
namespace V = rider2::velocity;

static int fail = 0;
static void check(bool ok, const char* what) {
    std::printf("%s %s\n", ok ? "ok    " : "FEHLER", what);
    if (!ok) fail = 1;
}
static bool near(float a, float b, float tol) { return std::fabs(a - b) <= tol; }

constexpr float kDt = 0.004f;   // Regeltakt kControlPeriodUs
static void settle(BalanceState& b) { b.vel_settled = kVelSettleS; }   // Generator ruht schon

// Ein Reglertakt; gibt den Soll-Nick zurück.
static float step(BalanceState& b, float target, float speed, float pitch, bool holding, bool drive_int,
                  const VelocityControl* vc) {
    Wheels w;
    updateBalance(b, target, speed, speed, pitch, 0, 0, 18, holding, w, drive_int, vc);
    return b.pitch.target;
}

// Fahrmodell in Firmware-Einheiten: v' = g/Einheit · tan(θ − Last − (n0 − c·v)), θ folgt dem Soll mit tau.
constexpr float kUnit = 3.9f, kNeedC = 0.05f;
static float g_fwd_extra = 0;   // zusätzlicher Nick-Bedarf nur vorwärts (°), messfahrt0d: ~1,5 (rückwärts stimmte es)
static float g_plant_gain = 1;  // Anteil von g·tan(...); < 1 = träger Rider (Handfahrt 20261127-080241: Räder nach 0,5 s erst 0,6–0,7 m/s)
struct Plant { float v = 0, theta = 0; };
static void plantStep(Plant& p, float theta_target, float load_deg, float tau = 0.1f) {
    p.theta += (theta_target - p.theta) * kDt / tau;
    const float need = 0.8f - kNeedC * p.v + g_fwd_extra * std::max(0.0f, std::min(1.0f, p.v / 10.0f));
    p.v += V::clampAbs(g_plant_gain * kGravityMmS2 / kUnit * std::tan((p.theta - load_deg - need) * 0.0174533f), 20000.0f) * kDt;
}

struct LoopResult { float err_end = 0, err_peak = 0, osc_late = 0, v_end = 0, t90 = -1, th_end = 0, v_peak = 0; };
// Fährt target(t) mit Last; vc == nullptr = Originalweg ohne Fahr-Integral.
static LoopResult loop(float seconds, float load_deg, VelocityControl* vc, float v_target, const V::Frame* frame = nullptr) {
    BalanceState b; Plant p; LoopResult r;
    V::State gs; V::Limits gl; gl.v_max = 600; gl.w_max = 300; gl.set = true;
    if (frame) { V::receive(gs, gl, *frame, 0); V::tick(gs, gl, 0); }
    float vmin = 1e9f, vmax = -1e9f;
    const int n = int(seconds / kDt);
    for (int i = 0; i < n; ++i) {
        float tgt = v_target, acc = 0;
        if (frame) { V::tick(gs, gl, std::uint32_t((i + 1) * kDt * 1e6f)); tgt = gs.v; acc = gs.fwd.a; }
        if (vc) { vc->accel = acc; vc->dt = kDt; vc->unit_mm = kUnit; }
        const float th = step(b, tgt, p.v, p.theta, false, false, vc);
        plantStep(p, th, load_deg);
        const float e = tgt - p.v;
        r.err_peak = std::max(r.err_peak, std::fabs(e));
        if (i >= n - int(2.0f / kDt)) { vmin = std::min(vmin, p.v); vmax = std::max(vmax, p.v); }
        r.err_end = e; r.v_end = p.v; r.th_end = th;
        r.v_peak = std::max(r.v_peak, std::fabs(p.v));
        if (r.t90 < 0 && frame && std::fabs(p.v) >= 0.9f * std::fabs(frame->v)) r.t90 = (i + 1) * kDt;
    }
    r.osc_late = vmax - vmin;
    return r;
}

int main() {
    // --- aus = Originalweg bitgleich (mit Fahr-Integral)
    {
        BalanceState a, b; VelocityControl off; off.on = false;
        bool same = true; float v = 0;
        for (int i = 0; i < 2000; ++i) {
            const float tgt = i < 1000 ? 150.0f : -80.0f;
            const float ta = step(a, tgt, v, 0.5f, false, true, nullptr);
            const float tb = step(b, tgt, v, 0.5f, false, true, &off);
            if (ta != tb || a.drive_i != b.drive_i) same = false;
            v += (tgt - v) * 0.002f;
        }
        check(same && b.vel_i == 0, "Rahmenweg aus: Soll-Nick und Fahr-Integral bitgleich zum Original");
    }
    // --- Vorsteuerung
    {
        BalanceState b; VelocityControl vc; vc.on = true; vc.accel = 500; vc.ki = 0; vc.kf = 0; vc.dt = kDt;
        const float th0 = step(b, 100, 100, 0, false, true, &vc);
        check(th0 > 0 && th0 < 0.1f * std::atan(500.0f / 9810.0f) * 57.29578f, "Vorsteuerung: kein Sprung, folgt mit kVelFfTau");
        float th = 0;
        for (int i = 0; i < 250; ++i) th = step(b, 100, 100, 0, false, true, &vc);   // 1 s, > 10 kVelFfTau
        check(near(th, std::atan(500.0f / 9810.0f) * 57.29578f, 1e-3f), "Vorsteuerung: 500 mm/s² -> +2,92° ohne Fehler");
        vc.accel = -800; vc.ff_gain = 0.5f;
        float th2 = 0;
        for (int i = 0; i < 250; ++i) th2 = step(b, 100, 100, 0, false, true, &vc);
        check(near(th2, -0.5f * std::atan(800.0f / 9810.0f) * 57.29578f, 1e-3f), "Vorsteuerung: Vorzeichen und Anteil ff_gain");
    }
    // --- Einheit in der Vorsteuerung
    {
        BalanceState b; VelocityControl vc; vc.on = true; vc.ki = 0; vc.kf = 0; vc.dt = kDt;
        vc.accel = 128.2f; vc.unit_mm = 3.9f;   // 0,5 m/s² in Einheiten von 3,9 mm/s
        float th = 0;
        for (int i = 0; i < 250; ++i) th = step(b, 100, 100, 0, false, true, &vc);
        check(near(th, std::atan(500.0f / 9810.0f) * 57.29578f, 2e-3f), "Vorsteuerung mit Einheit 3,9 -> 2,92° bei 0,5 m/s²");
    }
    // --- Integral erst bei ruhendem Generator
    {
        BalanceState b; VelocityControl vc; vc.on = true; vc.dt = kDt; vc.accel = 128; vc.ki = 0.15f;
        for (int i = 0; i < 500; ++i) step(b, 20, 0, 0, false, true, &vc);   // 2 s Rampe, Ist hängt 20 hinterher
        check(b.vel_i == 0 && b.vel_settled == 0, "während der Rampe (a ≠ 0) kein Integral");
        vc.accel = 0;
        for (int i = 0; i < 26; ++i) step(b, 20, 0, 0, false, true, &vc);
        check(near(b.vel_i, 0.312f, 0.005f), "sofort nach der Rampe wächst es (26 Takte × 0,15 × 20 × 0,004 = 0,312°)");
        vc.accel = -50; step(b, 20, 0, 0, false, true, &vc);
        const float frozen = b.vel_i;
        for (int i = 0; i < 100; ++i) step(b, 20, 0, 0, false, true, &vc);
        check(b.vel_i == frozen && b.vel_settled == 0, "neue Rampe hält das Integral an (bleibt stehen)");
        VelocityControl off = vc; off.on = false; settle(b);
        step(b, 20, 0, 0, false, true, &off);
        check(b.vel_settled == 0, "Rahmenweg aus setzt die Wartezeit zurück");
    }
    // --- P allein auf Soll − Ist
    {
        VelocityControl vc; vc.on = true; vc.dt = kDt; vc.ki = 0; vc.kp = 0.3f; vc.kf = 0;
        BalanceState a, b, c, d2;
        const float f = step(a, 60, 40, 0, false, true, &vc);
        check(near(f, 0.3f * 20, 0.02f), "Fahren: kp 0,3 × 20 Einheiten Fehler (Bandrand) -> 6°");
        const float r = step(b, -20, -40, 0, false, true, &vc);
        check(f == r, "gleicher Fehler, andere Richtung/anderes Tempo: gleicher Soll-Nick (kein Tempo-Modell)");
        check(step(c, 60, 60, 0, false, true, &vc) == 0.0f, "ohne Fehler kein Soll-Nick");
        const float h = step(d2, 60, 40, 0, true, true, &vc);
        check(near(h, d2.speed.output, 1e-6f) && near(h, 0.14f * 20, 0.02f), "Halten: Original-P 0,14");
        BalanceState g; const float big = step(g, 0, -190, 0, false, true, &vc);
        check(near(big, 0.11f * 190 + (0.3f - 0.11f) * kVelBand, 0.1f), "großer Fehler (Aufschwung, Räder 190): kp 0,3 nur im Band, Original-P + 0,19 × 40 = 28,5°, nicht 57°");
    }
    // --- Standardwerte: Original-P ohne Zuschlag, Vorsteuerung −kf·v_soll aus dem Soll
    {
        VelocityControl vc; vc.on = true; vc.dt = kDt; vc.ki = 0;
        BalanceState a, b, c;
        const float f = step(a, 60, 60, 0, false, true, &vc);
        check(near(f, -0.05f * 60, 0.02f), "kf 0,05: Soll 60 ohne Fehler -> −3° (aus dem Soll, nicht dem Ist)");
        const float r = step(b, -40, -40, 0, false, true, &vc);
        check(near(r, 2.0f, 0.02f), "rückwärts: Soll −40 -> +2°");
        const float g = step(c, 0, -190, 0, false, true, &vc);
        check(near(g, c.speed.output + (0.15f - 0.11f) * kVelBand, 1e-4f), "Standard kp 0,15: Aufschwung (Räder 190) Original-P + 0,04 × 40 = 22,5°");
    }
    // --- Halt nach der Fahrt: der Tempo-Anteil geht mit dem Soll auf 0 (kein Nick für ein Tempo, das er nicht mehr fährt)
    {
        VelocityControl vc; vc.on = true; vc.dt = kDt;
        BalanceState b; settle(b);
        for (int i = 0; i < 1000; ++i) step(b, 35, 35, 0, false, true, &vc);   // 4 s am Soll, kein Fehler
        const float drive = b.pitch.target;
        const float stop = step(b, 0, 0, 0, false, true, &vc);
        check(near(drive, -0.05f * 35, 0.05f) && std::fabs(stop) < 0.05f && std::fabs(b.vel_i) < 0.05f,
              "Halt: Soll-Nick −1,75° beim Fahren, 0 beim Stehen, Integral leer");
    }
    // --- Integral: wächst mit ki·Fehler·dt, Grenze, Vorzeichen
    {
        BalanceState b; VelocityControl vc; vc.on = true; vc.dt = kDt; vc.ki = 0.15f;
        settle(b);
        for (int i = 0; i < 250; ++i) step(b, 20, 0, 0, false, true, &vc);   // 1 s, 20 Einheiten Fehler
        check(near(b.vel_i, 3.0f, 0.02f), "Integral: 20 Einheiten über 1 s -> 3°");
        for (int i = 0; i < 1000; ++i) step(b, 20, 0, 0, false, true, &vc);
        check(near(b.vel_i, 8.0f, 1e-4f), "Integral: Grenze i_max 8°");
        for (int i = 0; i < 250; ++i) step(b, 0, 20, 0, false, true, &vc);
        check(near(b.vel_i, 5.0f, 0.02f), "Integral: negativer Fehler baut ab (8° − 3° = 5°)");
        BalanceState o; settle(o);
        for (int i = 0; i < 250; ++i) step(o, 60, 0, 0, false, true, &vc);
        check(near(o.vel_i, 6.0f, 0.02f), "Integral: außerhalb des Bands nur mit dem Bandrand (Fehler 60 wie 40 -> 6° in 1 s)");
        check(b.drive_i == 0, "Fahr-Integral ist auf dem Rahmenweg aus");
    }
    // --- Anti-Windup und freeze
    {
        BalanceState b; VelocityControl vc; vc.on = true; vc.dt = kDt; vc.kf = 0;
        for (int i = 0; i < 250; ++i) step(b, 2000, 0, 0, false, true, &vc);   // P allein 220° > Grenze 100°
        check(b.vel_i == 0 && b.pitch.target == b.speed.output_limit, "Anti-Windup: in der Grenze wächst das Integral nicht");
        BalanceState c; vc.freeze = true;
        for (int i = 0; i < 250; ++i) step(c, 50, 0, 0, false, true, &vc);
        check(c.vel_i == 0, "freeze (Hebeschutz): Integral steht");
    }
    // --- Halten und Ende ohne Sprung
    {
        BalanceState b; VelocityControl vc; vc.on = true; vc.dt = kDt; vc.ki = 0.15f;
        settle(b);
        for (int i = 0; i < 250; ++i) step(b, 20, 0, 0, false, true, &vc);
        const float i0 = b.vel_i;
        for (int i = 0; i < 375; ++i) step(b, 0, 0, 0, true, true, &vc);   // 1,5 s halten
        check(near(b.vel_i, i0 * std::exp(-1.0f), 0.02f), "Halten: Integral klingt mit 1,5 s ab");
        BalanceState c; settle(c);
        for (int i = 0; i < 250; ++i) step(c, 40, 40 - 1e-3f, 0, false, true, &vc);
        for (int i = 0; i < 250; ++i) step(c, 20, 0, 0, false, true, &vc);
        const float i_start = c.vel_i;
        const float before = step(c, 40, 40, 0, false, true, &vc);
        VelocityControl off; off.on = false; off.dt = kDt;
        const float after = step(c, 40, 40, 0, false, true, &off);
        check(std::fabs(after - before) < 0.05f, "Rahmenweg endet: kein Sprung im Soll-Nick");
        for (int i = 0; i < 250; ++i) step(c, 40, 40, 0, false, true, &off);
        check(std::fabs(c.vel_i) < 0.05f * i_start, "Rahmenweg endet: Integral nach 1 s unter 5 % (Zeitkonstante 0,3 s)");
    }
    // --- Rest des Fahr-Integrals klingt beim Wechsel ab
    {
        BalanceState b;
        for (int i = 0; i < 1000; ++i) step(b, 200, 0, 0, false, true, nullptr);   // Fahr-Integral baut auf
        const float d0 = b.drive_i;
        VelocityControl vc; vc.on = true; vc.dt = kDt; vc.ki = 0;
        const float t0 = step(b, 200, 0, 0, false, true, &vc);
        check(d0 > 0.5f && b.drive_i > 0.9f * d0 && near(t0, b.speed.output + (vc.kp - b.speed.kp) * kVelBand - vc.kf * 200 + b.drive_i, 1e-3f), "Wechsel auf den Rahmenweg: Rest des Fahr-Integrals bleibt erst stehen");
        for (int i = 0; i < 1000; ++i) step(b, 200, 0, 0, false, true, &vc);
        check(b.drive_i == 0, "Rest des Fahr-Integrals klingt ab (4 s)");
    }
    // --- geschlossener Kreis (Modell der Messfahrten)
    {
        const LoopResult orig = loop(6, 0, nullptr, 46);
        std::printf("       Modell: Original-P bei Soll 46 -> %.2f × Soll\n", double(orig.v_end / 46));
        check(orig.v_end > 1.5f * 46, "Modell: Original-P läuft auf ~1,8 × Soll (wie am Rider)");
        float worst = 0;
        for (float s : {46.0f, 69.0f, -46.0f, -69.0f}) for (float load : {0.0f, 2.0f, -2.0f}) {
            V::Frame f; f.v = s; f.a = 128; f.jerk = 641;   // xgonav: 0,5 m/s², 2,5 m/s³ in Einheiten von 3,9 mm/s
            VelocityControl vc; vc.on = true;
            const LoopResult r = loop(load == 0 ? 6.0f : 10.0f, load, &vc, 0, &f);
            const float q = r.v_end / s;
            std::printf("       Modell, Soll %+3.0f, Steigung %+.0f°: Ende %.3f × Soll, Spitze %.2f × Soll, Schwankung zuletzt %.2f\n",
                        double(s), double(load), double(q), double(1 + r.err_peak / std::fabs(s)), double(r.osc_late));
            worst = std::max(worst, std::max(std::fabs(q - 1), 0.5f * r.osc_late / std::fabs(s)));
        }
        check(worst < 0.03f, "Modell: vorwärts/rückwärts eben nach 6 s, ±2° Steigung nach 10 s auf ±3 % am Soll, zuletzt < 6 % Schwankung");
    }
    // --- Vorwärts-Versatz wie messfahrt0d (vorwärts 1,5° mehr Nick-Bedarf, rückwärts nicht): beide Richtungen schnell am Soll
    {
        g_fwd_extra = 1.5f;
        float worst_t90 = 0, worst_peak = 0, worst_end = 0; bool need_ok = true;
        for (float s : {46.0f, 69.0f, -46.0f, -69.0f}) {
            V::Frame f; f.v = s; f.a = 128; f.jerk = 641;
            VelocityControl vc; vc.on = true;
            const LoopResult r = loop(6, 0, &vc, 0, &f);
            const float ramp = std::fabs(s) / 128.0f + 128.0f / 641.0f;   // Dauer der Rampe (s)
            std::printf("       Vorwärts-Versatz 1,5°, Soll %+3.0f: 90 %% nach %.2f s (Rampe %.2f s), Spitze %.2f ×, Ende %.3f ×, Soll-Nick am Ende %+.2f°\n",
                        double(s), double(r.t90), double(ramp), double(r.v_peak / std::fabs(s)), double(r.v_end / s), double(r.th_end));
            worst_t90 = std::max(worst_t90, r.t90 < 0 ? 99.0f : r.t90 - ramp);
            if (s > 0) worst_peak = std::max(worst_peak, r.v_peak / s);   // rückwärts überschießt das Modell auch ohne Versatz (1,4–1,5 ×; Rider 1,2 ×)
            worst_end = std::max(worst_end, std::fabs(r.v_end / s - 1));
            if (std::fabs(r.th_end - (0.8f - 0.05f * s + (s > 0 ? 1.5f : 0.0f))) > 0.2f) need_ok = false;   // Bedarf am Soll
        }
        check(worst_t90 < 2.8f, "Versatz: 90 % des Solls spätestens 2,8 s nach der Rampe (Modell träger als der Rider: runde2 +46 ~1,0 s; +46 2,71 s, +69 0,02 s, vor der Führungsgröße 2,62/2,04 s)");
        check(worst_peak < 1.35f && worst_end < 0.03f, "Versatz: vorwärts Spitze < 1,35 × (gemessen 1,4–1,5 ×), beide Richtungen nach 6 s auf ±3 %");
        check(need_ok, "Versatz: Soll-Nick am Soll = Bedarf (vorwärts 2,3° − 0,05·v, rückwärts 0,8° − 0,05·v)");
        g_fwd_extra = 0;
    }
    // --- Anfahrruck (Handfahrt 20261127-080241): Rahmen 0,9 m/s, a 1,79 m/s², ohne Ruck, nach 3 s Stopp. Führungsgröße und
    // geglättete Vorsteuerung: kein Sprung im Soll-Nick (vorher ~10° in einem Takt beim Anfahren und am Rampenende),
    // v_ref höchstens kVelLead vor den Rädern. Das Modell (auch träge, 0,7) folgt schneller als der Rider und schießt über; die
// Grenzen für Spitze und Rückschwung sichern nur gegen Rückschritte (alt: Spitze 1,05–1,27 ×, Rückschwung 0,09–0,25 ×).
    for (float gain : {1.0f, 0.7f}) for (float dir : {1.0f, -1.0f}) {
        g_plant_gain = gain;
        BalanceState b; Plant p; V::State gs; V::Limits gl; gl.v_max = 600; gl.w_max = 300; gl.set = true; gl.unit_mm = kUnit;
        V::Frame f; f.v = dir * 231; f.a = 459; f.jerk = 0;   // 0,9 m/s, 1,79 m/s² in Einheiten von 3,9 mm/s
        V::receive(gs, gl, f, 0); V::tick(gs, gl, 0);
        VelocityControl vc; vc.on = true;
        float th_prev = 0, max_step = 0, lead = 0, t90 = -1, peak = 0, back = 0, t_stop = -1;
        const int n_go = int(3.0f / kDt), n = 2 * n_go;
        for (int i = 0; i < n; ++i) {
            const std::uint32_t t = std::uint32_t((i + 1) * kDt * 1e6f);
            if (i == n_go) { V::Frame z = f; z.v = 0; V::receive(gs, gl, z, t); }
            V::tick(gs, gl, t);
            vc.accel = gs.fwd.a; vc.dt = kDt; vc.unit_mm = kUnit;
            const float th = step(b, gs.v, p.v, p.theta, false, false, &vc);
            if (i > 0) max_step = std::max(max_step, std::fabs(th - th_prev));
            th_prev = th;
            plantStep(p, th, 0);
            lead = std::max(lead, (b.vel_ref - p.v) * (i < n_go ? dir : -dir));   // Vorlauf in Richtung der Änderung
            if (i < n_go) {
                peak = std::max(peak, p.v * dir);
                if (t90 < 0 && p.v * dir >= 0.9f * 231) t90 = (i + 1) * kDt;
            } else {
                back = std::max(back, -p.v * dir);
                if (t_stop < 0 && std::fabs(p.v) < 0.05f * 231) t_stop = (i + 1 - n_go) * kDt;
            }
        }
        std::printf("       Modell %.1f, Anfahrt %+.0f: größter Schritt Soll-Nick %.2f°/Takt, Vorlauf v_ref %.1f, 90 %% nach %.2f s (Rampe 0,50 s), "
                    "Spitze %.2f ×, Stopp in %.2f s, Rückschwung %.2f ×\n", double(gain), double(dir * 231), double(max_step), double(lead),
                    double(t90), double(peak / 231), double(t_stop), double(back / 231));
        check(max_step < 1.0f, "Anfahrt/Stopp ohne Ruck im Rahmen: Soll-Nick ändert sich höchstens 1° je Takt (vorher ~10°)");
        check(lead <= kVelLead + 2.0f, "Führungsgröße höchstens kVelLead vor den Rädern");
        check(t90 > 0 && t90 < 1.2f && peak < 1.4f * 231, "Anfahrt: 90 % nach höchstens 1,2 s, Spitze < 1,4 × (das Modell schießt auch mit dem alten Regler 1,05–1,27 × über)");
        check(t_stop > 0 && t_stop < 1.2f && back < 0.4f * 231, "Stopp: unter 5 % nach höchstens 1,2 s, Rückschwung < 40 % (alter Regler im Modell 9–25 %)");
    }
    g_plant_gain = 1;
    // --- Mindestzeit je Tempowechsel (kVelMinRampS): Generator springt mit a_max, v_ref braucht >= kVelMinRampS
    {
        // Zeit, bis v_ref von v0 auf v1 ist; Räder folgen v_ref (Vorlauf kVelLead greift nicht), Generator mit a = 450 E/s²
        // a_end: |a| von v_ref im letzten Takt vor dem Ziel; mono: |a| fällt im Auslauf nicht wieder an; over: über v1 hinaus
        struct Lauf { float a_peak = 0, a_end = 0; bool mono = true, over = false; };
        auto ramp = [](float v0, float v1, bool goal_on, float taper, Lauf& r) {
            BalanceState b; Wheels w; VelocityControl vc; vc.on = true; vc.dt = 0.004f; vc.unit_mm = 3.97f;
            vc.goal_on = goal_on; vc.goal = v0; vc.taper_s = taper; r = Lauf();
            float gen = v0;
            for (int i = 0; i < 100; ++i) { vc.accel = 0; updateBalance(b, gen, b.vel_ref, b.vel_ref, 0, 0, 0, 18, false, w, true, &vc); }
            vc.goal = v1;
            float a_prev = 0; bool falling = false;
            for (int i = 0; i < 1000; ++i) {
                const float step = 450.0f * vc.dt, dv = v1 - gen;
                vc.accel = std::fabs(dv) > 1e-6f ? std::copysign(450.0f, dv) : 0.0f;
                gen = std::fabs(dv) <= step ? v1 : gen + std::copysign(step, dv);
                const float before = b.vel_ref;
                updateBalance(b, gen, b.vel_ref, b.vel_ref, 0, 0, 0, 18, false, w, true, &vc);
                const float a = std::fabs(b.vel_ref - before) / vc.dt;
                r.a_peak = std::max(r.a_peak, a);
                if (a < a_prev - 1e-3f) falling = true; else if (falling && a > a_prev + 1.0f) r.mono = false;
                if ((v1 - b.vel_ref) * (v1 - v0) < 0) r.over = true;
                if (b.vel_ref != v1) r.a_end = a;
                a_prev = a;
                if (b.vel_ref == v1 && gen == v1) return (i + 1) * vc.dt;
            }
            return -1.0f;
        };
        Lauf off, on, big, big_off;
        const float t_off = ramp(27, 0, false, 0, off), t_on = ramp(27, 0, true, 0, on);
        const float t_big = ramp(0, 227, true, 0, big), t_big_off = ramp(0, 227, false, 0, big_off);
        std::printf("       ohne Auslauf: 27 -> 0 E: ohne Mindestzeit %.3f s (a %.0f E/s²), mit %.3f s (a %.0f E/s²); 0 -> 227 E: mit %.3f s, ohne %.3f s\n",
                    double(t_off), double(off.a_peak), double(t_on), double(on.a_peak), double(t_big), double(t_big_off));
        check(t_off > 0 && t_off < 0.08f, "ohne Zieltempo (goal_on aus): v_ref folgt dem Generator wie bisher (~60 ms)");
        check(t_on >= kVelMinRampS - 0.01f && t_on <= kVelMinRampS + 0.02f && on.a_peak <= 27.0f / kVelMinRampS + 0.5f,
              "27 -> 0 E: Bremsen dauert kVelMinRampS, a = 27 E / 0,3 s");
        check(std::fabs(t_big - t_big_off) < 0.005f, "0 -> 227 E: großer Wechsel unverändert mit a_max");
        // --- Auslauf (kVelTaperS): Anfang mit a_max, in den letzten T fällt a linear auf 0, jeder Wechsel T/2 länger
        Lauf tb, ts, toff;
        const float T = kVelTaperS;
        const float t_tb = ramp(0, 227, true, T, tb), t_ts = ramp(27, 0, true, T, ts), t_toff = ramp(27, 0, false, T, toff);
        std::printf("       Auslauf %.2f s: 0 -> 227 E %.3f s (a %.0f, zuletzt %.1f E/s²); 27 -> 0 E %.3f s (a %.0f, zuletzt %.1f E/s²)\n",
                    double(T), double(t_tb), double(tb.a_peak), double(tb.a_end), double(t_ts), double(ts.a_peak), double(ts.a_end));
        check(std::fabs(tb.a_peak - 450.0f) < 1.0f, "Auslauf: Anfahren sofort mit a_max");
        check(std::fabs(t_tb - (t_big + 0.5f * T)) < 0.02f, "Auslauf: 0 -> 227 E dauert T/2 länger");
        check(std::fabs(t_ts - (kVelMinRampS + 0.5f * T)) < 0.02f, "Auslauf: Stopp aus 27 E dauert Mindestzeit + T/2");
        check(tb.mono && ts.mono, "Auslauf: a fällt zum Ziel hin, ohne wieder anzusteigen");
        check(tb.a_end < 0.05f * 450.0f && ts.a_end < 0.05f * 90.0f, "Auslauf: Ankunft mit a nahe 0 (kein Sprung im Soll-Nick)");
        check(!tb.over && !ts.over, "Auslauf: v_ref schießt nicht über das Ziel");
        check(std::fabs(t_toff - t_off) < 1e-6f, "Auslauf: ohne Zieltempo (goal_on aus) unverändert");
    }
    std::printf(fail ? "\nFEHLER\n" : "\nalle ok\n");
    return fail;
}
