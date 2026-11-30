// Host-Test 08-velocity: Kleinfahrt auf dem Rahmenweg (control/rider_motion.h CreepControl, kHeadRelaxTau).
// Prüft: aus = Original bitgleich; zwischen 1 und kCreepMax Einheiten bleibt das Halten an, der Haltepunkt wandert mit
// v·dt, die Korrektur ist stetig bis zum Fahrweg; blockiertes Rad lädt keine Feder auf; kein Einrasten aus schneller
// Fahrt; Kursziel nach Bewegungsende ohne Sprung.
// Aufruf: firmware/tests/run.sh test_creep_hold
#include "control/rider_motion.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

using namespace rider::control;

static int fail = 0;
static void check(bool ok, const char* what) {
    std::printf("%s %s\n", ok ? "ok    " : "FEHLER", what);
    if (!ok) fail = 1;
}

constexpr float kGain = 675.0f, kUnit = 3.97f, kDt = 0.004f;

static CreepControl creep(float meas = 0) {
    CreepControl c; c.on = true; c.dt = kDt; c.unit_mm = kUnit; c.meas = meas; return c;
}
// bis mode 2 stehen (Original-Weg)
static void settle(HoldState& h, std::uint32_t& t, float pos, const CreepControl* cc) {
    for (int i = 0; i < 200; ++i, t += 4) updatePositionHold(h, t, 1, 0.0f, 128, pos, 0.0f, true, true, kGain, cc);
}

int main() {
    // --- aus: bitgleich zum Aufruf ohne CreepControl (Stand, Kleinfahrt, Fahrt, wieder Stand)
    {
        HoldState a, b, c; CreepControl off = creep(); off.on = false;
        bool same = true; float pos = 0;
        for (std::uint32_t t = 3000; t < 9000; t += 4) {
            const float v = t < 4000 ? 0.0f : t < 5000 ? 3.0f : t < 6000 ? 25.0f : t < 7000 ? 6.0f : 0.0f;
            pos += v * kUnit * 1e-3f * kDt * 0.9f;
            updatePositionHold(a, t, 1, v, 128, pos, 0.0f, true, true, kGain);
            updatePositionHold(b, t, 1, v, 128, pos, 0.0f, true, true, kGain, nullptr);
            updatePositionHold(c, t, 1, v, 128, pos, 0.0f, true, true, kGain, &off);
            auto eq = [](const HoldState& x, const HoldState& y) {
                return x.mode == y.mode && x.began_ms == y.began_ms && x.last_disabled_ms == y.last_disabled_ms &&
                       std::memcmp(&x.position, &y.position, sizeof x.position) == 0 &&
                       std::memcmp(&x.correction, &y.correction, sizeof x.correction) == 0;
            };
            same = same && eq(a, b) && eq(a, c);
        }
        check(same, "aus (nullptr oder on=false): Halten bitgleich zum Original");
    }
    // --- Kleinfahrt: Haltepunkt wandert mit v·dt, Halten bleibt an
    {
        HoldState h; std::uint32_t t = 3000; const auto cc = creep();
        settle(h, t, 0.0f, &cc);
        check(h.mode == 2, "Stand: Halten an");
        const float p0 = h.position;
        for (int i = 0; i < 250; ++i, t += 4) updatePositionHold(h, t, 1, 3.0f, 128, h.position, 0.0f, true, true, kGain, &cc);  // Räder folgen genau
        const float want = 3.0f * kUnit * 1e-3f * 1.0f;
        std::printf("       1 s mit 3 E: Haltepunkt %.3f mm (Soll %.3f mm)\n", double((h.position - p0) * 1e3f), double(want * 1e3f));
        check(h.mode == 2, "3 E: Halten bleibt an (Original: mode 0)");
        check(std::fabs((h.position - p0) - want) <= 0.01f * want, "3 E, 1 s: Haltepunkt wandert um 3 × unit_mm mm (±1 %)");
    }
    // --- Rampe 0 -> 24 E, Räder folgen (2 % hinter dem Haltepunkt): stetig, Fahrweg ab kCreepMax
    {
        HoldState h; std::uint32_t t = 3000; float pos = 0; auto cc = creep();
        settle(h, t, pos, &cc);
        float last = h.correction, max_step = 0, at_exit = -1, corr_max = 0; bool exit_ok = true; std::uint8_t prev_mode = h.mode;
        for (int i = 0; i < 3000; ++i, t += 4) {
            const float v = std::min(24.0f, i * 24.0f / 2500.0f);
            pos += v * kUnit * 1e-3f * kDt * 0.98f;
            cc.meas = v * 0.98f;
            updatePositionHold(h, t, 1, v, 128, pos, 0.0f, true, true, kGain, &cc);
            max_step = std::max(max_step, std::fabs(h.correction - last)); last = h.correction;
            corr_max = std::max(corr_max, h.correction);
            if (prev_mode == 2 && h.mode == 0) { at_exit = v; }
            if (v < kCreepMax - 1.0f && h.mode != 2) exit_ok = false;
            prev_mode = h.mode;
        }
        std::printf("       Rampe 0 -> 24 E: Korrektur bis %.2f E, größter Sprung je Takt %.4f E, Fahrweg ab %.2f E\n",
                    double(corr_max), double(max_step), double(at_exit));
        check(exit_ok, "bis kurz vor kCreepMax durchgehend Halten");
        check(at_exit >= kCreepMax - 1.0f && h.mode == 0 && h.correction == 0, "ab kCreepMax Fahrweg, Korrektur 0");
        // Ende durch den Sollwert: das geglättete Radtempo hängt ~0,15 s nach, ein kleiner Rest (g < 0,1) fällt weg
        check(max_step < 0.5f, "Korrektur stetig (kein Sprung > 0,5 E je Takt)");
    }
    // --- Rad steckt bei 11 E (vorher: ~3 s Stillstand ohne Halten): Halten schiebt mit voller Kraft
    {
        HoldState h; std::uint32_t t = 3000; const auto cc = creep(0.0f);
        settle(h, t, 0.0f, &cc);
        for (int i = 0; i < 250; ++i, t += 4) updatePositionHold(h, t, 1, 11.0f, 128, 0.0f, 0.0f, true, true, kGain, &cc);
        check(h.mode == 2 && std::fabs(h.correction - kCreepLeadM * kGain) < 1e-2f, "11 E, Rad steht 1 s: Halten an, Korrektur = kCreepLeadM × gain (13,5 E)");
        // Rad rollt mit 22 E: Korrektur blendet aus, Kleinfahrt endet ohne Sprung
        auto roll = creep(22.0f); float pos = 0, last = h.correction, max_step = 0;
        for (int i = 0; i < 500; ++i, t += 4) {
            pos += 22.0f * kUnit * 1e-3f * kDt;
            updatePositionHold(h, t, 1, 11.0f, 128, pos, 0.0f, true, true, kGain, &roll);
            max_step = std::max(max_step, std::fabs(h.correction - last)); last = h.correction;
        }
        std::printf("       11 E, Rad rollt mit 22 E: größter Korrekturschritt %.3f E\n", double(max_step));
        check(h.mode == 0 && h.correction == 0, "Rad rollt über kCreepMax: Kleinfahrt endet");
        check(max_step < 1.0f, "Ausblenden über das geglättete Radtempo (kein Sprung > 1 E je Takt)");
    }
    // --- Rad blockiert: Haltepunkt höchstens kCreepLeadM voraus
    {
        HoldState h; std::uint32_t t = 3000; const auto cc = creep();
        settle(h, t, 0.0f, &cc);
        for (int i = 0; i < 500; ++i, t += 4) updatePositionHold(h, t, 1, 5.0f, 128, 0.0f, 0.0f, true, true, kGain, &cc);
        check(h.mode == 2 && std::fabs(h.position) <= kCreepLeadM + 1e-6f, "blockiert 2 s mit 5 E: Haltepunkt <= kCreepLeadM voraus");
        check(h.correction > 0 && h.correction <= kCreepLeadM * kGain + 1e-3f, "Korrektur vorwärts, begrenzt");
    }
    // --- Einrasten nur bei langsamen Rädern
    {
        HoldState h; std::uint32_t t = 3000; const auto fast = creep(20.0f), slow = creep(4.0f);
        for (int i = 0; i < 50; ++i, t += 4) updatePositionHold(h, t, 1, 30.0f, 128, 0.1f, 0.0f, true, true, kGain, &fast);
        updatePositionHold(h, t, 1, 5.0f, 128, 0.1f, 0.0f, true, true, kGain, &fast); t += 4;
        check(h.mode == 0 && h.correction == 0, "Sollwert 5 E, Räder 20 E: kein Halten (Bremsen aus der Fahrt wie bisher)");
        updatePositionHold(h, t, 1, 5.0f, 128, 0.1f, 0.0f, true, true, kGain, &slow);
        check(h.mode == 2 && std::fabs(h.correction) < 0.1f, "Räder 4 E: Halten sofort, Korrektur ~0 (kein Sprung)");
    }
    // --- Kleinfahrt -> Stand: Halten bleibt, Punkt steht
    {
        HoldState h; std::uint32_t t = 3000; const auto cc = creep();
        settle(h, t, 0.0f, &cc);
        for (int i = 0; i < 100; ++i, t += 4) updatePositionHold(h, t, 1, 4.0f, 128, 0.0f, 0.0f, true, true, kGain, &cc);
        const float p = h.position, c = h.correction;
        updatePositionHold(h, t, 1, 0.0f, 128, 0.0f, 0.0f, true, true, kGain, &cc);
        check(h.mode == 2 && h.position == p && std::fabs(h.correction - c) < 0.05f, "4 E -> 0: Halten bleibt, Haltepunkt steht, Korrektur stetig");
    }
    // --- Kursziel nach Bewegungsende: weich statt Sprung (heading_hold an), Ziel = Ist ohne heading_hold
    {
        TurnControl on; on.on = true; on.dt = kDt;
        auto run = [](const TurnControl* tc, bool hold_heading, float& max_jump, float& end_err) {
            HeadingState s; Wheels w; std::uint32_t t = 3000; max_jump = 0;
            for (int i = 0; i < 50; ++i, t += 4) addHeadingCorrection(s, w, t, 1, hold_heading, 15.0f, 0, 0, 0.0f, false, 0, tc);   // Fahrt, Kurs 0
            const float yaw = 2.0f;   // Kurs nach der Fahrt 2° neben dem Ziel
            float prev = s.target;
            for (int i = 0; i < 250; ++i, t += 4) {
                addHeadingCorrection(s, w, t, 1, hold_heading, 0, 0, 0, yaw, false, 0, tc);
                max_jump = std::max(max_jump, std::fabs(s.target - prev)); prev = s.target;
            }
            end_err = yaw - s.target;
        };
        float j_on, e_on, j_off, e_off, j_nh, e_nh;
        run(&on, true, j_on, e_on); run(nullptr, true, j_off, e_off); run(&on, false, j_nh, e_nh);
        std::printf("       Kursziel 2° daneben: Rahmenweg größter Schritt %.3f°, Rest %.3f°; Original Schritt %.3f°\n",
                    double(j_on), double(e_on), double(j_off));
        check(j_off > 1.9f, "Original: Ziel springt um 2° auf den Ist-Kurs");
        check(j_on < 2.0f * (1.0f - std::exp(-kDt / kHeadRelaxTau)) + 1e-4f && std::fabs(e_on) < 0.05f,
              "Rahmenweg: Ziel läuft mit kHeadRelaxTau hin, Rest < 0,05°");
        check(std::fabs(e_nh) < 1e-6f, "Rahmenweg ohne heading_hold: Ziel = Ist-Kurs im Stand");
    }
    std::printf(fail ? "\nFEHLER\n" : "\nalle ok\n");
    return fail;
}
