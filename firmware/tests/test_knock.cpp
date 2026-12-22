// Host-Test 02-pi-interface: Klopfdetektor (knock.h) und die Bytes 28..32 des IMU-Stroms, Register 0x1d (Akku).
// Aufruf: firmware/tests/run.sh test_knock
#include "knock.h"
#include "imu_stream.h"
#include "command_protocol.h"
#include <cstdint>
#include <cstdio>
#include <cstring>

using namespace rider2;

static int fail = 0;
static void check(bool ok, const char* what) {
    std::printf("%s %s\n", ok ? "ok    " : "FEHLER", what);
    if (!ok) fail = 1;
}

// n Proben im 3-ms-Raster
static void run(knock::State& s, const knock::Config& c, int n, float g, bool quiet = true) {
    for (int k = 0; k < n; ++k) knock::update(s, c, g, 3.0f, quiet);
}

int main() {
    using namespace knock;
    const Config c;
    check(centiG(0.254f) == 25 && centiG(0) == 0 && centiG(-1) == 0 && centiG(9) == 255 && centiG(0.0f / 0.0f) == 0,
          "0,01 g: runden, sättigen, nicht endlich -> 0");

    {   // Ruhe: scharf nach settle_ms, nichts gezählt
        State s;
        run(s, c, 50, 1.0f);
        check(!s.armed && s.count == 0, "nach 150 ms noch unscharf");
        run(s, c, 60, 1.0f);
        check(s.armed && s.count == 0 && takeWindowPeak(s) == 0, "nach 330 ms Ruhe scharf, kein Klopfen, Fensterspitze 0");
    }
    {   // ein Klaps: eine Probe 1,6 g, danach Ausschwingen innerhalb der Sperrzeit
        State s;
        run(s, c, 200, 1.0f);
        run(s, c, 1, 1.6f);
        check(s.count == 0, "gezählt wird erst nach dem Sammeln der Spitze");
        run(s, c, 2, 1.9f);
        run(s, c, 8, 0.8f);
        check(s.count == 1 && s.strength >= 85 && s.strength <= 90, "ein Klaps: Zähler 1, Stärke = Spitze (~0,88 g)");
        run(s, c, 30, 1.3f);
        check(s.count == 1, "Ausschwingen in der Sperrzeit zählt nicht");
        const std::uint8_t w = takeWindowPeak(s);
        check(w >= 85 && w <= 90 && takeWindowPeak(s) == 0, "Fensterspitze = größte Abweichung, danach zurückgesetzt");
        run(s, c, 200, 1.0f);
        run(s, c, 1, 1.4f);
        run(s, c, 20, 1.0f);
        check(s.count == 2 && s.strength >= 35 && s.strength <= 42, "zweiter, leichter Klaps: Zähler 2, Stärke ~0,4 g");
    }
    {   // unter der Schwelle
        State s;
        run(s, c, 200, 1.0f);
        run(s, c, 3, 1.2f);
        run(s, c, 50, 1.0f);
        check(s.count == 0 && takeWindowPeak(s) >= 18, "0,2 g zählt nicht, steht aber in der Fensterspitze");
    }
    {   // unscharf: Fahrbefehl, und Einschwingzeit danach
        State s;
        run(s, c, 200, 1.0f);
        run(s, c, 5, 1.0f, false);
        check(!s.armed, "Bedingung weg: sofort unscharf");
        run(s, c, 1, 1.8f, false);
        run(s, c, 20, 1.0f, false);
        run(s, c, 50, 1.0f);
        run(s, c, 1, 1.8f);
        run(s, c, 20, 1.0f);
        check(s.count == 0 && takeWindowPeak(s) >= 75, "unscharf und in der Einschwingzeit zählt nichts, Fensterspitze misst trotzdem");
        run(s, c, 120, 1.0f);
        run(s, c, 1, 1.8f);
        run(s, c, 20, 1.0f);
        check(s.count == 1, "nach der Einschwingzeit zählt es wieder");
    }
    {   // Bedingung fällt während des Sammelns weg: verworfen
        State s;
        run(s, c, 200, 1.0f);
        run(s, c, 1, 1.8f);
        run(s, c, 20, 1.0f, false);
        check(s.count == 0, "Klopfen beim Losfahren wird verworfen");
    }
    {   // Lücke und unbrauchbare Proben
        State s;
        run(s, c, 200, 1.0f);
        knock::update(s, c, 1.8f, 100.0f, true);
        check(!s.armed && s.count == 0, "Lücke > max_dt: neu einschwingen, nichts zählen");
        knock::update(s, c, 0.0f / 0.0f, 3.0f, true);
        check(s.mean_g == 1.8f, "nicht endliche Probe wird übergangen");
    }
    {   // langsame Änderung (Kippen beim Absetzen) zählt nicht
        State s;
        run(s, c, 200, 1.0f);
        for (int k = 0; k < 400; ++k) knock::update(s, c, 1.0f + 0.0003f * k, 3.0f, true);
        check(s.count == 0, "langsame Drift von |a| zählt nicht");
    }
    {   // Zähler läuft über
        State s;
        Config f = c;
        run(s, f, 200, 1.0f);
        for (int k = 0; k < 258; ++k) { run(s, f, 1, 1.8f); run(s, f, 300, 1.0f); }
        check(s.count == 2, "Zähler läuft nach 255 über");
    }
    {   // Strompaket: Bytes 28..32, Länge 33 + Rahmen
        imustream::Sample x;
        x.seq = 7; x.knock_count = 3; x.knock_strength = 88; x.lift = imustream::kLiftActive | 5;
        x.flags = imustream::kFlagKnockArmed | imustream::kFlagLedEffect; x.accel_peak = 12;
        std::uint8_t out[imustream::kFrame];
        const std::size_t n = imustream::buildPacket(x, out, sizeof out);
        check(n == 41 && out[2] == 41 && out[3] == 0x14 && out[4] == 0x11, "Paket 41 Byte, Typ 0x14, Register 0x11");
        const std::uint8_t* d = out + 5;
        check(d[28] == 3 && d[29] == 88 && d[30] == 0x85 && d[31] == 3 && d[32] == 12 && d[26] == 0xff && d[27] == 0xff,
              "Bytes 28..32: Zähler, Stärke, Hebeschutz, Flags, Fensterspitze; Höhe unverändert bei 26");
    }
    {   // Register 0x1d
        protocol::Telemetry t;
        t.battery_mv = 7812; t.battery_adc = 2077; t.battery_percent = 63.7f; t.battery_valid = true;
        protocol::CommandEvent e; e.type = 2; e.reg = 0x1d; e.length = 1; e.data[0] = 6;
        std::uint8_t out[32];
        check(protocol::validCommand(e), "0x1d ist lesbar");
        const std::size_t n = protocol::buildReadResponse(e, t, out, sizeof out);
        const std::uint8_t* d = out + 5;
        check(n == 14 && (d[0] | d[1] << 8) == 7812 && (d[2] | d[3] << 8) == 2077 && d[4] == 63 && d[5] == 1,
              "0x1d: 6 Byte, mV, ADC roh, Prozent, gültig");
        t.battery_valid = false;
        protocol::buildReadResponse(e, t, out, sizeof out);
        check(out[5 + 5] == 0, "0x1d: Flags 0, solange kein Blockmittel da ist");
    }
    std::printf(fail ? "FEHLER\n" : "alle ok\n");
    return fail;
}
