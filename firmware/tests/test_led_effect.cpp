// Host-Test 06-leds: LED-Effekt des Clients (Register 0x13, board_support.h LedEffect).
// Er ersetzt nur die Nutzerfarben: Puls, Glimmen, Lauflicht, Blitz, Maske, Wiederholungen, Ende; Bilder der
// Firmware (Fehler, Pi aus, Grün beim Fahren) gehen vor.
// Aufruf: firmware/tests/run.sh test_led_effect
#include "board_support.h"
#include "command_protocol.h"
#include <cstdint>
#include <cstdio>

using namespace rider::board;

static int fail = 0;
static void check(bool ok, const char* what) {
    std::printf("%s %s\n", ok ? "ok    " : "FEHLER", what);
    if (!ok) fail = 1;
}
static bool near(std::uint8_t v, int want, int tol = 2) { return v >= want - tol && v <= want + tol; }

int main() {
    const Rgb pink = paletteColor(kUserLedPalette);
    LedPixels user, out;
    user.fill(pink);
    const std::uint32_t t0 = 0xfffffe00u;   // über den Überlauf von millis()

    {   // Rahmen: genau 7 Byte, Register 0x13
        rider2::protocol::CommandEvent e; e.type = 0; e.reg = 0x13; e.length = 7;
        check(rider2::protocol::validCommand(e) && rider2::protocol::commandKind(e) == rider2::protocol::CommandKind::LedEffect, "0x13 mit 7 Byte gültig");
        e.length = 6; check(!rider2::protocol::validCommand(e), "0x13 mit 6 Byte abgelehnt");
    }
    {   // Auswerten: Vorgaben für Periode 0 und Maske 0, unbekannter Effekt
        LedEffect fx;
        const std::uint8_t d[7] = {1, 10, 20, 30, 0, 0, 0};
        check(parseLedEffect(d, t0, fx) && fx.kind == 1 && fx.color == Rgb{10, 20, 30} && fx.period_ms == 1000 && fx.repeats == 0
              && fx.mask == 0x0f && fx.start_ms == t0, "Periode 0 = 1 s, Maske 0 = alle, Start = jetzt");
        const std::uint8_t d2[7] = {4, 1, 2, 3, 25, 3, 0xf5};
        check(parseLedEffect(d2, 5, fx) && fx.period_ms == 250 && fx.repeats == 3 && fx.mask == 0x05, "Periode in 10 ms, Maske nur bit0..3");
        const std::uint8_t d3[7] = {5, 1, 2, 3, 25, 3, 1};
        check(!parseLedEffect(d3, 5, fx) && fx.kind == 4, "Effekt 5 unbekannt, alter Effekt bleibt");
    }
    {   // aus: Nutzerfarben
        LedEffect fx;
        renderLedEffect(fx, t0, user, out);
        check(!ledEffectActive(fx, t0) && out == user, "ohne Effekt die Nutzerfarben");
    }
    {   // Puls: dunkel -> Farbe -> dunkel, endlos
        LedEffect fx; const std::uint8_t d[7] = {1, 200, 100, 0, 100, 0, 0};
        parseLedEffect(d, t0, fx);
        renderLedEffect(fx, t0, user, out); check(out[0] == Rgb{0, 0, 0} && out[3] == Rgb{0, 0, 0}, "Puls: Phase 0 dunkel");
        renderLedEffect(fx, t0 + 500, user, out); check(near(out[1].r, 200) && near(out[1].g, 100) && out[1].b == 0, "Puls: halbe Periode volle Farbe");
        renderLedEffect(fx, t0 + 250, user, out); check(near(out[2].r, 100) && near(out[2].g, 50), "Puls: Viertelperiode halbe Farbe");
        check(ledEffectActive(fx, t0 + 3600000u), "Wiederholungen 0: läuft, bis er abgeschaltet wird");
    }
    {   // Glimmen: 30 % .. 100 %
        LedEffect fx; const std::uint8_t d[7] = {2, 200, 0, 0, 50, 0, 0};
        parseLedEffect(d, t0, fx);
        renderLedEffect(fx, t0, user, out); check(near(out[0].r, 60), "Glimmen: unten 30 %");
        renderLedEffect(fx, t0 + 250, user, out); check(near(out[0].r, 200), "Glimmen: oben 100 %");
    }
    {   // Lauflicht: Punkt bei t = i·T/4 auf LED i
        LedEffect fx; const std::uint8_t d[7] = {3, 255, 255, 255, 40, 0, 0};
        parseLedEffect(d, t0, fx);
        bool ok = true;
        for (unsigned i = 0; i < 4; ++i) {
            renderLedEffect(fx, t0 + i * 100, user, out);
            for (unsigned k = 0; k < 4; ++k) ok = ok && (k == i ? out[k].r >= 253 : out[k].r <= kCalibrationSpinMin + 2);
        }
        check(ok, "Lauflicht: heller Punkt 0 -> 1 -> 2 -> 3, die anderen glimmen");
    }
    {   // Blitz mit Maske und 3 Wiederholungen
        LedEffect fx; const std::uint8_t d[7] = {4, 0, 0, 255, 20, 3, 0x05};
        parseLedEffect(d, t0, fx);
        renderLedEffect(fx, t0 + 10, user, out);
        check(out[0] == Rgb{0, 0, 255} && out[2] == Rgb{0, 0, 255} && out[1] == pink && out[3] == pink, "Blitz: an in der Maske, sonst Nutzerfarbe");
        renderLedEffect(fx, t0 + 100, user, out);
        check(out[0] == Rgb{0, 0, 0} && out[1] == pink, "Blitz: nach 1/8 der Periode aus");
        renderLedEffect(fx, t0 + 410, user, out);
        check(ledEffectActive(fx, t0 + 599) && out[0] == Rgb{0, 0, 255}, "Blitz: dritte Periode läuft");
        renderLedEffect(fx, t0 + 600, user, out);
        check(!ledEffectActive(fx, t0 + 600) && out == user, "nach 3 Perioden zu Ende: Nutzerfarben");
    }
    {   // Vorrang: Bilder der Firmware gehen vor, der Effekt ersetzt nur die Nutzerfarben
        LedEffect fx; const std::uint8_t d[7] = {2, 0, 0, 200, 100, 0, 0};
        parseLedEffect(d, t0, fx);
        LedPixels base, px;
        renderLedEffect(fx, t0 + 500, user, base);
        LedControl c; c.robot_mode = 1;
        check(renderLeds(c, t0 + 500, base, px) && px == base && near(px[0].b, 200), "balancierend im Stand: der Effekt");
        c.forward_request = 50;
        check(renderLeds(c, t0 + 500, base, px) && px[0].g == 240 && px[0].b == 0, "beim Fahren: Grün");
        c = LedControl{}; c.robot_mode = 254; c.fault = LedFault::Manual;
        check(renderFaultLeds(c, t0 + 500, px) && px[0] == Rgb{200, 70, 0}, "nach 254: Amber");
        c = LedControl{}; c.robot_mode = 253;
        check(!renderShutdownLeds(c, t0, px) && !renderFaultLeds(c, t0, px) && !renderLeds(c, t0, base, px), "liegend ohne Fehler: kein Bild der Firmware, der Effekt wird gezeigt");
    }
    {   // „Pi aus“: 9-mal blau blinken (4,5 s), dann dunkel; geht dem Effekt und allem anderen vor
        LedControl c; c.robot_mode = 254; c.fault = LedFault::Manual; c.pi_off = true; c.pi_off_ms = t0;
        LedPixels px; int on = 0; bool last = false, ok = true;
        for (std::uint32_t t = 0; t < 6000; t += 10) {
            ok = ok && renderShutdownLeds(c, t0 + t, px);
            const bool lit = px[0] == kShutdownColor;
            ok = ok && (lit || px[0] == Rgb{0, 0, 0});
            if (lit && !last) ++on;
            last = lit;
            if (t >= 4500) ok = ok && !lit;
        }
        check(ok && on == 9 && kPiOffBlinks * 2 * kPiOffBlinkMs == 4500, "Pi aus: 9-mal blau in 4,5 s, danach dunkel");
    }
    std::printf(fail ? "FEHLER\n" : "alle ok\n");
    return fail;
}
