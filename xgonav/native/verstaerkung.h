// Verstärkung der Kamera umschalten (Nutzer 2026-11-24): Bild zu hell -> Automatik, zu dunkel -> fest (16).
//
// Die feste Verstärkung 16 bei 20 ms Belichtung brennt bei hellem Licht aus; die Automatik von libcamera regelt nur
// bis 8 und ist im Dunkeln zu dunkel. Gemessen wird mit bild_werte (linsefast.cpp) am entzerrten Bild, umgeschaltet in
// cam_get (camfast.cpp), beides im Kamera-Faden ohne Python.
//
//   fest --(Anteil ausgefressen > bright_frac ODER Mittel > bright_mean, dwell_s lang)--> Automatik
//   Automatik --(gemeldete Verstärkung am Anschlag UND Mittel < dark_mean, dwell_s lang)--> fest
//
// Nach jedem Wechsel hold_s keine weitere. Steht im Web ein Handwert (weder 0 noch der feste Wert), ruht das
// Umschalten. Gegen Flattern: Mittel 120 bei 16 ergibt mit 8 etwa 85 (Gamma), das liegt über dark_mean 70.
#pragma once

#include <cmath>
#include <cstdint>

struct GainCfg {            // gleiche Reihenfolge wie camera._GainCfg
    double auto_max, dark_mean, bright_frac, bright_mean, dwell_s, hold_s;
    double fest;            // feste Verstärkung, auf die im Dunkeln geschaltet wird
    double mess_s;          // Abstand der Messungen
    int32_t sat;            // ab diesem Kanalwert gilt ein Pixel als ausgefressen
    int32_t an;             // 0 = nur messen (Dunkelangst, Augen zuhalten)
};
static_assert(sizeof(GainCfg) == 72, "GainCfg passt nicht zu camera._GainCfg");

struct GainSwitch {
    GainCfg cfg{};
    double seit = -1.0;            // Bedingung für einen Wechsel steht seit, < 0 = steht nicht
    double gesperrt_bis = -1e9;

    // true = umschalten, dann steht der neue Sollwert in ziel (0 = Automatik)
    bool schritt(double t, double mittel, double anteil, double ist, double soll, double* ziel) {
        bool wechsel;
        if (soll == 0.0) {
            wechsel = ist >= cfg.auto_max - 0.5 && mittel < cfg.dark_mean;
            *ziel = cfg.fest;
        } else if (std::fabs(soll - cfg.fest) < 1e-4) {
            wechsel = anteil > cfg.bright_frac || mittel > cfg.bright_mean;
            *ziel = 0.0;
        } else {                   // Handwert aus dem Web: ruhen
            wechsel = false;
        }
        if (!cfg.an || !wechsel || t < gesperrt_bis) {
            seit = -1.0;
            return false;
        }
        if (seit < 0.0) seit = t;
        if (t - seit < cfg.dwell_s) return false;
        seit = -1.0;
        gesperrt_bis = t + cfg.hold_s;
        return true;
    }
};
