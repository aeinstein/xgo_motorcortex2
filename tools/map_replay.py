#!/usr/bin/env python3
"""Raumkarte aus einer Rohaufnahme nachrechnen, je Variante eine Karte. Nur am PC, liest nur.

  python tools/map_replay.py FAHRT --config rider/config.toml --out vgl/
  python tools/map_replay.py FAHRT --config rider/config.toml --out vgl/ --variante spaet2:versatz=80

Wozu: Am Rider entstehen Doppelwände. Dieselbe Fahrt wird mit einzeln umgeschalteten Ursachen neu
eingetragen; die Karten stehen nebeneinander in FAHRT_karten.png, Kennzahlen in FAHRT.json. Was die
Doppelwand beseitigt, zeigt das Bild; die Kennzahlen sind Beiwerk.

Die Bodengrenze kommt aus FloorNet ([freespace] net oder --netz, braucht den C++-Kern), je Bild einmal
gerechnet (jedes zweite Bild, wie live) und für alle Varianten
verwendet. Eine Variante ist "name:schlüssel=wert,..." und ändert die Basis:
  versatz=MS       Pose zur Zeit Bildzeit + MS aus der aufgezeichneten Posenfolge (Basis 0 = Pose des Bildes,
                   so trägt die App seit 2026-12-01 ein, App._bildpose; davor ein Bild früher, Variante bild_frueher)
  sperre=DPS       Drehratensperre (Basis: grid.max_turn_dps)
  ruhe=S           nach einer Drehung über 60 °/s (geglättet) noch so lange nichts eintragen (Basis 0; in der App 2026-11-17 entfernt)
  quelle=rad|pose  Drehrate aus dem Radkurs beim Eintreffen des Ergebnisses (Basis, wie App) oder aus dem
                   Kurs der Pose zur Bildzeit
  ankunft=N        so viele Bilder später trifft das Ergebnis ein (Basis 2)
  roll=GRAD|imu    Grenzzeile je Spalte um diesen Roll gedreht; imu = Roll aus den Proben der Aufnahme
                   (nur Aufnahmen mit IMU-Proben), abzüglich --roll-ref
  kurs=imu         Kurs zur Bildzeit aus den IMU-Proben der Aufnahme statt aus der Posenfolge
  kursfaktor=F     Kursänderungen der Posenfolge mal F, Weg mitgedreht (Skalenfehler des IMU-Kurses, z. B. 1.0113)
  kursdatei=PFAD   Kurskorrektur über der Zeit aus einer JSON-Datei [[t, Grad], ...], Weg mitgedreht
  rollgrenze=GRAD  Bilder nicht eintragen, deren IMU-Roll weiter als so vom Median der Fahrt liegt
  nickgrenze=GRAD  dasselbe für den Nick (pitch_dev)
  grid.X=WERT      Parameter aus [grid], z. B. grid.max_range_m=1.5
  abgleich=1       laufender Kartenabgleich (xgonav/reloc.py): Pose alle paar Sekunden auf die Karte legen;
                   reloc.X=WERT stellt ihn ein, z. B. reloc.gain=1.0
  linien=1         Wandlinien (xgonav/wandlinien.py) mitrechnen und zeichnen; Kennzahlen unter "Linien" (Restwinkel
                   je Lage der Wand); linien.X=WERT stellt sie ein, z. B. linien.tol_m=0.04

Kamerahöhe je Bild aus der Körperhöhe der Aufnahme (meta height_mm), wie live; fehlt sie, die Reisehöhe.

Grenzen: Die aufgezeichnete Pose ist die der Raumkarte nach dem Regelschritt des Bildes, also selbst
eine Treppe mit etwa 12 Stufen je Sekunde. Wie alt sie gegenüber dem Bild ist, steht nicht in der
Aufnahme; versatz verschiebt nur relativ dazu. Mit --bahn drv wird die Bahn wie in label.py aus dem
Firmware-Kurs neu gerechnet (alte Aufnahmen mit Radkurs).
"""
from __future__ import annotations

import argparse
import dataclasses
import json
import math
import os
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent / "floornet"))

from label import IMU_PITCH, kurs, load_cfg, load_run, make_geo, select_segment, trajectory  # noqa: E402
import nick_bezug as NB  # noqa: E402
from xgonav.freespace import FreeSpaceEstimator  # noqa: E402
from xgonav import reloc  # noqa: E402
from xgonav.gridmap import GridMap  # noqa: E402
from xgonav.localmap import mask_movable  # noqa: E402

PRESETS = ["basis:", "bild_frueher:versatz=-42", "frueh:versatz=-85", "spaet:versatz=40",
           "sperre_aufnahme:quelle=pose", "sperre20:quelle=pose,sperre=20",
           "ohne_bestaetigung:grid.confirm_dr_m=0",
           "roll+1:roll=1", "roll-1:roll=-1"]
STILL_S = 0.2          # Posenfolge: so lange unverändert gilt als Stillstand, nicht als Stufe der Treppe


def parse_variante(s: str) -> tuple[str, dict]:
    name, _, rest = s.partition(":")
    p = {}
    for kv in filter(None, rest.split(",")):
        k, _, v = kv.partition("=")
        p[k.strip()] = v.strip()
    return name.strip(), p


def stuetzstellen(t: np.ndarray, x: np.ndarray, y: np.ndarray, th: np.ndarray) -> np.ndarray:
    """Indizes, an denen die Posenfolge gilt: das erste Bild jeder Stufe (dort wurde sie fortgeschrieben)
    und das letzte, wenn sie länger als STILL_S stand. Dazwischen wird linear interpoliert."""
    neu = np.concatenate([[True], (np.diff(x) != 0) | (np.diff(y) != 0) | (np.diff(th) != 0)])
    keep = neu.copy()
    first = np.flatnonzero(neu)
    last = np.concatenate([first[1:] - 1, [len(t) - 1]])
    lang = t[last] - t[first] > STILL_S
    keep[last[lang]] = True
    keep[-1] = True
    return np.flatnonzero(keep)


class Bahn:
    """Pose zu beliebiger Zeit aus der aufgezeichneten Folge (th in rad, fortlaufend)."""

    def __init__(self, t, x, y, th):
        self.t, self.x, self.y, self.th = (np.asarray(a, float) for a in (t, x, y, th))
        self._k = stuetzstellen(self.t, self.x, self.y, self.th)

    def at(self, tq):
        k = self._k
        return (np.interp(tq, self.t[k], self.x[k]), np.interp(tq, self.t[k], self.y[k]),
                np.interp(tq, self.t[k], self.th[k]))

    def rate_dps(self, tq, win: float = 0.1):
        a, b = self.at(np.asarray(tq) - win)[2], self.at(np.asarray(tq) + win)[2]
        return np.abs(np.degrees(b - a)) / (2 * win)


def kursversatz(bahn: "Bahn", d: np.ndarray) -> "Bahn":
    """Bahn mit um d (rad, je Stützstelle) verschobenem Kurs, jeder Wegschritt um den Versatz mitgedreht."""
    d = np.asarray(d, float)
    dm = (d[:-1] + d[1:]) / 2
    dx, dy = np.diff(bahn.x), np.diff(bahn.y)
    x = bahn.x[0] + np.concatenate([[0.0], np.cumsum(dx * np.cos(dm) - dy * np.sin(dm))])
    y = bahn.y[0] + np.concatenate([[0.0], np.cumsum(dx * np.sin(dm) + dy * np.cos(dm))])
    return Bahn(bahn.t, x, y, bahn.th + d)


def kursfaktor(bahn: "Bahn", f: float) -> "Bahn":
    """Bahn mit um f gestrecktem Kurs (Skalenfehler des IMU-Kurses): Kursänderungen mal f."""
    return kursversatz(bahn, (f - 1.0) * (bahn.th - bahn.th[0]))


def kursdatei(bahn: "Bahn", pfad: str) -> "Bahn":
    """Kurskorrektur aus einer Datei [[t, Grad], ...] (z. B. aus den Fliesenfugen), dazwischen linear."""
    k = np.array(json.load(open(pfad, encoding="utf-8")), float)
    return kursversatz(bahn, np.radians(np.interp(bahn.t, k[:, 0], k[:, 1])))


def fortlaufend_deg(a) -> np.ndarray:
    a = np.asarray(a, float)
    d = (np.diff(a) + 180.0) % 360.0 - 180.0
    return np.concatenate([[0.0], np.cumsum(d)])


def rate_fenster(t: np.ndarray, deg: np.ndarray, win: float = 0.05) -> np.ndarray:
    """Drehrate (°/s) aus einer Kursfolge über ±win um jedes Bild."""
    a, b = np.interp(t - win, t, deg), np.interp(t + win, t, deg)
    return np.abs(b - a) / (2 * win)


def roll_spalten(view, geo, fw: int, fh: int, roll_deg: float):
    """Bodengrenze um den Roll gedreht: Bei Roll liegt die Grenze je Spalte um (Spalte − Mitte)·tan(Roll)
    Zeilen falsch. Spalten ohne Treffer (frei bis Horizont) und unbekannte bleiben."""
    if not roll_deg:
        return view
    cols = np.asarray(view.columns, float).copy()
    sc = geo.W / fw
    span = max(1.0, fh - view.horizon_row)
    u = (np.arange(len(cols)) + 0.5) * (fw / len(cols)) - geo.cx / sc
    with np.errstate(invalid="ignore"):
        hit = cols < 0.98
    cols[hit] = np.clip(cols[hit] - u[hit] * math.tan(math.radians(roll_deg)) / span, 0.0, 0.979)
    return dataclasses.replace(view, columns=cols)


def doppelt(gm: GridMap, k: int = 5) -> tuple[int, int]:
    """Belegte Zellen und Zwischenzellen: nicht belegte Zellen, die zwischen belegten liegen, die
    höchstens k − 1 Zellen (20 cm) auseinander sind (Schließen k×k minus belegt). Zwei Wände dicht
    nebeneinander oder eine aufgefächerte Wand ergeben viele, eine saubere Wand fast keine.
    Die Dicke (Fläche / Umfang) taugt dafür nicht: Eine ausgefranste Doppelwand hat viel Umfang."""
    occ = (gm.lo > gm.cfg.l_show).astype(np.uint8)
    zu = cv2.morphologyEx(occ, cv2.MORPH_CLOSE, np.ones((k, k), np.uint8))
    return int(occ.sum()), int(zu.sum() - occ.sum())


def quer(gm: GridMap, bahn: "Bahn", r_max: float = 2.5, schritt: int = 5) -> tuple[float, int]:
    """Lichte Breite quer zur Bahn: von Bahnpunkten nach links und rechts bis zur ersten belegten Zelle,
    Median der Summe dort, wo beide Seiten eine Wand haben (m), und Zahl dieser Stellen. In einem Flur
    ist das die Flurbreite der Karte; gegen das Maßband zeigt sie, ob die Wände zu nah oder zu weit liegen."""
    occ = gm.lo > gm.cfg.l_show
    s = np.arange(gm.res / 2, r_max, gm.res / 2)
    breiten = []
    for x, y, th in zip(bahn.x[::schritt], bahn.y[::schritt], bahn.th[::schritt]):
        d = []
        for seite in (1.0, -1.0):
            a = th + seite * math.pi / 2
            r, c = gm.cell(x + s * math.cos(a), y + s * math.sin(a))
            ok = (r >= 0) & (r < gm.n) & (c >= 0) & (c < gm.n)
            hit = np.flatnonzero(ok & occ[np.clip(r, 0, gm.n - 1), np.clip(c, 0, gm.n - 1)])
            d.append(s[hit[0]] if len(hit) else None)
        if d[0] is not None and d[1] is not None:
            breiten.append(d[0] + d[1])
    return (round(float(np.median(breiten)), 2), len(breiten)) if breiten else (0.0, 0)


def _fahre(gm: GridMap, x: float, y: float, th: float) -> None:
    """Pose setzen wie GridMap.move: Weg merken, gefahrenen Weg freiräumen."""
    gm.x, gm.y, gm.th = x, y, th
    px, py = gm.path[-1]
    if math.hypot(x - px, y - py) > 0.05:
        gm.path.append((x, y))
        gm._clear_disk(x, y, gm.cfg.driven_free_r_m)


def setze_hoehe(geo, hoehe, i: int) -> None:
    """Körperhöhe des Bildes i in die Geometrie, wie die App live (geo.body_height_mm = robot.height_mm): die
    Bilder wurden aus dieser Kamerahöhe aufgenommen. hoehe None oder NaN = Reisehöhe der Konfiguration bleibt."""
    if hoehe is not None and np.isfinite(hoehe[i]):
        geo.body_height_mm = float(hoehe[i])


def rechne(t, bahn: Bahn, views: dict, pitch, cfg, geo, fw: int, fh: int, varianten, rate_rad=None,
           roll_imu=None, kurs_imu=None, beobachter=None, hoehe=None) -> list[tuple[str, GridMap, dict]]:
    """Je Variante eine Karte. views: Bildindex -> FreeSpace (schon ohne bewegliche Objekte),
    pitch je Bild (rad). rate_rad: Drehrate des Radkurses je Bild (°/s), None = aus der Pose.
    roll_imu je Bild (Grad) und kurs_imu (Funktion Zeit -> rad) nur bei Aufnahmen mit IMU-Proben.
    beobachter(name, gm, t, pose): nach jedem Bild mit der Karte, wie sie bis dahin steht (z. B. die Zielwahl
    des Erkundens an dieser Stelle nachrechnen). hoehe: Körperhöhe je Bild (mm, aus lade()), None = Reisehöhe."""
    t = np.asarray(t, float)
    rate_pose = bahn.rate_dps(t)
    if rate_rad is None:
        rate_rad = rate_pose
    roll_med = float(np.median(roll_imu)) if roll_imu is not None else 0.0
    nick_med = float(np.median(np.asarray(pitch, float)))
    out = []
    for name, p in varianten:
        b = kursfaktor(bahn, float(p["kursfaktor"])) if "kursfaktor" in p else bahn
        if "kursdatei" in p:
            b = kursdatei(b, p["kursdatei"])
        gcfg = dataclasses.replace(cfg.grid)
        for k, v in p.items():
            if k.startswith("grid."):
                cur = getattr(gcfg, k[5:])
                setattr(gcfg, k[5:], v.lower() in ("1", "true", "ja") if isinstance(cur, bool) else type(cur)(v))
        versatz = float(p["versatz"]) / 1000.0 if "versatz" in p else 0.0
        sperre = float(p.get("sperre", gcfg.max_turn_dps))
        ruhe = float(p.get("ruhe", 0.0))
        t_dreh, rate_lp = -1e9, 0.0
        quelle = p.get("quelle", "rad")
        ankunft = int(p.get("ankunft", 2))
        roll = p.get("roll", "")
        if (roll == "imu" and roll_imu is None) or (p.get("kurs") == "imu" and kurs_imu is None):
            continue                        # Aufnahme ohne IMU-Proben
        gm = GridMap(gcfg, geo, fw, fh)
        x0, y0, th0 = b.at(t[0])
        gm.x, gm.y, gm.th = float(x0), float(y0), float(th0)
        gm.path = [(gm.x, gm.y)]
        ab = Abgleich(dataclasses.replace(cfg.reloc), p, gcfg) if p.get("abgleich", "0") not in ("0", "") else None
        if p.get("linien", "0") not in ("0", ""):       # Wandlinien (wandlinien.py), Stufe 1: bilden und messen
            from xgonav.wandlinien import Wandlinien
            lc = dataclasses.replace(cfg.linien, enabled=True)
            for k, v in p.items():
                if k.startswith("linien."):
                    cur = getattr(lc, k[7:])
                    setattr(lc, k[7:], v.lower() in ("1", "true", "ja") if isinstance(cur, bool) else type(cur)(v))
            gm.linien = Wandlinien(lc)
        n_in = n_sperre = 0
        kb = np.empty((len(t), 3))               # Bahn, wie sie die Karte sieht (mit Abgleich korrigiert)
        j0 = 0
        for i in sorted(views):
            j = min(i + ankunft, len(t) - 1)
            k = ab.k if ab else (0.0, 0.0, 0.0)
            for q in range(j0, j + 1):
                kb[q] = reloc.anwenden(k, (b.x[q], b.y[q], b.th[q]))
            j0 = max(j0, j + 1)
            _fahre(gm, *(float(v) for v in kb[j]))
            if beobachter is not None:
                beobachter(name, gm, float(t[j]), tuple(float(v) for v in kb[j]))
            rate = rate_rad[j] if quelle == "rad" else rate_pose[i]
            rate_lp += 0.35 * (rate - rate_lp)          # geglättet, Lenkspitzen sind keine Wende
            if rate_lp > 60.0:
                t_dreh = float(t[j])
            if rate > sperre or t[j] - t_dreh < ruhe:
                n_sperre += 1
                continue
            if "rollgrenze" in p and roll_imu is not None and abs(roll_imu[i] - roll_med) > float(p["rollgrenze"]):
                n_sperre += 1
                continue
            if "nickgrenze" in p and abs(math.degrees(float(pitch[i]) - nick_med)) > float(p["nickgrenze"]):
                n_sperre += 1
                continue
            px, py, pth = (float(v) for v in b.at(t[i] + versatz))
            if p.get("kurs") == "imu":
                pth = float(kurs_imu(t[i]))
            view = views[i]
            if roll:
                view = roll_spalten(view, geo, fw, fh, float(roll_imu[i]) if roll == "imu" else float(roll))
            setze_hoehe(geo, hoehe, i)
            if ab and not ab.schritt(gm, float(t[i]), (px, py, pth), view, float(pitch[i])):
                continue                    # Rest der Korrektur noch zu groß: nichts eintragen
            pin = reloc.anwenden(ab.k, (px, py, pth)) if ab else (px, py, pth)
            if gm.linien is not None:
                gm.linien.schritt(gm, float(t[i]), pin, view, float(pitch[i]))
            gm.add_freespace(view, float(pitch[i]), pin)
            n_in += 1
        k = ab.k if ab else (0.0, 0.0, 0.0)
        for q in range(j0, len(t)):
            kb[q] = reloc.anwenden(k, (b.x[q], b.y[q], b.th[q]))
        _fahre(gm, *(float(v) for v in kb[-1]))
        zellen, zw = doppelt(gm)
        kand = 0 if gm.conf is None else int((np.isfinite(gm.rmin) & ~gm.conf & (gm.lo <= gcfg.l_show)).sum())
        breite, stellen = quer(gm, Bahn(t, kb[:, 0], kb[:, 1], kb[:, 2]))
        z = {"eingetragen": n_in, "gesperrt": n_sperre, "belegte Zellen": zellen, "Zwischenzellen": zw,
             "Kandidaten": kand, "Breite quer m": breite, "Stellen quer": stellen, "Parameter": p}
        if ab:
            z["Abgleich"] = ab.bericht((float(b.x[-1]), float(b.y[-1]), float(b.th[-1])))
        if gm.linien is not None:
            gm.linien._bild_bauen(0.0)
            z["Linien"] = {**gm.linien.info(), "Rest nach Lage": gm.linien.rest_gruppen()}
        out.append((name, gm, z))
    return out


class Abgleich:
    """Laufender Kartenabgleich wie am Rider (reloc.Nachfuehrung, dieselbe Klasse), hier Bild für Bild
    nachgespielt. Die Aufnahme liefert Odometrie-Posen; k sammelt die Korrekturen: Pose der Karte = k ∘ Odometrie."""

    def __init__(self, rc, p: dict, gcfg, feld=None):
        """feld: feste Referenz (fertige, gesperrte Karte) statt der Kartenstände der laufenden Fahrt."""
        for key, v in p.items():
            if key.startswith("reloc."):
                cur = getattr(rc, key[6:])
                setattr(rc, key[6:], v.lower() in ("1", "true", "ja") if isinstance(cur, bool) else type(cur)(v))
        self.rc, self.gcfg = rc, gcfg
        self.k = (0.0, 0.0, 0.0)
        self.nf = reloc.Nachfuehrung(rc, gcfg.l_show, feld)

    def schritt(self, gm: GridMap, t: float, odo: tuple, view, pitch: float) -> bool:
        """Eine Beobachtung mit ihrer Odometrie-Pose. False = nicht eintragen."""
        ist = reloc.anwenden(self.k, odo)
        ok, k = self.nf.schritt(gm, t, ist, view, pitch)
        if k is not None:
            self.k = reloc.korrektur(odo, reloc.anwenden(k, ist))
        return ok

    def bericht(self, ende: tuple) -> dict:
        e = reloc.anwenden(self.k, ende)
        nf = self.nf
        return {"Abgleiche": nf.n, "angenommen": nf.n_ok, "davon nur quer": nf.n_teil,
                "unsicher": nf.gruende, "nicht eingetragen": int(nf.n_halt),
                "Korrekturen m": round(nf.summe_m, 3), "Korrekturen Grad": round(nf.summe_deg, 1),
                "Endpose verschoben m": round(math.hypot(e[0] - ende[0], e[1] - ende[1]), 3),
                "Endkurs verschoben Grad": round(math.degrees(e[2] - ende[2]), 1)}


def bild(ergebnis, bahn: Bahn, px: int = 480, je_zeile: int = 4) -> np.ndarray:
    span = max(float(np.ptp(bahn.x)), float(np.ptp(bahn.y))) + 3.0
    mitte = (float((bahn.x.max() + bahn.x.min()) / 2), float((bahn.y.max() + bahn.y.min()) / 2))
    kacheln = []
    for name, gm, z in ergebnis:
        img = gm.render(px, span, mitte)[0].copy()
        cv2.putText(img, name, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
        cv2.putText(img, "%d belegt, %d dazwischen, quer %.2f m" % (z["belegte Zellen"], z["Zwischenzellen"],
                                                                     z["Breite quer m"]), (8, 42),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 255), 1)
        kacheln.append(img)
    while len(kacheln) > je_zeile and len(kacheln) % je_zeile:
        kacheln.append(np.full_like(kacheln[0], 128))
    return np.vstack([np.hstack(kacheln[i:i + je_zeile]) for i in range(0, len(kacheln), je_zeile)])


def imu_proben(ms: list[dict]):
    """IMU-Proben der Aufnahme (rawrec, Feld "imu": [[t, roll, pitch, yaw] in Grad]) als Felder
    (Zeit, Roll, Kurs fortlaufend), None bei Aufnahmen ohne sie."""
    rows = [s for m in ms for s in (m.get("imu") or [])]
    if len(rows) < 2:
        return None
    a = np.array(rows, float)
    a = a[np.argsort(a[:, 0])]
    return a[:, 0], a[:, 1], fortlaufend_deg(a[:, 3])


def lade(d: str, cfg, bahn_quelle: str = "pose", roll_ref: float = 0.0, imu_versatz_ms: float = 0.0,
         netz: str = "", ganz: bool = False) -> dict:
    """Eine Rohaufnahme laden und die Bodengrenze je Bild aus FloorNet rechnen (jedes zweite, wie live): alles,
    was rechne() braucht. Auch tools/reloc_eval.py arbeitet damit. netz: Gewichte von FloorNet ("" =
    [freespace] net der Konfiguration); braucht den C++-Kern. ganz: alle balancierenden Bilder mit Pose, auch das
    Stehen vor der Fahrt und über Lücken hinweg (wiedersehen_replay.py), statt des längsten Stücks."""
    from xgonav.floornet import FloorNet
    netz = netz or cfg.freespace.net
    net = FloorNet.load(netz, cfg.freespace.net_outlier_px, cfg.freespace.net_outlier_ratio)
    if net is None:
        raise SystemExit("FloorNet %s nicht ladbar (C++-Kern xgonav/native/libxgofast.so?)" % netz)
    geo = make_geo(cfg)
    fahrt = os.path.basename(os.path.normpath(d))       # für den Nick-Bezug (nick_bezug.py)
    ms = load_run(d)
    if ganz:
        ms = [m for m in ms if m.get("pose") and kurs(m) is not None and m.get("balancing")
              and m.get("pitch_src") in IMU_PITCH]
    else:
        ms = select_segment(ms)
    if len(ms) < 10:
        raise SystemExit("%s: kein zusammenhängendes Stück mit Pose, balancierend und IMU-Nick" % d)
    t = np.array([m["t"] for m in ms], float)
    if bahn_quelle == "drv":
        x, y, th, _ = trajectory(ms)
    else:
        pose = np.array([m["pose"] for m in ms], float)
        x, y = pose[:, 0], pose[:, 1]
        th = math.radians(pose[0, 2]) + np.radians(fortlaufend_deg(pose[:, 2]))
    bahn = Bahn(t, x, y, th)
    rad = [m.get("yaw_deg") for m in ms]
    rate_rad = rate_fenster(t, fortlaufend_deg(rad)) if all(v is not None for v in rad) else None
    roll_imu = kurs_imu = None
    imu = imu_proben(ms)
    if imu is not None:
        ti, ro, ya = imu
        dv = imu_versatz_ms / 1000.0
        roll_imu = np.interp(t + dv, ti, ro) - roll_ref
        # Kurs der IMU an die Pose anhängen: gleicher Kurs im ersten Bild
        off = th[0] - math.radians(float(np.interp(t[0] + dv, ti, ya)))

        def kurs_imu(q):
            return off + math.radians(float(np.interp(q + dv, ti, ya)))
    fse = FreeSpaceEstimator(cfg.freespace, (geo.W, geo.H), geo)
    views = {}
    for i, m in enumerate(ms):
        if i % 2:
            continue
        img = cv2.imread(os.path.join(d, m["file"]))
        if img is None:
            continue
        # Roll wie live (imu.use_roll): Grenze um den IMU-Roll geradegedreht
        rd = float(np.interp(t[i], imu[0], imu[1])) if cfg.imu.use_roll and imu is not None else 0.0
        fs = fse.from_net(net.run(img), NB.pitch_dev(fahrt, m), rd)
        tracks = m.get("tracks", [])
        views[i] = mask_movable(fs, [(tr.get("cls"), tr["box"]) for tr in tracks], geo.W, geo.H)
    pitch = np.array([NB.pitch_dev(fahrt, m) for m in ms], float)
    # Körperhöhe je Bild wie live (meta height_mm = geo.body_height_mm der App); fehlt sie, gilt die Reisehöhe
    hoehe = np.array([m["height_mm"] if m.get("height_mm") is not None else np.nan for m in ms], float)
    return {"hoehe": hoehe, "t": t, "bahn": bahn, "views": views, "pitch": pitch, "geo": geo, "fw": fse.W, "fh": fse.H,
            "rate_rad": rate_rad, "roll_imu": roll_imu, "kurs_imu": kurs_imu, "imu": imu is not None, "bilder": len(ms)}


def fahrt(d: str, cfg, varianten, out: str, bahn_quelle: str = "pose", roll_ref: float = 0.0,
          imu_versatz_ms: float = 0.0, px: int = 480, netz: str = "") -> dict:
    run = Path(d).name
    f = lade(d, cfg, bahn_quelle, roll_ref, imu_versatz_ms, netz)
    t, bahn = f["t"], f["bahn"]
    x, y, th = bahn.x, bahn.y, bahn.th
    erg = rechne(t, bahn, f["views"], f["pitch"], cfg, f["geo"], f["fw"], f["fh"], varianten, f["rate_rad"],
                 f["roll_imu"], f["kurs_imu"], hoehe=f["hoehe"])
    os.makedirs(out, exist_ok=True)
    cv2.imwrite(os.path.join(out, run + "_karten.png"), bild(erg, bahn, px, 4 if px <= 480 else 2))
    res = {"Fahrt": run, "Bilder": f["bilder"], "Sekunden": round(float(t[-1] - t[0]), 1),
           "Strecke m": round(float(np.hypot(np.diff(x), np.diff(y)).sum()), 2),
           "Drehung Grad": round(float(np.abs(np.diff(np.degrees(th))).sum()), 0),
           "Bahn": bahn_quelle, "IMU-Proben": f["imu"],
           "Varianten": {name: z for name, _, z in erg}}
    with open(os.path.join(out, run + ".json"), "w", encoding="utf-8") as f:
        json.dump(res, f, ensure_ascii=False, indent=1)
    return res


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("dirs", nargs="+")
    ap.add_argument("--config", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--variante", action="append", default=[], metavar="NAME:SCHLÜSSEL=WERT,...",
                    help="zusätzlich zu den Standardvarianten (--nur: statt ihrer)")
    ap.add_argument("--nur", action="store_true", help="nur basis und die mit --variante genannten")
    ap.add_argument("--bahn", choices=("pose", "drv"), default="pose")
    ap.add_argument("--px", type=int, default=480, help="Kantenlänge einer Karte im Bild")
    ap.add_argument("--roll-ref", type=float, default=0.0, help="IMU-Roll bei waagerechtem Bild (Grad)")
    ap.add_argument("--imu-versatz-ms", type=float, default=0.0, help="IMU-Zeit = Bildzeit + so viel")
    ap.add_argument("--set", action="append", default=[], metavar="ABSCHNITT.SCHLÜSSEL=WERT")
    ap.add_argument("--netz", default="", help="Gewichte von FloorNet (Default: [freespace] net der Konfiguration)")
    a = ap.parse_args()
    cfg = load_cfg(a.config, a.set)
    specs = (["basis:"] if a.nur else PRESETS + ["roll_imu:roll=imu", "kurs_imu:kurs=imu", "abgleich:abgleich=1"]) + a.variante
    varianten = [parse_variante(s) for s in specs]
    for d in a.dirs:
        res = fahrt(d, cfg, varianten, a.out, a.bahn, a.roll_ref, a.imu_versatz_ms, a.px, a.netz)
        print(json.dumps(res, ensure_ascii=False, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
