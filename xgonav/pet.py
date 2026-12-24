"""Modus pet: Der Rider reagiert wie ein kleines Wesen auf Menschen, Katzen und Hunde.

PetBrain ist reine Logik (keine Prozesse, keine Dateien, Zeit von außen, testbar). Pet übersetzt
World -> Sense und Act -> Command. Töne, Emotionen, Roll und Aufstehen laufen über Attribute, die
App._pet_tick abholt, nicht über Command.extra: safety() baut bei einem liegenden Rider einen neuen
Command, ein Aufstehwunsch ginge dort verloren.

Rechenzeit am Pi: nur im Regelschritt (control_hz), Arithmetik über wenige Tracks, pro Bild nichts.

Aufgaben (Zustand wach, self.task): "suchen" fährt nach dem Verschwinden einer Person zu ihrer letzten Stelle
und schaut sich um, "streifen" schaut sich bei Langeweile um und fährt in Etappen in die freieste Richtung,
nie weiter als roam_radius_m vom Platz, an dem er aufstand. Die Stellen rechnet er selbst aus Rädern und
Kurs (Sense.ds, Sense.yaw), unabhängig von der Raumkarte. Jedes Ziel im Bild beendet die Aufgabe.

Hören (Sense.heard, Meldungen der Schallortung): "horchen" dreht sich zu einem Geräusch (Phase "drehen"), lauscht
nach ("lauschen") und dreht weiter, wenn es wieder von der Seite kommt (dann lag die Quelle hinten: zwei
Mikrofone trennen vorn und hinten nicht). Sieht er eine Person und sie spricht ihn an, fährt er auf sie zu
(Aufgabe "kommen", come_m, hält come_stop_m vor ihr). Hält eine Stimme von vorn an und ist niemand zu sehen, sucht er dort
(Rufen, call_m). Plötzlich laut nach Stille: zuckt zusammen und dreht sich schnell hin. Dösend wecken ihn
Stimmen; liegend nach einer Ohnmacht ist die Luft nicht rein, solange jemand spricht. Sieht er jemanden und
der macht eine Sprechpause, antwortet er (Mitreden). Während er selbst dreht oder fährt, zählt keine Richtung.
Nachplappern (Sense.stimmen, stimme.Stimmen): eine neu bestätigte Stimmprobe spielt er einmal gleich nach, beim
Mitreden mit parrot_p eine gelernte statt des Brabbelns. hoert_zu sagt der App, wann sie mitschneiden darf.
Sprachbefehle (Sense.befehl, stimme.BEFEHLE, Nutzer 2026-12-01): komm (zur Person in Sicht wie „kommen“, sonst wie
gerufen suchen), stopp (Aufgabe abbrechen, stehen bleiben), platz (absetzen und liegen bleiben, bis „auf“), auf (nur
nach „platz“ oder einer eigenen Ohnmacht und nur, wenn seitdem nichts an ihm geändert wurde: dieselben Prüfungen wie
beim Aufstehen von selbst), heim (zum Start wie nach dem Suchen), schlaf (gähnen, absetzen, Ruhemodus wie beim
erschöpften Akku, aber den weckt nur der Nutzer, nie der Ladewächter). Danach hört er BEFEHL_TAUB_S lang nicht auf Geräusche,
sonst drehte er sich zur eigenen Befehlsstimme.

Sicherheit: Fahren nur innerhalb der Budgets retreat_m / creep_m (Standard 0), seek_m / roam_m (RiderPi: ohne Grenze)
und nur mit Rädern.
Vorwärts zusätzlich nur mit gültigem Bodenmodell und Merkkarte, weil safety() ohne Bodenmodell
„frei“ annimmt. Von selbst aufgestanden wird nur, wenn er sich selbst abgesetzt hat und seitdem
nichts an ihm geändert wurde (siehe _nap).
"""
from __future__ import annotations

import collections
import logging
import math
import random
from dataclasses import dataclass, field, replace

from .behaviors import Behavior, Command, Follow, Home, PathFollower, World, _wrap, clamp, dreh_auf_kurs, dreh_w, fahrzeit_s
from .mathe import polar, pose_compose
from .config import ExploreCfg, HomeCfg, PetCfg, RobotCfg
from .babbel import stimmung_von
from .gedaechtnis import Gedaechtnis
from .innen import Akku, Innenleben
from .planner import path_length

log = logging.getLogger(__name__)

RETREAT_CAP_M, CREEP_CAP_M, ROLL_CAP_DEG = 0.30, 1.0, 12.0
DROHEN_CAP_M = 0.5                   # rückwärts je Drohen höchstens (blind)
NACHLAUF_S = 0.9                     # nach dem Stoppbefehl rollt er noch ~0,9 s x Tempo (PetCfg.pulse_margin)
CLOSE_M = 0.3                        # Fußpunkt unten abgeschnitten: so nah etwa
# Fußpunkt verdeckt (Kiste, Sofa): der Abstand wird riesig (Simulator 2026-11-13: 10,6 m statt 3,1 m). Darüber
# verworfen, bis dahin gekappt; die Richtung stimmt trotzdem, und gefahren wird ohnehin nur seek_m.
POS_DROP_M, POS_CAP_M = 5.0, 3.5
STALL_S, STALL_M = 2.5, 0.02         # Fahrt befohlen, aber so lange kaum Weg: Bahnprüfung bremst, Etappe aus
CALL_LEG_M = 3.0                     # Rufen ohne Grenze: je Ruf so weit auf die Stimme zu
CALL_FREE_M = 1.0                    # Rufziel: vorn weniger frei (Raumkarte) -> hinten, wenn dort mehr Platz
HOME_NEAR_M = 0.3                    # näher am Start: nach dem Suchen nicht mehr hinfahren
WIEDERSEHEN_S = 20.0                 # Wiedersehensfreude erst nach so langem Alleinsein
AKKU_HEIM_MAX_S = 180.0              # erschöpft zum Körbchen: länger nicht (Pose verloren), dann an Ort und Stelle
AUSBRUCH_S = 2.5                     # Freudenausbruch: so lange nach der Begrüßung laugh, trällern, wackeln
FREMD_MERK_N = 32                    # Vertrauen so vieler fremder Tracks merken (nur im Speicher)
GAZE_BINS = 11                       # Blickstufen von PetBrain.gaze (Fixieren, Umschauen): 10 Stufen, ungerade für eine exakte Mitte
GAZE_CENTER = GAZE_BINS // 2
BLINK_S = 0.4                        # Lidschlag über alle Lidstellungen; bei 24 Hz Regelschritt je ~42 ms eine Stufe
GAZE_RANGE = math.radians(45.0)      # Peilung bei voll ausgelenktem Blick
GAZE_LIDS = 5                        # Lidstufen von PetBrain.gaze, 0 = offen .. 4 = zu
# Symbol des Augengenerators zu einem Ausdruck (Name, Dauer s); frage auch ohne Ausdruck beim ergebnislosen Horchen
SPIELZEUG = ("sports ball", "teddy bear")   # COCO-Klassen: nur hinschauen und freuen
SYMBOL_ZU = {"doubt": ("frage", 1.8), "surprised": ("ruf", 1.2), "vertigo": ("ruf", 1.5)}
TUERKIS, BLAU, WEISS = (0, 225, 210), (60, 140, 255), (235, 245, 255)   # Augenfarbe: Standard, traurig, erschrocken
# Farbnamen der Augen (tools/eyes.py PALETTE, augen_leben.c) für die LED-Effekte
PALETTE = {"rot": (255, 80, 70), "rosa": (255, 120, 200), "gelb": (255, 200, 0), "gruen": (60, 230, 90),
           "lila": (170, 110, 255)}
LED_FREUDE = ("like", "cute", "laugh")       # zu diesen Ausdrücken pulsen die LEDs ([pet] led_effekte)


def farbe_rgb(farbe: str | None) -> tuple[int, int, int]:
    """Augenfarbe (Name aus PALETTE, RRGGBB oder None = Türkis) -> (R, G, B)."""
    if not farbe:
        return TUERKIS
    if farbe in PALETTE:
        return PALETTE[farbe]
    try:
        return int(farbe[0:2], 16), int(farbe[2:4], 16), int(farbe[4:6], 16)
    except ValueError:
        return TUERKIS
AUGEN_RATE, AUGEN_RATE_MUEDE = 15.0, 6.0   # Lidschläge je Minute im Augengenerator: wach, dösend/liegend
LID_OPEN, LID_HALF, LID_SHUT = 0, 2, 4
BEFEHL_TAUB_S = 3.0                  # nach einem Sprachbefehl Geräusche so lange überhören (es war der Befehl)
SCHLAF_GRUND = "Befehl schlaf"       # want_ruhe dieses Befehls: Ruhemodus des Nutzers, der Ladewächter weckt nie
SCHLAF_GAEHN_S = 2.5                 # „schlaf“: erst gähnen lassen, dann absetzen + Ruhemodus
# Firmware-Zustände, aus denen er nie von selbst aufsteht (docs/LED.md)
BAD_FW_MODES = {0, 250, 251, 252}


def _limit(v: float) -> float:
    """Weg/Radius aus der Konfiguration: 0 = aus, negativ = ohne Grenze."""
    return math.inf if v < 0 else v


@dataclass
class Seen:
    id: int
    cls: str
    dist: float | None               # m; 0 = Fußpunkt unten abgeschnitten (sehr nah); None = unbekannt
    bearing: float                   # rad, links +
    top_free: bool                   # Box oben nicht am Bildrand
    width: float                     # Boxbreite (px) der letzten Detektion, hängt anders als der Fußpunkt nicht am Nicken
    t_seen: float
    conf: float = 1.0
    hits: int = 99
    tall: bool = False               # groß im Bild (zählt auch im Liegen, wo die Bodengeometrie nicht stimmt)
    side_free: bool = True           # Box links/rechts nicht am Bildrand: nur dann taugt die Breite
    wide: bool = False               # Box breiter als hoch: Person liegt oder sitzt am Boden (Nutzer 2026-11-22)
    who: str | None = None           # erkanntes Gesicht ([gesicht], Name am Track)
    fremd_n: int = 0                 # Gesichtsprüfungen ohne Treffer (Track ohne Namen); ab [pet] fremd_n: fremd


@dataclass
class Heard:
    key: float                       # Zeit der Meldung (eindeutig je Meldung)
    bearing: float                   # rad, links +; vorn/hinten nicht unterscheidbar (|bearing| <= 90°)
    db: float                        # über dem Ruhepegel
    age: float = 0.0                 # s seit dem Ende des ausgewerteten Fensters
    window_s: float = 1.0            # Länge des ausgewerteten Fensters


@dataclass
class Sense:
    t: float
    dt: float = 0.05
    balancing: bool = True
    battery: int | None = 100
    seen: list = field(default_factory=list)
    ds: float = 0.0                  # m seit dem letzten Schritt
    ds_measured: bool = True         # ds stammt von den Rädern, nicht aus dem Fahrbefehl
    tilt: tuple | None = (0.0, 0.0)  # (roll, pitch) in Grad, None = keine frische IMU
    fw_mode: int | None = 1
    floor_ok: bool = False           # Bodenmodell gültig und Merkkarte vorhanden
    height_mm: float | None = None
    hell: float | None = None        # mittlere Bildhelligkeit 0..255 (4 Hz), None = nicht gemessen
    gekrault: bool = False           # Kraul-Taste eben kurz gedrückt
    klaps: float | None = None       # eben geklopft: Stärke in g
    gehoben: bool = False            # Hebeschutz greift (hochgehoben)
    ton: dict | None = None          # Tonfall der eben gehörten Äußerung (stimme.tonfall): art, dauer, hz, kontur
    yaw: float = 0.0                 # Kurs rad, links + (World.yaw)
    free_center: float | None = None  # Freiraum im Zentrum (FreeSpace.center), None = Bodenmodell ungültig
    path_blocked: bool = False       # geradeaus mit drive_v laut Merkkarte blockiert (nur während einer Fahrt)
    heard: Heard | None = None       # letzte Schallmeldung (bleibt stehen, bis die nächste kommt)
    stimmen: tuple | None = None     # (bestätigte Stimmproben NN, neu bestätigte NN) aus stimme.Stimmen
    befehl: str | None = None        # eben erkannter Sprachbefehl (stimme.BEFEHLE)
    # Planer über die Raumkarte (Pet.step, nur mit Raumkarte): nächster Punkt auf dem Weg zum Fahrziel in
    # eigenen Koordinaten; None = ohne Planer geradeaus. nav_pending: Weg wird noch gerechnet, nav_fail: keiner.
    nav: tuple | None = None
    nav_pending: bool = False
    nav_fail: bool = False
    # Startbild am Startpunkt aufgenommen (World.anker): nur dann fährt er zum Start (Nutzer 2026-11-22)
    anker: bool = False
    # Raumkarte mit bestätigter Pose: Rufsuche über die Öffnungen der Karte (Pet wählt sie, Planer-Thread)
    karte: bool = False
    # Abstand zum Startpunkt der Raumkarte (m; gesetzt beim Aufspringen/Absetzen), None = keine Karte
    heim_m: float | None = None
    # Geplanter Weg (alle Aufgaben seit 2026-11-23, vorher nur Rufsuche): Pet fährt ihn mit dem Wegfolger von home
    # (Engstellen, Anschub, Neuplanen); das Gehirn prüft nur Ankunft, Budget, Zeit, Radius und ob Pet festgefahren
    # meldet (nav_stuck). Geradeaus-Bahnprüfung und Stillstand zählen dann nicht: Am Rider verwarf das 2026-11-22
    # den Weg durch die Tür nach 3 s.
    nav_extern: bool = False
    nav_stuck: bool = False
    stunde: float | None = None      # Uhrzeit (h, Ortszeit) fürs Innenleben, nur am Rider; None = unbekannt
    uhr: float | None = None         # Wanduhr (Epoch-s) fürs Gedächtnis, nur am Rider; None = t


@dataclass
class Act:
    v: float = 0.0
    w: float = 0.0
    height_mm: float | None = None
    status: str = ""
    target_id: int | None = None


class PetBrain:
    def __init__(self, cfg: PetCfg, rcfg: RobotCfg, seed: int | None = None):
        self.cfg, self.rcfg = cfg, rcfg
        self.rng = random.Random(seed)
        # Grenzen hart hier, nicht in der Konfiguration: Eine falsche TOML darf sie nicht aufheben
        self.retreat_m = clamp(cfg.retreat_m, 0.0, RETREAT_CAP_M)
        self.creep_m = clamp(cfg.creep_m, 0.0, CREEP_CAP_M)
        self.roll_mag = clamp(cfg.roll_deg, 0.0, ROLL_CAP_DEG)
        self.duck_mm = max(cfg.duck_mm, rcfg.height_min_mm + 10.0)
        self.state = "start"
        self.trust = clamp(cfg.trust_start, 0.0, 1.0)
        self.fright = 0.0
        self.habit = 0.0
        self.events: list[tuple[str, str, bool]] = []      # (emotion|sound, Name, dringend)
        self._queue: list[tuple[float, str, str, bool]] = []
        self.gaze = (GAZE_CENTER, LID_OPEN)
        # Augengenerator im Display-Daemon (xgonav/augen.py): (Blick x, Blick y je -1..1, Grundlid 0..1,
        # Abstand m, Lidschläge/min); stufenlos, Lidschlag und Sakkaden macht der Daemon selbst
        self.augen_ziel = (0.0, 0.0, 0.0, 0.0, AUGEN_RATE)
        self.augen_gross = 1.0               # Augengröße (Licht, Erregung), 1 = normal
        self._tr_v = self._tr_w = 0.0        # geglättetes Tempo / Drehrate fürs Schwappen der Augen
        self._tr_t = -1e9
        self.zugehalten = False              # Augen zugehalten (App: Dunkelangst wartet)
        self._zu_t = -1e9
        self._hell_alt: float | None = None  # letzte Helligkeitsprobe
        self.gesicht_aus = False             # App: Gesichtserkennung pausieren (hungrig)
        self.n_kraul = self.n_zu = self.n_lob = self.n_tadel = self.n_pfiff = 0
        self.n_klaps = self.n_klaps_hart = self.n_gehoben = 0
        self._gehoben = False
        self._led_doest = False              # Glimmen beim Dösen läuft
        self.want_geste: int | None = None   # Geste der Firmware (7 Schütteln, 8 Hüpfen), App ruft Robot.geste
        self.melodie: tuple | None = None    # (Zeit, Halbton-Kontur, Dauer s) der letzten gehörten Äußerung (Echo)
        self._atem_ph = 0.0                  # Phase des Atmens (Höhe)
        self._streck_due = False             # von selbst aufgestanden: nach dem Einpendeln strecken
        self.babbel: tuple = ("neutral", (), 0.0)   # (Stimmung, Kontur, Dauer) fürs nächste Brabbeln (App -> Emotions)
        self._hicks: list[float] = []        # anstehende Hickser (Zeiten)
        self._summ_t: float | None = None    # nächstes Summen
        self._hicks_t: float | None = None   # nächster Schluckauf
        self.notizen: list[str] = []         # fürs Tagebuch (App holt sie ab): Zustände, Ausdrücke, Töne
        self.roll_deg = 0.0
        self.rolled = False                  # Roll wurde benutzt: beim Verlassen neu ausrichten
        self.det_hz = cfg.active_hz
        self.want_set_down = self.want_stand_up = self.want_idle = False
        self.want_ruhe: str | None = None    # Akku: absetzen und Ruhemodus (App._pet_ruhe), Grund
        # Innenleben (xgonav/innen.py): Akku in Stufen, Triebe als Faktoren auf Zeiten, Tempo, Gesten, Augen, Höhe
        self.akku = Akku(cfg)
        self.innen = Innenleben(cfg)
        self._akku_stufe: str | None = None  # Stufe im letzten Schritt (Reaktionen nur beim Wechsel)
        self._akku_heim = False              # erschöpft: Heimfahrt läuft (nichts lenkt sie ab)
        self._akku_heim_versucht = False
        self._akku_heim_t0 = 0.0
        self._akku_det = False               # Detektor wegen des Akkus auf doze_hz
        self._ruhe_at: float | None = None   # dann want_ruhe setzen (erst noch gähnen)
        self._ruhe_grund = ""
        self.neugier = 0.0                   # Bereitschaft zu streifen (info, Augen)
        self.base_h: float | None = None
        self.zone: str | None = None
        self.target: Seen | None = None
        self.n_retreat = self.n_faint = self.n_startle = self.n_drohen = 0
        self.why_down = ""
        self._until = 0.0
        self._state_t = 0.0
        self._cool: dict[str, float] = {}
        self._hist: collections.deque = collections.deque()   # (t_seen, Abstand) des Ziels
        self._hist_id: int | None = None
        self._blind_until = 0.0
        self._gesture: tuple[str, float, float] | None = None   # Name, Start, Ende
        self._duck_until = 0.0
        self._retreat_left = 0.0
        self._retreat_t = -1e9
        self._retreat_until = 0.0
        self._drohen_left = 0.0             # Rest des Rückwärtswegs beim Drohen (m, Räder)
        self._drohen_fahr_until = 0.0
        self._creep_s = 0.0                  # Zeitimpuls des Schleichens, Rest dieser Begegnung
        self._esc: tuple[float, float] | None = None   # (Zeit, Abstand) beim Auslösen des Schrecks
        self._creep_left = self.creep_m
        self._cat_t = -1e9
        self._zone_cand: str | None = None
        self._zone_t = 0.0
        self._person_t = -1e9
        self._person_since: float | None = None
        self._person_bearing = 0.0
        self._gone_done = True
        self._seen_t = None                  # letzte Begegnung (irgendein Ziel)
        self._bored_t = 0.0
        self._lying_seen_t = -1e9             # liegend zuletzt jemanden gesehen
        self._dozing = False
        self._nudge: collections.deque = collections.deque()
        self._move_t = -1e9
        self._seek_ear = False               # sucht nach einem Geräusch ohne Richtung: lauscht beim Umschauen
        self._ear_again = False              # Horchen kam aus diesem Umschauen: Rufen ohne Sperre, kein zweites Mal
        self._goal_flip: tuple[float, float] | None = None   # Stimme vorn oder hinten: Spiegelpunkt fürs Ziel
        self._faints: collections.deque = collections.deque()
        self._down_sent = False
        self._nap_t0 = 0.0
        self._nap_ref = None                 # (roll, pitch, Firmware-Zustand) in Ruhe
        self._nap_moved = 0.0
        self._peek_t = 0.0                   # Augen gehen seit dann auf
        self._clear_t: float | None = None   # niemand im Bild seit dann
        self._next_blink = 0.0
        self._fix: tuple | None = None       # (Ziel-Id, seit) solange der Blick auf demselben Ziel ruht
        self._blink_t = -1e9
        self._gaze_goal = GAZE_CENTER         # dorthin gleitet der Blick, eine Stufe je Regelschritt
        self._next_glance = 0.0
        # Aufgaben suchen/streifen
        self.seek_m = _limit(cfg.seek_m)
        self.roam_m = _limit(cfg.roam_m)
        self.roam_radius = _limit(cfg.roam_radius_m)
        self.task: str | None = None         # "suchen" | "streifen"
        self.phase = ""                      # "drehen" | "fahren" | "schauen"
        self.n_seek = self.n_found = 0
        self.task_m = 0.0                    # in Aufgaben gefahren (gesamt)
        self.x = self.y = 0.0                # eigene Stelle aus Rädern und Kurs (m)
        self.yaw = 0.0
        self._home: tuple[float, float] | None = None   # Platz, an dem er (wieder) aufstand
        self._last_pos: tuple[float, float] | None = None   # letzte Stelle der Person
        self._goal: tuple[float, float] | None = None
        self._yaw_goal = 0.0
        self._phase_t = 0.0
        self._task_left = 0.0                # Restbudget der laufenden Aufgabe
        self._roam_left = self.roam_m        # Restbudget bis zur nächsten Begegnung
        self._roam_t = -1e9                  # zuletzt gestreift (Start)
        self._look_dir = 1.0
        self._look_i = 0
        self._looks: list[tuple[float, float | None]] = []   # (Kurs, Freiraum) je Blick
        self._stall: tuple[float, float] | None = None    # (Zeit, Weg) seit dem letzten Fortschritt
        self._fails = 0                      # Etappen in Folge, die nicht ankamen
        self._drive_t_max = 0.0
        # Hören
        self.n_heard = self.n_talk = self.n_called = self.n_come = 0
        self.come_m = _limit(cfg.come_m)
        self.follow_m = _limit(cfg.follow_m)
        self._seek_person = False            # Suche gilt einer verschwundenen Person (nicht dem Horchen)
        self._seek_gerufen = False           # Suche nach einem Ruf/Geräusch: gefunden -> hinfahren
        self._heim_result: str | None = None # Heimfahrt (Pet fährt sie wie home): Ergebnis, sobald fertig
        # Rufsuche (Nutzer 2026-11-22): Rufe aus einem anderen Raum kommen am Rider mit ~0° an, egal wohin er schaut
        # (Hall, Mikros 4 mm auseinander). Statt der Richtung: Öffnungen der Raumkarte anfahren, dort umschauen und
        # horchen, lauter = weiter so. self._ruf: {"pegel": Pegel beim Ruf, "best": lautester im Stand, "n": Öffnungen,
        # "dbs": Pegel beim Umschauen hier, "lauter": letzte Öffnung war lauter}; None = keine Rufsuche
        self._ruf: dict | None = None
        self._oeff_result: tuple | None = None   # Pet: (Ziel im Gehirn-KS oder None) für die Phase "oeffnung"
        self._db_hist: collections.deque = collections.deque(maxlen=12)   # (t, Pegel dB) im Stand gehört
        self.n_oeffnungen = 0
        self.n_follow = 0
        # Folgen (Nutzer 2026-11-22): Aufgabe "folgen", Phase "extern"; gefahren wird mit behaviors.Follow (Pet),
        # das Gehirn prüft nur, ob es weitergehen darf. Ergebnis von Pet (folgen_ende), sobald follow aufgibt.
        self._folgen_ende: str | None = None
        self._wide_babble_t = -1e9           # zuletzt einer liegenden/sitzenden Person zugebrabbelt
        self._come_lost_t: float | None = None
        self._ev: tuple[Heard, bool] | None = None    # neue Meldung dieses Schritts, Richtung brauchbar?
        self._ear_key: float | None = None
        self._ear_last_t = -1e9              # letzte Meldung (laut genug)
        self._ear_gap = 1e9                  # Stille vor der letzten Meldung
        self._ear_dirs: collections.deque = collections.deque()   # (t, Peilung) brauchbarer Meldungen
        self._ear_turns = 0
        self._ear_front_n = 0
        self._ear_flipped = False
        self._ear_fast = False
        self._ear_gaze: tuple[float, float] | None = None   # (bis wann, Peilung): Augen wandern zum Geräusch
        self._talk_n = 0                     # Meldungen in Folge (eine Äußerung)
        self._voice_t = -1e9                 # zuletzt eine Stimme von vorn gehört oder jemanden nach dem Horchen gesehen
        self._flinch_until = 0.0
        # Nachplappern (stimme.Stimmen): gelernte Proben, fällige Wiederholungen neu bestätigter, Abspielzähler
        self.hoert_zu = False                # App schneidet Stimmproben mit, solange das gilt
        self._parrot_person_t = -1e9         # zuletzt eine Person im Bild (auch liegend)
        # Gedächtnis (xgonav/gedaechtnis.py, Nutzer 2026-11-28): je Name Vertrauen, letzte Begegnung, Begegnungen; die
        # App gibt ihr Objekt herein (übersteht Moduswechsel und Neustart), sonst nur für dieses Gehirn
        self.gedaechtnis = Gedaechtnis("", cfg)
        # Vertrauen je Gegenüber: self.trust ist der Arbeitswert, _vt_key sagt, wem er gehört (None = Personen ohne
        # Namen und Tiere, ("name", Name) = gespeichert, ("fremd", Track-Id) = nur im Speicher)
        self._vt_key: tuple | None = None
        self._vt_anon = self.trust
        self._vt_fremd: dict[int, float] = {}
        self._fremd_gezeigt: set[int] = set()   # Tracks, bei denen er schon doubt zeigte
        self._ausbruch_at: float | None = None   # Freudenausbruch: dann laugh, trällern, wackeln
        self.gruss_fuer = None               # Name -> {emotion, sound, augen} je Person (gesicht.Gesichter.gruss), von App
        self.augen: str | None = None        # Augenfarbe der zuletzt erkannten Person (tools/eyes.py PALETTE)
        self._augen_t = -1e9
        self.n_parrot = 0
        # Sprachbefehle
        self.n_befehl = 0
        self.befehl_letzt: str | None = None   # zuletzt erhalten und was daraus wurde (info)
        self._befehl_t = -1e9
        self._platz = False                  # auf „platz“ abgesetzt: bleibt liegen bis „auf“
        self._parrot_ids: tuple = ()
        self._parrot_due: list[tuple[float, str]] = []
        self._parrot_n: dict[str, int] = {}

    # ---- Ausgabe ----------------------------------------------------------
    def _react(self, t: float, emotion: str | None = None, sound: str | None = None, urgent: bool = False) -> None:
        """Dringendes sofort, sonst nach kurzer Zufallspause: starre Reflexe wirken mechanisch."""
        at = t if urgent else t + self.rng.uniform(0.2, 0.6)
        if emotion or sound:
            self.notizen.append("%s%s%s" % (emotion or "", " + " if emotion and sound else "", sound or ""))
        if emotion:
            self._queue.append((at, "emotion", emotion, urgent))
            if emotion in LED_FREUDE:
                self._led(at, "puls", 0.6, 3)
            if emotion in SYMBOL_ZU:
                self._symbol(at, *SYMBOL_ZU[emotion])
        if sound:
            self._queue.append((at, "sound", sound, urgent))

    def _symbol(self, at: float, name: str, dauer_s: float = 1.5) -> None:
        """Symbol über den Augen (Augengenerator): frage ruf zzz note tropfen akku herz."""
        if self.cfg.symbole:
            self._queue.append((at, "symbol", "%s %.1f" % (name, dauer_s), False))

    @property
    def augen_akku(self) -> str:
        """Dauerndes Akku-Symbol über den Augen (Augen.akku): ab hungrig "an", unter [pet] akku_puls "puls", sonst
        "aus" (Nutzer 2026-12-03: Betteln und Knurren allein hat er nicht als Hunger erkannt)."""
        if self.akku.stufe not in ("hungrig", "erschoepft", "leer"):
            return "aus"
        return "puls" if self.akku.wert is not None and self.akku.wert < self.cfg.akku_puls else "an"

    def _led(self, at: float, effekt: str, periode_s: float = 1.0, wdh: int = 0, rgb: tuple | None = None) -> None:
        """LED-Effekt der Firmware (Robot.led_effekt) in der Augenfarbe: Ereignis ("led", "effekt r g b periode
        wdh")."""
        if not self.cfg.led_effekte:
            return
        r, g, b = rgb if rgb is not None else farbe_rgb(self.augen_farbe)
        self._queue.append((at, "led", "%s %d %d %d %.2f %d" % (effekt, r, g, b, periode_s, wdh), False))

    def _led_doesen(self, t: float) -> None:
        """Glimmen, solange er döst; ein Schreiben beim Einschlafen, eines beim Aufwachen."""
        doest = self._dozing and self.state == "wach"
        if doest != self._led_doest:
            self._led_doest = doest
            self._led(t, "glimmen" if doest else "aus", 4.0)

    @property
    def augen_farbe(self) -> str | None:
        """Farbe für den Augengenerator: die der erkannten Person, sonst nach Stimmung getönt (traurig bläulich,
        erschrocken blass) als RRGGBB; None = Türkis. In 5-%-Stufen, damit selten gesendet wird."""
        if self.augen is not None or not self.cfg.stimmungsfarbe:
            return self.augen
        blau = round(clamp((0.5 - self.innen.stimmung) * 1.6, 0.0, 0.6) * 20) / 20
        blass = round(clamp(self.fright * 0.5, 0.0, 0.5) * 20) / 20
        if blau <= 0.0 and blass <= 0.0:
            return None
        rgb = [a + (b - a) * blau for a, b in zip(TUERKIS, BLAU)]
        rgb = [a + (b - a) * blass for a, b in zip(rgb, WEISS)]
        return "%02x%02x%02x" % tuple(int(round(x)) for x in rgb)

    def _traegheit(self, s: Sense, dyaw: float) -> None:
        """Augen schwappen: Ändert sich Tempo oder Drehrate schnell, bekommt die Feder im Daemon einen Anstoß
        (gegen die Beschleunigung: beim Bremsen nach unten, beim Andrehen gegen die Drehrichtung). Höchstens alle
        0,4 s eine Zeile."""
        if not self.cfg.augen_traeg or not s.balancing or not s.ds_measured or s.dt <= 0:
            self._tr_v = self._tr_w = 0.0
            return
        v, w = s.ds / s.dt, dyaw / s.dt
        k = 1.0 - math.exp(-s.dt / 0.3)
        dv, dw = v - self._tr_v, w - self._tr_w
        self._tr_v += dv * k
        self._tr_w += dw * k
        if (abs(dv) > 0.12 or abs(dw) > 0.6) and s.t - self._tr_t >= 0.4:
            self._tr_t = s.t
            # links vom Rider ist rechts im Bild: Linksdrehung (w > 0) beginnt -> Augen bleiben rechts vom Rider
            # zurück = links im Bild (x < 0)
            self.events.append(("traeg", "%.2f %.2f" % (clamp(-dw / 1.5, -1.0, 1.0) + 0.0,     # + 0.0: kein "-0.00"
                                                        clamp(-dv / 0.3, -1.0, 1.0) + 0.0), True))

    def _flush(self, t: float) -> None:
        keep = []
        for ev in self._queue:
            if ev[0] <= t:
                self.events.append(ev[1:])
            else:
                keep.append(ev)
        self._queue = keep

    def drain(self) -> list[tuple[str, str, bool]]:
        ev, self.events = self.events, []
        return ev

    def _ready(self, key: str, t: float, repeat_s: float) -> bool:
        if t < self._cool.get(key, -1e9):
            return False
        self._cool[key] = t + repeat_s
        return True

    def _set_state(self, name: str, t: float) -> None:
        if name != self.state:
            log.info("pet: %s -> %s", self.state, name)
            self.notizen.append("-> " + name)
        if name != "wach" and self.task is not None:
            self._task_reset(t)                      # Schreck, Ohnmacht, abgesetzt: Aufgabe vorbei
        self.state, self._state_t = name, t

    # ---- Innenleben (xgonav/innen.py) ---------------------------------------
    def _innen(self, s: Sense) -> None:
        """Akku glätten, Triebe fortschreiben; ein paar Floats je Regelschritt."""
        if self._ruhe_at is not None and s.t >= self._ruhe_at:
            self.want_ruhe, self._ruhe_at = self._ruhe_grund, None
        self.akku.update(s.t, s.battery)
        tg = self.target                                     # aus dem letzten Schritt
        person_da = any(x.cls == "person" for x in s.seen)
        person_nah = person_da and (self.zone in ("mitte", "nah", "knien")
                                    or (self._talk_n >= 2 and tg is not None and tg.cls == "person"))
        dyaw = _wrap(s.yaw - self.yaw) if s.balancing else 0.0
        self.innen.update(s.dt, self.akku.stufe, s.ds if s.balancing else 0.0, dyaw, person_da, person_nah,
                          self.fright, self.trust, s.stunde)
        self._traegheit(s, dyaw)
        alone = s.t - self._seen_t if self._seen_t is not None else 0.0
        self.neugier = clamp(alone / max(1e-3, self.cfg.roam_after_s * self.innen.f_streifen()), 0.0, 1.0)

    @property
    def dudeln_ok(self) -> bool:
        return self.innen.dudeln_ok

    def _akku_tick(self, s: Sense) -> None:
        """Akku-Stufen (Nutzer 2026-11-28): hungrig: Detektor langsamer (betteln/knurren in _wach); erschöpft: mit
        Startbild heim, dann absetzen + Ruhemodus; leer: sofort. Jede Reaktion einmal je Stufe."""
        c, t = self.cfg, s.t
        stufe = self.akku.stufe
        neu = stufe != self._akku_stufe
        if neu and self._akku_stufe is not None:
            log.info("pet: Akku %s (%.0f %%)", stufe, self.akku.wert if self.akku.wert is not None else -1)
        self._akku_stufe = stufe
        if self._akku_heim and t - self._akku_heim_t0 > AKKU_HEIM_MAX_S:
            log.warning("pet: Heimfahrt zum Körbchen dauert zu lange")
            self._task_reset(t)
        if self._ruhe_at is not None or self.want_ruhe is not None or not c.akku_ruhe:
            return
        if stufe == "leer":
            self._react(t, "sleep", "seufzen", urgent=True)
            self._ruhe(s, "Akku leer")
            return
        if stufe != "erschoepft":
            self._akku_heim = False
            return
        if self._akku_heim:
            if self.task == "heim":
                return                                       # unterwegs zum Körbchen
            self._akku_heim = False
            self._ruhe(s, "erschöpft, Heimfahrt vorbei")
            return
        self._react(t, "sad", "gaehnen", urgent=True)
        if self.state == "wach" and c.akku_heim and not self._akku_heim_versucht and s.balancing:
            self._akku_heim_versucht = True
            if self.task is not None:
                self._task_reset(t)
            if self._go_home(s, akku=True):
                log.info("pet: erschöpft, fahre zum Körbchen (Startpunkt)")
                self._akku_heim, self._akku_heim_t0 = True, t
                return
        self._ruhe(s, "erschöpft", nach_s=2.5)              # Gähnen noch sehen lassen

    # ---- Kleine Ereignisse (PET-IDEEN F1, F8, F12, G4, B5, C5) ------------------------------------------------
    def _kraulen(self, s: Sense) -> None:
        """Kraul-Taste kurz gedrückt: wohlig (cute + Herz, like bleibt bekannten Gesichtern), schnurren, Vertrauen +."""
        if not s.gekrault or not self._ready("kraulen", s.t, 2.0):
            return
        self.n_kraul += 1
        self.trust = clamp(self.trust + self.cfg.kraul_trust, 0.0, 1.0)
        self.innen.freude = max(self.innen.freude, 0.6)
        self._seen_t = s.t                               # zählt als Gesellschaft
        if self._dozing:
            self._dozing = False
            self.det_hz = self.cfg.active_hz
        log.info("pet: gekrault (Vertrauen %.2f)", self.trust)
        self._react(s.t, "cute", "schnurren", urgent=True)
        self._symbol(s.t, "herz", 2.0)

    def _klaps(self, s: Sense) -> None:
        """Klaps auf den Kopf (Klopfzähler der Firmware): leicht freut ihn, hart ist er beleidigt."""
        c = self.cfg
        if s.klaps is None or not c.klaps or not self._ready("klaps", s.t, 1.0):
            return
        self._seen_t = s.t                               # zählt als Gesellschaft
        if self._dozing:
            self._dozing = False
            self.det_hz = c.active_hz
        if s.klaps >= c.klaps_hart_g and not s.balancing:    # im Stand deckelt der Messbereich: nur „Klaps“
            self.n_klaps_hart += 1
            self.trust = clamp(self.trust - c.klaps_trust, 0.0, 1.0)
            log.info("pet: harter Klaps (%.2f g, Vertrauen %.2f)", s.klaps, self.trust)
            self._react(s.t, "grievance", "wimmern", urgent=True)
            self._led(s.t, "blitz", 0.4, 2, (255, 40, 30))
            return
        self.n_klaps += 1
        self.trust = clamp(self.trust + c.klaps_trust, 0.0, 1.0)
        self.innen.freude = max(self.innen.freude, 0.6)
        log.info("pet: Klaps (%.2f g, Vertrauen %.2f)", s.klaps, self.trust)
        self._react(s.t, "cute", "kichern", urgent=True)
        self._symbol(s.t, "herz", 2.0)

    def _heben(self, s: Sense) -> None:
        """Hochgehoben (Hebeschutz der Firmware greift): quiekt mit großen Augen; wieder am Boden seufzt er und
        schüttelt sich ([pet] schuetteln). Nur Ausdruck."""
        if not self.cfg.hochheben or s.gehoben == self._gehoben:
            return
        self._gehoben = s.gehoben
        if s.gehoben:
            self.n_gehoben += 1
            self._seen_t = s.t
            log.info("pet: hochgehoben")
            self._react(s.t, "surprised", "quiek", urgent=True)
            return
        log.info("pet: wieder am Boden")
        self._react(s.t, None, "seufzen", urgent=True)
        self._schuetteln(s)

    def _schuetteln(self, s: Sense) -> None:
        """Schütteln wie ein nasser Hund (Aktion 7 der Firmware): nur wach im Stand, ohne Aufgabe."""
        if (self.cfg.schuetteln and self.cfg.gestures and self.state == "wach" and s.balancing and self.task is None
                and self._gesture is None):
            self.want_geste = 7

    def _zuhalten(self, s: Sense) -> None:
        """Augen zuhalten: Im Stand wird das Bild von einer Probe zur nächsten von hell fast schwarz -> verwirrt;
        wird es binnen zu_s wieder hell, lacht er. Länger dunkel: vergessen (dann greift die Dunkelangst)."""
        c, t = self.cfg, s.t
        alt, self._hell_alt = self._hell_alt, s.hell if s.hell is not None else self._hell_alt
        if not c.zuhalten or s.hell is None:
            self.zugehalten = False
            return
        if self.zugehalten:
            if s.hell >= 0.7 * c.zu_hell:
                self.zugehalten = False
                self.trust = clamp(self.trust + 0.01, 0.0, 1.0)
                self.innen.freude = max(self.innen.freude, 0.5)
                self._react(t, "laugh", "kichern", urgent=True)
            elif t - self._zu_t > c.zu_s:
                self.zugehalten = False
            return
        if (alt is not None and alt >= c.zu_hell and s.hell <= c.zu_dunkel and self.state == "wach" and s.balancing
                and t - self._move_t > 1.0 and self._ready("zuhalten", t, 10.0)):
            self.zugehalten, self._zu_t = True, t
            self.n_zu += 1
            log.info("pet: Augen zugehalten (%.0f -> %.0f)", alt, s.hell)
            self._react(t, "doubt", "horch", urgent=True)

    def _tonfall(self, s: Sense) -> None:
        """Tonfall der eben gehörten Äußerung: Pfiff = komm, Lob freut, Tadel beschämt; die Melodie merkt er sich
        fürs Mitreden (Tonfall-Echo). Nach einem Sprachbefehl taub wie fürs Hören (BEFEHL_TAUB_S)."""
        tf, t, c = s.ton, s.t, self.cfg
        if tf is None or t - self._befehl_t < BEFEHL_TAUB_S or self.state not in ("wach", "liegt"):
            return
        if tf.get("kontur"):
            self.melodie = (t, tuple(tf["kontur"]), float(tf.get("dauer", 1.0)))
        art = tf.get("art")
        if art == "pfiff" and self._ready("pfiff", t, 3.0):
            self.n_pfiff += 1
            erg = self._bef_komm(s)
            log.info("pet: Pfiff: %s", erg or "kommt")
            self.notizen.append("Pfiff: %s" % (erg or "kommt"))
            if erg:
                self._react(t, "doubt", None)
        elif art == "lob" and self._ready("lob", t, 5.0):
            self.n_lob += 1
            self.trust = clamp(self.trust + c.lob_trust, 0.0, 1.0)
            self.innen.freude = max(self.innen.freude, 0.7)
            self._seen_t = t
            log.info("pet: gelobt (Vertrauen %.2f)", self.trust)
            self._react(t, "cute", "traellern")
            if c.gestures and self.state == "wach" and self.task is None and self._gesture is None:
                self._gesture = ("wackeln", t, t + c.wiggle_s)
        elif art == "tadel" and self._ready("tadel", t, 5.0):
            self.n_tadel += 1
            self.trust = clamp(self.trust - c.tadel_trust, 0.0, 1.0)
            log.info("pet: getadelt (Vertrauen %.2f)", self.trust)
            self._react(t, "shy", "wimmern", urgent=True)
            if self.state == "wach":
                self._flinch_until = t + 1.5             # duckt sich

    @property
    def dunkel_geduld(self) -> float:
        """Dunkelangst: Mit einer vertrauten Person in Sicht wartet er länger (Faktor auf [dunkel] dark_s)."""
        tg = self.target
        return self.cfg.dunkel_vertraut if tg is not None and tg.cls == "person" and self.trust >= 0.5 else 1.0

    def _spielzeug(self, s: Sense, tg: Seen) -> None:
        """Ball oder Teddy im Bild: freut sich und schaut hin (der Blick folgt dem Ziel). Kein Anfahren."""
        if self._ready("spielzeug", s.t, self.cfg.animal_repeat_s):
            self.innen.freude = max(self.innen.freude, 0.5)
            self._react(s.t, "cute", "quiek")

    def _eifersucht(self, s: Sense) -> None:
        """Person und Katze zugleich in Sicht: Er will auch Aufmerksamkeit."""
        c = self.cfg
        if not c.eifersucht or self.task is not None:
            return
        katze = any(x.cls == "cat" and x.conf >= c.animal_conf and x.hits >= c.animal_hits for x in s.seen)
        person = any(x.cls == "person" and x.dist is not None and x.dist < 3.0 for x in s.seen)
        if katze and person and self._ready("eifersucht", s.t, c.eifersucht_repeat_s):
            log.info("pet: eifersüchtig (Person und Katze)")
            self._react(s.t, "grievance", "wimmern")

    def _laute(self, s: Sense) -> None:
        """Summen beim Warten und Schluckauf: selten, nur wach, allein und ohne Aufgabe. Zeiten gewürfelt; gesprächig
        (0,5 = Standard) summt er öfter."""
        c, t = self.cfg, s.t
        while self._hicks and self._hicks[0] <= t:           # laufender Schluckauf: Ton und Augenzucken
            self._hicks.pop(0)
            self.events += [("blinzeln", "", True), ("sound", "hicks", True)]
        ruhig = self.state == "wach" and self.target is None and self.task is None and not self._dozing
        if c.summen_s > 0:
            if self._summ_t is None:
                self._summ_t = t + c.summen_s / (0.5 + c.gespraechig) * self.rng.uniform(0.5, 1.5)
            elif t >= self._summ_t:
                self._summ_t = None
                if ruhig and self.innen.stimmung >= 0.5:
                    self._react(t, None, "summen")
                    self._symbol(t + 0.4, "note", 2.5)
        if c.hicks_s > 0:
            if self._hicks_t is None:
                self._hicks_t = t + c.hicks_s * self.rng.uniform(0.5, 1.5)
            elif t >= self._hicks_t:
                self._hicks_t = None
                if ruhig:
                    n = self.rng.randint(3, 5)
                    self._hicks = [t + i * self.rng.uniform(1.2, 2.0) for i in range(n)]
                    self.notizen.append("Schluckauf")

    def _niesen(self, t: float) -> None:
        """Nach dem Aufwachen manchmal niesen (ein paar Sekunden später)."""
        if self.rng.random() < self.cfg.niesen_p:
            at = t + self.rng.uniform(3.0, 5.0)
            self._queue += [(at, "sound", "niesen", False), (at, "blinzeln", "", False)]

    def det_rate(self) -> float | None:
        """Detektorrate für die App: det_hz, wach ohne Ziel höchstens leer_hz (Rechenzeit). None: wie im Modus follow."""
        hz = self.det_hz
        if hz is not None and self.target is None and self.cfg.leer_hz > 0:
            return min(hz, self.cfg.leer_hz)
        return hz

    def _akku_detektor(self) -> None:
        """Ab hungrig: Detektor ohne Ziel auf doze_hz (Rechenzeit ist Strom); mit Ziel wie sonst, damit Schreck und
        Folgen schnell bleiben. Wieder satt: zurück. Folgen (det_hz None) bleibt unberührt."""
        c = self.cfg
        self.gesicht_aus = c.gesicht_hunger_aus and self.akku.stufe in ("hungrig", "erschoepft", "leer")
        if self.akku.stufe in ("hungrig", "erschoepft", "leer"):
            if self.det_hz is not None:
                self.det_hz = c.active_hz if self.target is not None else c.doze_hz
                self._akku_det = True
        elif self._akku_det:
            self._akku_det = False
            if self.det_hz is not None and not self._dozing:
                self.det_hz = c.active_hz

    def _ruhe(self, s: Sense, grund: str, nach_s: float = 0.0) -> None:
        """Still werden (Augen zu); nach nach_s App: absetzen und Ruhemodus (want_ruhe)."""
        log.warning("pet: %s -> absetzen, Ruhemodus", grund)
        self._set_state("aus", s.t)
        self._ruhe_grund, self._ruhe_at = grund, s.t + nach_s
        if nach_s <= 0.0:
            self.want_ruhe, self._ruhe_at = grund, None

    def _hunger(self, s: Sense, tg: Seen | None) -> None:
        """hungrig: bei einer Person betteln, allein knurrt der Magen."""
        c, t = self.cfg, s.t
        if tg is not None and tg.cls == "person" and self.zone in ("mitte", "nah", "knien"):
            if self._ready("betteln", t, c.bettel_repeat_s):
                log.info("pet: hungrig, bettelt")
                self._react(t, "grievance", "wimmern")
                self._symbol(t + 0.6, "akku", 3.0)
                if c.gestures and self.roll_mag > 0 and self.task is None:
                    self._gesture = ("kopf", t, t + c.tilt_s)
                    self.roll_deg = self.rng.choice((-1.0, 1.0)) * self.roll_mag
                    self.rolled = True
        elif tg is None and self._ready("knurren", t, c.knurr_repeat_s):
            self._react(t, None, "knurren")
            self._symbol(t + 0.4, "akku", 3.0)

    def _odom(self, s: Sense) -> None:
        """Eigene Stelle aus Rädern und Kurs; liegend zählt nichts (getragen, Aufstehen rollt vor)."""
        if s.balancing and s.ds:
            self.x += s.ds * math.cos(s.yaw)
            self.y += s.ds * math.sin(s.yaw)
            if self.task is not None:
                self._task_left -= abs(s.ds)
                self.task_m += abs(s.ds)
                if self.task == "streifen":
                    self._roam_left -= abs(s.ds)
        self.yaw = s.yaw

    # ---- Hauptschritt -----------------------------------------------------
    def update(self, s: Sense) -> Act:
        c = self.cfg
        if self.base_h is None:
            self.base_h = s.height_mm if s.height_mm is not None else c.height_mm
        self.fright *= math.exp(-c.fright_decay * s.dt)
        self.habit *= math.exp(-s.dt / max(c.habit_tau_s, 1e-3))
        if self.augen is not None and s.t - self._augen_t > c.eye_hold_s:
            log.info("pet: Augen wieder Standard")
            self.augen = None
        self._innen(s)
        self._odom(s)
        if self.state == "start":
            self._seen_t = s.t
            self._bored_t = -1e9
            self._home = (self.x, self.y) if s.balancing else None
            self._set_state("wach" if s.balancing else "liegt", s.t)
        elif not s.balancing and self.state in ("wach", "schreck", "drohen", "settle"):
            # nicht von ihm selbst: gefallen oder von außen abgesetzt. Bleibt liegen, nie von selbst hoch.
            self.why_down = "von außen"
            self._set_state("liegt", s.t)
            self._gesture = None
            self.roll_deg = 0.0
            # Sturz (Firmware 0): den Schrei spielt emotion.py in allen Modi, hier nur die Augen
            self._react(s.t, "vertigo", None if s.fw_mode == 0 else "ohnmacht", urgent=True)
        self.target = self._pick(s)
        self._vertrauen_wechsel()
        self._ev = self._hear_new(s)
        self._parrot_new(s)
        self._befehl(s)
        if self.state in ("wach", "liegt"):
            self._akku_tick(s)
            self._kraulen(s)
            self._klaps(s)
        self._heben(s)
        self._led_doesen(s.t)
        self._zuhalten(s)
        self._tonfall(s)
        self._laute(s)
        self._ausbruch(s)
        act = {"wach": self._wach, "schreck": self._schreck, "drohen": self._drohen, "ab": self._ab, "nap": self._nap,
               "lugen": self._lugen, "warnen": self._warnen, "hoch": self._hoch, "settle": self._settle, "liegt": self._liegt,
               "aus": self._aus}[self.state](s)
        if act.v != 0.0 or act.w != 0.0:
            self._move_t = s.t
        if act.height_mm is None and s.balancing and self.state in ("wach", "schreck", "drohen", "settle"):
            # müde etwas tiefer (Energie 1: genau base_h), nie unter duck_mm
            minus = self.innen.hoehe_minus()
            act.height_mm = (self.base_h if minus <= 0.0 or self.base_h is None
                             else max(min(self.duck_mm, self.base_h), self.base_h - minus))
            if (c.atmen_mm > 0 and act.height_mm is not None and self.state == "wach" and self.target is None
                    and self.task is None and self._gesture is None and s.t - self._move_t > 2.0):
                # Atmen im Stand: schneller bei Erregung, nie unter duck_mm
                self._atem_ph += 2.0 * math.pi * c.atmen_hz * (1.0 + self.innen.erregung) * s.dt
                act.height_mm = max(min(self.duck_mm, act.height_mm),
                                    act.height_mm + c.atmen_mm * math.sin(self._atem_ph))
        self._akku_detektor()
        act.target_id = self.target.id if self.target is not None else None
        hunger = {"hungrig": ", hungrig", "erschoepft": ", erschöpft", "leer": ", Akku leer"}.get(self.akku.stufe, "")
        act.status = "pet: %s%s%s%s, Vertrauen %.2f" % (self.state, " " + self.zone if self.zone else "",
                                                       " %s/%s" % (self.task, self.phase) if self.task else "", hunger,
                                                       self.trust)
        self._update_gaze(s)
        # Mitschneiden wach und liegend (zum Ausprobieren ohne Balancieren); die Mikrofone taugen liegend für den
        # Pegel, nur die Richtung nicht
        if any(x.cls == "person" for x in s.seen):
            self._parrot_person_t = s.t
        self.hoert_zu = bool(c.parrot and self.state in ("wach", "liegt")
                             and s.t - self._parrot_person_t <= c.parrot_listen_s)
        self._vertrauen_ablegen()
        self._flush(s.t)
        return act

    # ---- Gedächtnis: Vertrauen je Gegenüber ---------------------------------------
    def _vt_schluessel(self, tg: Seen | None) -> tuple | None:
        if tg is None or tg.cls != "person":
            return None
        if tg.who:
            return ("name", tg.who)
        if tg.fremd_n >= self.cfg.fremd_n > 0:
            return ("fremd", tg.id)
        return None

    def _vertrauen_wechsel(self) -> None:
        """Neues Gegenüber: Vertrauen des alten ablegen, das des neuen holen (Name: Gedächtnis, Fremde: je Track ab
        trust_fremd, sonst das der Sitzung)."""
        key = self._vt_schluessel(self.target)
        if key == self._vt_key:
            return
        self._vertrauen_ablegen()
        self._vt_key = key
        if key is None:
            self.trust = self._vt_anon
        elif key[0] == "name":
            self.trust = self.gedaechtnis.vertrauen(key[1])
        else:
            self.trust = self._vt_fremd.get(key[1], clamp(self.cfg.trust_fremd, 0.0, 1.0))

    def _vertrauen_ablegen(self) -> None:
        k = self._vt_key
        if k is None:
            self._vt_anon = self.trust
        elif k[0] == "name":
            self.gedaechtnis.setze_vertrauen(k[1], self.trust)
        else:
            self._vt_fremd[k[1]] = self.trust
            while len(self._vt_fremd) > FREMD_MERK_N:
                self._vt_fremd.pop(next(iter(self._vt_fremd)))   # ältester zuerst

    def vertrauen_von(self, name: str) -> float:
        """Aktuelles Vertrauen einer angelernten Person: der Arbeitswert, wenn das Gehirn sie gerade vor sich hat, sonst
        das Gedächtnis (Web, Klappfeld „Gesichter“)."""
        return self.trust if self._vt_key == ("name", name) else self.gedaechtnis.vertrauen(name)

    def setze_vertrauen(self, name: str, v: float) -> None:
        """Vertrauen von außen setzen (Web). Hat das Gehirn die Person vor sich, auch den Arbeitswert, sonst legte
        _vertrauen_ablegen beim nächsten Wechsel den alten Wert wieder ab."""
        v = clamp(v, 0.0, 1.0)
        self.gedaechtnis.setze_vertrauen(name, v)
        if self._vt_key == ("name", name):
            self.trust = v

    def _fremde(self, s: Sense) -> None:
        """Fremde Person (Gesicht gesehen, nicht erkannt): beim ersten Anblick je Track doubt."""
        c = self.cfg
        for x in s.seen:
            if (x.cls == "person" and not x.who and x.fremd_n >= c.fremd_n > 0
                    and x.id not in self._fremd_gezeigt):
                if len(self._fremd_gezeigt) > 4 * FREMD_MERK_N:
                    self._fremd_gezeigt.clear()
                self._fremd_gezeigt.add(x.id)
                log.info("pet: fremde Person (Track %d)", x.id)
                self._react(s.t, "doubt", None)

    def _ausbruch(self, s: Sense) -> None:
        """Freudenausbruch nach langer Abwesenheit: AUSBRUCH_S nach der Begrüßung laugh, trällern, wach wackeln."""
        if self._ausbruch_at is None or s.t < self._ausbruch_at:
            return
        self._ausbruch_at = None
        if self.state not in ("wach", "liegt"):
            return                                       # inzwischen erschreckt oder abgesetzt
        self._react(s.t, "laugh", "traellern")
        if self.cfg.gestures and self.state == "wach" and s.balancing and self.task is None:
            if self.cfg.huepfen:
                self.want_geste = 8                      # Freudenhüpfen der Firmware; Höhe ändert die Bodengeometrie
                self._blind_until = max(self._blind_until, s.t + 1.5)
            else:
                self._gesture = ("wackeln", s.t, s.t + self.cfg.wiggle_s)

    def _pick(self, s: Sense) -> Seen | None:
        """Hund vor Katze vor Person, je das nächste. Tiere erst nach mehreren sicheren Treffern.
        Für die Ohnmacht zählt dagegen jede Box (_air_clear): Beim Aufspringen lieber einmal zu vorsichtig."""
        c = self.cfg
        best = None
        for rank, cls in enumerate(("dog", "cat", "person") + (SPIELZEUG if c.spielzeug else ())):
            cand = [x for x in s.seen if x.cls == cls
                    and (cls == "person" or (x.conf >= c.animal_conf and x.hits >= c.animal_hits))]
            if cand:
                best = min(cand, key=lambda x: x.dist if x.dist is not None else 1e9)
                break
        return best

    # ---- Wach -------------------------------------------------------------
    def _wach(self, s: Sense) -> Act:
        c, t = self.cfg, s.t
        tg = self.target
        act = Act()
        self._measure(s, tg)
        if tg is None and self._dozing and self._ev is not None and self._talk_n >= 2:
            log.info("pet: Stimmen wecken ihn")
            self._dozing = False
            self.det_hz = c.active_hz
            self._seen_t = t                         # Stimmen zählen als Gesellschaft
            self._react(t, "surprised", "horch")
        if tg is not None:
            allein = t - self._person_t                      # seit der letzten Person (Tiere zählen nicht)
            if self._dozing:
                self._dozing = False
                self.det_hz = c.active_hz
                self._react(t, "surprised", "gefunden")
            if (self.task is not None and self.task not in ("kommen", "folgen")
                    and not (self.task == "heim" and self._akku_heim)):   # erschöpft heim: nichts lenkt ab
                if self.task == "horchen":
                    self._voice_t = t                # er hat hingehört und jemanden gefunden: redet mit
                self._task_found(s)
            if (tg.cls == "person" and tg.who is None and allein >= WIEDERSEHEN_S
                    and self.innen.gesellig >= c.gesellig_freude and self._ready("wiedersehen", t, 60.0)):
                # Wiedersehensfreude: er hat sie vermisst (Geselligkeit, xgonav/innen.py). like bleibt den bekannten
                # Gesichtern vorbehalten (_greet), deshalb cute
                log.info("pet: Wiedersehen nach %.0f s (Sehnsucht %.2f)", allein, self.innen.gesellig)
                self.innen.wiedersehen()
                self._react(t, "cute", "traellern")
                if c.gestures and self.task is None:
                    self._gesture = ("wackeln", t, t + c.wiggle_s)
            self._seen_t = t
            self._bored_t = -1e9
            self._roam_left = self.roam_m            # nach einer Begegnung darf er wieder streifen
        elif self._lonely(s):
            return act
        if tg is not None and tg.cls == "dog" and self._dog(s, tg):
            return self._schreck_act() if self.state == "schreck" else Act()
        if self._startle_check(s, tg):
            return self._schreck_act() if self.state == "schreck" else Act()
        if tg is not None and tg.cls == "cat":
            self._cat(s, tg, act)
        elif tg is not None and tg.cls in SPIELZEUG:
            self._spielzeug(s, tg)
        self._eifersucht(s)
        person = next((x for x in s.seen if x.cls == "person"), None)
        self._greet(s)
        self._fremde(s)
        if tg is not None and tg.cls == "person":
            self._person(s, tg, act)
        self._person_presence(s, person)
        if self.akku.stufe == "hungrig":
            self._hunger(s, tg)
        self._nudge_check(s)
        self._hear_wach(s, tg)
        self._follow_check(s, tg)
        if self.task == "kommen":
            self._come_step(s, tg)
        if t < self._flinch_until and c.gestures:
            act.height_mm = self.duck_mm
        if self.task is not None:
            self._task_step(s, act)
            return act
        self._apply_gesture(s, act, tg)
        return act

    def _gruss_stufe(self, abwesend: float | None) -> str | None:
        """Begrüßung nach der Abwesenheit (Nutzer 2026-11-28): None = keine, noch nie gesehen = voll."""
        c = self.cfg
        if abwesend is None:
            return "voll"
        if abwesend >= c.greet_ausbruch_s:
            return "ausbruch"
        if abwesend >= c.greet_voll_s:
            return "voll"
        return "kurz" if abwesend >= c.greet_kurz_s else None

    def _greet(self, s: Sense) -> bool:
        """Erkanntes Gesicht ([gesicht]): begrüßen je nach Abwesenheit (Gedächtnis, auch über Neustarts): ab
        greet_kurz_s nur ihr Ton, ab greet_voll_s Emotion + Ton, ab greet_ausbruch_s danach Freudenausbruch.
        Emotion, Ton und Augenfarbe je Person (Web, gruss.json), sonst greet_emotion/greet_sound/Türkis; "-" = nichts.
        Die Augenfarbe gilt, solange die Person erkannt wird, und noch eye_hold_s danach (update). Wach und liegend.
        Das Vertrauen kommt aus dem Gedächtnis (_vertrauen_wechsel), die Begrüßung setzt es nicht.
        -> True, wenn in diesem Schritt jemand begrüßt wurde."""
        c, t = self.cfg, s.t
        jetzt = s.uhr if s.uhr is not None else t
        gruss = False
        for x in s.seen:
            if not x.who:
                continue
            g = self.gruss_fuer(x.who) if self.gruss_fuer is not None else {}
            if g.get("augen"):
                if self.augen != g["augen"]:
                    log.info("pet: Augen %s (%s)", g["augen"], x.who)
                self.augen, self._augen_t = g["augen"], t      # vor der Begrüßung: sie läuft schon in der Farbe
            ab = self.gedaechtnis.abwesend(x.who, jetzt)
            self.gedaechtnis.gesehen(x.who, jetzt)
            stufe = self._gruss_stufe(ab)
            if stufe is None:
                continue
            n = self.gedaechtnis.begegnung(x.who)
            emo = g.get("emotion") or c.greet_emotion
            ton = g.get("sound") or c.greet_sound
            emo = emo if emo and emo != "-" else None
            ton = ton if ton and ton != "-" else None
            log.info("pet: %s erkannt – Begrüßung %s nach %s (%s, %s), Begegnung %d, Vertrauen %.2f", x.who, stufe,
                     "erstem Mal" if ab is None else ("%.0f min" % (ab / 60) if ab < 7200 else "%.1f h" % (ab / 3600)),
                     emo if stufe != "kurz" and emo else "-", ton or "-", n, self.gedaechtnis.vertrauen(x.who))
            self._react(t, None if stufe == "kurz" else emo, ton)
            if stufe == "ausbruch":
                self._ausbruch_at = t + AUSBRUCH_S
            gruss = True
        return gruss

    # ---- Nachplappern (stimme.Stimmen) --------------------------------------
    def _parrot_new(self, s: Sense) -> None:
        """Neu bestätigte Proben einmal nachplappern (nach parrot_delay_s, dringend: er hat es eben gelernt)."""
        c, t = self.cfg, s.t
        if s.stimmen is not None:
            ids, neu = s.stimmen
            self._parrot_ids = tuple(ids)
            for nn in neu:
                self._parrot_due.append((t + c.parrot_delay_s, nn))
        if not self._parrot_due:
            return
        due = [x for x in self._parrot_due if x[0] <= t]
        self._parrot_due = [x for x in self._parrot_due if x[0] > t]
        for _, nn in due:
            if c.parrot and self.state not in ("aus", "nap"):
                self._play_parrot(t, nn, urgent=True)

    def _play_parrot(self, t: float, nn: str, urgent: bool = False) -> None:
        log.info("pet: plappere Probe %s nach", nn)
        self.n_parrot += 1
        self._parrot_n[nn] = self._parrot_n.get(nn, 0) + 1
        self._cool["nachplappern"] = t + self.cfg.parrot_repeat_s
        self._react(t, None, "stimme:" + nn, urgent=urgent)

    def _babble_sound(self, t: float) -> str:
        """Beim Mitreden: mit parrot_p eine gelernte Probe (die seltener gespielte), sonst brabbeln."""
        c, ids = self.cfg, self._parrot_ids
        if (not c.parrot or not ids or t < self._cool.get("nachplappern", -1e9)
                or self.rng.random() >= c.parrot_p):
            # Babbelsprache: Stimmung aus dem Innenleben; hat er eben eine Melodie gehört, singt er sie nach
            m = self.melodie
            echo = c.tonfall_echo and m is not None and t - m[0] <= c.echo_s
            st = stimmung_von(self.fright, self.innen.energie, self.innen.stimmung, self.innen.freude)
            if not echo and st == "neutral" and self.rng.random() < 0.3:
                st = "frage"
            self.babbel = (st, m[1] if echo else (), m[2] if echo else 0.0)
            return "brabbeln"
        wenig = min(self._parrot_n.get(nn, 0) for nn in ids)
        nn = self.rng.choice([x for x in ids if self._parrot_n.get(x, 0) == wenig])
        self.n_parrot += 1
        self._parrot_n[nn] = wenig + 1
        self._cool["nachplappern"] = t + c.parrot_repeat_s
        log.info("pet: plappere Probe %s", nn)
        return "stimme:" + nn

    # ---- Sprachbefehle (stimme.Stimmen) -----------------------------------------
    def _befehl(self, s: Sense) -> None:
        b = s.befehl
        if b is None:
            return
        t = s.t
        self.n_befehl += 1
        self._befehl_t = t
        erg = {"komm": self._bef_komm, "stopp": self._bef_stopp, "platz": self._bef_platz, "auf": self._bef_auf,
               "heim": self._bef_heim, "schlaf": self._bef_schlaf}.get(b, lambda s: "unbekannt")(s)
        log.info("pet: Befehl %s im Zustand %s: %s", b, self.state, erg or "ausgeführt")
        self.befehl_letzt = "%s: %s" % (b, erg or "ausgeführt")
        if erg:
            self._react(t, "doubt", None)            # verstanden, aber geht gerade nicht

    def _bef_wach(self, s: Sense) -> str | None:
        if self.state != "wach":
            return "nicht wach (%s)" % self.state
        return None if s.balancing else "liegt"

    def _bef_komm(self, s: Sense) -> str | None:
        why = self._bef_wach(s)
        if why:
            return why
        tg = self.target
        if tg is not None and tg.cls == "person":
            if tg.dist is None or tg.dist <= self.cfg.come_stop_m + 0.1:
                self._react(s.t, "cute", None)
                return None                          # schon da
            why = self._no_drive(s, self.come_m)
            if why:
                return why
            self._task_reset(s.t)
            self._come_start(s, tg, "Befehl, %.1f m" % tg.dist)
            return None
        self._hear_call(s)                           # niemand zu sehen: wie gerufen suchen
        return None

    def _bef_stopp(self, s: Sense) -> str | None:
        if self.state != "wach":
            return "nicht wach (%s)" % self.state
        if self.task is not None:
            self._task_reset(s.t)
        self._akku_heim = False
        self._gesture = None
        self._react(s.t, "surprised", None, urgent=True)
        return None

    def _bef_platz(self, s: Sense) -> str | None:
        why = self._bef_wach(s)
        if why:
            return why
        self._platz = True
        self._gesture = None
        self.roll_deg = 0.0
        self._down_sent = False
        self._react(s.t, "sleep", None, urgent=True)
        self._set_state("ab", s.t)                   # Aufgabe endet dort
        return None

    def _bef_auf(self, s: Sense) -> str | None:
        """Nur aus dem eigenen Liegen (platz/Ohnmacht), mit denselben Prüfungen wie das Aufstehen von selbst."""
        if self.state not in ("nap", "lugen", "warnen"):
            return "liegt nicht von selbst (%s)" % self.state
        if self._nap_ref is None:
            return "liegt noch nicht ruhig"
        if s.fw_mode in BAD_FW_MODES or s.tilt is None or not s.ds_measured:
            return "IMU, Räder oder Zustand unbekannt"
        if s.battery is None or s.battery <= self.cfg.battery_low or self.akku.stufe in ("erschoepft", "leer"):
            return "Akku"
        self._platz = False
        self._react(s.t, None, "aufwachen", urgent=True)
        self._niesen(s.t)
        self.want_stand_up = True
        self._set_state("hoch", s.t)
        return None

    def _bef_heim(self, s: Sense) -> str | None:
        why = self._bef_wach(s)
        if why:
            return why
        if self.task is not None:
            self._task_reset(s.t)
        if not self._go_home(s):
            return "fährt nicht heim (schon da, kein Startbild oder darf nicht fahren)"
        self._react(s.t, "cute", None)
        return None

    def _bef_schlaf(self, s: Sense) -> str | None:
        """Ruhemodus wie beim erschöpften Akku (gähnen, absetzen, App._pet_ruhe), aus jedem Zustand, stehend oder
        liegend; aufwecken nur der Nutzer (Web/MCP), der Ladewächter nicht (SCHLAF_GRUND)."""
        if self.state == "aus" or self._ruhe_at is not None or self.want_ruhe is not None:
            return "schläft schon ein"
        self._platz = False
        self._akku_heim = False
        self._gesture = None
        self.roll_deg = 0.0
        self._react(s.t, "sleep", "gaehnen", urgent=True)
        self._ruhe(s, SCHLAF_GRUND, nach_s=SCHLAF_GAEHN_S)
        return None

    # ---- Hören --------------------------------------------------------------
    def _hear_new(self, s: Sense) -> tuple[Heard, bool] | None:
        """Neue Schallmeldung dieses Schritts oder None. Zweiter Wert: Richtung brauchbar (balancierend und das
        ausgewertete Fenster begann nach der letzten eigenen Bewegung)."""
        c, h = self.cfg, s.heard
        if not c.hear or h is None or h.key == self._ear_key:
            return None
        self._ear_key = h.key
        if h.age > 1.5 or h.db < c.hear_min_db or s.t - self._befehl_t < BEFEHL_TAUB_S:
            return None
        self._ear_gap = s.t - self._ear_last_t
        self._ear_last_t = s.t
        self._talk_n = self._talk_n + 1 if self._ear_gap <= c.talk_pause_s + 1.0 else 1
        self.n_heard += 1
        ok = s.balancing and s.t - h.age - h.window_s - 0.2 > self._move_t
        if ok:
            self._db_hist.append((s.t, h.db))
        return h, ok

    def _hear_wach(self, s: Sense, tg: Seen | None) -> None:
        c, t = self.cfg, s.t
        if not c.hear:
            return
        # Mitreden: jemand ist da (zu sehen oder eben von vorn gehört) und macht eine Pause
        da = (tg is not None and tg.cls == "person") or t - self._voice_t < 10.0
        still = t - self._ear_last_t
        if (c.talk and da and self.task is None and self._gesture is None and self._talk_n >= c.talk_min_events
                and c.talk_pause_s <= still < c.talk_pause_s + 2.0 and self._ready("mitreden", t, c.talk_repeat_s / (0.5 + c.gespraechig))):
            self._talk_n = 0
            self.n_talk += 1
            self._voice_t = t
            self.trust = clamp(self.trust + 0.01, 0.0, 1.0)
            self._react(t, None, self._babble_sound(t))
            if c.gestures and self.roll_mag > 0:
                self._gesture = ("kopf", t, t + c.tilt_s)
                self.roll_deg = self.rng.choice((-1.0, 1.0)) * self.roll_mag
                self.rolled = True
                self._blind_until = max(self._blind_until, t + c.tilt_s + 0.5)
        # Komm her: Er sieht die Person, sie ist nicht nah und spricht
        if (self._ev is not None and tg is not None and tg.cls == "person" and self.task is None and s.balancing
                and tg.dist is not None and tg.dist > c.come_stop_m + 0.3 and self._talk_n >= c.come_events
                and t >= self._blind_until and self._may_drive(s, self.come_m)
                and self._ready("kommen", t, c.come_repeat_s)):
            self._come_start(s, tg, "Person in %.1f m spricht" % tg.dist)
        if self._ev is None or tg is not None or self.task in ("suchen", "horchen", "kommen", "folgen", "heim") or not s.balancing:
            return
        h, ok = self._ev
        front = math.radians(c.hear_front_deg)
        # Schreck: nach Stille plötzlich laut, niemand zu sehen
        if (h.db >= c.hear_startle_db and self._ear_gap >= c.hear_quiet_s and ok
                and self._ready("hoerschreck", t, 20.0)):
            log.info("pet: Schreck durch Geräusch (+%.0f dB, %.0f°)", h.db, math.degrees(h.bearing))
            self._react(t, "surprised", "quiek", urgent=True)
            self._flinch_until = t + 0.6
            self._blind_until = max(self._blind_until, t + 2.0)       # Höhe ändert die Bodengeometrie
            self._ear_dirs.clear()
            self._hear_start(s, h.bearing, fast=True)
            return
        frei = self._cool.get("horchen", -1e9) <= t
        if not ok:
            # Er war selbst in Bewegung (Streifen dreht und fährt fast durchgehend): stutzt, bleibt stehen und
            # lauscht; die nächste Meldung im Stand gibt die Richtung
            if self.task == "streifen" and frei:
                if self._ready("horch", t, c.hear_repeat_s):
                    self._react(t, None, "horch")
                self._ear_dirs.clear()
                self._hear_start(s, 0.0, listen=True)
            return
        while self._ear_dirs and self._ear_dirs[0][0] < t - 4.0:
            self._ear_dirs.popleft()
        self._ear_dirs.append((t, h.bearing))
        self._ear_gaze = (t + 2.5, h.bearing)                         # die Augen wandern zuerst
        if len(self._ear_dirs) < 2 and self._ready("horch", t, c.hear_repeat_s):
            self._react(t, None, "horch")
        if not frei and abs(h.bearing) < math.radians(c.hear_side_deg):
            return                                                    # Sperrzeit; ganz klar von der Seite gilt sie nicht
        if abs(h.bearing) >= front:                                   # klar von der Seite: gleich hindrehen
            self._ear_dirs.clear()
            self._hear_start(s, h.bearing)
        elif c.hear_seek or (len(self._ear_dirs) >= 2 and abs(self._ear_dirs[-2][1]) < front):
            self._ear_dirs.clear()                                    # zweimal von vorn: lauschen, evtl. Rufen
            self._hear_start(s, h.bearing)

    # ---- Folgen ---------------------------------------------------------------
    def _follow_check(self, s: Sense, tg: Seen | None) -> None:
        """Sieht er eine Person (nicht liegend/sitzend), folgt er ihr mit der Routine des Modus follow (Pet fährt
        behaviors.Follow: Abstand, Tempo, Rückwärts, Höhen, Suche an der letzten Stelle). Nutzer 2026-11-22: ohne
        Vertrauensschwelle, sobald er sie sieht."""
        c, t = self.cfg, s.t
        if tg is None or tg.cls != "person" or tg.wide or self.task is not None:
            return
        if not (c.follow and s.balancing and t >= self._blind_until and self._may_drive(s, self.follow_m)
                and self._ready("folgen", t, c.follow_repeat_s)):
            return
        log.info("pet: folge wie follow (Person %s, Vertrauen %.2f)",
                 "in %.1f m" % tg.dist if tg.dist is not None else "ohne Abstand", self.trust)
        self.n_follow += 1
        self.task = "folgen"
        self._task_left = self.follow_m
        self._looks, self._fails = [], 0
        self._folgen_ende = None
        self.det_hz = None                                           # Detektor wie im Modus follow
        self._phase_set("folgen", t)

    def folgen_ende(self, grund: str) -> None:
        """Pet: follow hat aufgegeben (Person nicht wiedergefunden). Das Gehirn beendet die Aufgabe im nächsten Schritt."""
        self._folgen_ende = grund

    def _follow_step(self, s: Sense, act: Act) -> None:
        """Gefahren wird von Pet (behaviors.Follow); hier nur, ob es weitergehen darf."""
        t = s.t
        tg = self.target
        self._blind_until = max(self._blind_until, t + 1.0)          # eigene Fahrt ist kein Schreck
        if self._folgen_ende is not None:
            grund, self._folgen_ende = self._folgen_ende, None
            self._gone_done, self.zone = True, None
            self._react(t, "sad", "verloren")
            self._task_end(s, grund)
            if self.cfg.seek_home and self.cfg.lost_home:      # wie nach der Suche einer verschwundenen Person
                self._go_home(s)
            return
        if tg is not None and tg.cls != "person":
            self._task_end(s, "Tier im Bild")
            return
        if tg is not None and tg.wide:
            self._task_end(s, "sitzt oder liegt")
            return
        why = self._no_drive(s, self._task_left)
        if why is not None:
            self._task_end(s, why)

    def _come_start(self, s: Sense, tg: Seen, why: str) -> None:
        log.info("pet: komme (%s)", why)
        self.n_come += 1
        self.task = "kommen"
        self._task_left = self.come_m
        self._looks, self._fails, self._come_lost_t = [], 0, None
        self._goal = (self.x, self.y)
        self._come_goal(tg)
        self._react(s.t, "cute", "traellern")         # like (Herzaugen) nur für bekannte Gesichter (_greet)
        self._phase_set("fahren", s.t)
        self._drive_t_max = s.t + 30.0                       # das Ziel wandert mit ihr; Hänger fangen STALL_S bzw. nav_stuck ab

    def _come_goal(self, tg: Seen) -> bool:
        """Ziel come_stop_m vor der Person. False: schon nah genug."""
        d = min(tg.dist, POS_CAP_M) if tg.dist > 0 else CLOSE_M
        go = d - self.cfg.come_stop_m
        if go <= 0.0:
            return False
        a = self.yaw + tg.bearing
        self._goal = polar(self.x, self.y, go, a)
        return True

    def _come_step(self, s: Sense, tg: Seen | None) -> None:
        """Ziel der Person nachführen. Verschwindet sie, endet die Aufgabe (dann greift das Suchen)."""
        t = s.t
        self._blind_until = max(self._blind_until, t + 1.0)          # eigene Fahrt ist kein Schreck
        if tg is not None and tg.cls == "person" and tg.dist is not None:
            self._come_lost_t = None
            if not self._come_goal(tg):
                self._task_end(s, "angekommen")
        elif tg is not None and tg.cls != "person":
            self._task_end(s, "Tier im Bild")
        else:
            if self._come_lost_t is None:
                self._come_lost_t = t
            elif t - self._come_lost_t > 1.0:
                self._task_end(s, "Person nicht mehr zu sehen")

    def _hear_start(self, s: Sense, bearing: float, fast: bool = False, listen: bool = False) -> None:
        """listen: Richtung noch unbekannt, nur stehen bleiben und lauschen."""
        if self.task is not None:
            self._task_reset(s.t)                                     # Streifen ist vorbei
        if listen:
            log.info("pet: horche, bleibe stehen")
        else:
            log.info("pet: horche, Geräusch bei %.0f°", math.degrees(bearing))
        self._ev = None                                               # diese Meldung ist verbraucht
        self.task = "horchen"
        self._looks, self._fails = [], 0
        self._ear_turns, self._ear_front_n, self._ear_flipped, self._ear_fast = 0, 0, False, fast
        if listen:
            self._phase_set("lauschen", s.t)
        elif abs(bearing) >= math.radians(self.cfg.hear_front_deg):
            self._hear_turn(s, bearing)
        else:
            self._ear_front_n = 1
            self._phase_set("lauschen", s.t)

    def _hear_turn(self, s: Sense, ang: float) -> None:
        self._ear_turns += 1
        self._look_dir = 1.0 if ang >= 0 else -1.0
        self._phase_set("drehen", s.t)
        self._yaw_goal = self.yaw + ang

    def _hear_end(self, s: Sense, why: str) -> None:
        log.info("pet: horchen endet: %s", why)
        self._cool["horchen"] = s.t + self.cfg.hear_repeat_s
        self._task_reset(s.t)

    def _hear_drehen(self, s: Sense, act: Act) -> None:
        c, t = self.cfg, s.t
        err = _wrap(self._yaw_goal - self.yaw)
        if c.gestures and t - self._phase_t < c.blick_vor_s:
            return                                           # erst schauen (Blick springt sofort), dann drehen
        w = dreh_auf_kurs(err, 6.0, t - self._phase_t, 8.0, c.turn_kp, c.turn_w if self._ear_fast else c.look_w,
                          self.rcfg) if c.gestures else None
        if w is not None:
            act.w = w
            return
        self._ear_fast = False
        self._phase_set("lauschen", t)

    def _hear_lauschen(self, s: Sense, act: Act) -> None:
        """Steht und wartet auf die nächste Meldung. Von vorn: richtig gedreht (oder die Quelle liegt genau
        hinten). Wieder von der Seite: Die Quelle lag hinten, also um den Rest herumdrehen."""
        c, t = self.cfg, s.t
        if self._ev is not None and self._ev[1]:
            b = self._ev[0].bearing
            self._phase_t = t
            if abs(b) < math.radians(c.hear_front_deg):
                self._ear_front_n += 1
                self._voice_t = t
                if self._ear_front_n >= c.call_events:
                    if self._call_ok(t):
                        self._hear_call(s)
                    else:
                        self._hear_end(s, "Stimme vorn, eben erst gesucht")
            elif self._ear_turns < c.hear_turns:
                ang = b
                if not self._ear_flipped and self._ear_turns > 0:
                    self._ear_flipped = True
                    ang = math.copysign(math.pi - abs(b), b)
                self._ear_front_n = 0
                self._hear_turn(s, ang)
            else:
                self._react(t, "doubt", None)
                if c.hear_seek:
                    self._hear_seek(s, "Richtung bleibt unklar", known=False)
                else:
                    self._hear_end(s, "Richtung bleibt unklar")
            return
        if t - self._phase_t > c.hear_listen_s:
            if self._ear_front_n == 0:
                self._react(t, "doubt", None)
            why = "still" if self._ear_front_n == 0 else "Stimme vorn, niemand zu sehen"
            if c.hear_seek:
                self._hear_seek(s, why, known=self._ear_front_n > 0 or self._ear_turns > 0)
            else:
                self._hear_end(s, why)

    def _hear_seek(self, s: Sense, why: str, known: bool) -> None:
        """Gehört, niemand zu sehen: suchen statt aufgeben. Richtung bekannt (er hat sich hingedreht oder die
        Stimme kam von vorn): dorthin fahren wie beim Rufen. Unbekannt (nur gestutzt, oder vorn/hinten unklar):
        umschauen und in den Pausen weiterhorchen; die nächste brauchbare Meldung führt dann dorthin."""
        t = s.t
        again = self._ear_again                                       # schon einmal rundum gelauscht
        if not self._call_ok(t):
            self._hear_end(s, why + ", eben erst gesucht")
            return
        if known:
            log.info("pet: horchen endet: %s, niemand zu sehen -> suche dort", why)
            self._hear_call(s)
            return
        if again:
            self._hear_end(s, why)
            return
        log.info("pet: horchen endet: %s, niemand zu sehen -> schaue mich um und lausche", why)
        self._cool["horchen"] = t + self.cfg.hear_repeat_s
        self._task_reset(t)
        self._task_start("suchen", s)
        self._seek_ear = True
        self._seek_gerufen = True

    def _call_ok(self, t: float) -> bool:
        """Rufen erlaubt? Nach dem Umschauen-und-Lauschen einmal ohne Sperre (die Sperre lief schon an)."""
        if self._ear_again:
            self._ear_again = False
            self._cool["rufen"] = t + self.cfg.call_repeat_s
            return True
        return self._ready("rufen", t, self.cfg.call_repeat_s)

    def _hear_call(self, s: Sense) -> None:
        """Rufen: Die Stimme kommt weiter von vorn (oder genau von hinten) und niemand ist zu sehen. Sucht in
        diese Richtung: fährt bis call_m, wenn er darf, und schaut sich dort um (findet auch den, der hinten steht)."""
        c = self.cfg
        self.n_called += 1
        self._cool["horchen"] = s.t + c.hear_repeat_s
        seite = self._ear_turns > 0                   # zum Geräusch gedreht: die Richtung ist klar (er schaut hin)
        self._task_reset(s.t)
        budget = min(self.seek_m, _limit(c.call_m))
        if s.karte and c.call_openings > 0 and budget > self._stop_m() + 0.05:
            self._ruf_start(s, budget, seite)
            return
        goal = None
        if budget > self._stop_m() + 0.05:
            go = min(budget, CALL_LEG_M) - self._stop_m()
            goal = polar(self.x, self.y, go, self.yaw)
        log.info("pet: gerufen, suche vorn (Budget %.1f m)", budget)
        self._react(s.t, "like", "horch")
        self._task_start("suchen", s, goal)
        self._seek_gerufen = True
        self._task_left = min(self._task_left, budget)
        if goal is not None:
            self._goal_flip = (self.x, self.y)        # vorn und hinten klingen gleich: findet der Planer vorn
                                                      # keinen Weg, gilt hinten

    # ---- Rufsuche über die Öffnungen der Raumkarte ------------------------------
    def _ruf_start(self, s: Sense, budget: float, seite: bool = False) -> None:
        """seite: Er hat sich zum Geräusch gedreht; Öffnungen in Blickrichtung zuerst (Pet merkt sie beim ersten Auftrag)."""
        t = s.t
        pegel = max((db for tt, db in self._db_hist if t - tt <= 6.0), default=0.0)
        log.info("pet: gerufen (%.0f dB), suche über die Öffnungen der Karte%s (Budget %.1f m)", pegel,
                 ", in Blickrichtung zuerst" if seite else "", budget)
        self._react(t, "like", "horch")
        self.task = "suchen"
        self.n_seek += 1
        self._task_left = budget
        self._looks, self._fails, self._goal_flip = [], 0, None
        self._ruf = {"pegel": pegel, "best": pegel, "n": 0, "dbs": [], "lauter": False, "seite": seite}
        self._oeff_result = None
        self._phase_set("oeffnung", t)

    def oeffnung(self, goal: tuple | None, weg_m: float | None = None) -> None:
        """Pet: nächste Öffnung (Ziel im Gehirn-KS) oder None = keine mehr erreichbar; weg_m: Länge des Wegs."""
        self._oeff_result = (goal, weg_m)

    def _ruf_oeffnung(self, s: Sense, act: Act) -> None:
        """Wartet auf die Öffnung vom Planer, dann hinfahren."""
        t = s.t
        if self._oeff_result is None:
            if t - self._phase_t > 8.0:
                self._task_end(s, "Planer antwortet nicht")
            return
        (goal, weg_m), self._oeff_result = self._oeff_result, None
        if goal is None:
            self._task_end(s, "keine Öffnung mehr")
            return
        if not self._may_drive(s, self._task_left):
            self._task_end(s, "darf nicht fahren")
            return
        self.n_oeffnungen += 1
        self._ruf["n"] += 1
        self._ruf["dbs"] = []
        self._goal = goal
        self._looks = []
        luft = math.hypot(goal[0] - self.x, goal[1] - self.y)
        log.info("pet: Rufsuche: Öffnung %d, %.1f m (Weg %.1f m)", self._ruf["n"], luft, weg_m or luft)
        self._phase_set("fahren", t)
        if weg_m is not None:                                # Zeit nach dem Weg, nicht nach der Luftlinie
            v = max(self.rcfg.v_of(self.cfg.drive_v * self.innen.f_tempo()) * self.rcfg.vx_limit, 1e-3)
            self._drive_t_max = max(self._drive_t_max, t + 8.0 + 2.5 * weg_m / v)

    def _ruf_umgeschaut(self, s: Sense) -> None:
        """An der Öffnung rundum geschaut und gehorcht: lauter -> von hier weiter, sonst die nächste Öffnung."""
        c, r = self.cfg, self._ruf
        lvl, vorher = max(r["dbs"], default=None), r["best"]
        r["lauter"] = lvl is not None and lvl >= vorher + c.call_louder_db
        if r["lauter"]:
            r["best"] = lvl
        log.info("pet: Rufsuche: an Öffnung %d %s (lautester Ruf %s, bisher %.0f dB)", r["n"],
                 "lauter" if r["lauter"] else "nicht lauter", "-" if lvl is None else "%.0f dB" % lvl, vorher)
        if r["n"] >= c.call_openings:
            self._task_end(s, "niemand gefunden")
            return
        self._looks, self._oeff_result = [], None
        self._phase_set("oeffnung", s.t)

    def _lonely(self, s: Sense) -> bool:
        """Niemand in Sicht: Langeweile, Dösen, nach timeout_s absetzen. True: nichts weiter zu tun."""
        c, t = self.cfg, s.t
        if self._akku_heim:
            return False                     # erschöpft auf dem Heimweg: weder dösen noch absetzen
        alone = t - self._seen_t
        fz, fs = self.innen.f_zeit(), self.innen.f_streifen()   # Energie 1: beide genau 1 (wie ohne Innenleben)
        if alone >= c.timeout_s * fz:
            if c.akku_ruhe and self.akku.stufe != "munter" and self.akku.stufe != "gesetzt":
                # wenig Akku (ab hungrig): Ruhemodus statt idle, der Ladewächter weckt ihn (Nutzer 2026-11-28)
                self._react(t, "sleep", "seufzen", urgent=True)
                self._ruhe(s, "%.0f s niemand, Akku %s" % (alone, self.akku.stufe))
                return True
            log.info("pet: %.0f s niemand, setze ab (Akku)", alone)
            self.want_set_down = self.want_idle = True
            self._set_state("aus", t)
            self._react(t, "sleep", "seufzen")
            return True
        if alone >= c.doze_s * fz:
            if not self._dozing:
                self._dozing = True
                self.det_hz = c.doze_hz
                self.zone = None
                self._task_reset(t)
                self._react(t, "sleep", "seufzen")
                self._symbol(t + 2.5, "zzz", 4.0)
            return True
        if (c.look and c.gestures and self.task is None and alone >= c.roam_after_s * fs
                and t >= self._roam_t + c.roam_repeat_s * fs):
            self._roam_t = t
            self._look_dir = self.rng.choice((-1.0, 1.0))
            self._task_start("streifen", s)
        if alone >= c.bored_s and t >= self._bored_t + c.bored_repeat_s and self.task is None:
            self._bored_t = t
            self._react(t, None, "seufzen")
            if c.gestures:
                self._gesture = ("schauen", t, t + 2.4)
        return False

    # ---- Abstand und Schreck ----------------------------------------------
    def _measure(self, s: Sense, tg: Seen | None) -> None:
        """Abstandsverlauf des Ziels, nur aus neuen Detektionen; nie während eigener Bewegung."""
        if tg is None or tg.id != self._hist_id or s.t < self._blind_until:
            self._hist.clear()
            self._hist_id = tg.id if tg is not None else None
            if tg is None or s.t < self._blind_until:
                return
        if tg.dist is None or tg.dist <= 0.0:
            return
        if not self._hist or tg.t_seen > self._hist[-1][0]:
            # Seitlich abgeschnitten: Breite 0 = unbrauchbar (wer ins Bild läuft, dessen Box „wächst“ von selbst)
            self._hist.append((tg.t_seen, tg.dist, tg.width if tg.side_free else 0.0))
        while self._hist and self._hist[0][0] < tg.t_seen - self.cfg.startle_window_s:
            self._hist.popleft()

    def approach_speed(self) -> float | None:
        """m/s auf ihn zu (Geradenanpassung), None bei zu wenigen Messungen."""
        h = self._hist
        if len(h) < self.cfg.startle_min_samples or h[-1][0] - h[0][0] < 0.25:
            return None
        n = len(h)
        mt = sum(p[0] for p in h) / n
        md = sum(p[1] for p in h) / n
        den = sum((p[0] - mt) ** 2 for p in h)
        if den <= 0:
            return None
        return -sum((p[0] - mt) * (p[1] - md) for p in h) / den

    def box_growth(self) -> float:
        """Wachstum der Boxbreite 1/s über das Fenster. Track.vs taugt hier nicht: Es reagiert träge, und aus
        dieser Höhe ist die Personenbox ab 1,9 m oben abgeschnitten."""
        h = [p for p in self._hist if p[2] > 0]          # nur ganze Breiten (nicht am Bildrand abgeschnitten)
        if len(h) < 2 or h[-1][0] - h[0][0] < 0.25:
            return 0.0
        return math.log(h[-1][2] / h[0][2]) / (h[-1][0] - h[0][0])

    def _startle_check(self, s: Sense, tg: Seen | None) -> bool:
        c, t = self.cfg, s.t
        # Nur Personen: Eine Katze zieht ihn an, Hunde haben ihre eigene Regel. Kleine Tiere rauschen auch stärker.
        if tg is None or tg.cls != "person" or tg.dist is None or tg.dist > c.startle_max_m or t < self._blind_until:
            return False
        speed = self.approach_speed()
        if speed is None:
            return False
        # Wer mit v auf ihn zukommt, dessen Box wächst mit v/d je Sekunde. Der Fußpunkt allein rauscht aus 12,8 cm
        # Höhe stark (2 m: 1° Nicken oder 3 px Box = 0,3-0,5 m), die Gerade über ~4 Messungen ergab so für eine Person
        # mit 0,3 m/s 1,0 m/s (Simulator 2026-11-13). Es zählt der kleinere Wert aus Gerade und Boxwachstum x Abstand.
        mean_d = sum(p[1] for p in self._hist) / max(len(self._hist), 1)
        speed = min(speed, self.box_growth() * max(mean_d, 0.2) / max(c.startle_vs, 1e-3))
        # Vertrauen 0,5 = Grundwert; wer ihm vertraut, darf schneller kommen
        thr = c.startle_mps * (0.7 + 0.6 * self.trust) * (0.5 + c.mut)      # mutig (> 0,5): später
        if speed < thr or not self._ready("schreck", t, c.startle_cooldown_s):
            return False
        x = clamp((speed - thr) / max(c.startle_heavy_mps - thr, 1e-3), 0.0, 1.0)
        self._esc = (tg.t_seen, tg.dist)      # kommt er weiter so schnell, wird es heftig (_schreck)
        self._frighten(s, (0.4 + 1.4 * x) * (1.0 - self.trust) * 0.5 ** self.habit)
        return True

    def _frighten(self, s: Sense, m: float, force_faint: bool = False) -> None:
        """Schreck der Stärke m auf den Pegel addieren und darauf reagieren."""
        c, t = self.cfg, s.t
        self.fright += m
        self.habit += 1.0
        self.n_startle += 1
        self.trust = clamp(self.trust - c.trust_loss, 0.0, 1.0)
        log.info("pet: Schreck %.2f, Pegel %.2f, Vertrauen %.2f", m, self.fright, self.trust)
        if (force_faint or self.fright >= c.faint_level) and self._can_faint(s):
            self._faint(s)
            return
        if m < c.startle_min and not force_faint:
            self._react(t, "doubt", None, urgent=True)
            return
        self._react(t, "surprised", "quiek", urgent=True)
        self._start_schreck(s)

    def _start_schreck(self, s: Sense) -> None:
        c, t = self.cfg, s.t
        self._gesture = None
        self.roll_deg = 0.0
        self._until = t + c.startle_s
        self._blind_until = t + c.startle_s + 1.5
        self._retreat_left = 0.0
        if self.retreat_m > 0 and s.ds_measured and c.gestures and t - self._retreat_t >= c.retreat_cooldown_s:
            self._retreat_left = self.retreat_m
            self._retreat_t = t
            self._retreat_until = t + self._pulse_s(self.retreat_m, c.retreat_v)
            self.n_retreat += 1
        self._set_state("schreck", t)

    def _pulse_s(self, budget_m: float, v: float) -> float:
        """So lange darf v (Faktor) anliegen, damit der gesamte Weg samt Nachlauf im Budget bleibt."""
        return self.cfg.pulse_margin * budget_m / max(abs(self.rcfg.v_of(v)) * self.rcfg.vx_limit, 1e-3)

    def _schreck_act(self) -> Act:
        """Erster Schritt der Reaktion: gleich abducken, gefahren wird ab dem nächsten."""
        return Act(height_mm=self.duck_mm if self.cfg.gestures else None)

    def _schreck(self, s: Sense) -> Act:
        c, t = self.cfg, s.t
        act = self._schreck_act()
        # Ausgelöst wird beim ersten Überschreiten der Schwelle, da ist die Geschwindigkeit noch unterschätzt.
        # Rennt jemand weiter auf ihn zu, ist es der heftige Schreck.
        tg = self.target
        if self._esc is not None and tg is not None and tg.dist and tg.t_seen - self._esc[0] >= 0.3:
            speed = (self._esc[1] - tg.dist) / (tg.t_seen - self._esc[0])
            self._esc = None
            if speed >= c.startle_heavy_mps:
                self.fright += 1.1 * (1.0 - self.trust) * 0.5 ** max(self.habit - 1.0, 0.0)
                log.info("pet: heftiger Schreck, %.1f m/s, Pegel %.2f", speed, self.fright)
                if self.fright >= c.faint_level and self._can_faint(s):
                    self._faint(s)
                    return Act()
        if self._retreat_left > 0:
            if not s.ds_measured:
                self._retreat_left = 0.0
            else:
                self._retreat_left -= abs(s.ds)
                if self._retreat_left <= 0.0 or t >= min(self._retreat_until, self._state_t + c.retreat_max_s):
                    self._retreat_left = 0.0
                else:
                    act.v = -self.rcfg.v_of(c.retreat_v)
        if t >= self._until:
            self._set_state("wach", t)
        return act

    # ---- Tiere ------------------------------------------------------------
    def _dog(self, s: Sense, tg: Seen) -> bool:
        """True: Reaktion gestartet, der Rest des Schritts entfällt."""
        c, t = self.cfg, s.t
        if tg.dist is not None and tg.dist <= c.dog_close_m:
            if self._ready("hund_nah", t, c.startle_cooldown_s):
                self._frighten(s, 1.5, force_faint=True)
                return True
        if tg.dist is not None and tg.dist <= c.dog_fear_m and self._ready("hund", t, c.retreat_cooldown_s):
            self.trust = clamp(self.trust - c.trust_loss, 0.0, 1.0)
            self._react(t, "grievance", "wimmern", urgent=True)
            self._start_schreck(s)
            return True
        return False

    def _cat(self, s: Sense, tg: Seen, act: Act) -> None:
        c, t = self.cfg, s.t
        if t - self._cat_t > 30.0:
            self._creep_left = self.creep_m                  # neue Begegnung
            self._creep_s = self._pulse_s(self.creep_m, c.creep_v)
        self._cat_t = t
        if self._ready("katze", t, c.animal_repeat_s):
            self._react(t, "like", "gurren")
        self._creep_left -= abs(s.ds)
        if (self._creep_left > 0 and self._creep_s > 0 and c.gestures and s.floor_ok and s.ds_measured
                and tg.dist is not None and tg.dist > c.cat_stop_m and abs(tg.bearing) < math.radians(15.0)):
            self._creep_s -= s.dt
            act.v = self.rcfg.v_of(c.creep_v)

    # ---- Person -----------------------------------------------------------
    def _zone_of(self, tg: Seen) -> str | None:
        c = self.cfg
        if tg.dist is None:
            return None
        if tg.dist < c.kneel_max_m and tg.top_free:
            return "knien"
        close = c.zone_close_m * (1.3 - 0.6 * self.trust)
        if tg.dist < close and tg.who not in c.nah_ok:
            return "zunah"
        if tg.dist < c.zone_mid_m:
            return "nah"
        return "mitte" if tg.dist < c.zone_far_m else "fern"

    def _person(self, s: Sense, tg: Seen, act: Act) -> None:
        c, t = self.cfg, s.t
        z = self._zone_of(tg)
        if z != self._zone_cand:
            self._zone_cand, self._zone_t = z, t
        elif z is not None and z != self.zone and t - self._zone_t >= c.zone_hold_s:
            self.zone = z
            if self._ready("zone_" + z, t, c.zone_repeat_s):
                self._enter_zone(z, t, tg)
        if self.zone in ("nah", "knien") or tg.wide:
            self.trust = clamp(self.trust + c.trust_gain * s.dt, 0.0, 1.0)
        if tg.wide:
            self._wide_babble(s)
        if self.zone == "zunah" and self._droht():
            if self._ready("drohen", t, c.drohen_cooldown_s):
                self._start_drohen(s, tg)
            if c.gestures:
                act.height_mm = self._drohen_mm()
        elif self.zone == "zunah" and c.gestures:
            if self._duck_until < t:
                self._blind_until = max(self._blind_until, t + 1.5)  # Höhe ändert die Bodengeometrie
            self._duck_until = t + 0.5
            act.height_mm = self.duck_mm

    def _wide_babble(self, s: Sense) -> None:
        """Person liegt oder sitzt am Boden (Box breiter als hoch): nicht folgen, hinschauen (_apply_gesture), Vertrauen
        (in _person) und alle wide_babble_s brabbeln, dazu Kopf schief wie beim Mitreden (Nutzer 2026-11-22)."""
        c, t = self.cfg, s.t
        if self.task is not None or self._gesture is not None or t - self._wide_babble_t < c.wide_babble_s:
            return
        self._wide_babble_t = t
        self.n_talk += 1
        self._react(t, None, self._babble_sound(t))
        if c.gestures and self.roll_mag > 0:
            self._gesture = ("kopf", t, t + c.tilt_s)
            self.roll_deg = self.rng.choice((-1.0, 1.0)) * self.roll_mag
            self.rolled = True
            self._blind_until = max(self._blind_until, t + c.tilt_s + 0.5)

    def _enter_zone(self, z: str, t: float, tg: Seen) -> None:
        c = self.cfg
        if z == "fern":
            self._react(t, None, "gefunden")
        elif z == "mitte":
            self._react(t, "doubt", None)
            # Während der Geste misst er nicht: nicht, wenn gerade jemand schnell näherkommt
            speed = self.approach_speed()
            if c.gestures and self.roll_mag > 0 and (speed is None or speed < 0.5 * c.startle_mps):
                self._gesture = ("kopf", t, t + c.tilt_s)
                self.roll_deg = self.rng.choice((-1.0, 1.0)) * self.roll_mag
                self.rolled = True
                self._blind_until = max(self._blind_until, t + c.tilt_s + 0.5)
        elif z == "nah":
            self._react(t, "cute", "traellern")
            if c.gestures:
                self._gesture = ("wackeln", t, t + c.wiggle_s)
        elif z == "knien":
            self._react(t, "cute", "traellern")           # like nur für bekannte Gesichter (Nutzer 2026-11-28)
        elif z == "zunah" and not self._droht():     # ohne Vertrauen droht er (_person, _start_drohen)
            self._react(t, "shy", None)

    # ---- Drohen (Nutzer 2026-11-30) ----------------------------------------
    def _droht(self) -> bool:
        """Person ohne Vertrauen zu nah: drohen statt schüchtern."""
        return self.trust < self.cfg.drohen_trust

    def _drohen_mm(self) -> float:
        """Ganz nach oben; Robot klemmt auf robot.height_limit_u8."""
        return self.rcfg.height_max_mm

    def _start_drohen(self, s: Sense, tg: Seen) -> None:
        """Hoch, Augen angry, grollen und blind rückwärts bis drohen_abstand_m (Räder, Zeitimpuls wie retreat)."""
        c, t = self.cfg, s.t
        self.n_drohen += 1
        self._gesture = None
        self.roll_deg = 0.0
        self._react(t, "Angry", "grollen", urgent=True)
        budget = clamp(c.drohen_abstand_m - (tg.dist or 0.0), 0.0, min(c.drohen_m, DROHEN_CAP_M))
        self._drohen_left, fahr_s = 0.0, 0.0
        if budget >= 0.05 and c.gestures and s.balancing and s.ds_measured and c.drohen_v > 0:
            self._drohen_left = budget
            fahr_s = self._pulse_s(budget, c.drohen_v)
            self._drohen_fahr_until = t + fahr_s
        self._until = t + max(c.drohen_s, fahr_s)
        self._blind_until = max(self._blind_until, self._until + 1.5)   # Höhe ändert die Bodengeometrie
        log.info("pet: drohe (Abstand %.2f m, Vertrauen %.2f), zurück %.2f m", tg.dist or 0.0, self.trust, budget)
        self._set_state("drohen", t)

    def _drohen(self, s: Sense) -> Act:
        c, t = self.cfg, s.t
        act = Act(height_mm=self._drohen_mm() if c.gestures else None)
        if self._drohen_left > 0:
            if not s.ds_measured:
                self._drohen_left = 0.0
            else:
                self._drohen_left -= abs(s.ds)
                if self._drohen_left <= 0.0 or t >= self._drohen_fahr_until:
                    self._drohen_left = 0.0
                else:
                    act.v = -self.rcfg.v_of(c.drohen_v)
        if t >= self._until and self._drohen_left <= 0.0:
            self._set_state("wach", t)
        return act

    def _person_presence(self, s: Sense, person: Seen | None) -> None:
        """Guck-guck und Hinterherschauen."""
        c, t = self.cfg, s.t
        if person is not None:
            gone = t - self._person_t
            long_seen = self._person_since is not None and self._person_t - self._person_since >= 2.0
            if long_seen and 0.5 <= gone < c.peek_s and self._ready("guckguck", t, 10.0):
                self._react(t, "laugh", "kichern")
            if gone >= c.gone_s or self._person_since is None:
                self._person_since = t
            self._person_t = t
            self._person_bearing = person.bearing
            self._gone_done = False
            if s.balancing and person.dist is not None and (person.dist <= POS_DROP_M or self._last_pos is None):
                d = min(person.dist, POS_CAP_M) if person.dist > 0 else CLOSE_M
                a = self.yaw + person.bearing
                self._last_pos = polar(self.x, self.y, d, a)
        elif not self._gone_done and t - self._person_t >= c.gone_s:
            self._gone_done = True
            self.zone = None
            if c.look and c.gestures and self.task is None:
                self._react(t, "doubt", None)
                self._look_dir = 1.0 if self._person_bearing >= 0 else -1.0   # zur Seite, wo sie verschwand
                self._task_start("suchen", s, self._seek_goal())
                self._seek_person = True
            else:
                self._react(t, "sad", "verloren")

    # ---- Aufgaben: suchen und streifen --------------------------------------
    def _seek_goal(self) -> tuple[float, float] | None:
        """seek_stop_m vor der letzten Stelle der Person; None = schon nah genug, nur umschauen."""
        if self._last_pos is None:
            return None
        dx, dy = self._last_pos[0] - self.x, self._last_pos[1] - self.y
        d = math.hypot(dx, dy)
        go = d - self.cfg.seek_stop_m
        if go < 0.15:
            return None
        return self.x + dx / d * go, self.y + dy / d * go

    def _stop_m(self) -> float:
        return NACHLAUF_S * self.rcfg.v_of(self.cfg.drive_v) * self.rcfg.vx_limit

    def _no_drive(self, s: Sense, budget: float, akku_min: int | None = None) -> str | None:
        """Grund, nicht zu fahren, oder None. akku_min: Akkugrenze statt roam_battery (erschöpft heim)."""
        c = self.cfg
        if budget <= self._stop_m() + 0.05:
            return "Budget"
        if not (c.gestures and s.balancing):
            return "Gesten aus" if not c.gestures else "liegt"
        if not s.ds_measured:
            return "keine Räder"
        if not s.floor_ok or s.free_center is None:
            return "Bodenmodell"
        if s.battery is None or s.battery < (c.roam_battery if akku_min is None else akku_min):
            return "Akku"
        return None

    def _may_drive(self, s: Sense, budget: float) -> bool:
        return self._no_drive(s, budget) is None

    def _task_start(self, kind: str, s: Sense, goal: tuple[float, float] | None = None) -> None:
        self.task = kind
        self._task_left = {"suchen": self.seek_m, "heim": math.inf}.get(kind, self._roam_left)
        self._looks, self._fails = [], 0
        self._goal_flip = None
        if kind == "suchen":
            self.n_seek += 1
        if goal is not None and self._may_drive(s, self._task_left):
            log.info("pet: %s, fahre %s", kind, "zum Start" if kind == "heim" else "zur letzten Stelle")
            self._goal = goal
            self._phase_set("fahren", s.t)
        else:
            log.info("pet: %s, schaue mich um", kind)
            self._phase_set("schauen", s.t)

    def _phase_set(self, name: str, t: float) -> None:
        if self.phase == "fahren" and name != "fahren":
            self._move_t = max(self._move_t, t + NACHLAUF_S)     # Nachlauf ist kein Anstupsen
        self.phase, self._phase_t = name, t
        self._stall = None
        self._yaw_goal = None
        if name == "fahren":
            rest = math.hypot(self._goal[0] - self.x, self._goal[1] - self.y)
            self._drive_t_max = t + fahrzeit_s(rest, self.cfg.drive_v * self.innen.f_tempo(), self.rcfg, 1e-3)

    def _task_reset(self, t: float) -> None:
        self._seek_ear = self._ear_again = False
        self._seek_person = False
        self._seek_gerufen = False
        self._heim_result = None
        self._ruf = self._oeff_result = None
        self._goal_flip = None
        if self.task is None:
            return
        self._phase_set("", t)
        if self.task == "folgen":
            self._cool["folgen"] = t + self.cfg.follow_repeat_s      # neu folgen erst nach der Pause, ab dem Ende
            if self.det_hz is None:
                self.det_hz = self.cfg.doze_hz if self._dozing else self.cfg.active_hz
        if self.task == "streifen":
            self._roam_t = t
        self.task, self._goal = None, None

    def _task_found(self, s: Sense) -> None:
        """Ziel im Bild: Aufgabe vorbei. Fuhr er gerade, misst er erst nach dem Nachlauf (Abstand rauscht)."""
        t = s.t
        if self.phase == "fahren":
            self._blind_until = max(self._blind_until, t + NACHLAUF_S + 0.5)
        if self.task == "suchen":
            self.n_found += 1
            self._react(t, "cute", "gefunden")
        else:
            self._react(t, "surprised", "gefunden")
        log.info("pet: %s: gefunden", self.task)
        gerufen = self.task == "suchen" and (self._ruf is not None or self._seek_gerufen)
        self._task_reset(t)
        # Er wurde gerufen und hat jemanden gefunden: hinfahren wie bei „Komm her“, ohne zweiten Zuruf und ohne
        # Sperre (am Rider 2026-11-22 fand er den Rufer, blieb stehen und suchte, sobald er aus dem Bild war)
        tg = self.target
        if (gerufen and tg is not None and tg.cls == "person" and tg.dist is not None
                and tg.dist > self.cfg.come_stop_m + 0.3 and self._may_drive(s, self.come_m)):
            self._come_start(s, tg, "gerufen und gefunden, %.1f m" % tg.dist)

    def _task_end(self, s: Sense, why: str) -> None:
        log.info("pet: %s endet: %s", self.task, why)
        kind, person = self.task, self._seek_person
        if kind == "suchen":
            self._react(s.t, "sad", "verloren")
        elif kind == "kommen" and why == "angekommen":
            self._react(s.t, "cute", "kichern")
        self._task_reset(s.t)
        # Heimfahrt nur mit Startbild (Abgleich am Start gegen die Kartendrift); nach der Suche einer verschwundenen Person bleibt er dort und horcht (Nutzer 2026-11-22, lost_home)
        if kind == "suchen" and self.cfg.seek_home and (self.cfg.lost_home or not person):
            self._go_home(s)

    def _go_home(self, s: Sense, akku: bool = False) -> bool:
        """Alles abgesucht: zurück zum Start (wo er aufstand), wie explore am Ende. Der Weg kommt vom Planer.
        akku: erschöpft, fährt auch unter roam_battery (bis akku_leer). True: Heimfahrt läuft."""
        if s.heim_m is not None:
            d = s.heim_m                                     # Kartenstart (Aufspringen/Absetzen), dorthin fährt Pet
        elif self._home is None:
            return False
        else:
            d = math.hypot(self._home[0] - self.x, self._home[1] - self.y)
        if d <= max(HOME_NEAR_M, self._stop_m() + 0.1):
            return False
        why = ("kein Startbild" if not s.anker
               else self._no_drive(s, math.inf, self.cfg.akku_leer if akku else None))
        if why is not None:
            log.info("pet: bleibe hier, %.1f m vom Start (%s)", d, why)
            return False
        # Gefahren wird wie im Modus home (Pet.step: Planer, Vorpunkt, gerade Schlussfahrt, Abgleich am Startbild)
        log.info("pet: heim, fahre zum Start (%.1f m) wie home", d)
        self.task, self._task_left, self._heim_result = "heim", math.inf, None
        self._looks, self._fails, self._goal_flip = [], 0, None
        self._phase_set("extern", s.t)
        return True

    def heim_ende(self, why: str) -> None:
        """Pet: Heimfahrt fertig oder aufgegeben."""
        self._heim_result = why

    def _heim_extern(self, s: Sense, act: Act) -> None:
        """Heimfahrt läuft in Pet (wie home); hier nur Ende und Fahrverbot prüfen."""
        why = self._heim_result or self._no_drive(s, math.inf, self.cfg.akku_leer if self._akku_heim else None)
        if why is not None:
            self._task_end(s, why)

    def _task_step(self, s: Sense, act: Act) -> None:
        {"fahren": self._drive, "schauen": self._look, "drehen": self._hear_drehen,
         "lauschen": self._hear_lauschen, "folgen": self._follow_step, "extern": self._heim_extern,
         "oeffnung": self._ruf_oeffnung}[self.phase](s, act)

    def _drive(self, s: Sense, act: Act) -> None:
        """Zur Stelle self._goal: erst ausrichten, dann langsam fahren. Halten (dann umschauen), wenn der Rest
        im Nachlauf liegt, das Budget nicht mehr reicht, die Bahn blockiert ist oder er nicht vorankommt."""
        c, t = self.cfg, s.t
        dx, dy = self._goal[0] - self.x, self._goal[1] - self.y
        rest = math.hypot(dx, dy)
        if s.nav is not None:                                # Planer: auf den nächsten Punkt des Wegs lenken
            dx, dy = s.nav[0] - self.x, s.nav[1] - self.y
        err = _wrap(math.atan2(dy, dx) - self.yaw)
        stop = self._stop_m()
        why = None
        if rest > stop and s.nav_fail and self._goal_flip is not None:
            # Rufen: vorn kein Weg laut Planer, die Stimme kann genauso von hinten kommen
            ox, oy = self._goal_flip
            self._goal = (2.0 * ox - self._goal[0], 2.0 * oy - self._goal[1])
            self._goal_flip = None
            log.info("pet: %s: dort kein Weg, versuche die Gegenrichtung", self.task)
            self._phase_set("fahren", t)
            return
        if s.nav_extern:                                     # Pet fährt den geplanten Weg (PathFollower)
            why = ("angekommen" if rest <= stop else "festgefahren" if s.nav_stuck else
                   self._no_drive(s, self._task_left) or ("Zeit" if t > self._drive_t_max else None)
                   or ("Radius" if self._out_of_radius() else None))
            if why is not None:
                if why == "festgefahren":
                    self._symbol(t, "tropfen", 2.5)
                self._halt(s, why, rest)
            return                                           # gefahren wird in Pet
        if rest <= stop:
            why = "angekommen"
        elif s.nav_fail and self.task != "kommen":           # kommen: sie ist zu sehen, dann geradeaus
            why = "kein Weg"
        elif s.nav_pending:
            self._stall = None                               # Weg wird gerechnet: stehen, das zählt nicht
            return
        elif self._no_drive(s, self._task_left):
            why = self._no_drive(s, self._task_left)
        elif s.path_blocked:
            why = "Bahn blockiert"
        elif t > self._drive_t_max:
            why = "Zeit"
        elif self._out_of_radius():
            why = "Radius"
        if why is None and abs(err) > math.radians(30.0):
            act.w = self._turn_to(err)                       # auf der Stelle ausrichten
            self._stall = None
            return
        if why is None and (s.free_center or 0.0) < 0.5 * c.roam_free_min:
            why = "Freiraum %.2f" % (s.free_center or 0.0)
        if why is None:
            if self._stall is None or self.task_m - self._stall[1] >= STALL_M:
                self._stall = (t, self.task_m)
            elif t - self._stall[0] > STALL_S:
                why = "kommt nicht voran"
        if why is not None:
            self._halt(s, why, rest)
            return
        act.v = self.rcfg.v_of(c.drive_v * self.innen.f_tempo())   # müde langsamer (Energie 1: drive_v)
        act.w = self._turn_to(err)

    def _out_of_radius(self) -> bool:
        return (self.task == "streifen" and self._home is not None
                and math.hypot(self.x - self._home[0], self.y - self._home[1]) > self.roam_radius + 0.1)

    def _halt(self, s: Sense, why: str, rest: float) -> None:
        """Fahrt zur Stelle endet: kommen und Ankunft daheim beenden die Aufgabe, sonst umschauen."""
        log.info("pet: %s: halte (%s, Rest %.2f m)", self.task, why, rest)
        if self.task == "kommen" or (self.task == "heim" and why == "angekommen"):
            self._task_end(s, "am Start" if self.task == "heim" else why)
            return
        if why != "angekommen":
            self._fails += 1
        self._phase_set("schauen", s.t)

    def _look(self, s: Sense, act: Act) -> None:
        """Rundumblick in look_steps Blicken: still stehen (Detektor, Bodenmodell), Freiraum merken, weiterdrehen."""
        c, t = self.cfg, s.t
        if self._yaw_goal is not None:
            w = dreh_auf_kurs(_wrap(self._yaw_goal - self.yaw), 6.0, t - self._phase_t, 8.0, c.turn_kp, c.look_w,
                              self.rcfg)
            if w is not None:
                act.w = w
                return
            self._yaw_goal, self._phase_t = None, t
            return
        if self._ruf is not None:
            if self._ev is not None and self._ev[1]:
                self._ruf["dbs"].append(self._ev[0].db)              # im Stand gehört: Pegel zählt, Richtung nicht
        elif self._seek_ear and self._ev is not None and self._ev[1]:
            h = self._ev[0]                                           # im Stand gehört: Richtung brauchbar
            log.info("pet: suchen: Stimme bei %.0f°", math.degrees(h.bearing))
            self._react(t, None, "horch")
            self._hear_start(s, h.bearing)
            self._ear_again = True
            return
        if t - self._phase_t < (max(c.look_pause_s, c.hear_listen_s) if self._seek_ear or self._ruf is not None
                                else c.look_pause_s):
            return
        self._looks.append((self.yaw, s.free_center))
        if len(self._looks) < max(c.look_steps, 1):
            self._yaw_goal, self._phase_t = self.yaw + self._look_dir * math.radians(c.look_step_deg), t
            return
        if self.task == "suchen" and self._ruf is not None:
            self._ruf_umgeschaut(s)
            return
        if self.task == "suchen":
            self._task_end(s, "niemand gefunden")
            return
        if self.task == "heim":                              # Halt auf dem Heimweg: umgeschaut, neu planen
            if self._fails >= 3 or not self._may_drive(s, self._task_left):
                self._task_end(s, "kein Weg zum Start")
            else:
                self._looks = []
                self._phase_set("fahren", t)
            return
        self._next_leg(s)

    def _next_leg(self, s: Sense) -> None:
        """Streifen: freieste Richtung aus dem Rundumblick, Etappe auf den Radius gekürzt. Draußen: zurück."""
        c = self.cfg
        budget = min(self._task_left, self._roam_left)
        if self._fails >= 3 or not self._may_drive(s, budget):
            self._task_end(s, "nichts mehr zu fahren")
            return
        hx, hy = self._home if self._home is not None else (self.x, self.y)
        leg = min(c.roam_leg_m, budget - self._stop_m())
        best, goal = -1e9, None
        for a, free in self._looks:
            if free is None or free < c.roam_free_min:
                continue
            ex, ey = polar(self.x, self.y, leg, a)
            r = math.hypot(ex - hx, ey - hy)
            if r > self.roam_radius:
                continue
            score = free - (0.3 * r / max(self.roam_radius, 0.1) if math.isfinite(self.roam_radius) else 0.0)                 + self.rng.uniform(0.0, 0.2)
            if score > best:
                best, goal = score, (ex, ey)
        if goal is None and math.hypot(self.x - hx, self.y - hy) > 0.2:
            # nichts Freies im Radius: zum Platz zurück (dreht erst, fährt nur bei Freiraum)
            d = math.hypot(hx - self.x, hy - self.y)
            k = min(leg, d) / d
            goal = (self.x + (hx - self.x) * k, self.y + (hy - self.y) * k)
        if goal is None:
            self._task_end(s, "keine freie Richtung")
            return
        self._looks = []
        self._goal = goal
        self._phase_set("fahren", s.t)

    def _nudge_check(self, s: Sense) -> None:
        """Radweg, obwohl er seit 1 s keinen Fahrbefehl hat: jemand hat ihn angestupst."""
        c, t = self.cfg, s.t
        self._nudge.append((t, s.ds))
        while self._nudge and self._nudge[0][0] < t - 0.5:
            self._nudge.popleft()
        if (s.ds_measured and t - self._move_t > 1.0 and abs(sum(p[1] for p in self._nudge)) >= c.nudge_m
                and self._ready("anstupsen", t, 5.0)):
            self.trust = clamp(self.trust - 0.02, 0.0, 1.0)
            self._react(t, "embarrassed", "hey")

    def roll_zurueck(self) -> bool:
        """App beim Fahrbefehl: Kopfneigen beenden, Roll 0. True, wenn er schräg gestellt war (dann neu ausrichten)."""
        if not self.rolled:
            return False
        if self._gesture is not None and self._gesture[0] in ("kopf", "strecken"):
            self._gesture = None
        self.roll_deg = 0.0
        self.rolled = False
        return True

    def _apply_gesture(self, s: Sense, act: Act, tg: Seen | None) -> None:
        c, t = self.cfg, s.t
        g = self._gesture
        if g is not None and t >= g[2]:
            if g[0] in ("kopf", "strecken"):
                self.roll_deg = 0.0
            self._gesture = g = None
        if not c.gestures:
            return
        if g is not None and g[0] == "strecken":
            # 0–80 % hoch, dazwischen 30–50 % nach links, 50–70 % nach rechts gelehnt; danach zurück auf die Grundhöhe
            u = (t - g[1]) / max(g[2] - g[1], 1e-3)
            if u < 0.8 and self.base_h is not None:
                act.height_mm = min(self.rcfg.height_max_mm, self.base_h + c.strecken_mm)
            roll = self.roll_mag if 0.3 <= u < 0.5 else (-self.roll_mag if 0.5 <= u < 0.7 else 0.0)
            if roll != 0.0:
                self.rolled = True
            self.roll_deg = roll
            return
        if g is not None:
            period = 0.2 if g[0] == "wackeln" else 0.6
            if g[0] != "kopf":
                sign = 1.0 if int((t - g[1]) / period) % 2 == 0 else -1.0
                act.w = sign * self.rcfg.w_of((c.wiggle_w if g[0] == "wackeln" else c.slow_w) * self.innen.f_tempo())
            return
        if tg is not None:
            act.w = self._turn_to(tg.bearing)
        elif not self._gone_done and t - self._person_t >= 0.5:
            act.w = math.copysign(self.rcfg.w_of(c.slow_w), self._person_bearing)    # schaut hinterher

    def _turn_to(self, err: float) -> float:
        c = self.cfg
        return dreh_w(err, c.turn_kp, c.turn_w, self.rcfg, c.turn_deadband_deg)

    # ---- Ohnmacht ---------------------------------------------------------
    def _can_faint(self, s: Sense) -> bool:
        c, t = self.cfg, s.t
        while self._faints and self._faints[0] < t - c.faint_window_s:
            self._faints.popleft()
        return (c.faint and len(self._faints) < c.faint_max
                and s.battery is not None and s.battery > c.battery_low and self.akku.stufe not in ("erschoepft", "leer"))

    def _faint(self, s: Sense) -> None:
        t = s.t
        self._faints.append(t)
        self.n_faint += 1
        self.fright = 0.0
        self._gesture = None
        self.roll_deg = 0.0
        self._down_sent = False
        self._react(t, "vertigo", "ohnmacht", urgent=True)
        self._set_state("ab", t)

    def _ab(self, s: Sense) -> Act:
        """Kurz die Reaktion zeigen, dann absetzen und warten, bis er liegt."""
        t = s.t
        if not self._down_sent and t - self._state_t >= 0.8:
            self._down_sent = True
            self.want_set_down = True
        if self._down_sent and not s.balancing:
            self._nap_t0, self._nap_ref, self._nap_moved = t, None, 0.0
            self._set_state("nap", t)
        elif t - self._state_t > 4.0:
            log.warning("pet: Absetzen kam nicht an")
            self._platz = False
            self._set_state("wach", t)
        return Act()

    def _nap_disturbed(self, s: Sense) -> str | None:
        """Grund, nie mehr von selbst aufzustehen. Prüfungen, die fehlen, zählen wie eine Störung."""
        c, t = self.cfg, s.t
        if s.fw_mode in BAD_FW_MODES:
            return "Firmware-Zustand %s" % s.fw_mode
        if t - self._nap_t0 < c.nap_rest_s:
            return None                                      # fällt noch in die Liegelage
        if s.tilt is None or s.fw_mode is None or not s.ds_measured:
            return "IMU, Räder oder Zustand unbekannt"
        if self._nap_ref is None:
            self._nap_ref = (s.tilt[0], s.tilt[1], s.fw_mode)
            self._nap_moved = 0.0
            return None
        self._nap_moved += abs(s.ds)
        if max(abs(s.tilt[0] - self._nap_ref[0]), abs(s.tilt[1] - self._nap_ref[1])) > c.nap_tilt_deg:
            return "Lage geändert (hochgehoben?)"
        if self._nap_moved > c.nap_moved_m:
            return "Räder bewegt"
        if s.fw_mode != self._nap_ref[2]:
            return "Firmware-Zustand %s statt %s" % (s.fw_mode, self._nap_ref[2])
        return None

    def _air_clear(self, s: Sense) -> bool:
        """Ist die Luft rein? Niemand im Bild, egal wie weit weg: Im Liegen stimmt die Bodengeometrie nicht,
        und wer ihn erschreckt hat, soll weg sein. Dazu Akku bekannt und die Liegelage als Referenz."""
        return (not s.seen and s.battery is not None and s.battery > self.cfg.battery_low
                and self.akku.stufe not in ("erschoepft", "leer")
                and self._nap_ref is not None and s.t - self._ear_last_t >= self.cfg.clear_s)   # und niemand spricht

    def _nap_check(self, s: Sense) -> bool:
        """Gemeinsam für nap und warnen. False: Zustand ist schon gewechselt."""
        if s.balancing:                                      # von außen aufgestellt
            self._platz = False
            self._set_state("settle", s.t)
            self._blind_until = s.t + self.cfg.settle_s
            return False
        why = self._nap_disturbed(s)
        if why:
            self._platz = False
            log.warning("pet: stehe nicht von selbst auf: %s", why)
            self.why_down = why
            self._set_state("liegt", s.t)
            self._react(s.t, "sad", None)
            return False
        return True

    def _nap(self, s: Sense) -> Act:
        c, t = self.cfg, s.t
        if not self._nap_check(s):
            return Act()
        if t - self._nap_t0 >= c.nap_s and not self._platz:          # auf „platz“: liegen bis „auf“
            self._peek_t, self._clear_t = t, None
            self._set_state("lugen", t)
        return Act()

    def _lugen(self, s: Sense) -> Act:
        """Augen langsam auf, sich umschauen. Ist jemand im Bild, gehen sie wieder zu (stellt sich tot) und
        fangen danach von vorn an. Erst wenn die Luft clear_s lang rein ist, kommt der Warnton."""
        c, t = self.cfg, s.t
        if not self._nap_check(s):
            return Act()
        if t - self._nap_t0 >= c.nap_max_s:
            log.warning("pet: nach %.0f s ist die Luft nicht rein, bleibe liegen", t - self._nap_t0)
            self.why_down = "Luft nicht rein"
            self._set_state("liegt", t)
            self._react(t, "sad", None)
        elif not self._air_clear(s):
            self._clear_t = None
            self._peek_t = t
        else:
            if self._clear_t is None:
                self._clear_t = t
            if t - self._clear_t >= c.clear_s and t - self._peek_t >= c.eyes_open_s:
                self._react(t, None, "aufwachen", urgent=True)
                self._niesen(t)
                self._set_state("warnen", t)
        return Act()

    def _warnen(self, s: Sense) -> Act:
        c, t = self.cfg, s.t
        if not self._nap_check(s):
            return Act()
        if not self._air_clear(s):
            self._peek_t, self._clear_t = t, None
            self._set_state("lugen", t)
        elif t - self._state_t >= c.standup_warn_s:
            self.want_stand_up = True
            self._set_state("hoch", t)
        return Act()

    def _hoch(self, s: Sense) -> Act:
        c, t = self.cfg, s.t
        if s.balancing:
            self._react(t, "cute", "aufrappeln", urgent=True)
            self._blind_until = t + c.settle_s
            self._streck_due = True
            self._set_state("settle", t)
        elif t - self._state_t > c.standup_timeout_s:
            log.warning("pet: Aufstehen fehlgeschlagen, kein zweiter Versuch")
            self.why_down = "Aufstehen fehlgeschlagen"
            self._set_state("liegt", t)
        return Act()

    def _settle(self, s: Sense) -> Act:
        """Aufschwung, Nivellier-Impuls und Standreferenz abwarten; Höhe steht nach dem Aufstehen auf 128."""
        if s.t - self._state_t >= self.cfg.settle_s:
            self._seen_t = s.t                 # Die Zeit im Liegen zählt nicht als allein, sonst setzt er sich gleich wieder ab
            self._home, self._last_pos = (self.x, self.y), None   # womöglich woanders hingestellt
            self._set_state("wach", s.t)
            c = self.cfg
            if self._streck_due and c.strecken and c.gestures:
                # nach dem Aufwachen strecken: hoch, nach links und rechts lehnen, gähnen
                log.info("pet: streckt sich")
                self._gesture = ("strecken", s.t, s.t + c.strecken_s)
                self._blind_until = s.t + c.strecken_s + 0.5       # Höhe ändert die Bodengeometrie
                self._react(s.t, "aufwachen", None, urgent=True)
                self._queue.append((s.t + 0.5, "sound", "gaehnen", False))
            self._streck_due = False
        return Act()

    def _liegt(self, s: Sense) -> Act:
        """Nur Ausdruck. Bleibt liegen, bis ihn jemand aufstellt. Bekannte Gesichter begrüßt er auch liegend."""
        if s.balancing:
            self._blind_until = s.t + self.cfg.settle_s
            self._set_state("settle", s.t)
            return Act()
        gruss = self._greet(s)
        self._fremde(s)
        if self.target is not None:
            # Nur beim Auftauchen: Wer die ganze Zeit zu sehen ist, löst nichts mehr aus. Kurze Aussetzer des Detektors
            # zählen nicht als weg (gone_s), die Abklingzeit fängt das Kommen und Gehen an der Bildkante ab.
            # Eine Begrüßung ersetzt das allgemeine Aufmerken.
            if not gruss and s.t - self._lying_seen_t >= self.cfg.gone_s and self._ready("liegend", s.t, 10.0):
                self._react(s.t, "surprised", "gefunden")
            self._lying_seen_t = s.t
        elif self._ev is not None and self._talk_n >= 2 and self._ready("liegend_hoeren", s.t, 15.0):
            self._react(s.t, "doubt", "horch")         # liegend taugt die Richtung nicht: nur aufmerken
        return Act()

    def _aus(self, s: Sense) -> Act:
        return Act()

    # ---- Augen ------------------------------------------------------------
    def _update_gaze(self, s: Sense) -> None:
        t = s.t
        goal = self._gaze_goal
        xf = None                            # stufenlos für den Augengenerator (-1..1); None: aus goal
        if self.state == "lugen" and self.target is None:
            # schaut langsam nach links und rechts
            xf = 0.8 * math.sin(2 * math.pi * (t - self._peek_t) / 3.0)
            goal = GAZE_CENTER + int(round(GAZE_CENTER * xf))
        elif self.phase == "schauen" and self.target is None and self._yaw_goal is None:
            # beim Umschauen im Stehen: Blick wandert, beim Drehen schaut er in Drehrichtung
            xf = 0.8 * math.sin(2 * math.pi * (t - self._phase_t) / 2.0)
            goal = GAZE_CENTER + int(round(GAZE_CENTER * xf))
        elif self.task == "horchen" and self.target is None:
            # beim Hindrehen in Drehrichtung, beim Lauschen geradeaus
            xf = 0.8 * self._look_dir if self.phase == "drehen" else 0.0
            goal = GAZE_CENTER + int(round(GAZE_CENTER * xf))
        elif self.task is not None and self.target is None:
            xf = 0.6 * self._look_dir if self.phase == "schauen" else 0.0
            goal = GAZE_CENTER + int(round(GAZE_CENTER * xf))
        elif self.target is None and self._ear_gaze is not None and t < self._ear_gaze[0]:
            xf = clamp(self._ear_gaze[1] / GAZE_RANGE, -1.0, 1.0)
            goal = GAZE_CENTER + int(round(xf * GAZE_CENTER))
        elif self.target is not None:
            # Links vom Rider ist für den, der ihn anschaut, rechts im Bild
            xf = clamp(self.target.bearing / GAZE_RANGE, -1.0, 1.0)     # Generator: ohne Hysterese, er glättet selbst
            raw = GAZE_CENTER + xf * GAZE_CENTER
            if abs(raw - goal) > 0.6:                        # Hysterese, sonst zittert der Blick
                goal = int(round(raw))
        elif t >= self._next_glance:
            # neugierig, darf aber nicht streifen (Akku, Boden): Blicke wandern öfter
            self._next_glance = t + self.rng.uniform(3.0, 7.0) * (0.5 if self.neugier >= 1.0 else 1.0)
            goal = GAZE_CENTER + self.rng.choice((-3, -1, 0, 0, 1, 3))
        self._gaze_goal = goal
        if xf is None:
            xf = (goal - GAZE_CENTER) / GAZE_CENTER
        gx = self.gaze[0]
        gx += (goal > gx) - (goal < gx)                      # gleitet, springt nicht
        # Fixieren: dieselbe Person, Blick angekommen (±1 Stufe), seit eyes_fix_s -> Schlitze
        tg = self.target
        if tg is not None and tg.cls == "person" and abs(gx - goal) <= 1:
            if self._fix is None or self._fix[0] != tg.id:
                self._fix = (tg.id, t)
        else:
            self._fix = None
        fix = (self.cfg.eyes_fix_s > 0 and self._fix is not None and t - self._fix[1] >= self.cfg.eyes_fix_s)
        if t >= self._next_blink:
            self._blink_t = t
            self._next_blink = t + BLINK_S + self.rng.uniform(2.0, 6.0)
        x = (t - self._blink_t) / BLINK_S
        closing = 1.0 - abs(2.0 * x - 1.0) if 0.0 <= x < 1.0 else 0.0     # 0 -> 1 -> 0 über den Lidschlag
        if self.state in ("nap", "ab", "aus"):
            lid = LID_SHUT
        elif self.state == "lugen":
            x = clamp((t - self._peek_t) / max(self.cfg.eyes_open_s, 1e-3), 0.0, 1.0)
            lid = LID_SHUT if self.target is not None else int(round(LID_SHUT * (1.0 - x)))
        elif self._dozing or self.state == "liegt":
            lid = LID_HALF + int(round((LID_SHUT - LID_HALF) * closing))
        else:
            base = clamp(self.cfg.eyes_fix_lid, LID_OPEN, LID_SHUT) if fix else LID_OPEN
            base = max(base, int(round(self.innen.lid_muede() * LID_SHUT)))   # müde: schwerere Lider
            lid = base + int(round((LID_SHUT - base) * closing))
        self.gaze = (int(gx), int(lid))
        self.augen_ziel = self._augen_ziel(s, xf, fix)
        if self.cfg.augen_gross:
            # groß bei Freude, Tier oder Spielzeug im Blick und im Dunkeln; klein bei Schreck und in grellem Licht
            g = 1.0 + 0.12 * self.innen.freude - 0.18 * min(1.0, self.fright)
            if tg is not None and tg.cls != "person":
                g += 0.08
            if s.hell is not None:
                g += 0.08 if s.hell < 40.0 else (-0.05 if s.hell > 190.0 else 0.0)
            self.augen_gross = round(clamp(g, 0.8, 1.25) * 50) / 50

    def _augen_ziel(self, s: Sense, xf: float, fix: bool) -> tuple:
        """Augengenerator: Blick x/y, Grundlid ohne Lidschlag (den macht der Daemon), Abstand fürs Schielen,
        Lidschlagrate. Lid: Stufe / LID_SHUT."""
        tg = self.target
        yf, nah = 0.0, 0.0
        if tg is not None:
            if tg.dist is not None:
                nah = tg.dist if tg.dist > 0 else CLOSE_M          # 0: Fußpunkt abgeschnitten, sehr nah
            if tg.cls == "person" and not tg.wide:
                # Kopf oben aus dem Bild: hochschauen; sonst nah etwas, fern kaum
                yf = -0.6 if not tg.top_free else (-0.3 if 0 < nah < 1.5 else -0.1)
            elif tg.cls != "person":
                yf = 0.3 if 0 < nah < 1.0 else 0.15                  # Tier am Boden
        muede = self._dozing or self.state == "liegt"
        if self.state in ("nap", "ab", "aus"):
            lid = 1.0
        elif self.state == "lugen":
            x = clamp((s.t - self._peek_t) / max(self.cfg.eyes_open_s, 1e-3), 0.0, 1.0)
            lid = 1.0 if tg is not None else 1.0 - x
        elif muede:
            lid = LID_HALF / LID_SHUT
        else:
            lid = clamp(self.cfg.eyes_fix_lid, LID_OPEN, LID_SHUT) / LID_SHUT if fix else 0.0
        if lid < 1.0:
            lid = max(lid, self.innen.lid_muede())          # müde: Lider schwerer (Energie 1: nichts)
        rate = 0.0 if lid >= 1.0 else (AUGEN_RATE_MUEDE if muede else self.innen.rate())
        return (float(xf), float(yf), float(lid), float(nah), rate)

    def info(self) -> dict:
        k = self._vt_key
        return {"zustand": self.state, "zone": self.zone, "vertrauen": round(self.trust, 2),
                "vertrauen_von": None if k is None else (k[1] if k[0] == "name" else "fremd"),
                "akku": self.akku.info(), **self.innen.info(), "neugier": round(self.neugier, 2),
                "schreck": round(self.fright, 2), "ziel": self.target.cls if self.target else None,
                "schrecks": self.n_startle, "ruck": self.n_retreat, "drohen": self.n_drohen, "ohnmacht": self.n_faint, "liegt_weil": self.why_down or None,
                "aufgabe": "%s/%s" % (self.task, self.phase) if self.task else None, "suchen": self.n_seek, "folgen": self.n_follow,
                "gefunden": self.n_found, "gefahren_m": round(self.task_m, 2),
                "gehoert": self.n_heard, "gerufen": self.n_called, "mitgeredet": self.n_talk, "gekommen": self.n_come,
                "nachgeplappert": self.n_parrot, "proben": len(self._parrot_ids),
                "befehle": self.n_befehl, "befehl": self.befehl_letzt, "platz": self._platz,
                "klaps": self.n_klaps, "klaps_hart": self.n_klaps_hart, "gehoben": self.n_gehoben,
                "gekrault": self.n_kraul, "zugehalten": self.n_zu, "gelobt": self.n_lob, "getadelt": self.n_tadel,
                "pfiffe": self.n_pfiff}


def _wide(tr) -> bool:
    """Box breiter als hoch: Person liegt oder sitzt am Boden (Nutzer 2026-11-22)."""
    x1, y1, x2, y2 = tr.box
    return x2 - x1 > y2 - y1


class Pet(Behavior):
    name = "pet"

    # Weg zum Rufziel höchstens so viel länger als die Luftlinie, sonst gilt die Richtung als zugestellt
    DETOUR_K, DETOUR_ADD_M = 1.5, 0.5

    def __init__(self, cfg, rcfg: RobotCfg, pcfg: PetCfg | None = None, seed: int | None = None,
                 hcfg: HomeCfg | None = None, sbcfg=None, ecfg: ExploreCfg | None = None):
        super().__init__(cfg, rcfg)
        self.sbcfg = sbcfg
        self.e = ecfg or ExploreCfg()
        # Rufsuche: Öffnungen der Raumkarte (frontier.next_goal im Planer-Thread), besuchte nicht noch einmal
        self._oeff_of = None                 # brain._ruf, zu dem _oeff_besucht gehört
        self._oeff_dir: float | None = None  # Rufsuche nach klarer Peilung: gehörte Richtung (rad, Karten-KS)
        self._oeff_besucht: list = []
        self._oeff_req = False               # laufender Auftrag ist eine Öffnungssuche
        self._oeff_asked = False
        self._nav_stucks = 0                 # festgefahren auf dem geplanten Weg (PathFollower.stuck), je Ziel
        self._w: World | None = None
        self.home_drive: Home | None = None  # Heimfahrt wie Modus home (Startbild-Abgleich), solange sie läuft
        self.pcfg = pcfg or PetCfg()
        self.brain = PetBrain(self.pcfg, rcfg, seed)
        self.want_set_down = False           # App._step
        self.want_geste: int | None = None   # App._pet_tick -> Robot.geste
        self.want_stand_up = False           # App._pet_tick
        self.want_idle = False
        self.want_ruhe: str | None = None   # App._pet_tick: absetzen und Ruhemodus (Akku)
        self.augen_ziel = self.brain.augen_ziel   # lcd.py liest das aus seinem Thread (Tupel, atomar ersetzt)
        self.augen: str | None = None        # Augenfarbe (brain.augen_farbe): lcd.py und App -> Emotions.farbe
        self.augen_gross = 1.0               # Augengröße (brain.augen_gross): lcd.py
        self.augen_akku = "aus"              # dauerndes Akku-Symbol (brain.augen_akku): App._pet_tick
        # Folgen: genau die Routine des Modus follow (Nutzer 2026-11-22), solange die Aufgabe folgen läuft
        self.follow_drive: Follow | None = None
        self._f_seek = self._f_found = 0     # Suchfahrten/Wiederfunde früherer Folgen (info)
        # Planer (App._plan_tick, nur mit Raumkarte): Fahrziele des Gehirns in Kartenkoordinaten
        self.h = hcfg or HomeCfg()
        # Jeder geplante Weg des Gehirns (kommen, streifen, suchen, Rufsuche, heim ohne Startbild) wird hiermit
        # gefahren, im Tempo von pet (Nutzer 2026-11-23: ein Fahrweg für alle)
        self.f = PathFollower(cfg, rcfg, self.h, v=self.pcfg.drive_v)
        self._pending = False
        self._nav_goal: tuple[float, float] | None = None
        self._nav_req = None
        self._nav_fail = False
        self._nav_clear = False              # Umgebung des Ziels freiräumen (Start: driftet)
        self._t_plan = -1e9
        self._home_of = None                 # brain._home, zu dem _home_g gehört
        self._home_g: tuple[float, float] | None = None
        self._ray_for = None                 # Rufziel, für das der Strahl schon geprüft ist

    @property
    def drives(self) -> bool:
        """Fährt gerade eine Aufgabe: Nur dann rechnet App.path_blocked für pet (eine Bahnprüfung je Regelschritt)."""
        return self.brain.phase == "fahren"           # Folgen: Bahnprüfung der App wie im Modus follow

    @property
    def _drive(self):
        """Eingebettetes Verhalten, das gerade fährt und plant (Heimfahrt oder Folgen), sonst None."""
        return self.home_drive if self.home_drive is not None else self.follow_drive

    @property
    def path(self):
        d = self._drive
        return d.path if d is not None else self.f.path

    @property
    def ziel_anzeige(self):
        """Erwartete Stelle der verlorenen Person beim Folgen (Raumkarte), sonst None."""
        return self.follow_drive.ziel_anzeige if self.follow_drive is not None else None

    @property
    def pending(self) -> bool:
        d = self._drive
        return d.pending if d is not None else self._pending

    @pending.setter
    def pending(self, v: bool) -> None:
        d = self._drive
        if d is not None:
            d.pending = v
        else:
            self._pending = v

    @property
    def karte_halt(self) -> bool:
        return self.home_drive is not None and self.home_drive.karte_halt

    def karte_korrigiert(self, k: tuple) -> None:
        """Raumkarte neu gezeichnet, Pose um k gesprungen (nachzeichnen.py). Das Gehirn rechnet in eigenen
        Koordinaten, nur Weg und Ziele aus der Karte müssen mit."""
        def v(p):
            return None if p is None else pose_compose(k, (p[0], p[1], 0.0))[:2]
        for d in (self.home_drive, self.follow_drive):
            if d is not None:
                d.karte_korrigiert(k)
        self.f.versetzt(k)
        gleich = self._ray_for is self._nav_goal
        self._nav_goal = v(self._nav_goal)
        if gleich:
            self._ray_for = self._nav_goal
        self._oeff_besucht = [v(p) for p in self._oeff_besucht]
        if self._oeff_dir is not None:
            self._oeff_dir += k[2]
        if self._pending:                                # laufende Suche rechnet mit der alten Karte: noch einmal
            self._pending = self._oeff_asked = self._oeff_req = False
        self._t_plan = -1e9

    # App._startbild_tick / _startbild_messen: Messung am Start, solange die Heimfahrt läuft
    @property
    def want_messung(self) -> bool:
        return self.home_drive is not None and self.home_drive.want_messung

    @want_messung.setter
    def want_messung(self, v: bool) -> None:
        if self.home_drive is not None:
            self.home_drive.want_messung = v

    @property
    def messung(self):
        return self.home_drive.messung if self.home_drive is not None else None

    @messung.setter
    def messung(self, erg) -> None:
        if self.home_drive is not None:
            self.home_drive.messung = erg

    # --- Planung (von App bedient, wie home/explore) ---
    def want_plan(self, t: float) -> bool:
        if self._drive is not None:
            return self._drive.want_plan(t)
        b = self.brain
        if b.phase == "oeffnung" and b._ruf is not None:
            if self.pending or self._oeff_asked:
                return False
            self.pending = self._oeff_asked = True
            return True
        if self.pending or self._nav_goal is None or self._nav_fail:
            return False
        if self.f.stuck:
            self._nav_stucks += 1                        # nach zwei Neuplanungen gilt er als festgefahren
        if self.f.path is None or t - self._t_plan > self.h.replan_s or self.f.stuck:
            self.pending, self._t_plan, self.f.stuck = True, t, False
            return True
        return False

    def request_plan(self, planner, grid, w: World, obstacles) -> int:
        if self._drive is not None:
            return self._drive.request_plan(planner, grid, w, obstacles)
        if self.brain.phase == "oeffnung":
            from .frontier import next_goal
            self._oeff_req = True
            r = self.e.avoid_r_m
            pc = self.pcfg
            prefer = ((self._oeff_dir, pc.call_dir_s_per_deg)
                      if self._oeff_dir is not None and pc.call_dir_s_per_deg > 0 else None)
            return planner.request_fn(next_goal, grid, w.pose, self.h, self.e, obstacles,
                                      [(x, y, r) for x, y in self._oeff_besucht], None, None, True,
                                      prefer=prefer, min_m=max(0.0, pc.call_min_m))
        self._oeff_req = False
        if self.brain._goal_flip is not None and self._ray_for is not self._nav_goal:
            self._call_ray(grid, w)
        self._nav_req = self._nav_goal
        return planner.request(w.pose[:2], self._nav_goal, keep=self.f.path, obstacles=obstacles,
                               clear_goal=self._nav_clear)

    def set_path(self, path) -> None:
        if self._drive is not None:
            self._drive.set_path(path)
            return
        if self._oeff_req:
            self._oeff_req, self.pending, self._oeff_asked = False, False, False
            self._oeff_ergebnis(path)
            return
        self.pending = False
        if self._nav_req is not self._nav_goal:          # Ziel inzwischen ein anderes
            return
        b = self.brain
        if path is not None and b._goal_flip is not None and len(path) >= 2:
            luft = math.hypot(path[-1][0] - path[0][0], path[-1][1] - path[0][1])
            if path_length(path) > self.DETOUR_K * luft + self.DETOUR_ADD_M:
                log.info("pet: Weg zum Rufziel %.1f m statt %.1f m: zugestellt", path_length(path), luft)
                path = None
        if path is None:
            if self.f.path is None or b._goal_flip is not None:
                self.f.clear()
                self._nav_fail = True
            return                                       # sonst alten Weg behalten
        self.f.set_path(path)

    def _free_m(self, grid, x: float, y: float, a: float, L: float) -> float:
        """Freie Strecke (m) von (x, y) in Richtung a, höchstens L, mit inflate_m Abstand zur Wand der Raumkarte.
        Nur einmal je Rufziel, höchstens L/res Abfragen (3 m: 60)."""
        r, d = self.h.inflate_m, 0.0
        while d + grid.res <= L:
            e = d + grid.res
            if grid.wall_dist(*polar(x, y, e, a), r) < r:
                return d
            d = e
        return L

    def _call_ray(self, grid, w: World) -> None:
        """Rufziel vor dem Planen: Steht vorn nach kurzer Strecke eine Wand und ist hinten mehr Platz, gilt
        hinten (vorn und hinten klingen gleich). Das Ziel endet vor der Wand; sonst plant der Planer durch
        Unbekanntes um sie herum (Simulator 2026-11-19: Umweg 4,7 statt 2,6 m, erst nach 0,7 m erkannt)."""
        b = self.brain
        x, y, _ = w.pose
        gx, gy = self._nav_goal
        L = math.hypot(gx - x, gy - y)
        if L < 0.05:
            return
        a = math.atan2(gy - y, gx - x)
        vor = self._free_m(grid, x, y, a, L)
        if vor < min(L, CALL_FREE_M):
            hin = self._free_m(grid, x, y, a + math.pi, L)
            if hin > vor + 0.3:
                log.info("pet: vorn nach %.1f m Wand, hinten %.1f m frei: suche hinten", vor, hin)
                a, vor = a + math.pi, hin
                b._goal_flip = None
        if vor < L or b._goal_flip is None:
            g = polar(x, y, vor, a)
            b._goal = self._to_brain(w, g)
            self._nav_goal = g
        self._ray_for = self._nav_goal

    def _frame(self, w: World):
        """Gehirn -> Karte: Drehung und Lage aus den beiden Posen dieses Schritts."""
        b = self.brain
        gx, gy, gth = w.pose
        d = gth - b.yaw
        return b.x, b.y, gx, gy, math.cos(d), math.sin(d)

    def _to_grid(self, w: World, p):
        bx, by, gx, gy, c, s = self._frame(w)
        dx, dy = p[0] - bx, p[1] - by
        return gx + c * dx - s * dy, gy + s * dx + c * dy

    def _to_brain(self, w: World, p):
        bx, by, gx, gy, c, s = self._frame(w)
        dx, dy = p[0] - gx, p[1] - gy
        return bx + c * dx + s * dy, by - s * dx + c * dy

    def _nav(self, w: World) -> dict:
        """Wegpunkt für das Gehirn; ohne Raumkarte nichts (dann fährt es geradeaus wie bisher)."""
        b = self.brain
        if w.pose is None:
            return {}
        if b._home is not self._home_of:                 # Start in Kartenkoordinaten festhalten (Abgleich
            self._home_of = b._home                      # verschiebt die Karte, nicht das Gehirn)
            self._home_g = self._to_grid(w, b._home) if b._home is not None else None
        if b.phase == "oeffnung" and b._oeff_result is not None:
            return {}                                    # Öffnung eben gefunden, Weg schon übernommen
        if b.phase != "fahren" or b._goal is None:
            self._nav_goal, self._nav_fail = None, False
            self.f.clear()
            return {}
        heim = b.task == "heim" and self._home_g is not None
        g = self._home_g if heim else self._to_grid(w, b._goal)
        if self._nav_goal is None or math.hypot(g[0] - self._nav_goal[0], g[1] - self._nav_goal[1]) > 0.10:
            # Ziel freiräumen: Start (driftet) und Kommen (dort steht die Person, die Karte sieht oft Belegtes)
            self._nav_goal, self._nav_fail, self._nav_clear = g, False, heim or b.task == "kommen"
            self._nav_stucks = 0
            self._t_plan = -1e9
            self.f.clear()
        if self.f.path:
            return {"nav": self._to_brain(w, self.f.target(w.pose[0], w.pose[1]))}
        if self._nav_fail:
            return {"nav_fail": True}
        return {"nav_pending": True}

    def _pfad_faehrt(self, w: World) -> bool:
        """Das Gehirn fährt zu einer Stelle und der Planer hat einen Weg: Pet fährt ihn mit dem PathFollower."""
        return self.brain.phase == "fahren" and bool(self.f.path) and w.pose is not None

    def _oeff_ergebnis(self, res) -> None:
        """Antwort der Öffnungssuche (frontier.ExplorePlan oder None) ans Gehirn; Weg gleich übernehmen."""
        b, w = self.brain, self._w
        if b.phase != "oeffnung" or w is None or w.pose is None:
            return
        if res is None or getattr(res, "path", None) is None:
            b.oeffnung(None)
            return
        self._oeff_besucht.append(res.frontier)
        self._nav_stucks = 0
        g = tuple(res.goal)
        b.oeffnung(self._to_brain(w, g), path_length(res.path))
        # _nav() findet im nächsten Schritt dasselbe Ziel und behält den Weg
        self._nav_goal, self._nav_req, self._nav_fail, self._nav_clear = g, g, False, False
        self._ray_for = g
        self._t_plan = w.t
        self.f.set_path(res.path)

    def _folgen(self, w: World) -> Command | None:
        """Aufgabe folgen des Gehirns mit behaviors.Follow fahren wie im Modus follow: Abstand
        behavior.follow_dist_m, Tempo, Höhen, verloren zur letzten Stelle und umschauen (Nutzer 2026-11-22).
        Anders als follow (Nutzer 2026-12-02): nie rückwärts (kommt sie näher, um ihn zu streicheln, bleibt er
        stehen), und zu einem erkannten Gesicht kommt er bis [pet] follow_bekannt_m heran. Liegende/sitzende
        Personen sieht follow nicht (die übernimmt das Gehirn). Meldet follow „warte“ (oder sucht ohne Karte
        länger als search_timeout_s), endet die Aufgabe."""
        b = self.brain
        if b.task != "folgen":
            if self.follow_drive is not None:
                self._f_seek += self.follow_drive.n_seek
                self._f_found += self.follow_drive.n_found
            self.follow_drive = None
            return None
        if self.follow_drive is None:
            self.follow_drive = Follow(self.cfg, self.rcfg, "person", hcfg=self.h, seek=True)
            self.follow_drive.servo.rueck = False
            self.f.clear()
        fd = self.follow_drive
        ziel = next((t for t in w.tracks if t.id == fd.target), None)
        bekannt = ziel is not None and getattr(ziel, "who", None)
        fd.servo.want = min(self.pcfg.follow_bekannt_m, self.cfg.follow_dist_m) if bekannt else self.cfg.follow_dist_m
        tracks = [t for t in w.tracks if not (t.cls == "person" and _wide(t))]
        c = fd.step(replace(w, tracks=tracks) if len(tracks) != len(w.tracks) else w)
        if fd.phase == "warten" or (fd.phase == "" and fd.search_start is not None
                                    and w.t - fd.search_start > self.cfg.search_timeout_s):
            b.folgen_ende("nicht wiedergefunden")
        return c

    @staticmethod
    def sense_tracks(w: World) -> list[Seen]:
        out = []
        for tr in w.tracks:
            if tr.cls not in ("person", "cat", "dog") + SPIELZEUG or tr.lost_s(w.t) >= 0.5:
                continue
            x1, y1, x2, y2 = tr.box
            dist = None
            if w.balancing and w.geo is not None:        # liegend stimmt die Bodengeometrie nicht
                dist = 0.0 if tr.clip[3] else w.geo.ground_dist(y2, w.pitch_dev)
            wm = getattr(tr, "w_meas", tr.w)             # gemessen, nicht geglättet/vorhergesagt
            out.append(Seen(tr.id, tr.cls, dist, w.bearing(tr.cx), not tr.clip[1] and y1 > 0.03 * w.H, wm or tr.w,
                            tr.t_seen, tr.conf, tr.hits, tr.clip[3] or tr.h > 0.5 * w.H,
                            wm > 0 and x1 > 0.03 * w.W and x2 < 0.97 * w.W, _wide(tr), getattr(tr, "who", None),
                            getattr(tr, "fremd_n", 0)))
        return out

    def step(self, w: World) -> Command:
        b = self.brain
        self._w = w
        if b._ruf is not self._oeff_of:                  # neue Rufsuche: alle Öffnungen wieder offen
            self._oeff_of, self._oeff_besucht, self._oeff_asked = b._ruf, [], False
            # klare Peilung: Blickrichtung jetzt (er hat sich eben hingedreht) im Karten-KS, gilt für die ganze Rufsuche
            self._oeff_dir = (w.pose[2] if b._ruf is not None and b._ruf.get("seite") and w.pose is not None
                              else None)
        heard = None
        if w.sound is not None:
            sch, age = w.sound
            heard = Heard(sch.t, math.radians(sch.winkel_deg), sch.pegel_db, age, getattr(sch, "dauer_s", 1.0))
        s = Sense(t=w.t, dt=w.dt, balancing=w.balancing, battery=w.battery, seen=self.sense_tracks(w),
                  ds=w.ds, ds_measured=w.ds_measured, tilt=w.tilt, fw_mode=w.fw_mode,
                  floor_ok=w.map_ok and w.free is not None and bool(w.free.valid), height_mm=w.height_mm, hell=w.hell,
                  gekrault=w.gekrault, klaps=w.klaps, gehoben=w.gehoben, ton=w.ton,
                  yaw=w.yaw, free_center=w.free.center if w.free is not None and w.free.valid else None,
                  path_blocked=w.path_blocked, heard=heard, stimmen=w.stimmen, befehl=w.befehl,
                  anker=w.anker and w.pose is not None and w.goal is not None,
                  karte=w.pose is not None and w.pose_ok,
                  heim_m=math.hypot(w.goal[0] - w.pose[0], w.goal[1] - w.pose[1])
                  if w.pose is not None and w.goal is not None else None,
                  nav_extern=self._pfad_faehrt(w), nav_stuck=self._nav_stucks >= 2, stunde=w.stunde, uhr=w.uhr,
                  **self._nav(w))
        act = b.update(s)
        heim = self._heim(w)
        if heim is None:
            fc = self._folgen(w)
            if fc is not None:                           # Folgen: Befehl, Höhe und Ziel ganz von follow
                fc.status = "%s | %s" % (act.status, fc.status) if act.status else fc.status
                self._flags(b)
                return fc
        if heim is None and self._pfad_faehrt(w):
            # Geplanter Weg: wie home abfahren (Engstellen, Lücke, Anschub); Bahnprüfung der App bremst ohnehin
            self.f.v = self.pcfg.drive_v * b.innen.f_tempo()        # müde langsamer (Energie 1: drive_v)
            heim = self.f.drive(w, "Rufsuche" if b._ruf is not None else b.task, slow_end=True)
        self._flags(b)
        if heim is not None:
            return Command(heim.v, heim.w, heim.height_mm if act.height_mm is None else act.height_mm,
                           "%s | %s" % (act.status, heim.status), act.target_id)
        return Command(act.v, act.w, act.height_mm, act.status, act.target_id)

    def _flags(self, b: PetBrain) -> None:
        if b.want_set_down:
            b.want_set_down, self.want_set_down = False, True
        if b.want_stand_up:
            b.want_stand_up, self.want_stand_up = False, True
        if b.want_geste is not None:
            b.want_geste, self.want_geste = None, b.want_geste
        if b.want_idle:
            b.want_idle, self.want_idle = False, True
        if b.want_ruhe:
            b.want_ruhe, self.want_ruhe = None, b.want_ruhe
        self.augen_ziel = b.augen_ziel
        self.augen = b.augen_farbe
        self.augen_gross = b.augen_gross
        self.augen_akku = b.augen_akku

    def _heim(self, w: World) -> Command | None:
        """Heimfahrt des Gehirns (Aufgabe heim, Phase extern) mit behaviors.Home fahren: Planer, Vorpunkt, gerade
        Schlussfahrt, Messung am Startbild (App) und Korrektur der Kartenpose. Der Start ist der Kartenstart, den
        App beim Aufstehen in pet setzt (Nutzer 2026-11-22)."""
        b = self.brain
        if b.task != "heim" or b.phase != "extern" or w.pose is None or w.goal is None:
            self.home_drive = None
            return None
        if self.home_drive is None:
            self.home_drive = Home(self.cfg, self.rcfg, self.h, self.sbcfg)
            self.f.clear()
        hd = self.home_drive
        c = hd.step(w)
        if hd.done:
            b.heim_ende("am Start")
        elif hd.gave_up:
            b.heim_ende("kein Weg zum Start")
        return c

    def info(self) -> dict:
        fd = self.follow_drive
        return {**self.brain.info(), "folgen_suche": self._f_seek + (fd.n_seek if fd else 0),
                "folgen_wieder": self._f_found + (fd.n_found if fd else 0)}
