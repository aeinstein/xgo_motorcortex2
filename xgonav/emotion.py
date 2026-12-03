"""Emotionen automatisch aufs Display: Person erkannt, keine Person, Akku niedrig.
Dazu Geräusche über den Lautsprecher (aplay): freudig, wenn eine Person auftaucht,
traurig, wenn sie lost_s lang verschwunden ist (unabhängig vom Display).

Abgespielt wird nur über den Augengenerator im Display-Daemon (xgonav/augen.py: eine Zeile "ausdruck NAME"); ohne
ihn bleibt das Display leer (keine vorgerenderten Bilder mehr, Nutzer 2026-11-28). Der neueste Spieler gewinnt (auch
aus der Weboberfläche über tools/emotion.sh), der Daemon trägt sich dafür in $FIFO.owner ein.
Hochfahren (aufwachen) spielt rc.local, Herunterfahren (sleep) web/api.php.
"""
from __future__ import annotations

import glob
import logging
import os
import random
import shutil
import subprocess
import threading
import time
from typing import Callable

from . import babbel
from .config import EmotionCfg

log = logging.getLogger(__name__)

def active(fifo: str, max_age_s: float = 10.0) -> bool:
    """Spielt gerade irgendein Player (auch aus dem Web)? Eine verwaiste Besitzer-Datei
    (Player per SIGKILL beendet) zählt nach max_age_s nicht mehr."""
    try:
        st = os.stat(fifo + ".owner")
    except OSError:
        return False
    return st.st_size > 0 and time.time() - st.st_mtime < max_age_s


class EmotionTrigger:
    """Entscheidet, wann welche Emotion kommt (ohne Prozesse, testbar).

    - surprised: Person erscheint, nachdem gap_s lang keine zu sehen war
    - doubt:     Modus follow und seit lost_s keine Person (einmal je Verlust)
    - embarrassed: anderer Modus und seit lost_s keine Person (einmal je Verlust)
    - shy:       Akku <= battery_low %, danach alle battery_repeat_s erneut
    Läuft schon eine Emotion, wird gewartet (Bedingung bleibt gemerkt) statt unterbrochen.

    Geräusche bei Sturz, in allen Modi und auch bei gestoppter Bildverarbeitung:
    - schrei:      Firmware-Zustand 1 (balanciert) -> 0 (Kipp-/Sturzfehler, docs/LED.md)
    - aufrappeln:  danach wieder balanciert (1), wer auch immer das Aufstehen ausgelöst hat
    pet setzt sich selbst per 254 ab (nie 0) und spielt aufrappeln nach der Ohnmacht selbst.
    """

    def __init__(self, cfg: EmotionCfg, play: Callable[[str], None], busy: Callable[[], bool],
                 sound: Callable[[str], None] | None = None):
        self.cfg, self._play, self._busy, self._sound = cfg, play, busy, sound
        self._present = False                        # für die Geräusche: Person gilt als da
        self._last_person: float | None = None
        self._surprise_armed = True
        self._doubt_armed = True
        self._next_shy = 0.0
        self._mode = None
        self._fw_mode: int | None = None
        self._fallen = False                         # seit dem letzten Sturz nicht wieder balanciert

    def _fall_tick(self, fw_mode: int | None) -> None:
        if fw_mode is None:
            return
        if self._fw_mode == 1 and fw_mode == 0:
            self._fallen = True
            if self._sound is not None:
                self._sound("schrei")
        elif self._fallen and fw_mode == 1:
            self._fallen = False
            if self._sound is not None:
                self._sound("aufrappeln")
        self._fw_mode = fw_mode

    def update(self, now: float, mode: str, person: bool | None, battery: int | None,
               fw_mode: int | None = None) -> str | None:
        """person=None: unbekannt (Bildverarbeitung gestoppt) – dann nur Akku und Sturz."""
        c = self.cfg
        self._fall_tick(fw_mode)
        if mode != self._mode:                       # neuer Modus: Verlust neu bewerten
            self._mode = mode
            self._doubt_armed = True
            if not person:
                self._last_person = now              # lost_s ab Moduswechsel zählen
        want = None
        if person is not None and self._sound is not None:
            # Geräusche: "gefunden" beim Auftauchen, "verloren" nach lost_s ohne Person.
            # Unabhängig vom Display (dort kann gerade etwas laufen) und vom Modus.
            if person and not self._present:
                self._present = True
                self._sound("gefunden")
            elif not person and self._present and self._last_person is not None                     and now - self._last_person >= c.lost_s:
                self._present = False
                self._sound("verloren")
        if person is not None:
            if person:
                if self._last_person is None or now - self._last_person >= c.gap_s:
                    self._surprise_armed = True
                self._last_person = now
                self._doubt_armed = True
                if self._surprise_armed:
                    want = "surprised"
            else:
                gone = now - self._last_person if self._last_person is not None else float("inf")
                if gone >= c.gap_s:
                    self._surprise_armed = True
                if self._doubt_armed and gone >= c.lost_s:
                    want = "doubt" if mode == "follow" else "embarrassed"
        if battery is not None and 0 < battery <= c.battery_low and now >= self._next_shy:
            want = "shy"                             # Akku hat Vorrang
        if want is None or self._busy():
            return None
        if want == "surprised":
            self._surprise_armed = False
        elif want in ("doubt", "embarrassed"):
            self._doubt_armed = False
        else:
            self._next_shy = now + c.battery_repeat_s
        self._play(want)
        return want


class Dudler:
    """Wann das „Dum-di-dum“ kommt: active (kartiert/sucht) -> nach start_s, dann alle every_s ±30 %."""

    def __init__(self, start_s: float, every_s: float, rng: random.Random | None = None):
        self.start_s, self.every_s = start_s, every_s
        self._rng = rng or random.Random()
        self._next: float | None = None

    def update(self, now: float, active: bool) -> bool:
        if not active:
            self._next = None
            return False
        if self._next is None:
            self._next = now + self.start_s
            return False
        if now < self._next:
            return False
        self._next = now + self.every_s * self._rng.uniform(0.7, 1.3)
        return True


AUGEN_EREIGNISSE = ("symbol", "traeg", "sprich", "blinzeln")   # Zeilen des Augengenerators (augen_leben.c)


class Emotions:
    """Emotionen über den Augengenerator, Geräusche über aplay; Emotionen aus ohne Generator (z. B. am PC)."""

    def __init__(self, cfg: EmotionCfg, fifo: str, augen=None):
        self.cfg, self.fifo = cfg, fifo                # fifo: nur für $FIFO.owner (läuft gerade ein Ausdruck?)
        self.augen = augen                           # augen.Augen (Generator im Display-Daemon) oder None
        self.enabled = bool(cfg.enabled and fifo and augen is not None)
        self._snd_proc: subprocess.Popen | None = None
        self._aplay = shutil.which("aplay")
        self.stimme_datei = None                     # NN -> Pfad (stimme.Stimmen.datei), von __main__ gesetzt
        self.farbe: str | None = None                # Augenfarbe (pet, erkannte Person), None = Türkis
        # Babbelsprache: (Stimmung, Kontur, Dauer s) der nächsten Äußerung, von App aus PetBrain.babbel gesetzt
        self.babbel_param: tuple | None = None
        self._babbel_busy = False                    # Thread rechnet oder startet gerade aplay
        self._babbel_n = 0
        self.sounds = {"gefunden": os.path.join(cfg.sound_dir, cfg.sound_found),
                       "verloren": os.path.join(cfg.sound_dir, cfg.sound_lost)}
        self.sound_enabled = bool(cfg.sound and self._aplay
                                  and all(os.path.isfile(f) for f in self.sounds.values()))
        # Töne mit Varianten: pet_<Ereignis>_<n>.wav (tools/sounds.py), einmal beim Start gesucht;
        # schrei und aufrappeln heißen auch so, gelten aber in allen Modi
        self.pet_sounds: dict[str, list[str]] = {}
        for f in sorted(glob.glob(os.path.join(cfg.sound_dir, "pet_*.wav"))):
            self.pet_sounds.setdefault(os.path.basename(f).split("_")[1], []).append(f)
        self.trigger = EmotionTrigger(cfg, self.play, lambda: active(self.fifo),
                                      self.sound if self.sound_enabled else None)
        self.dudler = Dudler(cfg.dudeln_start_s, cfg.dudeln_s)
        if cfg.enabled and not self.enabled:
            log.info("Emotionen aus (kein Augengenerator, [emotion] augen_fifo)")
        if cfg.sound and not self.sound_enabled:
            log.info("Geräusche aus (aplay oder %s fehlt)", " / ".join(self.sounds.values()))

    def sound(self, event: str) -> None:
        """Geräusch im eigenen Prozess; ein noch laufendes wird abgebrochen. "stimme:NN" spielt eine gelernte
        Stimmprobe (stimme.Stimmen, Datei über self.stimme_datei)."""
        if event == "brabbeln" and self.cfg.babbel_datei and self._aplay:
            return self._babbeln()
        if event.startswith("stimme:"):
            f = self.stimme_datei(event[7:]) if self.stimme_datei is not None else None
            if not f or not os.path.isfile(f):
                return
        else:
            variants = self.pet_sounds.get(event)
            f = random.choice(variants) if variants else self.sounds.get(event)
        if not f:
            return
        if self._snd_proc is not None and self._snd_proc.poll() is None:
            self._snd_proc.terminate()
        log.info("Geräusch %s", event)
        cmd = [self._aplay, "-q"] + (["-D", self.cfg.sound_device] if self.cfg.sound_device else []) + [f]
        self._snd_proc = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                                          stderr=subprocess.DEVNULL)

    def _babbeln(self) -> None:
        """Babbelsprache: Äußerung im eigenen Thread erzeugen (babbel.synth), in die RAM-Datei schreiben, abspielen;
        dazu der Silbentakt an die Augen (sprich). Läuft schon eine, entfällt die neue."""
        if self._babbel_busy:
            return
        self._babbel_busy = True
        st, kontur, dauer = self.babbel_param or ("neutral", (), 0.0)
        self._babbel_n += 1
        threading.Thread(target=self._babbel_lauf, args=(st, kontur, dauer, random.getrandbits(31)),
                         name="babbel", daemon=True).start()

    def _babbel_lauf(self, st: str, kontur, dauer: float, seed: int) -> None:
        try:
            y, silben_hz = babbel.synth(st, kontur, dauer, seed)
            babbel.schreibe(self.cfg.babbel_datei, y, self.cfg.babbel_gain)
            if self._snd_proc is not None and self._snd_proc.poll() is None:
                self._snd_proc.terminate()
            log.info("Geräusch brabbeln (%s%s, %.1f s)", st, ", Echo" if kontur else "", len(y) / babbel.RATE)
            cmd = ([self._aplay, "-q"] + (["-D", self.cfg.sound_device] if self.cfg.sound_device else [])
                   + [self.cfg.babbel_datei])
            self._snd_proc = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                                              stderr=subprocess.DEVNULL)
            if self.enabled:
                self.augen.zeile("sprich", "%.1f %.1f" % (len(y) / babbel.RATE, silben_hz))
        except Exception as e:                        # Ton darf nie etwas anderes stören
            log.warning("Babbeln: %s", e)
        finally:
            self._babbel_busy = False

    def klingt(self) -> bool:
        """Spielt gerade ein eigener Ton? (Die Schallortung hört dann weg.)"""
        return self._babbel_busy or (self._snd_proc is not None and self._snd_proc.poll() is None)

    def play(self, name: str) -> None:
        if not self.enabled:
            return
        if self.augen.ausdruck(name, self.farbe):
            log.info("Emotion %s", name)
        else:
            log.debug("Emotion %s: Augengenerator nicht erreichbar", name)

    def express(self, kind: str, name: str, urgent: bool = False) -> None:
        """Ereignis aus dem Modus pet. Dringendes unterbricht (der neueste Player gewinnt), alles andere
        entfällt, solange noch etwas läuft."""
        if kind == "emotion":
            if urgent or not active(self.fifo):
                self.play(name)
        elif kind in AUGEN_EREIGNISSE:                # Symbol, Trägheit, Silbentakt: eine Zeile an den Generator
            if self.enabled:
                self.augen.zeile(kind, name)
        elif self.sound_enabled and (urgent or not self.klingt()):
            self.sound(name)

    def update(self, now: float, mode: str, person: bool | None, battery: int | None,
               fw_mode: int | None = None, sucht: bool = False) -> None:
        """sucht: pet sucht oder streift gerade (Kartier-Modi stehen in dudeln_modes)."""
        if self.enabled or self.sound_enabled:
            self.trigger.update(now, mode, person, battery, fw_mode)
        if (self.sound_enabled and self.cfg.dudeln and "dudeln" in self.pet_sounds
                and self.dudler.update(now, sucht or mode in self.cfg.dudeln_modes)):
            if not self.klingt():
                self.express("symbol", "note 2.5")
            self.express("sound", "dudeln")         # nicht dringend: entfällt, wenn gerade etwas klingt
