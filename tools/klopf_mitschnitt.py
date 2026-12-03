#!/usr/bin/env python3
"""Mitschnitt für die Klopfmessung (ARBEITSPLAN.md „pet: Klopfen …“): schreibt /proc/XGORider/koerper_log lückenlos mit.

Der Treiber hält die letzten 256 Proben des 33-Byte-Stroms (2,5 s bei 100 Hz). Das Werkzeug liest ihn einmal je
Sekunde und hängt nur neue Proben an (Zeitstempel t_ns, CLOCK_MONOTONIC). Marken trennen die Abschnitte der Aufnahme.

  python3 tools/klopf_mitschnitt.py aufnahme klopf.txt          # läuft bis Strg+C / SIGTERM
  python3 tools/klopf_mitschnitt.py marke klopf.txt "10 leichte Klapse, balancierend"

Zeilen: "seq t_ns klopf_n staerke heben flags spitze" (wie /proc, Einheiten in docs/driver.md),
Marken: "# t_ns Text". Kosten am Pi: ein Lesen von ~10 kB je Sekunde.
"""
from __future__ import annotations

import signal
import sys
import time

QUELLE = "/proc/XGORider/koerper_log"


def aufnahme(pfad: str, quelle: str = QUELLE, takt_s: float = 1.0, dauer_s: float = 0.0) -> int:
    """Hängt neue Proben an pfad an, bis SIGINT/SIGTERM oder dauer_s (0 = endlos). Rückgabe: Zahl der Proben."""
    lauf = [True]
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: lauf.__setitem__(0, False))
    letzte, n, luecken, t0 = 0, 0, 0, time.monotonic()
    with open(pfad, "a") as out:
        out.write("# %d Aufnahme beginnt\n" % time.monotonic_ns())
        while lauf[0] and (dauer_s <= 0 or time.monotonic() - t0 < dauer_s):
            with open(quelle) as f:
                zeilen = f.read().splitlines()
            neu = [z for z in zeilen if z and int(z.split()[1]) > letzte]
            if neu:
                if letzte and len(neu) == len(zeilen) and len(zeilen) >= 255:
                    luecken += 1                         # alles neu: dazwischen können Proben fehlen
                    out.write("# %d Lücke möglich\n" % int(neu[0].split()[1]))
                letzte = int(neu[-1].split()[1])
                out.write("\n".join(neu) + "\n")
                out.flush()
                n += len(neu)
            time.sleep(takt_s)
        out.write("# %d Aufnahme endet (%d Proben, %d mögliche Lücken)\n" % (time.monotonic_ns(), n, luecken))
    return n


def marke(pfad: str, text: str) -> None:
    with open(pfad, "a") as out:
        out.write("# %d %s\n" % (time.monotonic_ns(), text))


def main() -> None:
    if len(sys.argv) >= 3 and sys.argv[1] == "aufnahme":
        print("%d Proben nach %s" % (aufnahme(sys.argv[2]), sys.argv[2]))
    elif len(sys.argv) >= 4 and sys.argv[1] == "marke":
        marke(sys.argv[2], " ".join(sys.argv[3:]))
    else:
        sys.exit(__doc__)


if __name__ == "__main__":
    main()
