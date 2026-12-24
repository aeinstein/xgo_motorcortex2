"""YuNet nach pnnx für jede Bildgröße nutzbar machen (Aufruf in tools/export_face.sh, nur am PC).

pnnx schreibt die Umformung am Ende mit der Größe des Exportbilds fest. Dieses Skript schneidet sie ab (Permute,
Reshape, Sigmoid) und benennt die Ausgaben der letzten Faltungen: cls8..32, obj8..32, bbox8..32, kps8..32.
Den Rest rechnet xgonav/native/sehfast.cpp (ges_finden). Diese Lagen haben keine Gewichte, die .bin bleibt gültig.

    python tools/yunet_kopf.py yunet.ncnn.param ziel/model.ncnn.param
"""
import sys

NAMEN = [f"{a}{s}" for a in ("cls", "obj", "bbox", "kps") for s in (8, 16, 32)]     # Reihenfolge out0..out11


def kuerzen(text: str) -> str:
    kopf, _, *zeilen = text.strip().splitlines()
    lagen = [z.split() for z in zeilen]
    weg, neu = set(), {}
    for i, name in enumerate(NAMEN):
        blob = f"out{i}"
        z = next(q for q in lagen if q[2:4] == ["1", "1"] and q[5] == blob)
        while z[0] in ("Permute", "Reshape", "Sigmoid"):
            weg.add(z[1])
            blob = z[4]
            z = next(q for q in lagen if q[2:4] == ["1", "1"] and q[5] == blob)
        if not z[0].startswith("Convolution"):
            raise SystemExit(f"{name}: unerwartete Lage {z[0]}")
        neu[blob] = name
    rest = [z for z in lagen if z[1] not in weg]
    blobs = 0
    for z in rest:
        ein, aus = int(z[2]), int(z[3])
        z[4 + ein:4 + ein + aus] = [neu.get(b, b) for b in z[4 + ein:4 + ein + aus]]
        blobs += aus
    return "\n".join([kopf, f"{len(rest)} {blobs}", *(" ".join(z) for z in rest)]) + "\n"


if __name__ == "__main__":
    with open(sys.argv[1], encoding="ascii") as f:
        t = kuerzen(f.read())
    with open(sys.argv[2], "w", encoding="ascii", newline="\n") as f:
        f.write(t)
