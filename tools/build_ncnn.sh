#!/bin/bash
# ncnn statisch bauen, für libxgoseh.so (xgonav/native/sehfast.cpp: Objekt- und Gesichtserkennung).
#
#   ./tools/build_ncnn.sh [ZIEL]        # Standard /opt/ncnn; danach: make -C xgonav/native seh
#
# Einmal je Gerät nötig (cmake, g++, git). Steht die Version schon in ZIEL, passiert nichts. Fassung wie das bis
# 2026-12-24 genutzte Python-Paket ncnn: gleiche Boxen, gleiche Gesichtsmerkmale.
set -euo pipefail
FASSUNG=20261020
ZIEL=${1:-/opt/ncnn}
[ "$(cat "$ZIEL/fassung" 2>/dev/null)" = "$FASSUNG" ] && { echo "ncnn $FASSUNG steht schon in $ZIEL"; exit 0; }
ARBEIT=$(mktemp -d /var/tmp/ncnn-bau.XXXXXX)
trap 'rm -rf "$ARBEIT"' EXIT
git clone -q -c advice.detachedHead=false --depth 1 -b "$FASSUNG" https://github.com/Tencent/ncnn "$ARBEIT/src"
cmake -S "$ARBEIT/src" -B "$ARBEIT/bau" -DCMAKE_BUILD_TYPE=Release -DCMAKE_POSITION_INDEPENDENT_CODE=ON \
    -DCMAKE_INSTALL_PREFIX="$ZIEL" -DCMAKE_INSTALL_LIBDIR=lib -DNCNN_VULKAN=OFF -DNCNN_BUILD_TOOLS=OFF \
    -DNCNN_BUILD_EXAMPLES=OFF -DNCNN_BUILD_TESTS=OFF -DNCNN_BUILD_BENCHMARK=OFF \
    -DNCNN_ARM82=OFF -DNCNN_ARM82DOT=OFF -DNCNN_ARM82FP16FML=OFF -DNCNN_ARM84BF16=OFF -DNCNN_ARM84I8MM=OFF \
    -DNCNN_ARM86SVE=OFF -DNCNN_ARM86SVE2=OFF -DNCNN_ARM86SVEBF16=OFF -DNCNN_ARM86SVEI8MM=OFF -DNCNN_ARM86SVEF32MM=OFF
# 3 Prozesse: bei 2 GB RAM (CM4) ist mehr zu knapp
nice cmake --build "$ARBEIT/bau" --target install -j "${JOBS:-3}"
echo "$FASSUNG" > "$ZIEL/fassung"
echo "fertig: $ZIEL"
