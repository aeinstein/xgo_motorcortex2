"""Kernelmodul xgo-leds: Text -> Bytes (kernel_module/xgo-leds/leds-text.h) im Userspace, derselbe Code wie im Modul.
Nur unter Linux mit gcc (Rider, GPU-Rechner)."""
import ctypes
import os
import shutil
import subprocess
import sys

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

pytestmark = pytest.mark.skipif(not sys.platform.startswith("linux") or shutil.which("gcc") is None,
                                reason="braucht Linux und gcc")

# strim und kstrtou8 wie im Kernel (lib/string_helpers.c, lib/kstrtox.c): ganze Zeichenkette, höchstens ein \n am Ende
HUELLE = r"""
#define _DEFAULT_SOURCE
#include <ctype.h>
#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef uint8_t u8;
#include "constants.h"
static char *strim(char *s)
{ size_t n = strlen(s); while (n && isspace((unsigned char)s[n - 1])) s[--n] = 0; while (isspace((unsigned char)*s)) s++; return s; }
static int kstrtou8(const char *s, unsigned basis, u8 *out)
{ char *e; const char *z = *s == '+' ? s + 1 : s; unsigned long v;
  if (!isdigit((unsigned char)*z)) return -EINVAL;
  v = strtoul(z, &e, basis); if (*e == '\n') e++;
  if (*e) return -EINVAL;
  if (v > 255) return -ERANGE;
  *out = v; return 0; }
#include "leds-text.h"
int farbe(const char *s, unsigned n, u8 *o) { return leds_farbe(s, n, o); }
int effekt(const char *s, u8 *o) { char b[48]; snprintf(b, sizeof(b), "%s", s); return leds_effekt(b, o); }
"""


@pytest.fixture(scope="module")
def lib(tmp_path_factory):
    d = tmp_path_factory.mktemp("leds")
    (d / "h.c").write_text(HUELLE)
    subprocess.run(["gcc", "-O1", "-g", "-Wall", "-Wextra", "-Werror", "-Wno-sign-compare", "-shared", "-fPIC",
                    "-fsanitize=undefined", "-fno-sanitize-recover", "-I", ROOT, "-I",
                    os.path.join(ROOT, "kernel_module", "xgo-leds"), str(d / "h.c"), "-o", str(d / "h.so")], check=True)
    return ctypes.CDLL(str(d / "h.so"))


def farbe(lib, s):
    o = (ctypes.c_uint8 * 3)()
    return list(o) if lib.farbe(s.encode(), len(s), o) == 0 else None


def effekt(lib, s):
    o = (ctypes.c_uint8 * 7)()
    return list(o) if lib.effekt(s.encode(), o) == 0 else None


def test_farbe(lib):
    assert farbe(lib, "#ff8001") == [255, 128, 1]
    assert farbe(lib, "#FF8001\n") == [255, 128, 1]      # echo
    for falsch in ("", "#", "ff8001", "ff80011", "#ff800", "#ff800g", "#ff 001", "#ff800122"):
        assert farbe(lib, falsch) is None, falsch


def test_effekt(lib):
    assert effekt(lib, "1 1 2 255 60 3 0") == [1, 1, 2, 255, 60, 3, 0]     # so schreibt Robot.led_effekt
    assert effekt(lib, "  4  0x10\t0 0 1 0 15\n") == [4, 16, 0, 0, 1, 0, 15]
    for falsch in ("", "\n", "1 2 3 4 5 6", "1 2 3 4 5 6 7 8", "1 2 3 256 5 6 7", "1 -2 3 4 5 6 7", "puls 1 2 3 4 5 6"):
        assert effekt(lib, falsch) is None, falsch
