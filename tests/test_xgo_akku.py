"""Kernelmodul xgo-akku: Antwort des ESP32 -> Text, Grenze, Abschalten (kernel_module/xgo-akku/akku-text.h) im
Userspace, derselbe Code wie im Modul. Nur unter Linux mit gcc (Rider, GPU-Rechner)."""
import ctypes
import os
import shutil
import subprocess
import sys

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

pytestmark = pytest.mark.skipif(not sys.platform.startswith("linux") or shutil.which("gcc") is None,
                                reason="braucht Linux und gcc")

# strim, kstrtou8 und scnprintf wie im Kernel (lib/string_helpers.c, lib/kstrtox.c, lib/vsprintf.c)
HUELLE = r"""
#define _DEFAULT_SOURCE
#include <ctype.h>
#include <errno.h>
#include <stdarg.h>
#include <stdbool.h>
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
static int scnprintf(char *buf, size_t platz, const char *f, ...)
{ va_list a; int n; va_start(a, f); n = vsnprintf(buf, platz, f, a); va_end(a);
  return n < (int)platz ? n : (int)platz - 1; }
#include "akku-text.h"
int text(const u8 *b, char *o, unsigned n) { return akku_text(b, o, n); }
int grenze(const char *s, u8 *o) { char b[10]; snprintf(b, sizeof(b), "%s", s); return akku_grenze(b, o); }
int leer(u8 p, u8 g, int an) { return akku_leer(p, g, an); }
"""


@pytest.fixture(scope="module")
def lib(tmp_path_factory):
    d = tmp_path_factory.mktemp("akku")
    (d / "h.c").write_text(HUELLE)
    subprocess.run(["gcc", "-O1", "-g", "-Wall", "-Wextra", "-Werror", "-shared", "-fPIC", "-fsanitize=undefined",
                    "-fno-sanitize-recover", "-I", ROOT, "-I", os.path.join(ROOT, "kernel_module", "xgo-akku"),
                    str(d / "h.c"), "-o", str(d / "h.so")], check=True)
    return ctypes.CDLL(str(d / "h.so"))


def text(lib, b):
    o = ctypes.create_string_buffer(32)         # so groß wie in akku_read
    n = lib.text(bytes(b), o, 32)
    assert n == len(o.value)
    return o.value.decode()


def test_akku_text(lib):
    # Format, das Robot._poll_akku liest: mV adc_roh prozent gültig, u16 little endian
    assert text(lib, [0xF4, 0x1C, 0x86, 0x0B, 63, 1]) == "7412 2950 63 1\n"
    assert text(lib, [0, 0, 0, 0, 0, 0xFE]) == "0 0 0 0\n"          # nur Bit 0 heißt gültig
    assert text(lib, [255] * 6) == "65535 65535 255 1\n"            # längster Text passt ungekürzt


def test_grenze(lib):
    o = ctypes.c_uint8(77)
    for s, soll in (("8", 8), ("0\n", 0), (" 100 \n", 100)):
        assert lib.grenze(s.encode(), ctypes.byref(o)) == 0 and o.value == soll, s
    o.value = 77
    for s in ("", "\n", "101", "256", "-1", "acht", "8 9", "0x8"):
        assert lib.grenze(s.encode(), ctypes.byref(o)) != 0 and o.value == 77, s


def test_leer(lib):
    assert lib.leer(7, 8, 1) and lib.leer(0, 1, 1)
    assert not lib.leer(8, 8, 1)                # genau auf der Grenze noch nicht
    assert not lib.leer(0, 0, 1)                # Grenze 0: nie
    assert not lib.leer(1, 8, 0)                # shutdown_on_low_batt 0
