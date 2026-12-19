#!/usr/bin/env python3
# Copyright (C) 2026 Daniel Haugen
# SPDX-License-Identifier: GPL-3.0-only
#
# Generates the SmoothLife palette ROM (4 palettes x 64 levels,
# Cr:Y:Cb 5:6:5, one BRAM) as a VHDL constant body. Paste the output into
# C_PALETTE in smoothlife.vhd. Address = palette (2 bits) & level >> 2.
# The colours are the same RGB ramps as v2, converted to BT.601 full-range
# Y / Cb / Cr (the yuv444_30b core). Chroma is stored as round(c * 32),
# 0..31, and widened in the VHD as c & "00000", so 16 is exactly neutral (512).
#   0 Mono     : grey ramp (not read: Mono is computed in logic)
#   1 Spectrum : rainbow hsv(HUE + u * SWEEP, SAT, min(1, u * RAMP)):
#                red -> yellow -> green -> cyan -> blue -> magenta
#   2 Neon     : black, then four hues held in bands with short blends
#                between them: indigo -> magenta -> amber -> teal -> white
#                (1.2.0; was Fire: black -> red -> orange -> yellow -> white)
#   3 Prism    : as Neon with other hues: blue -> cyan -> lime -> pink -> white
#                (1.2.0; was Ice: black -> deep blue -> blue -> cyan -> white)

import math

N = 64
HUE = 0        # start hue, degrees (0 = red)
SWEEP = 300    # hue range across the levels; < 360 so the top doesn't wrap to red
SAT = 1.0      # saturation
RAMP = 3.0     # brightness reaches full at level 1 / RAMP

INDIGO, MAGENTA, AMBER, TEAL = (0.30, 0.0, 0.70), (1.0, 0.05, 0.55), (1.0, 0.65, 0.0), (0.0, 0.85, 0.65)
NEON = [(0.0, (0, 0, 0)), (0.10, INDIGO), (0.24, INDIGO), (0.34, MAGENTA), (0.46, MAGENTA),
        (0.56, AMBER), (0.68, AMBER), (0.78, TEAL), (0.90, TEAL), (1.0, (1, 1, 1))]
BLUE, CYAN, LIME, PINK = (0.05, 0.25, 1.0), (0.0, 0.85, 1.0), (0.55, 1.0, 0.0), (1.0, 0.30, 0.70)
PRISM = [(0.0, (0, 0, 0)), (0.10, BLUE), (0.24, BLUE), (0.34, CYAN), (0.46, CYAN),
         (0.56, LIME), (0.68, LIME), (0.78, PINK), (0.90, PINK), (1.0, (1, 1, 1))]


def hsv(h, s, v):
    h = (h % 360) / 60
    i = math.floor(h)
    f = h - i
    p, q, t = v * (1 - s), v * (1 - s * f), v * (1 - s * (1 - f))
    return [(v, t, p), (q, v, p), (p, v, t), (p, q, v), (t, p, v), (v, p, q)][i % 6]


def ramp(stops, u):
    for (u0, c0), (u1, c1) in zip(stops, stops[1:]):
        if u <= u1:
            f = (u - u0) / (u1 - u0)
            return tuple(a + (b - a) * f for a, b in zip(c0, c1))
    return stops[-1][1]


def word(r, g, b):
    r, g, b = (min(1.0, max(0.0, c)) for c in (r, g, b))
    y = 0.299 * r + 0.587 * g + 0.114 * b
    cb = 0.5 + (b - y) * 0.564
    cr = 0.5 + (r - y) * 0.713
    q = lambda c: min(31, max(0, round(c * 32)))
    return (q(cr) << 11) | (round(y * 63) << 5) | q(cb)


entries = []
for pal in range(4):
    for i in range(N):
        u = i / (N - 1)
        if pal == 0:
            c = (u, u, u)
        elif pal == 1:
            c = hsv(HUE + u * SWEEP, SAT, min(1.0, u * RAMP))
        elif pal == 2:
            c = ramp(NEON, u)
        else:
            c = ramp(PRISM, u)
        entries.append(word(*c))

lines = []
for k in range(0, len(entries), 8):
    lines.append("        " + ", ".join(f'x"{w:04X}"' for w in entries[k:k + 8]))
print(",\n".join(lines))
