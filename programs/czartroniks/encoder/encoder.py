#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
ENCODER v0.1.0 - build hook.  Writes encoder_pkg.vhd next to this file (pure python: the builder runs it with the
system python3).  The integer model (.tenbit_work/rb_encoder/imodel.py) imports the same tables.

Package contents:
  C_EN_PAL   512 x 32   palettes {Y, U, V, 00}: palette (0 Platter, 1 Print) x 256 + ink (0..15, 15 = white /
                        the spot) x 16 + coverage (0..15): ground + coverage / 15 x (ink - ground)
  C_EN_F     512 x 16   per track (word 64 m + t, m = the K1 position, t = 0 .. 59): [15:14] width class (0.5 / 1 / 1.5),
                        [13:12] count source (own / base / base's next ladder step / base / 4), [11:0] the segment
                        count at K2 = 1 (Q11.1, snapped to the ladder 2^j +- 2^k)
  C_EN_A     512 x 8    per track: [7] rotation sign, [6:4] turns per 60 s, [3:0] code bits
  C_EN_K5    512 x 16   per K5 step: the beam scale and the hub hole offset, per unit of S
  C_EN_MAP   1024 x 16  per Mode: the radius in half units -> track, width class, half-unit (the track widths)
  C_EN_K     the Platter ground (black off the generated avid)
Colours are in the hardware convention (U register = Cr, V register = Cb).  Luma is pre-scaled 16/13 for the
shell's 13/16 output scale (capped at 940).
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))

CODES = ['Gray', 'Binary', 'Barcode', 'Vernier', 'Morse', 'Quadrature', 'Radar', 'Index']   # code types
ORDER = [2, 0, 1, 3, 4, 5, 6, 7]          # K1 position -> code type (Barcode first: the power-up Mode)
MODES = [CODES[c] for c in ORDER]
NTRK = 60                       # tracks 0 .. 59 (60 .. 63: no track)
R0 = 1101.0                     # the corner radius (virtual px)
SREF = 16.0                     # count laws: a track's reference radius is its centre at 16 tracks to the corner
CIRC = 2 * math.pi * R0 / SREF  # = N per unit of the centre coordinate per px of segment length

GROUND = (4, 6, 14)
WHITE = (255, 250, 240)
INKS = [(255, 38, 60), (255, 96, 0), (255, 160, 0), (255, 214, 0), (190, 240, 0), (60, 230, 60), (0, 230, 150),
        (0, 220, 220), (0, 180, 255), (20, 110, 255), (80, 60, 255), (150, 50, 255), (215, 40, 255), (255, 30, 190),
        (255, 40, 120)]
PAPER = (234, 228, 212)
PINK = (16, 16, 20)
SPOT = (232, 56, 16)
HSTART = [8, 2, 6, 7, 3, 12, 4, 13]
HSTEP = [1, 1, 4, 1, 6, 4, 3, 6]


def hsh8(a, b):
    """small integer hash (shift-adds for the carries), 0..255"""
    x = (a * 2654 + b * 4027 + 1351) & 0xFFFF
    x ^= x >> 7
    x = (x + (x << 3) + 0x5BD1) & 0xFFFF
    x ^= x >> 5
    return (x >> 4) & 255


def rgb_to_hw10f(rgb):
    r, g, b = [c / 255.0 for c in rgb]
    y = 0.299 * r + 0.587 * g + 0.114 * b
    cb, cr = (b - y) / 1.772, (r - y) / 1.402
    return (64 + y * 876, 512 + cr * 896, 512 + cb * 896)


def prescale(yuv):
    y, u, v = yuv
    y2 = 64 + (y - 64) * 16.0 / 13.0
    return (int(round(min(940, max(64, y2)))), int(round(u)), int(round(v)))


def word(yuv):
    y, u, v = yuv
    return (y << 22) | (u << 12) | (v << 2)


def wrgb(rgb):
    return word(prescale(rgb_to_hw10f(rgb)))


def palettes():
    out = []
    for p in (0, 1):
        g = rgb_to_hw10f(GROUND if p == 0 else PAPER)
        for ink in range(16):
            if p == 0:
                c = WHITE if ink == 15 else INKS[ink]
            else:
                c = SPOT if (ink == 15 or ink % 4 == 1) else PINK
            c = rgb_to_hw10f(c)
            for cov in range(16):
                f = cov / 15.0
                out.append(word(prescale(tuple(g[k] + f * (c[k] - g[k]) for k in range(3)))))
    return out


# ---------------------------------------------------------------- track descriptions
WCLS = (0.5, 1.0, 1.5)


def mode_tracks(m):
    """per track: (width class, law, arg, ink, code bits) for Mode m; and the four count gains (floats)"""
    rows = []
    gains = [0.0, 0.0, 0.0, 0.0]
    for t in range(NTRK):
        h = hsh8(t, 201 + m)
        h2 = hsh8(t, 57 + 3 * m)
        code = 0
        if m == 0:      # Gray: data tracks double every two tracks (odd tracks half a segment on); every 4th a clock
            if t % 4 == 3:
                w, law, arg, code = 0, 0, 0, 2
            else:
                w, law, arg, code = 1, 1, min(15, 1 + t // 2), (t & 1)
            if h2 % 5 == 0:
                code |= 8
            gains = [CIRC / 6.0, 0, 0, CIRC / 7.0]
        elif m == 1:    # Binary: double every track, capped at a 6-px grating
            w, law, arg = 1, 1, min(15, 1 + t)
            code = 8 if t % 5 == 0 else 0
            gains = [0, 0, 0, CIRC / 6.0]
        elif m == 2:    # Barcode: hashed widths, units 8 .. 26 px
            w = 0 if h < 80 else (1 if h < 190 else 2)
            law, arg, code = 0, h2 & 3, 8
            gains = [CIRC / 8.0, CIRC / 14.0, CIRC / 20.0, CIRC / 26.0]
        elif m == 3:    # Vernier: N, N + 1 tick tracks, then a coarse scale (N / 4)
            k = t % 3
            if k == 0:
                w, law, arg = 1, 0, 0
            elif k == 1:
                w, law, arg = 1, 2, 1
            else:
                w, law, arg, code = 0, 2, 2, 2
            code |= 8
            gains = [CIRC / 16.0, 0, 0, 0]
        elif m == 4:    # Morse: one dot or dash (or a letter gap) per 48-px cell
            w = 0 if h < 110 else 1
            law, arg, code = 0, 0, 8
            gains = [CIRC / 48.0, 0, 0, 0]
        elif m == 5:    # Quadrature: pairs of equal counts, a quarter period apart, slanted opposite ways
            w = 1
            if t & 1:
                law, arg, code = 2, 0, 1 | 4
            else:
                law, arg, code = 0, 0, 0
            gains = [CIRC / 35.0, 0, 0, 0]
        elif m == 6:    # Radar: 1 .. 4 sweeps
            w = 0 if h < 90 else (1 if h < 200 else 2)
            law, arg = 3, 1 + (h2 & 3)
            gains = [0, 0, 0, 0]
        else:           # Index: a few long segments, notched, hashed gaps
            w = 0 if h < 80 else (1 if h < 190 else 2)
            law, arg, code = 0, 0, 8
            gains = [CIRC / 150.0, 0, 0, 0]
        kb = t - (t % 3) if m == 3 else (t & ~1 if m == 5 else t)
        hk = hsh8(kb, 91 + 3 * m)
        rot = (1 + hk % 7) | (8 if hk & 128 else 0)          # turns per 60 s: +-1 .. +-7
        if m == 1:                                            # Binary: the rate halves track by track (a clock)
            rot = [7, 4, 2, 1][t] if t < 4 else 0
        rows.append((w, law, arg, rot, code))
    return rows, gains


def counts(m):
    """per track: the count at K2 = 1 (float), from the Mode's law"""
    rows, gains = mode_tracks(m)
    out = []
    cum = 0.0
    fb = 2.0
    for w, law, arg, rot, code in rows:
        wq = WCLS[w]
        cmid = cum + wq / 2
        cum += wq
        if law == 0:
            f = cmid * gains[arg & 3]
            fb = f
        elif law == 1:
            f = min(2.0 ** arg, cmid * gains[3])
            fb = f
        elif law == 2:
            f = fb / 4 if arg & 2 else fb + (1 if arg & 1 else 0)
        else:
            f = float(arg)
        out.append(min(max(f, 2.0), 4095.75))
    return out


LADM = [1.0, 1.125, 1.25, 1.5, 1.75]           # the count ladder's mantissas: N = 2^j +- 2^k


def ladder_values():
    v = set()
    for j in range(12):
        for m in LADM:
            x = int(round(m * 2 ** j))
            if abs(x - m * 2 ** j) < 1e-9:
                v.add(x)
    v.update([1, 2, 3, 5, 6, 7])
    return sorted(x for x in v if x <= 2048)


def ladder_snap(f):
    """the nearest ladder count (in log) to f"""
    vals = ladder_values()
    f = max(1.0, min(2048.0, f))
    return min(vals, key=lambda x: abs(math.log(x / f)))


def f_rom():
    """512 x 16: [15:14] width class (0.5 / 1 / 1.5), [13:12] count source (0: this word's count, 1: the base
    track's, 2: the base's next ladder step (Vernier N, N+), 3: the base's / 4), [11:0] the segment count at
    K2 = 1 (Q11.1, snapped to the ladder 2^j +- 2^k); words 60 .. 63 of each Mode unused"""
    out = []
    for k in range(8):
        m = ORDER[k]
        rows, _ = mode_tracks(m)
        cs = counts(m)
        for (w, law, arg, rot, code), f in zip(rows, cs):
            src = 0
            if law == 2:
                src = 3 if arg & 2 else (2 if arg & 1 else 1)
            out.append((w << 14) | (src << 12) | min(4095, int(round(ladder_snap(f) * 2))))
        out += [1 << 14] * 4
    return out


def a_rom():
    """512 x 8: [7] rotation sign, [6:4] turns per 60 s, [3:0] code bits"""
    out = []
    for k in range(8):
        rows, _ = mode_tracks(ORDER[k])
        for w, law, arg, rot, code in rows:
            out.append((rot << 4) | code)
        out += [0] * 4
    return out


def k5_hole(k5):
    """K5 (0 .. 1023) -> the hub hole as a fraction of R0: closed (0.02) .. open (0.48), square law"""
    u = k5 / 1023.0
    return 0.02 + 0.46 * u * u


def k5_rom():
    """512 x 16: word 2 i (K5 = 4 i + 2): 9.036 / (1 - h) in Q.11 (the input scale per unit of S); word 2 i + 1:
    h / (1 - h) in Q.16 (the hole offset per unit of S)"""
    out = []
    for i in range(256):
        h = k5_hole(4 * i + 2)
        out += [int(round(2 ** 14 / (1813.14 * (1 - h)) * 2 ** 11)), int(round(h / (1 - h) * 2 ** 16))]
    return out


def map_rom():
    """1024 x 16: word 128 m + q (m = the K1 position, q = the radius in half units of track width): [10] beyond the
    last track, [9:4] track, [3:2] width class (0.5 / 1 / 1.5), [1:0] which half-unit of the track"""
    out = []
    for k in range(8):
        rows, _ = mode_tracks(ORDER[k])
        q = 0
        words = []
        for t, (w, law, arg, rot, code) in enumerate(rows):
            for sub in range(w + 1):
                words.append((t << 4) | (w << 2) | sub)
        words = words[:128]
        words += [1 << 10] * (128 - len(words))
        out += words
    return out


def vhd_table(name, typ, depth, width, vals):
    lines = ["    type %s is array (0 to %d) of %s(%d downto 0);" % ("t_" + name.lower(), depth - 1, typ, width - 1),
             "    constant %s : %s := (" % (name, "t_" + name.lower())]
    items = ['x"%0*X"' % ((width + 3) // 4, v) for v in vals]
    for i in range(0, len(items), 16):
        lines.append("        " + ", ".join(items[i:i + 16]) + ("," if i + 16 < len(items) else ""))
    lines.append("    );")
    return "\n".join(lines)


def main():
    parts = ["-- Generated by encoder.py -- DO NOT EDIT.",
             "library ieee;", "use ieee.std_logic_1164.all;", "use ieee.numeric_std.all;", "",
             "package encoder_pkg is",
             vhd_table("C_EN_PAL", "std_logic_vector", 512, 32, palettes()),
             vhd_table("C_EN_F", "std_logic_vector", 512, 16, f_rom()),
             vhd_table("C_EN_A", "std_logic_vector", 512, 8, a_rom()),
             vhd_table("C_EN_K5", "std_logic_vector", 512, 16, k5_rom()),
             vhd_table("C_EN_MAP", "std_logic_vector", 1024, 16, map_rom()),
             '    constant C_EN_K : std_logic_vector(31 downto 0) := x"%08X";' % wrgb(GROUND),
             "end package encoder_pkg;", ""]
    with open(os.path.join(HERE, "encoder_pkg.vhd"), "w") as f:
        f.write("\n".join(parts))


if __name__ == "__main__":
    main()
