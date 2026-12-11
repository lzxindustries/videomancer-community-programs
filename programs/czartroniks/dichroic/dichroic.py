#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
DICHROIC v0.1.0 (Acetate) - build hook.  Writes dichroic_pkg.vhd next to this file (pure python, run by the builder
with the system python3).  The integer model (.acetate_work/rb_dichroic/imodel.py) imports this file for the same
tables, so the model and the RTL read one set of numbers.

Tables
  SLAB  256 x 32   per slat test, by the folded angle a = idx (pi/2) / 256 of a vane about its long axis:
                   [31:21] B = 0.59 cos a + 0.04 sin a (Q.11: the slab's half-height in vane pitches, the blade
                   1.18 pitches wide and 0.08 thick), [20:16] slope B(a) - B(a + 1) (Q.13), [15:9] h = 0.04 sin a
                   (Q.11: half the glass edge's projected width), [8:0] -log2 cos a x 256 (clamped 511): the
                   log-cos index of the coating table
  DLC   32 x 5     the log-cos index's slope per slab entry x 4, by idx / 8 (the fine index lerps with it)
  KNOT  512 x 24   the coatings' film tables as 64 knots (8 entries apart): address coat x 128 + light x 64 + k;
                   three 8-bit channels R [23:16] G [15:8] B [7:0].  Transmit = density x 330 (the film on the
                   light table), Reflect = reflected light x 207.8 (the glass on black).  Entry i of the 512-entry
                   table is the coating seen at cos(incidence) = 2^(-i / 256).
  EXP   512 x 10   10^(-i / 165) x 1023: the film stack's transmittance (Light: 1 - this)
  LCB   64 x 7     the eye's slant along a slat: -log2 (DV / sqrt(DV^2 + r^2)) x 256, r = (i + 0.5) x 32 / 1.6468
                   virtual px (the CORDIC's radius units), DV = 1400
  SEQ   512 x 16   the sequencer's ROM: quarter sine (0 .. 255, Q15), knob curves (33 knots each, lerp),
                   vane counts, 65536 / n, the edge-steepness clamp
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))

# ------------------------------------------------------------------ the spectral coatings (the concept's model)
LAM = [380.0 + 350.0 * i / 140 for i in range(141)]


def _g(x, mu, s1, s2):
    s = s1 if x < mu else s2
    return math.exp(-0.5 * ((x - mu) / s) ** 2)


def _cmf(lam):
    x = 1.056 * _g(lam, 599.8, 37.9, 31.0) + 0.362 * _g(lam, 442.0, 16.0, 26.7) - 0.065 * _g(lam, 501.1, 20.4, 26.2)
    y = 0.821 * _g(lam, 568.8, 46.9, 40.5) + 0.286 * _g(lam, 530.9, 16.3, 31.1)
    z = 1.217 * _g(lam, 437.0, 11.8, 36.0) + 0.681 * _g(lam, 459.0, 26.0, 13.8)
    return (x, y, z)


M_XYZ_RGB = ((3.2406, -1.5372, -0.4986), (-0.9689, 1.8758, 0.0415), (0.0557, -0.2040, 1.0570))
CM = [_cmf(l) for l in LAM]


def _xyz_rgb(xyz):
    return [sum(M_XYZ_RGB[r][c] * xyz[c] for c in range(3)) for r in range(3)]


WHITE = _xyz_rgb([sum(c[k] for c in CM) for k in range(3)])


def spec_rgb(T):
    xyz = [sum(T[i] * CM[i][k] for i in range(len(LAM))) for k in range(3)]
    rgb = _xyz_rgb(xyz)
    return [rgb[k] / WHITE[k] for k in range(3)]


def band(lam, c, fw, edge=14.0):
    z = (abs(lam - c) - fw / 2.0) / (edge / 4.4)
    if z > 60:
        return 0.0
    return 1.0 / (1.0 + math.exp(z))


# kind, centre at face-on (nm), full width (nm), effective index.  K4 order: Magenta / Green, Cyan / Red,
# Gold / Blue, Rainbow (the narrow band runs through the spectrum as the glass tilts)
COATINGS = [("notch", 545.0, 150.0, 1.30), ("notch", 640.0, 140.0, 1.25), ("pass", 590.0, 120.0, 1.25),
            ("pass", 680.0, 95.0, 1.20)]


def coat_at(ci, cosinc):
    """(transmitted, reflected) display RGB of coating ci at cos(incidence) = cosinc."""
    kind, lam0, fw, n = COATINGS[ci]
    th = math.acos(max(0.0, min(1.0, cosinc)))
    lamc = lam0 * math.sqrt(max(0.0, 1.0 - (math.sin(th) / n) ** 2))
    F = 0.04 + 0.96 * (1.0 - math.cos(th)) ** 5
    T = []
    for l in LAM:
        b = band(l, lamc, fw)
        t = (1.0 - 0.96 * b) if kind == "notch" else (0.07 + 0.92 * b)
        T.append(t * (1.0 - F))
    tr = [min(1.0, max(0.0, v)) for v in spec_rgb(T)]
    rf = [min(1.0, max(0.0, v)) for v in spec_rgb([1.0 - t for t in T])]
    td = [max(0.02, v) ** (1 / 2.2) for v in tr]
    rd = [v ** (1 / 2.2) for v in rf]
    return td, rd


def knots():
    """512 words: coat x 128 + light x 64 + k, k = 0 .. 63 at table entry 8 k (the last segment runs flat)."""
    out = []
    for ci in range(4):
        tr_l, rf_l = [], []
        for k in range(64):
            c = 2.0 ** (-(8 * k) / 256.0)
            td, rd = coat_at(ci, c)
            tr_l.append([min(255, round(-math.log10(v) * 330)) for v in td])
            rf_l.append([min(255, round(v * 207.8)) for v in rd])
        for tab in (tr_l, rf_l):
            for r, g, b in tab:
                out.append((r << 16) | (g << 8) | b)
    return out


# ------------------------------------------------------------------ the slab
def slab():
    def B(a):
        return 0.59 * math.cos(a) + 0.04 * math.sin(a)
    out = []
    for i in range(256):
        a = i / 256 * math.pi / 2
        a1 = (i + 1) / 256 * math.pi / 2
        b = round(B(a) * 2048)
        d = max(0, min(31, round((B(a) - B(a1)) * 8192)))
        h = round(0.04 * math.sin(a) * 2048)
        out.append((b << 21) | (d << 16) | (h << 9) | lcx(i))
    return out


def lcx(i):
    return min(511, round(-math.log2(math.cos(i / 256 * math.pi / 2)) * 256))


def dlc():
    return [min(31, round(sum(lcx(i + 1) - lcx(i) for i in range(8 * j, 8 * j + 8)) / 2)) for j in range(32)]


def expt():
    return [min(1023, round(1023 * 10 ** (-i / 165))) for i in range(512)]


def lcb():
    out = []
    for i in range(64):
        r = (i + 0.5) * 32 / 1.6468
        cb = 1400 / math.sqrt(1400 ** 2 + r * r)
        out.append(min(127, round(-math.log2(cb) * 256)))
    return out


# ------------------------------------------------------------------ the sequencer ROM
SEQ_SIN, SEQ_C13, SEQ_C15, SEQ_C16, SEQ_N, SEQ_RN, SEQ_SMX = 0, 256, 289, 322, 355, 419, 451


def nfan(k):
    n = int(round(10.0 * 5.0 ** k))
    return n + n % 2


def nlouver(k):
    return 2 * max(3, int(round(3.5 * 6.0 ** k)))


def seqrom():
    r = [0] * 512
    for i in range(256):
        r[SEQ_SIN + i] = min(32767, round(math.sin((i + 0.5) / 256 * math.pi / 2) * 32768))
    for j in range(33):
        x = j / 32
        r[SEQ_C13 + j] = round(x ** 1.3 * 32767)     # K1 Angle
        r[SEQ_C15 + j] = round(x ** 1.5 * 32767)     # K2 Waves
        r[SEQ_C16 + j] = round(x ** 1.6 * 32767)     # K5 speed, P12 twist
    for j in range(64):
        k = (j + 0.5) / 64
        r[SEQ_N + j] = (nlouver(k) << 8) | nfan(k)    # K3: Louver slats (hi), Fan vanes (lo)
    for j in range(32):
        n = 2 * j
        r[SEQ_RN + j] = min(65535, round(65536 / n)) if n else 65535
    # the edge-steepness clamp: S_max (virtual px) = 1 / (0.59 tau), tau = 2.4 pi P^1.6 / 1080 rad / px
    for j in range(33):
        p = j / 32
        tau = 2.4 * math.pi * p ** 1.6 / 1080
        r[SEQ_SMX + j] = 2047 if tau <= 0 else min(2047, round(1.0 / (0.59 * tau)))
    return r


# ------------------------------------------------------------------ timing classes (by the timing ID, registers_in(8))
# (xs Q.4 virtual px per px, x0 Q.4 the first pixel's virtual x, vs Q.8 virtual lines per line, ivpp Q8 px per
#  virtual px, kt16 = field period / (1/60 s) x 16).  Virtual frame 1920 x 1080 about the centre.
TIMING = {
    0: (32, -11504, 1138, 128, 16), 8: (32, -11504, 960, 128, 19), 4: (32, -11504, 576, 128, 16),
    12: (32, -11504, 480, 128, 19), 14: (24, -15348, 384, 171, 16), 6: (24, -15348, 384, 171, 16),
    5: (24, -15348, 384, 171, 19), 10: (16, -15352, 512, 256, 16), 2: (16, -15352, 512, 256, 16),
    1: (16, -15352, 512, 256, 19), 7: (16, -15352, 256, 256, 32), 13: (16, -15352, 256, 256, 32),
    11: (16, -15352, 256, 256, 38), 3: (16, -15352, 256, 256, 40), 9: (16, -15352, 256, 256, 40),
    15: (16, -15352, 256, 256, 32),
}
WIDTH = {32: 720, 24: 1280, 16: 1920}
SD_IDS = (0, 8, 4, 12)
RH2 = 387400          # the hub's radius (38.9 virtual px) squared, Q.8


def tconst(tid):
    """Every per-timing constant the sequencer and the pixel path use."""
    xs, x0, vs, ivpp, kt16 = TIMING[tid]
    W = WIDTH[xs]
    lines = (1080 * 256) // vs
    return dict(XS=xs, X0=x0, VS=vs, IVPP=ivpp, KT16=kt16, KT=kt16 * 19222, KX=xs * 2330, KC=(15627 * ivpp) >> 8,
                KP=1080 * ivpp, KQ=(vs * 15534) >> 16, WM1=W - 1, W=W, LY0=-540 * 256 + (vs >> 1),
                RL0=int(round(x0 * 26.35)), RXS=int(round(xs * 26.35)), X0SQ=x0 * x0, RD0=2 * xs * x0 + xs * xs,
                RDD=2 * xs * xs, SD=1 if tid in SD_IDS else 0, PTHR=(W * lines) >> 5, OX=3 * xs, OY=vs >> 3,
                OT=kt16 * 8, H=lines, HM1=lines - 1, KY=(vs * 2330) >> 4, KQX=int(round(xs * 65535 / 1920)),
                RLY0=int(round((-540 * 256 + (vs >> 1)) / 16 * 26.35)), RLYS=int(round(vs / 16 * 26.35)))


def vhdl_pkg():
    L = ["-- Generated by dichroic.py -- DO NOT EDIT.",
         "library ieee;", "use ieee.std_logic_1164.all;", "use ieee.numeric_std.all;", "",
         "package dichroic_pkg is"]

    def table(name, width, depth, vals):
        L.append("    type t_%s is array (0 to %d) of std_logic_vector(%d downto 0);" % (name.lower(), depth - 1, width - 1))
        L.append("    constant %s : t_%s := (" % (name, name.lower()))
        hexw = (width + 3) // 4
        items = []
        for v in vals:
            if width % 4 == 0:
                items.append('x"%0*X"' % (hexw, v))
            else:
                items.append('"' + format(v, '0%db' % width) + '"')
        per = 8 if width % 4 == 0 else 4
        for i in range(0, len(items), per):
            L.append("        " + ", ".join(items[i:i + per]) + ("," if i + per < len(items) else ""))
        L.append("    );")
    table("C_DC_SLAB", 32, 256, slab())
    table("C_DC_KNOT", 24, 512, knots())
    table("C_DC_EXP", 10, 512, expt())
    table("C_DC_LCB", 7, 64, lcb())
    table("C_DC_DLC", 5, 32, dlc())
    table("C_DC_SEQ", 16, 512, seqrom())
    L.append("    type t_dc_tint is array (0 to 15) of integer;")
    for k in ("KT", "KX", "KY", "KP", "KQ", "KQX", "WM1", "HM1", "IVPP", "RL0", "RXS", "RLY0", "RLYS", "SD", "PTHR",
              "OX", "OY", "OT"):
        L.append("    constant C_DC_T_%s : t_dc_tint := (%s);" % (k, ", ".join(str(tconst(t)[k]) for t in range(16))))
    L.append("    constant C_DC_SEQ_SIN : integer := %d;" % SEQ_SIN)
    L.append("    constant C_DC_SEQ_C13 : integer := %d;" % SEQ_C13)
    L.append("    constant C_DC_SEQ_C15 : integer := %d;" % SEQ_C15)
    L.append("    constant C_DC_SEQ_C16 : integer := %d;" % SEQ_C16)
    L.append("    constant C_DC_SEQ_N : integer := %d;" % SEQ_N)
    L.append("    constant C_DC_SEQ_RN : integer := %d;" % SEQ_RN)
    L.append("    constant C_DC_SEQ_SMX : integer := %d;" % SEQ_SMX)
    L.append("end package dichroic_pkg;")
    return "\n".join(L) + "\n"


def main():
    txt = vhdl_pkg()
    p = os.path.join(HERE, "dichroic_pkg.vhd")
    old = open(p).read() if os.path.exists(p) else None
    if old != txt:
        open(p, "w").write(txt)


if __name__ == "__main__":
    main()
