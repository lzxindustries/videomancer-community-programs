#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
SURVEY v0.1.0 (Patchbay) - build hook.  Writes survey_pkg.vhd next to this file (pure python: the builder runs it
with the system python3).  The integer model (.patchbay_work/rb_survey/imodel.py) imports this file and runs the
same microprogram through emulate(), so the per-field arithmetic has one source.

Package contents:
  C_SV_EROM  256 x 16   engine / terrain ROM (one port: the engine in the vblank zone, the terrain unit otherwise)
                        0 .. 16    a quarter sine (16 steps, Q15); 17 .. 24 FY by class; 25 .. 28 the maps'
                                   land shading gains (the engine reads it at its ADR in the vblank zone)
                        32 c + 32 + i, c = mode class 0 .. 6:  i 0..7 per-cell phase steps A, 8..15 per-line steps
                        B, 16..23 field-start offsets E (cell 0, line 0 against the virtual centre), 24..31 drift D
  C_SV_UC    512 x 16   the per-field microprogram (PROGRAM below)
  C_SV_RFI   256 x 32   the engine's register file at power-up
  C_SV_SIN   512 x 8    signed sine (amplitude 31), the terrain oscillators (6 x 6 products, x 16)
  C_SV_PAL   256 x 32   Y | U | V (10 bits each, hardware convention u = Cr, v = Cb): map * 64 + side * 32 + t,
                        side 0 = land tints (sea level .. peak), 1 = sea tints (shore .. deep)
  C_SV_WL    256 x 16   waterline table: depth d (bands, Q5) -> w = (d / 0.16)^(1/1.75) (Q5, bits 15 .. 7) | w' (Q3)
  C_SV_HA    2048 x 2   hachure strokes: (direction 3, weight 2, y 3, x 4) -> 1 bit (pairs of x)
  C_SV_OVC   256 x 16   overlay colours Y6 U5 V5: map * 8 + (contour, sea contour, coast, foam, graticule, hachure
                        ink, paper, ink), repeated 8 times (address bits 7 .. 5 are free: the ROM fills an EBR)
  per-mode tables (index = mode class): C_SV_SLW slews, C_SV_FX / FY, C_SV_AYS, graticule / border constants
The pixel path's tint table (side, band) -> tint and the hachure thresholds are rebuilt per field from KL / KS and
H1 .. H3; the hill shade a = (dx CX + dy CY) >> 8 is clamped to the map's range (ALU).
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))

# ---------------------------------------------------------------------------------------------------------
# colour
# ---------------------------------------------------------------------------------------------------------
LIFT = 1.07        # a little brighter for the output conditioning's 13/16 luma (as kikuchi / shadowbox)


def rgb_to_hw10(r, g, b, lift=LIFT):
    """rgb 0..1 -> (y10, u10 = Cr, v10 = Cb) BT.601, the hardware register convention."""
    y = min(1.0, (0.299 * r + 0.587 * g + 0.114 * b) * lift)
    cb = (b - (0.299 * r + 0.587 * g + 0.114 * b)) / 1.772
    cr = (r - (0.299 * r + 0.587 * g + 0.114 * b)) / 1.402
    clip = lambda v: max(0, min(1023, int(round(v))))
    return clip(64 + y * 876), clip(512 + cr * 896), clip(512 + cb * 896)


def pal_word(rgb):
    y, u, v = rgb_to_hw10(*rgb)
    return (y << 20) | (u << 10) | v


# the prototype's map styles (.ideas_work/src/survey.py STYLES), land stops over height above sea, sea stops over
# depth
MAPS = [
    dict(name="Atlas",
         land=[(0.00, (0.36, 0.58, 0.36)), (0.10, (0.50, 0.66, 0.38)), (0.24, (0.74, 0.76, 0.47)),
               (0.40, (0.82, 0.66, 0.42)), (0.56, (0.72, 0.49, 0.31)), (0.72, (0.58, 0.37, 0.27)),
               (0.86, (0.70, 0.64, 0.62)), (1.00, (0.97, 0.97, 0.99))],
         sea=[(0.00, (0.67, 0.86, 0.92)), (0.15, (0.50, 0.75, 0.89)), (0.40, (0.31, 0.56, 0.81)),
              (0.70, (0.17, 0.35, 0.66)), (1.00, (0.08, 0.17, 0.42))],
         cont=(0.33, 0.20, 0.11), scont=(0.12, 0.27, 0.52), coast=(0.08, 0.10, 0.16), foam=(0.97, 0.99, 1.0),
         grat=(0.17, 0.20, 0.30), paper=(0.95, 0.93, 0.86), ink=(0.06, 0.06, 0.08)),
    dict(name="Swiss",
         land=[(0.00, (0.72, 0.83, 0.64)), (0.22, (0.82, 0.87, 0.70)), (0.45, (0.90, 0.88, 0.76)),
               (0.68, (0.92, 0.89, 0.84)), (0.85, (0.95, 0.95, 0.96)), (1.00, (1.00, 1.00, 1.00))],
         sea=[(0.00, (0.66, 0.82, 0.92)), (1.00, (0.52, 0.71, 0.86))],
         cont=(0.50, 0.36, 0.22), scont=(0.20, 0.42, 0.66), coast=(0.16, 0.30, 0.50), foam=(0.88, 0.95, 1.0),
         grat=(0.17, 0.20, 0.30), paper=(0.97, 0.96, 0.92), ink=(0.06, 0.06, 0.08)),
    dict(name="Nautical",
         land=[(0.00, (0.96, 0.86, 0.58)), (1.00, (0.93, 0.80, 0.52))],
         sea=[(0.00, (0.55, 0.76, 0.92)), (0.18, (0.55, 0.76, 0.92)), (0.181, (0.76, 0.88, 0.96)),
              (0.42, (0.76, 0.88, 0.96)), (0.421, (0.985, 0.985, 0.975)), (1.00, (0.985, 0.985, 0.975))],
         cont=(0.55, 0.40, 0.22), scont=(0.20, 0.36, 0.62), coast=(0.06, 0.06, 0.08), foam=(0.20, 0.36, 0.62),
         grat=(0.17, 0.20, 0.30), paper=(0.98, 0.97, 0.93), ink=(0.06, 0.06, 0.08)),
    dict(name="Thermal",
         land=[(0.00, (0.24, 0.05, 0.50)), (0.18, (0.50, 0.04, 0.56)), (0.36, (0.80, 0.10, 0.38)),
               (0.54, (0.96, 0.36, 0.10)), (0.72, (0.99, 0.66, 0.12)), (0.88, (1.00, 0.90, 0.40)),
               (1.00, (1.00, 0.99, 0.88))],
         sea=[(0.00, (0.10, 0.06, 0.32)), (1.00, (0.02, 0.01, 0.06))],
         cont=(0.02, 0.01, 0.03), scont=(0.30, 0.50, 0.95), coast=(0.02, 0.01, 0.03), foam=(0.45, 0.80, 1.0),
         grat=(0.95, 0.95, 1.0), paper=(0.05, 0.04, 0.07), ink=(0.92, 0.92, 0.95)),
]
MAP_NAMES = [m["name"] for m in MAPS]


def interp_stops(stops, t):
    t = max(0.0, min(1.0, t))
    for (p0, c0), (p1, c1) in zip(stops, stops[1:]):
        if t <= p1:
            u = 0.0 if p1 == p0 else (t - p0) / (p1 - p0)
            return tuple(a + (b - a) * u for a, b in zip(c0, c1))
    return tuple(stops[-1][1])


def pal_rom():
    w = [0] * 256
    for m, M in enumerate(MAPS):
        for t in range(32):
            w[m * 64 + t] = pal_word(interp_stops(M["land"], (t + 0.5) / 32))
            w[m * 64 + 32 + t] = pal_word(interp_stops(M["sea"], (t + 0.5) / 32))
    return w


OV_KEYS = ["cont", "scont", "coast", "foam", "grat", "hach", "paper", "ink"]


def ovc_word(rgb):
    y, u, v = rgb_to_hw10(*rgb)
    y6 = max(4, min(58, int(round(y / 16.0))))
    u5 = max(0, min(31, int(round(u / 32.0))))
    v5 = max(0, min(31, int(round(v / 32.0))))
    return (y6 << 10) | (u5 << 5) | v5


def ovc_rom():
    w = []
    for M in MAPS:
        for k in OV_KEYS:
            c = tuple(0.6 * v for v in M["cont"]) if k == "hach" else M[k]
            w.append(ovc_word(c))
    return w


# ---------------------------------------------------------------------------------------------------------
# hill shading normaliser, waterlines, hachure strokes, terrain sine
# ---------------------------------------------------------------------------------------------------------
BETA = 0.5


def wl_rom():
    w = []
    for i in range(256):
        d = (i + 0.5) / 32.0
        wv = (d / 0.16) ** (1.0 / 1.75)
        dv = (1.0 / 1.75) / 0.16 * (d / 0.16) ** (1.0 / 1.75 - 1.0)
        dv = min(63, int(round(dv * 8)))
        wq = min(511, int(round(wv * 32)))
        w.append((wq << 7) | dv)
    return w


HACH_W = [(14.0, 1.1), (12.0, 1.7), (9.0, 2.5)]     # (length, width) of the three weights at 16-px cells


def ha_rom():
    """2048 x 2: address = dir(3) weight(2) y(3) x(3:1); bit = x(0).  Point symmetric about (7.5, 7.5): rows
    8 .. 15 read row 15 - y, column 15 - x."""
    bits = [0] * 4096
    for d in range(8):
        th = math.pi * d / 8.0
        ux, uy = math.cos(th), math.sin(th)
        for wi in range(4):
            if wi == 0:
                continue
            L, Wd = HACH_W[wi - 1]
            for y in range(8):
                for x in range(16):
                    px, py = x - 7.5, y - 7.5
                    along = px * ux + py * uy
                    across = -px * uy + py * ux
                    b = 1 if (abs(across) < Wd / 2 and abs(along) < L / 2) else 0
                    bits[(d << 9) | (wi << 7) | (y << 4) | x] = b
    return [bits[2 * i] | (bits[2 * i + 1] << 1) for i in range(2048)]


def sin_rom():
    return [int(round(31 * math.sin(2 * math.pi * i / 512.0))) & 0xFF for i in range(512)]


# ---------------------------------------------------------------------------------------------------------
# mode classes (timing ID -> class): ys = Q8 virtual lines per real line, xs = half virtual px per real px,
# x0 = virtual x of real pixel 0 (SD: the centre 4:3 of the virtual frame)
# ---------------------------------------------------------------------------------------------------------
CLASSES = [  # (name, ys, xs, x0, width, lines)
    ("480i", 1138, 4, 240, 720, 240),
    ("480p", 576, 4, 240, 720, 480),
    ("576i", 960, 4, 240, 720, 288),
    ("576p", 480, 4, 240, 720, 576),
    ("720p", 384, 3, 0, 1280, 720),
    ("1080i", 512, 2, 0, 1920, 540),
    ("1080p", 256, 2, 0, 1920, 1080),
]


def tid_class(t):
    return {0: 0, 4: 1, 8: 2, 12: 3, 5: 4, 6: 4, 14: 4, 1: 5, 2: 5, 10: 5}.get(t, 6)


def slw_word(ys, xs):
    """shadowbox's slew coefficients at Smooth 100 % (s = 1023), mantissa | shift << 4 (vertical) and << 7 / 11
    (horizontal)."""
    s = 1023

    def nrm(x):
        e = 9
        while x >= 16:
            x >>= 1
            e -= 1
        return e * 16 + x
    den = 724 + 3 * s + ys // 2
    b = min(4096, (8 * ys * 512) // den)
    den = 256 + (s * 19 >> 2) + 724 * xs
    a = min(4096, (xs * 11584 * 512) // den)
    return nrm(b) + nrm(a) * 128


# terrain: four octaves of rotated sine products (the prototype's osc_terrain): octave k, direction theta_k,
# frequency f_k cycles per screen height; p along the direction, q (0.77 f) across it
OCT = []
for _k in range(4):
    _th = 0.55 + 2.1 * _k + 1.7
    _f = 1.15 * 2.17 ** _k
    _c, _s = math.cos(_th), math.sin(_th)
    OCT.append(((_c * _f, _s * _f, (1.3 * _k + 1.7) / (2 * math.pi)),
                (-_s * 0.77 * _f, _c * 0.77 * _f, (0.6 + 2.2 * _k) / (2 * math.pi) + 0.25)))
PH = []                    # 8 phases: (a cycles per unit x, b per unit y, c offset) (unit = screen height)
for _k in range(4):
    PH += [OCT[_k][0], OCT[_k][1]]
DRIFT = [(0.0, -0.00055), (0.00040, 0.0), (0.0, 0.0011), (-0.0012, 0.0)]   # (dx, dy) screen heights per field


def erom():
    w = [0] * 256
    for i in range(17):
        w[i] = min(int(round(32768 * math.sin(math.pi / 2 * i / 16))), 32767)
    for c, (nm, ys, xs, x0, wd, ln) in enumerate(CLASSES):
        base = 32 * (c + 1)
        dxu = 8 * (xs / 2.0) / 1080.0             # one cell in screen heights
        dyu = (ys / 256.0) / 1080.0               # one line
        x0u = (x0 + 4 * xs / 2.0 - 960) / 1080.0  # cell 0's centre against the virtual centre
        y0u = (0.5 * ys / 256.0 - 540) / 1080.0
        for i, (a, b, c0) in enumerate(PH):
            k = i // 2
            ddx, ddy = DRIFT[k]
            w[base + i] = int(round(a * dxu * 65536)) & 0xFFFF
            w[base + 8 + i] = int(round(b * dyu * 65536)) & 0xFFFF
            w[base + 16 + i] = int(round((a * x0u + b * y0u) * 65536)) & 0xFFFF
            w[base + 24 + i] = int(round((a * ddx + b * ddy) * 65536)) & 0xFFFF
    return w


EROM = erom()
F0 = [int(round(c0 * 65536)) & 0xFFFF for (a, b, c0) in PH]    # field-start phases at power-up (virtual centre)

# per-mode constants for the pixel path (fabric tables)
def fx_q8(c):
    return int(round(256 * 2.0 / CLASSES[c][2]))


def fy_q8(c):
    return int(round(256 * 256.0 / CLASSES[c][1]))


def ays(c):
    """1 where a line is about two virtual px (interlaced classes): the row slope is weighted x8, else x16."""
    return 1 if CLASSES[c][0] in ("480i", "576i", "1080i") else 0


FYROM = 17
EROM[FYROM:FYROM + 8] = [fy_q8(c) for c in list(range(7)) + [6]]    # virtual lines per line (Q8) by class
K4ROM = 25
EROM[K4ROM:K4ROM + 4] = [10, 14, 3, 9]   # the maps' relief gains (x 1/16): Atlas, Swiss, Nautical, Thermal


def tp_init():
    w = [0] * 32
    base = 32 * 7
    for i in range(8):
        w[16 + i] = F0[i]
        w[i] = w[8 + i] = (F0[i] + EROM[base + 16 + i]) & 0xFFFF
    return w


def gys_q4(c):
    """gy scale to x-equivalent units: (256 / ys) / (2 / xs), Q4."""
    nm, ys, xs = CLASSES[c][:3]
    return int(round(16 * (256.0 / ys) / (2.0 / xs)))


# graticule (virtual px): yp = (yv + KQ (xv - 960)^2) / 175, xp = (xv - 960)(1 + KS (yv - 1080)) / 175; phases Q16
GRAT = 175.0
KQ = 0.000125
KSL = 0.00021


def grat_consts(c):
    nm, ys, xs, x0, wd, ln = CLASSES[c]
    vx = xs / 2.0                 # virtual px per real px
    vy = ys / 256.0               # virtual lines per real line
    q = lambda xv: KQ * (xv - 960) ** 2 / GRAT
    xv0 = x0
    Q0 = q(xv0)
    dQ0 = q(xv0 + vx) - Q0
    ddQ = 2 * KQ * vx * vx / GRAT
    yb0 = (0.5 * vy) / GRAT
    dyb = vy / GRAT
    # xp at pixel 0 of line l = (xv0 - 960) s(l), step per px = vx s(l), s(l) = (1 + KSL (yv - 1080)) / 175
    s0 = (1 + KSL * (0.5 * vy - 1080)) / GRAT
    ds = KSL * vy / GRAT
    S = 1 << 16
    S2 = 1 << 24
    return dict(Q0=int(round(Q0 * S2)), dQ0=int(round(dQ0 * S2)), ddQ=int(round(ddQ * S2)),
                Y0=int(round(yb0 * S)), DY=int(round(dyb * S)),
                X0=int(round((xv0 - 960) * s0 * S)), DX0=int(round((xv0 - 960) * ds * S)),
                SX0=int(round(vx * s0 * S2)), DSX=int(round(vx * ds * S2)),
                # line threshold in phase (Q16) for half / full coverage: (0.45 + 0.5) and (0.45) real-equivalent px
                TH=int(round((0.95 / vx) / GRAT * S * vx)), TF=int(round((0.45) / GRAT * S)))


def grat2(c):
    """graticule, exact DDAs (Q24 grid units, 175 virtual px a grid step): parallels y + KQ (x - xc)^2 (curved),
    meridians converging toward the top (x - xc) (1 + KSL (y - 1080)).  Per line (advanced at each line start, so
    the zone values are one line back): YB (Q24), SX (Q28 per px), X0 (Q24, pixel 0); per px: Q0, dQ0, ddQ (Q24);
    TFy, THy, TFx, THx = Q16 half-widths (full / half coverage)."""
    nm, ys, xs, x0, wd, ln = CLASSES[c]
    vx = xs / 2.0
    vy = ys / 256.0
    S = 1 << 24
    xc = int(round((960 - x0) / vx))
    ddq = 2 * int(round(KQ * vx * vx / GRAT * S))
    c2 = ddq // 2
    q0 = (c2 * xc * xc) % S
    dq0 = c2 * (1 - 2 * xc)
    yb0 = int(round(0.5 * vy / GRAT * S))
    dy = int(round(vy / GRAT * S))
    sx0 = int(round(vx * (1 + KSL * (0.5 * vy - 1080)) / GRAT * S * 16))
    dsx = int(round(vx * KSL * vy / GRAT * S * 16))
    x00 = -xc * (sx0 >> 4)
    dx0 = -int(round(xc * dsx / 16.0))
    t = lambda w, v: int(round(max(w, w * v) / GRAT * 65536))
    return dict(YB0=(yb0 - dy) % S, DY=dy, Q0=q0, DQ0=dq0, DDQ=ddq, SX0=sx0 - dsx, DSX=dsx, X00=(x00 - dx0) % S,
                DX0=dx0, TFY=t(0.45, vy), THY=t(0.95, vy), TFX=t(0.45, vx), THX=t(0.95, vx))


def grat3(c):
    """graticule: straight parallels and meridians (the prototype's curvature is cut), 175 virtual px a step.  Q16
    phases: per line YB (advanced at each line start, so the zone value is one line back), per px X (pixel 0 at
    X00); TF / TH = Q10 half-widths (full / half coverage) in grid units."""
    nm, ys, xs, x0, wd, ln = CLASSES[c]
    vx = xs / 2.0
    vy = ys / 256.0
    S = 1 << 16
    yb0 = int(round(0.5 * vy / GRAT * S))
    dy = int(round(vy / GRAT * S))
    dx = int(round(vx / GRAT * S))
    x00 = int(round((x0 + 0.5 * vx - 960) / GRAT * S)) % S
    t = lambda w, v: int(round(max(w, w * v) / GRAT * 1024))
    # half coverage reaches 1.45 px, so a line centred on a row keeps quarter-ink shoulders (no single-row hard
    # line); interlaced parallels keep 0.95 (a field line is already two lines on screen)
    thy = 0.95 if ays(c) else 1.45
    return dict(YB0=(yb0 - dy) % S, DY=dy, X00=x00, DX=dx,
                TFY=t(0.45, vy), THY=t(thy, vy), TFX=t(0.45, vx), THX=t(1.45, vx))


def border_consts(c):
    """thresholds in real px (x) and real lines (y), Q4: paper 22, keys 12 .. 19, ink 10.5 .. 12, 19 .. 20.5; key
    period 87 virtual px (phase steps Q16 per px / per line)."""
    nm, ys, xs, x0, wd, ln = CLASSES[c]
    vx = xs / 2.0
    vy = ys / 256.0
    r = {}
    for nmv, v in (("B1", 10.5), ("B2", 12.0), ("B3", 19.0), ("B4", 20.5), ("B5", 22.0)):
        r[nmv + "X"] = int(round(v / vx * 16))
        r[nmv + "Y"] = int(round(v / vy * 16))
    r["KX"] = int(round(vx / 174.0 * 65536))     # bit 15 toggles every 87 virtual px
    r["KY"] = int(round(vy / 174.0 * 65536))
    r["KY0"] = (-r["KY"]) % 65536                  # one line back (advanced at each line start)
    r["VX"] = int(round(vx * 16))
    r["VY"] = int(round(vy * 16))
    # zone edges in lines (round half up); each neatline at least two lines (one field line on interlaced
    # classes, two lines on screen), so no neatline is a single-row hard line or vanishes
    m = 1 if ays(c) else 2
    hu = lambda v: int(v / vy + 0.5)
    b1 = hu(10.5)
    b2 = max(hu(12.0), b1 + m)
    b3 = max(hu(19.0), b2 + 1)
    b4 = max(hu(20.5), b3 + m)
    b5 = max(hu(22.0), b4 + 1)
    r.update(B1R=b1, B2R=b2, B3R=b3, B4R=b4, B5R=b5)
    return r


# ---------------------------------------------------------------------------------------------------------
# micro-assembler (Hardline flute's, as kikuchi / shadowbox)
# ---------------------------------------------------------------------------------------------------------
OPC = dict(LD=0, ADD=1, SUB=2, MUL=3, LDI=4, ADDI=5, SUBI=6, MULI=7, ST=8, IN=9, OUT=10, SHR=11, SKIP=12,
           JMP=13, CALL=14, SPC=15)
INS = dict(K1=0, K2=1, K3=2, K4=3, K5=4, K6=5, SW=6, P12=7, CLS=8, MAP=10, ROM=11, TMN=14, TMX=15)
CONDS = dict(LT=0, SRC=1, GE=8, NSRC=9)
OUTS = dict(ADR=0, H1=1, H2=2, H3=3, GC=4, GH=5, OFF=6, SEA=7, N16=8, NG=9, KL=10, KS=11, CX=12, CY=13, ALU=14,
            PH=15)


class Asm:
    def __init__(self):
        self.code = []
        self.labels = {}
        self.regs = {}
        self.init = {}
        self.nl = 0

    def reg(self, name, init=0):
        if name not in self.regs:
            self.regs[name] = len(self.regs)
            assert len(self.regs) <= 256
            self.init[name] = init
        return self.regs[name]

    def new(self):
        self.nl += 1
        return "_L%d" % self.nl

    def label(self, name):
        assert name not in self.labels, name
        self.labels[name] = len(self.code)

    def emit(self, op, arg=0):
        self.code.append((op, arg))

    def __getattr__(self, op):
        if op in ("LD", "ADD", "SUB", "MUL", "ST"):
            return lambda r: self.emit(op, self.reg(r))
        if op in ("LDI", "ADDI", "SUBI", "MULI"):
            # (the engine has no immediate path: the constant lives in the register file)
            return lambda i: self.emit("LD" if op == "LDI" else op[:-1], self.reg(self.const(i)))
        if op == "IN":
            return lambda n: self.emit(op, INS[n])
        if op == "OUT":
            return lambda n: self.emit(op, OUTS[n])
        if op == "SHR":
            def f(n):
                assert 1 <= n <= 31
                self.emit(op, n)
            return f
        if op == "SKIP":
            return lambda c: self.emit(op, CONDS[c])
        if op in ("JMP", "CALL"):
            return lambda l: self.emit(op, l)
        if op == "RET":
            return lambda: self.emit("SPC", 0)
        if op == "HALT":
            return lambda: self.emit("SPC", 1)
        raise AttributeError(op)

    def words(self):
        out = []
        for op, arg in self.code:
            if isinstance(arg, str):
                arg = self.labels[arg]
            out.append((OPC[op] << 12) | (arg & 0xFFF))
        return out

    def const(self, v):
        n = 'C%d' % v if v >= 0 else 'CM%d' % (-v)
        self.reg(n, v)
        return n

    def minc(self, c):
        self.SUB(self.const(c)); self.SKIP('LT'); self.LDI(0); self.ADD(self.const(c))

    def maxc(self, c):
        self.SUB(self.const(c)); self.SKIP('GE'); self.LDI(0); self.ADD(self.const(c))


# ---------------------------------------------------------------------------------------------------------
# the per-field microprogram
# ---------------------------------------------------------------------------------------------------------
DEFAULTS = dict(k1=384, k2=409, k3=438, k4=0, k5=640, k6=1023, p12=389)
Q32 = 1 << 32
QT = 1 << 30
HOLD = 96                  # knob glide rests within 1.5 counts (pot noise)
BSPAN = 5600               # the base terrain's typical span in m units (base x 8)
CAMSPAN = 9 * BSPAN        # camera term span at K6 100 % (the prototype's base 0.10)
OSCSPAN = 5600             # the Osc terrain's typical span (osc x 8)
SUN_RATE = int(Q32 / (41.0 * 59.94))      # sun swing LFO: one cycle in about 41 s
TIDE_RATE = 640            # tide LFO Q32 a field per speed unit (default K5: one rise and fall in ~35 s)
SURF_RATE = 7680           # surf phase per speed unit (default: the waterlines move one spacing in ~3 s)
SWING = 7282               # 20 degrees in Q32 turns per Q15 unit of sine
TIDE_AMP = 983             # sea rise / fall: 1.5 % of the height range
CX_K = 156                 # hill shading: CX = -cos(sun) relief 500 / vx (Z = 420 relief, cot 40 deg)
ZN_K = 33                  # hachure weight thresholds H = (2, 13, 23) 2^9 / (relief ZN_K >> 8)
CAMK = 2600                # camera gain: x'' (V2' >> 3, white ~5470) x K6 CAMK >> 10 spans ~1.1 CAMSPAN at full swing
OSCK = CAMSPAN * 256 // OSCSPAN   # Osc in the camera's place at full level


def PROGRAM():
    a = Asm()
    D = DEFAULTS
    C = a.const
    for n, k in (('1', 'k1'), ('2', 'k2'), ('3', 'k3'), ('6', 'k6'), ('p', 'p12')):
        a.reg('a' + n, D[k] * 64)
    a.reg('lom', 0); a.reg('him', 65536); a.reg('spm', 65536)
    a.reg('lfo', 0); a.reg('tph', 0); a.reg('sph', 0)
    a.reg('gk', 8); a.reg('ak', 8); a.reg('ak2', 8)

    a.JMP('main')

    # ---- SIN: ACC = 32768 sin(2 pi t / 2^32), t = ACC (stored, so taken mod 2^32); 16-step quarter table
    a.label('SIN')
    a.ST('st'); a.LDI(1); a.ST('ng'); a.LD('st'); a.SKIP('LT'); a.JMP('sp0')
    a.ADD(C(QT)); a.ADD(C(QT)); a.ST('st'); a.LDI(-1); a.ST('ng')
    a.label('sp0')
    a.LD('st'); a.SUB(C(QT)); a.SKIP('GE'); a.JMP('sp1')
    a.LD(C(QT)); a.SUB('st'); a.ADD(C(QT)); a.ST('st')
    a.label('sp1')
    # (EROM answers 4 clocks after OUT ADR: one op between OUT ADR and IN ROM)
    a.LD('st'); a.SHR(10); a.ST('x0'); a.SHR(16); a.OUT('ADR'); a.ST('si'); a.IN('ROM'); a.ST('s0')
    a.LD('si'); a.ADDI(1); a.OUT('ADR'); a.ST('dly'); a.IN('ROM'); a.SUB('s0'); a.ST('sd')
    a.LD('si'); a.MUL(C(65536)); a.ST('x1'); a.LD('x0'); a.SUB('x1')
    a.MUL('sd'); a.SHR(16); a.ADD('s0'); a.MUL('ng'); a.RET()

    # ---- DIVF: ACC = dn 2^9 / den rounded toward zero, |dn| < 2^28, 1 <= den < 2^17 (kikuchi's)
    a.label('DIVF')
    a.LD('den'); a.ST('dd'); a.LD('dn'); a.ST('dsg'); a.SKIP('LT'); a.JMP('dvp')
    a.LDI(0); a.SUB('dn'); a.ST('dn')
    a.label('dvp')
    a.LD('dn'); a.SHR(21); a.SUB('dd'); a.SKIP('LT'); a.JMP('dvsat')
    a.LDI(22); a.ST('dk')
    a.label('dvn')
    a.LD('dd'); a.SUB(C(1 << 14)); a.SKIP('LT'); a.JMP('dvs')
    a.LD('dd'); a.ADD('dd'); a.ST('dd'); a.LD('dk'); a.ADDI(1); a.ST('dk'); a.JMP('dvn')
    a.label('dvs')
    a.LD('dd'); a.MUL(C(8192)); a.ST('dd'); a.LDI(0); a.ST('dq')
    a.label('dvl')
    a.LD('dq'); a.ADD('dq'); a.ST('dq')
    a.LD('dn'); a.SUB('dd'); a.SKIP('GE'); a.JMP('dv0')
    a.ST('dn'); a.LD('dq'); a.ADDI(1); a.ST('dq')
    a.label('dv0')
    a.LD('dn'); a.ADD('dn'); a.ST('dn')
    a.LD('dk'); a.SUBI(1); a.ST('dk'); a.SKIP('LT'); a.JMP('dvl')
    a.label('dvr')
    a.LD('dsg'); a.SKIP('LT'); a.JMP('dvq')
    a.LDI(0); a.SUB('dq'); a.RET()
    a.label('dvq')
    a.LD('dq'); a.RET()
    a.label('dvsat')
    a.LD(C((1 << 31) - 1)); a.ST('dq'); a.JMP('dvr')

    # ---- HG: knob glide (kikuchi's).  In: ACC = knob, aa = its glide (Q6).  Out: ACC = the new glide
    a.label('HG')
    a.MULI(64); a.SUB('aa'); a.ST('gd'); a.SKIP('GE'); a.JMP('hgn')
    a.SUBI(HOLD); a.SKIP('GE'); a.JMP('hgz'); a.JMP('hgs')
    a.label('hgn')
    a.ADDI(HOLD); a.SKIP('LT'); a.JMP('hgz')
    a.label('hgs')
    a.LD('gd'); a.MUL('gk'); a.SHR(3); a.ADD('aa'); a.RET()
    a.label('hgz')
    a.LD('aa'); a.RET()

    a.label('main')
    for inp, n in (('K1', '1'), ('K2', '2'), ('K3', '3'), ('K6', '6'), ('P12', 'p')):
        a.LD('a' + n); a.ST('aa'); a.IN(inp); a.CALL('HG'); a.ST('a' + n)
    a.LDI(1); a.ST('gk')

    # ---- relative camera gain gcr (Q8): the camera term (x'' = V2' >> 3) spans about CAMSPAN x K6 (m units)
    #      over a full black-to-white swing; the height auto-range below stretches whatever span results.  Osc:
    #      the oscillator terrain in the camera's place at full level.
    a.LD('a6'); a.SHR(6)
    a.SKIP('NSRC'); a.JMP('gosc')
    a.MUL(C(CAMK)); a.SHR(10); a.JMP('gdn')
    a.label('gosc')
    a.MUL(C(OSCK)); a.SHR(10)
    a.label('gdn')
    a.ST('gcr')

    # ---- height auto-range: the field's min / max of t' (IN = t' / 4) in m units (m = t' span / 2^16),
    #      eased 1/8 a field; GM = 2^24 / span (clamped 4095: the span floor), OFF = lo GM / 256
    a.IN('TMX'); a.ADD('off4'); a.minc(131071); a.maxc(-131071); a.ST('tx')     # (the MUL takes 18-bit operands)
    a.IN('TMN'); a.ADD('off4'); a.minc(131071); a.maxc(-131071); a.ST('tn')
    a.LD('tx'); a.SUB('tn'); a.SUBI(16); a.SKIP('GE'); a.JMP('mdeg')
    # (AK = 8 on the first two valid fields: the range snaps at program load, then eases 1/8 a field)
    a.LD('tn'); a.MUL('spm'); a.SHR(14); a.SUB('lom'); a.MUL('ak'); a.SHR(3); a.ADD('lom'); a.ST('lom')
    a.LD('tx'); a.MUL('spm'); a.SHR(14); a.SUB('him'); a.MUL('ak'); a.SHR(3); a.ADD('him'); a.ST('him')
    a.LD('ak2'); a.ST('ak'); a.LDI(1); a.ST('ak2')     # (two snaps: the camera's black level enters a field late)
    a.JMP('mskip')
    # a flat or clamped field (a flat input whose black level only arrives a field late, e.g. no camera at Dark
    # high): re-centre the range on it at the same span and keep the snaps, so the next field measures again
    a.label('mdeg')
    a.LD('tn'); a.MUL('spm'); a.SHR(14); a.ST('lom'); a.ADD('spm'); a.ST('him')
    a.label('mskip')
    a.LD('him'); a.SUB('lom'); a.maxc(4097); a.minc(131071); a.ST('spm')
    a.ST('den'); a.LD(C(32768)); a.ST('dn'); a.CALL('DIVF'); a.ST('gm'); a.OUT('GH')
    a.LD('lom'); a.MUL('gm'); a.SHR(8); a.ST('t'); a.LDI(0); a.SUB('t'); a.OUT('OFF')     # (OUT carries -OFF)
    a.LD('t'); a.SHR(2); a.ST('off4')
    a.LD('gm'); a.MUL('gcr'); a.SHR(8); a.minc(65535); a.OUT('GC')

    # ---- sun: K1 all the way round + a 20 degree swing LFO; relief K2; CX / CY (Q8 of t per gx unit), ZN
    a.LD('lfo'); a.ADD(C(SUN_RATE)); a.ST('lfo'); a.CALL('SIN'); a.MUL(C(SWING)); a.SHR(16); a.ST('sw')
    a.LD('a1'); a.SHR(6); a.MULI(64); a.ADD('sw'); a.MUL(C(65536)); a.ST('ang')
    a.CALL('SIN'); a.ST('sa')
    a.LD('ang'); a.ADD(C(QT)); a.CALL('SIN'); a.ST('ca')
    # FX (virtual px per px, Q8) by class: SD 128, 720p 171, 1080 256
    a.IN('CLS'); a.ST('cl'); a.LD(C(128)); a.ST('fx')
    a.LD('cl'); a.SUBI(4); a.SKIP('GE'); a.JMP('fxd')
    a.LD(C(171)); a.ST('fx')
    a.LD('cl'); a.SUBI(5); a.SKIP('GE'); a.JMP('fxd')
    a.LD(C(256)); a.ST('fx')
    a.label('fxd')
    a.IN('MAP'); a.ADDI(K4ROM); a.OUT('ADR'); a.ST('dly'); a.IN('ROM'); a.ST('k4')    # the map's relief gain
    a.LD('cl'); a.ADDI(FYROM); a.OUT('ADR'); a.ST('dly'); a.IN('ROM'); a.ST('fy')     # FY (Q8) by class
    a.LD('a2'); a.SHR(6); a.ST('k2'); a.MUL('fx'); a.SHR(8); a.ST('rf')      # relief / (virtual px per real px)
    a.LD('fy'); a.MUL('k2'); a.SHR(8); a.ST('ry')                            # relief / (virtual lines per line)
    a.LD('ca'); a.MUL('rf'); a.SHR(10); a.MUL(C(-CX_K)); a.SHR(12); a.MUL('k4'); a.SHR(4)
    a.maxc(-2047); a.minc(2047); a.OUT('CX')
    a.LD('sa'); a.MUL('ry'); a.SHR(10); a.MUL(C(CX_K)); a.SHR(12); a.MUL('k4'); a.SHR(4)
    a.maxc(-2047); a.minc(2047); a.OUT('CY')
    # the shade's range: a in [-(0.75 k4), 0.5625 k4] / 10 (Q8): AL in bits 10 .. 0 (+ 2048), AU in 26 .. 16
    a.LD('k4'); a.MULI(230); a.SHR(4); a.MUL(C(65536)); a.ST('t')
    a.LD('k4'); a.MULI(-307); a.SHR(4); a.ADDI(2047); a.ADDI(1); a.ADD('t'); a.OUT('ALU')

    # ---- tide (K5): bipolar speed, deadband +-24 at the centre (slack water), quadratic curve; the tide LFO
    #      raises / lowers the sea, the surf phase runs the waterlines in toward the beach
    a.IN('K5'); a.SUBI(512); a.ST('v'); a.SKIP('LT'); a.JMP('vab')
    a.LDI(0); a.SUB('v')
    a.label('vab')
    a.SUBI(24); a.SKIP('GE'); a.JMP('slack')
    a.ST('vv'); a.MUL('vv'); a.SHR(2); a.ADDI(512); a.ST('rt')          # 512 .. 60048
    a.LD('v'); a.SKIP('LT'); a.JMP('vpos')
    a.LDI(0); a.SUB('rt'); a.ST('rt')
    a.label('vpos')
    a.LD('rt'); a.MULI(TIDE_RATE); a.ADD('tph'); a.ST('tph')
    a.LD('rt'); a.MUL(C(SURF_RATE)); a.ST('t'); a.LD('sph'); a.SUB('t'); a.ST('sph')
    a.label('slack')
    a.LD('sph'); a.SHR(27); a.OUT('PH')
    # sea level from P12: -0.02 + 1.244 p - 0.504 p^2 of the range (p = P12 / 1023), + the tide
    a.LD('tph'); a.CALL('SIN'); a.MULI(TIDE_AMP >> 3); a.SHR(12); a.ST('td')
    a.LD('ap'); a.SHR(6); a.ST('p'); a.MUL('p'); a.SHR(5); a.ST('t')
    a.LD('p'); a.MULI(80); a.SUB('t'); a.SUB(C(1311)); a.ADD('td'); a.maxc(-2047); a.minc(65535)
    a.ST('sea'); a.OUT('SEA')

    # ---- interval (K3): N16 = 16 x bands across the range (8 .. 40); the tint scales KL / KS = 2^32 / (N16
    #      span), land span = peak - sea (>= 0.22), sea span = sea - floor (>= 0.18)
    a.LD('a3'); a.SHR(7); a.ADDI(128); a.ST('n16'); a.OUT('N16')
    a.MUL('fx'); a.SHR(12); a.minc(63); a.OUT('NG')
    a.LD(C(65535)); a.SUB('sea'); a.maxc(14418); a.MUL('n16'); a.SHR(10); a.ST('den')
    a.LD(C(8192)); a.ST('dn'); a.CALL('DIVF'); a.OUT('KL')
    a.LD('sea'); a.maxc(11796); a.MUL('n16'); a.SHR(10); a.ST('den')
    a.LD(C(8192)); a.ST('dn'); a.CALL('DIVF'); a.OUT('KS')

    # ---- hachure weight thresholds on |grad| / 2 (K2 Relief sets the stroke weight): H = (2, 13, 23) 2^9 / den,
    #      one division (H3) and two products (2 / 23 = 5699 / 2^16, 13 / 23 = 37042 / 2^16).  Last: only S8 uses
    #      them (the image tester's 8-line vblank ends before the engine does; the display's constants are out)
    a.LD('rf'); a.MULI(ZN_K); a.SHR(7); a.maxc(16); a.ST('den')
    a.LDI(23); a.ST('dn'); a.CALL('DIVF'); a.ST('h3')
    a.MUL(C(5699)); a.SHR(16); a.OUT('H1')
    a.LD('h3'); a.MUL(C(37042)); a.SHR(16); a.OUT('H2')
    a.LD('h3'); a.OUT('H3')
    a.HALT()
    return a


_ASM = PROGRAM()
UCODE = _ASM.words()
RF_INIT = [0] * 256
for _n, _i in _ASM.regs.items():
    RF_INIT[_i] = _ASM.init[_n] & 0xFFFFFFFF


# ---------------------------------------------------------------------------------------------------------
# emulator (the integer model's per-field arithmetic; survey.vhd's engine does exactly this)
# ---------------------------------------------------------------------------------------------------------
def _sx(v, bits):
    v &= (1 << bits) - 1
    return v - (1 << bits) if v >> (bits - 1) else v


def emulate(inp, flags, rf=None, max_instr=400000, check=False):
    """inp: dict over INS names (raw 10-bit registers, FX, ALO, AHI, AN, TMN, TMX); flags: dict with SRC.
    rf: the register file (list of 256 ints, updated in place; None = the power-up file).
    Returns (outs: dict OUT name -> 32-bit word (last written), rf, clocks)."""
    if rf is None:
        rf = list(RF_INIT)
    acc = 0; pc = 0; lr = 0; adr = 0
    outs = {}
    clocks = 1
    inv = {v: k for k, v in INS.items()}
    oinv = {v: k for k, v in OUTS.items()}
    for _ in range(max_instr):
        w = UCODE[pc]; op = w >> 12; arg = w & 0xFFF
        npc = pc + 1
        clocks += 3
        if op in (0, 1, 2, 3):
            b = _sx(rf[arg & 255], 32)
        elif op in (4, 5, 6, 7):
            b = _sx(arg, 12)
        if op in (0, 4):
            acc = b
        elif op in (1, 5):
            acc = _sx(acc + b, 37)
        elif op in (2, 6):
            acc = _sx(acc - b, 37)
        elif op in (3, 7):
            if check:
                assert -(1 << 17) <= acc < (1 << 17) and -(1 << 17) <= b < (1 << 17), (pc, acc, b)
            acc = _sx(_sx(acc, 18) * _sx(b, 18), 37)
            clocks += 17
        elif op == 8:
            rf[arg & 255] = acc & 0xFFFFFFFF
        elif op == 9:
            n = arg & 15
            if n == INS['ROM']:
                acc = _sx(EROM[adr & 255], 16)
            else:
                acc = _sx(inp.get(inv[n], 0), 18)
        elif op == 10:
            n = arg & 31
            if n == OUTS['ADR']:
                adr = acc & 255
            else:
                outs[oinv[n]] = acc & 0xFFFFFFFF
        elif op == 11:
            acc >>= (arg & 31)
            clocks += (arg & 31) - 1
        elif op == 12:
            c = arg & 7
            t = (acc < 0) if c == 0 else (bool(flags['SRC']) if c == 1 else False)
            if arg & 8:
                t = not t
            if t:
                npc = pc + 2
        elif op == 13:
            npc = arg & 1023
        elif op == 14:
            lr = pc + 1; npc = arg & 1023
        else:
            if (arg & 3) == 0:
                npc = lr
            elif arg & 1:
                break
        pc = npc
    else:
        raise RuntimeError("microprogram did not halt")
    return outs, rf, clocks


# ---------------------------------------------------------------------------------------------------------
# package
# ---------------------------------------------------------------------------------------------------------
def vhd_table(name, depth, width, vals, typ="unsigned"):
    digits = (width + 3) // 4
    lines = ["    type %s is array (0 to %d) of %s(%d downto 0);" % ("t_" + name.lower(), depth - 1, typ, width - 1),
             "    constant %s : %s := (" % (name, "t_" + name.lower())]
    mask = (1 << width) - 1
    items = ['x"%0*X"' % (digits, v & mask) if width % 4 == 0 else '"%s"' % format(v & mask, '0%db' % width)
             for v in vals]
    for i in range(0, len(items), 12):
        lines.append("        " + ", ".join(items[i:i + 12]) + ("," if i + 12 < len(items) else ""))
    lines.append("    );")
    return "\n".join(lines)


def mode_tables():
    """per-class constants, emitted as tables indexed by the 3-bit class (8 entries, the last repeats 1080p)."""
    cls = list(range(7)) + [6]
    T = {}
    T['C_SV_FX'] = (9, [fx_q8(c) for c in cls])
    T['C_SV_FY'] = (9, [fy_q8(c) for c in cls])
    T['C_SV_AYS'] = (1, [ays(c) for c in cls])
    T['C_SV_SLW'] = (14, [slw_word(CLASSES[c][1], CLASSES[c][2]) for c in cls])
    G = [grat3(c) for c in cls]
    for k, wdt in dict(YB0=16, DY=16, X00=16, DX=16, TFY=5, THY=5, TFX=5, THX=5).items():
        for g in G:
            v = g[k]
            assert 0 <= v < (1 << wdt), (k, v)
        T['C_SV_G' + k] = (wdt, [g[k] & ((1 << wdt) - 1) for g in G])
    B = [border_consts(c) for c in cls]
    for k in ("B1Y", "B2Y", "B3Y", "B4Y", "B5Y"):
        T['C_SV_' + k] = (6, [min(63, b[k[:2] + "R"]) for b in B])
    return T


def main():
    assert len(UCODE) <= 512, len(UCODE)
    uc = UCODE + [0xF001] * (512 - len(UCODE))
    parts = ["-- Generated by survey.py -- DO NOT EDIT.",
             "library ieee;", "use ieee.std_logic_1164.all;", "use ieee.numeric_std.all;", "",
             "package survey_pkg is",
             vhd_table("C_SV_EROM", 256, 16, EROM, "std_logic_vector"),
             vhd_table("C_SV_UC", 512, 16, uc, "std_logic_vector"),
             vhd_table("C_SV_RFI", 256, 32, RF_INIT, "std_logic_vector"),
             vhd_table("C_SV_SIN", 512, 8, sin_rom(), "std_logic_vector"),
             vhd_table("C_SV_PAL", 256, 32, pal_rom(), "std_logic_vector"),
             vhd_table("C_SV_WL", 256, 16, wl_rom(), "std_logic_vector"),
             vhd_table("C_SV_HA", 2048, 2, ha_rom(), "std_logic_vector"),
             vhd_table("C_SV_OVC", 256, 16, ovc_rom() * 8, "std_logic_vector"),
             vhd_table("C_SV_F0", 8, 16, F0),
             vhd_table("C_SV_TPI", 32, 16, tp_init(), "std_logic_vector")]
    for name, (wdt, vals) in mode_tables().items():
        parts.append(vhd_table(name, 8, wdt, vals, "unsigned"))
    parts += ["end package survey_pkg;", ""]
    with open(os.path.join(HERE, "survey_pkg.vhd"), "w") as f:
        f.write("\n".join(parts))


if __name__ == "__main__":
    main()
