#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
ORBITAL v0.1.0 (Patchbay) - build hook.  Writes orbital_pkg.vhd next to this file (pure python, no numpy:
the builder runs it with the system python3).  The integer model imports the same functions.

Tables:
  C_LOGC   512 x 8   log2(1 + f) - f, Q11, f = bin centre (the three log converters)
  C_UGA    256 x 48  0.5 log2(1 + 4^-u) Q11 | -slope | atan(2^-u) (2^16 / turn) | -slope ; u = k / 16 octaves
  C_EXP    256 x 16  2^((i + 0.5) / 256), Q15 (the writer's exp2 converter)
  C_LSIN   65        log2 sin(2 pi q / 256), Q11, q = 1 .. 64 (q = 0: zero)
  C_SINL   65        256 sin(2 pi q / 256)
  C_XF     128       K1 crossfade angle (256ths of a turn, 0 .. 64) over one rung's 128 knob codes
  C_RUNG   9 rungs   n, l, c0 (0: no node), log2 norm (Q11), node sign, log2 scale (Q11), log2(log2 e / n) (Q11)
  C_LB     6 x 6     Fourier sine coefficients of the angular parts A_l (l = 0 .. 5), log2 |B| Q11 + sign + zero
  C_KEY    2 x 2 x 9 colouriser keys (palette, family, u = s / 8): Y, U, V 10-bit (hardware convention: U = Cr)
  C_CLD    32        Cloud look: dot probability (8-bit) by level / 16
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))

# rungs: (n, l, c0, c1)  R = r^l (c0 + c1 r) e^(-r / n)
RUNGS = [(1, 0, 1, 0), (2, 0, 2, -1), (2, 1, 1, 0), (3, 1, 6, -1), (3, 2, 1, 0), (4, 2, 12, -1),
         (4, 3, 1, 0), (5, 3, 20, -1), (5, 4, 1, 0)]
FLOOR_PSI = 8.0          # octaves of |psi| shown (density 16)
RE_PX = 1000.0           # virtual px where each rung's |R| falls to 2^-FLOOR_PSI (beyond the outer lobe)


def rraw(n, l, c0, c1, r):
    return r ** l * (c0 + c1 * r) * math.exp(-r / n)


def rung_consts():
    out = []
    for (n, l, c0, c1) in RUNGS:
        rs = [i * 0.002 for i in range(1, 75000)]           # 0 .. 150 a0
        vs = [rraw(n, l, c0, c1, r) for r in rs]
        mx = max(abs(v) for v in vs)
        thr = mx * 2 ** -FLOOR_PSI
        last = max(i for i, v in enumerate(vs) if abs(v) >= thr)
        re = rs[last]
        # outermost lobe sign: the value of the largest |R| beyond 30 % of re
        best = max((abs(v), v) for r, v in zip(rs, vs) if r > 0.3 * re)[1]
        ns = 1 if best < 0 else 0
        ln = round(-math.log2(mx) * 2048)
        ls = round(math.log2(RE_PX / re) * 2048)
        lk = round(math.log2(math.log2(math.e) / n) * 2048)
        lc0 = round(math.log2(c0) * 2048) if c1 else 0
        ln9 = round(7168 - math.log2(mx) * 512) - (4096 if c1 else 0)
        lk9 = round(math.log2(math.log2(math.e) / n) * 512) + 4608
        out.append(dict(n=n, l=l, c0=(c0 if c1 else 0), ln=ln, ns=ns, ls=ls, lk=lk, lc0=lc0, ln9=ln9, lk9=lk9))
    return out


def a_raw(l, t):
    s, c = math.sin(t), math.cos(t)
    if l == 0: return 1.0
    if l == 1: return s
    if l == 2: return 3 * s * c
    if l == 3: return s * (15 * c * c - 3) / 2
    if l == 4: return s * (35 * c ** 3 - 15 * c) / 2
    return s * (315 * c ** 4 - 210 * c * c + 15) / 8


def b10():
    """Fourier sine coefficients in Q10 (peak 1024)"""
    return [[(v + (1 if v > 0 else -1 if v < 0 else 0)) // 2 if False else round(v / 2) for v in row] for row in bcoef()]


def k4tab():
    """per glided K4 / 4: (bm = 4 N, iv = 2048 / bm, t0 = ceil(2048 / 3 bm))"""
    out = []
    for q in range(256):
        bm = 20 + round(92 * (q / 255.0) ** 2)
        out.append((bm, 2048 // bm, -(-2048 // (3 * bm))))
    return out


def sin8():
    return [round(256 * math.sin(2 * math.pi * q / 256)) for q in range(65)]


def bcoef():
    """B[l][j], j = 0 .. 5, Q11: A_l(t) / max |A_l| = B0 + sum_j Bj sin(j t)"""
    N = 4096
    out = []
    for l in range(6):
        ts = [2 * math.pi * (i + 0.5) / N for i in range(N)]
        a = [a_raw(l, t) for t in ts]
        mx = max(abs(v) for v in a)
        row = [0] * 6
        if l == 0:
            row[0] = 2048
        else:
            for j in range(1, 6):
                row[j] = round(2048 * 2.0 / N * sum(v * math.sin(j * t) for v, t in zip(a, ts)) / mx)
        out.append(row)
    return out


def log2u(v):
    """the writer's log converter (16-bit input): Q11, None for zero"""
    if v <= 0:
        return None
    m = v.bit_length() - 1
    nv = (v << (15 - m)) & 0xFFFF
    fr = (nv >> 4) & 2047
    return m * 2048 + fr + logc()[fr >> 2]


_LOGC = None


def logc():
    global _LOGC
    if _LOGC is None:
        _LOGC = []
        for i in range(512):
            fc = (i * 4 + 2) / 2048.0
            _LOGC.append(round(2048 * (math.log2(1 + fc) - fc)))
    return _LOGC


def uga():
    g = [round(2048 * 0.5 * math.log2(1 + 4 ** (-(k / 16)))) for k in range(257)]
    a = [round(65536 / (2 * math.pi) * math.atan(2 ** (-(k / 16)))) for k in range(257)]
    rows = []
    for k in range(256):
        gs = g[k] - g[k + 1]
        as_ = a[k] - a[k + 1]
        assert 0 <= gs < 64 and 0 <= as_ < 256 and g[k] < 2048 and a[k] < 16384
        rows.append((g[k], gs, a[k], as_))
    return rows


def log9():
    """pixel log converters: Q9 correction for a 9-bit fraction index (bin centre)"""
    return [round(512 * (math.log2(1 + (i + 0.5) / 512) - (i + 0.5) / 512)) for i in range(512)]


def uga2():
    """(UG Q9, UG step, UA 2^14 / turn, UA step), u = k / 16 octaves"""
    g = [round(512 * 0.5 * math.log2(1 + 4 ** (-(k / 16)))) for k in range(257)]
    a = [round(16384 / (2 * math.pi) * math.atan(2 ** (-(k / 16)))) for k in range(257)]
    rows = []
    for k in range(256):
        gs, as_ = g[k] - g[k + 1], a[k] - a[k + 1]
        assert 0 <= gs < 32 and 0 <= as_ < 64 and g[k] < 512 and a[k] < 4096
        rows.append((g[k], gs, a[k], as_))
    return rows


def ftab():
    """LNS add / subtract: F+(d) = log2(1 + 2^-d), F-(d) = log2(1 - 2^-d), Q9, d = (i + 0.5) / 16 octaves"""
    fp = [round(512 * math.log2(1 + 2 ** (-(i + 0.5) / 16))) for i in range(128)]
    fm = [max(-8192, round(512 * math.log2(1 - 2 ** (-(i + 0.5) / 16)))) for i in range(128)]
    return fp + fm


def palrom():
    """colouriser ROM: index pal * 128 + fam * 64 + i, level u = (i + 0.5) / 64: (y, u, v) >> 2"""
    out = []
    for p in range(2):
        for f in range(2):
            ks = PAL[(p, f)]
            for i in range(64):
                u = (i + 0.5) / 64.0
                for k in range(len(ks) - 1):
                    if ks[k][0] <= u <= ks[k + 1][0]:
                        t = (u - ks[k][0]) / (ks[k + 1][0] - ks[k][0])
                        c = [ks[k][1][ch] + (ks[k + 1][1][ch] - ks[k][1][ch]) * t for ch in range(3)]
                        break
                y, uu, vv = rgb_to_hw10(c)
                out.append((y >> 2, uu >> 2, vv >> 2))
    return out


def expt9():
    return [round(32768 * 2 ** ((i + 0.5) / 512)) for i in range(512)]


def expt():
    return [round(32768 * 2 ** ((i + 0.5) / 256)) for i in range(256)]


def lsin():
    return [0] + [round(2048 * math.log2(math.sin(2 * math.pi * q / 256))) for q in range(1, 65)]


def sinl():
    return [round(256 * math.sin(2 * math.pi * q / 256)) for q in range(65)]


def xfade():
    out = []
    for p in range(128):
        if p < 24:
            a = 0.0
        elif p >= 104:
            a = 1.0
        else:
            x = (p - 24) / 80.0
            a = x * x * (3 - 2 * x)
        out.append(round(64 * a))
    return out


PAL = {
    (0, 0): [(0.0, (70, 0, 20)), (0.3, (160, 0, 30)), (0.55, (235, 40, 0)), (0.72, (255, 130, 0)),
             (0.87, (255, 220, 40)), (1.0, (255, 255, 215))],                       # Textbook + (warm)
    (0, 1): [(0.0, (0, 10, 70)), (0.3, (0, 30, 165)), (0.55, (0, 100, 235)), (0.72, (0, 190, 240)),
             (0.87, (110, 255, 235)), (1.0, (225, 255, 255))],                      # Textbook - (cool)
    (1, 0): [(0.0, (45, 0, 45)), (0.22, (150, 0, 140)), (0.45, (255, 0, 170)), (0.65, (255, 80, 210)),
             (0.82, (255, 170, 240)), (1.0, (255, 240, 255))],                      # Neon + (magenta)
    (1, 1): [(0.0, (0, 30, 12)), (0.22, (0, 120, 40)), (0.45, (0, 215, 60)), (0.65, (120, 255, 40)),
             (0.82, (220, 255, 110)), (1.0, (250, 255, 220))],                      # Neon - (green)
}


def rgb_to_hw10(rgb):
    r, g, b = [c / 255.0 for c in rgb]
    y = 0.299 * r + 0.587 * g + 0.114 * b
    cb = (b - y) / 1.772
    cr = (r - y) / 1.402
    return (round(64 + y * 876), round(512 + cr * 896), round(512 + cb * 896))


def keys():
    """K[pal][fam][s] = (y, u, v), s = 0 .. 8 (u = s / 8)"""
    out = {}
    for (p, f), ks in PAL.items():
        row = []
        for s in range(9):
            u = s / 8.0
            for i in range(len(ks) - 1):
                if ks[i][0] <= u <= ks[i + 1][0]:
                    t = (u - ks[i][0]) / (ks[i + 1][0] - ks[i][0])
                    c = [ks[i][1][ch] + (ks[i + 1][1][ch] - ks[i][1][ch]) * t for ch in range(3)]
                    break
            row.append(rgb_to_hw10(c))
        out[(p, f)] = row
    return out


def cloud():
    return [min(255, round(255 * min(1.0, (i + 0.5) / 32.0) ** 2.5)) for i in range(32)]


def slv(name, vals, bits, n=None):
    """constant of type t_<name> : array of unsigned(bits)"""
    items = ['to_unsigned(%d, %d)' % (v, bits) for v in vals]
    return items


def main():
    o = []
    def arr(name, typ, vals, w, signed=False):
        f = 'to_signed' if signed else 'to_unsigned'
        items = ['%s(%d, %d)' % (f, v, w) for v in vals]
        s = "    constant %s : %s := (\n" % (name, typ)
        s += ",\n".join("        " + ", ".join(items[i:i + 6]) for i in range(0, len(items), 6)) + ");\n"
        o.append(s)

    o.append("    type t_u6_512  is array (0 to 511) of unsigned(5 downto 0);\n")
    o.append("    type t_u32_256 is array (0 to 255) of std_logic_vector(31 downto 0);\n")
    o.append("    type t_u16_256 is array (0 to 255) of unsigned(15 downto 0);\n")
    o.append("    type t_s16_256 is array (0 to 255) of signed(15 downto 0);\n")
    o.append("    type t_u24_256 is array (0 to 255) of std_logic_vector(23 downto 0);\n")
    o.append("    type t_u9_65   is array (0 to 64) of unsigned(8 downto 0);\n")
    arr("C_LOG9", "t_u6_512", log9(), 6)
    items = ['x"%08X"' % ((g << 23) | (gs << 18) | (a_ << 6) | as_) for (g, gs, a_, as_) in uga2()]
    o.append("    constant C_UGA : t_u32_256 := (\n" + ",\n".join("        " + ", ".join(items[i:i + 6]) for i in range(0, len(items), 6)) + ");\n")
    o.append("    type t_u16_512 is array (0 to 511) of unsigned(15 downto 0);\n")
    arr("C_EXP9", "t_u16_512", expt9(), 16)
    arr("C_FT", "t_s16_256", ftab(), 16, True)
    items = ['x"%02X%02X%02X"' % c for c in palrom()]
    o.append("    constant C_OPAL : t_u24_256 := (\n" + ",\n".join("        " + ", ".join(items[i:i + 8]) for i in range(0, len(items), 8)) + ");\n")
    arr("C_SIN8", "t_u9_65", sin8(), 9)
    o.append("    type t_u16_512b is array (0 to 511) of unsigned(15 downto 0);\n")
    kt = k4tab()
    arr("C_K4T", "t_u16_512b", [(b << 7) | iv for (b, iv, t) in kt] + [t for (b, iv, t) in kt], 16)
    rc = rung_consts()
    o.append("    type t_rn_u is array (0 to 8) of unsigned(15 downto 0);\n")
    o.append("    type t_rn_s is array (0 to 8) of signed(15 downto 0);\n")
    arr("C_RN_L", "t_rn_u", [r['l'] for r in rc], 16)
    arr("C_RN_C0", "t_rn_u", [r['c0'] * 256 for r in rc], 16)
    arr("C_RN_NS", "t_rn_u", [r['ns'] for r in rc], 16)
    arr("C_RN_LS", "t_rn_u", [r['ls'] for r in rc], 16)
    arr("C_RN_LN", "t_rn_s", [r['ln9'] for r in rc], 16, True)
    arr("C_RN_LK", "t_rn_s", [r['lk9'] for r in rc], 16, True)
    o.append("    type t_b10 is array (0 to 35) of signed(11 downto 0);\n")
    arr("C_B10", "t_b10", [v for row in b10() for v in row], 12, True)

    txt = ("-- Copyright (C) 2026 czartroniks\n-- SPDX-License-Identifier: GPL-3.0-only\n--\n"
           "-- orbital_pkg.vhd: GENERATED by orbital.py; do not edit.\n\n"
           "library ieee;\nuse ieee.std_logic_1164.all;\nuse ieee.numeric_std.all;\n\n"
           "package orbital_pkg is\n" + "".join(o) + "end package orbital_pkg;\n")
    with open(os.path.join(HERE, "orbital_pkg.vhd"), "w") as f:
        f.write(txt)


if __name__ == "__main__":
    main()
