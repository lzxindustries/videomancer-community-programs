#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
HOLOFOIL v0.1.0 (Patchbay) - build hook.  Writes holofoil_pkg.vhd next to this file (pure python: the builder
runs it with the system python3).  The integer model (.patchbay_work/rb_holofoil/imodel.py) imports this file,
so the tables have one source.

Everything that compares light with grooves runs in the log domain (1/256 octave units), so the engine needs no
multiplier:  log2 lambda_1 = log2(2200 pitch T) + log2 |w| + log2 |cos(phi - psi)|.
Package contents:
  C_HF_G     1024 x 12  0..767: G'(e, m) = -256 log2 g, g = r / sqrt(r^2 + 780^2), r = the lamp distance from the
                        lamp CORDIC's radius (leading-one exponent e = 9..14 of K r in Q.3, 7-bit mantissa m);
                        768..1023: P12 Tilt, 256 log2 T + 512, T = 0.42 + 1.25 tilt^1.2
  C_HF_LC    1024 x 10  -256 log2 |cos| over a quarter turn (bin centres), clipped at 1023 (4 octaves)
  C_HF_CODE  1024 x 6   the order / step code of lambda_1 = 2^((2048 + i + 0.5) / 256) nm: the lowest order m
                        (1..4) with 400 <= lambda_1 / m < 712 wins; code = 14 (m - 1) + step + 1, 0 = silver
  C_HF_PAL   256 x 32   Y | U | V (10 bits each, hardware convention u = Cr): index = gold (7) | sel (6..0);
                        sel 1..56 the spectral codes (order weight folded in), 64..71 the silver shades
  C_HF_SIN   256 x 16   bits 15..7: 480 sin over a quarter turn (bin centres): the lamp's orbit (120 px, Q.2)
                        and breath; bits 6..0 (entries 0..127): fish scales, the half width (Q.1) of the lower
                        scale's cap at band row p
Palette luma is pre-scaled 16/13 and capped at 940, so the output's 13/16 brings it back (white ~ 776).
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))

# stepped spectral colourizer: 14 steps over 400..712 nm (the concept prototype's table)
SPEC = [(400, (0.36, 0.10, 0.62)), (425, (0.30, 0.16, 0.86)), (450, (0.12, 0.30, 0.95)), (475, (0.05, 0.55, 0.98)),
        (495, (0.05, 0.78, 0.88)), (515, (0.10, 0.85, 0.48)), (535, (0.42, 0.90, 0.20)), (555, (0.75, 0.93, 0.15)),
        (575, (0.98, 0.90, 0.15)), (595, (1.00, 0.70, 0.12)), (615, (1.00, 0.48, 0.10)), (640, (0.98, 0.25, 0.14)),
        (665, (0.86, 0.10, 0.22)), (690, (0.58, 0.05, 0.22))]
SPEC_L = [s[0] for s in SPEC]
WM = (1.0, 0.80, 0.62, 0.48)          # order weights (orders 2..4 a little fainter, blended toward 0.16 grey)
LAM_UNIT = 1.5                        # nm per code-ROM address
KEY = (0.03, 0.03, 0.05)
GLINT = (1.0, 0.98, 0.92)
LIP = (1.0, 1.0, 1.0)


def silver_rgb(s):
    """silver shade s = 0..7: a mid metallic grey with a faint per-facet step (lifted from the concept's 0.08..0.15)."""
    v = 0.15 + 0.07 * (s + 0.5) / 8.0
    return (v, v, v * 1.08)


def step_of(lam):
    """the spectral step of a wavelength in the visible window (numpy searchsorted 'left' - 1, clipped)."""
    i = 0
    while i < len(SPEC_L) and SPEC_L[i] < lam:
        i += 1
    return min(max(i - 1, 0), len(SPEC_L) - 1)


def code_of(lam1):
    for m in (1, 2, 3, 4):
        lm = lam1 / m
        if 400.0 <= lm < 712.0:
            return 14 * (m - 1) + step_of(lm) + 1
    return 0


def spectral_rgb(code, gold):
    m = (code - 1) // 14 + 1
    st = (code - 1) % 14
    wm = WM[m - 1]
    c = SPEC[st][1]
    rgb = [ci * wm + (1 - wm) * 0.16 for ci in c]
    if gold:
        rgb = [rgb[0] * 1.0 + 0.10, rgb[1] * 0.86 + 0.06, rgb[2] * 0.55]
    return rgb


def rgb_to_hw10(rgb):
    r, g, b = [min(max(c, 0.0), 1.0) for c in rgb]
    y = 0.299 * r + 0.587 * g + 0.114 * b
    cb = (b - y) / 1.772
    cr = (r - y) / 1.402
    yy = 64 + y * 876
    yy = 64 + (yy - 64) * 16.0 / 13.0         # pre-scale for the output's 13/16
    yy = min(int(round(yy)), 940)
    return yy, int(round(512 + cr * 896)), int(round(512 + cb * 896))


K8 = 1.0
for _i in range(8):
    K8 *= math.sqrt(1.0 + 4.0 ** -_i)        # CORDIC gain after the 8 full iterations (the radius is saved there)
H_LAMP = 780.0                             # lamp height (virtual px)
ORBIT_Q2 = 480                             # orbit radius 120 px in Q.2


def g_of_index(i):
    """G' for index i < 768: e = 9 + i // 128, m = i % 128; K r (Q.3) at the bin centre."""
    e, m = 9 + i // 128, i % 128
    kr = (128 + m + 0.5) * 2.0 ** (e - 7)
    r = kr / (8.0 * K8)
    g = r / math.sqrt(r * r + H_LAMP * H_LAMP)
    return min(2047, max(0, int(round(-256.0 * math.log2(g)))))


def lt_of(i):
    t = 0.42 + 1.25 * ((i + 0.5) / 256.0) ** 1.2
    return int(round(256.0 * math.log2(t))) + 512


def hw_of(p):
    if p < 61 or p > 79:
        return 0
    oy = 160.0 - (p + 0.5)
    v = 99.2 * 99.2 - oy * oy
    return int(round(4.0 * math.sqrt(v))) if v > 0 else 0


def tables():
    g = [g_of_index(i) for i in range(768)] + [lt_of(i) for i in range(256)]
    lc = []
    for i in range(1024):
        c = math.cos(2 * math.pi * (16 * i + 8) / 65536.0)
        lc.append(min(1023, int(round(-256.0 * math.log2(c)))))
    code = [code_of(2.0 ** ((2048 + i + 0.5) / 256.0)) for i in range(1024)]
    pal = []
    for gi in range(2):
        for sel in range(128):
            if 1 <= sel <= 56:
                rgb = spectral_rgb(sel, gi)
            elif 64 <= sel <= 71:
                rgb = list(silver_rgb(sel - 64))
                if gi:
                    rgb = [rgb[0] * 1.35, rgb[1] * 1.05, rgb[2] * 0.55]
            elif sel == 72:
                rgb = list(GLINT)
            elif sel == 73:
                rgb = list(KEY)
            elif sel == 74:
                rgb = list(LIP)
            else:
                rgb = [0.0, 0.0, 0.0]
            pal.append(rgb_to_hw10(rgb))
    sin = [int(round(ORBIT_Q2 * math.sin(2 * math.pi * (i + 0.5) / 1024.0))) for i in range(256)]
    hw = [hw_of(p) for p in range(128)]
    sinhw = [(sin[i] << 7) | ((hw[i] >> 1) if i < 128 else 0) for i in range(256)]
    return dict(g=g, lc=lc, code=code, pal=pal, sin=sin, hw=hw, sinhw=sinhw)


def vhd_rom(name, typ, vals, w, per=8):
    lines = [f"    constant {name} : {typ} := ("]
    body = []
    for i in range(0, len(vals), per):
        chunk = ", ".join(f'"{v:0{w}b}"' if isinstance(v, int) else v for v in vals[i:i + per])
        body.append("        " + chunk)
    lines.append(",\n".join(body))
    lines.append("    );")
    return "\n".join(lines)


def main():
    t = tables()
    pal_words = [f'"{y:010b}{u:010b}{v:010b}00"' for (y, u, v) in t["pal"]]
    out = []
    out.append("-- Copyright (C) 2026 czartroniks")
    out.append("-- SPDX-License-Identifier: GPL-3.0-only")
    out.append("-- holofoil_pkg.vhd: generated by holofoil.py (do not edit)")
    out.append("library ieee;\nuse ieee.std_logic_1164.all;\nuse ieee.numeric_std.all;\n")
    out.append("package holofoil_pkg is")
    out.append("    type t_hf_g is array (0 to 1023) of std_logic_vector(11 downto 0);")
    out.append("    type t_hf_lc is array (0 to 1023) of std_logic_vector(9 downto 0);")
    out.append("    type t_hf_code is array (0 to 1023) of std_logic_vector(5 downto 0);")
    out.append("    type t_hf_pal is array (0 to 255) of std_logic_vector(31 downto 0);")
    out.append("    type t_hf_sin is array (0 to 255) of std_logic_vector(15 downto 0);")
    out.append(vhd_rom("C_HF_G", "t_hf_g", t["g"], 12))
    out.append(vhd_rom("C_HF_LC", "t_hf_lc", t["lc"], 10))
    out.append(vhd_rom("C_HF_CODE", "t_hf_code", t["code"], 6, 16))
    out.append(vhd_rom("C_HF_PAL", "t_hf_pal", pal_words, 32, 4))
    out.append(vhd_rom("C_HF_SIN", "t_hf_sin", t["sinhw"], 16))
    for nm, rgb in (("KEY", KEY), ("LIP", LIP), ("GLW", GLINT)):
        y, u, v = rgb_to_hw10(rgb)
        out.append(f"    constant C_HF_{nm}_Y : integer := {y};")
        out.append(f"    constant C_HF_{nm}_U : integer := {u};")
        out.append(f"    constant C_HF_{nm}_V : integer := {v};")
    out.append("end package holofoil_pkg;")
    with open(os.path.join(HERE, "holofoil_pkg.vhd"), "w") as f:
        f.write("\n".join(out) + "\n")


if __name__ == "__main__":
    main()
