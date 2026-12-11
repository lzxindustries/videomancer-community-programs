#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
TOMOGRAM v0.1.0 - build hook.  Writes tomogram_pkg.vhd next to this file (pure python: the builder runs it with
the system python3).  The integer model (.tenbit_work/rb_tomogram/imodel.py) imports the same tables.

Package contents:
  C_TG_PAL   1024 x 32  the palette ROM {Y, U, V, 00}, hardware convention (U register = Cr, V register = Cb),
                        luma pre-scaled 16/13 for the shell's 13/16 output scale (capped at 940).
                        index = palette (S10) & invert (S9) & render (S7) & payload(7):
                          base  payload = r(3) & aq(2) & g(1) & sb(1)   aq > 0: hole of level r + 1 at alpha aq / 3,
                                g = ghost tint (the removed matter's next level is not drawn), sb = relief shadow
                          matter payload = xxx & 00 & 0 & 0
                          line  payload = e(2) & s8(1) & 00 & 1 & ef(1)   e = edge level - 1 (3 = levels 4..8),
                                ef = the wall faces the light (relief: ink / dimmed); else highlight / bright
  C_TG_SIN   256 x 16   sin(i / 255 * 90 deg) * 65535 (quarter wave, linear interpolation in the sequencer)
  C_TG_EXP   256 x 16   2^(-i / 256) * 65536 (i = 0: 65535)
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))
GHOST = 0.25
SHADE = 0.70


def hexrgb(s):
    return tuple(int(s[i:i + 2], 16) for i in (0, 2, 4))


PALS = {
    # (palette, void): matter, holes by level 1..8, ink line, highlight, Lines colours by level 1..4+, Lines ground
    (0, 0): dict(matter='c9d0d9', hole=['0e1630', '1b3c86', '0b5c4c', '6c1634', '3a3274', '0e5266', '5a2a5a', '24406a'],
                 ink='060912', hi='f4f8ff', lines=['f2f6fb', '9fc0ff', '7fe0c0', 'ff9fb8'], ground='05070d'),
    (0, 1): dict(matter='101520', hole=['a9b9d6', '7fa8e8', '6fd0b0', 'e890a8', 'b0a0f0', '80d8e8', 'e0b0e0', 'a8c0e8'],
                 ink='e8eef6', hi='ffffff', lines=['f2f6fb', '9fc0ff', '7fe0c0', 'ff9fb8'], ground='05070d'),
    (1, 0): dict(matter='0a0c22', hole=['5e0a1c', 'a81c10', 'e05a0c', 'f6a828', 'ffe48a', 'fff6c8', 'fffbe6', 'ffffff'],
                 ink='ffd27a', hi='fff6d8', lines=['fff2c0', 'ffc860', 'ff8a30', 'ff5a40'], ground='05060e'),
    (1, 1): dict(matter='f0a030', hole=['12081a', '2a0c20', '4a1020', '701818', '962a10', 'b8480c', 'd06a10', 'e08a20'],
                 ink='1a0610', hi='fff0c0', lines=['fff2c0', 'ffc860', 'ff8a30', 'ff5a40'], ground='05060e'),
}


def rgb_to_hw10f(rgb):
    r, g, b = [c / 255.0 for c in rgb]
    y = 0.299 * r + 0.587 * g + 0.114 * b
    cb, cr = (b - y) / 1.772, (r - y) / 1.402
    return (64 + y * 876, 512 + cr * 896, 512 + cb * 896)


def word(rgb):
    y, u, v = rgb_to_hw10f(rgb)
    y2 = 64 + (y - 64) * 16.0 / 13.0
    y2 = int(round(min(940, max(64, y2))))
    u = int(round(min(1023, max(0, u))))
    v = int(round(min(1023, max(0, v))))
    return (y2 << 22) | (u << 12) | (v << 2)


def mix(a, b, t):
    return tuple(x + (y - x) * t for x, y in zip(a, b))


DEPTH = [0.42, 0.58, 0.70, 0.80, 0.88, 0.94, 1.0, 1.0]     # relief: hole tone by level (the big holes deepest)


def entry(pal, void, s7, payload):
    """payload = s8(6) & r(5:3) & on(2) & g(1) & sb(0) for a hole (on = 1); matter: on = 0, g = 0;
    a line: s8(6) & 0 & e(4:3) & 0 & 1 & ef(0)"""
    P = PALS[(pal, void)]
    m = hexrgb(P['matter'])
    gnd = hexrgb(P['ground'])
    s8 = (payload >> 6) & 1
    on = (payload >> 2) & 1
    g = (payload >> 1) & 1
    sb = payload & 1
    if on == 0 and g == 1:                                   # a line
        e = (payload >> 3) & 3
        if s7 == 0:
            return hexrgb(P['hi']) if (s8 and not sb) else hexrgb(P['ink'])
        lc = hexrgb(P['lines'][e])
        return mix((0, 0, 0), lc, 0.35) if (s8 and sb) else lc
    if on == 0:                                              # matter
        return m if s7 == 0 else mix(gnd, m, 0.45 if void else 0.14)
    r = (payload >> 3) & 7
    c = hexrgb(P['hole'][r])
    if g:
        c = mix(c, m, GHOST)
    if s8:
        c = mix((0, 0, 0), c, DEPTH[r])
    if sb:
        c = mix(c, (0, 0, 0), SHADE)
    if s7:
        fill = 0.6 if sb else (0.45 if void else (0.35 if s8 else 0.14))
        c = mix(gnd, c, fill)
    return c


def pal_rom():
    out = []
    for i in range(1024):
        pal, void, s7, payload = (i >> 9) & 1, (i >> 8) & 1, (i >> 7) & 1, i & 127
        out.append(word(entry(pal, void, s7, payload)))
    return out


def sin_rom():
    return [min(65535, int(round(65535 * math.sin(i / 255.0 * math.pi / 2)))) for i in range(256)]


def exp_rom():
    return [min(65535, int(round(65536 * 2.0 ** (-i / 256.0)))) for i in range(256)]


# ---------------------------------------------------------------------------------------------------------------
# The field engine: a 16-bit accumulator machine run once per field in the vertical blanking zone.
#   instruction = op(5) & n(6) & k(5);  ACC (32-bit signed), PR (50-bit signed product), RF 64 x 32 (block RAM,
#   constants preloaded), program 512 x 16 (block RAM).
#   LD n / ST n / ADD n / SUB n (ACC - R) / RSB n (R - ACC) / MIN n / MAX n (signed)
#   LDI imm11 (n & k, sign-extended) / AND imm11 (zero-extended)
#   SHL k / SAR k (serial) / SARV n (by R[n] & 31)
#   MUL n: PR = ACC x (R[n] & 0x3FFFF)   MRD k: ACC = low 32 bits of (PR >> k) (arithmetic)
#   SIN / EXP: ACC = ROM[ACC & 255]       CTL n: ACC = control input n     OUT n: port n = ACC     END
# ---------------------------------------------------------------------------------------------------------------
OPS = dict(NOP=0, LD=1, ST=2, ADD=3, SUB=4, RSB=5, MIN=6, MAX=7, LDI=8, AND=9, SHL=10, SAR=11, SARV=12,
           MUL=13, MRD=14, SIN=15, EXP=16, CTL=17, OUT=18, END=19, ADDI=20, RSBI=21, MINI=22, MAXI=23, MULI=24)
CTLS = dict(g2=0, g3=1, g4=2, g5=3, g6=4, gp=5, psl=6, ptl=7, pph=8, xs=9, ys=10, rc=11, sd=12, csum=13,
            bias=14, lm=15, ax=16, ay=17, az=18)
PORTS = dict(du0=0, du1=1, du2=2, dv0=3, dv1=4, dv2=5, o0=6, o1=7, o2=8, f0=9, f1=10, f2=11, e12f=12, meank=13,
             pxy=14, pz=15, l0=16, dd=17)
BK = [11, 11, 10, 10, 10, 9, 9, 9]


class Asm:
    def __init__(self):
        self.code = []
        self.regs = {}
        self.init = {}

    def const(self, v):
        key = 'c%d' % v
        if key not in self.regs:
            self.regs[key] = len(self.regs)
            self.init[self.regs[key]] = v
        return key

    def reg(self, name):
        if name not in self.regs:
            self.regs[name] = len(self.regs)
        return name

    def op(self, o, n=0, k=0):
        self.code.append((OPS[o] << 11) | ((n & 63) << 5) | (k & 31))

    def r(self, name):
        if isinstance(name, int):
            return self.regs[self.const(name)]
        return self.regs[self.reg(name)]

    def __getattr__(self, o):
        if o not in OPS:
            raise AttributeError(o)
        def f(a=None):
            if o in ('LD', 'ST', 'SARV'):
                self.op(o, self.r(a))
            elif o in ('ADD', 'SUB', 'RSB', 'MIN', 'MAX', 'MUL'):
                if isinstance(a, int) and o != 'SUB' and (-1024 <= a < 1024 if o != 'MUL' else 0 <= a < 2048):
                    v = a & 2047
                    self.op({'ADD': 'ADDI', 'RSB': 'RSBI', 'MIN': 'MINI', 'MAX': 'MAXI', 'MUL': 'MULI'}[o], v >> 5, v & 31)
                elif isinstance(a, int) and o == 'SUB' and -1024 < a <= 1024:
                    v = (-a) & 2047
                    self.op('ADDI', v >> 5, v & 31)
                else:
                    self.op(o, self.r(a))
            elif o in ('LDI', 'AND'):
                v = a & 2047
                self.op(o, v >> 5, v & 31)
            elif o in ('SHL', 'SAR'):
                if a:
                    self.op(o, 0, a)
            elif o == 'MRD':
                self.op(o, 0, a)
            elif o == 'CTL':
                self.op(o, CTLS[a])
            elif o == 'OUT':
                self.op(o, PORTS[a])
            else:
                self.op(o)
        return f


def program():
    a = Asm()
    a.const(0)
    # camera mean: mean8 = min(255, csum x rc >> 24); meanK = mean8 x (g6 >> 8)
    a.CTL('rc'); a.ST('t0'); a.CTL('csum'); a.MUL('t0'); a.MRD(24); a.MIN(255); a.ST('t1')
    a.CTL('g6'); a.SAR(8); a.ST('t0'); a.LD('t1'); a.MUL('t0'); a.MRD(0); a.OUT('meank')
    # slice: tri = min(psl, 65535 - psl); sl = (g2 >> 3) + ((16384 - tri) x 171 >> 14)
    a.CTL('psl'); a.ST('t0'); a.LD(65535); a.SUB('t0'); a.MIN('t0'); a.RSB(16384); a.MUL(171); a.MRD(14)
    a.ST('t0'); a.CTL('g2'); a.SAR(3); a.ADD('t0'); a.ST('sl')

    def sinpar(ctl, amp):        # (w x (32768 - |w|) >> 13) x amp >> 15, w = the phase as signed 16 bits
        a.CTL(ctl); a.SHL(16); a.SAR(16); a.ST('t0'); a.RSB(0); a.MAX('t0'); a.RSB(32768); a.ST('t1')
        a.LD('t0'); a.MUL('t1'); a.MRD(13); a.MUL(amp); a.MRD(15)
    # tilt: tl = clamp((g3 >> 3) + sway, 0, 1023); thq = tl x 19949 >> 9 (Q16 of 90 deg; 1023 = 54.7 deg)
    sinpar('ptl', 61); a.ST('t0'); a.CTL('g3'); a.SAR(3); a.ADD('t0'); a.MAX(0); a.MIN(1023)
    a.MUL(19949); a.MRD(9); a.ST('thq')
    # in-plane sway: phq = 10923 + sway (15 deg +- 6 deg)
    sinpar('pph', 4369); a.ADD(10923); a.ST('phq')

    def sinq(src, neg, dst):     # quarter-wave sine, linear interpolation
        a.LD(src)
        if neg:
            a.RSB(65535)
        a.ST('t3'); a.SHL(8); a.SUB('t3'); a.ST('t0'); a.SAR(16); a.SIN(); a.ST('t1')
        a.LD('t0'); a.SAR(16); a.ADD(1); a.SIN(); a.SUB('t1'); a.ST('t2')
        a.LD('t0'); a.SAR(8); a.AND(255); a.ST('t3'); a.LD('t2'); a.MUL('t3'); a.MRD(8); a.ADD('t1'); a.ST(dst)
    sinq('thq', False, 'b'); sinq('thq', True, 'a'); sinq('phq', False, 'sp'); sinq('phq', True, 'cp')
    a.LD('cp'); a.ADD('sp'); a.SAR(1); a.ST('P'); a.LD('cp'); a.SUB('sp'); a.SAR(1); a.ST('Q')
    # zoom: lz8 = (g4 x 1218 >> 13) - bias (Q8 octaves); Zi = 2^(-lz8 / 256) (Q16)
    a.CTL('bias'); a.ST('t0'); a.CTL('g4'); a.MUL(1218); a.MRD(13); a.SUB('t0'); a.ST('lz8')
    a.SAR(8); a.ADD(2); a.ST('t1'); a.LD('lz8'); a.AND(255); a.EXP(); a.SHL(2); a.SARV('t1'); a.ST('Zi')
    a.MUL(15534); a.MRD(10); a.ST('t2')
    a.MUL('P'); a.MRD(16); a.ST('Pz'); a.LD('t2'); a.MUL('Q'); a.MRD(16); a.ST('Qz')
    # Uv = (Qz + aPz, aPz - Qz, -sqrt2 bPz), Vv = (aQz - Pz, Pz + aQz, -sqrt2 bQz) per virtual px / line
    a.LD('Pz'); a.MUL('a'); a.MRD(16); a.ST('t0'); a.ADD('Qz'); a.ST('U0'); a.LD('t0'); a.SUB('Qz'); a.ST('U1')
    a.LD('Pz'); a.MUL('b'); a.MRD(16); a.MUL(92682); a.MRD(16); a.RSB(0); a.ST('U2')
    a.LD('Qz'); a.MUL('a'); a.MRD(16); a.ST('t0'); a.SUB('Pz'); a.ST('V0'); a.LD('t0'); a.ADD('Pz'); a.ST('V1')
    a.LD('Qz'); a.MUL('b'); a.MRD(16); a.MUL(92682); a.MRD(16); a.RSB(0); a.ST('V2')
    # steps: dU = Uv x xs / 2, dV = Vv x ys >> 8
    a.CTL('xs'); a.ST('xs'); a.CTL('ys'); a.ST('ys')
    for i in range(3):
        a.LD('U%d' % i); a.MUL('xs'); a.MRD(1); a.OUT('du%d' % i)
        a.LD('V%d' % i); a.MUL('ys'); a.MRD(8); a.OUT('dv%d' % i)
    # origin: O = anchor + sigma n - X0 Uv - 540 Vv; sigma n = (sl Zi) x (b / sqrt2, b / sqrt2, a) >> 12
    a.LD('b'); a.MUL(46341); a.MRD(16); a.ST('t1')
    a.LD('sl'); a.MUL('Zi'); a.MRD(0); a.ST('t3'); a.MUL('t1'); a.MRD(12); a.ST('Pz'); a.LD('t3'); a.MUL('a'); a.MRD(12); a.ST('Qz')
    a.CTL('sd'); a.MUL(240); a.MRD(0); a.RSB(960); a.ST('xs')
    for i, (ax, nn) in enumerate((('ax', 'Pz'), ('ay', 'Pz'), ('az', 'Qz'))):
        a.CTL(ax); a.ST('t0'); a.LD(178956971); a.MUL('t0'); a.MRD(0); a.ADD(nn); a.ST('t1')
        a.LD('U%d' % i); a.MUL('xs'); a.MRD(0); a.ST('t2'); a.LD('V%d' % i); a.MUL(540); a.MRD(0); a.ADD('t2'); a.RSB('t1'); a.OUT('o%d' % i)
    # the cut: e5 = (g5 >> 3) - 512; eps = min(e5, 0) x 2458 >> 10 + max(e5, 0) x 1478 >> 10 (Q12 cell units)
    a.CTL('g5'); a.SAR(3); a.SUB(512); a.ST('t0'); a.MIN(0); a.MUL(2458); a.MRD(10); a.ST('t1')
    a.LD('t0'); a.MAX(0); a.MUL(1478); a.MRD(10); a.ADD('t1'); a.OUT('e12f')
    # depth: D12 = (20890 + gp x 2768 >> 9 + lz8 x 5814 >> 8) >> 10 (twelfths of a level; zoom adds 0.75
    # level per factor 3); dd = D12 - 6
    a.LD('lz8'); a.MUL(5814); a.MRD(8); a.ST('t0'); a.CTL('gp'); a.MUL(2768); a.MRD(9); a.ADD('t0'); a.ADD(20890)
    a.SAR(10); a.SUB(6); a.OUT('dd')
    # log2 of the x / y pixel size at level 0 (Q8): L0 = 3565 - lz8 + lm (lm = log2 of the mode's coarser
    # sampling step in virtual px: 0 at 1080p, 150 at 720p, 256 at 1080i, up to 551 at 480i field rows)
    a.CTL('lm'); a.ST('t0'); a.LD('lz8'); a.RSB(3565); a.ADD('t0'); a.OUT('l0')
    a.END()
    return a


PROG = program()


def rf_image():
    img = [0] * 64
    assert len(PROG.regs) <= 64, len(PROG.regs)
    for n, v in PROG.init.items():
        img[n] = v & 0xFFFFFFFF
    return img


def prog_rom():
    assert len(PROG.code) <= 512, len(PROG.code)
    return PROG.code + [OPS['NOP'] << 11] * (512 - len(PROG.code))


def _s32(v):
    v &= 0xFFFFFFFF
    return v - (1 << 32) if v >> 31 else v


def run_field(ctl):
    """emulate the field engine: ctl = dict of control inputs; returns (ports dict, clocks)"""
    sinr, expr = sin_rom(), exp_rom()
    rf = rf_image()
    rf = [_s32(v) for v in rf]
    acc, pr = 0, 0
    ports = {}
    clk = 0
    cv = [0] * 32
    for nm, idx in CTLS.items():
        cv[idx] = ctl.get(nm, 0)
    for w in PROG.code:
        o, n, k = w >> 11, (w >> 5) & 63, w & 31
        imm = (n << 5) | k
        clk += 6
        if o == OPS['LD']: acc = rf[n]
        elif o == OPS['ST']: rf[n] = acc
        elif o == OPS['ADD']: acc = _s32(acc + rf[n])
        elif o == OPS['SUB']: acc = _s32(acc - rf[n])
        elif o == OPS['RSB']: acc = _s32(rf[n] - acc)
        elif o == OPS['MIN']: acc = min(acc, rf[n])
        elif o == OPS['MAX']: acc = max(acc, rf[n])
        elif o == OPS['LDI']: acc = imm - 2048 if imm >> 10 else imm
        elif o == OPS['AND']: acc = acc & imm
        elif o == OPS['SHL']: acc = _s32(acc << k); clk += k
        elif o == OPS['SAR']: acc = acc >> k; clk += k
        elif o == OPS['SARV']: acc = acc >> (rf[n] & 31); clk += rf[n] & 31
        elif o == OPS['MUL']: pr = acc * (rf[n] & 0x3FFFF); clk += 37
        elif o == OPS['MRD']: acc = _s32(pr >> k); clk += k
        elif o == OPS['SIN']: acc = sinr[acc & 255]; clk += 2
        elif o == OPS['EXP']: acc = expr[acc & 255]; clk += 2
        elif o == OPS['CTL']: acc = cv[n]
        elif o == OPS['OUT']: ports[n] = acc
        elif o == OPS['ADDI']: acc = _s32(acc + (imm - 2048 if imm >> 10 else imm))
        elif o == OPS['RSBI']: acc = _s32((imm - 2048 if imm >> 10 else imm) - acc)
        elif o == OPS['MINI']: acc = min(acc, imm - 2048 if imm >> 10 else imm)
        elif o == OPS['MAXI']: acc = max(acc, imm - 2048 if imm >> 10 else imm)
        elif o == OPS['MULI']: pr = acc * imm; clk += 37
        elif o == OPS['END']: break
    return ports, clk


def vhd_table(name, depth, width, vals):
    lines = ["    type %s is array (0 to %d) of std_logic_vector(%d downto 0);" % ("t_" + name.lower(), depth - 1, width - 1),
             "    constant %s : %s := (" % (name, "t_" + name.lower())]
    items = ['x"%0*X"' % ((width + 3) // 4, v) for v in vals]
    for i in range(0, len(items), 16):
        lines.append("        " + ", ".join(items[i:i + 16]) + ("," if i + 16 < len(items) else ""))
    lines.append("    );")
    return "\n".join(lines)


def main():
    parts = ["-- Generated by tomogram.py -- DO NOT EDIT.",
             "library ieee;", "use ieee.std_logic_1164.all;", "use ieee.numeric_std.all;", "",
             "package tomogram_pkg is",
             vhd_table("C_TG_PAL", 1024, 32, pal_rom()),
             vhd_table("C_TG_SIN", 256, 16, sin_rom()),
             vhd_table("C_TG_EXP", 256, 16, exp_rom()),
             vhd_table("C_TG_PROG", 512, 16, prog_rom()),
             vhd_table("C_TG_RF", 64, 32, rf_image()),
             '    constant C_TG_K : std_logic_vector(31 downto 0) := x"%08X";' % word((0, 0, 0)),
             "end package tomogram_pkg;", ""]
    with open(os.path.join(HERE, "tomogram_pkg.vhd"), "w") as f:
        f.write("\n".join(parts))


if __name__ == "__main__":
    main()
