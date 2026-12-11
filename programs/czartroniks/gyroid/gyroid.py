#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
GYROID v0.1.0 - build hook.  Writes gyroid_pkg.vhd next to this file (pure python: the builder runs it with the
system python3).  The integer model (.tenbit_work/rb_gyroid/imodel.py) imports the same tables, the field-engine
program and its emulator.

Package contents:
  C_GY_ROM   1024 x 16  the field engine's data ROM (also read by the term engine and the wave-table fill):
               [   0 .. 256]  sine quarter wave, s[j] = 65535 sin(90 deg (j + 0.5) / 256), s[256] = 65535
               [ 260 .. 388]  2^(-i / 128) * 65536 (i = 0: 65535), 129 entries
               [ 392 .. 616]  the K3 view walk: 25 frames x (eu, ev, w) (lattice coordinates, Q14 signed)
               [ 620 .. 763]  per (mode, facet): the field's quantile at 9 points v = 0 .. 1 (u = 0.015 + 0.97 v)
               [ 768 .. 935]  per (mode, term): h0, h1, h2 + 2048 (Q10, offset to unsigned 12 bits)
               [ 936 .. 943]  per mode: bit t = term t's phase +90 deg, bit 7 + t = term t in the small amplitude class
               [ 944 .. 975]  per (mode, facet): the wave-table gains (full, small), 0 .. 64
               [ 976 .. 983]  per mode: the light normaliser NA
  C_GY_PROG  1024 x 16  the field engine's program
  C_GY_RF    256 x 32   its register file image
  C_GY_PAL   256 x 32   the front palette {Y, U, V, 00}: index = palette (S10) & layer (2) & network (1) & mix (4)
                        (colour of the layer -> colour of the next layer, 16 steps); hardware convention (U = Cr)
  C_GY_BEH   32 x 32    the behind colours: palette & layer (3, 4 = ground) & network, darkened to 1/2
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))
TAU = 2 * math.pi
PHI = (1 + 5 ** 0.5) / 2


def _unit(v, k=1.0):
    n = math.sqrt(sum(x * x for x in v))
    return tuple(x / n * k for x in v)


QP = 1  # phase flag: +90 degrees
SURF = {   # K1 Mode: (wave vector h, phase flag, amplitude) ; amplitudes relative to the mode's largest
    "gyroid": [((1, 1, 0), 0, 1), ((1, -1, 0), 0, 1), ((0, 1, 1), 0, 1), ((0, 1, -1), 0, 1),
               ((1, 0, 1), 0, 1), ((-1, 0, 1), 0, 1)],
    "primitive": [((1, 0, 0), QP, 1), ((0, 1, 0), QP, 1), ((0, 0, 1), QP, 1)],
    "diamond": [((1, 1, 1), 0, 1), ((1, -1, 1), 0, 1), ((-1, 1, 1), 0, 1), ((1, 1, -1), 0, 1)],
    "iwp": [((1, 1, 0), QP, 1), ((1, -1, 0), QP, 1), ((0, 1, 1), QP, 1), ((0, 1, -1), QP, 1),
            ((1, 0, 1), QP, 1), ((-1, 0, 1), QP, 1)],
    # Neovius (the only 7-term surface) is replaced: the seventh sine was the first cut.  Pinwheel is a chiral
    # {210} weave (cyclic permutations of (2, +-1, 0), scaled 0.7 so its features match the others' size)
    "pinwheel": [((1.4, .7, 0), 0, 1), ((0, 1.4, .7), 0, 1), ((.7, 0, 1.4), 0, 1),
                 ((1.4, -.7, 0), 0, 1), ((0, 1.4, -.7), 0, 1), ((-.7, 0, 1.4), 0, 1)],
    "hex": [((1, 0, 0), QP, 0), ((-.5, .8660254, 0), QP, 0), ((-.5, -.8660254, 0), QP, 0), ((0, 0, 1.2247), QP, 1)],
    "checker": [((1, 1, 1), QP, 1), ((1, -1, 1), QP, 1), ((-1, 1, 1), QP, 1), ((1, 1, -1), QP, 1)],
    "quasi": [(_unit((1, PHI, 0), 1.5), QP, 1), (_unit((-1, PHI, 0), 1.5), QP, 1), (_unit((0, 1, PHI), 1.5), QP, 1),
              (_unit((0, -1, PHI), 1.5), QP, 1), (_unit((PHI, 0, 1), 1.5), QP, 1), (_unit((PHI, 0, -1), 1.5), QP, 1)],
}
MODES = ["gyroid", "primitive", "diamond", "iwp", "pinwheel", "hex", "checker", "quasi"]
NT = 6
# (mode, facet) -> (full gain, small gain) and the quantile table (computed by .tenbit_work/rb_gyroid/mkconst.py
# from the integer tables: every mode's field spans about 1,020 units)
GAINS = {   # table gains, 0 .. 64 (value = (quarter sine >> 8) x gain >> 6)
    ('gyroid', 0): (43, 43),
    ('gyroid', 1): (43, 43),
    ('primitive', 0): (43, 43),
    ('primitive', 1): (43, 43),
    ('diamond', 0): (45, 45),
    ('diamond', 1): (64, 64),
    ('iwp', 0): (32, 32),
    ('iwp', 1): (32, 32),
    ('pinwheel', 0): (28, 28),
    ('pinwheel', 1): (32, 32),
    ('hex', 0): (44, 37),
    ('hex', 1): (48, 40),
    ('checker', 0): (32, 32),
    ('checker', 1): (33, 33),
    ('quasi', 0): (22, 22),
    ('quasi', 1): (23, 23),
}
QTAB = {
    ('gyroid', 0): [-490, -380, -259, -133, -4, 125, 251, 372, 484],
    ('gyroid', 1): [-421, -308, -208, -104, -4, 96, 200, 301, 414],
    ('primitive', 0): [-440, -237, -147, -74, -1, 72, 144, 235, 439],
    ('primitive', 1): [-362, -195, -118, -58, -2, 55, 115, 192, 361],
    ('diamond', 0): [-454, -316, -213, -108, -2, 104, 210, 312, 450],
    ('diamond', 1): [-514, -368, -231, -113, -2, 109, 227, 365, 510],
    ('iwp', 0): [-256, -219, -172, -119, -62, 0, 96, 263, 625],
    ('iwp', 1): [-233, -173, -134, -97, -58, -5, 87, 217, 503],
    ('pinwheel', 0): [-428, -210, -133, -67, -2, 62, 127, 205, 422],
    ('pinwheel', 1): [-405, -197, -122, -61, -3, 55, 116, 192, 400],
    ('hex', 0): [-361, -256, -165, -84, -21, 40, 132, 261, 518],
    ('hex', 1): [-333, -221, -143, -78, -19, 37, 120, 229, 458],
    ('checker', 0): [-425, -194, -89, -30, -2, 26, 85, 191, 421],
    ('checker', 1): [-355, -166, -80, -19, -2, 14, 76, 162, 350],
    ('quasi', 0): [-327, -173, -105, -52, -3, 45, 99, 167, 321],
    ('quasi', 1): [-281, -148, -89, -44, -3, 38, 83, 142, 274],
}

# ---------------------------------------------------------------------------------------------------------------
# Palettes (S10): network A / network B, four layers near -> far, then the ground
# ---------------------------------------------------------------------------------------------------------------
PAL = {
    "ember": ([(1.0, 0.95, 0.66), (1.0, 0.58, 0.14), (0.86, 0.17, 0.33), (0.36, 0.13, 0.58)], (0.03, 0.015, 0.08)),
    "glacier": ([(0.94, 1.0, 1.0), (0.40, 0.88, 0.94), (0.10, 0.48, 0.84), (0.11, 0.19, 0.57)], (0.01, 0.02, 0.07)),
    "rose": ([(1.0, 0.93, 0.93), (1.0, 0.55, 0.68), (0.78, 0.16, 0.52), (0.34, 0.10, 0.50)], (0.04, 0.01, 0.07)),
    "moss": ([(0.97, 1.0, 0.72), (0.55, 0.88, 0.28), (0.06, 0.58, 0.44), (0.05, 0.25, 0.40)], (0.01, 0.03, 0.06)),
}
PSETS = [("ember", "glacier"), ("rose", "moss")]


def rgb_to_hw10(rgb, lscale=16 / 13):
    r, g, b = rgb
    y = 0.299 * r + 0.587 * g + 0.114 * b
    cb, cr = (b - y) / 1.772, (r - y) / 1.402
    yy = min(940, int(round(64 + y * 876 * lscale)))
    uu = max(0, min(1023, int(round(512 + cr * 896))))      # hardware convention: U register = Cr
    vv = max(0, min(1023, int(round(512 + cb * 896))))
    return yy, uu, vv


def word(yuv):
    y, u, v = yuv
    return (y << 22) | (u << 12) | (v << 2)


def layer_cols(name, k):
    cols, gnd = PAL[name]
    col = cols[k]
    nxt = cols[k + 1] if k < 3 else tuple(c * 0.45 + g * 0.55 for c, g in zip(cols[k], gnd))
    return col, nxt


def pal_rom():
    out = []
    for i in range(256):
        ps, k, net, e = i >> 7, (i >> 5) & 3, (i >> 4) & 1, i & 15
        col, nxt = layer_cols(PSETS[ps][net], k)
        out.append(word(rgb_to_hw10(tuple(c + (n - c) * e / 15 for c, n in zip(col, nxt)))))
    return out


def beh_rom():
    out = []
    for i in range(32):
        ps, k, net = i >> 4, (i >> 1) & 7, i & 1
        if k >= 4:
            rgb = PAL[PSETS[ps][0]][1]
        else:
            rgb = tuple(c * 0.5 for c in PAL[PSETS[ps][net]][0][k])
        out.append(word(rgb_to_hw10(rgb)))
    return out


def beh16_rom():
    """The behind colours packed Y6 U5 V5 (block RAM, 256 deep: entries 0 .. 31 used)."""
    out = []
    for w in beh_rom():
        y, u, v = (w >> 22) & 1023, (w >> 12) & 1023, (w >> 2) & 1023
        out.append(((y >> 4) << 10) | ((u >> 5) << 5) | (v >> 5))
    return out + [0] * (256 - len(out))


def ground(ps):
    return rgb_to_hw10(PAL[PSETS[ps][0]][1])


# ---------------------------------------------------------------------------------------------------------------
# The K3 view walk: [001] -> [011] -> [111] -> [112], equal thirds of the knob; eu = w x [100] normalised, ev = w x eu
# ---------------------------------------------------------------------------------------------------------------
LEGS = [((0, 0, 1), (0, 1, 1)), ((0, 1, 1), (1, 1, 1)), ((1, 1, 1), (1, 1, 2))]
NFR = 25


def _norm(v):
    n = math.sqrt(sum(x * x for x in v))
    return tuple(x / n for x in v)


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def frame(a):
    """a in 0..1 -> (eu, ev, w) unit vectors in lattice coordinates (unspun)."""
    d = min(max(a, 0.0), 1.0) * 3
    leg = min(int(d), 2)
    f = d - leg
    p, q = _norm(LEGS[leg][0]), _norm(LEGS[leg][1])
    om = math.acos(max(-1.0, min(1.0, sum(x * y for x, y in zip(p, q)))))
    w = tuple((math.sin((1 - f) * om) * x + math.sin(f * om) * y) / math.sin(om) for x, y in zip(p, q))
    w = _norm(w)
    eu = _norm(_cross(w, (1.0, 0.0, 0.0)))
    ev = _cross(w, eu)
    return eu, ev, w


def s16(v):
    return v & 0xFFFF


def data_rom():
    rom = [0] * 1024
    for j in range(256):
        rom[j] = int(round(65535 * math.sin(math.pi / 2 * (j + 0.5) / 256)))
    rom[256] = 65535
    for i in range(129):
        rom[260 + i] = min(65535, int(round(65536 * 2.0 ** (-i / 128))))
    for n in range(NFR):
        eu, ev, w = frame(n / (NFR - 1))
        for c, val in enumerate(eu + ev + w):
            rom[392 + 9 * n + c] = s16(int(round(val * 16384)))
    for mi, m in enumerate(MODES):
        for f in (0, 1):
            for k, q in enumerate(QTAB[(m, f)]):
                rom[620 + (mi * 2 + f) * 9 + k] = s16(q)
            gf, gs = GAINS[(m, f)]
            rom[GN0 + (mi * 2 + f) * 2] = gf
            rom[GN0 + (mi * 2 + f) * 2 + 1] = gs
        rom[NA0 + mi] = NA[mi]
        terms = SURF[m]
        flags = 0
        for t in range(NT):
            if t < len(terms):
                h, ph, amp = terms[t]
                hv = [int(round(x * 1024)) for x in h]
            else:
                hv, ph, amp = [0, 0, 0], 0, 1
            flags |= (ph << t) | ((1 - amp) << (7 + t))
            for c in range(3):
                rom[768 + (mi * NT + t) * 3 + c] = hv[c] + 2048          # offset: an unsigned multiplier
        rom[FL0 + mi] = flags
    return rom


# ---------------------------------------------------------------------------------------------------------------
# The field engine: a 16-bit accumulator machine (after tomogram's), run once per field.  It starts at the end of
# the zone work (term engine, table fill) and runs on through the next field (it stalls whenever the line engine
# owns the register file); everything it computes is consumed at the NEXT zone start.
#   instruction = op(5) & n(6) & k(5);  ACC (32-bit signed), PR (50-bit signed product), RF 128 x 32 (block RAM,
#   the engine addresses 0 .. 63), data ROM 1024 x 16, program 1024 x 16.
#   LD n / ST n / ADD n / SUB n (ACC - R) / RSB n (R - ACC) / MIN n / MAX n (signed)
#   LDI imm11 (sign-extended) / AND imm11 (zero-extended) / ADDI / RSBI / MINI / MAXI imm11 (sign-extended)
#   SHL k / SAR k (serial)   SARV n: ACC >>= R[n] & 63
#   MUL n: PR = ACC x (R[n] & 0x3FFFF)   MULI imm11 (unsigned)   MRD k: ACC = low 32 bits of (PR >> k)
#   ROM: ACC = ROM[ACC & 1023] (zero-extended)   RDR n k: ACC = ROM[(R[n] + k) & 1023] sign-extended
#   CTL n: ACC = control input n     END
#   SETP: P = ACC & 255   LDX k: ACC = RF[P + k]   STX k: RF[P + k] = ACC   JNZ imm10: jump if ACC /= 0
# ---------------------------------------------------------------------------------------------------------------
OPS = dict(NOP=0, LD=1, ST=2, ADD=3, SUB=4, RSB=5, MIN=6, MAX=7, LDI=8, AND=9, SHL=10, SAR=11, RDR=12,
           MUL=13, MRD=14, ROM=15, SARV=16, CTL=17, SETP=18, END=19, ADDI=20, RSBI=21, MINI=22, MAXI=23, MULI=24,
           LDX=25, STX=26, JNZ=27)
CTLS = dict(g2=0, g3=1, g4=2, g5=3, g6=4, gp=5, md=6, sw=7, xs=8, ys=9, x0=10, ncl=11, bank=12, db=13, sh=14)
GL0 = 224      # the glided knobs K2 .. K6, P12 (Q3, persistent; the engine eases them once a field)
KDEF = [815, 630, 57, 200, 1023, 512]   # TOML defaults (gyroid.vhd C_DEF_*)
# register file map (engine-visible 0 .. 63): V vectors and scalars at fixed addresses
RV = {'E1': 0, 'E2': 3, 'EV': 6, 'O': 9, 'WZ': 12}          # 5 vectors x 3 components (words 0 .. 14)
SCAL = ['m', 'h0', 'kcf', 'laf', 'lbf', 'l0', 'lmax', 'bf', 'gmin', 'shg', 'gf', 'gs', 'flg', 'cls']
RS0 = 16                                                     # scalars at 16 .. 29
TERM0 = 64     # line-engine bank 0: per term t at 64 + 4t: inc1, inc2, b, seed; bank 1 at 128 + 4t
DRIFT0 = 200   # per term t: the drift phase (field engine only)


class Asm:
    def __init__(self):
        self.code = []
        self.regs = {}
        self.init = {}
        for k, a in RV.items():
            for c in range(3):
                self.regs['%s%d' % (k, c)] = a + c
        for i, s in enumerate(SCAL):
            self.regs[s] = RS0 + i
        self.nxt = 32

    def const(self, v):
        key = 'c%d' % v
        if key not in self.regs:
            self.regs[key] = self.nxt
            self.init[self.nxt] = v
            self.nxt += 1
        return key

    def reg(self, name):
        if name not in self.regs:
            self.regs[name] = self.nxt
            self.nxt += 1
        assert self.nxt <= 64, "register file full"
        return name

    def op(self, o, n=0, k=0):
        self.code.append((OPS[o] << 11) | ((n & 63) << 5) | (k & 31))

    def r(self, name):
        if isinstance(name, int):
            return self.regs[self.const(name)]
        return self.regs[self.reg(name)]

    def LD(self, a): self.op('LD', self.r(a))
    def ST(self, a): self.op('ST', self.r(a))

    def _imm(self, o, a, lo=-1024, hi=1023):
        v = a & 2047
        self.op(o, v >> 5, v & 31)

    def ADD(self, a):
        if isinstance(a, int) and -1024 <= a <= 1023: self._imm('ADDI', a)
        else: self.op('ADD', self.r(a))

    def SUB(self, a):
        if isinstance(a, int) and -1023 <= a <= 1024: self._imm('ADDI', -a)
        else: self.op('SUB', self.r(a))

    def RSB(self, a):             # ACC = a - ACC (no RSB in the engine: through the temporary 'tr')
        self.ST('tr')
        if isinstance(a, int): self.LDI(a)
        else: self.LD(a)
        self.SUB('tr')

    def MIN(self, a):
        if isinstance(a, int) and -1024 <= a <= 1023: self._imm('MINI', a)
        else: self.op('MIN', self.r(a))

    def MAX(self, a):
        if isinstance(a, int) and -1024 <= a <= 1023: self._imm('MAXI', a)
        else: self.op('MAX', self.r(a))

    def MUL(self, a):
        if isinstance(a, int) and 0 <= a <= 2047: self._imm('MULI', a)
        else: self.op('MUL', self.r(a))

    def LDI(self, a):
        if -1024 <= a <= 1023: self._imm('LDI', a)
        else: self.LD(a)

    def AND(self, a): assert 0 <= a <= 2047; self._imm('AND', a)
    def SHL(self, k):
        if k: self.op('SHL', 0, k)
    def SAR(self, k):
        if k: self.op('SAR', 0, k)
    def MRD(self, k): self.op('MRD', 0, k)
    def SARV(self, a): self.op('SARV', self.r(a))
    def SETP(self): self.op('SETP')
    def LDX(self, k): self.op('LDX', 0, k)
    def STX(self, k): self.op('STX', 0, k)
    def label(self): return len(self.code)
    def JNZ(self, target): assert 0 <= target < 1024; self.op('JNZ', target >> 5, target & 31)
    def ROM(self): self.op('ROM')
    def RDR(self, a, k): self.op('RDR', self.r(a), k)
    def CTL(self, a): self.op('CTL', CTLS[a])
    def END(self): self.op('END')


# per-field motion steps (60 fields a second)
DZ = 23302          # drift: Q24 cycles of the unit lattice per field, one cell in 12 s
DPT = 38            # turn sway phase step, Q16 turns per field (29 s)
DPA = 27            # axis sway (41 s)
AMP_T = 728         # +-4 degrees of turn (Q16 turns)
AMP_A = 12          # +-12 counts of K3
LC_LO, LC_HI = 22881, 37162     # log2 of the cell, Q12: 48 .. 540 virtual px
# light normaliser per mode: NA = 5.478 / norm x 4096, norm = 1.6 x rms slope x cell / 1020 (mkconst.py)
NORM = {"gyroid": 2.36, "primitive": 1.06, "diamond": 2.57, "iwp": 1.60, "pinwheel": 2.05, "hex": 1.39,
        "checker": 1.76, "quasi": 1.65}
NA = [int(round(5.478 / NORM[m] * 4096)) for m in MODES]
FL0, GN0, NA0 = 936, 944, 976


def program():
    a = Asm()
    # registers: the frame and the turn live in the scalar slots until the scalars are written (16 .. 28)
    for i, nm in enumerate(['u0', 'u1', 'u2', 'v0', 'v1', 'v2', 'w0', 'w1', 'w2', 'sn', 'cs', 'kx', 'ky']):
        a.regs[nm] = RS0 + i
    for nm, at in (('md', 15), ('mf', 30), ('qb', 31)):
        a.regs[nm] = at

    def alias(new, old):
        a.regs[new] = a.regs[a.reg(old)]

    def big(v):                  # ACC = v (any 22-bit constant) without a register
        hi, lo = v >> 11, v & 2047
        if hi == 0:
            if v < 1024:
                a.LDI(v)
            else:
                a.LDI(v >> 1); a.SHL(1); a.ADD(v & 1)
            return
        if lo >= 1024:
            hi, lo = hi + 1, lo - 2048
        a.LDI(hi); a.SHL(11)
        if lo:
            a.ADD(lo)

    def sinpar(src, amp):        # ACC = (w (32768 - |w|) >> 13) x amp >> 15, w = R[src] as signed 16 bits
        a.LD(src); a.SHL(16); a.SAR(16); a.ST('t0'); a.RSB(0); a.MAX('t0'); a.ST('t1')
        big(32768); a.SUB('t1'); a.ST('t1')
        a.LD('t0'); a.MUL('t1'); a.MRD(13); a.MUL(amp); a.MRD(15)

    def exp2n(src_frac, dst):    # R[dst] = 2^(-f / 4096) Q16 for f = R[src_frac] in 0 .. 4096
        a.LD(src_frac); a.SAR(5); a.ADD(260); a.ST('t0'); a.ROM(); a.ST('t1')
        a.LD('t0'); a.ADD(1); a.ROM(); a.SUB('t1'); a.ST('t2')
        a.LD(src_frac); a.AND(31); a.ST('t3'); a.LD('t2'); a.MUL('t3'); a.MRD(5); a.ADD('t1'); a.ST(dst)

    def quant(usrc, dst):        # R[dst] = the field value below which a fraction R[usrc] / 1024 lies
        a.LD(usrc); a.SUB(15); a.MAX(0); a.MUL(1056); a.MRD(10); a.MIN(1023); a.ST('t0')       # v (Q7) 0 .. 8
        a.SAR(7); a.ADD('qb'); a.ST('t1'); a.LD('t0'); a.AND(127); a.ST('t2')
        a.RDR('t1', 1); a.ST('t3'); a.RDR('t1', 0); a.ST('t4'); a.RSB('t3')
        a.MUL('t2'); a.MRD(7); a.ADD('t4'); a.ST(dst)

    def step(src, thr):          # ACC = (R[src] >> 8 >= thr)
        a.LD(src); a.SAR(8); a.SUB(thr); a.SAR(31); a.ADD(1)

    def loop(n, body):           # body() run n times (t7 = the counter)
        a.LDI(n); a.ST('t7')
        top = a.label()
        body()
        a.LD('t7'); a.ADD(-1); a.ST('t7'); a.JNZ(top)

    for i, d in enumerate(KDEF):
        a.init[GL0 + i] = d * 8

    def knob(i):                 # ACC = glided knob i (Q3)
        a.LDI(GL0); a.SETP(); a.LDX(i)

    # ---- glides: g += (8 k - g) >> sh when |8 k - g| >> db (K6: db + 1) is not zero (sh 3, db 4; sims: 0, 0)
    a.CTL('db'); a.ST('t5'); a.CTL('sh'); a.ST('t6'); a.LDI(GL0); a.SETP()
    for i, cn in enumerate(['g2', 'g3', 'g4', 'g5', 'g6', 'gp']):
        a.CTL(cn); a.SHL(3); a.ST('t0'); a.LDX(i); a.RSB('t0'); a.ST('t1')
        a.RSB(0); a.MAX('t1'); a.SARV('t5')
        if cn == 'g6':
            a.SAR(1)
        jz = a.label(); a.JNZ(0)
        a.LDI(0); a.ST('t1')
        tgt = a.label(); a.code[jz] = (OPS['JNZ'] << 11) | tgt
        a.LD('t1'); a.SARV('t6'); a.ST('t1'); a.LDX(i); a.ADD('t1'); a.STX(i)
    # ---- motion phases (persistent)
    a.LD('pt'); a.ADD(DPT); a.ST('pt'); a.LD('pa'); a.ADD(DPA); a.ST('pa')
    # ---- scale: lc = log2 of the cell (virtual px), Q12
    knob(0); a.MUL(1785); a.MRD(10); a.ST('t0'); big(LC_LO); a.ADD('t0'); a.ST('lc')
    a.SAR(12); a.ST('li'); a.SHL(12); a.RSB('lc'); a.ST('lf')
    exp2n('lf', 'ex')
    # Kx = xs ex >> (li - 3) = 2^20 / (cell in real px); Ky = ys ex >> (li + 4) = 2^20 / (cell in real lines)
    a.LD('li'); a.SUB(3); a.ST('t4'); a.ADD(7); a.ST('t5')
    a.CTL('xs'); a.ST('xs'); a.MUL('ex'); a.MRD(0); a.SARV('t4'); a.ST('kx')
    a.CTL('ys'); a.MUL('ex'); a.MRD(0); a.SARV('t5'); a.ST('ky')
    # ---- K3 view (+ sway): lerp in the 25-frame table (P = component)
    sinpar('pa', AMP_A); a.ST('t6'); knob(1); a.SAR(3); a.ADD('t6'); a.MAX(0); a.MIN(1023)
    a.MUL(24); a.MRD(0); a.ST('t5'); a.AND(1023); a.ST('fr')
    a.LD('t5'); a.SAR(10); a.MUL(9); a.MRD(0); a.ADD(392); a.ST('fb')
    a.LDI(0); a.ST('t6')

    def lerp():
        a.RDR('fb', 9); a.ST('t1'); a.RDR('fb', 0); a.ST('t2'); a.RSB('t1')
        a.MUL('fr'); a.MRD(10); a.ADD('t2'); a.ST('t3')
        a.LD('t6'); a.SETP(); a.ADD(1); a.ST('t6'); a.LD('t3'); a.STX(RS0)
        a.LD('fb'); a.ADD(1); a.ST('fb')
    loop(9, lerp)
    # ---- K4 turn (+ sway): sin / cos with the offset trick (P = 0: sin of th, 1: of th + 1/4 turn)
    sinpar('pt', AMP_T); a.ST('t6'); knob(2); a.SHL(3); a.ADD('t6'); a.ST('th')
    a.LDI(0); a.ST('t6')

    def sincos():                # RF[25 + P] = 65536 + 65535 sin(2 pi th / 65536 + P / 4 turn)
        a.LD('t6'); a.SHL(14); a.ADD('th')
        a.SHL(16); a.SAR(16); a.ST('t0'); a.RSB(0); a.MAX('t0'); a.ST('t1')      # t0 = w, t1 = |w|
        big(32768); a.SUB('t1'); a.MIN('t1'); a.ST('t2'); a.SAR(6); a.ST('t3'); a.ROM(); a.ST('t4')
        a.LD('t3'); a.ADD(1); a.ROM(); a.SUB('t4'); a.ST('t5'); a.LD('t2'); a.AND(63); a.ST('t1')
        a.LD('t5'); a.MUL('t1'); a.MRD(6); a.ADD('t4'); a.ST('t5')                            # |sin| Q16
        a.LD('t0'); a.SAR(31); a.RSB(0); a.ST('t1'); a.LD('t5'); a.MUL('t1'); a.MRD(0); a.SHL(1)  # 2 |s| if w < 0
        a.RSB('t5'); a.ST('t5'); big(65536); a.ADD('t5'); a.ST('t5')
        a.LD('t6'); a.SETP(); a.ADD(1); a.ST('t6'); a.LD('t5'); a.STX(RS0 + 9)
    loop(2, sincos)
    # ---- the per-pixel / per-line vectors, the seed vector, the drift vector (P = component)
    a.CTL('x0'); a.ST('x0'); a.CTL('ncl'); a.ST('ncl'); a.LDI(0); a.ST('t6')

    def vec():
        a.LD('t6'); a.SETP()
        # eu' = cos eu + sin ev ; ev' = cos ev - sin eu   (Q14)
        a.LDX(RS0); a.ST('t3'); a.LDX(RS0 + 3); a.ST('t4')                     # u, v
        a.LD('t3'); a.MUL('cs'); a.MRD(16); a.ST('t0'); a.LD('t4'); a.MUL('sn'); a.MRD(16); a.ADD('t0')
        a.SUB('t3'); a.SUB('t4'); a.ST('t1')
        a.LD('t4'); a.MUL('cs'); a.MRD(16); a.ST('t0'); a.LD('t3'); a.MUL('sn'); a.MRD(16); a.RSB('t0')
        a.SUB('t4'); a.ADD('t3'); a.ST('t2')
        # a = eu' Kx >> 10 (Q24 cycles / px), b = ev' Ky >> 10 (Q24 cycles / line)
        a.LD('t1'); a.MUL('kx'); a.MRD(10); a.ST('t3')
        a.LD('t2'); a.MUL('ky'); a.MRD(10); a.STX(RV['EV']); a.ST('t2')
        # layer step: w / 6 cycles (Q24): E1 = a + d, E2 = a - 3 d
        a.LDX(RS0 + 6); a.MUL(1365); a.MRD(3); a.ST('t4'); a.ADD('t3'); a.STX(RV['E1'])
        a.LD('t4'); a.SHL(1); a.ADD('t4'); a.RSB('t3'); a.STX(RV['E2'])
        # seed at (0, 0): -(x0 a + ncl2 b / 2)
        a.LD('t3'); a.MUL('x0'); a.MRD(0); a.ST('t5'); a.LD('t2'); a.MUL('ncl'); a.MRD(1); a.ADD('t5')
        a.RSB(0); a.STX(RV['O'])
        # drift per field along w
        a.LDX(RS0 + 6); a.MUL(DZ >> 4); a.MRD(10); a.STX(RV['WZ'])
        a.LD('t6'); a.ADD(1); a.ST('t6')
    loop(3, vec)
    # ---- thresholds from P12 through the quantile table (early registers reused)
    alias('p', 'fr'); alias('fl', 'fb'); alias('fs', 'th'); alias('ut', 'x0'); alias('tt', 'ncl')
    alias('tb', 'ex'); alias('q0', 'li'); alias('sg', 'lf')
    knob(5); a.SAR(3); a.ST('p'); a.MIN(512); a.MUL(410); a.MRD(9); a.ADD(102); a.ST('fl')
    a.LD('p'); a.SUB(512); a.MAX(0); a.MUL(451); a.MRD(9); a.ADD('fl'); a.ST('fl')          # fill, Q10
    a.CTL('sw'); a.AND(1); a.ST('sg')                                                         # 1 = Single
    a.LD('fl'); a.SAR(1); a.ST('t0'); a.MUL('sg'); a.MRD(0); a.ADD('t0'); a.ST('fs')
    a.CTL('md'); a.ST('md'); a.SHL(1); a.ST('t0'); a.CTL('sw'); a.SAR(2); a.AND(1); a.ADD('t0'); a.ST('mf')
    a.MUL(9); a.MRD(0); a.ADD(620); a.ST('qb')
    big(1024); a.SUB('fs'); a.ST('ut')
    quant('ut', 'tt')
    quant('fs', 'tb')
    a.RDR('qb', 0); a.ST('q0')
    a.LD('tt'); a.ADD('tb'); a.SAR(1); a.ST('t5')                                             # double: mid
    a.LD('tt'); a.SUB('tb'); a.SHL(1); a.ST('t6')                                             # double: 4 x half gap
    a.LD('q0'); a.SUB('t5'); a.MUL('sg'); a.MRD(0); a.ADD('t5'); a.ST('m')
    a.LD('tt'); a.SUB('q0'); a.SHL(2); a.SUB('t6'); a.MUL('sg'); a.MRD(0); a.ADD('t6'); a.MAX(0); a.ST('h0')

    def tofloat(src, th0, up, n, mbits, dst):
        """R[dst] = m | e << 8 with m = R[src] >> e: e = number of thresholds th0, th0 * 2^(+-1), ... passed."""
        a.LDI(0); a.ST('t5'); big(th0); a.ST('t4')

        def body():
            if up:
                a.LD(src); a.SUB('t4')                     # R >= th
            else:
                a.LD('t4'); a.SUB(src)                     # th >= R
            a.SAR(31); a.ADD(1); a.ADD('t5'); a.ST('t5')
            a.LD('t4'); (a.SHL(1) if up else a.SAR(1)); a.ST('t4')
        loop(n, body)
        if up:
            a.LD(src); a.SARV('t5')
        else:
            a.LDI(mbits); a.SUB('t5'); a.ST('t4'); a.LD(src); a.SARV('t4')
        a.ST('t4'); a.LD('t5'); a.SHL(8); a.ADD('t4'); a.ST(dst)
    # ---- camera gain: K6 x the closing offset (x 3 for Osc), as m (6 bits) << e
    alias('kc', 'x0')
    a.CTL('sw'); a.SAR(4); a.AND(1); a.SHL(1); a.ADD(1); a.ST('t0')
    knob(4); a.SAR(3); a.MUL('h0'); a.MRD(10); a.MUL('t0'); a.MRD(0); a.ST('kc')
    tofloat('kc', 64, True, 9, 0, 'kcf')
    # ---- light: the real cell (log) L = lc - log2(xs / 2); la = K5 cell NA / 2^22, lb = K5 NA 149 / 2^24
    alias('lr', 'fr'); alias('na', 'fb'); alias('k5', 'th'); alias('la', 'ncl'); alias('lb', 'ex')
    a.LD('xs'); a.SUB(2); a.ST('t0'); a.RSB(2); a.MUL('t0'); a.MRD(0); a.MUL(348); a.MRD(0); a.ST('t1')
    a.LD('t0'); a.SHL(11); a.ADD('t1'); a.RSB('lc'); a.ST('lr')
    a.SAR(12); a.ST('t7'); a.SHL(12); a.RSB('lr'); a.ST('t6'); big(4096); a.SUB('t6'); a.ST('lf')   # 4096 - frac
    a.LD('t7'); a.RSB(21); a.ST('t7')
    exp2n('lf', 'li')                                                                         # 2^(frac - 1) Q16
    a.LD('md'); a.ADD(NA0 - 1023); a.ADD(1023); a.ROM(); a.ST('na')
    big(4095); a.ST('t6')
    knob(3); a.SAR(3); a.ST('k5'); a.MUL('li'); a.MRD(16); a.MUL('na'); a.MRD(0)
    a.SARV('t7'); a.MIN('t6'); a.ST('la')
    a.LD('k5'); a.MUL('na'); a.MRD(0); a.MUL(149); a.MRD(24); a.MIN('t6'); a.ST('lb')
    tofloat('la', 667, False, 7, 11, 'laf')     # 1-bit mantissa: the light weight is a shift (x 3 from the proto's 1999: a bolder K5)
    tofloat('lb', 1999, False, 7, 9, 'lbf')
    a.LD('k5'); a.MUL(27); a.MRD(12); a.ST('l0')
    a.LD('k5'); a.ADD(32); a.SAR(6); a.ST('lmax')
    # ---- band fade from the real cell: 0 at 90 px, 16 at 180 px (log)
    a.LD('lr'); a.SAR(8); a.SUB(104); a.MAX(0); a.MIN(16); a.ST('bf')
    # ---- line-store shift from the cell in real lines (96 / 48 / 24)
    step('ky', 43); a.ST('t0'); step('ky', 85); a.ADD('t0'); a.ST('t0'); step('ky', 171); a.ADD('t0')
    a.ST('shg')
    a.LDI(6); a.ST('gmin')
    a.LD('mf'); a.SHL(1); a.ADD(GN0); a.ST('t0'); a.ROM(); a.ST('gf'); a.LD('t0'); a.ADD(1); a.ROM(); a.ST('gs')
    a.CTL('sw'); a.AND(15); a.ST('flg')
    # ---- per-term outputs into the free bank (loop over the 7 terms):
    #      inc1 = h.E1, inc2 = h.E2, b = h.EV (P = bank + 4t), drift += h.WZ (P = 200 + t), seed = h.O + drift + phase
    alias('hp', 'fr'); alias('fw', 'fb'); alias('wp', 'th'); alias('dp', 'x0'); alias('h0r', 'ncl')
    alias('h1r', 'ex'); alias('h2r', 'li'); alias('S0', 'lc'); alias('S1', 'xs'); alias('S2', 'lf')
    alias('S3', 'mf'); alias('S4', 'qb')
    for vb, sn in ((0, 'S0'), (3, 'S1'), (6, 'S2'), (12, 'S3'), (9, 'S4')):
        names = {0: 'E1', 3: 'E2', 6: 'EV', 9: 'O', 12: 'WZ'}[vb]
        a.LD(names + '0'); a.ADD(names + '1'); a.ADD(names + '2'); a.SHL(1); a.ST(sn)
    a.CTL('bank'); a.ST('wp'); a.LDI(DRIFT0); a.ST('dp')
    a.LD('md'); a.MUL(3 * NT); a.MRD(0); a.ADD(768); a.ST('hp')          # the mode's 6 x 3 wave-vector words
    a.LD('md'); a.ADD(FL0); a.ROM(); a.ST('fw'); a.SAR(7); a.ST('cls')

    def dot(name, sn):
        a.LD(name + '0'); a.MUL('h0r'); a.MRD(10); a.ST('t0')
        a.LD(name + '1'); a.MUL('h1r'); a.MRD(10); a.ADD('t0'); a.ST('t0')
        a.LD(name + '2'); a.MUL('h2r'); a.MRD(10); a.ADD('t0'); a.SUB(sn)

    def term():
        a.RDR('hp', 0); a.ST('h0r'); a.RDR('hp', 1); a.ST('h1r'); a.RDR('hp', 2); a.ST('h2r')
        a.LD('wp'); a.SETP()
        dot('E1', 'S0'); a.STX(0)
        dot('E2', 'S1'); a.STX(1)
        dot('EV', 'S2'); a.STX(2)
        dot('WZ', 'S3'); a.ST('t1'); a.LD('dp'); a.SETP(); a.LDX(0); a.ADD('t1'); a.STX(0); a.ST('t1')
        dot('O', 'S4'); a.ADD('t1'); a.ST('t1'); a.LD('fw'); a.AND(1); a.SHL(22); a.ADD('t1'); a.ST('t1')
        a.LD('wp'); a.SETP(); a.ADD(4); a.ST('wp'); a.LD('t1'); a.STX(3)
        a.LD('hp'); a.ADD(3); a.ST('hp'); a.LD('dp'); a.ADD(1); a.ST('dp'); a.LD('fw'); a.SAR(1); a.ST('fw')
    loop(NT, term)
    a.END()
    return a


def run_field(rf, ctl, rom=None, prog=None):
    """Emulate one run of the field engine.  rf: list of 256 ints (32-bit signed), modified in place.
    ctl: dict of control inputs by CTLS name.  Returns the clock count (states as in gyroid.vhd p_cpu)."""
    rom = rom or data_rom()
    prog = prog or prog_rom()
    s32 = _s32
    acc, pr, pc, clk, pp = 0, 0, 0, 0, 0
    cv = [0] * 16
    for k, v in ctl.items():
        cv[CTLS[k]] = v
    while True:
        ir = prog[pc]; pc += 1
        op, n, k = ir >> 11, (ir >> 5) & 63, ir & 31
        imm = ir & 2047
        simm = imm - 2048 if imm & 1024 else imm
        clk += 6
        if op in (20, 21, 22, 23):
            b = simm
        elif op == 25:
            b = rf[(pp + k) & 255]
        else:
            b = rf[n]
        if op in (1, 25): acc = b
        elif op == 2: rf[n] = acc
        elif op == 26: rf[(pp + k) & 255] = acc
        elif op in (3, 20): acc = s32(acc + b)
        elif op == 4: acc = s32(acc - b)
        elif op in (5, 21): acc = s32(b - acc)
        elif op in (6, 22):
            if acc - b >= 0: acc = b
        elif op in (7, 23):
            if acc - b < 0: acc = b
        elif op == 8: acc = simm
        elif op == 9: acc = acc & imm
        elif op == 10: acc = s32(acc << k); clk += k + 1
        elif op == 11: acc = acc >> k; clk += k + 1
        elif op == 16:
            sh = rf[n] & 63; acc = acc >> sh; clk += sh + 1
        elif op == 12:
            v = rom[((rf[n] & 1023) + k) & 1023]; acc = v - 65536 if v & 32768 else v; clk += 4
        elif op == 15: acc = rom[acc & 1023]; clk += 4
        elif op == 13: pr = acc * (rf[n] & 0x3FFFF); clk += 19
        elif op == 24: pr = acc * imm; clk += 19
        elif op == 14: acc = s32(pr >> k); pr >>= k; clk += k + 1
        elif op == 17: acc = cv[n]
        elif op == 18: pp = acc & 255
        elif op == 27:
            if acc != 0: pc = imm & 1023
        elif op == 19: return clk
        elif op == 0: pass
        else: raise ValueError(op)


PROG = None


def get_prog():
    global PROG
    if PROG is None:
        PROG = program()
    return PROG


def rf_image():
    p = get_prog()
    img = [0] * 256
    for n, v in p.init.items():
        img[n] = v & 0xFFFFFFFF
    return img


def prog_rom():
    p = get_prog()
    assert len(p.code) <= 1024, len(p.code)
    return p.code + [OPS['END'] << 11] * (1024 - len(p.code))


def _s32(v):
    v &= 0xFFFFFFFF
    return v - (1 << 32) if v >> 31 else v


def vhd_table(name, depth, width, vals):
    lines = ["    type %s is array (0 to %d) of std_logic_vector(%d downto 0);" % ("t_" + name.lower(), depth - 1, width - 1),
             "    constant %s : %s := (" % (name, "t_" + name.lower())]
    items = ['x"%0*X"' % ((width + 3) // 4, v & ((1 << width) - 1)) for v in vals]
    for i in range(0, len(items), 16):
        lines.append("        " + ", ".join(items[i:i + 16]) + ("," if i + 16 < len(items) else ""))
    lines.append("    );")
    return "\n".join(lines)


def main():
    parts = ["-- Generated by gyroid.py -- DO NOT EDIT.",
             "library ieee;", "use ieee.std_logic_1164.all;", "use ieee.numeric_std.all;", "",
             "package gyroid_pkg is",
             vhd_table("C_GY_ROM", 1024, 16, data_rom()),
             vhd_table("C_GY_PROG", 1024, 16, prog_rom()),
             vhd_table("C_GY_RF", 256, 32, rf_image()),
             vhd_table("C_GY_PAL", 256, 32, pal_rom()),
             vhd_table("C_GY_BEH", 32, 32, beh_rom()),
             vhd_table("C_GY_BEH16", 256, 16, beh16_rom()),
             "end package gyroid_pkg;", ""]
    with open(os.path.join(HERE, "gyroid_pkg.vhd"), "w") as f:
        f.write("\n".join(parts))


if __name__ == "__main__":
    main()
