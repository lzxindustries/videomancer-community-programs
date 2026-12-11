#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
CAUSTIC v0.1.1 (Patchbay) - build hook.  Writes caustic_pkg.vhd next to this file (pure python: the builder runs
it with the system python3).  The integer model (.patchbay_work/rb_caustic/imodel.py) imports this file and runs
the same microprogram through Engine, so the per-field and per-line arithmetic has one source.

Package contents:
  C_CA_ROM  1024 x 16   the engine's one ROM: 0 .. 767 the microprogram (PROGRAM below), 768 .. 1023 its table
                        (TAB, read through OUT ADR / IN ROM and by the table builder): 0 .. 127 a quarter sine sin(pi/2 (i + 0.5) / 128) x 4095 (the table
                        builder's: the half wave folds onto it), 128 .. 144 a quarter sine for the engine (16 steps,
                        Q15), 145 .. 208 2^(i/64) (Q14), 209 .. 242 the Sloped bottom's log profile (Q6)
  C_CA_RFI   256 x 32   the engine's register file at power-up (knob glides at the TOML defaults, constants)
  C_CA_PAL   256 x 32   the colourizers: Y | U | V (10 bits each, hardware convention u = Cr); address
                        water (Blue / Gold) | darkening (4) | colour index (32: 0 .. 6 the bare net, 7 .. 16 the
                        camera ladder, 17 .. 25 the Mosaic tiles, 26 .. 27 its strands)

The engine is Hardline flute's (as kikuchi): a 37-bit accumulator, a 256 x 32 register file, one adder, a serial
18 x 18 signed multiplier (ACC(17:0) x operand) and a serial right shift; micro-op = 4-bit opcode + 12-bit operand.
Started at every vblank zone, it runs the field part (glides, LFOs, wind, period, chop, depth, speed, the wave
vectors, tiles, the floor bend, the table coefficients, line 0's values), starts the table builder, then loops
once per line (WAIT for the line start; next line's phases, tile row and, Sloped, the bottom's g and offset).
OUT targets (operand 4..0):
   0 ADR    TAB address                 1..4  KX0..3  phase step a pixel (Q16 turns)
   5..8 PY0..3 next line's start phases  9 TKX   tile step a pixel (Q16 tiles)
  10 TX0    tile x at the line start (8.16)   11 TY  next line's tile y (8.16)
  12 BEND1  c11 | c12 << 8 (8-bit fields, |c| < 64)     13 BEND2  c21 | c22 << 8
  14 CC01   cA0 | cA1 << 12 (< 2048)      15 CC23   cA2 | cA3 << 12
  16 GO     start the table builder       17 GOFF   next line's g (11..0) | offset (22..12)
  18 HW     grout core half widths x, y (11..0, 23..12)   19 CAM   camera gain (7..0)
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))

# ---------------------------------------------------------------------------------------------------------
# the wave set (the hardware's: constants chosen for cheap shift-adds; the concept's is 0/116/239/47 degrees)
# ---------------------------------------------------------------------------------------------------------
CR = [(64, 0), (-37, 64), (-40, -72), (128, 128)]     # (cos d / r, sin d / r) x 64: wave i's k / k1 (frame of wave 1)
LAM1 = 500.0                                          # wave 1's wavelength at Period x 1 (virtual px)
PH0 = [0.3, 2.1, 4.0, 5.3]                             # start phases (radians, the concept's)
DISP = [1.0, -0.8, 1.2, -1.1]                          # direction x rate of each wave (the concept's)
LAMS = [LAM1 * 64.0 / math.hypot(*c) for c in CR]      # 500, 433, 388.6, 176.8
MV = [int(round(1024 * math.sqrt(LAMS[0] / l) * d)) for l, d in zip(LAMS, DISP)]   # deep-water rates, Q10
RIV = (0.8, 2.0)                                       # River: wave space x (along the flow) and y scales
KAPPA = 38.4                                           # floor bend: 0.3 tile a turn of slope (x 128)

# ---------------------------------------------------------------------------------------------------------
# the engine ROM
# ---------------------------------------------------------------------------------------------------------
QSA = 0            # 128 words: sin(pi/2 (i + 0.5) / 128) x 4095 (the builder)
SINA = 128         # 17 words: sin(pi/2 i / 16), Q15
NSIN = 16
EXPA = 145         # 64 words: 2^(i/64), Q14
LGA = 209          # 34 words: -64 log2(max(0.08 + 2.5 t^1.6, 0.25)), t = i / 32 (the last repeated)


def lg_profile(t):
    return -math.log2(max(0.08 + 2.5 * t ** 1.6, 0.25))


def tab_rom():
    t = [0] * 256
    for i in range(128):
        t[QSA + i] = int(round(4095 * math.sin(math.pi / 2 * (i + 0.5) / 128)))
    for i in range(NSIN + 1):
        t[SINA + i] = min(int(round(32768 * math.sin(math.pi / 2 * i / NSIN))), 32767)
    for i in range(64):
        t[EXPA + i] = int(round(16384 * 2 ** (i / 64.0)))
    for i in range(34):
        t[LGA + i] = int(round(64 * lg_profile(min(i, 32) / 32.0))) & 0xFFFF
    assert LGA + 34 <= 256
    return t


TAB = tab_rom()

# ---------------------------------------------------------------------------------------------------------
# colourizers (from the concept's "night" and "sunset" ladders)
# ---------------------------------------------------------------------------------------------------------
LIFT = 1.07        # a little brighter for the output conditioning's 13/16 luma
NET = {0: [(0.01, 0.03, 0.10), (0.02, 0.10, 0.28), (0.02, 0.26, 0.52), (0.04, 0.50, 0.78), (0.30, 0.80, 0.94),
           (0.75, 0.97, 1.00), (1.00, 1.00, 0.95)],
       1: [(0.13, 0.04, 0.15), (0.30, 0.06, 0.25), (0.55, 0.10, 0.30), (0.82, 0.25, 0.22), (0.95, 0.52, 0.20),
           (0.99, 0.80, 0.42), (1.00, 0.97, 0.80)]}
LAD8 = {0: [(0.01, 0.03, 0.10), (0.02, 0.09, 0.26), (0.03, 0.20, 0.45), (0.04, 0.36, 0.66), (0.10, 0.56, 0.82),
            (0.38, 0.80, 0.93), (0.76, 0.95, 0.98), (1.00, 1.00, 0.95)],
        1: [(0.08, 0.02, 0.09), (0.24, 0.05, 0.22), (0.46, 0.08, 0.30), (0.70, 0.17, 0.27), (0.88, 0.38, 0.20),
            (0.97, 0.62, 0.24), (0.99, 0.84, 0.48), (1.00, 0.97, 0.84)]}
TILE = {0: [(0.02, 0.06, 0.22), (0.05, 0.36, 0.70), (0.78, 0.88, 0.92)],
        1: [(0.26, 0.06, 0.20), (0.80, 0.36, 0.18), (0.96, 0.86, 0.66)]}
TSHADE = (0.84, 0.95, 1.06)                    # Mosaic: the net's dim shading of a tile (bands 0-1, 2-3, 4)
KEY = (0.02, 0.04, 0.07)                       # the keyer's and the grout's dark
DARK = (0.0, 0.35, 0.75, 0.92)                 # darkening levels: none, edge, line core, dense / grout core


def ladder10(pal):
    lad = LAD8[pal]
    out = []
    for k in range(10):
        x = k * (len(lad) - 1) / 9.0
        i = min(int(x), len(lad) - 2)
        f = x - i
        out.append(tuple(a + (b - a) * f for a, b in zip(lad[i], lad[i + 1])))
    return out


def colours(pal):
    """the 28 colours of one water set, in index order (rgb 0..1)."""
    cs = list(NET[pal]) + ladder10(pal)
    for tl in range(3):
        for sh in range(3):
            cs.append(tuple(min(1.0, c * TSHADE[sh]) for c in TILE[pal][tl]))
    cs += [NET[pal][5], NET[pal][6]]
    assert len(cs) == 28
    return cs


def rgb_to_hw10(r, g, b):
    """rgb 0..1 -> (y10, u10 = Cr, v10 = Cb) BT.601, the hardware register convention."""
    y = 0.299 * r + 0.587 * g + 0.114 * b
    cb = (b - y) / 1.772
    cr = (r - y) / 1.402
    yy = int(round(64 + y * 876)); uu = int(round(512 + cr * 896)); vv = int(round(512 + cb * 896))
    return max(64, min(1019, yy)), max(4, min(1019, uu)), max(4, min(1019, vv))


def pal_rgb(pal, dark, idx):
    cs = colours(pal)
    c = cs[min(idx, 27)]
    k = DARK[dark]
    return tuple(a * (1 - k) + b * k for a, b in zip(c, KEY))


def pal_word(rgb, lift=LIFT):
    r, g, b = (min(1.0, c * lift) for c in rgb)
    y, u, v = rgb_to_hw10(r, g, b)
    return (y << 20) | (u << 10) | v


def pal_rom():
    out = []
    for pal in (0, 1):
        for dark in range(4):
            for idx in range(32):
                out.append(pal_word(pal_rgb(pal, dark, idx)))
    return out


PAL = pal_rom()

# ---------------------------------------------------------------------------------------------------------
# micro-assembler (Hardline flute's)
# ---------------------------------------------------------------------------------------------------------
OPC = dict(LD=0, ADD=1, SUB=2, MUL=3, LDI=4, ADDI=5, SUBI=6, MULI=7, ST=8, IN=9, OUT=10, SHR=11, SKIP=12,
           JMP=13, CALL=14, SPC=15)
INS = dict(K1=0, K2=1, K3=2, K4=3, K5=4, K6=5, SW=6, P12=7, YS=8, XS=9, ROM=11, W=12, ZERO=15)
CONDS = dict(LT=0, RIV=1, MOS=2, SLO=3, SD=4, GE=8, NRIV=9, NMOS=10, NSLO=11, NSD=12)
OUTS = dict(ADR=0, KX0=1, KX1=2, KX2=3, KX3=4, PY0=5, PY1=6, PY2=7, PY3=8, TKX=9, TX0=10, TY=11, BEND1=12,
            BEND2=13, CC01=14, CC23=15, GO=16, GOFF=17, HW=18, CAM=19)


class Asm:
    def __init__(self):
        self.code = []
        self.labels = {}
        self.regs = {}
        self.init = {}

    def reg(self, name, init=0):
        if name not in self.regs:
            self.regs[name] = len(self.regs)
            assert len(self.regs) <= 256
            self.init[name] = init
        return self.regs[name]

    def label(self, name):
        assert name not in self.labels, name
        self.labels[name] = len(self.code)

    def emit(self, op, arg=0):
        self.code.append((op, arg))

    def __getattr__(self, op):
        if op in ("LD", "ADD", "SUB", "MUL", "ST"):
            return lambda r: self.emit(op, self.reg(r))
        if op in ("LDI", "ADDI", "SUBI", "MULI"):
            def f(i):
                assert -2048 <= i <= 2047, i
                self.emit(op, i & 0xFFF)
            return f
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
        if op == "WAIT":
            return lambda: self.emit("SPC", 2)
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


# ---------------------------------------------------------------------------------------------------------
# the microprogram
# ---------------------------------------------------------------------------------------------------------
DEFAULTS = dict(k1=57, k2=409, k3=512, k4=300, k5=620, k6=1023, p12=460)
Q32 = 1 << 32
QT = 1 << 30
WOB = int(round(6.0 / 360.0 * Q32 / 32768))            # wind sway: sin (Q15) x WOB = +-6 degrees
WR1 = int(round(Q32 / (23.0 * 59.94)))                 # LFO rates: wind sway 23 s, gusts 37 s
WR2 = int(round(Q32 / (37.0 * 59.94)))
HOLD = 96                                              # knob glide rests within 1.5 counts (pot noise)
DSD = 22528                                            # SD: Depth capped at 5.5 (finer filigree sparkles)
# the squeeze reads the curvature as T / 2 = 0.6367 x (D W 512 / sum) sin: g and the offset follow
G0 = 326                                               # flat g = 0.6367 x 512
GL0 = 534                                              # Sloped g = 2^((534 + lg) / 64) (= 0.634 x 2^(9 + lg / 64))
OFF0 = 267                                             # 288 - 32 log2(1 / 0.6367)


def PROGRAM():
    a = Asm()
    D = DEFAULTS
    for n, k in (('1', 'k1'), ('2', 'k2'), ('3', 'k3'), ('4', 'k4'), ('5', 'k5'), ('6', 'k6'), ('p', 'p12')):
        a.reg('a' + n, D[k] * 64)
    a.reg('l1', 0); a.reg('l2', 0)
    for i in range(4):
        a.reg('ph%d' % i, int(round(PH0[i] / (2 * math.pi) * Q32)) & 0xFFFFFFFF)
    C = a.const

    a.JMP('main')

    # ---- SIN: ACC = 32768 sin(2 pi t / 2^32), t = ACC (stored, so taken mod 2^32): fold to a quarter, a 16-step
    #      table with linear interpolation, the sign applied on the way out (no nested calls)
    a.label('SIN')
    a.ST('st'); a.LDI(1); a.ST('ng'); a.LD('st'); a.SKIP('LT'); a.JMP('sp0')
    a.ADD(C(QT)); a.ADD(C(QT)); a.ST('st'); a.LDI(-1); a.ST('ng')
    a.label('sp0')
    a.LD('st'); a.SUB(C(QT)); a.SKIP('GE'); a.JMP('sp1')
    a.LD(C(QT)); a.SUB('st'); a.ADD(C(QT)); a.ST('st')
    a.label('sp1')
    a.LD('st'); a.SHR(10); a.ST('x0'); a.SHR(16); a.ST('si'); a.ADDI(SINA); a.OUT('ADR'); a.IN('ROM'); a.ST('s0')
    a.LD('si'); a.ADDI(SINA + 1); a.OUT('ADR'); a.IN('ROM'); a.SUB('s0'); a.ST('sd')
    a.LD('si'); a.MUL(C(65536)); a.ST('x1'); a.LD('x0'); a.SUB('x1')
    a.MUL('sd'); a.SHR(16); a.ADD('s0'); a.MUL('ng'); a.RET()

    # ---- EXPV: ACC = EXP[L & 63] 2^(L >> 6) / 16384 = 2^(L / 64), L = ACC >= 0
    a.label('EXPV')
    a.ST('x0'); a.SHR(6); a.ST('x1'); a.MULI(64); a.ST('x2'); a.LD('x0'); a.SUB('x2'); a.ADDI(EXPA)
    a.OUT('ADR'); a.IN('ROM'); a.ST('x2')
    a.label('exl')
    a.LD('x1'); a.SUBI(14); a.SKIP('LT'); a.JMP('exu')
    a.LD('x2'); a.SHR(1); a.ST('x2'); a.LD('x1'); a.ADDI(1); a.ST('x1'); a.JMP('exl')
    a.label('exu')
    a.LD('x1'); a.SUBI(15); a.SKIP('GE'); a.JMP('exd')
    a.ADDI(14); a.ST('x1'); a.LD('x2'); a.ADD('x2'); a.ST('x2'); a.JMP('exu')
    a.label('exd')
    a.LD('x2'); a.RET()

    # ---- HG: knob glide (kikuchi's): ACC = the knob, aa = its glide (Q6) -> the new glide, 1/8 of the gap a
    #      field, resting within 1.5 counts; the whole gap on the first field after configuration
    a.reg('gk', 8)
    a.label('HG')
    a.MULI(64); a.SUB('aa'); a.ST('gd'); a.SKIP('GE'); a.JMP('hgn')
    a.SUBI(HOLD); a.SKIP('GE'); a.JMP('hgz'); a.JMP('hgs')
    a.label('hgn')
    a.ADDI(HOLD); a.SKIP('LT'); a.JMP('hgz')
    a.label('hgs')
    a.LD('gd'); a.MUL('gk'); a.SHR(3); a.ADD('aa'); a.RET()
    a.label('hgz')
    a.LD('aa'); a.RET()

    # =========================================================================================== the field
    a.label('main')
    for inp, n in (('K1', '1'), ('K2', '2'), ('K3', '3'), ('K4', '4'), ('K5', '5'), ('K6', '6'), ('P12', 'p')):
        a.LD('a' + n); a.ST('aa'); a.IN(inp); a.CALL('HG'); a.ST('a' + n)
    a.LDI(1); a.ST('gk')

    # ---- LFOs; wind (Q32 turns) = K1 + 6 degrees of sway; its cos / sin (Q15)
    a.LD('l1'); a.ADD(C(WR1)); a.ST('l1')
    a.LD('l2'); a.ADD(C(WR2)); a.ST('l2')
    a.LD('l1'); a.CALL('SIN'); a.MUL(C(WOB)); a.ST('th')
    a.LD('a1'); a.MUL(C(65536)); a.ADD('th'); a.ST('th')
    a.LD('th'); a.CALL('SIN'); a.ST('sn')
    a.LD('th'); a.ADD(C(QT)); a.CALL('SIN'); a.ST('cs')
    # ---- the stretch (River: wave space x 0.8 along the flow, y 2.0 across) and the floor bend's coefficients
    a.LD('cs'); a.ST('csx'); a.ST('csy'); a.LD('sn'); a.ST('ssx'); a.ST('ssy')
    a.LD(C(1229)); a.ST('bkx'); a.ST('bky')
    a.SKIP('RIV'); a.JMP('norv')
    a.LD('cs'); a.MULI(819); a.SHR(10); a.ST('csx')
    a.LD('sn'); a.MULI(819); a.SHR(10); a.ST('ssx')
    a.LD('cs'); a.ADD('cs'); a.ST('csy')
    a.LD('sn'); a.ADD('sn'); a.ST('ssy')
    a.LD(C(1536)); a.ST('bkx'); a.LD(C(614)); a.ST('bky')
    a.label('norv')

    # ---- Period: ip0 = 2^28 / (32000 period) = 2^(13.27 + 1.4 (K3 - 512) / 512)
    a.LD('a3'); a.SHR(6); a.SUBI(512); a.MULI(179); a.SHR(10); a.ADDI(849); a.CALL('EXPV'); a.ST('ip0')
    a.IN('XS'); a.MUL('ip0'); a.SHR(1); a.ST('ipx')
    a.IN('YS'); a.MUL('ip0'); a.SHR(8); a.ST('ipy')
    # ---- the wave vectors: kx (per pixel), ky (per line), kyv (per virtual line), Q16 turns
    for i in range(4):
        cx, cy = CR[i]
        # U = (csx cx - ssy cy) >> 8, V = (ssx cx + csy cy) >> 8
        a.LD('csx'); a.MULI(cx)
        if cy:
            a.ST('t0'); a.LD('ssy'); a.MULI(cy); a.ST('t1'); a.LD('t0'); a.SUB('t1')
        a.SHR(8); a.ST('u')
        a.LD('ssx'); a.MULI(cx)
        if cy:
            a.ST('t0'); a.LD('csy'); a.MULI(cy); a.ADD('t0')
        a.SHR(8); a.ST('v')
        a.LD('u'); a.MUL('ipx'); a.SHR(19); a.ST('kx%d' % i); a.OUT('KX%d' % i)
        a.LD('v'); a.MUL('ipy'); a.SHR(19); a.ST('ky%d' % i)
        a.LD('v'); a.MUL('ip0'); a.SHR(19); a.ST('kv%d' % i)

    # ---- Speed: |v| < 24 still, else 2^(-12 + 8 u) turns a field (spd x 2^20 = 2^(8 + 8 u)), either way;
    #      each wave at its own deep-water rate
    a.LD('a5'); a.SHR(6); a.SUBI(512); a.ST('v'); a.SKIP('LT'); a.JMP('vab')
    a.LDI(0); a.SUB('v')
    a.label('vab')
    a.SUBI(24); a.SKIP('GE'); a.JMP('still')
    a.MULI(1074); a.SHR(10); a.ADDI(512); a.CALL('EXPV'); a.ST('rt')
    a.LD('v'); a.SKIP('LT'); a.JMP('vpos')
    a.LDI(0); a.SUB('rt'); a.ST('rt')
    a.label('vpos')
    for i in range(4):
        a.LD('rt'); a.MULI(MV[i]); a.ST('t0'); a.ADD('t0'); a.ST('t0'); a.ADD('t0'); a.ADD('ph%d' % i)
        a.ST('ph%d' % i)
    a.label('still')

    # ---- Chop (Q12, 0 .. 1.1) = K2 + 0.12 gust; weights W = 1, .95, .9, .15 + 1.3 chop (Q12); rs = 2^29 / sum
    a.LD('a2'); a.SHR(4); a.ST('ch')
    a.LD('l2'); a.CALL('SIN'); a.MULI(491); a.SHR(15); a.ADD('ch')
    a.SKIP('GE'); a.LDI(0); a.SUB(C(4506)); a.SKIP('LT'); a.LDI(0); a.ADD(C(4506)); a.ST('ch')
    a.MULI(1229); a.SHR(12); a.ADD('ch'); a.ADDI(614); a.ST('w3'); a.ADD(C(11673)); a.ST('den')
    # rs = 2^29 / sum: a linear seed over sum = 11673 .. 18145, then one Newton step (0.25 %)
    a.LD('den'); a.MUL(C(2595)); a.SHR(10); a.ST('t0'); a.LD(C(75572)); a.SUB('t0'); a.ST('rs')
    a.LD('den'); a.MUL('rs'); a.ST('t0'); a.LD(C(1 << 30)); a.SUB('t0'); a.SHR(13); a.MUL('rs'); a.SHR(16); a.ST('rs')
    # ---- Depth D (Q12) = 0.9 .. 3.2 (45 %) .. 8.0; SD capped at 5.5
    a.LD('ap'); a.SHR(6); a.ST('p'); a.SUBI(460); a.SKIP('GE'); a.JMP('dlo')
    a.MULI(1118); a.SHR(5); a.ADD(C(13107)); a.JMP('dset')
    a.label('dlo')
    a.LD('p'); a.MULI(1310); a.SHR(6); a.ADD(C(3686))
    a.label('dset')
    a.ST('d12')
    a.SKIP('SD'); a.JMP('dfull')
    a.SUB(C(DSD)); a.SKIP('LT'); a.LDI(0); a.ADD(C(DSD)); a.ST('d12')
    a.label('dfull')
    # ---- table amplitudes cA_i = D W_i 512 / sum x 8 / 2 pi (2^-12 turns): every table (both passes and, read a
    #      quarter turn on and halved, the curvature) holds cA_i sin
    a.LD('d12'); a.MUL('rs'); a.SHR(20); a.MULI(1304); a.SHR(10); a.ST('c0')
    a.LD('d12'); a.MUL(C(3891)); a.SHR(12); a.MUL('rs'); a.SHR(20); a.MULI(1304); a.SHR(10)
    a.MUL(C(4096)); a.ADD('c0'); a.OUT('CC01')
    a.LD('d12'); a.MUL(C(3686)); a.SHR(12); a.MUL('rs'); a.SHR(20); a.MULI(1304); a.SHR(10); a.ST('c0')
    a.LD('d12'); a.MUL('w3'); a.SHR(12); a.MUL('rs'); a.SHR(20); a.MULI(1304); a.SHR(10)
    a.MUL(C(4096)); a.ADD('c0'); a.OUT('CC23')
    # ---- ld6 = 64 log2 D (normalised to [1, 2), log2(1 + m) ~ m + 0.34 m (1 - m))
    a.LD('d12'); a.ST('lx'); a.LDI(0); a.ST('lk')
    a.label('lgl')
    a.LD('lx'); a.SUB(C(8192)); a.SKIP('GE'); a.JMP('lgn')
    a.LD('lx'); a.SHR(1); a.ST('lx'); a.LD('lk'); a.ADDI(64); a.ST('lk'); a.JMP('lgl')
    a.label('lgn')
    a.LD('lx'); a.SUB(C(4096)); a.SKIP('LT'); a.JMP('lgm')
    a.LD('lx'); a.ADD('lx'); a.ST('lx'); a.LD('lk'); a.SUBI(64); a.ST('lk')
    a.label('lgm')
    a.LD('lx'); a.SUB(C(4096)); a.SHR(6); a.ST('lf'); a.LDI(64); a.SUB('lf'); a.MUL('lf'); a.MULI(22); a.SHR(12)
    a.ADD('lf'); a.ADD('lk'); a.ST('ld6')

    # ---- Tiles: tkv = tiles a virtual px (Q16) = 2^16 / 340 x 2^(3.5 K4 / 1023); Mosaic x 4
    a.LD('a4'); a.SHR(6); a.MULI(224); a.SHR(10); a.ADDI(486); a.SKIP('NMOS'); a.ADDI(128)
    a.CALL('EXPV'); a.ST('tkv')
    a.IN('XS'); a.MUL('tkv'); a.SHR(1); a.ST('tkx'); a.OUT('TKX')
    a.IN('YS'); a.MUL('tkv'); a.SHR(8); a.ST('tky')
    a.IN('W'); a.SHR(1); a.ST('hw2'); a.MUL('tkx'); a.ST('t0'); a.LD(C(32768)); a.SUB('t0'); a.OUT('TX0')
    a.LD('tkv'); a.MULI(540); a.ST('t0'); a.LD(C(32768)); a.SUB('t0'); a.ST('tyw'); a.OUT('TY')
    # ---- grout core half widths (1.0 px), Q13 tiles; the RTL draws the soft edge out to 1.5 px
    a.LD('tkx'); a.SHR(3); a.ST('t0')
    a.LD('tky'); a.SHR(3); a.SUB(C(4095)); a.SKIP('LT'); a.LDI(0); a.ADD(C(4095))
    a.MUL(C(4096)); a.ADD('t0'); a.OUT('HW')
    # ---- the floor bend: c11 = kx cos, c12 = -ky sin, c21 = kx sin, c22 = ky cos (Q.7: 38.4 = 0.3 tile a turn);
    #      Mosaic: straight
    for nm, src, kk, neg in (('b11', 'cs', 'bkx', 0), ('b12', 'sn', 'bky', 1), ('b21', 'sn', 'bkx', 0),
                             ('b22', 'cs', 'bky', 0)):
        a.LD(src); a.MUL(kk); a.ADD(C(1 << 19)); a.SHR(20)
        if neg:
            a.ST('t0'); a.LDI(0); a.SUB('t0')
        a.ST(nm)
    a.SKIP('MOS'); a.JMP('bnz')
    a.LDI(0); a.ST('b11'); a.ST('b12'); a.ST('b21'); a.ST('b22')
    a.label('bnz')
    for o, lo, hi in (('BEND1', 'b11', 'b12'), ('BEND2', 'b21', 'b22')):
        a.LD(hi); a.SKIP('GE'); a.ADDI(256); a.MULI(256); a.ST('t0')
        a.LD(lo); a.SKIP('GE'); a.ADDI(256); a.ADD('t0'); a.OUT(o)
    # ---- camera gain (0 .. 63)
    a.LD('a6'); a.SHR(6); a.MULI(64); a.SHR(10); a.OUT('CAM')

    # ---- line 0's start phases: ph + 1/4 turn (the tables give cos) - kx W/2 - kyv 540
    for i in range(4):
        a.LD('kx%d' % i); a.MUL('hw2'); a.ST('t0'); a.LD('kv%d' % i); a.MULI(540); a.ADD('t0'); a.ST('t0')
        a.LD('ph%d' % i); a.SHR(16); a.ADD(C(16384)); a.SUB('t0'); a.ST('pw%d' % i); a.OUT('PY%d' % i)
    # ---- the Sloped bottom: t = virtual line / 1080 (Q16 x 32); line 0's g / offset
    a.IN('YS'); a.MULI(1942); a.SHR(8); a.ST('dtq'); a.LDI(0); a.ST('tq')
    a.SKIP('SLO'); a.JMP('flat0')
    a.JMP('slope')
    a.label('flat0')
    a.LD('ld6'); a.SUBI(128); a.SKIP('GE'); a.LDI(0); a.MULI(358); a.SHR(10); a.ADDI(OFF0); a.MUL(C(4096))
    a.ADDI(G0); a.OUT('GOFF')
    a.label('go')
    a.OUT('GO')

    # =========================================================================================== per line
    a.label('line')
    a.WAIT()
    for i in range(4):
        a.LD('pw%d' % i); a.ADD('ky%d' % i); a.ST('pw%d' % i); a.OUT('PY%d' % i)
    a.LD('tyw'); a.ADD('tky'); a.ST('tyw'); a.OUT('TY')
    a.SKIP('SLO'); a.JMP('line')
    a.LD('tq'); a.ADD('dtq'); a.ST('tq')
    a.label('slope')
    # lg6 = the profile at t (interpolated); g = 2^(9 + lg) (Q9); offset = 288 + 32 lg + 22.4 max(log2 D - lg - 2, 0)
    a.LD('tq'); a.SHR(16); a.ST('si'); a.ADDI(LGA); a.OUT('ADR'); a.IN('ROM'); a.ST('s0')
    a.LD('si'); a.ADDI(LGA + 1); a.OUT('ADR'); a.IN('ROM'); a.SUB('s0'); a.ST('sd')
    a.LD('si'); a.MUL(C(65536)); a.ST('x1'); a.LD('tq'); a.SUB('x1')
    a.MUL('sd'); a.SHR(16); a.ADD('s0'); a.ST('lg')
    a.ADD(C(GL0)); a.CALL('EXPV'); a.ST('gq')
    a.LD('ld6'); a.SUB('lg'); a.SUBI(128); a.SKIP('GE'); a.LDI(0); a.MULI(358); a.SHR(10); a.ST('t0')
    a.LD('lg'); a.SHR(1); a.ADD('t0'); a.ADDI(OFF0); a.MUL(C(4096)); a.ADD('gq'); a.OUT('GOFF')
    # (line 0 comes here from the field part: start the builder, then wait)
    a.LD('tq'); a.SKIP('GE'); a.JMP('line'); a.SUBI(1); a.SKIP('LT'); a.JMP('line')
    a.JMP('go')
    return a


_ASM = PROGRAM()
UCODE = _ASM.words()
RF_INIT = [0] * 256
for _n, _i in _ASM.regs.items():
    RF_INIT[_i] = _ASM.init[_n] & 0xFFFFFFFF


# ---------------------------------------------------------------------------------------------------------
# emulator (the integer model's engine; caustic.vhd's engine does exactly this)
# ---------------------------------------------------------------------------------------------------------
def _sx(v, bits):
    v &= (1 << bits) - 1
    return v - (1 << bits) if v >> (bits - 1) else v


class Engine:
    """inp: dict over INS names (K1 .. P12 raw 10-bit registers, SW, YS, XS, W); flags: RIV, MOS, SLO, SD.
    field(): restart at 0 (the zone) and run to the first WAIT; line(): resume to the next WAIT.  outs holds the
    last value written to each OUT target (32 bits)."""

    def __init__(self, rf=None):
        self.rf = list(RF_INIT) if rf is None else rf
        self.outs = {}
        self.clocks = 0
        self.go_at = None

    def run(self, inp, flags, max_instr=200000):
        rf = self.rf
        inv = {v: k for k, v in INS.items()}
        for _ in range(max_instr):
            w = UCODE[self.pc]; op = w >> 12; arg = w & 0xFFF
            npc = self.pc + 1
            self.clocks += 3
            if op in (0, 1, 2, 3):
                b = _sx(rf[arg & 255], 32)
            elif op in (4, 5, 6, 7):
                b = _sx(arg, 12)
            if op in (0, 4):
                self.acc = b
            elif op in (1, 5):
                self.acc = _sx(self.acc + b, 37)
            elif op in (2, 6):
                self.acc = _sx(self.acc - b, 37)
            elif op in (3, 7):
                assert -(1 << 17) <= self.acc < (1 << 17) and -(1 << 17) <= b < (1 << 17), (self.pc, self.acc, b)
                self.acc = _sx(_sx(self.acc, 18) * _sx(b, 18), 37)
                self.clocks += 17
            elif op == 8:
                rf[arg & 255] = self.acc & 0xFFFFFFFF
            elif op == 9:
                n = arg & 15
                if n == INS['ROM']:
                    self.acc = _sx(TAB[self.adr], 16)
                elif n in (10, 13, 14, 15):
                    self.acc = 0
                else:
                    self.acc = inp[inv[n]] & 0xFFFF
            elif op == 10:
                n = arg & 31
                if n == 0:
                    self.adr = self.acc & 255
                else:
                    self.outs[n] = self.acc & 0xFFFFFFFF
                    if n == OUTS['GO']:
                        self.go_at = self.clocks
            elif op == 11:
                self.acc >>= (arg & 31)
                self.clocks += (arg & 31) - 1
            elif op == 12:
                c = arg & 7
                t = (self.acc < 0) if c == 0 else bool(flags[('RIV', 'MOS', 'SLO', 'SD')[c - 1]])
                if arg & 8:
                    t = not t
                if t:
                    npc = self.pc + 2
            elif op == 13:
                npc = arg & 1023
            elif op == 14:
                self.lr = self.pc + 1; npc = arg & 1023
            else:
                if (arg & 3) == 0:
                    npc = self.lr
                elif arg & 2:
                    self.pc = npc
                    return
                else:
                    raise RuntimeError("halt")
            self.pc = npc
        raise RuntimeError("microprogram did not wait")

    def field(self, inp, flags):
        self.pc = 0; self.acc = 0; self.lr = 0; self.adr = 0; self.clocks = 1; self.go_at = None
        self.run(inp, flags)

    def line(self, inp, flags):
        self.run(inp, flags)


def vhd_table(name, depth, width, vals, typ="unsigned"):
    digits = (width + 3) // 4
    lines = ["    type %s is array (0 to %d) of %s(%d downto 0);" % ("t_" + name.lower(), depth - 1, typ, width - 1),
             "    constant %s : %s := (" % (name, "t_" + name.lower())]
    mask = (1 << width) - 1
    items = ['x"%0*X"' % (digits, v & mask) for v in vals]
    for i in range(0, len(items), 12):
        lines.append("        " + ", ".join(items[i:i + 12]) + ("," if i + 12 < len(items) else ""))
    lines.append("    );")
    return "\n".join(lines)


def main():
    assert len(UCODE) <= 768, len(UCODE)
    rom = UCODE + [0xF001] * (768 - len(UCODE)) + TAB
    parts = ["-- Generated by caustic.py -- DO NOT EDIT.",
             "library ieee;", "use ieee.std_logic_1164.all;", "use ieee.numeric_std.all;", "",
             "package caustic_pkg is",
             vhd_table("C_CA_ROM", 1024, 16, rom, "std_logic_vector"),
             vhd_table("C_CA_RFI", 256, 32, RF_INIT, "std_logic_vector"),
             vhd_table("C_CA_PAL", 256, 32, PAL, "std_logic_vector"),
             "end package caustic_pkg;", ""]
    with open(os.path.join(HERE, "caustic_pkg.vhd"), "w") as f:
        f.write("\n".join(parts))


if __name__ == "__main__":
    main()
