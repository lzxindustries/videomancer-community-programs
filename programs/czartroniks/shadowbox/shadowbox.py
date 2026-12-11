#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
SHADOWBOX v0.1.0 (Patchbay) - build hook.  Writes shadowbox_pkg.vhd next to this file (pure python: the builder
runs it with the system python3).  The integer model (.patchbay_work/rb_shadowbox/imodel.py) imports this file and
runs the same microprogram through emulate(), so the per-field arithmetic has one source.

Package contents:
  C_SB_HROM / C_SB_EROM  = ROM 0 .. 255 / 256 .. 511 (two ports: the hills and the engine never share one)
  ROM        512 x 16    0 .. 255   paper-hill profiles: bits 15..8 = ridge profile A[i] (jagged, signed virtual
                                    lines), 7..0 = sea swell B[i] (signed virtual lines)
                         256 .. 289 a quarter sine (32 steps, Q15)      320 .. 383 2^(i/64) (Q14)
                         384 .. 388 the line-step thresholds (half octaves of virtual lines per line)
  C_SB_UC    1024 x 16   the per-field microprogram (PROGRAM below)
  C_SB_RFI   256 x 32    the engine's register file at power-up
  C_SB_PAL   256 x 32    Y | U | V (10 bits each, hardware convention u = Cr, v = Cb)
                         0 .. 63    paper sets: set * 8 + sheet colour (dark -> light)
                         128 .. 255 lamp ramps for Back (the lightbox): 128 + set * 16 + i, i = 0 .. 15
  C_SB_IDX   64 x 3      paper colour of level L when N sheets are cut: index (N - 1) * 8 + L
  C_SB_BIDX  64 x 4      lamp-ramp step of level L (Back): round(15 L / (N - 1))
  C_SB_SQ    256 x 16    i^2 (the disc distances)

The per-field engine is Hardline flute's (as in kikuchi): a 37-bit accumulator, a 256 x 32 register file, one adder,
a serial 18 x 18 signed multiplier (ACC(17:0) x operand) and a serial right shift; micro-op = 4-bit opcode + 12-bit
operand.  It runs once per field (started at the vblank zone).  OUT n latches ACC into the fabric constant n:
   0 ADR  ROM address          1 LO / 2 HI  auto-range limits       3 SPF  span clamp | shift << 16
   4 GC   camera (Osc) gain    5 GH  hills gain                     6 SLW  slew mantissas / shifts
   7 KR   shadow offset / line (real px, Q.12)      8 C13  height lost / line (sheets, Q.13)
   9 SHD  shade gain m | shift << 4 | blur << 7 | lit rows << 11 | lit on << 13
  10 F64  fall-off cap         11 WX / 12 WY / 13 W0  fall-off plane (Q.12, 1/64 brightness)
  14 HR1  dx | dw0 << 5        15 HR2  dw1 | dw2 << 7   (cell steps of the hill phases, Q8.8)
  16 O1  ridge 1 phase at cell 0   17 DO  ridge-to-ridge phase step at cell 0   18 OS  sea phase at cell 0 (Q8.8)
  24 / 25 disc 1 x / y   26 / 27 disc 2 x / y (virtual px; x from cell 0's centre)
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))

# ---------------------------------------------------------------------------------------------------------
# palette
# ---------------------------------------------------------------------------------------------------------
PAPERS = [   # 8 entries each, dark -> light (display RGB 0..1)
    # Dusk
    [(0.11, 0.08, 0.27), (0.20, 0.12, 0.38), (0.48, 0.14, 0.44), (0.80, 0.22, 0.36), (0.95, 0.45, 0.26),
     (0.98, 0.70, 0.36), (0.99, 0.87, 0.62), (0.99, 0.96, 0.88)],
    # Forest
    [(0.03, 0.10, 0.12), (0.05, 0.20, 0.20), (0.08, 0.32, 0.27), (0.20, 0.46, 0.30), (0.42, 0.60, 0.33),
     (0.68, 0.74, 0.40), (0.88, 0.86, 0.58), (0.97, 0.95, 0.84)],
    # Kraft
    [(0.16, 0.11, 0.08), (0.30, 0.20, 0.13), (0.45, 0.31, 0.19), (0.60, 0.43, 0.27), (0.72, 0.55, 0.36),
     (0.82, 0.68, 0.48), (0.90, 0.80, 0.63), (0.96, 0.91, 0.80)],
    # Pop
    [(0.14, 0.10, 0.36), (0.10, 0.30, 0.62), (0.05, 0.62, 0.66), (0.96, 0.80, 0.16), (0.94, 0.42, 0.12),
     (0.88, 0.16, 0.24), (0.96, 0.62, 0.72), (0.98, 0.96, 0.90)],
    # White
    [(0.93, 0.92, 0.89)] * 8,
    # Night (blues)
    [(0.03, 0.04, 0.10), (0.06, 0.09, 0.22), (0.10, 0.16, 0.36), (0.16, 0.28, 0.52), (0.30, 0.44, 0.66),
     (0.52, 0.62, 0.78), (0.76, 0.82, 0.88), (0.95, 0.94, 0.88)],
    # Print (red / black / cream)
    [(0.07, 0.06, 0.06), (0.30, 0.05, 0.06), (0.62, 0.08, 0.08), (0.82, 0.16, 0.10), (0.90, 0.42, 0.28),
     (0.93, 0.72, 0.58), (0.95, 0.88, 0.76), (0.97, 0.94, 0.86)],
    # Pastel
    [(0.36, 0.32, 0.46), (0.52, 0.48, 0.66), (0.60, 0.66, 0.84), (0.58, 0.80, 0.80), (0.70, 0.86, 0.66),
     (0.96, 0.84, 0.60), (0.97, 0.72, 0.72), (0.99, 0.94, 0.90)],
]
SET_NAMES = ["Dusk", "Forest", "Kraft", "Pop", "White", "Night", "Print", "Pastel"]
LAMPS = [(1.0, 0.62, 0.22), (0.80, 0.95, 0.40), (1.0, 0.84, 0.58), (1.0, 0.30, 0.62), (1.0, 0.98, 0.94),
         (0.25, 0.62, 1.0), (1.0, 0.24, 0.16), (0.90, 0.70, 1.0)]
LIFT = 1.07        # a little brighter for the output conditioning's 13/16 luma (as kikuchi)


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


def back_ramp(lamp, u):
    """Back light colour at u in 0..1 (0 = fully covered, 1 = open lamp): the concept's ramp."""
    I = (0.62 ** ((1 - u) * 6) - 0.62 ** 6) / (1 - 0.62 ** 6)
    I = I ** 0.85
    deep = [c * k for c, k in zip(lamp, (0.30, 0.10, 0.16))]
    stops = [(0.0, [c * 0.35 for c in deep]), (0.30, deep), (0.62, list(lamp)), (1.0, [1.0, 0.97, 0.90])]
    for (p0, c0), (p1, c1) in zip(stops, stops[1:]):
        if I <= p1:
            t = (I - p0) / (p1 - p0)
            return tuple(a + (b - a) * t for a, b in zip(c0, c1))
    return tuple(stops[-1][1])


def pal_rom():
    w = [pal_word((0.0, 0.0, 0.0))] * 256
    for s in range(8):
        for e in range(8):
            w[s * 8 + e] = pal_word(PAPERS[s][e])
        for i in range(16):
            w[128 + s * 16 + i] = pal_word(back_ramp(LAMPS[s], i / 15.0))
    return w


def idx_tab():
    t = [0] * 64
    for n in range(2, 9):
        for l in range(8):
            t[(n - 1) * 8 + l] = int(math.floor(min(l, n - 1) * 7.0 / (n - 1) + 0.5))
    return t


def bidx_tab():
    t = [0] * 64
    for n in range(2, 9):
        for l in range(8):
            t[(n - 1) * 8 + l] = int(math.floor(min(l, n - 1) * 15.0 / (n - 1) + 0.5))
    return t


# ---------------------------------------------------------------------------------------------------------
# the ROM: hill profiles, quarter sine, exp2, line-step thresholds
# ---------------------------------------------------------------------------------------------------------
SINA = 256
NSIN = 32
EXPA = 320
THA = 384
THR = [304, 431, 609, 861, 1218]      # 256 x 2^((j - 0.5) / 2): virtual lines per line, in half octaves


def tri(v):
    return abs(((v % 1.0) * 2) - 1) * 2 - 1


def profiles():
    A, B = [], []
    for i in range(256):
        u = i / 256.0
        a = 58 * math.sin(2 * math.pi * u) + 30 * math.sin(2 * math.pi * 3 * u + 1.3) + 16 * tri(7 * u + 0.2) \
            + 8 * tri(13 * u + 0.6)
        b = 46 * math.sin(2 * math.pi * u) + 20 * math.sin(2 * math.pi * 3 * u + 1.0)
        A.append(max(-127, min(127, int(round(a)))))
        B.append(max(-127, min(127, int(round(b)))))
    return A, B


def sb_rom():
    w = [0] * 512
    A, B = profiles()
    for i in range(256):
        w[i] = ((A[i] & 0xFF) << 8) | (B[i] & 0xFF)
    for i in range(NSIN + 2):
        w[SINA + i] = min(int(round(32768 * math.sin(math.pi / 2 * min(i, NSIN) / NSIN))), 32767)
    for i in range(64):
        w[EXPA + i] = int(round(16384 * 2 ** (i / 64.0)))
    for i, v in enumerate(THR):
        w[THA + i] = v
    return w


ROM = sb_rom()

# ---------------------------------------------------------------------------------------------------------
# micro-assembler (Hardline flute's, as kikuchi; OUT takes a 5-bit target, SKIP has three switch flags)
# ---------------------------------------------------------------------------------------------------------
OPC = dict(LD=0, ADD=1, SUB=2, MUL=3, LDI=4, ADDI=5, SUBI=6, MULI=7, ST=8, IN=9, OUT=10, SHR=11, SKIP=12,
           JMP=13, CALL=14, SPC=15)
INS = dict(K1=0, K2=1, K3=2, K4=3, K5=4, K6=5, SW=6, P12=7, YS=8, XS=9, ALO=10, ROM=11, AHI=12, AN=13, NS=14,
           KSC=15)
CONDS = dict(LT=0, SRC=1, BACK=2, GE=8, NSRC=9, NBACK=10)
OUTS = dict(ADR=0, LO=1, HI=2, SPF=3, GC=4, GH=5, SLW=6, KR=7, C13=8, SHD=9, F64=10, WX=11, WY=12, W0=13,
            HR1=14, HR2=15, O1=16, DO=17, OS=18, X1=24, Y1=25, X2=26, Y2=27)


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

    # ---- helpers: ACC = min(ACC, c) / max(ACC, c) for a register constant
    def minc(self, c):
        self.SUB(self.const(c)); self.SKIP('LT'); self.LDI(0); self.ADD(self.const(c))

    def maxc(self, c):
        self.SUB(self.const(c)); self.SKIP('GE'); self.LDI(0); self.ADD(self.const(c))


# ---------------------------------------------------------------------------------------------------------
# the per-field microprogram
# ---------------------------------------------------------------------------------------------------------
DEFAULTS = dict(k1=658, k2=743, k3=460, k4=64, k5=512, k6=1023, p12=409)
Q32 = 1 << 32
QT = 1 << 30
PH0 = -int(round(0.13497 * Q32))            # lamp phase offset: theta = 60 deg sin(phase + PH0) = -45 deg at 0
HOLD = 96                                  # knob glide rests within 1.5 counts (pot noise)
C_LO0, C_HI0 = 0, 1024
RIDGE_V1, RIDGE_VD = 10, -4                # ridge k drifts 10 - 4 (k - 1) Q8.8 profile entries a field
SEA_V = 12
DISCS = [  # (phase init, rate (Q32 turns / field), centre, amplitude, OUT)
    (0, int(Q32 / (60.0 * 59.94)), 560, 380, 'X1'),
    (1 << 30, int(Q32 / (37.0 * 59.94)), 300, 60, 'Y1'),
    (3 << 29, int(Q32 / (80.0 * 59.94)), 1420, 300, 'X2'),
    (1 << 28, int(Q32 / (51.0 * 59.94)), 240, 50, 'Y2'),
]


def PROGRAM():
    a = Asm()
    D = DEFAULTS
    C = a.const
    for n, k in (('2', 'k2'), ('3', 'k3'), ('5', 'k5'), ('6', 'k6'), ('p', 'p12')):
        a.reg('a' + n, D[k] * 64)
    a.reg('lo', C_LO0); a.reg('hi', C_HI0); a.reg('ph', 0)
    a.reg('o1', 37 * 256); a.reg('od', 37 * 256); a.reg('os', 0)
    for i, d in enumerate(DISCS):
        a.reg('q%d' % i, d[0])

    a.JMP('main')

    # ---- SIN: ACC = 32768 sin(2 pi t / 2^32), t = ACC (stored, so taken mod 2^32) (kikuchi's)
    a.label('SIN')
    a.ST('st'); a.LDI(1); a.ST('ng'); a.LD('st'); a.SKIP('LT'); a.JMP('sp0')
    a.ADD(C(QT)); a.ADD(C(QT)); a.ST('st'); a.LDI(-1); a.ST('ng')
    a.label('sp0')
    a.LD('st'); a.SUB(C(QT)); a.SKIP('GE'); a.JMP('sp1')
    a.LD(C(QT)); a.SUB('st'); a.ADD(C(QT)); a.ST('st')
    a.label('sp1')
    a.LD('st'); a.SHR(9); a.ST('x0'); a.SHR(16); a.ST('si'); a.ADDI(SINA); a.OUT('ADR'); a.IN('ROM'); a.ST('s0')
    a.LD('si'); a.ADDI(SINA + 1); a.OUT('ADR'); a.IN('ROM'); a.SUB('s0'); a.ST('sd')
    a.LD('si'); a.MULI(1024); a.MULI(64); a.ST('x1'); a.LD('x0'); a.SUB('x1')
    a.MUL('sd'); a.SHR(16); a.ADD('s0'); a.MUL('ng'); a.RET()

    # ---- EXPV: ACC = 2^(L / 64), L = ACC >= 0 (kikuchi's)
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

    # ---- NRM: x (>= 8) -> x = mantissa 8 .. 15, e = 9 - shifts (the slew / shade normaliser); ACC = e
    a.label('NRM')
    a.ST('e')
    a.label('nml')
    a.LD('x'); a.SUBI(16); a.SKIP('GE'); a.JMP('nmd')
    a.LD('x'); a.SHR(1); a.ST('x'); a.LD('e'); a.SUBI(1); a.ST('e'); a.JMP('nml')
    a.label('nmd')
    a.LD('e'); a.RET()

    a.label('main')
    for inp, n in (('K2', '2'), ('K3', '3'), ('K5', '5'), ('K6', '6'), ('P12', 'p')):
        a.LD('a' + n); a.ST('aa'); a.IN(inp); a.CALL('HG'); a.ST('a' + n)
    a.LDI(1); a.ST('gk')

    # ---- auto-range: quantile trackers with a deadband (keep 0.4 .. 3.1 % of the cells outside each limit).
    #      ALO / AHI / AN are the field's counts / 4
    a.IN('AN'); a.SHR(2); a.ST('n4'); a.IN('AN'); a.SHR(5); a.ST('n32'); a.IN('AN'); a.SHR(8); a.ST('n256')
    a.LD('hi'); a.SUB('lo'); a.ST('sp')
    a.SHR(6); a.maxc(64); a.ST('d1')
    a.LD('sp'); a.SHR(2); a.maxc(1024); a.ST('d4')
    for lim, inp, sg in (('lo', 'ALO', -1), ('hi', 'AHI', 1)):
        lb = {k: a.new() for k in ('o4', 'o1', 'i4', 'i1', 's', 'c')}
        a.IN(inp); a.ST('t')
        a.LD('t'); a.SUB('n4'); a.SKIP('LT'); a.JMP(lb['o4'])       # too many outside: open by d4
        a.LD('t'); a.SUB('n32'); a.SKIP('LT'); a.JMP(lb['o1'])      # open by d1
        a.LD('t'); a.SUBI(1); a.SKIP('GE'); a.JMP(lb['i4'])         # none outside: close by d4
        a.LD('t'); a.SUB('n256'); a.SKIP('GE'); a.JMP(lb['i1'])     # close by d1
        a.JMP(lb['c'])
        for key, d, s in (('o4', 'd4', sg), ('o1', 'd1', sg), ('i4', 'd4', -sg), ('i1', 'd1', -sg)):
            a.label(lb[key]); a.LD(lim)
            if s > 0:
                a.ADD(d)
            else:
                a.SUB(d)
            a.JMP(lb['s'])
        a.label(lb['s']); a.ST(lim)
        a.label(lb['c'])
        if lim == 'lo':
            a.LD('lo'); a.SKIP('GE'); a.LDI(0); a.minc(65279); a.ST('lo')
        else:
            a.LD('hi'); a.SUB('lo'); a.SUBI(256); a.SKIP('GE'); a.LDI(0); a.ADDI(256); a.ADD('lo'); a.minc(65535)
            a.ST('hi')
    a.LD('lo'); a.OUT('LO'); a.LD('hi'); a.OUT('HI')

    # ---- camera weight and gains: the camera fades out on a flat source (span < 6 codes); span floor 20 codes
    a.LD('hi'); a.SUB('lo'); a.ST('sp')
    a.SUB(C(1536)); a.SKIP('GE'); a.LDI(0); a.SHR(4); a.minc(256); a.ST('fb')
    a.LD('sp'); a.maxc(5120); a.ST('spf'); a.ST('spn'); a.LDI(0); a.ST('es')
    a.label('esl')
    a.LD('spn'); a.SUB(C(8192)); a.SKIP('GE'); a.JMP('esd')
    a.LD('spn'); a.SHR(1); a.ST('spn'); a.LD('es'); a.ADDI(1); a.ST('es'); a.JMP('esl')
    a.label('esd')
    a.LD('es'); a.MUL(C(65536)); a.ADD('spf'); a.OUT('SPF')
    a.LD('fb'); a.SKIP('NSRC'); a.LDI(256); a.ST('w0')                 # Osc: the oscillator at full weight
    a.LD('a6'); a.SHR(6); a.MUL('w0'); a.ADDI(512); a.SHR(10); a.ST('w')
    a.IN('NS'); a.ST('nn')
    a.LD('w'); a.MUL('nn'); a.ST('nw')
    a.SKIP('NSRC'); a.JMP('g1o')                                        # Osc: G = N w (tone x 8 in)
    a.LD('nw'); a.MULI(16); a.ST('dn'); a.LD('spn'); a.ST('den'); a.CALL('DIVF')
    a.label('g1o')
    a.minc(4095); a.OUT('GC')
    a.LDI(256); a.SUB('w'); a.MUL('nn'); a.OUT('GH')

    # ---- slews (K5): one-pole coefficients 1 / (sigma + 0.5) (the prototype's, two poles each way), as a 4-bit
    #      mantissa and a shift.  b (per line) = 8 ys 512 / (724 + 3 s + ys / 2); a (per cell) = 11584 xs 512 /
    #      (256 + 4.75 s + 724 xs)
    a.LD('a5'); a.SHR(6); a.ST('s5')
    a.IN('YS'); a.SHR(1); a.ST('t'); a.LD('s5'); a.MULI(3); a.ADDI(724); a.ADD('t'); a.ST('den')
    a.IN('YS'); a.MULI(8); a.ST('dn'); a.CALL('DIVF'); a.minc(4096); a.ST('x'); a.LDI(9); a.CALL('NRM')
    a.MULI(16); a.ADD('x'); a.ST('slv')
    a.LD('s5'); a.MULI(19); a.SHR(2); a.ADD(C(256)); a.ST('t'); a.IN('XS'); a.MULI(724); a.ADD('t'); a.ST('den')
    a.IN('XS'); a.MUL(C(11584)); a.ST('dn'); a.CALL('DIVF'); a.minc(4096); a.ST('x'); a.LDI(9); a.CALL('NRM')
    a.MULI(16); a.ADD('x'); a.MULI(128); a.ADD('slv'); a.OUT('SLW')

    # ---- lamp: bipolar speed (deadband +-24) on an exp2 curve, phase, theta = 60 deg sin(phase + PH0)
    a.LD('a2'); a.SHR(6); a.SUBI(512); a.ST('v'); a.SKIP('LT'); a.JMP('vab')
    a.LDI(0); a.SUB('v')
    a.label('vab')
    a.SUBI(24); a.SKIP('GE'); a.JMP('still')
    a.MULI(149); a.SHR(7); a.ADDI(1088); a.CALL('EXPV'); a.ST('rt')
    a.LD('v'); a.SKIP('LT'); a.JMP('vpos')
    a.LDI(0); a.SUB('rt'); a.ST('rt')
    a.label('vpos')
    a.LD('ph'); a.ADD('rt'); a.ST('ph')
    a.label('still')
    a.LD('ph'); a.ADD(C(PH0)); a.CALL('SIN'); a.MUL(C(21845)); a.ST('th')
    a.LD('th'); a.CALL('SIN'); a.ST('sth')
    a.LD('th'); a.ADD(C(QT)); a.CALL('SIN'); a.ST('cth')
    # k = tan (Q.12); real px per real line = k ksc / 256, within +-4 px
    a.LD('sth'); a.MULI(8); a.ST('dn'); a.LD('cth'); a.ST('den'); a.CALL('DIVF'); a.ST('k12')
    a.IN('KSC'); a.MUL('k12'); a.SHR(8); a.minc(16383); a.maxc(-16384); a.OUT('KR')

    # ---- depth (P12): step16 = 16 x virtual px of shadow per sheet = 576 p / 1024 (0 .. 36 px: the concept's
    #      ~14 px bands at its default depth); c13 = ys 2^16 / (cos step16)
    a.LD('ap'); a.SHR(6); a.ST('p'); a.MULI(576); a.SHR(10); a.ST('st16')
    a.SUBI(4); a.SKIP('GE'); a.JMP('cmax')
    a.LD('cth'); a.MUL('st16'); a.SHR(8); a.ST('den'); a.IN('YS'); a.MULI(128); a.ST('dn'); a.CALL('DIVF')
    a.minc(65535); a.JMP('cdone')
    a.label('cmax')
    a.LD(C(65535))
    a.label('cdone')
    a.OUT('C13')

    # ---- lit rows = (1.5 + 2 depth) / vy -> 1 .. 3 (on above 2 %), blur = K3 / 64, shade gain
    #      G8 = 8 / (0.03 + 0.45 soft^2) = 2043 x 512 / (3925 + 0.0565 k3^2) as mantissa | shift (>= 16:
#      the shift field is 3 bits): a ramp from the cut edge, dark core then fading (hard at K3 0)
    a.LD('p'); a.SHR(1); a.ADDI(384); a.ST('t'); a.LDI(1); a.ST('lr')
    a.IN('YS'); a.ST('t2'); a.LD('t'); a.SUB('t2'); a.SKIP('GE'); a.JMP('lrd')
    a.LDI(2); a.ST('lr'); a.LD('t'); a.SUB('t2'); a.SUB('t2'); a.SKIP('GE'); a.JMP('lrd')
    a.LDI(3); a.ST('lr')
    a.label('lrd')
    a.LD('p'); a.SUBI(21); a.SKIP('LT'); a.LDI(1); a.SKIP('GE'); a.LDI(0); a.ST('len')
    a.LD('a3'); a.SHR(6); a.ST('k3'); a.MUL('k3'); a.SHR(4); a.MULI(58); a.SHR(6); a.ADD(C(3925)); a.ST('den')
    a.LD(C(2043)); a.ST('dn'); a.CALL('DIVF'); a.maxc(16); a.ST('x'); a.LDI(9); a.CALL('NRM')
    a.SUBI(1); a.MULI(16); a.ADD('x'); a.ST('t')       # right shift = 8 - log2 scale = e - 1
    a.LD('a3'); a.SHR(12); a.MULI(128); a.ADD('t'); a.ST('t')
    a.LD('lr'); a.MUL(C(2048)); a.ADD('t'); a.ST('t')
    a.LD('len'); a.MUL(C(8192)); a.ADD('t'); a.OUT('SHD')

    # ---- fall-off away from the lamp: f256 = 256 x cap (1/64 brightness); plane (Q.12) over virtual (x, y)
    a.LD('p'); a.MULI(41); a.SHR(4); a.ST('f')
    a.SKIP('BACK'); a.JMP('fe')
    a.LD('p'); a.MULI(4); a.ADD(C(1638)); a.ST('f')
    a.label('fe')
    a.LD('f'); a.SHR(8); a.OUT('F64')
    a.IN('XS'); a.MUL('sth'); a.MUL('f'); a.SHR(13); a.MUL(C(1165)); a.SHR(20); a.ST('t'); a.LDI(0); a.SUB('t')
    a.OUT('WX')
    a.IN('YS'); a.MUL('cth'); a.SHR(9); a.MUL('f'); a.SHR(13); a.MUL(C(4660)); a.SHR(20); a.OUT('WY')
    a.IN('XS'); a.SUBI(4); a.SKIP('GE'); a.JMP('x96')
    a.LDI(720); a.JMP('x0d')
    a.label('x96')
    a.LDI(960)
    a.label('x0d')
    a.MUL('sth'); a.ST('t'); a.LD('cth'); a.MULI(540); a.ST('t2'); a.LD('t'); a.SUB('t2'); a.SHR(12)
    a.MUL('f'); a.SHR(9); a.MUL(C(1165)); a.SHR(11); a.ST('t'); a.LD('f'); a.MULI(8); a.ADD('t'); a.OUT('W0')

    # ---- the paper hills: cell steps of the phases (Q8.8), ridge / sea offsets (drift + the raster's start)
    a.IN('XS'); a.MULI(4); a.ST('dx'); a.MULI(407); a.SHR(4); a.MULI(32); a.ADD('dx'); a.OUT('HR1')
    a.LD('dx'); a.MULI(749); a.SHR(4); a.MULI(128); a.ST('t'); a.LD('dx'); a.MULI(68); a.SHR(4); a.ADD('t')
    a.OUT('HR2')
    a.IN('XS'); a.SUBI(4); a.SKIP('GE'); a.JMP('xh')
    a.LDI(248); a.JMP('xhd')
    a.label('xh')
    a.IN('XS'); a.MULI(2)
    a.label('xhd')
    a.ST('xo')
    for o, v, f, out in (('o1', RIDGE_V1, 407, 'O1'), ('od', RIDGE_VD, 68, 'DO'), ('os', SEA_V, 749, 'OS')):
        a.LD(o); a.ADDI(v); a.ST(o)
        a.LD('xo'); a.MULI(f); a.SHR(4); a.ADD(o); a.OUT(out)
    # ---- the discs (disc 1: the Osc's moon; disc 2: the hills' sun and the Osc's sun), x relative to cell 0
    for i, (init, rate, c0, amp, out) in enumerate(DISCS):
        q = 'q%d' % i
        a.LD(q); a.ADD(C(rate)); a.ST(q); a.CALL('SIN'); a.MULI(amp); a.SHR(15); a.ADDI(c0)
        if out[0] == 'X':
            a.SUB('xo')
        a.OUT(out)
    a.HALT()
    return a


_ASM = PROGRAM()
UCODE = _ASM.words()
RF_INIT = [0] * 256
for _n, _i in _ASM.regs.items():
    RF_INIT[_i] = _ASM.init[_n] & 0xFFFFFFFF


# ---------------------------------------------------------------------------------------------------------
# emulator (the integer model's per-field arithmetic; shadowbox.vhd's engine does exactly this)
# ---------------------------------------------------------------------------------------------------------
def _sx(v, bits):
    v &= (1 << bits) - 1
    return v - (1 << bits) if v >> (bits - 1) else v


def emulate(inp, flags, rf=None, max_instr=400000, check=False):
    """inp: dict over INS names (K1 .. P12 raw 10-bit registers, YS, XS, ALO, AHI, AN, NS, KSC); flags: dict with
    SRC, BACK.  rf: the register file (list of 256 ints, updated in place; None = the power-up file).
    Returns (outs: dict OUT name -> 32-bit word (last written), rf, clocks)."""
    if rf is None:
        rf = list(RF_INIT)
    acc = 0; pc = 0; lr = 0; adr = 0
    outs = {}
    clocks = 1
    inv = {v: k for k, v in INS.items()}
    oinv = {v: k for k, v in OUTS.items()}
    fl = {1: 'SRC', 2: 'BACK'}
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
                acc = _sx(ROM[adr], 16)
            else:
                acc = _sx(inp[inv[n]], 18)
        elif op == 10:
            n = arg & 31
            if n == OUTS['ADR']:
                adr = acc & 511
            else:
                outs[oinv[n]] = acc & 0xFFFFFFFF
        elif op == 11:
            acc >>= (arg & 31)
            clocks += (arg & 31) - 1
        elif op == 12:
            c = arg & 7
            t = (acc < 0) if c == 0 else bool(flags[fl[c]])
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


def main():
    assert len(UCODE) <= 1024, len(UCODE)
    uc = UCODE + [0xF001] * (1024 - len(UCODE))
    parts = ["-- Generated by shadowbox.py -- DO NOT EDIT.",
             "library ieee;", "use ieee.std_logic_1164.all;", "use ieee.numeric_std.all;", "",
             "package shadowbox_pkg is",
             vhd_table("C_SB_HROM", 256, 16, ROM[:256], "std_logic_vector"),
             vhd_table("C_SB_EROM", 256, 16, ROM[256:], "std_logic_vector"),
             vhd_table("C_SB_UC", 1024, 16, uc, "std_logic_vector"),
             vhd_table("C_SB_RFI", 256, 32, RF_INIT, "std_logic_vector"),
             vhd_table("C_SB_PAL", 256, 32, pal_rom(), "std_logic_vector"),
             vhd_table("C_SB_IDX", 64, 3, idx_tab()),
             vhd_table("C_SB_BIDX", 64, 4, bidx_tab()),
             vhd_table("C_SB_SQ", 256, 16, [i * i for i in range(256)]),
             "end package shadowbox_pkg;", ""]
    with open(os.path.join(HERE, "shadowbox_pkg.vhd"), "w") as f:
        f.write("\n".join(parts))


if __name__ == "__main__":
    main()
