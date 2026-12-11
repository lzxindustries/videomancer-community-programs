#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
ASTROID v0.1.0 (Vellum) - build hook.  Writes astroid_pkg.vhd next to this file (pure python: the builder runs it
with the system python3).  The integer model (.vellum_work/rb_astroid/imodel.py) imports this file and runs the
same microprogram through emulate(), so the per-field and per-line arithmetic has one source.

Package contents (block-RAM ROMs):
  C_AS_UC   1024 x 16   the engine's per-field microprogram
  C_AS_RFI   512 x 48   the register file at power-up (holds / glides at the TOML defaults, constants)
  C_AS_SIN  1024 x 16   round(32767 sin(2 pi i / 1024)), signed                          (IN SIN)
  C_AS_EXP   512 x 16   0..255 round(16384 2^(i/256)); 256: 32768; 257 + k: 2^k (k 0..15);
                        273 + i: round(4096 log2(1 + i/128)) (i 0..128)                    (IN EXP, unsigned)
  C_AS_Y    1024 x 10   tone: index = ink & fine & crowd (2 bits) & summed coverage (6 bits, 16 = one ellipse)

The engine is Hardline precess's (after cassini / flute): a 48-bit accumulator, a 512 x 48 register file in block
RAM, one adder split in two halves, a serial multiplier ACC(19:0) x B(27:0) (20 steps) and a serial right shift.
It runs ONCE PER FIELD IN THE BACKGROUND and writes the NEXT field's per-ellipse seeds into the bank the beam is
not using; at the next zone start, if it halted, the banks swap.

Per ellipse k (s = (k + phi) / N): semi-axes a = L s, b = L (1 - s) (Ladder) or a = c sqrt(s/(1-s)), b = c^2 / a
(Area, c = L / 2), turned by theta = theta0 + FAN pi |2 s - 1|.  The form is normalised so that one unit of F is
1/16 output pixel at the flats of every ellipse:  F = K (u^2/a^2 + v^2/b^2 - 1),  K = 8 m / hm  (m = the minor
semi-axis, at least MC output px; thinner ellipses keep MC and fade out by the bias (K + 8)(1 - r), r = m / MC).
F = alpha x^2 + beta x y + gamma y^2 + ... in pixel / line steps; per pixel F += D, D += DD + V (DD = 2 alpha,
V = the camera's second difference); per line F0 += E, E += EE, D0 += G.  Register-file words are Q22 F-units,
the beam's registers Q17 (bits 46 .. 5 of a word); alpha, beta, gamma are Q18.
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))

N_ELL = 16
RFW = 48
DEFAULTS = dict(k1=512, k2=512, k3=512, k4=896, k5=680, k6=1023, p12=100)
COUNTS = (6, 8, 12, 16)
MC = 4.5                                      # minor semi-axis floor, output px

# ---- ROMs ------------------------------------------------------------------------------------------------
SIN = [int(round(32767 * math.sin(2 * math.pi * i / 1024.0))) for i in range(1024)]
EXPB, E1B, P2B, LOGB = 0, 256, 257, 273
EXP = [int(round(16384 * 2 ** (i / 256.0))) for i in range(256)] + [32768] + [1 << k for k in range(16)] + \
      [int(round(4096 * math.log2(1 + i / 128.0))) for i in range(129)]
EXP += [0] * (512 - len(EXP))

LV = [0.0, 1 / 3.0, 2 / 3.0, 1.0]


def tone_level(ink, fine, s6):
    if ink:
        m = s6 & 31
        return (m if m <= 16 else 32 - m) / 16.0
    if fine:
        return min(1.0, s6 * 0.6 / 16.0)
    n0, fr = (s6 >> 4) & 3, s6 & 15
    return (LV[n0] * (16 - fr) + LV[(n0 + 1) & 3] * fr) / 16.0


def y_rom():
    out = []
    for ink in (0, 1):
        for fine in (0, 1):
            for w in range(4):
                for s6 in range(64):
                    lv = tone_level(ink, fine, s6)
                    lv = (lv * (3 - w) + 0.5 * w) / 3.0
                    out.append(64 + int(round(lv * 875)))
    return out


Y_ROM = y_rom()

# ---- instruction set ---------------------------------------------------------------------------------------
OPC = dict(LD=0, ADD=1, SUB=2, MUL=3, LDI=4, ADDI=5, ANDI=6, MULI=7, ST=8, IN=9, OUT=10, SHR=11, SKIP=12,
           JMP=13, CALL=14, SPC=15)
INS = dict(K1=0, K2=1, K3=2, K4=3, K5=4, K6=5, SIN=6, P12=7, XS=8, YS=9, IHY=10, X0=11, LHM=12, CW=13, EXP=14,
           IHX=15)
CONDS = dict(LT=0, GLIDE=1, AREA=2, FINE=3, SRC=4, GE=8, NGLIDE=9, NAREA=10, NFINE=11, NSRC=12)
OUTS = dict(ADR=0, KX=1, GST=4, OFF=5)
# per-ellipse slots (address 256 + 128 nb + 8 k + slot)
SL = dict(F0=0, E=1, D0=2, EE=3, G=4, DDW=5)   # DDW = DD | skip << 19
SKIPBIT = 1 << 19


def mode_consts(tid):
    """per timing ID: the IN ports the VHDL drives.  XS = x step in half virtual px, YS = y step in 1/256 virtual
    px, IHY = 65536 / hy, IHX = 32768 / hx, X0 = 16 * (distance from the screen centre to pixel 0's centre),
    LHM = 4096 log2(max(hx, hy)), CW = the camera gain scale (64 x the gain step for 150 virtual px at white)."""
    if tid in (0, 4, 8, 12):
        xs = 4
    elif tid in (5, 6, 14):
        xs = 3
    else:
        xs = 2
    ys = {0: 1138, 4: 576, 8: 960, 12: 480, 5: 384, 6: 384, 14: 384, 1: 512, 2: 512, 10: 512}.get(tid, 256)
    hx = xs / 2.0
    hy = ys / 256.0
    hm = max(hx, hy)
    x0 = (720 - 1) * 16 if xs == 4 else int(round((960 - hx / 2) * 16))
    return dict(XS=xs, YS=ys, IHY=int(round(65536 / hy)), IHX=int(round(32768 / hx)), X0=x0,
                LHM=int(round(4096 * math.log2(hm))), CW=int(round(4 * 150 * 128 / (219 * hm))) * 64)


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
            assert len(self.regs) <= 256, "out of global registers"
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

    def _r(self, r):
        if isinstance(r, int):
            return r & 0xFF
        if r in SL:
            return 0x100 | SL[r]
        return self.reg(r)

    def __getattr__(self, op):
        if op in ("LD", "ADD", "SUB", "MUL", "ST"):
            return lambda r: self.emit(op, self._r(r))
        if op in ("LDI", "ADDI", "MULI"):
            def f(i):
                assert -2048 <= i <= 2047, (op, i)
                self.emit(op, i & 0xFFF)
            return f
        if op == "ANDI":
            def f(i):
                assert 0 <= i <= 4095
                self.emit(op, i)
            return f
        if op == "SUBI":
            return lambda i: self.ADDI(-i)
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

    def abs_(self, tmp):
        """ACC = |ACC| (tmp clobbered)"""
        d = self.new()
        self.ST(tmp); self.SKIP('LT'); self.JMP(d); self.LDI(0); self.SUB(tmp)
        self.label(d)

    def const(self, name, v):
        self.reg(name, v)
        return name


def PROGRAM():
    a = Asm()
    D = DEFAULTS
    for n, k in (('h1', 'k1'), ('h2', 'k2'), ('h3', 'k3'), ('h5', 'k5'), ('h6', 'k6'), ('h12', 'p12')):
        a.reg(n, D[k])
    for n, k in (('g1', 'k1'), ('g2', 'k2'), ('g3', 'k3'), ('g5', 'k5'), ('g6', 'k6'), ('g12', 'p12')):
        a.reg(n, D[k] * 8)
    a.reg('vgs', (D['k5'] - 512) * 64)
    a.reg('dl', 1 << 23)
    a.reg('tl', 0)
    a.reg('first', -1)
    a.reg('zn', 3)
    C = {}
    for n, v in dict(c4096=4096, cm4096=-4096, c65536=65536, c131072=131072, c24=1 << 24, c1023=1023,
                     cskip=SKIPBIT, c32768=32768, c16384=16384, cl960=40579, cl45=8888, c2048=2048,
                     c12288=12288, c24576=24576, cm65536=-65536, cbig=(1 << 46) - 1, ce25=-25 * 4096).items():
        C[n] = a.const(n, v)

    a.JMP('main')

    # ---- SINE: ACC = angle (Q16 turns, any value) -> sin (Q15), interpolated (leaf)
    a.label('SINE')
    a.ST('ang'); a.SHR(6); a.ANDI(1023); a.ST('ix'); a.OUT('ADR'); a.IN('SIN'); a.ST('v0')
    a.LD('ix'); a.ADDI(1); a.ANDI(1023); a.OUT('ADR'); a.IN('SIN'); a.SUB('v0'); a.ST('dv')
    a.LD('ang'); a.ANDI(63); a.MUL('dv'); a.SHR(6); a.ADD('v0'); a.RET()

    # ---- LOG2: ACC = x (> 0) -> 4096 log2 x (Q12), the mantissa interpolated in a 128-step table (leaf)
    a.label('LOG2')
    a.ST('lx'); a.LDI(0); a.ST('le')
    a.label('lgup')
    a.LD('lx'); a.SUB(C['c65536']); a.SKIP('GE'); a.JMP('lgdb')
    a.LD('lx'); a.SUB(C['c131072']); a.SKIP('LT'); a.JMP('lghf')
    a.JMP('lgnm')
    a.label('lgdb'); a.LD('lx'); a.ADD('lx'); a.ST('lx'); a.LD('le'); a.SUB(C['c4096']); a.ST('le'); a.JMP('lgup')
    a.label('lghf'); a.LD('lx'); a.SHR(1); a.ST('lx'); a.LD('le'); a.ADD(C['c4096']); a.ST('le'); a.JMP('lgup')
    a.label('lgnm')
    a.LD('lx'); a.SUB(C['c65536']); a.ST('lf'); a.SHR(9); a.ST('ix'); a.ADDI(LOGB); a.OUT('ADR'); a.IN('EXP')
    a.ST('v0')
    a.LD('ix'); a.ADDI(LOGB + 1); a.OUT('ADR'); a.IN('EXP'); a.SUB('v0'); a.ST('dv')
    a.LD('lf'); a.ANDI(511); a.MUL('dv'); a.SHR(9); a.ADD('v0'); a.ADD('le'); a.ADD(C['c65536']); a.RET()

    # ---- EXP2: ACC = l (Q12) -> 2^(l / 4096) in Q24 (0 below 2^-25; l must stay under 5 * 4096) (leaf)
    a.label('EXP2')
    a.ST('el'); a.SHR(12); a.ST('xi')
    a.LD('el'); a.ANDI(4095); a.ST('xf'); a.SHR(4); a.ST('ix'); a.OUT('ADR'); a.IN('EXP'); a.ST('v0')
    a.LD('ix'); a.ADDI(1); a.OUT('ADR'); a.IN('EXP'); a.SUB('v0'); a.ST('dv')
    a.LD('xf'); a.ANDI(15); a.MUL('dv'); a.SHR(4); a.ADD('v0'); a.ST('em')         # Q14 mantissa
    a.LD('xi'); a.ADDI(10); a.SKIP('LT'); a.JMP('e2ps')                             # k = xi + 10
    a.ADDI(15); a.SKIP('GE'); a.JMP('e2zr')
    a.ADDI(P2B); a.OUT('ADR'); a.IN('EXP'); a.MUL('em'); a.SHR(15); a.RET()
    a.label('e2ps'); a.ADDI(P2B); a.OUT('ADR'); a.IN('EXP'); a.MUL('em'); a.RET()
    a.label('e2zr'); a.LDI(0); a.RET()

    # ---- CH: hold + glide of one knob (precess's): kin = the knob, hh = its hold, gg = its glide (Q3).  The hold
    # follows the knob only when it moves 2 counts or more, reaches either end, or on the first field.  Glide On:
    # 1/16 of the gap per field, never less than half a count, landing exactly; Glide off or the first field: the
    # held value.
    a.label('CH')
    a.LD('kin'); a.SUB('hh'); a.ADDI(1); a.SKIP('GE'); a.JMP('chtk')
    a.SUBI(3); a.SKIP('LT'); a.JMP('chtk')
    a.LD('first'); a.SKIP('GE'); a.JMP('chtk')
    a.LD('kin'); a.SUBI(1); a.SKIP('GE'); a.JMP('chtk')
    a.LD('kin'); a.SUB(C['c1023']); a.SKIP('LT'); a.JMP('chtk')
    a.JMP('chgl')
    a.label('chtk'); a.LD('kin'); a.ST('hh')
    a.label('chgl')
    a.LD('hh'); a.MULI(8); a.ST('t1'); a.SUB('gg'); a.ST('t2')
    a.SKIP('GLIDE'); a.JMP('chsn')
    a.LD('first'); a.SKIP('GE'); a.JMP('chsn')
    a.LD('t2'); a.abs_('t3')
    a.SUBI(65); a.SKIP('LT'); a.JMP('ches')
    a.ADDI(60); a.SKIP('LT'); a.JMP('chst')
    a.label('chsn'); a.LD('t1'); a.ST('gg'); a.RET()
    a.label('ches'); a.LD('t2'); a.SHR(4); a.ADD('gg'); a.ST('gg'); a.RET()
    a.label('chst'); a.LDI(4); a.ST('t1'); a.LD('t2'); a.SKIP('GE'); a.LDI(-4); a.SKIP('LT'); a.LD('t1')
    a.ADD('gg'); a.ST('gg'); a.RET()

    a.label('main')
    for n in ('XS', 'YS', 'IHY', 'X0', 'LHM', 'CW', 'IHX'):
        a.IN(n); a.ST(n.lower())

    # ---- knob holds + glides (K5's glide is unused: Drift has its own speed glide; K4 is the stepped Count)
    for inp, h, g in (('K1', 'h1', 'g1'), ('K2', 'h2', 'g2'), ('K3', 'h3', 'g3'), ('K5', 'h5', 'g5'),
                      ('K6', 'h6', 'g6'), ('P12', 'h12', 'g12')):
        a.IN(inp); a.ST('kin'); a.LD(h); a.ST('hh'); a.LD(g); a.ST('gg'); a.CALL('CH')
        a.LD('hh'); a.ST(h); a.LD('gg'); a.ST(g)

    # ---- COUNT: zone zc = K4 >> 8; the latched zone zn follows only from 8 counts inside the new zone (the knob's
    # two ends are inside their zones, so a knob resting at either end reaches them); the first field latches.
    a.IN('K4'); a.ST('k4r'); a.SHR(8); a.ST('zc')
    a.LD('first'); a.SKIP('GE'); a.JMP('zset')
    a.LD('zc'); a.SUB('zn'); a.SKIP('LT'); a.JMP('zge')
    # zc < zn: take it when k4 <= 256 zc + 247
    a.LD('zc'); a.MULI(256); a.ADDI(247); a.SUB('k4r'); a.SKIP('LT'); a.JMP('zset'); a.JMP('zdone')
    a.label('zge')
    a.LD('zc'); a.SUB('zn'); a.SUBI(1); a.SKIP('GE'); a.JMP('zdone')               # zc == zn: keep
    # zc > zn: take it when k4 >= 256 zc + 8
    a.LD('zc'); a.MULI(256); a.ADDI(8); a.ST('t0'); a.LD('k4r'); a.SUB('t0'); a.SKIP('LT'); a.JMP('zset')
    a.JMP('zdone')
    a.label('zset'); a.LD('zc'); a.ST('zn')
    a.label('zdone')
    # N = 6, 8, 12, 16: NQ = N 65536, IVN = 2^18 / N
    lab = [a.new() for _ in range(4)]
    a.LD('zn'); a.SKIP('GE'); a.JMP(lab[0])
    a.SUBI(1); a.SKIP('GE'); a.JMP(lab[0])
    a.SUBI(1); a.SKIP('GE'); a.JMP(lab[1])
    a.SUBI(1); a.SKIP('GE'); a.JMP(lab[2])
    a.JMP(lab[3])
    nend = a.new()
    for i, n in enumerate(COUNTS):
        a.label(lab[i])
        a.LDI(n); a.ST('nn'); a.LDI(int(round(262144.0 / n)) >> 5); a.MULI(32); a.ST('ivn'); a.JMP(nend)
    a.label(nend)
    a.LD('nn'); a.MULI(1024); a.MULI(64); a.ST('nq')
    a.CALL('LOG2'); a.ST('lnq')

    # ---- CAMERA gain step: gst = CW (K6 / 1023)^2 / 64 (white = 150 virtual px of shrink at 100 %); the Osc
    # lattice's mean (111) maps to OFF, which the beam subtracts when Source = Osc (a bipolar lattice)
    a.LD('g6'); a.MUL('g6'); a.SHR(10); a.MUL('cw'); a.SHR(22); a.OUT('GST'); a.ST('t0')
    a.LDI(111); a.MUL('t0'); a.SHR(7); a.OUT('OFF')

    # ---- DRIFT (Hypnos): speed glide 1/8 per field (Q6); |v| < 24 counts still, else 2^(ls/64 - 11) step per
    # field, ls = min(512, u + u/16), u = |v| - 24.  One step = 2^24 of dl (the slide phase); tl (2 theta0, one
    # turn of 2 theta = 2^24) turns back at 1/32 of the rate.
    a.LD('h5'); a.SUBI(512); a.MULI(64); a.ST('t1')
    a.SKIP('GLIDE'); a.JMP('vsn')
    a.LD('first'); a.SKIP('GE'); a.JMP('vsn')
    a.LD('t1'); a.SUB('vgs'); a.SHR(3); a.ADD('vgs'); a.ST('vgs'); a.JMP('vdec')
    a.label('vsn'); a.LD('t1'); a.ST('vgs')
    a.label('vdec')
    a.LD('vgs'); a.SHR(6); a.ST('v'); a.abs_('t3'); a.SUBI(24); a.SKIP('GE'); a.JMP('dd')
    a.ST('u'); a.SHR(4); a.ADD('u'); a.SUBI(512); a.SKIP('LT'); a.LDI(0); a.ADDI(512)
    a.ST('ls'); a.SHR(6); a.ST('k'); a.MULI(64); a.ST('t0'); a.LD('ls'); a.SUB('t0'); a.MULI(4)
    a.OUT('ADR'); a.IN('EXP'); a.SHR(1); a.ST('m')
    a.LD('k'); a.ADDI(P2B); a.OUT('ADR'); a.IN('EXP'); a.MUL('m'); a.ST('spd')
    a.SHR(5); a.ST('spt')
    a.LD('v'); a.SKIP('LT'); a.JMP('fwd')
    a.LD('dl'); a.SUB('spd'); a.SKIP('GE'); a.ADD(C['c24']); a.ST('dl')
    a.LD('tl'); a.ADD('spt'); a.ST('t0'); a.SUB(C['c24']); a.SKIP('GE'); a.LD('t0'); a.ST('tl')
    a.JMP('dd')
    a.label('fwd')
    a.LD('dl'); a.ADD('spd'); a.ST('t0'); a.SUB(C['c24']); a.SKIP('GE'); a.LD('t0'); a.ST('dl')
    a.LD('tl'); a.SUB('spt'); a.SKIP('GE'); a.ADD(C['c24']); a.ST('tl')
    a.label('dd')

    # ---- FAN (Q16 turns of 2 theta at 100 %), SCALE: lL = log2 L (Q12), L = 960 3^((K3 - 512) / 512) virtual px
    a.LD('g12'); a.MULI(8); a.ST('fan')
    a.LD('g3'); a.ADD(C['cm4096']); a.MULI(1623); a.SHR(10); a.ADD(C['cl960']); a.ST('lL')
    a.SUB('lnq'); a.ST('lA0')                                                      # log2 (L / NQ)
    a.LD('lL'); a.SUB(C['c4096']); a.ST('lc')                                      # Area: c = L / 2
    a.LD('lhm'); a.ADD(C['cl45']); a.ST('lmc')                                     # log2 (MC hm)

    # ---- per-mode products (Q8): hx^2, hy^2, hx hy
    a.LD('xs'); a.MUL('xs'); a.MULI(64); a.ST('hx2')
    a.LD('ys'); a.MUL('ys'); a.SHR(8); a.ST('hy2')
    a.LD('xs'); a.MUL('ys'); a.SHR(1); a.ST('hxy')

    # ---- CENTRE (Q4 virtual px): xc = (g1 - 4096) 15/4, yc = -(g2 - 4096) 135/64 (down positive).
    # n4 = 4 (n_c + 2) (pixels, Q2; the line's DDA starts two pixels early), m4 = 4 m_c (lines, Q2).
    a.LD('g1'); a.ADD(C['cm4096']); a.MULI(15); a.SHR(2); a.ADD('x0'); a.MUL('ihx'); a.SHR(17); a.ADDI(8)
    a.ST('n4')
    a.LDI(0); a.SUB('g2'); a.ADD(C['c4096']); a.MULI(135); a.SHR(6); a.ST('t0')
    a.LD('ys'); a.SHR(5); a.ADDI(-2048); a.ADDI(-2048); a.ADDI(-2048); a.ADDI(-2048); a.ADDI(-448); a.ST('t1')
    a.LD('t0'); a.SUB('t1'); a.MUL('ihy'); a.SHR(18); a.ST('m4')
    a.LD('n4'); a.MUL('n4'); a.ST('N2')
    a.LD('n4'); a.MUL('m4'); a.ST('NM')
    a.LD('m4'); a.MUL('m4'); a.ST('M2')
    a.LDI(4); a.SUB('n4'); a.SUB('n4'); a.MULI(4); a.ST('P1N')                    # 16 (1 - 2 n)  (Q2 x 4)
    a.LDI(4); a.SUB('m4'); a.SUB('m4'); a.MULI(4); a.ST('P1M')
    a.LD('n4'); a.MULI(4); a.ST('n16')
    a.LD('m4'); a.MULI(4); a.ST('m16')

    # ---- the ellipses, k = 0 .. 15
    a.LDI(0); a.ST('kk')
    a.label('loop')
    a.LD('kk'); a.OUT('KX')
    a.LD('kk'); a.SUB('nn'); a.SKIP('LT'); a.JMP('eskip')                         # k >= N: off
    a.LD('kk'); a.MULI(1024); a.MULI(64); a.ST('t0'); a.LD('dl'); a.SHR(8); a.ADD('t0'); a.ST('X')
    a.SUBI(16); a.SKIP('GE'); a.JMP('eskip')                                      # X < 16: vanished
    a.LD('nq'); a.SUB('X'); a.ST('Y'); a.SUBI(16); a.SKIP('GE'); a.JMP('eskip')
    a.LD('X'); a.CALL('LOG2'); a.ST('lX')
    a.LD('Y'); a.CALL('LOG2'); a.ST('lY')
    # semi-axes (log2, Q12)
    a.SKIP('AREA'); a.JMP('lad')
    a.LD('lX'); a.SUB('lY'); a.SHR(1); a.ST('t0'); a.LD('lc'); a.ADD('t0'); a.ST('la')
    a.LD('lc'); a.SUB('t0'); a.ST('lb'); a.JMP('lsem')
    a.label('lad')
    a.LD('lA0'); a.ADD('lX'); a.ST('la')
    a.LD('lA0'); a.ADD('lY'); a.ST('lb')
    a.label('lsem')
    # the minor axis and the fade: r = 2^(lm - lmc) (Q15) when lm < lmc (then the minor takes lmc)
    a.LD(C['c32768']); a.ST('rr')
    a.LD('la'); a.SUB('lb'); a.SKIP('LT'); a.JMP('bmin')
    a.LD('la'); a.SUB('lmc'); a.SKIP('LT'); a.JMP('nofd'); a.ST('lr'); a.LD('lmc'); a.ST('la'); a.JMP('fade')
    a.label('bmin')
    a.LD('lb'); a.SUB('lmc'); a.SKIP('LT'); a.JMP('nofd'); a.ST('lr'); a.LD('lmc'); a.ST('lb')
    a.label('fade')
    a.LD('lr'); a.ADD(C['c24576']); a.SKIP('GE'); a.JMP('eskip')                  # r < 1/64: off
    a.LD('lr'); a.CALL('EXP2'); a.SHR(9); a.ST('rr')                               # Q24 -> Q15
    a.label('nofd')
    # lm = min(la, lb) (after the floor); lK = log2 K = 3 + lm - lhm
    a.LD('la'); a.SUB('lb'); a.SKIP('LT'); a.JMP('lmb')
    a.LD('la'); a.ST('lm'); a.JMP('lmk')
    a.label('lmb'); a.LD('lb'); a.ST('lm')
    a.label('lmk')
    a.LD('lm'); a.ADD(C['c12288']); a.SUB('lhm'); a.ST('lK')
    a.ADD(C['cm65536']); a.CALL('EXP2'); a.ST('K8')                               # K (Q8)
    a.LD('la'); a.ADD('la'); a.ST('t0'); a.LD('lK'); a.SUB('t0'); a.CALL('EXP2'); a.ST('P')
    a.LD('lb'); a.ADD('lb'); a.ST('t0'); a.LD('lK'); a.SUB('t0'); a.CALL('EXP2'); a.ST('R')
    a.LD('P'); a.ADD('R'); a.ST('S'); a.LD('P'); a.SUB('R'); a.ST('Dl')
    a.LD('hx2'); a.MUL('S'); a.SHR(8); a.ST('sx')
    a.LD('hx2'); a.MUL('Dl'); a.SHR(8); a.ST('dx')
    a.LD('hy2'); a.MUL('S'); a.SHR(8); a.ST('sy')
    a.LD('hy2'); a.MUL('Dl'); a.SHR(8); a.ST('dy')
    a.LD('hxy'); a.MUL('Dl'); a.SHR(8); a.ST('dxy')
    # 2 theta (Q16 turns) = tl / 256 + FAN |2 s - 1|;  |2 s - 1| (Q16) = (|2 X - NQ| / 4) IVN / 2^16
    a.LD('X'); a.ADD('X'); a.SUB('nq'); a.abs_('t3'); a.SHR(2); a.MUL('ivn'); a.SHR(16); a.MUL('fan'); a.SHR(16)
    a.ST('t0'); a.LD('tl'); a.SHR(8); a.ADD('t0'); a.ST('th')
    a.ADD(C['c16384']); a.CALL('SINE'); a.ST('cs')
    a.LD('th'); a.CALL('SINE'); a.ST('sn')
    # alpha, gamma, beta (Q24 -> Q18, rounded); beta in y-down coordinates
    a.LD('cs'); a.MUL('dx'); a.SHR(15); a.ADD('sx'); a.SHR(1); a.ADDI(32); a.SHR(6); a.ST('al')
    a.LD('cs'); a.MUL('dy'); a.SHR(15); a.ST('t0'); a.LD('sy'); a.SUB('t0'); a.SHR(1); a.ADDI(32); a.SHR(6)
    a.ST('ga')
    a.LD('sn'); a.MUL('dxy'); a.SHR(15); a.ADDI(32); a.SHR(6); a.ST('t0'); a.LDI(0); a.SUB('t0'); a.ST('be')
    # F0 = al N2 + be NM + ga M2 - K + (K + 8)(1 - r)   (Q22)
    a.LD('al'); a.MUL('N2'); a.ST('t0')
    a.LD('be'); a.MUL('NM'); a.ADD('t0'); a.ST('t0')
    a.LD('ga'); a.MUL('M2'); a.ADD('t0'); a.ST('t0')
    a.LD(C['c16384']); a.MUL('K8'); a.ST('t1'); a.LD('t0'); a.SUB('t1'); a.ST('t0')
    a.LD('K8'); a.ADD(C['c2048']); a.ST('t1'); a.LD(C['c32768']); a.SUB('rr'); a.MUL('t1'); a.SHR(1)
    a.ADD('t0'); a.ST('F0')
    # D0 = al 4 P1N - be 4 m4 ;  E0 = ga 4 P1M - be 4 n4 ;  EE = 32 ga ;  G = 16 be ;  DDW = al
    a.LD('be'); a.MUL('m16'); a.ST('t0'); a.LD('al'); a.MUL('P1N'); a.SUB('t0'); a.ST('D0')
    a.LD('be'); a.MUL('n16'); a.ST('t0'); a.LD('ga'); a.MUL('P1M'); a.SUB('t0'); a.ST('E')
    a.LD('ga'); a.MULI(32); a.ST('EE')
    a.LD('be'); a.MULI(16); a.ST('G')
    a.LD('al'); a.ST('DDW')
    a.JMP('enext')
    a.label('eskip')
    a.LDI(0); a.ST('F0'); a.ST('E'); a.ST('D0'); a.ST('EE'); a.ST('G')
    a.LD(C['cskip']); a.ST('DDW')
    a.label('enext')
    a.LD('kk'); a.ADDI(1); a.ST('kk'); a.SUBI(N_ELL); a.SKIP('GE'); a.JMP('loop')

    a.LDI(0); a.ST('first')
    a.HALT()
    return a


_ASM = PROGRAM()
UCODE = _ASM.words()
RF_INIT = [0] * 512
for _n, _i in _ASM.regs.items():
    RF_INIT[_i] = _ASM.init[_n] & ((1 << RFW) - 1)


# ---------------------------------------------------------------------------------------------------------
# emulator (the integer model's per-field arithmetic; astroid.vhd's engine does exactly this)
# ---------------------------------------------------------------------------------------------------------
def _sx(v, bits):
    v &= (1 << bits) - 1
    return v - (1 << bits) if v >> (bits - 1) else v


def emulate(inp, flags, rf, pc=0, max_instr=400000):
    """inp: dict over INS names; flags: GLIDE, AREA, FINE, SRC (0/1); rf: register file (list of 512, updated in
    place; the per-ellipse slots land at 256 + 8 k + slot, i.e. the bank the engine writes).  Returns (outs,
    clocks): outs = dict of OUT side effects ('GST', 'OFF')."""
    acc = 0; lr = 0; adr = 0; x = 0
    outs = {}
    clocks = 1
    inv = {v: k for k, v in INS.items()}

    def addr(arg):
        if arg & 0x100:
            return 256 + 8 * x + (arg & 7)
        return arg & 0xFF
    for _ in range(max_instr):
        w = UCODE[pc]; op = w >> 12; arg = w & 0xFFF
        npc = pc + 1
        clocks += 4
        if op in (0, 1, 2, 3):
            b = _sx(rf[addr(arg)], RFW)
        elif op in (4, 5, 7):
            b = _sx(arg, 12)
        if op in (0, 4):
            acc = b
        elif op in (1, 5):
            acc = _sx(acc + b, RFW)
        elif op == 2:
            acc = _sx(acc - b, RFW)
        elif op == 6:
            acc = acc & arg
        elif op in (3, 7):
            acc = _sx(_sx(acc, 20) * _sx(b, 28), RFW)
            clocks += 38
        elif op == 8:
            rf[addr(arg)] = acc & ((1 << RFW) - 1)
        elif op == 9:
            n = arg & 15
            if n == INS['SIN']:
                acc = SIN[adr & 1023]
            elif n == INS['EXP']:
                acc = EXP[adr & 511]
            else:
                acc = inp[inv[n]]
        elif op == 10:
            n = arg & 15
            if n == OUTS['ADR']:
                adr = acc & 1023
            elif n == OUTS['KX']:
                x = acc & 15
            elif n == OUTS['GST']:
                outs['GST'] = acc & 0xFFFF
            elif n == OUTS['OFF']:
                outs['OFF'] = acc & 0xFFFF
        elif op == 11:
            acc >>= (arg & 31)
            clocks += 2 * (arg & 31) - 2
        elif op == 12:
            c = arg & 7
            t = (acc < 0) if c == 0 else bool(flags[{1: 'GLIDE', 2: 'AREA', 3: 'FINE', 4: 'SRC'}[c]])
            if arg & 8:
                t = not t
            if t:
                npc = pc + 2
        elif op == 13:
            npc = arg & 1023
        elif op == 14:
            lr = pc + 1; npc = arg & 1023
        else:
            if arg == 0:
                npc = lr
            elif arg == 1:
                break
        pc = npc
    else:
        raise RuntimeError("microprogram did not halt")
    return outs, clocks


# ---------------------------------------------------------------------------------------------------------
def iir_shift(tid):
    """the camera's vertical one-pole shift: about 64 virtual lines in every mode"""
    if tid in (0, 8):
        return 4
    if tid in (5, 6, 14, 1, 2, 10, 4, 12):
        return 5
    return 6


def vhd_int_table(name, width, vals):
    return "    type t_%s is array (0 to %d) of unsigned(%d downto 0);\n    constant %s : t_%s := (%s);" % (
        name.lower(), len(vals) - 1, width - 1, name, name.lower(),
        ", ".join('to_unsigned(%d, %d)' % (v, width) for v in vals))


def vhd_table(name, typ, depth, width, vals):
    hexw = (width + 3) // 4
    mask = (1 << (hexw * 4)) - 1
    lines = ["    type %s is array (0 to %d) of %s(%d downto 0);" % ("t_" + name.lower(), depth - 1, typ, hexw * 4 - 1),
             "    constant %s : %s := (" % (name, "t_" + name.lower())]
    items = ['x"%0*X"' % (hexw, v & mask) for v in vals]
    for i in range(0, len(items), 16):
        lines.append("        " + ", ".join(items[i:i + 16]) + ("," if i + 16 < len(items) else ""))
    lines.append("    );")
    return "\n".join(lines)


def vhd_utable(name, depth, width, vals):
    lines = ["    type %s is array (0 to %d) of unsigned(%d downto 0);" % ("t_" + name.lower(), depth - 1, width - 1),
             "    constant %s : %s := (" % (name, "t_" + name.lower())]
    items = ['to_unsigned(%d, %d)' % (v, width) for v in vals]
    for i in range(0, len(items), 8):
        lines.append("        " + ", ".join(items[i:i + 8]) + ("," if i + 8 < len(items) else ""))
    lines.append("    );")
    return "\n".join(lines)


def main():
    assert len(UCODE) <= 1024, len(UCODE)
    uc = UCODE + [0xF001] * (1024 - len(UCODE))
    parts = ["-- Generated by astroid.py -- DO NOT EDIT.",
             "library ieee;", "use ieee.std_logic_1164.all;", "use ieee.numeric_std.all;", "",
             "package astroid_pkg is",
             vhd_table("C_AS_UC", "std_logic_vector", 1024, 16, uc),
             vhd_table("C_AS_RFI", "std_logic_vector", 512, 48, RF_INIT),
             vhd_table("C_AS_SIN", "std_logic_vector", 1024, 16, SIN),
             vhd_table("C_AS_EXP", "std_logic_vector", 512, 16, EXP),
             vhd_utable("C_AS_Y", 1024, 10, Y_ROM),
             "    -- per timing ID (registers_in(8)(3 downto 0)): the engine's mode inputs and the camera's IIR shift"]
    mcs = [mode_consts(t) for t in range(16)]
    for key, w in (('XS', 3), ('YS', 11), ('IHY', 17), ('IHX', 16), ('X0', 14), ('LHM', 14), ('CW', 15)):
        parts.append(vhd_int_table("C_AS_M" + key, w, [m[key] for m in mcs]))
    parts.append(vhd_int_table("C_AS_MSH", 3, [iir_shift(t) for t in range(16)]))
    parts.append(vhd_int_table("C_AS_MOYS", 10, [(m['YS'] * 121) >> 8 for m in mcs]))     # the Osc's line step
    parts += ["end package astroid_pkg;", ""]
    with open(os.path.join(HERE, "astroid_pkg.vhd"), "w") as f:
        f.write("\n".join(parts))


if __name__ == "__main__":
    main()
