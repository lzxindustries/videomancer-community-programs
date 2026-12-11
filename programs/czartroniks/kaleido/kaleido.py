#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
KALEIDO v0.1.0 (Straightedge) - build hook.  Writes kaleido_pkg.vhd next to this file (pure python: the builder
runs it with the system python3).  The integer model (.straightedge_work/rb_kaleido/imodel.py) imports this file
and runs the same microprogram through emulate(), so the per-field arithmetic has one source.

Package contents (block-RAM ROMs):
  C_KL_TAB 1024 x 16   the engine's table: 0 .. 255 round(32768 * 2^(i/256)); 256 .. 511 a quarter sine
                       round(32768 * sin(pi/2 * j/256)); 512 + 4 tid .. the mode constants kx, lgu, iu, sc
  C_KL_UC   2048 x 16  the per-field microprogram (PROGRAM below)
  C_KL_RFI  256 x 32   the engine's register file at power-up (knob holds and glides at the TOML defaults,
                       constants)
  C_KL_RG   256 x 4    Rosette region: (K4 step, sign of bank DDA 0, bank DDAs >= 0) -> family slot | sign << 3

The per-field engine is Hardline flute's (as in windrose): a 37-bit accumulator, a 256 x 32-bit register file,
one adder, a serial 18 x 18 signed multiplier (ACC(17:0) x operand) and a serial right shift; micro-op = 4-bit
opcode + 12-bit operand.  It runs once per field (started at the vblank zone) and writes one bank of the DDA
table and one bank of the tone table while the other banks are being drawn:
  DDA table word d * 4 + 0 / 1 / 2   DDA d: the pixel step, the line wrap, the field seed (one bank = 128 words)
       d = 0 .. 7    the bank (25 bit): Rosette the mirror normals (Q12 anti-aliasing units), Lattice the
                     chamber's line forms (one lattice period = 2^25)
       d = 8 + 8 k + j   glass family k, slot j (24 bit, one period = 2^24)
  word 3             region word: K4 step | Fine << 4 | Lattice << 5 | chamber << 6 | mirror half width << 8
  word 35 + 32 k     family k: s = AA shift - 10 | (hw + 8) << s << 4;  39 + 32 k: its drift phase (24 bit);
                     43 + 32 k: (hw - 8) << s (signed)
  tone table entry q * 128 + s (q = camera level, s = the summed coverage): 10-bit luma
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))

NS = [1, 2, 3, 4, 6, 8]                      # mirrors per K4 step (2N-fold); bank B = N (even) or 2N (odd)
LEAD = 5                                     # the bank's line window starts this many clocks early (region pipeline)
NEXTRA = 8                                   # DDA steps per line = width + NEXTRA
C_DDA = 128                                  # constants block
DEFAULTS = dict(k1=512, k2=512, k3=512, k5=650, k6=1023, p12=512)
# angles: 2^26 per turn (the SIN routine takes a quarter turn = 2^24)
TURN = 1 << 26
TH0 = 3 << 24                                # the first mirror points up (-90 degrees)
FAM_ANG = [int(round(a / 360.0 * TURN)) for a in (8.0, 62.0, 118.0)]   # rest angles in the wedge frame
FAM_LR = [0, -69, 64]                        # log2 period ratio (Q8): 1, 0.83, 1.19
FAM_SQ = [0, -295, -388]                     # the squeeze at P12 100 % (Q8): x 0.45, x 0.35
FAM_RATE = [32, -24, 21]                     # turn / slide rates (x 1/32 of the Drift speed): 1, -3/4, 2/3
ROT_RATE = -2                                # the mirrors turn at -1/16 of the families' rate
LB = 2024                                    # log2(240) (Q8): the base pitch is 240 virtual px at Scale 50 %
# Lattice: chamber 0 = 45-45-90 (2 line forms, period 2a), 1 = 60-60-60, 2 = 30-60-90 (3 line forms, period 3h)
# per chamber and family: the integer direction (i, j) on the two line forms, log2 |gradient| (Q8)
LAT_IJ = [[(1, 1), (3, 1), (2, 0)], [(2, 1), (3, 1), (2, 2)], [(2, 1), (3, 1), (2, 2)]]
LAT_LG = [[128, 425, 256], [203, 359, 256], [203, 359, 256]]
LAT_LC = [256, 512, 512]                     # log2(lattice period / base pitch) (Q8): 2a = 2 P, 3h = 4 P
CAM_LIFT = [0, 64, 141, 230]                 # the camera lift per level, of the way to white (Q8) at K6 100 %


# per timing ID (registers_in(8)(3 downto 0)): kx = 128 xs / ys (Q15), lgu = log2(ys / 256) (Q8), iu = 256 / ys
# (Q16), sc = 2 / xs (Q15); ys = virtual px per line (Q8), xs = half virtual px per pixel
def _mode(tid):
    ys = {0: 1138, 4: 576, 8: 960, 12: 480, 5: 384, 6: 384, 14: 384, 1: 512, 2: 512, 10: 512}.get(tid, 256)
    xs = 4 if tid in (0, 4, 8, 12) else (3 if tid in (5, 6, 14) else 2)
    return (int(round(32768 * 128.0 * xs / ys)), int(round(256 * math.log2(ys / 256.0))),
            int(round(65536 * 256.0 / ys)), int(round(32768 * 2.0 / xs)))


def _fine(s):
    n = min(s >> 4, 7)
    f = [int(round(1024 * (1 - 0.2 ** k))) for k in range(9)]
    return f[n] + (((f[n + 1] - f[n]) * (s & 15)) >> 4)


def _ink(s):
    m = s & 31
    return (m if m < 16 else 32 - m) << 6


def tab_rom():
    e = [int(round(32768 * 2 ** (i / 256.0))) for i in range(256)]
    s = [min(int(round(32768 * math.sin(math.pi / 2 * i / 256.0))), 32767) for i in range(256)]
    m = []
    for tid in range(16):
        m += list(_mode(tid))                                     # 512 .. 575
    r = []
    for n in NS:                                                  # 576 .. 581 Dl / 512; 584 .. 589 rc
        b = n if n % 2 == 0 else 2 * n
        r.append(int(round((1 << 25) / b / 512.0)))
    r += [0, 0] + [(n & 1) * 16 + (n if n % 2 == 0 else 2 * n) for n in NS] + [0, 0]
    r += CAM_LIFT                                                 # 592 .. 595: the camera lift per level (Q8)
    pad = [0] * (640 - 512 - len(m) - len(r))
    return e + s + m + r + pad + [_fine(i) for i in range(128)] + [_ink(i) for i in range(128)] + [0] * 128


TAB = tab_rom()

# ---------------------------------------------------------------------------------------------------------
# micro-assembler (Hardline flute's, with three more skip conditions and the tone-table outputs)
# ---------------------------------------------------------------------------------------------------------
OPC = dict(LD=0, ADD=1, SUB=2, MUL=3, LDI=4, ADDI=5, SUBI=6, MULI=7, ST=8, IN=9, OUT=10, SHR=11, SKIP=12,
           JMP=13, CALL=14, SPC=15)
INS = dict(K1=0, K2=1, K3=2, K4=3, K5=4, K6=5, SW=6, P12=7, TID=8, XS=9, IL=10, ROM=11, W=12, NZ=13, HN=14, ZERO=15)
CONDS = dict(LT=0, GLIDE=1, LAT=2, INK=3, FINE=4, GE=8, NGLIDE=9, NLAT=10, NINK=11, NFINE=12)
OUTS = dict(ADR=0, TA=1, TD=2, YA=3, YD=4)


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

    # macros ------------------------------------------------------------------------------------------
    def abs_(self, tmp):
        d = self.new()
        self.ST(tmp); self.SKIP('LT'); self.JMP(d); self.LDI(0); self.SUB(tmp)
        self.label(d)

    def const(self, v):
        n = 'C%d' % v if v >= 0 else 'CM%d' % (-v)
        self.reg(n, v)
        return n

    def ldc(self, v):
        if -2048 <= v <= 2047:
            self.LDI(v)
        else:
            self.LD(self.const(v))

    def shl(self, n, tmp):
        """ACC <<= n by doubling (no 18-bit limit; mod 2^32)"""
        for _ in range(n):
            self.ST(tmp); self.ADD(tmp)

    def bit0(self, r, tmp):
        """ACC = r & 1 (r >= 0)"""
        self.LD(r); self.SHR(1); self.MULI(2); self.ST(tmp); self.LD(r); self.SUB(tmp)

    def kcase(self, r, bodies, done):
        """switch on the small register r (0 .. len - 1): emit bodies[i]() then jump to done"""
        labs = [self.new() for _ in bodies]
        for i in range(len(bodies) - 1):
            self.LD(r); self.SUBI(i + 1); self.SKIP('GE'); self.JMP(labs[i])
        bodies[-1](); self.JMP(done)
        for i in range(len(bodies) - 1):
            self.label(labs[i]); bodies[i](); self.JMP(done)

    def expi(self, bb, l):
        """ACC = 32768 * 2^((256 - b) / 256) for b = register bb in 0 .. 255 (65536 at b = 0)"""
        z, y = self.new(), self.new()
        self.LD(bb); self.SUBI(1); self.SKIP('GE'); self.JMP(z)
        self.LDI(0); self.SUB(bb); self.ADDI(256); self.OUT('ADR'); self.IN('ROM'); self.JMP(y)
        self.label(z); self.LD(self.const(65536))
        self.label(y)


T_START = 3000


def _speed(k5):
    """the microprogram's Drift decode (Hypnos SPEED): step per field in 2^-20 cycles, signed"""
    v = k5 - 512
    if abs(v) < 24:
        return 0
    u = abs(v) - 24
    ls = u + (u >> 5) + (u >> 6)
    sp = (TAB[(ls & 63) * 4] >> 7) << (ls >> 6)
    return -sp if v < 0 else sp


def PROGRAM():
    a = Asm()
    D = DEFAULTS
    for n, v in (('h1', D['k1']), ('h2', D['k2']), ('h3', D['k3']), ('h5', D['k5']), ('h6', D['k6']),
                 ('hp', D['p12'])):
        a.reg(n, v)
    for n, v in (('a1', D['k1']), ('a2', D['k2']), ('a3', D['k3']), ('a5', D['k5']), ('a6', D['k6']),
                 ('ap', D['p12'])):
        a.reg(n, v * 64)
    # the motion accumulators start where T_START fields of the default Drift leave them (a mid-tumble picture)
    sp = _speed(D['k5'])
    a.reg('G', (T_START * sp * ROT_RATE) & 0xFFFFFFFF)
    for kk in range(3):
        a.reg('T%d' % kk, (T_START * sp * FAM_RATE[kk]) & 0xFFFFFFFF)
    for kk in range(3):
        a.reg('S%d' % kk, (T_START * sp * FAM_RATE[kk]) & 0xFFFFFFFF)
    C = a.const

    a.JMP('main')

    # ---- SIN: ACC = 32768 sin(2 pi phi / 2^26) for phi = ACC (|phi| < 2^31); signed Q15.  A leaf.
    a.label('SIN')
    a.ST('sp'); a.SHR(26); a.MULI(1024); a.MULI(1024); a.shl(6, 'x0'); a.ST('x0'); a.LD('sp'); a.SUB('x0')   # 0 .. 2^26
    a.ST('sp'); a.LDI(0); a.ST('qn'); a.LD('sp'); a.SUB(C(1 << 25)); a.SKIP('GE'); a.JMP('sn0')
    a.ST('sp'); a.LDI(1); a.ST('qn')                                 # the second half turn negates
    a.label('sn0')
    a.LD('sp'); a.SUB(C(1 << 24)); a.SKIP('GE'); a.JMP('sn1')
    a.LD(C(1 << 25)); a.SUB('sp'); a.ST('sp')                        # the second quarter mirrors
    a.label('sn1')
    a.LD('sp'); a.SHR(16); a.ST('si'); a.ADDI(256); a.OUT('ADR'); a.IN('ROM'); a.ST('s0')
    a.LD('si'); a.ADDI(257); a.OUT('ADR'); a.IN('ROM'); a.SUB('s0'); a.ST('sd')
    a.LD('si'); a.MULI(256); a.MULI(256); a.ST('x0'); a.LD('sp'); a.SUB('x0')
    a.MUL('sd'); a.SHR(16); a.ADD('s0'); a.ST('x0')
    a.LD('qn'); a.SUBI(1); a.SKIP('GE'); a.JMP('sn2')
    a.LDI(0); a.SUB('x0'); a.RET()
    a.label('sn2')
    a.LD('x0'); a.RET()

    # ---- GEN: one DDA's table words from its step / line-step mantissas stm, lsm and its shift nsh >= 0:
    #      step = stm << nsh, wrap = (lsm - M2 stm) << nsh, seed = soff - (((stm Xd + lsm Yc) >> 4) << nsh);
    #      Xd = the centre column.  A leaf.
    a.label('GEN')
    a.LD('tb'); a.OUT('TA'); a.ADDI(4); a.ST('tb')
    a.LD('stm'); a.ST('g0'); a.MUL('M2'); a.ST('g1'); a.LD('lsm'); a.SUB('g1'); a.ST('g1')
    a.LD('stm'); a.MUL('Xd'); a.ST('g2'); a.LD('lsm'); a.MUL('Yc'); a.ADD('g2'); a.SHR(4); a.ST('g2')
    a.LD('nsh'); a.ST('gn')
    a.label('gl')
    a.LD('gn'); a.SUBI(1); a.SKIP('GE'); a.JMP('gd'); a.ST('gn')
    a.LD('g0'); a.ADD('g0'); a.ST('g0'); a.LD('g1'); a.ADD('g1'); a.ST('g1'); a.LD('g2'); a.ADD('g2'); a.ST('g2')
    a.JMP('gl')
    a.label('gd')
    a.LD('g0'); a.OUT('TD'); a.LD('g1'); a.OUT('TD'); a.LD('soff'); a.SUB('g2'); a.OUT('TD'); a.RET()

    # ---- FAMP: a family's period constants from Lk (log2 of the period in AA units, Q8) and df (duty factor,
    #      Q14): e = round(Lk / 256); SY = 2^(24 - Lk / 256) >> (10 - a) (mantissa), SX = SY kx; nsh = 10 - a;
    #      the AA shift sh = 20 - e (Fine 21 - e); the half width hw (Q4 units): Bold df >> (12 - e) (half the
    #      period at df = 1), Fine 1 AA unit x df (2-unit lines: 2 px at 1080p, 2 rows in every mode).
    #      Writes the family's constants words (kk = family).
    #      A leaf.
    a.label('FAMP')
    a.LD('Lk'); a.ADDI(128); a.SHR(8); a.ST('e')
    a.LD('Lk'); a.SHR(8); a.ST('x1'); a.MULI(256); a.ST('x0'); a.LD('Lk'); a.SUB('x0'); a.ST('bb')
    a.expi('bb', 'f'); a.ST('SY'); a.MUL('kx'); a.SHR(15); a.ST('SX')
    a.LDI(10); a.SUB('x1'); a.ST('nsh')
    a.LD('e'); a.MULI(256); a.SUB('Lk'); a.SKIP('LT'); a.JMP('fp')
    a.ADDI(256); a.OUT('ADR'); a.IN('ROM'); a.SHR(1); a.JMP('fq')
    a.label('fp'); a.OUT('ADR'); a.IN('ROM')
    a.label('fq'); a.ST('sg')
    a.SKIP('FINE'); a.JMP('fb')
    a.LD('sg'); a.SHR(11); a.MUL('df'); a.SHR(14); a.ST('hw'); a.LDI(21); a.JMP('fe')
    a.label('fb')
    a.LD('df'); a.ST('hw'); a.LDI(12); a.SUB('e'); a.ST('x2')
    a.label('fl')
    a.LD('x2'); a.SUBI(1); a.SKIP('GE'); a.JMP('fz'); a.ST('x2'); a.LD('hw'); a.SHR(1); a.ST('hw'); a.JMP('fl')
    a.label('fz'); a.LDI(20)
    a.label('fe')
    a.SUB('e'); a.SUBI(10); a.ST('x0'); a.ST('x3')                    # s = AA shift - 10 (0 .. 9)
    a.LD('hw'); a.ADDI(8); a.ST('h1'); a.LD('hw'); a.SUBI(8); a.ST('h2')
    a.label('fh')
    a.LD('x3'); a.SUBI(1); a.SKIP('GE'); a.JMP('fw'); a.ST('x3')
    a.LD('h1'); a.ADD('h1'); a.ST('h1'); a.LD('h2'); a.ADD('h2'); a.ST('h2'); a.JMP('fh')
    a.label('fw')
    a.LD('kk'); a.MULI(32); a.ADDI(35); a.ST('x2'); a.OUT('TA')
    a.LD('h1'); a.MULI(16); a.ADD('x0'); a.OUT('TD')
    a.LD('x2'); a.ADDI(4); a.OUT('TA'); a.LD('Sk'); a.SHR(1); a.OUT('TD')
    a.LD('x2'); a.ADDI(8); a.OUT('TA'); a.LD('h2'); a.OUT('TD'); a.RET()

    a.label('main')
    # ---- knob holds (a knob has to move 2 counts) and glides (Q6).  Glide On: 1/16 of the gap per field, never
    #      under half a count, landing exactly (the Drift speed: 1/8, landing exactly); Off: the held value.
    def glide(h, acc, sh, mn, snap):
        sn, ad, dn = a.new(), a.new(), a.new()
        a.LD(h); a.MULI(64); a.ST('tg'); a.SKIP('GLIDE'); a.JMP(sn)
        a.SUB(acc); a.ST('gd'); a.abs_('x0'); a.SUBI(snap + 1); a.SKIP('GE'); a.JMP(sn)
        a.LD('gd'); a.SHR(sh); a.ST('gs')
        if mn:
            a.abs_('x0'); a.SUBI(mn); a.SKIP('LT'); a.JMP(ad)
            a.LDI(mn); a.ST('gs'); a.LD('gd'); a.SKIP('LT'); a.JMP(ad); a.LDI(-mn); a.ST('gs')
        a.label(ad)
        a.LD(acc); a.ADD('gs'); a.ST(acc); a.JMP(dn)
        a.label(sn)
        a.LD('tg'); a.ST(acc)
        a.label(dn)

    a.JMP('hgx')
    a.label('HG')
    a.LD('kin'); a.SUB('hh'); a.ADDI(1); a.SKIP('GE'); a.JMP('hgu'); a.SUBI(3); a.SKIP('GE'); a.JMP('hgk')
    a.label('hgu'); a.LD('kin'); a.ST('hh')
    a.label('hgk')
    glide('hh', 'aa', 4, 32, 32)
    a.RET()
    a.label('hgx')
    for inp, h, acc in (('K1', 'h1', 'a1'), ('K2', 'h2', 'a2'), ('K3', 'h3', 'a3'), ('K6', 'h6', 'a6'),
                        ('P12', 'hp', 'ap')):
        a.IN(inp); a.ST('kin'); a.LD(h); a.ST('hh'); a.LD(acc); a.ST('aa'); a.CALL('HG')
        a.LD('hh'); a.ST(h); a.LD('aa'); a.ST(acc)
    u5, k5 = a.new(), a.new()
    a.IN('K5'); a.SUB('h5'); a.ADDI(1); a.SKIP('GE'); a.JMP(u5); a.SUBI(3); a.SKIP('GE'); a.JMP(k5)
    a.label(u5); a.IN('K5'); a.ST('h5')
    a.label(k5)
    glide('h5', 'a5', 3, 0, 8)

    # ---- mode constants from the table (by timing ID)
    a.IN('TID'); a.MULI(4); a.ADDI(512); a.ST('x0')
    for n, r in enumerate(('kx', 'lgu', 'iu', 'sc')):
        a.LD('x0'); a.ADDI(n); a.OUT('ADR'); a.IN('ROM'); a.ST(r)

    # ---- Drift (Hypnos SPEED): |v| < 24 still, else 2^-12 .. 2^-4 cycle per field (2^-20 units); the motion
    #      accumulators wrap modulo 2^32 (G, T k: 2^-28 turn; S k: 2^-25 period), which is exact for both
    a.LDI(0); a.ST('spd')
    a.LD('a5'); a.SHR(6); a.SUBI(512); a.ST('v'); a.abs_('x0'); a.SUBI(24); a.SKIP('GE'); a.JMP('still')
    a.ST('u'); a.SHR(5); a.ST('x0'); a.LD('u'); a.SHR(6); a.ADD('x0'); a.ADD('u'); a.ST('ls')
    a.SHR(6); a.ST('kk'); a.MULI(64); a.ST('x0'); a.LD('ls'); a.SUB('x0'); a.MULI(4); a.OUT('ADR'); a.IN('ROM')
    a.SHR(7); a.ST('spd')
    a.label('dl')
    a.LD('kk'); a.SUBI(1); a.SKIP('GE'); a.JMP('dd'); a.ST('kk'); a.LD('spd'); a.ADD('spd'); a.ST('spd'); a.JMP('dl')
    a.label('dd')
    a.LD('v'); a.SKIP('LT'); a.JMP('still'); a.LDI(0); a.SUB('spd'); a.ST('spd')
    a.label('still')
    a.LD('spd'); a.MULI(ROT_RATE); a.ADD('G'); a.ST('G')
    for kk in range(3):
        a.LD('spd'); a.MULI(FAM_RATE[kk]); a.ST('dv'); a.ADD('T%d' % kk); a.ST('T%d' % kk)
        a.LD('dv'); a.ADD('S%d' % kk); a.ST('S%d' % kk)
    a.LD('G'); a.SHR(2); a.ADD(C(TH0)); a.ST('th0')

    # ---- P12: families 1 and 2 enter over 0 .. 25 and 25 .. 50 % (duty factors df1, df2, Q14), then the
    #      squeeze sq (Q15) over 50 .. 100 %; the Grey tone gain gq8 (Q8): 1, 1/2, 1/3
    a.LD(C(16384)); a.ST('df0'); a.ST('df1'); a.ST('df2'); a.LDI(0); a.ST('sq')
    a.LD('ap'); a.SUB(C(16384)); a.SKIP('LT'); a.JMP('p1')
    a.LD('ap'); a.ST('df1'); a.LDI(0); a.ST('df2'); a.LD('ap'); a.SHR(1); a.ST('x0')
    a.LD(C(16384)); a.SUB('x0'); a.ST('gq8'); a.JMP('pd')
    a.label('p1')
    a.SUB(C(16384)); a.SKIP('LT'); a.JMP('p2')
    a.LD('ap'); a.SUB(C(16384)); a.ST('df2'); a.MUL(C(2731)); a.SHR(14); a.ST('x0'); a.LD(C(8192)); a.SUB('x0')
    a.ST('gq8'); a.JMP('pd')
    a.label('p2')
    a.LD(C(5461)); a.ST('gq8'); a.LD('ap'); a.SUB(C(32768)); a.ST('sq')
    a.label('pd')

    # ---- the centre (Q4): Xc = DDA column, Yc = line; the bank's column Xb = Xc - LEAD
    a.LD('a1'); a.SUB(C(32768)); a.MULI(5); a.SHR(4); a.ADD(C(1536)); a.MUL('sc'); a.SHR(15); a.ST('x0')
    a.IN('W'); a.MULI(8); a.ADDI(8); a.ADD('x0'); a.ST('Xc')
    a.LD('a2'); a.SUB(C(32768)); a.MULI(45); a.SHR(8); a.ST('x0'); a.LD(C(8640 - 864)); a.SUB('x0')
    a.MUL('iu'); a.SHR(16); a.SUBI(8); a.ST('Yc')
    a.IN('W'); a.ADDI(NEXTRA); a.ST('M2')
    a.LD('a3'); a.SHR(6); a.ADD(C(LB - 512)); a.SUB('lgu'); a.ST('L0')
    a.IN('NZ'); a.ST('nz')
    # Lattice: the chamber (K4 pairs: 45-45-90, 60-60-60, 30-60-90) and the lattice period LL (shrinks to half
    # over the squeeze)
    a.LD('nz'); a.SHR(1); a.ST('ch'); a.SUBI(1); a.SKIP('LT'); a.LDI(1); a.SKIP('GE'); a.LDI(0); a.ST('chh')
    a.LD('sq'); a.SHR(7); a.ST('x0'); a.LD('L0'); a.SUB('x0'); a.ST('LL')

    a.LDI(0); a.ST('soff')
    a.SKIP('NLAT'); a.JMP('lattice')

    # ---- Rosette: B = N (even) or 2N (odd); the bank's directions th0 + i pi / B (Q12 AA units: stm = cos kx
    #      >> 18, lsm = sin >> 3); family k slot j = 2 h + s at th0 + h 2 pi / N +- phi k (s = 1: minus)
    a.LD('nz'); a.ADDI(576); a.OUT('ADR'); a.IN('ROM'); a.MULI(512); a.ST('Dl'); a.ADD('Dl'); a.ST('Dh')
    a.LD('nz'); a.ST('rc'); a.ADDI(584); a.OUT('ADR'); a.IN('ROM'); a.SHR(4); a.SUBI(1); a.SKIP('GE'); a.JMP('rb')
    a.LD('Dh'); a.ADD('Dh'); a.ST('Dh')
    a.label('rb')
    a.LDI(0); a.ST('tb'); a.LD('Xc'); a.ST('Xd'); a.LDI(0); a.ST('nsh'); a.ST('bi'); a.LD('th0'); a.ST('ang')
    a.label('bk')
    a.LD('ang'); a.ADD(C(1 << 24)); a.CALL('SIN'); a.MUL('kx'); a.SHR(18); a.ST('stm')
    a.LD('ang'); a.CALL('SIN'); a.SHR(3); a.ST('lsm'); a.CALL('GEN')
    a.LD('ang'); a.ADD('Dl'); a.ST('ang'); a.LD('bi'); a.ADDI(1); a.ST('bi'); a.SUBI(8); a.SKIP('GE'); a.JMP('bk')
    a.LDI(0); a.ST('kk')
    a.label('fk')
    def fset(kk):
        def f():
            a.LD('sq'); a.MULI(FAM_SQ[kk]); a.SHR(15); a.ADD('L0'); a.ADDI(FAM_LR[kk]); a.ST('Lk')
            a.LD('df%d' % kk); a.ST('df'); a.LD('S%d' % kk); a.ST('Sk')
            a.LD('T%d' % kk); a.SHR(2); a.ADD(C(FAM_ANG[kk])); a.ST('phi')
        return f
    a.kcase('kk', [fset(k) for k in range(3)], 'fc')
    a.label('fc')
    a.CALL('FAMP')
    a.LD('kk'); a.MULI(32); a.ADDI(32); a.ST('tb'); a.LD('Xc'); a.ST('Xd')
    a.LDI(0); a.ST('bi'); a.LD('th0'); a.ST('rho')
    a.label('fs')
    a.bit0('bi', 'x0'); a.SUBI(1); a.SKIP('LT'); a.JMP('fm')
    a.LD('rho'); a.ADD('phi'); a.JMP('fa')
    a.label('fm'); a.LD('rho'); a.SUB('phi')
    a.label('fa')
    a.ST('ang'); a.ADD(C(1 << 24)); a.CALL('SIN'); a.MUL('SX'); a.SHR(17); a.ST('stm')
    a.LD('ang'); a.CALL('SIN'); a.MUL('SY'); a.SHR(17); a.ST('lsm'); a.CALL('GEN')
    a.LD('bi'); a.ADDI(1); a.ST('bi'); a.bit0('bi', 'x0'); a.SUBI(1); a.SKIP('LT'); a.JMP('fn')
    a.LD('rho'); a.ADD('Dh'); a.ST('rho')
    a.label('fn')
    a.LD('bi'); a.SUBI(8); a.SKIP('GE'); a.JMP('fs')
    a.LD('kk'); a.ADDI(1); a.ST('kk'); a.SUBI(3); a.SKIP('GE'); a.JMP('fk')
    a.JMP('consts')

    # ---- Lattice: the bank's line forms (one lattice period = 2^25): 45-45-90 the x and y forms (th0, +90);
    #      60 / 30 three forms at th0 + 90, + 210, + 330 summing to a third of the period (the third is the exact
    #      complement of the first two).  Family slots are integer combinations of the forms (commensurate bars):
    #      45 (i, j), (i, -j), (j, i), (j, -i); hex ordered pairs (0,1), (1,2), (2,0), (1,0), (2,1), (0,2) with i
    #      on the first form and j on the second; slots are 1/2 (45) or 3/2 (hex) of the combination.
    a.label('lattice')
    a.LDI(0); a.ST('tb'); a.LD('ch'); a.SUBI(1); a.SKIP('LT'); a.JMP('lh1')
    a.LD('LL'); a.ADDI(LAT_LC[0]); a.ST('Lq'); a.LD('th0'); a.ST('ang'); a.LDI(4); a.ST('fsc'); a.JMP('lh2')
    a.label('lh1')
    a.LD('LL'); a.ADDI(LAT_LC[1]); a.ST('Lq'); a.LD('th0'); a.ADD(C(1 << 24)); a.ST('ang'); a.LDI(3); a.ST('fsc')
    a.LD(C(((1 << 25) + 4) // 9)); a.ST('soff')
    a.label('lh2')
    a.LD('Lq'); a.SHR(8); a.ST('x1'); a.MULI(256); a.ST('x0'); a.LD('Lq'); a.SUB('x0'); a.ST('bb')
    a.expi('bb', 'l'); a.ST('SY'); a.MUL('kx'); a.SHR(15); a.ST('SX'); a.LDI(11); a.SUB('x1'); a.ST('nsh')
    a.LD('Xc'); a.ST('Xd'); a.LDI(0); a.ST('bi')
    a.label('lf')                                                    # two forms: 90 (45) or 120 (hex) apart
    a.LD('ang'); a.ADD(C(1 << 24)); a.CALL('SIN'); a.MUL('SX'); a.SHR(17); a.ST('stm'); a.ST('st1')
    a.MUL('fsc'); a.SHR(2); a.ST('r1')
    a.LD('ang'); a.CALL('SIN'); a.MUL('SY'); a.SHR(17); a.ST('lsm'); a.ST('ls1'); a.MUL('fsc'); a.SHR(2); a.ST('q1')
    a.CALL('GEN')
    a.LD('bi'); a.SUBI(1); a.SKIP('LT'); a.JMP('lf2')
    a.LD('st1'); a.ST('st0'); a.LD('ls1'); a.ST('ls0'); a.LD('r1'); a.ST('r0'); a.LD('q1'); a.ST('q0')
    a.LDI(1); a.ST('bi')
    a.LD('fsc'); a.SUBI(4); a.SKIP('LT'); a.JMP('lf9')
    a.LD('ang'); a.ADD(C((1 << 26) // 3)); a.ST('ang'); a.JMP('lf')
    a.label('lf9')
    a.LD('ang'); a.ADD(C(1 << 24)); a.ST('ang'); a.JMP('lf')
    a.label('lf2')
    a.LDI(0); a.SUB('st0'); a.SUB('st1'); a.ST('stm'); a.ST('st2')
    a.LDI(0); a.SUB('ls0'); a.SUB('ls1'); a.ST('lsm'); a.ST('ls2')
    a.LD('fsc'); a.SUBI(4); a.SKIP('GE'); a.CALL('GEN')               # hex: the third form
    a.LDI(0); a.ST('soff'); a.LD('nsh'); a.ST('nshL')
    a.LDI(0); a.SUB('r0'); a.SUB('r1'); a.ST('r2'); a.LDI(0); a.SUB('q0'); a.SUB('q1'); a.ST('q2')
    a.LDI(0); a.ST('kk')
    a.label('lk')
    def lset(kk):
        def f():
            i0, j0 = LAT_IJ[0][kk]; i1, j1 = LAT_IJ[1][kk]
            a.LD('chh'); a.MULI(i1 - i0); a.ADDI(i0); a.ST('fi'); a.LD('chh'); a.MULI(j1 - j0); a.ADDI(j0); a.ST('fj')
            a.LD('chh'); a.MULI(LAT_LC[1] - LAT_LG[1][kk] - 406 - LAT_LC[0] + LAT_LG[0][kk])
            a.ADD('LL'); a.ADDI(LAT_LC[0] - LAT_LG[0][kk]); a.ST('Lk')
            a.LD('df%d' % kk); a.ST('df'); a.LD('S%d' % kk); a.ST('Sk')
        return f
    a.kcase('kk', [lset(k) for k in range(3)], 'lks')
    a.label('lks')
    a.CALL('FAMP')
    a.LD('kk'); a.MULI(32); a.ADDI(32); a.ST('tb'); a.LD('Xc'); a.ST('Xd')
    a.LD('nshL'); a.SUBI(1); a.SKIP('LT'); a.JMP('lns'); a.LDI(0)
    a.label('lns')
    a.ST('nsh'); a.LDI(0); a.ST('soff'); a.LD('fsc'); a.SUBI(4); a.SKIP('LT'); a.JMP('lhh')
    a.LD('nsh'); a.ADDI(2); a.ST('nsh')                              # hex: slots are 3/2 of the combination,
    a.LD('fi'); a.ADD('fj'); a.MUL(C(21845)); a.MULI(256); a.ST('soff')   # with the forms' seed offset (i + j) T / 2
    a.label('lhh')
    a.LDI(2); a.ST('pc')
    a.LD('ch'); a.SUBI(1); a.SKIP('LT'); a.JMP('lp2')
    a.label('l45')                                                   # 45: two passes (i, j) then (j, i)
    a.LD('fi'); a.MUL('r0'); a.ST('x0'); a.LD('fj'); a.MUL('r1'); a.ST('x1'); a.ADD('x0'); a.ST('stm')
    a.LD('fi'); a.MUL('q0'); a.ST('x2'); a.LD('fj'); a.MUL('q1'); a.ST('x3'); a.ADD('x2'); a.ST('lsm'); a.CALL('GEN')
    a.LD('x0'); a.SUB('x1'); a.ST('stm'); a.LD('x2'); a.SUB('x3'); a.ST('lsm'); a.CALL('GEN')
    a.LD('fi'); a.ST('x0'); a.LD('fj'); a.ST('fi'); a.LD('x0'); a.ST('fj')
    a.LD('pc'); a.SUBI(1); a.ST('pc'); a.SUBI(1); a.SKIP('LT'); a.JMP('l45')
    a.JMP('lnx')
    a.label('lp2')                                                   # hex: two passes of three rotations
    a.LDI(3); a.ST('pr')
    a.label('lp3')
    a.LD('fi'); a.MUL('r0'); a.ST('x0'); a.LD('fj'); a.MUL('r1'); a.ADD('x0'); a.ST('stm')
    a.LD('fi'); a.MUL('q0'); a.ST('x0'); a.LD('fj'); a.MUL('q1'); a.ADD('x0'); a.ST('lsm'); a.CALL('GEN')
    for p in ('r', 'q'):
        a.LD(p + '0'); a.ST('x0'); a.LD(p + '1'); a.ST(p + '0'); a.LD(p + '2'); a.ST(p + '1'); a.LD('x0'); a.ST(p + '2')
    a.LD('pr'); a.SUBI(1); a.ST('pr'); a.SUBI(1); a.SKIP('LT'); a.JMP('lp3')
    a.LD('fi'); a.ST('x0'); a.LD('fj'); a.ST('fi'); a.LD('x0'); a.ST('fj')
    a.LD('pc'); a.SUBI(1); a.ST('pc'); a.SUBI(1); a.SKIP('LT'); a.JMP('lp2')
    a.label('lnx')
    a.LD('kk'); a.ADDI(1); a.ST('kk'); a.SUBI(3); a.SKIP('GE'); a.JMP('lk')
    a.LDI(0); a.ST('soff'); a.LD('ch'); a.MULI(64); a.ADDI(32); a.ADD('nz'); a.ST('rc')

    # ---- the constants block: per family the AA shift | half width << 8, the drift phase (24 bit); the region
    #      word: B | N odd << 4 | Lattice << 5 | chamber << 6 | Fine mirror half width << 8 (1 virtual px, Q4)
    a.label('consts')
    a.LDI(3); a.OUT('TA')
    a.LD('rc'); a.SKIP('NFINE'); a.ADDI(16); a.ST('rc')
    a.LD('iu'); a.SHR(12); a.MULI(256); a.ADD('rc'); a.OUT('TD')

    # ---- the tone table: q = camera level 0 .. 3, s = summed coverage 0 .. 127 (16 per bar).  Grey Bold:
    #      min(1, s gq8 / 4096); Ink: the parity (a triangle of s / 16); Grey Fine: 1 - 0.2^(s / 16), linear
    #      between whole bars.  Then the camera lift t + (1 - t) Lq, Lq = CAM_LIFT[q] K6 (Fine: half); luma
    #      64 + 876 t.
    a.LDI(0); a.OUT('YA'); a.ST('tq')
    a.label('tql')
    a.LD('tq'); a.ADDI(592); a.OUT('ADR'); a.IN('ROM'); a.MUL('a6'); a.SHR(14); a.SKIP('NFINE'); a.SHR(1); a.ST('Lq')
    a.LDI(0); a.ST('ts')
    a.label('tsl')
    a.SKIP('NINK'); a.JMP('tink'); a.SKIP('NFINE'); a.JMP('tfin')
    a.LD('ts'); a.MUL('gq8'); a.SHR(8); a.ST('tt'); a.SUB(C(1024)); a.SKIP('GE'); a.JMP('tdn'); a.LD(C(1024))
    a.ST('tt'); a.JMP('tdn')
    a.label('tink')
    a.LD('ts'); a.ADDI(768); a.JMP('trd')
    a.label('tfin')
    a.LD('ts'); a.ADDI(640)
    a.label('trd')
    a.OUT('ADR'); a.IN('ROM'); a.ST('tt')
    a.label('tdn')
    a.LD(C(1024)); a.SUB('tt'); a.MUL('Lq'); a.SHR(10); a.ADD('tt'); a.MULI(876); a.SHR(10); a.ADDI(64); a.OUT('YD')
    a.LD('ts'); a.ADDI(1); a.ST('ts'); a.SUBI(128); a.SKIP('GE'); a.JMP('tsl')
    a.LD('tq'); a.ADDI(1); a.ST('tq'); a.SUBI(4); a.SKIP('GE'); a.JMP('tql')
    a.HALT()
    return a


_ASM = PROGRAM()
UCODE = _ASM.words()
RF_INIT = [0] * 256
for _n, _i in _ASM.regs.items():
    RF_INIT[_i] = _ASM.init[_n] & 0xFFFFFFFF


# ---------------------------------------------------------------------------------------------------------
# emulator (the integer model's per-field arithmetic; kaleido.vhd's engine does exactly this)
# ---------------------------------------------------------------------------------------------------------
def _sx(v, bits):
    v &= (1 << bits) - 1
    return v - (1 << bits) if v >> (bits - 1) else v


def emulate(inp, flags, rf=None, max_instr=400000, check=False):
    """inp: dict over INS names (K1.. raw knobs, YS, XS, IL, W, HN, NZ); flags: GLIDE, LAT, INK, FINE.
    rf: the register file (list of 256 ints, updated in place; None = the power-up file).
    Returns (table: dict address -> signed 32-bit word, tone: dict address -> 10-bit luma, rf, clocks)."""
    if rf is None:
        rf = list(RF_INIT)
    acc = 0; pc = 0; lr = 0; adr = 0; ta = 0; ya = 0
    table = {}; tone = {}
    clocks = 1
    inv = {v: k for k, v in INS.items()}
    cnames = {1: 'GLIDE', 2: 'LAT', 3: 'INK', 4: 'FINE'}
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
            acc = _sx(acc, 18) * _sx(b, 18)
            clocks += 17
        elif op == 8:
            rf[arg & 255] = acc & 0xFFFFFFFF
        elif op == 9:
            n = arg & 15
            if n == INS['ROM']: acc = TAB[adr & 511] if adr < 512 or adr >= 1024 else TAB[adr]
            elif n == INS['ZERO']: acc = 0
            else: acc = inp[inv[n]]
        elif op == 10:
            n = arg & 7
            if n == OUTS['ADR']: adr = acc & 1023
            elif n == OUTS['TA']: ta = acc & 255
            elif n == OUTS['TD']:
                table[ta] = _sx(acc, 32); ta = (ta + 1) & 255
            elif n == OUTS['YA']: ya = acc & 511
            elif n == OUTS['YD']:
                tone[ya] = acc & 1023; ya = (ya + 1) & 511
        elif op == 11:
            acc >>= (arg & 31)
            clocks += (arg & 31) - 1
        elif op == 12:
            c = arg & 7
            t = (acc < 0) if c == 0 else bool(flags[cnames[c]])
            if arg & 8: t = not t
            if t: npc = pc + 2
        elif op == 13:
            npc = arg & 2047
        elif op == 14:
            lr = pc + 1; npc = arg & 2047
        else:
            if arg == 0: npc = lr
            elif arg == 1: break
        pc = npc
    else:
        raise RuntimeError("microprogram did not halt")
    return table, tone, rf, clocks


def region_rom():
    """Rosette: index nz * 32 + s0 * 16 + c (c = how many of the bank's B DDAs are >= 0, s0 = DDA 0 is) ->
    family slot j (bits 2 .. 0) and sign (bit 3)"""
    out = []
    for nz in range(8):
        n = NS[min(nz, 5)]
        b = n if n % 2 == 0 else 2 * n
        for s0 in range(2):
            for c in range(16):
                k = (c + 3 * b // 2 - 1) % (2 * b) if s0 else (3 * b // 2 - 1 - c) % (2 * b)
                w = k if b == n else k >> 1
                me = (w + (w & 1)) % (2 * n)
                if b == n:
                    h, sg = (me % n) >> 1, int(me >= n)
                else:
                    h, sg = me >> 1, 0
                out.append(((2 * h + (w & 1)) & 7) | (sg << 3))
    return out


REGION = region_rom()


def vhd_table(name, depth, width, vals, typ="unsigned"):
    digits = (width + 3) // 4
    lines = ["    type %s is array (0 to %d) of %s(%d downto 0);" % ("t_" + name.lower(), depth - 1, typ, width - 1),
             "    constant %s : %s := (" % (name, "t_" + name.lower())]
    mask = (1 << width) - 1
    items = ['x"%0*X"' % (digits, v & mask) for v in vals]
    for i in range(0, len(items), 16):
        lines.append("        " + ", ".join(items[i:i + 16]) + ("," if i + 16 < len(items) else ""))
    lines.append("    );")
    return "\n".join(lines)


def main():
    assert len(UCODE) <= 2048, len(UCODE)
    uc = UCODE + [0xF001] * (2048 - len(UCODE))
    parts = ["-- Generated by kaleido.py -- DO NOT EDIT.",
             "library ieee;", "use ieee.std_logic_1164.all;", "use ieee.numeric_std.all;", "",
             "package kaleido_pkg is",
             vhd_table("C_KL_TAB", 1024, 16, TAB),
             vhd_table("C_KL_UC", 2048, 16, uc, "std_logic_vector"),
             vhd_table("C_KL_RFI", 256, 32, RF_INIT, "std_logic_vector"),
             vhd_table("C_KL_RG", 256, 4, REGION),
             "end package kaleido_pkg;", ""]
    with open(os.path.join(HERE, "kaleido_pkg.vhd"), "w") as f:
        f.write("\n".join(parts))


if __name__ == "__main__":
    main()
