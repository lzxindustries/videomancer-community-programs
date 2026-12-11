#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
KIKUCHI v0.1.0 (Patchbay) - build hook.  Writes kikuchi_pkg.vhd next to this file (pure python: the builder runs
it with the system python3).  The integer model (.patchbay_work/rb_kikuchi/imodel.py) imports this file and runs
the same microprogram through emulate(), so the per-field arithmetic has one source.

Package contents:
  C_KK_TAB   256 x 16   the engine's ROM: 0 .. 74 the cubic plane normals (25 x (n0, n1, n2), Q14, already turned
                        to the home view, near [111]; scaled by 9800 / the family's width), 75 .. 149
                        the hexagonal ones (home view near the c axis), 152 .. 215 2^(i/64) (Q14), 216 .. 249 a quarter sine (32 steps, Q15)
  C_KK_UC    512 x 16   the per-field microprogram (PROGRAM below)
  C_KK_RFI   256 x 32   the engine's register file at power-up (knob glides at the TOML defaults, constants)
  C_KK_PAL   256 x 32   the colourizers: Y | U | V (10 bits each, hardware convention u = Cr), 64 steps of a
                        quarter sum each: 0 Hot, 64 Cold, 128 Paper (negative, hot), 192 Paper (negative, cold)
  C_KK_PAPER            the paper ground of Lines + Negative

The per-field engine is Hardline flute's (as in windrose): a 37-bit accumulator, a 256 x 32 register file, one
adder, a serial 18 x 18 signed multiplier (ACC(17:0) x operand) and a serial right shift; micro-op = 4-bit opcode
+ 12-bit operand.  It runs once per field (started at the vblank zone) and writes one bank of the plane table:
  word 4p + 0   xc0: the x where plane p's centre line crosses row 0 (real px, Q.8, signed)
  word 4p + 1   dxc: its x step per row (real px, Q.16, signed)
  word 4p + 2   q (Q.14: hx = R q real px, R = |r| in virtual px; 0 = not drawn)
  word 4p + 3   f (Q8): R is taken at f |x - cx| (fades the corner widening out for shallow, wide bands)
  (the edge ramp class comes from |dxc| and the core window's gain from the plane index, both in the RTL)
  100           L^2 (virtual px^2)
  101           cx (11..0, real px; also the |x - cx| clamp)
  102           camera gain (7..0; the Osc's is twice it)
The picture of a field uses the bank written during the field before.
"""
import itertools
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))


# ---------------------------------------------------------------------------------------------------------
# lattices (as in the concept prototype .ideas_work/src/kikuchi.py, same order)
# ---------------------------------------------------------------------------------------------------------
def _norm(v):
    m = math.sqrt(sum(a * a for a in v))
    return [a / m for a in v]


def _cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def _dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def cubic():
    """25 planes in the order P12 opens them: {100} x3, {110} x6, {111} x4, {211} x12 -> (family, unit normal)."""
    f100 = [(0, 0, 1), (0, 1, 0), (1, 0, 0)]
    f110 = [(0, 1, -1), (1, 0, -1), (1, -1, 0), (0, 1, 1), (1, 0, 1), (1, 1, 0)]
    f111 = [(1, 1, 1), (1, 1, -1), (1, -1, 1), (-1, 1, 1)]
    f211 = [(1, 1, -2), (1, -2, 1), (-2, 1, 1)]
    for p in itertools.permutations((2, 1, 1)):
        for s1 in (1, -1):
            for s2 in (1, -1):
                v = [p[0], p[1], p[2]]
                j = [i for i in range(3) if abs(v[i]) == 1]
                v[j[0]] *= s1; v[j[1]] *= s2
                v = tuple(v)
                if v not in f211 and tuple(-a for a in v) not in f211:
                    f211.append(v)
    out = [(fam, _norm(v)) for fam, lst in enumerate((f100, f110, f111, f211)) for v in lst]
    assert len(out) == 25
    return out


def hexagonal(ca=1.633):
    a1s = [1.0, 1.0 / math.sqrt(3.0), 0.0]; a2s = [0.0, 2.0 / math.sqrt(3.0), 0.0]; cs = [0, 0, 1.0 / ca]

    def g(h, k, l):
        return _norm([h * a1s[i] + k * a2s[i] + l * cs[i] for i in range(3)])
    prism1 = [(1, 0), (0, 1), (-1, 1)]
    prism2 = [(1, 1), (-1, 2), (-2, 1)]
    out = [(0, g(h, k, 0)) for h, k in prism1] + [(1, g(h, k, 0)) for h, k in prism2] + [(0, g(0, 0, 1))]
    pyr1 = [(h * s, k * s) for h, k in prism1 for s in (1, -1)]
    pyr2 = [(h * s, k * s) for h, k in prism2 for s in (1, -1)]
    out += [(2, g(h, k, 1)) for h, k in pyr1]
    out += [(3, g(h, k, 2)) for h, k in pyr2]
    out += [(3, g(h, k, 2)) for h, k in pyr1]
    assert len(out) == 25
    return out


def look_at(direction, up=(0, 0, 1)):
    z = _norm(direction)
    u = list(up)
    if abs(_dot(u, z)) > 0.95:
        u = [1.0, 0, 0]
    x = _norm(_cross(u, z))
    return [x, _cross(z, x), z]


def _mv(m, v):
    return [_dot(r, v) for r in m]


WIDTH = (1.0, 0.74, 0.56, 0.30)           # window width of each family, as a share of K3 Voltage's
GAINS = ((2, 1), (1, 1), (1, 1), (0, 1))  # (core, band) gains per family (the core gain is decoded in the RTL)
FAMILIES = {'cubic': [f for f, _ in cubic()], 'hex': [f for f, _ in hexagonal()]}
SN = 9800                                 # normal scale: a ROM normal is n x SN / WIDTH (|value| <= 32667)


def _rot(axis, a):
    c, s = math.cos(a), math.sin(a)
    if axis == 0:
        return [[1, 0, 0], [0, c, -s], [0, s, c]]
    if axis == 1:
        return [[c, 0, s], [0, 1, 0], [-s, 0, c]]
    return [[c, -s, 0], [s, c, 0], [0, 0, 1]]


def _mm(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def home(lattice):
    """The home view of a lattice (the concept's default frames): orient(dir, tilt x, tilt y, spin)."""
    if lattice == 'cubic':
        la, tx, ty, tz = look_at((1, 1, 1), (0, 0, 1)), -0.2, 0.0, math.pi + 0.1
    else:
        la, tx, ty, tz = look_at((0, 0, 1), (1, 0, 0)), 0.25, -0.3, 0.2
    return _mm(_rot(2, tz), _mm(_rot(0, tx), _mm(_rot(1, ty), la)))


def rom_normals():
    """Both lattices, turned to their home views and scaled by SN / family width (the width rides in the
    normal: |n.r| < s W |r|  <=>  |(n / W).r| < s |r|)."""
    vals = []
    for lat, planes in (('cubic', cubic()), ('hex', hexagonal())):
        R = home(lat)
        for fam, n in planes:
            vals += [int(round(SN / WIDTH[fam] * c)) for c in _mv(R, n)]
    assert max(abs(v) for v in vals) <= 32767
    return vals


# ---------------------------------------------------------------------------------------------------------
# the engine ROM
# ---------------------------------------------------------------------------------------------------------
NRM = 0            # 150 words of normals, two's complement (cubic 0 .. 74, hexagonal 75 .. 149)
EXPA = 152         # 2^(i/64), i = 0 .. 63, Q14
SINA = 216         # sin(pi/2 i/32), i = 0 .. 33, Q15
NSIN = 32


def tab_rom():
    t = [0] * 256
    for i, v in enumerate(rom_normals()):
        t[NRM + i] = v & 0xFFFF
    for i in range(64):
        t[EXPA + i] = int(round(16384 * 2 ** (i / 64.0)))
    for i in range(NSIN + 2):
        t[SINA + i] = min(int(round(32768 * math.sin(math.pi / 2 * min(i, NSIN) / NSIN))), 32767)
    assert SINA + NSIN + 1 < 256
    return t


TAB = tab_rom()

# ---------------------------------------------------------------------------------------------------------
# colourizers (index = the summed comparators, in quarter steps), from the concept
# ---------------------------------------------------------------------------------------------------------
HOT = [(0.0, (0.020, 0.022, 0.070)), (1, (0.17, 0.10, 0.52)), (2, (0.64, 0.10, 0.52)), (3, (0.97, 0.33, 0.21)),
       (4, (1.0, 0.66, 0.15)), (5, (1.0, 0.90, 0.46)), (6.5, (1.0, 1.0, 0.95)), (9, (0.74, 0.92, 1.0)),
       (12, (0.42, 0.68, 1.0))]
COLD = [(0.0, (0.014, 0.02, 0.07)), (1, (0.08, 0.16, 0.55)), (2, (0.0, 0.62, 0.86)), (3, (0.88, 0.2, 0.72)),
        (4, (1.0, 0.5, 0.2)), (5, (1.0, 0.88, 0.4)), (6.5, (1.0, 1.0, 0.95)), (9, (0.74, 0.92, 1.0)),
        (12, (0.42, 0.68, 1.0))]
PAPER = [(0.0, (1.0, 0.915, 0.80)), (1, (0.99, 0.77, 0.30)), (2, (0.94, 0.37, 0.21)), (3, (0.62, 0.13, 0.36)),
         (4, (0.24, 0.10, 0.42)), (5, (0.08, 0.07, 0.24)), (7, (0.02, 0.02, 0.07))]
PAPER_COLD = [(0.0, (0.958, 0.946, 0.853)), (1, (0.62, 0.86, 0.80)), (2, (0.16, 0.62, 0.72)), (3, (0.10, 0.32, 0.66)),
              (4, (0.30, 0.14, 0.52)), (5, (0.10, 0.06, 0.26)), (7, (0.02, 0.02, 0.07))]
LIFT = 1.07        # colours a little brighter for the output conditioning's 13/16 luma
# (the two paper grounds are warmer than the concept's cream: the 13/16 output luma greys a pale cream)


def ramp(stops, v):
    if v <= stops[0][0]:
        return stops[0][1]
    for (p0, c0), (p1, c1) in zip(stops, stops[1:]):
        if v <= p1:
            t = (v - p0) / (p1 - p0)
            return tuple(a + (b - a) * t for a, b in zip(c0, c1))
    return stops[-1][1]


def rgb_to_hw10(r, g, b):
    """rgb 0..1 -> (y10, u10 = Cr, v10 = Cb) BT.601, the hardware register convention."""
    y = 0.299 * r + 0.587 * g + 0.114 * b
    cb = (b - y) / 1.772
    cr = (r - y) / 1.402
    yy = int(round(64 + y * 876)); uu = int(round(512 + cr * 896)); vv = int(round(512 + cb * 896))
    return max(64, min(1019, yy)), max(4, min(1019, uu)), max(4, min(1019, vv))


def pal_word(rgb, lift=LIFT):
    r, g, b = (min(1.0, c * lift) for c in rgb)
    y, u, v = rgb_to_hw10(r, g, b)
    return (y << 20) | (u << 10) | v


def pal_rom():
    out = []
    for stops in (HOT, COLD, PAPER, PAPER_COLD):
        for i in range(64):
            out.append(pal_word(ramp(stops, i / 4.0)))
    return out


PAL = pal_rom()
PAPER_WORD = pal_word(PAPER[0][1], 1.0)

# ---------------------------------------------------------------------------------------------------------
# micro-assembler (Hardline flute's)
# ---------------------------------------------------------------------------------------------------------
OPC = dict(LD=0, ADD=1, SUB=2, MUL=3, LDI=4, ADDI=5, SUBI=6, MULI=7, ST=8, IN=9, OUT=10, SHR=11, SKIP=12,
           JMP=13, CALL=14, SPC=15)
INS = dict(K1=0, K2=1, K3=2, K4=3, K5=4, K6=5, SW=6, P12=7, YS=8, XS=9, ROM=11, W=12, ZERO=15)
CONDS = dict(LT=0, HEX=1, GE=8, NHEX=9)
OUTS = dict(ADR=0, TA=1, TD=2)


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


# ---------------------------------------------------------------------------------------------------------
# the per-field microprogram
# ---------------------------------------------------------------------------------------------------------
DEFAULTS = dict(k1=512, k2=512, k3=394, k4=647, k5=409, k6=1023, p12=605)
Q32 = 1 << 32                 # one full turn: angles are Q32 turns and wrap by themselves in the register file
QT = 1 << 30                  # a quarter turn
TILT = int(round(0.5 / (2 * math.pi) * Q32 / 32768))       # per glide step (Q6) away from 512: +-0.5 rad
WOB = int(round(0.06 / (2 * math.pi) * Q32 / 32768))       # wobble: sin (Q15) x WOB = +-0.06 rad
WR1 = int(round(Q32 / (23.0 * 59.94)))                     # wobble rates: 23 s and 37 s
WR2 = int(round(Q32 / (37.0 * 59.94)))
N0MIN = 9                                                  # |n0'| clamp (ROM units): slope cap ~1100 .. 3600 px a row
XMAX = 1 << 30                                             # |xc0 - cx| (Q.8) at or beyond this: off screen, not drawn
CAM_G = 90                                                  # camera (and Osc) gain at K6 100 %
HOLD = 96                                                  # knob glide rests within 1.5 counts (pot noise)


def PROGRAM():
    a = Asm()
    D = DEFAULTS
    for n, k in (('1', 'k1'), ('2', 'k2'), ('3', 'k3'), ('4', 'k4'), ('5', 'k5'), ('6', 'k6'), ('p', 'p12')):
        a.reg('a' + n, D[k] * 64)
    a.reg('sp', 0); a.reg('w1', 0); a.reg('w2', 0)
    C = a.const

    a.JMP('main')

    # ---- SIN: ACC = 32768 sin(2 pi t / 2^32), t = ACC (stored, so taken mod 2^32).  Fold to a quarter, a
    #      32-step table with linear interpolation, the sign applied on the way out (no nested calls)
    a.label('SIN')
    a.ST('st'); a.LDI(1); a.ST('ng'); a.LD('st'); a.SKIP('LT'); a.JMP('sp0')
    a.ADD(C(QT)); a.ADD(C(QT)); a.ST('st'); a.LDI(-1); a.ST('ng')          # t + pi, negated
    a.label('sp0')
    a.LD('st'); a.SUB(C(QT)); a.SKIP('GE'); a.JMP('sp1')
    a.LD(C(QT)); a.SUB('st'); a.ADD(C(QT)); a.ST('st')                     # pi - t
    a.label('sp1')
    a.LD('st'); a.SHR(9); a.ST('x0'); a.SHR(16); a.ST('si'); a.ADDI(SINA); a.OUT('ADR'); a.IN('ROM'); a.ST('s0')
    a.LD('si'); a.ADDI(SINA + 1); a.OUT('ADR'); a.IN('ROM'); a.SUB('s0'); a.ST('sd')
    a.LD('si'); a.MULI(1024); a.MULI(64); a.ST('x1'); a.LD('x0'); a.SUB('x1')    # the fraction, 16 bits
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

    # ---- DIVF: ACC = dn 2^9 / den rounded toward zero, |dn| < 2^28, 1 <= den < 2^17; +-(2^31 - 1) when the
    #      magnitude would be >= 2^30.  den is doubled k times into [2^14, 2^17) and shifted up 13 bits;
    #      23 + k restoring steps.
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

    # ---- HG: knob glide.  In: ACC = the knob (0 .. 1023), aa = its glide (Q6).  Out: ACC = the new glide:
    #      1/8 of the gap a field, resting once within 1.5 counts (so +-1 count of pot noise never moves it);
    #      the whole gap on the first field after configuration (gk powers up at 8, main sets it to 1)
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

    a.label('main')
    for inp, n in (('K1', '1'), ('K2', '2'), ('K3', '3'), ('K4', '4'), ('K5', '5'), ('K6', '6'), ('P12', 'p')):
        a.LD('a' + n); a.ST('aa'); a.IN(inp); a.CALL('HG'); a.ST('a' + n)
    a.LDI(1); a.ST('gk')

    # ---- spin (K4): |v| < 24 still, else 2^(-14 + 7 (|v| - 24) / 487) turns a field (Q32: 2^(18 + ..)), either way
    a.LD('a4'); a.SHR(6); a.SUBI(512); a.ST('v'); a.SKIP('LT'); a.JMP('vab')
    a.LDI(0); a.SUB('v')
    a.label('vab')
    a.SUBI(24); a.SKIP('GE'); a.JMP('still')
    a.MULI(59); a.SHR(6); a.ADDI(1152); a.CALL('EXPV'); a.ST('rt')
    a.LD('v'); a.SKIP('LT'); a.JMP('vpos')
    a.LDI(0); a.SUB('rt'); a.ST('rt')
    a.label('vpos')
    a.LD('sp'); a.ADD('rt'); a.ST('sp')
    a.label('still')
    # ---- wobble LFOs (23 s, 37 s) and the three angles (Q32 turns) about the lattice's home view
    a.LD('w1'); a.ADD(C(WR1)); a.ST('w1')
    a.LD('w2'); a.ADD(C(WR2)); a.ST('w2')
    for w, k, ang in (('w1', 'a1', 'ax'), ('w2', 'a2', 'ay')):
        a.LD(w); a.CALL('SIN'); a.MUL(C(WOB)); a.ST(ang)
        a.LD(k); a.SUB(C(32768)); a.MUL(C(TILT)); a.ADD(ang); a.ST(ang)
    a.LD('sp'); a.ST('az')
    for ang, s, c in (('ax', 'sx', 'cx'), ('ay', 'sy', 'cy'), ('az', 'sz', 'cz')):
        a.LD(ang); a.CALL('SIN'); a.ST(s); a.LD(ang); a.ADD(C(QT)); a.CALL('SIN'); a.ST(c)
    # ---- B = Rx Ry: rows (cy, 0, sy), (sx sy, cx, -sx cy), (-cx sy, sx, cx cy); M = Rz B
    for x, y, out in (('sx', 'sy', 'ss'), ('sx', 'cy', 'sc'), ('cx', 'sy', 'cs'), ('cx', 'cy', 'cc')):
        a.LD(x); a.MUL(y); a.SHR(15); a.ST(out)

    # ---- the raster: xs2 (half virtual px a pixel), ys8 (virtual lines a line, Q8), centre cx = W / 2
    a.IN('XS'); a.ST('xs2'); a.IN('YS'); a.ST('ys8'); a.IN('W'); a.SHR(1); a.ST('cxr'); a.MUL(C(256)); a.ST('cx8')
    # ---- K5 Length 300 .. 1700 virtual px = 2^(L64 / 64), L64 = 526.6 + 160.2 t
    a.LD('a5'); a.MULI(160); a.SHR(16); a.ADDI(527); a.CALL('EXPV'); a.ST('L')
    # ---- K3 Voltage 0.085 .. 0.012 (Q20) = 2^(L64 / 64), L64 = 1052.4 - 180.8 t
    a.LD('a3'); a.MULI(181); a.SHR(16); a.ST('x0'); a.LD(C(1052)); a.SUB('x0'); a.CALL('EXPV'); a.ST('vt')
    # ---- P12 Order: nop = 3 + 22 P12 / 1023 planes (Q8); the running opening register nr = nop - 256 p
    a.LD('ap'); a.MULI(1416); a.SHR(14); a.ADDI(760); a.ST('nr')        # (resting glide at 0 % opens 3 exactly)
    # ---- K6: the camera gain (the Osc's is twice it)
    a.LD('a6'); a.SHR(6); a.MULI(CAM_G); a.SHR(10); a.ST('gc')

    # ---- the planes: 4 table words each from address 0
    a.LDI(0); a.OUT('TA'); a.LDI(NRM); a.SKIP('NHEX'); a.ADDI(75); a.ST('pr'); a.ADDI(75); a.ST('pe')
    a.label('pl')
    a.LD('pr'); a.OUT('ADR'); a.IN('ROM'); a.ST('nn0')     # the normal (ROM words are sign-extended)
    for j in (1, 2):
        a.LD('pr'); a.ADDI(j); a.OUT('ADR'); a.IN('ROM'); a.ST('nn%d' % j)
    # u0 = B0 n, u1 = B1 n, n2 = B2 n, then (n0, n1) = Rz (u0, u1)
    a.LD('cy'); a.MUL('nn0'); a.ST('x0'); a.LD('sy'); a.MUL('nn2'); a.ADD('x0'); a.SHR(15); a.ST('u0')
    a.LD('sc'); a.MUL('nn2'); a.ST('x1'); a.LD('ss'); a.MUL('nn0'); a.SUB('x1'); a.ST('x0')
    a.LD('cx'); a.MUL('nn1'); a.ADD('x0'); a.SHR(15); a.ST('u1')
    a.LD('cs'); a.MUL('nn0'); a.ST('x1'); a.LD('sx'); a.MUL('nn1'); a.SUB('x1'); a.ST('x0')
    a.LD('cc'); a.MUL('nn2'); a.ADD('x0'); a.SHR(15); a.ST('n2')
    a.LD('sz'); a.MUL('u1'); a.ST('x1'); a.LD('cz'); a.MUL('u0'); a.SUB('x1'); a.SHR(15); a.ST('n0')
    a.LD('sz'); a.MUL('u0'); a.ST('x1'); a.LD('cz'); a.MUL('u1'); a.ADD('x1'); a.SHR(15); a.ST('n1')
    # the normal's sign is free: make n0 >= 0, then clamp it (a horizontal band stays finite)
    a.LD('n0'); a.SKIP('LT'); a.JMP('nfp')
    a.LDI(0); a.SUB('n0'); a.ST('n0'); a.LDI(0); a.SUB('n1'); a.ST('n1'); a.LDI(0); a.SUB('n2'); a.ST('n2')
    a.label('nfp')
    a.LD('n0'); a.SUBI(N0MIN); a.SKIP('LT'); a.JMP('nfc'); a.LDI(N0MIN); a.ST('n0')
    a.label('nfc')
    a.LD('n0'); a.MUL('xs2'); a.ST('den')
    # opening (Q8) = clamp(nop - 256 p, 0, 256)
    a.LD('nr'); a.SKIP('GE'); a.LDI(0); a.SUBI(256); a.SKIP('LT'); a.LDI(0); a.ADDI(256); a.ST('op')
    # q = s SN 2^15 / (n0 xs2) (Q.14), s = Voltage x opening
    a.LD('vt'); a.MUL('op'); a.SHR(8); a.MUL(C(SN)); a.SHR(8); a.ST('dn'); a.CALL('DIVF'); a.SHR(6); a.ST('q')
    # dxc = -n1 ys / (n0 xs) (Q.16)
    a.LDI(0); a.SUB('n1'); a.MUL('ys8'); a.ST('dn'); a.CALL('DIVF'); a.ST('dx')
    # xc0 = cx - (n2 L - 540 n1) / (n0 xs) (Q.8); drawn only when |xc0 - cx| < 2^30
    a.LD('n2'); a.MUL('L'); a.ST('x0'); a.LD('n1'); a.MULI(540); a.SUB('x0'); a.ST('dn'); a.CALL('DIVF')
    a.ST('xm'); a.ADD('cx8'); a.ST('xc')
    a.LD('xm'); a.SUB(C(XMAX)); a.SKIP('LT'); a.JMP('pin')
    a.LD('xm'); a.ADD(C(XMAX)); a.SKIP('LT'); a.JMP('pf')
    a.label('pin')                                                    # not drawn: a zero-width window
    a.LDI(0); a.ST('q')
    a.label('pf')
    # f (Q8) = 256 - xs2 q |dxc| / 2^17, at least 0: how much the band's width follows |x - cx| (fades out for
    # shallow, wide bands, whose edges would otherwise kink where the centre crossing leaves the screen)
    a.LD('dx'); a.SKIP('LT'); a.JMP('fa'); a.LDI(0); a.SUB('dx')
    a.label('fa')
    a.SHR(12); a.ST('x0'); a.LD('q'); a.SHR(6); a.MUL('xs2'); a.MUL('x0'); a.SHR(5); a.ST('x0')
    a.LDI(256); a.SUB('x0'); a.SKIP('GE'); a.LDI(0); a.ST('f')
    # write the four words; next plane
    a.LD('xc'); a.OUT('TD'); a.LD('dx'); a.OUT('TD'); a.LD('q'); a.OUT('TD'); a.LD('f'); a.OUT('TD')
    a.LD('nr'); a.SUBI(256); a.ST('nr'); a.LD('pr'); a.ADDI(3); a.ST('pr'); a.SUB('pe'); a.SKIP('GE'); a.JMP('pl')

    # ---- the field's constants
    a.LDI(100); a.OUT('TA')
    a.LD('L'); a.MUL('L'); a.OUT('TD')
    a.LD('cxr'); a.OUT('TD')
    a.LD('gc'); a.OUT('TD')
    a.HALT()
    return a


_ASM = PROGRAM()
UCODE = _ASM.words()
RF_INIT = [0] * 256
for _n, _i in _ASM.regs.items():
    RF_INIT[_i] = _ASM.init[_n] & 0xFFFFFFFF


# ---------------------------------------------------------------------------------------------------------
# emulator (the integer model's per-field arithmetic; kikuchi.vhd's engine does exactly this)
# ---------------------------------------------------------------------------------------------------------
def _sx(v, bits):
    v &= (1 << bits) - 1
    return v - (1 << bits) if v >> (bits - 1) else v


def emulate(inp, flags, rf=None, max_instr=400000, check=False):
    """inp: dict over INS names (K1 .. P12 raw 10-bit registers, YS, XS, W); flags: dict with HEX.
    rf: the register file (list of 256 ints, updated in place; None = the power-up file).
    Returns (table: dict address -> 32-bit word, rf, clocks)."""
    if rf is None:
        rf = list(RF_INIT)
    acc = 0; pc = 0; lr = 0; adr = 0; ta = 0
    table = {}
    clocks = 1
    inv = {v: k for k, v in INS.items()}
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
            if check:
                assert -(1 << 31) <= acc < (1 << 31), (pc, acc)
            rf[arg & 255] = acc & 0xFFFFFFFF
        elif op == 9:
            n = arg & 15
            if n == INS['ROM']:
                acc = _sx(TAB[adr], 16)
            elif n in (10, 13, 14, 15):
                acc = 0
            else:
                acc = inp[inv[n]] & 0xFFFF
        elif op == 10:
            n = arg & 3
            if n == OUTS['ADR']:
                adr = acc & 255
            elif n == OUTS['TA']:
                ta = acc & 127
            elif n == OUTS['TD']:
                table[ta] = acc & 0xFFFFFFFF; ta = (ta + 1) & 127
        elif op == 11:
            acc >>= (arg & 31)
            clocks += (arg & 31) - 1
        elif op == 12:
            c = arg & 7
            t = (acc < 0) if c == 0 else bool(flags['HEX'])
            if arg & 8:
                t = not t
            if t:
                npc = pc + 2
        elif op == 13:
            npc = arg & 511
        elif op == 14:
            lr = pc + 1; npc = arg & 511
        else:
            if (arg & 3) == 0:
                npc = lr
            elif arg & 1:
                break
        pc = npc
    else:
        raise RuntimeError("microprogram did not halt")
    return table, rf, clocks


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
    assert len(UCODE) <= 512, len(UCODE)
    uc = UCODE + [0xF001] * (512 - len(UCODE))
    parts = ["-- Generated by kikuchi.py -- DO NOT EDIT.",
             "library ieee;", "use ieee.std_logic_1164.all;", "use ieee.numeric_std.all;", "",
             "package kikuchi_pkg is",
             vhd_table("C_KK_TAB", 256, 16, TAB),
             vhd_table("C_KK_UC", 512, 16, uc, "std_logic_vector"),
             vhd_table("C_KK_RFI", 256, 32, RF_INIT, "std_logic_vector"),
             vhd_table("C_KK_PAL", 256, 32, PAL, "std_logic_vector"),
             '    constant C_KK_PAPER : std_logic_vector(31 downto 0) := x"%08X";' % PAPER_WORD,
             "end package kikuchi_pkg;", ""]
    with open(os.path.join(HERE, "kikuchi_pkg.vhd"), "w") as f:
        f.write("\n".join(parts))


if __name__ == "__main__":
    main()
