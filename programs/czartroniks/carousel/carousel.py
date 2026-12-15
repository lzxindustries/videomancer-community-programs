#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
CAROUSEL v0.1.0 (Vellum) - build hook, micro-assembler, microprogram and its emulator.
Writes carousel_pkg.vhd next to this file (pure python: the builder runs it with the system python3).
The integer model imports this file: the per-field arithmetic has one source (emulate()).

Package contents:
  C_LOGV / C_LOGS   log2(1 + i/256), Q14, value + slope        (two read ports each: hi, lo)
  C_UG   / C_UGS    0.5 log2(1 + 4^-u), u = i/16 octaves      (log2 r from log2 hi)
  C_UA   / C_UAS    atan(2^-u) in 2^18 per turn               (the octant angle)
  C_SQ              h^2 for h = 0 .. 255                      (four read ports: the disc distances)
  C_CR_UC           the engine's microprogram (512 x 16)
  C_CR_RFI          the engine's register file at power-up (256 x 32: the TOML defaults)
  C_CR_FT           the engine's table ROM (512 x 16): 2^(i/256), the Beads table, powers of two, mode table
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))

DEFAULTS = dict(k1=512, k2=512, k3=380, k4=597, k5=660, k6=1023, p12=205)

# ---------------------------------------------------------------------------------------------------------
# the engine's table ROM
# ---------------------------------------------------------------------------------------------------------
NLIST = [6, 8, 12, 18, 24, 32]
NCODE = {6: (2, 1, 1), 8: (3, 0, 0), 12: (3, 2, 1), 18: (4, 1, 1), 24: (4, 3, 1), 32: (5, 0, 0)}  # (a, b, two)
EXPB, ZB, LNB, P2B, MB, NCB = 0, 136, 144, 152, 168, 184
FT = [0] * 256
for _i in range(129):
    FT[EXPB + _i] = round(16384 * 2 ** (_i / 128))            # 2^(i/128), Q14 (entry 128 = 32768)
for _z, _n in enumerate(NLIST):
    _a, _b, _t = NCODE[_n]
    FT[ZB + _z] = _a | (_b << 3) | (_t << 5)
    FT[LNB + _z] = round(4096 * math.log2(_n))                  # log2 N, Q12
    FT[NCB + _z] = round(4096 * _n * math.log(2) / (2 * math.pi))   # N ln2 / 2pi, Q12
for _i in range(16):
    FT[P2B + _i] = 1 << _i
# per mode class (0 = 1080, 1 = 720p, 2 = SD): 3 x the virtual canvas in real px, the default offset
# Wv/32 + Wv/128, log2 of the virtual px per real px (Q12)
for _c, (_wv, _lofs) in enumerate(((1920, 0), (1280, 2396), (960, 4096))):
    FT[MB + _c] = 3 * _wv
    FT[MB + 4 + _c] = (_wv >> 5) + (_wv >> 7)
    FT[MB + 8 + _c] = _lofs

# pixel-path constants the program also uses (Q14 logs)
C_LOGPI = 27058          # log2 pi
C_LOGKI = 11258          # -log2 0.62109
C_LFB = -10674           # fade start, Bold: beads of 4 px          (log2(4 / 2pi))
C_LFF = 23000            # fade start, Fine: lines of 1.5 px
C_YMI, C_YMF, C_YMIF = 502, 218, 371     # fade targets: Ink, Grey Fine, Ink Fine
C_RM2MAX = 16384         # 0.5^2, Q16: two candidates stay exact
KAPPA = 40704            # rho0 = 0.62109 alpha (Q16 factor) ...
KAPPA_F = 19661          # ... Fine: 0.3 alpha (small beads)
LOGKF = -17201           # log2(0.3 / 0.62109), Q14
RHOMAX = 7537            # ... at most 0.46 bead (Q14)
LACAP = -7097            # log2(0.46 / 0.62109), Q14
STAGGER = 4096           # Counter: the rings' static turn, +-1/4 bead (Q15)

# ---------------------------------------------------------------------------------------------------------
# micro-assembler (Hardline flute's, as in Vellum corolla)
# ---------------------------------------------------------------------------------------------------------
OPC = dict(LD=0, ADD=1, SUB=2, MUL=3, LDI=4, ADDI=5, SUBI=6, MULI=7, ST=8, IN=9, OUT=10, SHR=11, SKIP=12,
           JMP=13, CALL=14, SPC=15)
INS = dict(K1=0, K2=1, K3=2, K4=3, K5=4, K6=5, P12=7, WC=8, W=9, H=10, ROM=11, CNT=12, LM=13)
CONDS = dict(LT=0, GLIDE=1, LOCK=2, FINE=3, INK=4, OSC=5, GE=8, NGLIDE=9, NLOCK=10, NFINE=11, NINK=12, NOSC=13)
FLAGS = ('LT', 'GLIDE', 'LOCK', 'FINE', 'INK', 'OSC')
OUTS = dict(ADR=0, CX=1, CY=2, NC=3, Z10=4, ZA=5, AL=6, IA=7, R02=8, RM2=9, SG=10, UBO=11, KS=12, LF=13,
            YM=14, GC=16, C0E=17, C0O=18, C1E=19, C1O=20)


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

    def const(self, v):
        return self.reg("c%d" % v, v)

    def new(self):
        self.nl += 1
        return "_L%d" % self.nl

    def label(self, name):
        assert name not in self.labels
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

    def LDC(self, v):
        if -2048 <= v <= 2047:
            self.LDI(v)
        else:
            self.emit("LD", self.const(v))

    def MULC(self, v):
        if -2048 <= v <= 2047:
            self.MULI(v)
        else:
            self.emit("MUL", self.const(v))

    def ADDC(self, v):
        if -2048 <= v <= 2047:
            self.ADDI(v)
        else:
            self.emit("ADD", self.const(v))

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

    def rom(self, base):
        """acc = FT[base + acc]"""
        if base:
            self.ADDI(base)
        self.OUT('ADR'); self.IN('ROM')

    def sel(self, cond, a, b):
        """acc = a if cond else b (constants)"""
        d, e = self.new(), self.new()
        self.SKIP(cond); self.JMP(e); self.LDC(a); self.JMP(d)
        self.label(e); self.LDC(b)
        self.label(d)


def PROGRAM():
    a = Asm()
    D = DEFAULTS
    # state that lives across fields (power-up values = the TOML defaults)
    for n, k in (('h1', 'k1'), ('h2', 'k2'), ('h3', 'k3'), ('h4', 'k4'), ('h6', 'k6'), ('hp', 'p12')):
        a.reg(n, D[k])
    for n, k in (('a1', 'k1'), ('a2', 'k2'), ('a3', 'k3'), ('a6', 'k6'), ('ap', 'p12')):
        a.reg(n, D[k] * 64)
    a.reg('vgs', (D['k5'] - 512) * 64)
    a.reg('zone', 3); a.reg('first', 1)
    a.reg('z', 0); a.reg('ph', 0)

    a.JMP('main')

    # ---- EXP2: ACC = 2^(x / 16384) in Q14 for x = ACC (x = -32768 .. 32767): mantissa x 2^e, the mantissa
    #      T[ix] + ((T[ix + 1] - T[ix]) fx >> 8) from the 2^(i/256) table (fx: 8 fraction bits)
    a.label('EXP2')
    a.ST('ex'); a.ADDC(32768); a.SHR(14); a.ST('ee')                    # e + 2 (0 .. 3)
    a.MULC(16384); a.ST('t5'); a.LD('ex'); a.ADDC(32768); a.SUB('t5'); a.ST('t5')   # f (0 .. 16383)
    a.SHR(7); a.ST('ix'); a.MULI(128); a.ST('t4'); a.LD('t5'); a.SUB('t4'); a.MULI(2); a.ST('fx')
    a.LD('ix'); a.OUT('ADR'); a.IN('ROM'); a.ST('v0'); a.LD('ix'); a.ADDI(1); a.OUT('ADR'); a.IN('ROM')
    a.SUB('v0'); a.ST('dv'); a.LD('fx'); a.MUL('dv'); a.SHR(8); a.ADD('v0'); a.ST('t5')   # the mantissa
    a.LD('ee'); a.rom(P2B); a.MUL('t5'); a.SHR(2); a.RET()               # mantissa 2^(e+2) / 4

    # ---- HOLD: h = raw unless |raw - h| <= 1 (pot jitter)
    a.label('HOLD')
    u, k = a.new(), a.new()
    a.LD('raw'); a.SUB('h'); a.ADDI(1); a.SKIP('GE'); a.JMP(u); a.SUBI(3); a.SKIP('GE'); a.JMP(k)
    a.label(u); a.LD('raw'); a.ST('h')
    a.label(k); a.RET()

    # ---- GLIDE: ga (Q6) eases to h: 1/16 of the gap per field, never slower than one count, landing
    #      exactly; S7 Off = h this field
    a.label('GLIDE')
    snap, big, pos, add = a.new(), a.new(), a.new(), a.new()
    a.LD('h'); a.MULI(64); a.ST('tg'); a.SKIP('GLIDE'); a.JMP(snap)
    a.SUB('ga'); a.ST('td'); a.abs_('t0'); a.SUBI(65); a.SKIP('GE'); a.JMP(snap)
    a.SUBI(959); a.SKIP('LT'); a.JMP(big)
    a.LD('td'); a.SKIP('LT'); a.JMP(pos); a.LDI(-64); a.JMP(add)
    a.label(pos); a.LDI(64)
    a.label(add); a.ADD('ga'); a.ST('ga'); a.RET()
    a.label(big); a.LD('td'); a.SHR(4); a.ADD('ga'); a.ST('ga'); a.RET()
    a.label(snap); a.LD('tg'); a.ST('ga'); a.RET()

    # ---- WRAP: ACC modulo the period in 'per' (at most one period outside 0 .. per - 1)
    a.label('WRAP')
    a.SKIP('GE'); a.ADD('per'); a.ST('t5'); a.SUB('per'); a.SKIP('LT'); a.RET(); a.LD('t5'); a.RET()

    a.label('main')
    # ---- knob holds and glides
    for inp, h, acc in (('K1', 'h1', 'a1'), ('K2', 'h2', 'a2'), ('K3', 'h3', 'a3'), ('K6', 'h6', 'a6'),
                        ('P12', 'hp', 'ap')):
        a.IN(inp); a.ST('raw'); a.LD(h); a.ST('h'); a.CALL('HOLD')
        a.LD(acc); a.ST('ga'); a.CALL('GLIDE')
        a.LD('h'); a.ST(h); a.LD('ga'); a.ST(acc)

    # ---- K4 BEADS: six steps (K4 x 6 >> 10); a new step is taken 8 counts inside it, at either end of the
    #      knob, or unconditionally on the first field
    ka, kk = a.new(), a.new()
    a.IN('K4'); a.ST('raw'); a.LD('h4'); a.ST('h'); a.CALL('HOLD'); a.LD('h'); a.ST('h4')
    a.MULI(6); a.ST('z6'); a.SHR(10); a.ST('zn'); a.MULI(1024); a.ST('t0'); a.LD('z6'); a.SUB('t0'); a.ST('zf')
    a.LD('first'); a.SUBI(1); a.SKIP('LT'); a.JMP(ka)
    a.LD('h4'); a.SUBI(8); a.SKIP('GE'); a.JMP(ka)
    a.LD('h4'); a.SUBI(1016); a.SKIP('LT'); a.JMP(ka)
    a.LD('zf'); a.SUBI(48); a.SKIP('GE'); a.JMP(kk)
    a.LD('zf'); a.SUBI(976); a.SKIP('LT'); a.JMP(kk)
    a.label(ka); a.LD('zn'); a.ST('zone')
    a.label(kk); a.LDI(0); a.ST('first')
    a.LD('zone'); a.rom(ZB); a.OUT('NC')
    a.LD('zone'); a.rom(LNB); a.MULI(4); a.ST('lnn')                     # log2 N, Q14

    # ---- the centre: cx = W/2 - (Wv/32 + Wv/128) + (K1 - 512) 3 Wv / 1024 ; cy = H/2 - H/16 + (K2 - 512) 3 H / 1024
    a.IN('WC'); a.ST('wc')
    a.LD('a1'); a.ADDC(-32768); a.ST('t0'); a.LD('wc'); a.rom(MB); a.MUL('t0'); a.SHR(16); a.ST('t0')
    a.IN('W'); a.SHR(1); a.ADD('t0'); a.ST('t0'); a.LD('wc'); a.rom(MB + 4); a.ST('t1'); a.LD('t0'); a.SUB('t1')
    a.OUT('CX')
    a.IN('H'); a.ST('hh'); a.MULI(3); a.ST('t1'); a.LD('a2'); a.ADDC(-32768); a.MUL('t1'); a.SHR(16); a.ST('t0')
    a.LD('hh'); a.SHR(1); a.ADD('t0'); a.ST('t0'); a.LD('hh'); a.SHR(4); a.ST('t1'); a.LD('t0'); a.SUB('t1')
    a.OUT('CY')
    # the Ub offset: log2(virtual / real px) N ln2 / 2pi, Q14
    a.LD('wc'); a.rom(MB + 8); a.ST('t0'); a.LD('zone'); a.rom(NCB); a.MUL('t0'); a.SHR(10); a.OUT('UBO')

    # ---- SCALE: log2 alpha = log2 0.45 + K3 log2(1.4 / 0.45) / 1023 (Q14); alpha, 1 / alpha (Q14)
    a.LD('a3'); a.MULC(26853); a.SHR(16); a.ADDC(-18874); a.ST('la')
    a.CALL('EXP2'); a.ST('al'); a.OUT('AL')
    a.LDI(0); a.SUB('la'); a.CALL('EXP2'); a.ST('ia'); a.OUT('IA')
    r0 = a.new()
    a.LD('al'); a.ST('t0'); a.sel('FINE', KAPPA_F, KAPPA); a.MUL('t0'); a.SHR(16); a.ST('rho'); a.ADDC(-RHOMAX)
    a.SKIP('GE'); a.JMP(r0)
    a.LDC(RHOMAX); a.ST('rho')                                            # rho0 = min(kappa alpha, rmax), Q14
    a.label(r0); a.LD('rho')
    a.MUL('rho'); a.SHR(12); a.ST('r02'); a.OUT('R02')                    # rho0^2, Q16
    # the camera's cap: min((0.953 alpha)^2, 1/4)   (Q16; two candidates stay exact)
    c2 = a.new()
    a.LD('al'); a.MULC(62454); a.SHR(16); a.ST('t0'); a.MUL('t0'); a.SHR(12); a.ST('t0')
    a.ADDC(-C_RM2MAX); a.SKIP('GE'); a.JMP(c2); a.LDC(C_RM2MAX); a.ST('t0')
    a.label(c2); a.LD('t0'); a.OUT('RM2')
    # ---- TWIST: sigma = P12 x 1.195 (Q10); sigma alpha (Q15)
    a.LD('ap'); a.MULC(1225); a.SHR(16); a.ST('sg'); a.OUT('SG')
    a.MUL('al'); a.SHR(9); a.ST('sga')                                   # Q15
    # ---- the AA scale (log2, Q14) and the fade start
    #      (log2 rho0 = log2 alpha + log2 kappa, or the cap's: la clamped at log2(rmax / kappa))
    k1_, k2_ = a.new(), a.new()
    a.LD('la'); a.ST('lr'); a.ADDC(-LACAP); a.SKIP('GE'); a.JMP(k1_); a.LDC(LACAP); a.ST('lr')
    a.label(k1_); a.SKIP('FINE'); a.JMP(k2_); a.LD('la'); a.ADDC(-LOGKF); a.ST('lr')   # Fine: rho0 = 0.3 alpha
    a.label(k2_)
    a.LD('sg'); a.MULI(174); a.SHR(4); a.ST('t0'); a.LDC(C_LOGPI + C_LOGKI - 131072); a.SUB('lr'); a.SUB('lnn')
    a.SUB('t0'); a.SHR(7); a.OUT('KS')                                     # Q7
    a.LD('lnn'); a.ADDC(C_LFB); a.SHR(7); a.OUT('LF')                     # Q7
    # ---- the fade target
    f0, f1 = a.new(), a.new()
    a.SKIP('INK'); a.JMP(f0); a.LDC(C_YMI); a.JMP(f1)
    a.label(f0); a.LD('r02'); a.MUL('ia'); a.SHR(14); a.MULC(1376); a.SHR(16); a.ADDI(64)
    a.label(f1); a.OUT('YM')
    # ---- the camera gain: 1.0 bead^2 per full swing at K6 100 %, Osc at twice that
    g0 = a.new()
    a.LD('a6'); a.MULC(296); a.SHR(16); a.SKIP('OSC'); a.JMP(g0); a.MULI(2)
    a.label(g0); a.OUT('GC')

    # ---- DRIFT (Hypnos v1.1.0 SPEED): glide 1/8 (Off: this field's knob), |v| < 24 still, else
    #      (64 + f) << (oct + 2) Q20 rings per field (2^-12 .. 2^-3), exponential; Z (rings, mod 2) and the
    #      turn phi (beads, mod 2) at half that, once per field; both wrap exactly
    vs, vz, vn, sdone = a.new(), a.new(), a.new(), a.new()
    a.IN('K5'); a.SUBI(512); a.MULI(64); a.ST('t0'); a.SKIP('GLIDE'); a.JMP(vs)
    a.SUB('vgs'); a.SHR(3); a.ADD('vgs'); a.ST('t0')
    a.label(vs); a.LD('t0'); a.ST('vgs')
    a.SHR(6); a.ST('sv'); a.abs_('t0'); a.SUBI(24); a.SKIP('GE'); a.JMP(vz)
    a.ST('su'); a.SHR(3); a.ST('t0'); a.LD('su'); a.SHR(4); a.ADD('t0'); a.ADD('su'); a.ST('sls')
    a.SHR(6); a.ST('soc'); a.MULI(64); a.ST('t0'); a.LD('sls'); a.SUB('t0'); a.ADDI(64); a.ST('t0')
    a.LD('soc'); a.ADDI(2); a.rom(P2B); a.MUL('t0'); a.ST('spd'); a.JMP(sdone)
    a.label(vz); a.LDI(0); a.ST('spd')
    a.label(sdone)
    a.LD('sv'); a.SKIP('LT'); a.JMP(vn); a.LDI(0); a.SUB('spd'); a.ST('spd')
    a.label(vn)
    a.LDC(1 << 21); a.ST('per')
    a.LD('z'); a.ADD('spd'); a.CALL('WRAP'); a.ST('z'); a.SHR(10); a.OUT('Z10')
    a.LD('spd'); a.SHR(1); a.ADD('ph'); a.CALL('WRAP'); a.ST('ph')
    a.LD('z'); a.SHR(7); a.MUL('al'); a.SHR(13); a.OUT('ZA')               # Z alpha, Q14
    # the bead-phase constants (Q15 beads mod 2): e0 = V - C0[parity] -+ m, e1 = V - C1[parity] +- m
    #   Counter: ring k turns by +-(phi + 1/4), leans by +-sigma; Locked: all rings phi, sigma
    t0_, t1_ = a.new(), a.new()
    a.LD('ph'); a.SHR(5); a.ST('t0'); a.SKIP('LOCK'); a.JMP(t0_)
    a.ADDC(-16384); a.OUT('C0E'); a.OUT('C0O'); a.SUB('sga'); a.OUT('C1E'); a.OUT('C1O'); a.JMP(t1_)
    a.label(t0_); a.ADDC(STAGGER); a.ST('ce'); a.ADDC(-16384); a.OUT('C0E'); a.SUB('sga'); a.OUT('C1O')
    a.LDI(0); a.SUB('ce'); a.ADDC(-16384); a.OUT('C0O'); a.ADD('sga'); a.OUT('C1E')
    a.label(t1_)
    a.HALT()
    return a


_ASM = PROGRAM()
UCODE = _ASM.words()
assert len(UCODE) <= 512, len(UCODE)
RF_INIT = [0] * 256
for _n, _i in _ASM.regs.items():
    RF_INIT[_i] = _ASM.init[_n] & 0xFFFFFFFF


# ---------------------------------------------------------------------------------------------------------
# emulator (the integer model's per-field arithmetic; carousel.vhd's engine does exactly this)
# ---------------------------------------------------------------------------------------------------------
def _sx(v, bits):
    v &= (1 << bits) - 1
    return v - (1 << bits) if v >> (bits - 1) else v


def emulate(inp, flags, rf=None, max_instr=200000):
    """inp: dict over INS names (K1.. raw knobs, WC, W, H, LM); flags: dict over GLIDE LOCK FINE INK OSC.
    rf: the register file (list of 256 ints, updated in place; None = the power-up file).
    Returns (outs dict by OUTS name, rf, clocks)."""
    if rf is None:
        rf = list(RF_INIT)
    acc = 0; pc = 0; lr = 0; cnt = 0; adr = 0
    outs = {}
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
            acc = _sx(acc, 18) * _sx(b, 18)
            clocks += 17
        elif op == 8:
            rf[arg & 255] = acc & 0xFFFFFFFF
        elif op == 9:
            n = arg & 15
            if n == INS['ROM']: acc = FT[adr]
            elif n == INS['CNT']: acc = cnt
            else: acc = inp[inv[n]] & 0xFFFF
        elif op == 10:
            n = arg & 31
            if n == 0: adr = acc & 255
            outs[n] = acc
        elif op == 11:
            acc >>= (arg & 31)
            clocks += (arg & 31) - 1
        elif op == 12:
            c = arg & 7
            t = (acc < 0) if c == 0 else bool(flags[FLAGS[c]])
            if arg & 8: t = not t
            if t: npc = pc + 2
        elif op == 13:
            npc = arg & 511
        elif op == 14:
            lr = pc + 1; npc = arg & 511
        else:
            if arg == 0: npc = lr
            elif arg == 1: break
            else:
                cnt = 0
                while (acc >> 5) != 0:
                    acc >>= 1; cnt += 1
                clocks += cnt
        pc = npc
    else:
        raise RuntimeError("microprogram did not halt")
    inv_o = {v: k for k, v in OUTS.items()}
    return {inv_o[k]: v for k, v in outs.items()}, rf, clocks


# ---------------------------------------------------------------------------------------------------------
# package
# ---------------------------------------------------------------------------------------------------------
def rom(name, typ, vals, digits=4):
    m = (1 << (4 * digits)) - 1
    items = ['x"%0*X"' % (digits, v & m) for v in vals]
    s = "    constant %s : %s := (\n" % (name, typ)
    s += ",\n".join("        " + ", ".join(items[i:i + 8]) for i in range(0, len(items), 8)) + ");\n"
    return s


def main():
    o = []
    lv = [round(16384 * math.log2(1 + i / 256)) for i in range(257)]
    o.append(rom("C_LOGV", "t_cr_rom", lv[:256])); o.append(rom("C_LOGS", "t_cr_rom", [lv[i + 1] - lv[i] for i in range(256)]))
    g = [round(16384 * 0.5 * math.log2(1 + 4 ** (-(k / 16)))) for k in range(257)]
    a = [round(math.atan(2 ** (-(k / 16))) / (2 * math.pi) * 2 ** 18) for k in range(257)]
    o.append(rom("C_UG", "t_cr_rom", g[:256])); o.append(rom("C_UGS", "t_cr_rom", [g[k + 1] - g[k] for k in range(256)]))
    o.append(rom("C_UA", "t_cr_rom", a[:256])); o.append(rom("C_UAS", "t_cr_rom", [a[k + 1] - a[k] for k in range(256)]))
    o.append(rom("C_SQ", "t_cr_rom", [h * h for h in range(256)]))
    o.append(rom("C_CR_UC", "t_cr_uc", UCODE + [0xF001] * (512 - len(UCODE))))
    o.append(rom("C_CR_RFI", "t_cr_rf", RF_INIT, 8))
    o.append(rom("C_CR_FT", "t_cr_rom", FT))
    # the ring table at power-up: the first run's alpha, Z = 0
    out0, _, _ = emulate(dict(K1=512, K2=512, K3=DEFAULTS['k3'], K4=DEFAULTS['k4'], K5=DEFAULTS['k5'],
                              K6=DEFAULTS['k6'], P12=DEFAULTS['p12'], WC=1, W=1280, H=720, LM=0),
                         dict(GLIDE=1, LOCK=0, FINE=0, INK=0, OSC=0))
    al = out0['AL']; P = -al; k = -1; pt = []
    for b in range(256):
        if P + al <= (b << 12):
            P += al; k += 1
        pt.append((P & 0xFFFE) | (k & 1))
    o.append(rom("C_CR_PT", "t_cr_rom", pt))
    txt = ("-- Copyright (C) 2026 czartroniks\n-- SPDX-License-Identifier: GPL-3.0-only\n--\n"
           "-- carousel_pkg.vhd: GENERATED by carousel.py; do not edit.\n\n"
           "library ieee;\nuse ieee.std_logic_1164.all;\nuse ieee.numeric_std.all;\n\n"
           "package carousel_pkg is\n"
           "    type t_cr_rom is array (0 to 255) of std_logic_vector(15 downto 0);\n"
           "    type t_cr_uc is array (0 to 511) of std_logic_vector(15 downto 0);\n"
           "    type t_cr_rf is array (0 to 255) of std_logic_vector(31 downto 0);\n"
           + "".join(o) + "end package carousel_pkg;\n")
    with open(os.path.join(HERE, "carousel_pkg.vhd"), "w") as f:
        f.write(txt)


if __name__ == "__main__":
    main()
