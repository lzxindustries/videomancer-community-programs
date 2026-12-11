#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
CUTTLE v0.1.0 (Patchbay) - build hook.  Writes cuttle_pkg.vhd next to this file (pure python: the builder runs it
with the system python3).  The integer model (.patchbay_work/rb_cuttle/imodel.py) imports this file, so the tables
have one source.

Colour is a dye in the log domain, 1/64-decade units: total density per channel = 2 x base (the skin's cream /
iridophore colour, from C_CU_TF) + 8 x pigment (Reflected: light through each sac twice) or 4 x pigment (Backlit),
then one exp table per channel (C_CU_EX), then RGB -> YUV.
Package contents:
  C_CU_PA0/1/2  256 x 15  pigment per layer: index = skin (2) | min(D, 63) (6); 3 x 5 bits R | G | B, density x
                          absorbance in 1/16 decade (D = the layer's summed evaluator grades, 16 = one open sac)
  C_CU_TF       512 x 15  base density: index = skin (2) | iridophore weight (2) | film thickness (5); 3 x 5 bits in
                          1/32 decade
  C_CU_EX       256 x 8   255 x 10^(-t / 64)
  C_CU_TH       1024 x 4  ring angle in a quadrant, 1/64 turn: index = |dy| (5) | |dx| (5), normalised
  C_CU_CL / FL  64        cloud and flash wave shapes (smoothstep of a sine), 6 / 4 bits
  C_CU_SS       64 x 8    smoothstep weights (noise interpolation)
  C_CU_SN       64 x 8    128 + 127 sin (2 pi i / 64)
  C_CU_SB/SM    3 x 32    activation shapes per layer: base mottle (SB) and camera (SM), Q6
  C_CU_KR       256 x 16  the per-field microcode's constants (one block RAM): [0..63] G (sac radius curve, a^0.8)
                          | sac densities KT per layer; [64..159] SB | SM per layer; [160..191] the K3 size
                          factor (32 steps, Q8); [192..255] layer and global constants (KR_BASE, KR_K)
  C_CU_MC       512 x 24  the per-field microcode (program(); Ucpu is its bit-exact model)
  C_CU_RFI      256 x 16  the microcode's register file at power-up (the TOML defaults in the knob holds)
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))

SKINS = [  # cuttlefish, octopus, squid, reef (concept cuttle.py SKINS)
    dict(base=(0.95, 0.86, 0.70), irid=0.80, toff=0.0, leuco=1.0,
         trans=((1.00, 0.78, 0.18), (0.95, 0.36, 0.14), (0.52, 0.31, 0.16)), gain=(1.0, 1.0, 1.0)),
    dict(base=(0.95, 0.82, 0.74), irid=0.30, toff=-110.0, leuco=0.6,
         trans=((1.00, 0.70, 0.30), (0.95, 0.22, 0.14), (0.55, 0.12, 0.10)), gain=(0.7, 1.35, 0.8)),
    dict(base=(0.70, 0.78, 0.84), irid=0.70, toff=40.0, leuco=0.3,
         trans=((1.00, 0.80, 0.35), (0.95, 0.40, 0.22), (0.42, 0.20, 0.22)), gain=(0.6, 1.0, 0.75)),
    dict(base=(0.88, 0.80, 0.52), irid=0.0, toff=0.0, leuco=0.0,
         trans=((1.00, 0.78, 0.18), (0.96, 0.52, 0.12), (0.36, 0.24, 0.14)), gain=(1.25, 0.9, 1.0)),
]
TN0, TN_STEP = 215.0, 10.0          # film thickness code 0..31 -> 215 .. 525 nm
LEUCO_W = (0.98, 0.98, 0.96)
BACKLIGHT = (0.85, 0.88, 0.95)
BLUE_RING = (0.20, 0.50, 1.00)


def smooth(e0, e1, x):
    t = min(max((x - e0) / (e1 - e0), 0.0), 1.0)
    return t * t * (3 - 2 * t)


def thin_film(tn):
    return [0.5 - 0.5 * math.cos(4 * math.pi * tn / lam) for lam in (620.0, 540.0, 460.0)]


def irc_rgb(tn, base):
    """the iridophore sheen at thickness tn (concept: saturated, then mixed with the skin's base)"""
    f = [v * 0.95 + 0.05 for v in thin_film(tn)]
    m = max(max(f), 0.3)
    f = [v / m * 0.92 for v in f]
    lum = 0.299 * f[0] + 0.587 * f[1] + 0.114 * f[2]
    return [0.62 * f[i] + 0.38 * base[i] * (0.75 + 0.35 * lum) for i in range(3)]


def dens(v, unit):
    """linear 0..1 -> density in 1/unit decade"""
    return -math.log10(max(v, 1e-4)) * unit


def tables():
    t = {}
    # pigment: D = 16 per open sac (D/16 = the concept's density), absorbance -log10(trans), 1/16 decade, 5 bits
    for L in range(3):
        pa = []
        for s in range(4):
            ab = [-math.log10(min(max(x, 0.02), 1.0)) for x in SKINS[s]["trans"][L]]
            for d in range(64):
                pa.append(tuple(min(31, int(round(d / 16.0 * a * 16))) for a in ab))
        t["pa%d" % L] = pa
    # base density: skin | iridophore weight (0, 1/3, 2/3, 1) | thickness code; 1/32 decade, 5 bits
    tf = []
    for s in range(4):
        base = SKINS[s]["base"]
        for w in range(4):
            for c in range(32):
                tn = TN0 + TN_STEP * (c + 0.5)
                ir = irc_rgb(tn, base)
                lin = [base[i] * (1 - w / 3.0) + ir[i] * (w / 3.0) for i in range(3)]
                tf.append(tuple(min(31, int(round(dens(v, 32)))) for v in lin))
    t["tf"] = tf
    t["ex"] = [min(255, int(round(255 * 10 ** (-i / 64.0)))) for i in range(256)]
    th = []
    for ay in range(32):
        for ax in range(32):
            a = math.atan2(ay + 0.5, ax + 0.5) / (2 * math.pi) * 64
            th.append(min(15, int(a)))
    t["th"] = th
    t["cl"] = [int(round(63 * smooth(0.52, 0.92, 0.5 + 0.5 * math.sin(2 * math.pi * (i + 0.5) / 64)))) for i in range(64)]
    t["fl"] = [int(round(15 * smooth(0.80, 0.97, 0.5 + 0.5 * math.sin(2 * math.pi * (i + 0.5) / 64)))) for i in range(64)]
    t["ss"] = [int(round(255 * smooth(0.0, 1.0, (i + 0.5) / 64))) for i in range(64)]
    t["sn"] = [128 + int(round(127 * math.sin(2 * math.pi * i / 64))) for i in range(64)]
    # activation shapes, Q6 (63 = 1): base mottle per layer from the noise code n = 0..31, camera from luma code
    sb = []
    for L in range(3):
        for n in range(32):
            x = (n + 0.5) / 32
            v = (0.62 + 0.35 * x, 0.45 + 0.45 * x, 0.22 + 0.62 * smooth(0.42, 0.72, x))[L]
            sb.append(min(63, int(round(64 * v))))
    t["sb"] = sb
    sm = []
    for L in range(3):
        for m in range(32):
            x = (m + 0.5) / 32
            v = (smooth(0.88, 0.52, x), smooth(0.68, 0.36, x), smooth(0.50, 0.18, x))[L]
            sm.append(min(63, int(round(64 * v))))
    t["sm"] = sm
    # parameter ROM (256 x 16, signed): [0..63] cloud a = cos/330, [64..127] cloud b = sin/330 (turns Q16 per
    # virtual px, angle pi (0.15 + 0.7 k1)); [128..191] flash a = cos/520, [192..255] flash b (pi (0.62 + 0.5 k1))
    pr = []
    for sel in range(4):
        for i in range(64):
            k1 = (i + 0.5) / 64
            if sel < 2:
                ang, lam = math.pi * (0.15 + 0.7 * k1), 330.0
            else:
                ang, lam = math.pi * (0.62 + 0.5 * k1), 520.0
            v = (math.cos(ang) if sel % 2 == 0 else math.sin(ang)) * 65536 / lam
            pr.append(int(round(v)) & 0xFFFF)
    t["pr"] = pr
    # ring centre by K1 (fractions of width / height, Q8): from (0.10, 0.80) to (0.90, 0.20)
    t["rc"] = [(int(round(256 * (0.10 + 0.80 * (i + 0.5) / 64))), int(round(256 * (0.80 - 0.60 * (i + 0.5) / 64))))
               for i in range(64)]
    return t


# the opening curve: radius = rmin + (rmax - rmin) a^0.8 (the concept's law), a = index / 63
G_TAB = [int(round(255 * (i / 63.0) ** 0.8)) for i in range(64)]
KT_TAB = ([12, 12, 11, 11, 11, 11, 11, 11, 11, 11, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9],
          [11, 10, 10, 10, 10, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 7],
          [14, 13, 12, 12, 12, 12, 11, 11, 11, 11, 11, 11, 11, 11, 11, 11, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9])
SZ_R = (430.0 / 150.0) ** (1.0 / 31.0)
SZ32 = [int(round(256 * SZ_R ** (i - 16))) for i in range(32)]
# per-layer constants (yellow, red, brown): column / row pitch and rmax in virtual px Q6 per unit size, rmin Q4,
# activation gains (base B0 + B1 P, cloud W0 + W1 P, Q8)
CPC = (860, 1210, 2208)
CRC = (1384, 1946, 2208)
CRM = (636, 951, 1587)
RMN = (35, 42, 48)
B0, B1 = (31, 26, 15), (225, 230, 241)
W0, W1 = (10, 29, 61), (36, 109, 231)
SG = (256, 256, 256, 179, 346, 205, 154, 256, 192, 320, 230, 256)   # skin x layer gain, Q8
IR8 = (1640, 616, 1432, 0)                                           # iridophore strength per skin, Q11
TN4 = (12, 1, 16, 12)                                                # film code at rest per skin
KR_BASE = dict(G=0, SB=64, SZ=160, CPC=192, CRC=196, CRM=200, RMN=204, B0=208, B1=212, W0=216, W1=220, SG=224,
               LS4=240, IR8=248, TN4=252)
LS4 = (3, 2, 1, 0)                                                  # leucophore strength per skin
# constants wider than the 12-bit immediate, in the table's free slots
KR_K = dict(CLS=(195, 48931), FLS=(199, 34953), RCX=(203, 20972), BRE=(207, 19989), TLT=(211, 17756),
            DRF=(215, 13287), RCY0=(219, 11795), NYA=(223, 10912), RCY=(227, 8846), REEF=(231, 8448),
            NAX=(235, 8192), RYV=(239, 6992))


def kr_table():
    """C_CU_KR (256 x 16), the microcode's constant ROM"""
    kr = [0] * 256
    for i in range(64):
        k0 = min(max(KT_TAB[0][i], 9), 12) - 9
        k1 = min(max(KT_TAB[1][i], 8), 11) - 8
        k2 = min(max(KT_TAB[2][i], 9), 12) - 9
        kr[i] = G_TAB[i] | (k0 << 10) | (k1 << 12) | (k2 << 14)
    t = tables()
    for L in range(3):
        for n in range(32):
            kr[64 + 32 * L + n] = t["sb"][32 * L + n] | (t["sm"][32 * L + n] << 10)
    for i in range(32):
        kr[160 + i] = SZ32[i]
    for L in range(3):
        for k, v in enumerate((CPC, CRC, CRM, RMN, B0, B1, W0, W1)):
            kr[192 + 4 * k + L] = v[L]
        for sk in range(4):
            kr[224 + 4 * sk + L] = SG[3 * sk + L]
    for sk in range(4):
        kr[240 + sk] = LS4[sk]
        kr[248 + sk] = IR8[sk]
        kr[252 + sk] = TN4[sk]
    for nm, (ad, v) in KR_K.items():
        assert kr[ad] == 0, nm
        kr[ad] = v
    return kr


# ---------------------------------------------------------------------------------------------------------------
# THE PER-FIELD MICROCODE (C_CU_MC, 512 x 24).  One instruction per four clocks (decode, block-RAM read, fabric
# register, execute); MUL / MSQ / shifts run on the serial unit (11 / 11 / n clocks).  ACC is 17 bits (bit 16 =
# sign / carry); operands are zero-extended.
#   [23:19] op  [18:15] src (or flag)  [14:12] address mode  [18:12] OUT destination  [11:0] imm
# The address (KR, PR, RF, knob) = imm(7:0) + mode offset (0: -, 1: IX, 2: L, 3: 32 L + IX(4:0), 4: skin,
# 5: 4 skin + L).  LOOP / branches: imm(8:0) = target; LOOP's count = (2, 3, 8, 32, 64)(imm(11:9)).
# ---------------------------------------------------------------------------------------------------------------
OPS = dict(NOP=0, LD=1, ADD=2, SUB=3, RSB=4, MAX=5, MIN=6, MUL=7, MSQ=8, SHR=9, SHL=10, ASR=11, ST=12, OUT=13,
           TST=14, TSTF=15, TSTN=16, SELF=17, NEGF=18, SETIX=19, SETL=20, LOOP=21, BR=22, BRF=23, BRNF=24,
           TKW=25, ATW=26, HALT=27)
SRC = dict(IMM=0, KR=1, KRL=2, KRH=3, KT=4, RF=5, KNOB=6, XSF=7, XS2=8, LPX=9, RT=10, SW=11, PR=12, PRM=13,
           IX21=14, ACC=15)
AMODE = dict(N=0, IX=1, L=2, LIX=3, S=4, SL=5)
FLAGS = dict(PRES=0, NPRES=1, S7=2, SD=3, NSD=4, XS3=5, L0=6, NL0=7, L1=8, L2=9, NL2=10, PRS=11, REEF=12, S8=13)
OUTS = ["E_C", "E_R", "-", "E_QS", "E_KS", "E_GC", "E_GJC", "E_GR0", "E_AX", "E_BX", "E_AF", "E_BF", "E_RY",
        "E_TIO", "E_TC", "W_BB", "W_FB", "W_UY", "N_OXL", "N_OXH", "N_RYL", "N_RYH", "E_NXA", "E_NYA", "E_FG",
        "E_KF", "E_GI", "E_KQ", "E_TN", "E_GON", "G_WM1", "E_GRS", "E_GW", "E_GWD", "E_GLS", "E_GRF"]
LOOPN = (2, 3, 8, 32, 64)
RFN = ("H0 H1 H2 H3 H4 H5 H6 H7 KE FLD TC TF TB TI TD NAXL NAXH NAYL NAYH U KC GM SPD RX0 SPAN RMIN RMIN8 TCC X K "
       "LAY GB GW LL LC RC RW T0 T1 T2 T3 T4 T5").split()
RF = {n: i for i, n in enumerate(RFN)}
RF_INIT = dict(H0=307, H1=512, H2=512, H4=767, H5=1023, H7=563)   # the TOML defaults (K1 K2 K3, K5 K6, P12)


class Asm:
    def __init__(self):
        self.code, self.labels, self.fix = [], {}, []

    def _opd(self, o):
        """operand -> (src, am, imm)"""
        if isinstance(o, int):
            assert 0 <= o < 4096, o
            return SRC["IMM"], 0, o
        if isinstance(o, tuple):
            kind, base, am = o
            if isinstance(base, str):
                b = KR_K[base][0] if base in KR_K else (RF[base] if kind == "RF" else KR_BASE[base])
            else:
                b = base
            return SRC[kind], AMODE[am], b
        if o.startswith("R:"):
            return SRC["RF"], 0, RF[o[2:]]
        if o.startswith("KNOB:"):
            return SRC["KNOB"], 0, int(o[5:])
        return SRC[o], 0, 0

    def emit(self, op, src=0, am=0, imm=0, dst=None):
        assert 0 <= imm < 4096
        if dst is not None:
            w = (OPS[op] << 19) | (dst << 12) | imm
        else:
            w = (OPS[op] << 19) | (src << 15) | (am << 12) | imm
        self.code.append(w)

    def op1(self, op, o):
        s, am, imm = self._opd(o)
        self.emit(op, s, am, imm)

    def label(self, n):
        self.labels[n] = len(self.code)

    def ld(self, o): self.op1("LD", o)
    def add(self, o): self.op1("ADD", o)
    def sub(self, o): self.op1("SUB", o)
    def rsb(self, o): self.op1("RSB", o)
    def max(self, o): self.op1("MAX", o)
    def min(self, o): self.op1("MIN", o)
    def mul(self, o): self.op1("MUL", o)
    def msq(self): self.emit("MSQ")
    def shr(self, n): self.emit("SHR", imm=n)
    def shl(self, n): self.emit("SHL", imm=n)
    def asr(self, n): self.emit("ASR", imm=n)

    def st(self, r, am="N"):
        self.emit("ST", 0, AMODE[am], RF[r])

    def out(self, d): self.emit("OUT", dst=OUTS.index(d))
    def tst(self, n): self.emit("TST", imm=n)
    def tstn(self, inv): self.emit("TSTN", imm=inv)

    def tstf(self, f, prbase=None):
        if prbase is None:
            self.emit("TSTF", FLAGS[f])
        else:
            self.emit("TSTF", FLAGS[f], AMODE["IX"], prbase)

    def self_(self, o): self.op1("SELF", o)
    def negf(self): self.emit("NEGF")
    def setix(self, o): self.op1("SETIX", o)
    def setl(self): self.emit("SETL")
    def tkw(self): self.emit("TKW", SRC["KT"], AMODE["IX"], KR_BASE["G"])
    def atw(self, k): self.emit("ATW", imm=k)
    def halt(self): self.emit("HALT")

    def _br(self, op, lab, hi=0):
        self.fix.append((len(self.code), lab))
        self.emit(op, imm=hi << 9)

    def loop(self, n, lab): self._br("LOOP", lab, LOOPN.index(n))
    def br(self, lab): self._br("BR", lab)
    def brf(self, lab): self._br("BRF", lab)
    def brnf(self, lab): self._br("BRNF", lab)

    def done(self):
        for i, lab in self.fix:
            self.code[i] |= self.labels[lab]
        assert len(self.code) <= 512, len(self.code)
        return self.code


def KR(base, am="N"): return ("KR", base, am)
def KRL(base, am="N"): return ("KRL", base, am)
def KRH(base, am="N"): return ("KRH", base, am)
def PRM(base): return ("PRM", base, "IX")
def R(n, am="N"): return ("RF", n, am) if am != "N" else "R:" + n
def KNOB(k): return "KNOB:%d" % k


def program():
    a = Asm()
    # knob holds: a knob's value is taken only when it moves more than 2 counts (no ADC jitter, no easing)
    a.setix(0)
    a.label("hold")
    a.ld(("KNOB", 0, "IX")); a.sub(R("H0", "IX")); a.tstn(0); a.negf(); a.tst(2); a.ld(R("H0", "IX"))
    a.self_(("KNOB", 0, "IX")); a.st("H0", "IX"); a.loop(8, "hold")
    # camera strength: glides 1/8 a field toward K6 while a picture is present (snaps within 7).  The signed
    # step stays in the 17-bit accumulator: the register file is 16 bits and loads zero-extend, so a stored
    # negative difference came back as +65536 - d (KE ran away whenever K6 went down or the picture went away)
    a.ld(R("H5")); a.tstf("NPRES"); a.self_(0); a.st("T0")
    a.sub(R("KE")); a.asr(3); a.add(R("KE")); a.st("T1")
    a.ld(R("T0")); a.sub(R("KE")); a.tstn(0); a.negf(); a.tst(7)
    a.ld(R("T0")); a.self_(R("T1")); a.st("KE"); a.shr(8); a.out("E_KQ")
    # this field's layer (geometry and radius table, round robin)
    a.ld(R("FLD")); a.add(1); a.tst(2); a.self_(0); a.st("FLD"); a.setl()
    # size: U = (2 / xs) x the K3 factor, Q8
    a.ld(R("H2")); a.shr(5); a.setix("ACC"); a.ld("XSF"); a.mul(KR("SZ", "IX")); a.st("U")
    # kc = 1 - 0.9 k (Q8) and the flash's closing gain; the camera table gain k (0.45 + 0.55 P), Q11
    a.ld(230); a.mul(R("KE")); a.shl(1); a.rsb(256); a.st("KC"); a.shr(3); a.out("E_KF")
    a.ld(141); a.mul(R("H7")); a.shl(1); a.add(115); a.mul(R("KE")); a.shl(4); a.st("GM")
    # motion, in real time (x the field period RT): speed = K5's magnitude x (0.5 + 0.875 P)
    a.ld(1792); a.mul(R("H7")); a.shr(2); a.add(128); a.st("T0")
    a.ld(R("H4")); a.sub(512); a.tstn(0); a.negf(); a.max(26); a.shl(3); a.mul(R("T0")); a.shl(3); a.mul("RT")
    a.st("SPD")
    # clouds 0.35 turns / s at speed 1 (K5 sets the direction); flashes 0.5 the other way
    a.ld(KR("CLS")); a.mul(R("SPD")); a.st("T1"); a.ld(R("H4")); a.sub(512); a.tstn(1); a.ld(R("T1")); a.negf()
    a.add(R("TC")); a.st("TC"); a.out("E_TC")
    a.ld(KR("FLS")); a.mul(R("SPD")); a.shl(1); a.st("T1"); a.ld(R("H4")); a.sub(512); a.tstn(0); a.ld(R("T1"))
    a.negf(); a.add(R("TF")); a.st("TF"); a.out("W_FB")
    # breathe 0.143, film tilt 0.127, film drift 0.095 turns / s; the noise drifts
    for k, r in (("BRE", "TB"), ("TLT", "TI"), ("DRF", "TD")):
        a.ld(KR(k)); a.mul("RT"); a.add(R(r)); a.st(r)
    a.ld(KR("NAX")); a.mul("RT"); a.add(R("NAXL")); a.st("NAXL"); a.out("N_OXL"); a.shr(16); a.add(R("NAXH"))
    a.st("NAXH"); a.out("N_OXH")
    a.ld("RT"); a.shl(1); a.add(R("NAYL")); a.st("NAYL"); a.out("N_RYL"); a.shr(16); a.add(R("NAYH"))
    a.st("NAYH"); a.out("N_RYH")
    # the wave VCOs by K1: rings x step (1 / 300 virtual px), cloud and flash steps per px and per line
    a.ld(R("H0")); a.shr(4); a.setix("ACC")
    a.ld("XS2"); a.mul(218); a.add(8); a.shr(4); a.st("T4")
    a.ld("XS2"); a.mul(PRM(0)); a.tstf("PRS", 0); a.negf(); a.tstf("S7"); a.self_(R("T4")); a.out("E_AX")
    a.ld("LPX"); a.shl(5); a.mul(PRM(64)); a.tstf("PRS", 64); a.negf(); a.tstf("S7"); a.self_(0); a.out("E_BX")
    a.ld("XS2"); a.mul(PRM(128)); a.tstf("PRS", 128); a.negf(); a.out("E_AF")
    a.ld("LPX"); a.shl(5); a.mul(PRM(192)); a.tstf("PRS", 192); a.negf(); a.out("E_BF")
    a.ld(KR("RYV")); a.mul("LPX"); a.add(8); a.shr(4); a.out("E_RY")
    # the ring centre, virtual (0.1 + 0.8 k1, 0.8 - 0.6 k1) of the frame (SD: the 4:3 window)
    a.ld(KR("RCX")); a.mul(R("H0")); a.shl(1); a.add(2621); a.st("T5"); a.sub(3277); a.tstf("NSD")
    a.self_(R("T5")); a.rsb(0); a.st("RX0")
    a.ld(KR("RCY")); a.mul(R("H0")); a.shl(1); a.sub(KR("RCY0")); a.out("W_UY")
    a.ld(R("TC")); a.tstf("S7"); a.self_(R("RX0")); a.out("W_BB")
    a.ld(R("TF")); a.shl(2); a.rsb(R("TI")); a.out("E_TIO")
    # iridophores: strength x (1 - 0.4 P + 0.5 P breathe)
    a.ld(R("TB")); a.shr(8); a.st("T0"); a.rsb(255); a.min(R("T0")); a.st("T0")
    a.ld(R("H7")); a.mul(R("T0")); a.shl(3); a.st("T1")
    a.ld(819); a.mul(R("H7")); a.rsb(1024); a.add(R("T1")); a.st("T2")
    a.ld(KR("IR8", "S")); a.mul(R("T2")); a.shr(2); a.min(255); a.out("E_GI")
    # noise per line; flash gain (0 below 55 % Display); film code at rest + drift; noise per px; Reef rings on
    a.ld(KR("NYA")); a.mul("LPX"); a.add(8); a.shr(4); a.out("E_NYA")
    a.ld(R("H7")); a.shr(4); a.sub(35); a.max(0); a.shr(1); a.out("E_FG")
    a.ld(R("TD")); a.shr(8); a.st("T0"); a.rsb(255); a.min(R("T0")); a.shr(4); a.add(KR("TN4", "S")); a.sub(3)
    a.out("E_TN")
    a.ld(21); a.tstf("XS3"); a.self_(32); a.tstf("SD"); a.self_(43); a.out("E_NXA")
    a.ld("SW"); a.sub(1); a.out("G_WM1")
    # the spot grid: leucophore pitch; Reef ring pitch and half width (5 + 4 P) / 128 c
    a.ld(1088); a.mul(R("U")); a.add(4); a.shr(3); a.max(6); a.st("LC")
    a.ld(KR("REEF")); a.mul(R("U")); a.add(4); a.shr(3); a.st("RC")
    a.ld(R("H7")); a.mul(20); a.add(10); a.shl(4); a.st("T1")
    a.ld(R("RC")); a.mul(R("T1")); a.st("RW")
    # its constants.  Leucophores: spots of 2.0 .. 4.8 virtual px on the leucophore pitch with a 4-px halo,
    # S8 shows them.
    # Reef: rings of radius 0.234 c, the rim a leucophore half-pitch wider, shown above 5 % Display.
    a.tstf("REEF"); a.brf("reef")
    a.ld(R("LC")); a.out("E_GC"); a.out("E_GJC")
    a.ld(4); a.tstf("XS3"); a.self_(3); a.tstf("SD"); a.self_(2); a.out("E_GR0")
    a.ld(2); a.tstf("XS3"); a.self_(1); a.tstf("SD"); a.self_(1); a.out("E_GRS")
    # the halo round each spot: 4 / 3 / 2 px at 1080 / 720 / SD lines
    a.ld(8); a.tstf("XS3"); a.self_(6); a.tstf("SD"); a.self_(4); a.out("E_GWD")
    a.ld(KR("LS4", "S")); a.out("E_GLS")
    a.ld(0); a.out("E_GRF"); a.tstf("S8"); a.self_(1); a.sub(1); a.out("E_GON")
    a.br("gdone")
    a.label("reef")
    a.ld(R("RC")); a.out("E_GC"); a.shr(2); a.out("E_GJC"); a.st("T0")
    a.ld(R("RC")); a.shr(6); a.rsb(R("T0")); a.shl(1); a.out("E_GR0")
    a.ld(R("RC")); a.shr(4); a.min(7); a.out("E_GRS")
    a.ld(R("RW")); a.out("E_GW"); a.st("T0"); a.ld(R("LC")); a.shr(1); a.add(R("T0")); a.out("E_GWD")
    a.ld(0); a.out("E_GLS"); a.ld(1); a.out("E_GRF")
    a.ld(R("H7")); a.sub(52); a.out("E_GON")
    a.label("gdone")
    # this field's layer: column pitch, row pitch (and the nearest-row offset), the first column's phase
    a.ld(KR("CPC", "L")); a.mul(R("U")); a.add(4); a.shr(3); a.max(4); a.out("E_C"); a.st("TCC")
    a.ld(KR("CRC", "L")); a.mul(R("U")); a.add(4); a.shr(3); a.max(6); a.out("E_R")
    a.ld(124); a.tstf("XS3"); a.self_(81); a.tstf("SD"); a.self_(180); a.st("X"); a.ld(0); a.st("K")
    a.label("qs")
    a.ld(R("X")); a.sub(R("TCC")); a.tstn(0); a.brf("qsd"); a.st("X"); a.ld(R("K")); a.add(1); a.st("K"); a.br("qs")
    a.label("qsd")
    a.ld(R("X")); a.out("E_QS"); a.ld(R("K")); a.out("E_KS")
    # radii: rmax (span, px Q7) and rmin (px Q4); T1K: r = rmin + span G + 1/4 (the truncation of r^2 back),
    # T = r^2 with the densities: within 0.1 px of the concept's R at 720p and 1080p
    a.ld(KR("CRM", "L")); a.mul(R("U")); a.shl(4); a.st("SPAN")
    a.ld("XSF"); a.mul(KR("RMN", "L")); a.st("RMIN"); a.shl(3); a.rsb(R("SPAN")); a.st("SPAN")
    a.ld(R("RMIN")); a.add(4); a.st("RMIN8")
    a.setix(0)
    a.label("t1k")
    a.ld(R("SPAN")); a.mul(KRL("G", "IX")); a.add(R("RMIN8")); a.max(0); a.min(1023); a.st("T0"); a.shl(3)
    a.mul(R("T0")); a.tkw()
    a.loop(64, "t1k")
    # the activation tables of this field's layer (round robin with the geometry: all three in three fields;
    # keeps the run inside the real NTSC vblank)
    a.ld(R("FLD")); a.st("LL"); a.setl()
    a.ld(R("H1")); a.st("T0"); a.rsb(1023); a.tstf("NL0"); a.self_(R("T0")); a.st("T1")
    a.ld(1229); a.mul(R("T1")); a.shl(1); a.add(1434); a.tstf("L1"); a.self_(2048); a.st("LAY")
    a.ld(KR("B1", "L")); a.mul(R("H7")); a.shl(1); a.add(KR("B0", "L")); a.st("T2")
    a.ld(R("LAY")); a.mul(R("T2")); a.shl(3); a.mul(KR("SG", "SL")); a.shl(3); a.mul(R("KC")); a.shl(3); a.st("GB")
    a.ld(KR("W1", "L")); a.mul(R("H7")); a.shl(1); a.add(KR("W0", "L")); a.st("T2")
    a.ld(R("LAY")); a.mul(R("T2")); a.shl(3); a.mul(KR("SG", "SL")); a.shl(3); a.mul(R("KC")); a.st("T3")
    a.ld(R("GM")); a.shr(5); a.add(R("T3")); a.tstf("NL2"); a.self_(R("T3")); a.shl(3); a.st("GW")
    a.setix(0)
    a.label("atw")
    a.ld(R("GB")); a.mul(KRL("SB", "LIX")); a.atw(0)
    a.ld(R("GW")); a.mul("IX21"); a.atw(1)
    a.ld(R("GM")); a.mul(KRH("SB", "LIX")); a.atw(2); a.loop(32, "atw")
    a.halt()
    return a.done()


def kt_of(w, L):
    return (((w >> 10) & 3) + 9, ((w >> 12) & 3) + 8, ((w >> 14) & 3) + 9, 0)[L]


class Ucpu:
    """the microcode engine, bit-exact (one field per run()); counts clocks"""
    M17 = 0x1FFFF

    def __init__(self):
        self.mc, self.kr, self.pr = program(), kr_table(), tables()["pr"]
        self.rf = [0] * 256
        for n, v in RF_INIT.items():
            self.rf[RF[n]] = v
        self.out = {}
        self.lay = {}
        self.tk = [0] * 256
        self.at = [[0] * 128 for _ in range(3)]
        self.nins = 0

    def run(self, knobs, xsf, xs2, lpx, rt, sw, skin, pres, s7, xs, s8=True):
        M17 = self.M17
        acc = ix = L = 0
        flag = False
        pc = 0
        clk = 1
        fl = dict(PRES=pres, NPRES=not pres, S7=s7, SD=xs == 4, NSD=xs != 4, XS3=xs == 3, REEF=skin == 3, S8=s8)
        self.nins = 0
        while True:
            w = self.mc[pc]
            op, src, am, imm = w >> 19, (w >> 15) & 15, (w >> 12) & 7, w & 0xFFF
            dst = (w >> 12) & 127
            off = (0, ix, L, 32 * L + (ix & 31), skin, 4 * skin + L, 0, 0)[am]
            ka = ((imm & 255) + off) & 255
            k = self.kr[ka]
            p = self.pr[ka]
            opd = (imm, k, k & 1023, k >> 10, kt_of(k, L), self.rf[ka], knobs[ka & 7], xsf, xs2, lpx, rt,
                   sw, p, ((~p) & 255) if p >> 15 else (p & 255), ((ix & 63) << 1) | 1, acc & 0xFFFF)[src]
            clk += 4
            self.nins += 1
            npc = pc + 1
            if op == OPS["HALT"]:
                break
            elif op == OPS["LD"]:
                acc = opd
            elif op == OPS["ADD"]:
                acc = (acc + opd) & M17
            elif op == OPS["SUB"]:
                acc = (acc - opd) & M17
            elif op == OPS["RSB"]:
                acc = (opd - acc) & M17
            elif op in (OPS["MAX"], OPS["MIN"]):
                lt = ((acc - opd) & M17) >> 16
                if op == OPS["MAX"]:
                    acc = opd if lt else acc
                else:
                    acc = acc if lt else opd
            elif op == OPS["MUL"]:
                acc = ((acc & 0xFFFF) * (opd & 2047)) >> 11
                clk += 11
            elif op == OPS["MSQ"]:
                acc = ((((acc & 0x1FFF) << 3) & 0xFFFF) * (acc & 2047)) >> 11
                clk += 11
            elif op == OPS["SHR"]:
                acc = acc >> (imm & 31); clk += imm & 31
            elif op == OPS["SHL"]:
                acc = (acc << (imm & 31)) & M17; clk += imm & 31
            elif op == OPS["ASR"]:
                s = acc - (1 << 17) if acc >> 16 else acc
                acc = (s >> (imm & 31)) & M17; clk += imm & 31
            elif op == OPS["ST"]:
                self.rf[ka] = acc & 0xFFFF
            elif op == OPS["OUT"]:
                nm = OUTS[dst]
                if nm in ("E_C", "E_R", "E_QS", "E_KS"):
                    self.lay[(nm, L)] = acc
                else:
                    self.out[nm] = acc
            elif op == OPS["TST"]:
                flag = bool(((imm - acc) & M17) >> 16)
            elif op == OPS["TSTF"]:
                fn = [n for n, v in FLAGS.items() if v == src][0]
                if fn in fl:
                    flag = bool(fl[fn])
                elif fn == "PRS":
                    flag = bool(p >> 15)
                else:
                    flag = {"L0": L == 0, "NL0": L != 0, "L1": L == 1, "L2": L == 2, "NL2": L != 2}[fn]
            elif op == OPS["TSTN"]:
                flag = bool((acc >> 16) ^ (imm & 1))
            elif op == OPS["SELF"]:
                if flag:
                    acc = opd
            elif op == OPS["NEGF"]:
                if flag:
                    acc = (-acc) & M17
            elif op == OPS["SETIX"]:
                ix = opd & 127
            elif op == OPS["SETL"]:
                L = acc & 3
            elif op == OPS["LOOP"]:
                ix = (ix + 1) & 127
                if ix != LOOPN[(imm >> 9) & 7]:
                    npc = imm & 511
            elif op == OPS["BR"]:
                npc = imm & 511
            elif op == OPS["BRF"]:
                if flag:
                    npc = imm & 511
            elif op == OPS["BRNF"]:
                if not flag:
                    npc = imm & 511
            elif op == OPS["TKW"]:
                assert acc < 4096
                t = acc
                self.tk[(L << 6) | (ix & 63)] = (t << 4) | kt_of(k, L)
            elif op == OPS["ATW"]:
                self.at[imm & 3][(L << 5) | (ix & 31)] = 63 if acc >> 6 else acc
            pc = npc
        self.clocks = clk
        return clk


def rgb_to_hw10(rgb):
    r, g, b = rgb
    y = 0.299 * r + 0.587 * g + 0.114 * b
    cb, cr = (b - y) / 1.772, (r - y) / 1.402
    return int(round(64 + y * 876)), int(round(512 + cr * 896)), int(round(512 + cb * 896))


def vhd_rom(name, typ, vals, w, per=8):
    lines = [f"    constant {name} : {typ} := ("]
    body = []
    for i in range(0, len(vals), per):
        body.append("        " + ", ".join(f'"{v:0{w}b}"' for v in vals[i:i + per]))
    lines.append(",\n".join(body))
    lines.append("    );")
    return "\n".join(lines)


def pack3(v):
    return (v[0] << 10) | (v[1] << 5) | v[2]


def main():
    t = tables()
    o = ["-- Copyright (C) 2026 czartroniks", "-- SPDX-License-Identifier: GPL-3.0-only",
         "-- cuttle_pkg.vhd: generated by cuttle.py (do not edit)",
         "library ieee;\nuse ieee.std_logic_1164.all;\nuse ieee.numeric_std.all;\n", "package cuttle_pkg is"]
    o.append("    type t_cu_15 is array (0 to 255) of std_logic_vector(14 downto 0);")
    o.append("    type t_cu_tf is array (0 to 511) of std_logic_vector(14 downto 0);")
    o.append("    type t_cu_ex is array (0 to 255) of std_logic_vector(7 downto 0);")
    o.append("    type t_cu_th is array (0 to 1023) of std_logic_vector(3 downto 0);")
    o.append("    type t_cu_64 is array (0 to 63) of integer;")
    o.append("    type t_cu_96 is array (0 to 95) of integer;")
    o.append("    type t_cu_pr is array (0 to 255) of std_logic_vector(15 downto 0);")
    o.append(vhd_rom("C_CU_KR", "t_cu_pr", kr_table(), 16))
    o.append("    type t_cu_mc is array (0 to 511) of std_logic_vector(23 downto 0);")
    mc = program()
    o.append(vhd_rom("C_CU_MC", "t_cu_mc", mc + [0] * (512 - len(mc)), 24, 4))
    rfi = [0] * 256
    for n, v in RF_INIT.items():
        rfi[RF[n]] = v
    o.append(vhd_rom("C_CU_RFI", "t_cu_pr", rfi, 16))
    for L in range(3):
        o.append(vhd_rom("C_CU_PA%d" % L, "t_cu_15", [pack3(v) for v in t["pa%d" % L]], 15))
    o.append(vhd_rom("C_CU_TF", "t_cu_tf", [pack3(v) for v in t["tf"]], 15))
    o.append(vhd_rom("C_CU_EX", "t_cu_ex", t["ex"], 8, 16))
    o.append(vhd_rom("C_CU_PR", "t_cu_pr", t["pr"], 16))
    o.append("    constant C_CU_RCX : t_cu_64 := (" + ", ".join(str(a) for a, b in t["rc"]) + ");")
    o.append("    constant C_CU_RCY : t_cu_64 := (" + ", ".join(str(b) for a, b in t["rc"]) + ");")
    o.append(vhd_rom("C_CU_TH", "t_cu_th", t["th"], 4, 32))
    for nm in ("cl", "fl", "ss", "sn"):
        o.append(f"    constant C_CU_{nm.upper()} : t_cu_64 := (" + ", ".join(str(v) for v in t[nm]) + ");")
    for nm in ("sb", "sm"):
        o.append(f"    constant C_CU_{nm.upper()} : t_cu_96 := (" + ", ".join(str(v) for v in t[nm]) + ");")
    y, u, v = rgb_to_hw10(BLUE_RING)
    o.append(f"    constant C_CU_BLUE_Y : integer := {y};\n    constant C_CU_BLUE_U : integer := {u};\n"
             f"    constant C_CU_BLUE_V : integer := {v};")
    o.append("end package cuttle_pkg;")
    with open(os.path.join(HERE, "cuttle_pkg.vhd"), "w") as f:
        f.write("\n".join(o) + "\n")


if __name__ == "__main__":
    main()
