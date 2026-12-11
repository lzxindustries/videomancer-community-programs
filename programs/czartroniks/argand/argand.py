# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""Argand build hook: writes argand_pkg.vhd (every table of the machine).  The integer model
(.tenbit_work/rb_argand/imodel.py) imports this module, so the model and the RTL share the tables.

Tables
  C_LOG2T  256 x 12   log2 unit: log2(1 + i/256) (Q12)
  C_LS     16 x 5     the log2 table's slope per 16-entry group (Q12 per entry), for the 3-bit interpolation
  C_GT     256 x 41   u = log2(hi / lo) in 1/16 steps over [0, 16): g(u) = 0.5 log2(1 + 4^-u) (Q12) and its drop to
                      the next entry, theta(u) = atan(2^-u) in 2^-16 turns (at most 8191) and its drop
  C_FE     1024 x 16  the per-field engine's ROM: term words (Mode * 80 + term * 8 + word, 0..639), a 128-entry
                      quarter sine (640..767: value Q11 << 5 | step), 2^(i/128) (768..895: * 32768 - 32768, always
                      below 32768, so the engine sets bit 15 instead of adding), the twist-gain constant (896)
  C_PALT   512 x 32   tile colour minus the base colour (offset form, hardware U/V convention, luma pre-scaled
                      16/13), address Enamel & s4 & b & fu3: Colour s4 = sector, b = ring parity; Ink s4 = 12 +
                      camera level, b = Shade; fu3 = frac(u) top bits (7 when Shade is off)
  C_K0     4 x 30     per (Ink, Enamel): the base colour (keylines, pupils; Ink: the ink), absolute Y U V
  C_TW     16 x 3     |K4 offset| >> 5 -> 4 log2(1 + twist^2): the twist term of the sector-line slope
  C_VMASK  8 x 10     valid terms per Mode
"""
import math, os

TAU = 2 * math.pi
HERE = os.path.dirname(os.path.abspath(__file__))


# ------------------------------------------------------------------------------------------------ converter tables
def log2t():
    return [round(math.log2(1 + i / 256) * 4096) for i in range(256)]


def ls16():
    """mean slope (Q12 per table entry) of log2(1 + i/256) over each 16-entry group"""
    out = []
    for j in range(16):
        d = [(math.log2(1 + (i + 1) / 256) - math.log2(1 + i / 256)) * 4096 for i in range(16 * j, 16 * j + 16)]
        out.append(round(sum(d) / 16))
    return out


def g_of(u):
    return 0.5 * math.log2(1 + 4.0 ** (-u))


def th_of(u):
    return math.atan(2.0 ** (-u)) / TAU


def gt():
    out = []
    for i in range(256):
        u0, u1 = i / 16, (i + 1) / 16
        g0, g1 = round(g_of(u0) * 4096), round(g_of(u1) * 4096)
        t0, t1 = min(8191, round(th_of(u0) * 65536)), min(8191, round(th_of(u1) * 65536))
        out.append((g0, g0 - g1, t0, t0 - t1))
    return out


def sin128():
    """quarter sine, 128 entries: value round(2047 sin) (11 bits) << 5 | step to the next entry (5 bits)"""
    out = []
    for i in range(128):
        v0 = round(math.sin(i / 512 * TAU) * 2047)
        v1 = round(math.sin((i + 1) / 512 * TAU) * 2047)
        out.append((v0, v1 - v0))
    return out


def exz128():
    return [round(2 ** (i / 128) * 32768) - 32768 for i in range(128)]   # 0 .. 32512


# ------------------------------------------------------------------------------------------------ layouts
# Positions are in z units (half the screen height = 1).  Every term: z = Sa(spread) * B + Sb(spread) * A * e^(i theta)
# with theta = phi + w * T (T = field counter, w in 2^-16 turns per field), Sa / Sb affine in spread (0..1):
#   S = a + b * spread.  Blaschke poles take Sb = 1 / s' (s' = 0.25 + 0.75 spread) from the per-field reciprocal.
# Words per term (signed 16 unless noted):
#   0 aBx  1 bBx  2 aBy  3 bBy   (Q12: base = (a + b sp) in z units)
#   4 aA   5 bA                  (Q12: orbit amplitude; flag in word 7 selects A * recip instead of a + b sp)
#   6 w    (orbit rate, 2^-16 turn per field, signed)
#   7 phi  (orbit phase, 2^-16 turn) ... phi's low bit = the reciprocal flag (Blaschke poles)
TERMS_PER_MODE = 10
MODE_NAMES = ["Roots", "Dipoles", "Mobius", "Lattice", "Flower", "Blaschke", "Swarm", "Galaxy"]
FIELD_RATE = 60.0          # fields per second for the rate design (the machine is per field)
T_PER_S = 0.15             # proto time units per second (orbit speeds)


def _rate(rad_per_t):
    """proto angular rate (rad per proto time unit) -> 2^-16 turns per field"""
    return round(rad_per_t * T_PER_S / FIELD_RATE / TAU * 65536)


def _ph(rad):
    return round(rad / TAU * 65536) & 0xFFFF


def _ihash(a, b, seed):
    m = 0xFFFFFFFF
    h = (a * 0x9E3779B1 + b * 0x85EBCA77 + ((seed * 0xC2B2AE3D) & m)) & m
    h ^= h >> 15
    h = (h * 0x2C1B3C6D) & m
    h ^= h >> 12
    h = (h * 0x297A2D39) & m
    h ^= h >> 15
    return (h >> 8) / (1 << 24)


def mode_terms(mode):
    """List of 10 terms: dict(valid, pole, aB=(x, y), bB=(x, y), aA, bA, w, phi, recip)."""
    E = lambda: dict(valid=0, pole=0, aB=(0.0, 0.0), bB=(0.0, 0.0), aA=0.0, bA=0.0, w=0, phi=0, recip=0)
    T = [E() for _ in range(10)]

    def set_t(k, pole, aB=(0, 0), bB=(0, 0), aA=0.0, bA=0.0, w=0.0, phi=0.0, recip=0):
        T[k] = dict(valid=1, pole=pole, aB=aB, bB=bB, aA=aA, bA=bA, w=_rate(w), phi=_ph(phi), recip=recip)

    # sp = 0.03 + 0.97 spread  ->  X * sp = 0.03 X + 0.97 X spread
    if mode == 0:      # Roots: six zeros, two poles
        base = [(-1.25, 0.42), (-0.35, 0.70), (0.80, 0.55), (1.40, -0.18), (0.30, -0.62), (-0.95, -0.52)]
        for k, (x, y) in enumerate(base):
            set_t(k, 0, aB=(0.03 * x, 0.03 * y), bB=(0.97 * x, 0.97 * y), aA=0.06 * 0.03, bA=0.06 * 0.97,
                  w=1.7, phi=k)
        set_t(6, 1, aB=(0.03 * 0.10, 0.03 * 0.22), bB=(0.97 * 0.10, 0.97 * 0.22), aA=0.04, w=0.4, phi=0.0)
        set_t(7, 1, aB=(0.03 * -0.20, 0.03 * -0.12), bB=(0.97 * -0.20, 0.97 * -0.12), aA=0.04, w=-0.3, phi=0.0)
    elif mode == 1:    # Dipoles: four zero-pole pairs + two zeros
        cs = [(-1.15, 0.45), (1.10, 0.50), (-0.85, -0.55), (1.20, -0.45)]
        for k, (cx, cy) in enumerate(cs):
            a = 0.35 + 0.65 * 0.03
            b = 0.65 * 0.97
            set_t(k, 0, aB=(a * cx, a * cy), bB=(b * cx, b * cy), aA=0.24, w=0.6, phi=1.1 * k + 0.6)
            set_t(6 + k, 1, aB=(a * cx, a * cy), bB=(b * cx, b * cy), aA=0.24, w=0.6, phi=1.1 * k + 0.6 + math.pi)
        set_t(4, 0, aA=0.25 * 0.03, bA=0.25 * 0.97, w=1.0, phi=0.5)
        set_t(5, 0, aA=0.25 * 0.03, bA=0.25 * 0.97, w=1.0, phi=3.6)
    elif mode == 2:    # Mobius: one zero, one pole (small orbits)
        set_t(0, 0, aB=(-0.75 * 0.03, 0.12), bB=(-0.75 * 0.97, 0.0), aA=0.05, w=0.5, phi=0.0)
        set_t(6, 1, aB=(0.75 * 0.03, -0.12), bB=(0.75 * 0.97, 0.0), aA=0.05, w=-0.37, phi=1.0)
    elif mode == 3:    # Lattice: six zeros on a grid, four poles between
        a, b = (0.3 + 0.7 * 0.03) * 1.05, 0.7 * 0.97 * 1.05
        for k, (x, y) in enumerate([(-1.25, 0.55), (0.0, 0.55), (1.25, 0.55), (-1.25, -0.55), (0.0, -0.55), (1.25, -0.55)]):
            set_t(k, 0, aB=(a * x, a * y), bB=(b * x, b * y), aA=0.04, w=1.0, phi=k)
        for k, x in enumerate([-1.875, -0.625, 0.625, 1.875]):
            set_t(6 + k, 1, aB=(a * x, 0.0), bB=(b * x, 0.0), aA=0.04, w=-1.0, phi=k)
    elif mode == 4:    # Flower: six zeros on a ring round a triple pole
        for k in range(6):
            set_t(k, 0, aA=0.95 * 0.03, bA=0.95 * 0.97, w=0.25, phi=TAU * k / 6)
        for k in range(3):
            set_t(6 + k, 1)
    elif mode == 5:    # Blaschke: zeros inside the circle, poles at their mirror images
        A = [(0.55, 0.4, 0.2), (0.70, 2.2, -0.15), (0.35, 3.9, 0.1), (0.62, 5.0, 0.0)]
        R0 = 0.95
        set_t(0, 0, aA=0.05, w=1.0, phi=0.0)
        for k, (r, ph, w) in enumerate(A):
            set_t(1 + k, 0, aA=r * R0 * 0.25, bA=r * R0 * 0.75, w=w, phi=ph)
            set_t(6 + k, 1, aA=R0 / r, w=w, phi=ph, recip=1)
    elif mode == 6:    # Swarm: hashed scatter, each on its own orbit
        for k in range(6):
            h1, h2 = _ihash(k, 3, 5), _ihash(k, 9, 5)
            x, y = 3.2 * (h1 - 0.5), 1.8 * (h2 - 0.5)
            set_t(k, 0, aB=(0.03 * x, 0.03 * y), bB=(0.97 * x, 0.97 * y), aA=0.08, w=0.7, phi=k)
        for k in range(4):
            h3, h4 = _ihash(k, 17, 5), _ihash(k, 29, 5)
            x, y = 3.2 * (h3 - 0.5), 1.8 * (h4 - 0.5)
            set_t(6 + k, 1, aB=(0.03 * x, 0.03 * y), bB=(0.97 * x, 0.97 * y), aA=0.08, w=-0.9, phi=k)
    elif mode == 7:    # Galaxy: zeros along one log-spiral arm, poles along the other
        a, b = 0.3 + 0.7 * 0.03, 0.7 * 0.97
        pk = [0, 2, 3, 5]
        for k in range(6):
            r = 0.22 * math.exp(0.36 * k) * 1.25
            set_t(k, 0, aA=r * a, bA=r * b, w=0.3, phi=0.85 * k)
        for j, k in enumerate(pk):
            r = 0.22 * math.exp(0.36 * k) * 1.25 * 0.9
            set_t(6 + j, 1, aA=r * a, bA=r * b, w=0.3, phi=0.85 * k + math.pi)
    return T


def q12(x):
    v = round(x * 4096)
    assert -32768 <= v <= 32767, x
    return v & 0xFFFF


SLOT_ORDER = [6, 7, 8, 9, 0, 1, 2, 3, 4, 5]      # engine slots 0..3 = the poles, 4..9 = the zeros


def term_words(m):
    """8 words per slot: aBx bBx -aBy -bBy aA bA w phi|recip (y negated: the engine works out -y directly)"""
    T = mode_terms(m)
    words = []
    for k in SLOT_ORDER:
        t = T[k]
        ph = (t["phi"] & 0xFFFE) | t["recip"]
        words += [q12(t["aB"][0]), q12(t["bB"][0]), q12(-t["aB"][1]), q12(-t["bB"][1]),
                  q12(t["aA"]), q12(t["bA"]), t["w"] & 0xFFFF, ph]
    return words


TWIST_K = 22078            # twist gain: gv = TWIST_K * |K4 offset| / 256


def fe_rom():
    """1024 words: terms at Mode * 80 + term * 8 + word, sine at 640 + i, 2^(i/128) at 768 + i, TWIST_K at 896."""
    w = [0] * 1024
    for m in range(8):
        w[m * 80:m * 80 + 80] = term_words(m)
    for i, (v, d) in enumerate(sin128()):
        w[640 + i] = (v << 5) | d
    for i, e in enumerate(exz128()):
        w[768 + i] = e
    w[896] = TWIST_K
    return w


def valid_masks():
    out = []
    for m in range(8):
        T = mode_terms(m)
        for slot, k in enumerate(SLOT_ORDER):
            assert T[k]["pole"] == (1 if slot < 4 else 0) or not T[k]["valid"], (m, k)
        out.append(sum(T[k]["valid"] << slot for slot, k in enumerate(SLOT_ORDER)))
    return out


# ------------------------------------------------------------------------------------------------ palettes
DUSK = [(0.13, 0.12, 0.36), (0.30, 0.15, 0.48), (0.52, 0.16, 0.50), (0.74, 0.22, 0.44), (0.88, 0.40, 0.34),
        (0.94, 0.60, 0.30), (0.95, 0.78, 0.44), (0.92, 0.90, 0.72), (0.58, 0.82, 0.70), (0.18, 0.62, 0.64),
        (0.10, 0.42, 0.62), (0.08, 0.24, 0.48)]
ENAMEL = [(0.10, 0.16, 0.34), (0.06, 0.46, 0.50), (0.90, 0.84, 0.70), (0.88, 0.42, 0.32),
          (0.42, 0.16, 0.36), (0.88, 0.66, 0.26)] * 2
PAPER = (0.86, 0.84, 0.78)
INKC = (0.08, 0.08, 0.12)
SLATE = (0.10, 0.14, 0.30)
CHALK = (0.90, 0.84, 0.66)
MEAN = (0.16, 0.15, 0.20)
LUMA_CAP = 0.80
LSCALE = 16 / 13           # the output conditioning scales luma by 13/16


def ycc(rgb):
    r, g, b = rgb
    y = 0.299 * r + 0.587 * g + 0.114 * b
    return y, (b - y) / 1.772, (r - y) / 1.402


def cap(rgb):
    y = ycc(rgb)[0]
    k = min(1.0, LUMA_CAP / max(y, 1e-6))
    return tuple(c * k for c in rgb)


def offs(rgb):
    """rgb 0..1 -> (dY, dU, dV) offsets in the HARDWARE convention (U = Cr, V = Cb), luma pre-scaled 16/13."""
    y, cb, cr = ycc(cap(rgb))
    return (round(y * 876 * LSCALE), round(cr * 896), round(cb * 896))


KEYC = (0.05, 0.05, 0.08)


def absc(rgb):
    """rgb -> absolute (Y, U, V) codes: Y = 64 + offset (luma pre-scaled 16/13), U/V = 512 + offset"""
    y, u, v = offs(rgb)
    return (64 + y, 512 + u, 512 + v)


def k0_rom():
    """(Ink, Enamel) -> base colour: Colour = the keyline colour; Ink = the ink (Dusk: black ink, Enamel: chalk)"""
    return [absc(KEYC), absc(KEYC), absc(INKC), absc(CHALK)]


def tone_colour(par, fu3):
    t = 0.70 if par else 1.0
    return t * (0.55 + 0.45 * fu3 / 7)


def pal_rom():
    """512 entries (dY, dU, dV) = tile colour - base colour; address enam(8) s4(7..4) b(3) fu3(2..0)."""
    k0 = k0_rom()
    out = []
    for idx in range(512):
        enam, s4, b, fu3 = (idx >> 8) & 1, (idx >> 4) & 15, (idx >> 3) & 1, idx & 7
        if s4 < 12:
            pal = ENAMEL if enam else DUSK
            t = tone_colour(b, fu3)
            col = absc(tuple(c * t for c in pal[s4]))
            base = k0[enam]
        else:
            lev = s4 - 12
            paper = SLATE if enam else PAPER
            t = (0.62 + 0.38 * fu3 / 7) if b else 1.0
            t *= (1.0 + 0.45 * lev) if enam else (1.0 - 0.13 * lev)
            col = absc(tuple(c * t for c in paper))
            base = k0[2 + enam]
        out.append(tuple(c - k for c, k in zip(col, base)))
    return out


def tw_rom():
    """|K4 offset| >> 5 -> 4 log2(1 + twist^2), the sector-line slope's twist term in 1/8 octaves"""
    return [round(4 * math.log2(1 + (1.5 * (32 * i + 16) / 503) ** 2)) for i in range(16)]


def dt_rom():
    """keyline distance from its 1/8-octave log: D = round(2^(i/8)) in 1/16 px, i = 0..47"""
    return [min(63, round(2 ** (i / 8))) for i in range(48)]


C_U0 = 176          # lq_u = C_U0 - (e3 >> 5) - (L_D >> 11)
C_V0 = 157          # lq_v = C_V0 - TW - (L_D >> 11)


# ------------------------------------------------------------------------------------------------ VHDL writer
def slv(v, w):
    return '"' + format(v & ((1 << w) - 1), f"0{w}b") + '"'


def write_pkg(path):
    L = []
    a = L.append
    a("-- Copyright (C) 2026 czartroniks")
    a("-- SPDX-License-Identifier: GPL-3.0-only")
    a("-- GENERATED by argand.py: do not edit.")
    a("library ieee;\nuse ieee.std_logic_1164.all;\nuse ieee.numeric_std.all;\n")
    a("package argand_pkg is")

    def rom(name, n, w, vals):
        a(f"    type t_{name.lower()} is array (0 to {n - 1}) of std_logic_vector({w - 1} downto 0);")
        a(f"    constant {name} : t_{name.lower()} := (")
        a(",\n".join("        " + slv(v, w) for v in vals) + ");")

    rom("C_LOG2T", 256, 12, log2t())
    rom("C_LS", 16, 5, ls16())
    rom("C_GT", 256, 41, [(g << 29) | (gs << 22) | (t << 8) | ts for g, gs, t, ts in gt()])
    rom("C_FE", 1024, 16, fe_rom())
    rom("C_PALT", 512, 32, [((y & 2047) << 20) | ((u & 1023) << 10) | (v & 1023) for y, u, v in pal_rom()])
    rom("C_K0", 4, 30, [(y << 20) | (u << 10) | v for y, u, v in k0_rom()])
    rom("C_VMASK", 8, 10, valid_masks())
    rom("C_TW", 16, 3, tw_rom())
    rom("C_DT", 48, 6, dt_rom())
    a(f"    constant C_U0 : integer := {C_U0};")
    a(f"    constant C_V0 : integer := {C_V0};")
    a("end package argand_pkg;")
    open(path, "w").write("\n".join(L) + "\n")


if __name__ == "__main__":
    for v in log2t():
        assert 0 <= v < 4096
    for v in ls16():
        assert 0 <= v < 32
    for g, gs, t, ts in gt():
        assert 0 <= gs < 128 and 0 <= ts < 256 and g < 4096 and t < 8192, (g, gs, t, ts)
    for v, d in sin128():
        assert 0 <= d < 32 and v < 2048
    assert all(0 <= e < 32768 for e in exz128())
    for y, u, v in pal_rom():
        assert -1024 <= y < 1024 and -512 <= u < 512 and -512 <= v < 512, (y, u, v)
    for m in range(8):
        for k in range(10):
            pass
    write_pkg(os.path.join(HERE, "argand_pkg.vhd"))
