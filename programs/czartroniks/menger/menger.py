#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
MENGER v0.1.0 (Straightedge) - build hook.  Writes menger_pkg.vhd next to this file (pure python: the builder runs it
with the system python3).  The integer model (.straightedge_work/rb_menger/imodel.py) imports the same tables.

The carpet: the plane tiled by a top cell of C0 virtual px (C0 = C0min * 3^Q, Q the zoom phase in [0, 1)); each cell is
split 3 x 3 and the subcells a rule's mask removes are holes.  The zoom point F is a tile corner (digits (0, 0)
repeated) or the tile's centre (Cross: digits (1, 1) repeated), so the carpet around F is exactly
self-similar at x 3.  The wrap from Q -> 1 to Q = 0 swaps the x 3 tiling for the x 1 tiling; the two differ only in
the removed level-0 subcells of the x 3 tiling, so C0min is the smallest cell size whose x 3 tiling keeps every
level-0 subcell the screen (F +- 1472 x +- 796 virtual px: centre +- the X / Y pan) can reach.
(Base 5, the spec's S8, was cut for fit; S8 is Nest.)

Package contents:
  C_MG_EXP     256 x 16  round(32768 * 2^(i/256))                (zoom, Drift speed)
  C_MG_CB      16 x 18   C0min * 16 * 2 / xs  (Q4 x-pixel units), index rule(2) & (xs mod 4)(2)
  C_MG_MASK     4 x 9    keep masks (bit 3 dy + dx), index rule
  C_MG_FT       4 x 1    the zoom point: 0 = tile corner, 1 = tile centre
  C_MG_CURVE   32 x 4    camera: ink & held 4-bit luma -> opening step (Grey white windows, Ink black windows)
  C_MG_KS      32 x 10   depth greys: slope per level of age, by (Dc - 1024) >> 7 (Dc <= 4: index <= 23)
"""
import os

HERE = os.path.dirname(os.path.abspath(__file__))
RULES = ["carpet", "vicsek", "cross", "dust"]           # (the spec's Checker was cut for fit)
RX, RY = 960 + 512, 540 + 256          # the screen about F (virtual px), with the full X / Y pan
MARGIN = 8


def _m(b, holes=None, keep=None):
    if keep is not None:
        return [[1 if keep(x, y) else 0 for x in range(b)] for y in range(b)]
    m = [[1] * b for _ in range(b)]
    for (x, y) in holes:
        m[y][x] = 0
    return m


MASK3 = {
    "carpet":  _m(3, [(1, 1)]),                                         # remove the centre
    "vicsek":  _m(3, keep=lambda x, y: (x + y) % 2 == 0),               # keep the centre and the corners
    "cross":   _m(3, keep=lambda x, y: x == 1 or y == 1),               # keep the centre and the edges
    "dust":    _m(3, keep=lambda x, y: x != 1 and y != 1),              # keep the corners (Cantor dust)
}
FT = {"carpet": 0, "vicsek": 0, "cross": 1, "dust": 0}  # 0 = tile corner, 1 = tile centre (the plus's centre)
CURVE = [0, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 15]       # Grey: white windows grow with the luma
CURVEI = [0, 8, 15, 15, 14, 12, 10, 8, 6, 4, 2, 0, 0, 0, 0, 0]      # Ink: black windows grow with the dark


def masks(b5=0):
    return MASK3


def c0min(b, m, ft):
    """smallest C (virtual px) whose x b tiling keeps every level-0 subcell within F +- RX x RY"""
    for C in range(200, 20000):
        bC = b * C
        x0 = (ft * bC) / 2.0                         # F inside the x b tile
        y0 = x0
        cols = set()
        if 2 * RX >= bC:
            cols = set(range(b))
        else:
            lo, hi = x0 - RX, x0 + RX
            k = int(lo // C)
            while k * C <= hi:
                cols.add(k % b); k += 1
        rows = set()
        if 2 * RY >= bC:
            rows = set(range(b))
        else:
            k = int((y0 - RY) // C)
            while k * C <= y0 + RY:
                rows.add(k % b); k += 1
        if all(m[r][c] for r in rows for c in cols):
            return C + MARGIN
    raise ValueError("no C0min")


def c0min_table():
    t = {}
    for r, name in enumerate(RULES):
        m = MASK3[name]
        ft = FT[name]
        assert (m[1][1] if ft else m[0][0]) == 1, name   # the zoom point is a carpet point at every level
        t[r] = c0min(3, m, ft)
    return t


def cb_rom():
    t = c0min_table()
    out = []
    for i in range(16):
        r, xsi = (i >> 2) & 3, i & 3
        xsv = {0: 4, 1: 2, 2: 2, 3: 3}[xsi]          # index = xs mod 4: 0 = SD (xs 4), 2 = 1080 (xs 2), 3 = 720p (xs 3)
        out.append(int(round(t[r] * 16 * 2 / xsv)))
    return out


def mask_rom():
    out = []
    for i in range(4):
        m = MASK3[RULES[i]]
        v = 0
        for y in range(3):
            for x in range(3):
                if m[y][x]:
                    v |= 1 << (3 * y + x)
        out.append(v)
    return out


def ft_rom():
    return [FT[RULES[i]] for i in range(4)]


def ks_rom():
    """depth-grey slope per level of age, by Dc = 1 + i / 8 levels: 836 / Dc (the oldest drawn level is white)"""
    return [int(round(836 / (1 + i / 8.0))) for i in range(40)]


def exp2_rom():
    return [int(round(32768 * 2 ** (i / 256.0))) for i in range(256)]


def vhd_table(name, typ, depth, width, vals):
    lines = ["    type %s is array (0 to %d) of %s(%d downto 0);" % ("t_" + name.lower(), depth - 1, typ, width - 1),
             "    constant %s : %s := (" % (name, "t_" + name.lower())]
    if width % 4 == 0:
        items = ['x"%0*X"' % (width // 4, v & ((1 << width) - 1)) for v in vals]
    else:
        items = ['"' + format(v & ((1 << width) - 1), "0%db" % width) + '"' for v in vals]
    for i in range(0, len(items), 8):
        lines.append("        " + ", ".join(items[i:i + 8]) + ("," if i + 8 < len(items) else ""))
    lines.append("    );")
    return "\n".join(lines)


def main():
    parts = ["-- Generated by menger.py -- DO NOT EDIT.",
             "library ieee;", "use ieee.std_logic_1164.all;", "use ieee.numeric_std.all;", "",
             "package menger_pkg is",
             vhd_table("C_MG_EXP", "unsigned", 256, 16, exp2_rom()),
             vhd_table("C_MG_CB", "unsigned", 16, 18, cb_rom()),
             vhd_table("C_MG_MASK", "unsigned", 4, 9, mask_rom()),
             vhd_table("C_MG_CURVE", "unsigned", 32, 4, CURVE + CURVEI),
             vhd_table("C_MG_FT", "unsigned", 4, 1, ft_rom()),
             vhd_table("C_MG_KS", "unsigned", 32, 10, ks_rom()[:32]),
             "end package menger_pkg;", ""]
    with open(os.path.join(HERE, "menger_pkg.vhd"), "w") as f:
        f.write("\n".join(parts))


if __name__ == "__main__":
    main()
