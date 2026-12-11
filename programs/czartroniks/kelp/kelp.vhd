-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Kelp v0.1.0 -- a wall of swaying vertical ribbons that snake around the picture.
--
-- The wall: coloured ribbons, each a stripe of the phase P(x, y) = k (x - centre) (1 + b sin th2(y))
-- + k A sin th1(y); the sway (th1) and the fan (th2) travel up or down the screen.  Each ribbon keeps
-- one colour of a hue wheel along its whole length.
--
-- The picture: the input (or the Osc) is averaged into a coarse frame store, 64 x 64 cells over the
-- 1920 x 1080 virtual canvas, read back with bilinear interpolation, so every pixel has a smooth
-- low-resolution picture value L and a smooth push D, one field old.  The push moves the wall
-- sideways, in virtual pixels, before the phase is taken:
--   Bend   D = L / 2 + L S(y)     the brighter the picture, the further the ribbons are pushed
--   Part   D = dL/dx + L S(y)     ribbons are pushed away from bright shapes on both sides
--          S(y) = the line's sway of a unit lean: bright parts of the picture swing further
--   width  half-width = Width + 2 L - Camera    hairlines in the dark, fat ribbons in the light
-- Because the store is smooth, a ribbon stays one unbroken curve whatever the picture does.  A second
-- store, 32 x 32 cells of U8 V8, holds the picture's colour for the Image colour mode.
--
--   K1  Waves     ribbons across the canvas: 7.5 .. 120 (30 at the centre)
--   K2  Length    sway wavelength: 2048 .. 128 lines (512 at the centre); the swing keeps its lean
--   K3  Hue       turns the ribbons' hue wheel
--   K4  Speed     bipolar (+-8 deadband at 512): the sway travels up (right) or down (left)
--   K5  Width     ribbon width (in the picture's mid-greys once Camera is up)
--   K6  Camera    how far the picture (or the Osc) pushes, fattens and swings the ribbons; 0 = a plain wall
--   S7  Flow      Bend / Part
--   S8  Color     Palette (each ribbon its own hue) / Image (the picture's colour, brightness 28 + 3 L)
--   S9  Ribbon    Flat / Round (dark edges, bright middle)
--   S10 Fat       Bright / Dark: which picture tone fattens and pushes the ribbons (the picture inverted)
--   S11 Source    Video / Osc
--   P12 SNAKE     the sway's lean and the fan: 0 = straight ribbons (only the picture moves them)
--
-- Engine (the shell is Hawser's): a vblank-zone sequencer (shared glide), a per-line engine kicked at
-- each line start computing the NEXT line (two interpolated sines, the line's step and start phase,
-- the store rows and bilinear weights, the writer's push gain), one serial multiplier for both, a
-- 21-stage pixel path with NO multiplier, output conditioning (chroma through [1 2 2 2 2 2 2 2 1]/16
-- with its 8-back tap in a block-RAM ring and the per-line resync, luma [1 2 1]/4, luma 13/16) and
-- the blanking gate.  Generated avid; one latency (24) in every mode; nothing of the live picture
-- reaches the output except through the stores.
--
-- No pixel-rate multiplier: the writer scales the push before it is stored.  The stored D is the
-- push in virtual px x m9 / 256 (m9 = the ribbon frequency's mantissa), computed per cell by three
-- radix-4 serial products, so the pixel path only shifts it by the frequency's octave.  Camera, the
-- line's sway and Waves therefore reach the push one field late.
--
-- Stores: each grid is four sub-banks by (row parity, column parity), so the four bilinear taps are
-- one registered read per sub-bank.  A cell is written half a cell or more after the display last
-- read it on that line (fine cell c when cell c + 1 completes, colour cell C one colour cell later),
-- so a read never meets a write: no_rw_check.  Rows are written once per field, on the line where
-- the row's middle is crossed; a per-column one-pole filter down the lines (one more RAM) averages
-- the rows above it.  The read clamps to the rows / columns actually written last field.  The colour
-- store is bilinear across only: down the rows an 8-pixel ordered dither picks the upper or lower
-- row, and the output's chroma box (two 8-sums) averages that out exactly.
--
-- Stage map (stage 1 = the beam's column coordinate for the pixel):
--   2 clamp, 3 addresses, 4 store, 5 taps, 6-8 across, 9-11 down (D 10.2, L 6.2), 12 octave shift,
--   13 phase (its DDA lives at 12), 14 triangle, 15 edge distance + palette address, 16 ROM,
--   17 shade, 18 colours (the colour store runs 11-17, its column DDA at 10), 19 select,
--   20 shade x colour, 21 neutral gate, 22-23 conditioning, 24 luma scale, 25 output.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.kelp_pkg.all;
use work.all;

architecture kelp of program_top is
    constant C_LAT : integer := 24;   -- = processing_delay_clks
    constant C_PC  : unsigned(27 downto 0) := x"8080000";   -- phase at the screen centre: 128.5 periods

    function f_vstep_y(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(1138, 12);
            when 4          => return to_unsigned(576, 12);
            when 8          => return to_unsigned(960, 12);
            when 12         => return to_unsigned(480, 12);
            when 5 | 6 | 14 => return to_unsigned(384, 12);
            when 1 | 2 | 10 => return to_unsigned(512, 12);
            when others     => return to_unsigned(256, 12);
        end case;
    end function;
    -- x step in half virtual px per pixel: 1080 = 2, 720p = 3, SD = 4 (SD = the centre 1440 virtual px)
    function f_vstep_x(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0 | 4 | 8 | 12 => return to_unsigned(4, 3);
            when 5 | 6 | 14     => return to_unsigned(3, 3);
            when others         => return to_unsigned(2, 3);
        end case;
    end function;
    -- store rows per field line, Q16 (a row is 16.875 virtual lines)
    function f_dv(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(17264, 15);
            when 4          => return to_unsigned(8738, 15);
            when 8          => return to_unsigned(14564, 15);
            when 12         => return to_unsigned(7282, 15);
            when 5 | 6 | 14 => return to_unsigned(5825, 15);
            when 1 | 2 | 10 => return to_unsigned(7767, 15);
            when others     => return to_unsigned(3884, 15);
        end case;
    end function;
    function f_tri7(v : unsigned(7 downto 0)) return unsigned is
    begin
        if v(7) = '1' then return not v(6 downto 0); else return v(6 downto 0); end if;
    end function;
    -- quarter-sine address and fraction of a Q20 angle (mirrored in the 2nd and 4th quadrants)
    function f_qidx(th : unsigned(19 downto 0)) return unsigned is
    begin
        if th(18) = '1' then return not th(17 downto 10); else return th(17 downto 10); end if;
    end function;
    function f_qfr(th : unsigned(19 downto 0)) return unsigned is
    begin
        if th(18) = '1' then return not th(9 downto 2); else return th(9 downto 2); end if;
    end function;
    -- signed d times a 4-bit weight: gated partials, balanced adds (d'length + 4 bits)
    function f_mul4(d : signed; w : unsigned(3 downto 0)) return signed is
        variable x, a, b, c, e : signed(d'length + 3 downto 0);
    begin
        x := resize(d, d'length + 4);
        a := (others => '0'); b := (others => '0'); c := (others => '0'); e := (others => '0');
        if w(0) = '1' then a := x; end if;
        if w(1) = '1' then b := shift_left(x, 1); end if;
        if w(2) = '1' then c := shift_left(x, 2); end if;
        if w(3) = '1' then e := shift_left(x, 3); end if;
        return (a + b) + (c + e);
    end function;

    -- signed d times a 3-bit weight (d'length + 3 bits)
    function f_mul3(d : signed; w : unsigned(2 downto 0)) return signed is
        variable x, a, b, c : signed(d'length + 2 downto 0);
    begin
        x := resize(d, d'length + 3);
        a := (others => '0'); b := (others => '0'); c := (others => '0');
        if w(0) = '1' then a := x; end if;
        if w(1) = '1' then b := shift_left(x, 1); end if;
        if w(2) = '1' then c := shift_left(x, 2); end if;
        return (a + b) + c;
    end function;

    attribute no_rw_check : boolean;

    -- fine store: 64 x 64 cells of D10 (signed push, virtual px x m9 / 256) & L6, four sub-banks <row parity><col parity>
    type t_fs is array (0 to 1023) of std_logic_vector(15 downto 0);
    signal fs00, fs01, fs10, fs11 : t_fs := (others => x"0000");
    attribute no_rw_check of fs00 : signal is true;
    attribute no_rw_check of fs01 : signal is true;
    attribute no_rw_check of fs10 : signal is true;
    attribute no_rw_check of fs11 : signal is true;
    signal fa00, fa01, fa10, fa11 : unsigned(9 downto 0);
    signal fq00, fq01, fq10, fq11 : std_logic_vector(15 downto 0) := x"0000";
    signal fw_a  : unsigned(9 downto 0) := (others => '0');
    signal fw_d  : std_logic_vector(15 downto 0) := x"0000";
    signal fw_we, fw_rp, fw_cp : std_logic := '0';

    -- colour store: 32 x 32 cells of U8 V8 (signed, (C10 - 512) / 4), four sub-banks; the column filter; the chroma ring
    type t_m16 is array (0 to 255) of std_logic_vector(15 downto 0);
    signal cs00, cs01, cs10, cs11 : t_m16 := (others => x"0000");
    attribute no_rw_check of cs00 : signal is true;
    attribute no_rw_check of cs01 : signal is true;
    attribute no_rw_check of cs10 : signal is true;
    attribute no_rw_check of cs11 : signal is true;
    signal ca00, ca01, ca10, ca11 : unsigned(7 downto 0);
    signal cq00, cq01, cq10, cq11 : std_logic_vector(15 downto 0) := x"0000";
    signal cw_a  : unsigned(7 downto 0) := (others => '0');
    signal cw_d  : std_logic_vector(15 downto 0) := x"0000";
    signal cw_we, cw_rp, cw_cp : std_logic := '0';

    signal vram  : t_m16 := (others => x"0000");
    attribute no_rw_check of vram : signal is true;
    signal vr_a  : unsigned(7 downto 0) := (others => '0');
    signal vr_d, vr_q : std_logic_vector(15 downto 0) := x"0000";
    signal vr_we : std_logic := '0';

    signal ring  : t_m16 := (others => x"8080");
    attribute no_rw_check of ring : signal is true;
    signal rg_wa, rg_ra, sy_ra : unsigned(7 downto 0) := (others => '0');
    signal rg_q  : std_logic_vector(15 downto 0) := x"8080";
    type t_r4 is array (0 to 255) of std_logic_vector(3 downto 0);
    signal syr : t_r4 := (others => "1111");
    attribute no_rw_check of syr : signal is true;
    signal syr_q, syr_c : std_logic_vector(3 downto 0) := "1111";

    -- ROMs
    signal r_sn_a  : unsigned(7 downto 0) := (others => '0');
    signal r_sn_q  : std_logic_vector(15 downto 0) := (others => '0');
    signal r_pal_a : unsigned(7 downto 0) := (others => '0');
    signal r_pal_q : std_logic_vector(15 downto 0) := (others => '0');

    -- oscillator source (Source = Osc): 2-D triangle lattice, 640 x 540 virtual px, drifting
    signal s_ox  : unsigned(15 downto 0) := (others => '0');
    signal s_oy  : unsigned(15 downto 0) := (others => '0');
    signal s_ot  : unsigned(7 downto 0) := (others => '0');
    signal s_oxs : unsigned(8 downto 0) := to_unsigned(102, 9);
    signal s_oys : unsigned(9 downto 0) := to_unsigned(121, 10);
    signal s_osum : unsigned(7 downto 0) := (others => '0');
    signal s_otx, s_oty : unsigned(6 downto 0) := (others => '0');

    -- timing / zone / width
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_ys   : unsigned(11 downto 0) := to_unsigned(256, 12);
    signal s_xsr  : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_xs   : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_dvr  : unsigned(14 downto 0) := to_unsigned(3884, 15);
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_zc   : unsigned(10 downto 0) := (others => '0');
    signal s_avq  : std_logic := '0';
    signal s_hcnt, s_wmax : unsigned(11 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := to_unsigned(1920, 12);
    signal s_dx   : unsigned(2 downto 0) := (others => '0');

    -- knobs: glided (Q3), switches
    signal s_g1 : unsigned(12 downto 0) := to_unsigned(512 * 8, 13);
    signal s_g2 : unsigned(12 downto 0) := to_unsigned(512 * 8, 13);
    signal s_g4 : unsigned(12 downto 0) := to_unsigned(700 * 8, 13);
    signal s_gp : unsigned(12 downto 0) := to_unsigned(400 * 8, 13);
    signal s_gm : unsigned(12 downto 0) := (others => '0');
    signal s_gd : signed(14 downto 0) := (others => '0');
    signal s_gr : unsigned(9 downto 0) := (others => '0');
    signal s_part, s_img, s_round, s_inv, s_src : std_logic := '0';
    signal z_gp  : std_logic_vector(1 downto 0) := "00";
    signal z_gc  : unsigned(2 downto 0) := (others => '0');
    signal z_grun : std_logic := '0';

    -- the one serial multiplier (field jobs in the vblank zone, line jobs after each line start)
    signal m_a    : unsigned(26 downto 0) := (others => '0');
    signal m_b    : unsigned(15 downto 0) := (others => '0');
    signal m_acc  : unsigned(42 downto 0) := (others => '0');
    signal m_cnt  : unsigned(4 downto 0) := (others => '0');
    signal z_fms, e_ms : unsigned(2 downto 0) := (others => '0');
    signal z_fld, e_ld : std_logic := '0';

    -- per-field values
    signal z_k1, z_k2, z_pp, z_k5 : unsigned(9 downto 0) := (others => '0');
    signal z_lam  : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal z_d    : unsigned(8 downto 0) := (others => '0');
    signal z_dn   : std_logic := '0';
    signal z_dsq  : unsigned(15 downto 0) := (others => '0');
    signal c_m9   : unsigned(8 downto 0) := to_unsigned(256, 9);    -- ribbons: k = m9 2^(4 + oct), Q20 periods per virtual px
    signal c_oct  : unsigned(1 downto 0) := "10";
    signal c_k    : unsigned(15 downto 0) := to_unsigned(16384, 16);
    signal c_m2   : unsigned(8 downto 0) := to_unsigned(256, 9);    -- sway: F = m2 2^(1 + oct2), Q20 cycles per virtual line
    signal c_oct2 : unsigned(1 downto 0) := "10";
    signal c_dth1 : unsigned(15 downto 0) := to_unsigned(2048, 16); -- Q20 cycles per field line
    signal c_Al   : unsigned(8 downto 0) := to_unsigned(81, 9);     -- swing of a unit lean, virtual px
    signal c_a0   : unsigned(9 downto 0) := (others => '0');        -- the slider's swing, virtual px
    signal c_ak   : unsigned(25 downto 0) := (others => '0');       -- the same in periods, Q20
    signal c_bk   : unsigned(18 downto 0) := (others => '0');       -- fan: slider x m9
    signal c_v1   : unsigned(15 downto 0) := (others => '0');       -- |speed|, Q20 cycles per field
    signal c_vn   : std_logic := '0';
    signal c_phi1 : unsigned(19 downto 0) := (others => '0');
    signal c_hue  : unsigned(7 downto 0) := (others => '0');
    signal c_hw0  : unsigned(8 downto 0) := to_unsigned(185, 9);
    signal c_g6   : unsigned(7 downto 0) := (others => '1');        -- Camera
    signal c_g63  : unsigned(9 downto 0) := to_unsigned(765, 10);   -- x 3
    signal c_gm   : unsigned(16 downto 0) := to_unsigned(65280, 17); -- Camera x m9
    signal c_gm3  : unsigned(18 downto 0) := to_unsigned(195840, 19);
    signal c_du   : unsigned(14 downto 0) := to_unsigned(8738, 15); -- store columns per pixel, Q18
    signal c_u0   : unsigned(24 downto 0) := (others => '0');
    signal c_cmin : unsigned(5 downto 0) := (others => '0');
    signal c_dv   : unsigned(14 downto 0) := to_unsigned(3884, 15);
    signal c_vk   : std_logic := '0';
    signal c_rmax, c_cmax : unsigned(5 downto 0) := (others => '0');
    signal c_crmax, c_ccmax : unsigned(4 downto 0) := (others => '0');

    -- generated avid
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc  : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt : unsigned(11 downto 0) := (others => '0');
    signal g_wm1 : unsigned(11 downto 0) := to_unsigned(1919, 12);
    signal g_start : std_logic := '0';

    -- source side: picture value and its line filters
    signal i_l   : unsigned(9 downto 0) := (others => '0');
    signal i_u, i_v : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal i_av, i_avq, i_ld : std_logic := '0';
    signal i_ey  : signed(10 downto 0) := (others => '0');
    signal i_eu, i_ev : signed(10 downto 0) := (others => '0');
    signal h_y   : unsigned(13 downto 0) := (others => '0');
    signal h_u, h_v : unsigned(14 downto 0) := to_unsigned(512 * 32, 15);

    -- store writer
    signal w_avq, w_ce, w_fp, w_fl, w_fc, w_hv : std_logic := '0';
    signal w_cur, w_cei, w_idx : unsigned(6 downto 0) := (others => '0');
    signal w_st  : unsigned(3 downto 0) := (others => '0');
    signal w_hy  : unsigned(9 downto 0) := (others => '0');
    signal w_tu, w_tv : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal w_old, w_new : unsigned(11 downto 0) := (others => '0');
    signal w_dl  : signed(12 downto 0) := (others => '0');
    signal w_s0, w_s1, w_s2 : unsigned(7 downto 0) := (others => '0');
    signal x_s, x_g : unsigned(7 downto 0) := (others => '0');       -- multiplier bits: the cell's L, |dL|
    signal x_gn  : std_logic := '0';
    signal x_a   : unsigned(8 downto 0) := (others => '0');          -- L x Camera
    signal x_b   : signed(20 downto 0) := (others => '0');           -- L x the line's push gain
    signal x_c   : unsigned(17 downto 0) := (others => '0');         -- |dL| x Camera x m9
    signal w_wv  : unsigned(5 downto 0) := (others => '0');
    signal w_dv  : signed(9 downto 0) := (others => '0');
    signal w_hd  : std_logic_vector(15 downto 0) := x"0000";
    signal w_hi  : unsigned(4 downto 0) := (others => '0');
    signal w_rlast, w_clast : unsigned(5 downto 0) := (others => '0');
    signal w_crlast, w_cclast : unsigned(4 downto 0) := (others => '0');

    -- line engine
    signal e_lc   : unsigned(7 downto 0) := (others => '1');
    signal e_zk, e_f0, e_vrb, e_vrl, e_vcb, e_vcl : std_logic := '0';
    signal e_v    : unsigned(22 downto 0) := (others => '0');
    signal e_th1 : unsigned(19 downto 0) := (others => '0');
    signal e_th2 : unsigned(19 downto 0);
    signal e_r0   : unsigned(5 downto 0) := (others => '0');
    signal e_cr0  : unsigned(4 downto 0) := (others => '0');
    signal e_fv, e_fvc : unsigned(3 downto 0) := (others => '0');
    signal e_t0, e_t1, e_u0, e_u1 : unsigned(15 downto 0) := (others => '0');
    signal e_df, e_df2 : unsigned(8 downto 0) := (others => '0');
    signal e_s1, e_s2 : unsigned(15 downto 0) := (others => '0');
    signal e_Sp, e_ta : unsigned(8 downto 0) := (others => '0');
    signal e_tn   : std_logic := '0';
    signal e_k3   : unsigned(19 downto 0) := (others => '0');
    signal e_dst  : unsigned(13 downto 0) := (others => '0');
    signal e_st   : unsigned(16 downto 0) := (others => '0');
    signal n_p0   : unsigned(27 downto 0) := (others => '0');
    signal n_st   : unsigned(18 downto 0) := (others => '0');
    signal n_Km   : signed(18 downto 0) := (others => '0');
    signal n_Km3  : signed(20 downto 0) := (others => '0');
    signal n_re, n_ro : unsigned(4 downto 0) := (others => '0');
    signal n_cre, n_cro : unsigned(3 downto 0) := (others => '0');
    signal n_fv, n_fvc : unsigned(3 downto 0) := (others => '0');
    signal n_rp, n_crp, n_wl, n_wlc : std_logic := '0';
    signal n_wrow : unsigned(5 downto 0) := (others => '0');
    signal n_wcrow : unsigned(4 downto 0) := (others => '0');

    -- beam and the line's values
    signal b_u, b_uc : unsigned(24 downto 0) := (others => '0');
    signal b_ph  : unsigned(27 downto 0) := (others => '0');
    signal l_p0  : unsigned(27 downto 0) := (others => '0');
    signal l_st  : unsigned(18 downto 0) := (others => '0');
    signal l_Km  : signed(18 downto 0) := (others => '0');
    signal l_Km3 : signed(20 downto 0) := (others => '0');
    signal l_re, l_ro : unsigned(4 downto 0) := (others => '0');
    signal l_cre, l_cro : unsigned(3 downto 0) := (others => '0');
    signal l_fv, l_fvc : unsigned(3 downto 0) := (others => '0');
    signal l_rp, l_crp, l_wl, l_wlc, l_first : std_logic := '0';
    signal l_wrow : unsigned(5 downto 0) := (others => '0');
    signal l_wcrow : unsigned(4 downto 0) := (others => '0');

    -- pixel path: fine store
    signal p2_c0  : unsigned(5 downto 0) := (others => '0');
    signal p2_fu, p3_fu, p4_fu, p5_fu, p6_fu : unsigned(3 downto 0) := (others => '0');
    signal a_ce, a_co : unsigned(4 downto 0) := (others => '0');
    signal p3_cp, p4_cp : std_logic := '0';
    signal p5_tl, p5_tr, p5_bl, p5_br : std_logic_vector(15 downto 0) := x"0000";
    signal p6_dDt, p6_dDb : signed(10 downto 0) := (others => '0');
    signal p6_dWt, p6_dWb : signed(6 downto 0) := (others => '0');
    signal p6_Dt, p6_Db, p7_Dt, p7_Db : signed(9 downto 0) := (others => '0');
    signal p6_Wt, p6_Wb, p7_Wt, p7_Wb : unsigned(5 downto 0) := (others => '0');
    signal p7_pDt, p7_pDb : signed(14 downto 0) := (others => '0');
    signal p7_pWt, p7_pWb : signed(9 downto 0) := (others => '0');
    signal p8_Dt, p8_Db, p9_Dt, p10_Dt : signed(14 downto 0) := (others => '0');
    signal p8_Wt, p8_Wb, p9_Wt, p10_Wt : signed(9 downto 0) := (others => '0');
    signal p9_dD  : signed(15 downto 0) := (others => '0');
    signal p9_dW  : signed(10 downto 0) := (others => '0');
    signal p10_pD : signed(19 downto 0) := (others => '0');
    signal p10_pW : signed(13 downto 0) := (others => '0');
    signal p11_D  : signed(11 downto 0) := (others => '0');
    signal p11_W  : unsigned(7 downto 0) := (others => '0');
    signal p12_off : signed(27 downto 0) := (others => '0');
    signal p12_hw : signed(10 downto 0) := (others => '0');
    signal p13_hw, p14_hw : unsigned(8 downto 0) := (others => '0');
    type t_w6 is array (12 to 17) of std_logic_vector(5 downto 0);
    signal q_w : t_w6 := (others => (others => '0'));
    signal p13_P  : unsigned(27 downto 0) := (others => '0');
    signal p14_tri : unsigned(8 downto 0) := (others => '0');
    signal p14_ia, p14_ib : unsigned(7 downto 0) := (others => '0');
    signal p15_e, p16_e : signed(10 downto 0) := (others => '0');
    signal p17_pw : std_logic_vector(15 downto 0) := (others => '0');
    signal p17_in, p18_in : std_logic := '0';
    signal p17_s, p18_s, p19_s : unsigned(4 downto 0) := (others => '0');
    signal p18_py, p18_iy, p19_y, p20_y : unsigned(7 downto 0) := (others => '0');
    signal p18_pu, p18_pv, p18_iu, p18_iv, p19_u, p19_v, p20_u, p20_v : signed(7 downto 0) := (others => '0');

    -- pixel path: colour store (its column DDA lives at stage 10)
    signal p11_cc0 : unsigned(4 downto 0) := (others => '0');
    signal p11_fuc, p12_fuc, p13_fuc, p14_fuc, p15_fuc : unsigned(3 downto 0) := (others => '0');
    signal a_cce, a_cco : unsigned(3 downto 0) := (others => '0');
    signal p12_ccp, p13_ccp, p13_d : std_logic := '0';
    signal c14_L, c14_R : std_logic_vector(15 downto 0) := x"0000";
    signal c15_dU, c15_dV : signed(8 downto 0) := (others => '0');
    signal c15_U, c15_V, c16_U, c16_V, c17_U, c17_V : signed(7 downto 0) := (others => '0');
    signal c16_pU, c16_pV : signed(11 downto 0) := (others => '0');

    -- output
    signal s_y21 : unsigned(7 downto 0) := (others => '0');
    signal s_u21, s_v21 : unsigned(7 downto 0) := to_unsigned(128, 8);
    signal s_bah : std_logic_vector(7 downto 0) := (others => '0');
    signal s_cau, s_cav : unsigned(7 downto 0) := to_unsigned(128, 8);
    signal s_bau, s_bav, s_baud, s_bavd : unsigned(10 downto 0) := to_unsigned(1024, 11);
    type t_yd is array (1 to 6) of std_logic_vector(7 downto 0);
    signal q_yd : t_yd := (others => (others => '0'));
    signal s_y23, s_y24, s_y25 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u23, s_v23, s_u24, s_v24 : unsigned(7 downto 0) := to_unsigned(128, 8);
    signal s_u25, s_v25 : unsigned(9 downto 0) := to_unsigned(512, 10);

    type t_bit_shift is array (0 to C_LAT - 1) of std_logic;
    signal s_gav_sr : t_bit_shift := (others => '0');   -- s_gav_sr(k) = generated avid of the stage-(k+2) pixel
    signal s_gst_sr : std_logic_vector(10 downto 0) := (others => '0');

begin

    ---------------------------------------------------------------------------
    -- Memories: the two stores (four sub-banks each, one registered read and
    -- one write statement per array), the column filter, the ROMs, the rings
    ---------------------------------------------------------------------------
    -- the fan runs on cos th1: the sway's angle a quarter turn ahead
    e_th2 <= (e_th1(19) xor e_th1(18)) & (not e_th1(18)) & e_th1(17 downto 0);

    fa00 <= l_re & a_ce;  fa01 <= l_re & a_co;  fa10 <= l_ro & a_ce;  fa11 <= l_ro & a_co;
    ca00 <= l_cre & a_cce;  ca01 <= l_cre & a_cco;  ca10 <= l_cro & a_cce;  ca11 <= l_cro & a_cco;

    p_mem : process(clk)
    begin
        if rising_edge(clk) then
            fq00 <= fs00(to_integer(fa00));
            fq01 <= fs01(to_integer(fa01));
            fq10 <= fs10(to_integer(fa10));
            fq11 <= fs11(to_integer(fa11));
            if fw_we = '1' and fw_rp = '0' and fw_cp = '0' then fs00(to_integer(fw_a)) <= fw_d; end if;
            if fw_we = '1' and fw_rp = '0' and fw_cp = '1' then fs01(to_integer(fw_a)) <= fw_d; end if;
            if fw_we = '1' and fw_rp = '1' and fw_cp = '0' then fs10(to_integer(fw_a)) <= fw_d; end if;
            if fw_we = '1' and fw_rp = '1' and fw_cp = '1' then fs11(to_integer(fw_a)) <= fw_d; end if;

            cq00 <= cs00(to_integer(ca00));
            cq01 <= cs01(to_integer(ca01));
            cq10 <= cs10(to_integer(ca10));
            cq11 <= cs11(to_integer(ca11));
            if cw_we = '1' and cw_rp = '0' and cw_cp = '0' then cs00(to_integer(cw_a)) <= cw_d; end if;
            if cw_we = '1' and cw_rp = '0' and cw_cp = '1' then cs01(to_integer(cw_a)) <= cw_d; end if;
            if cw_we = '1' and cw_rp = '1' and cw_cp = '0' then cs10(to_integer(cw_a)) <= cw_d; end if;
            if cw_we = '1' and cw_rp = '1' and cw_cp = '1' then cs11(to_integer(cw_a)) <= cw_d; end if;

            vr_q <= vram(to_integer(vr_a));
            if vr_we = '1' then vram(to_integer(vr_a)) <= vr_d; end if;

            r_sn_q  <= C_KP_SIN(to_integer(r_sn_a));
            r_pal_q <= C_KP_PAL(to_integer(r_pal_a));

            rg_q <= ring(to_integer(rg_ra));
            ring(to_integer(rg_wa)) <= std_logic_vector(s_u21) & std_logic_vector(s_v21);
            syr_q <= syr(to_integer(sy_ra));
            syr(to_integer(rg_wa)) <= '0' & data_in.field_n & data_in.vsync_n & data_in.hsync_n;
        end if;
    end process p_mem;

    ---------------------------------------------------------------------------
    -- The serial multiplier, right-shifting accumulator: m_a (27 bits) x m_b
    -- (16 bits), 16 iterations; a job issued at count N is read at N + 18.
    -- Field jobs (the zone's first 200 clocks) and line jobs (from zone clock
    -- 1300 and after each line start) never overlap.
    ---------------------------------------------------------------------------
    p_mul : process(clk)
        variable v_ms : unsigned(27 downto 0);
    begin
        if rising_edge(clk) then
            if m_cnt /= 0 then
                if m_b(0) = '1' then v_ms := ('0' & m_acc(42 downto 16)) + resize(m_a, 28);
                else v_ms := '0' & m_acc(42 downto 16); end if;
                m_acc <= v_ms & m_acc(15 downto 1);
                m_b <= '0' & m_b(15 downto 1);
                m_cnt <= m_cnt - 1;
            end if;
            if z_fld = '1' then
                m_acc <= (others => '0'); m_cnt <= to_unsigned(16, 5);
                case to_integer(z_fms) is
                    when 0      => m_a <= resize(c_m2, 27);  m_b <= resize(s_ys, 16);
                    when 1      => m_a <= resize(z_lam, 27); m_b <= to_unsigned(163, 16);
                    when 2      => m_a <= resize(z_pp, 27);  m_b <= resize(c_Al, 16);
                    when 3      => m_a <= resize(c_a0, 27);  m_b <= resize(c_m9, 16);
                    when 4      => m_a <= resize(z_pp, 27);  m_b <= resize(c_m9, 16);
                    when 5      => m_a <= resize(z_d, 27);   m_b <= resize(z_d, 16);
                    when 6      => m_a <= to_unsigned(45, 27); m_b <= z_dsq;
                    when others => m_a <= resize(c_g6, 27);  m_b <= resize(c_m9, 16);
                end case;
            elsif e_ld = '1' then
                m_acc <= (others => '0'); m_cnt <= to_unsigned(16, 5);
                case to_integer(e_ms) is
                    when 0      => m_a <= resize(e_df, 27);  m_b <= resize(f_qfr(e_th1), 16);
                    when 1      => m_a <= resize(e_df2, 27); m_b <= resize(f_qfr(e_th2), 16);
                    when 2      => m_a <= resize(c_ak, 27);  m_b <= e_s1;
                    when 3      => m_a <= resize(c_Al, 27);  m_b <= e_s1;
                    when 4      => m_a <= resize(c_bk, 27);  m_b <= e_s2;
                    when 5      => m_a <= resize(e_st, 27);
                                   if s_xs = 4 then m_b <= to_unsigned(720, 16); else m_b <= to_unsigned(960, 16); end if;
                    when others => m_a <= resize(c_gm, 27);  m_b <= resize(e_ta, 16);
                end case;
            end if;
        end if;
    end process p_mul;

    ---------------------------------------------------------------------------
    -- Controls, vblank zone, per-field sequencer (one small operation per zone
    -- clock; the zone is quasi-static but timed at the pixel clock)
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
        variable v_d  : signed(11 downto 0);
        variable v_k  : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            s_ys  <= f_vstep_y(s_tid);
            s_xsr <= f_vstep_x(s_tid);
            s_dvr <= f_dv(s_tid);
            s_dx  <= s_dx + 1;

            -- vblank zone: no avid for 1024 clocks
            if data_in.avid = '1' then
                s_idle <= (others => '0');
            elsif s_idle /= 1023 then
                s_idle <= s_idle + 1;
            end if;
            if s_idle = 1023 then s_zone <= '1'; else s_zone <= '0'; end if;
            s_zone_d <= s_zone;
            s_zgo <= s_zone and not s_zone_d;
            if s_zone = '0' then
                s_zc <= (others => '0');
            elsif s_zc /= 2047 then
                s_zc <= s_zc + 1;
            end if;

            -- width: source avid pixels per line, max over the field
            s_avq <= data_in.avid;
            if data_in.avid = '1' then
                s_hcnt <= s_hcnt + 1;
            elsif s_avq = '1' then
                if s_hcnt > s_wmax then s_wmax <= s_hcnt; end if;
                s_hcnt <= (others => '0');
            end if;

            if s_zgo = '1' then
                s_w <= s_wmax; s_wmax <= (others => '0');
                s_part  <= registers_in(6)(0);
                s_img   <= registers_in(6)(1);
                s_round <= registers_in(6)(2);
                s_inv   <= registers_in(6)(3);
                s_src   <= registers_in(6)(4);
                s_xs    <= s_xsr;
                case to_integer(s_xsr) is
                    when 4      => s_oxs <= to_unsigned(204, 9);
                    when 3      => s_oxs <= to_unsigned(153, 9);
                    when others => s_oxs <= to_unsigned(102, 9);
                end case;
                -- the rows / columns the writer reached last field (the read clamps to them)
                c_rmax <= w_rlast; c_cmax <= w_clast; c_crmax <= w_crlast; c_ccmax <= w_cclast;
            end if;
            g_wm1 <= s_w - 1;
            s_oys <= resize(shift_right(resize(s_ys, 19) * to_unsigned(121, 7), 8), 10);

            -- shared glide (1/8 of the gap per field, +-2 deadband): four clocks per channel; Waves, Length, Speed
            -- and the slider (Hue, Width and Camera are read once per field, unglided)
            if s_zgo = '1' then
                z_gp <= "00"; z_gc <= "000"; z_grun <= '1';
            elsif z_grun = '1' then
                case z_gp is
                    when "00" =>
                        case to_integer(z_gc) is
                            when 0      => s_gm <= s_g1; s_gr <= unsigned(registers_in(0));
                            when 1      => s_gm <= s_g2; s_gr <= unsigned(registers_in(1));
                            when 2      => s_gm <= s_g4; s_gr <= unsigned(registers_in(3));
                            when others => s_gm <= s_gp; s_gr <= unsigned(registers_in(7));
                        end case;
                        z_gp <= "11";
                    when "11" =>
                        s_gd <= signed(resize(shift_left(resize(s_gr, 13), 3), 15)) - signed(resize(s_gm, 15));
                        z_gp <= "01";
                    when "01" =>
                        if s_gd > 16 or s_gd < -16 then
                            s_gd <= shift_right(s_gd, 3);
                        else
                            s_gd <= (others => '0');
                        end if;
                        z_gp <= "10";
                    when others =>
                        case to_integer(z_gc) is
                            when 0      => s_g1 <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                            when 1      => s_g2 <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                            when 2      => s_g4 <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                            when others => s_gp <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                        end case;
                        z_gp <= "00";
                        if z_gc = 3 then z_grun <= '0'; end if;
                        z_gc <= z_gc + 1;
                end case;
            end if;

            -- per-field values (one multiplier job at a time: issued at N, read at N + 18)
            z_fld <= '0';
            if s_zone = '1' then
                case to_integer(s_zc) is
                    when 20 =>                                        -- motion
                        if c_vn = '1' then c_phi1 <= c_phi1 - resize(c_v1, 20);
                        else c_phi1 <= c_phi1 + resize(c_v1, 20); end if;
                    when 22 =>                                        -- resolution constants
                        case to_integer(s_xs) is
                            when 4      => c_du <= to_unsigned(17476, 15); c_u0 <= shift_left(to_unsigned(8, 25), 18);
                                           c_cmin <= to_unsigned(8, 6);
                            when 3      => c_du <= to_unsigned(13107, 15); c_u0 <= (others => '0');
                                           c_cmin <= (others => '0');
                            when others => c_du <= to_unsigned(8738, 15);  c_u0 <= (others => '0');
                                           c_cmin <= (others => '0');
                        end case;
                        c_dv <= s_dvr;
                        if s_ys >= 900 then c_vk <= '1'; else c_vk <= '0'; end if;
                    when 24 =>
                        z_k1 <= s_g1(12 downto 3); z_k2 <= s_g2(12 downto 3);
                        z_pp <= s_gp(12 downto 3); z_k5 <= unsigned(registers_in(4));
                        c_hue <= unsigned(registers_in(2)(9 downto 2));
                        c_g6  <= unsigned(registers_in(5)(9 downto 2));
                    when 26 =>
                        c_m9 <= '1' & z_k1(7 downto 0); c_oct <= z_k1(9 downto 8);
                        c_m2 <= '1' & z_k2(7 downto 0); c_oct2 <= z_k2(9 downto 8);
                        -- width in the dark: 32 .. 479 of the 512 half period
                        v_k := resize(shift_right(z_k5, 1), 10) - resize(shift_right(z_k5, 4), 10) + 32;
                        c_hw0 <= v_k(8 downto 0);
                        c_g63 <= resize(c_g6, 10) + shift_left(resize(c_g6, 10), 1);
                    when 27 =>
                        z_lam <= to_unsigned(768, 10) - resize(c_m2, 10);
                        case c_oct is
                            when "00"   => c_k <= shift_left(resize(c_m9, 16), 4);
                            when "01"   => c_k <= shift_left(resize(c_m9, 16), 5);
                            when "10"   => c_k <= shift_left(resize(c_m9, 16), 6);
                            when others => c_k <= shift_left(resize(c_m9, 16), 7);
                        end case;
                    when 28 => z_fms <= to_unsigned(0, 3); z_fld <= '1';      -- job 0: m2 x ys
                    when 46 =>                                        -- sway step per field line
                        case c_oct2 is
                            when "00"   => c_dth1 <= resize(m_acc(22 downto 7), 16);
                            when "01"   => c_dth1 <= resize(m_acc(21 downto 6), 16);
                            when "10"   => c_dth1 <= resize(m_acc(20 downto 5), 16);
                            when others => c_dth1 <= resize(m_acc(19 downto 4), 16);
                        end case;
                        z_fms <= to_unsigned(1, 3); z_fld <= '1';             -- job 1: lam x 163
                    when 64 =>                                        -- unit-lean swing = wavelength / 2 pi (virtual px)
                        case c_oct2 is
                            when "00"   => c_Al <= resize(m_acc(16 downto 8), 9);
                            when "01"   => c_Al <= resize(m_acc(16 downto 9), 9);
                            when "10"   => c_Al <= resize(m_acc(16 downto 10), 9);
                            when others => c_Al <= resize(m_acc(16 downto 11), 9);
                        end case;
                        z_fms <= to_unsigned(2, 3); z_fld <= '1';             -- job 2: slider x Al
                    when 30 =>                                        -- speed: |k4 - 520| or |k4 - 504|, +-8 deadband
                        v_d := signed(resize(s_g4(12 downto 3), 12));
                        if v_d > 520 then v_d := v_d - 520; z_d <= unsigned(v_d(8 downto 0)); z_dn <= '0';
                        elsif v_d < 504 then v_d := to_signed(504, 12) - v_d; z_d <= unsigned(v_d(8 downto 0)); z_dn <= '1';
                        else z_d <= (others => '0'); z_dn <= '0'; end if;
                    when 82 =>                                        -- x 2 / 1024: lean 2 at the top of the slider
                        c_a0 <= m_acc(18 downto 9);
                        z_fms <= to_unsigned(3, 3); z_fld <= '1';             -- job 3: a0 x m9
                    when 100 =>                                       -- the slider's swing in periods (Q20)
                        case c_oct is
                            when "00"   => c_ak <= shift_left(resize(m_acc(18 downto 0), 26), 4);
                            when "01"   => c_ak <= shift_left(resize(m_acc(18 downto 0), 26), 5);
                            when "10"   => c_ak <= shift_left(resize(m_acc(18 downto 0), 26), 6);
                            when others => c_ak <= shift_left(resize(m_acc(18 downto 0), 26), 7);
                        end case;
                        z_fms <= to_unsigned(4, 3); z_fld <= '1';             -- job 4: slider x m9
                    when 118 =>
                        c_bk <= m_acc(18 downto 0);
                        z_fms <= to_unsigned(5, 3); z_fld <= '1';             -- job 5: d^2
                    when 136 =>
                        z_dsq <= m_acc(17 downto 2);
                        z_fms <= to_unsigned(6, 3); z_fld <= '1';             -- job 6: (d^2 / 4) 45
                    when 154 =>                                       -- v1 = d^2 45 / 256 (Q20 cycles per field)
                        c_v1 <= m_acc(21 downto 6);
                        c_vn <= z_dn;
                        z_fms <= to_unsigned(7, 3); z_fld <= '1';             -- job 7: Camera x m9
                    when 172 =>
                        c_gm <= m_acc(16 downto 0);
                    when 173 =>
                        c_gm3 <= resize(c_gm, 19) + shift_left(resize(c_gm, 19), 1);
                    when others => null;
                end case;
            end if;

            s_gav_sr(0) <= g_avid;
            for i in 1 to C_LAT - 1 loop
                s_gav_sr(i) <= s_gav_sr(i - 1);
            end loop;
            s_gst_sr <= s_gst_sr(9 downto 0) & g_start;
        end if;
    end process p_ctrl;

    ---------------------------------------------------------------------------
    -- Generated avid (parity-locked start 3/4 clocks after the source's avid
    -- rise, field-latched width)
    ---------------------------------------------------------------------------
    p_gavid : process(clk)
    begin
        if rising_edge(clk) then
            g_hsq <= data_in.hsync_n;
            g_hsr <= g_hsq and not data_in.hsync_n;
            g_avq <= data_in.avid;
            g_avr <= data_in.avid and not g_avq;

            if g_hsr = '1' then
                g_ph  <= '0';
                g_arm <= '1';
            else
                g_ph <= not g_ph;
            end if;
            g_rsr <= g_rsr(1 downto 0) & '0';
            if g_avr = '1' and g_arm = '1' then
                g_arm    <= '0';
                g_rsr(0) <= '1';
                g_sel    <= g_ph xor g_par;
                if g_ph = '1' then
                    if g_pc /= 15 then g_pc <= g_pc + 1; end if;
                else
                    if g_pc /= 0 then g_pc <= g_pc - 1; end if;
                end if;
            end if;
            if g_pc = 15 then g_par <= '1';
            elsif g_pc = 0 then g_par <= '0'; end if;

            if g_start = '1' then
                g_avid <= '1';
                g_cnt  <= (others => '0');
            elsif g_avid = '1' then
                g_cnt <= g_cnt + 1;
                if g_cnt = g_wm1 or g_hsr = '1' then
                    g_avid <= '0';
                end if;
            end if;
        end if;
    end process p_gavid;
    g_start <= '1' when (g_sel = '0' and g_rsr(1) = '1') or (g_sel = '1' and g_rsr(2) = '1') else '0';

    ---------------------------------------------------------------------------
    -- Source side: oscillator (2-D triangle lattice, drifting), the picture
    -- value (black = 0, white ~ 1010; Fat = Dark inverts it) and one-pole
    -- filters along the line (16 px for luma, 32 px for chroma), loaded with
    -- the line's first pixel
    ---------------------------------------------------------------------------
    p_src : process(clk)
        variable v_s : unsigned(7 downto 0);
        variable v_d : unsigned(9 downto 0);
        variable v_l : unsigned(10 downto 0);
        variable v_a : signed(15 downto 0);
    begin
        if rising_edge(clk) then
            if data_in.avid = '1' then
                s_ox <= s_ox + s_oxs;
            elsif s_avq = '1' then
                s_ox <= shift_left(resize(s_ot, 16), 7);
                s_oy <= s_oy + s_oys;
            end if;
            if s_zone = '1' then s_oy <= shift_left(resize(s_ot, 16), 6) + shift_left(resize(s_ot, 16), 5); end if;
            if s_zgo = '1' then s_ot <= s_ot + 1; end if;
            s_otx <= f_tri7(s_ox(15 downto 8));
            s_oty <= f_tri7(s_oy(15 downto 8));
            v_s := resize(s_otx, 8) + resize(s_oty, 8);
            s_osum <= v_s - shift_right(v_s, 3);

            if s_src = '1' then
                v_l := resize(s_osum & "00", 11);
                i_u <= to_unsigned(256, 10) + resize(s_otx & "00", 10);
                i_v <= to_unsigned(764, 10) - resize(s_oty & "00", 10);
            else
                if unsigned(data_in.y) > 64 then v_d := unsigned(data_in.y) - 64; else v_d := (others => '0'); end if;
                v_l := resize(v_d, 11) + resize(shift_right(v_d, 3), 11);
                i_u <= unsigned(data_in.u);
                i_v <= unsigned(data_in.v);
            end if;
            if v_l > 1023 then v_l := to_unsigned(1023, 11); end if;
            if s_inv = '1' then i_l <= not v_l(9 downto 0); else i_l <= v_l(9 downto 0); end if;
            i_av  <= data_in.avid;
            i_avq <= i_av;

            i_ey <= signed('0' & i_l) - signed('0' & h_y(13 downto 4));
            i_eu <= signed('0' & i_u) - signed('0' & h_u(14 downto 5));
            i_ev <= signed('0' & i_v) - signed('0' & h_v(14 downto 5));
            i_ld <= '0';
            if i_av = '1' and i_avq = '0' then
                h_y <= i_l & "0000";
                h_u <= i_u & "00000";
                h_v <= i_v & "00000";
                i_ld <= '1';
            elsif i_av = '1' and i_ld = '0' then
                v_a := signed(resize(h_y, 16)) + resize(i_ey, 16);
                h_y <= unsigned(v_a(13 downto 0));
                v_a := signed(resize(h_u, 16)) + resize(i_eu, 16);
                h_u <= unsigned(v_a(14 downto 0));
                v_a := signed(resize(h_v, 16)) + resize(i_ev, 16);
                h_v <= unsigned(v_a(14 downto 0));
            end if;
        end if;
    end process p_src;

    ---------------------------------------------------------------------------
    -- Store writer.  A cell completes when the beam's column index steps (or
    -- the line ends); one small operation per clock then: the column filter
    -- down the lines, then three radix-4 serial products on the cell before
    -- (L x Camera = the width value; L x the line's push gain; |dL| x Camera
    -- x m9 = the Part push), and on the row's write line the store writes
    -- (fine cell idx - 1, the colour cell one colour cell behind).  A flush
    -- after the line's last cell writes the cells still held.  A cell is 15
    -- clocks or more in every mode; the sequence is 14.
    ---------------------------------------------------------------------------
    p_wr : process(clk)
        variable v_int  : unsigned(6 downto 0);
        variable v_cell : unsigned(6 downto 0);
        variable v_n    : signed(13 downto 0);
        variable v_x    : unsigned(7 downto 0);
        variable v_gd   : signed(8 downto 0);
        variable v_aa   : unsigned(9 downto 0);
        variable v_ab   : signed(20 downto 0);
        variable v_ac   : unsigned(18 downto 0);
        variable v_sa   : unsigned(10 downto 0);
        variable v_sb   : signed(21 downto 0);
        variable v_sc   : unsigned(19 downto 0);
        variable v_dd   : signed(13 downto 0);
        variable v_c    : signed(10 downto 0);
        variable v_ru, v_rv : signed(7 downto 0);
        variable v_lv   : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            w_ce <= '0'; fw_we <= '0'; cw_we <= '0'; vr_we <= '0';
            w_avq <= g_avid;
            v_int := b_u(24 downto 18);
            if g_start = '1' then
                w_cur <= c_u0(24 downto 18);
                w_fc <= '1'; w_hv <= '0'; w_fp <= '0';
            elsif g_avid = '1' then
                if v_int /= w_cur then
                    w_cur <= v_int;
                    w_ce <= '1'; w_cei <= w_cur;
                end if;
            elsif w_avq = '1' then
                w_ce <= '1'; w_cei <= w_cur; w_fp <= '1';
            end if;

            -- the three products: two multiplier bits per clock in states 7 .. 10 (x_a, x_b, x_c = product / 256)
            case x_s(1 downto 0) is
                when "01"   => v_aa := resize(c_g6, 10);                 v_ab := resize(l_Km, 21);
                when "10"   => v_aa := shift_left(resize(c_g6, 10), 1);  v_ab := shift_left(resize(l_Km, 21), 1);
                when "11"   => v_aa := c_g63;                            v_ab := l_Km3;
                when others => v_aa := (others => '0');                  v_ab := (others => '0');
            end case;
            case x_g(1 downto 0) is
                when "01"   => v_ac := resize(c_gm, 19);
                when "10"   => v_ac := shift_left(resize(c_gm, 19), 1);
                when "11"   => v_ac := c_gm3;
                when others => v_ac := (others => '0');
            end case;
            v_sa := resize(x_a, 11) + resize(v_aa, 11);
            v_sb := resize(x_b, 22) + resize(v_ab, 22);
            v_sc := resize(x_c, 20) + resize(v_ac, 20);

            if w_st = 0 then
                if w_ce = '1' then
                    w_st <= to_unsigned(1, 4); w_idx <= w_cei; w_fl <= '0';
                    w_hy <= h_y(13 downto 4); w_tu <= h_u(14 downto 5); w_tv <= h_v(14 downto 5);
                elsif w_fp = '1' then
                    w_st <= to_unsigned(1, 4); w_idx <= w_idx + 1; w_fl <= '1'; w_fp <= '0';
                end if;
            else
                if w_st = 14 then w_st <= (others => '0'); else w_st <= w_st + 1; end if;
                case to_integer(w_st) is
                    when 1 =>
                        vr_a <= "00" & w_idx(5 downto 0);
                    when 3 =>
                        w_old <= unsigned(vr_q(11 downto 0));
                    when 4 =>
                        w_dl <= signed(shift_left(resize(w_hy, 13), 2)) - signed(resize(w_old, 13));
                    when 5 =>
                        if l_first = '1' then
                            w_new <= shift_left(resize(w_hy, 12), 2);
                        else
                            if c_vk = '1' then v_n := signed(resize(w_old, 14)) + resize(shift_right(w_dl, 1), 14);
                            else v_n := signed(resize(w_old, 14)) + resize(shift_right(w_dl, 2), 14); end if;
                            w_new <= unsigned(v_n(11 downto 0));
                        end if;
                    when 6 =>                                         -- the filtered cell joins the chain; load the products
                        v_lv := w_new(11 downto 4);
                        if w_fl = '0' then
                            if w_idx(6) = '0' then
                                vr_we <= '1'; vr_d <= "0000" & std_logic_vector(w_new);
                            end if;
                            if w_fc = '1' then
                                w_s0 <= v_lv; w_s1 <= v_lv; w_s2 <= v_lv;
                            else
                                w_s2 <= w_s1; w_s1 <= w_s0; w_s0 <= v_lv;
                            end if;
                            v_x := v_lv;
                        else
                            w_s2 <= w_s1; w_s1 <= w_s0;
                            v_x := w_s0;
                        end if;
                        -- the cell being written is the old w_s0; its neighbours are v_x and the old w_s1
                        x_s <= w_s0;
                        v_gd := signed(resize(v_x, 9)) - signed(resize(w_s1, 9));
                        x_gn <= v_gd(8);
                        if s_part = '0' then x_g <= (others => '0');
                        elsif v_gd(8) = '1' then v_gd := -v_gd; x_g <= unsigned(v_gd(7 downto 0));
                        else x_g <= unsigned(v_gd(7 downto 0)); end if;
                        x_a <= (others => '0'); x_b <= (others => '0'); x_c <= (others => '0');
                    when 7 | 8 | 9 | 10 =>
                        x_a <= v_sa(10 downto 2);
                        x_b <= v_sb(21) & v_sb(21 downto 2);
                        x_c <= v_sc(19 downto 2);
                        x_s <= "00" & x_s(7 downto 2);
                        x_g <= "00" & x_g(7 downto 2);
                    when 11 =>                                        -- width value L6; push = L gain / 2^16 +- |dL| gm / 2^17
                        w_wv <= x_a(7 downto 2);
                        if x_gn = '1' then v_dd := resize(shift_right(x_b, 8), 14) - signed(resize(shift_right(x_c, 9), 14));
                        else v_dd := resize(shift_right(x_b, 8), 14) + signed(resize(shift_right(x_c, 9), 14)); end if;
                        if v_dd > 511 then w_dv <= to_signed(511, 10);
                        elsif v_dd < -511 then w_dv <= to_signed(-511, 10);
                        else w_dv <= v_dd(9 downto 0); end if;
                    when 12 =>
                        v_cell := w_idx - 1;
                        if l_wl = '1' and w_fc = '0' and v_cell(6) = '0' then
                            fw_a  <= l_wrow(5 downto 1) & v_cell(5 downto 1);
                            fw_rp <= l_wrow(0); fw_cp <= v_cell(0);
                            fw_d  <= std_logic_vector(w_dv) & std_logic_vector(w_wv);
                            fw_we <= '1';
                            w_clast <= v_cell(5 downto 0); w_rlast <= l_wrow;
                        end if;
                    when 13 =>
                        if (w_fl = '1' or w_idx(0) = '1') and w_hv = '1' and l_wlc = '1' then
                            cw_a  <= l_wcrow(4 downto 1) & w_hi(4 downto 1);
                            cw_rp <= l_wcrow(0); cw_cp <= w_hi(0);
                            cw_d  <= w_hd;
                            cw_we <= '1';
                            w_cclast <= w_hi; w_crlast <= l_wcrow;
                        end if;
                    when 14 =>
                        if w_fl = '1' then
                            w_hv <= '0';
                        elsif w_idx(0) = '1' and w_idx(6) = '0' then
                            v_c := shift_right(signed(resize(w_tu, 11)) - 510, 2);
                            if v_c > 127 then v_ru := to_signed(127, 8); else v_ru := v_c(7 downto 0); end if;
                            v_c := shift_right(signed(resize(w_tv, 11)) - 510, 2);
                            if v_c > 127 then v_rv := to_signed(127, 8); else v_rv := v_c(7 downto 0); end if;
                            w_hd <= std_logic_vector(v_ru) & std_logic_vector(v_rv);
                            w_hi <= w_idx(5 downto 1);
                            w_hv <= '1';
                        end if;
                        w_fc <= '0';
                    when others => null;
                end case;
            end if;
        end if;
    end process p_wr;

    ---------------------------------------------------------------------------
    -- Line engine: kicked at each line start (and once in the zone for line
    -- 0), computes the NEXT line: the store rows and weights, the two sines
    -- (quarter table, interpolated), the line's sway, step and start phase,
    -- and the writer's push gain Km = Camera x m9 x (128 + S) / 256 (Bend) or
    -- Camera x m9 x S / 256 (Part), S = the line's sway of a unit lean in
    -- virtual px: the picture's push L / 2 and extra sway L S / 256 in one
    -- product.
    ---------------------------------------------------------------------------
    p_line : process(clk)
        variable v_vr : signed(23 downto 0);
        variable v_vc : signed(23 downto 0);
        variable v_i  : unsigned(7 downto 0);
        variable v_m  : signed(18 downto 0);
    begin
        if rising_edge(clk) then
            e_zk <= '0';
            if s_zone = '1' and s_zc = 1300 then e_zk <= '1'; end if;

            if e_zk = '1' then
                e_v   <= (others => '0');
                e_th1 <= c_phi1;
                e_lc  <= (others => '0');
                e_f0  <= '1'; e_vrl <= '1'; e_vcl <= '0';
            elsif g_start = '1' then
                e_v   <= e_v + resize(c_dv, 23);
                e_th1 <= e_th1 + resize(c_dth1, 20);
                e_lc  <= (others => '0');
                e_f0  <= '0'; e_vrl <= e_vrb; e_vcl <= e_vcb;
            elsif e_lc /= 255 then
                e_lc <= e_lc + 1;
            end if;

            e_ld <= '0';
            case to_integer(e_lc) is
                when 1 =>                                             -- rows: fine taps around v - 1/2, colour around (v - 1) / 2
                    v_vr := signed(resize(e_v, 24)) - 32768;
                    e_vrb <= v_vr(16);
                    if v_vr(23) = '0' and v_vr(22) = '0' and v_vr(16) /= e_vrl then n_wl <= '1'; else n_wl <= '0'; end if;
                    n_wrow <= unsigned(v_vr(21 downto 16));
                    if v_vr(23) = '1' then
                        e_r0 <= (others => '0'); e_fv <= (others => '0');
                    elsif unsigned(v_vr(22 downto 16)) >= resize(c_rmax, 7) then
                        e_r0 <= c_rmax; e_fv <= (others => '0');
                    else
                        e_r0 <= unsigned(v_vr(21 downto 16)); e_fv <= unsigned(v_vr(15 downto 12));
                    end if;
                    v_vc := signed(resize(e_v, 24)) - 65536;
                    e_vcb <= e_v(16);
                    if e_v(22) = '0' and e_v(16) = '1' and e_vcl = '0' then n_wlc <= '1'; else n_wlc <= '0'; end if;
                    n_wcrow <= e_v(21 downto 17);
                    if v_vc(23) = '1' then
                        e_cr0 <= (others => '0'); e_fvc <= (others => '0');
                    elsif unsigned(v_vc(22 downto 17)) >= resize(c_crmax, 6) then
                        e_cr0 <= c_crmax; e_fvc <= (others => '0');
                    else
                        e_cr0 <= unsigned(v_vc(21 downto 17)); e_fvc <= unsigned(v_vc(16 downto 13));
                    end if;
                when 2 =>                                             -- sub-bank rows: the even tap and the odd tap
                    if e_r0(0) = '1' then n_re <= e_r0(5 downto 1) + 1; else n_re <= e_r0(5 downto 1); end if;
                    n_ro <= e_r0(5 downto 1); n_rp <= e_r0(0); n_fv <= e_fv;
                    if e_cr0(0) = '1' then n_cre <= e_cr0(4 downto 1) + 1; else n_cre <= e_cr0(4 downto 1); end if;
                    n_cro <= e_cr0(4 downto 1); n_crp <= e_cr0(0); n_fvc <= e_fvc;
                when 3 =>
                    r_sn_a <= f_qidx(e_th1);
                when 4 =>
                    v_i := f_qidx(e_th1);
                    r_sn_a <= v_i + 1;
                when 5 =>
                    e_t0 <= unsigned(r_sn_q);
                when 6 =>
                    if f_qidx(e_th1) = 255 then e_t1 <= to_unsigned(32767, 16); else e_t1 <= unsigned(r_sn_q); end if;
                when 7 =>
                    e_df <= resize(e_t1 - e_t0, 9);
                when 8 =>                                             -- job 0: the sway sine's interpolation
                    e_ms <= to_unsigned(0, 3); e_ld <= '1';
                when 9 =>
                    r_sn_a <= f_qidx(e_th2);
                when 10 =>
                    v_i := f_qidx(e_th2);
                    r_sn_a <= v_i + 1;
                when 11 =>
                    e_u0 <= unsigned(r_sn_q);
                when 12 =>
                    if f_qidx(e_th2) = 255 then e_u1 <= to_unsigned(32767, 16); else e_u1 <= unsigned(r_sn_q); end if;
                when 13 =>
                    e_df2 <= resize(e_u1 - e_u0, 9);
                when 26 =>                                            -- |sin th1| (Q15); job 1: the fan sine's interpolation
                    e_s1 <= e_t0 + resize(m_acc(16 downto 8), 16);
                    e_ms <= to_unsigned(1, 3); e_ld <= '1';
                when 44 =>                                            -- |sin th2|; job 2: slider swing x sin th1
                    e_s2 <= e_u0 + resize(m_acc(16 downto 8), 16);
                    e_ms <= to_unsigned(2, 3); e_ld <= '1';
                when 62 =>                                            -- centre phase + the line's sway (periods, Q20); job 3: Al x sin th1
                    if e_th1(19) = '1' then n_p0 <= C_PC - resize(m_acc(41 downto 15), 28);
                    else n_p0 <= C_PC + resize(m_acc(41 downto 15), 28); end if;
                    e_ms <= to_unsigned(3, 3); e_ld <= '1';
                when 80 =>                                            -- |S| (virtual px); job 4: fan x sin th2
                    e_Sp <= m_acc(23 downto 15);
                    e_ms <= to_unsigned(4, 3); e_ld <= '1';
                when 81 =>                                            -- |128 + S| (Bend) or |S| (Part), and its sign
                    if s_part = '1' then
                        e_ta <= e_Sp; e_tn <= e_th1(19);
                    elsif e_th1(19) = '0' then
                        e_ta <= e_Sp + 128; e_tn <= '0';
                    elsif e_Sp > 128 then
                        e_ta <= e_Sp - 128; e_tn <= '1';
                    else
                        e_ta <= to_unsigned(128, 9) - e_Sp; e_tn <= '0';
                    end if;
                when 98 =>                                            -- step change k b sin th2 / 4 (Q20 per virtual px)
                    case c_oct is
                        when "00"   => e_dst <= m_acc(36 downto 23);
                        when "01"   => e_dst <= m_acc(35 downto 22);
                        when "10"   => e_dst <= m_acc(34 downto 21);
                        when others => e_dst <= m_acc(33 downto 20);
                    end case;
                when 99 =>
                    if e_th2(19) = '1' then e_st <= resize(c_k, 17) - resize(e_dst, 17);
                    else e_st <= resize(c_k, 17) + resize(e_dst, 17); end if;
                when 100 =>                                           -- the step per real pixel; job 5: step x (centre - left edge)
                    case to_integer(s_xs) is
                        when 4      => n_st <= shift_left(resize(e_st, 19), 1);
                        when 3      => n_st <= resize(e_st, 19) + resize(shift_right(e_st, 1), 19);
                        when others => n_st <= resize(e_st, 19);
                    end case;
                    e_ms <= to_unsigned(5, 3); e_ld <= '1';
                when 118 =>                                           -- start phase; job 6: Camera m9 x |128 + S|
                    n_p0 <= n_p0 - m_acc(27 downto 0);
                    e_ms <= to_unsigned(6, 3); e_ld <= '1';
                when 136 =>                                           -- the gain and 3 x the gain (the tripling on the magnitude:
                    v_m := signed(resize(m_acc(25 downto 8), 19));     -- a sign-extended x + 2x puts one net on both adder inputs)
                    if e_tn = '1' then n_Km <= -v_m; else n_Km <= v_m; end if;
                    e_k3 <= resize(m_acc(25 downto 8), 20) + shift_left(resize(m_acc(25 downto 8), 20), 1);
                when 137 =>
                    if e_tn = '1' then n_Km3 <= -signed(resize(e_k3, 21)); else n_Km3 <= signed(resize(e_k3, 21)); end if;
                when others => null;
            end case;
        end if;
    end process p_line;

    ---------------------------------------------------------------------------
    -- Beam: the column DDA (stage 1), the colour store's column DDA (stage
    -- 10), the phase DDA (stage 12), the line's values latched at the line
    -- start
    ---------------------------------------------------------------------------
    p_beam : process(clk)
    begin
        if rising_edge(clk) then
            if g_start = '1' then
                b_u   <= c_u0;
                l_p0  <= n_p0;  l_st <= n_st;  l_Km <= n_Km;  l_Km3 <= n_Km3;
                l_re  <= n_re;  l_ro <= n_ro;  l_rp <= n_rp;  l_fv <= n_fv;
                l_cre <= n_cre; l_cro <= n_cro; l_crp <= n_crp; l_fvc <= n_fvc;
                l_wl  <= n_wl;  l_wrow <= n_wrow; l_wlc <= n_wlc; l_wcrow <= n_wcrow;
                l_first <= e_f0;
            elsif g_avid = '1' then
                b_u <= b_u + resize(c_du, 25);
            end if;
            if s_gst_sr(8) = '1' then
                b_uc <= c_u0;
            elsif s_gav_sr(8) = '1' then
                b_uc <= b_uc + resize(c_du, 25);
            end if;
            if s_gst_sr(10) = '1' then
                b_ph <= l_p0;
            elsif s_gav_sr(10) = '1' then
                b_ph <= b_ph + resize(l_st, 28);
            end if;
        end if;
    end process p_beam;

    ---------------------------------------------------------------------------
    -- Pixel path
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_ur  : signed(25 downto 0);
        variable v_d20 : signed(19 downto 0);
        variable v_w16 : signed(15 downto 0);
        variable v_e   : unsigned(7 downto 0);
        variable v_fr  : unsigned(9 downto 0);
        variable v_ix  : unsigned(7 downto 0);
        variable v_y12 : signed(12 downto 0);
        variable v_c13 : signed(12 downto 0);
        variable v_y4  : unsigned(7 downto 0);
        variable v_w6  : unsigned(7 downto 0);
        variable v_thr : unsigned(2 downto 0);
        variable v_rb  : std_logic;
    begin
        if rising_edge(clk) then
            -- 2: the taps' left column and weight, clamped to the columns written
            v_ur := signed(resize(b_u, 26)) - 131072;
            if v_ur(25) = '1' or unsigned(v_ur(24 downto 18)) < resize(c_cmin, 7) then
                p2_c0 <= c_cmin; p2_fu <= (others => '0');
            elsif unsigned(v_ur(24 downto 18)) >= resize(c_cmax, 7) then
                p2_c0 <= c_cmax; p2_fu <= (others => '0');
            else
                p2_c0 <= unsigned(v_ur(23 downto 18)); p2_fu <= unsigned(v_ur(17 downto 14));
            end if;
            -- 3: sub-bank columns (the even tap and the odd tap)
            if p2_c0(0) = '1' then a_ce <= p2_c0(5 downto 1) + 1; else a_ce <= p2_c0(5 downto 1); end if;
            a_co  <= p2_c0(5 downto 1);
            p3_cp <= p2_c0(0); p3_fu <= p2_fu;
            -- 4: the store's own registers (p_mem)
            p4_cp <= p3_cp; p4_fu <= p3_fu;
            -- 5: taps into fabric, in picture order
            if l_rp = '0' then
                if p4_cp = '0' then p5_tl <= fq00; p5_tr <= fq01; p5_bl <= fq10; p5_br <= fq11;
                else p5_tl <= fq01; p5_tr <= fq00; p5_bl <= fq11; p5_br <= fq10; end if;
            else
                if p4_cp = '0' then p5_tl <= fq10; p5_tr <= fq11; p5_bl <= fq00; p5_br <= fq01;
                else p5_tl <= fq11; p5_tr <= fq10; p5_bl <= fq01; p5_br <= fq00; end if;
            end if;
            p5_fu <= p4_fu;
            -- 6: differences across (D = bits 15..6 signed, L = bits 5..0)
            p6_dDt <= resize(signed(p5_tr(15 downto 6)), 11) - resize(signed(p5_tl(15 downto 6)), 11);
            p6_dDb <= resize(signed(p5_br(15 downto 6)), 11) - resize(signed(p5_bl(15 downto 6)), 11);
            p6_dWt <= signed(resize(unsigned(p5_tr(5 downto 0)), 7)) - signed(resize(unsigned(p5_tl(5 downto 0)), 7));
            p6_dWb <= signed(resize(unsigned(p5_br(5 downto 0)), 7)) - signed(resize(unsigned(p5_bl(5 downto 0)), 7));
            p6_Dt <= signed(p5_tl(15 downto 6)); p6_Db <= signed(p5_bl(15 downto 6));
            p6_Wt <= unsigned(p5_tl(5 downto 0)); p6_Wb <= unsigned(p5_bl(5 downto 0));
            p6_fu <= p5_fu;
            -- 7: x weight
            p7_pDt <= f_mul4(p6_dDt, p6_fu); p7_pDb <= f_mul4(p6_dDb, p6_fu);
            p7_pWt <= f_mul3(p6_dWt, p6_fu(3 downto 1)); p7_pWb <= f_mul3(p6_dWb, p6_fu(3 downto 1));
            p7_Dt <= p6_Dt; p7_Db <= p6_Db; p7_Wt <= p6_Wt; p7_Wb <= p6_Wb;
            -- 8: top and bottom (x 16)
            p8_Dt <= shift_left(resize(p7_Dt, 15), 4) + p7_pDt;
            p8_Db <= shift_left(resize(p7_Db, 15), 4) + p7_pDb;
            p8_Wt <= signed(shift_left(resize(p7_Wt, 10), 3)) + p7_pWt;
            p8_Wb <= signed(shift_left(resize(p7_Wb, 10), 3)) + p7_pWb;
            -- 9: differences down
            p9_dD <= resize(p8_Db, 16) - resize(p8_Dt, 16);
            p9_dW <= resize(p8_Wb, 11) - resize(p8_Wt, 11);
            p9_Dt <= p8_Dt; p9_Wt <= p8_Wt;
            -- 10: x weight
            p10_pD <= f_mul4(p9_dD, l_fv);
            p10_pW <= f_mul3(p9_dW, l_fv(3 downto 1));
            p10_Dt <= p9_Dt; p10_Wt <= p9_Wt;
            -- 11: the push D (10.2 signed, units of 256 / m9 virtual px) and the picture value L (6.2)
            v_d20 := shift_left(resize(p10_Dt, 20), 4) + p10_pD;
            p11_D <= v_d20(17 downto 6);
            v_w16 := shift_left(resize(p10_Wt, 16), 3) + resize(p10_pW, 16);
            p11_W <= unsigned(v_w16(11 downto 4));
            -- 12: push -> periods (Q20): D x 2^(12 + oct); half-width = Width + 2 L - Camera (mid-grey keeps the
            --     Width setting, black thins the ribbon to a hairline, white fattens it)
            case c_oct is
                when "00"   => p12_off <= shift_left(resize(p11_D, 28), 10);
                when "01"   => p12_off <= shift_left(resize(p11_D, 28), 11);
                when "10"   => p12_off <= shift_left(resize(p11_D, 28), 12);
                when others => p12_off <= shift_left(resize(p11_D, 28), 13);
            end case;
            p12_hw <= signed(resize(c_hw0, 11)) + signed(shift_left(resize(p11_W, 11), 1)) - signed(resize(c_g6, 11));
            q_w(12) <= std_logic_vector(p11_W(7 downto 2));
            for i in 13 to 17 loop q_w(i) <= q_w(i - 1); end loop;
            -- 13: the phase; the half-width, capped
            p13_P <= b_ph + unsigned(p12_off);
            if p12_hw > 500 then p13_hw <= to_unsigned(500, 9);
            elsif p12_hw < 36 then p13_hw <= to_unsigned(36, 9);
            else p13_hw <= unsigned(p12_hw(8 downto 0)); end if;
            -- 14: distance from the ribbon's centre line (0 .. 511 = half a period); ribbon index x 89
            v_fr := p13_P(19 downto 10);
            if v_fr(9) = '1' then p14_tri <= v_fr(8 downto 0); else p14_tri <= not v_fr(8 downto 0); end if;
            v_ix := p13_P(27 downto 20);
            p14_ia <= shift_left(v_ix, 6) + shift_left(v_ix, 4);
            p14_ib <= shift_left(v_ix, 3) + v_ix;
            p14_hw <= p13_hw;
            -- 15: depth inside the ribbon; the hue address
            p15_e <= signed(resize(p14_hw, 11)) - signed(resize(p14_tri, 11));
            r_pal_a <= p14_ia + p14_ib + c_hue;
            -- 16: ROM register
            p16_e <= p15_e;
            -- 17: palette word into fabric; inside flag; shade (16 = full)
            p17_pw <= r_pal_q;
            if p16_e > 0 then p17_in <= '1'; else p17_in <= '0'; end if;
            if s_round = '1' then
                v_e := resize(unsigned(p16_e(10 downto 4)), 8);
                if v_e > 10 then p17_s <= to_unsigned(16, 5); else p17_s <= resize(v_e, 5) + 6; end if;
            else
                p17_s <= to_unsigned(16, 5);
            end if;
            -- 18: both colours in the internal form (Y = (Y10 - 64) / 4, chroma = (C10 - 512) / 4);
            --     Image = the picture's chroma x 2 on a luma of 28 + 3 L
            v_y4 := resize(unsigned(p17_pw(15 downto 12)), 8);
            p18_py <= shift_left(v_y4, 4) - shift_left(v_y4, 1);
            p18_pu <= shift_left(resize(signed(p17_pw(11 downto 6)), 8), 2);
            p18_pv <= shift_left(resize(signed(p17_pw(5 downto 0)), 8), 2);
            v_w6 := resize(unsigned(q_w(17)), 8);
            p18_iy <= shift_left(v_w6, 1) + v_w6 + 28;
            if c17_U > 63 then p18_iu <= to_signed(127, 8);
            elsif c17_U < -63 then p18_iu <= to_signed(-127, 8);
            else p18_iu <= shift_left(c17_U, 1); end if;
            if c17_V > 63 then p18_iv <= to_signed(127, 8);
            elsif c17_V < -63 then p18_iv <= to_signed(-127, 8);
            else p18_iv <= shift_left(c17_V, 1); end if;
            p18_in <= p17_in; p18_s <= p17_s;
            -- 19: select; black outside the ribbons
            if p18_in = '0' then
                p19_y <= (others => '0'); p19_u <= (others => '0'); p19_v <= (others => '0');
            elsif s_img = '1' then
                p19_y <= p18_iy; p19_u <= p18_iu; p19_v <= p18_iv;
            else
                p19_y <= p18_py; p19_u <= p18_pu; p19_v <= p18_pv;
            end if;
            p19_s <= p18_s;
            -- 20: shade (luma x s / 16; chroma x 1, 3/4 or 1/2)
            if p19_s(4) = '1' then
                p20_y <= p19_y; p20_u <= p19_u; p20_v <= p19_v;
            else
                v_y12 := f_mul4(signed(resize(p19_y, 9)), p19_s(3 downto 0));
                p20_y <= unsigned(v_y12(11 downto 4));
                if p19_s(3) = '1' then
                    p20_u <= p19_u - shift_right(p19_u, 2); p20_v <= p19_v - shift_right(p19_v, 2);
                else
                    p20_u <= shift_right(p19_u, 1); p20_v <= shift_right(p19_v, 1);
                end if;
            end if;
            -- 21: luma (Y10 - 64) / 4, chroma code / 4; black and neutral outside the generated avid
            if s_gav_sr(18) = '0' then
                s_y21 <= (others => '0'); s_u21 <= to_unsigned(128, 8); s_v21 <= to_unsigned(128, 8);
            else
                s_y21 <= p20_y;
                s_u21 <= unsigned(p20_u + to_signed(-128, 8));
                s_v21 <= unsigned(p20_v + to_signed(-128, 8));
            end if;
            s_bah <= s_bah(6 downto 0) & s_gav_sr(18);

            -------------------------------------------------------------------
            -- colour store: bilinear across; down the rows the upper or the
            -- lower row is picked per pixel by an 8-pixel ordered dither, which
            -- the output's chroma box (two 8-sums) averages out exactly
            -------------------------------------------------------------------
            -- 11: the taps' left column and weight
            v_ur := signed(resize(b_uc, 26)) - 262144;
            if v_ur(25) = '1' or unsigned(v_ur(24 downto 19)) < resize(c_cmin(5 downto 1), 6) then
                p11_cc0 <= c_cmin(5 downto 1); p11_fuc <= (others => '0');
            elsif unsigned(v_ur(24 downto 19)) >= resize(c_ccmax, 6) then
                p11_cc0 <= c_ccmax; p11_fuc <= (others => '0');
            else
                p11_cc0 <= unsigned(v_ur(23 downto 19)); p11_fuc <= unsigned(v_ur(18 downto 15));
            end if;
            -- 12: sub-bank columns
            if p11_cc0(0) = '1' then a_cce <= p11_cc0(4 downto 1) + 1; else a_cce <= p11_cc0(4 downto 1); end if;
            a_cco   <= p11_cc0(4 downto 1);
            p12_ccp <= p11_cc0(0); p12_fuc <= p11_fuc;
            -- 13: the store's own registers; the row pick
            p13_ccp <= p12_ccp; p13_fuc <= p12_fuc;
            v_thr := s_dx(0) & s_dx(1) & s_dx(2);
            if l_fvc(3 downto 1) > v_thr then p13_d <= '1'; else p13_d <= '0'; end if;
            -- 14: left and right taps of the picked row
            v_rb := l_crp xor p13_d;
            if v_rb = '0' then
                if p13_ccp = '0' then c14_L <= cq00; c14_R <= cq01; else c14_L <= cq01; c14_R <= cq00; end if;
            else
                if p13_ccp = '0' then c14_L <= cq10; c14_R <= cq11; else c14_L <= cq11; c14_R <= cq10; end if;
            end if;
            p14_fuc <= p13_fuc;
            -- 15: differences
            c15_dU <= resize(signed(c14_R(15 downto 8)), 9) - resize(signed(c14_L(15 downto 8)), 9);
            c15_dV <= resize(signed(c14_R(7 downto 0)), 9) - resize(signed(c14_L(7 downto 0)), 9);
            c15_U <= signed(c14_L(15 downto 8)); c15_V <= signed(c14_L(7 downto 0));
            p15_fuc <= p14_fuc;
            -- 16: x weight
            c16_pU <= f_mul3(c15_dU, p15_fuc(3 downto 1)); c16_pV <= f_mul3(c15_dV, p15_fuc(3 downto 1));
            c16_U <= c15_U; c16_V <= c15_V;
            -- 17: the picture's chroma, (C10 - 512) / 4
            v_c13 := shift_left(resize(c16_U, 13), 3) + resize(c16_pU, 13);
            c17_U <= v_c13(10 downto 3);
            v_c13 := shift_left(resize(c16_V, 13), 3) + resize(c16_pV, 13);
            c17_V <= v_c13(10 downto 3);
        end if;
    end process p_pix;

    ---------------------------------------------------------------------------
    -- Output conditioning (the HD HDMI bar fix): chroma through one
    -- [1 2 2 2 2 2 2 2 1]/16 box (two adjacent 8-sums, the 8-back tap from a
    -- block-RAM ring, resync to neutral after 8 blank samples), luma through
    -- [1 2 1]/4 on the same centre, luma 13/16, the blanking gate; the syncs
    -- ride a block-RAM ring of the same latency
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_sc : unsigned(11 downto 0);
        variable v_yl : unsigned(11 downto 0);
        variable v_dl : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            rg_wa <= rg_wa + 1;
            rg_ra <= rg_wa - 5;
            sy_ra <= rg_wa - (C_LAT - 3);
            s_cau <= unsigned(rg_q(15 downto 8)); s_cav <= unsigned(rg_q(7 downto 0));
            syr_c <= syr_q;
            -- 22: the running 8-sums
            if s_bah = "00000000" then
                s_bau <= to_unsigned(1024, 11); s_bav <= to_unsigned(1024, 11);
            else
                s_bau <= s_bau + s_u21 - s_cau;
                s_bav <= s_bav + s_v21 - s_cav;
            end if;
            s_baud <= s_bau; s_bavd <= s_bav;
            q_yd(1) <= std_logic_vector(s_y21);
            for i in 2 to 6 loop q_yd(i) <= q_yd(i - 1); end loop;
            -- 23: chroma (centre 4 px back); luma [1 2 1] on the same centre
            v_sc := resize(s_bau, 12) + resize(s_baud, 12); s_u23 <= v_sc(11 downto 4);
            v_sc := resize(s_bav, 12) + resize(s_bavd, 12); s_v23 <= v_sc(11 downto 4);
            v_yl := resize(unsigned(q_yd(4)), 12) + shift_left(resize(unsigned(q_yd(5)), 12), 1)
                    + resize(unsigned(q_yd(6)), 12) + 64;
            s_y23 <= v_yl(9 downto 0);
            -- 24: luma 13/16
            if s_y23 > 64 then v_dl := s_y23 - 64; else v_dl := (others => '0'); end if;
            s_y24 <= s_y23 - shift_right(v_dl, 3) - shift_right(v_dl, 4);
            s_u24 <= s_u23; s_v24 <= s_v23;
            -- 25: blanking gate
            if s_gav_sr(C_LAT - 2) = '1' then
                s_y25 <= s_y24;
                s_u25 <= shift_left(resize(s_u24, 10), 2);
                s_v25 <= shift_left(resize(s_v24, 10), 2);
            else
                s_y25 <= to_unsigned(64, 10); s_u25 <= to_unsigned(512, 10); s_v25 <= to_unsigned(512, 10);
            end if;
        end if;
    end process p_out;

    data_out.y       <= std_logic_vector(s_y25);
    data_out.u       <= std_logic_vector(s_u25);
    data_out.v       <= std_logic_vector(s_v25);
    data_out.hsync_n <= syr_c(0);
    data_out.vsync_n <= syr_c(1);
    data_out.field_n <= syr_c(2);
    data_out.avid    <= s_gav_sr(C_LAT - 1);

end architecture kelp;
