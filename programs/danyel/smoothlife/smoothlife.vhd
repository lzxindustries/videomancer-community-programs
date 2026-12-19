-- Videomancer SDK - Open source FPGA-based video effects development kit
-- Copyright (C) 2026 Daniel Haugen
-- File: smoothlife.vhd - SmoothLife Program for Videomancer
-- License: GNU General Public License v3.0
-- https://github.com/lzxindustries/videomancer-sdk
--
-- This file is free software: you can redistribute it and/or modify
-- it under the terms of the GNU General Public License as published by
-- the Free Software Foundation, either version 3 of the License, or
-- (at your option) any later version.
--
-- This program is distributed in the hope that it will be useful,
-- but WITHOUT ANY WARRANTY; without even the implied warranty of
-- MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
-- GNU General Public License for more details.
--
-- You should have received a copy of the GNU General Public License
-- along with this program. If not, see <https://www.gnu.org/licenses/>.
--
-- Program Name:
--   SmoothLife
--
-- Author:
--   Daniel Haugen
--
-- Overview:
--   Rafler's SmoothLife on a 240 x 135 grid of 3-bit cells (240 x 121 in
--   NTSC, which has too few lines for 135 rows at two lines each; 240 x 119
--   on the SD HDMI, SD Dual and SD Standalone cores, see C_TRIM), settings tuned
--   in ca_lab: box kernels, logistic sigmoid, smooth time step
--   f += dt (s - f), 1-D error diffusion back to 3 bits, and a tent + bilinear
--   display with an edge-sharpen curve, outline key and four palettes
--   (Mono / Spectrum / Neon / Prism; Neon and Prism replaced Fire and Ice in
--   1.2.0).
--
--   v3 = v2's engine and controls on the YUV core (yuv444_30b, BT.601 full
--   range, as ca_smoothlife_yuv): Y / Cb / Cr in and out, video inject keyed
--   on Y, palette ROM stored as Cr5 Y6 Cb5, grey and black with mid chroma.
--
--   v2 over v1: Radius knob 2..15 (v1 2..10), 1-D error diffusion in
--   place of random dither (smoother fields; a little bit-reversed LFSR
--   noise is kept so regions don't lock), four palettes on S2 + S3 (S3 was
--   Video Inject; inject is now set by P5 alone), Breathe on S4 (a slow LFO swings Birth / Survival so the
--   blobs swell and die back; replaces Habitat),
--   Outline on S5 (was Bypass): keys a contour band around level 128, so
--   only the blob edges light up; in colour each line takes the palette
--   by the direction its edge faces, so the colours ride round each blob.
--   Disturb on the fader (was Seed Density,
--   now fixed at 25 %): random splash fields fill or clear random tiles
--   of the running state.
--
--   1.2.0: meets 74.25 MHz on the HD targets. The cell update has three more
--   pipeline stages (time step over three clocks, error diffusion over two),
--   the next line's engine row is worked out during the line, and the tile
--   hash sits one stage after the cell tick. Same picture and controls; only
--   the dither noise is sampled two clocks later.
--
--   Memory: the grid is three 1-bit planes (16 cells per word, 24 BRAM).
--   The update is in place, one cell row at a time, in step with the scan:
--     line 1 of row y (pass A): running column sums move down one row,
--        CS_o[x] += old[y+ra] - old[y-ra-1], CS_i[x] += old[y+ri] - old[y-ri-1],
--        and old row y is copied into a 12-row window of old values.
--        Old rows above y come from the window, rows at or below y from
--        frame RAM. Top and bottom edges reflect.
--     line 2 of row y (pass B): horizontal running sums of CS give the
--        inner box (m) and outer ring (n) per cell; the transition and
--        error diffusion produce the new row, written back in place.
--   Column sums are rebuilt from rows 0..ra in vertical blanking.
--   Horizontal edges wrap.
--
--   The display reads frame RAM directly (4 rows around each output line),
--   so it may show a row a generation early; at one smooth step per frame
--   this is not visible.
--
--   Video Inject samples the line being scanned, but the engine works two
--   cell rows ahead, so it seeds two cell rows below the video.
--
-- Resources:
--   Frame RAM 3 x 2048 x 16 (C_TRIM: 3 x 1792 x 16, 3 block RAMs fewer),
--   window 3 x 256 x 16, column sums 2 x 256 x 16,
--   s(n, m) table 512 x 8, palette ROM 256 x 16 (4 x 64): 31 BRAM, plus 1 in the
--   core's sync delay on analog / dual configs = 32. lfsr16.
--   (The error row RAM s_err is never written; synthesis removes it.)
--
-- Pipeline (C_PROCESSING_DELAY_CLKS = 20), display path:
--   1     : input register, positions
--   2-6   : column cells, vertical tent + lerp, column shift register
--   7-10  : horizontal tent + lerp, level
--   11-13 : smooth level, edge sharpen
--   14-16 : outline key (distance from 128, band, select)
--   17    : grey level / palette ROM read
--   18    : wet
--   19    : blanking mux
--   20    : padding (total divisible by 4)
--
-- Parameters:
--   Pot 1  (registers_in(0))    : Birth         (birth interval centre)
--   Pot 2  (registers_in(1))    : Survival      (survival interval centre)
--   Pot 3  (registers_in(2))    : Radius        (outer ra 2..15, inner ri = (ra+1)/3)
--   Pot 4  (registers_in(3))    : Rate          (dt 1/64..1, 16 steps, < 8 frozen)
--   Pot 5  (registers_in(4))    : Video Inject  (0 off .. 100 %: luma > 1023 - P5 seeds cells)
--   Pot 6  (registers_in(5))    : Edge Sharpen  (16 steps, x1..x32)
--   Tog 7  (registers_in(6)(0)) : Reseed        (Run / Hold)
--   Tog 8  (registers_in(6)(1)) : Palette LSB   (S3 S2: 00 Mono, 01 Spectrum,
--   Tog 9  (registers_in(6)(2)) : Palette MSB    10 Neon, 11 Prism)
--   Tog 10 (registers_in(6)(3)) : Breathe       (Birth / Survival LFO, 512 fields)
--   Tog 11 (registers_in(6)(4)) : Outline       (Off / On)
--   Fader  (registers_in(7))    : Disturb       (0 off; splash chance and tile density)
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.core_config_pkg.all;
use work.all;

architecture smoothlife of program_top is

    constant C_PROCESSING_DELAY_CLKS : integer := 20;
    constant C_DRY_OUT_TAP           : integer := 17;

    constant C_COLS : integer := 240;
    -- The SD HDMI, SD Dual and SD Standalone cores use 3 or 4 block RAMs
    -- themselves (HD and SD Analog: 1). There the grid has 119 rows instead
    -- of 135 (121 in NTSC), which frees three: 119 x 15 words fit 7 block
    -- RAMs per plane instead of 8.
    constant C_TRIM : boolean := C_ENABLE_SD and not C_ENABLE_ANALOG;
    function sel(c : boolean; a, b : integer) return integer is
    begin
        if c then return a; else return b; end if;
    end function;
    constant C_ROWS   : integer := sel(C_TRIM, 119, 135);
    constant C_FDEPTH : integer := sel(C_TRIM, 1792, 2048);   -- frame RAM words per plane
    constant C_WPR  : integer := 15;    -- words per row per plane
    constant C_NWIN : integer := 17;    -- window rows (ra max 15 + 2; 17 x 15 words fits 256)

    type t_u8_64 is array (0 to 63) of unsigned(7 downto 0);
    -- logistic 255 / (1 + exp(-z)), z = (i - 32 + 0.5) / 4
    constant C_SIG : t_u8_64 := (
        to_unsigned(0,8), to_unsigned(0,8), to_unsigned(0,8), to_unsigned(0,8), to_unsigned(0,8), to_unsigned(0,8), to_unsigned(0,8), to_unsigned(1,8),
        to_unsigned(1,8), to_unsigned(1,8), to_unsigned(1,8), to_unsigned(2,8), to_unsigned(2,8), to_unsigned(2,8), to_unsigned(3,8), to_unsigned(4,8),
        to_unsigned(5,8), to_unsigned(7,8), to_unsigned(8,8), to_unsigned(11,8), to_unsigned(14,8), to_unsigned(17,8), to_unsigned(22,8), to_unsigned(27,8),
        to_unsigned(34,8), to_unsigned(42,8), to_unsigned(51,8), to_unsigned(62,8), to_unsigned(75,8), to_unsigned(89,8), to_unsigned(104,8), to_unsigned(120,8),
        to_unsigned(135,8), to_unsigned(151,8), to_unsigned(166,8), to_unsigned(180,8), to_unsigned(193,8), to_unsigned(204,8), to_unsigned(213,8), to_unsigned(221,8),
        to_unsigned(228,8), to_unsigned(233,8), to_unsigned(238,8), to_unsigned(241,8), to_unsigned(244,8), to_unsigned(247,8), to_unsigned(248,8), to_unsigned(250,8),
        to_unsigned(251,8), to_unsigned(252,8), to_unsigned(253,8), to_unsigned(253,8), to_unsigned(253,8), to_unsigned(254,8), to_unsigned(254,8), to_unsigned(254,8),
        to_unsigned(254,8), to_unsigned(255,8), to_unsigned(255,8), to_unsigned(255,8), to_unsigned(255,8), to_unsigned(255,8), to_unsigned(255,8), to_unsigned(255,8));

    -- per outer radius 2..10: inner radius, 2^18 / (7 Ni), 2^18 / (7 (No - Ni))
    type t_int_arr is array (0 to 15) of integer;
    constant C_RI : t_int_arr := (1, 1, 1, 1, 1, 2, 2, 2, 3, 3, 3, 4, 4, 4, 5, 5);
    -- Table indices per cell are plain shifts of the raw sums:
    --   mi = min(7, H_i >> KM), ni = min(63, (H_o - H_i) >> KN)
    -- and the builder converts a bucket back to m, n (x1024) with
    --   2^18 / (7 Ni) = RMF, 2^18 / (7 (No - Ni)) = RNF
    constant C_KM  : t_int_arr := (3, 3, 3, 3, 3, 5, 5, 5, 6, 6, 6, 6, 6, 6, 7, 7);
    constant C_KN  : t_int_arr := (1, 1, 1, 2, 3, 3, 4, 4, 5, 5, 5, 6, 6, 6, 6, 6);
    constant C_RMF : t_int_arr := (4161, 4161, 4161, 4161, 4161, 1498, 1498, 1498, 764, 764, 764, 462, 462, 462, 309, 309);
    constant C_RNF : t_int_arr := (2341, 2341, 2341, 936, 520, 390, 260, 187, 156, 120, 96, 84, 69, 58, 52, 45);

    type t_u8_8 is array (0 to 7) of unsigned(7 downto 0);
    constant C_F8 : t_u8_8 := (to_unsigned(0,8), to_unsigned(36,8), to_unsigned(73,8), to_unsigned(109,8),
                               to_unsigned(146,8), to_unsigned(182,8), to_unsigned(219,8), to_unsigned(255,8));

    function sig_idx(x : signed) return integer is
    begin
        if x < -32 then return 0;
        elsif x > 31 then return 63;
        else return to_integer(x) + 32;
        end if;
    end function;

    -- signed x unsigned as |x| * y with the sign put back (smaller than a
    -- full signed multiplier on iCE40)
    function smul(x : signed; y : unsigned) return signed is
        variable a : unsigned(x'length - 1 downto 0);
        variable m : unsigned(x'length + y'length - 1 downto 0);
    begin
        if x(x'high) = '1' then a := unsigned(-x); else a := unsigned(x); end if;
        m := a * y;
        if x(x'high) = '1' then return -signed(m); else return signed(m); end if;
    end function;

    -- row * 15 (words per row)
    function row15(r : unsigned(7 downto 0)) return unsigned is
    begin
        return resize(shift_left(resize(r, 11), 4) - resize(r, 11), 11);
    end function;

    function bit3(p0, p1, p2 : std_logic_vector(15 downto 0); i : unsigned(3 downto 0)) return unsigned is
        variable v : unsigned(2 downto 0);
    begin
        v := p2(to_integer(i)) & p1(to_integer(i)) & p0(to_integer(i));
        return v;
    end function;

    -- ------------------------------------------------------------------------
    -- Controls
    -- ------------------------------------------------------------------------
    signal s_ra_live : unsigned(3 downto 0) := to_unsigned(9, 4);
    signal s_ra      : unsigned(3 downto 0) := to_unsigned(9, 4);
    signal s_ri      : unsigned(3 downto 0) := to_unsigned(3, 4);
    signal s_rm      : unsigned(12 downto 0) := (others => '0');
    signal s_rn      : unsigned(12 downto 0) := (others => '0');
    signal s_km      : unsigned(2 downto 0) := (others => '0');
    signal s_kn      : unsigned(2 downto 0) := (others => '0');
    signal s_cb, s_cd : unsigned(9 downto 0) := (others => '0');
    signal s_cb_k, s_cd_k : unsigned(9 downto 0) := (others => '0');   -- knob centres, before Breathe
    signal s_b1, s_b2, s_d1, s_d2 : signed(11 downto 0) := (others => '0');
    signal s_db1, s_db2 : signed(11 downto 0) := (others => '0');   -- d1-b1, d2-b2
    -- dt = 2^-dt_a + 2^-dt_b (dt_b off when s_dt_bo = '1'), 16 steps 1/64 .. 1
    signal s_dt_a    : unsigned(2 downto 0) := (others => '0');
    signal s_dt_b    : unsigned(2 downto 0) := (others => '0');
    signal s_dt_bo   : std_logic := '1';
    signal s_run     : std_logic := '0';
    -- edge sharpen gain = (1 << sh_a) + term(sh_b), 16 steps x1 .. x32
    signal s_sh_a    : unsigned(2 downto 0) := (others => '0');      -- 0..5: x1 .. x32
    signal s_sh_b    : unsigned(2 downto 0) := (others => '0');      -- 0: none, 1: /4, 2: /2, 3: x1, 4: x2, 5: x4, 6: x8
    signal s_reseed  : std_logic := '0';
    signal s_smooth  : std_logic := '1';
    constant C_FILL6 : unsigned(5 downto 0) := to_unsigned(16, 6);    -- seed density 16 / 64 (25 %)
    signal s_breathe : std_logic := '0';
    signal s_br_ph   : unsigned(8 downto 0) := (others => '0');       -- Breathe LFO phase, +1 per field
    signal s_br_off  : signed(9 downto 0) := (others => '0');         -- -64..63 (x1024)
    signal s_outline : std_logic := '0';
    signal s_dist_amt : unsigned(9 downto 0) := (others => '0');      -- Disturb fader
    signal s_inj_thr : unsigned(9 downto 0) := (others => '1');   -- 1023 - P5 (1023 = off)
    signal s_pal_sel : unsigned(1 downto 0) := "00";              -- S3 & S2

    -- ------------------------------------------------------------------------
    -- Delay line
    -- ------------------------------------------------------------------------
    type t_px is record
        y, u, v : std_logic_vector(9 downto 0);
        avid, hs, vs, fld : std_logic;
    end record;
    constant C_PX0 : t_px := ((others => '0'), (others => '0'), (others => '0'), '0', '1', '1', '1');
    type t_px_arr is array (0 to C_PROCESSING_DELAY_CLKS - 1) of t_px;
    signal s_d : t_px_arr := (others => C_PX0);

    -- YUV core: channel slots carry Y / Cb / Cr; luma for video inject is Y
    function lum(p : t_px) return unsigned is
    begin
        return unsigned(p.y);
    end function;

    -- edge direction 0..15 counter-clockwise from +x: quadrant from the
    -- slope signs, sector r = 0..3 from |gy| / |gx| (< 1/2, < 1, < 2, more)
    function dir16(sx, sy, r0, r1, r2 : std_logic) return unsigned is
        variable v_r : unsigned(1 downto 0);
    begin
        if r0 = '1' then v_r := "00"; elsif r1 = '1' then v_r := "01";
        elsif r2 = '0' then v_r := "10"; else v_r := "11"; end if;
        if sx = '0' and sy = '0' then return "00" & v_r;
        elsif sx = '1' and sy = '0' then return "01" & (not v_r);
        elsif sx = '1' and sy = '1' then return "10" & v_r;
        else return "11" & (not v_r); end if;
    end function;

    -- ------------------------------------------------------------------------
    -- Measurement, steps (cells per pixel / line, 16.16)
    -- ------------------------------------------------------------------------
    signal s_vs_prev  : std_logic := '1';
    signal s_step_x   : unsigned(15 downto 0) := to_unsigned(8192, 16);
    signal s_step_y   : unsigned(15 downto 0) := to_unsigned(8192, 16);

    -- stage 1 positions
    signal s1_avid    : std_logic := '0';
    signal s1_pe      : unsigned(23 downto 0) := (others => '0');     -- engine x (16.16, 8 int)
    signal s1_ex      : unsigned(7 downto 0) := (others => '0');
    signal s1_tick    : std_logic := '0';
    signal s1_pd      : signed(25 downto 0) := (others => '0');       -- display x (centred)
    signal s1_xd      : signed(9 downto 0) := (others => '0');
    signal s1_fx      : unsigned(7 downto 0) := (others => '0');
    signal s1_cstep   : std_logic := '0';
    signal s1_first   : std_logic := '0';

    -- line / field state
    signal s_pey      : unsigned(23 downto 0) := (others => '0');
    signal s_ye       : unsigned(7 downto 0) := (others => '0');
    signal s_lic      : unsigned(1 downto 0) := (others => '0');
    -- next line's engine row, worked out during the line (1.2.0, for 74.25 MHz)
    signal s_n_ye, s_n_er : unsigned(7 downto 0) := (others => '0');
    signal s_n_lic    : unsigned(1 downto 0) := (others => '0');
    signal s_n_ok     : std_logic := '0';
    signal s_pdy      : signed(25 downto 0) := (others => '0');
    signal s_rs       : std_logic := '0';      -- reseed this field
    signal s_dist     : std_logic := '0';      -- Disturb splash this field
    signal s_dist_thr : unsigned(5 downto 0) := (others => '0');   -- splash tile density / 64
    signal s_first    : std_logic := '1';
    signal s_gen      : std_logic := '0';      -- writes enabled this field
    -- Last grid row in use. A row needs two scan lines (pass A, pass B), so
    -- the step must stay below half a row per line. NTSC has only 243 lines
    -- per field: it runs 121 rows (0..120) instead of 135.
    signal s_last     : unsigned(7 downto 0) := to_unsigned(C_ROWS - 1, 8);
    signal s_ntsc     : std_logic := '0';      -- C_TRIM only: the display runs one row later
    -- Field start. The engine needs the blank lines after vsync for its
    -- set-up (column sums, rows 0 and 1). The SDK sync generator (standalone)
    -- blanks only once per frame in interlaced modes, so the second field's
    -- vsync falls inside active video. s_hgap is the number of lines from
    -- vsync to the first active line, measured on a field that has the gap;
    -- a field without it skips that many lines first (s_arm = '0'), which
    -- also puts its picture at the right height.
    signal s_hcnt, s_hgap : unsigned(4 downto 0) := (others => '0');
    signal s_seen     : std_logic := '0';      -- an active line has started this field
    signal s_arm      : std_logic := '0';      -- lines count from here

    -- ------------------------------------------------------------------------
    -- RAMs
    -- ------------------------------------------------------------------------
    type t_ram2k is array (0 to C_FDEPTH - 1) of std_logic_vector(15 downto 0);
    type t_ram256 is array (0 to 255) of std_logic_vector(15 downto 0);
    signal s_fr0, s_fr1, s_fr2 : t_ram2k := (others => (others => '0'));
    signal s_slot     : std_logic := '0';
    signal s_eng_ra   : unsigned(10 downto 0) := (others => '0');
    signal s_dsp_ra   : unsigned(10 downto 0) := (others => '0');
    signal s_f_rd0, s_f_rd1, s_f_rd2 : std_logic_vector(15 downto 0) := (others => '0');
    signal s_f_we     : std_logic := '0';
    signal s_f_wa     : unsigned(10 downto 0) := (others => '0');
    signal s_f_wd0, s_f_wd1, s_f_wd2 : std_logic_vector(15 downto 0) := (others => '0');

    signal s_wn0, s_wn1, s_wn2 : t_ram256 := (others => (others => '0'));
    signal s_w_ra     : unsigned(7 downto 0) := (others => '0');
    signal s_w_rd0, s_w_rd1, s_w_rd2 : std_logic_vector(15 downto 0) := (others => '0');
    signal s_w_we     : std_logic := '0';
    signal s_w_wa     : unsigned(7 downto 0) := (others => '0');
    signal s_w_wd0, s_w_wd1, s_w_wd2 : std_logic_vector(15 downto 0) := (others => '0');

    signal s_csa, s_csb : t_ram256 := (others => (others => '0'));
    signal s_ca_ra, s_cb_ra : unsigned(7 downto 0) := (others => '0');
    signal s_ca_rd, s_cb_rd : std_logic_vector(15 downto 0) := (others => '0');
    signal s_cs_we    : std_logic := '0';
    signal s_cs_wa    : unsigned(7 downto 0) := (others => '0');
    signal s_cs_wd    : std_logic_vector(15 downto 0) := (others => '0');

    signal s_err      : t_ram256 := (others => (others => '0'));
    signal s_e_ra     : unsigned(7 downto 0) := (others => '0');
    signal s_e_rd     : std_logic_vector(15 downto 0) := (others => '0');
    signal s_e_we     : std_logic := '0';
    signal s_e_wa     : unsigned(7 downto 0) := (others => '0');
    signal s_e_wd     : std_logic_vector(15 downto 0) := (others => '0');

    -- ------------------------------------------------------------------------
    -- Pass A / init sequencer (runs on engine slots)
    -- ------------------------------------------------------------------------
    type t_amode is (A_IDLE, A_INIT, A_PASS);
    signal s_amode    : t_amode := A_IDLE;
    signal s_a_start  : std_logic := '0';
    signal s_a_wait   : unsigned(5 downto 0) := (others => '0');
    signal s_a_y      : unsigned(7 downto 0) := (others => '0');   -- row (pass) or j (init)
    signal s_a_ynext  : unsigned(7 downto 0) := (others => '0');
    signal s_a_w      : unsigned(3 downto 0) := (others => '0');
    signal s_a_ph     : unsigned(4 downto 0) := (others => '0');
    signal s_a_prep   : unsigned(4 downto 0) := (others => '0');
    signal s_pi, s_pm : signed(9 downto 0) := (others => '0');
    type t_src is array (0 to 3) of unsigned(7 downto 0);         -- word-0 address of each source row
    signal s_src_base : t_src := (others => (others => '0'));
    signal s_src_win  : std_logic_vector(0 to 3) := (others => '0');
    signal s_srcf_base : unsigned(10 downto 0) := (others => '0');  -- frame RAM row base (11 bit)
    type t_srcf is array (0 to 3) of unsigned(10 downto 0);
    signal s_srcf     : t_srcf := (others => (others => '0'));
    type t_word3 is array (0 to 2) of std_logic_vector(15 downto 0);
    signal s_a_da, s_a_db : t_word3 := (others => (others => '0'));    -- enter / leave row words
    signal s_a_i      : unsigned(4 downto 0) := (others => '0');
    signal s_a_inner  : std_logic := '0';
    signal s_wslot    : unsigned(4 downto 0) := (others => '0');     -- window slot of the current pass-A row (0..16)
    signal s_a_csv    : std_logic := '0';
    signal s_a_ci     : unsigned(3 downto 0) := (others => '0');

    -- ------------------------------------------------------------------------
    -- Pass B
    -- ------------------------------------------------------------------------
    signal s_bnext    : std_logic := '0';     -- next line is a pass-B line
    signal s_bline    : std_logic := '0';     -- this line is a pass-B line
    signal s_by_next, s_by : unsigned(7 downto 0) := (others => '0');
    signal s_bslot_next, s_bslot : unsigned(4 downto 0) := (others => '0');
    signal s_pre_k    : unsigned(5 downto 0) := (others => '1');
    signal s_pre_v1, s_pre_v2 : std_logic := '0';
    signal s_pre_d1, s_pre_d2 : signed(5 downto 0) := (others => '0');
    signal s_ho       : unsigned(12 downto 0) := (others => '0');
    signal s_hi       : unsigned(9 downto 0) := (others => '0');
    signal s_tk1, s_tk2, s_tk3 : std_logic := '0';
    signal s_tx1, s_tx2, s_tx3 : unsigned(7 downto 0) := (others => '0');
    signal s_tf3      : unsigned(2 downto 0) := (others => '0');
    signal s_ti1, s_ti2, s_ti3 : std_logic := '0';
    signal s_tq1, s_tq2, s_tq3 : unsigned(2 downto 0) := (others => '0');
    signal s_tr2, s_tr3 : std_logic := '0';   -- tile write
    signal s_tp2, s_tp3 : std_logic := '0';   -- tile value: 1 = fill, 0 = clear
    signal s_ty23     : unsigned(10 downto 0) := (others => '0');   -- row term of the tile hash
    signal s_eo, s_ei : unsigned(7 downto 0) := (others => '0');
    signal s_pt_eo, s_pt_ei, s_pt_lo, s_pt_li, s_lv_o, s_lv_i : unsigned(7 downto 0) := (others => '0');
    signal s_ein2, s_ein3 : signed(10 downto 0) := (others => '0');
    signal s_bbase    : unsigned(7 downto 0) := (others => '0');   -- window slot base of the pass-B row
    signal s_cur_by, s_cur_bbase, s_sb_bbase : unsigned(7 downto 0) := (others => '0');
    signal s_vseq     : unsigned(2 downto 0) := (others => '0');
    signal s_ia_start : std_logic := '0';
    signal s_ia_y     : unsigned(7 downto 0) := (others => '0');
    signal s_sb_run, s_sb_pre : std_logic := '0';
    signal s_sb_row, s_sb_ex : unsigned(7 downto 0) := (others => '0');
    signal s_sb_cnt   : unsigned(1 downto 0) := (others => '0');
    signal s_sb_wait  : unsigned(5 downto 0) := (others => '0');
    signal s_wbase    : unsigned(7 downto 0) := (others => '0');   -- window slot base of the pass-A row
    signal s_tile_seed : std_logic_vector(11 downto 0) := (others => '0');
    signal s_tile_k   : integer range 1 to 3 := 1;   -- tile = 2^k cells square

    -- cell stream into the transition pipeline
    signal s_c_v      : std_logic := '0';
    signal s_c_x      : unsigned(7 downto 0) := (others => '0');
    signal s_c_ho     : unsigned(12 downto 0) := (others => '0');
    signal s_c_hi     : unsigned(9 downto 0) := (others => '0');
    signal s_c_f      : unsigned(2 downto 0) := (others => '0');
    signal s_c_ein    : signed(10 downto 0) := (others => '0');
    signal s_c_inj    : std_logic := '0';
    signal s_c_q      : unsigned(2 downto 0) := (others => '0');
    signal s_c_tile   : std_logic := '0';
    signal s_c_pol    : std_logic := '0';

    -- ------------------------------------------------------------------------
    -- Transition: s(n, m) lookup table (64 n x 8 m, one BRAM), rebuilt in the
    -- background from the knobs; per cell only m, n, the table read, the
    -- time step and error diffusion remain.
    -- ------------------------------------------------------------------------
    constant C_TP : integer := 10;
    type t_vec_tp  is array (1 to C_TP) of std_logic;
    type t_x_tp    is array (1 to C_TP) of unsigned(7 downto 0);
    type t_f_tp    is array (1 to C_TP) of unsigned(2 downto 0);
    type t_e_tp    is array (1 to C_TP) of signed(10 downto 0);
    signal p_v, p_inj, p_tile, p_pol : t_vec_tp := (others => '0');
    signal p_x : t_x_tp := (others => (others => '0'));
    signal p_f, p_q : t_f_tp := (others => (others => '0'));
    signal p_ein : t_e_tp := (others => (others => '0'));
    signal t1_mn  : unsigned(9 downto 0) := (others => '0');
    signal t1_nn  : unsigned(12 downto 0) := (others => '0');
    signal t2_mi  : unsigned(2 downto 0) := (others => '0');
    signal t2_ni  : unsigned(5 downto 0) := (others => '0');
    signal t5_val : unsigned(7 downto 0) := (others => '0');
    -- T5 runs over three clocks (1.2.0, for 74.25 MHz): difference, shifts, sum
    signal t5a_d, t5b_st : signed(9 downto 0) := (others => '0');
    signal t5a_f8, t5b_f8 : unsigned(7 downto 0) := (others => '0');
    signal s_carry : signed(10 downto 0) := (others => '0');
    signal s_acc_m1, s_acc_0 : signed(10 downto 0) := (others => '0');
    signal s_eflush : std_logic := '0';
    signal t6_q   : signed(13 downto 0) := (others => '0');     -- 7 f + noise + half, x256
    signal s_derr : signed(9 downto 0) := (others => '0');      -- row error carried to the next cell
    signal t6_lvl : unsigned(2 downto 0) := (others => '0');
    signal t6_e   : signed(13 downto 0) := (others => '0');     -- t6_q + error carried in

    type t_lut is array (0 to 511) of std_logic_vector(7 downto 0);
    signal s_lut     : t_lut := (others => (others => '0'));
    signal s_lut_ra  : unsigned(8 downto 0) := (others => '0');
    signal s_lut_rd  : std_logic_vector(7 downto 0) := (others => '0');
    signal s_lut_we  : std_logic := '0';
    signal s_lut_wa  : unsigned(8 downto 0) := (others => '0');
    signal s_lut_wd  : std_logic_vector(7 downto 0) := (others => '0');
    -- table builder (one shared multiplier)
    signal s_bl_e    : unsigned(8 downto 0) := (others => '0');
    signal s_bl_st   : unsigned(3 downto 0) := (others => '0');
    signal s_bl_m, s_bl_n : signed(12 downto 0) := (others => '0');
    signal s_bl_si   : unsigned(5 downto 0) := (others => '0');
    signal s_mu_acc, s_mu_a : signed(25 downto 0) := (others => '0');
    signal s_mu_b    : unsigned(12 downto 0) := (others => '0');
    signal s_mu_cnt  : unsigned(3 downto 0) := (others => '0');
    signal s_mu_busy : std_logic := '0';
    signal s_mu_ld   : std_logic := '0';
    signal s_op_a    : signed(12 downto 0) := (others => '0');
    signal s_op_b    : unsigned(12 downto 0) := (others => '0');
    signal s_bl_am, s_bl_s1, s_bl_s2 : unsigned(7 downto 0) := (others => '0');
    signal s_bl_lo, s_bl_hi : signed(11 downto 0) := (others => '0');
    signal s_pk0, s_pk1, s_pk2 : std_logic_vector(15 downto 0) := (others => '0');

    signal s_lfsr : std_logic_vector(15 downto 0);
    signal s_dith : std_logic_vector(7 downto 0);     -- lfsr(7..0) bit-reversed

    -- ------------------------------------------------------------------------
    -- Display
    -- ------------------------------------------------------------------------
    signal s_drow_next : t_src := (others => (others => '0'));   -- row numbers for the next line
    type t_dbase is array (0 to 3) of unsigned(10 downto 0);
    signal s_drow     : t_src := (others => (others => '0'));    -- display rows of this line
    signal s_fy_next, s_fy : unsigned(7 downto 0) := (others => '0');
    type t_dwords is array (0 to 3) of t_word3;
    signal s_dcur, s_dnxt : t_dwords := (others => (others => (others => '0')));
    signal s_dpre     : unsigned(3 downto 0) := (others => '1');   -- line prefetch counter
    signal s_dgrp     : unsigned(2 downto 0) := (others => '1');   -- in-line group fetch counter
    signal s_dgrp_w   : unsigned(3 downto 0) := (others => '0');
    signal s_dpre_go  : std_logic := '0';
    signal s_drow_go  : std_logic := '0';
    signal s_dreq_row : unsigned(1 downto 0) := (others => '0');
    signal s_dreq_nxt : std_logic := '0';
    signal s_dreq_v   : std_logic := '0';
    signal s_dgrp_trigger : std_logic := '0';
    signal s_dgrp_wnext   : unsigned(3 downto 0) := (others => '0');

    signal d2_a, d2_b, d2_c, d2_d : unsigned(2 downto 0) := (others => '0');
    signal s1b_c     : unsigned(7 downto 0) := (others => '0');
    signal s1b_cstep, s1b_first, s1b_sw : std_logic := '0';
    signal s1b_fx    : unsigned(7 downto 0) := (others => '0');
    signal d2_cs, d3_cs, d4_cs, d5_cs : std_logic := '0';
    signal d2_first, d3_first, d4_first : std_logic := '0';
    signal d3_tv0 : unsigned(4 downto 0) := (others => '0');
    signal d3_dmag : unsigned(4 downto 0) := (others => '0');
    signal d3_dneg : std_logic := '0';
    signal d3_b, d3_c, d4_b, d4_c : unsigned(2 downto 0) := (others => '0');
    signal d4_v   : unsigned(12 downto 0) := (others => '0');
    signal s_vm1, s_v0, s_v1, s_v2 : unsigned(12 downto 0) := (others => '0');
    signal s_nb0, s_nc0, s_nb1, s_nc1, s_nb2, s_nc2 : unsigned(2 downto 0) := (others => '0');
    type t_fx_pipe is array (2 to 7) of unsigned(7 downto 0);
    signal s_fxp  : t_fx_pipe := (others => (others => '0'));
    signal d6_t0  : unsigned(14 downto 0) := (others => '0');
    signal d6_dm  : unsigned(14 downto 0) := (others => '0');
    signal d6_neg, d7_neg : std_logic := '0';
    signal d7_m   : unsigned(13 downto 0) := (others => '0');
    signal d6_blk : unsigned(2 downto 0) := (others => '0');
    signal d7_l   : unsigned(14 downto 0) := (others => '0');
    signal d7_t0  : unsigned(14 downto 0) := (others => '0');
    signal d7_blk, d8_blk : unsigned(2 downto 0) := (others => '0');
    signal d8_l   : unsigned(7 downto 0) := (others => '0');
    signal d9_u0  : unsigned(7 downto 0) := (others => '0');
    signal d10_t  : signed(13 downto 0) := (others => '0');    -- |(u0 - 128) x 32| < 4096
    signal d11_u  : unsigned(7 downto 0) := (others => '0');
    -- outline: F1 distance from 128, F2 band, F3 select
    signal f1_d   : unsigned(6 downto 0) := (others => '0');    -- |u - 128|
    signal f2_o   : unsigned(7 downto 0) := (others => '0');    -- key: 255 / 0
    signal f1_u, f2_u : unsigned(7 downto 0) := (others => '0');
    signal f3_u   : unsigned(7 downto 0) := (others => '0');
    signal f3_i   : unsigned(5 downto 0) := (others => '0');    -- palette level
    signal f3_k, d12_k : std_logic := '0';                     -- outline key
    signal d12_y  : unsigned(9 downto 0) := (others => '0');
    -- outline colour: edge direction from the local slope (16 directions)
    signal d3_vd, d4_vd : signed(4 downto 0) := (others => '0');   -- vertical slope of a column
    signal s_gw0, s_gw1, s_gw2 : signed(4 downto 0) := (others => '0');
    signal d6_gy  : signed(5 downto 0) := (others => '0');
    signal g7_a, g7_b : unsigned(7 downto 0) := (others => '0');   -- |gx|, |gy| (matched scale)
    signal g7_sx, g7_sy : std_logic := '0';
    signal g8_r0, g8_r1, g8_r2 : std_logic := '0';                  -- 2b < a, b < a, 2a < b
    signal g8_sx, g8_sy : std_logic := '0';
    type t_dir_d is array (9 to 13) of unsigned(3 downto 0);
    signal s_dir  : t_dir_d := (others => (others => '0'));         -- s_dir(9) = D9 .. (13) = F2
    type t_dir_idx is array (0 to 15) of unsigned(5 downto 0);
    -- direction -> palette level, a triangle around the circle (no seam)
    constant C_DIR_IDX : t_dir_idx := (
        to_unsigned(16, 6), to_unsigned(22, 6), to_unsigned(28, 6), to_unsigned(34, 6),
        to_unsigned(40, 6), to_unsigned(46, 6), to_unsigned(52, 6), to_unsigned(58, 6),
        to_unsigned(63, 6), to_unsigned(58, 6), to_unsigned(52, 6), to_unsigned(46, 6),
        to_unsigned(40, 6), to_unsigned(34, 6), to_unsigned(28, 6), to_unsigned(22, 6));
    -- Palette ROM (1 BRAM): address = palette & level (4 x 64), data
    -- Cr5 Y6 Cb5 (BT.601 full range); contents from gen_palette.py. Mono is d12_y.
    type t_pal is array (0 to 255) of std_logic_vector(15 downto 0);
    constant C_PALETTE : t_pal := (
        x"8010", x"8030", x"8050", x"8070", x"8090", x"80B0", x"80D0", x"80F0",
        x"8110", x"8130", x"8150", x"8170", x"8190", x"81B0", x"81D0", x"81F0",
        x"8210", x"8230", x"8250", x"8270", x"8290", x"82B0", x"82D0", x"82F0",
        x"8310", x"8330", x"8350", x"8370", x"8390", x"83B0", x"83D0", x"83F0",
        x"8410", x"8430", x"8450", x"8470", x"8490", x"84B0", x"84D0", x"84F0",
        x"8510", x"8530", x"8550", x"8570", x"8590", x"85B0", x"85D0", x"85F0",
        x"8610", x"8630", x"8650", x"8670", x"8690", x"86B0", x"86D0", x"86F0",
        x"8710", x"8730", x"8750", x"8770", x"8790", x"87B0", x"87D0", x"87F0",
        x"8010", x"8830", x"884F", x"908F", x"90CE", x"990E", x"994D", x"99AC",
        x"9A0B", x"9A6A", x"9AE9", x"9368", x"93E7", x"8C46", x"8C86", x"84A5",
        x"7CE5", x"7505", x"6524", x"5D44", x"5564", x"4564", x"3D44", x"2D04",
        x"24E5", x"1CA5", x"14A6", x"14C8", x"14E9", x"14EA", x"150B", x"0D0D",
        x"0D2E", x"0D2F", x"0D51", x"0D72", x"0573", x"0594", x"0596", x"0D36",
        x"14D7", x"1C78", x"2419", x"33BA", x"3B5B", x"42FB", x"4A9C", x"523D",
        x"59DE", x"617F", x"691F", x"711F", x"795F", x"897F", x"91BE", x"99DE",
        x"AA1E", x"B23D", x"BA7D", x"C29C", x"D2DC", x"DAFB", x"E33B", x"EB5B",
        x"8010", x"8052", x"8873", x"88B5", x"90F6", x"9118", x"9959", x"997A",
        x"997A", x"997A", x"997A", x"997A", x"997A", x"997A", x"997A", x"997A",
        x"A9B9", x"B1F8", x"C237", x"D275", x"DAB4", x"EB13", x"F333", x"F333",
        x"F333", x"F333", x"F333", x"F333", x"F333", x"F333", x"EB90", x"E3CE",
        x"DC2C", x"D489", x"CCE7", x"C544", x"BD64", x"BD64", x"BD64", x"BD64",
        x"BD64", x"BD64", x"BD64", x"BD64", x"A546", x"8528", x"6CEB", x"54CD",
        x"3CAF", x"1C91", x"1C91", x"1C91", x"1C91", x"1C91", x"1C91", x"1C91",
        x"1C91", x"24B1", x"3551", x"45D1", x"5651", x"66D0", x"7770", x"87F0",
        x"8010", x"7872", x"70D4", x"7116", x"6978", x"61DA", x"5A3C", x"5A3D",
        x"5A3D", x"5A3D", x"5A3D", x"5A3D", x"5A3D", x"5A3D", x"5A3D", x"5A3D",
        x"529C", x"431B", x"3B7A", x"2BD9", x"2458", x"1CB7", x"14F7", x"14F7",
        x"14F7", x"14F7", x"14F7", x"14F7", x"14F7", x"14F7", x"2514", x"2D30",
        x"3D6D", x"458A", x"4DC7", x"5DE3", x"5DE2", x"5DE2", x"5DE2", x"5DE2",
        x"5DE2", x"5DE2", x"5DE2", x"65E3", x"75A5", x"8568", x"9D2B", x"ACED",
        x"BCB0", x"D472", x"D473", x"D473", x"D473", x"D473", x"D473", x"D473",
        x"D473", x"D492", x"C532", x"B5B2", x"AE51", x"9ED1", x"9770", x"87F0");
    signal s_pal    : t_pal := C_PALETTE;
    signal s_pal_rd : std_logic_vector(15 downto 0) := (others => '0');


    constant C_CMID : unsigned(9 downto 0) := to_unsigned(512, 10);   -- neutral Cb / Cr
    signal s_wet_y : unsigned(9 downto 0) := (others => '0');
    signal s_wet_u, s_wet_v : unsigned(9 downto 0) := C_CMID;
    signal s_out1, s_out2, s_out3 : t_px := C_PX0;

begin

    -- ========================================================================
    -- Controls
    -- ========================================================================
    p_ctrl : process(clk)
        variable v_m : unsigned(19 downto 0);
        variable v_r : unsigned(13 downto 0);
    begin
        if rising_edge(clk) then
            -- outer radius 2 + round(P3 * 13 / 1024): 2..15 (shift-add x13)
            v_r := shift_left(resize(unsigned(registers_in(2)), 14), 3) + shift_left(resize(unsigned(registers_in(2)), 14), 2)
                   + resize(unsigned(registers_in(2)), 14) + 512;
            s_ra_live <= v_r(13 downto 10) + 2;
            -- birth / survival interval centres (x1024)
            -- 184 + 0.297 P1, 205 + 0.398 P2 (shift-add)
            s_cb_k <= to_unsigned(184, 10) + shift_right(unsigned(registers_in(0)), 2)
                      + shift_right(unsigned(registers_in(0)), 5) + shift_right(unsigned(registers_in(0)), 6);
            s_cd_k <= to_unsigned(205, 10) + shift_right(unsigned(registers_in(1)), 2)
                      + shift_right(unsigned(registers_in(1)), 3) + shift_right(unsigned(registers_in(1)), 6)
                      + shift_right(unsigned(registers_in(1)), 7);
            -- Breathe: both centres swing together by -64..63 (cb 120..551,
            -- cd 141..675); the table builder follows within a frame
            if s_breathe = '1' then
                s_cb <= unsigned(resize(signed('0' & s_cb_k) + s_br_off, 10));
                s_cd <= unsigned(resize(signed('0' & s_cd_k) + s_br_off, 10));
            else
                s_cb <= s_cb_k;
                s_cd <= s_cd_k;
            end if;
            s_b1 <= signed(resize(s_cb, 12)) - 45;
            s_b2 <= signed(resize(s_cb, 12)) + 45;
            s_d1 <= signed(resize(s_cd, 12)) - 91;
            s_d2 <= signed(resize(s_cd, 12)) + 91;
            s_db1 <= s_d1 - s_b1;
            s_db2 <= s_d2 - s_b2;
            -- 16 time steps: 1/64 1/32 3/64 1/16 5/64 3/32 1/8 5/32 3/16 1/4
            -- 5/16 3/8 1/2 5/8 3/4 1, as (a, b) shift pairs
            case to_integer(unsigned(registers_in(3)(9 downto 6))) is
                when 0  => s_dt_a <= "110"; s_dt_b <= "000"; s_dt_bo <= '1';
                when 1  => s_dt_a <= "101"; s_dt_b <= "000"; s_dt_bo <= '1';
                when 2  => s_dt_a <= "101"; s_dt_b <= "110"; s_dt_bo <= '0';
                when 3  => s_dt_a <= "100"; s_dt_b <= "000"; s_dt_bo <= '1';
                when 4  => s_dt_a <= "100"; s_dt_b <= "110"; s_dt_bo <= '0';
                when 5  => s_dt_a <= "100"; s_dt_b <= "101"; s_dt_bo <= '0';
                when 6  => s_dt_a <= "011"; s_dt_b <= "000"; s_dt_bo <= '1';
                when 7  => s_dt_a <= "011"; s_dt_b <= "101"; s_dt_bo <= '0';
                when 8  => s_dt_a <= "011"; s_dt_b <= "100"; s_dt_bo <= '0';
                when 9  => s_dt_a <= "010"; s_dt_b <= "000"; s_dt_bo <= '1';
                when 10 => s_dt_a <= "010"; s_dt_b <= "100"; s_dt_bo <= '0';
                when 11 => s_dt_a <= "010"; s_dt_b <= "011"; s_dt_bo <= '0';
                when 12 => s_dt_a <= "001"; s_dt_b <= "000"; s_dt_bo <= '1';
                when 13 => s_dt_a <= "001"; s_dt_b <= "011"; s_dt_bo <= '0';
                when 14 => s_dt_a <= "001"; s_dt_b <= "010"; s_dt_bo <= '0';
                when others => s_dt_a <= "000"; s_dt_b <= "000"; s_dt_bo <= '1';
            end case;
            if unsigned(registers_in(3)) >= 8 then s_run <= '1'; else s_run <= '0'; end if;
            -- 16 sharpen steps: x1 1.25 1.5 2 2.5 3 4 5 6 8 10 12 16 20 24 32
            case to_integer(unsigned(registers_in(5)(9 downto 6))) is
                when 0  => s_sh_a <= "000"; s_sh_b <= "000";
                when 1  => s_sh_a <= "000"; s_sh_b <= "001";
                when 2  => s_sh_a <= "000"; s_sh_b <= "010";
                when 3  => s_sh_a <= "001"; s_sh_b <= "000";
                when 4  => s_sh_a <= "001"; s_sh_b <= "010";
                when 5  => s_sh_a <= "001"; s_sh_b <= "011";
                when 6  => s_sh_a <= "010"; s_sh_b <= "000";
                when 7  => s_sh_a <= "010"; s_sh_b <= "011";
                when 8  => s_sh_a <= "010"; s_sh_b <= "100";
                when 9  => s_sh_a <= "011"; s_sh_b <= "000";
                when 10 => s_sh_a <= "011"; s_sh_b <= "100";
                when 11 => s_sh_a <= "011"; s_sh_b <= "101";
                when 12 => s_sh_a <= "100"; s_sh_b <= "000";
                when 13 => s_sh_a <= "100"; s_sh_b <= "101";
                when 14 => s_sh_a <= "100"; s_sh_b <= "110";
                when others => s_sh_a <= "101"; s_sh_b <= "000";
            end case;
            s_reseed <= registers_in(6)(0);
            s_smooth <= '1';
            s_dist_amt <= unsigned(registers_in(7));
            s_outline  <= registers_in(6)(4);
            s_breathe <= registers_in(6)(3);
            -- inject threshold: P5 0 = none (luma never > 1023), 100 % = all
            s_inj_thr <= not unsigned(registers_in(4));
            -- S3 is the MSB so S2 alone still selects Spectrum
            s_pal_sel <= unsigned'(registers_in(6)(2) & registers_in(6)(1));
        end if;
    end process p_ctrl;

    -- Breathe LFO: phase +1 per field (512 fields = 8.5 s at 60 Hz),
    -- triangle 0..255..0, offset (tri - 128) / 2 = -64..63
    p_breathe : process(clk)
        variable v_tri : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            if s_vs_prev = '0' and data_in.vsync_n = '1' then
                s_br_ph <= s_br_ph + 1;
            end if;
            if s_br_ph(8) = '1' then v_tri := not s_br_ph(7 downto 0); else v_tri := s_br_ph(7 downto 0); end if;
            s_br_off <= shift_right(signed(resize(v_tri, 10)) - 128, 1);
        end if;
    end process p_breathe;

    -- ========================================================================
    -- Delay line
    -- ========================================================================
    p_delay : process(clk)
    begin
        if rising_edge(clk) then
            s_d(0) <= (data_in.y, data_in.u, data_in.v, data_in.avid,
                       data_in.hsync_n, data_in.vsync_n, data_in.field_n);
            for i in 1 to C_PROCESSING_DELAY_CLKS - 1 loop
                s_d(i) <= s_d(i - 1);
            end loop;
        end if;
    end process p_delay;

    lfsr_inst : entity work.lfsr16
        port map (clk => clk, enable => '1', seed => x"ACE1", load => '0', q => s_lfsr);

    -- lfsr16 shifts left, new bits enter at bit 0. Reversed, the newest
    -- bits are the dither MSBs, so cells a few clocks apart (SD) still get
    -- independent rounding.
    s_dith <= s_lfsr(0) & s_lfsr(1) & s_lfsr(2) & s_lfsr(3) & s_lfsr(4) & s_lfsr(5) & s_lfsr(6) & s_lfsr(7);

    -- ========================================================================
    -- Cells per pixel / line (16.16) from the video timing id:
    --   step_x = 240 * 65536 / width, step_y = rows * 65536 / lines per field
    --   (rows = 135; NTSC 121, so that every row has at least two lines)
    -- ========================================================================
    p_steps : process(clk)
        variable v_id : std_logic_vector(3 downto 0);
    begin
        if rising_edge(clk) then
            v_id := registers_in(8)(3 downto 0);
            if C_TRIM then
                -- 119 rows in every mode (an SD core only runs the SD modes)
                s_last <= to_unsigned(C_ROWS - 1, 8);
                s_step_x <= to_unsigned(21845, 16);
                if v_id = C_NTSC then s_ntsc <= '1'; else s_ntsc <= '0'; end if;
                if v_id = C_NTSC then
                    s_step_y <= to_unsigned(32094, 16);   -- 119 rows / 243 lines
                elsif v_id = C_PAL then
                    s_step_y <= to_unsigned(27079, 16);   -- 119 / 288
                elsif v_id = C_480P then
                    s_step_y <= to_unsigned(16247, 16);   -- 119 / 480
                else
                    s_step_y <= to_unsigned(13540, 16);   -- 119 / 576
                end if;
            else
            if v_id = C_NTSC then s_last <= to_unsigned(120, 8); else s_last <= to_unsigned(C_ROWS - 1, 8); end if;
            if v_id = C_NTSC then
                s_step_x <= to_unsigned(21845, 16); s_step_y <= to_unsigned(32633, 16);   -- 720 x 243, 121 rows
            elsif v_id = C_PAL then
                s_step_x <= to_unsigned(21845, 16); s_step_y <= to_unsigned(30720, 16);   -- 720 x 288
            elsif v_id = C_480P then
                s_step_x <= to_unsigned(21845, 16); s_step_y <= to_unsigned(18432, 16);   -- 720 x 480
            elsif v_id = C_576P then
                s_step_x <= to_unsigned(21845, 16); s_step_y <= to_unsigned(15360, 16);   -- 720 x 576
            elsif v_id = C_720P60 or v_id = C_720P5994 or v_id = C_720P50 then
                s_step_x <= to_unsigned(12288, 16); s_step_y <= to_unsigned(12288, 16);   -- 1280 x 720
            elsif v_id = C_1080I50 or v_id = C_1080I5994 or v_id = C_1080I60 then
                s_step_x <= to_unsigned(8192, 16);  s_step_y <= to_unsigned(16384, 16);   -- 1920 x 540
            else
                s_step_x <= to_unsigned(8192, 16);  s_step_y <= to_unsigned(8192, 16);    -- 1920 x 1080
            end if;
            end if;
        end if;
    end process p_steps;

    -- ========================================================================
    -- Stage 1: horizontal positions (aligned with s_d(0))
    --   engine x: cell index ex, tick on entering a new cell
    --   display x: xd = floor(x_cell - 0.5), fx = fraction, cstep on change
    -- ========================================================================
    p_hpos : process(clk)
        variable v_pe : unsigned(23 downto 0);
        variable v_pd : signed(25 downto 0);
    begin
        if rising_edge(clk) then
            s1_avid  <= data_in.avid;
            s1_tick  <= '0';
            s1_cstep <= '0';
            s1_first <= '0';
            if data_in.avid = '1' then
                if s1_avid = '0' then
                    v_pe := (others => '0');
                    s1_tick <= '1';
                    v_pd := signed(resize(shift_right(s_step_x, 1), 26)) - 32768;
                    s1_cstep <= '1';
                    s1_first <= '1';
                else
                    v_pe := s1_pe + s_step_x;
                    if v_pe(23 downto 16) /= s1_pe(23 downto 16) then s1_tick <= '1'; end if;
                    v_pd := s1_pd + signed(resize(s_step_x, 26));
                    if v_pd(25 downto 16) /= s1_pd(25 downto 16) then s1_cstep <= '1'; end if;
                end if;
                s1_pe <= v_pe;
                s1_ex <= v_pe(23 downto 16);
                s1_pd <= v_pd;
                s1_xd <= v_pd(25 downto 16);
                s1_fx <= unsigned(v_pd(15 downto 8));
            end if;
        end if;
    end process p_hpos;

    -- ========================================================================
    -- Line / field scheduling
    --   engine row ye = floor(line * rows / H); pass A on a row's first line,
    --   pass B on its second line.
    --   display row: pos = (line + 0.5) * rows / H - 0.5 -> rd, fy.
    -- ========================================================================
    p_line : process(clk)
        variable v_pey : unsigned(23 downto 0);
        variable v_pdy : signed(25 downto 0);
        variable v_ye  : unsigned(7 downto 0);
        variable v_lic : unsigned(1 downto 0);
        variable v_er  : unsigned(7 downto 0);
        variable v_rd  : signed(9 downto 0);
        variable v_r   : signed(9 downto 0);
    begin
        if rising_edge(clk) then
            s_vs_prev <= data_in.vsync_n;
            s_a_start <= '0';
            s_dpre_go <= '0';
            s_drow_go <= '0';
            -- The next line's engine row, line-in-row count and row to work
            -- on (two ahead), from values that hold still for the whole line;
            -- used at the end of the line.
            v_pey := s_pey + s_step_y;
            if v_pey(23 downto 16) /= s_ye then
                s_n_ye  <= v_pey(23 downto 16);
                s_n_lic <= (others => '0');
            else
                s_n_ye <= s_ye;
                if s_lic /= 3 then s_n_lic <= s_lic + 1; else s_n_lic <= s_lic; end if;
            end if;
            v_er := s_n_ye + 2;
            s_n_er <= v_er;
            if v_er <= s_last then s_n_ok <= '1'; else s_n_ok <= '0'; end if;
            -- display rows rd-1 .. rd+2 and fraction for the next line
            if s_drow_go = '1' then
                v_rd := s_pdy(25 downto 16);
                for k in 0 to 3 loop
                    v_r := v_rd - 1 + k;
                    if v_r < 0 then v_r := (others => '0'); elsif v_r > signed(resize(s_last, 10)) then v_r := signed(resize(s_last, 10)); end if;
                    s_drow_next(k) <= unsigned(v_r(7 downto 0));
                end loop;
                s_fy_next <= unsigned(s_pdy(15 downto 8));
                s_dpre_go <= '1';
            end if;

            if s_vs_prev = '0' and data_in.vsync_n = '1' then
                v_pey := (others => '0');
                v_pdy := signed(resize(shift_right(s_step_y, 1), 26)) - 32768;
                -- NTSC (last row 120): the display runs one row later. At two
                -- lines per row it would otherwise read the row pass B is
                -- writing, and mix two generations on alternate lines.
                -- (C_TRIM: NTSC still has close to two lines per row.)
                if C_TRIM then
                    if s_ntsc = '1' then v_pdy(16) := '0'; end if;
                else
                    v_pdy(16) := s_last(7);
                end if;
                v_ye  := (others => '0');
                v_lic := (others => '0');
                s_bnext <= '0';
                s_bline <= '0';
                s_hcnt  <= (others => '0');
                s_seen  <= '0';
                s_arm   <= '0';
                -- this field: reseed? writes enabled?
                s_rs  <= s_reseed or s_first;
                -- Disturb: splash with chance fader / 1024, over 1..16 / 64 of tiles
                if s_dist_amt /= 0 and unsigned(s_lfsr(15 downto 6)) < s_dist_amt then s_dist <= '1'; else s_dist <= '0'; end if;
                s_dist_thr <= resize(s_dist_amt(9 downto 6), 6) + 1;
                s_gen <= s_reseed or s_first or s_run;
                s_first <= '0';
                s_ra <= s_ra_live;
                s_ri <= to_unsigned(C_RI(to_integer(s_ra_live)), 4);
                s_rm <= to_unsigned(C_RMF(to_integer(s_ra_live)), 13);
                s_rn <= to_unsigned(C_RNF(to_integer(s_ra_live)), 13);
                s_km <= to_unsigned(C_KM(to_integer(s_ra_live)), 3);
                s_kn <= to_unsigned(C_KN(to_integer(s_ra_live)), 3);
                s_pey <= v_pey; s_pdy <= v_pdy; s_ye <= v_ye; s_lic <= v_lic;
                -- display rows for line 0
                s_drow_go <= '1';                      -- rows computed next clock
            elsif s1_avid = '1' and data_in.avid = '0' then
                -- end of an active line: describe the next line (lines
                -- skipped at a field start only fetch the display rows again)
                if s_arm = '1' then
                    v_pey := s_pey + s_step_y;
                    v_pdy := s_pdy + signed(resize(s_step_y, 26));
                    v_ye  := s_n_ye;
                    v_lic := s_n_lic;
                    s_pey <= v_pey; s_pdy <= v_pdy; s_ye <= v_ye; s_lic <= v_lic;
                    -- the engine works two cell rows ahead of the display, so the
                    -- display only ever reads finished rows (rows 0..2 start in
                    -- vertical blanking)
                    v_er := s_n_er;
                    if s_n_ok = '1' then
                        if v_lic = 0 then
                            s_a_start <= '1';
                            s_a_ynext <= v_er;
                            s_bnext   <= '0';
                        elsif v_lic = 1 then
                            s_bnext   <= '1';
                            s_by_next <= v_er;
                        else
                            s_bnext   <= '0';
                        end if;
                    else
                        s_bnext <= '0';
                    end if;
                end if;
                s_drow_go <= '1';                      -- rows computed next clock
            end if;

            if s_vs_prev = '0' and data_in.vsync_n = '1' then
                null;
            elsif s1_avid = '0' and data_in.avid = '1' then
                -- lines since vsync: two or more before the first active
                -- line is a normal blanking gap (remember it); otherwise
                -- skip as many lines as the last gap had
                if s_arm = '0' then
                    if s_seen = '0' and s_hcnt(4 downto 1) /= 0 then
                        s_hgap <= s_hcnt; s_arm <= '1';
                    elsif s_seen = '0' then
                        s_hcnt <= (others => '0');
                    elsif s_hcnt = s_hgap then
                        s_arm <= '1';
                    end if;
                end if;
                s_seen <= '1';
            elsif s_d(0).hs = '1' and data_in.hsync_n = '0' and s_hcnt /= 31 then
                s_hcnt <= s_hcnt + 1;
            end if;

            if s1_avid = '0' and data_in.avid = '1' then
                s_bline <= s_bnext;
                s_by    <= s_by_next;
                s_bslot <= s_bslot_next;
                s_bbase <= resize(s_bslot_next * to_unsigned(C_WPR, 4), 8);
                s_drow  <= s_drow_next;
                s_fy    <= s_fy_next;
            end if;
        end if;
    end process p_line;

    -- ========================================================================
    -- RAMs. Frame RAM read port is shared: engine on s_slot = '1' reads,
    -- display on s_slot = '0' reads.
    -- ========================================================================
    p_slot : process(clk)
    begin
        if rising_edge(clk) then
            s_slot <= not s_slot;
        end if;
    end process p_slot;

    p_fram : process(clk)
        variable v_a : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            if s_slot = '1' then v_a := s_eng_ra; else v_a := s_dsp_ra; end if;
            if C_TRIM then
                -- 1792 words: addresses past the last row are not used
                if s_f_we = '1' and s_f_wa(10 downto 8) /= "111" then
                    s_fr0(to_integer(s_f_wa)) <= s_f_wd0;
                    s_fr1(to_integer(s_f_wa)) <= s_f_wd1;
                    s_fr2(to_integer(s_f_wa)) <= s_f_wd2;
                end if;
                if v_a(10 downto 8) /= "111" then
                    s_f_rd0 <= s_fr0(to_integer(v_a));
                    s_f_rd1 <= s_fr1(to_integer(v_a));
                    s_f_rd2 <= s_fr2(to_integer(v_a));
                end if;
            else
                if s_f_we = '1' then
                    s_fr0(to_integer(s_f_wa)) <= s_f_wd0;
                    s_fr1(to_integer(s_f_wa)) <= s_f_wd1;
                    s_fr2(to_integer(s_f_wa)) <= s_f_wd2;
                end if;
                s_f_rd0 <= s_fr0(to_integer(v_a));
                s_f_rd1 <= s_fr1(to_integer(v_a));
                s_f_rd2 <= s_fr2(to_integer(v_a));
            end if;
        end if;
    end process p_fram;

    p_win : process(clk)
    begin
        if rising_edge(clk) then
            if s_w_we = '1' then
                s_wn0(to_integer(s_w_wa)) <= s_w_wd0;
                s_wn1(to_integer(s_w_wa)) <= s_w_wd1;
                s_wn2(to_integer(s_w_wa)) <= s_w_wd2;
            end if;
            s_w_rd0 <= s_wn0(to_integer(s_w_ra));
            s_w_rd1 <= s_wn1(to_integer(s_w_ra));
            s_w_rd2 <= s_wn2(to_integer(s_w_ra));
        end if;
    end process p_win;

    p_cs : process(clk)
    begin
        if rising_edge(clk) then
            if s_cs_we = '1' then
                s_csa(to_integer(s_cs_wa)) <= s_cs_wd;
                s_csb(to_integer(s_cs_wa)) <= s_cs_wd;
            end if;
            s_ca_rd <= s_csa(to_integer(s_ca_ra));
            s_cb_rd <= s_csb(to_integer(s_cb_ra));
        end if;
    end process p_cs;

    p_errram : process(clk)
    begin
        if rising_edge(clk) then
            if s_e_we = '1' then
                s_err(to_integer(s_e_wa)) <= s_e_wd;
            end if;
            s_e_rd <= s_err(to_integer(s_e_ra));
        end if;
    end process p_errram;

    -- ========================================================================
    -- Engine: init (vblank), pass A (row's first line), pass B (second line)
    -- ========================================================================
    p_engine : process(clk)
        variable v_i     : signed(9 downto 0);
        variable v_m     : signed(9 downto 0);
        variable v_rows  : t_src;
        variable v_slot  : signed(5 downto 0);
        variable v_c     : unsigned(3 downto 0);
        variable v_cell  : unsigned(2 downto 0);
        variable v_e1, v_l1, v_e2, v_l2 : unsigned(2 downto 0);
        variable v_cso   : unsigned(7 downto 0);
        variable v_csi   : unsigned(6 downto 0);
        variable v_wo, v_wi : unsigned(1 downto 0);
        variable v_ea    : signed(9 downto 0);
        variable v_col   : signed(9 downto 0);
        variable v_d     : signed(5 downto 0);
        variable v_hi    : unsigned(9 downto 0);
        variable v_ho    : unsigned(12 downto 0);
        variable v_sel   : unsigned(3 downto 0);
        variable v_fold  : unsigned(2 downto 0);
        variable v_word  : t_word3;
        variable v_tx, v_ty : unsigned(6 downto 0);
        variable v_th    : unsigned(10 downto 0);
        variable v_h6    : unsigned(5 downto 0);
        variable v_ny    : unsigned(7 downto 0);
        variable v_sbgo  : boolean;
        variable v_tick  : boolean;
        variable v_ex    : unsigned(7 downto 0);
        variable v_h     : std_logic_vector(11 downto 0);
    begin
        if rising_edge(clk) then
            s_cs_we <= '0';
            s_w_we  <= '0';
            s_wbase <= resize(s_wslot * to_unsigned(C_WPR, 4), 8);

            -- ---------------- pass A / init sequencer ----------------------
            if s_vs_prev = '0' and data_in.vsync_n = '1' then
                s_amode  <= A_INIT;
                s_a_w    <= (others => '0');
                s_a_ph   <= (others => '0');
                s_a_prep <= (others => '0');
                s_wslot  <= (others => '0');
                s_a_wait <= (others => '0');
            elsif s_a_start = '1' or s_ia_start = '1' then
                if s_a_start = '1' then v_ny := s_a_ynext; else v_ny := s_ia_y; end if;
                s_amode  <= A_PASS;
                s_a_y    <= v_ny;
                s_a_w    <= (others => '0');
                s_a_ph   <= (others => '0');
                s_a_prep <= (others => '0');
                s_a_wait <= to_unsigned(24, 6);   -- let the previous pass B finish with CS
                if v_ny /= 0 then
                    if s_wslot = C_NWIN - 1 then s_wslot <= (others => '0'); else s_wslot <= s_wslot + 1; end if;
                end if;
            elsif s_a_wait /= 0 then
                s_a_wait <= s_a_wait - 1;
            elsif s_amode /= A_IDLE and s_a_prep /= 17 then
                -- prepare source rows (pass A): y+ra, y-ra-1, y+ri, y-ri-1,
                -- four clocks each: row, reflect, bases, idle
                s_a_prep <= s_a_prep + 1;
                if s_a_prep < 16 and s_amode = A_PASS then
                    if s_a_prep(1 downto 0) = "00" then
                        case to_integer(s_a_prep(3 downto 2)) is
                            when 0      => s_pi <= signed(resize(s_a_y, 10)) + signed(resize(s_ra, 10));
                            when 1      => s_pi <= signed(resize(s_a_y, 10)) - signed(resize(s_ra, 10)) - 1;
                            when 2      => s_pi <= signed(resize(s_a_y, 10)) + signed(resize(s_ri, 10));
                            when others => s_pi <= signed(resize(s_a_y, 10)) - signed(resize(s_ri, 10)) - 1;
                        end case;
                    elsif s_a_prep(1 downto 0) = "01" then
                        if s_pi < 0 then
                            s_pm <= -s_pi - 1;
                        elsif s_pi > signed(resize(s_last, 10)) then
                            -- 2 * rows - 1 - pi
                            s_pm <= signed(resize(s_last & '1', 10)) - s_pi;
                        else
                            s_pm <= s_pi;
                        end if;
                    elsif s_a_prep(1 downto 0) = "10" then
                        -- old rows above y live in the window: slot = wslot - (y - m) mod 12
                        v_slot := signed(resize(s_wslot, 6)) - resize(signed(resize(s_a_y, 10)) - s_pm, 6);
                        if v_slot < 0 then v_slot := v_slot + C_NWIN; end if;
                        for k in 0 to 3 loop
                            if s_a_prep(3 downto 2) = k then
                                if s_pm < signed(resize(s_a_y, 10)) then s_src_win(k) <= '1'; else s_src_win(k) <= '0'; end if;
                                s_src_base(k) <= resize(unsigned(v_slot) * to_unsigned(C_WPR, 4), 8);
                                s_srcf(k) <= row15(unsigned(s_pm(7 downto 0)));
                            end if;
                        end loop;
                    end if;
                elsif s_a_prep = 16 then
                    s_srcf_base <= resize(s_a_y * to_unsigned(C_WPR, 4), 11);
                end if;
            elsif s_amode /= A_IDLE then
                -- Per word w: read the row's own word (init: its cells; pass A:
                -- copy to the window), then two read-modify-write sweeps over
                -- the 16 column sums: outer (enter y+ra, leave y-ra-1) and
                -- inner (enter y+ri, leave y-ri-1). Frame RAM reads use engine
                -- slots; the sweeps run at full rate (CS data 2 clocks after
                -- the address, written back in the same clock).
                case to_integer(s_a_ph) is
                    when 0 =>
                        if s_slot = '0' then
                            s_eng_ra <= s_srcf_base + s_a_w;
                            s_a_ph <= to_unsigned(1, 5);
                        end if;
                    when 1 =>
                        if s_slot = '0' then
                            if s_amode = A_PASS then
                                s_w_we  <= '1';                       -- copy old row y into the window
                                s_w_wa  <= s_wbase + s_a_w;
                                s_w_wd0 <= s_f_rd0; s_w_wd1 <= s_f_rd1; s_w_wd2 <= s_f_rd2;
                            else
                                s_a_da <= (s_f_rd0, s_f_rd1, s_f_rd2);
                            end if;
                            if s_amode = A_INIT then
                                s_a_ph <= to_unsigned(4, 5); s_a_i <= (others => '0'); s_a_inner <= '0';
                            elsif s_a_y = 0 then
                                s_a_ph <= to_unsigned(8, 5);          -- row 0: copy only
                            else
                                s_eng_ra <= s_srcf(0) + s_a_w; s_w_ra <= s_src_base(0) + s_a_w;
                                s_a_ph <= to_unsigned(2, 5);
                            end if;
                        end if;
                    when 2 | 6 =>
                        if s_slot = '0' then
                            if (s_a_ph(2) = '0' and s_src_win(0) = '1') or (s_a_ph(2) = '1' and s_src_win(2) = '1') then
                                s_a_da <= (s_w_rd0, s_w_rd1, s_w_rd2);
                            else
                                s_a_da <= (s_f_rd0, s_f_rd1, s_f_rd2);
                            end if;
                            if s_a_ph(2) = '0' then
                                s_eng_ra <= s_srcf(1) + s_a_w; s_w_ra <= s_src_base(1) + s_a_w;
                            else
                                s_eng_ra <= s_srcf(3) + s_a_w; s_w_ra <= s_src_base(3) + s_a_w;
                            end if;
                            s_a_ph <= s_a_ph + 1;
                        end if;
                    when 3 | 7 =>
                        if s_slot = '0' then
                            if (s_a_ph(2) = '0' and s_src_win(1) = '1') or (s_a_ph(2) = '1' and s_src_win(3) = '1') then
                                s_a_db <= (s_w_rd0, s_w_rd1, s_w_rd2);
                            else
                                s_a_db <= (s_f_rd0, s_f_rd1, s_f_rd2);
                            end if;
                            s_a_inner <= s_a_ph(2);
                            s_a_i <= (others => '0');
                            s_a_ph <= to_unsigned(4, 5);
                        end if;
                    when 4 =>
                        -- sweep: read CS[16w + i], write back cell i-2
                        if s_a_i < 16 then
                            s_ca_ra <= resize(s_a_w & s_a_i(3 downto 0), 8);
                        end if;
                        if s_a_i >= 2 then
                            v_c    := s_a_i(3 downto 0) - 2;
                            v_cell := bit3(s_a_da(0), s_a_da(1), s_a_da(2), v_c);
                            v_cso  := unsigned(s_ca_rd(7 downto 0));
                            v_csi  := unsigned(s_ca_rd(14 downto 8));
                            if s_amode = A_INIT then
                                -- rows 0..ra with reflection: rows < R count twice
                                if s_a_y < s_ra then v_wo := "10"; else v_wo := "01"; end if;
                                if s_a_y < s_ri then v_wi := "10";
                                elsif s_a_y = s_ri then v_wi := "01";
                                else v_wi := "00"; end if;
                                if s_a_y = 0 then v_cso := (others => '0'); v_csi := (others => '0'); end if;
                                v_cso := v_cso + resize(v_cell * v_wo, 8);
                                v_csi := v_csi + resize(v_cell * v_wi, 7);
                            else
                                v_l1 := bit3(s_a_db(0), s_a_db(1), s_a_db(2), v_c);
                                if s_a_inner = '0' then
                                    v_cso := v_cso + v_cell - v_l1;
                                else
                                    v_csi := v_csi + v_cell - v_l1;
                                end if;
                            end if;
                            s_cs_we <= '1';
                            s_cs_wa <= resize(s_a_w & v_c, 8);
                            s_cs_wd <= '0' & std_logic_vector(v_csi) & std_logic_vector(v_cso);
                        end if;
                        s_a_i <= s_a_i + 1;
                        if s_a_i = 17 then
                            if s_amode = A_PASS and s_a_inner = '0' then
                                s_a_ph <= to_unsigned(5, 5);
                            else
                                s_a_ph <= to_unsigned(8, 5);
                            end if;
                        end if;
                    when 5 =>
                        if s_slot = '0' then
                            s_eng_ra <= s_srcf(2) + s_a_w; s_w_ra <= s_src_base(2) + s_a_w;
                            s_a_ph <= to_unsigned(6, 5);
                        end if;
                    when others =>
                        -- word done
                        s_a_ph <= (others => '0');
                        if s_a_w = C_WPR - 1 then
                            s_a_w <= (others => '0');
                            if s_amode = A_INIT and s_a_y < s_ra then
                                s_a_y    <= s_a_y + 1;
                                s_a_prep <= (others => '0');
                            elsif s_amode = A_INIT then
                                -- column sums ready: pass A for row 0 (copy only)
                                s_amode  <= A_PASS;
                                s_a_y    <= (others => '0');
                                s_a_prep <= (others => '0');
                            else
                                s_amode <= A_IDLE;
                            end if;
                        else
                            s_a_w <= s_a_w + 1;
                        end if;
                end case;
            end if;
            if s_vs_prev = '0' and data_in.vsync_n = '1' then
                s_a_y <= (others => '0');
                s_bslot_next <= (others => '0');
            end if;
            if s_a_start = '1' or s_ia_start = '1' then
                s_bslot_next <= s_wslot;     -- slot this row's pass A writes
                if v_ny /= 0 then
                    if s_wslot = C_NWIN - 1 then s_bslot_next <= (others => '0'); else s_bslot_next <= s_wslot + 1; end if;
                end if;
            end if;

            -- ---------------- vertical-blank sequence -----------------------
            -- init -> A(0) -> B(0) -> A(1) -> B(1) -> A(2); pass B here uses
            -- an internal cell clock (one cell every 4 clocks, no video)
            s_ia_start <= '0';
            v_sbgo := false;
            if s_vs_prev = '0' and data_in.vsync_n = '1' then
                s_vseq <= to_unsigned(1, 3);
            elsif s_amode = A_IDLE and s_a_wait = 0 and s_ia_start = '0' and s_sb_run = '0' then
                case to_integer(s_vseq) is
                    when 1 =>                                   -- A(0) done
                        v_sbgo := true; s_sb_row <= to_unsigned(0, 8); s_vseq <= to_unsigned(2, 3);
                    when 2 =>                                   -- B(0) done
                        s_ia_start <= '1'; s_ia_y <= to_unsigned(1, 8); s_vseq <= to_unsigned(3, 3);
                    when 3 =>                                   -- A(1) done
                        v_sbgo := true; s_sb_row <= to_unsigned(1, 8); s_vseq <= to_unsigned(4, 3);
                    when 4 =>                                   -- B(1) done
                        s_ia_start <= '1'; s_ia_y <= to_unsigned(2, 8); s_vseq <= to_unsigned(5, 3);
                    when others => null;
                end case;
            end if;
            if v_sbgo then
                s_sb_run  <= '1';
                s_sb_pre  <= '1';
                s_sb_ex   <= (others => '0');
                s_sb_cnt  <= (others => '0');
                s_sb_wait <= to_unsigned(40, 6);
                s_sb_bbase <= s_wbase;
            elsif s_sb_run = '1' then
                if s_sb_wait /= 0 then
                    s_sb_wait <= s_sb_wait - 1;           -- preroll, then the flush at the end
                    if s_sb_wait = 1 and s_sb_pre = '0' then s_sb_run <= '0'; end if;
                    if s_sb_wait = 1 then s_sb_pre <= '0'; end if;
                else
                    s_sb_cnt <= s_sb_cnt + 1;
                    if s_sb_cnt = 3 then
                        if s_sb_ex = C_COLS - 1 then
                            s_sb_wait <= to_unsigned(40, 6);
                        else
                            s_sb_ex <= s_sb_ex + 1;
                        end if;
                    end if;
                end if;
            end if;
            -- the row / window base pass B works on this line
            if s_sb_run = '1' then
                s_cur_by <= s_sb_row; s_cur_bbase <= s_sb_bbase;
            else
                s_cur_by <= s_by;     s_cur_bbase <= s_bbase;
            end if;

            -- ---------------- pass B: preroll (hblank or internal) ----------
            s_pre_v1 <= '0';
            if (s1_avid = '1' and data_in.avid = '0' and s_arm = '1') or v_sbgo then
                s_pre_k <= (others => '0');
                s_ho <= (others => '0');
                s_hi <= (others => '0');
            elsif (s_bnext = '1' or s_sb_pre = '1') and s_pre_k <= 2 * s_ra then
                -- pointers for cell 0: enter at ra / ri, leave at -ra-1 / -ri-1
                s_pt_eo <= resize(s_ra, 8);
                s_pt_ei <= resize(s_ri, 8);
                s_pt_lo <= to_unsigned(C_COLS - 1, 8) - resize(s_ra, 8);
                s_pt_li <= to_unsigned(C_COLS - 1, 8) - resize(s_ri, 8);
                -- column (-1 + d) mod 240, d = k - ra
                v_d   := signed(resize(s_pre_k, 6)) - signed(resize(s_ra, 6));
                v_col := to_signed(C_COLS - 1, 10) + resize(v_d, 10);
                if v_col > C_COLS - 1 then v_col := v_col - C_COLS; end if;
                s_ca_ra  <= unsigned(v_col(7 downto 0));
                s_pre_v1 <= '1';
                s_pre_d1 <= v_d;
                s_pre_k  <= s_pre_k + 1;
            end if;
            s_pre_v2 <= s_pre_v1;
            s_pre_d2 <= s_pre_d1;
            if s_pre_v2 = '1' then
                s_ho <= s_ho + unsigned(s_ca_rd(7 downto 0));
                if abs(s_pre_d2) <= signed(resize(s_ri, 6)) then
                    s_hi <= s_hi + unsigned(s_ca_rd(14 downto 8));
                end if;
            end if;

            -- reseed / Disturb tiles: 2^k cells square, k = 1 (ra 2-3),
            -- 2 (ra 4-7), 3 (ra 8-15); tile index = cell coordinate >> k
            if s_ra < 4 then s_tile_k <= 1; elsif s_ra < 8 then s_tile_k <= 2; else s_tile_k <= 3; end if;
            if s_vs_prev = '0' and data_in.vsync_n = '1' then
                s_tile_seed <= s_lfsr(11 downto 0);
            end if;

            -- ---------------- pass B: ticks ---------------------------------
            s_tk1 <= '0';
            if s_sb_run = '1' then
                v_tick := s_sb_wait = 0 and s_sb_cnt = 0 and s_sb_pre = '0';
                v_ex   := s_sb_ex;
            else
                v_tick := s_bline = '1' and s1_tick = '1';
                v_ex   := s1_ex;
            end if;
            if v_tick then
                -- enter reads CS[x + ra], CS[x + ri] from running pointers
                s_ca_ra <= s_pt_eo;
                s_cb_ra <= s_pt_ei;
                s_lv_o  <= s_pt_lo;
                s_lv_i  <= s_pt_li;
                if s_pt_eo = C_COLS - 1 then s_pt_eo <= (others => '0'); else s_pt_eo <= s_pt_eo + 1; end if;
                if s_pt_ei = C_COLS - 1 then s_pt_ei <= (others => '0'); else s_pt_ei <= s_pt_ei + 1; end if;
                if s_pt_lo = C_COLS - 1 then s_pt_lo <= (others => '0'); else s_pt_lo <= s_pt_lo + 1; end if;
                if s_pt_li = C_COLS - 1 then s_pt_li <= (others => '0'); else s_pt_li <= s_pt_li + 1; end if;
                s_tk1 <= '1';
                s_tx1 <= v_ex;
                if s_sb_run = '0' and lum(s_d(0)) > s_inj_thr then s_ti1 <= '1'; else s_ti1 <= '0'; end if;
                s_tq1 <= resize(shift_right(lum(s_d(0)), 7), 3);
                -- old value of this cell: window word read now, bit picked at t+2
                s_w_ra <= s_cur_bbase + resize(v_ex(7 downto 4), 8);
            end if;

            -- tile hash of the cell's position, new seed each field. The row
            -- term is registered and the hash sits one stage after the tick
            -- (1.2.0, for 74.25 MHz); same values as before.
            v_ty := resize(shift_right(s_cur_by, s_tile_k), 7);
            s_ty23 <= resize(resize(v_ty, 11) * to_unsigned(23, 5), 11);
            v_tx := resize(shift_right(s_tx1, s_tile_k), 7);
            v_th := resize(resize(v_tx, 11) * to_unsigned(37, 6), 11) + s_ty23;
            v_th := v_th xor unsigned(s_tile_seed(10 downto 0));
            v_h6 := v_th(9 downto 4) xor v_th(5 downto 0);
            if s_rs = '1' then
                -- reseed: every cell written, tile fills, the rest clears
                s_tr2 <= '1';
                if v_h6 < C_FILL6 then s_tp2 <= '1'; else s_tp2 <= '0'; end if;
            else
                -- Disturb: hit tiles randomly fill or clear
                if s_dist = '1' and v_h6 < s_dist_thr then s_tr2 <= '1'; else s_tr2 <= '0'; end if;
                s_tp2 <= v_th(10) xor v_th(2);
            end if;

            s_tk2 <= s_tk1; s_tx2 <= s_tx1; s_ti2 <= s_ti1; s_tq2 <= s_tq1;
            if s_tk1 = '1' then
                -- leave reads: CS[x - ra - 1], CS[x - ri - 1]
                s_ca_ra <= s_lv_o;
                s_cb_ra <= s_lv_i;
            end if;

            s_tk3 <= s_tk2; s_tx3 <= s_tx2; s_ti3 <= s_ti2; s_tq3 <= s_tq2; s_tr3 <= s_tr2; s_tp3 <= s_tp2;
            if s_tk2 = '1' then
                s_tf3 <= bit3(s_w_rd0, s_w_rd1, s_w_rd2, s_tx2(3 downto 0));
                s_eo <= unsigned(s_ca_rd(7 downto 0));
                s_ei <= resize(unsigned(s_cb_rd(14 downto 8)), 8);
            end if;

            s_c_v <= '0';
            if s_tk3 = '1' then
                v_ho := s_ho + s_eo - unsigned(s_ca_rd(7 downto 0));
                v_hi := s_hi + resize(s_ei, 10) - resize(unsigned(s_cb_rd(14 downto 8)), 10);
                s_ho <= v_ho;
                s_hi <= v_hi;
                s_c_v    <= '1';
                s_c_x    <= s_tx3;
                s_c_ho   <= v_ho;
                s_c_hi   <= v_hi;
                s_c_f    <= s_tf3;
                s_c_ein  <= s_ein3;
                s_c_inj  <= s_ti3;
                s_c_q    <= s_tq3;
                s_c_tile <= s_tr3;
                s_c_pol  <= s_tp3;
            end if;
        end if;
    end process p_engine;

    -- Transition pipeline: m, n -> table s(n, m) -> f += dt (s - f) ->
    -- error diffusion back to 3 bits -> inject / reseed / Disturb -> pack -> write
    -- ========================================================================
    p_trans : process(clk)
        variable v_sm   : unsigned(9 downto 0);
        variable v_sn   : unsigned(12 downto 0);
        variable v_val  : signed(10 downto 0);
        variable v_q    : signed(13 downto 0);
        variable v_lvl  : integer range 0 to 15;
        variable v_e    : signed(13 downto 0);
        variable v_e11  : signed(10 downto 0);
        variable v_new  : unsigned(2 downto 0);
        variable v_bit  : integer range 0 to 15;
        variable v_cin, v_am1, v_a0 : signed(10 downto 0);
        variable v_f8   : unsigned(7 downto 0);
        variable v_d, v_st : signed(9 downto 0);    -- s - f in -255..255
    begin
        if rising_edge(clk) then
            -- side-band pipeline
            p_v(1) <= s_c_v; p_x(1) <= s_c_x; p_f(1) <= s_c_f; p_ein(1) <= s_c_ein;
            p_inj(1) <= s_c_inj; p_q(1) <= s_c_q; p_tile(1) <= s_c_tile; p_pol(1) <= s_c_pol;
            for i in 2 to C_TP loop
                p_v(i) <= p_v(i - 1); p_x(i) <= p_x(i - 1); p_f(i) <= p_f(i - 1); p_ein(i) <= p_ein(i - 1);
                p_inj(i) <= p_inj(i - 1); p_q(i) <= p_q(i - 1); p_tile(i) <= p_tile(i - 1); p_pol(i) <= p_pol(i - 1);
            end loop;

            -- T1: inner sum and ring sum
            t1_mn <= s_c_hi;
            t1_nn <= s_c_ho - resize(s_c_hi, 13);
            -- T2: table indices by shifts (the builder does the normalising)
            v_sm := shift_right(t1_mn, to_integer(s_km));
            if v_sm > 7 then t2_mi <= (others => '1'); else t2_mi <= v_sm(2 downto 0); end if;
            v_sn := shift_right(t1_nn, to_integer(s_kn));
            if v_sn > 63 then t2_ni <= (others => '1'); else t2_ni <= v_sn(5 downto 0); end if;
            -- T3: table address (data at T4)
            s_lut_ra <= t2_mi & t2_ni;
            -- T5: f += dt (s - f), one clock each for the difference, the
            -- shifts and the sum (1.2.0: in one clock this was the HD critical path)
            v_f8  := C_F8(to_integer(p_f(4)));
            t5a_f8 <= v_f8;
            t5a_d  <= resize(signed('0' & unsigned(s_lut_rd)), 10) - resize(signed('0' & v_f8), 10);
            -- dt (s - f) = (d >> a) + (d >> b): two shifters, one adder
            v_st := shift_right(t5a_d, to_integer(s_dt_a));
            if s_dt_bo = '0' then
                v_st := v_st + shift_right(t5a_d, to_integer(s_dt_b));
            end if;
            t5b_st <= v_st;
            t5b_f8 <= t5a_f8;
            v_val := resize(signed('0' & t5b_f8), 11) + resize(t5b_st, 11);
            if v_val < 0 then t5_val <= (others => '0');
            elsif v_val > 255 then t5_val <= (others => '1');
            else t5_val <= unsigned(v_val(7 downto 0)); end if;

            -- T6a: 7 f (x256) + small noise (-16..15) + half a level
            if p_v(7) = '1' then
                t6_q <= signed(resize(t5_val * to_unsigned(7, 3), 14))
                        + signed(resize(unsigned(s_dith(7 downto 3)), 14)) - 16 + 128;
            end if;

            -- T6b: back to 3 bits by 1-D error diffusion along the row: the
            -- rounding error goes to the next cell (reset at x = 0). Cells
            -- are >= 3 clocks apart, so the error loop has time to close.
            -- Two clocks (1.2.0, for 74.25 MHz): add the carried error, then
            -- round; the error is ready one clock before the next cell needs it.
            if p_v(8) = '1' then
                if p_x(8) = 0 then t6_e <= t6_q; else t6_e <= t6_q + resize(s_derr, 14); end if;
            end if;
            if p_v(9) = '1' then
                v_e := t6_e;
                if v_e < 0 then v_lvl := 0;
                else
                    v_lvl := to_integer(shift_right(v_e, 8));
                    if v_lvl > 7 then v_lvl := 7; end if;
                end if;
                t6_lvl <= to_unsigned(v_lvl, 3);
                v_q := v_e - 128 - to_signed(v_lvl * 256, 14);    -- error, x256
                if v_q > 255 then s_derr <= to_signed(255, 10);
                elsif v_q < -255 then s_derr <= to_signed(-255, 10);
                else s_derr <= resize(v_q, 10); end if;
            end if;

            -- T7: inject / reseed / Disturb, pack 16 cells, write row y
            s_f_we <= '0';
            if p_v(10) = '1' then
                v_new := t6_lvl;
                if p_inj(10) = '1' and p_q(10) > v_new then v_new := p_q(10); end if;
                if p_tile(10) = '1' then
                    if p_pol(10) = '1' then v_new := "111"; else v_new := "000"; end if;
                end if;
                v_bit := to_integer(p_x(10)(3 downto 0));
                s_pk0(v_bit) <= v_new(0);
                s_pk1(v_bit) <= v_new(1);
                s_pk2(v_bit) <= v_new(2);
                if v_bit = 15 and s_gen = '1' then
                    s_f_we  <= '1';
                    s_f_wa  <= resize(s_cur_by * to_unsigned(C_WPR, 4), 11) + resize(p_x(10)(7 downto 4), 11);
                    s_f_wd0 <= v_new(0) & s_pk0(14 downto 0);
                    s_f_wd1 <= v_new(1) & s_pk1(14 downto 0);
                    s_f_wd2 <= v_new(2) & s_pk2(14 downto 0);
                end if;
            end if;
        end if;
    end process p_trans;

    p_lut : process(clk)
    begin
        if rising_edge(clk) then
            if s_lut_we = '1' then
                s_lut(to_integer(s_lut_wa)) <= s_lut_wd;
            end if;
            s_lut_rd <= s_lut(to_integer(s_lut_ra));
        end if;
    end process p_lut;

    -- ========================================================================
    -- Table builder. For entry e = (mi, ni), bucket centres back to x1024:
    --   m = ((mi << KM) + half) RMF / 256,  n = ((ni << KN) + half) RNF / 256
    --   am = sig((m - .5) 4 / .3),  lo = b1 + (d1 - b1) am,  hi = b2 + (d2 - b2) am
    --   s  = sig((n - lo) 4 / .057) * (1 - sig((n - hi) 4 / .057))
    -- One bit-serial multiplier (13 clocks); a step runs only when it is idle.
    -- A full rebuild is about 120k clocks, a small fraction of a frame.
    -- ========================================================================
    p_build : process(clk)
        variable v_i  : signed(25 downto 0);
        variable v_go : boolean;
        procedure mul(a : signed; b : unsigned) is
        begin
            s_op_a    <= resize(a, 13);
            s_op_b    <= resize(b, 13);
            s_mu_busy <= '1';
            s_mu_ld   <= '1';
        end procedure;
        function sclamp(x : signed(25 downto 0)) return unsigned is
        begin
            if x < -32 then return to_unsigned(0, 6);
            elsif x > 31 then return to_unsigned(63, 6);
            else return unsigned(resize(x + 32, 6)); end if;
        end function;
        function clamp1023(x : signed(25 downto 0)) return signed is
        begin
            if x > 1023 then return to_signed(1023, 13);
            elsif x < 0 then return to_signed(0, 13);
            else return resize(x, 13); end if;
        end function;
    begin
        if rising_edge(clk) then
            s_lut_we <= '0';
            -- bit-serial multiplier
            if s_mu_ld = '1' then
                s_mu_ld  <= '0';
                s_mu_acc <= (others => '0');
                s_mu_a   <= resize(s_op_a, 26);
                s_mu_b   <= s_op_b;
                s_mu_cnt <= to_unsigned(13, 4);
            elsif s_mu_busy = '1' then
                if s_mu_b(0) = '1' then s_mu_acc <= s_mu_acc + s_mu_a; end if;
                s_mu_a <= shift_left(s_mu_a, 1);
                s_mu_b <= shift_right(s_mu_b, 1);
                s_mu_cnt <= s_mu_cnt - 1;
                if s_mu_cnt = 1 then s_mu_busy <= '0'; end if;
            else
                s_bl_st <= s_bl_st + 1;
                case to_integer(s_bl_st) is
                    when 0 =>
                        mul(signed(resize(shift_left(resize(s_bl_e(8 downto 6), 10), to_integer(s_km))
                                   + shift_right(shift_left(to_unsigned(1, 10), to_integer(s_km)), 1), 13)), s_rm);
                    when 1 =>
                        s_bl_m <= clamp1023(shift_right(s_mu_acc, 8));
                        mul(signed(resize(shift_left(resize(s_bl_e(5 downto 0), 12), to_integer(s_kn))
                                   + shift_right(shift_left(to_unsigned(1, 12), to_integer(s_kn)), 1), 13)), s_rn);
                    when 2 =>
                        s_bl_n <= clamp1023(shift_right(s_mu_acc, 8));
                        mul(s_bl_m - 512, to_unsigned(53, 13));
                    when 3 =>
                        s_bl_si <= sclamp(shift_right(s_mu_acc, 10));
                    when 4 =>
                        s_bl_am <= C_SIG(to_integer(s_bl_si));
                    when 5 =>
                        mul(resize(s_db1, 13), resize(s_bl_am, 13));
                    when 6 =>
                        s_bl_lo <= s_b1 + resize(shift_right(s_mu_acc, 8), 12);
                        mul(resize(s_db2, 13), resize(s_bl_am, 13));
                    when 7 =>
                        s_bl_hi <= s_b2 + resize(shift_right(s_mu_acc, 8), 12);
                        mul(s_bl_n - resize(s_bl_lo, 13), to_unsigned(281, 13));
                    when 8 =>
                        s_bl_si <= sclamp(shift_right(s_mu_acc, 10));
                        mul(s_bl_n - resize(s_bl_hi, 13), to_unsigned(281, 13));
                    when 9 =>
                        s_bl_s1 <= C_SIG(to_integer(s_bl_si));
                        s_bl_si <= sclamp(shift_right(s_mu_acc, 10));
                    when 10 =>
                        s_bl_s2 <= C_SIG(to_integer(s_bl_si));
                    when 11 =>
                        mul(signed(resize(s_bl_s1, 13)), resize(to_unsigned(255, 8) - s_bl_s2, 13));
                    when others =>
                        s_lut_we <= '1';
                        s_lut_wa <= s_bl_e;
                        s_lut_wd <= std_logic_vector(s_mu_acc(15 downto 8));
                        s_bl_e   <= s_bl_e + 1;
                        s_bl_st  <= (others => '0');
                end case;
            end if;
        end if;
    end process p_build;

    -- ========================================================================
    -- Display reads (issued and captured on s_slot = '1' clocks)
    --   per line: rows rd-1 .. rd+2, groups 0 and 1 prefetched in hblank;
    --   during the line each new 16-column group fetches the one after.
    -- ========================================================================
    p_dread : process(clk)
        variable v_k : integer range 0 to 3;
    begin
        if rising_edge(clk) then
            if s_dpre_go = '1' then
                s_dpre <= (others => '0');
            end if;

            if s_slot = '1' then
                -- capture the read issued two clocks ago
                if s_dreq_v = '1' then
                    for k in 0 to 3 loop
                        if s_dreq_row = k then
                            if s_dreq_nxt = '0' then
                                s_dcur(k) <= (s_f_rd0, s_f_rd1, s_f_rd2);
                            else
                                s_dnxt(k) <= (s_f_rd0, s_f_rd1, s_f_rd2);
                            end if;
                        end if;
                    end loop;
                end if;
                s_dreq_v <= '0';
                if s_dpre < 8 and s_dpre_go = '0' then
                    -- hblank prefetch: 0..3 group 0 -> cur, 4..7 group 1 -> nxt
                    v_k := to_integer(s_dpre(1 downto 0));
                    s_dsp_ra   <= row15(s_drow_next(v_k)) + resize(s_dpre(2 downto 2), 11);
                    s_dreq_v   <= '1';
                    s_dreq_row <= s_dpre(1 downto 0);
                    s_dreq_nxt <= s_dpre(2);
                    s_dpre     <= s_dpre + 1;
                elsif s_dgrp < 4 then
                    v_k := to_integer(s_dgrp(1 downto 0));
                    s_dsp_ra   <= row15(s_drow(v_k)) + resize(s_dgrp_w, 11);
                    s_dreq_v   <= '1';
                    s_dreq_row <= s_dgrp(1 downto 0);
                    s_dreq_nxt <= '1';
                    s_dgrp     <= s_dgrp + 1;
                end if;
            end if;

            -- 16-column boundary at stage 2: the next group moves up (done in
            -- p_disp); fetch the group after it
            if s_dgrp_trigger = '1' then
                s_dcur   <= s_dnxt;
                s_dgrp   <= (others => '0');
                s_dgrp_w <= s_dgrp_wnext;
            end if;
        end if;
    end process p_dread;

    -- ========================================================================
    -- Display pipeline
    -- ========================================================================
    p_disp : process(clk)
        variable v_c   : signed(9 downto 0);
        variable v_cu  : unsigned(7 downto 0);
        variable v_i   : unsigned(3 downto 0);
        variable v_w   : t_dwords;
        variable v_tv1 : unsigned(4 downto 0);
        variable v_dl  : signed(23 downto 0);
        variable v_l   : unsigned(21 downto 0);
        variable v_u   : signed(13 downto 0);
        variable v_v   : signed(14 downto 0);
        variable v_x   : signed(13 downto 0);
        variable v_sa, v_sb : signed(13 downto 0);
        variable v_df  : signed(15 downto 0);
        variable v_dt  : signed(4 downto 0);
        variable v_vm  : unsigned(12 downto 0);
    begin
        if rising_edge(clk) then
            -- D1b: column c = clamp(xd + 2), registered (for timing)
            v_c := s1_xd + 2;
            if v_c < 0 then v_c := (others => '0'); elsif v_c > C_COLS - 1 then v_c := to_signed(C_COLS - 1, 10); end if;
            s1b_c     <= unsigned(v_c(7 downto 0));
            -- entering a new 16-column group: the next word moves up
            if s1_cstep = '1' and v_c(3 downto 0) = "0000" and v_c /= 0 and s1_first = '0' then
                s1b_sw <= '1';
            else
                s1b_sw <= '0';
            end if;
            s1b_cstep <= s1_cstep;
            s1b_first <= s1_first;
            s1b_fx    <= s1_fx;
            -- D2: cells of column c in rows rd-1 .. rd+2
            v_cu := s1b_c;
            v_i  := v_cu(3 downto 0);
            v_w  := s_dcur;
            s_dgrp_trigger <= s1b_sw;             -- p_dread moves nxt up next clock
            if s1b_sw = '1' then
                s_dgrp_wnext <= v_cu(7 downto 4) + 1;
            end if;
            if s1b_sw = '1' or s_dgrp_trigger = '1' then
                -- column 0 of the next group (still in s_dnxt)
                d2_a <= unsigned'(s_dnxt(0)(2)(0) & s_dnxt(0)(1)(0) & s_dnxt(0)(0)(0));
                d2_b <= unsigned'(s_dnxt(1)(2)(0) & s_dnxt(1)(1)(0) & s_dnxt(1)(0)(0));
                d2_c <= unsigned'(s_dnxt(2)(2)(0) & s_dnxt(2)(1)(0) & s_dnxt(2)(0)(0));
                d2_d <= unsigned'(s_dnxt(3)(2)(0) & s_dnxt(3)(1)(0) & s_dnxt(3)(0)(0));
            else
                d2_a <= bit3(v_w(0)(0), v_w(0)(1), v_w(0)(2), v_i);
                d2_b <= bit3(v_w(1)(0), v_w(1)(1), v_w(1)(2), v_i);
                d2_c <= bit3(v_w(2)(0), v_w(2)(1), v_w(2)(2), v_i);
                d2_d <= bit3(v_w(3)(0), v_w(3)(1), v_w(3)(2), v_i);
            end if;
            d2_cs <= s1b_cstep;
            d2_first <= s1b_first;
            s_fxp(2) <= s1b_fx;
            for i in 3 to 7 loop
                s_fxp(i) <= s_fxp(i - 1);
            end loop;

            -- D3: vertical tents
            d3_tv0 <= resize(d2_a, 5) + shift_left(resize(d2_b, 5), 1) + resize(d2_c, 5);
            -- tv1 - tv0 = (c + d) - (a + b), as magnitude and sign
            v_dt   := signed(resize(d2_c, 5) + resize(d2_d, 5)) - signed(resize(d2_a, 5) + resize(d2_b, 5));
            d3_dneg <= v_dt(4);
            d3_vd   <= v_dt;
            if v_dt(4) = '1' then d3_dmag <= unsigned(-v_dt); else d3_dmag <= unsigned(v_dt); end if;
            d3_b <= d2_b; d3_c <= d2_c;
            d3_cs <= d2_cs; d3_first <= d2_first;

            -- D4: vertical lerp
            -- vertical: tents at rows rd and rd+1, blended by fy
            v_vm := d3_dmag * s_fy;
            if d3_dneg = '1' then
                v_v := signed(resize(shift_left(resize(d3_tv0, 13), 8), 15)) - signed(resize(v_vm, 15));
            else
                v_v := signed(resize(shift_left(resize(d3_tv0, 13), 8), 15)) + signed(resize(v_vm, 15));
            end if;
            d4_v <= unsigned(v_v(12 downto 0));
            d4_b <= d3_b; d4_c <= d3_c;
            d4_vd <= d3_vd;
            d4_cs <= d3_cs; d4_first <= d3_first;

            -- D5: column shift register (xd-1 .. xd+2)
            if d4_cs = '1' then
                if d4_first = '1' then
                    s_vm1 <= d4_v; s_v0 <= d4_v; s_v1 <= d4_v; s_v2 <= d4_v;
                    s_gw0 <= d4_vd; s_gw1 <= d4_vd; s_gw2 <= d4_vd;
                    s_nb0 <= d4_b; s_nc0 <= d4_c; s_nb1 <= d4_b; s_nc1 <= d4_c; s_nb2 <= d4_b; s_nc2 <= d4_c;
                else
                    s_vm1 <= s_v0; s_v0 <= s_v1; s_v1 <= s_v2; s_v2 <= d4_v;
                    s_gw0 <= s_gw1; s_gw1 <= s_gw2; s_gw2 <= d4_vd;
                    s_nb0 <= s_nb1; s_nc0 <= s_nc1; s_nb1 <= s_nb2; s_nc1 <= s_nc2; s_nb2 <= d4_b; s_nc2 <= d4_c;
                end if;
            end if;

            -- D6: horizontal tents at xd and xd+1; nearest cell for blocks
            d6_t0 <= resize(s_vm1, 15) + shift_left(resize(s_v0, 15), 1) + resize(s_v1, 15);
            -- t1 - t0 = (v1 + v2) - (vm1 + v0), as magnitude and sign
            v_df := signed(resize(s_v1, 16) + resize(s_v2, 16)) - signed(resize(s_vm1, 16) + resize(s_v0, 16));
            d6_neg <= v_df(15);
            d6_gy  <= resize(s_gw0, 6) + resize(s_gw1, 6);       -- vertical slope at xd .. xd+1
            if v_df(15) = '1' then d6_dm <= unsigned(resize(-v_df, 15)); else d6_dm <= unsigned(resize(v_df, 15)); end if;
            if s_fy(7) = '0' then
                if s_fxp(5)(7) = '0' then d6_blk <= s_nb0; else d6_blk <= s_nb1; end if;
            else
                if s_fxp(5)(7) = '0' then d6_blk <= s_nc0; else d6_blk <= s_nc1; end if;
            end if;

            -- D7: horizontal lerp
            -- D7a: blend product, D7b: add (split for timing)
            d7_m   <= d6_dm(14 downto 7) * s_fxp(6)(7 downto 2);
            d7_neg <= d6_neg;
            d7_t0 <= d6_t0;
            if d7_neg = '1' then
                d7_l <= d7_t0 - resize(shift_left(resize(d7_m, 15), 1), 15);
            else
                d7_l <= d7_t0 + resize(shift_left(resize(d7_m, 15), 1), 15);
            end if;
            d7_blk <= d6_blk;

            -- G7-G8: edge direction. |gx| = dm / 128 and |gy| = 4 |sum of two
            -- column slopes| are on the same scale (horizontal tents carry
            -- x4 weight and x256 position). 4 sectors per quadrant.
            g7_a  <= d6_dm(14 downto 7);
            if d6_gy(5) = '1' then g7_b <= resize(unsigned(-d6_gy), 6) & "00"; else g7_b <= unsigned(d6_gy) & "00"; end if;
            g7_sx <= d6_neg;
            g7_sy <= d6_gy(5);
            if shift_left(resize(g7_b, 9), 1) < resize(g7_a, 9) then g8_r0 <= '1'; else g8_r0 <= '0'; end if;
            if g7_b < g7_a then g8_r1 <= '1'; else g8_r1 <= '0'; end if;
            if shift_left(resize(g7_a, 9), 1) < resize(g7_b, 9) then g8_r2 <= '1'; else g8_r2 <= '0'; end if;
            g8_sx <= g7_sx; g8_sy <= g7_sy;
            s_dir(9) <= dir16(g8_sx, g8_sy, g8_r0, g8_r1, g8_r2);
            for i in 10 to 13 loop
                s_dir(i) <= s_dir(i - 1);
            end loop;

            -- D8: level 0..255 (max tent sum 16 * 7 * 256 = 28672)
            v_l := d7_l * to_unsigned(73, 7);
            if v_l(21 downto 13) > 255 then d8_l <= (others => '1'); else d8_l <= v_l(20 downto 13); end if;
            d8_blk <= d7_blk;

            -- D9: smooth or blocks
            if s_smooth = '1' then d9_u0 <= d8_l; else d9_u0 <= C_F8(to_integer(d8_blk)); end if;

            -- D10-D11: edge sharpen u = 128 + (u0 - 128) * sh
            v_x := resize(signed('0' & d9_u0) - 128, 14);
            -- gain = (1 << sh_a) + term(sh_b): one adder, two muxes
            case to_integer(s_sh_a) is
                when 0      => v_sa := v_x;
                when 1      => v_sa := shift_left(v_x, 1);
                when 2      => v_sa := shift_left(v_x, 2);
                when 3      => v_sa := shift_left(v_x, 3);
                when 4      => v_sa := shift_left(v_x, 4);
                when others => v_sa := shift_left(v_x, 5);
            end case;
            case to_integer(s_sh_b) is
                when 1      => v_sb := shift_right(v_x, 2);
                when 2      => v_sb := shift_right(v_x, 1);
                when 3      => v_sb := v_x;
                when 4      => v_sb := shift_left(v_x, 1);
                when 5      => v_sb := shift_left(v_x, 2);
                when 6      => v_sb := shift_left(v_x, 3);
                when others => v_sb := (others => '0');
            end case;
            d10_t <= v_sa + v_sb;
            v_u := d10_t + 128;
            if v_u < 0 then d11_u <= (others => '0');
            elsif v_u > 255 then d11_u <= (others => '1');
            else d11_u <= unsigned(v_u(7 downto 0)); end if;

            -- D12: greyscale level (u x 1023 / 255); palette ROM read in p_pal
            -- F1-F3: outline key. Bright band where the level crosses 128
            -- (the blob edge): hard key, 255 where |u - 128| < 48, else 0
            if d11_u(7) = '1' then f1_d <= d11_u(6 downto 0); else f1_d <= not d11_u(6 downto 0); end if;
            f1_u  <= d11_u;
            if f1_d(6) = '0' and not (f1_d(5) = '1' and f1_d(4) = '1') then f2_o <= (others => '1'); else f2_o <= (others => '0'); end if;
            f2_u  <= f1_u;
            if s_outline = '1' then f3_u <= f2_o; else f3_u <= f2_u; end if;
            if s_outline = '1' then f3_i <= C_DIR_IDX(to_integer(s_dir(13))); else f3_i <= f2_u(7 downto 2); end if;
            f3_k <= f2_o(7);
            d12_k <= f3_k;

            d12_y <= shift_left(resize(f3_u, 10), 2) + resize(shift_right(f3_u, 6), 10);

            -- D13: wet; channel slots (y, u, v) = Y / Cb / Cr.
            -- ROM colour: Y6 widens to 10 bits by repeating the top bits,
            -- Cb5 / Cr5 by appending zeros (16 = neutral 512);
            -- with Outline, pixels off the line are black.
            if s_pal_sel = "00" then
                s_wet_y <= d12_y;
                s_wet_u <= C_CMID;                 -- grey: Cb = Cr = mid
                s_wet_v <= C_CMID;
            elsif s_outline = '1' and d12_k = '0' then
                s_wet_y <= (others => '0');
                s_wet_u <= C_CMID;
                s_wet_v <= C_CMID;
            else
                s_wet_y <= unsigned(std_logic_vector'(s_pal_rd(10 downto 5) & s_pal_rd(10 downto 7)));
                s_wet_u <= unsigned(std_logic_vector'(s_pal_rd(4 downto 0) & "00000"));
                s_wet_v <= unsigned(std_logic_vector'(s_pal_rd(15 downto 11) & "00000"));
            end if;
        end if;
    end process p_disp;

    p_pal : process(clk)
    begin
        if rising_edge(clk) then
            s_pal_rd <= s_pal(to_integer(s_pal_sel & f3_i));
        end if;
    end process p_pal;


    -- ========================================================================
    -- Output, padding (one register to make the total 20). Always wet: the
    -- core's yuv444_30b_blanking blanks video outside avid, so the dry
    -- video is never delayed (synthesis drops s_d(1..).y/u/v, ~570 FFs).
    -- ========================================================================
    p_out : process(clk)
    begin
        if rising_edge(clk) then
            s_out1   <= s_d(C_DRY_OUT_TAP);
            s_out1.y <= std_logic_vector(s_wet_y);
            s_out1.u <= std_logic_vector(s_wet_u);
            s_out1.v <= std_logic_vector(s_wet_v);
            s_out2 <= s_out1;
        end if;
    end process p_out;

    data_out.y       <= s_out2.y;
    data_out.u       <= s_out2.u;
    data_out.v       <= s_out2.v;
    data_out.avid    <= s_d(C_PROCESSING_DELAY_CLKS - 1).avid;
    data_out.hsync_n <= s_d(C_PROCESSING_DELAY_CLKS - 1).hs;
    data_out.vsync_n <= s_d(C_PROCESSING_DELAY_CLKS - 1).vs;
    data_out.field_n <= s_d(C_PROCESSING_DELAY_CLKS - 1).fld;

end architecture smoothlife;
