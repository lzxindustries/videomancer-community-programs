-- Videomancer SDK - Open source FPGA-based video effects development kit
-- Copyright (C) 2026 Daniel Haugen
-- File: generations.vhd - Generations Program for Videomancer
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
--   Generations
--
-- Author:
--   Daniel Haugen
--
-- Overview:
--   Multi-state cellular automata on a persistent 192 x 108 toroidal grid,
--   4 bits per cell (up to 16 states), at most one generation per frame.
--
--   Generations mode (MCell S/B/C rules): live cells that fail to survive
--   decay through C-2 dying states before clearing; only state-1 cells
--   count as neighbours (Brian's Brain, Star Wars, ...).
--   Cyclic mode (Griffeath): a cell advances to (state+1) mod C when at
--   least T neighbours (Moore or von Neumann) are already there: spirals.
--
--   Same streaming in-place engine as CA Life: frame RAM holds 4 cells per
--   16-bit word; a column cache keeps old rows r-1, r, r+1 in rotating
--   banks plus old row 0; the display shows the cached old generation.
--
--   16-entry palette (Spectrum / Ember / Ice / Mono) built continuously by
--   the sequential HSV converter, with a per-state matte key.
--
--   Video Inject (P3) is a hard luma key at 1023 - P3 (0 = off), pixelated
--   to the grid: each cell takes the video at its top-left pixel. Keyed
--   cells are stamped alive every generation and shown as the pixelated
--   video.
--
--   Invert (S3) reverses the palette and matte key over the states, on the
--   display only: dead cells get the alive colour, alive cells go black and
--   the dying states run from dark to bright. In Cyclic mode the order of
--   the states is reversed. Keyed video is shown as it is.
--
-- Resources:
--   Frame RAM 5376 x 16 (21 BRAM; 5184 used), column cache 256 x 16 (1 BRAM),
--   pixelated video line 256 x 31 (2 BRAM), ca_hsv_seq, lfsr16
--
-- Pipeline (C_PROCESSING_DELAY_CLKS = 8), display path:
--   1  : input register, DDA cell counters
--   2  : cache read address
--   3  : cache data (engine window here)
--   4  : cell state register
--   5  : palette colour + matte key lookup
--   6  : matte multiply (video x key)
--   7  : colour / matte / keyed video -> wet
--   8  : bypass / blanking mux
--
-- Parameters:
--   Pot 1  (registers_in(0))    : Rule          (16 presets per mode, P1 >> 6)
--   Pot 2  (registers_in(1))    : Speed         (< 16 frozen, else 1 gen per 16 - P2>>6 frames)
--   Pot 3  (registers_in(2))    : Video Inject  (0 = off; luma > 1023 - P3 stamps + shows keyed video)
--   Pot 4  (registers_in(3))    : Cell Size     (x1 / x2 / x4 / x8: grid 192x108 down to 24x13)
--   Pot 5  (registers_in(4))    : Hue
--   Pot 6  (registers_in(5))    : Palette       (Spectrum / Ember / Ice / Mono)
--   Tog 7  (registers_in(6)(0)) : Reseed        (Run / Hold)
--   Tog 8  (registers_in(6)(1)) : Mode          (Generations / Cyclic)
--   Tog 9  (registers_in(6)(2)) : Invert        (Off / On: reverses the state colours and matte key)
--   Tog 10 (registers_in(6)(3)) : Output        (Colour / Matte)
--   Tog 11 (registers_in(6)(4)) : Bypass
--   Fader  (registers_in(7))    : Seed Density  (reseed fill, 0..100 %)
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture generations of program_top is
    -- Colour space of this build. The archived _rgb variant shares all
    -- logic; it differs only here, in the port field names and the TOML.
    constant C_RGB  : boolean := false;
    -- chroma of black / grey: 0 for RGB (B = R = 0), mid-scale for Cb / Cr
    function cblk(rgb : boolean) return unsigned is
    begin
        if rgb then return to_unsigned(0, 10); end if;
        return to_unsigned(512, 10);
    end function;
    constant C_CBLK : unsigned(9 downto 0) := cblk(C_RGB);

    constant C_PROCESSING_DELAY_CLKS : integer := 8;
    constant C_DRY_OUT_TAP           : integer := 6;

    constant C_COLS  : integer := 192;
    constant C_ROWS  : integer := 108;
    constant C_WPR   : integer := 48;                 -- words per row (4 cells / word)
    constant C_FW    : integer := 5376;               -- frame words: 48 x 108 = 5184, 21 BRAM

    -- Generations rules (MCell S/B/C). Masks indexed by neighbour count.
    type t_mask_arr is array (0 to 15) of std_logic_vector(8 downto 0);
    type t_c_arr    is array (0 to 15) of unsigned(4 downto 0);
    --                                       876543210
    constant C_GEN_S : t_mask_arr := (
        "000000000",  -- Brian's Brain      /2/3
        "000111000",  -- Star Wars          345/2/4
        "000000110",  -- Frogs              12/34/3
        "000001100",  -- Belzhab            23/23/8
        "011110110",  -- Caterpillars       124567/378/4
        "000111100",  -- Circuit Genesis    2345/1234/8
        "000001100",  -- Cooties            23/2/8
        "111101001",  -- Glisserati         035678/245678/7
        "000111110",  -- Lava               12345/45678/8
        "000111000",  -- Living on the Edge 345/3/6
        "000111000",  -- Prairie on Fire    345/34/6
        "011011000",  -- Rake               3467/2678/6
        "000000100",  -- Spirals            2/234/5
        "001111000",  -- Sticks             3456/2/6
        "000001100",  -- Swirl              23/34/8
        "001110010"); -- Xtasy              1456/2356/16
    constant C_GEN_B : t_mask_arr := (
        "000000100", "000000100", "000011000", "000001100",
        "110001000", "000011110", "000000100", "111110100",
        "111110000", "000001000", "000011000", "111000100",
        "000011100", "000000100", "000011000", "001101100");
    constant C_GEN_C : t_c_arr := (
        to_unsigned(3, 5), to_unsigned(4, 5), to_unsigned(3, 5), to_unsigned(8, 5),
        to_unsigned(4, 5), to_unsigned(8, 5), to_unsigned(8, 5), to_unsigned(7, 5),
        to_unsigned(8, 5), to_unsigned(6, 5), to_unsigned(6, 5), to_unsigned(6, 5),
        to_unsigned(5, 5), to_unsigned(6, 5), to_unsigned(8, 5), to_unsigned(16, 5));

    -- Cyclic rules: states, threshold, von Neumann flag
    constant C_CYC_C : t_c_arr := (
        to_unsigned(3, 5), to_unsigned(4, 5), to_unsigned(5, 5), to_unsigned(3, 5),
        to_unsigned(4, 5), to_unsigned(6, 5), to_unsigned(8, 5), to_unsigned(6, 5),
        to_unsigned(8, 5), to_unsigned(12, 5), to_unsigned(16, 5), to_unsigned(4, 5),
        to_unsigned(6, 5), to_unsigned(8, 5), to_unsigned(12, 5), to_unsigned(16, 5));
    type t_t_arr is array (0 to 15) of unsigned(1 downto 0);
    constant C_CYC_T : t_t_arr := (
        "11", "11", "11", "10", "10", "10", "10", "01",
        "01", "01", "01", "01", "01", "01", "01", "01");
    constant C_CYC_VN : std_logic_vector(0 to 15) := "0000000000011111";

    -- 256 / (C-1) and 256 / C for palette position u, indexed by C
    type t_recip is array (0 to 16) of unsigned(8 downto 0);
    constant C_RG : t_recip := (
        to_unsigned(256, 9), to_unsigned(256, 9), to_unsigned(256, 9), to_unsigned(128, 9),
        to_unsigned(85, 9),  to_unsigned(64, 9),  to_unsigned(51, 9),  to_unsigned(43, 9),
        to_unsigned(37, 9),  to_unsigned(32, 9),  to_unsigned(28, 9),  to_unsigned(26, 9),
        to_unsigned(23, 9),  to_unsigned(21, 9),  to_unsigned(20, 9),  to_unsigned(18, 9),
        to_unsigned(17, 9));
    constant C_RC : t_recip := (
        to_unsigned(256, 9), to_unsigned(256, 9), to_unsigned(128, 9), to_unsigned(85, 9),
        to_unsigned(64, 9),  to_unsigned(51, 9),  to_unsigned(43, 9),  to_unsigned(37, 9),
        to_unsigned(32, 9),  to_unsigned(28, 9),  to_unsigned(26, 9),  to_unsigned(23, 9),
        to_unsigned(21, 9),  to_unsigned(20, 9),  to_unsigned(18, 9),  to_unsigned(17, 9),
        to_unsigned(16, 9));

    function slice4(w : std_logic_vector(15 downto 0); b : unsigned(1 downto 0)) return unsigned is
    begin
        case b is
            when "00"   => return unsigned(w(3 downto 0));
            when "01"   => return unsigned(w(7 downto 4));
            when "10"   => return unsigned(w(11 downto 8));
            when others => return unsigned(w(15 downto 12));
        end case;
    end function;

    -- ------------------------------------------------------------------------
    -- Controls
    -- ------------------------------------------------------------------------
    signal s_rule_i    : unsigned(3 downto 0) := (others => '0');
    signal s_cyclic    : std_logic := '0';
    signal s_gs, s_gb  : std_logic_vector(8 downto 0) := (others => '0');
    signal s_c         : unsigned(4 downto 0) := to_unsigned(3, 5);
    signal s_ct        : unsigned(1 downto 0) := "01";
    signal s_vn        : std_logic := '0';
    signal s_speed     : unsigned(9 downto 0) := (others => '1');
    signal s_thr       : unsigned(9 downto 0) := (others => '1');
    signal s_noise_pot : unsigned(9 downto 0) := (others => '0');
    -- active grid (Cell Size): cols = 192 >> k, rows = 108 >> k, latched per field
    signal s_k         : unsigned(1 downto 0) := "00";
    signal s_cols      : unsigned(7 downto 0) := to_unsigned(C_COLS, 8);
    signal s_rows      : unsigned(6 downto 0) := to_unsigned(C_ROWS, 7);
    signal s_cm1       : unsigned(7 downto 0) := to_unsigned(C_COLS - 1, 8);
    signal s_rm1       : unsigned(6 downto 0) := to_unsigned(C_ROWS - 1, 7);
    signal s_wm1       : unsigned(5 downto 0) := to_unsigned(C_WPR - 1, 6);
    signal s_lastbase  : unsigned(12 downto 0) := to_unsigned(C_WPR * (C_ROWS - 1), 13);
    signal s_noise_thr : unsigned(15 downto 0) := (others => '0');
    signal s_hue       : unsigned(9 downto 0) := (others => '0');
    signal s_pal_sel   : unsigned(1 downto 0) := "00";
    signal s_reseed    : std_logic := '0';
    signal s_invert    : std_logic := '0';
    signal s_matte     : std_logic := '0';
    signal s_bypass    : std_logic := '0';
    signal s_fill      : unsigned(15 downto 0) := to_unsigned(19661, 16);  -- reseed density (fader)
    signal s_interlace : std_logic := '0';
    signal s_last_rule : unsigned(6 downto 0) := (others => '1');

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

    -- Channel slots carry (y, u, v) = (G, B, R) on the RGB build, Y / Cb / Cr
    -- on the YUV build. Luma for video inject: Y, or on RGB
    -- (R + 2G + B) / 4
    function lum(p : t_px) return unsigned is
    begin
        if not C_RGB then
            return unsigned(p.y);
        end if;
        return resize(shift_right(shift_left(resize(unsigned(p.y), 12), 1)
                      + resize(unsigned(p.u), 12) + resize(unsigned(p.v), 12), 2), 10);
    end function;

    -- ------------------------------------------------------------------------
    -- Measurement and DDA
    -- ------------------------------------------------------------------------
    signal s_w_m_cols : unsigned(11 downto 0) := to_unsigned(1920 - C_COLS, 12);
    signal s_h_m_rows : unsigned(11 downto 0) := to_unsigned(1080 - C_ROWS, 12);
    signal s_pix_cnt  : unsigned(11 downto 0) := (others => '0');
    signal s_line_cnt : unsigned(11 downto 0) := (others => '0');
    -- Interlaced modes: field handling derived from the sync itself
    -- (data_in.field_n is a constant '1' from the core).
    signal s_lc_prev  : unsigned(11 downto 0) := (others => '0');  -- lines in the field before
    signal s_lc_min   : unsigned(11 downto 0) := (others => '0');  -- smaller of the two fields
    signal s_step     : std_logic := '1';                          -- this field may step a generation
    signal s_dcnt     : unsigned(19 downto 0) := (others => '0');  -- clocks since vsync end
    signal s_dgap     : unsigned(19 downto 0) := (others => '0');  -- s_dcnt at the first line of a gapped field
    signal s_dreach   : std_logic := '0';   -- s_dcnt >= s_dgap
    signal s_dquart   : std_logic := '0';   -- 4 * s_dcnt >= s_dgap
    signal s_hold     : std_logic := '0';   -- field's first line not reached yet
    signal s_dwait    : std_logic := '0';   -- no line start seen since vsync end
    signal s_nogap    : std_logic := '0';   -- this field had no avid gap after its vsync
    signal s_nogap_p  : std_logic := '0';   -- same, for the field before

    signal s1_avid  : std_logic := '0';
    signal s1_tick  : std_logic := '0';
    signal s1_x     : unsigned(7 downto 0) := (others => '0');
    signal s1_hacc  : unsigned(11 downto 0) := (others => '0');

    signal s_vs_prev   : std_logic := '1';
    signal s_vacc      : unsigned(11 downto 0) := (others => '0');
    signal s_r         : unsigned(6 downto 0) := (others => '0');
    signal s_pass      : std_logic := '1';
    signal s_rowbase   : unsigned(12 downto 0) := (others => '0');
    signal s_nextbase  : unsigned(12 downto 0) := to_unsigned(C_WPR, 13);
    signal s_bp, s_bc, s_bn : unsigned(1 downto 0) := "00";

    signal s_l_pass    : std_logic := '0';
    signal s_l_last    : std_logic := '0';
    signal s_l_rowbase : unsigned(12 downto 0) := (others => '0');
    signal s_l_bp, s_l_bc, s_l_bn : unsigned(1 downto 0) := "00";

    signal s_first     : std_logic := '1';
    signal s_fc        : unsigned(3 downto 0) := (others => '0');
    signal s_gen_now   : std_logic := '0';
    signal s_rs_now    : std_logic := '0';

    -- ------------------------------------------------------------------------
    -- RAMs
    -- ------------------------------------------------------------------------
    type t_fram is array (0 to C_FW - 1) of std_logic_vector(15 downto 0);
    signal s_fram   : t_fram := (others => (others => '0'));
    signal s_f_ra   : unsigned(12 downto 0) := (others => '0');
    signal s_f_rd   : std_logic_vector(15 downto 0) := (others => '0');
    signal s_f_we   : std_logic := '0';
    signal s_f_wa   : unsigned(12 downto 0) := (others => '0');
    signal s_f_wd   : std_logic_vector(15 downto 0) := (others => '0');

    type t_cache is array (0 to 255) of std_logic_vector(15 downto 0);
    signal s_cache  : t_cache := (others => (others => '0'));
    signal s_c_ra   : unsigned(7 downto 0) := (others => '0');
    signal s_c_rd   : std_logic_vector(15 downto 0) := (others => '0');
    signal s_c_we   : std_logic;
    signal s_c_wa   : unsigned(7 downto 0);
    signal s_c_wd   : std_logic_vector(15 downto 0);
    signal s_pc_we  : std_logic := '0';
    signal s_pc_wa  : unsigned(7 downto 0) := (others => '0');
    signal s_pc_wd  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_ec_we  : std_logic := '0';
    signal s_ec_wa  : unsigned(7 downto 0) := (others => '0');
    signal s_ec_wd  : std_logic_vector(15 downto 0) := (others => '0');

    -- ------------------------------------------------------------------------
    -- Sequencer
    -- ------------------------------------------------------------------------
    signal s_hseq      : unsigned(3 downto 0) := (others => '1');
    signal s_wrap      : std_logic_vector(11 downto 0) := (others => '0');  -- n & c & p
    signal s_word_cur  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_word_nxt  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_fetch_s1, s_fetch_s2 : std_logic := '0';
    signal s_pre_run   : std_logic := '0';
    signal s_pre_w     : unsigned(5 downto 0) := (others => '0');
    signal s_pre_ph    : unsigned(3 downto 0) := (others => '0');
    signal s_pre_first : std_logic_vector(15 downto 0) := (others => '0');
    signal s_pre_last  : std_logic_vector(15 downto 0) := (others => '0');

    -- ------------------------------------------------------------------------
    -- Engine
    -- ------------------------------------------------------------------------
    signal s_tick2, s_tick3 : std_logic := '0';
    signal s_x2, s_x3       : unsigned(7 downto 0) := (others => '0');
    signal s_avid3p         : std_logic := '0';
    signal s_colL, s_colM, s_col0 : std_logic_vector(11 downto 0) := (others => '0');  -- n(11:8) c(7:4) p(3:0)
    signal s_e_go     : std_logic := '0';
    signal s_e_x      : unsigned(7 downto 0) := (others => '0');
    signal s_e_flags  : std_logic_vector(7 downto 0) := (others => '0');
    signal s_e_centre : unsigned(3 downto 0) := (others => '0');
    signal s_e_t      : unsigned(3 downto 0) := (others => '0');
    signal s_e_inj    : std_logic := '0';
    signal s_e_y      : unsigned(9 downto 0) := (others => '0');
    signal s_q_go     : std_logic := '0';
    signal s_q_x      : unsigned(7 downto 0) := (others => '0');
    signal s_q_cnt    : unsigned(3 downto 0) := (others => '0');
    signal s_q_centre : unsigned(3 downto 0) := (others => '0');
    signal s_q_t      : unsigned(3 downto 0) := (others => '0');
    signal s_q_inj    : std_logic := '0';
    signal s_q_y      : unsigned(9 downto 0) := (others => '0');
    signal s_q_rnd    : unsigned(3 downto 0) := (others => '0');
    signal s_q_yc     : unsigned(3 downto 0) := (others => '0');
    signal s_q_noise, s_q_fill : std_logic := '0';
    signal s_n_go     : std_logic := '0';
    signal s_n_x      : unsigned(7 downto 0) := (others => '0');
    signal s_n_val    : unsigned(3 downto 0) := (others => '0');
    signal s_wbits    : std_logic_vector(11 downto 0) := (others => '0');

    signal s_lfsr : std_logic_vector(15 downto 0);

    -- ------------------------------------------------------------------------
    -- Palette
    -- ------------------------------------------------------------------------
    type t_pal is array (0 to 15) of unsigned(9 downto 0);
    type t_key is array (0 to 15) of unsigned(7 downto 0);
    signal s_pal_y : t_pal := (others => (others => '0'));
    signal s_pal_u : t_pal := (others => (others => '0'));
    signal s_pal_v : t_pal := (others => (others => '0'));
    signal s_key   : t_key := (others => (others => '0'));
    signal s_hidx  : unsigned(3 downto 0);
    signal s_fa_idx : unsigned(3 downto 0) := (others => '0');
    signal s_fa_u   : unsigned(7 downto 0) := (others => '0');
    signal s_fa_ck  : unsigned(7 downto 0) := (others => '0');
    signal s_b_853  : unsigned(9 downto 0) := (others => '0');
    signal s_b_156, s_b_199, s_b_114, s_b_153, s_b_217, s_b_u : unsigned(7 downto 0) := (others => '0');
    signal s_b_blk  : std_logic := '0';
    signal s_fa_kind  : std_logic_vector(1 downto 0) := "00";   -- 00 dead, 01 alive, 10 dying, 11 cyclic
    signal s_fa1_idx  : unsigned(3 downto 0) := (others => '0');
    signal s_fa1_kind : std_logic_vector(1 downto 0) := "00";
    signal s_fa1_r    : unsigned(8 downto 0) := (others => '0');
    signal s_fa1_mul  : unsigned(4 downto 0) := (others => '0');
    signal s_fa_blk : std_logic := '0';
    signal s_ph, s_hin : unsigned(9 downto 0) := (others => '0');
    signal s_sin, s_vin : unsigned(7 downto 0) := (others => '0');
    signal s_hsv_vout : std_logic;
    signal s_hsv_widx : unsigned(3 downto 0);
    signal s_hsv_y, s_hsv_u, s_hsv_v : unsigned(9 downto 0);

    -- ------------------------------------------------------------------------
    -- Display
    -- ------------------------------------------------------------------------
    signal s_cell4 : unsigned(3 downto 0) := (others => '0');
    signal s_k5    : unsigned(7 downto 0) := (others => '0');
    signal s_cy5, s_cu5, s_cv5 : unsigned(9 downto 0) := (others => '0');
    signal s_cy6, s_cu6, s_cv6 : unsigned(9 downto 0) := (others => '0');
    signal s_py6   : unsigned(17 downto 0) := (others => '0');
    signal s_pu6, s_pv6 : signed(19 downto 0) := (others => '0');
    signal s_wet_y, s_wet_u, s_wet_v : unsigned(9 downto 0) := (others => '0');
    -- pixelated video: key(30) & y & u & v per cell, written on the pass
    -- line of each cell row, read on the other lines
    type t_lb is array (0 to 255) of std_logic_vector(30 downto 0);
    signal s_lb      : t_lb := (others => (others => '0'));
    signal s_lb_ra   : unsigned(7 downto 0) := (others => '0');
    signal s_lb_rd   : std_logic_vector(30 downto 0) := (others => '0');
    signal s_lb_we   : std_logic := '0';
    signal s_lb_wa   : unsigned(7 downto 0) := (others => '0');
    signal s_lb_wd   : std_logic_vector(30 downto 0) := (others => '0');
    signal s_lbq     : std_logic_vector(30 downto 0) := (others => '0');
    signal s_vid5, s_vid6 : std_logic_vector(30 downto 0) := (others => '0');
    signal s_out1 : t_px := C_PX0;

begin

    -- ========================================================================
    -- Controls
    -- ========================================================================
    p_ctrl : process(clk)
        variable v_id : std_logic_vector(3 downto 0);
        variable v_sq : unsigned(19 downto 0);
        variable v_i  : integer range 0 to 15;
    begin
        if rising_edge(clk) then
            s_rule_i <= unsigned(registers_in(0)(9 downto 6));
            s_cyclic <= registers_in(6)(1);
            v_i := to_integer(s_rule_i);
            s_gs <= C_GEN_S(v_i);
            s_gb <= C_GEN_B(v_i);
            if s_cyclic = '1' then s_c <= C_CYC_C(v_i); else s_c <= C_GEN_C(v_i); end if;
            s_ct <= C_CYC_T(v_i);
            s_vn <= C_CYC_VN(v_i);
            s_speed     <= unsigned(registers_in(1));
            -- inject threshold: P3 0 = none (luma never > 1023), 100 % = all
            s_thr       <= not unsigned(registers_in(2));
            s_noise_thr <= (others => '0');            -- noise removed (P4 is Cell Size)
            s_k         <= unsigned(registers_in(3)(9 downto 8));
            s_hue     <= unsigned(registers_in(4));
            s_pal_sel <= unsigned(registers_in(5)(9 downto 8));
            s_reseed  <= registers_in(6)(0);
            s_invert  <= registers_in(6)(2);
            s_matte   <= registers_in(6)(3);
            s_bypass  <= registers_in(6)(4);
            s_fill <= unsigned(registers_in(7)) & "000000";
            v_id := registers_in(8)(3 downto 0);
            if v_id = C_NTSC or v_id = C_PAL or v_id = C_1080I50
               or v_id = C_1080I5994 or v_id = C_1080I60 then
                s_interlace <= '1';
            else
                s_interlace <= '0';
            end if;
        end if;
    end process p_ctrl;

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

    -- ========================================================================
    -- Stage 1: horizontal DDA
    -- ========================================================================
    p_hcount : process(clk)
    begin
        if rising_edge(clk) then
            s1_avid <= data_in.avid;
            s1_tick <= '0';
            if data_in.avid = '1' then
                if s1_avid = '0' then
                    s1_x    <= (others => '0');
                    s1_hacc <= (others => '0');
                    s1_tick <= '1';
                elsif s1_hacc >= s_w_m_cols then
                    s1_hacc <= s1_hacc - s_w_m_cols;
                    s1_x    <= s1_x + 1;
                    s1_tick <= '1';
                else
                    s1_hacc <= s1_hacc + s_cols;
                end if;
            end if;
        end if;
    end process p_hcount;

    -- ========================================================================
    -- Measurement, vertical DDA, frame scheduling
    -- ========================================================================
    p_vert : process(clk)
        variable v_period : unsigned(4 downto 0);
        variable v_gen    : std_logic;
        variable v_step   : std_logic;
        variable v_lc     : unsigned(11 downto 0);
        variable v_go     : boolean;
        variable v_rs     : std_logic;
    begin
        if rising_edge(clk) then
            s_vs_prev <= data_in.vsync_n;

            -- Interlaced field timing. The SDK standalone sync gives one
            -- vertical avid gap per frame, so every second field's vsync
            -- ends inside active video. Such a field holds row 0 until the
            -- vsync-to-first-line delay measured in the gapped field has
            -- passed, so both fields start their rows at the same height
            -- and the vertical-blank preload is over before row 0 is used.
            if s_dcnt /= x"FFFFF" then
                s_dcnt <= s_dcnt + 1;
            end if;
            if s_dcnt >= s_dgap then s_dreach <= '1'; else s_dreach <= '0'; end if;
            if s_dcnt(19 downto 18) /= "00" or shift_left(s_dcnt, 2) >= s_dgap then
                s_dquart <= '1';
            else
                s_dquart <= '0';
            end if;
            if s_line_cnt < s_lc_prev then s_lc_min <= s_line_cnt; else s_lc_min <= s_lc_prev; end if;

            if data_in.avid = '1' then
                s_pix_cnt <= s_pix_cnt + 1;
            elsif s1_avid = '1' then
                s_w_m_cols <= s_pix_cnt - s_cols;
                s_pix_cnt  <= (others => '0');
            end if;

            if s_vs_prev = '0' and data_in.vsync_n = '1' then
                -- interlaced: scale to the shorter field, so every field
                -- reaches every cell row
                v_lc := s_line_cnt;
                if s_interlace = '1' then v_lc := s_lc_min; end if;
                if v_lc > s_rows then
                    s_h_m_rows <= v_lc - s_rows;
                end if;
                s_lc_prev <= s_line_cnt;
                -- latch the cell size for this field
                s_cols     <= shift_right(to_unsigned(C_COLS, 8), to_integer(s_k));
                s_rows     <= shift_right(to_unsigned(C_ROWS, 7), to_integer(s_k));
                s_cm1      <= shift_right(to_unsigned(C_COLS, 8), to_integer(s_k)) - 1;
                s_rm1      <= shift_right(to_unsigned(C_ROWS, 7), to_integer(s_k)) - 1;
                s_wm1      <= resize(shift_right(to_unsigned(C_COLS, 8), to_integer(s_k) + 2), 6) - 1;
                s_lastbase <= resize((resize(shift_right(to_unsigned(C_ROWS, 7), to_integer(s_k)), 13) - 1) * to_unsigned(C_WPR, 6), 13);
                s_line_cnt <= (others => '0');
                s_vacc     <= (others => '0');
                s_r        <= (others => '0');
                s_pass     <= '1';
                s_rowbase  <= (others => '0');
                s_nextbase <= to_unsigned(C_WPR, 13);
                s_bp <= "00"; s_bc <= "01"; s_bn <= "10";

                if s_speed < 16 then
                    v_period := (others => '0');
                else
                    v_period := to_unsigned(16, 5) - resize(s_speed(9 downto 6), 5);
                end if;
                -- field timing restart
                s_dcnt    <= (others => '0');
                s_dreach  <= '0';
                s_dquart  <= '0';
                s_hold    <= s_interlace;
                s_dwait   <= s_interlace;
                s_nogap   <= '0';
                s_nogap_p <= s_nogap;
                -- two fields in a row without a gap: the stored delay is stale
                if s_nogap = '1' and s_nogap_p = '1' then
                    s_dgap <= (others => '0');
                end if;
                -- One generation per frame: in interlaced modes only every
                -- other field may step. With standalone sync that is the
                -- gapped field (the one after a field without a gap);
                -- otherwise the fields simply alternate.
                v_step := '1';
                if s_interlace = '1' then
                    if s_nogap = '1' then
                        v_step := '1';
                    elsif s_nogap_p = '1' then
                        v_step := '0';
                    else
                        v_step := not s_step;
                    end if;
                end if;
                s_step <= v_step;
                v_gen := '0';
                v_rs  := '0';
                if v_step = '1' then
                    if v_period /= 0 then
                        if s_fc + 1 >= v_period then
                            s_fc  <= (others => '0');
                            v_gen := '1';
                        else
                            s_fc <= s_fc + 1;
                        end if;
                    end if;
                    -- reseed on request, at start-up, or when the rule / mode changes
                    if s_reseed = '1' or s_first = '1' or (s_cyclic & s_rule_i & s_k) /= s_last_rule then
                        v_gen := '1';
                        v_rs  := '1';
                        s_first <= '0';
                    end if;
                    s_last_rule <= s_cyclic & s_rule_i & s_k;
                end if;
                s_gen_now <= v_gen;
                s_rs_now  <= v_rs;
            end if;

            if s1_avid = '1' and data_in.avid = '0' and s_hold = '0' then
                s_line_cnt <= s_line_cnt + 1;
                if s_vacc >= s_h_m_rows then
                    s_vacc <= s_vacc - s_h_m_rows;
                    if s_r < s_rm1 then
                        s_r        <= s_r + 1;
                        s_pass     <= '1';
                        s_rowbase  <= s_nextbase;
                        s_nextbase <= s_nextbase + C_WPR;
                        s_bp <= s_bc; s_bc <= s_bn; s_bn <= s_bp;
                    else
                        s_pass <= '0';
                    end if;
                else
                    s_vacc <= s_vacc + s_rows;
                    s_pass <= '0';
                end if;
            end if;

            if s1_avid = '0' and data_in.avid = '1' then
                -- Is this the field's first line? Always in progressive
                -- modes. In interlaced modes the first line start after
                -- vsync end is the first line if avid had a vertical gap
                -- (its delay is at least a quarter of the stored one, and
                -- is then stored). Otherwise the field has no gap: wait
                -- until the stored delay has passed.
                v_go := true;
                if s_hold = '1' then
                    if s_dwait = '1' and s_dquart = '1' then
                        s_dgap <= s_dcnt;
                    elsif s_dreach = '1' then
                        s_nogap <= '1';
                    else
                        s_nogap <= '1';
                        v_go := false;
                    end if;
                    s_dwait <= '0';
                    if v_go then
                        s_hold <= '0';
                    end if;
                end if;
                if v_go then s_l_pass <= s_pass; else s_l_pass <= '0'; end if;
                s_l_rowbase <= s_rowbase;
                s_l_bp <= s_bp; s_l_bc <= s_bc; s_l_bn <= s_bn;
                if s_r = s_rm1 then s_l_last <= '1'; else s_l_last <= '0'; end if;
            end if;
        end if;
    end process p_vert;

    lfsr_inst : entity work.lfsr16
        port map (clk => clk, enable => '1', seed => x"ACE1", load => '0', q => s_lfsr);

    -- ========================================================================
    -- RAMs
    -- ========================================================================
    p_fram : process(clk)
    begin
        if rising_edge(clk) then
            if s_f_we = '1' then
                s_fram(to_integer(s_f_wa)) <= s_f_wd;
            end if;
            s_f_rd <= s_fram(to_integer(s_f_ra));
        end if;
    end process p_fram;

    s_c_we <= s_pc_we or s_ec_we;
    s_c_wa <= s_pc_wa when s_pc_we = '1' else s_ec_wa;
    s_c_wd <= s_pc_wd when s_pc_we = '1' else s_ec_wd;

    p_cache : process(clk)
    begin
        if rising_edge(clk) then
            if s_c_we = '1' then
                s_cache(to_integer(s_c_wa)) <= s_c_wd;
            end if;
            s_c_rd <= s_cache(to_integer(s_c_ra));
        end if;
    end process p_cache;

    -- ========================================================================
    -- Sequencer (see life.vhd): cache address, hblank prefetch, word
    -- streaming every 4 cells, vertical-blank cache preload.
    -- ========================================================================
    p_seq : process(clk)
        variable v_nb : unsigned(12 downto 0);
        variable v_k  : integer range 0 to 3;
    begin
        if rising_edge(clk) then
            s_pc_we <= '0';
            s_fetch_s1 <= '0';

            s_c_ra   <= s1_x;
            s_tick2  <= s1_tick;
            s_x2     <= s1_x;
            s_tick3  <= s_tick2;
            s_x3     <= s_x2;
            s_avid3p <= s_d(2).avid;

            -- ---- vertical-blank preload: banks {row0, 0, row0, last row} ------
            if s_vs_prev = '0' and data_in.vsync_n = '1' then
                s_pre_run <= '1';
                s_pre_w   <= (others => '0');
                s_pre_ph  <= (others => '0');
            elsif s_pre_run = '1' then
                s_pre_ph <= s_pre_ph + 1;
                case to_integer(s_pre_ph) is
                    when 0 => s_f_ra <= resize(s_pre_w, 13);
                    when 1 => s_f_ra <= s_lastbase + s_pre_w;
                    when 2 => s_pre_first <= s_f_rd;
                    when 3 => s_pre_last  <= s_f_rd;
                    when 4 | 5 | 6 | 7 =>
                        v_k := to_integer(s_pre_ph(1 downto 0));
                        s_pc_we <= '1';
                        s_pc_wa <= resize(s_pre_w & s_pre_ph(1 downto 0), 8);
                        s_pc_wd <= s_pre_first(4 * v_k + 3 downto 4 * v_k) & "0000"
                                   & s_pre_first(4 * v_k + 3 downto 4 * v_k)
                                   & s_pre_last(4 * v_k + 3 downto 4 * v_k);
                    when others =>
                        s_pre_ph <= (others => '0');
                        if s_pre_w = s_wm1 then
                            s_pre_run <= '0';
                            s_hseq    <= (others => '0');
                        else
                            s_pre_w <= s_pre_w + 1;
                        end if;
                end case;
            end if;

            -- ---- hblank prefetch -----------------------------------------
            if s1_avid = '1' and data_in.avid = '0' then
                s_hseq <= (others => '0');
            elsif s_hseq /= 15 and s_pre_run = '0' then
                s_hseq <= s_hseq + 1;
                if s_r = s_rm1 then v_nb := (others => '0'); else v_nb := s_nextbase; end if;
                case to_integer(s_hseq) is
                    when 1 =>
                        s_f_ra <= v_nb + s_wm1;
                    when 3 =>
                        if s_r = s_rm1 then
                            s_wrap(11 downto 8) <= s_c_rd(15 downto 12);
                        else
                            s_wrap(11 downto 8) <= s_f_rd(15 downto 12);
                        end if;
                        s_wrap(7 downto 4) <= std_logic_vector(slice4(s_c_rd, s_bc));
                        s_wrap(3 downto 0) <= std_logic_vector(slice4(s_c_rd, s_bp));
                        s_f_ra <= v_nb;
                    when 5 =>
                        s_word_cur <= s_f_rd;
                        s_f_ra <= v_nb + 1;
                    when 7 =>
                        s_word_nxt <= s_f_rd;
                    when others => null;
                end case;
                if s_hseq < 4 then
                    s_c_ra <= s_cm1;
                end if;
            end if;

            -- ---- active: word streaming every 4 cells (stage 3) -----------
            if s_tick3 = '1' and s_l_pass = '1' and s_x3(1 downto 0) = "00" and s_x3 /= 0 then
                s_word_cur <= s_word_nxt;
                s_f_ra <= s_l_rowbase + C_WPR + resize(s_x3(7 downto 2), 13) + 1;
                s_fetch_s1 <= '1';
            end if;
            s_fetch_s2 <= s_fetch_s1;
            if s_fetch_s2 = '1' then
                s_word_nxt <= s_f_rd;
            end if;
        end if;
    end process p_seq;

    -- ========================================================================
    -- Engine stage 3: column window, neighbour match flags
    --   flags: 0..2 = left column (p, c, n), 3 = up, 4 = down,
    --          5..7 = right column (p, c, n)
    -- ========================================================================
    p_engine : process(clk)
        variable v_col  : std_logic_vector(11 downto 0);
        variable v_n    : std_logic_vector(3 downto 0);
        variable v_go   : boolean;
        variable v_wd   : std_logic_vector(15 downto 0);
        variable v_pos  : integer range 0 to 3;
        variable v_ctr  : unsigned(3 downto 0);
        variable v_t    : unsigned(3 downto 0);
        variable v_m    : unsigned(3 downto 0);
        variable v_f    : std_logic_vector(7 downto 0);
    begin
        if rising_edge(clk) then
            s_e_go  <= '0';
            s_ec_we <= '0';
            v_go  := false;
            v_col := (others => '0');

            if s_tick3 = '1' and s_l_pass = '1' then
                v_pos := to_integer(s_x3(1 downto 0));
                if s_l_last = '1' then
                    v_n := s_c_rd(15 downto 12);
                elsif v_pos = 0 and s_x3 /= 0 then
                    v_n := s_word_nxt(3 downto 0);
                else
                    v_n := s_word_cur(4 * v_pos + 3 downto 4 * v_pos);
                end if;
                v_col := v_n & std_logic_vector(slice4(s_c_rd, s_l_bc)) & std_logic_vector(slice4(s_c_rd, s_l_bp));
                v_wd := s_c_rd;
                case s_l_bn is
                    when "00"   => v_wd(3 downto 0)   := v_n;
                    when "01"   => v_wd(7 downto 4)   := v_n;
                    when "10"   => v_wd(11 downto 8)  := v_n;
                    when others => null;   -- bank 3 holds old row 0, never "next"
                end case;
                s_ec_we <= '1';
                s_ec_wa <= s_x3;
                s_ec_wd <= v_wd;
                if s_x3 = 0 then
                    s_colL <= s_wrap;
                    s_colM <= v_col;
                    s_col0 <= v_col;
                else
                    v_go := true;
                    s_colL <= s_colM;
                    s_colM <= v_col;
                    s_e_x  <= s_x3 - 1;
                end if;
            elsif s_avid3p = '1' and s_d(2).avid = '0' and s_l_pass = '1' then
                v_col := s_col0;
                v_go  := true;
                s_e_x <= s_cm1;
            end if;

            if v_go then
                v_ctr := unsigned(s_colM(7 downto 4));
                if v_ctr + 1 >= s_c then v_t := (others => '0'); else v_t := v_ctr + 1; end if;
                if s_cyclic = '1' then v_m := v_t; else v_m := to_unsigned(1, 4); end if;
                v_f := (others => '0');
                if unsigned(s_colL(3 downto 0))  = v_m then v_f(0) := '1'; end if;
                if unsigned(s_colL(7 downto 4))  = v_m then v_f(1) := '1'; end if;
                if unsigned(s_colL(11 downto 8)) = v_m then v_f(2) := '1'; end if;
                if unsigned(s_colM(3 downto 0))  = v_m then v_f(3) := '1'; end if;
                if unsigned(s_colM(11 downto 8)) = v_m then v_f(4) := '1'; end if;
                if unsigned(v_col(3 downto 0))   = v_m then v_f(5) := '1'; end if;
                if unsigned(v_col(7 downto 4))   = v_m then v_f(6) := '1'; end if;
                if unsigned(v_col(11 downto 8))  = v_m then v_f(7) := '1'; end if;
                if s_cyclic = '1' and s_vn = '1' then
                    v_f := v_f and "01011010";   -- left c, up, down, right c
                end if;
                s_e_flags  <= v_f;
                s_e_centre <= v_ctr;
                s_e_t      <= v_t;
                s_e_go     <= '1';
                s_e_y      <= lum(s_d(2));
                if lum(s_d(2)) > s_thr then
                    s_e_inj <= '1';
                else
                    s_e_inj <= '0';
                end if;
            end if;
        end if;
    end process p_engine;

    -- ========================================================================
    -- Engine stage 4a: neighbour count. 4b: rule, inject, noise, reseed.
    -- Stage 5: pack and write.
    -- ========================================================================
    p_count : process(clk)
        variable v_cnt : unsigned(3 downto 0);
        variable v_rnd : unsigned(8 downto 0);
        variable v_yc  : unsigned(14 downto 0);
    begin
        if rising_edge(clk) then
            v_cnt := (others => '0');
            for i in 0 to 7 loop
                if s_e_flags(i) = '1' then v_cnt := v_cnt + 1; end if;
            end loop;
            s_q_cnt    <= v_cnt;
            -- random decisions and the inject value, ready for stage 4b
            v_rnd := unsigned(s_lfsr(3 downto 0)) * s_c;
            s_q_rnd   <= v_rnd(7 downto 4);
            v_yc  := s_e_y * s_c;
            s_q_yc    <= v_yc(13 downto 10);
            if unsigned(s_lfsr) < s_noise_thr then s_q_noise <= '1'; else s_q_noise <= '0'; end if;
            if unsigned(s_lfsr) < s_fill then s_q_fill <= '1'; else s_q_fill <= '0'; end if;
            s_q_go     <= s_e_go;
            s_q_x      <= s_e_x;
            s_q_centre <= s_e_centre;
            s_q_t      <= s_e_t;
            s_q_inj    <= s_e_inj;
            s_q_y      <= s_e_y;
        end if;
    end process p_count;

    p_rule : process(clk)
        variable v_cnt : unsigned(3 downto 0);
        variable v_new : unsigned(3 downto 0);
    begin
        if rising_edge(clk) then
            s_n_go <= s_q_go;
            s_n_x  <= s_q_x;
            v_cnt  := s_q_cnt;

            if s_cyclic = '1' then
                if v_cnt >= s_ct then v_new := s_q_t; else v_new := s_q_centre; end if;
            elsif s_q_centre = 0 then
                if s_gb(to_integer(v_cnt)) = '1' then v_new := to_unsigned(1, 4); else v_new := (others => '0'); end if;
            elsif s_q_centre = 1 then
                if s_gs(to_integer(v_cnt)) = '1' then
                    v_new := to_unsigned(1, 4);
                elsif s_c > 2 then
                    v_new := to_unsigned(2, 4);
                else
                    v_new := (others => '0');
                end if;
            else
                v_new := s_q_t;   -- dying: centre + 1, wrapping to 0 at C
            end if;

            if s_q_inj = '1' then
                if s_cyclic = '1' then
                    v_new := s_q_yc;
                else
                    v_new := to_unsigned(1, 4);
                end if;
            end if;
            if s_q_noise = '1' then
                if s_cyclic = '1' then v_new := s_q_rnd; else v_new := to_unsigned(1, 4); end if;
            end if;
            if s_rs_now = '1' then
                if s_cyclic = '1' then
                    v_new := s_q_rnd;
                elsif s_q_fill = '1' then
                    v_new := to_unsigned(1, 4);
                else
                    v_new := (others => '0');
                end if;
            end if;
            s_n_val <= v_new;

            s_f_we <= '0';
            if s_n_go = '1' then
                case to_integer(s_n_x(1 downto 0)) is
                    when 0      => s_wbits(3 downto 0)  <= std_logic_vector(s_n_val);
                    when 1      => s_wbits(7 downto 4)  <= std_logic_vector(s_n_val);
                    when 2      => s_wbits(11 downto 8) <= std_logic_vector(s_n_val);
                    when others =>
                        if s_gen_now = '1' then
                            s_f_we <= '1';
                            s_f_wa <= s_l_rowbase + resize(s_n_x(7 downto 2), 13);
                            s_f_wd <= std_logic_vector(s_n_val) & s_wbits;
                        end if;
                end case;
            end if;
        end if;
    end process p_rule;

    -- ========================================================================
    -- Palette feed: per state, palette position u (0 = fresh / alive,
    -- 255 = oldest) and matte key, then HSV for the selected palette.
    -- Invert gives state i the entry of state (1 - i) mod C, or C - 1 - i in
    -- Cyclic mode.
    --   Spectrum: h + 300deg u, s .85, v 1 - .25u
    --   Ember   : h - 55deg u,  s .45 + .5u, v 1 - .78u
    --   Ice     : h + 40deg u,  s .25 + .6u, v 1 - .6u
    --   Mono    : h,            s .12,      v 1 - .85u
    -- ========================================================================
    p_pal_feed : process(clk)
        variable v_i  : unsigned(3 downto 0);
        variable v_u  : unsigned(7 downto 0);
        variable v_k  : unsigned(15 downto 0);
        variable v_p  : unsigned(17 downto 0);
        variable v_m2 : unsigned(13 downto 0);
    begin
        if rising_edge(clk) then
            -- stage A1: entry kind and reciprocal for entry s_hidx
            v_i := s_hidx;
            s_fa1_idx <= v_i;
            if s_cyclic = '1' then
                s_fa1_kind <= "11";
                s_fa1_r    <= C_RC(to_integer(s_c));
                if s_invert = '1' then s_fa1_mul <= s_c - 1 - v_i; else s_fa1_mul <= resize(v_i, 5); end if;
            elsif v_i(3 downto 1) = "000" and v_i(0) = s_invert then
                s_fa1_kind <= "00";
            elsif v_i(3 downto 1) = "000" then
                s_fa1_kind <= "01";
            else
                s_fa1_kind <= "10";
                s_fa1_r    <= C_RG(to_integer(s_c));
                if s_invert = '1' then s_fa1_mul <= s_c - v_i; else s_fa1_mul <= resize(v_i - 1, 5); end if;
            end if;

            -- stage A2: palette position u (clamped), cyclic key
            s_fa_idx  <= s_fa1_idx;
            s_fa_kind <= s_fa1_kind;
            v_m2 := s_fa1_mul * s_fa1_r;
            if s_fa1_kind(1) = '0' then
                v_u := (others => '0');
            elsif v_m2 > 255 then
                v_u := to_unsigned(255, 8);
            else
                v_u := v_m2(7 downto 0);
            end if;
            s_fa_u <= v_u;
            v_m2 := (s_fa1_mul + 1) * s_fa1_r;
            if v_m2 > 255 then s_fa_ck <= to_unsigned(255, 8); else s_fa_ck <= v_m2(7 downto 0); end if;
            if s_fa1_kind = "00" then s_fa_blk <= '1'; else s_fa_blk <= '0'; end if;

            -- stage A3 (alongside B): matte key
            case s_fa_kind is
                when "00"   => s_key(to_integer(s_fa_idx)) <= (others => '0');
                when "01"   => s_key(to_integer(s_fa_idx)) <= to_unsigned(255, 8);
                when "10"   =>
                    v_k := (to_unsigned(255, 8) - s_fa_u) * to_unsigned(179, 8);
                    s_key(to_integer(s_fa_idx)) <= v_k(15 downto 8);
                when others => s_key(to_integer(s_fa_idx)) <= s_fa_ck;
            end case;

            -- stage B: HSV for the palette
            -- B1: constant products of u (x/256)
            v_p := resize(s_fa_u * to_unsigned(853, 10), 18); s_b_853 <= v_p(17 downto 8);
            v_p := resize(s_fa_u * to_unsigned(156, 10), 18); s_b_156 <= v_p(15 downto 8);
            v_p := resize(s_fa_u * to_unsigned(199, 10), 18); s_b_199 <= v_p(15 downto 8);
            v_p := resize(s_fa_u * to_unsigned(114, 10), 18); s_b_114 <= v_p(15 downto 8);
            v_p := resize(s_fa_u * to_unsigned(153, 10), 18); s_b_153 <= v_p(15 downto 8);
            v_p := resize(s_fa_u * to_unsigned(217, 10), 18); s_b_217 <= v_p(15 downto 8);
            s_b_u   <= s_fa_u;
            s_b_blk <= s_fa_blk;

            -- B2: HSV for the selected palette
            case s_pal_sel is
                when "00" =>
                    s_hin <= s_hue + s_b_853;
                    s_sin <= to_unsigned(217, 8);
                    s_vin <= to_unsigned(255, 8) - shift_right(s_b_u, 2);
                when "01" =>
                    s_hin <= s_hue - resize(s_b_156, 10);
                    s_sin <= to_unsigned(115, 8) + shift_right(s_b_u, 1);
                    s_vin <= to_unsigned(255, 8) - s_b_199;
                when "10" =>
                    s_hin <= s_hue + resize(s_b_114, 10);
                    s_sin <= to_unsigned(64, 8) + s_b_153;
                    s_vin <= to_unsigned(255, 8) - s_b_153;
                when others =>
                    s_hin <= s_hue;
                    s_sin <= to_unsigned(31, 8);
                    s_vin <= to_unsigned(255, 8) - s_b_217;
            end case;
            if s_b_blk = '1' then
                s_vin <= (others => '0');
            end if;

            if s_hsv_vout = '1' then
                s_pal_y(to_integer(s_hsv_widx)) <= s_hsv_y;
                s_pal_u(to_integer(s_hsv_widx)) <= s_hsv_u;
                s_pal_v(to_integer(s_hsv_widx)) <= s_hsv_v;
            end if;
        end if;
    end process p_pal_feed;

    hsv_inst : entity work.ca_hsv_seq
        generic map (G_N => 16, G_RGB => C_RGB)
        port map (clk => clk, o_idx => s_hidx, i_h => s_hin, i_s => s_sin, i_v => s_vin,
                  o_valid => s_hsv_vout, o_widx => s_hsv_widx,
                  o_y => s_hsv_y, o_u => s_hsv_u, o_v => s_hsv_v);

    -- ========================================================================
    -- Pixelated video line: on a pass line the sample at each cell tick
    -- (stage 3, same pixel and key as the engine's inject) is registered,
    -- then written; s_lb_wd doubles as the hold for the pass line's display.
    -- ========================================================================
    p_lb : process(clk)
        variable v_key : std_logic;
    begin
        if rising_edge(clk) then
            s_lb_we <= '0';
            if s_tick3 = '1' and s_l_pass = '1' then
                if lum(s_d(2)) > s_thr then v_key := '1'; else v_key := '0'; end if;
                s_lb_we <= '1';
                s_lb_wa <= s_x3;
                s_lb_wd <= v_key & s_d(2).y & s_d(2).u & s_d(2).v;
            end if;
            if s_lb_we = '1' then
                s_lb(to_integer(s_lb_wa)) <= s_lb_wd;
            end if;
            s_lb_ra <= s1_x;
            s_lb_rd <= s_lb(to_integer(s_lb_ra));
        end if;
    end process p_lb;

    -- ========================================================================
    -- Display stages 4-7
    -- ========================================================================
    p_wet : process(clk)
        variable v_t : signed(19 downto 0);
    begin
        if rising_edge(clk) then
            -- 4: state of the cell under the beam (old generation)
            s_cell4 <= slice4(s_c_rd, s_l_bc);
            s_lbq   <= s_lb_rd;
            -- 5-6: pixelated video of the cell (live sample on the pass line)
            if s_l_pass = '1' then s_vid5 <= s_lb_wd; else s_vid5 <= s_lbq; end if;
            s_vid6 <= s_vid5;
            -- 5: palette colour and key
            s_cy5 <= s_pal_y(to_integer(s_cell4));
            s_cu5 <= s_pal_u(to_integer(s_cell4));
            s_cv5 <= s_pal_v(to_integer(s_cell4));
            s_k5  <= s_key(to_integer(s_cell4));
            -- 6: matte multiply (video at s_d(4) lines up with stage 5)
            s_py6 <= unsigned(s_d(4).y) * s_k5;
            if C_RGB then
                s_pu6 <= resize(signed('0' & (unsigned(s_d(4).u) * s_k5)), 20);
                s_pv6 <= resize(signed('0' & (unsigned(s_d(4).v) * s_k5)), 20);
            else
                -- Cb / Cr scale about mid-scale so a zero key gives black
                s_pu6 <= (signed(resize(unsigned(s_d(4).u), 11)) - 512) * signed('0' & s_k5);
                s_pv6 <= (signed(resize(unsigned(s_d(4).v), 11)) - 512) * signed('0' & s_k5);
            end if;
            s_cy6 <= s_cy5; s_cu6 <= s_cu5; s_cv6 <= s_cv5;
            -- 7: wet
            if s_matte = '1' then
                s_wet_y <= s_py6(17 downto 8);
                v_t := shift_right(s_pu6, 8) + signed(resize(C_CBLK, 20));
                s_wet_u <= unsigned(v_t(9 downto 0));
                v_t := shift_right(s_pv6, 8) + signed(resize(C_CBLK, 20));
                s_wet_v <= unsigned(v_t(9 downto 0));
            else
                s_wet_y <= s_cy6;
                s_wet_u <= s_cu6;
                s_wet_v <= s_cv6;
            end if;
            -- keyed cells show the pixelated video
            if s_vid6(30) = '1' then
                s_wet_y <= unsigned(s_vid6(29 downto 20));
                s_wet_u <= unsigned(s_vid6(19 downto 10));
                s_wet_v <= unsigned(s_vid6(9 downto 0));
            end if;
        end if;
    end process p_wet;


    p_out : process(clk)
    begin
        if rising_edge(clk) then
            s_out1 <= s_d(C_DRY_OUT_TAP);
            if s_bypass = '0' and s_d(C_DRY_OUT_TAP).avid = '1' then
                s_out1.y <= std_logic_vector(s_wet_y);
                s_out1.u <= std_logic_vector(s_wet_u);
                s_out1.v <= std_logic_vector(s_wet_v);
            end if;
        end if;
    end process p_out;

    data_out.y       <= s_out1.y;
    data_out.u       <= s_out1.u;
    data_out.v       <= s_out1.v;
    data_out.avid    <= s_d(C_PROCESSING_DELAY_CLKS - 1).avid;
    data_out.hsync_n <= s_d(C_PROCESSING_DELAY_CLKS - 1).hs;
    data_out.vsync_n <= s_d(C_PROCESSING_DELAY_CLKS - 1).vs;
    data_out.field_n <= s_d(C_PROCESSING_DELAY_CLKS - 1).fld;

end architecture generations;
