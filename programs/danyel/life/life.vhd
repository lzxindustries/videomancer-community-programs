-- Videomancer SDK - Open source FPGA-based video effects development kit
-- Copyright (C) 2026 Daniel Haugen
-- File: life.vhd - Life Program for Videomancer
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
--   Life
--
-- Author:
--   Daniel Haugen
--
-- Overview:
--   Life-like cellular automata (16 B/S rule presets) on a persistent
--   320 x 180 1-bit toroidal grid, at most one generation per frame.
--
--   Streaming in-place engine. Frame RAM holds the grid, 16 cells per word.
--   A column cache keeps the OLD values of rows r-1, r, r+1 in three
--   rotating banks plus a copy of old row 0 (bank 3, for the bottom wrap).
--   On the first scanline of cell row r the engine reads old row r+1 from
--   frame RAM into the cache, counts each cell's 8 neighbours from the
--   cache window, and writes new row r back to frame RAM in place. The
--   display always shows the cached old generation, so nothing tears.
--
--   Cells map onto any resolution with DDA counters (6 px at 1080,
--   4 px at 720, 2.25 px at SD). Interlaced modes run the generation in
--   every other field; the field between just displays it. Fields are
--   told apart here, not by data_in.field_n (the core holds it at '1'):
--   they alternate at each vsync end. With the SDK standalone sync one
--   field's vsync ends inside active video; that field waits for its
--   real first line and the other one runs the generation.
--
--   Mirror (S3) shows the left half of the grid flipped on the right half.
--   It only changes the display, which reads its own copy of the column
--   cache; the grid keeps running in full underneath.
--
-- Resources:
--   Frame RAM 3600 x 16 (15 BRAM), column cache 320 x 4 and
--   its display copy (1 BRAM each),
--   ca_hsv_seq, lfsr16
--
-- Pipeline (C_PROCESSING_DELAY_CLKS = 8), display path:
--   1  : input register, DDA cell counters
--   2  : cache read address
--   3  : cache data (engine window here)
--   4  : cell register, gap flags
--   5  : colour / matte -> wet
--   6  : bypass / blanking mux
--   7-8: IO align padding
--
-- Parameters:
--   Pot 1  (registers_in(0))    : Rule          (16 presets, P1 >> 6)
--   Pot 2  (registers_in(1))    : Speed         (< 16 frozen, else 1 gen per 16 - P2>>6 frames)
--   Pot 3  (registers_in(2))    : Video Inject  (0 = off; 1 in 8 cells with luma > 1023 - P3 is born)
--   Pot 4  (registers_in(3))    : Noise         (random births per generation)
--   Pot 5  (registers_in(4))    : Hue
--   Pot 6  (registers_in(5))    : Cell Gap
--   Tog 7  (registers_in(6)(0)) : Reseed        (Run / Hold)
--   Tog 8  (registers_in(6)(1)) : Invert
--   Tog 9  (registers_in(6)(2)) : Mirror        (Off / On: right half shows the left half flipped)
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

architecture life of program_top is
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
    constant C_DRY_OUT_TAP           : integer := 4;

    constant C_COLS  : integer := 320;
    constant C_ROWS  : integer := 180;
    constant C_WPR   : integer := 20;                 -- words per row
    constant C_WORDS : integer := C_WPR * C_ROWS;     -- 3600

    -- Rule presets: birth / survive masks indexed by neighbour count 0..8
    type t_mask_arr is array (0 to 15) of std_logic_vector(8 downto 0);
    --                                    876543210
    constant C_BIRTH : t_mask_arr := (
        "000001000",  -- Life            B3/S23
        "001001000",  -- HighLife        B36/S23
        "111001000",  -- Day & Night     B3678/S34678
        "000000100",  -- Seeds           B2/S
        "000001000",  -- Life w/o Death  B3/S012345678
        "000001000",  -- Maze            B3/S12345
        "000001000",  -- Mazectric       B3/S1234
        "000001000",  -- Coral           B3/S45678
        "001001000",  -- 2x2             B36/S125
        "101001000",  -- Morley          B368/S245
        "111010000",  -- Anneal          B4678/S35678
        "010101010",  -- Replicator      B1357/S1357
        "111101000",  -- Diamoeba        B35678/S5678
        "000000010",  -- Gnarl           B1/S1
        "000111000",  -- Long Life       B345/S5
        "010101000"); -- Amoeba          B357/S1358
    constant C_SURVIVE : t_mask_arr := (
        "000001100",  -- S23
        "000001100",  -- S23
        "111011000",  -- S34678
        "000000000",  -- S
        "111111111",  -- S012345678
        "000111110",  -- S12345
        "000011110",  -- S1234
        "111110000",  -- S45678
        "000100110",  -- S125
        "000110100",  -- S245
        "111101000",  -- S35678
        "010101010",  -- S1357
        "111100000",  -- S5678
        "000000010",  -- S1
        "000100000",  -- S5
        "100101010"); -- S1358

    -- ------------------------------------------------------------------------
    -- Controls
    -- ------------------------------------------------------------------------
    signal s_rule_i    : unsigned(3 downto 0) := (others => '0');
    signal s_bmask     : std_logic_vector(8 downto 0) := C_BIRTH(0);
    signal s_smask     : std_logic_vector(8 downto 0) := C_SURVIVE(0);
    signal s_speed     : unsigned(9 downto 0) := (others => '1');
    signal s_thr       : unsigned(9 downto 0) := (others => '1');
    signal s_noise_pot : unsigned(9 downto 0) := (others => '0');
    signal s_noise_thr : unsigned(15 downto 0) := (others => '0');
    signal s_hue       : unsigned(9 downto 0) := (others => '0');
    signal s_gap_pot   : unsigned(9 downto 0) := (others => '0');
    signal s_reseed    : std_logic := '0';
    signal s_invert    : std_logic := '0';
    signal s_mirror    : std_logic := '0';
    signal s_matte     : std_logic := '0';
    signal s_bypass    : std_logic := '0';
    signal s_fill      : unsigned(15 downto 0) := to_unsigned(19661, 16);  -- reseed density (fader)
    signal s_interlace : std_logic := '0';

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
    -- Resolution measurement and DDA
    -- ------------------------------------------------------------------------
    signal s_w        : unsigned(11 downto 0) := to_unsigned(1920, 12);
    signal s_h        : unsigned(11 downto 0) := to_unsigned(1080, 12);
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
    signal s1_x     : unsigned(8 downto 0) := (others => '0');
    signal s1_hacc  : unsigned(11 downto 0) := (others => '0');
    signal s1_pic   : unsigned(3 downto 0) := (others => '0');
    signal s_cell_w : unsigned(3 downto 0) := to_unsigned(6, 4);

    -- vertical
    signal s_vs_prev   : std_logic := '1';
    signal s_vacc      : unsigned(11 downto 0) := (others => '0');
    signal s_r         : unsigned(7 downto 0) := (others => '0');
    signal s_lic       : unsigned(3 downto 0) := (others => '0');
    signal s_pass      : std_logic := '1';           -- next/current line is a row's first line
    signal s_rowbase   : unsigned(11 downto 0) := (others => '0');  -- r * WPR
    signal s_nextbase  : unsigned(11 downto 0) := to_unsigned(C_WPR, 12);
    signal s_bp, s_bc, s_bn : unsigned(1 downto 0) := "00";          -- cache banks prev/cur/next

    -- latched per line
    signal s_l_pass    : std_logic := '0';
    signal s_l_last    : std_logic := '0';
    signal s_l_rowbase : unsigned(11 downto 0) := (others => '0');
    signal s_l_bp, s_l_bc, s_l_bn : unsigned(1 downto 0) := "00";
    signal s_l_gapy    : std_logic := '0';

    -- frame
    signal s_first     : std_logic := '1';
    signal s_fc        : unsigned(3 downto 0) := (others => '0');
    signal s_gen_now   : std_logic := '0';
    signal s_rs_now    : std_logic := '0';
    signal s_gap       : unsigned(3 downto 0) := (others => '0');

    -- ------------------------------------------------------------------------
    -- Frame RAM (simple dual port)
    -- ------------------------------------------------------------------------
    -- 4096 deep (3600 used): prefetches may run one word past the last row
    type t_fram is array (0 to 4095) of std_logic_vector(15 downto 0);
    signal s_fram   : t_fram := (others => (others => '0'));
    signal s_f_ra   : unsigned(11 downto 0) := (others => '0');
    signal s_f_rd   : std_logic_vector(15 downto 0) := (others => '0');
    signal s_f_we   : std_logic := '0';
    signal s_f_wa   : unsigned(11 downto 0) := (others => '0');
    signal s_f_wd   : std_logic_vector(15 downto 0) := (others => '0');

    -- ------------------------------------------------------------------------
    -- Column cache: bit b = bank b
    -- ------------------------------------------------------------------------
    type t_cache is array (0 to 511) of std_logic_vector(3 downto 0);
    signal s_cache  : t_cache := (others => (others => '0'));
    signal s_c_ra   : unsigned(8 downto 0) := (others => '0');
    signal s_c_rd   : std_logic_vector(3 downto 0) := (others => '0');
    -- same contents, read by the display only (mirrored address)
    signal s_dcache : t_cache := (others => (others => '0'));
    signal s_dc_ra  : unsigned(8 downto 0) := (others => '0');
    signal s_dc_rd  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_c_we   : std_logic;
    signal s_c_wa   : unsigned(8 downto 0);
    signal s_c_wd   : std_logic_vector(3 downto 0);
    signal s_pc_we  : std_logic := '0';                                -- preload
    signal s_pc_wa  : unsigned(8 downto 0) := (others => '0');
    signal s_pc_wd  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_ec_we  : std_logic := '0';                                -- engine RMW
    signal s_ec_wa  : unsigned(8 downto 0) := (others => '0');
    signal s_ec_wd  : std_logic_vector(3 downto 0) := (others => '0');

    -- ------------------------------------------------------------------------
    -- Hblank / vblank sequencer
    -- ------------------------------------------------------------------------
    signal s_hseq      : unsigned(3 downto 0) := (others => '1');
    signal s_wrap_p, s_wrap_c, s_wrap_n : std_logic := '0';
    signal s_word_cur  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_word_nxt  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_fetch_s1, s_fetch_s2 : std_logic_vector(1 downto 0) := "00";

    signal s_pre_run   : std_logic := '0';
    signal s_pre_w     : unsigned(4 downto 0) := (others => '0');
    signal s_pre_ph    : unsigned(5 downto 0) := (others => '0');
    signal s_pre_last  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_pre_first : std_logic_vector(15 downto 0) := (others => '0');

    -- ------------------------------------------------------------------------
    -- Engine (stage 3+)
    -- ------------------------------------------------------------------------
    signal s_tick2, s_tick3 : std_logic := '0';
    signal s_x2, s_x3       : unsigned(8 downto 0) := (others => '0');
    signal s_avid3p         : std_logic := '0';
    signal s_colL, s_colM, s_col0 : std_logic_vector(2 downto 0) := "000";  -- (n,c,p)
    signal s_e_go     : std_logic := '0';
    signal s_e_x      : unsigned(8 downto 0) := (others => '0');
    signal s_e_cnt    : unsigned(3 downto 0) := (others => '0');
    signal s_e_alive  : std_logic := '0';
    signal s_e_inj    : std_logic := '0';
    signal s_n_go     : std_logic := '0';
    signal s_n_x      : unsigned(8 downto 0) := (others => '0');
    signal s_n_val    : std_logic := '0';
    signal s_wbits    : std_logic_vector(15 downto 0) := (others => '0');

    signal s_lfsr : std_logic_vector(15 downto 0);

    -- ------------------------------------------------------------------------
    -- Colour / display
    -- ------------------------------------------------------------------------
    signal s_on_y, s_on_u, s_on_v : unsigned(9 downto 0) := (others => '0');
    signal s_hsv_vout : std_logic;
    signal s_hsv_tout : unsigned(3 downto 0);
    signal s_hsv_y, s_hsv_u, s_hsv_v : unsigned(9 downto 0);

    signal s_gapx2, s_gapx3 : std_logic := '0';
    signal s1_gapx : std_logic := '0';
    signal s_cell4 : std_logic := '0';
    signal s_wet_y, s_wet_u, s_wet_v : unsigned(9 downto 0) := (others => '0');
    signal s_out1, s_out2, s_out3 : t_px := C_PX0;

begin

    -- ========================================================================
    -- Controls
    -- ========================================================================
    p_ctrl : process(clk)
        variable v_id : std_logic_vector(3 downto 0);
        variable v_sq : unsigned(19 downto 0);
    begin
        if rising_edge(clk) then
            s_rule_i    <= unsigned(registers_in(0)(9 downto 6));
            s_bmask     <= C_BIRTH(to_integer(s_rule_i));
            s_smask     <= C_SURVIVE(to_integer(s_rule_i));
            s_speed     <= unsigned(registers_in(1));
            -- inject threshold: P3 0 = none (luma never > 1023), 100 % = all
            s_thr       <= not unsigned(registers_in(2));
            s_noise_pot <= unsigned(registers_in(3));
            v_sq        := s_noise_pot * s_noise_pot;
            if s_noise_pot < 8 then
                s_noise_thr <= (others => '0');
            else
                s_noise_thr <= resize(v_sq(19 downto 11), 16);
            end if;
            s_hue       <= unsigned(registers_in(4));
            s_gap_pot   <= unsigned(registers_in(5));
            s_reseed    <= registers_in(6)(0);
            s_invert    <= registers_in(6)(1);
            s_mirror    <= registers_in(6)(2);
            s_matte     <= registers_in(6)(3);
            s_bypass    <= registers_in(6)(4);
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
    -- Stage 1: horizontal DDA (aligned with s_d(0))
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
                    s1_pic  <= (others => '0');
                    s1_tick <= '1';
                elsif s1_hacc >= s_w_m_cols then
                    s1_hacc <= s1_hacc - s_w_m_cols;
                    s1_x    <= s1_x + 1;
                    s1_tick <= '1';
                    s1_pic  <= (others => '0');
                    s_cell_w <= s1_pic + 1;
                else
                    s1_hacc <= s1_hacc + C_COLS;
                    s1_pic  <= s1_pic + 1;
                end if;
            end if;
            -- gap: first `gap` pixels of the cell, but never the cell's last pixel
            -- (s1_hacc >= s_w_m_cols: the next pixel starts a new cell), so a
            -- narrow cell in SD still shows. Needs no cell width: gap 0 is no gap.
            if s1_pic < s_gap and s1_hacc < s_w_m_cols then s1_gapx <= '1'; else s1_gapx <= '0'; end if;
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
        variable v_gp     : unsigned(13 downto 0);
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

            -- width: active pixels in the last line
            if data_in.avid = '1' then
                s_pix_cnt <= s_pix_cnt + 1;
            elsif s1_avid = '1' then
                s_w        <= s_pix_cnt;
                s_w_m_cols <= s_pix_cnt - C_COLS;
                s_pix_cnt  <= (others => '0');
            end if;

            if s_vs_prev = '0' and data_in.vsync_n = '1' then
                -- field start
                -- interlaced: scale to the shorter field, so every field
                -- reaches every cell row
                v_lc := s_line_cnt;
                if s_interlace = '1' then v_lc := s_lc_min; end if;
                if v_lc > C_ROWS then
                    s_h        <= v_lc;
                    s_h_m_rows <= v_lc - C_ROWS;
                end if;
                s_lc_prev <= s_line_cnt;
                s_line_cnt <= (others => '0');
                s_vacc     <= (others => '0');
                s_r        <= (others => '0');
                s_lic      <= (others => '0');
                s_pass     <= '1';
                s_rowbase  <= (others => '0');
                s_nextbase <= to_unsigned(C_WPR, 12);
                s_bp <= "00"; s_bc <= "01"; s_bn <= "10";

                -- generation schedule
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
                if v_step = '1' then
                    if v_period /= 0 then
                        if s_fc + 1 >= v_period then
                            s_fc  <= (others => '0');
                            v_gen := '1';
                        else
                            s_fc <= s_fc + 1;
                        end if;
                    end if;
                    if s_reseed = '1' or s_first = '1' then
                        v_gen := '1';
                        s_rs_now <= '1';
                        s_first  <= '0';
                    else
                        s_rs_now <= '0';
                    end if;
                else
                    s_rs_now <= '0';
                end if;
                s_gen_now <= v_gen;
                v_gp      := s_gap_pot * s_cell_w;
                s_gap     <= v_gp(13 downto 10);
            end if;

            -- line end: advance the vertical DDA
            if s1_avid = '1' and data_in.avid = '0' and s_hold = '0' then
                s_line_cnt <= s_line_cnt + 1;
                if s_vacc >= s_h_m_rows then
                    s_vacc <= s_vacc - s_h_m_rows;
                    s_lic  <= (others => '0');
                    if s_r < C_ROWS - 1 then
                        s_r        <= s_r + 1;
                        s_pass     <= '1';
                        s_rowbase  <= s_nextbase;
                        s_nextbase <= s_nextbase + C_WPR;
                        s_bp <= s_bc; s_bc <= s_bn; s_bn <= s_bp;
                    else
                        s_pass <= '0';
                    end if;
                else
                    s_vacc <= s_vacc + C_ROWS;
                    s_lic  <= s_lic + 1;
                    s_pass <= '0';
                end if;
            end if;

            -- line start: latch this line's state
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
                if s_r = C_ROWS - 1 then s_l_last <= '1'; else s_l_last <= '0'; end if;
                -- gap: first `gap` lines of the row, never the row's last line
                if s_lic < s_gap and s_vacc < s_h_m_rows then s_l_gapy <= '1'; else s_l_gapy <= '0'; end if;
            end if;
        end if;
    end process p_vert;

    -- ========================================================================
    -- LFSR
    -- ========================================================================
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

    -- one write port: preload (vblank) and engine RMW (active) never overlap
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

    -- Display copy. Bank cur is complete before its row's first line and is
    -- not written while the row is on screen, so any column can be read.
    p_dcache : process(clk)
    begin
        if rising_edge(clk) then
            if s_c_we = '1' then
                s_dcache(to_integer(s_c_wa)) <= s_c_wd;
            end if;
            s_dc_rd <= s_dcache(to_integer(s_dc_ra));
            if s_mirror = '1' and s1_x >= C_COLS / 2 then
                s_dc_ra <= to_unsigned(C_COLS - 1, 9) - s1_x;
            else
                s_dc_ra <= s1_x;
            end if;
        end if;
    end process p_dcache;

    -- ========================================================================
    -- Sequencer: cache read address, frame RAM reads (hblank prefetch,
    -- word streaming), and the vertical-blank cache preload.
    --   Hblank (after line end, for the next line if it is a pass line):
    --     seq 0: cache[COLS-1], fram[next row word WPR-1]
    --     seq 2: latch wrap column; fram[next row word 0]
    --     seq 4: latch word 0;     fram[next row word 1]
    --     seq 6: latch word 1
    --   Active: at each 16-cell boundary (stage 3) move the next word up and
    --   fetch the one after.
    --   Vblank preload: for each word w read old row 0 and old row 179,
    --   then write 16 cache entries {row0, 0, row0, row179}.
    -- ========================================================================
    p_seq : process(clk)
        variable v_nb : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            s_pc_we <= '0';
            s_fetch_s1 <= "00";

            -- default cache read address follows the beam
            s_c_ra   <= s1_x;
            s_tick2  <= s1_tick;
            s_x2     <= s1_x;
            s_gapx2  <= s1_gapx;
            s_tick3  <= s_tick2;
            s_x3     <= s_x2;
            s_gapx3  <= s_gapx2;
            s_avid3p <= s_d(2).avid;

            -- ---- vertical-blank preload ----------------------------------
            if s_vs_prev = '0' and data_in.vsync_n = '1' then
                s_pre_run <= '1';
                s_pre_w   <= (others => '0');
                s_pre_ph  <= (others => '0');
            elsif s_pre_run = '1' then
                s_pre_ph <= s_pre_ph + 1;
                case to_integer(s_pre_ph) is
                    when 0 => s_f_ra <= resize(s_pre_w, 12);                                -- row 0
                    when 1 => s_f_ra <= to_unsigned(C_WPR * (C_ROWS - 1), 12) + s_pre_w;     -- row 179
                    when 2 => s_pre_first <= s_f_rd;
                    when 3 => s_pre_last  <= s_f_rd;
                    when others =>
                        if s_pre_ph <= 19 then
                            -- ph 4..19 -> bit 0..15
                            s_pc_we <= '1';
                            s_pc_wa <= resize(s_pre_w & "0000", 9) + resize(s_pre_ph - 4, 9);
                            s_pc_wd <= s_pre_first(to_integer(s_pre_ph(3 downto 0) - 4)) & '0'
                                      & s_pre_first(to_integer(s_pre_ph(3 downto 0) - 4))
                                      & s_pre_last(to_integer(s_pre_ph(3 downto 0) - 4));
                        else
                            s_pre_ph <= (others => '0');
                            if s_pre_w = C_WPR - 1 then
                                s_pre_run <= '0';
                                s_hseq    <= (others => '0');  -- prefetch for line 0 of row 0
                            else
                                s_pre_w <= s_pre_w + 1;
                            end if;
                        end if;
                end case;
            end if;

            -- ---- hblank prefetch ------------------------------------------
            if s1_avid = '1' and data_in.avid = '0' then
                s_hseq <= (others => '0');
            elsif s_hseq /= 15 and s_pre_run = '0' then
                s_hseq <= s_hseq + 1;
                if s_r = C_ROWS - 1 then v_nb := (others => '0'); else v_nb := s_nextbase; end if;
                case to_integer(s_hseq) is
                    when 1 =>
                        s_c_ra <= to_unsigned(C_COLS - 1, 9);
                        s_f_ra <= v_nb + (C_WPR - 1);
                    when 3 =>
                        s_c_ra <= to_unsigned(C_COLS - 1, 9);
                        s_wrap_p <= s_c_rd(to_integer(s_bp));
                        s_wrap_c <= s_c_rd(to_integer(s_bc));
                        if s_r = C_ROWS - 1 then
                            s_wrap_n <= s_c_rd(3);
                        else
                            s_wrap_n <= s_f_rd(15);
                        end if;
                        s_f_ra <= v_nb;
                    when 5 =>
                        s_word_cur <= s_f_rd;
                        s_f_ra <= v_nb + 1;
                    when 7 =>
                        s_word_nxt <= s_f_rd;
                    when others => null;
                end case;
                if s_hseq < 4 then
                    s_c_ra <= to_unsigned(C_COLS - 1, 9);
                end if;
            end if;

            -- ---- active: word streaming at 16-cell boundaries (stage 3) ---
            if s_tick3 = '1' and s_l_pass = '1' and s_x3(3 downto 0) = "0000" and s_x3 /= 0 then
                s_word_cur <= s_word_nxt;
                s_f_ra <= s_l_rowbase + C_WPR + resize(s_x3(8 downto 4), 12) + 1;
                s_fetch_s1 <= "01";
            end if;
            s_fetch_s2 <= s_fetch_s1;
            if s_fetch_s2 = "01" then
                s_word_nxt <= s_f_rd;
            end if;
        end if;
    end process p_seq;

    -- ========================================================================
    -- Engine stage 3: build the column (n, c, p) for cell x3, keep a
    -- 3-column window, count neighbours of the middle column.
    -- Cache RMW: store old row r+1 into bank `next`.
    -- ========================================================================
    p_engine : process(clk)
        variable v_col : std_logic_vector(2 downto 0);
        variable v_n   : std_logic;
        variable v_go  : boolean;
        variable v_wd  : std_logic_vector(3 downto 0);
        variable v_sum : unsigned(3 downto 0);
    begin
        if rising_edge(clk) then
            s_e_go <= '0';
            s_ec_we <= '0';
            v_go := false;
            v_col := "000";

            if s_tick3 = '1' and s_l_pass = '1' then
                if s_l_last = '1' then
                    v_n := s_c_rd(3);
                elsif s_x3(3 downto 0) = "0000" and s_x3 /= 0 then
                    v_n := s_word_nxt(0);          -- word moves up this clock
                else
                    v_n := s_word_cur(to_integer(s_x3(3 downto 0)));
                end if;
                v_col := v_n & s_c_rd(to_integer(s_l_bc)) & s_c_rd(to_integer(s_l_bp));
                -- cache RMW: old row r+1 into bank next (bank 3 keeps row 0)
                v_wd := s_c_rd;
                v_wd(to_integer(s_l_bn)) := v_n;
                s_ec_we <= '1';
                s_ec_wa <= s_x3;
                s_ec_wd <= v_wd;
                if s_x3 = 0 then
                    s_colL <= s_wrap_n & s_wrap_c & s_wrap_p;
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
                s_e_x <= to_unsigned(C_COLS - 1, 9);
            end if;

            if v_go then
                v_sum := resize(unsigned(s_colL(0 downto 0)), 4) + unsigned(s_colL(1 downto 1))
                       + unsigned(s_colL(2 downto 2)) + unsigned(s_colM(0 downto 0))
                       + unsigned(s_colM(2 downto 2)) + unsigned(v_col(0 downto 0))
                       + unsigned(v_col(1 downto 1)) + unsigned(v_col(2 downto 2));
                s_e_cnt   <= v_sum;
                s_e_alive <= s_colM(1);
                s_e_go    <= '1';
                if lum(s_d(2)) > s_thr then
                    s_e_inj <= '1';
                else
                    s_e_inj <= '0';
                end if;
            end if;
        end if;
    end process p_engine;

    -- ========================================================================
    -- Engine stage 4: apply the rule, inject, noise, reseed.
    -- Stage 5: pack 16 cells, write the word to row r.
    -- ========================================================================
    p_rule : process(clk)
        variable v_new : std_logic;
    begin
        if rising_edge(clk) then
            s_n_go <= s_e_go;
            s_n_x  <= s_e_x;
            if s_e_alive = '1' then
                v_new := s_smask(to_integer(s_e_cnt));
            else
                v_new := s_bmask(to_integer(s_e_cnt));
            end if;
            if s_e_inj = '1' and s_lfsr(2 downto 0) = "000" then
                v_new := '1';
            end if;
            if unsigned(s_lfsr) < s_noise_thr then
                v_new := '1';
            end if;
            if s_rs_now = '1' then
                if unsigned(s_lfsr) < s_fill then v_new := '1'; else v_new := '0'; end if;
            end if;
            s_n_val <= v_new;

            s_f_we <= '0';
            if s_n_go = '1' then
                s_wbits(to_integer(s_n_x(3 downto 0))) <= s_n_val;
                if s_n_x(3 downto 0) = "1111" and s_gen_now = '1' then
                    s_f_we <= '1';
                    s_f_wa <= s_l_rowbase + resize(s_n_x(8 downto 4), 12);
                    s_f_wd <= s_n_val & s_wbits(14 downto 0);
                end if;
            end if;
        end if;
    end process p_rule;

    -- ========================================================================
    -- Colour: alive hue rebuilt every line end
    -- ========================================================================
    p_pal : process(clk)
    begin
        if rising_edge(clk) then
            if s_hsv_vout = '1' then
                s_on_y <= s_hsv_y; s_on_u <= s_hsv_u; s_on_v <= s_hsv_v;
            end if;
        end if;
    end process p_pal;

    hsv_inst : entity work.ca_hsv_seq
        generic map (G_N => 1, G_RGB => C_RGB)
        port map (clk => clk, o_idx => open, i_h => s_hue,
                  i_s => to_unsigned(204, 8), i_v => to_unsigned(255, 8),
                  o_valid => s_hsv_vout, o_widx => s_hsv_tout,
                  o_y => s_hsv_y, o_u => s_hsv_u, o_v => s_hsv_v);

    -- ========================================================================
    -- Stages 4-5: display (old generation from bank cur)
    -- ========================================================================
    p_wet : process(clk)
        variable v_on : std_logic;
    begin
        if rising_edge(clk) then
            s_cell4 <= s_dc_rd(to_integer(s_l_bc));
            v_on := s_cell4 xor s_invert;
            if s_gapx3 = '1' or s_l_gapy = '1' or v_on = '0' then
                s_wet_y <= (others => '0');
                s_wet_u <= C_CBLK;
                s_wet_v <= C_CBLK;
            elsif s_matte = '1' then
                s_wet_y <= unsigned(s_d(3).y);
                s_wet_u <= unsigned(s_d(3).u);
                s_wet_v <= unsigned(s_d(3).v);
            else
                s_wet_y <= s_on_y;
                s_wet_u <= s_on_u;
                s_wet_v <= s_on_v;
            end if;
        end if;
    end process p_wet;

    -- ========================================================================
    -- Mix, bypass, padding
    -- ========================================================================

    p_out : process(clk)
    begin
        if rising_edge(clk) then
            s_out1 <= s_d(C_DRY_OUT_TAP);
            if s_bypass = '0' and s_d(C_DRY_OUT_TAP).avid = '1' then
                s_out1.y <= std_logic_vector(s_wet_y);
                s_out1.u <= std_logic_vector(s_wet_u);
                s_out1.v <= std_logic_vector(s_wet_v);
            end if;
            s_out2 <= s_out1;
            s_out3 <= s_out2;
        end if;
    end process p_out;

    data_out.y       <= s_out3.y;
    data_out.u       <= s_out3.u;
    data_out.v       <= s_out3.v;
    data_out.avid    <= s_d(C_PROCESSING_DELAY_CLKS - 1).avid;
    data_out.hsync_n <= s_d(C_PROCESSING_DELAY_CLKS - 1).hs;
    data_out.vsync_n <= s_d(C_PROCESSING_DELAY_CLKS - 1).vs;
    data_out.field_n <= s_d(C_PROCESSING_DELAY_CLKS - 1).fld;

end architecture life;
