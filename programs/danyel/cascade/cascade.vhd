-- Videomancer SDK - Open source FPGA-based video effects development kit
-- Copyright (C) 2026 Daniel Haugen
-- File: cascade.vhd - Cascade Program for Videomancer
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
--   Cascade
--
-- Author:
--   Daniel Haugen
--
-- Overview:
--   Elementary (programs/danyel/elementary) with a hold buffer behind a
--   luma key. See cascade_pseudocode.txt for the design and
--   cascade_model.py for an integer model of this file.
--
--   The picture is elementary's: a Wolfram elementary cellular automaton
--   (rules 0-255) as a waterfall of square cells, recomputed every frame,
--   coloured by the 3-cell neighbourhood each cell was born from, with
--   elementary's Scroll, Seed, Reseed, Video Inject and interlaced field
--   handling. That part of this file is elementary.vhd.
--
--   Hold buffer: 26624 cells of 4 bits (26 block RAMs; 25 on the SD HDMI,
--   SD Dual and SD Standalone cores, see C_TRIM), one per automaton
--   cell when the grid fits, otherwise one per k x k automaton cells (k
--   from a table, by video mode and cell size). On the first line of each
--   buffer row every buffer cell is decided at its first pixel:
--     key open   : the live automaton cell there is written into the buffer
--     key closed : the buffer keeps its cell; with a chance set by Fade it
--                  takes one fade step, or, once it is black, takes the
--                  live cell again (not with Fade at the top: black stays)
--   The key of every buffer cell of the row is kept in 256 flip-flops for
--   the row's other lines. Every pixel then shows its live automaton cell
--   where the key is open and the held buffer cell where it is closed.
--
--   Cell code: 1ppp = live cell born from neighbourhood ppp (elementary's
--   colour). A fade step is a shift right: 01pp, 001p, 0001, 0000 (black),
--   each dimmer, less saturated and with neighbouring hues merged.
--
--   Key: a buffer cell is held (key closed) where luma + Key Level >= 1024,
--   luma of the input video or of the automaton's own picture (dead cells
--   are luma 0); Invert holds everywhere else instead. Key Level at the
--   bottom holds nothing: the picture is then plain elementary. Raising it
--   holds the brightest parts first.
--
--   Block Size sets how many automaton cells (1..16 each way) one buffer
--   cell covers, never fewer than the table's k: held areas are a mosaic
--   of bigger cells, each showing the automaton cell at its top left.
--
--   Field timing is elementary's: derived here from vsync and avid, not
--   from data_in.field_n (the core feeds a constant '1').
--
-- Differences from elementary.vhd in the automaton part:
--   - the random seed comes from an LFSR that only steps while seeding
--   - in interlaced modes the seed is drawn in the first field only
--   - the last cell of a row is never injected
--   - after power-up the seed is redrawn until a line has been measured
--   - Hue and Inject Level are fixed (elementary's defaults); no Rain,
--     Matte or Mix
--
-- Resources:
--   Hold RAM 26 x 1024 x 4 (26 blocks), row RAM 4096 x 4 (4 blocks),
--   snapshot RAM 2048 x 1 (1 block)
--   SD HDMI / SD Dual / SD Standalone (C_TRIM): hold RAM 25 blocks, row RAM
--   2048 x 4 (2 blocks). Only PAL / 576p at Cell Size 1, 2 or 4 with Block
--   Size at minimum has more buffer cells than that: its bottom 8 picture
--   lines (4 per field in PAL) always show the live pattern.
--
-- Pipeline (C_PROCESSING_DELAY_CLKS = 8):
--   1  : input register, cell and buffer-cell counters
--   2  : row RAM / hold RAM read address
--   3  : RAM data (automaton compute window runs here)
--   4  : cell, held cell, key flag and video key registers
--   5  : key decision, hold RAM write, layer select
--   6  : colour table
--   7  : bypass / blanking mux
--   8  : IO align padding
--
-- Parameters:
--   Pot 1  (registers_in(0))    : Rule          (P1 >> 2)
--   Pot 2  (registers_in(1))    : Cell Size     (1 + P2 >> 6 px)
--   Pot 3  (registers_in(2))    : Scroll        (P3 >> 5 quarter rows / frame)
--   Pot 4  (registers_in(3))    : Seed          (< 16 single cell, else density)
--   Pot 5  (registers_in(4))    : Fade          (chance of a fade step = P5^2 / 2^20)
--   Pot 6  (registers_in(5))    : Block Size    (1 + P6 >> 6 cells per held cell)
--   Tog 7  (registers_in(6)(0)) : Reseed        (Run / Hold)
--   Tog 8  (registers_in(6)(1)) : Key Source    (Video / Pattern)
--   Tog 9  (registers_in(6)(2)) : Video Inject
--   Tog 10 (registers_in(6)(3)) : Key           (Normal: bright held / Invert: dark held)
--   Tog 11 (registers_in(6)(4)) : Bypass
--   Fader  (registers_in(7))    : Key Level     (held where luma + P >= 1024)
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

architecture cascade of program_top is

    constant C_PROCESSING_DELAY_CLKS : integer := 8;
    constant C_DRY_OUT_TAP           : integer := 5;   -- dry aligned with the colour table output
    -- field timing: clocks from vsync end to the first line of a field.
    -- Two fields differ by half a line (>= 429 clocks); C_FLD_THR is the
    -- smallest difference that counts.
    constant C_FLD_THR               : integer := 128;
    -- The SD HDMI, SD Dual and SD Standalone cores use 3 or 4 block RAMs
    -- themselves (HD and SD Analog: 1). There the program gives up three:
    -- the hold buffer has 25 blocks and a row RAM bank has 1024 cells (an SD
    -- line has at most 720). Buffer cells past the end are never held.
    constant C_TRIM                  : boolean := C_ENABLE_SD and not C_ENABLE_ANALOG;
    function sel(c : boolean; a, b : integer) return integer is
    begin
        if c then return a; else return b; end if;
    end function;
    constant C_CHUNKS                : integer := sel(C_TRIM, 25, 26);  -- hold RAM blocks of 1024 cells
    constant C_ROW_AW                : integer := sel(C_TRIM, 10, 11);  -- row RAM bank address bits
    constant C_INJECT_THR            : integer := 700; -- elementary's default Inject Level

    -- Cell colours (Y, Cb, Cr), from cascade_model.py tables: ca_hsv2yuv at
    -- elementary's default Hue for 8..15, dimmer steps below.
    type t_yuv is record
        y, u, v : unsigned(9 downto 0);
    end record;
    type t_colour is array (0 to 15) of t_yuv;
    constant C_COLOUR : t_colour := (
         0 => (to_unsigned(0, 10), to_unsigned(512, 10), to_unsigned(512, 10)),
         1 => (to_unsigned(189, 10), to_unsigned(511, 10), to_unsigned(514, 10)),
         2 => (to_unsigned(219, 10), to_unsigned(587, 10), to_unsigned(563, 10)),
         3 => (to_unsigned(288, 10), to_unsigned(436, 10), to_unsigned(460, 10)),
         4 => (to_unsigned(234, 10), to_unsigned(718, 10), to_unsigned(466, 10)),
         5 => (to_unsigned(327, 10), to_unsigned(558, 10), to_unsigned(706, 10)),
         6 => (to_unsigned(537, 10), to_unsigned(305, 10), to_unsigned(557, 10)),
         7 => (to_unsigned(444, 10), to_unsigned(465, 10), to_unsigned(317, 10)),
         8 => (to_unsigned(508, 10), to_unsigned(799, 10), to_unsigned(302, 10)),
         9 => (to_unsigned(386, 10), to_unsigned(869, 10), to_unsigned(578, 10)),
        10 => (to_unsigned(542, 10), to_unsigned(748, 10), to_unsigned(852, 10)),
        11 => (to_unsigned(474, 10), to_unsigned(448, 10), to_unsigned(902, 10)),
        12 => (to_unsigned(729, 10), to_unsigned(222, 10), to_unsigned(720, 10)),
        13 => (to_unsigned(850, 10), to_unsigned(153, 10), to_unsigned(447, 10)),
        14 => (to_unsigned(694, 10), to_unsigned(277, 10), to_unsigned(170, 10)),
        15 => (to_unsigned(762, 10), to_unsigned(577, 10), to_unsigned(121, 10))
    );

    -- Automaton cells per buffer cell (each way), by picture class and
    -- cell size - 1. Classes: NTSC / 480p, PAL / 576p, 720p, 1080.
    -- From cascade_model.py tables: the smallest k for which the grid fits.
    type t_ktab is array (0 to 63) of integer range 1 to 15;
    constant C_K : t_ktab := (
        4, 2, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
        4, 2, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
        6, 3, 2, 2, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
        9, 5, 3, 3, 2, 2, 2, 2, 1, 1, 1, 1, 1, 1, 1, 1
    );

    -- ------------------------------------------------------------------------
    -- Controls
    -- ------------------------------------------------------------------------
    signal s_rule      : std_logic_vector(7 downto 0) := x"1E";
    signal s_size      : unsigned(4 downto 0) := to_unsigned(4, 5);
    signal s_speed     : unsigned(4 downto 0) := (others => '0');
    signal s_seed_pot  : unsigned(9 downto 0) := (others => '0');
    signal s_kuser     : unsigned(4 downto 0) := to_unsigned(1, 5);
    signal s_reseed    : std_logic := '0';
    signal s_inject    : std_logic := '0';
    signal s_bypass    : std_logic := '0';
    signal s_interlace : std_logic := '0';
    signal s_class     : unsigned(1 downto 0) := (others => '0');
    signal s_fade      : unsigned(9 downto 0) := (others => '0');
    signal s_fade_sq   : unsigned(19 downto 0) := (others => '0');
    signal s_fade_t    : unsigned(15 downto 0) := (others => '0');
    signal s_fade_all  : std_logic := '0';
    signal s_level     : unsigned(9 downto 0) := (others => '0');
    signal s_keysrc    : std_logic := '0';
    signal s_keyinv    : std_logic := '0';
    signal s_pat_hold  : std_logic_vector(7 downto 0) := (others => '0');

    -- ------------------------------------------------------------------------
    -- Delay line: video + sync
    -- ------------------------------------------------------------------------
    type t_px is record
        y, u, v : std_logic_vector(9 downto 0);
        avid, hs, vs, fld : std_logic;
    end record;
    constant C_PX0 : t_px := ((others => '0'), (others => '0'), (others => '0'), '0', '1', '1', '1');
    type t_px_arr is array (0 to C_PROCESSING_DELAY_CLKS - 1) of t_px;
    signal s_d : t_px_arr := (others => C_PX0);

    -- ------------------------------------------------------------------------
    -- Horizontal (stage 1)
    -- ------------------------------------------------------------------------
    signal s1_avid  : std_logic := '0';
    signal s1_c     : unsigned(10 downto 0) := (others => '0');
    signal s1_pic   : unsigned(4 downto 0) := (others => '0');
    signal s1_tick  : std_logic := '0';
    signal s_tick2  : std_logic := '0';
    signal s_tick3  : std_logic := '0';
    signal s_c2     : unsigned(10 downto 0) := (others => '0');
    signal s_c3     : unsigned(10 downto 0) := (others => '0');
    signal s_avid3p : std_logic := '0';
    -- buffer cell under the beam
    signal s1_ck    : unsigned(4 downto 0) := (others => '0');   -- automaton cell in buffer cell
    signal s1_bc    : unsigned(7 downto 0) := (others => '0');   -- buffer cell in row
    signal s1_btick : std_logic := '0';                          -- its first pixel

    -- ------------------------------------------------------------------------
    -- Vertical / frame state
    -- ------------------------------------------------------------------------
    signal s_vs_prev   : std_logic := '1';
    signal s_lic       : unsigned(4 downto 0) := (others => '0');  -- frame line in cell
    signal s_r         : unsigned(10 downto 0) := (others => '0');
    signal s_cur       : std_logic := '0';
    signal s_comp      : std_logic := '0';
    signal s_step      : unsigned(1 downto 0) := "01";
    signal s_size_eff  : unsigned(4 downto 0) := to_unsigned(4, 5);
    signal s_field_b   : std_logic := '0';
    signal s_acc       : unsigned(6 downto 0) := (others => '0');
    signal s_adv       : unsigned(4 downto 0) := (others => '0');
    signal s_first     : std_logic := '1';
    signal s_seen      : std_logic := '0';   -- cells per line measured
    -- hold buffer rows
    signal s_k         : unsigned(4 downto 0) := to_unsigned(1, 5);    -- automaton cells per buffer cell
    signal s_rk        : unsigned(4 downto 0) := (others => '0');      -- automaton row in buffer row
    signal s_bbase     : unsigned(14 downto 0) := (others => '0');     -- address of the buffer row
    signal s_bfirst    : std_logic := '0';   -- the next line is the first of its buffer row

    -- field parity (interlaced modes only)
    signal s_dcnt      : unsigned(19 downto 0) := (others => '0');  -- clocks since vsync end
    signal s_dgap      : unsigned(19 downto 0) := (others => '0');  -- s_dcnt at first line of a gapped field
    signal s_dprev     : unsigned(19 downto 0) := (others => '0');  -- previous field's start delay
    signal s_ddiff     : signed(20 downto 0) := (others => '0');
    signal s_dchk      : std_logic := '0';
    signal s_dreach    : std_logic := '0';   -- s_dcnt >= s_dgap
    signal s_dquart    : std_logic := '0';   -- 4 x s_dcnt >= s_dgap
    signal s_hold      : std_logic := '0';   -- field's first line not reached yet
    signal s_dwait     : std_logic := '0';   -- no line start seen since vsync end
    signal s_nogap     : std_logic := '0';   -- this field had no avid gap
    signal s_nogap_p   : std_logic := '0';   -- nor had the one before
    signal s_slip      : std_logic := '0';   -- repeat parity at the next vsync

    -- latched at line start, valid for the whole line (and its flush)
    signal s_line_cur    : std_logic := '0';
    signal s_line_comp   : std_logic := '0';
    signal s_line_rnext  : unsigned(10 downto 0) := (others => '0');
    signal s_line_snap   : std_logic := '0';
    signal s_line_bfirst : std_logic := '0';
    signal s_line_bbase  : unsigned(14 downto 0) := (others => '0');

    signal s_cols_m1  : unsigned(10 downto 0) := to_unsigned(479, 11);
    signal s_half     : unsigned(10 downto 0) := to_unsigned(240, 11);

    -- ------------------------------------------------------------------------
    -- Row RAM (bank & cell) : {alive, pattern(2:0)}
    -- ------------------------------------------------------------------------
    type t_row_ram is array (0 to 2 ** (C_ROW_AW + 1) - 1) of std_logic_vector(3 downto 0);
    signal s_row_ram   : t_row_ram := (others => (others => '0'));
    signal s_row_raddr : unsigned(C_ROW_AW downto 0) := (others => '0');
    signal s_row_rdata : std_logic_vector(3 downto 0) := (others => '0');
    signal s_row_we    : std_logic := '0';
    signal s_row_waddr : unsigned(C_ROW_AW downto 0) := (others => '0');
    signal s_row_wdata : std_logic_vector(3 downto 0) := (others => '0');

    -- ------------------------------------------------------------------------
    -- Snapshot RAM
    -- ------------------------------------------------------------------------
    type t_snap_ram is array (0 to 2047) of std_logic_vector(0 downto 0);
    signal s_snap_ram   : t_snap_ram := (others => (others => '0'));
    signal s_snap_raddr : unsigned(10 downto 0) := (others => '0');
    signal s_snap_rdata : std_logic_vector(0 downto 0) := (others => '0');
    signal s_snap_we    : std_logic := '0';
    signal s_snap_waddr : unsigned(10 downto 0) := (others => '0');
    signal s_snap_wdata : std_logic_vector(0 downto 0) := (others => '0');

    -- ------------------------------------------------------------------------
    -- Compute window
    -- ------------------------------------------------------------------------
    signal s_wrap_left : std_logic := '0';
    signal s_w1, s_w2  : std_logic := '0';
    signal s_first_cell : std_logic := '0';
    signal s_last_c3   : unsigned(10 downto 0) := (others => '0');
    signal s_cmp_we    : std_logic := '0';
    signal s_cmp_addr  : unsigned(10 downto 0) := (others => '0');
    signal s_cmp_data  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_cmp_snap  : std_logic := '0';
    signal s_cmp_pre   : std_logic := '0';

    -- ------------------------------------------------------------------------
    -- Vertical-blank copy (snapshot -> row bank 0)
    -- ------------------------------------------------------------------------
    signal s_copy_run  : std_logic := '0';
    signal s_copy_cnt  : unsigned(11 downto 0) := (others => '0');
    signal s_copy_v1   : std_logic := '0';
    signal s_copy_a1   : unsigned(10 downto 0) := (others => '0');
    signal s_copy_v2   : std_logic := '0';
    signal s_copy_a2   : unsigned(10 downto 0) := (others => '0');
    signal s_copy_reseed : std_logic := '0';
    signal s_copy_wsnap  : std_logic := '0';

    signal s_lfsr : std_logic_vector(15 downto 0) := x"ACE1";

    -- ------------------------------------------------------------------------
    -- Hold RAM: C_CHUNKS blocks of 1024 x 4, address = block & cell
    -- ------------------------------------------------------------------------
    type t_chunk_q is array (0 to C_CHUNKS - 1) of std_logic_vector(3 downto 0);
    signal s_chunk_q   : t_chunk_q := (others => (others => '0'));
    signal s_buf_raddr : unsigned(14 downto 0) := (others => '0');
    signal s_buf_we    : std_logic := '0';
    signal s_buf_waddr : unsigned(14 downto 0) := (others => '0');
    signal s_buf_wdata : std_logic_vector(3 downto 0) := (others => '0');
    signal s_buf_q     : std_logic_vector(3 downto 0) := (others => '0');

    -- key flags of the buffer row under the beam
    signal s_flags     : std_logic_vector(255 downto 0) := (others => '0');
    signal s_flag_q    : std_logic := '0';

    signal s_btick2, s_btick3, s_btick4 : std_logic := '0';
    signal s_bc2, s_bc3, s_bc4          : unsigned(7 downto 0) := (others => '0');
    signal s_baddr3, s_baddr4           : unsigned(14 downto 0) := (others => '0');
    signal s_vkey4     : std_logic := '0';
    signal s_blk_open  : std_logic := '0';
    signal s_blk_code  : std_logic_vector(3 downto 0) := (others => '0');

    -- fade dice: xorshift32, one step per buffer cell decided
    signal s_xs        : unsigned(31 downto 0) := x"2545F491";
    signal s_hit       : std_logic := '0';

    -- ------------------------------------------------------------------------
    -- Display / output
    -- ------------------------------------------------------------------------
    signal s_cell4 : std_logic_vector(3 downto 0) := (others => '0');
    signal s_show  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_wet   : t_yuv := (others => (others => '0'));
    signal s_out1, s_out2 : t_px := C_PX0;

begin

    -- ========================================================================
    -- Controls
    -- ========================================================================
    p_ctrl : process(clk)
        variable v_id  : std_logic_vector(3 downto 0);
        variable v_lvl : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            s_rule     <= registers_in(0)(9 downto 2);
            s_size     <= resize(unsigned(registers_in(1)(9 downto 6)), 5) + 1;
            s_speed    <= unsigned(registers_in(2)(9 downto 5));
            s_seed_pot <= unsigned(registers_in(3));
            s_fade     <= unsigned(registers_in(4));
            s_kuser    <= resize(unsigned(registers_in(5)(9 downto 6)), 5) + 1;
            s_reseed   <= registers_in(6)(0);
            s_keysrc   <= registers_in(6)(1);
            s_inject   <= registers_in(6)(2);
            s_keyinv   <= registers_in(6)(3);
            s_bypass   <= registers_in(6)(4);

            -- Fade: chance of a step per decision = fade^2 / 2^20. The
            -- bottom of the knob never fades, the top always does.
            s_fade_sq <= s_fade * s_fade;
            if s_fade < 16 then
                s_fade_t <= (others => '0');
            else
                s_fade_t <= s_fade_sq(19 downto 4);
            end if;
            if s_fade >= 1008 then s_fade_all <= '1'; else s_fade_all <= '0'; end if;

            -- Key Level: the bottom of the fader is 0 (nothing held)
            v_lvl := unsigned(registers_in(7));
            if v_lvl < 16 then
                v_lvl := (others => '0');
            end if;
            s_level <= v_lvl;
            -- key from the pattern's own luma, per live colour (a dead
            -- cell is luma 0 and never reaches the level)
            for i in 0 to 7 loop
                if resize(C_COLOUR(8 + i).y, 11) + resize(s_level, 11) >= 1024 then
                    s_pat_hold(i) <= '1';
                else
                    s_pat_hold(i) <= '0';
                end if;
            end loop;

            v_id := registers_in(8)(3 downto 0);
            if v_id = C_NTSC or v_id = C_PAL or v_id = C_1080I50
               or v_id = C_1080I5994 or v_id = C_1080I60 then
                s_interlace <= '1';
            else
                s_interlace <= '0';
            end if;
            if v_id = C_NTSC or v_id = C_480P then
                s_class <= "00";
            elsif v_id = C_PAL or v_id = C_576P then
                s_class <= "01";
            elsif v_id = C_720P60 or v_id = C_720P5994 or v_id = C_720P50 then
                s_class <= "10";
            else
                s_class <= "11";
            end if;
        end if;
    end process p_ctrl;

    -- ========================================================================
    -- Delay line (dry video + sync)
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
    -- Stage 1: horizontal cell counters (aligned with s_d(0))
    -- ========================================================================
    p_hcount : process(clk)
    begin
        if rising_edge(clk) then
            s1_avid  <= data_in.avid;
            s1_tick  <= '0';
            s1_btick <= '0';
            if data_in.avid = '1' then
                if s1_avid = '0' then
                    s1_c    <= (others => '0');
                    s1_pic  <= (others => '0');
                    s1_tick <= '1';
                    -- hblank read address held cols-1 of this line's bank
                    s_wrap_left <= s_row_rdata(3);
                    s1_ck    <= (others => '0');
                    s1_bc    <= (others => '0');
                    s1_btick <= '1';
                elsif s1_pic + 1 >= s_size_eff then
                    s1_pic  <= (others => '0');
                    s1_c    <= s1_c + 1;
                    s1_tick <= '1';
                    if s1_ck + 1 >= s_k then
                        s1_ck    <= (others => '0');
                        s1_btick <= '1';
                        if s1_bc /= 255 then
                            s1_bc <= s1_bc + 1;
                        end if;
                    else
                        s1_ck <= s1_ck + 1;
                    end if;
                else
                    s1_pic  <= s1_pic + 1;
                end if;
            end if;
        end if;
    end process p_hcount;

    -- ========================================================================
    -- Vertical / frame state. Updated at the end of each line so the
    -- hblank wrap read already uses the next line's bank.
    -- ========================================================================
    p_vert : process(clk)
        variable v_lic  : unsigned(5 downto 0);
        variable v_size : unsigned(4 downto 0);
        variable v_acc  : unsigned(6 downto 0);
        variable v_fb   : std_logic;
        variable v_go   : boolean;
        variable v_k    : unsigned(4 downto 0);
    begin
        if rising_edge(clk) then
            s_vs_prev <= data_in.vsync_n;

            -- field timing: clocks since vsync end (saturating), and the
            -- comparisons against the gapped field's delay, one clock late
            if s_dcnt /= x"FFFFF" then
                s_dcnt <= s_dcnt + 1;
            end if;
            if s_dcnt >= s_dgap then s_dreach <= '1'; else s_dreach <= '0'; end if;
            if s_dcnt(19 downto 18) /= "00" or shift_left(s_dcnt, 2) >= s_dgap then
                s_dquart <= '1';
            else
                s_dquart <= '0';
            end if;

            -- parity check, one clock after a field's first line: the later
            -- starter is field B. If the toggle disagrees, repeat it once.
            s_dchk <= '0';
            if s_dchk = '1' and s_interlace = '1' then
                if (s_ddiff > C_FLD_THR and s_field_b = '0')
                   or (s_ddiff < -C_FLD_THR and s_field_b = '1') then
                    s_slip <= '1';
                end if;
            end if;

            -- vsync end: start of a field
            if s_vs_prev = '0' and data_in.vsync_n = '1' then
                if s_interlace = '1' then
                    s_step <= "10";
                    if s_size = 1 then v_size := to_unsigned(2, 5); else v_size := s_size; end if;
                    if s_slip = '1' then v_fb := s_field_b; else v_fb := not s_field_b; end if;
                else
                    s_step <= "01";
                    v_size := s_size;
                    v_fb   := '0';
                end if;
                s_slip  <= '0';
                s_dcnt  <= (others => '0');
                s_dreach <= '0';
                s_dquart <= '0';
                s_hold  <= s_interlace;
                s_dwait <= s_interlace;
                s_nogap <= '0';
                -- two fields in a row without a gap: the stored delay is stale
                s_nogap_p <= s_nogap;
                if s_nogap = '1' and s_nogap_p = '1' then
                    s_dgap <= (others => '0');
                end if;
                s_size_eff <= v_size;
                s_field_b  <= v_fb;
                s_r        <= (others => '0');
                s_cur      <= '0';
                -- hold buffer: back to its first row
                -- cells per buffer cell: Block Size, but at least what fits
                v_k := to_unsigned(C_K(to_integer(s_class & (v_size(3 downto 0) - 1))), 5);
                if s_kuser > v_k then
                    v_k := s_kuser;
                end if;
                s_k      <= v_k;
                s_rk     <= (others => '0');
                s_bbase  <= (others => '0');
                s_bfirst <= '1';
                if v_fb = '1' then
                    s_lic <= to_unsigned(1, 5);
                    if 1 + 2 >= to_integer(v_size) then s_comp <= '1'; else s_comp <= '0'; end if;
                else
                    s_lic <= (others => '0');
                    if s_interlace = '1' then
                        if 2 >= to_integer(v_size) then s_comp <= '1'; else s_comp <= '0'; end if;
                    else
                        if 1 >= to_integer(v_size) then s_comp <= '1'; else s_comp <= '0'; end if;
                    end if;
                    -- scroll accumulator once per frame
                    v_acc := ("00000" & s_acc(1 downto 0)) + resize(s_speed, 7);
                    s_acc <= v_acc;
                    s_adv <= v_acc(6 downto 2);
                end if;
                -- start the snapshot copy. The seed is only drawn in the
                -- first field of a frame; the second gets it from the snapshot.
                -- After power-up it is drawn every frame until a line has
                -- been measured (the single seed goes in the middle of it).
                s_copy_run    <= '1';
                s_copy_cnt    <= (others => '0');
                s_copy_reseed <= (s_reseed or s_first) and not v_fb;
                s_copy_wsnap  <= not v_fb;
                if v_fb = '0' and s_seen = '1' then
                    s_first <= '0';
                end if;
            elsif s_copy_run = '1' then
                if s_copy_cnt = 2 ** C_ROW_AW - 1 then      -- one row RAM bank
                    s_copy_run <= '0';
                end if;
                s_copy_cnt <= s_copy_cnt + 1;
            end if;

            -- end of an active line: advance to the next line's row state
            -- (not while the field's first line is still awaited)
            if s1_avid = '1' and data_in.avid = '0' and s_hold = '0' then
                v_lic := resize(s_lic, 6) + resize(s_step, 6);
                s_bfirst <= '0';
                if v_lic >= s_size_eff then
                    v_lic := v_lic - resize(s_size_eff, 6);
                    s_r   <= s_r + 1;
                    s_cur <= not s_cur;
                    -- the buffer row ends with its last automaton row
                    if s_rk + 1 >= s_k then
                        s_rk     <= (others => '0');
                        s_bbase  <= s_bbase + resize(s1_bc, 15) + 1;
                        s_bfirst <= '1';
                    else
                        s_rk <= s_rk + 1;
                    end if;
                end if;
                s_lic <= v_lic(4 downto 0);
                if v_lic + resize(s_step, 6) >= s_size_eff then
                    s_comp <= '1';
                else
                    s_comp <= '0';
                end if;
            end if;

            -- start of an active line: latch this line's state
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
                        s_hold  <= '0';
                        s_dprev <= s_dcnt;
                        s_ddiff <= signed(resize(s_dcnt, 21)) - signed(resize(s_dprev, 21));
                        s_dchk  <= '1';
                    end if;
                end if;
                s_line_cur    <= s_cur;
                s_line_rnext  <= s_r + 1;
                s_line_comp   <= '0';
                s_line_snap   <= '0';
                s_line_bfirst <= '0';
                s_line_bbase  <= s_bbase;
                if v_go then
                    s_line_comp   <= s_comp;
                    s_line_bfirst <= s_bfirst;
                    if (s_interlace = '0' or s_field_b = '1') and s_adv /= 0
                       and resize(s_adv, 11) = s_r + 1 then
                        s_line_snap <= '1';
                    end if;
                end if;
            end if;
        end if;
    end process p_vert;

    -- ========================================================================
    -- Row RAM read address: cell under the beam, or cols-1 during hblank
    -- ========================================================================
    p_raddr : process(clk)
    begin
        if rising_edge(clk) then
            if s1_avid = '1' then
                s_row_raddr <= s_line_cur & s1_c(C_ROW_AW - 1 downto 0);
            else
                s_row_raddr <= s_cur & s_cols_m1(C_ROW_AW - 1 downto 0);
            end if;
            s_tick2 <= s1_tick;
            s_c2    <= s1_c;
            s_tick3 <= s_tick2;
            s_c3    <= s_c2;
        end if;
    end process p_raddr;

    p_row_ram : process(clk)
    begin
        if rising_edge(clk) then
            if s_row_we = '1' then
                s_row_ram(to_integer(s_row_waddr)) <= s_row_wdata;
            end if;
            s_row_rdata <= s_row_ram(to_integer(s_row_raddr));
        end if;
    end process p_row_ram;

    p_snap_ram : process(clk)
    begin
        if rising_edge(clk) then
            if s_snap_we = '1' then
                s_snap_ram(to_integer(s_snap_waddr)) <= s_snap_wdata;
            end if;
            s_snap_rdata <= s_snap_ram(to_integer(s_snap_raddr));
        end if;
    end process p_snap_ram;

    -- ========================================================================
    -- Stage 3: compute window. When cell c's data arrives, compute cell c-1
    -- from (c-2, c-1, c). The final cell is flushed at the end of the line
    -- with the first cell as its right neighbour (and is never injected).
    -- ========================================================================
    p_compute : process(clk)
        variable v_p     : std_logic_vector(2 downto 0);
        variable v_alive : std_logic;
        variable v_go    : boolean;
        variable v_d     : std_logic;
    begin
        if rising_edge(clk) then
            s_avid3p <= s_d(2).avid;
            s_cmp_we <= '0';
            s_cmp_snap <= '0';
            v_go := false;
            v_d  := '0';

            if s_tick3 = '1' then
                v_d := s_row_rdata(3);
                s_last_c3 <= s_c3;
                if s_c3 = 0 then
                    s_w1 <= s_wrap_left;
                    s_w2 <= v_d;
                    s_first_cell <= v_d;
                else
                    v_go := true;
                    s_w1 <= s_w2;
                    s_w2 <= v_d;
                end if;
            elsif s_avid3p = '1' and s_d(2).avid = '0' then
                -- end of line: flush the last cell, record cells per line
                v_d  := s_first_cell;
                v_go := true;
                s_cols_m1 <= s_last_c3;
                s_half    <= shift_right(s_last_c3 + 1, 1);
                s_seen    <= '1';
            end if;

            if v_go and s_line_comp = '1' then
                v_p     := s_w1 & s_w2 & v_d;
                v_alive := s_rule(to_integer(unsigned(v_p)));
                s_cmp_pre <= v_alive;
                if s_inject = '1' and s_d(2).avid = '1' and unsigned(s_d(2).y) > C_INJECT_THR then
                    v_alive := not v_alive;
                end if;
                s_cmp_we   <= '1';
                s_cmp_data <= v_alive & v_p;
                if s_tick3 = '1' then
                    s_cmp_addr <= s_c3 - 1;
                else
                    s_cmp_addr <= s_last_c3;
                end if;
                s_cmp_snap <= s_line_snap;
            end if;
        end if;
    end process p_compute;

    -- ========================================================================
    -- Vertical-blank copy: snapshot -> row bank 0 (or a new seed), and RAM
    -- write-port muxing. The seed LFSR only steps here.
    -- ========================================================================
    p_copy : process(clk)
        variable v_val : std_logic;
    begin
        if rising_edge(clk) then
            -- stage a: read snapshot
            s_snap_raddr <= s_copy_cnt(10 downto 0);
            s_copy_v1    <= s_copy_run;
            s_copy_a1    <= s_copy_cnt(10 downto 0);
            -- stage b: data ready
            s_copy_v2    <= s_copy_v1;
            s_copy_a2    <= s_copy_a1;

            s_row_we  <= '0';
            s_snap_we <= '0';
            if s_copy_v2 = '1' then
                v_val := s_snap_rdata(0);
                if s_copy_reseed = '1' then
                    if s_seed_pot < 16 then
                        if s_copy_a2 = s_half then v_val := '1'; else v_val := '0'; end if;
                    elsif unsigned(s_lfsr(15 downto 6)) < shift_right(s_seed_pot, 1) then
                        v_val := '1';
                    else
                        v_val := '0';
                    end if;
                    s_lfsr <= (s_lfsr(0) xor s_lfsr(2) xor s_lfsr(3) xor s_lfsr(5)) & s_lfsr(15 downto 1);
                end if;
                s_row_we    <= '1';
                s_row_waddr <= '0' & s_copy_a2(C_ROW_AW - 1 downto 0);
                s_row_wdata <= v_val & "010";
                if s_copy_wsnap = '1' then
                    s_snap_we    <= '1';
                    s_snap_waddr <= s_copy_a2;
                    s_snap_wdata(0) <= v_val;
                end if;
            elsif s_cmp_we = '1' then
                s_row_we    <= '1';
                s_row_waddr <= (not s_line_cur) & s_cmp_addr(C_ROW_AW - 1 downto 0);
                s_row_wdata <= s_cmp_data;
                if s_cmp_snap = '1' then
                    s_snap_we    <= '1';
                    s_snap_waddr <= s_cmp_addr;
                    s_snap_wdata(0) <= s_cmp_pre;
                end if;
            end if;
        end if;
    end process p_copy;

    -- ========================================================================
    -- Hold RAM
    -- ========================================================================
    g_chunk : for i in 0 to C_CHUNKS - 1 generate
        type t_chunk is array (0 to 1023) of std_logic_vector(3 downto 0);
        signal s_ram : t_chunk := (others => (others => '0'));
    begin
        process(clk)
        begin
            if rising_edge(clk) then
                if s_buf_we = '1' and to_integer(s_buf_waddr(14 downto 10)) = i then
                    s_ram(to_integer(s_buf_waddr(9 downto 0))) <= s_buf_wdata;
                end if;
                s_chunk_q(i) <= s_ram(to_integer(s_buf_raddr(9 downto 0)));
            end if;
        end process;
    end generate g_chunk;

    -- ========================================================================
    -- Stages 2-5: hold buffer under the beam
    -- ========================================================================
    p_hold : process(clk)
        variable v_live : std_logic_vector(3 downto 0);
        variable v_code : std_logic_vector(3 downto 0);
        variable v_open : std_logic;
        variable v_sel  : integer range 0 to 31;
        variable v_x    : unsigned(31 downto 0);
        variable v_flag : std_logic;
    begin
        if rising_edge(clk) then
            -- 2: read address
            s_buf_raddr <= s_line_bbase + resize(s1_bc, 15);
            s_btick2    <= s1_btick;
            s_bc2       <= s1_bc;
            -- 3: RAM data
            s_btick3    <= s_btick2;
            s_bc3       <= s_bc2;
            s_baddr3    <= s_buf_raddr;
            -- 4: held cell, key flag, video key, live cell
            s_btick4    <= s_btick3;
            s_bc4       <= s_bc3;
            s_baddr4    <= s_baddr3;
            v_sel := to_integer(s_baddr3(14 downto 10));
            if v_sel < C_CHUNKS then
                s_buf_q <= s_chunk_q(v_sel);
            else
                s_buf_q <= (others => '0');
            end if;
            -- (written as a decoder and a mux so it stays in flip-flops:
            -- as a memory it would take a 33rd block RAM on the Dual targets)
            v_flag := '0';
            for i in 0 to 255 loop
                if to_integer(s_bc3) = i then
                    v_flag := s_flags(i);
                end if;
            end loop;
            s_flag_q <= v_flag;
            if resize(unsigned(s_d(2).y), 11) + resize(s_level, 11) >= 1024 then s_vkey4 <= '1'; else s_vkey4 <= '0'; end if;
            s_cell4  <= s_row_rdata;

            -- fade dice for the next decision
            if s_fade_all = '1' or s_xs(31 downto 16) < s_fade_t then
                s_hit <= '1';
            else
                s_hit <= '0';
            end if;

            -- 5: decide the buffer cell at its first pixel, pick the layer
            if s_cell4(3) = '1' then v_live := s_cell4; else v_live := "0000"; end if;
            s_buf_we <= '0';
            v_open := s_blk_open;
            v_code := s_blk_code;
            if s_btick4 = '1' then
                if s_line_bfirst = '1' then
                    -- hold where luma + level >= 1024 (or, inverted, where not)
                    if s_keysrc = '0' then
                        v_open := s_vkey4;
                    elsif s_cell4(3) = '1' then
                        v_open := s_pat_hold(to_integer(unsigned(s_cell4(2 downto 0))));
                    else
                        v_open := '0';
                    end if;
                    v_open := not (v_open xor s_keyinv);
                    if C_TRIM then
                        -- past the end of the 25-block buffer: never held
                        if to_integer(s_baddr4(14 downto 10)) >= C_CHUNKS then
                            v_open := '1';
                        end if;
                    end if;
                    if v_open = '1' then
                        v_code := v_live;
                    elsif s_hit = '1' then
                        if s_buf_q = "0000" and s_fade_all = '0' then
                            v_code := v_live;                       -- faded out: take a new cell
                        else
                            v_code := '0' & s_buf_q(3 downto 1);
                        end if;
                    else
                        v_code := s_buf_q;
                    end if;
                    s_buf_we    <= '1';
                    s_buf_waddr <= s_baddr4;
                    s_buf_wdata <= v_code;
                    for i in 0 to 255 loop
                        if to_integer(s_bc4) = i then
                            s_flags(i) <= v_open;
                        end if;
                    end loop;
                    v_x := s_xs;
                    v_x := v_x xor shift_left(v_x, 13);
                    v_x := v_x xor shift_right(v_x, 17);
                    v_x := v_x xor shift_left(v_x, 5);
                    s_xs <= v_x;
                else
                    v_open := s_flag_q;
                    v_code := s_buf_q;
                end if;
                s_blk_open <= v_open;
                s_blk_code <= v_code;
            end if;
            if v_open = '1' then
                s_show <= v_live;
            else
                s_show <= v_code;
            end if;

            -- 6: colour table
            s_wet <= C_COLOUR(to_integer(unsigned(s_show)));
        end if;
    end process p_hold;

    -- ========================================================================
    -- Stage 7: bypass / blanking mux, then IO-align padding to 8
    -- ========================================================================
    p_out : process(clk)
    begin
        if rising_edge(clk) then
            s_out1 <= s_d(C_DRY_OUT_TAP);
            if s_bypass = '0' and s_d(C_DRY_OUT_TAP).avid = '1' then
                s_out1.y <= std_logic_vector(s_wet.y);
                s_out1.u <= std_logic_vector(s_wet.u);
                s_out1.v <= std_logic_vector(s_wet.v);
            end if;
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

end architecture cascade;
