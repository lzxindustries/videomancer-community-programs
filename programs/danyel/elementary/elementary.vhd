-- Videomancer SDK - Open source FPGA-based video effects development kit
-- Copyright (C) 2026 Daniel Haugen
-- File: elementary.vhd - Elementary Program for Videomancer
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
--   Elementary
--
-- Author:
--   Daniel Haugen
--
-- Overview:
--   Wolfram elementary cellular automaton (rules 0-255) as a waterfall: each
--   row of square cells is the next generation of the row above. Scroll
--   starts each frame from a later row, so the history flows upward. See
--   elementary_pseudocode.txt for the agreed design.
--
--   No frame memory. Two ping-pong row buffers hold each cell's alive bit
--   plus the 3-bit neighbourhood that produced it (drives the 8-hue
--   palette). A snapshot row holds the start state for the next frame and
--   is copied into the row buffer during vertical blanking, where Reseed
--   and Rain are applied.
--
--   A row is computed on the last scanline of the row above it. Compute
--   lags the display read by eight cells so one BRAM read port serves both.
--
--   Inject Size: the input's luma picks a size multiple m = 1..8 for every
--   cell column. A column with multiple m belongs to a block of m columns
--   (blocks are counted from the centre column) and takes a new generation
--   only every m rows, computed from the first column of its own block and
--   of the blocks left and right of it. Where the luma is even, that is the
--   same rule running on square cells m times the size; the picture's shape
--   shows as the grain of the pattern. The row grid of each multiple moves
--   with Scroll. With the knob at zero every multiple is 1.
--
--   Interlaced modes count frame lines (2 x field line + field) so cells
--   stay square; Cell Size 1 acts as 2. Both fields rebuild from the same
--   start row; the snapshot is only written in the second field.
--
--   Field parity is derived here, not taken from data_in.field_n (the core
--   feeds programs a constant '1'). A toggle at each vsync end alternates
--   fields A / B. It is aligned to the picture by timing vsync end to the
--   field's first line: the field that starts half a line later is the
--   lower one (B). A field with no vertical gap in avid after its vsync
--   (standalone sync has one gap per frame) holds its rows until the same
--   delay as the gapped field has passed.
--
-- Resources:
--   Row RAM 4096 x 4 (2 banks), snapshot RAM 2048 x 1, ca_hsv2yuv,
--   lfsr16, 3 x interpolator_u, one 6 x 6 multiplier
--
-- Pipeline (C_PROCESSING_DELAY_CLKS = 12):
--   1  : input register, cell counters
--   2  : row RAM read address
--   3  : row RAM data (compute window runs here, two more stages to the write)
--   4  : cell register
--   5  : palette / matte -> wet
--   6-9: interpolator_u wet/dry mix
--   10 : bypass / blanking mux
--   11-12: IO align padding
--
-- Parameters:
--   Pot 1  (registers_in(0))    : Rule          (P1 >> 2)
--   Pot 2  (registers_in(1))    : Cell Size     (1 + (P2 x 25) >> 10 px, 1..25)
--   Pot 3  (registers_in(2))    : Scroll        (P3 >> 5 quarter rows / frame)
--   Pot 4  (registers_in(3))    : Inject Size   (depth = P4 >> 4; multiple = 1 + (luma >> 4) x depth >> 9)
--   Pot 5  (registers_in(4))    : Hue
--   Pot 6  (registers_in(5))    : Video Inject  (0 = off; luma > 1023 - P6 flips new cells)
--   Tog 7  (registers_in(6)(0)) : Reseed        (Run / Hold)
--   Tog 8  (registers_in(6)(1)) : Rain          (also the seed: Off = single centre cell, On = random 50 %)
--   Tog 9  (registers_in(6)(2)) : Invert        (Off / On: shows the dead cells instead of the live ones)
--   Tog 10 (registers_in(6)(3)) : Output        (Colour / Matte)
--   Tog 11 (registers_in(6)(4)) : Bypass
--   Fader  (registers_in(7))    : Mix
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture elementary of program_top is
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

    constant C_PROCESSING_DELAY_CLKS : integer := 12;
    constant C_DRY_MIX_TAP           : integer := 4;   -- dry aligned with wet (edge 5)
    constant C_DRY_OUT_TAP           : integer := 8;   -- dry aligned with mix result (edge 9)
    -- field timing: clocks from vsync end to the first line of a field.
    -- Two fields differ by half a line (>= 429 clocks); C_FLD_THR is the
    -- smallest difference that counts.
    constant C_FLD_THR               : integer := 128;
    constant C_RAIN_THRESHOLD        : unsigned(15 downto 0) := to_unsigned(983, 16);  -- 1.5 %

    type t_c3_arr is array (natural range <>) of unsigned(2 downto 0);
    type t_c4_arr is array (natural range <>) of unsigned(3 downto 0);
    type t_p3_arr is array (natural range <>) of std_logic_vector(2 downto 0);

    -- v + 1, counting 0 .. i (a counter for the size multiple i + 1)
    function inc_mod(v : unsigned(2 downto 0); i : integer) return unsigned is
    begin
        if v = i then return to_unsigned(0, 3); end if;
        return v + 1;
    end function;

    -- ------------------------------------------------------------------------
    -- Controls
    -- ------------------------------------------------------------------------
    signal s_rule      : std_logic_vector(7 downto 0) := x"1E";
    signal s_size      : unsigned(4 downto 0) := to_unsigned(4, 5);
    signal s_speed     : unsigned(4 downto 0) := (others => '0');
    signal s_depth     : unsigned(5 downto 0) := (others => '0');
    signal s_hue       : unsigned(9 downto 0) := (others => '0');
    signal s_thr       : unsigned(9 downto 0) := (others => '1');
    signal s_reseed    : std_logic := '0';
    signal s_rain      : std_logic := '0';
    signal s_invert    : std_logic := '0';
    signal s_matte     : std_logic := '0';
    signal s_bypass    : std_logic := '0';
    signal s_mix       : unsigned(9 downto 0) := (others => '1');
    signal s_interlace : std_logic := '0';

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
    signal s_seen      : std_logic := '0';   -- a line has been counted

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
    signal s_line_cur   : std_logic := '0';
    signal s_line_comp  : std_logic := '0';
    signal s_line_rnext : unsigned(10 downto 0) := (others => '0');
    signal s_line_snap  : std_logic := '0';
    signal s_line_upd   : std_logic_vector(7 downto 0) := (others => '1');  -- multiples that step on this line

    -- row counters per multiple m = i + 1: rows scrolled so far (mod m), and
    -- the place of the next row in its block of m rows
    signal s_tm, s_vc : t_c3_arr(1 to 7) := (others => (others => '0'));
    signal s_tcnt     : unsigned(3 downto 0) := (others => '0');
    signal s_vinit    : std_logic := '0';

    signal s_cols_m1  : unsigned(10 downto 0) := to_unsigned(479, 11);
    signal s_half     : unsigned(10 downto 0) := to_unsigned(240, 11);

    -- ------------------------------------------------------------------------
    -- Row RAM (bank & cell) : {alive, pattern(2:0)}
    -- ------------------------------------------------------------------------
    type t_row_ram is array (0 to 4095) of std_logic_vector(3 downto 0);
    signal s_row_ram   : t_row_ram := (others => (others => '0'));
    signal s_row_raddr : unsigned(11 downto 0) := (others => '0');
    signal s_row_rdata : std_logic_vector(3 downto 0) := (others => '0');
    signal s_row_we    : std_logic := '0';
    signal s_row_waddr : unsigned(11 downto 0) := (others => '0');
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
    -- Before the clock edge that takes in cell c: s_win(i) is the alive bit
    -- of cell c-1-i, s_wpat(i) its pattern, s_inj(i) the inject bit of cell
    -- c-2-i. s_wm0 / s_wk0 are the size multiple (less 1) and the place in
    -- its block of cell c-1; s_wm / s_wil / s_wic / s_wir(i) describe cell
    -- c-1-i: multiple, and how far its block's first column and that of the
    -- blocks left and right are from it.
    signal s_win    : std_logic_vector(0 to 22) := (others => '0');
    signal s_wpat   : t_p3_arr(0 to 7) := (others => (others => '0'));
    signal s_inj    : std_logic_vector(0 to 13) := (others => '0');
    signal s_wm0, s_wk0 : unsigned(2 downto 0) := (others => '0');
    signal s_wm     : t_c3_arr(1 to 7) := (others => (others => '0'));
    signal s_wil    : t_c4_arr(1 to 7) := (others => (others => '0'));
    signal s_wic    : t_c3_arr(1 to 7) := (others => (others => '0'));
    signal s_wir    : t_c4_arr(1 to 7) := (others => (others => '0'));
    signal s_wrap   : std_logic_vector(0 to 15) := (others => '0');  -- cells cols-1-i of the line's bank
    signal s_wj, s_wj1, s_wj2 : unsigned(3 downto 0) := (others => '0');
    signal s_wb1, s_wb2 : std_logic := '1';
    signal s_firstc : std_logic_vector(0 to 7) := (others => '0');   -- cells 0..7 of the line
    signal s_fl_run : std_logic := '0';
    signal s_fl_cnt : unsigned(2 downto 0) := (others => '0');
    signal s_fx     : signed(12 downto 0) := (others => '0');
    signal s_mprod  : unsigned(11 downto 0) := (others => '0');      -- luma x depth, aligned with s_d(2)
    -- per multiple m = i + 1: column counters (from 0, and from the centre)
    signal s_g, s_kc, s_kinit : t_c3_arr(1 to 7) := (others => (others => '0'));
    -- select stage
    signal s_a_valid, s_a_l, s_a_c, s_a_r, s_a_inj, s_a_hold, s_a_snap : std_logic := '0';
    signal s_a_old  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_a_addr : unsigned(10 downto 0) := (others => '0');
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
    signal s_copy_rain   : std_logic := '0';
    signal s_copy_wsnap  : std_logic := '0';

    signal s_lfsr : std_logic_vector(15 downto 0);

    -- ------------------------------------------------------------------------
    -- Palette
    -- ------------------------------------------------------------------------
    type t_pal is array (0 to 7) of unsigned(9 downto 0);
    signal s_pal_y : t_pal := (others => (others => '0'));
    signal s_pal_u : t_pal := (others => (others => '0'));
    signal s_pal_v : t_pal := (others => (others => '0'));
    signal s_pal_cnt  : unsigned(3 downto 0) := (others => '1');
    signal s_hsv_vin  : std_logic := '0';
    signal s_hsv_tin  : unsigned(3 downto 0) := (others => '0');
    signal s_hsv_hin  : unsigned(9 downto 0) := (others => '0');
    signal s_hsv_vout : std_logic;
    signal s_hsv_tout : unsigned(3 downto 0);
    signal s_hsv_y, s_hsv_u, s_hsv_v : unsigned(9 downto 0);

    -- ------------------------------------------------------------------------
    -- Display / output
    -- ------------------------------------------------------------------------
    signal s_cell4 : std_logic_vector(3 downto 0) := (others => '0');
    signal s_wet_y, s_wet_u, s_wet_v : unsigned(9 downto 0) := (others => '0');
    signal s_mix_y, s_mix_u, s_mix_v : unsigned(9 downto 0);
    signal s_out1, s_out2, s_out3 : t_px := C_PX0;

begin

    -- ========================================================================
    -- Controls
    -- ========================================================================
    p_ctrl : process(clk)
        variable v_id : std_logic_vector(3 downto 0);
    begin
        if rising_edge(clk) then
            s_rule     <= registers_in(0)(9 downto 2);
            -- 1 + (P2 x 25) >> 10 : 1..25
            s_size     <= resize(shift_right(resize(unsigned(registers_in(1)), 15) * 16
                                             + resize(unsigned(registers_in(1)), 15) * 8
                                             + resize(unsigned(registers_in(1)), 15), 10), 5) + 1;
            s_speed    <= unsigned(registers_in(2)(9 downto 5));
            s_depth    <= unsigned(registers_in(3)(9 downto 4));
            s_hue      <= unsigned(registers_in(4));
            -- inject threshold: P6 0 = none (luma never > 1023), 100 % = all
            s_thr      <= not unsigned(registers_in(5));
            s_reseed   <= registers_in(6)(0);
            s_rain     <= registers_in(6)(1);
            s_invert   <= registers_in(6)(2);
            s_matte    <= registers_in(6)(3);
            s_bypass   <= registers_in(6)(4);
            s_mix      <= unsigned(registers_in(7));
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
            s1_avid <= data_in.avid;
            s1_tick <= '0';
            if data_in.avid = '1' then
                if s1_avid = '0' then
                    s1_c    <= (others => '0');
                    s1_pic  <= (others => '0');
                    s1_tick <= '1';
                elsif s1_pic + 1 >= s_size_eff then
                    s1_pic  <= (others => '0');
                    s1_c    <= s1_c + 1;
                    s1_tick <= '1';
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
    begin
        if rising_edge(clk) then
            s_vs_prev <= data_in.vsync_n;

            -- row grids of the size multiples, in the clocks after vsync end:
            -- move each by the rows the last frame scrolled, then place the
            -- field's second row in it
            if s_tcnt /= 0 then
                s_tcnt <= s_tcnt - 1;
                for i in 1 to 7 loop
                    s_tm(i) <= inc_mod(s_tm(i), i);
                end loop;
            elsif s_vinit = '1' then
                s_vinit <= '0';
                for i in 1 to 7 loop
                    s_vc(i) <= inc_mod(s_tm(i), i);
                end loop;
            end if;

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
                s_vinit    <= '1';
                if v_fb = '0' then
                    s_tcnt <= s_adv(3 downto 0);   -- rows the frame before scrolled
                else
                    s_tcnt <= (others => '0');
                end if;
                s_r        <= (others => '0');
                s_cur      <= '0';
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
                -- start the snapshot copy
                s_copy_run    <= '1';
                s_copy_cnt    <= (others => '0');
                s_copy_reseed <= s_reseed or s_first;
                s_copy_wsnap  <= not v_fb;
                if s_rain = '1' and v_fb = '0' and s_acc(6 downto 2) /= 0 then
                    s_copy_rain <= '1';
                else
                    s_copy_rain <= '0';
                end if;
                -- the first seed waits for a frame that knows the cells per
                -- line, so that it lands on the centre column
                if v_fb = '0' and s_seen = '1' then
                    s_first <= '0';
                end if;
            elsif s_copy_run = '1' then
                if s_copy_cnt = 2047 then
                    s_copy_run <= '0';
                end if;
                s_copy_cnt <= s_copy_cnt + 1;
            end if;

            -- end of an active line: advance to the next line's row state
            -- (not while the field's first line is still awaited)
            if s1_avid = '1' and data_in.avid = '0' and s_hold = '0' then
                v_lic := resize(s_lic, 6) + resize(s_step, 6);
                if v_lic >= s_size_eff then
                    v_lic := v_lic - resize(s_size_eff, 6);
                    s_r   <= s_r + 1;
                    s_cur <= not s_cur;
                    for i in 1 to 7 loop
                        s_vc(i) <= inc_mod(s_vc(i), i);
                    end loop;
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
                s_line_cur   <= s_cur;
                s_line_rnext <= s_r + 1;
                s_line_comp  <= '0';
                s_line_snap  <= '0';
                s_line_upd(0) <= '1';
                for i in 1 to 7 loop
                    if s_vc(i) = 0 then s_line_upd(i) <= '1'; else s_line_upd(i) <= '0'; end if;
                end loop;
                if v_go then
                    s_line_comp <= s_comp;
                    if (s_interlace = '0' or s_field_b = '1') and s_adv /= 0
                       and resize(s_adv, 11) = s_r + 1 then
                        s_line_snap <= '1';
                    end if;
                end if;
            end if;
        end if;
    end process p_vert;

    -- ========================================================================
    -- LFSR (seed, rain)
    -- ========================================================================
    lfsr_inst : entity work.lfsr16
        port map (
            clk    => clk,
            enable => '1',
            seed   => x"ACE1",
            load   => '0',
            q      => s_lfsr
        );

    -- ========================================================================
    -- Row RAM read address: cell under the beam, or cols-1 during hblank
    -- ========================================================================
    p_raddr : process(clk)
    begin
        if rising_edge(clk) then
            if s1_avid = '1' then
                s_row_raddr <= s_line_cur & s1_c;
                s_wj        <= (others => '0');
            else
                -- blanking: keep reading the last 16 cells of the next line's
                -- bank, the left neighbours of its first cells
                s_row_raddr <= s_cur & (s_cols_m1 - resize(s_wj, 11));
                s_wj        <= s_wj + 1;
            end if;
            s_wj1 <= s_wj;
            s_wj2 <= s_wj1;
            s_wb1 <= s1_avid;
            s_wb2 <= s_wb1;
            if s_wb2 = '0' then
                s_wrap(to_integer(s_wj2)) <= s_row_rdata(3);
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
    -- Stage 3: compute window. When cell c's data arrives, work out cell c-8
    -- (its neighbours can be up to 8 cells to the right and 15 to the left).
    -- The last 8 cells are flushed after the line, one per clock, with the
    -- line's first cells as their right neighbours. Two stages: pick the
    -- three neighbours, then apply the rule.
    -- ========================================================================
    p_compute : process(clk)
        variable v_p     : std_logic_vector(2 downto 0);
        variable v_alive : std_logic;
        variable v_shift : boolean;
        variable v_first : boolean;
        variable v_d     : std_logic;
        variable v_pat   : std_logic_vector(2 downto 0);
        variable v_inj   : std_logic;
        variable v_x     : signed(12 downto 0);
        variable v_mm1   : unsigned(2 downto 0);
        variable v_k     : unsigned(2 downto 0);
        variable v_kall  : t_c3_arr(1 to 7);
        variable v_gall  : t_c3_arr(1 to 7);
        variable v_w     : std_logic_vector(0 to 23);
        variable v_il, v_ir : integer range 0 to 15;
        variable v_ic    : integer range 0 to 7;
        variable v_m     : integer range 0 to 7;
    begin
        if rising_edge(clk) then
            s_avid3p <= s_d(2).avid;
            s_mprod  <= lum(s_d(1))(9 downto 4) * s_depth;
            v_shift := false;
            v_first := false;
            v_d     := '0';
            v_pat   := "000";
            v_x     := (others => '0');
            if lum(s_d(2)) > s_thr then v_inj := '1'; else v_inj := '0'; end if;

            if s_tick3 = '1' then
                v_shift := true;
                v_d     := s_row_rdata(3);
                v_pat   := s_row_rdata(2 downto 0);
                v_x     := signed(resize(s_c3, 13)) - 8;
                s_last_c3 <= s_c3;
                v_first := (s_c3 = 0);
                if s_c3 < 8 then
                    s_firstc(to_integer(s_c3(2 downto 0))) <= v_d;
                end if;
                s_fl_run <= '0';
            elsif s_avid3p = '1' and s_d(2).avid = '0' then
                -- end of line: first flush step, record cells per line
                v_shift := true;
                v_d     := s_firstc(0);
                v_x     := signed(resize(s_last_c3, 13)) - 7;
                s_fx    <= signed(resize(s_last_c3, 13)) - 6;
                s_fl_run <= '1';
                s_fl_cnt <= to_unsigned(1, 3);
                s_cols_m1 <= s_last_c3;
                s_half    <= shift_right(s_last_c3 + 1, 1);
                s_seen    <= '1';
            elsif s_fl_run = '1' then
                v_shift := true;
                v_d     := s_firstc(to_integer(s_fl_cnt));
                v_x     := s_fx;
                s_fx    <= s_fx + 1;
                s_fl_cnt <= s_fl_cnt + 1;
                if s_fl_cnt = 7 then s_fl_run <= '0'; end if;
            end if;

            -- select stage: cell x = c - 8, described by the last window entry
            s_a_valid <= '0';
            if v_shift then
                v_w  := v_d & s_win;                      -- v_w(j) = cell c - j
                v_m  := to_integer(s_wm(7));
                v_il := to_integer(s_wil(7));
                v_ic := to_integer(s_wic(7));
                v_ir := to_integer(s_wir(7));
                s_a_l    <= v_w(8 + v_il);
                s_a_c    <= v_w(8 + v_ic);
                s_a_r    <= v_w(8 - v_ir);
                s_a_inj  <= s_inj(6 + v_ic);
                s_a_old  <= s_win(7) & s_wpat(7);
                s_a_hold <= not s_line_upd(v_m);
                s_a_addr <= unsigned(v_x(10 downto 0));
                s_a_snap <= s_line_snap;
                if v_x(12) = '0' and s_line_comp = '1' then
                    s_a_valid <= '1';
                end if;

                -- window shift
                if v_first then
                    s_win(0) <= v_d;
                    for i in 1 to 15 loop
                        s_win(i) <= s_wrap(i - 1);
                    end loop;
                    s_inj <= (others => '0');
                else
                    s_win <= v_d & s_win(0 to 21);
                    s_inj <= v_inj & s_inj(0 to 12);
                end if;
                s_wpat <= v_pat & s_wpat(0 to 6);

                -- this cell's multiple and its place in its block of columns
                v_mm1 := s_mprod(11 downto 9);
                for i in 1 to 7 loop
                    if v_first then
                        v_kall(i) := s_kinit(i);
                        v_gall(i) := (others => '0');
                    else
                        v_kall(i) := s_kc(i);
                        v_gall(i) := s_g(i);
                    end if;
                    s_kc(i) <= inc_mod(v_kall(i), i);
                    s_g(i)  <= inc_mod(v_gall(i), i);
                    -- at the centre column: where column 0 of the next line
                    -- sits in its block, so that the centre starts a block
                    if s_tick3 = '1' and s_c3 = s_half then
                        if v_gall(i) = 0 then
                            s_kinit(i) <= (others => '0');
                        else
                            s_kinit(i) <= to_unsigned(i + 1, 3) - v_gall(i);
                        end if;
                    end if;
                end loop;
                if v_mm1 = 0 then
                    v_k := (others => '0');
                else
                    v_k := v_kall(to_integer(v_mm1));
                end if;
                s_wm0 <= v_mm1;
                s_wk0 <= v_k;
                -- one cell later: distances to the block starts
                s_wm(1)  <= s_wm0;
                s_wil(1) <= resize(s_wk0, 4) + resize(s_wm0, 4) + 1;   -- k + m
                s_wic(1) <= s_wk0;                                       -- k
                s_wir(1) <= resize(s_wm0, 4) + 1 - resize(s_wk0, 4);   -- m - k
                for i in 2 to 7 loop
                    s_wm(i)  <= s_wm(i - 1);
                    s_wil(i) <= s_wil(i - 1);
                    s_wic(i) <= s_wic(i - 1);
                    s_wir(i) <= s_wir(i - 1);
                end loop;
            end if;

            -- rule stage
            s_cmp_we   <= '0';
            s_cmp_snap <= '0';
            if s_a_valid = '1' then
                v_p     := s_a_l & s_a_c & s_a_r;
                v_alive := s_rule(to_integer(unsigned(v_p)));
                s_cmp_we   <= '1';
                s_cmp_addr <= s_a_addr;
                s_cmp_snap <= s_a_snap;
                if s_a_hold = '1' then
                    -- not this multiple's row: the cell keeps its state
                    s_cmp_pre  <= s_a_old(3);
                    s_cmp_data <= s_a_old;
                else
                    s_cmp_pre  <= v_alive;
                    s_cmp_data <= (v_alive xor s_a_inj) & v_p;
                end if;
            end if;
        end if;
    end process p_compute;

    -- ========================================================================
    -- Vertical-blank copy: snapshot -> row bank 0 (with reseed / rain), and
    -- RAM write-port muxing.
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
                    -- seed: Rain off = single centre cell, Rain on = random 50 %
                    if s_rain = '0' then
                        if s_copy_a2 = s_half then v_val := '1'; else v_val := '0'; end if;
                    elsif unsigned(s_lfsr(15 downto 6)) < 511 then
                        v_val := '1';
                    else
                        v_val := '0';
                    end if;
                elsif s_copy_rain = '1' and unsigned(s_lfsr) < C_RAIN_THRESHOLD then
                    v_val := not v_val;
                end if;
                s_row_we    <= '1';
                s_row_waddr <= '0' & s_copy_a2;
                s_row_wdata <= v_val & "010";
                if s_copy_wsnap = '1' then
                    s_snap_we    <= '1';
                    s_snap_waddr <= s_copy_a2;
                    s_snap_wdata(0) <= v_val;
                end if;
            elsif s_cmp_we = '1' then
                s_row_we    <= '1';
                s_row_waddr <= (not s_line_cur) & s_cmp_addr;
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
    -- Palette: 8 hues 45 degrees apart, rebuilt every line end
    -- ========================================================================
    p_pal_feed : process(clk)
    begin
        if rising_edge(clk) then
            s_hsv_vin <= '0';
            if s1_avid = '1' and data_in.avid = '0' then
                s_pal_cnt <= (others => '0');
            elsif s_pal_cnt(3) = '0' then
                s_hsv_vin <= '1';
                s_hsv_tin <= s_pal_cnt;
                s_hsv_hin <= s_hue + shift_left(resize(s_pal_cnt(2 downto 0), 10), 7);
                s_pal_cnt <= s_pal_cnt + 1;
            end if;
            if s_hsv_vout = '1' then
                s_pal_y(to_integer(s_hsv_tout(2 downto 0))) <= s_hsv_y;
                s_pal_u(to_integer(s_hsv_tout(2 downto 0))) <= s_hsv_u;
                s_pal_v(to_integer(s_hsv_tout(2 downto 0))) <= s_hsv_v;
            end if;
        end if;
    end process p_pal_feed;

    hsv_inst : entity work.ca_hsv2yuv
        generic map (G_RGB => C_RGB)
        port map (
            clk     => clk,
            i_valid => s_hsv_vin,
            i_tag   => s_hsv_tin,
            i_h     => s_hsv_hin,
            i_s     => to_unsigned(200, 8),
            i_v     => to_unsigned(255, 8),
            o_valid => s_hsv_vout,
            o_tag   => s_hsv_tout,
            o_y     => s_hsv_y,
            o_u     => s_hsv_u,
            o_v     => s_hsv_v
        );

    -- ========================================================================
    -- Stages 4-5: cell register, then palette / matte -> wet
    -- ========================================================================
    p_wet : process(clk)
        variable v_i : integer range 0 to 7;
    begin
        if rising_edge(clk) then
            s_cell4 <= s_row_rdata;
            v_i := to_integer(unsigned(s_cell4(2 downto 0)));
            if (s_cell4(3) xor s_invert) = '0' then
                s_wet_y <= (others => '0');
                s_wet_u <= C_CBLK;
                s_wet_v <= C_CBLK;
            elsif s_matte = '1' then
                s_wet_y <= unsigned(s_d(3).y);
                s_wet_u <= unsigned(s_d(3).u);
                s_wet_v <= unsigned(s_d(3).v);
            else
                s_wet_y <= s_pal_y(v_i);
                s_wet_u <= s_pal_u(v_i);
                s_wet_v <= s_pal_v(v_i);
            end if;
        end if;
    end process p_wet;

    -- ========================================================================
    -- Stages 6-9: wet/dry mix
    -- ========================================================================
    mix_y_inst : entity work.interpolator_u
        generic map (G_WIDTH => 10, G_FRAC_BITS => 10, G_OUTPUT_MIN => 0, G_OUTPUT_MAX => 1023)
        port map (clk => clk, enable => '1', a => unsigned(s_d(C_DRY_MIX_TAP).y), b => s_wet_y,
                  t => s_mix, result => s_mix_y, valid => open);
    mix_u_inst : entity work.interpolator_u
        generic map (G_WIDTH => 10, G_FRAC_BITS => 10, G_OUTPUT_MIN => 0, G_OUTPUT_MAX => 1023)
        port map (clk => clk, enable => '1', a => unsigned(s_d(C_DRY_MIX_TAP).u), b => s_wet_u,
                  t => s_mix, result => s_mix_u, valid => open);
    mix_v_inst : entity work.interpolator_u
        generic map (G_WIDTH => 10, G_FRAC_BITS => 10, G_OUTPUT_MIN => 0, G_OUTPUT_MAX => 1023)
        port map (clk => clk, enable => '1', a => unsigned(s_d(C_DRY_MIX_TAP).v), b => s_wet_v,
                  t => s_mix, result => s_mix_v, valid => open);

    -- ========================================================================
    -- Stage 10: bypass / blanking mux, then IO-align padding to 12
    -- ========================================================================
    p_out : process(clk)
    begin
        if rising_edge(clk) then
            s_out1 <= s_d(C_DRY_OUT_TAP);
            if s_bypass = '0' and s_d(C_DRY_OUT_TAP).avid = '1' then
                s_out1.y <= std_logic_vector(s_mix_y);
                s_out1.u <= std_logic_vector(s_mix_u);
                s_out1.v <= std_logic_vector(s_mix_v);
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

end architecture elementary;
