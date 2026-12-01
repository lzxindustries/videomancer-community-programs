-- Videomancer SDK - Open source FPGA-based video effects development kit
-- Copyright (C) 2026 Daniel Haugen
-- File: ca_elementary.vhd - CA Elementary Program for Videomancer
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
--   CA Elementary
--
-- Author:
--   Daniel Haugen
--
-- Overview:
--   Wolfram elementary cellular automaton (rules 0-255) as a waterfall: each
--   row of square cells is the next generation of the row above. Scroll
--   starts each frame from a later row, so the history flows upward. See
--   ca_elementary_pseudocode.txt for the agreed design.
--
--   No frame memory. Two ping-pong row buffers hold each cell's alive bit
--   plus the 3-bit neighbourhood that produced it (drives the 8-hue
--   palette). A snapshot row holds the start state for the next frame and
--   is copied into the row buffer during vertical blanking, where Reseed
--   and Rain are applied.
--
--   A row is computed on the last scanline of the row above it. Compute
--   lags the display read by one cell so one BRAM read port serves both.
--
--   Interlaced modes count frame lines (2 x field line + field) so cells
--   stay square; Cell Size 1 acts as 2. Both fields rebuild from the same
--   start row; the snapshot is only written in the second field.
--
-- Resources:
--   Row RAM 4096 x 4 (2 banks), snapshot RAM 2048 x 1, ca_hsv2yuv,
--   lfsr16, 3 x interpolator_u
--
-- Pipeline (C_PROCESSING_DELAY_CLKS = 12):
--   1  : input register, cell counters
--   2  : row RAM read address
--   3  : row RAM data (compute window runs here)
--   4  : cell register
--   5  : palette / matte -> wet
--   6-9: interpolator_u wet/dry mix
--   10 : bypass / blanking mux
--   11-12: IO align padding
--
-- Parameters:
--   Pot 1  (registers_in(0))    : Rule          (P1 >> 2)
--   Pot 2  (registers_in(1))    : Cell Size     (1 + P2 >> 6 px)
--   Pot 3  (registers_in(2))    : Scroll        (P3 >> 5 quarter rows / frame)
--   Pot 4  (registers_in(3))    : Seed          (< 16 single cell, else density)
--   Pot 5  (registers_in(4))    : Hue
--   Pot 6  (registers_in(5))    : Inject Level  (luma threshold)
--   Tog 7  (registers_in(6)(0)) : Reseed        (Run / Hold)
--   Tog 8  (registers_in(6)(1)) : Rain
--   Tog 9  (registers_in(6)(2)) : Video Inject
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

architecture ca_elementary of program_top is

    constant C_PROCESSING_DELAY_CLKS : integer := 12;
    constant C_DRY_MIX_TAP           : integer := 4;   -- dry aligned with wet (edge 5)
    constant C_DRY_OUT_TAP           : integer := 8;   -- dry aligned with mix result (edge 9)
    constant C_FIELD_B_N             : std_logic := '0';
    constant C_RAIN_THRESHOLD        : unsigned(15 downto 0) := to_unsigned(983, 16);  -- 1.5 %

    -- ------------------------------------------------------------------------
    -- Controls
    -- ------------------------------------------------------------------------
    signal s_rule      : std_logic_vector(7 downto 0) := x"1E";
    signal s_size      : unsigned(4 downto 0) := to_unsigned(4, 5);
    signal s_speed     : unsigned(4 downto 0) := (others => '0');
    signal s_seed_pot  : unsigned(9 downto 0) := (others => '0');
    signal s_hue       : unsigned(9 downto 0) := (others => '0');
    signal s_thr       : unsigned(9 downto 0) := (others => '0');
    signal s_reseed    : std_logic := '0';
    signal s_rain      : std_logic := '0';
    signal s_inject    : std_logic := '0';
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

    -- RGB core: channel slots carry (y, u, v) = (G, B, R); luma for video
    -- inject is (R + 2G + B) / 4
    function lum(p : t_px) return unsigned is
    begin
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

    -- latched at line start, valid for the whole line (and its flush)
    signal s_line_cur   : std_logic := '0';
    signal s_line_comp  : std_logic := '0';
    signal s_line_rnext : unsigned(10 downto 0) := (others => '0');
    signal s_line_snap  : std_logic := '0';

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
            s_size     <= resize(unsigned(registers_in(1)(9 downto 6)), 5) + 1;
            s_speed    <= unsigned(registers_in(2)(9 downto 5));
            s_seed_pot <= unsigned(registers_in(3));
            s_hue      <= unsigned(registers_in(4));
            s_thr      <= unsigned(registers_in(5));
            s_reseed   <= registers_in(6)(0);
            s_rain     <= registers_in(6)(1);
            s_inject   <= registers_in(6)(2);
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
            s_d(0) <= (data_in.g, data_in.b, data_in.r, data_in.avid,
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
                    -- hblank read address held cols-1 of this line's bank
                    s_wrap_left <= s_row_rdata(3);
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
    begin
        if rising_edge(clk) then
            s_vs_prev <= data_in.vsync_n;

            -- vsync end: start of a field
            if s_vs_prev = '0' and data_in.vsync_n = '1' then
                if s_interlace = '1' then
                    s_step <= "10";
                    if s_size = 1 then v_size := to_unsigned(2, 5); else v_size := s_size; end if;
                    if data_in.field_n = C_FIELD_B_N then v_fb := '1'; else v_fb := '0'; end if;
                else
                    s_step <= "01";
                    v_size := s_size;
                    v_fb   := '0';
                end if;
                s_size_eff <= v_size;
                s_field_b  <= v_fb;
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
                s_first <= '0';
            elsif s_copy_run = '1' then
                if s_copy_cnt = 2047 then
                    s_copy_run <= '0';
                end if;
                s_copy_cnt <= s_copy_cnt + 1;
            end if;

            -- end of an active line: advance to the next line's row state
            if s1_avid = '1' and data_in.avid = '0' then
                v_lic := resize(s_lic, 6) + resize(s_step, 6);
                if v_lic >= s_size_eff then
                    v_lic := v_lic - resize(s_size_eff, 6);
                    s_r   <= s_r + 1;
                    s_cur <= not s_cur;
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
                s_line_cur   <= s_cur;
                s_line_comp  <= s_comp;
                s_line_rnext <= s_r + 1;
                if (s_interlace = '0' or s_field_b = '1') and s_adv /= 0
                   and resize(s_adv, 11) = s_r + 1 then
                    s_line_snap <= '1';
                else
                    s_line_snap <= '0';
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
            else
                s_row_raddr <= s_cur & s_cols_m1;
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
    -- with the first cell as its right neighbour.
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
            end if;

            if v_go and s_line_comp = '1' then
                v_p     := s_w1 & s_w2 & v_d;
                v_alive := s_rule(to_integer(unsigned(v_p)));
                s_cmp_pre <= v_alive;
                if s_inject = '1' and lum(s_d(2)) > s_thr then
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
                    if s_seed_pot < 16 then
                        if s_copy_a2 = s_half then v_val := '1'; else v_val := '0'; end if;
                    elsif unsigned(s_lfsr(15 downto 6)) < shift_right(s_seed_pot, 1) then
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
        generic map (G_RGB => true)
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
            if s_cell4(3) = '0' then
                s_wet_y <= (others => '0');
                s_wet_u <= (others => '0');
                s_wet_v <= (others => '0');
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

    data_out.g       <= s_out3.y;
    data_out.b       <= s_out3.u;
    data_out.r       <= s_out3.v;
    data_out.avid    <= s_d(C_PROCESSING_DELAY_CLKS - 1).avid;
    data_out.hsync_n <= s_d(C_PROCESSING_DELAY_CLKS - 1).hs;
    data_out.vsync_n <= s_d(C_PROCESSING_DELAY_CLKS - 1).vs;
    data_out.field_n <= s_d(C_PROCESSING_DELAY_CLKS - 1).fld;

end architecture ca_elementary;
