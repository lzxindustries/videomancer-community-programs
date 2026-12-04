-- Videomancer SDK - Open source FPGA-based video effects development kit
-- Copyright (C) 2026 Daniel Haugen
-- File: ecotone.vhd - Ecotone Program for Videomancer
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
--   Ecotone
--
-- Overview:
--   A pixelated Gray-Scott reaction-diffusion field (120 x 68 cells of 16 px,
--   "Waves" regime) decides which elementary cellular automaton rule is shown
--   at each pixel. Its V concentration is cut into six bands; each band is its
--   own 1D automaton drawn as a black-and-white space-time diagram across the
--   whole frame, with its own rule and cell size. As the reaction-diffusion
--   rings expand and collide, the rule domains morph across the structures.
--
--   Band  Rule              Cell size
--     1   Pot 2 (Rule 18)     8 px    lowest V (background)
--     2   Pot 3 (Rule 30)     6 px
--     3   Pot 4 (Rule 110)   12 px
--     4   Rule 15             5 px
--     5   Rule 150           10 px
--     6   Rule 57            14 px    highest V
--   band = min(5, (V * 39) >> 7)
--
-- Architecture:
--   ecotone_rd   : reaction-diffusion engine, block RAM field, runs between
--                  display reads of the shared V port
--   ecotone_band : six automaton bands, one block RAM each, recomputed every
--                  frame from a persistent seed line
--   This file    : controls, display read of the field, band select, output
--
-- Pipeline (C_PROCESSING_DELAY_CLKS = 4):
--   1 clk : video_timing_generator input register
--   1 clk : band / field counters (stage 1: cell states and band index valid)
--   1 clk : band select and luma
--   1 clk : output register with blanking
--
-- Parameters:
--   Pot 1  (registers_in(0))    : Morph Speed  -- 0 .. 4 RD steps per frame
--   Pot 2  (registers_in(1))    : Band 1 Rule  -- 16 rules
--   Pot 3  (registers_in(2))    : Band 2 Rule  -- 16 rules
--   Pot 4  (registers_in(3))    : Band 3 Rule  -- 16 rules
--   Pot 5  (registers_in(4))    : Disturbance  -- 0 .. 20% chance of a drop per frame
--   Pot 6  (registers_in(5))    : Flow         -- 0 .. 4 px per frame upward glide
--   Tog 7  (registers_in(6)(0)) : Reseed       -- flip either way for a fresh start
--   Tog 8  (registers_in(6)(1)) : Invert       -- swap black and white
--   Tog 9-11, Fader             : unused
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.all;
use work.core_pkg.all;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;

architecture ecotone of program_top is

    constant C_PROCESSING_DELAY_CLKS : integer := 4;

    constant C_Y_ON  : integer := 963;
    constant C_Y_OFF : integer := 32;

    -- rules selectable on pots 2-4 (label order in the TOML)
    type t_rule_lut is array(0 to 15) of integer range 0 to 255;
    constant C_RULES : t_rule_lut := (15, 18, 22, 30, 45, 54, 57, 60, 62, 73, 90, 105, 110, 126, 150, 184);

    type t_int6 is array(0 to 5) of integer;
    constant C_SIZES : t_int6 := (8, 6, 12, 5, 10, 14);

    type t_rule_arr is array(0 to 5) of std_logic_vector(7 downto 0);
    type t_acc_arr  is array(0 to 5) of unsigned(11 downto 0);

    signal s_timing : t_video_timing_port;

    -- controls
    signal s_speed, s_disturb, s_flow : unsigned(9 downto 0);
    signal s_rules   : t_rule_arr;
    signal s_invert  : std_logic;
    signal s_tog_prev : std_logic := '0';
    signal s_reseed_pend  : std_logic := '1';   -- reseed on power-up
    signal s_reseed_frame : std_logic := '0';
    signal s_rd_reseed    : std_logic := '0';
    signal s_flow_acc     : t_acc_arr := (others => (others => '0'));
    signal s_advance      : std_logic_vector(5 downto 0) := (others => '0');
    signal s_rnd          : std_logic_vector(31 downto 0) := x"1F2E3D4C";
    signal s_rnd_bits     : std_logic_vector(5 downto 0);
    signal s_states       : std_logic_vector(5 downto 0);

    -- display read of the reaction-diffusion field
    signal s_y_line   : unsigned(10 downto 0) := (others => '1');
    signal s_dsub     : unsigned(3 downto 0) := (others => '0');
    signal s_dcol     : unsigned(6 downto 0) := (others => '0');
    signal s_d_in_line: std_logic := '0';
    signal s_valid    : std_logic := '0';
    signal s_disp_req : std_logic;
    signal s_disp_addr: unsigned(12 downto 0);
    signal s_disp_v   : unsigned(5 downto 0);
    signal s_pre_cap  : std_logic := '0';
    signal s_mid_cap  : std_logic := '0';
    signal s_disp_v_r : unsigned(5 downto 0) := (others => '0');
    signal s_pre_cap2 : std_logic := '0';
    signal s_mid_cap2 : std_logic := '0';
    signal s_pre_band : unsigned(2 downto 0) := (others => '0');
    signal s_next_band: unsigned(2 downto 0) := (others => '0');
    signal s_band     : unsigned(2 downto 0) := (others => '0');

    -- output
    signal s_y2       : unsigned(9 downto 0) := (others => '0');
    signal s_y3       : unsigned(9 downto 0) := (others => '0');
    type t_sync_pipe is array(0 to C_PROCESSING_DELAY_CLKS - 1) of std_logic_vector(3 downto 0);
    signal s_sync     : t_sync_pipe := (others => (others => '0'));

    function row_base(row : unsigned(6 downto 0)) return unsigned is
    begin
        -- row * 120 = row * 128 - row * 8
        return shift_left(resize(row, 13), 7) - shift_left(resize(row, 13), 3);
    end function;

    function v_to_band(v : unsigned(5 downto 0)) return unsigned is
        variable p : unsigned(11 downto 0);
    begin
        p := v * to_unsigned(39, 6);
        if p(11 downto 7) > 5 then
            return to_unsigned(5, 3);
        else
            return p(9 downto 7);
        end if;
    end function;

    function xorshift32(s : std_logic_vector(31 downto 0)) return std_logic_vector is
        variable x : unsigned(31 downto 0);
    begin
        x := unsigned(s);
        x := x xor shift_left(x, 13);
        x := x xor shift_right(x, 17);
        x := x xor shift_left(x, 5);
        return std_logic_vector(x);
    end function;

begin

    -- ========================================================================
    -- Controls
    -- ========================================================================
    s_speed   <= unsigned(registers_in(0));
    s_disturb <= unsigned(registers_in(4));
    s_flow    <= unsigned(registers_in(5));
    s_invert  <= registers_in(6)(1);

    s_rules(0) <= std_logic_vector(to_unsigned(C_RULES(to_integer(unsigned(registers_in(1)(9 downto 6)))), 8));
    s_rules(1) <= std_logic_vector(to_unsigned(C_RULES(to_integer(unsigned(registers_in(2)(9 downto 6)))), 8));
    s_rules(2) <= std_logic_vector(to_unsigned(C_RULES(to_integer(unsigned(registers_in(3)(9 downto 6)))), 8));
    s_rules(3) <= std_logic_vector(to_unsigned(15, 8));
    s_rules(4) <= std_logic_vector(to_unsigned(150, 8));
    s_rules(5) <= std_logic_vector(to_unsigned(57, 8));

    -- sparse random seed bits, ~1.5% density, a different slice per band
    g_rnd : for b in 0 to 5 generate
        s_rnd_bits(b) <= '1' when unsigned(s_rnd(b * 4 + 9 downto b * 4)) < 15 else '0';
    end generate;

    timing_gen_inst : entity work.video_timing_generator
        port map(
            clk         => clk,
            ref_hsync_n => data_in.hsync_n,
            ref_vsync_n => data_in.vsync_n,
            ref_avid    => data_in.avid,
            timing      => s_timing
        );

    -- per-frame control: flow accumulators, reseed
    p_frame : process(clk)
        variable v_acc : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            s_rnd       <= xorshift32(s_rnd);
            s_rd_reseed <= '0';
            s_tog_prev  <= registers_in(6)(0);
            if registers_in(6)(0) /= s_tog_prev then
                s_reseed_pend <= '1';
            end if;
            if s_timing.vsync_start = '1' then
                for b in 0 to 5 loop
                    v_acc := s_flow_acc(b) + resize(s_flow, 12);
                    if v_acc >= to_unsigned(C_SIZES(b) * 256, 12) then
                        s_flow_acc(b) <= v_acc - to_unsigned(C_SIZES(b) * 256, 12);
                        s_advance(b)  <= '1';
                    else
                        s_flow_acc(b) <= v_acc;
                        s_advance(b)  <= '0';
                    end if;
                end loop;
                s_reseed_frame <= s_reseed_pend;
                s_rd_reseed    <= s_reseed_pend;
                s_reseed_pend  <= '0';
            end if;
        end if;
    end process;

    -- ========================================================================
    -- Reaction-diffusion field
    -- ========================================================================
    rd_inst : entity work.ecotone_rd
        port map(
            clk           => clk,
            i_frame_start => s_timing.vsync_start,
            i_speed       => s_speed,
            i_disturb     => s_disturb,
            i_reseed      => s_rd_reseed,
            i_disp_req    => s_disp_req,
            i_disp_addr   => s_disp_addr,
            o_disp_v      => s_disp_v,
            o_dbg_uv      => open,
            o_busy        => open
        );

    -- Display reads of V: column 0 of the coming line at hsync, then the next
    -- column halfway through each 16-pixel column.
    s_disp_req  <= '1' when s_timing.hsync_start = '1'
                       or (s_valid = '1' and s_dsub = 8) else '0';
    s_disp_addr <= row_base(resize(shift_right(s_y_line + 1, 4), 7))
                       when s_timing.hsync_start = '1'
                   else row_base(resize(shift_right(s_y_line, 4), 7)) + resize(s_dcol + 1, 13);

    p_field_display : process(clk)
    begin
        if rising_edge(clk) then
            s_valid   <= s_timing.avid;
            s_pre_cap <= s_timing.hsync_start;
            s_mid_cap <= '1' when s_valid = '1' and s_dsub = 8 else '0';

            if s_timing.vsync_start = '1' then
                s_y_line <= (others => '1');
            elsif s_timing.avid_start = '1' then
                s_y_line <= s_y_line + 1;
            end if;

            -- the read data is registered once before the band lookup (timing);
            -- both bands are still captured long before they are used
            s_disp_v_r <= s_disp_v;
            s_pre_cap2 <= s_pre_cap;
            s_mid_cap2 <= s_mid_cap;
            if s_pre_cap2 = '1' then
                s_pre_band <= v_to_band(s_disp_v_r);
            end if;
            if s_mid_cap2 = '1' then
                s_next_band <= v_to_band(s_disp_v_r);
            end if;

            if s_timing.avid = '1' then
                if s_d_in_line = '0' then
                    s_d_in_line <= '1';
                    s_dsub <= (others => '0');
                    s_dcol <= (others => '0');
                    s_band <= s_pre_band;
                elsif s_dsub = 15 then
                    s_dsub <= (others => '0');
                    s_dcol <= s_dcol + 1;
                    s_band <= s_next_band;
                else
                    s_dsub <= s_dsub + 1;
                end if;
            else
                s_d_in_line <= '0';
            end if;
        end if;
    end process;

    -- ========================================================================
    -- Automaton bands
    -- ========================================================================
    g_bands : for b in 0 to 5 generate
        band_inst : entity work.ecotone_band
            generic map(G_SIZE => C_SIZES(b))
            port map(
                clk           => clk,
                i_rule        => s_rules(b),
                i_line_start  => s_timing.hsync_start,
                i_frame_start => s_timing.vsync_start,
                i_avid        => s_timing.avid,
                i_avid_start  => s_timing.avid_start,
                i_advance     => s_advance(b),
                i_reseed      => s_reseed_frame,
                i_rnd         => s_rnd_bits(b),
                o_state       => s_states(b)
            );
    end generate;

    -- ========================================================================
    -- Output
    -- ========================================================================
    p_output : process(clk)
        variable v_on : std_logic;
    begin
        if rising_edge(clk) then
            -- stage 2: pick the band under this pixel
            v_on := s_states(to_integer(s_band)) xor s_invert;
            if v_on = '1' then
                s_y2 <= to_unsigned(C_Y_ON, 10);
            else
                s_y2 <= to_unsigned(C_Y_OFF, 10);
            end if;
            -- stage 3
            s_y3 <= s_y2;

            -- sync delay matching the data path
            s_sync(0) <= data_in.field_n & data_in.avid & data_in.vsync_n & data_in.hsync_n;
            for i in 1 to C_PROCESSING_DELAY_CLKS - 1 loop
                s_sync(i) <= s_sync(i - 1);
            end loop;
        end if;
    end process;

    data_out.y       <= std_logic_vector(s_y3) when s_sync(C_PROCESSING_DELAY_CLKS - 1)(2) = '1'
                        else std_logic_vector(to_unsigned(64, 10));
    data_out.u       <= std_logic_vector(to_unsigned(512, 10));
    data_out.v       <= std_logic_vector(to_unsigned(512, 10));
    data_out.avid    <= s_sync(C_PROCESSING_DELAY_CLKS - 1)(2);
    data_out.hsync_n <= s_sync(C_PROCESSING_DELAY_CLKS - 1)(0);
    data_out.vsync_n <= s_sync(C_PROCESSING_DELAY_CLKS - 1)(1);
    data_out.field_n <= s_sync(C_PROCESSING_DELAY_CLKS - 1)(3);

end architecture ecotone;
