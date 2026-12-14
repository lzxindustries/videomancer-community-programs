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
--   Colour (v1.2): Tog 9, 10 and 11 pick one of eight palettes. Mono (all
--   off) is the original white on black. The others give each band its own
--   colour, so the rule domains read as separate colours as they morph.
--
--   Video key (v1.4): the fader is a luma key on the input. Wherever the
--   input is brighter than the key level, the reaction-diffusion field is
--   made a wall, every frame: U = 63, V = 0 (fresh substrate, no reagent), so
--   nothing reacts inside it but it feeds the cells along its edge. While the
--   key is on, the field also switches to the Gray-Scott "mitosis" regime:
--   bubbles that grow, divide and push each other. Together, the bubbles bud
--   off the glowing edges of the keyed shapes, fill the free space and pack up
--   against the shapes, which move when the video moves. The keyed cells are
--   drawn in the palette's shape colour, so the silhouette always reads.
--   A plain black-and-white signal is enough.
--     Fader 0:      key off; the output is exactly the original Ecotone.
--     Fader up:     mitosis regime on; the key level drops from white
--                   (1023 - fader), so more of the picture becomes wall. Up
--                   to ~8 % (key level above white) there are only bubbles.
--   The field is keyed per 16 x 16 cell (one sample per cell, at the centre
--   column of the cell row's first line; the cell row's first line shows the
--   row above). No input pixel reaches the output.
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
-- Pipeline (C_PROCESSING_DELAY_CLKS = 12):
--   c1 : video_timing_generator input register, input luma register
--   c2 : band / field counters (cell states and cell V valid)
--   c3 : (cell V)
--   c4 : band lookup
--   c5 : band select (cell lit / dark)
--   c6 : palette colour (keyed cell: shape colour)
--   c7 .. c12 : output registers (the delay must be a multiple of 4)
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
--   Tog 9  (registers_in(6)(2)) : Palette A  \  palette = C B A: 0 Mono, 1 Prism,
--   Tog 10 (registers_in(6)(3)) : Palette B   > 2 Ember, 3 Reef, 4 Neon, 5 Moss,
--   Tog 11 (registers_in(6)(4)) : Palette C  /  6 Ice, 7 Candy
--   Fader  (registers_in(7))    : Video Key  -- 0 = off; up: bubbles, then the key level drops and keyed cells become walls
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.all;
use work.core_pkg.all;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_config_pkg.all;
use work.ecotone_pkg.all;

architecture ecotone of program_top is

    constant C_PROCESSING_DELAY_CLKS : integer := 12;   -- the config tool wants a multiple of 4

    constant C_Y_ON  : integer := 963;
    constant C_Y_OFF : integer := 32;

    -- palettes: lit colour per palette and band, dark colour per palette; Y U V
    -- (10 bit, BT.709). Each lookup is followed by a mux before its register
    -- so synthesis keeps the tables in logic (the block RAMs are all in use).
    type t_yuv is array(0 to 2) of integer range 0 to 1023;
    type t_pal is array(0 to 63) of t_yuv;
    type t_dark8 is array(0 to 7) of t_yuv;
    type t_six is array(0 to 5) of t_yuv;
    type t_lit is array(1 to 7) of t_six;

    function make_pal return t_pal is
        constant LIT : t_lit := (
            1 => ((382, 385, 875), (657, 185, 696), (809, 150, 370), (691, 649, 105), (402, 808, 463), (432, 743, 842)),   -- Prism
            2 => ((255, 416, 815), (439, 315, 837), (598, 242, 734), (733, 240, 647), (855, 293, 567), (931, 445, 518)),   -- Ember
            3 => ((318, 806, 375), (550, 606, 196), (665, 422, 235), (810, 584, 198), (634, 681, 540), (887, 493, 404)),   -- Reef
            4 => ((320, 661, 915), (334, 846, 394), (784, 115, 329), (532, 254, 777), (302, 864, 699), (747, 570, 68)),   -- Neon
            5 => ((340, 408, 390), (467, 338, 506), (749, 207, 408), (437, 524, 270), (692, 262, 645), (852, 415, 455)),   -- Moss
            6 => ((164, 674, 475), (355, 689, 408), (597, 677, 365), (803, 588, 373), (809, 584, 483), (934, 515, 499)),   -- Ice
            7 => ((576, 568, 748), (822, 456, 276), (871, 260, 557), (643, 676, 563), (720, 392, 655), (753, 615, 349))   -- Candy
        );
        variable r : t_pal;
        variable b : integer;
    begin
        -- lit colours: index = palette * 8 + band
        for i in 0 to 63 loop
            b := i mod 8;
            if b > 5 then b := 5; end if;
            if i / 8 = 0 then
                r(i) := (C_Y_ON, 512, 512);                 -- Mono
            else
                r(i) := LIT(i / 8)(b);
            end if;
        end loop;
        return r;
    end function;
    constant C_PAL : t_pal := make_pal;
    -- dark (background) colour per palette
    constant C_DARK : t_dark8 := ((C_Y_OFF, 512, 512), (32, 512, 512), (98, 493, 547), (95, 543, 492),
                                  (79, 547, 531), (100, 502, 500), (81, 536, 501), (100, 526, 528));
    -- keyed (wall) cells per palette: band 3's colour at half luma, 60 % chroma
    constant C_SHAPE : t_dark8 := ((400, 512, 512), (345, 594, 268), (366, 349, 593), (405, 555, 324),
                                   (266, 357, 671), (218, 519, 367), (401, 558, 429), (321, 610, 543));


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
    signal s_pre_v    : unsigned(5 downto 0) := (others => '0');
    signal s_next_v   : unsigned(5 downto 0) := (others => '0');
    signal s_cell_v   : unsigned(5 downto 0) := (others => '0');   -- V of the cell under the pixel (c2)

    -- video key
    type t_vid is array(1 to 2) of unsigned(9 downto 0);
    signal s_vy       : t_vid := (others => (others => '0'));
    signal s_key_on   : std_logic := '0';
    signal s_key      : unsigned(9 downto 0) := (others => '1');   -- key level
    signal s_pal      : unsigned(2 downto 0) := (others => '0');
    signal s_sample   : std_logic;                                 -- cell sample point (c2)
    signal s_vw_req   : std_logic := '0';
    signal s_vw_addr  : unsigned(12 downto 0) := (others => '0');
    signal s_vw_v     : std_logic_vector(5 downto 0) := (others => '0');
    signal s_vw_wall  : std_logic := '0';
    signal s_kbit     : std_logic;                                 -- this sample is keyed
    signal s_krow     : std_logic_vector(127 downto 0) := (others => '0');   -- key per column, current cell row
    signal s_kidx     : unsigned(6 downto 0) := (others => '0');
    signal s_kpart    : std_logic_vector(7 downto 0) := (others => '0');
    signal s_knext    : std_logic := '0';
    signal s_cell_k   : std_logic := '0';                          -- keyed cell under the pixel (c2)
    signal s_k3, s_k4, s_k5 : std_logic := '0';
    signal s_sum3     : unsigned(6 downto 0) := (others => '0');
    signal s_st3, s_st4 : std_logic_vector(5 downto 0) := (others => '0');
    signal s_band4, s_band5 : unsigned(2 downto 0) := (others => '0');
    signal s_on5, s_on6 : std_logic := '0';
    signal s_py6, s_pu6, s_pv6 : unsigned(9 downto 0) := (others => '0');
    type t_c_pipe is array(7 to 9) of unsigned(9 downto 0);
    signal s_yc, s_uc, s_vc    : t_c_pipe := (others => (others => '0'));
    type t_out_pipe is array(10 to 12) of unsigned(9 downto 0);
    signal s_yo, s_uo, s_vo    : t_out_pipe := (others => (others => '0'));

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
            i_mitosis     => s_key_on,
            i_disp_req    => s_disp_req,
            i_disp_addr   => s_disp_addr,
            o_disp_v      => s_disp_v,
            i_vw_req      => s_vw_req,
            i_vw_addr     => s_vw_addr,
            i_vw_v        => s_vw_v,
            i_vw_wall     => s_vw_wall,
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
                s_pre_v <= s_disp_v_r;
            end if;
            if s_mid_cap2 = '1' then
                s_next_v <= s_disp_v_r;
            end if;

            if s_timing.avid = '1' then
                if s_d_in_line = '0' then
                    s_d_in_line <= '1';
                    s_dsub <= (others => '0');
                    s_dcol <= (others => '0');
                    s_cell_v <= s_pre_v;
                elsif s_dsub = 15 then
                    s_dsub <= (others => '0');
                    s_dcol <= s_dcol + 1;
                    s_cell_v <= s_next_v;
                else
                    s_dsub <= s_dsub + 1;
                end if;
            else
                s_d_in_line <= '0';
            end if;
        end if;
    end process;

    -- ========================================================================
    -- Video key: one luma sample per cell; keyed cells become walls
    -- ========================================================================
    -- sample point: centre column of the first line of each cell row (c2)
    s_sample <= '1' when s_valid = '1' and s_dsub = 8 and s_y_line(3 downto 0) = 0 else '0';

    s_kbit <= '1' when s_key_on = '1' and s_vy(2) >= s_key else '0';

    -- the key: each cell whose sample is at or above the key level is made a
    -- wall (U = 63, V = 0) every frame
    p_vwrite : process(clk)
    begin
        if rising_edge(clk) then
            s_vw_req <= '0';
            if s_sample = '1' and s_kbit = '1' and s_y_line(10 downto 4) < C_ECOTONE_H then
                s_vw_req <= '1';
            end if;
            s_vw_addr <= row_base(s_y_line(10 downto 4)) + resize(s_dcol, 13);
            s_vw_wall <= '1';
            s_vw_v    <= (others => '0');
        end if;
    end process;

    -- the key bits of the current cell row, for drawing the keyed cells: written
    -- at each sample, read one cell ahead in two mux stages
    p_krow : process(clk)
    begin
        if rising_edge(clk) then
            if s_sample = '1' then
                s_krow(to_integer(s_dcol)) <= s_kbit;
            end if;
            s_kidx <= s_dcol + 1;
            for i in 0 to 7 loop
                s_kpart(i) <= s_krow(i * 16 + to_integer(s_kidx(3 downto 0)));
            end loop;
            s_knext <= s_kpart(to_integer(s_kidx(6 downto 4)));
            if s_timing.avid = '1' then
                if s_d_in_line = '0' then
                    s_cell_k <= s_krow(0) and s_key_on;
                elsif s_dsub = 15 then
                    s_cell_k <= s_knext and s_key_on;
                end if;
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
        variable v_sum  : unsigned(5 downto 0);
        variable v_i    : integer range 0 to 63;
    begin
        if rising_edge(clk) then
            -- controls (registered; they change once per line at most)
            -- key level = 1023 - fader; fader 0 = key off
            if unsigned(registers_in(7)) = 0 then
                s_key_on <= '0';
            else
                s_key_on <= '1';
            end if;
            s_key <= not unsigned(registers_in(7));
            s_pal <= unsigned(registers_in(6)(4 downto 2));

            -- c1, c2: input luma (only sampled at the cell sample points)
            s_vy(1) <= unsigned(data_in.y);
            s_vy(2) <= s_vy(1);

            -- c3: cell V
            s_sum3 <= resize(s_cell_v, 7);
            s_st3  <= s_states;
            s_k3   <= s_cell_k;

            -- c4: band lookup
            if s_sum3(6) = '1' then
                v_sum := (others => '1');
            else
                v_sum := s_sum3(5 downto 0);
            end if;
            s_band4 <= v_to_band(v_sum);
            s_st4   <= s_st3;
            s_k4    <= s_k3;

            -- c5: is the band under this pixel lit
            s_on5   <= s_st4(to_integer(s_band4)) xor s_invert;
            s_band5 <= s_band4;
            s_k5    <= s_k4;

            -- c6: palette colour
            v_i := to_integer(s_pal) * 8 + to_integer(s_band5);
            if s_k5 = '1' then
                s_py6 <= to_unsigned(C_SHAPE(to_integer(s_pal))(0), 10);
                s_pu6 <= to_unsigned(C_SHAPE(to_integer(s_pal))(1), 10);
                s_pv6 <= to_unsigned(C_SHAPE(to_integer(s_pal))(2), 10);
            elsif s_on5 = '1' then
                s_py6 <= to_unsigned(C_PAL(v_i)(0), 10);
                s_pu6 <= to_unsigned(C_PAL(v_i)(1), 10);
                s_pv6 <= to_unsigned(C_PAL(v_i)(2), 10);
            else
                s_py6 <= to_unsigned(C_DARK(to_integer(s_pal))(0), 10);
                s_pu6 <= to_unsigned(C_DARK(to_integer(s_pal))(1), 10);
                s_pv6 <= to_unsigned(C_DARK(to_integer(s_pal))(2), 10);
            end if;

            -- c7 .. c12: output registers
            s_yc(7) <= s_py6; s_uc(7) <= s_pu6; s_vc(7) <= s_pv6;
            for i in 8 to 9 loop
                s_yc(i) <= s_yc(i - 1); s_uc(i) <= s_uc(i - 1); s_vc(i) <= s_vc(i - 1);
            end loop;
            s_yo(10) <= s_yc(9); s_uo(10) <= s_uc(9); s_vo(10) <= s_vc(9);
            for i in 11 to 12 loop
                s_yo(i) <= s_yo(i - 1); s_uo(i) <= s_uo(i - 1); s_vo(i) <= s_vo(i - 1);
            end loop;

            -- sync delay matching the data path
            s_sync(0) <= data_in.field_n & data_in.avid & data_in.vsync_n & data_in.hsync_n;
            for i in 1 to C_PROCESSING_DELAY_CLKS - 1 loop
                s_sync(i) <= s_sync(i - 1);
            end loop;
        end if;
    end process;

    data_out.y       <= std_logic_vector(s_yo(12)) when s_sync(C_PROCESSING_DELAY_CLKS - 1)(2) = '1'
                        else std_logic_vector(to_unsigned(64, 10));
    data_out.u       <= std_logic_vector(s_uo(12)) when s_sync(C_PROCESSING_DELAY_CLKS - 1)(2) = '1'
                        else std_logic_vector(to_unsigned(512, 10));
    data_out.v       <= std_logic_vector(s_vo(12)) when s_sync(C_PROCESSING_DELAY_CLKS - 1)(2) = '1'
                        else std_logic_vector(to_unsigned(512, 10));
    data_out.avid    <= s_sync(C_PROCESSING_DELAY_CLKS - 1)(2);
    data_out.hsync_n <= s_sync(C_PROCESSING_DELAY_CLKS - 1)(0);
    data_out.vsync_n <= s_sync(C_PROCESSING_DELAY_CLKS - 1)(1);
    data_out.field_n <= s_sync(C_PROCESSING_DELAY_CLKS - 1)(3);

end architecture ecotone;
