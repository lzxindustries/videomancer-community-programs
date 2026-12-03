-- Videomancer SDK - Open source FPGA-based video effects development kit
-- Copyright (C) 2026 Daniel Haugen
-- File: ribbon.vhd - Ribbon Program for Videomancer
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
--   Ribbon
--
-- Author:
--   Daniel Haugen
--
-- Overview:
--   Scanning-slit frame buffer with zoom feedback. A bar scans across the
--   live picture and prints the slice under it into a 128 x 96 cell buffer
--   (128 x 88 on the SD HDMI, SD Dual and SD Standalone cores, see C_TRIM).
--   Once per field the whole buffer is redrawn from itself, scaled about a
--   centre point and faded, so older slices shrink towards the centre: the
--   picture reads as a ribbon receding into the past. See
--   ribbon_pseudocode.txt for the design and ribbon_model.py for an integer
--   model of this file.
--
--   Buffer: one copy, 12288 cells x 10 bit (Y4, Cb and Cr as sign + 2-bit
--   magnitude) = 30 of the 32 block RAMs. There is no room for a second
--   copy, so the redraw works in place. Zooming out reads each cell from a
--   cell further from the centre, so cells are redrawn from the centre
--   outwards (zooming in: from the edges inwards) and a cell is always read
--   before it is overwritten.
--
--   The zoom is nearest-neighbour. The source position gets a fraction that
--   changes every step (dither), so slow zooms still move: each cell shifts
--   on the right share of steps instead of never.
--
--   The redraw starts at the first blank line after the picture and takes
--   one clock per cell, in vertical blanking. The RAM read port goes to the
--   display while avid is high and to the redraw otherwise.
--
--   Field timing comes from avid, not data_in.field_n (the core feeds a
--   constant '1'). A field starts at the first line after a vertical gap in
--   avid. Standalone sync has one gap per frame in interlaced modes: the
--   field without a gap restarts its rows the same number of lines after
--   vsync as the field with one.
--
-- Resources:
--   Frame RAM 3 x 4096 x 10, 3 x interpolator_u
--   (C_TRIM: 2 x 4096 x 10 + 3072 x 10, 28 block RAMs)
--
-- Pipeline (C_PROCESSING_DELAY_CLKS = 8):
--   1  : input register, beam cell / row counters
--   2  : frame RAM read; slit capture (quantise, bar test)
--   3  : bank select, decode -> wet
--   4-7: interpolator_u wet/dry mix
--   8  : bypass / blanking mux
--
-- Parameters:
--   Pot 1  (registers_in(0))    : Scan Speed   (P1 / 128 cells per field)
--   Pot 2  (registers_in(1))    : Bar Width    (1 + P2 >> 5 cells)
--   Pot 3  (registers_in(2))    : Zoom         (centre = none, CW out, CCW in)
--   Pot 4  (registers_in(3))    : Centre X
--   Pot 5  (registers_in(4))    : Centre Y
--   Pot 6  (registers_in(5))    : Fade         (P6 / 1024 levels per field)
--   Tog 7  (registers_in(6)(0)) : Scan         (Loop / Bounce)
--   Tog 8  (registers_in(6)(1)) : Bar          (Vertical / Horizontal)
--   Tog 9  (registers_in(6)(2)) : Slit         (Fill / Stripe)
--   Tog 10 (registers_in(6)(3)) : Freeze
--   Tog 11 (registers_in(6)(4)) : Bypass
--   Fader  (registers_in(7))    : Mix          (live video .. buffer)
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

architecture ribbon of program_top is

    constant C_PROCESSING_DELAY_CLKS : integer := 8;
    constant C_DRY_MIX_TAP           : integer := 2;   -- dry aligned with wet
    constant C_DRY_OUT_TAP           : integer := 6;   -- dry aligned with mix result

    -- The SD HDMI, SD Dual and SD Standalone cores use 3 or 4 block RAMs
    -- themselves (HD and SD Analog: 1). There the buffer has 88 rows instead
    -- of 96, which frees two: the third RAM bank holds rows 64..87 only.
    constant C_TRIM : boolean := C_ENABLE_SD and not C_ENABLE_ANALOG;
    function sel(c : boolean; a, b : integer) return integer is
    begin
        if c then return a; else return b; end if;
    end function;
    constant C_ROWS : integer := sel(C_TRIM, 88, 96);
    constant C_B2   : integer := (C_ROWS - 64) * 128;   -- cells in the third RAM bank

    -- rows per line, x 65536, rounded
    function ystep(lines : integer) return unsigned is
    begin
        return to_unsigned((C_ROWS * 65536 * 2 / lines + 1) / 2, 16);
    end function;

    -- zoom dither advance per step (golden-ratio-like fractions of 4096)
    constant C_DITHER_X : unsigned(11 downto 0) := to_unsigned(2531, 12);
    constant C_DITHER_Y : unsigned(11 downto 0) := to_unsigned(1597, 12);

    -- 4 x 4 ordered dither, index = y(1:0) & x(1:0)
    type t_bayer is array (0 to 15) of unsigned(3 downto 0);
    constant C_BAYER : t_bayer := (
        x"0", x"8", x"2", x"A",
        x"C", x"4", x"E", x"6",
        x"3", x"B", x"1", x"9",
        x"F", x"7", x"D", x"5");

    function bayer(y, x : unsigned(1 downto 0)) return unsigned is
    begin
        return C_BAYER(to_integer(y & x));
    end function;

    -- chroma: sign + magnitude index, levels 0 / 64 / 192 / 448 either side
    -- of 512, dithered between neighbours with threshold b
    function qchroma(c : std_logic_vector(9 downto 0); b : unsigned(3 downto 0))
        return std_logic_vector is
        variable a : unsigned(9 downto 0);
        variable m : unsigned(1 downto 0);
        variable t : unsigned(9 downto 0);
    begin
        if c(9) = '0' then
            a := 512 - unsigned(c);
        else
            a := unsigned(c) - 512;
        end if;
        if a >= 448 then
            m := "11";
        elsif a >= 192 then
            t := shift_right(a - 192, 4);
            if t(3 downto 0) > b then m := "11"; else m := "10"; end if;
        elsif a >= 64 then
            t := shift_right(a - 64, 3);
            if t(3 downto 0) > b then m := "10"; else m := "01"; end if;
        else
            t := shift_right(a, 2);
            if t(3 downto 0) > b then m := "01"; else m := "00"; end if;
        end if;
        if c(9) = '0' and m /= "00" then
            return '1' & std_logic_vector(m);
        end if;
        return '0' & std_logic_vector(m);
    end function;

    function dchroma(c : std_logic_vector(2 downto 0)) return unsigned is
        variable mag : unsigned(9 downto 0);
    begin
        case c(1 downto 0) is
            when "01"   => mag := to_unsigned(64, 10);
            when "10"   => mag := to_unsigned(192, 10);
            when "11"   => mag := to_unsigned(448, 10);
            when others => mag := to_unsigned(0, 10);
        end case;
        if c(2) = '1' then
            return 512 - mag;
        end if;
        return 512 + mag;
    end function;

    -- one fade step of a chroma field: drop one magnitude level when the
    -- dither product ty is under that level's threshold
    function fchroma(c : std_logic_vector(2 downto 0); ty : unsigned(7 downto 0))
        return std_logic_vector is
        variable m : unsigned(1 downto 0);
    begin
        m := unsigned(c(1 downto 0));
        if (m = 1 and ty < 21) or (m = 2 and ty < 27) or (m = 3 and ty < 54) then
            m := m - 1;
        end if;
        if m = 0 then
            return "000";
        end if;
        return c(2) & std_logic_vector(m);
    end function;

    -- ------------------------------------------------------------------------
    -- Controls
    -- ------------------------------------------------------------------------
    signal s_speed     : unsigned(9 downto 0) := (others => '0');
    signal s_width     : unsigned(5 downto 0) := to_unsigned(1, 6);
    signal s_zin       : std_logic := '0';
    signal s_zfix      : unsigned(12 downto 0) := to_unsigned(4096, 13);
    signal s_cx        : unsigned(6 downto 0) := to_unsigned(64, 7);
    signal s_cy        : unsigned(6 downto 0) := to_unsigned(C_ROWS / 2, 7);
    signal s_fade      : unsigned(9 downto 0) := (others => '0');
    signal s_bounce    : std_logic := '0';
    signal s_horiz     : std_logic := '0';
    signal s_stripe    : std_logic := '0';
    signal s_freeze    : std_logic := '0';
    signal s_bypass    : std_logic := '0';
    signal s_mix       : unsigned(9 downto 0) := (others => '1');
    signal s_interlace : std_logic := '0';
    signal s_step_x    : unsigned(15 downto 0) := to_unsigned(11651, 16);
    signal s_step_y    : unsigned(15 downto 0) := ystep(480);

    -- ------------------------------------------------------------------------
    -- Delay line: video + sync
    -- ------------------------------------------------------------------------
    type t_px is record
        y, u, v : std_logic_vector(9 downto 0);
        avid, hs, vs, fld : std_logic;
    end record;
    constant C_PX0 : t_px := ((others => '0'), (others => '0'), (others => '0'), '0', '1', '1', '1');
    type t_px_arr is array (0 to C_DRY_OUT_TAP) of t_px;
    signal s_d : t_px_arr := (others => C_PX0);

    -- ------------------------------------------------------------------------
    -- Beam position (stage 1, aligned with s_d(0))
    -- ------------------------------------------------------------------------
    signal s1_avid  : std_logic := '0';
    signal s_px     : unsigned(22 downto 0) := (others => '0');   -- cell.frac
    signal s_py     : unsigned(22 downto 0) := (others => '0');   -- row.frac
    signal s1_tick  : std_logic := '0';   -- first pixel of a cell
    signal s1_cap   : std_logic := '0';   -- first line of a row
    alias  s1_cell  : unsigned(6 downto 0) is s_px(22 downto 16);
    alias  s1_row   : unsigned(6 downto 0) is s_py(22 downto 16);

    -- field / vertical gap tracking
    signal s_hs_prev   : std_logic := '1';
    signal s_vs_prev   : std_logic := '1';
    signal s_line_avid : std_logic := '0';   -- avid seen since the last hsync
    signal s_vact      : std_logic := '0';   -- inside the picture
    signal s_newfield  : std_logic := '1';   -- next line is a field's first
    signal s_gapfield  : std_logic := '0';   -- ... and follows a gap
    signal s_await     : std_logic := '0';   -- vsync ended, field not started
    signal s_vl        : unsigned(5 downto 0) := (others => '0');  -- lines since vsync end
    signal s_gap_lines : unsigned(5 downto 0) := (others => '0');
    signal s_gap       : std_logic := '0';   -- pulse: vertical blanking began

    -- ------------------------------------------------------------------------
    -- Frame RAM: 3 banks of 32 rows. Address = row(4:0) & cell, bank = row(6:5)
    -- (C_TRIM: the third bank has 24 rows)
    -- ------------------------------------------------------------------------
    type t_ram is array (0 to 4095) of std_logic_vector(9 downto 0);
    type t_ram_b2 is array (0 to C_B2 - 1) of std_logic_vector(9 downto 0);
    signal s_ram0, s_ram1 : t_ram := (others => (others => '0'));
    signal s_ram2 : t_ram_b2 := (others => (others => '0'));
    signal s_raddr  : unsigned(13 downto 0);
    signal s_rd0, s_rd1, s_rd2 : std_logic_vector(9 downto 0) := (others => '0');
    signal s_rbank  : unsigned(1 downto 0) := (others => '0');
    signal s_rword  : std_logic_vector(9 downto 0);
    signal s_we     : std_logic := '0';
    signal s_waddr  : unsigned(13 downto 0) := (others => '0');
    signal s_wdata  : std_logic_vector(9 downto 0) := (others => '0');

    -- ------------------------------------------------------------------------
    -- Step state (advanced once per vertical blanking)
    -- ------------------------------------------------------------------------
    signal s_phase   : unsigned(14 downto 0) := (others => '0');  -- bar: dir, cell(7), frac(7)
    signal s_adv     : unsigned(3 downto 0) := (others => '0');   -- whole cells moved
    signal s_ditx    : unsigned(11 downto 0) := (others => '0');
    signal s_dity    : unsigned(11 downto 0) := (others => '0');
    signal s_facc    : unsigned(9 downto 0) := (others => '0');
    signal s_fade_ev : std_logic := '0';
    signal s_fn      : unsigned(3 downto 0) := (others => '0');
    signal s_bar     : unsigned(6 downto 0) := (others => '0');   -- leading edge, 0..127
    signal s_by      : unsigned(6 downto 0) := (others => '0');   -- same as a row
    signal s_back    : std_logic := '0';                           -- moving towards 0
    signal s_pos     : unsigned(6 downto 0) := (others => '0');   -- bar on its own axis
    signal s_nbar    : unsigned(6 downto 0) := (others => '0');   -- |bar - centre|
    signal s_away    : std_logic := '0';                           -- moving away from centre
    signal s_shift   : unsigned(3 downto 0) := (others => '0');   -- zoom shift at the bar
    signal s_len     : unsigned(5 downto 0) := to_unsigned(1, 6);  -- cells written per step
    -- settings held for one step
    signal s_ecx, s_ecy : unsigned(6 downto 0) := (others => '0');
    signal s_ezfix   : unsigned(12 downto 0) := to_unsigned(4096, 13);
    signal s_ezin    : std_logic := '0';
    signal s_ehoriz  : std_logic := '0';
    signal s_ebounce : std_logic := '0';

    -- ------------------------------------------------------------------------
    -- Redraw engine
    -- ------------------------------------------------------------------------
    type t_est is (E_IDLE, E_S1, E_S2, E_S3, E_PREP, E_SETUP, E_INIT, E_RUN);
    signal s_est : t_est := E_IDLE;
    signal s_n   : unsigned(6 downto 0) := (others => '0');
    signal s_ppx, s_ppy : unsigned(19 downto 0) := (others => '0');   -- dither + n * zoom
    signal s_xr, s_xl, s_yd, s_yu : unsigned(19 downto 0) := (others => '0');

    -- each axis is walked in two passes (a then b); a pass runs on one side
    -- of the centre from distance d0 to d1
    type t_pass is record
        en   : std_logic;
        neg  : std_logic;                    -- side: 1 = towards 0
        d0   : unsigned(6 downto 0);
        d1   : unsigned(6 downto 0);
        acc  : unsigned(19 downto 0);        -- source distance at d0, x 4096
    end record;
    constant C_PASS0 : t_pass := ('0', '0', (others => '0'), (others => '0'), (others => '0'));
    signal s_xa, s_xb, s_ya, s_yb : t_pass := C_PASS0;

    signal w_xb, w_yb   : std_logic := '0';
    signal w_dx, w_dy   : unsigned(6 downto 0) := (others => '0');
    signal w_ax, w_ay   : unsigned(19 downto 0) := (others => '0');

    signal e1_v, e1_ok  : std_logic := '0';
    signal e1_x, e1_y   : unsigned(6 downto 0) := (others => '0');
    signal e1_sx, e1_sy : unsigned(6 downto 0) := (others => '0');
    signal e2_v, e2_ok  : std_logic := '0';
    signal e2_x, e2_y   : unsigned(6 downto 0) := (others => '0');
    signal e3_v         : std_logic := '0';
    signal e3_x, e3_y   : unsigned(6 downto 0) := (others => '0');
    signal e3_word      : std_logic_vector(9 downto 0) := (others => '0');
    signal e3_t         : unsigned(3 downto 0) := (others => '0');

    -- ------------------------------------------------------------------------
    -- Slit capture
    -- ------------------------------------------------------------------------
    signal s2_tick  : std_logic := '0';   -- first pixel of a cell
    signal s2_hit   : std_logic := '0';   -- ... and that cell is captured
    signal s2_addr  : unsigned(13 downto 0) := (others => '0');
    signal s2_word  : std_logic_vector(9 downto 0) := (others => '0');
    signal s_ov_on  : std_logic := '0';   -- display shows the captured cell
    signal s_ov_word : std_logic_vector(9 downto 0) := (others => '0');
    signal s_sp_v   : std_logic := '0';   -- slit write waiting for the port
    signal s_sp_addr : unsigned(13 downto 0) := (others => '0');
    signal s_sp_word : std_logic_vector(9 downto 0) := (others => '0');

    -- ------------------------------------------------------------------------
    -- Display / output
    -- ------------------------------------------------------------------------
    signal s_wet_y, s_wet_u, s_wet_v : unsigned(9 downto 0) := (others => '0');
    signal s_mix_y, s_mix_u, s_mix_v : unsigned(9 downto 0);
    signal s_out : t_px := C_PX0;

begin

    -- ========================================================================
    -- Controls
    -- ========================================================================
    p_ctrl : process(clk)
        variable v_id : std_logic_vector(3 downto 0);
        variable v_a  : unsigned(9 downto 0);
        variable v_m  : unsigned(9 downto 0);
        variable v_c3 : unsigned(11 downto 0);
        variable v_c11 : unsigned(13 downto 0);
    begin
        if rising_edge(clk) then
            s_speed <= unsigned(registers_in(0));
            s_width <= resize(unsigned(registers_in(1)(9 downto 5)), 6) + 1;

            -- Zoom: distance from the knob centre, a small dead zone, then a
            -- fine half (1/4 slope) and a coarse half. m / 4096 per step.
            if registers_in(2)(9) = '0' then
                v_a := 512 - unsigned(registers_in(2));
            else
                v_a := unsigned(registers_in(2)) - 512;
            end if;
            if v_a < 16 then
                v_m := (others => '0');
            elsif v_a < 272 then
                v_m := shift_right(v_a - 16, 2);
            else
                v_m := v_a - 208;
            end if;
            s_zin <= not registers_in(2)(9);
            if registers_in(2)(9) = '0' then
                s_zfix <= to_unsigned(4096, 13) - resize(v_m, 13);
            else
                s_zfix <= to_unsigned(4096, 13) + resize(v_m, 13);
            end if;

            s_cx <= unsigned(registers_in(3)(9 downto 3));
            if C_TRIM then
                v_c11 := resize(unsigned(registers_in(4)) & "000", 14) + resize(unsigned(registers_in(4)) & '0', 14)
                         + resize(unsigned(registers_in(4)), 14);
                s_cy <= v_c11(13 downto 7);                   -- P * 11 / 128: 0..87
            else
                v_c3 := resize(unsigned(registers_in(4)) & '0', 12) + resize(unsigned(registers_in(4)), 12);
                s_cy <= v_c3(11 downto 5);                    -- P * 3 / 32: 0..95
            end if;
            s_fade   <= unsigned(registers_in(5));
            s_bounce <= registers_in(6)(0);
            s_horiz  <= registers_in(6)(1);
            s_stripe <= registers_in(6)(2);
            s_freeze <= registers_in(6)(3);
            s_bypass <= registers_in(6)(4);
            s_mix    <= unsigned(registers_in(7));

            -- cells per pixel and rows per line, x 65536
            --   step_x = 128 * 65536 / width, step_y = rows * 65536 / lines per field
            v_id := registers_in(8)(3 downto 0);
            s_interlace <= '0';
            if v_id = C_NTSC then
                s_step_x <= to_unsigned(11651, 16); s_step_y <= ystep(240);   -- 720 x 240
                s_interlace <= '1';
            elsif v_id = C_PAL then
                s_step_x <= to_unsigned(11651, 16); s_step_y <= ystep(288);   -- 720 x 288
                s_interlace <= '1';
            elsif v_id = C_480P then
                s_step_x <= to_unsigned(11651, 16); s_step_y <= ystep(480);   -- 720 x 480
            elsif v_id = C_576P then
                s_step_x <= to_unsigned(11651, 16); s_step_y <= ystep(576);   -- 720 x 576
            elsif v_id = C_720P60 or v_id = C_720P5994 or v_id = C_720P50 then
                s_step_x <= to_unsigned(6554, 16);  s_step_y <= ystep(720);    -- 1280 x 720
            elsif v_id = C_1080I60 or v_id = C_1080I5994 or v_id = C_1080I50 then
                s_step_x <= to_unsigned(4369, 16);  s_step_y <= ystep(540);   -- 1920 x 540
                s_interlace <= '1';
            else
                s_step_x <= to_unsigned(4369, 16);  s_step_y <= ystep(1080);    -- 1920 x 1080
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
            for i in 1 to C_DRY_OUT_TAP loop
                s_d(i) <= s_d(i - 1);
            end loop;
        end if;
    end process p_delay;

    -- ========================================================================
    -- Stage 1: beam cell / row, field and vertical-gap tracking
    -- ========================================================================
    p_beam : process(clk)
        variable v_px : unsigned(23 downto 0);
        variable v_py : unsigned(23 downto 0);
        variable v_vl : unsigned(5 downto 0);
        variable v_in : boolean;
    begin
        if rising_edge(clk) then
            s1_avid   <= data_in.avid;
            s_hs_prev <= data_in.hsync_n;
            s_vs_prev <= data_in.vsync_n;
            s_gap     <= '0';
            s1_tick   <= '0';

            if data_in.avid = '1' then
                s_line_avid <= '1';
            end if;

            -- start of hsync: was the line just ended a picture line?
            if s_hs_prev = '1' and data_in.hsync_n = '0' then
                s_line_avid <= '0';
                v_vl := s_vl;
                if s_vl /= 63 then
                    v_vl := s_vl + 1;
                end if;
                s_vl <= v_vl;
                if s_line_avid = '1' then
                    s_vact <= '1';
                elsif s_vact = '1' then
                    -- first blank line: vertical blanking began
                    s_vact     <= '0';
                    s_newfield <= '1';
                    s_gapfield <= '1';
                    s_gap      <= '1';
                end if;
                -- interlaced field with no gap before it: start its rows as
                -- many lines after vsync as the gapped field starts
                if s_await = '1' and s_vact = '1' and s_line_avid = '1'
                   and s_newfield = '0' and v_vl >= s_gap_lines then
                    s_newfield <= '1';
                    s_await    <= '0';
                end if;
            end if;

            -- end of vsync
            if s_vs_prev = '0' and data_in.vsync_n = '1' then
                s_vl    <= (others => '0');
                s_await <= s_interlace;
            end if;

            if data_in.avid = '1' then
                if s1_avid = '0' then
                    -- line start
                    s_px    <= (others => '0');
                    s1_tick <= '1';
                    if s_newfield = '1' then
                        s_py       <= (others => '0');
                        s1_cap     <= '1';
                        s_newfield <= '0';
                        s_await    <= '0';
                        if s_gapfield = '1' then
                            s_gap_lines <= s_vl;
                            s_gapfield  <= '0';
                        end if;
                    else
                        v_py := ('0' & s_py) + s_step_y;
                        s1_cap <= '0';
                        if C_TRIM then
                            v_in := v_py(23 downto 16) < C_ROWS;
                        else
                            v_in := not (v_py(23) = '1' or v_py(22 downto 21) = "11");   -- < 96
                        end if;
                        if v_in then
                            s_py <= v_py(22 downto 0);
                            if v_py(22 downto 16) /= s_py(22 downto 16) then
                                s1_cap <= '1';
                            end if;
                        end if;
                    end if;
                else
                    v_px := ('0' & s_px) + s_step_x;
                    if v_px(23) = '0' then                                           -- < 128
                        s_px <= v_px(22 downto 0);
                        if v_px(22 downto 16) /= s_px(22 downto 16) then
                            s1_tick <= '1';
                        end if;
                    end if;
                end if;
            end if;
        end if;
    end process p_beam;

    -- ========================================================================
    -- Frame RAM. The read port serves the display while the beam is in the
    -- picture and the redraw engine otherwise.
    -- ========================================================================
    s_raddr <= (s1_row & s1_cell) when s1_avid = '1' else (e1_sy & e1_sx);

    p_ram : process(clk)
    begin
        if rising_edge(clk) then
            if s_we = '1' and s_waddr(13 downto 12) = "00" then
                s_ram0(to_integer(s_waddr(11 downto 0))) <= s_wdata;
            end if;
            if s_we = '1' and s_waddr(13 downto 12) = "01" then
                s_ram1(to_integer(s_waddr(11 downto 0))) <= s_wdata;
            end if;
            if s_we = '1' and s_waddr(13 downto 12) = "10" then
                s_ram2(to_integer(s_waddr(11 downto 0))) <= s_wdata;
            end if;
            s_rd0   <= s_ram0(to_integer(s_raddr(11 downto 0)));
            s_rd1   <= s_ram1(to_integer(s_raddr(11 downto 0)));
            if C_TRIM then
                -- the redraw can ask for a source row past the last (its
                -- data is not used): keep the address inside the bank
                if s_raddr(11 downto 7) < C_ROWS - 64 then
                    s_rd2 <= s_ram2(to_integer(s_raddr(11 downto 0)));
                end if;
            else
                s_rd2 <= s_ram2(to_integer(s_raddr(11 downto 0)));
            end if;
            s_rbank <= s_raddr(13 downto 12);
        end if;
    end process p_ram;

    s_rword <= s_rd0 when s_rbank = "00" else
               s_rd1 when s_rbank = "01" else
               s_rd2;

    -- ========================================================================
    -- Step + redraw engine
    --
    --   gap pulse : advance bar, dither, fade
    --   S1..S3    : bar position, its distance from the centre
    --   PREP      : 128 clocks, pp = dither + n * zoom for n = 0..127. Gives
    --               the source distance at the far end of each pass (needed
    --               when walking inwards) and the zoom shift at the bar.
    --   SETUP/INIT: pass tables, walker start
    --   RUN       : one cell per clock while the beam is outside the picture
    -- ========================================================================
    p_engine : process(clk)
        variable v_sum  : unsigned(10 downto 0);
        variable v_f    : unsigned(10 downto 0);
        variable v_b3   : unsigned(8 downto 0);
        variable v_b11  : unsigned(10 downto 0);
        variable v_pos  : unsigned(6 downto 0);
        variable v_ctr  : unsigned(6 downto 0);
        variable v_pp   : unsigned(19 downto 0);
        variable v_i    : unsigned(7 downto 0);
        variable v_sh   : unsigned(7 downto 0);
        variable v_len  : unsigned(5 downto 0);
        variable v_x    : t_pass;
        variable v_y    : t_pass;
        variable v_s    : signed(9 downto 0);
        variable v_ok   : std_logic;
        variable v_rowdone : boolean;
    begin
        if rising_edge(clk) then
            e1_v <= '0';

            case s_est is
                when E_IDLE =>
                    null;

                when E_S1 =>
                    if s_ebounce = '1' and s_phase(14) = '1' then
                        s_bar  <= 127 - s_phase(13 downto 7);
                        s_back <= '1';
                    else
                        s_bar  <= s_phase(13 downto 7);
                        s_back <= '0';
                    end if;
                    s_est <= E_S2;

                when E_S2 =>
                    if C_TRIM then
                        v_b11 := resize(s_bar & "000", 11) + resize(s_bar & '0', 11) + resize(s_bar, 11);
                        s_by <= v_b11(10 downto 4);              -- bar * 11 / 16
                    else
                        v_b3 := resize(s_bar & '0', 9) + resize(s_bar, 9);
                        s_by <= v_b3(8 downto 2);                -- bar * 3 / 4
                    end if;
                    s_est <= E_S3;

                when E_S3 =>
                    if s_ehoriz = '1' then
                        v_pos := s_by;  v_ctr := s_ecy;
                    else
                        v_pos := s_bar; v_ctr := s_ecx;
                    end if;
                    s_pos <= v_pos;
                    s_away <= '0';
                    if v_pos < v_ctr then
                        s_nbar <= v_ctr - v_pos;
                        s_away <= s_back;
                    elsif v_pos > v_ctr then
                        s_nbar <= v_pos - v_ctr;
                        s_away <= not s_back;
                    else
                        s_nbar <= (others => '0');
                    end if;
                    s_n   <= (others => '0');
                    s_ppx <= resize(s_ditx, 20);
                    s_ppy <= resize(s_dity, 20);
                    s_est <= E_PREP;

                when E_PREP =>
                    if s_n = 127 - s_ecx then s_xr <= s_ppx; end if;
                    if s_n = s_ecx       then s_xl <= s_ppx; end if;
                    if s_n = (C_ROWS - 1) - s_ecy then s_yd <= s_ppy; end if;
                    if s_n = s_ecy       then s_yu <= s_ppy; end if;
                    if s_n = s_nbar then
                        if s_ehoriz = '1' then v_pp := s_ppy; else v_pp := s_ppx; end if;
                        v_i := v_pp(19 downto 12);
                        if s_ezin = '1' then
                            v_sh := resize(s_n, 8) - v_i;
                        else
                            v_sh := v_i - resize(s_n, 8);
                        end if;
                        s_shift <= v_sh(3 downto 0);
                    end if;
                    s_ppx <= s_ppx + s_ezfix;
                    s_ppy <= s_ppy + s_ezfix;
                    s_n   <= s_n + 1;
                    if s_n = 127 then
                        s_est <= E_SETUP;
                    end if;

                when E_SETUP =>
                    -- cells the bar writes this step. Fill adds the cells it
                    -- passed over and the cells the zoom moved the last slice.
                    v_len := s_width;
                    if s_stripe = '0' then
                        if s_adv > 1 then
                            v_len := v_len + resize(s_adv - 1, 6);
                        end if;
                        if s_away /= s_ezin then
                            v_len := v_len + resize(s_shift, 6);
                        end if;
                    end if;
                    s_len <= v_len;

                    if s_ezin = '0' then
                        -- outwards: centre column / row first
                        s_xa <= ('1', '0', to_unsigned(0, 7), 127 - s_ecx, resize(s_ditx, 20));
                        s_xb <= ('1', '1', to_unsigned(1, 7), s_ecx, resize(s_ditx, 20) + s_ezfix);
                        s_ya <= ('1', '0', to_unsigned(0, 7), (C_ROWS - 1) - s_ecy, resize(s_dity, 20));
                        s_yb <= ('1', '1', to_unsigned(1, 7), s_ecy, resize(s_dity, 20) + s_ezfix);
                        if s_ecx = 0 then s_xb.en <= '0'; end if;
                        if s_ecy = 0 then s_yb.en <= '0'; end if;
                    else
                        -- inwards: centre column / row last
                        s_xa <= ('1', '1', s_ecx, to_unsigned(1, 7), s_xl);
                        s_xb <= ('1', '0', 127 - s_ecx, to_unsigned(0, 7), s_xr);
                        s_ya <= ('1', '1', s_ecy, to_unsigned(1, 7), s_yu);
                        s_yb <= ('1', '0', (C_ROWS - 1) - s_ecy, to_unsigned(0, 7), s_yd);
                        if s_ecx = 0 then s_xa.en <= '0'; end if;
                        if s_ecy = 0 then s_ya.en <= '0'; end if;
                    end if;
                    s_est <= E_INIT;

                when E_INIT =>
                    if s_xa.en = '1' then
                        w_xb <= '0'; w_dx <= s_xa.d0; w_ax <= s_xa.acc;
                    else
                        w_xb <= '1'; w_dx <= s_xb.d0; w_ax <= s_xb.acc;
                    end if;
                    if s_ya.en = '1' then
                        w_yb <= '0'; w_dy <= s_ya.d0; w_ay <= s_ya.acc;
                    else
                        w_yb <= '1'; w_dy <= s_yb.d0; w_ay <= s_yb.acc;
                    end if;
                    s_est <= E_RUN;

                when E_RUN =>
                    if data_in.avid = '0' then
                        if w_xb = '0' then v_x := s_xa; else v_x := s_xb; end if;
                        if w_yb = '0' then v_y := s_ya; else v_y := s_yb; end if;

                        -- issue this cell: target and source
                        e1_v <= '1';
                        v_ok := '1';
                        if v_x.neg = '1' then
                            e1_x <= s_ecx - w_dx;
                            v_s  := signed(resize(s_ecx, 10)) - signed(resize(w_ax(19 downto 12), 10));
                        else
                            e1_x <= s_ecx + w_dx;
                            v_s  := signed(resize(s_ecx, 10)) + signed(resize(w_ax(19 downto 12), 10));
                        end if;
                        e1_sx <= unsigned(v_s(6 downto 0));
                        if v_s(9 downto 7) /= "000" then                             -- outside 0..127
                            v_ok := '0';
                        end if;
                        if v_y.neg = '1' then
                            e1_y <= s_ecy - w_dy;
                            v_s  := signed(resize(s_ecy, 10)) - signed(resize(w_ay(19 downto 12), 10));
                        else
                            e1_y <= s_ecy + w_dy;
                            v_s  := signed(resize(s_ecy, 10)) + signed(resize(w_ay(19 downto 12), 10));
                        end if;
                        e1_sy <= unsigned(v_s(6 downto 0));
                        if C_TRIM then
                            if v_s < 0 or v_s >= C_ROWS then
                                v_ok := '0';
                            end if;
                        elsif v_s(9 downto 7) /= "000" or v_s(6 downto 5) = "11" then   -- outside 0..95
                            v_ok := '0';
                        end if;
                        e1_ok <= v_ok;

                        -- next cell
                        v_rowdone := false;
                        if w_dx /= v_x.d1 then
                            if s_ezin = '1' then
                                w_dx <= w_dx - 1; w_ax <= w_ax - s_ezfix;
                            else
                                w_dx <= w_dx + 1; w_ax <= w_ax + s_ezfix;
                            end if;
                        elsif w_xb = '0' and s_xb.en = '1' then
                            w_xb <= '1'; w_dx <= s_xb.d0; w_ax <= s_xb.acc;
                        else
                            v_rowdone := true;
                        end if;
                        if v_rowdone then
                            if s_xa.en = '1' then
                                w_xb <= '0'; w_dx <= s_xa.d0; w_ax <= s_xa.acc;
                            else
                                w_xb <= '1'; w_dx <= s_xb.d0; w_ax <= s_xb.acc;
                            end if;
                            if w_dy /= v_y.d1 then
                                if s_ezin = '1' then
                                    w_dy <= w_dy - 1; w_ay <= w_ay - s_ezfix;
                                else
                                    w_dy <= w_dy + 1; w_ay <= w_ay + s_ezfix;
                                end if;
                            elsif w_yb = '0' and s_yb.en = '1' then
                                w_yb <= '1'; w_dy <= s_yb.d0; w_ay <= s_yb.acc;
                            else
                                s_est <= E_IDLE;
                            end if;
                        end if;
                    end if;
            end case;

            -- vertical blanking began: one step
            if s_gap = '1' and s_freeze = '0' then
                v_sum := resize(s_phase(6 downto 0), 11) + resize(s_speed, 11);
                s_adv   <= v_sum(10 downto 7);
                s_phase <= s_phase + resize(s_speed, 15);
                s_ditx  <= s_ditx + C_DITHER_X;
                s_dity  <= s_dity + C_DITHER_Y;
                v_f := resize(s_facc, 11) + resize(s_fade, 11);
                s_facc    <= v_f(9 downto 0);
                s_fade_ev <= v_f(10);
                if v_f(10) = '1' then
                    s_fn <= s_fn + 1;
                end if;
                s_ecx     <= s_cx;
                s_ecy     <= s_cy;
                s_ezfix   <= s_zfix;
                s_ezin    <= s_zin;
                s_ehoriz  <= s_horiz;
                s_ebounce <= s_bounce;
                s_est     <= E_S1;
            end if;
        end if;
    end process p_engine;

    -- ========================================================================
    -- Redraw data path: RAM data -> fade -> write. Also the slit write, which
    -- waits whenever the redraw has the write port.
    -- ========================================================================
    p_redraw : process(clk)
        variable v_yv : unsigned(3 downto 0);
        variable v_ty : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            -- RAM read in flight
            e2_v <= e1_v; e2_ok <= e1_ok; e2_x <= e1_x; e2_y <= e1_y;
            -- RAM data: a source outside the buffer is black
            e3_v <= e2_v; e3_x <= e2_x; e3_y <= e2_y;
            if e2_ok = '1' then
                e3_word <= s_rword;
            else
                e3_word <= (others => '0');
            end if;
            e3_t <= bayer(e2_y(1 downto 0), e2_x(1 downto 0)) + s_fn;

            s_we <= '0';
            if e3_v = '1' then
                s_we    <= '1';
                s_waddr <= e3_y & e3_x;
                v_yv := unsigned(e3_word(9 downto 6));
                v_ty := e3_t * v_yv;
                if v_yv = 0 then
                    s_wdata <= (others => '0');
                elsif s_fade_ev = '0' then
                    s_wdata <= e3_word;
                elsif v_yv = 1 then
                    s_wdata <= (others => '0');
                else
                    -- luma down one level; chroma follows at random so the
                    -- colour fades towards black
                    s_wdata <= std_logic_vector(v_yv - 1)
                               & fchroma(e3_word(5 downto 3), v_ty)
                               & fchroma(e3_word(2 downto 0), v_ty);
                end if;
            elsif s_sp_v = '1' then
                s_we    <= '1';
                s_waddr <= s_sp_addr;
                s_wdata <= s_sp_word;
                s_sp_v  <= '0';
            end if;

            if s2_hit = '1' then
                s_sp_v    <= '1';
                s_sp_addr <= s2_addr;
                s_sp_word <= s2_word;
            end if;
        end if;
    end process p_redraw;

    -- ========================================================================
    -- Stage 2: slit capture. The first pixel of each cell on the first line
    -- of each row is quantised (ordered dither) and, if the cell is under the
    -- bar, written to the buffer. The bar trails behind its leading edge
    -- s_pos for s_len cells.
    -- ========================================================================
    p_capture : process(clk)
        variable v_coord : unsigned(6 downto 0);
        variable v_d     : signed(8 downto 0);
        variable v_in    : std_logic;
        variable v_sy    : unsigned(10 downto 0);
        variable v_y4    : std_logic_vector(3 downto 0);
    begin
        if rising_edge(clk) then
            if s_ehoriz = '1' then v_coord := s1_row; else v_coord := s1_cell; end if;
            v_d := signed(resize(s_pos, 9)) - signed(resize(v_coord, 9));
            if s_back = '1' then
                v_d := -v_d;
            end if;
            v_in := '1';
            if v_d < 0 then
                if s_ebounce = '1' then
                    v_in := '0';
                elsif s_ehoriz = '1' then
                    v_d := v_d + C_ROWS;
                else
                    v_d := v_d + 128;
                end if;
            end if;
            if v_d >= signed(resize(s_len, 9)) then
                v_in := '0';
            end if;
            s2_tick <= s1_tick and s1_avid;
            s2_hit  <= s1_tick and s1_avid and s1_cap and v_in and not s_freeze;
            s2_addr <= s1_row & s1_cell;

            v_sy := resize(unsigned(s_d(0).y), 11)
                    + resize(bayer(s1_row(1 downto 0), s1_cell(1 downto 0)) & "00", 11);
            if v_sy(10) = '1' then
                v_y4 := "1111";
            else
                v_y4 := std_logic_vector(v_sy(9 downto 6));
            end if;
            s2_word <= v_y4
                       & qchroma(s_d(0).u, bayer(s1_row(1 downto 0), s1_cell(1 downto 0) + 2))
                       & qchroma(s_d(0).v, bayer(s1_row(1 downto 0) + 2, s1_cell(1 downto 0)));
        end if;
    end process p_capture;

    -- ========================================================================
    -- Stage 3: decode the displayed cell -> wet. A cell captured on this line
    -- is shown from the capture itself: its RAM write lands a few pixels
    -- later, and the line would otherwise show the previous field's slice.
    -- ========================================================================
    p_wet : process(clk)
        variable v_w : std_logic_vector(9 downto 0);
    begin
        if rising_edge(clk) then
            v_w := s_rword;
            if s2_hit = '1' then
                v_w := s2_word;
                s_ov_on   <= '1';
                s_ov_word <= s2_word;
            elsif s2_tick = '1' then
                s_ov_on <= '0';
            elsif s_ov_on = '1' then
                v_w := s_ov_word;
            end if;
            s_wet_y <= unsigned(v_w(9 downto 6)) & unsigned(v_w(9 downto 6)) & unsigned(v_w(9 downto 8));
            s_wet_u <= dchroma(v_w(5 downto 3));
            s_wet_v <= dchroma(v_w(2 downto 0));
        end if;
    end process p_wet;

    -- ========================================================================
    -- Stages 4-7: wet/dry mix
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
    -- Stage 8: bypass / blanking mux
    -- ========================================================================
    p_out : process(clk)
    begin
        if rising_edge(clk) then
            s_out <= s_d(C_DRY_OUT_TAP);
            if s_bypass = '0' and s_d(C_DRY_OUT_TAP).avid = '1' then
                s_out.y <= std_logic_vector(s_mix_y);
                s_out.u <= std_logic_vector(s_mix_u);
                s_out.v <= std_logic_vector(s_mix_v);
            end if;
        end if;
    end process p_out;

    data_out.y       <= s_out.y;
    data_out.u       <= s_out.u;
    data_out.v       <= s_out.v;
    data_out.avid    <= s_out.avid;
    data_out.hsync_n <= s_out.hs;
    data_out.vsync_n <= s_out.vs;
    data_out.field_n <= s_out.fld;

end architecture ribbon;
