-- Videomancer SDK - Open source FPGA-based video effects development kit
-- Copyright (C) 2026 Daniel Haugen
-- File: ca_common.vhd - shared blocks for the CA program family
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
-- Description:
--   Lives at programs/danyel/ and is symlinked into each CA program dir.
--   The file name sorts before every ca_<program>.vhd, so it is analysed
--   first.
--
--   ca_hsv2yuv: pipelined HSV -> YUV (BT.601 full range, 10-bit) used to
--   build small palettes during horizontal blanking. One result per clock,
--   7 clocks latency. A tag rides along so the caller knows which palette
--   entry each result belongs to. Output order follows the SDK colorbars:
--   u = Cb, v = Cr.
--
-- Pipeline:
--   1: h*6 -> sector, fraction
--   2: s*f, s*(1-f)
--   3: p = v(1-s), q = v(1-sf), t = v(1-s(1-f))
--   4: sector select -> r, g, b (8 bit)
--   5: constant products
--   6: sums
--   7: scale to 10 bit, offset chroma
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity ca_hsv2yuv is
    generic (
        G_RGB : boolean := false   -- true: o_y / o_u / o_v carry G / B / R (RGB core)
    );
    port (
        clk     : in  std_logic;
        i_valid : in  std_logic;
        i_tag   : in  unsigned(3 downto 0);
        i_h     : in  unsigned(9 downto 0);  -- 0..1023 = 0..360 degrees
        i_s     : in  unsigned(7 downto 0);  -- 0..255
        i_v     : in  unsigned(7 downto 0);  -- 0..255
        o_valid : out std_logic;
        o_tag   : out unsigned(3 downto 0);
        o_y     : out unsigned(9 downto 0);
        o_u     : out unsigned(9 downto 0);  -- Cb
        o_v     : out unsigned(9 downto 0)   -- Cr
    );
end entity ca_hsv2yuv;

architecture rtl of ca_hsv2yuv is
    constant C_STAGES : integer := 7;
    type t_tag_pipe is array (1 to C_STAGES) of unsigned(3 downto 0);
    signal s_tag : t_tag_pipe := (others => (others => '0'));
    signal s_vld : std_logic_vector(1 to C_STAGES) := (others => '0');

    signal s1_sec : unsigned(2 downto 0) := (others => '0');
    signal s1_f   : unsigned(9 downto 0) := (others => '0');
    signal s1_s   : unsigned(7 downto 0) := (others => '0');
    signal s1_v   : unsigned(7 downto 0) := (others => '0');

    signal s2_sec : unsigned(2 downto 0) := (others => '0');
    signal s2_s   : unsigned(7 downto 0) := (others => '0');
    signal s2_v   : unsigned(7 downto 0) := (others => '0');
    signal s2_sf  : unsigned(7 downto 0) := (others => '0');
    signal s2_s1f : unsigned(7 downto 0) := (others => '0');

    signal s3_sec : unsigned(2 downto 0) := (others => '0');
    signal s3_v   : unsigned(7 downto 0) := (others => '0');
    signal s3_p   : unsigned(7 downto 0) := (others => '0');
    signal s3_q   : unsigned(7 downto 0) := (others => '0');
    signal s3_t   : unsigned(7 downto 0) := (others => '0');

    signal s4_r   : unsigned(7 downto 0) := (others => '0');
    signal s4_g   : unsigned(7 downto 0) := (others => '0');
    signal s4_b   : unsigned(7 downto 0) := (others => '0');

    signal s5_yr, s5_yg, s5_yb : signed(17 downto 0) := (others => '0');
    signal s5_ur, s5_ug, s5_ub : signed(17 downto 0) := (others => '0');
    signal s5_vr, s5_vg, s5_vb : signed(17 downto 0) := (others => '0');

    signal s6_y, s6_u, s6_v : signed(17 downto 0) := (others => '0');
    signal s5_r, s5_g, s5_b, s6_r, s6_g, s6_b : unsigned(7 downto 0) := (others => '0');

    signal s7_y, s7_u, s7_v : unsigned(9 downto 0) := (others => '0');

    function cmul(x : unsigned(7 downto 0); k : integer) return signed is
    begin
        return resize(signed('0' & x) * to_signed(k, 9), 18);
    end function;
begin

    p_pipe : process(clk)
        variable v_h6 : unsigned(12 downto 0);
        variable v_m  : unsigned(17 downto 0);
        variable v_pp : unsigned(15 downto 0);
        variable v_c  : signed(17 downto 0);
    begin
        if rising_edge(clk) then
            -- 1: sector and fraction
            v_h6   := shift_left(resize(i_h, 13), 2) + shift_left(resize(i_h, 13), 1);
            s1_sec <= v_h6(12 downto 10);
            s1_f   <= v_h6(9 downto 0);
            s1_s   <= i_s;
            s1_v   <= i_v;

            -- 2: saturation times fraction
            v_m    := s1_s * s1_f;
            s2_sf  <= v_m(17 downto 10);
            v_m    := s1_s * (to_unsigned(1023, 10) - s1_f);
            s2_s1f <= v_m(17 downto 10);
            s2_sec <= s1_sec;
            s2_s   <= s1_s;
            s2_v   <= s1_v;

            -- 3: p, q, t
            v_pp   := s2_v * (to_unsigned(255, 8) - s2_s);
            s3_p   <= v_pp(15 downto 8);
            v_pp   := s2_v * (to_unsigned(255, 8) - s2_sf);
            s3_q   <= v_pp(15 downto 8);
            v_pp   := s2_v * (to_unsigned(255, 8) - s2_s1f);
            s3_t   <= v_pp(15 downto 8);
            s3_v   <= s2_v;
            s3_sec <= s2_sec;

            -- 4: sector select
            case to_integer(s3_sec) is
                when 0      => s4_r <= s3_v; s4_g <= s3_t; s4_b <= s3_p;
                when 1      => s4_r <= s3_q; s4_g <= s3_v; s4_b <= s3_p;
                when 2      => s4_r <= s3_p; s4_g <= s3_v; s4_b <= s3_t;
                when 3      => s4_r <= s3_p; s4_g <= s3_q; s4_b <= s3_v;
                when 4      => s4_r <= s3_t; s4_g <= s3_p; s4_b <= s3_v;
                when others => s4_r <= s3_v; s4_g <= s3_p; s4_b <= s3_q;
            end case;

            -- 5: BT.601 full-range constant products (x256)
            s5_yr <= cmul(s4_r, 77);   s5_yg <= cmul(s4_g, 150);  s5_yb <= cmul(s4_b, 29);
            s5_ur <= cmul(s4_r, -43);  s5_ug <= cmul(s4_g, -85);  s5_ub <= cmul(s4_b, 128);
            s5_vr <= cmul(s4_r, 128);  s5_vg <= cmul(s4_g, -107); s5_vb <= cmul(s4_b, -21);

            -- RGB passes alongside (for G_RGB)
            s5_r <= s4_r; s5_g <= s4_g; s5_b <= s4_b;
            s6_r <= s5_r; s6_g <= s5_g; s6_b <= s5_b;

            -- 6: sums
            s6_y <= s5_yr + s5_yg + s5_yb;
            s6_u <= s5_ur + s5_ug + s5_ub;
            s6_v <= s5_vr + s5_vg + s5_vb;

            -- 7: scale to 10 bit (x256 -> /64 gives x4), offset chroma
            -- slice, not resize: signed resize keeps the sign bit and would
            -- wrap every value >= 512
            s7_y <= unsigned(s6_y(15 downto 6));
            v_c  := shift_right(s6_u, 6) + 512;
            s7_u <= unsigned(v_c(9 downto 0));
            v_c  := shift_right(s6_v, 6) + 512;
            s7_v <= unsigned(v_c(9 downto 0));
            if G_RGB then
                -- 8 -> 10 bit by repeating the top bits
                s7_y <= s6_g & s6_g(7 downto 6);
                s7_u <= s6_b & s6_b(7 downto 6);
                s7_v <= s6_r & s6_r(7 downto 6);
            end if;

            s_vld(1) <= i_valid;
            s_tag(1) <= i_tag;
            for i in 2 to C_STAGES loop
                s_vld(i) <= s_vld(i - 1);
                s_tag(i) <= s_tag(i - 1);
            end loop;
        end if;
    end process p_pipe;

    o_valid <= s_vld(C_STAGES);
    o_tag   <= s_tag(C_STAGES);
    o_y     <= s7_y;
    o_u     <= s7_u;
    o_v     <= s7_v;

end architecture rtl;

--------------------------------------------------------------------------------
-- ca_hsv_seq: small sequential HSV -> YUV palette builder.
--   One 10 x 10 multiplier, 16 clocks per entry, cycles through entries
--   0..G_N-1 forever. o_idx is the NEXT entry to start (it advances 5
--   clocks before the entry's first clock); the caller drives i_h / i_s /
--   i_v for o_idx, combinationally or through up to 4 register stages.
--   o_valid pulses with o_widx when an entry's Y/U/V are ready.
--   Same maths and output order (u = Cb, v = Cr) as ca_hsv2yuv.
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity ca_hsv_seq is
    generic (
        G_N   : integer := 16;
        G_RGB : boolean := false   -- true: o_y / o_u / o_v carry G / B / R (RGB core)
    );
    port (
        clk     : in  std_logic;
        o_idx   : out unsigned(3 downto 0);
        i_h     : in  unsigned(9 downto 0);
        i_s     : in  unsigned(7 downto 0);
        i_v     : in  unsigned(7 downto 0);
        o_valid : out std_logic;
        o_widx  : out unsigned(3 downto 0);
        o_y     : out unsigned(9 downto 0);
        o_u     : out unsigned(9 downto 0);
        o_v     : out unsigned(9 downto 0)
    );
end entity ca_hsv_seq;

architecture rtl of ca_hsv_seq is
    signal s_idx  : unsigned(3 downto 0) := (others => '0');
    signal s_step : unsigned(3 downto 0) := (others => '0');
    signal s_s, s_v       : unsigned(7 downto 0) := (others => '0');
    signal s_sec          : unsigned(2 downto 0) := (others => '0');
    signal s_f            : unsigned(9 downto 0) := (others => '0');
    signal s_sf, s_s1f    : unsigned(7 downto 0) := (others => '0');
    signal s_p, s_q, s_t  : unsigned(7 downto 0) := (others => '0');
    signal s_r, s_g, s_b  : unsigned(7 downto 0) := (others => '0');
    signal s_ma, s_mb     : unsigned(9 downto 0) := (others => '0');
    signal s_prod         : unsigned(19 downto 0) := (others => '0');
    signal s_ay, s_au, s_av : signed(19 downto 0) := (others => '0');
    signal s_valid : std_logic := '0';
    signal s_widx  : unsigned(3 downto 0) := (others => '0');
    signal s_oy, s_ou, s_ov : unsigned(9 downto 0) := (others => '0');
begin
    o_idx   <= s_idx;
    o_valid <= s_valid;
    o_widx  <= s_widx;
    o_y     <= s_oy;
    o_u     <= s_ou;
    o_v     <= s_ov;

    p_seq : process(clk)
        variable v_h6 : unsigned(12 downto 0);
        variable v_r, v_g, v_b : unsigned(7 downto 0);
        variable v_p  : signed(19 downto 0);
        variable v_c  : signed(19 downto 0);
    begin
        if rising_edge(clk) then
            s_prod  <= s_ma * s_mb;
            s_valid <= '0';
            s_step  <= s_step + 1;
            v_p := signed(s_prod);
            case to_integer(s_step) is
                when 0 =>
                    v_h6  := shift_left(resize(i_h, 13), 2) + shift_left(resize(i_h, 13), 1);
                    s_sec <= v_h6(12 downto 10);
                    s_f   <= v_h6(9 downto 0);
                    s_s   <= i_s;
                    s_v   <= i_v;
                when 1 =>
                    s_ma <= resize(s_s, 10); s_mb <= s_f;
                when 2 =>
                    s_ma <= resize(s_s, 10); s_mb <= to_unsigned(1023, 10) - s_f;
                when 3 =>
                    s_sf <= s_prod(17 downto 10);              -- s * f
                    s_ma <= resize(s_v, 10); s_mb <= resize(to_unsigned(255, 8) - s_s, 10);
                when 4 =>
                    s_s1f <= s_prod(17 downto 10);             -- s * (1 - f)
                    s_ma <= resize(s_v, 10); s_mb <= resize(to_unsigned(255, 8) - s_sf, 10);
                when 5 =>
                    s_p  <= s_prod(15 downto 8);
                    s_ma <= resize(s_v, 10); s_mb <= resize(to_unsigned(255, 8) - s_s1f, 10);
                when 6 =>
                    s_q <= s_prod(15 downto 8);
                when 7 =>
                    s_t <= s_prod(15 downto 8);
                when 8 =>
                    case to_integer(s_sec) is
                        when 0      => v_r := s_v; v_g := s_t; v_b := s_p;
                        when 1      => v_r := s_q; v_g := s_v; v_b := s_p;
                        when 2      => v_r := s_p; v_g := s_v; v_b := s_t;
                        when 3      => v_r := s_p; v_g := s_q; v_b := s_v;
                        when 4      => v_r := s_t; v_g := s_p; v_b := s_v;
                        when others => v_r := s_v; v_g := s_p; v_b := s_q;
                    end case;
                    s_r <= v_r; s_g <= v_g; s_b <= v_b;
                    s_ma <= resize(v_r, 10); s_mb <= to_unsigned(77, 10);
                when 9 =>
                    s_ma <= resize(s_g, 10); s_mb <= to_unsigned(150, 10);
                when 10 =>
                    s_ay <= v_p;                                          -- 77 r
                    s_ma <= resize(s_b, 10); s_mb <= to_unsigned(29, 10);
                when 11 =>
                    s_ay <= s_ay + v_p;                                   -- + 150 g
                    s_ma <= resize(s_r, 10); s_mb <= to_unsigned(43, 10);
                when 12 =>
                    s_ay <= s_ay + v_p;                                   -- + 29 b
                    s_ma <= resize(s_g, 10); s_mb <= to_unsigned(85, 10);
                when 13 =>
                    s_au <= shift_left(resize(signed('0' & s_b), 20), 7) - v_p;  -- 128 b - 43 r
                    s_ma <= resize(s_g, 10); s_mb <= to_unsigned(107, 10);
                when 14 =>
                    s_au <= s_au - v_p;                                   -- - 85 g
                    s_ma <= resize(s_b, 10); s_mb <= to_unsigned(21, 10);
                when 15 =>
                    s_av <= shift_left(resize(signed('0' & s_r), 20), 7) - v_p;  -- 128 r - 107 g
                when others => null;
            end case;

            -- advance the entry early so a registered caller (up to 4
            -- pipeline stages) has the next entry's h/s/v ready by step 0
            if s_step = 11 then
                s_widx <= s_idx;
                if s_idx = G_N - 1 then
                    s_idx <= (others => '0');
                else
                    s_idx <= s_idx + 1;
                end if;
            end if;
            if s_step = 0 then
                -- product 21 b (issued at step 14) lands now
                -- slice, not resize (signed resize keeps the sign bit)
                s_oy    <= unsigned(s_ay(15 downto 6));
                v_c     := shift_right(s_au, 6) + 512;
                s_ou    <= unsigned(v_c(9 downto 0));
                v_c     := shift_right(s_av - v_p, 6) + 512;
                s_ov    <= unsigned(v_c(9 downto 0));
                if G_RGB then
                    s_oy <= s_g & s_g(7 downto 6);
                    s_ou <= s_b & s_b(7 downto 6);
                    s_ov <= s_r & s_r(7 downto 6);
                end if;
                s_valid <= '1';
            end if;
        end if;
    end process p_seq;
end architecture rtl;
