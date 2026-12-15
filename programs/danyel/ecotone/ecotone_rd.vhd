-- Videomancer SDK - Open source FPGA-based video effects development kit
-- Copyright (C) 2026 Daniel Haugen
-- File: ecotone_rd.vhd - Gray-Scott reaction-diffusion engine for Ecotone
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
-- Overview:
--   Gray-Scott reaction-diffusion ("Waves" regime, F = 0.014, k = 0.045, or
--   with i_mitosis the "Mitosis" regime, F = 0.0366, k = 0.0649) on a
--   120 x 68 grid (120 x 51 in SD HDMI, SD Dual and SD Standalone, see
--   ecotone_pkg), 6 bits per species, held in block RAM.
--
--   The grid is updated in place, one cell every ~11 clocks, by a sequential
--   state machine. Old copies of the rows above and at the current row live in
--   a 256 x 12 row cache, so the update is equivalent to a synchronous step.
--   Rows wrap horizontally; the top and bottom edges are clamped (the cell
--   beyond the edge reads as the edge row itself).
--
--   Arithmetic (all integer, matches the browser simulator bit for bit when
--   dithering is off), with u = U << 10 and v = V << 10:
--     lap   = ((3 * orthogonal_sum + diagonal_sum) << 6) - centre
--     uvv   = (U * V * V) >> 2
--     u'    = u + lapU - uvv + ((57 * (65535 - u)) >> 12)       + dither
--     v'    = v + (lapV >> 1) + uvv - ((242 * V) >> 2)          + dither
--     U', V' = clamp(u', v', 0, 65535) >> 10
--   F and F + k are 12-bit fixed point (57 / 4096, 242 / 4096; mitosis
--   150 / 4096, 416 / 4096). Dither adds 10
--   random LSBs from an xorshift32 generator so updates smaller than one stored
--   step still accumulate; without it the reaction dies at 6 bits.
--
--   Steps per frame come from i_speed (1/256 step per unit, up to ~4).
--   Drops of fresh reagent (U = 31, V = 15..22, radius 2..4) land with a per-
--   frame probability set by i_disturb. A reseed clears the grid and drops 40.
--
--   Video writes (i_vw_*) set one cell's V (and U = 63 for a wall: fresh
--   substrate and no reagent, so nothing reacts in it but it feeds the cells
--   around it); they take the write port on clocks the engine leaves it free,
--   so they land during steps too and simply become part of the field.
--
--   The V read port is shared with the display: when i_disp_req is high the
--   display address wins and o_disp_v returns V one clock later; the engine
--   waits for a free clock.
--
-- Resources:
--   U and V: 8192 x 6 each (12 block RAMs each; 6144 x 6 and 9 each when
--   trimmed), row cache: 1 block RAM.
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.ecotone_pkg.all;

entity ecotone_rd is
    generic (
        G_DITHER         : boolean := true;
        G_POWERUP_RESEED : boolean := true;
        G_TEST_INIT      : boolean := false  -- deterministic RAM contents for verification
    );
    port (
        clk           : in  std_logic;
        i_frame_start : in  std_logic;
        i_speed       : in  unsigned(9 downto 0);
        i_disturb     : in  unsigned(9 downto 0);
        i_reseed      : in  std_logic;
        i_mitosis     : in  std_logic := '0';   -- '1': mitosis regime (bubbles that divide)
        i_disp_req    : in  std_logic;
        i_disp_addr   : in  unsigned(12 downto 0);
        o_disp_v      : out unsigned(5 downto 0);
        -- video writes for one cell, done on the next clock the engine is not
        -- writing; a request while one is waiting is ignored. Wall: U = 63 and
        -- V = i_vw_v; otherwise V only.
        i_vw_req      : in  std_logic := '0';
        i_vw_addr     : in  unsigned(12 downto 0) := (others => '0');
        i_vw_v        : in  std_logic_vector(5 downto 0) := (others => '0');
        i_vw_wall     : in  std_logic := '0';
        -- verification only: leave unconnected (synthesis removes it)
        i_dbg_addr    : in  unsigned(12 downto 0) := (others => '0');
        o_dbg_uv      : out std_logic_vector(11 downto 0);
        o_busy        : out std_logic
    );
end entity ecotone_rd;

architecture rtl of ecotone_rd is

    constant C_W     : integer := 120;
    constant C_H     : integer := C_ECOTONE_H;   -- 68 (51 when trimmed)
    constant C_CELLS : integer := C_W * C_H;     -- 8160 (6120)
    constant C_FQ    : integer := 57;          -- F       * 4096
    constant C_FKQ   : integer := 242;         -- (F + k) * 4096
    constant C_FQ_M  : integer := 150;         -- mitosis: F       * 4096
    constant C_FKQ_M : integer := 416;         -- mitosis: (F + k) * 4096

    function bool_to_sl(b : boolean) return std_logic is
    begin
        if b then return '1'; else return '0'; end if;
    end function;

    -- ------------------------------------------------------------------------
    -- Storage
    -- ------------------------------------------------------------------------
    subtype t_field is t_ecotone_field;
    subtype t_cache is t_ecotone_cache;

    -- Test pattern: three blocks of reagent, one crossing the horizontal wrap
    -- and the top edge, one touching the bottom edge.
    function test_cell(i : integer; want_v : boolean) return std_logic_vector is
        variable r, c, v : integer;
        variable inside  : boolean;
    begin
        r := i / C_W;
        c := i mod C_W;
        inside := (r >= 28 and r <= 40 and c >= 50 and c <= 70) or
                  (r <= 5 and (c >= 115 or c <= 4)) or
                  (r >= 62 and r <= 67 and c >= 10 and c <= 20);
        if i >= C_CELLS or not inside then
            if want_v then return "000000"; else return "111111"; end if;
        end if;
        v := ((r * 3 + c * 5) mod 16) + 10;
        if want_v then
            return std_logic_vector(to_unsigned(v, 6));
        else
            return std_logic_vector(to_unsigned(31, 6));
        end if;
    end function;

    function init_field(want_v : boolean) return t_field is
        variable f : t_field;
    begin
        for i in t_field'range loop
            if G_TEST_INIT then
                f(i) := test_cell(i, want_v);
            elsif want_v then
                f(i) := "000000";
            else
                f(i) := "111111";
            end if;
        end loop;
        return f;
    end function;

    signal s_u_ram : t_field := init_field(false);
    signal s_v_ram : t_field := init_field(true);
    signal s_cache : t_cache := (others => (others => '0'));

    signal s_u_q, s_v_q   : std_logic_vector(5 downto 0) := (others => '0');
    signal s_c_q          : std_logic_vector(11 downto 0) := (others => '0');
    signal s_v_raddr      : unsigned(12 downto 0);

    signal s_eng_addr     : unsigned(12 downto 0) := (others => '0');
    signal s_c_raddr      : unsigned(7 downto 0)  := (others => '0');

    signal s_f_we         : std_logic := '0';
    -- field write port: the engine's write, else a waiting video cell write
    signal s_vw_pend      : std_logic := '0';
    signal s_vw_addr      : unsigned(12 downto 0) := (others => '0');
    signal s_vw_v         : std_logic_vector(5 downto 0) := (others => '0');
    signal s_vw_wall      : std_logic := '0';
    signal s_w_we_u       : std_logic;
    signal s_w_u          : std_logic_vector(5 downto 0);
    signal s_w_we         : std_logic;
    signal s_w_addr       : unsigned(12 downto 0);
    signal s_w_v          : std_logic_vector(5 downto 0);
    signal s_f_waddr      : unsigned(12 downto 0) := (others => '0');
    signal s_f_wu, s_f_wv : std_logic_vector(5 downto 0) := (others => '0');
    signal s_c_we         : std_logic := '0';
    signal s_c_waddr      : unsigned(7 downto 0) := (others => '0');
    signal s_c_wdata      : std_logic_vector(11 downto 0) := (others => '0');

    -- ------------------------------------------------------------------------
    -- Engine state
    -- ------------------------------------------------------------------------
    type t_state is (
        ST_IDLE, ST_CLEAR, ST_DROP_SETUP, ST_DROP_CELL,
        ST_INIT0, ST_INIT1, ST_INIT2,
        ST_ROW_START, ST_F0, ST_F1, ST_F2, ST_PRE_SHIFT,
        ST_CELL_FETCH, ST_C0, ST_C1, ST_C2, ST_C3, ST_W0, ST_W1, ST_SHIFT, ST_ROW_END
    );
    type t_fetch_mode is (FM_PRE1, FM_PRE2, FM_CELL);

    type t_col is record
        au, av, bu, bv, du, dv : unsigned(5 downto 0);
    end record;
    constant C_COL_ZERO : t_col := (others => (others => '0'));

    signal s_state      : t_state := ST_IDLE;
    signal s_fmode      : t_fetch_mode := FM_PRE1;
    signal s_r          : unsigned(6 downto 0) := (others => '0');
    signal s_c          : unsigned(6 downto 0) := (others => '0');
    signal s_fc         : unsigned(6 downto 0) := (others => '0');
    signal s_row_base   : unsigned(12 downto 0) := (others => '0');
    signal s_col_m, s_col_0, s_col_p, s_save0 : t_col := C_COL_ZERO;

    -- compute pipeline registers
    signal s_orth_u, s_diag_u, s_orth_v, s_diag_v : unsigned(7 downto 0) := (others => '0');
    signal s_vv        : unsigned(11 downto 0) := (others => '0');
    signal s_lap_u     : signed(19 downto 0) := (others => '0');
    signal s_lap_v     : signed(19 downto 0) := (others => '0');
    signal s_uvv       : unsigned(15 downto 0) := (others => '0');
    signal s_term_f    : unsigned(11 downto 0) := (others => '0');
    signal s_term_k    : unsigned(12 downto 0) := (others => '0');
    signal s_mito      : std_logic := '0';
    signal s_nu, s_nv  : signed(20 downto 0) := (others => '0');
    signal s_new_u, s_new_v : unsigned(5 downto 0) := (others => '0');

    -- scheduling
    signal s_speed_acc    : unsigned(7 downto 0) := (others => '0');
    signal s_steps        : unsigned(3 downto 0) := (others => '0');
    signal s_drops        : unsigned(5 downto 0) := (others => '0');
    signal s_reseed_pend  : std_logic := bool_to_sl(G_POWERUP_RESEED);
    signal s_clr_addr     : unsigned(12 downto 0) := (others => '0');

    -- drop geometry
    signal s_drop_cx      : unsigned(6 downto 0) := (others => '0');
    signal s_drop_cy      : unsigned(6 downto 0) := (others => '0');
    signal s_drop_r2      : unsigned(4 downto 0) := (others => '0');
    signal s_drop_dx      : signed(3 downto 0) := (others => '0');
    signal s_drop_dy      : signed(3 downto 0) := (others => '0');

    signal s_rnd          : std_logic_vector(31 downto 0) := x"ACE1ACE1";
    signal s_dist13       : unsigned(15 downto 0) := (others => '0');
    signal s_drop_hit     : std_logic := '0';   -- the drop roll for s_rnd, made one clock early
    signal s_tot_pre      : unsigned(10 downto 0) := (others => '0');   -- s_speed_acc + i_speed, one clock early
    signal s_tot_nz       : std_logic := '0';   -- s_tot_pre(10 downto 8) /= 0, registered with it
    signal s_drops_nz     : std_logic := '0';   -- s_drops /= 0, registered with it
    signal s_steps_nz     : std_logic := '0';   -- s_steps /= 0, registered with it
    -- drop geometry for s_rnd, made one clock early (equal to what ST_DROP_SETUP
    -- would compute from s_rnd in the same clock)
    signal s_pre_cx       : unsigned(6 downto 0) := (others => '0');
    signal s_pre_cy       : unsigned(6 downto 0) := (others => '0');
    signal s_pre_r2       : unsigned(4 downto 0) := (others => '0');

    function xorshift32(s : std_logic_vector(31 downto 0)) return std_logic_vector is
        variable x : unsigned(31 downto 0);
    begin
        x := unsigned(s);
        x := x xor shift_left(x, 13);
        x := x xor shift_right(x, 17);
        x := x xor shift_left(x, 5);
        return std_logic_vector(x);
    end function;

    -- RAM read index. On the last row the engine prefetches column 119 of the
    -- row below, which it then discards (the bottom edge is clamped). With the
    -- full field that address wraps in 13 bits; with the trimmed 6144-deep
    -- field it is folded back into range here. A no-op for 8192.
    function ram_idx(a : unsigned(12 downto 0)) return integer is
    begin
        if to_integer(a) >= C_ECOTONE_DEPTH then
            return to_integer(a) - C_ECOTONE_DEPTH;
        else
            return to_integer(a);
        end if;
    end function;

begin

    -- ------------------------------------------------------------------------
    -- RAM ports
    -- ------------------------------------------------------------------------
    s_v_raddr <= i_disp_addr when i_disp_req = '1' else s_eng_addr;

    s_w_we   <= s_f_we or s_vw_pend;
    s_w_we_u <= s_f_we or (s_vw_pend and s_vw_wall);
    s_w_u    <= s_f_wu when s_f_we = '1' else (others => '1');
    s_w_addr <= s_f_waddr when s_f_we = '1' else s_vw_addr;
    s_w_v    <= s_f_wv    when s_f_we = '1' else s_vw_v;

    p_vwrite : process(clk)
    begin
        if rising_edge(clk) then
            if s_vw_pend = '0' then
                if i_vw_req = '1' then
                    s_vw_pend <= '1';
                    s_vw_addr <= i_vw_addr;
                    s_vw_v    <= i_vw_v;
                    s_vw_wall <= i_vw_wall;
                end if;
            elsif s_f_we = '0' then
                s_vw_pend <= '0';          -- written this clock
            end if;
        end if;
    end process;

    -- Full field: the original read processes, unchanged.
    g_ram_full : if not C_ECOTONE_TRIM generate
    p_field_ram : process(clk)
    begin
        if rising_edge(clk) then
            if s_w_we_u = '1' then
                s_u_ram(to_integer(s_w_addr)) <= s_w_u;
            end if;
            s_u_q <= s_u_ram(to_integer(s_eng_addr));
        end if;
    end process;

    p_field_ram_v : process(clk)
    begin
        if rising_edge(clk) then
            if s_w_we = '1' then
                s_v_ram(to_integer(s_w_addr)) <= s_w_v;
            end if;
            s_v_q <= s_v_ram(to_integer(s_v_raddr));
        end if;
    end process;
    end generate;

    -- Trimmed field: the same, with read addresses past the end folded back.
    g_ram_trim : if C_ECOTONE_TRIM generate
    p_field_ram : process(clk)
    begin
        if rising_edge(clk) then
            if s_w_we_u = '1' then
                s_u_ram(to_integer(s_w_addr)) <= s_w_u;
            end if;
            s_u_q <= s_u_ram(ram_idx(s_eng_addr));
        end if;
    end process;

    p_field_ram_v : process(clk)
    begin
        if rising_edge(clk) then
            if s_w_we = '1' then
                s_v_ram(to_integer(s_w_addr)) <= s_w_v;
            end if;
            s_v_q <= s_v_ram(ram_idx(s_v_raddr));
        end if;
    end process;
    end generate;

    p_cache_ram : process(clk)
    begin
        if rising_edge(clk) then
            if s_c_we = '1' then
                s_cache(to_integer(s_c_waddr)) <= s_c_wdata;
            end if;
            s_c_q <= s_cache(to_integer(s_c_raddr));
        end if;
    end process;

    o_disp_v <= unsigned(s_v_q);
    o_dbg_uv <= s_u_ram(to_integer(i_dbg_addr) mod C_ECOTONE_DEPTH) & s_v_ram(to_integer(i_dbg_addr) mod C_ECOTONE_DEPTH);
    o_busy   <= '0' when s_state = ST_IDLE and s_steps = 0 and s_drops = 0 and s_reseed_pend = '0' else '1';

    -- ------------------------------------------------------------------------
    -- Engine
    -- ------------------------------------------------------------------------
    p_engine : process(clk)
        variable v_total    : unsigned(10 downto 0);
        variable v_steps    : unsigned(4 downto 0);
        variable v_drops    : unsigned(6 downto 0);
        variable v_u10, v_v10 : signed(20 downto 0);
        variable v_lin_u, v_lin_v : unsigned(9 downto 0);
        variable v_dith_u, v_dith_v : signed(20 downto 0);
        variable v_row, v_col : integer range -8 to 200;
        variable v_d2       : integer range 0 to 32;
        variable v_addr     : unsigned(12 downto 0);
        variable v_rv       : unsigned(31 downto 0);
        variable v_rnd_next : std_logic_vector(31 downto 0);
    begin
        if rising_edge(clk) then
            v_rnd_next := xorshift32(s_rnd);
            s_rnd  <= v_rnd_next;
            -- drop roll, one clock ahead (timing): next clock s_rnd =
            -- xorshift32(s_rnd), so s_drop_hit equals (s_rnd(31 downto 16) <
            -- disturb * 13). disturb * 13 is registered, so a Disturbance change
            -- reaches the roll two clocks later than before (registers change
            -- once per line, so this never matters in practice).
            s_dist13 <= resize(i_disturb * to_unsigned(13, 4), 16);
            if unsigned(v_rnd_next(31 downto 16)) < s_dist13 then
                s_drop_hit <= '1';
            else
                s_drop_hit <= '0';
            end if;
            v_rv := unsigned(v_rnd_next);
            s_pre_cx <= resize(shift_right(v_rv(15 downto 0) * to_unsigned(120, 7), 16), 7);
            s_pre_cy <= resize(shift_right(v_rv(31 downto 16) * to_unsigned(C_H, 7), 16), 7);
            case to_integer(shift_right(v_rv(23 downto 16) * to_unsigned(3, 2), 8)) is
                when 0      => s_pre_r2 <= to_unsigned(4, 5);
                when 1      => s_pre_r2 <= to_unsigned(9, 5);
                when others => s_pre_r2 <= to_unsigned(16, 5);
            end case;

            -- ---------------- compute pipeline ----------------
            -- These stage registers load every clock (timing: no state-decoded
            -- enables on the multipliers). Each stage is read only in the state
            -- right after the one that used to load it, and its inputs (s_col_*
            -- and the previous stage) do not change across ST_C0 .. ST_W0, so the
            -- values seen there are the same as before.
            -- ST_C0: neighbourhood sums and V^2
            s_orth_u <= resize(s_col_0.au, 8) + resize(s_col_0.du, 8) + resize(s_col_m.bu, 8) + resize(s_col_p.bu, 8);
            s_diag_u <= resize(s_col_m.au, 8) + resize(s_col_p.au, 8) + resize(s_col_m.du, 8) + resize(s_col_p.du, 8);
            s_orth_v <= resize(s_col_0.av, 8) + resize(s_col_0.dv, 8) + resize(s_col_m.bv, 8) + resize(s_col_p.bv, 8);
            s_diag_v <= resize(s_col_m.av, 8) + resize(s_col_p.av, 8) + resize(s_col_m.dv, 8) + resize(s_col_p.dv, 8);
            s_vv     <= s_col_0.bv * s_col_0.bv;
            -- ST_C1: Laplacians, U*V*V, feed and kill terms
            v_lin_u := resize(s_orth_u * to_unsigned(3, 2), 10) + resize(s_diag_u, 10);
            v_lin_v := resize(s_orth_v * to_unsigned(3, 2), 10) + resize(s_diag_v, 10);
            s_lap_u <= signed(resize(shift_left(resize(v_lin_u, 20), 6), 20))
                     - signed(resize(shift_left(resize(s_col_0.bu, 20), 10), 20));
            s_lap_v <= signed(resize(shift_left(resize(v_lin_v, 20), 6), 20))
                     - signed(resize(shift_left(resize(s_col_0.bv, 20), 10), 20));
            s_uvv    <= resize(shift_right(s_col_0.bu * s_vv, 2), 16);
            s_mito <= i_mitosis;
            if s_mito = '1' then
                s_term_f <= resize(shift_right(to_unsigned(C_FQ_M, 8)
                              * (to_unsigned(65535, 16) - shift_left(resize(s_col_0.bu, 16), 10)), 12), 12);
                s_term_k <= resize(shift_right(to_unsigned(C_FKQ_M, 9) * s_col_0.bv, 2), 13);
            else
                s_term_f <= resize(shift_right(to_unsigned(C_FQ, 6)
                              * (to_unsigned(65535, 16) - shift_left(resize(s_col_0.bu, 16), 10)), 12), 12);
                s_term_k <= resize(shift_right(to_unsigned(C_FKQ, 8) * s_col_0.bv, 2), 13);
            end if;
            -- ST_C2: new values with dither
            v_u10 := signed(resize(shift_left(resize(s_col_0.bu, 21), 10), 21));
            v_v10 := signed(resize(shift_left(resize(s_col_0.bv, 21), 10), 21));
            if G_DITHER then
                v_dith_u := signed(resize(unsigned(s_rnd(9 downto 0)), 21));
                v_dith_v := signed(resize(unsigned(s_rnd(25 downto 16)), 21));
            else
                v_dith_u := (others => '0');
                v_dith_v := (others => '0');
            end if;
            s_nu <= v_u10 + resize(s_lap_u, 21) - signed(resize(s_uvv, 21))
                    + signed(resize(s_term_f, 21)) + v_dith_u;
            s_nv <= v_v10 + resize(shift_right(s_lap_v, 1), 21) + signed(resize(s_uvv, 21))
                    - signed(resize(s_term_k, 21)) + v_dith_v;
            -- ST_C3: clamp
            if s_nu < 0 then
                s_new_u <= (others => '0');
            elsif s_nu > 65535 then
                s_new_u <= (others => '1');
            else
                s_new_u <= unsigned(s_nu(15 downto 10));
            end if;
            if s_nv < 0 then
                s_new_v <= (others => '0');
            elsif s_nv > 65535 then
                s_new_v <= (others => '1');
            else
                s_new_v <= unsigned(s_nv(15 downto 10));
            end if;
            s_f_we <= '0';
            s_c_we <= '0';

            v_steps := resize(s_steps, 5);
            v_drops := resize(s_drops, 7);

            -- ---------------- per-frame scheduling ----------------
            -- s_speed_acc changes only at a frame start, so the sum made one
            -- clock early is the same (an i_speed change landing on that exact
            -- clock takes effect one frame later, which never shows)
            v_total   := resize(s_speed_acc, 11) + resize(i_speed, 11);
            s_tot_pre <= v_total;
            if v_total(10 downto 8) /= 0 then s_tot_nz <= '1'; else s_tot_nz <= '0'; end if;
            if i_frame_start = '1' then
                v_total := s_tot_pre;
                s_speed_acc <= v_total(7 downto 0);
                v_steps := v_steps + resize(v_total(10 downto 8), 5);
                -- drop probability: rnd16 < disturb * 13  (0 .. ~20% per frame)
                if s_drop_hit = '1' then
                    v_drops := v_drops + 1;
                end if;
            end if;
            if i_reseed = '1' then
                s_reseed_pend <= '1';
            end if;

            -- ---------------- state machine ----------------
            case s_state is

                when ST_IDLE =>
                    if s_reseed_pend = '1' then
                        s_clr_addr <= (others => '0');
                        s_state    <= ST_CLEAR;
                    -- same tests as v_drops /= 0 and v_steps /= 0, written from
                    -- registers so the frame-start adds are off the enable path
                    elsif s_drops_nz = '1' or (i_frame_start = '1' and s_drop_hit = '1') then
                        v_drops := v_drops - 1;
                        s_state <= ST_DROP_SETUP;
                    elsif s_steps_nz = '1' or (i_frame_start = '1' and s_tot_nz = '1') then
                        s_c        <= (others => '0');
                        s_eng_addr <= (others => '0');
                        s_state    <= ST_INIT0;
                    end if;

                -- clear the whole grid to U = 63, V = 0, then queue 40 drops
                when ST_CLEAR =>
                    s_f_we    <= '1';
                    s_f_waddr <= s_clr_addr;
                    s_f_wu    <= "111111";
                    s_f_wv    <= "000000";
                    if s_clr_addr = to_unsigned(C_CELLS - 1, 13) then
                        s_reseed_pend <= '0';
                        v_drops := to_unsigned(40, 7);
                        s_state <= ST_IDLE;
                    else
                        s_clr_addr <= s_clr_addr + 1;
                    end if;

                -- one drop: random centre and radius 2..4, written cell by cell
                when ST_DROP_SETUP =>
                    s_drop_cx <= s_pre_cx;
                    s_drop_cy <= s_pre_cy;
                    s_drop_r2 <= s_pre_r2;
                    s_drop_dx <= to_signed(-4, 4);
                    s_drop_dy <= to_signed(-4, 4);
                    s_state   <= ST_DROP_CELL;

                when ST_DROP_CELL =>
                    v_d2 := to_integer(s_drop_dx) * to_integer(s_drop_dx) + to_integer(s_drop_dy) * to_integer(s_drop_dy);
                    v_row := to_integer(s_drop_cy) + to_integer(s_drop_dy);
                    v_col := to_integer(s_drop_cx) + to_integer(s_drop_dx);
                    if v_row < 0 then v_row := v_row + C_H; elsif v_row >= C_H then v_row := v_row - C_H; end if;
                    if v_col < 0 then v_col := v_col + C_W; elsif v_col >= C_W then v_col := v_col - C_W; end if;
                    -- address and data load every clock (they only count with
                    -- s_f_we); the radius test drives the write enable alone (timing)
                    v_addr := shift_left(to_unsigned(v_row, 13), 7) - shift_left(to_unsigned(v_row, 13), 3)
                              + to_unsigned(v_col, 13);
                    s_f_waddr <= v_addr;
                    s_f_wu    <= std_logic_vector(to_unsigned(31, 6));
                    s_f_wv    <= std_logic_vector(to_unsigned(15, 6) + unsigned(s_rnd(2 downto 0)));
                    if v_d2 <= to_integer(s_drop_r2) then
                        s_f_we    <= '1';
                    end if;
                    if s_drop_dx = 4 then
                        s_drop_dx <= to_signed(-4, 4);
                        if s_drop_dy = 4 then
                            s_state <= ST_IDLE;
                        else
                            s_drop_dy <= s_drop_dy + 1;
                        end if;
                    else
                        s_drop_dx <= s_drop_dx + 1;
                    end if;

                -- start of a step: copy old row 0 into both cache rows
                -- (row "-1" is clamped to row 0)
                when ST_INIT0 =>
                    if i_disp_req = '0' then
                        s_state <= ST_INIT1;
                    end if;

                when ST_INIT1 =>
                    s_c_we    <= '1';
                    s_c_waddr <= '0' & s_c;
                    s_c_wdata <= s_u_q & s_v_q;
                    s_col_p.bu <= unsigned(s_u_q);   -- hold for the second write
                    s_col_p.bv <= unsigned(s_v_q);
                    s_state   <= ST_INIT2;

                when ST_INIT2 =>
                    s_c_we    <= '1';
                    s_c_waddr <= '1' & s_c;
                    s_c_wdata <= std_logic_vector(s_col_p.bu) & std_logic_vector(s_col_p.bv);
                    if s_c = to_unsigned(C_W - 1, 7) then
                        s_r        <= (others => '0');
                        s_row_base <= (others => '0');
                        s_state    <= ST_ROW_START;
                    else
                        s_c        <= s_c + 1;
                        s_eng_addr <= resize(s_c + 1, 13);
                        s_state    <= ST_INIT0;
                    end if;

                -- start of a row: prefetch column 119 (left neighbour of 0), then column 0
                when ST_ROW_START =>
                    s_fmode <= FM_PRE1;
                    s_fc    <= to_unsigned(C_W - 1, 7);
                    s_eng_addr <= s_row_base + to_unsigned(C_W, 13) + to_unsigned(C_W - 1, 13);
                    s_c_raddr  <= '0' & to_unsigned(C_W - 1, 7);
                    s_state <= ST_F0;

                -- fetch one column (A = old row r-1, B = old row r, D = row r+1) into s_col_p
                when ST_F0 =>
                    if i_disp_req = '0' or s_r = to_unsigned(C_H - 1, 7) then
                        s_c_raddr <= '1' & s_fc;
                        s_state   <= ST_F1;
                    end if;

                when ST_F1 =>
                    s_col_p.au <= unsigned(s_c_q(11 downto 6));
                    s_col_p.av <= unsigned(s_c_q(5 downto 0));
                    s_col_p.du <= unsigned(s_u_q);
                    s_col_p.dv <= unsigned(s_v_q);
                    s_state    <= ST_F2;

                when ST_F2 =>
                    s_col_p.bu <= unsigned(s_c_q(11 downto 6));
                    s_col_p.bv <= unsigned(s_c_q(5 downto 0));
                    if s_r = to_unsigned(C_H - 1, 7) then
                        -- bottom edge: the row below is clamped to this row
                        s_col_p.du <= unsigned(s_c_q(11 downto 6));
                        s_col_p.dv <= unsigned(s_c_q(5 downto 0));
                    end if;
                    case s_fmode is
                        when FM_CELL => s_state <= ST_C0;
                        when others  => s_state <= ST_PRE_SHIFT;
                    end case;

                when ST_PRE_SHIFT =>
                    s_col_m <= s_col_0;
                    s_col_0 <= s_col_p;
                    if s_fmode = FM_PRE1 then
                        s_fmode    <= FM_PRE2;
                        s_fc       <= (others => '0');
                        s_eng_addr <= s_row_base + to_unsigned(C_W, 13);
                        s_c_raddr  <= (others => '0');
                        s_state    <= ST_F0;
                    else
                        s_save0 <= s_col_p;
                        s_c     <= (others => '0');
                        s_state <= ST_CELL_FETCH;
                    end if;

                -- fetch the right-hand column for cell c (wraps to saved column 0)
                when ST_CELL_FETCH =>
                    s_fmode <= FM_CELL;
                    if s_c = to_unsigned(C_W - 1, 7) then
                        s_col_p <= s_save0;
                        s_state <= ST_C0;
                    else
                        s_fc       <= s_c + 1;
                        s_eng_addr <= s_row_base + to_unsigned(C_W, 13) + resize(s_c + 1, 13);
                        s_c_raddr  <= '0' & (s_c + 1);
                        s_state    <= ST_F0;
                    end if;

                -- compute (the stage registers load every clock, above)
                when ST_C0 =>
                    s_state <= ST_C1;

                when ST_C1 =>
                    s_state <= ST_C2;

                when ST_C2 =>
                    s_state <= ST_C3;

                when ST_C3 =>
                    s_state <= ST_W0;

                -- write the new cell, and roll the cache: A[c] <= old row r
                when ST_W0 =>
                    s_f_we    <= '1';
                    s_f_waddr <= s_row_base + resize(s_c, 13);
                    s_f_wu    <= std_logic_vector(s_new_u);
                    s_f_wv    <= std_logic_vector(s_new_v);
                    s_c_we    <= '1';
                    s_c_waddr <= '0' & s_c;
                    s_c_wdata <= std_logic_vector(s_col_0.bu) & std_logic_vector(s_col_0.bv);
                    s_state   <= ST_W1;

                -- B[c] <= old row r+1
                when ST_W1 =>
                    s_c_we    <= '1';
                    s_c_waddr <= '1' & s_c;
                    s_c_wdata <= std_logic_vector(s_col_0.du) & std_logic_vector(s_col_0.dv);
                    s_state   <= ST_SHIFT;

                when ST_SHIFT =>
                    s_col_m <= s_col_0;
                    s_col_0 <= s_col_p;
                    if s_c = to_unsigned(C_W - 1, 7) then
                        s_state <= ST_ROW_END;
                    else
                        s_c     <= s_c + 1;
                        s_state <= ST_CELL_FETCH;
                    end if;

                when ST_ROW_END =>
                    if s_r = to_unsigned(C_H - 1, 7) then
                        v_steps := v_steps - 1;
                        s_state <= ST_IDLE;
                    else
                        s_r        <= s_r + 1;
                        s_row_base <= s_row_base + to_unsigned(C_W, 13);
                        s_state    <= ST_ROW_START;
                    end if;

            end case;

            -- saturating counters
            if v_steps > 15 then s_steps <= to_unsigned(15, 4); else s_steps <= v_steps(3 downto 0); end if;
            if v_drops > 63 then s_drops <= to_unsigned(63, 6); else s_drops <= v_drops(5 downto 0); end if;
            if v_steps /= 0 then s_steps_nz <= '1'; else s_steps_nz <= '0'; end if;
            if v_drops /= 0 then s_drops_nz <= '1'; else s_drops_nz <= '0'; end if;
        end if;
    end process;

end architecture rtl;
