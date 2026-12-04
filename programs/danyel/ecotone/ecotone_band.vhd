-- Videomancer SDK - Open source FPGA-based video effects development kit
-- Copyright (C) 2026 Daniel Haugen
-- File: ecotone_band.vhd - One elementary cellular automaton band for Ecotone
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
--   A 1D elementary cellular automaton drawn as a space-time diagram across the
--   whole frame, with square cells of G_SIZE x G_SIZE pixels. Each cell row is
--   the next generation of the row above.
--
--   One block RAM holds two bits per cell: the seed line (bit 1), which
--   persists between frames, and the working line (bit 0). The first cell row
--   of each frame shows the seed; every later cell row shows the working line.
--   On the last video line of each cell row the next generation is written
--   back in place while the cells stream past. A three-cell window (L, C, R)
--   plus one read-ahead register supplies the neighbours; the left end wraps
--   to the right end. The ring length is the number of cells on the previous
--   line, so any active width works.
--
--   Flow: when i_advance is high, the seed is replaced by its own next
--   generation during the first cell row, so the pattern glides upward by one
--   cell. Reseed: when i_reseed is high, the seed is replaced by i_rnd.
--
-- Timing:
--   Inputs are the stage-0 timing pulses (from video_timing_generator).
--   o_state is valid one clock later, aligned with the registered avid.
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity ecotone_band is
    generic (
        G_SIZE : integer := 8   -- cell size in pixels (5 .. 16)
    );
    port (
        clk           : in  std_logic;
        i_rule        : in  std_logic_vector(7 downto 0);
        i_line_start  : in  std_logic;   -- hsync start: preload the window
        i_frame_start : in  std_logic;   -- vsync start
        i_avid        : in  std_logic;   -- active video (stage 0)
        i_avid_start  : in  std_logic;   -- first active pixel of a line (stage 0)
        i_advance     : in  std_logic;   -- this frame, advance the seed one generation
        i_reseed      : in  std_logic;   -- this frame, replace the seed with i_rnd
        i_rnd         : in  std_logic;   -- random seed bit
        o_state       : out std_logic    -- displayed cell state (stage 1)
    );
end entity ecotone_band;

architecture rtl of ecotone_band is

    type t_mem is array(0 to 511) of std_logic_vector(1 downto 0);
    signal s_mem      : t_mem := (others => (others => '0'));
    signal s_rd_addr  : unsigned(8 downto 0) := (others => '0');
    signal s_rd_data  : std_logic_vector(1 downto 0) := (others => '0');
    signal s_wr_en    : std_logic := '0';
    signal s_wr_addr  : unsigned(8 downto 0) := (others => '0');
    signal s_wr_data  : std_logic_vector(1 downto 0) := (others => '0');

    -- horizontal position (stage 1)
    signal s_sub      : integer range 0 to G_SIZE - 1 := 0;
    signal s_idx      : unsigned(8 downto 0) := (others => '0');
    signal s_valid    : std_logic := '0';      -- stage-1 avid
    signal s_in_line  : std_logic := '0';
    signal s_n_cells  : unsigned(8 downto 0) := to_unsigned(240, 9);

    -- vertical position
    signal s_lrow     : integer range 0 to G_SIZE - 1 := G_SIZE - 1;
    signal s_first    : std_logic := '1';      -- in the first cell row (show seed)
    signal s_first_pend : std_logic := '1';

    -- window: two-bit words (seed, cur)
    signal s_l, s_c, s_r, s_p, s_old0 : std_logic_vector(1 downto 0) := (others => '0');
    signal s_pre_l, s_pre_c, s_pre_r  : std_logic_vector(1 downto 0) := (others => '0');
    signal s_pre_step : integer range 0 to 7 := 0;

    function st(w : std_logic_vector(1 downto 0); first : std_logic) return std_logic is
    begin
        if first = '1' then return w(1); else return w(0); end if;
    end function;

begin

    p_mem : process(clk)
    begin
        if rising_edge(clk) then
            if s_wr_en = '1' then
                s_mem(to_integer(s_wr_addr)) <= s_wr_data;
            end if;
            s_rd_data <= s_mem(to_integer(s_rd_addr));
        end if;
    end process;

    o_state <= st(s_c, s_first);

    p_band : process(clk)
        variable v_l, v_c, v_r : std_logic;
        variable v_new, v_seed : std_logic;
        variable v_idx2        : unsigned(8 downto 0);
    begin
        if rising_edge(clk) then
            s_wr_en <= '0';
            s_valid <= i_avid;

            -- ---------------- vertical ----------------
            if i_frame_start = '1' then
                s_lrow       <= G_SIZE - 1;
                s_first_pend <= '1';
            elsif i_avid_start = '1' then
                if s_lrow = G_SIZE - 1 then
                    s_lrow       <= 0;
                    s_first      <= s_first_pend;
                    s_first_pend <= '0';
                else
                    s_lrow <= s_lrow + 1;
                end if;
            end if;

            -- ---------------- preload before each line ----------------
            -- reads: last cell (left neighbour of cell 0), cell 0, cell 1
            if i_line_start = '1' then
                s_pre_step <= 1;
                s_rd_addr  <= s_n_cells - 1;
            elsif s_pre_step /= 0 then
                -- the address is registered and the RAM output is registered, so
                -- the word for an address set in step k arrives in step k + 2
                case s_pre_step is
                    when 1 => s_rd_addr <= to_unsigned(0, 9);
                    when 2 => s_rd_addr <= to_unsigned(1, 9);
                              s_pre_l <= s_rd_data;                      -- cell n-1
                    when 3 => s_pre_c <= s_rd_data; s_old0 <= s_rd_data; -- cell 0
                    when 4 => s_pre_r <= s_rd_data;                      -- cell 1
                    when others => null;
                end case;
                if s_pre_step = 4 then s_pre_step <= 0; else s_pre_step <= s_pre_step + 1; end if;
            end if;

            -- ---------------- horizontal (stage 0 -> stage 1) ----------------
            if i_avid = '1' then
                if s_in_line = '0' then
                    s_in_line <= '1';
                    s_sub <= 0;
                    s_idx <= (others => '0');
                    s_l <= s_pre_l; s_c <= s_pre_c; s_r <= s_pre_r;
                elsif s_sub = G_SIZE - 1 then
                    s_sub <= 0;
                    s_idx <= s_idx + 1;
                    s_l <= s_c; s_c <= s_r; s_r <= s_p;
                else
                    s_sub <= s_sub + 1;
                end if;
            elsif s_in_line = '1' then
                s_in_line <= '0';
                s_n_cells <= s_idx + 1;
            end if;

            -- ---------------- per-cell work (stage 1) ----------------
            if s_valid = '1' then
                v_idx2 := s_idx + 2;
                if s_sub = 0 then
                    s_rd_addr <= v_idx2;                 -- read ahead two cells
                end if;
                if s_sub = 2 then
                    if v_idx2 = s_n_cells then
                        s_p <= s_old0;                   -- wrap: right of last cell is old cell 0
                    else
                        s_p <= s_rd_data;
                    end if;
                end if;
                if s_sub = 1 and s_lrow = G_SIZE - 1 then
                    v_l := st(s_l, s_first);
                    v_c := st(s_c, s_first);
                    v_r := st(s_r, s_first);
                    v_new := i_rule(to_integer(unsigned'(v_l & v_c & v_r)));
                    v_seed := s_c(1);
                    if s_first = '1' then
                        if i_reseed = '1' then
                            v_seed := i_rnd;
                        elsif i_advance = '1' then
                            v_seed := v_new;
                        end if;
                    end if;
                    s_wr_en   <= '1';
                    s_wr_addr <= s_idx;
                    s_wr_data <= v_seed & v_new;
                end if;
            end if;
        end if;
    end process;

end architecture rtl;
