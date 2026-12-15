-- Videomancer SDK - Open source FPGA-based video effects development kit
-- Copyright (C) 2026 Daniel Haugen
-- File: ecotone_pkg.vhd - Shared types for the Ecotone program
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
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;

library work;
use work.core_config_pkg.all;

package ecotone_pkg is
    -- SD HDMI, SD Dual and SD Standalone: the core itself uses 3-4 block RAMs
    -- there, so the field is cut to 120 x 51 rows (6120 cells, padded to 6144:
    -- 9 block RAMs per species instead of 12). SD shows at most 45 x 36 cells
    -- of the field (16 px cells), so every visible cell is still on the grid.
    -- The HD variants and SD Analog keep the full 120 x 68 field.
    constant C_ECOTONE_TRIM : boolean := C_ENABLE_SD and not C_ENABLE_ANALOG;

    constant C_ECOTONE_H     : integer := 68 - 17 * boolean'pos(C_ECOTONE_TRIM);      -- 68 or 51
    constant C_ECOTONE_DEPTH : integer := 8192 - 2048 * boolean'pos(C_ECOTONE_TRIM);  -- 8192 or 6144

    -- reaction-diffusion field: 120 x C_ECOTONE_H cells of 6 bits, padded to C_ECOTONE_DEPTH
    type t_ecotone_field is array(0 to C_ECOTONE_DEPTH - 1) of std_logic_vector(5 downto 0);
    -- row cache: two rows of 128 entries, U and V packed as 12 bits
    type t_ecotone_cache is array(0 to 255) of std_logic_vector(11 downto 0);
end package ecotone_pkg;

