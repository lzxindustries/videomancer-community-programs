-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Crystallite v0.1.1 -- Tenbit 6: a nearest-point search.  A Voronoi diagram of drifting hashed points drawn as
-- glass, cracks, facets, cones, cells, bevelled plates, inlay and shatter; the camera as a stained-glass mosaic.
--
-- The machine:
--   per field  the cell size S (P12: 512 .. 30 virtual px, breathing +-2 %), the grain (K3: one axis up to x3), the
--              point jitter A and orbit amplitude B (K2, K5; A <= 0.55 - 2B keeps the 2 x 2 window exact) written
--              as two 256-entry tables, two orbit clocks in quadrature, the line half-width (K4), the Nest inset, the
--              light angle, the wash and ring phases, the pan; every law through the exp2 ROM and one shifter
--              (Q8 log constants, no multiplier)
--   per line   the V DDA: the line's cell row and sub-row, the nearer neighbour row, the Offset half-cell shift of
--              odd rows, the camera-map write flag (the line through its row's centre)
--   per sample every 4th pixel, 4 candidates over 4 clocks through ONE hash and ONE distance lane: 2 columns x 2
--              rows (own row, nearer neighbour row); cell -> 32-bit hash (3 add / xor-shift rounds) -> point (Q10)
--              -> key (Euclid dx^2 + dy^2, Manhattan (|dx| + |dy|)^2, 14 bits) -> a sequential top-2 merge;
--              then the crack distance D = (F2^2 - F1^2) x S x 75 / 2^14 (Q3 px, a 4-step serial shift-add),
--              the camera map at the winner's cell, the wash indices of the winner's cell; the plate value
--              (Bh (16 - k) + Bc k) / 16: K6 cross-fades the hashed tone to the camera level held for the plate
--   per pixel  D interpolated between samples (same winner: linear; winners facing across one boundary: signed,
--              the crack where it crosses 0; otherwise the nearer sample held); line coverage, halo, Nest inset,
--              Shatter echoes, facet shade (a hashed plate tilt against the light), cone rings, cell cores; the
--              Mode as a recipe -> level 0..127 and hue -> the palette ROM (2-px dither); [1 2 1] / 4 on Y, U, V;
--              the line coverage takes a vertical [1 2 1] down the two lines above (no one-row lines)
--   stored     the feeder tables (4 copies x 256 x 16), the camera map (64 x 64 x 4, cell space, written as the
--              beam crosses each cell centre), the palette (1024 x 32), the exp2 ROM (256 x 16), the avid and
--              sync rings (256 x 4 each), the coverage of the two lines above (2 x 2048 x 4): 23 EBR
--
--   K1  Mode      Glass / Cracks / Facets / Cones / Cells / Plates / Inlay / Shatter
--   K2  Jitter    lattice .. fully perturbed (Offset caps it: a plain honeycomb)
--   K3  Grain     stretched tall .. square .. stretched wide
--   K4  Line      boundary width 2 .. 18 virtual px
--   K5  Drift     orbit amplitude and speed (still .. churning)
--   K6  Camera    each plate's value cross-fades from its hashed tone (0) to the camera at its own cell (100 %)
--   S7  Metric    Euclid / Manhattan
--   S8  Lattice   Square / Offset (odd rows shifted half a cell, the jitter capped: honeycomb)
--   S9  Halo      Off / On (a 32-px glow of the line colour into every plate)
--   S10 Palette   Glaze / Ember
--   S11 Source    Video / Osc
--   P12 SHATTER   cell size: a handful of great plates .. fine grain
--
-- Shell (from heirloom/lozenge, onevolt/gyre): generated avid, one latency, the slewed camera path, output
-- conditioning with the per-line resync, blanking gate, virtual-1080 coordinates.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.crystallite_pkg.all;
use work.all;

architecture crystallite of program_top is
    constant C_LAT : integer := 44;   -- = processing_delay_clks (the output register is stage C_LAT + 1)

    function f_vstep_y(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(1138, 12);
            when 4          => return to_unsigned(576, 12);
            when 8          => return to_unsigned(960, 12);
            when 12         => return to_unsigned(480, 12);
            when 5 | 6 | 14 => return to_unsigned(384, 12);
            when 1 | 2 | 10 => return to_unsigned(512, 12);
            when others     => return to_unsigned(256, 12);
        end case;
    end function;
    function f_oys(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(537, 10);
            when 4          => return to_unsigned(272, 10);
            when 8          => return to_unsigned(453, 10);
            when 12         => return to_unsigned(226, 10);
            when 5 | 6 | 14 => return to_unsigned(181, 10);
            when 1 | 2 | 10 => return to_unsigned(242, 10);
            when others     => return to_unsigned(121, 10);
        end case;
    end function;
    function f_vstep_x(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0 | 4 | 8 | 12 => return to_unsigned(4, 3);
            when 5 | 6 | 14     => return to_unsigned(3, 3);
            when others         => return to_unsigned(2, 3);
        end case;
    end function;
    -- the camera's vertical slew per mode (shift): 1080 lines 4, 720p / 576 3, 480 / interlaced 2
    function f_vsh(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0 | 8 | 1 | 2 | 10  => return to_unsigned(2, 3);
            when 4 | 12 | 5 | 6 | 14 => return to_unsigned(3, 3);
            when others              => return to_unsigned(4, 3);
        end case;
    end function;
    -- 256 log2(ys / 256): the per-field-line V step relative to 1080p
    function f_lys(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(551, 10);
            when 4          => return to_unsigned(300, 10);
            when 8          => return to_unsigned(488, 10);
            when 12         => return to_unsigned(232, 10);
            when 5 | 6 | 14 => return to_unsigned(150, 10);
            when 1 | 2 | 10 => return to_unsigned(256, 10);
            when others     => return to_unsigned(0, 10);
        end case;
    end function;
    function f_tri7(v : unsigned(7 downto 0)) return unsigned is
    begin
        if v(7) = '1' then return not v(6 downto 0); else return v(6 downto 0); end if;
    end function;
    -- leading-one normalisation of a 14-bit value (0 counts as 1): exponent (4 bits) & the 8 bits after the leading one
    function f_norm(v : unsigned(13 downto 0)) return unsigned is
        variable w : unsigned(21 downto 0);
        variable r : unsigned(11 downto 0);
    begin
        w := v & x"00";
        r := (others => '0');
        for k in 0 to 13 loop
            if v(k) = '1' then r := to_unsigned(k, 4) & w(k + 7 downto k); end if;
        end loop;
        return r;
    end function;

    -- a window point: px (Q10 in its cell), dt (Euclid dy^2 >> 10 / Manhattan |dy|), dy (py - fy, Q7), tone
    type t_pt is record
        px : unsigned(9 downto 0);
        dt : unsigned(11 downto 0);
        dy : signed(7 downto 0);
        tn : unsigned(7 downto 0);
    end record;
    constant C_PT0 : t_pt := (px => (others => '0'), dt => (others => '1'), dy => (others => '0'), tn => (others => '0'));
    type t_pt3 is array (0 to 2) of t_pt;

    -- a key with its candidate (column c 0..2, row r 0..2)
    type t_key is record
        k : unsigned(13 downto 0);
        c : unsigned(1 downto 0);
        r : unsigned(1 downto 0);
    end record;
    constant C_KEYMAX : t_key := (k => (others => '1'), c => "00", r => "00");
    type t_key3 is array (0 to 2) of t_key;

    -- the per-sample bundle handed to the pixel stage
    type t_smp is record
        d   : unsigned(9 downto 0);    -- crack distance, virtual px Q3 (saturating)
        tn  : unsigned(7 downto 0);    -- the winner's tone hash
        sec : unsigned(3 downto 0);    -- the direction winner -> second (16 sectors)
        cam : unsigned(7 downto 0);    -- the plate value: hashed tone x camera (K6 cross-fade)
        wa  : unsigned(3 downto 0);    -- the wash at the winner's cell (hue offset)
        wb  : unsigned(3 downto 0);    -- the wash (level)
        c1, c2 : unsigned(2 downto 0); -- the winner's and second's cell (row, column mod 4)
    end record;
    constant C_SMP0 : t_smp := (d => (others => '1'), tn => (others => '0'), sec => (others => '0'),
                                cam => (others => '0'), wa => (others => '0'), wb => (others => '0'),
                                c1 => "000", c2 => "000");

    -- top-2 of three keys
    procedure p_top2(a, b, c : in t_key; signal o1, o2 : out t_key) is
    begin
        if a.k <= b.k and a.k <= c.k then
            o1 <= a; if b.k <= c.k then o2 <= b; else o2 <= c; end if;
        elsif b.k <= c.k then
            o1 <= b; if a.k <= c.k then o2 <= a; else o2 <= c; end if;
        else
            o1 <= c; if a.k <= b.k then o2 <= a; else o2 <= b; end if;
        end if;
    end procedure;

    -- 16-sector direction of (x, y): floor(angle / 22.5 deg), the angle from +x towards +y
    function f_sec(x, y : signed(9 downto 0)) return unsigned is
        variable ax, ay, mx, mn : unsigned(9 downto 0);
        variable hi : std_logic;
        variable o : unsigned(3 downto 0);
    begin
        if x(9) = '1' then ax := unsigned(not x); else ax := unsigned(x); end if;
        if y(9) = '1' then ay := unsigned(not y); else ay := unsigned(y); end if;
        if ax >= ay then mx := ax; mn := ay; else mx := ay; mn := ax; end if;
        if resize(mn, 11) >= resize(shift_right(mx, 2), 11) + resize(shift_right(mx, 3), 11) + resize(shift_right(mx, 5), 11) then
            hi := '1';
        else
            hi := '0';
        end if;
        if x(9) = '0' and y(9) = '0' then
            if ax >= ay then o := "000" & hi; else o := to_unsigned(3, 4) - ("000" & hi); end if;
        elsif x(9) = '1' and y(9) = '0' then
            if ax >= ay then o := to_unsigned(7, 4) - ("000" & hi); else o := to_unsigned(4, 4) + ("000" & hi); end if;
        elsif x(9) = '1' and y(9) = '1' then
            if ax >= ay then o := to_unsigned(8, 4) + ("000" & hi); else o := to_unsigned(11, 4) - ("000" & hi); end if;
        else
            if ax >= ay then o := to_unsigned(15, 4) - ("000" & hi); else o := to_unsigned(12, 4) + ("000" & hi); end if;
        end if;
        return o;
    end function;

    ---------------------------------------------------------------------------------------------- shell signals
    attribute no_rw_check : boolean;
    -- the camera: (Y >> 2) - 16 (or the Osc) summed over 8-pixel blocks
    signal s_wcol  : unsigned(10 downto 0) := (others => '0');
    signal s_lin   : unsigned(7 downto 0) := (others => '0');
    signal s_lav   : std_logic := '0';
    signal s_lc    : unsigned(2 downto 0) := (others => '0');
    signal s_acc, s_sum8 : unsigned(10 downto 0) := (others => '0');

    -- the camera map in cell space: 64 x 64 x 4, slot (cell row mod 64, cell column mod 64), written as the beam crosses
    -- each cell's centre (the write waits out the one clock whose read is consumed, so no read meets it)
    type t_cm is array (0 to 4095) of std_logic_vector(3 downto 0);
    signal cm : t_cm := (others => x"0");
    attribute no_rw_check of cm : signal is true;
    signal m_we2, m_pend : std_logic := '0';
    signal m_wa2, m_pa : unsigned(11 downto 0) := (others => '0');
    signal m_wd2, m_pd : std_logic_vector(3 downto 0) := x"0";
    -- the coverage of the two lines above (the vertical [1 2 1] on the line coverage)
    type t_cb is array (0 to 2047) of std_logic_vector(3 downto 0);
    signal cb1, cb2 : t_cb := (others => x"0");
    attribute no_rw_check of cb1 : signal is true;
    attribute no_rw_check of cb2 : signal is true;
    signal cb1_q, cb2_q, cb1_wd, cb2_wd : std_logic_vector(3 downto 0) := x"0";
    signal cb_ra, cb_wx, cb_wa : unsigned(10 downto 0) := (others => '0');
    signal cb_we, cb_av : std_logic := '0';
    signal cb1_f, cb2_f, y2a_b1 : unsigned(3 downto 0) := (others => '0');
    signal y2a_p : unsigned(5 downto 0) := (others => '0');
    signal cb_ln : unsigned(1 downto 0) := (others => '0');
    signal m_wa, m_ra : unsigned(11 downto 0) := (others => '0');
    signal m_wd, m_q : std_logic_vector(3 downto 0) := x"0";
    signal l_ctr, cur_ctr, m_b19 : std_logic := '0';              -- the line passes its cell row's centre
    signal m_we : std_logic := '0';

    -- the feeder tables: A (h - 128) / 256 and B (t - 128) / 128, rebuilt every field (written in the zone only)
    type t_tb is array (0 to 255) of std_logic_vector(15 downto 0);
    signal ta, tb, tc, td : t_tb := (others => x"0000");
    attribute no_rw_check of ta : signal is true;
    attribute no_rw_check of tb : signal is true;
    attribute no_rw_check of tc : signal is true;
    attribute no_rw_check of td : signal is true;
    signal ta_a, tb_a, tc_a, td_a, tw_a : unsigned(7 downto 0) := (others => '0');
    signal ta_q, tb_q, tc_q, td_q, ta_f, tb_f, tc_f, td_f : std_logic_vector(15 downto 0) := x"0000";
    signal tw_we : std_logic := '0';
    signal tw_da, tw_db : std_logic_vector(15 downto 0) := x"0000";
    signal tw_aa, tw_ab : signed(17 downto 0) := (others => '0');
    signal tw_run : std_logic := '0';

    -- oscillator source (Source = Osc): 2-D triangle lattice, 640 x 540 virtual px, drifting
    signal s_ox  : unsigned(15 downto 0) := (others => '0');
    signal s_oy  : unsigned(15 downto 0) := (others => '0');
    signal s_ot  : unsigned(7 downto 0) := (others => '0');
    signal s_oxs : unsigned(8 downto 0) := to_unsigned(102, 9);
    signal s_oys : unsigned(9 downto 0) := to_unsigned(121, 10);
    signal s_osum : unsigned(7 downto 0) := (others => '0');

    -- timing / zone / width
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_xsr  : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_xs   : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_ys   : unsigned(11 downto 0) := to_unsigned(256, 12);
    signal s_sd   : std_logic := '0';
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_zc   : unsigned(11 downto 0) := (others => '0');
    signal zr_zc  : unsigned(9 downto 0) := (others => '0');
    signal zr_zone, zr_hi : std_logic := '0';
    signal s_avq  : std_logic := '0';
    signal s_hcnt, s_wmax : unsigned(11 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := to_unsigned(1920, 12);

    -- knobs: glided (Q3), switches (latched per field), the mode (stepped, with edge hysteresis)
    signal s_g2 : unsigned(12 downto 0) := to_unsigned(1023 * 8, 13);
    signal s_g3 : unsigned(12 downto 0) := to_unsigned(512 * 8, 13);
    signal s_g4 : unsigned(12 downto 0) := to_unsigned(300 * 8, 13);
    signal s_g5 : unsigned(12 downto 0) := to_unsigned(420 * 8, 13);
    signal s_g6 : unsigned(12 downto 0) := to_unsigned(1023 * 8, 13);
    signal s_gp : unsigned(12 downto 0) := to_unsigned(600 * 8, 13);
    signal s_gm : unsigned(12 downto 0) := (others => '0');
    signal s_gd : signed(14 downto 0) := (others => '0');
    signal s_gr : unsigned(9 downto 0) := (others => '0');
    signal z_gp  : std_logic_vector(1 downto 0) := "00";
    signal z_gc  : unsigned(2 downto 0) := (others => '0');
    signal z_grun : std_logic := '0';
    signal c_mode : unsigned(2 downto 0) := (others => '0');
    signal c_man, c_off, c_nest, c_pal, c_osc : std_logic := '0';

    -- per-field laws
    signal z_lgs  : unsigned(11 downto 0) := to_unsigned(1700, 12);   -- log2 S, Q8 octaves
    signal z_lgx, z_lgy : unsigned(11 downto 0) := to_unsigned(1700, 12);
    signal z_gq   : signed(10 downto 0) := (others => '0');
    signal z_e    : unsigned(12 downto 0) := (others => '0');
    signal z_ea   : unsigned(3 downto 0) := (others => '0');
    signal z_exa  : unsigned(7 downto 0) := (others => '0');
    signal z_bre, z_lng, z_wph, z_rph : unsigned(15 downto 0) := (others => '0');
    signal z_t0, z_t1 : unsigned(15 downto 0) := (others => '0');
    signal z_pu   : unsigned(31 downto 0) := (others => '0');
    signal z_lys  : unsigned(9 downto 0) := (others => '0');
    signal c_core : unsigned(11 downto 0) := (others => '0');          -- the Cells nucleus: 0.3 S (Q3 px)
    signal c_kux  : unsigned(16 downto 0) := to_unsigned(4096, 17);   -- 2^20 / Sx (Q20 cell per virtual px)
    signal c_du   : unsigned(17 downto 0) := to_unsigned(4096, 18);   -- per pixel
    signal c_dv   : unsigned(17 downto 0) := to_unsigned(4096, 18);   -- per field line
    signal c_u0, c_v0 : unsigned(31 downto 0) := (others => '0');
    signal c_aq   : unsigned(9 downto 0) := to_unsigned(500, 10);
    signal c_bq   : unsigned(7 downto 0) := to_unsigned(52, 8);       -- = the K5 default (420) / 8
    signal c_hw   : unsigned(7 downto 0) := to_unsigned(24, 8);       -- leading half-width, virtual px Q3
    signal c_sx, c_sy : unsigned(11 downto 0) := to_unsigned(100, 12); -- cell size, virtual px
    signal c_sexp : unsigned(3 downto 0) := to_unsigned(7, 4);
    signal c_dg   : unsigned(15 downto 0) := to_unsigned(7500, 16);    -- the crack-distance gain S x 75
    signal c_hwi  : unsigned(9 downto 0) := to_unsigned(96, 10);       -- the Nest outline's distance (Q3)
    signal c_kq   : unsigned(3 downto 0) := to_unsigned(15, 4);    -- K6: 0 .. 15 (the camera's share in 16ths)
    signal c_kn   : unsigned(4 downto 0) := (others => '0');
    signal c_hw8 : unsigned(8 downto 0) := (others => '0');
    signal c_hwc, c_l8 : unsigned(7 downto 0) := (others => '0');
    signal c_ilo, c_ihi : signed(11 downto 0) := (others => '0');
    signal c_lang, c_wph, c_rph : unsigned(7 downto 0) := (others => '0');
    signal c_x0v  : unsigned(10 downto 0) := (others => '0');          -- virtual x of the first pixel

    -- field serial multiply: acc = a x b
    signal z_sh0, z_sh1, z_sh2 : unsigned(3 downto 0) := (others => '0');
    signal r_ex_s : unsigned(15 downto 0) := (others => '0');
    signal r_ex_a : unsigned(7 downto 0) := (others => '0');
    signal r_ex_q, r_ex_f : unsigned(15 downto 0) := (others => '0');

    -- generated avid
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc  : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt : unsigned(11 downto 0) := (others => '0');
    signal g_wm1 : unsigned(11 downto 0) := to_unsigned(1919, 12);
    signal g_start : std_logic := '0';

    ---------------------------------------------------------------------------------------------- engine signals
    -- line context (the line being prepared / drawn)
    signal l_vn   : unsigned(31 downto 0) := (others => '0');   -- V of the next line to prepare
    signal l_y    : unsigned(19 downto 0) := (others => '0');   -- virtual y of the next line, Q8
    signal l_go, l_go1, l_go2, l_go3 : std_logic := '0';
    signal l_end  : unsigned(4 downto 0) := (others => '0');
    signal x_cj   : unsigned(11 downto 0) := (others => '0');
    signal x_fy   : unsigned(9 downto 0) := (others => '0');
    signal x_ua0  : unsigned(31 downto 0) := (others => '0');
    signal x_dab  : unsigned(1 downto 0) := "00";               -- stream B = A + half a cell: 00 none, 01 +, 11 -
    signal cur_fy : unsigned(9 downto 0) := (others => '0');

    -- beam / DDA (u = U of stream A at the NEXT pixel)
    signal b_u    : unsigned(31 downto 0) := (others => '0');
    signal k_ph   : unsigned(1 downto 0) := "00";               -- sample phase of the current clock
    signal l_rot  : std_logic := '0';
    signal sm_ca, sm_cb : unsigned(11 downto 0) := (others => '0');-- the sample's cells in rows A, B
    signal sm_fa, sm_fb : unsigned(9 downto 0) := (others => '0');-- the sample's fractions
    signal cur_cj : unsigned(11 downto 0) := (others => '0');

    -- candidate generator
    type t_cnd is record
        k  : unsigned(13 downto 0);
        tn : unsigned(7 downto 0);
        id : unsigned(8 downto 0);        -- row (0 = A, 1 = B) & cell column mod 256
    end record;
    constant C_CNDMAX : t_cnd := (k => (others => '1'), tn => (others => '0'), id => (others => '0'));
    type t_cq is record
        tn : unsigned(7 downto 0);
        e  : signed(11 downto 0);
        id : unsigned(8 downto 0);
        k0 : std_logic;
    end record;
    constant C_CQ0 : t_cq := (tn => (others => '0'), e => (others => '0'), id => (others => '0'), k0 => '0');
    type t_cqa is array (1 to 12) of t_cq;
    signal cq : t_cqa := (others => C_CQ0);
    signal c0_i : unsigned(11 downto 0) := (others => '0');
    signal c0_jt, x_jta, x_jtb, cur_jta, cur_jtb : unsigned(31 downto 0) := (others => '0');
    signal c0_e  : signed(11 downto 0) := (others => '0');
    signal c0_id : unsigned(8 downto 0) := (others => '0');
    signal c1_a, c2_a, c3_a, c4_a : unsigned(31 downto 0) := (others => '0');
    signal c7_px, c7_py : signed(10 downto 0) := (others => '0');
    signal c8_dx, c8_dy : signed(12 downto 0) := (others => '0');
    signal c9_ma, c9_mb : unsigned(11 downto 0) := (others => '0');
    signal c10_ah, c10_am, c10_al, c10_bh, c10_bm, c10_bl : unsigned(11 downto 0) := (others => '0');
    signal c11, t1, t2, r_t1, r_t2 : t_cnd := C_CNDMAX;

    -- post (per sample)
    signal p_dlt : unsigned(13 downto 0) := (others => '0');
    signal p_acc : unsigned(31 downto 0) := (others => '0');
    signal p_d   : unsigned(9 downto 0) := (others => '0');
    signal p_sec : unsigned(3 downto 0) := (others => '0');
    signal p_wa, p_wb : unsigned(3 downto 0) := (others => '0');
    signal p_mc  : unsigned(7 downto 0) := (others => '0');
    signal p_mr  : unsigned(7 downto 0) := (others => '0');
    signal m_cq  : unsigned(3 downto 0) := (others => '0');
    signal p_cam : unsigned(5 downto 0) := (others => '0');
    signal p0, p1, i_cur, i_nxt : t_smp := C_SMP0;

    -- pixel stage
    type t_lite is record
        tn  : unsigned(7 downto 0);
        sec : unsigned(3 downto 0);
        cam : unsigned(7 downto 0);
        wa, wb : unsigned(3 downto 0);
        d   : unsigned(9 downto 0);
    end record;
    constant C_LITE0 : t_lite := (tn => (others => '0'), sec => (others => '0'), cam => (others => '0'),
                                  wa => (others => '0'), wb => (others => '0'), d => (others => '1'));
    signal x1_lc, x1_ln, x2 : t_lite := C_LITE0;
    signal x1_ds  : unsigned(9 downto 0) := (others => '0');
    signal x1_fr  : signed(11 downto 0) := (others => '0');
    signal x1_k   : unsigned(1 downto 0) := "00";
    signal x1_j, x2_j, y1_j, y2_j, y3_j : unsigned(1 downto 0) := "00";
    signal y1_cov, y1_halo, y1_ins, y1_ech, y1_hue : unsigned(3 downto 0) := (others => '0');
    signal y1_sh  : signed(7 downto 0) := (others => '0');
    signal y1_ring : unsigned(5 downto 0) := (others => '0');
    signal y1_base : unsigned(8 downto 0) := (others => '0');
    signal y1_par : std_logic := '0';
    signal y1_ccv : unsigned(3 downto 0) := (others => '0');
    signal y1_hal2 : unsigned(3 downto 0) := (others => '0');
    signal y2a_bk, y2a_t2 : signed(11 downto 0) := (others => '0');
    signal y2a_prod : signed(12 downto 0) := (others => '0');
    signal y2a_lnl : unsigned(7 downto 0) := (others => '0');
    signal y2a_m1, y2a_m2, y2a_hue : unsigned(3 downto 0) := (others => '0');
    signal y2_cn : unsigned(5 downto 0) := (others => '0');
    signal y2a_j, y3a_j : unsigned(1 downto 0) := (others => '0');
    signal y3a_q1, y3a_q2 : unsigned(12 downto 0) := (others => '0');
    signal p_bh, p_bc : unsigned(7 downto 0) := (others => '0');
    signal p_mm : unsigned(3 downto 0) := (others => '0');
    signal p_nb, p_dd : signed(9 downto 0) := (others => '0');
    signal p_qs : signed(14 downto 0) := (others => '0');
    signal p_hj : unsigned(1 downto 0) := (others => '0');
    signal y3a_hue : unsigned(3 downto 0) := (others => '0');
    signal p_vs : unsigned(19 downto 0) := (others => '0');
    signal z_l0 : unsigned(11 downto 0) := (others => '0');
    signal z_pp, z_ka, z_kb, z_aa, z_lim, z_ae : unsigned(12 downto 0) := (others => '0');
    signal z_g0, z_g1 : signed(10 downto 0) := (others => '0');
    signal z_pv : unsigned(31 downto 0) := (others => '0');
    signal z_k36, z_lk : unsigned(12 downto 0) := (others => '0');
    signal z_lsel : std_logic_vector(1 downto 0) := "00";
    signal z_lsub, z_lw, z_lh, z_lu, z_luv : std_logic := '0';
    signal z_lp : unsigned(31 downto 0) := (others => '0');
    signal p_ca, p_cb : unsigned(7 downto 0) := (others => '0');
    signal pr_same, pr_swap, x2a_keep : std_logic := '0';
    signal pr_tg, pr_df, pr_f3, x1_dd, x2a_dd, x2a_ndd : signed(11 downto 0) := (others => '0');
    signal x2a_lt : t_lite := C_LITE0;
    signal x2a_j, ya_j : unsigned(1 downto 0) := (others => '0');
    signal ya_eh, ya_ei, ya_en, ya_ec : signed(11 downto 0) := (others => '0');
    signal ya_vr, ya_vx, ya_vr2 : unsigned(7 downto 0) := (others => '0');
    signal ya_hue, ya_dome, ya_cam : unsigned(3 downto 0) := (others => '0');
    signal ya_s1, ya_s2 : unsigned(8 downto 0) := (others => '0');
    signal ya_par : std_logic := '0';
    signal ya_d : unsigned(9 downto 0) := (others => '0');
    signal y1_d   : unsigned(9 downto 0) := (others => '0');
    signal y2_hue : unsigned(3 downto 0) := (others => '0');
    signal y2_c : unsigned(5 downto 0) := (others => '0');
    signal y2_lnl, y2_pl : unsigned(7 downto 0) := (others => '0');
    signal y3_hue : unsigned(3 downto 0) := (others => '0');
    signal y3_lev : unsigned(8 downto 0) := (others => '0');
    signal r_pal_a : unsigned(9 downto 0) := (others => '0');
    signal r_pal_q, p_col : std_logic_vector(31 downto 0) := (others => '0');
    signal s_y46, s_u46, s_v46 : unsigned(9 downto 0) := to_unsigned(512, 10);

    -- output conditioning: [1 2 1]/4 on Y, U and V, luma 13/16, the blanking gate (stages 40 .. 45)
    signal o_y1, o_y2, o_u1, o_u2, o_v1, o_v2 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_y41, s_u41, s_v41, s_y42, s_u42, s_v42, s_y43, s_u43, s_v43, s_y44, s_u44, s_v44 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_y45 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u45, s_v45 : unsigned(9 downto 0) := to_unsigned(512, 10);
    constant C_KY : unsigned(9 downto 0) := unsigned(C_CR_K(31 downto 22));
    constant C_KU : unsigned(9 downto 0) := unsigned(C_CR_K(21 downto 12));
    constant C_KV : unsigned(9 downto 0) := unsigned(C_CR_K(11 downto 2));

    -- s_gav_sr(k) = generated avid of the stage-(k+2) pixel: taps 0, 1 in fabric, 28 .. 43 from a ring delay
    type t_bit_shift is array (0 to C_LAT - 1) of std_logic;
    signal s_gav_sr   : t_bit_shift := (others => '0');
    type t_ar is array (0 to 255) of std_logic_vector(3 downto 0);
    signal ar : t_ar := (others => "0000");
    attribute no_rw_check of ar : signal is true;
    signal a_q  : std_logic_vector(3 downto 0) := "0000";
    signal a_rp : unsigned(7 downto 0) := (others => '0');
    type t_yr is array (0 to 255) of std_logic_vector(3 downto 0);
    signal yr : t_yr := (others => "1111");
    attribute no_rw_check of yr : signal is true;
    signal y_wp, y_rp : unsigned(7 downto 0) := (others => '0');
    signal y_q  : std_logic_vector(3 downto 0) := "1111";

begin

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    -- g_avid and the sample phase through a block-RAM ring: written as s_gav_sr(0) would be, read back as
    -- s_gav_sr(28) / the interpolation stage's phase (stage 30), then on in fabric
    p_ar : process(clk)
    begin
        if rising_edge(clk) then
            a_q <= ar(to_integer(a_rp));
            ar(to_integer(y_wp)) <= '0' & std_logic_vector(k_ph) & g_avid;
            a_rp <= y_wp - 27;
        end if;
    end process p_ar;

    p_yr : process(clk)
    begin
        if rising_edge(clk) then
            y_q <= yr(to_integer(y_rp));
            yr(to_integer(y_wp)) <= '0' & data_in.field_n & data_in.vsync_n & data_in.hsync_n;
            y_wp <= y_wp + 1;
            y_rp <= y_wp - (C_LAT - 2);
        end if;
    end process p_yr;

    p_cm : process(clk)
    begin
        if rising_edge(clk) then
            m_q <= cm(to_integer(m_ra));
            if m_we2 = '1' then cm(to_integer(m_wa2)) <= m_wd2; end if;
        end if;
    end process p_cm;

    -- the map write waits out the clock whose read is consumed (the read registered at the end of k_ph 3)
    p_cmw : process(clk)
    begin
        if rising_edge(clk) then
            m_we2 <= '0';
            if m_we = '1' or m_pend = '1' then
                if k_ph /= 2 then
                    m_we2 <= '1'; m_pend <= '0';
                    if m_we = '1' then m_wa2 <= m_wa; m_wd2 <= m_wd; else m_wa2 <= m_pa; m_wd2 <= m_pd; end if;
                elsif m_we = '1' then
                    m_pend <= '1'; m_pa <= m_wa; m_pd <= m_wd;
                end if;
            end if;
        end if;
    end process p_cmw;

    -- the line coverage of the two lines above (read for the stage-34 pixel, written from Y2b)
    p_cb1 : process(clk)
    begin
        if rising_edge(clk) then
            cb1_q <= cb1(to_integer(cb_ra));
            if cb_we = '1' then cb1(to_integer(cb_wa)) <= cb1_wd; end if;
        end if;
    end process p_cb1;
    p_cb2 : process(clk)
    begin
        if rising_edge(clk) then
            cb2_q <= cb2(to_integer(cb_ra));
            if cb_we = '1' then cb2(to_integer(cb_wa)) <= cb2_wd; end if;
        end if;
    end process p_cb2;

    p_ta : process(clk)
    begin
        if rising_edge(clk) then
            ta_q <= ta(to_integer(ta_a));
            if tw_we = '1' then ta(to_integer(tw_a)) <= tw_da; end if;
        end if;
    end process p_ta;

    p_tb : process(clk)
    begin
        if rising_edge(clk) then
            tb_q <= tb(to_integer(tb_a));
            if tw_we = '1' then tb(to_integer(tw_a)) <= tw_db; end if;
        end if;
    end process p_tb;

    p_tc : process(clk)
    begin
        if rising_edge(clk) then
            tc_q <= tc(to_integer(tc_a));
            if tw_we = '1' then tc(to_integer(tw_a)) <= tw_da; end if;
        end if;
    end process p_tc;

    p_td : process(clk)
    begin
        if rising_edge(clk) then
            td_q <= td(to_integer(td_a));
            if tw_we = '1' then td(to_integer(tw_a)) <= tw_db; end if;
        end if;
    end process p_td;

    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            r_ex_q  <= unsigned(C_CR_EXP2(to_integer(r_ex_a)));
            r_pal_q <= C_CR_PAL(to_integer(r_pal_a));
        end if;
    end process p_rom;

    ---------------------------------------------------------------------------
    -- Controls, vblank zone, per-field sequencer (one small operation per zone
    -- clock; the zone is quasi-static but timed at the pixel clock), the feeder
    -- table writer, and the one per-line product (outside the zone)
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
        variable v_g  : signed(10 downto 0);
        variable v_e  : unsigned(12 downto 0);
        variable v_t  : unsigned(15 downto 0);
        variable v_k  : unsigned(9 downto 0);
        variable v_b  : signed(11 downto 0);
        variable v_f  : unsigned(10 downto 0);
        variable v_lb : unsigned(12 downto 0);
        variable v_uv : unsigned(31 downto 0);
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            s_xsr <= f_vstep_x(s_tid);

            -- vblank zone: no avid for 1024 clocks
            if data_in.avid = '1' then
                s_idle <= (others => '0');
            elsif s_idle /= 1023 then
                s_idle <= s_idle + 1;
            end if;
            if s_idle = 1023 then s_zone <= '1'; else s_zone <= '0'; end if;
            s_zone_d <= s_zone;
            s_zgo <= s_zone and not s_zone_d;
            if s_zone = '0' then
                s_zc <= (others => '0');
            elsif s_zc /= 4095 then
                s_zc <= s_zc + 1;
            end if;

            -- width: source avid pixels per line, max over the field
            s_avq <= data_in.avid;
            if data_in.avid = '1' then
                s_hcnt <= s_hcnt + 1;
            elsif s_avq = '1' then
                if s_hcnt > s_wmax then s_wmax <= s_hcnt; end if;
                s_hcnt <= (others => '0');
            end if;

            if s_zgo = '1' then
                s_w <= s_wmax; s_wmax <= (others => '0');
                c_man  <= registers_in(6)(0);
                c_off  <= registers_in(6)(1);
                c_nest <= registers_in(6)(2);
                c_pal  <= registers_in(6)(3);
                c_osc  <= registers_in(6)(4);
                s_xs   <= s_xsr;
                s_ys   <= f_vstep_y(s_tid);
                z_lys  <= f_lys(s_tid);
                if s_xsr = 4 then s_sd <= '1'; else s_sd <= '0'; end if;
                case to_integer(s_xsr) is
                    when 4      => s_oxs <= to_unsigned(204, 9);
                    when 3      => s_oxs <= to_unsigned(153, 9);
                    when others => s_oxs <= to_unsigned(102, 9);
                end case;
                -- K1 Mode: eight equal zones, a new zone latched only 8 counts inside it, except at the two ends
                v_k := unsigned(registers_in(0));
                if v_k < 8 then
                    c_mode <= "000";
                elsif v_k > 1015 then
                    c_mode <= "111";
                elsif v_k(6 downto 3) /= "0000" and v_k(6 downto 3) /= "1111" then
                    c_mode <= v_k(9 downto 7);
                end if;
                -- the free-running modulators
                z_bre <= z_bre + 40;      -- breathing, 27 s
                z_lng <= z_lng + 27;      -- the light, 40 s per turn
                z_wph <= z_wph + 24;      -- the wash, 45 s
                z_rph <= z_rph + 182;     -- the cones' rings, 6 s
                z_t0  <= z_t0 + 48 + shift_left(resize(c_bq, 16), 1);   -- orbit clocks, faster with K5 Drift:
                z_t1  <= z_t1 + 28 + resize(c_bq, 16);                  --   7 / 14 s at the default, 3.6 / 7 s at 100 %
                z_pu  <= z_pu + 291;      -- pan: 1/60 cell per second (V at 0.625 of U)
            end if;
            g_wm1 <= s_w - 1;
            s_oys <= f_oys(s_tid);

            -- shared glide (1/8 of the gap per field, +-2 deadband; +-4 on the camera channel)
            if s_zgo = '1' then
                z_gp <= "00"; z_gc <= "000"; z_grun <= '1';
            elsif z_grun = '1' then
                case z_gp is
                    when "00" =>
                        case to_integer(z_gc) is
                            when 0      => s_gm <= s_g2; s_gr <= unsigned(registers_in(1));
                            when 1      => s_gm <= s_g3; s_gr <= unsigned(registers_in(2));
                            when 2      => s_gm <= s_g4; s_gr <= unsigned(registers_in(3));
                            when 3      => s_gm <= s_g5; s_gr <= unsigned(registers_in(4));
                            when 4      => s_gm <= s_g6; s_gr <= unsigned(registers_in(5));
                            when others => s_gm <= s_gp; s_gr <= unsigned(registers_in(7));
                        end case;
                        z_gp <= "11";
                    when "11" =>
                        s_gd <= signed(resize(s_gr & "000", 15)) - signed(resize(s_gm, 15));
                        z_gp <= "01";
                    when "01" =>
                        if s_gd > 32 or s_gd < -32 or (z_gc /= 4 and (s_gd > 16 or s_gd < -16)) then
                            s_gd <= shift_right(s_gd, 3);
                        else
                            s_gd <= (others => '0');
                        end if;
                        z_gp <= "10";
                    when others =>
                        case to_integer(z_gc) is
                            when 0      => s_g2 <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                            when 1      => s_g3 <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                            when 2      => s_g4 <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                            when 3      => s_g5 <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                            when 4      => s_g6 <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                            when others => s_gp <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                        end case;
                        z_gp <= "00";
                        if z_gc = 5 then z_grun <= '0'; end if;
                        z_gc <= z_gc + 1;
                end case;
            end if;

            -- exp2 ROM (zone use): address z, the fabric copy valid at z + 3, one shared shifter (valid z + 4)
            r_ex_f <= r_ex_q;
            z_sh1 <= z_sh0; z_sh2 <= z_sh1;
            r_ex_s <= shift_right(r_ex_f, to_integer(z_sh2));

            zr_zone <= s_zone; zr_zc <= s_zc(9 downto 0); zr_hi <= '0';
            if s_zc(11 downto 10) = "00" then zr_hi <= '1'; end if;
            if zr_zone = '1' and zr_hi = '1' then
                case to_integer(zr_zc) is
                    -- log2 S = 9 - 4.06 p (Q8 octaves: 2304 .. 1266, S = 512 .. 31) + breathing +-0.03 octave; the K4 half-width
                    -- law; the jitter A = 0.547 J, at most 0.55 - 2 B (the 2 x 2 window's exactness); the grain (+-1.6 octaves
                    -- on one axis, deadband +-8 around 512); one adder per term per state
                    when 30 =>
                        if z_bre(15) = '1' then v_t := not z_bre; else v_t := z_bre; end if;
                        z_l0  <= to_unsigned(2296, 12) + resize(shift_right(v_t, 11), 12);           -- 2304 + breathing (-8 .. 7)
                        z_pp  <= resize(s_gp(12 downto 3), 13) + resize(s_gp(12 downto 9), 13);       -- p + p / 64
                        z_ka  <= resize(shift_right(s_g4(12 downto 3), 1), 13) + resize(shift_right(s_g4(12 downto 3), 2), 13);
                        z_kb  <= resize(shift_right(s_g4(12 downto 3), 5), 13) + resize(shift_right(s_g4(12 downto 3), 6), 13);
                        z_aa  <= resize(shift_right(s_g2(12 downto 3), 1), 13) + resize(shift_right(s_g2(12 downto 3), 4), 13);
                        z_lim <= to_unsigned(563, 13) - shift_left(resize(s_g5(12 downto 6), 13), 1);
                        z_g0  <= signed(resize(s_g3(12 downto 3), 11)) - 512;
                        z_pv  <= shift_right(z_pu, 1) + shift_right(z_pu, 3);
                    when 31 =>
                        z_lgs <= z_l0 - resize(z_pp, 12);
                        z_e   <= z_ka + z_kb;                                                            -- 0.797 k4
                        z_ae  <= z_aa - resize(shift_right(s_g2(12 downto 3), 6), 13);
                        if c_off = '1' and z_lim > 112 then z_lim <= to_unsigned(112, 13); end if;   -- Offset: a plain honeycomb
                        if z_g0 > 8 then z_g1 <= z_g0 - 8; elsif z_g0 < -8 then z_g1 <= z_g0 + 8; else z_g1 <= (others => '0'); end if;
                    when 32 =>
                        if z_ae > z_lim then c_aq <= resize(z_lim, 10); else c_aq <= resize(z_ae, 10); end if;
                        z_gq <= shift_right(z_g1, 1) + shift_right(z_g1, 2) + shift_right(z_g1, 4);
                    when 33 =>
                        if z_gq(10) = '0' then
                            z_lgx <= z_lgs + resize(unsigned(z_gq(9 downto 0)), 12); z_lgy <= z_lgs;
                        else
                            z_lgx <= z_lgs; z_lgy <= z_lgs + resize(unsigned(-z_gq), 12);
                        end if;
                    -- the exp2 laws: one lookup per clock (the address at z, the shifted value at z + 4); the multiplying
                    -- constants ride in the exponent as Q8 logarithms (960: 2536, 720: 2430, 540: 2324, 75: 1595, 2.4: 323,
                    -- 3: 406, 1.5: 150)
                    -- (one shared exponent adder, e = K +- B: each state sets up the NEXT state's law in registers)
                    when 34 =>                                                     -- 2^20 / Sx (kU, for the anisotropy only)
                        if c_off = '1' then z_lgy <= z_lgy - 53; end if;
                    when 38 => c_kux <= resize(r_ex_s, 17);
                    when 40 => c_dv <= shift_left(resize(r_ex_s, 18), 2);
                    when 41 => c_du <= shift_left(resize(r_ex_s, 18), 1);
                    when 44 => c_dg <= r_ex_s;
                               c_sexp <= z_lgs(11 downto 8);
                    when 45 => c_core <= resize(r_ex_s, 12);
                    when 46 => c_hw <= resize(r_ex_s, 8);
                    when 47 =>
                        c_hwi <= resize(r_ex_s, 10) + 24;
                        c_kq   <= s_g6(12 downto 9);                                        -- K6: the camera's share, 0 .. 15 / 16
                        c_lang <= z_lng(15 downto 8);
                        c_wph  <= z_wph(15 downto 8);
                        c_rph  <= z_rph(15 downto 8);
                        c_bq   <= resize(s_g5(12 downto 6), 8);                     -- B = K5 / 8 cell (Q10: 0 .. 127)
                    when others => null;
                end case;
            end if;

            -- the law setup for the NEXT zone count (counts 32 .. 47, decoded from the low bits: a shallow decode)
            z_lw <= '0'; z_lh <= '0'; z_lu <= '0'; z_luv <= '0';
            if zr_zone = '1' and zr_hi = '1' and zr_zc(9 downto 4) = "000010" then
                case to_integer(zr_zc(3 downto 0)) is
                    when 1 =>                                                      -- (34) 2^20 / Sx (kU)
                        z_lk <= to_unsigned(5120, 13); z_lsel <= "00"; z_lsub <= '1'; z_lw <= '1';
                    when 3 =>                                                      -- (36) dV = 2^20 / Sy x ys / 256 (/ 4)
                        z_lk <= z_k36; z_lsel <= "01"; z_lsub <= '1'; z_lw <= '1';
                    when 4 =>                                                      -- (37) dU = 2^20 / Sx x (virtual px per pixel)
                        case to_integer(s_xs) is
                            when 4      => z_lk <= to_unsigned(4864 + 256, 13);
                            when 3      => z_lk <= to_unsigned(4864 + 150, 13);
                            when others => z_lk <= to_unsigned(4864, 13);
                        end case;
                        z_lsel <= "00"; z_lsub <= '1'; z_lw <= '1';
                    when 5 =>                                                      -- (38) 960 (SD 720) x 2^20 / Sx / 1024
                        if s_sd = '1' then z_lk <= to_unsigned(5120 + 2430 - 2560, 13);
                        else z_lk <= to_unsigned(5120 + 2536 - 2560, 13); end if;
                        z_lsel <= "00"; z_lsub <= '1'; z_lw <= '1';
                    when 6 =>                                                      -- (39) 540 x 2^20 / Sy / 1024
                        z_lk <= to_unsigned(5120 + 2324 - 2560, 13); z_lsel <= "01"; z_lsub <= '1'; z_lw <= '1';
                    when 7 =>                                                      -- (40) S x 75, the crack-distance gain
                        if c_man = '1' then z_lk <= to_unsigned(1339, 13);         --   (Manhattan / 2: its axis edges climb D ~1.6x faster)
                        else z_lk <= to_unsigned(1595, 13); end if;
                        z_lsel <= "10"; z_lsub <= '0'; z_lw <= '1';
                    when 8 =>                                                      -- (41) 2.4 S, the Cells nucleus
                        z_lk <= to_unsigned(323, 13); z_lsel <= "10"; z_lsub <= '0'; z_lw <= '1';
                    when 9 =>                                                      -- (42) hw (Q3), the U pan origin
                        z_lk <= (others => '0'); z_lsel <= "11"; z_lsub <= '0'; z_lh <= '1'; z_lw <= '1';
                        z_lp <= z_pu; z_lu <= '1';
                    when 10 =>                                                     -- (43) 3 hw (the Nest outline), the V pan origin
                        z_lk <= to_unsigned(406, 13); z_lsel <= "11"; z_lsub <= '0'; z_lh <= '1'; z_lw <= '1';
                        z_lp <= z_pv; z_lu <= '1'; z_luv <= '1';
                    when others => null;
                end case;
            end if;

            -- the shared law adder (operands set up in the count before): e = K +- B -> the exp2 ROM address and shift
            if z_lw = '1' then
                case z_lsel is
                    when "00"   => v_lb := resize(z_lgx, 13);
                    when "01"   => v_lb := resize(z_lgy, 13);
                    when "10"   => v_lb := resize(z_lgs, 13);
                    when others => v_lb := z_e;
                end case;
                if z_lsub = '1' then v_e := z_lk + (not v_lb) + 1; else v_e := z_lk + v_lb; end if;
                z_exa <= v_e(7 downto 0);
                if z_lh = '1' then z_sh0 <= 12 - resize(v_e(10 downto 8), 4); else z_sh0 <= 15 - v_e(11 downto 8); end if;
            end if;
            if z_lu = '1' then                                                 -- the pan origins, one subtractor
                v_uv := z_lp - shift_left(resize(r_ex_s, 32), 10);
                if z_luv = '0' then c_u0 <= v_uv; else c_v0 <= v_uv; end if;
            end if;

            -- the feeder tables, rebuilt from zc 220: TA(h) = A (h - 128) / 256, TB(t) = B (t - 128) / 128
            tw_we <= '0';
            if s_zone = '1' and s_zc = 220 then
                tw_run <= '1'; tw_a <= (others => '1');
                tw_aa <= -signed(resize(shift_left(resize(c_aq, 17), 7), 18));
                tw_ab <= -signed(resize(shift_left(resize(c_bq, 17), 7), 18));
            elsif tw_run = '1' then
                tw_we <= '1';
                tw_a  <= tw_a + 1;
                tw_da <= std_logic_vector(resize(shift_right(tw_aa, 8), 16));
                tw_db <= std_logic_vector(resize(shift_right(tw_ab, 7), 16));
                tw_aa <= tw_aa + signed(resize(c_aq, 18));
                tw_ab <= tw_ab + signed(resize(c_bq, 18));
                if tw_a = 254 then tw_run <= '0'; end if;
            end if;

            c_kn <= to_unsigned(16, 5) - resize(c_kq, 5);
            z_k36 <= to_unsigned(4608, 13) + resize(z_lys, 13);
            c_hw8 <= resize(c_hw, 9) + 8;                                     -- per-field constants for the pixel stage
            c_hwc <= resize(shift_right(c_hw, 1), 8) + 16;
            c_ilo <= signed(resize(c_hwi, 12)) - signed(resize(c_hwc, 12));
            c_ihi <= signed(resize(c_hwi, 12)) + signed(resize(c_hwc, 12));
            c_l8 <= 8 - c_lang;
            s_gav_sr(0) <= g_avid; s_gav_sr(1) <= s_gav_sr(0);
            s_gav_sr(29) <= a_q(0);
            for i in 30 to C_LAT - 1 loop s_gav_sr(i) <= s_gav_sr(i - 1); end loop;
        end if;
    end process p_ctrl;

    ---------------------------------------------------------------------------
    -- Generated avid (parity-locked start 3/4 clocks after the source's avid
    -- rise, field-latched width)
    ---------------------------------------------------------------------------
    p_gavid : process(clk)
    begin
        if rising_edge(clk) then
            g_hsq <= data_in.hsync_n;
            g_hsr <= g_hsq and not data_in.hsync_n;
            g_avq <= data_in.avid;
            g_avr <= data_in.avid and not g_avq;

            if g_hsr = '1' then
                g_ph  <= '0';
                g_arm <= '1';
            else
                g_ph <= not g_ph;
            end if;
            g_rsr <= g_rsr(1 downto 0) & '0';
            if g_avr = '1' and g_arm = '1' then
                g_arm    <= '0';
                g_rsr(0) <= '1';
                g_sel    <= g_ph xor g_par;
                if g_ph = '1' then
                    if g_pc /= 15 then g_pc <= g_pc + 1; end if;
                else
                    if g_pc /= 0 then g_pc <= g_pc - 1; end if;
                end if;
            end if;
            if g_pc = 15 then g_par <= '1';
            elsif g_pc = 0 then g_par <= '0'; end if;

            if g_start = '1' then
                g_avid <= '1';
                g_cnt  <= (others => '0');
            elsif g_avid = '1' then
                g_cnt <= g_cnt + 1;
                if g_cnt = g_wm1 or g_hsr = '1' then
                    g_avid <= '0';
                end if;
            end if;
        end if;
    end process p_gavid;
    g_start <= '1' when (g_sel = '0' and g_rsr(1) = '1') or (g_sel = '1' and g_rsr(2) = '1') else '0';

    ---------------------------------------------------------------------------
    -- Source side: oscillator (a drifting triangle lattice) or camera luma
    -- ((Y >> 2) - 16), averaged over 8-pixel cells, each cell slewed down the
    -- screen (one pole per line, 1/4 .. 1/16 by mode; the first line of a field
    -- loads directly; the state lives in the cell store), slewed across (two
    -- one-pole filters, 1/4 per pixel), then sampled into the camera map at each
    -- map cell's centre on the map row's sampling line
    ---------------------------------------------------------------------------
    p_src : process(clk)
        variable v_l : unsigned(7 downto 0);
        variable v_s : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            if data_in.avid = '1' then
                s_ox <= s_ox + s_oxs;
            elsif s_avq = '1' then
                s_ox <= shift_left(resize(s_ot, 16), 7);
                s_oy <= s_oy + s_oys;
            end if;
            if s_zone = '1' then s_oy <= shift_left(resize(s_ot, 16), 6) + shift_left(resize(s_ot, 16), 5); end if;
            if s_zgo = '1' then s_ot <= s_ot + 1; end if;
            v_s := resize(f_tri7(s_ox(15 downto 8)), 8) + resize(f_tri7(s_oy(15 downto 8)), 8);
            s_osum <= v_s;

            -- 1: sample ; 2: sum eight (the camera is held per cell, so no further filtering is needed: each cell's
            -- slot takes the latest 8-pixel average as the beam crosses its centre)
            if c_osc = '1' then
                s_lin <= s_osum;
            else
                v_l := unsigned(data_in.y(9 downto 2));
                if v_l > 16 then s_lin <= v_l - 16; else s_lin <= (others => '0'); end if;
            end if;
            s_lav <= data_in.avid;
            s_lc  <= s_wcol(2 downto 0);
            if data_in.avid = '1' then s_wcol <= s_wcol + 1; else s_wcol <= (others => '0'); end if;
            if s_lav = '1' then
                if s_lc = 0 then s_acc <= resize(s_lin, 11); else s_acc <= s_acc + s_lin; end if;
                if s_lc = 7 then s_sum8 <= s_acc + s_lin; end if;
            end if;
        end if;
    end process p_src;

    -- the exp2 ROM address (the zone's laws)
    r_ex_a <= z_exa;

    ---------------------------------------------------------------------------
    -- Line context: prepared after each line ends (and in the zone for line 0):
    -- the cell row, sub-row, the second row (the nearer neighbour), the stream
    -- offsets, the first column centres, the two rows' map rows
    ---------------------------------------------------------------------------
    p_line : process(clk)
        variable v_f : signed(11 downto 0);
        variable v_j : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            l_go <= '0';
            if s_zone = '1' then
                l_end <= (others => '0');
                if s_zc = 50 then l_vn <= c_v0; end if;
                if s_zc = 60 then l_go <= '1'; end if;
            elsif s_gav_sr(0) = '1' and g_avid = '0' then
                l_end <= to_unsigned(1, 5);
            elsif l_end /= 0 then
                l_end <= l_end + 1;
                if l_end = 16 then l_go <= '1'; end if;
            end if;
            l_go1 <= l_go;
            if l_go = '1' then
                x_cj  <= l_vn(31 downto 20);
                x_fy  <= l_vn(19 downto 10);
                -- stream A = the line's own row (parity p), stream B = the nearer neighbour row (parity 1 - p)
                if c_off = '1' and l_vn(20) = '1' then x_ua0 <= c_u0 - to_unsigned(524288, 32); else x_ua0 <= c_u0; end if;
                if c_off = '0' then x_dab <= "00"; elsif l_vn(20) = '1' then x_dab <= "01"; else x_dab <= "11"; end if;
                -- the two rows' hash terms (j << 16) + (j << 8) (stream B = the nearer neighbour row)
                x_jta <= shift_left(resize(l_vn(31 downto 20), 32), 16) + shift_left(resize(l_vn(31 downto 20), 32), 8);
                if l_vn(19) = '1' then v_j := l_vn(31 downto 20) + 1; else v_j := l_vn(31 downto 20) - 1; end if;
                x_jtb <= shift_left(resize(v_j, 32), 16) + shift_left(resize(v_j, 32), 8);
                -- this line crosses its cell row's centre (the camera map is written here)
                v_f := signed(resize(l_vn(19 downto 10), 12)) - signed(resize(c_dv(17 downto 10), 12));
                if l_vn(19) = '1' and v_f < 512 then l_ctr <= '1'; else l_ctr <= '0'; end if;
                l_vn  <= l_vn + resize(c_dv, 32);
            end if;
        end if;
    end process p_line;

    ---------------------------------------------------------------------------
    -- Beam: U of stream A one pixel ahead; the sample phase; at phase 3 the next
    -- sample's cells and fractions in both rows' frames, the column centres
    ---------------------------------------------------------------------------
    p_beam : process(clk)
        variable v_ub : unsigned(12 downto 0);
        variable v_d  : unsigned(12 downto 0);
        variable v_u  : unsigned(31 downto 0);
    begin
        if rising_edge(clk) then
            if x_dab = "01" then v_d := to_unsigned(1, 13); elsif x_dab = "11" then v_d := (others => '1'); else v_d := (others => '0'); end if;
            if g_start = '1' or (k_ph = 3 and l_rot = '1') then
                if g_start = '1' then v_u := x_ua0; else v_u := b_u; end if;
                v_ub := v_u(31 downto 19) + v_d;
                sm_ca <= v_u(31 downto 20); sm_fa <= v_u(19 downto 10);
                sm_cb <= v_ub(12 downto 1); sm_fb <= v_ub(0) & v_u(18 downto 10);
            end if;
            if g_start = '1' then
                k_ph <= "00";
                b_u  <= x_ua0 + resize(c_du, 32);
                cur_fy <= x_fy; cur_cj <= x_cj; cur_ctr <= l_ctr; cur_jta <= x_jta; cur_jtb <= x_jtb;
                l_rot <= '1';
            else
                k_ph <= k_ph + 1;
                if g_avid = '1' then b_u <= b_u + resize(c_du, 32); end if;
            end if;
            if l_go = '1' then l_rot <= '0'; end if;
            -- the camera map: on the line through its row's centre, each cell's slot takes the slewed camera luma as
            -- the beam crosses the cell's centre (the half-cell bit of U rises)
            m_we <= '0';
            if g_avid = '1' and cur_ctr = '1' and b_u(19) = '1' and m_b19 = '0' then
                m_we <= '1';
                m_wa <= cur_cj(5 downto 0) & b_u(25 downto 20);
                m_wd <= std_logic_vector(s_sum8(10 downto 7));
            end if;
            if g_avid = '1' then m_b19 <= b_u(19); else m_b19 <= '1'; end if;
        end if;
    end process p_beam;

    ---------------------------------------------------------------------------
    -- Candidate generator (one per clock, the 2 x 2 window of the sample): at phase k,
    -- candidate k = column (0: the sample's cell, 1: the neighbour toward the pixel's
    -- half) x row (0, 1: the own row A; 2, 3: the nearer neighbour row B).  Cell (i, j)
    -- -> 32-bit hash -> the point (tables A (h - 1/2), B tri(phase + clock), Q10) ->
    -- dx, dy (Q10) -> the key (Euclid dx^2 + dy^2, Manhattan (|dx| + |dy|)^2, Q10 cell^2)
    -- -> the sample's running top two (with the winner's and second's payload)
    ---------------------------------------------------------------------------
    p_cand : process(clk)
        variable v_a  : unsigned(31 downto 0);
        variable v_ph : unsigned(15 downto 0);
        variable v_t  : unsigned(15 downto 0);
        variable v_p  : signed(12 downto 0);
        variable v_d  : signed(13 downto 0);
        variable v_ci : unsigned(11 downto 0);
        variable v_fx : unsigned(9 downto 0);
        variable v_r  : std_logic;
        variable v_s  : unsigned(23 downto 0);
        variable v_k  : unsigned(13 downto 0);
    begin
        if rising_edge(clk) then
            -- C0: the candidate
            v_r := k_ph(1);                         -- 0 = row A, 1 = row B
            if v_r = '0' then v_ci := sm_ca; v_fx := sm_fa; else v_ci := sm_cb; v_fx := sm_fb; end if;
            if k_ph(0) = '1' then
                if v_fx(9) = '1' then v_ci := v_ci + 1; c0_e <= to_signed(1024, 12) - signed(resize(v_fx, 12));
                else v_ci := v_ci - 1; c0_e <= to_signed(-1024, 12) - signed(resize(v_fx, 12)); end if;
            else
                c0_e <= -signed(resize(v_fx, 12));
            end if;
            c0_i <= v_ci;
            if v_r = '0' then c0_jt <= cur_jta; else c0_jt <= cur_jtb; end if;    -- (j << 16) + (j << 8), per line
            c0_id <= v_r & v_ci(7 downto 0);
            -- C1: input spreading ; C2 .. C4: three add / xor-shift rounds (worst neighbour correlation 0.014)
            c1_a <= c0_jt + (shift_left(resize(c0_i, 32), 21) or resize(c0_i, 32));   -- (j<<16 | i) + (j<<8) + (i<<21)
            v_a := c1_a + shift_left(c1_a, 13);
            c2_a <= v_a xor shift_right(v_a, 7);
            v_a := c2_a + shift_left(c2_a, 3);
            c3_a <= v_a xor shift_right(v_a, 6);
            v_a := c3_a + shift_left(c3_a, 13);
            c4_a <= v_a xor shift_right(v_a, 12);
            -- C5: the table addresses (home offsets, orbit triangles in quadrature) and the tone
            ta_a <= c4_a(7 downto 0);
            tc_a <= c4_a(15 downto 8);
            if c4_a(31) = '0' then v_t := z_t0; else v_t := z_t1; end if;
            v_ph := shift_left(resize(c4_a(29 downto 24), 16), 10) + v_t;
            if v_ph(15) = '1' then tb_a <= not v_ph(14 downto 7); else tb_a <= v_ph(14 downto 7); end if;
            v_ph := v_ph + 16384;
            if v_ph(15) = '1' then td_a <= not v_ph(14 downto 7); else td_a <= v_ph(14 downto 7); end if;
            cq(5).tn <= c4_a(23 downto 16);
            -- (C5: the tables) C6: fabric copies ; C7: the point
            ta_f <= ta_q; tb_f <= tb_q; tc_f <= tc_q; td_f <= td_q;
            v_p := to_signed(512, 13) + resize(signed(ta_f(9 downto 0)), 13) + resize(signed(tb_f(9 downto 0)), 13);
            c7_px <= v_p(10 downto 0);
            v_p := to_signed(512, 13) + resize(signed(tc_f(9 downto 0)), 13) + resize(signed(td_f(9 downto 0)), 13);
            c7_py <= v_p(10 downto 0);
            -- C8: the offsets (Q10)
            v_d := resize(c7_px, 14) + resize(cq(8).e, 14);
            c8_dx <= v_d(12 downto 0);
            v_d := resize(c7_py, 14) - signed(resize(cur_fy, 14));
            if cq(8).id(8) = '1' then
                if cur_fy(9) = '1' then v_d := v_d + 1024; else v_d := v_d - 1024; end if;
            end if;
            c8_dy <= v_d(12 downto 0);
            -- C9: |dx|, |dy| (ones' complement), the metric's operands: Euclid |dx| / 2, |dy| / 2; Manhattan (|dx| + |dy|) / 4
            if c8_dx(12) = '1' then v_k := resize(unsigned(not c8_dx(10 downto 0)), 14); else v_k := resize(unsigned(c8_dx(10 downto 0)), 14); end if;
            if c8_dy(12) = '1' then v_s := resize(unsigned(not c8_dy(10 downto 0)), 24); else v_s := resize(unsigned(c8_dy(10 downto 0)), 24); end if;
            if c_man = '1' then
                v_k := v_k + resize(v_s(10 downto 0), 14);
                c9_ma <= resize(v_k(11 downto 2), 12); c9_mb <= (others => '0');
            else
                c9_ma <= resize(v_k(10 downto 1), 12); c9_mb <= resize(v_s(10 downto 1), 12);
            end if;
            -- C10: squarer partial products (5 + 5 bits)
            c10_ah <= resize(c9_ma(9 downto 5) * c9_ma(9 downto 5), 12);
            c10_am <= resize(c9_ma(9 downto 5) * c9_ma(4 downto 0), 12);
            c10_al <= resize(c9_ma(4 downto 0) * c9_ma(4 downto 0), 12);
            c10_bh <= resize(c9_mb(9 downto 5) * c9_mb(9 downto 5), 12);
            c10_bm <= resize(c9_mb(9 downto 5) * c9_mb(4 downto 0), 12);
            c10_bl <= resize(c9_mb(4 downto 0) * c9_mb(4 downto 0), 12);
            -- C11: the key (Q10 cell^2, saturating at 14 bits)
            --   (a_h^2 << 10 and a_l^2 never overlap: each square's outer partials are one word, two adder levels)
            v_s := resize(c10_ah(9 downto 0) & c10_al(9 downto 0), 24) + resize(c10_bh(9 downto 0) & c10_bl(9 downto 0), 24)
                 + shift_left(resize(c10_am, 24) + resize(c10_bm, 24), 6);
            if c_man = '1' then v_k := v_s(19 downto 6); else v_k := v_s(21 downto 8); end if;
            c11 <= (k => v_k, tn => cq(11).tn, id => cq(11).id);
            -- C12: the sample's running top two (candidate 0 of a sample loads)
            if cq(12).k0 = '1' then
                t1 <= c11; t2 <= C_CNDMAX;
            elsif c11.k < t1.k then
                t2 <= t1; t1 <= c11;
            elsif c11.k < t2.k then
                t2 <= c11;
            end if;
            -- the candidate tags
            cq(1).e <= c0_e; cq(1).id <= c0_id; cq(1).k0 <= '0';
            if k_ph = 1 then cq(1).k0 <= '1'; end if;
            for k in 2 to 12 loop
                if k /= 5 then cq(k) <= cq(k - 1); else cq(5).e <= cq(4).e; cq(5).id <= cq(4).id; cq(5).k0 <= cq(4).k0; end if;
            end loop;
        end if;
    end process p_cand;

    ---------------------------------------------------------------------------
    -- Post (once per sample, scheduled by the sample phase; T = the sample's first
    -- clock; the top two are final at T+17): the crack distance D = (F2^2 - F1^2) x
    -- S x 75 / 2^14 (Q3 virtual px; the same width along each edge) on a four-step
    -- serial multiply; the plate's hashed tilt; the camera map
    -- and the wash at the winner's cell; T+24 the bundle for the pixel stage
    ---------------------------------------------------------------------------
    p_post : process(clk)
        variable v_w  : unsigned(7 downto 0);
        variable v_cm : unsigned(7 downto 0);
        variable v_s  : unsigned(19 downto 0);
        variable v_g  : unsigned(3 downto 0);
        variable v_r  : unsigned(7 downto 0);
        variable v_s0, v_s1 : unsigned(19 downto 0);
        variable v_d  : unsigned(9 downto 0);
        variable v_qs : signed(11 downto 0);
    begin
        if rising_edge(clk) then
            if k_ph = 1 then r_t1 <= t1; r_t2 <= t2; end if;
            if k_ph = 2 then
                p_dlt <= r_t2.k - r_t1.k;
                p0.tn <= r_t1.tn;
                p0.sec <= r_t1.tn(1 downto 0) & r_t1.tn(7 downto 6);      -- the plate's tilt (Facets, Plates)
                p0.c1 <= r_t1.id(8) & r_t1.id(1 downto 0); p0.c2 <= r_t2.id(8) & r_t2.id(1 downto 0);
                -- the winner cell's row (A = the line's row, B = the neighbour row), its camera-map slot
                if r_t1.id(8) = '0' then v_r := cur_cj(7 downto 0); elsif cur_fy(9) = '1' then v_r := cur_cj(7 downto 0) + 1; else v_r := cur_cj(7 downto 0) - 1; end if;
                m_ra <= v_r(5 downto 0) & r_t1.id(5 downto 0);
                p_mc <= r_t1.id(7 downto 0); p_mr <= v_r;
            end if;
            -- D: four serial steps of delta x G (G = S x 75, per field), four bits of G per step
            case to_integer(k_ph) is
                when 3      => v_g := c_dg(3 downto 0);
                when 0      => v_g := c_dg(7 downto 4);
                when 1      => v_g := c_dg(11 downto 8);
                when others => v_g := c_dg(15 downto 12);
            end case;
            -- (pipelined: the step's partial product is registered, the accumulator adds it one clock later)
            v_s0 := (others => '0'); v_s1 := (others => '0');
            if v_g(0) = '1' then v_s0 := resize(p_dlt, 20); end if;
            if v_g(1) = '1' then v_s0 := v_s0 + shift_left(resize(p_dlt, 20), 1); end if;
            if v_g(2) = '1' then v_s1 := shift_left(resize(p_dlt, 20), 2); end if;
            if v_g(3) = '1' then v_s1 := v_s1 + shift_left(resize(p_dlt, 20), 3); end if;
            p_vs <= v_s0 + v_s1;
            case to_integer(k_ph) is
                when 0      => p_acc <= resize(p_vs, 32);
                when 1      => p_acc <= p_acc + shift_left(resize(p_vs, 32), 4);
                when 2      => p_acc <= p_acc + shift_left(resize(p_vs, 32), 8);
                when others => p_acc <= p_acc + shift_left(resize(p_vs, 32), 12);
            end case;
            -- D (Q3 virtual px) = delta x G / 2^14, saturating at 1023: final after the k3 step, taken at k0
            if p_acc(31 downto 24) /= 0 then v_d := (others => '1'); else v_d := p_acc(23 downto 14); end if;
            if k_ph = 3 then
                -- the wash: about one cycle across the screen at any zoom (the cell coordinates x 2^(sexp - 4))
                v_w := shift_left(p_mc + shift_left(p_mr, 1), to_integer(c_sexp) - 4) + c_wph;
                if v_w(7) = '1' then p_wa <= not v_w(6 downto 3); else p_wa <= v_w(6 downto 3); end if;
                v_w := shift_left(shift_left(p_mc, 1) + shift_left(p_mr, 1) + p_mr, to_integer(c_sexp) - 4) - c_wph;
                if v_w(7) = '1' then p_wb <= not v_w(6 downto 3); else p_wb <= v_w(6 downto 3); end if;
            end if;
            m_cq <= unsigned(m_q);
            -- the plate value: K6 cross-fades the hashed tone Bh to the camera level Bc held for the plate,
            -- Bh + ((Bc - Bh) k) / 16 (= (Bh (16 - k) + Bc k) / 16); Bc = floor + 12 max(m - 2, 0) (Glaze 36, Ember 12);
            -- the plate's own hue step fades the same way.  k0: Bh ; k1: floor - Bh, m - 2 ; k2: Bc - Bh ;
            -- k3: (Bc - Bh) k, the hue step ; k0: the load
            if k_ph = 0 then
                if c_pal = '0' then
                    p_bh <= to_unsigned(44, 8) + shift_left(resize(p0.tn(7 downto 4), 8), 1) + shift_left(resize(p_wb, 8), 1) + resize(p_wb, 8);
                else
                    p_bh <= to_unsigned(16, 8) + resize(p0.tn(7 downto 4), 8) + resize(shift_right(p_wb, 1), 8);
                end if;
            end if;
            if k_ph = 1 then
                if m_cq > 2 then p_mm <= m_cq - 2; else p_mm <= (others => '0'); end if;
                if c_pal = '0' then p_nb <= to_signed(36, 10) - signed(resize(p_bh, 10));
                else p_nb <= to_signed(12, 10) - signed(resize(p_bh, 10)); end if;
            end if;
            if k_ph = 2 then
                p_dd <= signed(resize(shift_left(resize(p_mm, 8), 3) + shift_left(resize(p_mm, 8), 2), 10)) + p_nb;
            end if;
            if k_ph = 3 then
                p_qs <= p_dd * signed('0' & c_kq);
                v_cm := resize(p1.tn(3 downto 2) * c_kn, 8);
                p_hj <= v_cm(5 downto 4);
            end if;
            if k_ph = 2 then p1 <= p0; p1.wa <= p_wa; p1.wb <= p_wb; end if;
            if k_ph = 0 then
                i_cur <= i_nxt;
                i_nxt <= p1; i_nxt.d <= v_d;
                v_qs := signed(resize(p_bh, 12)) + resize(shift_right(p_qs, 4), 12);
                i_nxt.cam <= unsigned(v_qs(7 downto 0));
                i_nxt.tn(3 downto 2) <= p_hj;
                -- the interpolation's case and target, prepared with the load (the pixel stage's j = 0 needs neither)
                if i_nxt.c1 = p1.c1 then pr_same <= '1'; else pr_same <= '0'; end if;
                if i_nxt.c1 = p1.c2 or i_nxt.c2 = p1.c1 then pr_swap <= '1'; else pr_swap <= '0'; end if;
                if i_nxt.c1 = p1.c1 then pr_tg <= signed(resize(v_d, 12)); else pr_tg <= -signed(resize(v_d, 12)); end if;
            end if;
        end if;
    end process p_post;

    ---------------------------------------------------------------------------
    -- Pixel stage (registers from stage 30): the pixel's j (0 .. 3) inside its
    -- sample; the crack distance interpolated between the sample and the next
    -- (across facing winners the signed distance decides the identity); the
    -- Mode -> palette
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_j   : unsigned(1 downto 0);
        variable v_fr, v_ad : signed(11 downto 0);
        variable v_lv  : signed(11 downto 0);
        variable v_x   : unsigned(7 downto 0);
        variable v_sh  : signed(7 downto 0);
        variable v_r   : unsigned(7 downto 0);
        variable v_l   : unsigned(8 downto 0);
        variable v_lt  : t_lite;
        variable v_nx  : std_logic;
        variable v_c   : unsigned(3 downto 0);
        variable v_ci  : unsigned(3 downto 0);
        variable v_q   : unsigned(12 downto 0);
        variable v_eh, v_ei, v_en : signed(11 downto 0);
        variable v_ca, v_cb : unsigned(3 downto 0);
        variable v_bs  : unsigned(11 downto 0);
        variable v_s6  : unsigned(5 downto 0);
    begin
        if rising_edge(clk) then
            -- X1 (stage 31): the interpolated signed distance.  The case (same winner / facing winners / other) and
            -- the target came with the sample's load; df = target - D(cur) is formed at j = 0 and 3/4 df at j = 1
            -- (j = 0 needs neither: its fraction is 0 and every case gives D(cur) there)
            v_j := unsigned(a_q(2 downto 1));
            if v_j = 0 then pr_df <= pr_tg - signed(resize(i_cur.d, 12)); end if;
            if v_j = 1 then pr_f3 <= shift_right(pr_df, 1) + shift_right(pr_df, 2); end if;
            case to_integer(v_j) is
                when 0      => v_fr := (others => '0');
                when 1      => v_fr := shift_right(pr_df, 2);
                when 2      => v_fr := shift_right(pr_df, 1);
                when others => v_fr := pr_f3;
            end case;
            x1_dd <= signed(resize(i_cur.d, 12)) + v_fr;
            if pr_same = '1' then x1_k <= "00"; elsif pr_swap = '1' then x1_k <= "01"; else x1_k <= "10"; end if;
            x1_j <= v_j;
            x1_lc <= (tn => i_cur.tn, sec => i_cur.sec, cam => i_cur.cam, wa => i_cur.wa, wb => i_cur.wb, d => i_cur.d);
            x1_ln <= (tn => i_nxt.tn, sec => i_nxt.sec, cam => i_nxt.cam, wa => i_nxt.wa, wb => i_nxt.wb, d => i_nxt.d);

            -- X2 (stage 32): the identity (the signed distance's sign across facing winners); D = |signed distance|
            -- (saturating), or the held sample's own D
            if x1_k = "00" then v_nx := '0';
            elsif x1_k = "01" then if x1_dd < 0 then v_nx := '1'; else v_nx := '0'; end if;
            elsif x1_j >= 2 then v_nx := '1';
            else v_nx := '0'; end if;
            if v_nx = '1' then v_lt := x1_ln; else v_lt := x1_lc; end if;
            if x1_k /= "10" then
                if x1_dd < 0 then v_ad := -x1_dd; else v_ad := x1_dd; end if;
                if v_ad > 1023 then v_lt.d := (others => '1'); else v_lt.d := unsigned(v_ad(9 downto 0)); end if;
            end if;
            x2 <= v_lt; x2_j <= x1_j;

            -- Y1 (stage 33): coverages and the modes' terms (the per-field constants hw + 8, hw / 2 + 16 and 8 - light
            -- are registered, so each term is at most two short carry chains)
            v_lv := shift_right(signed(resize(c_hw8, 12)) - signed(resize(x2.d, 12)), 1);   -- the line: (hw + 1 px - D) / 2,
            if v_lv < 0 then y1_cov <= (others => '0'); elsif v_lv > 8 then y1_cov <= to_unsigned(8, 4); else y1_cov <= unsigned(v_lv(3 downto 0)); end if;   -- a 2-px ramp each side
            v_eh := signed(resize(x2.d, 12)) - signed(resize(c_hw, 12));                -- D - hw
            if v_eh <= 0 then y1_hal2 <= to_unsigned(8, 4);                             -- S9 Halo: a 32-px glow of the line colour
            elsif v_eh >= 256 then y1_hal2 <= (others => '0');
            else y1_hal2 <= to_unsigned(8, 4) - unsigned(v_eh(7 downto 5)); end if;
            if v_eh <= 0 then y1_halo <= to_unsigned(8, 4);                             -- the halo: 16 px ramp
            elsif v_eh >= 128 then y1_halo <= (others => '0');
            else y1_halo <= to_unsigned(8, 4) - unsigned(v_eh(7 downto 4)); end if;
            -- Nest: a second, inner outline at 3 hw + 3 px inside the edge ((hw / 2 + 2 px - |D - hwi|) / 2: never one row thin)
            --   = min(clip((D - lo) / 2), clip((hi - D) / 2)), lo / hi = hwi -+ (hw / 2 + 2 px), per field
            v_ei := shift_right(signed(resize(x2.d, 12)) - c_ilo, 1);
            v_en := shift_right(c_ihi - signed(resize(x2.d, 12)), 1);
            if v_ei < 0 then v_ca := (others => '0'); elsif v_ei > 8 then v_ca := to_unsigned(8, 4); else v_ca := unsigned(v_ei(3 downto 0)); end if;
            if v_en < 0 then v_cb := (others => '0'); elsif v_en > 8 then v_cb := to_unsigned(8, 4); else v_cb := unsigned(v_en(3 downto 0)); end if;
            if v_ca < v_cb then y1_ins <= v_ca; else y1_ins <= v_cb; end if;
            -- one barrel for Shatter and Cones: 4 D >> (sexp - 4) (the cones' D >> (sexp - 3) is its bits 10 .. 3)
            v_bs := shift_right(shift_left(resize(x2.d, 12), 2), to_integer(c_sexp) - 4);
            -- Shatter: echo lines parallel to the cracks (a soft tent per period), fading with D
            v_r := v_bs(7 downto 0) - c_rph;
            if v_r(7) = '1' then v_x := not v_r; else v_x := v_r; end if;
            if v_x(6 downto 5) /= "11" or x2.d(9) = '1' then y1_ech <= (others => '0');
            elsif x2.d(8) = '0' then y1_ech <= '0' & v_x(4 downto 2);
            else y1_ech <= "00" & v_x(4 downto 3); end if;
            v_x := shift_left(resize(x2.sec, 8), 4) + c_l8;                              -- the facet: cos(sector - light)
            if v_x(7) = '1' then v_sh := signed(resize(v_x(6 downto 0), 8)) - 64; else v_sh := to_signed(64, 8) - signed(resize(v_x(6 downto 0), 8)); end if;
            y1_sh <= v_sh;
            v_r := v_bs(10 downto 3) + c_rph;                                            -- the cones: rings of D (~ 8 per cell)
            if v_r(7) = '1' then y1_ring <= not v_r(6 downto 1); else y1_ring <= v_r(6 downto 1); end if;
            y1_hue <= x2.tn(3 downto 2) + x2.wa;
            if c_pal = '0' and x2.d(9 downto 7) /= "000" then y1_base <= resize(x2.cam, 9) + 8;            -- the Glaze dome
            elsif c_pal = '0' then y1_base <= resize(x2.cam, 9) + resize(x2.d(6 downto 4), 9);
            else y1_base <= resize(x2.cam, 9); end if;
            y1_par <= x2.tn(7);
            v_lv := shift_right(signed(resize(x2.d, 12)) - signed(c_core), 1);          -- the nucleus: a 2-px ramp past the core radius
            if v_lv < 0 then y1_ccv <= (others => '0'); elsif v_lv > 8 then y1_ccv <= to_unsigned(8, 4); else y1_ccv <= unsigned(v_lv(3 downto 0)); end if;
            y1_d <= x2.d;
            y1_j <= x2_j;
            -- the coverage of the two lines above: read for the stage-32 pixel, fabric copies at stage 33
            if a_q(0) = '1' then cb_ra <= cb_ra + 1; else cb_ra <= (others => '0'); end if;          -- (a_q(0): the stage-31 pixel's avid)
            if s_gav_sr(31) = '1' then cb_wx <= cb_wx + 1; else cb_wx <= (others => '0'); end if;
            cb1_f <= unsigned(cb1_q); cb2_f <= unsigned(cb2_q);
            cb_av <= s_gav_sr(32);
            if s_zone = '1' then cb_ln <= "00";
            elsif cb_av = '1' and s_gav_sr(32) = '0' and cb_ln /= 2 then cb_ln <= cb_ln + 1; end if;

            -- Y2a (stage 34): the Mode as a recipe, level = T1 + K + T2 (K a per-Mode constant):
            --   T1 the base: plate (Glass, Facets, Cones, Cells, Plates), dark ground base / 16 (Cracks, Shatter),
            --      material or plate (Inlay); T2 the addend: Facets shade / 2, Cones ring, Cells +-halo x 8, Plates
            --      bevel - shade x halo / 16 (its product alone in this stage, selected in Y2b), the camera in the
            --      dark ground, the Inlay material; the line level; the coverage in two halves; the hue
            case to_integer(c_mode) is
                when 1 | 7  => v_lv := signed(resize(y1_base(8 downto 2), 12)) + 8;
                when 6      => if y1_par = '1' then v_lv := (others => '0'); else v_lv := signed(resize(y1_base, 12)); end if;
                when 2 | 5  => v_lv := signed(resize(y1_base, 12));
                               if c_pal = '1' then v_lv := v_lv + 16; end if;
                when 3      => if c_pal = '1' then v_lv := signed(resize(y1_base, 12)) + 10; else v_lv := signed(resize(y1_base, 12)) - 30; end if;
                when others => v_lv := signed(resize(y1_base, 12));
            end case;
            y2a_bk <= v_lv;
            y2a_prod <= y1_sh * signed('0' & y1_halo);
            case to_integer(c_mode) is
                when 2      => v_lv := resize(shift_right(y1_sh, 1), 12);
                when 3      => v_lv := signed(resize(y1_ring, 12));
                when 4      => if c_pal = '0' then v_lv := -signed(shift_left(resize(y1_halo, 12), 3));
                               else v_lv := signed(shift_left(resize(y1_halo, 12), 3)); end if;
                when 6      => if y1_par = '1' then v_lv := to_signed(96, 12); else v_lv := (others => '0'); end if;
                when others => v_lv := (others => '0');
            end case;
            y2a_t2 <= v_lv;
            case to_integer(c_mode) is
                when 1      => y2a_lnl <= to_unsigned(116, 8);
                when 5      => y2a_lnl <= to_unsigned(2, 8);
                when 6      => y2a_lnl <= to_unsigned(126, 8);
                when 7      => y2a_lnl <= to_unsigned(112, 8);
                when others => if c_pal = '0' then y2a_lnl <= (others => '0'); else y2a_lnl <= to_unsigned(120, 8); end if;
            end case;
            v_c := y1_cov;
            if (c_mode = 1 or (c_mode = 0 and c_pal = '1')) and ('0' & y1_halo(3 downto 1)) > v_c then v_c := '0' & y1_halo(3 downto 1); end if;
            if c_mode = 2 or c_mode = 5 then
                if y1_d < 16 then v_c := to_unsigned(8, 4) - resize(y1_d(3 downto 1), 4); else v_c := (others => '0'); end if;
            end if;
            if c_mode = 4 then v_c := y1_ccv; end if;                                    -- Cells: no line, the nucleus
            if c_nest = '1' and y1_hal2 > v_c then v_c := y1_hal2; end if;
            y2a_m1 <= v_c;
            -- the two lines above: b2 + 2 b1 (the field's second line takes 3 b1)
            if cb_ln = 1 then y2a_p <= resize(cb1_f, 6) + shift_left(resize(cb1_f, 6), 1);
            else y2a_p <= resize(cb2_f, 6) + shift_left(resize(cb1_f, 6), 1); end if;
            y2a_b1 <= cb1_f;
            if c_mode = 7 and y1_ech > y1_ins then y2a_m2 <= y1_ech; else y2a_m2 <= y1_ins; end if;
            if c_mode = 6 then
                if y1_cov > 4 then y2a_hue <= "0011";
                elsif y1_par = '0' then y2a_hue <= y1_hue;                            -- the plates keep their glass
                elsif c_pal = '0' then y2a_hue <= "1110";                               -- the inlay: sage / violet
                else y2a_hue <= "1001"; end if;
            else
                y2a_hue <= y1_hue;
            end if;
            y2a_j <= y1_j;

            -- Y2b (stage 35): the plate level (clipped 0 .. 127), the coverage c = max of the halves and 8 - c
            if c_mode = 5 then v_lv := y2a_bk - resize(shift_right(y2a_prod, 4), 12);
            else v_lv := y2a_bk + y2a_t2; end if;
            if v_lv < 0 then y2_pl <= (others => '0'); elsif v_lv > 127 then y2_pl <= to_unsigned(127, 8); else y2_pl <= unsigned(v_lv(7 downto 0)); end if;
            if y2a_m2 > y2a_m1 then v_c := y2a_m2; else v_c := y2a_m1; end if;
            -- the vertical [1 2 1] down the two lines above: s = c(-2) + 2 c(-1) + c, 0 .. 32 (the field's first line 4 c)
            if cb_ln = 0 then v_s6 := shift_left(resize(v_c, 6), 2); else v_s6 := y2a_p + resize(v_c, 6); end if;
            y2_c <= v_s6; y2_cn <= to_unsigned(32, 6) - v_s6;
            cb_we <= '1'; cb_wa <= cb_wx; cb1_wd <= std_logic_vector(v_c); cb2_wd <= std_logic_vector(y2a_b1);
            y2_lnl <= y2a_lnl; y2_hue <= y2a_hue; y2_j <= y2a_j;

            -- Y3a (stage 36): plate -> line by the coverage, (pl (32 - s) + lnl s) / 32: the two products
            y3a_q1 <= resize(y2_pl(6 downto 0) * y2_cn, 13);
            y3a_q2 <= resize(y2_lnl(6 downto 0) * y2_c, 13);
            y3a_hue <= y2_hue; y3a_j <= y2_j;
            -- Y3b (stage 37): the sum
            v_q := y3a_q1 + y3a_q2;
            y3_lev <= resize(v_q(12 downto 5), 9); y3_hue <= y3a_hue; y3_j <= y3a_j;
            -- the 2-pixel dither (the output [1 2 1] cancels it exactly) -> the palette address (stage 38)
            v_l := y3_lev + resize(y3_j(0) & '0', 9);                                  -- a 2-pixel dither of half a level
            if v_l(8 downto 7) /= "00" then v_l := to_unsigned(127, 9); end if;
            r_pal_a <= c_pal & y3_hue & v_l(6 downto 2);
            -- (stage 39: the palette block RAM) ; stage 40: fabric copy ; stage 41: black off the generated avid
            p_col <= r_pal_q;
            if s_gav_sr(38) = '0' then
                s_y46 <= C_KY; s_u46 <= C_KU; s_v46 <= C_KV;
            else
                s_y46 <= unsigned(p_col(31 downto 22)); s_u46 <= unsigned(p_col(21 downto 12)); s_v46 <= unsigned(p_col(11 downto 2));
            end if;
        end if;
    end process p_pix;

    ---------------------------------------------------------------------------
    -- Output conditioning (the approved FIR form): [1 2 1]/4 on Y, U and V (the
    -- HD HDMI bar fix; it also cancels the 2-pixel palette dither exactly), luma
    -- scaled toward black (y - (d >> 3) - (d >> 4), white ~777), the blanking
    -- gate (stage 45 = C_LAT + 1)
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_s  : unsigned(11 downto 0);
        variable v_dl : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            o_y1 <= s_y46; o_y2 <= o_y1; o_u1 <= s_u46; o_u2 <= o_u1; o_v1 <= s_v46; o_v2 <= o_v1;
            -- 43: the FIR around o_y1 (the stage-42 pixel)
            v_s := resize(s_y46, 12) + shift_left(resize(o_y1, 12), 1) + resize(o_y2, 12); s_y41 <= v_s(11 downto 2);
            v_s := resize(s_u46, 12) + shift_left(resize(o_u1, 12), 1) + resize(o_u2, 12); s_u41 <= v_s(11 downto 2);
            v_s := resize(s_v46, 12) + shift_left(resize(o_v1, 12), 1) + resize(o_v2, 12); s_v41 <= v_s(11 downto 2);
            -- 44: luma 13/16
            if s_y41 > 64 then v_dl := s_y41 - 64; else v_dl := (others => '0'); end if;
            s_y42 <= s_y41 - shift_right(v_dl, 3) - shift_right(v_dl, 4);
            s_u42 <= s_u41; s_v42 <= s_v41;
            -- 45: blanking gate
            if s_gav_sr(C_LAT - 2) = '1' then
                s_y45 <= s_y42; s_u45 <= s_u42; s_v45 <= s_v42;
            else
                s_y45 <= to_unsigned(64, 10); s_u45 <= to_unsigned(512, 10); s_v45 <= to_unsigned(512, 10);
            end if;
        end if;
    end process p_out;

    data_out.y       <= std_logic_vector(s_y45);
    data_out.u       <= std_logic_vector(s_u45);
    data_out.v       <= std_logic_vector(s_v45);
    data_out.hsync_n <= y_q(0);
    data_out.vsync_n <= y_q(1);
    data_out.field_n <= y_q(2);
    data_out.avid    <= s_gav_sr(C_LAT - 1);


end architecture crystallite;
