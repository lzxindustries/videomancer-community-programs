-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Menger v0.1.0 -- Straightedge.  An endless zoom into the Sierpinski carpet (1916), the face of the Menger sponge,
-- Vicsek's box fractal and Cantor dust.  The plane is tiled by a top cell; every cell is split 3 x 3 (or 5 x 5) and
-- the subcells the rule removes are square holes, recursively.  The zoom point is a tile corner (or a tile's
-- top-edge midpoint), a self-similar point of the rule, so the zoom wraps exactly once per generation (x 3 / x 5).
-- Holes are flat greys stepped by their age (the largest white, each finer generation one step darker, growing in
-- from nothing); Ink is the XOR nesting (the carpet continues inverted inside every hole).  Luma only.
--
--   cascade   u = (a0 + pixel) mod C0 in x pixels (Q6); 8 stages of two comparators (K, 2K): digit + residual;
--             base 3: one stage per level, base 5: two (2P / 4P, then P / 2P).  y: the same, once per line.
--   level     removed = not mask(dx, dy); its distance to the hole's edge from the residuals (sides that face a
--             removed neighbour or the cell boundary are no edge); coverage clamp(d + 1/2) over one pixel.
--   depth     D = Q + Dc: levels below floor(D) are whole, level floor(D) grows (half-size t P / 2), finer ones absent
--   camera    the held block luma opens a white (Ink: black) window centred in every cell of the finest whole level
--             and the growing level (weights 1 - t and t), half-size up to the whole cell
--
--   K1  X        the zoom point, +-512 virtual px                                                     (glided)
--   K2  Y        the zoom point, +-256 virtual px                                                     (glided)
--   K3  Scale    a zoom offset of two generations over the travel                                    (glided)
--   K4  Rule     Carpet / Vicsek / Cross / Dust (stepped, 8-count hysteresis, both ends reachable)
--   K5  Drift    the endless zoom, in (right) or out (left): Hypnos SPEED, still within +-24 counts of the centre,
--                2^-12 .. 2^-4 generation per field
--   K6  Camera   how far the held luma opens the finest cells                                         (glided)
--   S7  Glide    Off = the knob value of this field, On = 1/16 of the gap per field (speed: 1/8)
--   S8  Base     3 (3 x 3 cells) / 5 (5 x 5 cells, its own five masks)
--   S9  Tone     Grey (holes in depth greys on black) / Ink (black and white, the holes XOR)
--   S10 Weight   Bold (filled holes) / Fine (a 2-px line inside the edge of every hole)
--   S11 Source   Video / Osc
--   P12 DEPTH    the generations drawn: 0 % = one, 100 % = five (base 5: three), down to ~2 px      (glided)
--
-- Sections (the integer model .straightedge_work/rb_menger/imodel.py mirrors each one):
--   [A] TIMING AND VIRTUAL COORDINATES   timing-ID steps, vblank zone, width, generated avid, sync delay
--   [B] CONTROLS                         +-1 hold, shared glide, switches
--   [C] FIELD SEQUENCER                  rule, zoom, cell sizes, zoom point, depth, greys, camera tables, drift
--   [D] SOURCE FIELD AND CAMERA GRID     luma or the Osc lattice, box, vertical one-pole, 32-px block samples
--   [E] LINE ENGINE                      the y cascade of the next line: digits, mask rows, side distances
--   [F] PIXEL PATH                       x DDA, cascade, level units, the growing level and the windows, tone
--   [G] OUTPUT CONDITIONING              luma [1 2 1]/4, luma 13/16 toward black, blanking gate
--
-- Timing: g_start is sampled at edge E0; "period k" is the clock after edge Ek.  The x DDA holds pixel i in period
-- i, the cascade stage k output in period k + 1, the level chain after unit k in period k + 4, the luma (s_y23)
-- pixel i in period 14 + i.  One latency (20) in every mode.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.menger_pkg.all;
use work.all;

architecture menger of program_top is
    constant C_LAT : integer := 20;   -- = processing_delay_clks

    -- TOML defaults: the glides start there
    constant C_DEF_K1  : integer := 512;
    constant C_DEF_K2  : integer := 512;
    constant C_DEF_K3  : integer := 60;
    constant C_DEF_K5  : integer := 680;
    constant C_DEF_K6  : integer := 1023;
    constant C_DEF_P12 : integer := 768;

    type t_int5 is array (0 to 4) of integer;
    constant C_W : t_int5 := (17, 15, 14, 12, 10);       -- cascade stage input widths (Q4 x px)

    ---------------------------------------------------------------------------
    -- [A] timing-ID steps
    ---------------------------------------------------------------------------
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
    -- x step in h (half virtual px) per pixel: 1080 = 2, 720p = 3, SD = 4 (SD = the centre 1440 virtual px)
    function f_vstep_x(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0 | 4 | 8 | 12 => return to_unsigned(4, 3);
            when 5 | 6 | 14     => return to_unsigned(3, 3);
            when others         => return to_unsigned(2, 3);
        end case;
    end function;
    -- interlaced modes (field lines are two pixels tall): 480i, 576i, 1080i
    function f_il(t : std_logic_vector(3 downto 0)) return std_logic is
    begin
        case to_integer(unsigned(t)) is
            when 0 | 8 | 1 | 2 | 10 => return '1';
            when others             => return '0';
        end case;
    end function;
    -- the y step per line in x pixels, Q6: ys / (2 xs)
    function f_yst(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(142, 8);
            when 4          => return to_unsigned(72, 8);
            when 8          => return to_unsigned(120, 8);
            when 12         => return to_unsigned(60, 8);
            when 1 | 2 | 10 => return to_unsigned(128, 8);
            when others     => return to_unsigned(64, 8);
        end case;
    end function;
    -- the camera's vertical one-pole: 1/2 per line (480i / 576i), 1/4 (480p / 576p / 1080i), 1/8 (720p / 1080p)
    function f_kv(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0 | 8               => return to_unsigned(1, 2);
            when 4 | 12 | 1 | 2 | 10 => return to_unsigned(2, 2);
            when others              => return to_unsigned(3, 2);
        end case;
    end function;
    -- the Osc lattice's y step: (y step * 121) >> 8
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
    function f_oxs(xs : unsigned(2 downto 0)) return unsigned is
    begin
        if xs = 4 then return to_unsigned(204, 9); elsif xs = 3 then return to_unsigned(153, 9); else return to_unsigned(102, 9); end if;
    end function;
    -- virtual px -> x px (Q15)
    function f_kx(xs : unsigned(2 downto 0)) return unsigned is
    begin
        if xs = 4 then return to_unsigned(16384, 16); elsif xs = 3 then return to_unsigned(21845, 16); else return to_unsigned(32768, 16); end if;
    end function;
    function f_tri7(v : unsigned(7 downto 0)) return unsigned is
    begin
        if v(7) = '1' then return not v(6 downto 0); else return v(6 downto 0); end if;
    end function;
    -- a Q4 distance (signed; negative = outside) -> 0 .. 48 (3 px); halved first on interlaced rasters
    function f_sat(x : signed; il : std_logic) return unsigned is
        variable v : signed(x'length - 1 downto 0) := x;
    begin
        if v(v'high) = '1' then return to_unsigned(0, 6);
        elsif il = '1' then
            if v(v'high downto 7) = 0 and v(6 downto 5) /= "11" then return unsigned(v(6 downto 1)); else return to_unsigned(48, 6); end if;
        else
            if v(v'high downto 6) = 0 and v(5 downto 4) /= "11" then return unsigned(v(5 downto 0)); else return to_unsigned(48, 6); end if;
        end if;
    end function;
    -- one row of the keep mask
    function f_row(m : unsigned(8 downto 0); y : unsigned(1 downto 0)) return unsigned is
    begin
        case to_integer(y) is
            when 0      => return m(2 downto 0);
            when 1      => return m(5 downto 3);
            when others => return m(8 downto 6);
        end case;
    end function;

    -- the stepped knob's zone: (k * 4) >> 10 (four rules)
    function f_zone(k : unsigned(9 downto 0)) return unsigned is
    begin
        return '0' & k(9 downto 8);
    end function;
    -- full-swing luma of a coverage step (0 .. 16): (876 m) >> 4
    function f_yc(m : unsigned(4 downto 0)) return unsigned is
        type t_y is array (0 to 31) of integer range 0 to 1023;
        constant C_Y : t_y := (0, 54, 109, 164, 219, 273, 328, 383, 438, 492, 547, 602, 657, 711, 766, 821, 876,
                               876, 876, 876, 876, 876, 876, 876, 876, 876, 876, 876, 876, 876, 876, 876);
    begin
        return to_unsigned(C_Y(to_integer(m)), 10);
    end function;

    attribute no_rw_check : boolean;

    -- [A] timing / zone / width
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_ys   : unsigned(11 downto 0) := to_unsigned(256, 12);
    signal s_xsr  : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_xs   : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_ilr, s_il : std_logic := '0';
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_avq  : std_logic := '0';
    signal s_hcnt, s_wmax : unsigned(11 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := to_unsigned(1920, 12);

    -- [A] generated avid
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc  : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt : unsigned(11 downto 0) := (others => '0');
    signal g_wm1 : unsigned(11 downto 0) := to_unsigned(1919, 12);
    signal g_start : std_logic := '0';

    type t_bit_shift is array (0 to C_LAT - 1) of std_logic;
    signal s_hsync_sr : t_bit_shift := (others => '1');
    signal s_vsync_sr : t_bit_shift := (others => '1');
    signal s_gav_sr   : t_bit_shift := (others => '0');
    signal s_field_q  : std_logic := '1';

    -- [B] knobs: glide accumulators (Q6) and their "moving" flags
    signal g_x : unsigned(15 downto 0) := to_unsigned(C_DEF_K1 * 64, 16);
    signal g_y : unsigned(15 downto 0) := to_unsigned(C_DEF_K2 * 64, 16);
    signal g_p : unsigned(15 downto 0) := to_unsigned(C_DEF_K3 * 64, 16);
    signal g_c : unsigned(15 downto 0) := to_unsigned(C_DEF_K6 * 64, 16);
    signal g_s : unsigned(15 downto 0) := to_unsigned(C_DEF_P12 * 64, 16);
    signal s_vgs : signed(16 downto 0) := to_signed((C_DEF_K5 - 512) * 64, 17);   -- Drift speed glide, Q6
    signal s_gm, s_gd : signed(16 downto 0) := (others => '0');
    signal s_gr : unsigned(9 downto 0) := (others => '0');
    signal s_gmv, s_ge : std_logic := '0';
    signal z_mv : std_logic_vector(7 downto 0) := (others => '0');
    signal z_gp, z_gc : unsigned(2 downto 0) := (others => '0');
    signal z_grun : std_logic := '0';
    signal s_glide : std_logic := '1';
    signal s_nest, s_ink, s_fine, s_src : std_logic := '0';
    signal s_k4 : unsigned(9 downto 0) := (others => '0');

    -- [C] ROM
    signal r_ex_a : unsigned(7 downto 0) := (others => '0');
    signal r_ex_q, r_exf : unsigned(15 downto 0) := (others => '0');

    -- [C] sequencer, its serial multiplier (right-shifting product) and its loop
    signal q_go, q_run, q_kick : std_logic := '0';
    signal q_st : unsigned(6 downto 0) := (others => '0');
    signal m_a, m_hi : unsigned(19 downto 0) := (others => '0');
    signal m_b, m_lo : unsigned(15 downto 0) := (others => '0');
    signal m_cnt : unsigned(4 downto 0) := (others => '0');
    signal l_a : signed(21 downto 0) := (others => '0');
    signal l_m : unsigned(19 downto 0) := (others => '0');
    signal z_qt : unsigned(19 downto 0) := (others => '0');          -- the zoom phase, then the cell chain
    signal z_eint : unsigned(1 downto 0) := (others => '0');
    signal z_fr : unsigned(7 downto 0) := (others => '0');
    signal z_e255 : std_logic := '0';
    signal z_e0, z_mant : unsigned(16 downto 0) := (others => '0');
    signal z_ed : unsigned(8 downto 0) := (others => '0');
    signal z_j : unsigned(2 downto 0) := (others => '0');
    signal z_f : unsigned(17 downto 0) := (others => '0');
    signal z_dc : unsigned(12 downto 0) := (others => '0');
    signal z_d : unsigned(12 downto 0) := (others => '0');
    signal z_pg : unsigned(19 downto 0) := (others => '0');
    signal z_ks : unsigned(9 downto 0) := (others => '0');
    signal z_t0 : signed(14 downto 0) := (others => '0');
    signal z_w : unsigned(10 downto 0) := (others => '0');
    signal z_a : unsigned(19 downto 0) := (others => '0');
    signal z_h : unsigned(23 downto 0) := (others => '0');
    signal z_hi : unsigned(4 downto 0) := (others => '0');
    signal z_tb : std_logic := '0';
    signal z_vn, z_vz : std_logic := '0';
    signal z_av, z_u : unsigned(9 downto 0) := (others => '0');
    signal z_ls : unsigned(8 downto 0) := (others => '0');
    signal z_spd : unsigned(16 downto 0) := (others => '0');
    signal z_scn : unsigned(2 downto 0) := (others => '0');
    signal d_q : unsigned(19 downto 0) := (others => '0');              -- the zoom phase (one generation = 2^20)
    -- per-field results
    type t_u20x6 is array (0 to 4) of unsigned(19 downto 0);
    signal c_K : t_u20x6 := (others => to_unsigned(65536, 20));
    signal c_C0 : unsigned(19 downto 0) := to_unsigned(12880, 20);   -- the tile (x px, Q4)
    signal c_a0 : unsigned(19 downto 0) := (others => '0');            -- the x DDA start (Q4)
    signal c_v0 : unsigned(19 downto 0) := (others => '0');            -- line 0's y (Q6: the y step is fractional)
    signal c_yst : unsigned(7 downto 0) := to_unsigned(64, 8);
    signal c_rule : unsigned(2 downto 0) := (others => '0');
    signal c_nest, c_ink, c_fine, c_ft, c_sd4, c_dust : std_logic := '0';
    signal c_mask : unsigned(8 downto 0) := (others => '1');
    signal c_jg, c_jm1 : unsigned(2 downto 0) := to_unsigned(4, 3);
    signal c_t : unsigned(9 downto 0) := (others => '0');
    -- the growing level: its inset (1 - t) P / 2 and K - inset (the right side), its cell centre Kg1 = 3 P / 2; the
    -- finest whole level's cell centre Ka0 = 3 Pa / 2 and Ka1 = Pa / 2 (the offsets from digit d: Ka0, Ka1, -Ka1)
    signal c_ins, c_kgi : unsigned(17 downto 0) := (others => '0');
    signal c_kg1, c_ka0, c_ka1 : unsigned(17 downto 0) := (others => '0');
    type t_u10x6 is array (0 to 4) of unsigned(9 downto 0);
    signal c_tj : t_u10x6 := (others => to_unsigned(40, 10));
    signal c_udraw, c_ugrow : std_logic_vector(4 downto 0) := (others => '0');
    -- the window tables Ha, Hb (Q4, by the curved luma step), written by the sequencer, read by the pixel path
    type t_hr is array (0 to 255) of unsigned(15 downto 0);
    signal ha_ram, hb_ram : t_hr := (others => (others => '0'));
    attribute no_rw_check of ha_ram : signal is true;
    attribute no_rw_check of hb_ram : signal is true;
    signal ha_we, hb_we : std_logic := '0';
    signal hr_wa : unsigned(3 downto 0) := (others => '0');
    signal hr_wd : unsigned(15 downto 0) := (others => '0');
    signal ha_q, hb_q, ha_f, hb_f : unsigned(15 downto 0) := (others => '0');

    -- [D] source field: the mean of each 32-virtual-px block of a line, a vertical one-pole per block column
    signal s_ox  : unsigned(15 downto 0) := (others => '0');
    signal s_oy  : unsigned(15 downto 0) := (others => '0');
    signal s_ot  : unsigned(7 downto 0) := (others => '0');
    signal s_oys : unsigned(9 downto 0) := to_unsigned(121, 10);
    signal s_osum : unsigned(7 downto 0) := (others => '0');
    signal s_sl  : unsigned(7 downto 0) := (others => '0');
    signal s_sv, s_svd, s_fl, s_seen : std_logic := '0';
    signal s_bh  : unsigned(12 downto 0) := (others => '0');
    signal s_bcol : unsigned(5 downto 0) := (others => '0');
    signal s_bsum : unsigned(12 downto 0) := (others => '0');
    signal s_racc : unsigned(13 downto 0) := (others => '0');
    signal s_row  : unsigned(4 downto 0) := (others => '0');
    signal s_kvr, s_kv : unsigned(1 downto 0) := to_unsigned(3, 2);
    signal fl_v, g1_v, g2_v : std_logic := '0';
    signal fl_col, g1_col, g2_col : unsigned(5 downto 0) := (others => '0');
    signal fl_sum : unsigned(12 downto 0) := (others => '0');
    signal g1_mean, g2_mean : unsigned(7 downto 0) := (others => '0');
    signal g1_fl, g2_fl : std_logic := '0';
    type t_iq is array (0 to 255) of unsigned(15 downto 0);
    signal iq_ram : t_iq := (others => (others => '0'));
    attribute no_rw_check of iq_ram : signal is true;
    signal iq_q, iq_f, iq_wd : unsigned(15 downto 0) := (others => '0');
    signal iq_we : std_logic := '0';
    signal iq_wa : unsigned(7 downto 0) := (others => '0');

    -- [D] camera grid: two banks of 32 rows (33.75 virtual lines) x 64 block columns (32 virtual px), 4 bits
    type t_cm is array (0 to 4095) of unsigned(3 downto 0);
    signal cm_ram : t_cm := (others => (others => '0'));
    attribute no_rw_check of cm_ram : signal is true;
    signal cm_ra, cm_wa : unsigned(11 downto 0) := (others => '0');
    signal cm_q, cm_f, cm_wd : unsigned(3 downto 0) := (others => '0');
    signal cm_we, s_wb : std_logic := '0';

    -- [E] line engine
    signal le_v : unsigned(19 downto 0) := (others => '0');            -- the next line's y (Q6)
    signal p_end, p_run, p_inj : std_logic := '0';
    signal p_cnt : unsigned(11 downto 0) := (others => '0');
    signal p_kq : std_logic_vector(5 downto 0) := (others => '0');
    signal f_sr : std_logic_vector(0 to 6) := (others => '0');      -- the y pixel's period
    -- per-line results (unit k)
    type t_u3x6 is array (0 to 4) of unsigned(2 downto 0);
    type t_u6x6 is array (0 to 4) of unsigned(5 downto 0);
    signal y_row : t_u3x6 := (others => (others => '0'));
    type t_u2x5 is array (0 to 4) of unsigned(1 downto 0);
    signal y_dy : t_u2x5 := (others => (others => '0'));
    signal y_ts, y_bs : t_u6x6 := (others => (others => '0'));
    signal y_eya, y_eyb : unsigned(12 downto 0) := (others => '1');

    -- [F] pixel path: DDA, camera address, cascade
    signal p_u : unsigned(17 downto 0) := (others => '0');
    signal p_bx : unsigned(11 downto 0) := (others => '0');
    type t_u6x8 is array (0 to 2) of unsigned(5 downto 0);
    signal p_col : t_u6x8 := (others => (others => '0'));
    signal p_lc : unsigned(3 downto 0) := (others => '0');
    type t_u20x7 is array (0 to 5) of unsigned(19 downto 0);
    signal s_u, s_cap : t_u20x7 := (others => (others => '0'));
    type t_u2x6 is array (0 to 4) of unsigned(1 downto 0);
    signal s_dl, lu_dx : t_u2x6 := (others => (others => '0'));
    type t_u2x7 is array (0 to 5) of unsigned(1 downto 0);
    signal s_cda : t_u2x7 := (others => (others => '0'));
    -- level units: LU1 / LU2 registers, then the chain after unit k (index k + 1)
    signal lu_ls, lu_rs, lu_d : t_u6x6 := (others => (others => '0'));
    type t_u5x6 is array (0 to 4) of unsigned(4 downto 0);
    signal lu_bits : t_u5x6 := (others => (others => '0'));
    signal lu2_rem : std_logic_vector(4 downto 0) := (others => '0');
    signal ch_found : std_logic_vector(5 downto 0) := (others => '0');
    type t_u3x7 is array (0 to 5) of unsigned(2 downto 0);
    signal ch_j : t_u3x7 := (others => (others => '0'));
    type t_u5x7 is array (0 to 5) of unsigned(4 downto 0);
    signal ch_cj : t_u5x7 := (others => (others => '0'));
    type t_u7x7 is array (0 to 5) of unsigned(6 downto 0);
    signal ch_s : t_u7x7 := (others => (others => '0'));

    -- end stages
    signal e1_a, e1_b : signed(18 downto 0) := (others => '0');
    signal e2_ma, e2_mb : unsigned(12 downto 0) := (others => '0');
    signal e3_da, e3_db : signed(13 downto 0) := (others => '0');
    type t_u5x2 is array (0 to 1) of unsigned(4 downto 0);
    signal e3_cap : t_u5x2 := (others => (others => '0'));
    signal e4_ca, e4_cb : unsigned(4 downto 0) := (others => '0');
    type t_u5x2b is array (0 to 1) of unsigned(4 downto 0);
    signal e4_c0, e4_co, e4_cap : t_u5x2b := (others => (others => '0'));
    signal ch9_found : std_logic := '0';
    signal ch9_j : unsigned(2 downto 0) := (others => '0');
    signal ch9_cj : unsigned(4 downto 0) := (others => '0');
    signal ch9_s : unsigned(6 downto 0) := (others => '0');
    signal ch10_found : std_logic := '0';
    signal ch10_j : unsigned(2 downto 0) := (others => '0');
    signal ch10_cj : unsigned(4 downto 0) := (others => '0');
    signal ch10_s : unsigned(6 downto 0) := (others => '0');
    signal e5_any : std_logic := '0';
    signal e5_t : unsigned(9 downto 0) := (others => '0');
    signal e5_cj, e5_cc : unsigned(4 downto 0) := (others => '0');
    signal e5_s : unsigned(6 downto 0) := (others => '0');
    signal e6_t : unsigned(9 downto 0) := (others => '0');
    signal e6_c, e6_cc : unsigned(4 downto 0) := (others => '0');
    signal e7_yh, e7_yc : unsigned(9 downto 0) := (others => '0');

    -- [G] output conditioning
    signal s_y23, s_yd1, s_yd2, s_yb : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_ya : unsigned(11 downto 0) := (others => '0');
    signal s_y26, s_y27, s_y28 : unsigned(9 downto 0) := to_unsigned(64, 10);

begin

    ---------------------------------------------------------------------------
    -- ROMs and RAMs (one write statement each; registered reads)
    ---------------------------------------------------------------------------
    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            r_ex_q <= C_MG_EXP(to_integer(r_ex_a));
            r_exf  <= r_ex_q;
        end if;
    end process p_rom;

    -- the camera one-pole's store (one word per block column): read at the block flush, written two clocks later
    p_iqram : process(clk)
    begin
        if rising_edge(clk) then
            iq_q <= iq_ram(to_integer(resize(fl_col, 8)));
            if iq_we = '1' then iq_ram(to_integer(iq_wa)) <= iq_wd; end if;
        end if;
    end process p_iqram;

    -- camera grid: the scan writes one bank, the pixel path reads the other (the bank bit toggles per field)
    cm_ra <= (not s_wb) & s_row & p_col(2);         -- the writer's row of this line is the reader's row too
    p_cmram : process(clk)
    begin
        if rising_edge(clk) then
            cm_q <= cm_ram(to_integer(cm_ra));
            if cm_we = '1' then cm_ram(to_integer(cm_wa)) <= cm_wd; end if;
        end if;
    end process p_cmram;

    -- window tables: written in the zone, read by the pixel path (address = the curved luma step)
    p_haram : process(clk)
    begin
        if rising_edge(clk) then
            ha_q <= ha_ram(to_integer(resize(p_lc, 8)));
            if ha_we = '1' then ha_ram(to_integer(resize(hr_wa, 8))) <= hr_wd; end if;
        end if;
    end process p_haram;
    p_hbram : process(clk)
    begin
        if rising_edge(clk) then
            hb_q <= hb_ram(to_integer(resize(p_lc, 8)));
            if hb_we = '1' then hb_ram(to_integer(resize(hr_wa, 8))) <= hr_wd; end if;
        end if;
    end process p_hbram;

    ---------------------------------------------------------------------------
    -- [A] TIMING AND VIRTUAL COORDINATES + [B] CONTROLS
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
        variable v_st, v_tg : signed(16 downto 0);
    begin
        if rising_edge(clk) then
            -- [A] timing ID -> steps (decoded free-running)
            s_tid <= registers_in(8)(3 downto 0);
            s_ys  <= f_vstep_y(s_tid);
            s_xsr <= f_vstep_x(s_tid);
            s_ilr <= f_il(s_tid);
            s_kvr <= f_kv(s_tid);

            -- [A] vblank zone: no avid for 1024 clocks
            if data_in.avid = '1' then
                s_idle <= (others => '0');
            elsif s_idle /= 1023 then
                s_idle <= s_idle + 1;
            end if;
            if s_idle = 1023 then s_zone <= '1'; else s_zone <= '0'; end if;
            s_zone_d <= s_zone;
            s_zgo <= s_zone and not s_zone_d;

            -- [A] width: source avid pixels per line, max over the field
            s_avq <= data_in.avid;
            if data_in.avid = '1' then
                s_hcnt <= s_hcnt + 1;
            elsif s_avq = '1' then
                if s_hcnt > s_wmax then s_wmax <= s_hcnt; end if;
                s_hcnt <= (others => '0');
            end if;

            -- [A][B] per-field latches
            if s_zgo = '1' then
                s_w <= s_wmax; s_wmax <= (others => '0');
                s_glide <= registers_in(6)(0);
                s_nest  <= registers_in(6)(1);
                s_ink   <= registers_in(6)(2);
                s_fine  <= registers_in(6)(3);
                s_src   <= registers_in(6)(4);
                s_k4    <= unsigned(registers_in(3));
                s_xs    <= s_xsr;
                s_il    <= s_ilr;
                s_wb    <= not s_wb;                 -- the camera grid's write bank
                s_kv    <= s_kvr;
            end if;
            g_wm1 <= s_w - 1;
            s_oys <= f_oys(s_tid);

            -- [B] shared hold + glide, five clocks per channel (X, Y, Scale, Camera, Depth, then the Drift speed):
            --   hold: a channel starts to move only when its knob is two counts or more from where the channel
            --         rests (pot jitter), or sits at an end of its travel; once moving it lands exactly
            --   glide On: 1/16 of the gap per field, never slower than one count (the speed: 1/8 of the gap)
            --   glide Off: the knob value of THIS field start (no easing, no lag)
            q_go <= '0';
            if s_zgo = '1' then
                z_gp <= "000"; z_gc <= "000"; z_grun <= '1';
            elsif z_grun = '1' then
                z_gp <= z_gp + 1;
                case to_integer(z_gp) is
                    when 0 =>
                        s_gmv <= z_mv(to_integer(z_gc));
                        case to_integer(z_gc) is
                            when 0      => s_gm <= signed('0' & g_x); s_gr <= unsigned(registers_in(0));
                            when 1      => s_gm <= signed('0' & g_y); s_gr <= unsigned(registers_in(1));
                            when 2      => s_gm <= signed('0' & g_p); s_gr <= unsigned(registers_in(2));
                            when 3      => s_gm <= signed('0' & g_c); s_gr <= unsigned(registers_in(5));
                            when 4      => s_gm <= signed('0' & g_s); s_gr <= unsigned(registers_in(7));
                            when others => s_gm <= s_vgs;             s_gr <= unsigned(registers_in(4));
                        end case;
                    when 1 =>                      -- the gap to the knob (the speed is the knob about its centre)
                        v_tg := (others => '0');
                        v_tg(15 downto 6) := signed(s_gr);
                        if z_gc = 5 then v_tg(15) := not v_tg(15); v_tg(16) := not s_gr(9); end if;
                        s_gd <= v_tg - s_gm;
                        if s_gr = 0 or s_gr = 1023 then s_ge <= '1'; else s_ge <= '0'; end if;
                    when 2 =>
                        if s_gd >= 128 or s_gd <= -128 or (s_ge = '1' and s_gd /= 0) then s_gmv <= '1'; end if;
                    when 3 =>
                        if s_gmv = '0' then
                            s_gd <= (others => '0');
                        elsif s_glide = '0' or (s_gd <= 64 and s_gd >= -64) then
                            s_gmv <= '0';                                  -- the whole gap: it lands
                        elsif z_gc = 5 then
                            s_gd <= shift_right(s_gd, 3);
                        elsif s_gd < 1024 and s_gd > -1024 then
                            if s_gd(16) = '1' then s_gd <= to_signed(-64, 17); else s_gd <= to_signed(64, 17); end if;
                        else
                            s_gd <= shift_right(s_gd, 4);
                        end if;
                    when others =>
                        v_st := s_gm + s_gd;
                        z_mv(to_integer(z_gc)) <= s_gmv;
                        case to_integer(z_gc) is
                            when 0      => g_x <= unsigned(v_st(15 downto 0));
                            when 1      => g_y <= unsigned(v_st(15 downto 0));
                            when 2      => g_p <= unsigned(v_st(15 downto 0));
                            when 3      => g_c <= unsigned(v_st(15 downto 0));
                            when 4      => g_s <= unsigned(v_st(15 downto 0));
                            when others => s_vgs <= v_st;
                        end case;
                        z_gp <= "000";
                        if z_gc = 5 then z_grun <= '0'; q_go <= '1'; end if;
                        z_gc <= z_gc + 1;
                end case;
            end if;

            -- [A] sync delay and generated-avid shift registers (field_n is tied high by the core on every input,
            -- so it only gets a register)
            s_hsync_sr(0) <= data_in.hsync_n; s_vsync_sr(0) <= data_in.vsync_n;
            s_gav_sr(0) <= g_avid;
            for i in 1 to C_LAT - 1 loop
                s_hsync_sr(i) <= s_hsync_sr(i - 1); s_vsync_sr(i) <= s_vsync_sr(i - 1);
                s_gav_sr(i) <= s_gav_sr(i - 1);
            end loop;
            s_field_q <= data_in.field_n;
        end if;
    end process p_ctrl;

    ---------------------------------------------------------------------------
    -- [C] THE FIELD SEQUENCER: one small operation per zone clock (the zone is quasi-static but timed at the
    -- pixel clock), one serial 20 x 16 multiplier, one add / subtract loop (a += m while a < 0, a -= m while
    -- a >= m).  It starts at every zone (after the glide) from state 0 and ends with the kick.
    ---------------------------------------------------------------------------
    p_seq : process(clk)
        variable v_ld  : signed(21 downto 0);
        variable v_t   : unsigned(20 downto 0);
        variable v_pr  : unsigned(35 downto 0);
        variable v_18  : signed(17 downto 0);
        variable v_17  : signed(16 downto 0);
        variable v_z   : unsigned(2 downto 0);
        variable v_v   : signed(10 downto 0);
        variable v_n11 : signed(10 downto 0);
        variable v_f   : unsigned(17 downto 0);
        variable v_tj  : signed(14 downto 0);
        variable v_ix  : integer range 0 to 7;
        variable v_p1  : unsigned(19 downto 0);
    begin
        if rising_edge(clk) then
            q_kick <= '0';
            ha_we <= '0'; hb_we <= '0';
            -- the multiplier: m_cnt <= 16 with fresh m_a, m_b and a cleared product starts it; the product
            -- m_hi & m_lo is complete when m_cnt = 0
            if m_cnt /= 0 then
                if m_b(0) = '1' then v_t := resize(m_hi, 21) + resize(m_a, 21); else v_t := resize(m_hi, 21); end if;
                m_hi <= v_t(20 downto 1);
                m_lo <= v_t(0) & m_lo(15 downto 1);
                m_b <= '0' & m_b(15 downto 1);
                m_cnt <= m_cnt - 1;
            end if;
            v_pr := m_hi & m_lo;
            v_ld := l_a - signed(resize(l_m, 22));
            if q_go = '1' then
                q_run <= '1'; q_st <= (others => '0');
            elsif q_run = '1' then
                q_st <= q_st + 1;
                case to_integer(q_st) is
                    -- Rule (K4): latch a zone when the knob sits 8 counts or more inside it (both ends reachable)
                    when 0 =>
                        if s_k4 < 8 then v_f := (others => '0'); else v_f := resize(s_k4 - 8, 18); end if;
                        v_z := f_zone(v_f(9 downto 0));
                        if s_k4 > 1015 then v_f := to_unsigned(1023, 18); else v_f := resize(s_k4 + 8, 18); end if;
                        if f_zone(v_f(9 downto 0)) = v_z then c_rule <= v_z; end if;
                        c_nest <= s_nest; c_ink <= s_ink; c_fine <= s_fine;
                        if s_xs = 4 then c_sd4 <= '1'; else c_sd4 <= '0'; end if;
                        c_yst <= f_yst(s_tid);
                        z_dc <= to_unsigned(1024, 13) + resize(g_s(15 downto 5), 13) + resize(g_s(15 downto 6), 13);   -- Dc = 1 + 3 P12 (Q10)
                    -- zoom: C0 = C0min 3^Q (x px, Q6), Q = the drift phase + the Scale offset (two generations)
                    when 1 =>
                        z_qt <= d_q + (g_p(14 downto 0) & "00000");
                        c_mask <= C_MG_MASK(to_integer(c_rule(1 downto 0)));
                        if c_rule = 3 then c_dust <= '1'; else c_dust <= '0'; end if;
                        c_ft <= C_MG_FT(to_integer(c_rule(1 downto 0)))(0);
                    when 2 =>
                        m_a <= resize(z_qt(19 downto 4), 20); m_b <= to_unsigned(25968, 16);    -- log2(3), Q14
                        m_hi <= (others => '0'); m_lo <= (others => '0'); m_cnt <= to_unsigned(16, 5);
                        -- depth: D = Q + Dc (Q10); the growing level floor(D), its growth t
                        z_d <= z_dc + resize(z_qt(19 downto 10), 13);
                        v_f := resize(z_dc - 1024, 18);
                        z_ks <= C_MG_KS(to_integer(v_f(11 downto 7)));                         -- Dc <= 4: index <= 23
                    when 3 =>
                        if m_cnt /= 0 then q_st <= q_st;
                        else
                            z_eint <= v_pr(31 downto 30);
                            r_ex_a <= v_pr(29 downto 22);
                            z_fr <= v_pr(21 downto 14);
                            if v_pr(29 downto 22) = 255 then z_e255 <= '1'; else z_e255 <= '0'; end if;
                        end if;
                        c_jg <= z_d(12 downto 10); c_jm1 <= z_d(12 downto 10) - 1; c_t <= z_d(9 downto 0);
                    when 4 => r_ex_a <= r_ex_a + 1;
                    when 5 =>
                        for k in 0 to 4 loop       -- unit k: drawn (k <= jg), growing (k = jg: inset sides)
                            if to_unsigned(k, 3) <= c_jg then c_udraw(k) <= '1'; else c_udraw(k) <= '0'; end if;
                            if to_unsigned(k, 3) = c_jg then c_ugrow(k) <= '1'; else c_ugrow(k) <= '0'; end if;
                        end loop;
                    when 6 => z_e0 <= resize(r_exf, 17);
                    when 7 =>
                        if z_e255 = '1' then v_18 := to_signed(65536, 18); else v_18 := signed(resize(r_exf, 18)); end if;
                        z_ed <= unsigned(resize(v_18 - signed(resize(z_e0, 18)), 9));
                    when 8 =>
                        m_a <= resize(z_ed, 20); m_b <= resize(z_fr, 16); m_hi <= (others => '0'); m_lo <= (others => '0'); m_cnt <= to_unsigned(16, 5);
                    when 9 =>
                        if m_cnt /= 0 then q_st <= q_st; else z_mant <= z_e0 + resize(v_pr(16 downto 8), 17); end if;
                    when 10 =>
                        m_a <= resize(C_MG_CB(to_integer(c_rule(1 downto 0) & s_xs(1 downto 0))), 20); m_b <= z_mant(15 downto 0);
                        m_hi <= (others => '0'); m_lo <= (others => '0'); m_cnt <= to_unsigned(16, 5);
                    when 11 =>
                        if m_cnt /= 0 then q_st <= q_st;
                        else
                            case to_integer(z_eint) is
                                when 0      => c_C0 <= resize(v_pr(33 downto 15), 20); z_qt <= resize(v_pr(33 downto 15), 20);
                                when 1      => c_C0 <= v_pr(33 downto 15) & '0';        z_qt <= v_pr(33 downto 15) & '0';
                                when others => c_C0 <= v_pr(32 downto 15) & "00";       z_qt <= v_pr(32 downto 15) & "00";
                            end case;
                            z_j <= (others => '0');
                        end if;
                    -- the cells: P0 = ceil(C0 / 3), P(j) = ceil(P(j - 1) / 3) exactly (so the chain from 3 C0min lands
                    -- on C0min's: the wrap is exact).  q0 = (P 43691) >> 17 is floor(P / 3) or one more; r = P - 3 q0
                    when 12 =>
                        m_a <= z_qt; m_b <= to_unsigned(43691, 16);
                        m_hi <= (others => '0'); m_lo <= (others => '0'); m_cnt <= to_unsigned(16, 5);
                    when 13 =>
                        if m_cnt /= 0 then q_st <= q_st;
                        else z_f <= v_pr(34 downto 17); l_a <= signed(resize(z_qt, 22)) - signed(resize(v_pr(34 downto 17) & '0', 22)); end if;
                    when 14 =>
                        l_a <= l_a - signed(resize(z_f, 22));
                    when 15 =>
                        if l_a > 0 then v_p1 := resize(z_f, 20) + 1;
                        elsif l_a = -3 then v_p1 := resize(z_f, 20) - 1;
                        else v_p1 := resize(z_f, 20); end if;
                        z_qt <= v_p1;
                        c_K(to_integer(z_j)) <= v_p1;
                        if z_j = c_jg then z_pg <= v_p1; end if;
                        if z_j = c_jm1 then
                            c_ka0 <= resize(v_p1 + ('0' & v_p1(19 downto 1)), 18); c_ka1 <= resize(v_p1(19 downto 1), 18);
                        end if;
                        z_j <= z_j + 1;
                        if z_j /= 4 then q_st <= to_unsigned(12, 7); end if;
                    -- the zoom point: X +-512, Y +-256 virtual px about the centre, in x px (Q6)
                    when 16 =>
                        v_17 := signed('0' & g_x) - to_signed(32768, 17);
                        if c_sd4 = '1' then v_18 := resize(v_17, 18) + to_signed(61440 - 15360, 18);
                        else v_18 := resize(v_17, 18) + to_signed(61440, 18); end if;
                        m_a <= resize(unsigned(v_18(16 downto 0)), 20); m_b <= f_kx(s_xs);
                        m_hi <= (others => '0'); m_lo <= (others => '0'); m_cnt <= to_unsigned(16, 5);
                    when 17 =>
                        if m_cnt /= 0 then q_st <= q_st; else z_f <= v_pr(32 downto 15); end if;
                    when 18 =>                     -- a0 = (corner: 0, centre: C0 / 2) - Fx (Q4), reduced mod C0
                        if c_ft = '1' then l_a <= signed(resize(c_C0(19 downto 1), 22)) - signed(resize(z_f(17 downto 2), 22));
                        else l_a <= -signed(resize(z_f(17 downto 2), 22)); end if;
                        l_m <= c_C0;
                        v_17 := signed('0' & g_y) - to_signed(32768, 17);
                        v_18 := resize(shift_right(v_17, 1), 18) + to_signed(34560, 18);
                        m_a <= resize(unsigned(v_18(16 downto 0)), 20); m_b <= f_kx(s_xs);
                        m_hi <= (others => '0'); m_lo <= (others => '0'); m_cnt <= to_unsigned(16, 5);
                    when 19 | 21 =>                -- the loop (the Fy product finishes meanwhile)
                        q_st <= q_st;
                        if l_a(21) = '1' then
                            l_a <= l_a + signed(resize(l_m, 22));
                        elsif v_ld(21) = '0' then
                            l_a <= v_ld;
                        elsif m_cnt = 0 then
                            q_st <= q_st + 1;
                        end if;
                    when 20 =>                     -- v0 = (corner: 0, centre: C0 / 2) - Fy (Q6), reduced mod 4 C0
                        c_a0 <= unsigned(l_a(19 downto 0));
                        if c_ft = '1' then l_a <= signed(resize(c_C0(17 downto 0) & '0', 22)) - signed(resize(v_pr(32 downto 15), 22));
                        else l_a <= -signed(resize(v_pr(32 downto 15), 22)); end if;
                        l_m <= c_C0(17 downto 0) & "00";
                    when 22 =>                     -- the growing level: inset (1 - t) P / 2 on every side
                        c_v0 <= unsigned(l_a(19 downto 0));
                        m_a <= z_pg; m_b <= resize(1024 - resize(c_t, 11), 16); m_hi <= (others => '0'); m_lo <= (others => '0'); m_cnt <= to_unsigned(16, 5);
                        c_kg1 <= resize(z_pg + ('0' & z_pg(19 downto 1)), 18);
                    when 23 =>
                        if m_cnt /= 0 then q_st <= q_st;
                        else c_ins <= v_pr(28 downto 11); c_kgi <= resize(z_pg, 18) - v_pr(28 downto 11); end if;
                    -- depth greys: T(j) = 40 + clamp(D ks / 1024 - j ks, 0, 836)
                    when 24 =>
                        m_a <= resize(z_d, 20); m_b <= resize(z_ks, 16); m_hi <= (others => '0'); m_lo <= (others => '0'); m_cnt <= to_unsigned(16, 5);
                    when 25 =>
                        if m_cnt /= 0 then q_st <= q_st; else z_t0 <= signed(resize(v_pr(22 downto 10), 15)); z_hi <= (others => '0'); end if;
                    when 26 =>
                        v_ix := to_integer(z_hi(2 downto 0));
                        if z_t0 < 0 then v_tj := (others => '0'); elsif z_t0 > 836 then v_tj := to_signed(836, 15); else v_tj := z_t0; end if;
                        c_tj(v_ix) <= unsigned(v_tj(9 downto 0)) + 40;
                        z_t0 <= z_t0 - signed(resize(z_ks, 15));
                        z_hi <= z_hi + 1;
                        if z_hi /= 4 then q_st <= q_st; end if;
                        z_tb <= '0';
                    -- the windows: Ha(L) = 2 L K6 (1 - t) Ka0 / 15 (the finest whole level), Hb(L) = 2 L K6 t Kg1 / 15
                    -- (the growing level); two passes of the same states
                    when 27 =>
                        m_a <= resize(g_c(15 downto 6), 20);
                        if z_tb = '0' then m_b <= resize(1024 - resize(c_t, 11), 16); else m_b <= resize(c_t, 16); end if;
                        m_hi <= (others => '0'); m_lo <= (others => '0'); m_cnt <= to_unsigned(16, 5);
                    when 28 =>
                        if m_cnt /= 0 then q_st <= q_st; else z_w <= v_pr(20 downto 10); end if;
                    when 29 =>
                        if z_tb = '0' then m_a <= resize(c_ka0, 20); else m_a <= resize(c_kg1, 20); end if;
                        m_b <= resize(z_w, 16); m_hi <= (others => '0'); m_lo <= (others => '0'); m_cnt <= to_unsigned(16, 5);
                    when 30 =>
                        if m_cnt /= 0 then q_st <= q_st; else z_a <= v_pr(29 downto 10); end if;
                    when 31 =>
                        m_a <= z_a; m_b <= to_unsigned(8738, 16); m_hi <= (others => '0'); m_lo <= (others => '0'); m_cnt <= to_unsigned(16, 5);   -- 2 / 15
                    when 32 =>
                        if m_cnt /= 0 then q_st <= q_st; else z_a <= v_pr(35 downto 16); end if;
                        z_h <= (others => '0'); z_hi <= (others => '0');
                    when 33 =>                     -- the table fill: one entry per clock, Q4, clamped to 16 bits
                        ha_we <= not z_tb; hb_we <= z_tb; hr_wa <= z_hi(3 downto 0);
                        if z_h(23 downto 12) /= 0 then hr_wd <= x"0FFF"; else hr_wd <= z_h(15 downto 0); end if;
                        z_h <= z_h + resize(z_a, 24);
                        z_hi <= z_hi + 1;
                        if z_hi /= 15 then q_st <= q_st;
                        elsif z_tb = '0' then z_tb <= '1'; q_st <= to_unsigned(27, 7); end if;
                    -- Drift (Hypnos SPEED): |v| < 24 still, else 2^-12 .. 2^-4 generation per field
                    when 34 =>
                        v_v := resize(shift_right(s_vgs, 6), 11);
                        v_n11 := -v_v;
                        z_vn <= v_v(10);
                        if v_v(10) = '1' then z_av <= unsigned(v_n11(9 downto 0)); else z_av <= unsigned(v_v(9 downto 0)); end if;
                    when 35 =>
                        if z_av < 24 then z_vz <= '1'; z_u <= (others => '0');
                        else z_vz <= '0'; z_u <= z_av - 24; end if;
                    when 36 => z_ls <= resize(z_u + shift_right(z_u, 5), 9);
                    when 37 => z_ls <= z_ls + resize(shift_right(z_u, 6), 9);
                    when 38 => r_ex_a <= z_ls(5 downto 0) & "00";
                    when 39 | 40 => null;
                    when 41 =>
                        if z_vz = '1' then z_spd <= (others => '0');
                        else z_spd <= resize(r_exf(15 downto 7), 17); end if;
                        z_scn <= z_ls(8 downto 6);
                    when 42 =>                     -- the octave: a serial shift
                        if z_scn /= 0 then z_spd <= shift_left(z_spd, 1); z_scn <= z_scn - 1; q_st <= q_st; end if;
                    when 43 =>                     -- the zoom phase wraps at exactly one generation (2^20)
                        if z_vn = '1' then d_q <= d_q - resize(z_spd, 20); else d_q <= d_q + resize(z_spd, 20); end if;
                    when 44 =>
                        q_kick <= '1'; q_run <= '0';
                    when others => null;
                end case;
            end if;
        end if;
    end process p_seq;

    ---------------------------------------------------------------------------
    -- [A] Generated avid (parity-locked start 3/4 clocks after the source's
    -- avid rise, field-latched width)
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
    -- [D] SOURCE FIELD: luma (or the Osc lattice, x 4 about its middle) -> the mean of each 32-virtual-px block of
    -- the line -> a vertical one-pole per block column (1/8 per line at 720p / 1080p, 1/4 at 480p / 576p / 1080i,
    -- 1/2 at 480i / 576i; the first line of a field loads it) -> the top 4 bits, written on every line to the
    -- block's cell of the write bank (rows of 33.75 virtual lines; the last line of a row stays).  The pixel path
    -- reads the other bank (the previous field).  Block columns are canvas columns (SD starts at block 7).
    ---------------------------------------------------------------------------
    p_src : process(clk)
        variable v_l : unsigned(7 downto 0);
        variable v_s : unsigned(7 downto 0);
        variable v_col : unsigned(5 downto 0);
        variable v_m : unsigned(14 downto 0);
        variable v_d : signed(12 downto 0);
        variable v_q : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            -- oscillator: 2-D triangle lattice, 640 x 540 virtual px, drifting
            if data_in.avid = '1' then
                s_ox <= s_ox + f_oxs(s_xs);
            elsif s_avq = '1' then
                s_ox <= shift_left(resize(s_ot, 16), 7);                                      -- ot * 128
                s_oy <= s_oy + s_oys;
            end if;
            if s_zone = '1' and data_in.avid = '0' then   -- both phases restart from this field's drift
                s_ox <= shift_left(resize(s_ot, 16), 7);
                s_oy <= shift_left(resize(s_ot, 16), 6) + shift_left(resize(s_ot, 16), 5);    -- ot * 96
            end if;
            if s_zgo = '1' then s_ot <= s_ot + 1; end if;
            v_s := resize(f_tri7(s_ox(15 downto 8)), 8) + resize(f_tri7(s_oy(15 downto 8)), 8);
            s_osum <= v_s - shift_right(v_s, 3);

            -- the source sample: (luma >> 2) - 16, or the lattice x 4 about its middle (nearly two-level)
            v_l := unsigned(data_in.y(9 downto 2));
            if s_src = '1' then
                if s_osum < 96 then s_sl <= (others => '0');
                elsif s_osum >= 160 then s_sl <= (others => '1');
                else v_s := s_osum - 96; s_sl <= v_s(5 downto 0) & "00"; end if;
            elsif v_l > 16 then s_sl <= v_l - 16;
            else s_sl <= (others => '0'); end if;
            s_sv <= data_in.avid; s_svd <= s_sv;

            -- rows of 33.75 virtual lines; the first line of a field loads the one-pole
            if s_zone = '1' and s_sv = '0' then
                s_fl <= '1'; s_seen <= '0'; s_racc <= (others => '0'); s_row <= (others => '0');
            elsif s_sv = '1' and s_svd = '0' then
                if s_seen = '1' then
                    s_fl <= '0';
                    if s_racc + resize(s_ys, 14) >= 8640 then
                        s_racc <= s_racc + resize(s_ys, 14) - 8640;
                        if s_row /= 31 then s_row <= s_row + 1; end if;
                    else
                        s_racc <= s_racc + resize(s_ys, 14);
                    end if;
                end if;
                s_seen <= '1';
            end if;

            -- the block column of the sample and the block sums (restarted at every block)
            fl_v <= '0';
            v_col := s_bh(11 downto 6);
            if s_sv = '1' then
                s_bh <= s_bh + resize(s_xs, 13);
                if s_svd = '0' or v_col /= s_bcol then
                    fl_v <= s_svd; fl_col <= s_bcol; fl_sum <= s_bsum;
                    s_bsum <= resize(s_sl, 13); s_bcol <= v_col;
                else
                    s_bsum <= s_bsum + resize(s_sl, 13);
                end if;
            else
                if s_xs = 4 then s_bh <= to_unsigned(480, 13); else s_bh <= (others => '0'); end if;
                if s_svd = '1' then
                    fl_v <= '1'; fl_col <= s_bcol; fl_sum <= s_bsum;
                end if;
            end if;

            -- g1: the block mean (sum x xs / 64); the one-pole's read is issued from fl_col
            case to_integer(s_xs) is
                when 4      => v_m := resize(fl_sum & "00", 15);
                when 3      => v_m := resize(fl_sum & '0', 15) + resize(fl_sum, 15);
                when others => v_m := resize(fl_sum & '0', 15);
            end case;
            g1_mean <= v_m(13 downto 6); g1_v <= fl_v; g1_col <= fl_col; g1_fl <= s_fl;
            -- g2: the fabric copy of the RAM's read register
            g2_mean <= g1_mean; g2_v <= g1_v; g2_col <= g1_col; g2_fl <= g1_fl;
            iq_f <= iq_q;
            -- g3: q += (mean - q) >> kv (the first line loads it); the write; the grid write (4 bits)
            v_d := signed(resize(g2_mean & "0000", 13)) - signed(resize(iq_f(11 downto 0), 13));
            case to_integer(s_kv) is
                when 1      => v_d := shift_right(v_d, 1);
                when 2      => v_d := shift_right(v_d, 2);
                when others => v_d := shift_right(v_d, 3);
            end case;
            v_d := signed(resize(iq_f(11 downto 0), 13)) + v_d;
            if g2_fl = '1' then v_q := g2_mean & "0000";
            else v_q := unsigned(v_d(11 downto 0)); end if;
            iq_wd <= resize(v_q, 16); iq_wa <= resize(g2_col, 8); iq_we <= g2_v;
            cm_wd <= v_q(11 downto 8); cm_wa <= s_wb & s_row & g2_col; cm_we <= g2_v;
        end if;
    end process p_src;

    ---------------------------------------------------------------------------
    -- [E] THE Y PIXEL.  The pixel window runs W clocks from g_start.  At its end the next line's position
    -- v += y step (mod C0) is formed and, three clocks after the line's last pixel, fed into the pixel cascade as
    -- one extra "pixel" (the sequencer's kick does the same for line 0 with v0).  As it passes, every level unit
    -- latches the line's values from it (the y digit's mask rows and the two side distances) and the end latches
    -- its three centre offsets; the line's last real pixel is three clocks ahead, so it has already used them.
    -- The camera's block row moves on six clocks later.
    ---------------------------------------------------------------------------
    p_line : process(clk)
        variable v_n : unsigned(20 downto 0);
    begin
        if rising_edge(clk) then
            p_end <= '0';
            if g_start = '1' then
                p_run <= '1'; p_cnt <= (others => '0');
            elsif p_run = '1' then
                p_cnt <= p_cnt + 1;
                if p_cnt = g_wm1 then p_run <= '0'; p_end <= '1'; end if;
            end if;
            if q_kick = '1' then
                le_v <= c_v0;
            elsif p_end = '1' then
                v_n := resize(le_v, 21) + resize(c_yst, 21) - resize(c_C0(17 downto 0) & "00", 21);
                if v_n(20) = '0' then le_v <= v_n(19 downto 0); else le_v <= le_v + resize(c_yst, 20); end if;
            end if;
            p_kq <= p_kq(4 downto 0) & (p_end or q_kick);
        end if;
    end process p_line;
    p_inj <= p_kq(1);

    ---------------------------------------------------------------------------
    -- [F] PIXEL PATH.  Period 0: the x DDA (late wrap mod C0, 1 px = 64) and the camera block column.
    -- Periods 1 .. 6: the cascade.  Periods k + 2 .. k + 4: level unit k (LU1 the side distances (the growing
    -- level's inset by (1 - t) P / 2) and the mask bits by dx, LU2 the distance d, LU3 the coverage and the chain:
    -- the first removed level, its coverage, the coverage sum).  Periods 7 .. 14: the camera windows and the tone.
    ---------------------------------------------------------------------------
    p_dda : process(clk)
        variable v_n : unsigned(20 downto 0);
        variable v_c : unsigned(5 downto 0);
    begin
        if rising_edge(clk) then
            if g_start = '1' then
                p_u <= c_a0(17 downto 0);
                if c_sd4 = '1' then p_bx <= to_unsigned(480, 12); else p_bx <= (others => '0'); end if;
            elsif p_inj = '1' then
                p_u <= le_v(19 downto 2);                          -- the y pixel (Q6 -> Q4)
            else
                v_n := resize(p_u, 21) + 16 - resize(c_C0, 21);
                if v_n(20) = '0' then p_u <= v_n(17 downto 0); else p_u <= p_u + 16; end if;
                p_bx <= p_bx + resize(s_xs, 12);
            end if;
            f_sr <= p_inj & f_sr(0 to 5);
            -- the block column (period 1), carried to period 2 (the grid read address)
            v_c := p_bx(11 downto 6);
            if c_sd4 = '1' then
                if v_c < 7 then p_col(1) <= to_unsigned(7, 6); elsif v_c > 52 then p_col(1) <= to_unsigned(52, 6); else p_col(1) <= v_c; end if;
            else
                if v_c > 59 then p_col(1) <= to_unsigned(59, 6); else p_col(1) <= v_c; end if;
            end if;
            p_col(2) <= p_col(1);
            -- the held block luma (cm_q period 3, cm_f period 4), its curve step (period 5), the window tables
            -- (ha_q / hb_q period 6, ha_f / hb_f period 7)
            cm_f <= cm_q;
            p_lc <= C_MG_CURVE(to_integer(c_ink & cm_f));
            ha_f <= ha_q; hb_f <= hb_q;
        end if;
    end process p_dda;
    s_u(0) <= resize(p_u, 20);
    s_cap(0) <= (others => '0'); s_cda(0) <= (others => '0');

    g_stage : for k in 0 to 4 generate
        p_stage : process(clk)
            variable v_u : unsigned(C_W(k) - 1 downto 0);
            variable v_kk : unsigned(C_W(k) downto 0);
            variable v_a, v_b : signed(C_W(k) downto 0);
            variable v_dl : unsigned(1 downto 0);
        begin
            if rising_edge(clk) then
                v_u := s_u(k)(C_W(k) - 1 downto 0);
                v_kk := resize(c_K(k)(C_W(k) - 1 downto 0), C_W(k) + 1);
                v_a := signed(resize(v_u, C_W(k) + 1)) - signed(v_kk);
                v_b := signed(resize(v_u, C_W(k) + 1)) - signed(shift_left(v_kk, 1));
                if v_b(C_W(k)) = '0' then
                    v_dl := "10"; s_u(k + 1) <= resize(unsigned(v_b(C_W(k) - 1 downto 0)), 20);
                elsif v_a(C_W(k)) = '0' then
                    v_dl := "01"; s_u(k + 1) <= resize(unsigned(v_a(C_W(k) - 1 downto 0)), 20);
                else
                    v_dl := "00"; s_u(k + 1) <= resize(v_u, 20);
                end if;
                s_dl(k) <= v_dl;
                -- the growing level's input (its cell position; the growing level is 1 .. 5) and the digits of the
                -- finest whole level and the growing level
                if k > 0 and to_unsigned(k, 3) = c_jg then s_cap(k + 1) <= resize(v_u, 20); else s_cap(k + 1) <= s_cap(k); end if;
                if to_unsigned(k, 3) = c_jm1 then s_cda(k + 1) <= v_dl; else s_cda(k + 1) <= s_cda(k); end if;
            end if;
        end process p_stage;
    end generate g_stage;

    g_unit : for k in 0 to 4 generate
        p_unit : process(clk)
            variable v_i : integer range 0 to 3;
            variable v_dxs, v_dys : unsigned(5 downto 0);
            variable v_c, v_o : unsigned(4 downto 0);
            variable v_d : unsigned(5 downto 0);
            variable v_dy : unsigned(1 downto 0);
            variable v_dc : boolean;
            variable v_e : unsigned(4 downto 0);
            variable v_r, v_ls : signed(C_W(k) downto 0);
        begin
            if rising_edge(clk) then
                -- LU1 (period k + 2): the side distances and the mask bits of this pixel's subcell
                v_i := to_integer(s_dl(k));
                lu_dx(k) <= s_dl(k);
                -- left / top: residual - inset; right / bottom: K - inset - 1 - residual (the inset only on the growing level)
                if k > 0 and c_ugrow(k) = '1' then
                    v_ls := signed(resize(s_u(k + 1)(C_W(k) - 1 downto 0), C_W(k) + 1)) - signed(resize(c_ins(C_W(k) - 1 downto 0), C_W(k) + 1));
                    v_r := signed(resize(c_kgi(C_W(k) - 1 downto 0), C_W(k) + 1)) - signed(resize(s_u(k + 1)(C_W(k) - 1 downto 0), C_W(k) + 1)) - 1;
                else
                    v_ls := signed(resize(s_u(k + 1)(C_W(k) - 1 downto 0), C_W(k) + 1));
                    v_r := signed(resize(c_K(k)(C_W(k) - 1 downto 0) + (not s_u(k + 1)(C_W(k) - 1 downto 0)), C_W(k) + 1));
                end if;
                lu_ls(k) <= f_sat(v_ls, s_il);
                lu_rs(k) <= f_sat(v_r, s_il);
                -- the y pixel: this unit's values for the next line
                if f_sr(k + 2) = '1' then
                    y_ts(k) <= lu_ls(k); y_bs(k) <= lu_rs(k);
                    y_row(k) <= f_row(c_mask, lu_dx(k)); y_dy(k) <= lu_dx(k);
                end if;
                -- removed = not mask(dx, dy); a side is an edge unless it is the cell boundary or (Dust, the only rule
                -- with adjacent removed subcells) it faces the removed centre / is the centre's (the masks are symmetric)
                v_dy := y_dy(k);
                v_e := (others => '0');
                if v_i /= 3 then v_e(4) := not y_row(k)(v_i); end if;
                v_dc := c_dust = '1' and (s_dl(k) = 1 or v_dy = 1);
                if s_dl(k) /= 0 and not (v_dc and v_dy = 1) then v_e(3) := '1'; end if;      -- left
                if s_dl(k) /= 2 and not (v_dc and v_dy = 1) then v_e(2) := '1'; end if;      -- right
                if v_dy /= 0 and not (v_dc and s_dl(k) = 1) then v_e(1) := '1'; end if;      -- top
                if v_dy /= 2 and not (v_dc and s_dl(k) = 1) then v_e(0) := '1'; end if;      -- bottom
                lu_bits(k) <= v_e;
                -- LU2 (period k + 3): d = min over the sides that are edges
                if lu_bits(k)(3) = '1' and (lu_bits(k)(2) = '0' or lu_ls(k) <= lu_rs(k)) then v_dxs := lu_ls(k);
                elsif lu_bits(k)(2) = '1' then v_dxs := lu_rs(k);
                else v_dxs := to_unsigned(48, 6); end if;
                if lu_bits(k)(1) = '1' and (lu_bits(k)(0) = '0' or y_ts(k) <= y_bs(k)) then v_dys := y_ts(k);
                elsif lu_bits(k)(0) = '1' then v_dys := y_bs(k);
                else v_dys := to_unsigned(48, 6); end if;
                if v_dxs <= v_dys then lu_d(k) <= v_dxs; else lu_d(k) <= v_dys; end if;
                lu2_rem(k) <= lu_bits(k)(4);
                -- LU3 (period k + 4): the coverage over the first pixel inside the edge (Bold: clamp(d), so an edge
                -- crossing a pixel centre never jumps; Fine: a 2-px band inside the edge), the chain
                v_d := lu_d(k);
                if v_d >= 16 then v_c := to_unsigned(16, 5); else v_c := v_d(4 downto 0); end if;
                if c_fine = '1' then
                    if v_d >= 48 then v_o := to_unsigned(16, 5); elsif v_d > 32 then v_o := resize(v_d - 32, 5); else v_o := (others => '0'); end if;
                    v_c := v_c - v_o;
                end if;
                ch_found(k + 1) <= ch_found(k); ch_j(k + 1) <= ch_j(k); ch_cj(k + 1) <= ch_cj(k); ch_s(k + 1) <= ch_s(k);
                if c_udraw(k) = '1' and lu2_rem(k) = '1' then
                    ch_s(k + 1) <= ch_s(k) + resize(v_c, 7);
                    if ch_found(k) = '0' then
                        ch_found(k + 1) <= '1'; ch_j(k + 1) <= to_unsigned(k, 3); ch_cj(k + 1) <= v_c;
                    end if;
                end if;
            end if;
        end process p_unit;
    end generate g_unit;
    ch_found(0) <= '0'; ch_j(0) <= (others => '0'); ch_cj(0) <= (others => '0');
    ch_s(0) <= (others => '0');

    p_end_st : process(clk)
        variable v_e : signed(18 downto 0);
        variable v_ab : unsigned(12 downto 0);
        variable v_dd : signed(13 downto 0);
        variable v_h : unsigned(15 downto 0);
        variable v_cap : unsigned(16 downto 0);
        variable v_s : signed(7 downto 0);
        variable v_d8 : signed(7 downto 0);
        variable v_c, v_co : unsigned(4 downto 0);
        variable v_s5 : unsigned(4 downto 0);
        variable v_tri : unsigned(4 downto 0);
        variable v_pp : unsigned(14 downto 0);
        variable v_y : unsigned(9 downto 0);
        variable v_t11 : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            -- E1 (period 6): the offsets of the captured position (the growing level's cell) from the window centres:
            -- b = that cell's centre, a = the centre of the finest whole level's cell around it (digit da)
            e1_b <= signed(resize(s_cap(5), 19)) - signed(resize(c_kg1, 19));
            case to_integer(s_cda(5)) is
                when 0      => e1_a <= signed(resize(s_cap(5), 19)) - signed(resize(c_ka0, 19));
                when 1      => e1_a <= signed(resize(s_cap(5), 19)) - signed(resize(c_ka1, 19));
                when others => e1_a <= signed(resize(s_cap(5), 19)) + signed(resize(c_ka1, 19));
            end case;
            -- E2 (period 7): Chebyshev max(|x offset|, |y offset|) (one's complement for negatives); the y pixel leaves
            -- its |offsets| as the line's y offsets
            for n in 0 to 1 loop
                if n = 0 then v_e := e1_a; else v_e := e1_b; end if;
                if v_e(18) = '1' then v_e := not v_e; end if;
                if v_e(17 downto 13) /= 0 then v_ab := (others => '1'); else v_ab := unsigned(v_e(12 downto 0)); end if;   -- 8191 max
                if n = 0 then
                    if f_sr(6) = '1' then y_eya <= v_ab; end if;
                    if v_ab >= y_eya then e2_ma <= v_ab; else e2_ma <= y_eya; end if;
                else
                    if f_sr(6) = '1' then y_eyb <= v_ab; end if;
                    if v_ab >= y_eyb then e2_mb <= v_ab; else e2_mb <= y_eyb; end if;
                end if;
            end loop;
            -- E3 (period 8): d = (H - m) >> il (Q4); the speck cap min(16, 2 H >> il)
            for n in 0 to 1 loop
                if n = 0 then v_h := ha_f; v_dd := signed(resize(ha_f(11 downto 0), 14)) - signed(resize(e2_ma, 14));
                else v_h := hb_f; v_dd := signed(resize(hb_f(11 downto 0), 14)) - signed(resize(e2_mb, 14)); end if;
                if s_il = '1' then v_dd := shift_right(v_dd, 1); end if;
                if n = 0 then e3_da <= v_dd; else e3_db <= v_dd; end if;
                v_cap := resize(v_h, 17) sll 1;
                if s_il = '1' then v_cap := '0' & v_cap(16 downto 1); end if;
                if v_cap > 16 then e3_cap(n) <= to_unsigned(16, 5); else e3_cap(n) <= v_cap(4 downto 0); end if;
            end loop;
            -- E4a (period 9): from d, in parallel: clamp(d + 1/2) and the Fine inner part clamp(d - 3/2) (0 .. 16)
            for n in 0 to 1 loop
                if n = 0 then v_dd := e3_da; else v_dd := e3_db; end if;
                if v_dd < -8 then e4_c0(n) <= (others => '0');
                elsif v_dd > 8 then e4_c0(n) <= to_unsigned(16, 5);
                else v_s := v_dd(7 downto 0) + 8; e4_c0(n) <= unsigned(v_s(4 downto 0)); end if;
                if v_dd < 24 then e4_co(n) <= (others => '0');
                elsif v_dd > 40 then e4_co(n) <= to_unsigned(16, 5);
                else v_s := v_dd(7 downto 0) - 24; e4_co(n) <= unsigned(v_s(4 downto 0)); end if;
                e4_cap(n) <= e3_cap(n);
            end loop;
            ch9_found <= ch_found(5); ch9_j <= ch_j(5); ch9_cj <= ch_cj(5); ch9_s <= ch_s(5);
            -- E4b (period 10): coverage min(clamp(d + 1/2), cap) (Fine: minus the inner part)
            for n in 0 to 1 loop
                v_c := e4_c0(n);
                if v_c > e4_cap(n) then v_c := e4_cap(n); end if;
                if c_fine = '1' then
                    if e4_co(n) >= v_c then v_c := (others => '0'); else v_c := v_c - e4_co(n); end if;
                end if;
                if n = 0 then e4_ca <= v_c; else e4_cb <= v_c; end if;
            end loop;
            ch10_found <= ch9_found; ch10_j <= ch9_j; ch10_cj <= ch9_cj; ch10_s <= ch9_s;
            -- E5 (period 11): the first hole's grey and coverage; the window coverage is the larger of the two
            if e4_ca >= e4_cb then e5_cc <= e4_ca; else e5_cc <= e4_cb; end if;
            if ch10_found = '1' then
                e5_t <= c_tj(to_integer(ch10_j)); e5_cj <= ch10_cj; e5_any <= '1';
            else
                e5_t <= c_tj(0); e5_cj <= (others => '0'); e5_any <= '0';
            end if;
            e5_s <= ch10_s;
            -- E6 (period 12): the coverage that weights the tone: Flat = the first hole's, Nest = tri(S) (the carpet
            -- continues inside every hole, inverted); Grey: the hole's grey (Fine lifts it halfway to white); Ink:
            -- white weighted by 16 - that coverage
            v_s5 := e5_s(4 downto 0);
            if v_s5 <= 16 then v_tri := v_s5; else v_tri := 32 - v_s5; end if;
            if c_nest = '1' then v_c := v_tri; elsif e5_any = '1' then v_c := e5_cj; else v_c := (others => '0'); end if;
            v_t11 := resize(e5_t, 11) + 876;
            if c_ink = '1' then e6_t <= to_unsigned(876, 10); e6_c <= 16 - v_c;
            elsif c_fine = '1' then e6_t <= v_t11(10 downto 1); e6_c <= v_c;
            else e6_t <= e5_t; e6_c <= v_c; end if;
            e6_cc <= e5_cc;
            -- E7 (period 13): the holes' luma (T c) >> 4; the window luma
            v_pp := e6_t * e6_c;
            e7_yh <= v_pp(13 downto 4);
            if c_ink = '1' then e7_yc <= f_yc(16 - e6_cc); else e7_yc <= f_yc(e6_cc); end if;
            -- s_y23 (period 14): Grey: max(holes, white windows); Ink: min(holes, black windows)
            if c_ink = '1' then
                if e7_yh <= e7_yc then v_y := e7_yh; else v_y := e7_yc; end if;
            else
                if e7_yc > e7_yh then v_y := e7_yc; else v_y := e7_yh; end if;
            end if;
            s_y23 <= v_y + 64;
        end if;
    end process p_end_st;

    ---------------------------------------------------------------------------
    -- [G] OUTPUT CONDITIONING: luma [1 2 1]/4, luma 13/16 toward black, blanking
    -- gate.  Chroma is 512 on every pixel.
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_dl : unsigned(9 downto 0);
        variable v_y  : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            s_yd1 <= s_y23; s_yd2 <= s_yd1;
            s_ya <= resize(s_y23, 12) + resize(s_yd2, 12) + 2;
            s_yb <= s_yd1;
            v_y := s_ya + shift_left(resize(s_yb, 12), 1);
            s_y26 <= v_y(11 downto 2);
            if s_y26 > 64 then v_dl := s_y26 - 64; else v_dl := (others => '0'); end if;
            s_y27 <= s_y26 - shift_right(v_dl, 3) - shift_right(v_dl, 4);
            if s_gav_sr(C_LAT - 2) = '1' then
                s_y28 <= s_y27;
            else
                s_y28 <= to_unsigned(64, 10);
            end if;
        end if;
    end process p_out;

    data_out.y       <= std_logic_vector(s_y28);
    data_out.u       <= std_logic_vector(to_unsigned(512, 10));
    data_out.v       <= std_logic_vector(to_unsigned(512, 10));
    data_out.hsync_n <= s_hsync_sr(C_LAT - 1);
    data_out.vsync_n <= s_vsync_sr(C_LAT - 1);
    data_out.field_n <= s_field_q;
    data_out.avid    <= s_gav_sr(C_LAT - 1);

end architecture menger;
