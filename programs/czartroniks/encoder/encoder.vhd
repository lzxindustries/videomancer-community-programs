-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Encoder v0.1.0 -- Tenbit: polar data rings, an optical encoder disc whose every track turns on its own.
--
-- The machine:
--   per pixel : virtual-1080 coordinates about the disc centre -> polar: a vectoring CORDIC (14 iterations, one
--               shared unit at 1/16 of the pixel rate, the radius and the angle interpolated linearly between its
--               samples; S7 Polygon takes the radius after two iterations, an octagonal metric) -> minus the hub
--               hole (K5) -> the Mode's width map (a ROM: half units of track width -> track, width class, the
--               position across) -> the track's record (block RAM: rotation psi, the count as ladder terms
--               2^j +- 2^k, the dip, the angular AA scale, ink, code bits) -> a = (theta + psi) N by two shifts and
--               an add, + one shear multiply (K3's lean, the S8 / Quadrature slant), + the Barcode / Morse stepper
--               -> the segment index and the position in it -> the Mode's mark (square waves, a hash-driven table
--               of half-widths, Radar's sawtooth) -> the signed distance to the mark edge, scaled to pixels in the
--               log domain on both axes -> coverage (about one pixel of edge; S9 Invert swaps marks and gaps);
--               segments under ~3 px fade to their mean -> the camera (or the Osc) sets the duty, the ring width
--               and the light -> the palette ROM (S10).
--   per line  : the camera's 8-px cell sums through a one-pole vertical slew (a 12-bit line store); the beam's Y.
--   per field : the knob glides (one rotating ring); one serial multiplier for S (P12), P (K2), the duty, the
--               twist, the camera mean, G' (the K5 ROM scale), the hole, the beam's start and steps; log2 G'
--               through a serial normaliser; 60 track records (count = the Mode's law x P rounded to the ladder,
--               a dip near each rounding threshold, rotation = k x the 60 s phase + the twist per track).
--
--   K1 Mode: Barcode / Gray / Binary / Vernier / Morse / Quadrature / Radar / Index
--   K2 Pitch (angular density), K3 Twist (per-track rotation + lean), K4 Duty, K5 Hub (the hole), K6 Camera,
--   P12 DENSITY (track scale)
--   S7 Shape Circle / Polygon, S8 Cut Straight / Slant, S9 Marks Solid / Invert, S10 Palette Platter / Print,
--   S11 Source Video / Osc
-- Shell (heirloom/lozenge, onevolt/gyre): generated avid, one latency, the slewed camera cells, output
-- conditioning (chroma through one [1 2 2 2 2 2 2 2 1]/16 box with the per-line resync, luma [1 2 1] and 13/16),
-- blanking gate, virtual 1080.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.encoder_pkg.all;
use work.all;

architecture encoder of program_top is
    -- IO-align pad: 2 register stages after the program's own output so the
    -- data_in -> data_out latency (62 + 2 = 64 clocks) is a multiple of 4,
    -- as the SDK requires; must match processing_delay_clks in the TOML.
    constant C_PROCESSING_DELAY_CLKS : natural := 64;
    signal s_io_align_in : t_video_stream_yuv444_30b;
    type t_io_align_pad is array (0 to 1) of t_video_stream_yuv444_30b;
    signal s_io_align_pad : t_io_align_pad;
    constant C_LAT : integer := 62;   -- = processing_delay_clks (the output register is stage C_LAT + 1)

    -- signed distance p (Q.10, already x the mantissa 1 or 1.5) x 2^(e - 6) -> Q.4 px, saturated to -128 .. 127:
    -- fixed bit slices per shift and a prefix test of the bits above the window (no wide barrel, no compares)
    function f_ashift(p : signed(12 downto 0); e : signed(5 downto 0)) return signed is
        variable sh : integer range -64 to 63;
        variable eq : std_logic_vector(12 downto 0);
        variable ov : std_logic;
        variable w  : signed(19 downto 0);
        variable r  : signed(7 downto 0);
    begin
        eq(12) := '1';
        for k in 11 downto 0 loop eq(k) := eq(k + 1) and not (p(k) xor p(12)); end loop;
        sh := to_integer(e);                -- the shift is e - 6: decoded from e directly (no subtract in front)
        w := resize(p, 20);
        ov := '0';
        r := (others => p(12));
        case sh is
            when 6  => r := w(7 downto 0);   ov := not eq(7);
            when 7  => r := w(6 downto 0) & "0";       ov := not eq(6);
            when 8  => r := w(5 downto 0) & "00";      ov := not eq(5);
            when 9  => r := w(4 downto 0) & "000";     ov := not eq(4);
            when 10 => r := w(3 downto 0) & "0000";    ov := not eq(3);
            when 11 => r := w(2 downto 0) & "00000";   ov := not eq(2);
            when 12 => r := w(1 downto 0) & "000000";  ov := not eq(1);
            when 13 => r := w(0 downto 0) & "0000000"; ov := not eq(0);
            when 5  => r := w(8 downto 1);   ov := not eq(8);
            when 4  => r := w(9 downto 2);   ov := not eq(9);
            when 3  => r := w(10 downto 3);  ov := not eq(10);
            when 2  => r := w(11 downto 4);  ov := not eq(11);
            when 1  => r := w(12 downto 5);
            when 0  => r := w(13 downto 6);
            when -1 => r := w(14 downto 7);
            when -2 => r := w(15 downto 8);
            when -3 => r := w(16 downto 9);
            when -4 => r := w(17 downto 10);
            when -5 => r := w(18 downto 11);
            when -6 => r := w(19 downto 12);
            when others =>
                if sh > 13 then
                    r := (others => '0'); ov := not (eq(0) and not p(0));
                end if;
        end case;
        if ov = '1' then
            if p(12) = '1' then r := to_signed(-128, 8); else r := to_signed(127, 8); end if;
        end if;
        return r;
    end function;

    -- the marks' half-widths (K1 position, class) -> base [15:6] (signed) | shift 1 [5:3] | shift 2 [2:0] (0 = no term)
    function f_hwtab(a : std_logic_vector(4 downto 0)) return std_logic_vector is
        variable b : integer;
        variable s1, s2 : integer;
    begin
        b := -64; s1 := 0; s2 := 0;
        case a is
            when "00001" => b := 54;  s1 := 3; s2 := 4;     -- Barcode (position 0)
            when "00010" => b := 98;  s1 := 2; s2 := 3;
            when "00011" => b := 143; s1 := 1; s2 := 0;
            when "01100" => b := 51;  s1 := 3; s2 := 4;     -- Vernier (position 3)
            when "01101" | "01110" | "01111" => b := 89; s1 := 2; s2 := 3;
            when "10001" => b := 64;  s1 := 3; s2 := 0;     -- Morse (position 4)
            when "10010" | "10011" => b := 230; s1 := 2; s2 := 0;
            when "11101" | "11110" | "11111" => b := 369; s1 := 3; s2 := 0;   -- Index (position 7)
            when others => null;
        end case;
        return std_logic_vector(to_signed(b, 10)) & std_logic_vector(to_unsigned(s1, 3)) & std_logic_vector(to_unsigned(s2, 3));
    end function;

    -- a Q.4 distance -> a coverage 0 .. 16 (clamp(d + 8)) as bit logic
    function f_cov(d : signed(7 downto 0)) return unsigned is
    begin
        if d(7 downto 3) = "00000" or d(7 downto 3) = "11111" then
            return '0' & unsigned(std_logic_vector(d(3 downto 0)) xor "1000");
        elsif d(7) = '0' then
            return "10000";
        else
            return "00000";
        end if;
    end function;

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

    -- Radar's sawtooth light: (p^2) >> 6 for the position's top five bits
    -- the count's ladder class and dip by the 6-bit mantissa m6 (thresholds 4, 12, 24, 40, 56): class (6:4) | dip
    -- (3:0) = 15, or 4 x the distance to the nearer threshold when it is under 4 (the track fades while its count
    -- changes)
    type t_dipcl is array (0 to 63) of unsigned(6 downto 0);
    function f_dipcl_init return t_dipcl is
        variable t : t_dipcl;
        variable c, lo, hi, mn, dp : integer;
    begin
        for m in 0 to 63 loop
            if m >= 56 then c := 5; elsif m >= 40 then c := 4; elsif m >= 24 then c := 3;
            elsif m >= 12 then c := 2; elsif m >= 4 then c := 1; else c := 0; end if;
            case c is
                when 0 => lo := 63; hi := 4 - m;
                when 1 => lo := m - 4; hi := 12 - m;
                when 2 => lo := m - 12; hi := 24 - m;
                when 3 => lo := m - 24; hi := 40 - m;
                when 4 => lo := m - 40; hi := 56 - m;
                when others => lo := m - 56; hi := 68 - m;
            end case;
            mn := lo;
            if hi < mn then mn := hi; end if;
            if mn >= 4 then dp := 15; else dp := 4 * mn; end if;
            t(m) := to_unsigned(c, 3) & to_unsigned(dp, 4);
        end loop;
        return t;
    end function;
    constant C_DIPCL : t_dipcl := f_dipcl_init;
    type t_sq16 is array (0 to 31) of unsigned(3 downto 0);
    constant C_SQ16 : t_sq16 := (x"0", x"0", x"0", x"0", x"0", x"0", x"0", x"0", x"1", x"1", x"1", x"1", x"2", x"2",
        x"3", x"3", x"4", x"4", x"5", x"5", x"6", x"6", x"7", x"8", x"9", x"9", x"A", x"B", x"C", x"D", x"E", x"F");

    ---------------------------------------------------------------------------
    -- memories
    ---------------------------------------------------------------------------
    attribute no_rw_check : boolean;
    -- track records: A = psi (31:16) | ladder: second term on (13), subtract (12), j (11:8), k (7:4) | dip (3:0) ;
    --                B = angular AA scale / 2 (15:8) | ink (7:4) | code (3:0)
    type t_ra is array (0 to 63) of std_logic_vector(31 downto 0);
    type t_rb is array (0 to 63) of std_logic_vector(15 downto 0);
    signal rca : t_ra := (others => (others => '0'));
    signal rcb : t_rb := (others => (others => '0'));
    attribute no_rw_check of rca : signal is true;
    attribute no_rw_check of rcb : signal is true;
    signal rc_ra, rc_wa : unsigned(5 downto 0) := (others => '0');
    signal rca_q, rca_wd : std_logic_vector(31 downto 0) := (others => '0');
    signal rcb_q, rcb_wd : std_logic_vector(15 downto 0) := (others => '0');
    signal rc_we : std_logic := '0';
    -- ROMs
    signal r_pal_a : unsigned(8 downto 0) := (others => '0');
    signal r_pal_q : std_logic_vector(31 downto 0) := (others => '0');
    signal r_f_a   : unsigned(8 downto 0) := (others => '0');
    signal r_f_q   : std_logic_vector(15 downto 0) := (others => '0');
    signal r_a_q   : std_logic_vector(7 downto 0) := (others => '0');
    signal r_k_a   : unsigned(8 downto 0) := (others => '0');
    signal r_k_q   : std_logic_vector(15 downto 0) := (others => '0');
    signal r_m_a   : unsigned(9 downto 0) := (others => '0');
    signal r_m_q   : std_logic_vector(15 downto 0) := (others => '0');

    -- camera cell store: one 12-bit vertical-slew state per 8-pixel cell (read a cell ahead of the write)
    type t_lb is array (0 to 255) of std_logic_vector(15 downto 0);
    signal lb : t_lb := (others => x"0000");
    attribute no_rw_check of lb : signal is true;
    signal s_lb_ra : unsigned(7 downto 0) := (others => '0');
    signal s_lb_q  : std_logic_vector(15 downto 0) := x"0000";
    signal s_wcol  : unsigned(10 downto 0) := (others => '0');
    signal s_lcell, s_fcell, s_wcell : unsigned(7 downto 0) := (others => '0');
    signal s_lin   : unsigned(7 downto 0) := (others => '0');
    signal s_lav, s_f1, s_f2 : std_logic := '0';
    signal s_lc    : unsigned(2 downto 0) := (others => '0');
    signal s_acc, s_sum8 : unsigned(10 downto 0) := (others => '0');
    signal s_cur, s_old, s_new : unsigned(11 downto 0) := (others => '0');
    signal s_lv    : unsigned(11 downto 0) := (others => '0');
    signal s_h1, s_h2 : unsigned(11 downto 0) := (others => '0');
    signal s_cfirst, s_cf1 : std_logic := '0';
    signal s_csum  : unsigned(25 downto 0) := (others => '0');
    signal s_lx    : signed(9 downto 0) := (others => '0');
    signal s_cv    : signed(9 downto 0) := (others => '0');      -- camera term (AC-coupled, x 5, clipped)

    -- output filter stores
    type t_dl is array (0 to 15) of std_logic_vector(31 downto 0);
    signal da : t_dl := (others => (others => '0'));
    type t_dl16 is array (0 to 15) of std_logic_vector(15 downto 0);
    signal dy : t_dl16 := (others => x"0040");
    attribute no_rw_check of da : signal is true;
    attribute no_rw_check of dy : signal is true;
    signal s_dp : unsigned(3 downto 0) := to_unsigned(0, 4);
    signal s_dr : unsigned(3 downto 0) := to_unsigned(10, 4);
    signal s_qa, s_fa : std_logic_vector(31 downto 0) := (others => '0');
    signal s_qy : std_logic_vector(15 downto 0) := x"0040";

    -- timing / zone / width
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_zc   : unsigned(12 downto 0) := (others => '0');
    signal s_avq  : std_logic := '0';
    signal s_hcnt, s_wmax : unsigned(11 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := to_unsigned(1920, 12);

    -- per-mode constants (decoded from the timing ID, free running)
    signal m_xc   : unsigned(1 downto 0) := "00";       -- 0 = 1080, 1 = 720, 2 = SD
    signal m_vs   : unsigned(11 downto 0) := to_unsigned(256, 12);
    signal m_cx   : unsigned(7 downto 0) := to_unsigned(127, 8);    -- 16 log2(2 pi / (K xs)) + 96
    signal m_cwk  : unsigned(7 downto 0) := to_unsigned(12, 8);     -- 16 log2(K xs)
    signal m_dphi : unsigned(13 downto 0) := to_unsigned(4660, 14);
    signal m_dsw  : unsigned(6 downto 0) := to_unsigned(38, 7);
    signal m_dosc : unsigned(6 downto 0) := to_unsigned(47, 7);
    signal m_r    : unsigned(9 downto 0) := to_unsigned(65, 10);   -- camera mean: 2^24 / cells per field
    signal m_vsh  : unsigned(2 downto 0) := to_unsigned(6, 3);

    -- knobs: glided (Q3), switches and Mode (latched per field)
    signal s_g2 : unsigned(12 downto 0) := to_unsigned(512 * 8, 13);
    signal s_g3 : unsigned(12 downto 0) := to_unsigned(512 * 8, 13);
    signal s_g4 : unsigned(12 downto 0) := to_unsigned(512 * 8, 13);
    signal s_g5 : unsigned(12 downto 0) := to_unsigned(320 * 8, 13);
    signal s_g6 : unsigned(12 downto 0) := to_unsigned(1023 * 8, 13);
    signal s_gp : unsigned(12 downto 0) := to_unsigned(600 * 8, 13);
    signal s_gd : signed(14 downto 0) := (others => '0');
    signal s_gr : unsigned(9 downto 0) := (others => '0');
    signal z_gp  : std_logic_vector(1 downto 0) := "00";
    signal z_gc  : unsigned(2 downto 0) := (others => '0');
    signal z_grun : std_logic := '0';
    signal c_m    : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal c_poly, c_slant, c_inv, c_print, c_osc : std_logic := '0';
    signal c_sq, c_bar, c_ver, c_mor, c_rad, c_quad, c_step : std_logic := '0';

    -- motion phases
    signal z_phi : unsigned(23 downto 0) := (others => '0');
    signal z_sw  : unsigned(15 downto 0) := (others => '0');
    signal c_osp : unsigned(15 downto 0) := (others => '0');

    -- per-field values
    signal z_s256 : unsigned(13 downto 0) := (others => '0');
    signal z_p    : unsigned(11 downto 0) := to_unsigned(1024, 12);
    signal z_mean : unsigned(7 downto 0) := (others => '0');
    signal c_duty : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal c_tau  : unsigned(15 downto 0) := (others => '0');
    signal c_mstep : unsigned(15 downto 0) := (others => '0');
    signal c_k6   : unsigned(4 downto 0) := (others => '1');

    -- field writer: the per-field values, the track records; one serial multiplier
    signal f_ph   : unsigned(2 downto 0) := (others => '0');   -- 0 idle, 5 values, 6 scales, 4 records
    signal f_st   : unsigned(5 downto 0) := (others => '0');
    signal f_j    : unsigned(3 downto 0) := (others => '0');
    signal f_mc   : unsigned(29 downto 0) := (others => '0');
    signal f_mp   : unsigned(13 downto 0) := (others => '0');
    signal f_acc  : unsigned(29 downto 0) := (others => '0');
    signal z_g    : unsigned(17 downto 0) := to_unsigned(1024, 18);
    signal c_vh0  : unsigned(19 downto 0) := (others => '0');
    signal c_x0 : signed(28 downto 0) := (others => '0');
    signal c_xs, c_vs : unsigned(19 downto 0) := (others => '0');
    signal c_la, c_wr : signed(9 downto 0) := (others => '0');
    signal c_lean : signed(6 downto 0) := (others => '0');
    -- the shear coefficients: K3's lean + / - the slant (S8 Slant 64, Quadrature 16, else 0), picked per pixel
    signal c_cp, c_cm : signed(7 downto 0) := (others => '0');
    signal q_t    : unsigned(5 downto 0) := (others => '0');
    signal q_f    : std_logic_vector(15 downto 0) := (others => '0');
    signal q_a    : std_logic_vector(7 downto 0) := (others => '0');
    signal q_n0s  : std_logic := '1';
    signal q_nv, q_cum : unsigned(21 downto 0) := (others => '0');
    signal q_nc   : unsigned(4 downto 0) := (others => '0');
    signal q_nz   : std_logic := '0';
    signal q_j, q_bj : unsigned(4 downto 0) := (others => '0');
    signal q_c, q_bc : unsigned(2 downto 0) := (others => '0');
    signal q_dip, q_bdp : unsigned(3 downto 0) := (others => '1');
    signal q_tw   : unsigned(15 downto 0) := (others => '0');
    signal q_a2   : unsigned(5 downto 0) := (others => '0');     -- the ink walk (x 2), wrapped at 30 on step 1
    -- the record's AA scale, summed a term per step (psi is summed in rca_wd's top half)
    signal q_ll   : signed(11 downto 0) := (others => '0');
    signal q_hs   : unsigned(4 downto 0) := (others => '0');

    -- generated avid
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc  : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt : unsigned(11 downto 0) := (others => '0');
    signal g_wm1 : unsigned(11 downto 0) := to_unsigned(1919, 12);
    signal g_start : std_logic := '0';

    -- beam
    signal b_x   : signed(29 downto 0) := (others => '0');
    signal l_y   : signed(29 downto 0) := (others => '0');

    -- CORDIC unit and interpolators
    signal q16   : unsigned(3 downto 0) := (others => '0');
    signal cq_shx, cq_shy : unsigned(2 downto 0) := (others => '0');   -- the y >> sh (x update) / x >> sh selects
    signal cq_ai : unsigned(3 downto 0) := (others => '0');
    signal cq_ld, cq_x, cq_r, cq_y : std_logic := '0';
    signal cu_x, cu_y : signed(21 downto 0) := (others => '0');
    signal cu_z  : unsigned(15 downto 0) := (others => '0');
    signal ip_r  : signed(21 downto 0) := (others => '0');
    -- one sample interval's radius step: |dr| <= 16 px x 1665 (Q.14 per px at P12 / K5 max, SD) x 1.647 < 2^16
    signal ip_dr : signed(17 downto 0) := (others => '0');
    signal ir_acc : signed(25 downto 0) := (others => '0');
    signal pg_x  : signed(21 downto 0) := (others => '0');
    signal it_new, it_prev : unsigned(15 downto 0) := (others => '0');
    signal it_d  : signed(15 downto 0) := (others => '0');
    signal it_acc : unsigned(19 downto 0) := (others => '0');
    -- polygon radius (stages 30 .. 35)

    -- pixel path
    signal p36_vp, p37_vp, p38_vp : unsigned(8 downto 0) := (others => '0');
    signal p36_emp, p37_emp, p38_emp, p39_emp : std_logic := '1';
    signal p38_m  : std_logic_vector(15 downto 0) := (others => '0');
    signal p39_fu : unsigned(9 downto 0) := (others => '0');
    signal p39_t  : unsigned(5 downto 0) := (others => '1');
    signal p39_lw, p40_lw : signed(9 downto 0) := (others => '0');
    type t_t1 is array (40 to 45) of std_logic;
    signal pl_t0 : t_t1 := (others => '0');
    type t_i4 is array (43 to 46) of unsigned(3 downto 0);
    signal pl_ink : t_i4 := (others => (others => '0'));
    type t_fl is array (40 to 43) of std_logic;
    signal pl_emp : t_fl := (others => '1');
    type t_sl is array (40 to 44) of signed(5 downto 0);
    signal pl_sl : t_sl := (others => (others => '0'));
    signal p40_dr : signed(10 downto 0) := (others => '0');
    signal p41_pr : signed(12 downto 0) := (others => '0');
    signal p41_ew : signed(5 downto 0) := (others => '0');
    signal p42_dr : signed(7 downto 0) := (others => '0');
    signal p42_ra : std_logic_vector(31 downto 0) := (others => '0');
    signal p42_rb : std_logic_vector(15 downto 0) := (others => '0');
    signal p43_th : unsigned(15 downto 0) := (others => '0');
    signal p43_q  : unsigned(9 downto 0) := (others => '0');
    signal p43_sh : std_logic_vector(9 downto 0) := (others => '0');
    type t_cb is array (43 to 49) of std_logic_vector(3 downto 0);
    signal pl_code : t_cb := (others => (others => '0'));
    signal p44_t1, p44_t2 : unsigned(20 downto 0) := (others => '0');
    signal p44_sg : std_logic := '0';
    signal p44_c  : signed(9 downto 0) := (others => '0');
    signal p45_a  : unsigned(20 downto 0) := (others => '0');
    signal p45_c  : signed(10 downto 0) := (others => '0');
    signal p45_ln : signed(13 downto 0) := (others => '0');
    signal p44_cf : signed(7 downto 0) := (others => '0');
    signal p46_i  : unsigned(10 downto 0) := (others => '0');
    signal p46_pos : unsigned(9 downto 0) := (others => '0');
    signal p46_d, p47_d, p48_d : unsigned(9 downto 0) := (others => '0');
    signal p47_x  : unsigned(11 downto 0) := (others => '0');
    signal p47_e, p48_e : unsigned(11 downto 0) := (others => '0');
    signal p47_c1, p48_c1 : std_logic := '0';
    signal p47_iz, p48_iz : std_logic := '0';
    signal p47_il, p48_il : unsigned(3 downto 0) := (others => '0');
    signal p47_ap, p48_ap : unsigned(9 downto 0) := (others => '0');
    signal p47_p5, p48_p5 : unsigned(4 downto 0) := (others => '0');
    signal p48_h  : unsigned(7 downto 0) := (others => '0');
    signal p49_hw : signed(12 downto 0) := (others => '0');
    signal p49_t2 : unsigned(6 downto 0) := (others => '0');       -- the half-width's second term (added at 50)
    signal p49_of : unsigned(11 downto 0) := (others => '0');
    signal p49_wh, p50_wh, p51_wh, p52_wh, p53_wh, p54_wh, p55_wh : std_logic := '0';
    signal p49_mv, p50_mv, p51_mv, p52_mv, p53_mv : unsigned(4 downto 0) := (others => '0');
    signal p49_in, p50_in, p51_in, p52_in : unsigned(4 downto 0) := (others => '0');
    signal p50_dd : signed(12 downto 0) := (others => '0');
    signal p51_pa : signed(12 downto 0) := (others => '0');
    signal p51_e  : signed(5 downto 0) := (others => '0');
    signal p51_f, p52_f, p53_f : unsigned(4 downto 0) := (others => '0');
    signal p51_dr, p52_dr : signed(7 downto 0) := (others => '0');
    signal p52_da : signed(7 downto 0) := (others => '0');
    signal p53_cov, p53_cr : unsigned(4 downto 0) := (others => '0');
    signal p54_cov, p54_cr : unsigned(4 downto 0) := (others => '0');
    signal p54_w  : unsigned(2 downto 0) := (others => '0');
    signal p55_cov : unsigned(4 downto 0) := (others => '0');
    type t_pr2 is array (0 to 255) of std_logic_vector(15 downto 0);
    signal p58_c  : std_logic_vector(31 downto 0) := (others => '0');
    signal pr2 : t_pr2 := (others => x"0010");
    attribute no_rw_check of pr2 : signal is true;
    signal pr2_wd, pr2_q : std_logic_vector(15 downto 0) := x"0010";
    signal pr2_rp : unsigned(7 downto 0) := (others => '0');
    signal s_y59, s_u59, s_v59 : unsigned(9 downto 0) := to_unsigned(512, 10);
    -- the pixel ring (stage 45 -> stage 53)
    type t_pr is array (0 to 255) of std_logic_vector(31 downto 0);
    signal pr : t_pr := (others => (others => '0'));
    attribute no_rw_check of pr : signal is true;
    signal pr_wd, pr_q : std_logic_vector(31 downto 0) := (others => '0');
    signal pr_rp : unsigned(7 downto 0) := (others => '0');

    -- output conditioning
    signal s_bau, s_bav, s_baud, s_bavd : unsigned(12 downto 0) := to_unsigned(4096, 13);
    signal s_bah : std_logic_vector(7 downto 0) := (others => '0');
    signal s_u61, s_v61, s_u62, s_v62 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_ya, s_yb : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_y61, s_y62 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_yo : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_uo, s_vo : unsigned(9 downto 0) := to_unsigned(512, 10);
    constant C_KY : unsigned(9 downto 0) := unsigned(C_EN_K(31 downto 22));
    constant C_KU : unsigned(9 downto 0) := unsigned(C_EN_K(21 downto 12));
    constant C_KV : unsigned(9 downto 0) := unsigned(C_EN_K(11 downto 2));
    signal s_gky, s_gku, s_gkv : unsigned(9 downto 0) := to_unsigned(512, 10);

    -- s_gav_sr(k) = generated avid of the stage-(k+2) pixel: taps 0, 1 in fabric, 56 .. C_LAT - 1 from the ring;
    -- the ring also carries hsync / vsync / field (read 56 clocks late, 6 more in fabric = C_LAT)
    type t_bit_shift is array (0 to C_LAT - 1) of std_logic;
    signal s_gav_sr   : t_bit_shift := (others => '0');
    type t_yr is array (0 to 255) of std_logic_vector(3 downto 0);
    signal yr : t_yr := (others => "1110");
    attribute no_rw_check of yr : signal is true;
    signal y_wp, y_rp : unsigned(7 downto 0) := (others => '0');
    signal y_q  : std_logic_vector(3 downto 0) := "1110";
    type t_sy is array (57 to 62) of std_logic_vector(2 downto 0);
    signal s_sy : t_sy := (others => "111");

begin

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    p_yr : process(clk)
    begin
        if rising_edge(clk) then
            y_q <= yr(to_integer(y_rp));
            yr(to_integer(y_wp)) <= data_in.field_n & data_in.vsync_n & data_in.hsync_n & g_avid;
            y_wp <= y_wp + 1;
            y_rp <= y_wp - 54;                      -- y_q(0) = avid of the stage-57 pixel; syncs 56 clocks late
            s_sy(57) <= y_q(3 downto 1);
            for k in 58 to 62 loop s_sy(k) <= s_sy(k - 1); end loop;
        end if;
    end process p_yr;

    p_lb : process(clk)
    begin
        if rising_edge(clk) then
            s_lb_q <= lb(to_integer(s_lb_ra));
            if s_f2 = '1' then lb(to_integer(s_wcell)) <= "0000" & std_logic_vector(s_new); end if;
        end if;
    end process p_lb;

    p_rca : process(clk)
    begin
        if rising_edge(clk) then
            rca_q <= rca(to_integer(rc_ra));
            if rc_we = '1' then rca(to_integer(rc_wa)) <= rca_wd; end if;
        end if;
    end process p_rca;

    p_rcb : process(clk)
    begin
        if rising_edge(clk) then
            rcb_q <= rcb(to_integer(rc_ra));
            if rc_we = '1' then rcb(to_integer(rc_wa)) <= rcb_wd; end if;
        end if;
    end process p_rcb;

    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            r_pal_q <= C_EN_PAL(to_integer(r_pal_a));
            r_f_q   <= C_EN_F(to_integer(r_f_a));
            r_a_q   <= C_EN_A(to_integer(r_f_a));
            r_k_q   <= C_EN_K5(to_integer(r_k_a));
            r_m_q   <= C_EN_MAP(to_integer(r_m_a));
        end if;
    end process p_rom;

    ---------------------------------------------------------------------------
    -- Controls, vblank zone, per-field sequencer (one small operation per zone
    -- clock; the zone is quasi-static but timed at the pixel clock)
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
        variable v_k  : unsigned(9 downto 0);
        variable v_s  : unsigned(13 downto 0);
        variable v_t  : signed(13 downto 0);
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            -- per-mode constants
            case to_integer(unsigned(s_tid)) is
                when 0 | 4 | 8 | 12 =>
                    m_xc <= "10";
                    m_cx <= to_unsigned(111, 8); m_cwk <= to_unsigned(28, 8);
                when 5 | 6 | 14 =>
                    m_xc <= "01";
                    m_cx <= to_unsigned(118, 8); m_cwk <= to_unsigned(21, 8);
                when others =>
                    m_xc <= "00";
                    m_cx <= to_unsigned(127, 8); m_cwk <= to_unsigned(12, 8);
            end case;
            m_vs <= f_vstep_y(s_tid);
            case to_integer(unsigned(s_tid)) is
                when 8 | 12 | 5 | 1 =>       -- 50 Hz
                    m_dphi <= to_unsigned(5592, 14);
                    m_dsw <= to_unsigned(45, 7); m_dosc <= to_unsigned(57, 7);
                when 7 | 13 =>                -- 30 Hz
                    m_dphi <= to_unsigned(9320, 14);
                    m_dsw <= to_unsigned(75, 7); m_dosc <= to_unsigned(95, 7);
                when 11 =>                    -- 25 Hz
                    m_dphi <= to_unsigned(11184, 14);
                    m_dsw <= to_unsigned(90, 7); m_dosc <= to_unsigned(114, 7);
                when 3 | 9 =>                 -- 24 Hz
                    m_dphi <= to_unsigned(11650, 14);
                    m_dsw <= to_unsigned(94, 7); m_dosc <= to_unsigned(119, 7);
                when others =>                -- 60 Hz
                    m_dphi <= to_unsigned(4660, 14);
                    m_dsw <= to_unsigned(38, 7); m_dosc <= to_unsigned(47, 7);
            end case;
            -- camera mean (the cell-state sum x 2^24 / cells per field) ; vertical slew shift
            case to_integer(unsigned(s_tid)) is
                when 0      => m_r <= to_unsigned(777, 10); m_vsh <= to_unsigned(2, 3);
                when 4      => m_r <= to_unsigned(388, 10); m_vsh <= to_unsigned(3, 3);
                when 8      => m_r <= to_unsigned(647, 10); m_vsh <= to_unsigned(2, 3);
                when 12     => m_r <= to_unsigned(324, 10); m_vsh <= to_unsigned(3, 3);
                when 5 | 6 | 14 => m_r <= to_unsigned(146, 10); m_vsh <= to_unsigned(3, 3);
                when 1 | 2 | 10 => m_r <= to_unsigned(129, 10); m_vsh <= to_unsigned(2, 3);
                when others => m_r <= to_unsigned(65, 10); m_vsh <= to_unsigned(3, 3);
            end case;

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
            elsif s_zc /= 8191 then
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
                c_poly  <= registers_in(6)(0);
                c_slant <= registers_in(6)(1);
                c_inv <= registers_in(6)(2);
                c_print <= registers_in(6)(3);
                c_osc   <= registers_in(6)(4);
                -- Mode: equal eighths, a new zone latches 8 counts inside it; the two ends always latch
                v_k := unsigned(registers_in(0));
                if v_k(9 downto 3) = "0000000" then c_m <= "000";
                elsif v_k(9 downto 3) = "1111111" then c_m <= "111";
                elsif v_k(6 downto 3) /= "0000" and v_k(6 downto 3) /= "1111" then c_m <= v_k(9 downto 7); end if;
                z_phi <= z_phi + resize(m_dphi, 24);
                z_sw  <= z_sw + resize(m_dsw, 16);
                c_osp <= c_osp + resize(m_dosc, 16);
            end if;
            g_wm1 <= s_w - 1;
            -- Mode flags (decoded from the latched Mode, free running)
            -- K1 positions: 0 Barcode, 1 Gray, 2 Binary, 3 Vernier, 4 Morse, 5 Quadrature, 6 Radar, 7 Index
            if c_m = 1 or c_m = 2 or c_m = 5 then c_sq <= '1'; else c_sq <= '0'; end if;
            if c_m = 0 then c_bar <= '1'; else c_bar <= '0'; end if;
            if c_m = 3 then c_ver <= '1'; else c_ver <= '0'; end if;
            if c_m = 4 then c_mor <= '1'; else c_mor <= '0'; end if;
            if c_m = 5 then c_quad <= '1'; else c_quad <= '0'; end if;
            if c_m = 6 then c_rad <= '1'; else c_rad <= '0'; end if;
            if c_m = 0 or c_m = 4 then c_step <= '1'; else c_step <= '0'; end if;
            c_k6 <= s_g6(12 downto 8);
            if c_slant = '1' then
                c_cp <= resize(c_lean, 8) + 64; c_cm <= resize(c_lean, 8) - 64;
            elsif c_quad = '1' then
                c_cp <= resize(c_lean, 8) + 16; c_cm <= resize(c_lean, 8) - 16;
            else
                c_cp <= resize(c_lean, 8); c_cm <= resize(c_lean, 8);
            end if;

            -- shared glide (1/8 of the gap per field, +-2 deadband): four clocks per channel
            if s_zgo = '1' then
                z_gp <= "00"; z_gc <= "000"; z_grun <= '1';
            elsif z_grun = '1' then
                case z_gp is
                    when "00" =>
                        case to_integer(z_gc) is
                            when 0      => s_gr <= unsigned(registers_in(1));
                            when 1      => s_gr <= unsigned(registers_in(2));
                            when 2      => s_gr <= unsigned(registers_in(3));
                            when 3      => s_gr <= unsigned(registers_in(4));
                            when 4      => s_gr <= unsigned(registers_in(5));
                            when others => s_gr <= unsigned(registers_in(7));
                        end case;
                        z_gp <= "11";
                    when "11" =>
                        s_gd <= signed(resize(s_gr & "000", 15)) - signed(resize(s_g2, 15));
                        z_gp <= "01";
                    when "01" =>
                        if s_gd(14 downto 4) /= "00000000000" and s_gd(14 downto 4) /= "11111111111" then
                            s_gd <= shift_right(s_gd, 3);
                        else
                            s_gd <= (others => '0');
                        end if;
                        z_gp <= "10";
                    when others =>
                        -- rotate the six glide states one place (the head, updated, goes to the tail): after six
                        -- steps every state is home again
                        s_g2 <= s_g3; s_g3 <= s_g4; s_g4 <= s_g5; s_g5 <= s_g6; s_g6 <= s_gp;
                        s_gp <= unsigned(signed(s_g2) + s_gd(12 downto 0));
                        z_gp <= "00";
                        if z_gc = 5 then z_grun <= '0'; end if;
                        z_gc <= z_gc + 1;
                end case;
            end if;

            -- the Barcode / Morse stepper: one segment per 1024 phi (0.94 s), eased in a quarter (the other per-field
            -- values are computed by p_fw's serial multiplier)
            if s_zone = '1' and s_zc = 30 then
                if z_phi(17 downto 16) = "00" then
                    c_mstep <= (z_phi(23 downto 18) & "0000000000") + resize(z_phi(15 downto 8) & "00", 16);
                else
                    c_mstep <= (z_phi(23 downto 18) & "0000000000") + 1023;
                end if;
            end if;

            s_gav_sr(0) <= g_avid; s_gav_sr(1) <= s_gav_sr(0);
            s_gav_sr(56) <= y_q(0);
            for i in 57 to C_LAT - 1 loop s_gav_sr(i) <= s_gav_sr(i - 1); end loop;
        end if;
    end process p_ctrl;

    ---------------------------------------------------------------------------
    -- Field writer (from zone clock 30): one serial multiplier (14 steps a product, 19 clocks with the capture)
    --   phase 5: S (P12), P (K2), the duty (K4), the twist (K3) + its sway and the lean, the camera mean; the
    --            radial map folded into the beam: G' = S x the K5 ROM's scale, the hole offset, the beam's x start,
    --            its Y start and line step; phase 6: the x step and log2 G' (the normaliser) for the two AA scales
    --   phase 4: the track records, 64 clocks each: N = the Mode's count x P on the ladder 2^j +- 2^k ; the dip ;
    --            the angular AA scale at the track centre ; psi = k x phi + the twist accumulated per track ; ink
    ---------------------------------------------------------------------------
    p_fw : process(clk)
        variable v_ps : unsigned(15 downto 0);
        variable v_tw : signed(13 downto 0);
        variable v_lg : unsigned(8 downto 0);
        variable v_j, v_jj, v_tj, v_tk : unsigned(4 downto 0);
        variable v_c  : unsigned(2 downto 0);
        variable v_dp : unsigned(3 downto 0);
        variable v_sg, v_ke : std_logic;
        variable v_mt : unsigned(4 downto 0);
        variable v_ll : signed(11 downto 0);
        variable v_dc : unsigned(6 downto 0);
        variable v_lg10 : signed(9 downto 0);
    begin
        if rising_edge(clk) then
            rc_we <= '0';
            -- the beam's Y (Q.22): one virtual line step per line start (Y0 - one step is loaded per field below)
            if g_start = '1' then l_y <= l_y + signed(resize(c_vs, 30)); end if;
            -- the serial multiplier steps (any phase): acc += mc when mp(0); mc <<= 1; mp >>= 1
            if f_mp(0) = '1' then f_acc <= f_acc + f_mc; end if;
            f_mc <= f_mc(28 downto 0) & '0';
            f_mp <= '0' & f_mp(13 downto 1);
            if s_zone = '1' and s_zc = 30 then
                f_ph <= "101"; f_st <= (others => '0'); f_j <= (others => '0');
            end if;
            -- the normaliser (log2 G', each track's count mantissa and centre log2): shift up until bit 21
            if q_nz = '1' then
                if q_nv(21) = '0' and q_nc /= 21 then q_nv <= q_nv(20 downto 0) & '0'; q_nc <= q_nc + 1; end if;
            end if;
            case to_integer(f_ph) is
                when 5 =>
                    f_st <= f_st + 1;
                    case to_integer(f_st) is
                        when 0 =>
                            r_k_a <= s_g5(12 downto 5) & f_j(0);
                        when 2 =>
                            q_f <= r_k_q;
                        when 3 =>
                            f_acc <= (others => '0');
                            case to_integer(f_j) is
                                when 0 =>       -- S (Q8.8) = (256 + f) x 3 << e
                                    f_mc <= resize(to_unsigned(256, 9) + s_gp(10 downto 3), 30);
                                    f_mp <= resize(shift_left(to_unsigned(3, 5), to_integer(s_gp(12 downto 11))), 14);
                                when 1 =>       -- P (Q.10) = (256 + f) << e
                                    f_mc <= resize(to_unsigned(256, 9) + s_g2(10 downto 3), 30);
                                    f_mp <= resize(shift_left(to_unsigned(1, 4), to_integer(s_g2(12 downto 11))), 14);
                                when 2 =>       -- duty = 61 + 0.9 k
                                    f_mc <= resize(s_g4(12 downto 3), 30); f_mp <= to_unsigned(921, 14);
                                when 3 =>       -- |twist| x 7.68
                                    if s_g3(12) = '1' then f_mc <= resize(s_g3(11 downto 3), 30);
                                    else f_mc <= resize(to_unsigned(512, 10) - s_g3(12 downto 3), 30); end if;
                                    f_mp <= to_unsigned(3932, 14);
                                when 4 =>       -- the sway: |triangle| x 48 / 1024 - 192 (+-192)
                                    if z_sw(15) = '1' then f_mc <= resize(z_sw(14 downto 2), 30); else f_mc <= resize((not z_sw(14 downto 2)) + 1, 30); end if;
                                    f_mp <= to_unsigned(48, 14);
                                when 5 =>       -- the camera mean = the cell-state sum x 2^24 / cells
                                    f_mc <= resize(s_csum(25 downto 6), 30); f_mp <= resize(m_r, 14);
                                when 6 =>       -- G' (Q.8 beam units per virtual px) = S x the K5 scale (Q.11)
                                    f_mc <= resize(unsigned(q_f), 30); f_mp <= z_s256;
                                when 7 =>       -- the hole offset (Q.14 track units) = S x h / (1 - h) (Q.16)
                                    f_mc <= resize(unsigned(q_f), 30); f_mp <= z_s256;
                                when 8 =>       -- the beam's x start = G' x 960 (SD 720)
                                    f_mc <= resize(z_g, 30);
                                    if m_xc = "10" then f_mp <= to_unsigned(720, 14); else f_mp <= to_unsigned(960, 14); end if;
                                when 9 =>       -- the line start = G' x 540
                                    f_mc <= resize(z_g, 30); f_mp <= to_unsigned(540, 14);
                                when others =>  -- the line step = G' x the virtual line step (Q8)
                                    f_mc <= resize(z_g, 30); f_mp <= resize(m_vs, 14);
                            end case;
                        when 18 =>
                            case to_integer(f_j) is
                                when 0 => z_s256 <= f_acc(13 downto 0);
                                when 1 => z_p <= f_acc(11 downto 0);
                                when 2 => c_duty <= to_unsigned(61, 10) + f_acc(19 downto 10);
                                when 3 =>
                                    if s_g3(12) = '1' then c_tau <= resize(f_acc(21 downto 9), 16);
                                    else c_tau <= resize(not f_acc(21 downto 9), 16) + x"E001"; end if;
                                when 4 =>
                                    v_tw := signed(resize(f_acc(19 downto 10), 14)) - 192;
                                    c_tau <= c_tau + unsigned(resize(v_tw, 16));
                                when 5 =>
                                    -- the lean (K3's shear of every mark across its track) = the twist / 128
                                    v_tw := resize(shift_right(signed(c_tau), 7), 14);
                                    if v_tw(13) = '0' and v_tw(12 downto 6) /= "0000000" then c_lean <= to_signed(63, 7);
                                    elsif v_tw(13) = '1' and v_tw(12 downto 6) /= "1111111" then c_lean <= to_signed(-64, 7);
                                    else c_lean <= v_tw(6 downto 0); end if;
                                    if f_acc(29 downto 26) /= 0 then z_mean <= (others => '1'); else z_mean <= f_acc(25 downto 18); end if;
                                when 6 => z_g <= f_acc(28 downto 11);
                                when 7 => c_vh0 <= f_acc(29 downto 10);
                                when 8 => c_x0 <= -signed(resize(f_acc(27 downto 0), 29));
                                -- the beam's Y is loaded here (in the vblank: no line start until the field's first)
                                when 9 => l_y <= -signed(resize(f_acc(27 downto 0), 30));
                                when others =>
                                    c_vs <= f_acc(27 downto 8);
                                    l_y <= l_y - signed(resize(f_acc(27 downto 8), 30));
                            end case;
                            f_st <= (others => '0');
                            f_j <= f_j + 1;
                            if f_j = 10 then
                                f_ph <= "110";
                            end if;
                        when others => null;
                    end case;
                when 6 =>       -- the beam's x step, the AA scales (log2 G' through the normaliser: G' & 0000)
                    f_st <= f_st + 1;
                    if f_st = 0 then
                        case m_xc is
                            when "00"   => c_xs <= resize(z_g, 20);
                            when "01"   => c_xs <= resize(z_g, 20) + resize(z_g(17 downto 1), 20);
                            when others => c_xs <= resize(z_g & '0', 20);
                        end case;
                        q_nv <= resize(z_g & "0000", 22); q_nc <= (others => '0'); q_nz <= '1';
                    end if;
                    if f_st = 24 then
                        -- 16 log2 G' = 16 (17 - shifts) + the four bits under the leading one
                        v_lg := resize((to_unsigned(17, 5) - q_nc) & q_nv(20 downto 17), 9);
                        q_nz <= '0';
                        c_la <= signed(resize(to_unsigned(64, 10) - resize(v_lg, 10), 10));
                        c_wr <= signed(resize(to_unsigned(352, 10) - resize(m_cwk, 10) - resize(v_lg, 10), 10));
                        f_ph <= "100"; f_st <= (others => '0');
                        q_t <= (others => '0'); q_tw <= (others => '0'); q_cum <= resize(c_vh0, 22);
                        case to_integer(c_m) is
                            when 0 => q_a2 <= to_unsigned(12, 6); q_hs <= to_unsigned(4, 5);
                            when 1 => q_a2 <= to_unsigned(16, 6); q_hs <= to_unsigned(1, 5);
                            when 2 => q_a2 <= to_unsigned(4, 6);  q_hs <= to_unsigned(1, 5);
                            when 3 => q_a2 <= to_unsigned(14, 6); q_hs <= to_unsigned(1, 5);
                            when 4 => q_a2 <= to_unsigned(6, 6);  q_hs <= to_unsigned(6, 5);
                            when 5 => q_a2 <= to_unsigned(24, 6); q_hs <= to_unsigned(4, 5);
                            when 6 => q_a2 <= to_unsigned(8, 6);  q_hs <= to_unsigned(3, 5);
                            when others => q_a2 <= to_unsigned(26, 6); q_hs <= to_unsigned(6, 5);
                        end case;
                    end if;
                when 4 =>       -- the track records, 64 clocks each
                    f_st <= f_st + 1;
                    case to_integer(f_st) is
                        when 0 => r_f_a <= c_m & q_t;
                        when 1 =>       -- the ink walk's wrap (the step was added at the last track's write)
                            if q_a2 >= 30 then q_a2 <= q_a2 - 30; end if;
                        when 2 => q_f <= r_f_q; q_a <= r_a_q;
                        when 3 => f_mc <= resize(unsigned(q_f(11 downto 0)), 30); f_mp <= resize(z_p, 14); f_acc <= (others => '0');
                        when 18 =>      -- n0 (Q12.2) = F (Q11.1) x P (Q.10) >> 9 -> the normaliser ; the track centre
                            if f_acc(28 downto 11) = 0 then q_n0s <= '1'; else q_n0s <= '0'; end if;
                            q_nv <= f_acc(28 downto 9) & "00"; q_nc <= (others => '0'); q_nz <= '1';
                            q_cum <= q_cum + shift_left(resize(unsigned(q_f(15 downto 14)), 22) + 1, 13);
                        -- (n0 >= 4 is normalised by step 36: at most 17 shifts)
                        when 38 =>      -- the ladder class and the dip (a table by m6) ; derived tracks take the base's step
                            v_dc := C_DIPCL(to_integer(q_nv(20 downto 15)));
                            v_c := v_dc(6 downto 4);
                            v_dp := v_dc(3 downto 0);
                            v_j := resize(to_unsigned(19, 5) - q_nc, 5) - 2;
                            if q_n0s = '1' then v_j := (others => '0'); v_c := "000"; v_dp := "1111"; end if;
                            if v_c = "101" then v_j := v_j + 1; v_c := "000"; end if;
                            case q_f(13 downto 12) is
                                when "00"   => q_j <= v_j; q_c <= v_c; q_dip <= v_dp; q_bj <= v_j; q_bc <= v_c; q_bdp <= v_dp;
                                when "01"   => q_j <= q_bj; q_c <= q_bc; q_dip <= q_bdp;
                                when "10"   =>
                                    if q_bc = "100" then q_j <= q_bj + 1; q_c <= "000"; else q_j <= q_bj; q_c <= q_bc + 1; end if;
                                    q_dip <= q_bdp;
                                when others =>
                                    if q_bj >= 2 then q_j <= q_bj - 2; q_c <= q_bc; else q_j <= (others => '0'); q_c <= "000"; end if;
                                    q_dip <= q_bdp;
                            end case;
                        when 41 =>      -- the track centre (Q.14) = the hole + the widths before + half its own -> the normaliser
                            -- (the centre is >= 2^12: normalised by step 51, at most 9 shifts)
                            q_nv <= q_cum - shift_left(resize(unsigned(q_f(15 downto 14)), 22) + 1, 12);
                            q_nc <= (others => '0');
                        -- 16 log2 (segment px at the track centre) = log2q(centre) + CX + 96 - (16 j + mant + 32) + c_la,
                        -- one term a step; log2q(centre) = 16 (21 - shifts) + m4 = 16 (-shifts - 1) + m4 + 352
                        when 44 =>
                            q_ll <= signed(resize(m_cx, 12)) + resize(c_la, 12);
                            v_ps := (others => '0');
                            if q_a(4) = '1' then v_ps := z_phi(23 downto 8); end if;
                            if q_a(5) = '1' then v_ps := v_ps + (z_phi(22 downto 8) & '0'); end if;
                            rca_wd(31 downto 16) <= std_logic_vector(v_ps);
                        when 45 =>
                            q_ll <= q_ll + 352;
                            if q_a(6) = '1' then rca_wd(31 downto 16) <= std_logic_vector(unsigned(rca_wd(31 downto 16)) + (z_phi(21 downto 8) & "00")); end if;
                        when 46 =>      -- - 16 j (j clamped at 10) ; psi's sign
                            v_jj := q_j; if v_jj > 10 then v_jj := to_unsigned(10, 5); end if;
                            q_ll <= q_ll - signed(resize(v_jj & "0000", 12));
                            if q_a(7) = '1' then rca_wd(31 downto 16) <= std_logic_vector(unsigned(not rca_wd(31 downto 16)) + 1); end if;
                        when 47 =>      -- - (32 + the mantissa's 16 log2) ; psi + the accumulated twist
                            case to_integer(q_c) is
                                when 0 => v_mt := to_unsigned(0, 5);
                                when 1 => v_mt := to_unsigned(3, 5);
                                when 2 => v_mt := to_unsigned(5, 5);
                                when 3 => v_mt := to_unsigned(9, 5);
                                when others => v_mt := to_unsigned(13, 5);
                            end case;
                            q_ll <= q_ll - signed(resize('1' & v_mt, 12));
                            rca_wd(31 downto 16) <= std_logic_vector(unsigned(rca_wd(31 downto 16)) + q_tw);
                        when 52 =>      -- + 16 (-shifts - 1) + m4 (wiring: not shifts, the four bits under the leading one)
                            -- (signed: the leading '1' is the sign of -shifts - 1, so the term sign-extends)
                            v_lg10 := signed(unsigned'('1' & (not q_nc) & q_nv(20 downto 17)));
                            q_ll <= q_ll + resize(v_lg10, 12);
                        when 63 =>      -- the ladder terms ; write ; next track
                            v_jj := q_j; if v_jj > 10 then v_jj := to_unsigned(10, 5); end if;
                            case to_integer(q_c) is
                                when 0 => v_tj := v_jj; v_tk := (others => '0'); v_sg := '0'; v_ke := '0';
                                when 1 => v_tj := v_jj; v_sg := '0'; v_ke := '1';
                                          if v_jj >= 3 then v_tk := v_jj - 3; else v_tk := (others => '0'); end if;
                                when 2 => v_tj := v_jj; v_sg := '0'; v_ke := '1';
                                          if v_jj >= 2 then v_tk := v_jj - 2; else v_tk := (others => '0'); end if;
                                when 3 => v_tj := v_jj; v_sg := '0'; v_ke := '1';
                                          if v_jj >= 1 then v_tk := v_jj - 1; else v_tk := (others => '0'); end if;
                                when others => v_tj := v_jj + 1; v_sg := '1'; v_ke := '1';
                                          if v_jj >= 2 then v_tk := v_jj - 2; else v_tk := (others => '0'); end if;
                            end case;
                            -- the AA scale, halved and saturated to 8 bits
                            v_ll := shift_right(q_ll, 1);
                            if v_ll(11) = '0' and v_ll(10 downto 7) /= "0000" then v_ll := to_signed(127, 12);
                            elsif v_ll(11) = '1' and v_ll(10 downto 7) /= "1111" then v_ll := to_signed(-128, 12); end if;
                            rc_wa <= q_t;
                            rca_wd(15 downto 0) <= "00" & v_ke & v_sg & std_logic_vector(v_tj(3 downto 0))
                                      & std_logic_vector(v_tk(3 downto 0)) & std_logic_vector(q_dip);
                            rcb_wd <= std_logic_vector(v_ll(7 downto 0)) & std_logic_vector(q_a2(4 downto 1)) & q_a(3 downto 0);
                            rc_we <= '1';
                            q_nz <= '0';
                            q_a2 <= q_a2 + resize(q_hs, 6);
                            q_tw <= q_tw + c_tau;
                            q_t <= q_t + 1;
                            f_st <= (others => '0');
                            if q_t = 59 then f_ph <= "000"; end if;
                        when others => null;
                    end case;
                when others => null;
            end case;
        end if;
    end process p_fw;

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
    -- Source side: camera luma ((Y >> 2) - 16), averaged over 8-pixel cells, each
    -- cell slewed down the screen (one pole per line, 1/8 (1/4 interlaced); the first line of a field
    -- loads directly; the state lives in the cell store), then slewed across by
    -- two one-pole filters (1/8 per pixel).  AC-coupled: minus the field mean
    -- (the sum of the cell states), x 5, clipped to +-1 (Q.8).
    ---------------------------------------------------------------------------
    p_src : process(clk)
        variable v_l : unsigned(7 downto 0);
        variable v_d : signed(12 downto 0);
        variable v_e : signed(12 downto 0);
        variable v_u10 : unsigned(9 downto 0);
        variable v_u12 : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            -- 1: sample
            v_l := unsigned(data_in.y(9 downto 2));
            if v_l(7 downto 5) /= "000" or (v_l(4) = '1' and v_l(3 downto 0) /= "0000") then s_lin <= v_l - 16; else s_lin <= (others => '0'); end if;
            s_lav   <= data_in.avid;
            s_lc    <= s_wcol(2 downto 0);
            s_lcell <= s_wcol(10 downto 3);
            if data_in.avid = '1' then
                s_wcol  <= s_wcol + 1;
                s_lb_ra <= s_wcol(10 downto 3) + 1;
            else
                s_wcol  <= (others => '0');
                s_lb_ra <= (others => '0');
            end if;
            if s_zone = '1' then s_cfirst <= '1';
            elsif s_lav = '1' and data_in.avid = '0' then s_cfirst <= '0'; end if;
            -- 2: sum eight; at the eighth, take the cell's state (read a cell ahead) for the update
            s_f1 <= '0';
            if s_lav = '0' then
                s_cur <= unsigned(s_lb_q(11 downto 0));
            else
                if s_lc = 0 then s_acc <= resize(s_lin, 11); else s_acc <= s_acc + s_lin; end if;
                if s_lc = 7 then
                    s_sum8  <= s_acc + s_lin;
                    s_old   <= s_cur;
                    s_cur   <= unsigned(s_lb_q(11 downto 0));
                    s_fcell <= s_lcell;
                    s_f1    <= '1';
                end if;
            end if;
            s_cf1 <= s_cfirst;
            -- 3: state += (cell average x 16 - state) >> vsh  (the first line of the field loads)
            v_d := signed(resize(s_sum8 & '0', 13)) - signed(resize(s_old, 13));
            if m_vsh = 2 then v_d := signed(resize(s_old, 13)) + shift_right(v_d, 2);
            else v_d := signed(resize(s_old, 13)) + shift_right(v_d, 3); end if;
            if s_cf1 = '1' then s_new <= s_sum8 & '0'; else s_new <= unsigned(v_d(11 downto 0)); end if;
            s_wcell <= s_fcell;
            s_f2    <= s_f1;
            -- 4: write; the field sum of the cell states (8-bit) for the mean
            if s_zone = '1' and s_zc = 700 then
                s_csum <= (others => '0');
            elsif s_f2 = '1' then
                s_csum <= s_csum + resize(s_new(11 downto 4), 26);
            end if;

            -- pixel side: the cell stream (the line above's state; on the first line the latest cell sum), two
            -- slews across, minus the mean, x 5, clipped
            if s_cfirst = '1' then s_lv <= s_sum8 & '0'; else s_lv <= unsigned(s_lb_q(11 downto 0)); end if;
            v_e  := signed(resize(s_lv, 13)) - signed(resize(s_h1, 13));
            v_e  := signed(resize(s_h1, 13)) + shift_right(v_e, 3);
            s_h1 <= unsigned(v_e(11 downto 0));
            v_e  := signed(resize(s_h1, 13)) - signed(resize(s_h2, 13));
            v_e  := signed(resize(s_h2, 13)) + shift_right(v_e, 3);
            s_h2 <= unsigned(v_e(11 downto 0));
            s_lx <= signed(resize(s_h2(11 downto 4), 10)) - signed(resize(z_mean, 10));
            -- x 5, clipped to -256 .. 255, in offset binary (u = lx + 512, 5 lx = 5u - 2560): no sign net on both
            -- adder inputs (router1 hangs on a self-add)
            v_u10 := unsigned(s_lx) xor "1000000000";
            v_u12 := resize(v_u10, 12) + shift_left(resize(v_u10, 12), 2);
            if v_u12 >= 2816 then s_cv <= to_signed(255, 10);
            elsif v_u12 < 2304 then s_cv <= to_signed(-256, 10);
            else s_cv <= signed(std_logic_vector(v_u12(9 downto 0) xor "1000000000")); end if;
        end if;
    end process p_src;

    ---------------------------------------------------------------------------
    -- Beam: X (virtual, Q.4) of the stage-1 pixel, running on through the blank; Y (Q.4) per line
    ---------------------------------------------------------------------------
    p_beam : process(clk)
    begin
        if rising_edge(clk) then
            if s_gav_sr(0) = '1' and s_gav_sr(1) = '0' then
                b_x <= resize(c_x0, 30);                    -- the stage-3 pixel's x (the CORDIC samples it)
            else
                b_x <= b_x + signed(resize(c_xs, 30));
            end if;
        end if;
    end process p_beam;

    ---------------------------------------------------------------------------
    -- Polar: one CORDIC unit (vectoring, 14 iterations) at 1/16 of the pixel rate, on beam coordinates already in
    -- track units (Q.14, divided by the CORDIC gain: the radius comes out as the track coordinate before the hole).
    -- q16 = the column of the stage-3 pixel mod 16; q16 = 0 loads the sample (the left half-plane turned half a
    -- turn by one's complement: -x - 1, -y - 1),
    -- 1 .. 8 are full iterations (shifts 0 .. 7; after two, x is 1.5 max + 0.5 min: the Polygon's octagonal
    -- radius; after eight, x is the radius), 9 rescales x >> 8 and freezes it, 10 .. 15 turn y only (shifts
    -- 0 .. 5 of the rescaled x = x8 >> 8 .. 13): every shifter has eight positions (three mux levels). 15 hands the
    -- radius to its interpolator (output = stage 35); the angle's interpolator reloads 7 clocks later (output =
    -- stage 42), wrapping differences.
    ---------------------------------------------------------------------------
    p_cordic : process(clk)
        type t_atn is array (0 to 15) of integer;
        constant C_ATN : t_atn := (8192, 4836, 2555, 1297, 651, 326, 163, 81, 41, 20, 10, 5, 3, 1, 0, 0);
        variable v_x, v_y, v_xs, v_ys : signed(21 downto 0);
        variable v_n : unsigned(3 downto 0);
    begin
        if rising_edge(clk) then
            -- the next clock's controls (registered: q16 + 1, or the load at a line start)
            v_n := q16 + 1;
            if s_gav_sr(0) = '1' and s_gav_sr(1) = '0' then
                q16 <= (others => '0');
                cq_ld <= '1'; cq_x <= '0'; cq_r <= '0'; cq_y <= '0';
            else
                q16 <= v_n;
                cq_ld <= '0'; cq_x <= '0'; cq_r <= '0'; cq_y <= '0';
                if v_n = 0 then cq_ld <= '1';
                elsif v_n <= 8 then cq_x <= '1'; cq_y <= '1';
                elsif v_n = 9 then cq_r <= '1';
                else cq_y <= '1'; end if;
            end if;
            -- (three registers, each its own function so none merge: every select net drives one shifter)
            if v_n <= 8 then cq_shx <= resize(v_n - 1, 3); else cq_shx <= "000"; end if;
            if v_n <= 8 then cq_shy <= resize(v_n - 1, 3); else cq_shy <= resize(v_n - 10, 3); end if;
            if v_n = 0 then cq_ai <= "0000"; elsif v_n <= 8 then cq_ai <= v_n - 1; else cq_ai <= v_n - 2; end if;
            v_x := cu_x; v_y := cu_y;
            v_xs := shift_right(v_x, to_integer(cq_shy)); v_ys := shift_right(v_y, to_integer(cq_shx));
            -- x: the iteration (the sum through one mux), the load, the rescale, else hold
            if cq_x = '1' then
                if v_y(21) = '0' then cu_x <= v_x + v_ys; else cu_x <= v_x - v_ys; end if;
            elsif cq_ld = '1' then
                cu_x <= b_x(29 downto 8) xor (21 downto 0 => b_x(29));     -- (left half-plane: one's complement)
            elsif cq_r = '1' then
                cu_x <= shift_right(v_x, 8);
            end if;
            -- y, z
            if cq_y = '1' then
                if v_y(21) = '0' then
                    cu_y <= v_y - v_xs; cu_z <= cu_z + to_unsigned(C_ATN(to_integer(cq_ai)), 16);
                else
                    cu_y <= v_y + v_xs; cu_z <= cu_z - to_unsigned(C_ATN(to_integer(cq_ai)), 16);
                end if;
            elsif cq_ld = '1' then
                cu_y <= l_y(29 downto 8) xor (21 downto 0 => b_x(29));
                if b_x(29) = '1' then cu_z <= to_unsigned(32768, 16); else cu_z <= (others => '0'); end if;
            end if;
            -- the radius sample: Polygon after two iterations, Circle after eight (before the rescale)
            if (q16 = 3 and c_poly = '1') or (q16 = 9 and c_poly = '0') then pg_x <= cu_x; end if;
            -- the angle sample (final after q16 = 15)
            if q16 = 0 then it_new <= cu_z; end if;
            -- radius: at q16 = 15 the new sample's difference to the previous one; the sixteen pixels between them
            -- are 16 base + k d
            if q16 = 15 then
                v_y := pg_x - ip_r;
                ip_dr <= v_y(17 downto 0);
                ip_r <= pg_x;
                ir_acc <= shift_left(resize(ip_r, 26), 4);
            else
                ir_acc <= ir_acc + resize(ip_dr, 26);
            end if;
            -- angle: the same, seven clocks later, the difference taken mod one turn
            if q16 = 6 then
                it_d <= signed(it_new - it_prev);
                it_prev <= it_new;
                it_acc <= it_prev & "0000";
            else
                it_acc <= it_acc + unsigned(resize(it_d, 20));
            end if;
        end if;
    end process p_cordic;

    ---------------------------------------------------------------------------
    -- Pixel path
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_v   : signed(23 downto 0);
        variable v_e10 : unsigned(10 downto 0);
        variable v_fu  : unsigned(10 downto 0);
        variable v_fs11 : signed(10 downto 0);
        variable v_hr  : signed(10 downto 0);
        variable v_sl  : signed(21 downto 0);
        variable v_pa  : signed(12 downto 0);
        variable v_ap  : signed(10 downto 0);
        variable v_l   : signed(9 downto 0);
        variable v_tq  : signed(11 downto 0);
        variable v_w27 : unsigned(26 downto 0);
        variable v_s   : signed(21 downto 0);
        variable v_c   : signed(11 downto 0);
        variable v_t   : unsigned(15 downto 0);
        variable v_cc  : unsigned(11 downto 0);
        variable v_e   : unsigned(11 downto 0);
        variable v_hw  : signed(12 downto 0);
        variable v_dd  : signed(10 downto 0);
        variable v_u11 : unsigned(10 downto 0);
        variable v_u13 : unsigned(12 downto 0);
        variable v_ua, v_ur, v_cv, v_ub : unsigned(4 downto 0);
        variable v_fd  : signed(6 downto 0);
        variable v_fs  : signed(8 downto 0);
        variable v_br  : signed(10 downto 0);
        variable v_cl  : std_logic_vector(1 downto 0);
        variable v_tb  : std_logic_vector(15 downto 0);
        variable v_sn  : std_logic;
        variable v_rq  : unsigned(3 downto 0);
    begin
        if rising_edge(clk) then
            -- 36: the track coordinate (Q.14) minus the hole ; the width map's address (Mode, half units of width)
            v_v := signed(resize(ir_acc(25 downto 4), 24)) - signed(resize(c_vh0, 24));
            if v_v(23) = '1' or v_v(22 downto 20) /= "000" then p36_emp <= '1'; else p36_emp <= '0'; end if;
            r_m_a <= c_m & unsigned(v_v(19 downto 13));
            p36_vp <= unsigned(v_v(12 downto 4));
            -- 37: (the width map's registered read)
            p37_vp <= p36_vp; p37_emp <= p36_emp;
            -- 38: fabric copy
            p38_m <= r_m_q; p38_vp <= p37_vp; p38_emp <= p37_emp;
            -- 39: the position across the track (Q.10) by the width class ; the radial log scale
            v_e10 := unsigned(p38_m(1 downto 0)) & p38_vp;
            case p38_m(3 downto 2) is
                when "00"   => v_fu := v_e10(9 downto 0) & '0';
                when "01"   => v_fu := v_e10;
                when others => v_fu := ("0" & v_e10(10 downto 1)) + ("000" & v_e10(10 downto 3)) + ("00000" & v_e10(10 downto 5)) + ("0000000" & v_e10(10 downto 7));
            end case;
            if v_fu(10) = '1' then p39_fu <= (others => '1'); else p39_fu <= v_fu(9 downto 0); end if;
            p39_t <= unsigned(p38_m(9 downto 4));
            p39_emp <= p38_emp or p38_m(10);
            case p38_m(3 downto 2) is
                when "00"   => p39_lw <= c_wr - 16;
                when "01"   => p39_lw <= c_wr;
                when others => p39_lw <= c_wr + 9;
            end case;
            -- 40: the record address ; the radial distance (track units) ; the Quadrature slant
            rc_ra <= p39_t;
            pl_emp(40) <= p39_emp;
            pl_t0(40) <= p39_t(0);
            v_fs11 := signed(resize(p39_fu, 11)) - 512;
            if c_osc = '0' and p45_c < 0 then v_hr := to_signed(387, 11) + p45_c; else v_hr := to_signed(387, 11); end if;
            p40_dr <= v_hr - abs(v_fs11);
            p40_lw <= p39_lw;
            v_sl := v_fs11 * to_signed(13, 11);
            pl_sl(40) <= v_sl(13 downto 8);
            for k in 41 to 44 loop pl_sl(k) <= pl_sl(k - 1); end loop;
            -- 41, 42: radial: p = d (1 + mantissa), the shift by e - 6
            -- (x 1.5 = floor(3u / 2) - 1536 with u = d + 1024: offset binary, no self-add for router1)
            v_u11 := unsigned(p40_dr) xor "10000000000";
            v_u13 := resize(v_u11, 13) + shift_left(resize(v_u11, 13), 1);
            if p40_lw(3) = '1' then v_pa := signed(resize(v_u13(12 downto 1), 13)) - to_signed(1536, 13);
            else v_pa := resize(p40_dr, 13); end if;
            p41_pr <= v_pa;
            p41_ew <= p40_lw(9 downto 4);
            p42_dr <= f_ashift(p41_pr, p41_ew);      -- (the gap, 1.6 px, comes off at stage 52)
            for k in 41 to 43 loop pl_t0(k) <= pl_t0(k - 1); end loop;
            for k in 41 to 43 loop pl_emp(k) <= pl_emp(k - 1); end loop;
            -- 42: fabric copies of the record
            p42_ra <= rca_q; p42_rb <= rcb_q;
            -- 43: theta + psi ; the count ; the angular log scale ; code bits ; the Osc's two lobes ; into the ring:
            --     the log scale, the radial distance, the ink, the empty flag
            p43_th <= it_acc(19 downto 4) + unsigned(p42_ra(31 downto 16));
            p43_sh <= p42_ra(13 downto 4);
            v_l := shift_left(resize(signed(p42_rb(15 downto 8)), 10), 1);
            pr_wd <= "00000000000000" & std_logic_vector(p42_dr) & std_logic_vector(v_l);
            pr2_wd <= "0000000" & p42_ra(3 downto 0) & pl_emp(43) & p42_rb(7 downto 4);
            pl_code(43) <= p42_rb(3 downto 0);
            pl_ink(43) <= unsigned(p42_rb(7 downto 4));
            for k in 44 to 46 loop pl_ink(k) <= pl_ink(k - 1); end loop;
            for k in 44 to 49 loop pl_code(k) <= pl_code(k - 1); end loop;
            p43_q <= (it_acc(18 downto 10) & '0') - c_osp(15 downto 6);
            -- 44: the angle x count partial products ; the camera / Osc term
            v_w27 := shift_left(resize(p43_th, 27), to_integer(unsigned(p43_sh(7 downto 4))));
            p44_t1 <= v_w27(26 downto 6);
            v_w27 := shift_left(resize(p43_th, 27), to_integer(unsigned(p43_sh(3 downto 0))));
            if p43_sh(9) = '1' then p44_t2 <= v_w27(26 downto 6); else p44_t2 <= (others => '0'); end if;
            p44_sg <= p43_sh(8);
            -- the shear coefficient: the slant's sign is Quadrature's pair bit, else the track's parity
            if c_quad = '1' then v_sn := pl_code(43)(2); else v_sn := pl_t0(43); end if;
            if v_sn = '1' then p44_cf <= c_cm; else p44_cf <= c_cp; end if;
            if c_osc = '1' then
                v_tq := signed(resize(p43_q, 12)) - 512;
                v_tq := abs(v_tq) - 256;
                p44_c <= resize(v_tq - shift_right(v_tq, 3), 10);
            else
                p44_c <= s_cv;
            end if;
            -- 45: a = theta' N (Q11.10) ; the camera term x K6
            if p44_sg = '1' then p45_a <= p44_t1 - p44_t2; else p45_a <= p44_t1 + p44_t2; end if;
            p45_c <= resize(shift_right(p44_c * signed(resize(c_k6, 6)), 5), 11);
            p45_ln <= pl_sl(44) * p44_cf;
            -- 46: + the Quadrature slant, + the Barcode / Morse stepper -> segment index and position ; duty
            v_s := signed(resize(p45_a, 22));
            -- the shear (K3's lean, plus the slant: Quadrature's pairs opposite ways, S8 Slant alternate tracks
            -- opposite ways)
            v_s := v_s + resize(p45_ln, 22);
            if c_step = '1' then v_s := v_s + signed(resize(c_mstep, 22)); end if;
            p46_i <= unsigned(v_s(20 downto 10));
            p46_pos <= unsigned(v_s(9 downto 0));
            v_c := signed(resize(c_duty, 12)) + shift_left(resize(p45_c, 12), 1);
            if v_c(11) = '1' or v_c(10 downto 6) = "00000" then p46_d <= to_unsigned(64, 10);
            elsif v_c(10) = '1' or v_c(9 downto 6) = "1111" then p46_d <= to_unsigned(959, 10);
            else p46_d <= unsigned(v_c(9 downto 0)); end if;
            -- 47, 48: the code hash (x = index + 320 t + 1371: xor-shift ; shift-add, xor-shift, shift-add) ;
            --         the square wave's offset from its mark centre (mod 2048, folded) ; |pos - 512|
            v_t := resize(p46_i, 16) + shift_left(resize(pl_ink(46), 16), 8) + shift_left(resize(pl_ink(46), 16), 6) + 1371;
            p47_x <= v_t(11 downto 0) xor ("00000" & v_t(11 downto 5));
            if pl_code(46)(1) = '1' then v_cc := to_unsigned(512, 12); else v_cc := resize(p46_d, 12); end if;
            p47_c1 <= pl_code(46)(1);
            if pl_code(46)(0) = '1' then v_e := ("0" & p46_i(0) & p46_pos) + 512 - v_cc; else v_e := ("0" & p46_i(0) & p46_pos) - v_cc; end if;
            p47_e <= v_e;
            if p46_i = 0 then p47_iz <= '1'; else p47_iz <= '0'; end if;
            p47_il <= p46_i(3 downto 0);
            v_ap := signed(resize(p46_pos, 11)) - 512;
            v_ap := abs(v_ap);
            p47_ap <= unsigned(v_ap(9 downto 0));
            p47_p5 <= p46_pos(9 downto 5);
            p47_d <= p46_d;
            v_t := resize(p47_x, 16) + shift_left(resize(p47_x, 16), 4) + 16#5A3#;
            v_t := resize(v_t(11 downto 0) xor ("0000000" & v_t(11 downto 7)), 16);
            v_t := v_t + shift_left(v_t, 2);
            p48_h <= v_t(11 downto 4);
            if p47_e(10) = '1' and p47_e(9 downto 0) /= 0 then
                p48_e <= resize(to_unsigned(2048, 12) - resize(p47_e(10 downto 0), 12), 12);
            else
                p48_e <= resize(p47_e(10 downto 0), 12);
            end if;
            p48_c1 <= p47_c1; p48_iz <= p47_iz; p48_il <= p47_il; p48_ap <= p47_ap; p48_p5 <= p47_p5; p48_d <= p47_d;
            -- 49: the Mode's mark: half-width and offset ; index (white) marks ; the fade's mean ; Radar's light
            v_hw := (others => '0');
            p49_t2 <= (others => '0');
            p49_of <= resize(p48_ap, 12);
            p49_wh <= '0';
            p49_in <= to_unsigned(16, 5);
            if c_sq = '1' then
                if p48_c1 = '1' then v_hw := to_signed(512, 13); else v_hw := signed(resize(p48_d, 13)); end if;
                p49_of <= p48_e;
                if p48_iz = '1' and pl_code(48)(3) = '1' then p49_wh <= '1'; end if;
                p49_mv <= resize(p48_d(9 downto 6), 5);
            elsif c_rad = '1' then
                if p48_p5(4) = '1' then v_hw := to_signed(511, 13) - signed(resize(p48_ap, 13));
                else v_hw := to_signed(511, 13) + signed(resize(p48_ap, 13)); end if;
                p49_of <= (others => '0');
                v_rq := C_SQ16(to_integer(p48_p5));
                if v_rq = 0 then p49_in <= to_unsigned(1, 5); else p49_in <= resize(v_rq, 5); end if;
                p49_mv <= to_unsigned(6, 5);
            else
                -- table-driven marks: a class per segment -> half-width = base + (D >> s1) + (D >> s2)
                if c_bar = '1' then
                    if p48_h(7 downto 5) = "000" then v_cl := "00"; elsif p48_h(7 downto 4) < 7 then v_cl := "01";
                    elsif p48_h(7 downto 6) /= "11" then v_cl := "10"; else v_cl := "11"; end if;
                    if p48_il = "0000" and p48_h(7 downto 5) /= "000" then p49_wh <= '1'; end if;
                    p49_mv <= resize(p48_d(9 downto 7), 5) + 3;
                elsif c_ver = '1' then
                    if p48_il(1 downto 0) = "00" or pl_code(48)(1) = '1' then v_cl := "01"; else v_cl := "00"; end if;
                    if p48_il(2 downto 0) = "000" then p49_wh <= '1'; end if;
                    p49_mv <= resize(p48_d(9 downto 7), 5) + 1;
                elsif c_mor = '1' then
                    if p48_h(3 downto 1) = "000" then v_cl := "00"; elsif p48_h(0) = '1' then v_cl := "10"; else v_cl := "01"; end if;
                    if p48_h(3 downto 1) /= "000" and p48_h(7 downto 4) = "0000" then p49_wh <= '1'; end if;
                    p49_mv <= resize(p48_d(9 downto 7), 5) + 2;
                else
                    if p48_h(7 downto 5) = "000" then v_cl := "00"; else v_cl := "01"; end if;
                    if p48_h(7 downto 5) = "001" then p49_wh <= '1'; end if;
                    p49_mv <= to_unsigned(13, 5);
                end if;
                v_tb := f_hwtab(std_logic_vector(c_m) & v_cl);
                v_hw := resize(signed(v_tb(15 downto 6)), 13);
                case v_tb(5 downto 3) is
                    when "001" => v_hw := v_hw + signed(resize(shift_right(p48_d, 1), 13));
                    when "010" => v_hw := v_hw + signed(resize(shift_right(p48_d, 2), 13));
                    when "011" => v_hw := v_hw + signed(resize(shift_right(p48_d, 3), 13));
                    when others => null;
                end case;
                if v_tb(2 downto 0) = "011" then p49_t2 <= resize(shift_right(p48_d, 3), 7);
                elsif v_tb(2 downto 0) = "100" then p49_t2 <= resize(shift_right(p48_d, 4), 7); end if;
            end if;
            p49_hw <= v_hw;
            -- 50: the signed distance to the mark (Q.10)
            p50_dd <= p49_hw + signed(resize(p49_t2, 13)) - signed(resize(p49_of, 13));
            p50_wh <= p49_wh; p50_in <= p49_in;
            if c_inv = '1' then p50_mv <= to_unsigned(16, 5) - p49_mv; else p50_mv <= p49_mv; end if;
            -- 51: (the ring's stage-50 word) p = d (1 + mantissa) ; the fade weight
            v_l := signed(pr_q(9 downto 0));
            if p50_dd(12 downto 10) = "000" or p50_dd(12 downto 10) = "111" then v_dd := p50_dd(10 downto 0);
            elsif p50_dd(12) = '0' then v_dd := to_signed(1023, 11);
            else v_dd := to_signed(-1024, 11); end if;
            v_u11 := unsigned(v_dd) xor "10000000000";
            v_u13 := resize(v_u11, 13) + shift_left(resize(v_u11, 13), 1);
            if v_l(3) = '1' then v_pa := signed(resize(v_u13(12 downto 1), 13)) - to_signed(1536, 13);
            else v_pa := resize(v_dd, 13); end if;
            p51_pa <= v_pa;
            p51_e <= v_l(9 downto 4);
            v_l := v_l - 10;
            if v_l(9) = '1' then p51_f <= (others => '0'); elsif v_l(8 downto 4) /= "00000" then p51_f <= to_unsigned(16, 5); else p51_f <= unsigned(v_l(4 downto 0)); end if;
            p51_dr <= signed(pr_q(17 downto 10));
            p51_mv <= p50_mv; p51_in <= p50_in; p51_wh <= p50_wh;
            -- 52: the angular distance in px
            p52_da <= f_ashift(p51_pa, p51_e);
            -- the radial distance minus the gap (1.6 px), floored at -128
            v_ap := resize(p51_dr, 11) - 26;
            if v_ap(10) = '1' and v_ap(9 downto 7) /= "111" then p52_dr <= to_signed(-128, 8); else p52_dr <= v_ap(7 downto 0); end if;
            p52_f <= p51_f; p52_mv <= p51_mv; p52_in <= p51_in; p52_wh <= p51_wh;
            -- 53: coverages (0 .. 16), min (Radar: also its light ; S9 Invert: the angular coverage inverted)
            v_ua := f_cov(p52_da); v_ur := f_cov(p52_dr);
            if c_rad = '1' and v_ua > p52_in then v_ua := p52_in; end if;
            if c_inv = '1' then v_ua := to_unsigned(16, 5) - v_ua; end if;       -- S9 Invert: the gaps become the marks
            if v_ua < v_ur then p53_cov <= v_ua; else p53_cov <= v_ur; end if;
            p53_cr <= v_ur;
            p53_f <= p52_f; p53_mv <= p52_mv; p53_wh <= p52_wh;
            -- 54: the faded mean (min of the mean and the radial coverage)
            p54_cov <= p53_cov;
            if p53_mv < p53_cr then p54_cr <= p53_mv; else p54_cr <= p53_cr; end if;
            p54_w <= resize(shift_right(to_unsigned(16, 5) - p53_f, 2), 3);
            p54_wh <= p53_wh;
            -- 55: the fade: cov + (mean - cov) w / 4, w = (16 - f) / 4 = 0 .. 4
            v_fd := signed(resize(p54_cr, 7)) - signed(resize(p54_cov, 7));
            v_fs := (others => '0');
            if p54_w(0) = '1' then v_fs := v_fs + resize(v_fd, 9); end if;
            if p54_w(1) = '1' then v_fs := v_fs + shift_left(resize(v_fd, 9), 1); end if;
            if p54_w(2) = '1' then v_fs := v_fs + shift_left(resize(v_fd, 9), 2); end if;
            v_fs := shift_right(v_fs, 2) + signed(resize(p54_cov, 9));
            p55_cov <= unsigned(v_fs(4 downto 0));
            p55_wh <= p54_wh;
            -- 56: the light through the window (1 + 1.2 c, min), empty tracks, 0 .. 15 -> the palette address
            v_br := to_signed(16, 11) + shift_right(p45_c, 4) + shift_right(p45_c, 6);
            if v_br(10) = '1' or v_br(9 downto 0) = "0000000000" then v_ub := to_unsigned(1, 5);
            elsif v_br(9 downto 4) /= "000000" then v_ub := to_unsigned(16, 5); else v_ub := unsigned(v_br(4 downto 0)); end if;
            v_cv := p55_cov;
            if v_ub < v_cv then v_cv := v_ub; end if;
            if unsigned(pr2_q(8 downto 5)) < v_cv then v_cv := '0' & unsigned(pr2_q(8 downto 5)); end if;
            if v_cv > 15 then v_cv := to_unsigned(15, 5); end if;
            if pr2_q(4) = '1' then v_cv := (others => '0'); end if;
            if p55_wh = '1' then
                r_pal_a <= c_print & "1111" & v_cv(3 downto 0);
            else
                r_pal_a <= c_print & unsigned(pr2_q(3 downto 0)) & v_cv(3 downto 0);
            end if;
            -- 57: palette (EBR) ; 58: fabric copy
            p58_c <= r_pal_q;
            -- the ground (coverage 0) of the palette in use: black off the generated avid
            if c_print = '1' then
                s_gky <= unsigned(C_EN_PAL(256)(31 downto 22)); s_gku <= unsigned(C_EN_PAL(256)(21 downto 12)); s_gkv <= unsigned(C_EN_PAL(256)(11 downto 2));
            else
                s_gky <= C_KY; s_gku <= C_KU; s_gkv <= C_KV;
            end if;
            -- 59: black (the ground) off the generated avid
            if s_gav_sr(56) = '0' then
                s_y59 <= s_gky; s_u59 <= s_gku; s_v59 <= s_gkv;
            else
                s_y59 <= unsigned(p58_c(31 downto 22)); s_u59 <= unsigned(p58_c(21 downto 12)); s_v59 <= unsigned(p58_c(11 downto 2));
            end if;
            s_bah <= s_bah(6 downto 0) & s_gav_sr(56);
        end if;
    end process p_pix;

    ---------------------------------------------------------------------------
    -- The pixel ring: the stage-43 word (log scale, radial distance, ink, empty) read back as the stage-50 pixel's
    ---------------------------------------------------------------------------
    p_pr : process(clk)
    begin
        if rising_edge(clk) then
            pr_q <= pr(to_integer(pr_rp));
            pr(to_integer(y_wp)) <= pr_wd;
            pr_rp <= y_wp - 5;
            pr2_q <= pr2(to_integer(pr2_rp));
            pr2(to_integer(y_wp)) <= pr2_wd;
            pr2_rp <= y_wp - 10;                    -- the stage-43 word read back as the stage-55 pixel's
        end if;
    end process p_pr;

    ---------------------------------------------------------------------------
    -- Output filter stores (the box inputs 8 pixels back; box B's chroma kept to 8 bits)
    ---------------------------------------------------------------------------
    p_dl : process(clk)
    begin
        if rising_edge(clk) then
            s_dp <= s_dp + 1; s_dr <= s_dr + 1;
            s_qa <= da(to_integer(s_dr));
            da(to_integer(s_dp)) <= "000000000000" & std_logic_vector(s_u59) & std_logic_vector(s_v59);
            s_qy <= dy(to_integer(s_dp - 3));
            dy(to_integer(s_dp)) <= "000000" & std_logic_vector(s_y59);
            s_fa <= s_qa;
        end if;
    end process p_dl;

    ---------------------------------------------------------------------------
    -- Output conditioning: U and V through one [1 2 2 2 2 2 2 2 1]/16 box (two adjacent 8-sums, with the per-line
    -- resync: the sums snap back to the ground once 8 blank samples are in), Y through [1 2 1]/4 about the box's
    -- centre (4 pixels back), luma 13/16, the blanking gate
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_sc : unsigned(13 downto 0);
        variable v_dl : unsigned(9 downto 0);
        variable v_y  : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            -- box: stage 60 sums, stage 61 output
            if s_bah = "00000000" then
                s_bau <= s_gku & "000"; s_bav <= s_gkv & "000";
            else
                s_bau <= s_bau + s_u59 - unsigned(s_fa(19 downto 10));
                s_bav <= s_bav + s_v59 - unsigned(s_fa(9 downto 0));
            end if;
            s_baud <= s_bau; s_bavd <= s_bav;
            if s_gav_sr(58) = '1' then
                v_sc := resize(s_bau, 14) + s_baud; s_u61 <= v_sc(13 downto 4);
                v_sc := resize(s_bav, 14) + s_bavd; s_v61 <= v_sc(13 downto 4);
            else
                s_u61 <= s_gku; s_v61 <= s_gkv;
            end if;
            -- luma: [1 2 1] of the luma ring's taps 3, 4, 5 back (the box's centre)
            s_ya <= unsigned(s_qy(9 downto 0)); s_yb <= s_ya;
            v_y := resize(unsigned(s_qy(9 downto 0)), 12) + shift_left(resize(s_ya, 12), 1) + resize(s_yb, 12);
            s_y61 <= v_y(11 downto 2);
            -- 62: luma 13/16
            if s_y61 > 64 then v_dl := s_y61 - 64; else v_dl := (others => '0'); end if;
            s_y62 <= s_y61 - shift_right(v_dl, 3) - shift_right(v_dl, 4);
            s_u62 <= s_u61; s_v62 <= s_v61;
            -- 63 (= C_LAT + 1): blanking gate
            if s_gav_sr(C_LAT - 2) = '1' then
                s_yo <= s_y62; s_uo <= s_u62; s_vo <= s_v62;
            else
                s_yo <= to_unsigned(64, 10); s_uo <= to_unsigned(512, 10); s_vo <= to_unsigned(512, 10);
            end if;
        end if;
    end process p_out;

    s_io_align_in.y       <= std_logic_vector(s_yo);
    s_io_align_in.u       <= std_logic_vector(s_uo);
    s_io_align_in.v       <= std_logic_vector(s_vo);
    s_io_align_in.hsync_n <= s_sy(62)(0);
    s_io_align_in.vsync_n <= s_sy(62)(1);
    s_io_align_in.field_n <= s_sy(62)(2);
    s_io_align_in.avid    <= s_gav_sr(C_LAT - 1);

    -- IO-align pad: video and syncs delayed together, so only the total
    -- latency changes (62 -> 64).
    p_io_align_pad : process(clk)
    begin
        if rising_edge(clk) then
            s_io_align_pad(0) <= s_io_align_in;
            for i in 1 to 1 loop
                s_io_align_pad(i) <= s_io_align_pad(i - 1);
            end loop;
        end if;
    end process p_io_align_pad;

    data_out <= s_io_align_pad(1);

end architecture encoder;
