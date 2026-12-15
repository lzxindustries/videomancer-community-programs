-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Argand v0.1.0 (Tenbit) -- domain colouring of a moving rational function.
--
-- f(z) = N(z) / D(z)^s over up to ten zeros and poles that wander on small orbits.  Every pixel shows
-- u = Grid * log|f| (rings) and v = 12 (arg f + Twist ln|f|) / 2 pi + hue (twelve colour sectors): a conformal
-- checker that spirals into every zero, with keylines on the ring and sector edges and a dark pupil (Nyquist
-- fade) wherever the tiles get smaller than a few pixels.
--
--   K1  Mode     Roots, Dipoles, Mobius, Lattice, Flower, Blaschke, Swarm, Galaxy (the layout of zeros and poles)
--   K2  Poles    the weight s on the poles' log|.|: shallow dimples .. deep wells of tight rings (s = 1 at 50 %)
--   K3  Grid     ring spacing: broad bands .. a fine lattice (exponential, x0.25 .. x4)
--   K4  Twist    bipolar: rays and rings at the centre, spirals either way
--   K5  Zoom     the whole arrangement small .. one vortex filling the screen (exponential, x0.25 .. x8)
--   K6  Camera   how many levels the camera adds (whole rings + two whole sectors per level: a watermark)
--   S7  Draw     Colour / Ink (the grid alone, as lines on paper)
--   S8  Grid     Checker / Phase (sectors only)
--   S9  Palette  Dusk / Enamel
--   S10 Depth    Flat / Shade (every ring ramps darker toward its zero)
--   S11 Source   Video / Osc (drifting rings into the camera input)
--   P12 SPREAD   one vortex (every zero at the centre) .. zeros flung across the screen
--
-- Engine
--   per field  : a term sequencer on one serial multiplier works out the next field's zero and pole positions
--                (Mode ROM: base and orbit as affine functions of Spread, orbit angle phi + w T, Blaschke's mirror
--                poles through a serial divider, the zoom scale) into the idle bank of a term RAM, after the field's
--                constants (pole weight, ring gain, twist gain, slope offsets).
--   per sample : every 8th pixel of every 8th line, eleven slots of two clocks through one log-domain polar
--                converter (log2 table, u = log2(hi/lo) -> magnitude correction and octant angle tables): ten terms
--                w = z - z_k (poles first) into L_P, L_Z (log2 |w|) and A (arg, zeros minus poles), then the slope
--                D = (2 delta lm, 2 pi / ln 2 delta A) to the previous sample (Cauchy-Riemann: the horizontal step
--                of log f gives |(log f)'|).  Per sample: lm = L_Z - s L_P, u = Grid lm, v = A + Twist lm + hue
--                (serial multipliers) -> a sample-row RAM; the slope as a 1/8-octave log (the steeper of the two
--                sides; it drives the Nyquist fade) -> a second.  Three rows of each (two displayed, one filled).
--   per pixel  : a per-column vertical lerp (one field per clock), then a DDA across each 8-px span (v and u
--                differences wrap: one turn / eight rings); sector, ring parity; keyline coverage from the log of the
--                distance to the nearest edge minus the log of that family's slope at the pixel (span and band
--                steps; the band step halved on interlaced timings); Nyquist fade from the sample slope; a palette-and-tone ROM; out = base +
--                tile x coverage.  The camera (kikuchi's cell filter, four levels) flips ring parity and shifts two
--                sectors per level.
-- Output conditioning: [1 2 1]/4 on Y, U and V, luma 13/16, blanking gate.  Generated avid (parity-locked), one
-- latency in all modes (the syncs 40 clocks, set so the picture's first column is the frame's), the sync delay in a
-- block-RAM ring, virtual 1080-line coordinates.  Colours in the hardware convention (u = Cr, v = Cb).

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.argand_pkg.all;
use work.all;

architecture argand of program_top is
    constant C_LAT : integer := 36;   -- generated avid -> output avid (the picture rides with it)
    -- The output syncs leave C_SO = C_LAT + 4 clocks after the input's (= processing_delay_clks).  The generated avid,
    -- and the picture with it, sit 4 clocks behind the source's frame at a C_LAT sync delay, so the syncs follow 4
    -- clocks later: the picture's first column lands on the frame's first column and its last on the last.  4 is
    -- even, so the output hsync -> avid offset is the source's own (parity kept).
    constant C_SO  : integer := C_LAT + 4;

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
    -- x step per pixel in half virtual px: 1080 = 2, 720p = 3, SD = 4 (SD = the centre 1440 virtual px)
    function f_vstep_x(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0 | 4 | 8 | 12 => return to_unsigned(4, 3);
            when 5 | 6 | 14     => return to_unsigned(3, 3);
            when others         => return to_unsigned(2, 3);
        end case;
    end function;
    function f_lzc16(v : unsigned(15 downto 0)) return unsigned is
        variable n : unsigned(3 downto 0) := "1111";
    begin
        for i in 0 to 15 loop
            if v(i) = '1' then n := to_unsigned(15 - i, 4); end if;
        end loop;
        return n;
    end function;
    function f_msb12(v : unsigned(11 downto 0)) return unsigned is
        variable n : unsigned(3 downto 0) := (others => '0');
    begin
        for i in 0 to 11 loop
            if v(i) = '1' then n := to_unsigned(i, 4); end if;
        end loop;
        return n;
    end function;
    -- the three bits below bit n of e (zeros below bit 0)
    function f_mant3(e : unsigned(11 downto 0); n : unsigned(3 downto 0)) return unsigned is
        variable x : unsigned(14 downto 0);
        variable r : unsigned(2 downto 0) := "000";
    begin
        x := e & "000";
        for i in 0 to 11 loop
            if to_integer(n) = i then r := x(i + 2 downto i); end if;
        end loop;
        return r;
    end function;
    -- 8 log2(v): the msb position and the three bits below it (zeros below bit 0); 0 -> 0
    function f_log8_17(v : unsigned(16 downto 0)) return unsigned is
        variable n : integer range 0 to 16 := 0;
        variable x : unsigned(19 downto 0);
        variable r : unsigned(2 downto 0) := "000";
    begin
        for i in 0 to 16 loop
            if v(i) = '1' then n := i; end if;
        end loop;
        x := v & "000";
        for i in 0 to 16 loop
            if n = i then r := x(i + 2 downto i); end if;
        end loop;
        return to_unsigned(n, 5) & r;
    end function;

    attribute no_rw_check : boolean;

    ---------------------------------------------------------------------------
    -- memories
    ---------------------------------------------------------------------------
    -- term positions: address = 00 & bank & slot(4) & xy; Q2 virtual px, signed (y down the screen)
    type t_tm is array (0 to 255) of std_logic_vector(15 downto 0);
    signal tm_ram : t_tm := (others => (others => '0'));
    attribute no_rw_check of tm_ram : signal is true;
    signal tm_we : std_logic := '0';
    signal tm_wa, tm_ra : unsigned(7 downto 0) := (others => '0');
    signal tm_wd : std_logic_vector(15 downto 0) := (others => '0');
    signal tm_q, tm_f : std_logic_vector(15 downto 0) := (others => '0');

    -- sample rows: u(16) v(16), address = bank (row mod 3) & sample
    type t_rw is array (0 to 1023) of std_logic_vector(31 downto 0);
    signal rw_ram : t_rw := (others => (others => '0'));
    attribute no_rw_check of rw_ram : signal is true;
    signal rw_we : std_logic := '0';
    signal rw_ra : unsigned(9 downto 0) := (others => '0');
    signal rw_wd : std_logic_vector(31 downto 0);
    signal rw_q : std_logic_vector(31 downto 0) := (others => '0');
    -- slope rows: lq(7), same addressing
    type t_lr is array (0 to 1023) of std_logic_vector(7 downto 0);
    signal lr_ram : t_lr := (others => (others => '0'));
    attribute no_rw_check of lr_ram : signal is true;
    signal lr_we : std_logic := '0';
    signal lr_wa : unsigned(7 downto 0) := (others => '0');
    signal lr_wd : std_logic_vector(7 downto 0) := (others => '0');
    signal lr_q : std_logic_vector(7 downto 0) := (others => '0');

    -- camera cell store (12-bit state per 8-px cell)
    type t_cs is array (0 to 255) of std_logic_vector(15 downto 0);
    signal cs_ram : t_cs := (others => x"0000");
    attribute no_rw_check of cs_ram : signal is true;
    signal cs_we : std_logic := '0';
    signal cs_wa, cs_ra : unsigned(7 downto 0) := (others => '0');
    signal cs_wd, cs_q : std_logic_vector(15 downto 0) := x"0000";

    -- sync delay ring: hsync, vsync, field, generated avid
    type t_sr is array (0 to 255) of std_logic_vector(3 downto 0);
    signal sr_ram : t_sr := (others => "1110");
    attribute no_rw_check of sr_ram : signal is true;
    signal sr_wp : unsigned(7 downto 0) := (others => '0');
    signal sr_rp : unsigned(7 downto 0) := to_unsigned(256 - (C_LAT - 2), 8);
    signal sr_wd : std_logic_vector(3 downto 0);
    signal sr_q, r_sync : std_logic_vector(3 downto 0) := "1110";
    type t_so is array (1 to C_SO - C_LAT) of std_logic_vector(3 downto 1);
    signal r_so : t_so := (others => "111");   -- hsync, vsync, field: C_SO - C_LAT more clocks after r_sync

    -- ROMs
    signal lg_a : unsigned(7 downto 0) := (others => '0');
    signal lg_q : std_logic_vector(11 downto 0) := (others => '0');
    signal gt_a : unsigned(7 downto 0) := (others => '0');
    signal gt_q, gt_f : std_logic_vector(40 downto 0) := (others => '0');
    signal fe_ra : unsigned(9 downto 0) := (others => '0');
    signal fe_q, fe_f : std_logic_vector(15 downto 0) := (others => '0');
    signal pal_a : unsigned(8 downto 0) := (others => '0');
    signal pal_q, pal_f : std_logic_vector(31 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- timing, zone, controls
    ---------------------------------------------------------------------------
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_ysr  : unsigned(11 downto 0) := to_unsigned(256, 12);
    signal s_xsr  : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_zc   : unsigned(7 downto 0) := (others => '0');
    signal s_fc   : unsigned(3 downto 0) := (others => '0');
    signal s_avq  : std_logic := '0';
    signal s_hcnt, s_wmax : unsigned(11 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := to_unsigned(1920, 12);
    -- per-timing constants (latched at the zone start)
    signal c_x0   : signed(15 downto 0) := to_signed(-3838, 16);      -- first sample x (Q2 virtual px)
    signal c_xs16 : unsigned(6 downto 0) := to_unsigned(32, 7);        -- sample step (Q2)
    signal c_y0   : signed(19 downto 0) := to_signed(-138112, 20);    -- first sample row y (Q8 virtual lines)
    signal c_ys8  : unsigned(14 downto 0) := to_unsigned(2048, 15);
    signal c_kw   : unsigned(4 downto 0) := to_unsigned(26, 5);        -- keyline half width + 1/2, 1/16 px
    signal c_ilace : std_logic := '0';                                 -- interlaced timing: keylines halve the band step
    signal c_nc1  : unsigned(7 downto 0) := to_unsigned(240, 8);       -- last sample column
    signal c_nc3  : unsigned(7 downto 0) := to_unsigned(242, 8);       -- last period of a row
    signal c_ox0  : signed(13 downto 0) := to_signed(-2568, 14);      -- Osc: line start x - ring centre
    -- switches
    signal s_ink, s_phase, s_enam, s_shade, s_osc : std_logic := '0';
    -- knobs: glided (Q3), mode
    signal s_g2 : unsigned(12 downto 0) := to_unsigned(512 * 8, 13);
    signal s_g3 : unsigned(12 downto 0) := to_unsigned(512 * 8, 13);
    signal s_g4 : unsigned(12 downto 0) := to_unsigned(638 * 8, 13);
    signal s_g5 : unsigned(12 downto 0) := to_unsigned(409 * 8, 13);
    signal s_g6 : unsigned(12 downto 0) := to_unsigned(1023 * 8, 13);
    signal s_gp : unsigned(12 downto 0) := to_unsigned(614 * 8, 13);
    signal s_gm : unsigned(12 downto 0) := (others => '0');
    signal s_gd : signed(14 downto 0) := (others => '0');
    signal s_gr : unsigned(9 downto 0) := (others => '0');
    signal z_gp : std_logic_vector(1 downto 0) := "00";
    signal z_gc : unsigned(2 downto 0) := (others => '0');
    signal z_grun : std_logic := '0';
    signal s_mode : unsigned(2 downto 0) := (others => '0');
    signal s_d4a  : unsigned(8 downto 0) := to_unsigned(118, 9);       -- |twist offset| (0 .. 504)
    signal s_d4n  : std_logic := '0';
    signal s_gq   : unsigned(6 downto 0) := to_unsigned(95, 7);        -- camera gain
    -- base colour of the field
    signal k_y0, k_u0, k_v0 : unsigned(9 downto 0) := to_unsigned(512, 10);

    ---------------------------------------------------------------------------
    -- per-field engine
    ---------------------------------------------------------------------------
    signal fe_on  : std_logic := '0';
    signal fe_k   : unsigned(3 downto 0) := (others => '1');
    signal fe_p   : unsigned(2 downto 0) := (others => '0');
    signal fe_c   : unsigned(4 downto 0) := (others => '0');
    signal fe_tb  : unsigned(9 downto 0) := (others => '0');           -- term base (Mode * 80 + slot * 8)
    signal fe_a   : signed(19 downto 0) := (others => '0');
    signal fe_b   : unsigned(15 downto 0) := (others => '0');
    signal fe_acc : signed(20 downto 0) := (others => '0');
    signal fe_lo  : unsigned(15 downto 0) := (others => '0');
    signal fe_th  : unsigned(15 downto 0) := (others => '0');
    signal fe_rc  : std_logic := '0';
    signal fe_amp : unsigned(15 downto 0) := (others => '0');
    signal fe_xv  : signed(19 downto 0) := (others => '0');
    signal fe_trig : signed(12 downto 0) := (others => '0');
    signal fe_tneg : std_logic := '0';
    signal fe_sf  : unsigned(3 downto 0) := (others => '0');
    signal fe_kz  : unsigned(15 downto 0) := to_unsigned(1077, 16);
    signal fe_T   : unsigned(15 downto 0) := (others => '0');          -- field counter
    signal dv_on  : std_logic := '0';
    signal dv_rem : unsigned(12 downto 0) := (others => '0');
    signal dv_q   : unsigned(13 downto 0) := to_unsigned(2560, 14);
    signal dv_d   : unsigned(11 downto 0) := to_unsigned(2048, 12);
    signal dv_i   : unsigned(4 downto 0) := (others => '0');
    signal n_mode : unsigned(2 downto 0) := (others => '0');
    -- the field's constants
    signal lv_s   : unsigned(9 downto 0) := to_unsigned(256, 10);      -- pole weight (Q8)
    signal lv_gm  : unsigned(19 downto 0) := to_unsigned(145264, 20);  -- ring gain (2^17 = one ring per octave)
    signal lv_gv  : unsigned(15 downto 0) := to_unsigned(10176, 16);   -- twist gain
    signal lv_gvn : std_logic := '0';
    signal lv_c0  : unsigned(15 downto 0) := to_unsigned(45339, 16);   -- log2(2 K) (Q12): px units -> z units
    signal lv_cu  : unsigned(7 downto 0) := to_unsigned(71, 8);        -- ring-slope offset (less c0 / 512)
    signal lv_dl  : signed(7 downto 0) := to_signed(-4, 8);            -- sector-slope offset minus ring-slope offset
    signal lv_f0  : unsigned(6 downto 0) := to_unsigned(52, 7);        -- fade threshold
    signal lv_vm  : std_logic_vector(9 downto 0) := (others => '0');
    signal lv_bank : std_logic := '0';
    signal lv_hue : unsigned(15 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- sample engine
    ---------------------------------------------------------------------------
    signal e_ec   : unsigned(4 downto 0) := (others => '0');           -- slot clock, 0 .. 23
    signal e_run, e_rst, e_fin : std_logic := '0';
    signal f_term, f_post, f_wr, f_first : std_logic := '0';
    signal e_allow, e_row : unsigned(7 downto 0) := (others => '0');
    signal e_j    : unsigned(7 downto 0) := (others => '0');
    signal e_X, e_Y : signed(15 downto 0) := (others => '0');
    signal e_Yq8  : signed(19 downto 0) := (others => '0');
    signal e_bank, e_wb : unsigned(1 downto 0) := "00";
    signal e_stb  : std_logic_vector(0 to 19) := (others => '0');   -- e_stb(n): a slot issued n + 1 clocks back
    -- converter front
    signal c_d    : signed(16 downto 0) := (others => '0');
    signal c_a, c_ax, c_lo : unsigned(15 downto 0) := (others => '0');
    signal c_sg, c_sx : std_logic := '0';
    type t_f3 is array (0 to 6) of std_logic_vector(2 downto 0);
    signal c_fl : t_f3 := (others => "000");                         -- sw sx sy, two clocks per stage
    -- log2 unit (one value per clock: hi then lo)
    signal l0_v, l1_v : unsigned(15 downto 0) := (others => '0');
    signal l1_z : unsigned(3 downto 0) := (others => '0');
    signal l2_f, l3_f : unsigned(2 downto 0) := (others => '0');
    signal l2_e, l3_e, l5_e : unsigned(3 downto 0) := (others => '0');
    signal l3_s : unsigned(4 downto 0) := (others => '0');
    signal l5_p : unsigned(7 downto 0) := (others => '0');
    signal l5_v : unsigned(11 downto 0) := (others => '0');
    signal l6_L, l6_Ld : unsigned(16 downto 0) := (others => '0');
    -- u path (one slot per two clocks)
    signal u0_u   : unsigned(15 downto 0) := (others => '0');
    signal u0_Lh, u2_Lh : unsigned(16 downto 0) := (others => '0');
    signal u4_Lh  : signed(17 downto 0) := (others => '0');
    signal u1_uf, u3_uf : unsigned(2 downto 0) := (others => '0');
    signal u4_gp  : unsigned(9 downto 0) := (others => '0');
    signal u4_tp  : unsigned(10 downto 0) := (others => '0');
    signal u5_gi  : unsigned(11 downto 0) := (others => '0');
    signal u5_ti  : unsigned(12 downto 0) := (others => '0');
    signal u6_Lr  : signed(17 downto 0) := (others => '0');
    signal u6_a   : unsigned(15 downto 0) := (others => '0');
    -- sums
    signal a_LP   : signed(18 downto 0) := (others => '0');
    signal a_LZ   : signed(19 downto 0) := (others => '0');
    signal a_A    : unsigned(15 downto 0) := (others => '0');
    -- slope captures and the slope-row writer
    signal q_ls, q_lsp : unsigned(6 downto 0) := (others => '1');
    signal q_go, q_have : std_logic := '0';
    signal lr_wc  : unsigned(7 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- per-sample post
    ---------------------------------------------------------------------------
    signal sm_b   : unsigned(9 downto 0) := (others => '0');
    signal sm_lp  : signed(19 downto 0) := (others => '0');
    signal sm_ll  : std_logic_vector(1 downto 0) := "00";
    signal p_lm, q_lm : signed(20 downto 0) := (others => '0');
    signal p_A, d_A : unsigned(15 downto 0) := (others => '0');
    signal q_xs, q_ys : signed(16 downto 0) := (others => '0');   -- the D registers
    signal pm_bu  : unsigned(19 downto 0) := (others => '0');
    signal pm_bv  : unsigned(15 downto 0) := (others => '0');
    signal pm_u, pm_v : signed(21 downto 0) := (others => '0');
    signal pm_ul  : std_logic_vector(3 downto 0) := "0000";
    signal pm_vl  : std_logic_vector(1 downto 0) := "00";
    signal pm_vx  : unsigned(15 downto 0);
    signal p_wc   : unsigned(7 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- display
    ---------------------------------------------------------------------------
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc  : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt : unsigned(11 downto 0) := (others => '0');
    signal g_start, g_st1, g_avd : std_logic := '0';
    signal a_line : unsigned(10 downto 0) := (others => '0');
    signal a_bank : unsigned(1 downto 0) := "00";
    signal a_tick : std_logic := '0';
    signal d_on   : std_logic := '0';
    signal d_cnt  : unsigned(11 downto 0) := (others => '0');
    signal d_fy   : unsigned(2 downto 0) := (others => '0');
    signal d_bt, d_bb : unsigned(1 downto 0) := "00";
    signal rd16, t16, i1_t, i2_t : unsigned(15 downto 0) := (others => '0');
    signal i1_d   : signed(15 downto 0) := (others => '0');
    signal i2_p   : signed(18 downto 0) := (others => '0');
    signal cj_u, cj_v, cp_u, cp_v : unsigned(15 downto 0) := (others => '0');
    signal cj_lq, cp_lq : unsigned(9 downto 0) := (others => '0');
    signal dd_au, dd_av : unsigned(18 downto 0) := (others => '0');
    signal dd_su, dd_sv : unsigned(15 downto 0) := (others => '0');
    signal dd_lq  : unsigned(12 downto 0) := (others => '0');
    signal dd_sl  : signed(10 downto 0) := (others => '0');
    -- vertical steps of u and v per column (B - T) and the span's mean, for the keyline slopes
    signal cj_du, cp_du, cj_dv, cp_dv, dd_du, dd_dv : signed(15 downto 0) := (others => '0');

    -- colour path
    signal c1_sec : unsigned(3 downto 0) := (others => '0');
    signal c1_fv  : unsigned(12 downto 0) := (others => '0');
    signal c1_eu  : unsigned(11 downto 0) := (others => '0');
    signal c1_par : std_logic := '0';
    signal c1_fu3 : unsigned(2 downto 0) := (others => '0');
    signal c1_lq  : unsigned(6 downto 0) := (others => '0');
    signal c1_ahu, c1_avu, c1_ahv, c1_avv : unsigned(15 downto 0) := (others => '0');
    signal c2_ou, c2_ov : unsigned(16 downto 0) := (others => '0');
    signal c3_l8u, c3_l8v, c4_l8v : unsigned(7 downto 0) := (others => '0');
    signal c1_lev : unsigned(1 downto 0) := "00";
    signal c2_eu, c2_ev, c3_ev : unsigned(11 downto 0) := (others => '0');
    signal c2_nu, c3_nv : unsigned(3 downto 0) := (others => '0');
    signal c3_leu, c4_lev : unsigned(6 downto 0) := (others => '0');
    signal c4_ldu, c5_ldm : unsigned(7 downto 0) := (others => '0');
    signal c6_d   : unsigned(5 downto 0) := (others => '0');
    signal c7_k1  : unsigned(4 downto 0) := (others => '0');
    signal c8_a, c9_a : unsigned(4 downto 0) := (others => '0');
    type t_u10a is array (2 to 6) of unsigned(9 downto 0);
    signal cr_ad : t_u10a := (others => (others => '0'));             -- sector(4) par fu3(3) lev(2)
    type t_u4a is array (2 to 7) of unsigned(3 downto 0);
    signal cr_fd : t_u4a := (others => (others => '0'));              -- fade
    signal d1_py0 : signed(15 downto 0) := (others => '0');
    signal d1_py1 : signed(12 downto 0) := (others => '0');
    signal d1_pu, d1_pv, d2_pu, d2_pv : signed(12 downto 0) := (others => '0');
    signal d2_py  : signed(15 downto 0) := (others => '0');
    signal co_y, co_u, co_v : unsigned(9 downto 0) := to_unsigned(512, 10);

    -- camera
    signal s_ox  : signed(13 downto 0) := (others => '0');
    signal s_oy  : signed(20 downto 0) := (others => '0');
    signal o1_ax, o1_ay, o2_mx, o2_mn : unsigned(12 downto 0) := (others => '0');
    signal o3_d  : unsigned(13 downto 0) := (others => '0');
    signal s_osc_l : unsigned(7 downto 0) := (others => '0');
    signal s_wcol : unsigned(10 downto 0) := (others => '0');
    signal s_lin : unsigned(7 downto 0) := (others => '0');
    signal s_lav : std_logic := '0';
    signal s_lc  : unsigned(2 downto 0) := (others => '0');
    signal s_lcell, s_fcell, s_c2, s_wcell : unsigned(7 downto 0) := (others => '0');
    signal s_acc, s_sum8 : unsigned(10 downto 0) := (others => '0');
    signal s_cur, s_old, s_old2, s_new : unsigned(11 downto 0) := (others => '0');
    signal s_f1, s_f3 : std_logic := '0';
    signal sg_acc : unsigned(10 downto 0) := (others => '0');
    signal sg_a   : unsigned(10 downto 0) := (others => '0');
    signal sg_m   : unsigned(6 downto 0) := (others => '0');
    signal sg_c   : unsigned(2 downto 0) := (others => '0');
    signal sg_lb, sg_run, sg_done : std_logic := '0';
    signal s_lv  : unsigned(11 downto 0) := (others => '0');
    signal s_h1  : unsigned(15 downto 0) := (others => '0');
    signal s_lev : unsigned(1 downto 0) := "00";

    -- output conditioning
    signal q1_y, q2_y : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal q1_u, q2_u, q1_v, q2_v : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal f_y : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal f_u, f_v : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal o_y : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal o_u, o_v : unsigned(9 downto 0) := to_unsigned(512, 10);

    type t_bit_shift is array (0 to 31) of std_logic;
    signal s_gav_sr : t_bit_shift := (others => '0');   -- s_gav_sr(k) = generated avid k + 1 clocks back

begin

    ---------------------------------------------------------------------------
    -- Memories: one write statement each, registered reads
    ---------------------------------------------------------------------------
    p_tm : process(clk)
    begin
        if rising_edge(clk) then
            tm_q <= tm_ram(to_integer(tm_ra));
            if tm_we = '1' then tm_ram(to_integer(tm_wa)) <= tm_wd; end if;
        end if;
    end process p_tm;

    p_rw : process(clk)
    begin
        if rising_edge(clk) then
            rw_q <= rw_ram(to_integer(rw_ra));
            if rw_we = '1' then rw_ram(to_integer(e_wb & p_wc)) <= rw_wd; end if;
        end if;
    end process p_rw;

    p_lr : process(clk)
    begin
        if rising_edge(clk) then
            lr_q <= lr_ram(to_integer(rw_ra));
            if lr_we = '1' then lr_ram(to_integer(e_wb & lr_wa)) <= lr_wd; end if;
        end if;
    end process p_lr;

    p_cs : process(clk)
    begin
        if rising_edge(clk) then
            cs_q <= cs_ram(to_integer(cs_ra));
            if cs_we = '1' then cs_ram(to_integer(cs_wa)) <= cs_wd; end if;
        end if;
    end process p_cs;

    -- sync ring: written every clock, read C_LAT - 2 entries back (C_LAT - 1 clocks of delay at sr_q)
    sr_wd <= data_in.hsync_n & data_in.vsync_n & data_in.field_n & g_avid;
    p_sr : process(clk)
    begin
        if rising_edge(clk) then
            sr_q <= sr_ram(to_integer(sr_rp));
            sr_ram(to_integer(sr_wp)) <= sr_wd;
            sr_wp <= sr_wp + 1;
            sr_rp <= sr_rp + 1;
            r_sync <= sr_q;
            r_so(1) <= r_sync(3 downto 1);
            for i in 2 to C_SO - C_LAT loop r_so(i) <= r_so(i - 1); end loop;
        end if;
    end process p_sr;

    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            lg_q  <= C_LOG2T(to_integer(lg_a));
            gt_q  <= C_GT(to_integer(gt_a));
            fe_q  <= C_FE(to_integer(fe_ra));
            pal_q <= C_PALT(to_integer(pal_a));
        end if;
    end process p_rom;

    ---------------------------------------------------------------------------
    -- Timing, vblank zone, width, switches, Mode, shared glide
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
        variable v_k  : unsigned(9 downto 0);
        variable v_s  : signed(10 downto 0);
        variable v_g  : unsigned(9 downto 0);
        variable v_ie : unsigned(1 downto 0);
        variable v_gd : signed(14 downto 0);
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            s_ysr <= f_vstep_y(s_tid);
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
            elsif s_zc /= 255 then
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

            -- K1 Mode: the label index for the first fields after load, then eight zones (a new zone only 8
            -- counts inside it, except at the two ends)
            v_k := unsigned(registers_in(0));
            if s_fc /= 15 and v_k < 8 then
                s_mode <= v_k(2 downto 0);
            elsif (v_k(6 downto 3) /= "0000" or v_k(9 downto 7) = "000") and
                  (v_k(6 downto 3) /= "1111" or v_k(9 downto 7) = "111") then
                s_mode <= v_k(9 downto 7);
            end if;

            -- K4 Twist: bipolar about 512 with a +-8 deadband
            v_g := s_g4(12 downto 3);
            v_s := signed(resize(v_g, 11)) - to_signed(512, 11);
            s_d4n <= v_s(10);
            if v_s > -9 and v_s < 9 then
                s_d4a <= (others => '0');
            elsif v_s(10) = '1' then
                s_d4a <= resize(unsigned(not v_s(9 downto 0)) - 7, 9);
            else
                s_d4a <= resize(unsigned(v_s(9 downto 0)) - 8, 9);
            end if;
            -- K6 camera gain: 0 .. 95 per luma step
            v_g := s_g6(12 downto 3);
            s_gq <= resize(shift_right(resize(v_g, 12) + shift_left(resize(v_g, 12), 1), 5), 7);

            if s_zgo = '1' then
                if s_fc /= 15 then s_fc <= s_fc + 1; end if;
                s_w <= s_wmax; s_wmax <= (others => '0');
                s_ink   <= registers_in(6)(0);
                s_phase <= registers_in(6)(1);
                s_enam  <= registers_in(6)(2);
                s_shade <= registers_in(6)(3);
                s_osc   <= registers_in(6)(4);
                v_ie(1) := registers_in(6)(0); v_ie(0) := registers_in(6)(2);
                k_y0 <= unsigned(C_K0(to_integer(v_ie))(29 downto 20));
                k_u0 <= unsigned(C_K0(to_integer(v_ie))(19 downto 10));
                k_v0 <= unsigned(C_K0(to_integer(v_ie))(9 downto 0));
                c_nc1   <= s_wmax(10 downto 3);
                c_nc3   <= s_wmax(10 downto 3) + 2;
                c_y0    <= signed(resize(shift_right(s_ysr, 1), 20)) - to_signed(138240, 20);
                c_ys8   <= shift_left(resize(s_ysr, 15), 3);
                case to_integer(s_xsr) is
                    when 4 =>
                        c_x0 <= to_signed(-2876, 16); c_xs16 <= to_unsigned(64, 7); c_ox0 <= to_signed(480 - 2568, 14);
                    when 3 =>
                        c_x0 <= to_signed(-3837, 16); c_xs16 <= to_unsigned(48, 7); c_ox0 <= to_signed(-2568, 14);
                    when others =>
                        c_x0 <= to_signed(-3838, 16); c_xs16 <= to_unsigned(32, 7); c_ox0 <= to_signed(-2568, 14);
                end case;
                if s_xsr = 2 then
                    if registers_in(6)(0) = '1' then c_kw <= to_unsigned(28, 5); else c_kw <= to_unsigned(26, 5); end if;
                else
                    -- 720p / SD: wider keylines (Ink or Phase: +2/16 px each side, both: +4/16): no one-row horizontal lines
                    if registers_in(6)(0) = '1' and registers_in(6)(1) = '1' then c_kw <= to_unsigned(28, 5);
                    elsif registers_in(6)(0) = '1' or registers_in(6)(1) = '1' then c_kw <= to_unsigned(26, 5);
                    else c_kw <= to_unsigned(24, 5); end if;
                end if;
                -- 480i, 576i, 1080i: each field is drawn whole, so a field line is ~2x a pixel's width in virtual px;
                -- the keylines halve the band's vertical step so horizontal and vertical lines keep one weight
                case to_integer(unsigned(s_tid)) is
                    when 0 | 8 | 1 | 2 | 10 => c_ilace <= '1';
                    when others             => c_ilace <= '0';
                end case;
            end if;

            -- shared glide (1/8 of the gap per field, +-2 deadband), from the zone start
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
                        v_gd := signed(resize(s_gr & "000", 15)) - signed(resize(s_gm, 15));
                        if v_gd(14 downto 4) = "00000000000" or v_gd(14 downto 4) = "11111111111" then
                            s_gd <= (others => '0');
                        else
                            s_gd <= shift_right(v_gd, 3);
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

            s_gav_sr(0) <= g_avid;
            for i in 1 to 31 loop s_gav_sr(i) <= s_gav_sr(i - 1); end loop;
        end if;
    end process p_ctrl;

    ---------------------------------------------------------------------------
    -- Per-field engine (zone + 40 ..): the field's constants (term slot 15: c0 pole weight s = x2/4 + x2^2/2048,
    -- c1 zoom scale K, c2 twist gain and ring gain, c3 slope offsets), then for each term slot eight products on
    -- one serial multiplier (24 clocks each: operand word at 0, load at 3, 16 iterations from 4, sine at 4 / 7,
    -- addend word at 17, result at 20, clamp at 21, store at 22):
    --   p0 theta = phi + w T        p1 A = aA + bA S  (Blaschke poles: aA R)
    --   p2 X = aBx + bBx S          p3 X += cos x A   p4 Zx = X K
    --   p5 Y = -aBy - bBy S         p6 Y -= sin x A   p7 Zy = Y K      (y down the screen)
    -- S = Spread (Q11), R = 1 / (0.25 + 0.75 S) (serial divider).
    ---------------------------------------------------------------------------
    p_fe : process(clk)
        variable v_P   : signed(36 downto 0);
        variable v_r   : signed(19 downto 0);
        variable v_ad  : signed(19 downto 0);
        variable v_sum : signed(20 downto 0);
        variable v_ang : unsigned(15 downto 0);
        variable v_t   : unsigned(13 downto 0);
        variable v_rr  : unsigned(12 downto 0);
        variable v_x2  : unsigned(9 downto 0);
        variable v_e3, v_e5 : unsigned(10 downto 0);
        variable v_w   : unsigned(2 downto 0);
        variable v_d   : unsigned(8 downto 0);
        variable v_sp  : unsigned(12 downto 0);
        variable v_gm  : unsigned(19 downto 0);
        variable v_tg  : unsigned(11 downto 0);
        variable v_dl  : signed(8 downto 0);
        variable v_f0  : signed(8 downto 0);
    begin
        if rising_edge(clk) then
            fe_f <= fe_q;
            tm_we <= '0';
            v_x2 := s_g2(12 downto 3);
            v_e3 := resize(s_g3(12 downto 3), 11) + 38;                                -- k3 + 38
            v_e5 := resize(s_g5(12 downto 3), 11) + resize(s_g5(12 downto 5), 11);    -- 1.25 k5

            -- the field counter, the hue, the term bank and its valid mask turn over at the zone start
            if s_zgo = '1' then
                fe_T <= fe_T + 1;
                lv_hue <= lv_hue + 12;
                lv_bank <= not lv_bank;
                lv_vm <= C_VMASK(to_integer(n_mode));
            end if;

            if s_zone = '1' and s_zc = 40 then
                fe_on <= '1'; fe_k <= "1111"; fe_p <= "000"; fe_c <= (others => '0');
                n_mode <= s_mode;
                fe_tb <= resize(s_mode & "000000", 10) + resize(s_mode & "0000", 10);    -- Mode * 80
                -- R = 2^22 / s', s' = 512 + 3 S / 4 (Q11)
                v_sp := resize(s_gp(12 downto 2), 13) + resize(s_gp(12 downto 3), 13);
                dv_d <= to_unsigned(512, 12) + resize(v_sp(12 downto 1), 12);
                dv_on <= '1'; dv_i <= (others => '0'); dv_rem <= (others => '0'); dv_q <= (others => '0');
            end if;

            -- serial divider (23 iterations; the dividend 2^22 has its only set bit first)
            if dv_on = '1' then
                if dv_i = 0 then v_rr := to_unsigned(1, 13);
                else v_rr := dv_rem(11 downto 0) & '0'; end if;
                if v_rr >= resize(dv_d, 13) then
                    dv_rem <= v_rr - resize(dv_d, 13); dv_q <= dv_q(12 downto 0) & '1';
                else
                    dv_rem <= v_rr; dv_q <= dv_q(12 downto 0) & '0';
                end if;
                dv_i <= dv_i + 1;
                if dv_i = 22 then dv_on <= '0'; end if;
            end if;

            if fe_on = '1' then
                fe_c <= fe_c + 1;
                if fe_c = 23 then
                    fe_c <= (others => '0');
                    if fe_k = 15 then
                        if fe_p = 3 then fe_k <= (others => '0'); fe_p <= "000"; else fe_p <= fe_p + 1; end if;
                    else
                        if fe_p = 7 then
                            if fe_k = 9 then fe_on <= '0'; else fe_k <= fe_k + 1; end if;
                            fe_tb <= fe_tb + 8;
                            fe_p <= "000";
                        else
                            fe_p <= fe_p + 1;
                        end if;
                    end if;
                end if;

                -- ROM reads: the operand at 0, the sine at 4, the addend at 17
                if fe_c = 0 then
                    if fe_k = 15 then
                        if fe_p = 1 then fe_ra <= "110" & v_e5(7 downto 1);
                        else fe_ra <= "1110000000"; end if;                                  -- 22078
                    else
                        case to_integer(fe_p) is
                            when 0      => v_w := "110";                                     -- w
                            when 1      => if fe_rc = '1' then v_w := "100"; else v_w := "101"; end if;
                            when 2      => v_w := "001";                                     -- bBx
                            when others => v_w := "011";                                     -- -bBy
                        end case;
                        fe_ra <= fe_tb(9 downto 3) & v_w;
                    end if;
                elsif fe_c = 4 then
                    if fe_p = 2 then v_ang := fe_th + 16384; else v_ang := fe_th; end if;  -- p2: cos, p5: sin
                    if v_ang(14) = '1' then v_t := not v_ang(13 downto 0); else v_t := v_ang(13 downto 0); end if;
                    fe_ra <= "101" & v_t(13 downto 7); fe_sf <= v_t(6 downto 3);
                    if fe_p = 2 then fe_tneg <= v_ang(15); else fe_tneg <= not v_ang(15); end if;
                elsif fe_c = 17 then
                    case to_integer(fe_p) is
                        when 0      => v_w := "111";                                         -- phi
                        when 1      => v_w := "100";                                         -- aA
                        when 2      => v_w := "000";                                         -- aBx
                        when others => v_w := "010";                                         -- -aBy
                    end case;
                    if fe_k = 15 then fe_ra <= "110" & v_e3(7 downto 1);                     -- the ring gain's 2^frac
                    else fe_ra <= fe_tb(9 downto 3) & v_w; end if;
                end if;

                -- load the multiplier
                if fe_c = 3 then
                    fe_acc <= (others => '0'); fe_lo <= (others => '0');
                    if fe_k = 15 then
                        case to_integer(fe_p) is
                            when 0 =>
                                fe_a <= signed(resize(v_x2, 20)); fe_b <= resize(v_x2, 16);
                            when 1 =>   -- 2^frac = 32768 + table (< 32768)
                                v_gm := "00001" & unsigned(fe_f(14 downto 0));
                                fe_a <= signed(v_gm);
                                fe_b <= shift_left(to_unsigned(270, 16), to_integer(v_e5(10 downto 8)));
                            when others =>
                                fe_a <= resize(signed(fe_f), 20); fe_b <= resize(s_d4a, 16);
                        end case;
                    else
                        case to_integer(fe_p) is
                            when 0 =>
                                fe_a <= resize(signed(fe_f), 20); fe_b <= fe_T;
                            when 1 =>
                                fe_a <= resize(signed(fe_f), 20);
                                if fe_rc = '1' then fe_b <= resize(dv_q, 16);
                                else fe_b <= resize(s_gp(12 downto 2), 16); end if;
                            when 2 | 5 =>
                                fe_a <= resize(signed(fe_f), 20); fe_b <= resize(s_gp(12 downto 2), 16);
                            when 3 | 6 =>
                                fe_a <= resize(fe_trig, 20); fe_b <= fe_amp;
                            when others =>
                                fe_a <= fe_xv; fe_b <= fe_kz;
                        end case;
                    end if;
                end if;

                -- cos (p2) / sin (p5): quarter table + 4-bit interpolation, for the next product
                if fe_c = 7 then
                    v_d := unsigned(fe_f(4 downto 0)) * fe_sf;
                    v_tg := resize(unsigned(fe_f(15 downto 5)), 12) + resize(v_d(8 downto 4), 12);
                    if fe_tneg = '1' then fe_trig <= not signed('0' & v_tg);   -- one's complement: -x - 1
                    else fe_trig <= signed('0' & v_tg); end if;
                end if;

                -- 16 iterations (shift-right accumulator; P = acc * 2^16 + lo)
                if fe_c >= 4 and fe_c <= 19 then
                    if fe_b(0) = '1' then v_sum := fe_acc + resize(fe_a, 21); else v_sum := fe_acc; end if;
                    fe_acc <= shift_right(v_sum, 1);
                    fe_lo  <= v_sum(0) & fe_lo(15 downto 1);
                    fe_b   <= '0' & fe_b(15 downto 1);
                end if;

                -- result (the addend: the ROM word read at 17, or X)
                if fe_c = 20 then
                    v_P := fe_acc & signed(fe_lo);
                    case to_integer(fe_p) is
                        when 1      => if fe_rc = '1' then v_ad := (others => '0'); else v_ad := resize(signed(fe_f), 20); end if;
                        when 2 | 5  => v_ad := resize(signed(fe_f), 20);
                        when 3 | 6  => v_ad := fe_xv;
                        when others => v_ad := (others => '0');
                    end case;
                    v_r := v_P(30 downto 11) + v_ad;
                    if fe_k = 15 then
                        case to_integer(fe_p) is
                            when 0 => lv_s <= resize(v_x2(9 downto 2), 10) + unsigned(v_P(20 downto 11));
                            when 1 =>
                                fe_kz <= unsigned(v_P(30 downto 15));
                                lv_c0 <= to_unsigned(37179, 16) + resize(v_e5(10 downto 1) & "00000", 16);
                            when 2 =>
                                lv_gv <= unsigned(v_P(23 downto 8)); lv_gvn <= s_d4n;
                                v_gm := "00001" & unsigned(fe_f(14 downto 0));
                                lv_gm <= shift_left(v_gm, to_integer(v_e3(10 downto 8)));
                            when others =>
                                lv_cu <= to_unsigned(C_U0, 8) - resize(v_e3(10 downto 5), 8) - resize(lv_c0(15 downto 9), 8);
                                v_dl := signed(resize(v_e3(10 downto 5), 9))
                                        - signed(resize(unsigned(C_TW(to_integer(s_d4a(8 downto 5)))), 9))
                                        - to_signed(19, 9);
                                lv_dl <= v_dl(7 downto 0);
                                v_f0 := to_signed(48, 9) - v_dl;
                                if v_dl < 0 then lv_f0 <= unsigned(v_f0(6 downto 0));
                                else lv_f0 <= to_unsigned(48, 7); end if;
                        end case;
                    else
                        case to_integer(fe_p) is
                            when 0 => fe_th <= unsigned(fe_f(15 downto 1) & '0') + fe_lo; fe_rc <= fe_f(0);
                            when 1 => fe_amp <= unsigned(v_r(15 downto 0));
                            when others => fe_xv <= v_r;
                        end case;
                    end if;
                end if;
                -- clamp and store Zx (p4) / Zy (p7) into the idle bank
                if fe_c = 21 then
                    if fe_xv > 32767 then tm_wd <= std_logic_vector(to_signed(32767, 16));
                    elsif fe_xv < -32767 then tm_wd <= std_logic_vector(to_signed(-32767, 16));
                    else tm_wd <= std_logic_vector(fe_xv(15 downto 0)); end if;
                    tm_wa <= "00" & (not lv_bank) & fe_k(3 downto 0) & fe_p(0);
                    if fe_k /= 15 and (fe_p = 4 or fe_p = 7) then tm_we <= '1'; end if;
                end if;
            end if;
        end if;
    end process p_fe;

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
                g_cnt  <= to_unsigned(1, 12);
            elsif g_avid = '1' then
                g_cnt <= g_cnt + 1;
                if g_cnt = s_w or g_hsr = '1' then
                    g_avid <= '0';
                end if;
            end if;
        end if;
    end process p_gavid;
    g_start <= '1' when (g_sel = '0' and g_rsr(1) = '1') or (g_sel = '1' and g_rsr(2) = '1') else '0';

    ---------------------------------------------------------------------------
    -- Sample engine: row control, slot issue, log-polar converter, sums, slope captures
    --   one sample per 24 clocks: term slots 0..9 issued at slot clock 0, 2 .. 18 (poles in 0..3), the slope slot
    --   at 20 (D of the sample before, from the post).  A slot's sums land 20 clocks after its issue.
    ---------------------------------------------------------------------------
    p_eng : process(clk)
        variable v_d   : signed(16 downto 0);
        variable v_hi  : unsigned(15 downto 0);
        variable v_m   : unsigned(15 downto 0);
        variable v_u   : unsigned(16 downto 0);
        variable v_k   : unsigned(3 downto 0);
        variable v_lq  : signed(9 downto 0);
        variable v_ng  : std_logic;
        variable v_bq  : unsigned(1 downto 0);
        variable v_val : std_logic;
        variable v_new : std_logic;
        variable v_e   : signed(15 downto 0);
        variable v_pl  : std_logic;
        variable v_df  : signed(16 downto 0);
    begin
        if rising_edge(clk) then
            -- free-running slot clock
            if e_ec = 23 then e_ec <= (others => '0'); else e_ec <= e_ec + 1; end if;

            -- row control: rows 0..2 once the field's constants are in, then one more per 8-line band
            e_rst <= '0'; e_fin <= '0';
            if s_zgo = '1' then
                e_run <= '0'; e_allow <= (others => '0'); e_row <= (others => '0');
                e_bank <= "00"; e_Yq8 <= c_y0;
                f_term <= '0'; f_post <= '0'; f_wr <= '0';
            else
                if s_zone = '1' and s_zc = 160 then e_allow <= to_unsigned(3, 8);
                elsif a_tick = '1' then e_allow <= e_allow + 1; end if;
                if e_ec = 23 then
                    v_new := '0';
                    if e_run = '0' then
                        if e_row < e_allow then
                            e_run <= '1'; e_j <= (others => '0'); v_new := '1';
                            e_X <= c_x0; e_Y <= resize(shift_right(e_Yq8, 6), 16); e_wb <= e_bank; e_rst <= '1';
                        end if;
                    else
                        e_X <= e_X + signed(resize(c_xs16, 16));
                        e_j <= e_j + 1;
                        if e_j = c_nc3 then
                            e_run <= '0'; e_fin <= '1'; e_row <= e_row + 1;
                            if e_bank = 2 then e_bank <= "00"; else e_bank <= e_bank + 1; end if;
                            e_Yq8 <= e_Yq8 + signed(resize(c_ys8, 20));
                        end if;
                    end if;
                    -- next period's work: term slots for samples 0..nc1, the post one period later, the write one more
                    if v_new = '1' or (e_run = '1' and e_j < c_nc1) then f_term <= '1'; else f_term <= '0'; end if;
                    f_post <= f_term; f_wr <= f_post;
                    if e_run = '1' and e_j = 0 then f_first <= '1'; else f_first <= '0'; end if;
                end if;
            end if;

            -- issue: tm address = bank & slot & word (slot clock = 2 slot + word)
            tm_ra <= "00" & lv_bank & e_ec;
            e_stb(0) <= '0';
            if e_ec(0) = '0' then
                if e_ec < 20 then e_stb(0) <= f_term;
                elsif e_ec = 20 then e_stb(0) <= f_post; end if;
            end if;
            e_stb(1 to 19) <= e_stb(0 to 18);

            -- converter front: one subtractor (dx = X - X_k at stage 2, -dy = Y - Y_k at 3, so its sign flag is
            -- inverted; the slope slot passes D), one abs
            tm_f <= tm_q;
            if e_stb(2) = '1' then v_e := e_X; else v_e := e_Y; end if;
            v_df := resize(v_e, 17) - resize(signed(tm_f), 17);
            if e_stb(2) = '1' or e_stb(3) = '1' then
                if e_ec = 23 then c_d <= q_xs;
                elsif e_ec = 0 then c_d <= q_ys;
                else c_d <= v_df; end if;
            end if;
            if e_stb(3) = '1' or e_stb(4) = '1' then
                v_d := c_d;
                if v_d(16) = '1' then v_d := -v_d; end if;
                c_a <= unsigned(v_d(15 downto 0)); c_sg <= c_d(16);
            end if;
            if e_stb(4) = '1' then c_ax <= c_a; c_sx <= c_sg; end if;
            -- stage 5: the larger into the log2 unit, the smaller held for the next clock
            if c_a > c_ax then v_hi := c_a; else v_hi := c_ax; end if;
            if e_stb(5) = '1' then
                if c_a > c_ax then c_lo <= c_ax; c_fl(0) <= '1' & c_sx & (not c_sg);
                else c_lo <= c_a; c_fl(0) <= '0' & c_sx & (not c_sg); end if;
                l0_v <= v_hi;
            else
                l0_v <= c_lo;
            end if;
            if e_stb(7) = '1' then c_fl(1) <= c_fl(0); end if;
            if e_stb(9) = '1' then c_fl(2) <= c_fl(1); end if;
            if e_stb(11) = '1' then c_fl(3) <= c_fl(2); end if;
            if e_stb(13) = '1' then c_fl(4) <= c_fl(3); end if;
            if e_stb(15) = '1' then c_fl(5) <= c_fl(4); end if;
            if e_stb(17) = '1' then c_fl(6) <= c_fl(5); end if;

            -- log2 unit: hi, then lo; L = e 2^12 + log2(1 + m) (Q12), 3-bit interpolation
            l1_v <= l0_v; l1_z <= f_lzc16(l0_v);
            v_m := shift_left(l1_v, to_integer(l1_z));
            lg_a <= v_m(14 downto 7); l2_f <= v_m(6 downto 4); l2_e <= 15 - l1_z;
            l3_f <= l2_f; l3_e <= l2_e; l3_s <= unsigned(C_LS(to_integer(lg_a(7 downto 4))));
            l5_p <= l3_s * l3_f; l5_v <= unsigned(lg_q); l5_e <= l3_e;
            l6_L <= resize(l5_e & x"000", 17) + resize(l5_v, 17) + resize(l5_p(7 downto 3), 17);
            l6_Ld <= l6_L;

            -- u path: u = log2(hi / lo) -> g (magnitude correction), theta (octant angle)
            if e_stb(12) = '1' then
                v_u := l6_Ld - l6_L;
                if v_u(16) = '1' then u0_u <= (others => '1'); else u0_u <= v_u(15 downto 0); end if;
                u0_Lh <= l6_Ld;
            end if;
            if e_stb(13) = '1' then gt_a <= u0_u(15 downto 8); u1_uf <= u0_u(7 downto 5); end if;
            if e_stb(14) = '1' then u2_Lh <= u0_Lh; end if;
            if e_stb(15) = '1' then u3_uf <= u1_uf; end if;
            gt_f <= gt_q;
            if e_stb(16) = '1' then
                u4_gp <= unsigned(gt_f(28 downto 22)) * u3_uf;
                u4_tp <= unsigned(gt_f(7 downto 0)) * u3_uf;
                u4_Lh <= signed(resize(u2_Lh, 18)) - signed(resize(lv_c0, 18));   -- log2|w| in z units
            end if;
            if e_stb(17) = '1' then
                u5_gi <= unsigned(gt_f(40 downto 29)) - resize(u4_gp(9 downto 3), 12);
                u5_ti <= unsigned(gt_f(20 downto 8)) - resize(u4_tp(10 downto 3), 13);
            end if;
            if e_stb(18) = '1' then
                u6_Lr <= u4_Lh + signed(resize(u5_gi, 18));
                -- angle = quarter base + / - theta (sw sx sy = c_fl(6)); a pole (slot 0..3, here at slot clock
                -- 19 21 23 1) takes minus the angle; the negative side drops its +1
                if e_ec = 19 or e_ec = 21 or e_ec = 23 or e_ec = 1 then v_pl := '1'; else v_pl := '0'; end if;
                v_ng := c_fl(6)(2) xor c_fl(6)(1) xor c_fl(6)(0) xor v_pl;
                v_bq := c_fl(6)(1) & '0';
                if c_fl(6)(2) = '1' then
                    if (c_fl(6)(1) xor c_fl(6)(0)) = '1' then v_bq := v_bq - 1; else v_bq := v_bq + 1; end if;
                end if;
                if v_pl = '1' then v_bq := 0 - v_bq; end if;
                if v_ng = '1' then
                    u6_a <= (v_bq - 1) & '1' & (not u5_ti(12 downto 0));
                else
                    u6_a <= v_bq & '0' & u5_ti(12 downto 0);
                end if;
            end if;

            -- sums (slot k lands at slot clock 2k + 20: k = (ec / 2 + 2) mod 12): one bare adder each, enabled by the
            -- slot's valid bit (poles carry minus their angle); they restart in free cycles: A from the hue and L_P at
            -- slot clock 19, L_Z at 3 (each after the post has read it)
            v_k := e_ec(4 downto 1) + 2;
            if v_k >= 12 then v_k := v_k - 12; end if;
            v_val := '0';
            if e_stb(19) = '1' and v_k < 10 then v_val := lv_vm(to_integer(v_k)); end if;
            if e_ec = 19 then a_A <= lv_hue; elsif v_val = '1' then a_A <= a_A + u6_a; end if;
            if e_ec = 19 then a_LP <= (others => '0');
            elsif v_val = '1' and v_k < 4 then a_LP <= a_LP + resize(u6_Lr, 19); end if;
            if e_ec = 3 then a_LZ <= (others => '0');
            elsif v_val = '1' and v_k >= 4 then a_LZ <= a_LZ + resize(u6_Lr, 20); end if;
            q_go <= '0';
            if e_stb(19) = '1' then
                if v_k = 10 then
                    v_lq := signed(resize(lv_cu, 10)) - resize(u6_Lr(17 downto 9), 10);
                    if v_lq < 0 then q_ls <= (others => '0');
                    elsif v_lq > 127 then q_ls <= (others => '1');
                    else q_ls <= unsigned(v_lq(6 downto 0)); end if;
                    q_go <= '1';
                end if;
            end if;

            -- slope rows: sample n - 1 takes the steeper of its two sides when D(n) arrives; the last sample
            -- takes its left side at the end of the row
            lr_we <= '0';
            if e_rst = '1' then
                q_have <= '0'; lr_wc <= (others => '0');
            elsif q_go = '1' or e_fin = '1' then
                if q_have = '1' or e_fin = '1' then
                    if e_fin = '1' then lr_wd <= '0' & std_logic_vector(q_lsp);
                    elsif q_ls < q_lsp then lr_wd <= '0' & std_logic_vector(q_ls);
                    else lr_wd <= '0' & std_logic_vector(q_lsp); end if;
                    lr_wa <= lr_wc; lr_wc <= lr_wc + 1;
                    lr_we <= '1';
                end if;
                if q_go = '1' then q_lsp <= q_ls; q_have <= '1'; end if;
            end if;
        end if;
    end process p_eng;

    ---------------------------------------------------------------------------
    -- Per-sample post (slot-clock driven; sample j's post runs in period j + 1): s x L_P (ec 3..12), lm and the
    -- arg step (15), the slope D (16), then u = gm lm >> 16 (20 iterations) and v = A + gv lm >> 14
    -- (16 iterations) from ec 16; the row write at ec 12 of the next period.
    ---------------------------------------------------------------------------
    p_post : process(clk)
        variable v_s21 : signed(20 downto 0);
        variable v_dl  : signed(21 downto 0);
        variable v_y   : signed(17 downto 0);
        variable v_su, v_sv : signed(22 downto 0);
    begin
        if rising_edge(clk) then
            if e_rst = '1' then p_wc <= (others => '0'); end if;

            -- s products: L_P is complete at ec 3
            if e_ec = 2 then
                sm_b <= lv_s; sm_lp <= (others => '0');
            elsif e_ec >= 3 and e_ec <= 12 then
                if sm_b(0) = '1' then v_s21 := resize(sm_lp, 21) + resize(a_LP, 21); else v_s21 := resize(sm_lp, 21); end if;
                sm_lp <= v_s21(20 downto 1); sm_ll <= v_s21(0) & sm_ll(1);
                sm_b <= '0' & sm_b(9 downto 1);
            end if;

            -- ec 15: lm, the arg step to the sample before, A
            if e_ec = 15 then
                p_lm <= resize(a_LZ, 21) - (sm_lp(18 downto 0) & signed(sm_ll));
                d_A <= a_A - p_A;
                p_A <= a_A;
            end if;
            -- ec 16: D = (2 delta lm, 1.1328 delta A), clamped (zero for the first sample of a row)
            if e_ec = 16 then
                v_dl := resize(p_lm, 22) - resize(q_lm, 22);
                if f_first = '1' then q_xs <= (others => '0');
                elsif v_dl > 32767 then q_xs <= to_signed(65535, 17);
                elsif v_dl < -32767 then q_xs <= to_signed(-65535, 17);
                else q_xs <= v_dl(15 downto 0) & '0'; end if;
                q_lm <= p_lm;
                v_y := resize(signed(d_A), 18) + resize(shift_right(signed(d_A), 3), 18)
                       + resize(shift_right(signed(d_A), 7), 18);
                if f_first = '1' then q_ys <= (others => '0');
                else q_ys <= v_y(16 downto 0); end if;
            end if;

            -- u = gm lm >> 16 (ec 16 .. 11), v = gv lm >> 14 (ec 16 .. 7)
            if e_ec = 15 then
                pm_bu <= lv_gm; pm_u <= (others => '0');
                pm_bv <= lv_gv; pm_v <= (others => '0');
            else
                if e_ec >= 16 or e_ec <= 11 then
                    if pm_bu(0) = '1' then v_su := resize(pm_u, 23) + resize(p_lm, 23); else v_su := resize(pm_u, 23); end if;
                    pm_u <= v_su(22 downto 1); pm_ul <= v_su(0) & pm_ul(3 downto 1);
                    pm_bu <= '0' & pm_bu(19 downto 1);
                end if;
                if e_ec >= 16 or e_ec <= 7 then
                    if pm_bv(0) = '1' then v_sv := resize(pm_v, 23) + resize(p_lm, 23); else v_sv := resize(pm_v, 23); end if;
                    pm_v <= v_sv(22 downto 1); pm_vl <= v_sv(0) & pm_vl(1);
                    pm_bv <= '0' & pm_bv(15 downto 1);
                end if;
            end if;

            -- the row write (ec 12; data straight from the multipliers)
            rw_we <= '0';
            if e_ec = 11 and f_wr = '1' then rw_we <= '1'; end if;
            if rw_we = '1' then p_wc <= p_wc + 1; end if;
        end if;
    end process p_post;
    rw_wd(31 downto 16) <= std_logic_vector(pm_u(11 downto 0)) & pm_ul;
    pm_vx <= unsigned(pm_v(13 downto 0)) & unsigned(pm_vl);
    rw_wd(15 downto 0)  <= std_logic_vector(p_A - pm_vx) when lv_gvn = '1' else std_logic_vector(p_A + pm_vx);

    ---------------------------------------------------------------------------
    -- Display: active-line counter and band banks; per 8-px column, read top and bottom of u, v, lq (one field per
    -- clock), a vertical lerp, then a DDA across the span (u and v differences wrap: eight rings / one turn).
    -- Pixel x is in dd_* while d_cnt = x + 20.
    ---------------------------------------------------------------------------
    p_disp : process(clk)
        variable v_ph  : unsigned(2 downto 0);
        variable v_p   : signed(18 downto 0);
        variable v_c   : unsigned(15 downto 0);
        variable v_s17 : signed(16 downto 0);
    begin
        if rising_edge(clk) then
            -- line counter (generated lines), band bank (band mod 3), band ticks for the engine
            g_avd <= g_avid;
            a_tick <= '0';
            if s_zgo = '1' then
                a_line <= (others => '0'); a_bank <= "00";
            elsif g_avd = '1' and g_avid = '0' then
                a_line <= a_line + 1;
                if a_line(2 downto 0) = 7 then
                    a_tick <= '1';
                    if a_bank = 2 then a_bank <= "00"; else a_bank <= a_bank + 1; end if;
                end if;
            end if;

            g_st1 <= g_start;
            if g_st1 = '1' then
                d_on <= '1'; d_cnt <= (others => '0');
                d_fy <= a_line(2 downto 0); d_bt <= a_bank;
                if a_bank = 2 then d_bb <= "00"; else d_bb <= a_bank + 1; end if;
            elsif d_on = '1' then
                d_cnt <= d_cnt + 1;
                if d_cnt(11 downto 3) = resize(c_nc1, 9) + 3 then d_on <= '0'; end if;
            end if;
            -- read address: the top row's bank on even clocks, the bottom row's on odd (data two clocks later)
            if d_cnt(0) = '0' then rw_ra <= d_bt & d_cnt(10 downto 3); else rw_ra <= d_bb & d_cnt(10 downto 3); end if;

            -- read: phases 2..7 hold column c on the RAM outputs: T_u B_u T_v B_v T_lq B_lq
            v_ph := d_cnt(2 downto 0);
            case v_ph(2 downto 1) is
                when "01"   => rd16 <= unsigned(rw_q(31 downto 16));
                when "10"   => rd16 <= unsigned(rw_q(15 downto 0));
                when others => rd16 <= "0" & unsigned(lr_q(6 downto 0)) & x"00";
            end case;
            -- T at phases 3, 5, 7; B - T at 4, 6, 0
            if v_ph(0) = '1' then t16 <= rd16; end if;
            if v_ph = "100" or v_ph = "110" or v_ph = "000" then
                i1_d <= signed(rd16 - t16); i1_t <= t16;
            end if;
            -- the column's vertical steps of u (B - T, on i1_d at phase 5) and v (at 7), for the keyline slopes
            if v_ph = "101" then cj_du <= i1_d; end if;
            if v_ph = "111" then cj_dv <= i1_d; end if;
            -- (B - T) fy at 5, 7, 1 (shift-add); T + that / 8 at 6, 0, 2
            v_p := (others => '0');
            if d_fy(2) = '1' then v_p := shift_left(resize(i1_d, 19), 2); end if;
            if d_fy(1) = '1' then v_p := v_p + shift_left(resize(i1_d, 19), 1); end if;
            if d_fy(0) = '1' then v_p := v_p + resize(i1_d, 19); end if;
            i2_p <= v_p; i2_t <= i1_t;
            v_c := i2_t + unsigned(resize(shift_right(i2_p, 3), 16));
            case v_ph is
                when "110"  => cj_u <= v_c;
                when "000"  => cj_v <= v_c;
                when "010"  => cj_lq <= v_c(14 downto 5);
                when others => null;
            end case;

            -- span load at phase 3 (the previous column and the step to this one), then a DDA
            if v_ph = "011" then
                dd_au <= cp_u & "000"; dd_su <= cj_u - cp_u;
                dd_av <= cp_v & "000"; dd_sv <= cj_v - cp_v;
                dd_lq <= cp_lq & "000"; dd_sl <= signed(resize(cj_lq, 11)) - signed(resize(cp_lq, 11));
                cp_u <= cj_u; cp_v <= cj_v; cp_lq <= cj_lq;
                v_s17 := resize(cp_du, 17) + resize(cj_du, 17);
                if c_ilace = '1' then dd_du <= resize(v_s17(16 downto 2), 16); else dd_du <= v_s17(16 downto 1); end if;
                v_s17 := resize(cp_dv, 17) + resize(cj_dv, 17);
                if c_ilace = '1' then dd_dv <= resize(v_s17(16 downto 2), 16); else dd_dv <= v_s17(16 downto 1); end if;
                cp_du <= cj_du; cp_dv <= cj_dv;
            else
                dd_au <= dd_au + unsigned(resize(signed(dd_su), 19));
                dd_av <= dd_av + unsigned(resize(signed(dd_sv), 19));
                dd_lq <= unsigned(signed(dd_lq) + resize(dd_sl, 13));
            end if;
        end if;
    end process p_disp;

    ---------------------------------------------------------------------------
    -- Colour path (C1 at x + 21 .. co at x + 32): sector and ring parity (the camera adds two sectors and one ring
    -- per level); keyline coverage from the log of the distance to the nearest edge over that family's own slope
    -- at the pixel (|grad u|, |grad v| ~ max + min / 2 of the span step and the band step, so the widths hold when
    -- s /= 1 breaks conformality): ld = 8 log2(e) + 160 (155 for sectors) - 8 log2|grad| - 104,
    -- d = 2^(ld/8) (1/16 px), coverage = clamp(d + 16 - KW); Nyquist fade from the sample slope lq;
    -- a = min(coverage, 16 - 2 fade) (+ 7/8 fade in Ink: the pupils go grey); out = base + tile x a / 16.
    ---------------------------------------------------------------------------
    p_col : process(clk)
        variable v_v   : unsigned(15 downto 0);
        variable v_12  : unsigned(19 downto 0);
        variable v_u   : unsigned(13 downto 0);
        variable v_l9  : signed(8 downto 0);
        variable v_s   : unsigned(4 downto 0);
        variable v_ld  : unsigned(7 downto 0);
        variable v_i   : signed(8 downto 0);
        variable v_k   : signed(6 downto 0);
        variable v_ad  : unsigned(9 downto 0);
        variable v_m   : unsigned(4 downto 0);
        variable v_a   : unsigned(4 downto 0);
        variable v_f   : unsigned(3 downto 0);
        variable v_py  : signed(15 downto 0);
        variable v_c   : signed(12 downto 0);
        variable v_a4  : unsigned(2 downto 0);
        variable v_ty  : signed(15 downto 0);
        variable v_tu, v_tv : signed(12 downto 0);
        variable v_o1, v_o2 : unsigned(16 downto 0);
    begin
        if rising_edge(clk) then
            -- C1
            v_v := dd_av(18 downto 3);
            v_12 := shift_left(resize(v_v, 20), 3) + shift_left(resize(v_v, 20), 2);
            c1_sec <= v_12(19 downto 16); c1_fv <= v_12(15 downto 3);
            v_u := dd_au(16 downto 3);
            c1_par <= v_u(13); c1_fu3 <= v_u(12 downto 10);
            if v_u(12) = '1' then c1_eu <= not v_u(11 downto 0); else c1_eu <= v_u(11 downto 0); end if;
            c1_lq <= dd_lq(12 downto 6);
            -- keyline slopes: |span step| and |band step| of u and v (one's-complement magnitudes)
            if dd_su(15) = '1' then c1_ahu <= not dd_su; else c1_ahu <= dd_su; end if;
            if dd_du(15) = '1' then c1_avu <= unsigned(not dd_du); else c1_avu <= unsigned(dd_du); end if;
            if dd_sv(15) = '1' then c1_ahv <= not dd_sv; else c1_ahv <= dd_sv; end if;
            if dd_dv(15) = '1' then c1_avv <= unsigned(not dd_dv); else c1_avv <= unsigned(dd_dv); end if;
            c1_lev <= s_lev;
            -- C2
            v_s := resize(c1_sec, 5) + resize(c1_lev & '0', 5);
            if v_s >= 12 then v_s := v_s - 12; end if;
            cr_ad(2) <= v_s(3 downto 0) & (c1_par xor c1_lev(0)) & c1_fu3 & c1_lev;
            if c1_fv(12) = '1' then c2_ev <= not c1_fv(11 downto 0); else c2_ev <= c1_fv(11 downto 0); end if;
            c2_nu <= f_msb12(c1_eu); c2_eu <= c1_eu;
            v_l9 := signed(resize(lv_f0, 9)) - signed(resize(c1_lq, 9));
            if v_l9 < 0 then cr_fd(2) <= (others => '0');
            elsif v_l9 > 8 then cr_fd(2) <= to_unsigned(8, 4);
            else cr_fd(2) <= unsigned(v_l9(3 downto 0)); end if;
            -- |grad| ~ max + min / 2 (both sums in parallel, then the pick)
            v_o1 := resize(c1_ahu, 17) + resize(c1_avu(15 downto 1), 17);
            v_o2 := resize(c1_avu, 17) + resize(c1_ahu(15 downto 1), 17);
            if c1_ahu > c1_avu then c2_ou <= v_o1; else c2_ou <= v_o2; end if;
            v_o1 := resize(c1_ahv, 17) + resize(c1_avv(15 downto 1), 17);
            v_o2 := resize(c1_avv, 17) + resize(c1_ahv(15 downto 1), 17);
            if c1_ahv > c1_avv then c2_ov <= v_o1; else c2_ov <= v_o2; end if;
            -- C3: ring-edge log, sector-edge exponent
            c3_leu <= c2_nu & f_mant3(c2_eu, c2_nu);
            c3_nv <= f_msb12(c2_ev); c3_ev <= c2_ev;
            c3_l8u <= f_log8_17(c2_ou); c3_l8v <= f_log8_17(c2_ov);
            cr_ad(3) <= cr_ad(2); cr_fd(3) <= cr_fd(2);
            -- C4: sector-edge log, ring ld (Phase: no ring lines)
            c4_lev <= c3_nv & f_mant3(c3_ev, c3_nv);
            if s_phase = '1' then c4_ldu <= (others => '1');
            else c4_ldu <= resize(c3_leu, 8) + to_unsigned(160, 8) - c3_l8u; end if;
            c4_l8v <= c3_l8v;
            cr_ad(4) <= cr_ad(3); cr_fd(4) <= cr_fd(3);
            -- C5: the nearer edge
            v_ld := resize(c4_lev, 8) + to_unsigned(155, 8) - c4_l8v;
            if v_ld < c4_ldu then c5_ldm <= v_ld; else c5_ldm <= c4_ldu; end if;
            cr_ad(5) <= cr_ad(4); cr_fd(5) <= cr_fd(4);
            -- C6: its distance in 1/16 px
            v_i := signed(resize(c5_ldm, 9)) - to_signed(104, 9);
            if v_i < 0 then c6_d <= (others => '0');
            elsif v_i > 47 then c6_d <= (others => '1');
            else c6_d <= unsigned(C_DT(to_integer(unsigned(v_i(5 downto 0))))); end if;
            cr_ad(6) <= cr_ad(5); cr_fd(6) <= cr_fd(5);
            -- C7: coverage; the palette address
            v_k := signed(resize(c6_d, 7)) + to_signed(16, 7) - signed(resize(c_kw, 7));
            if v_k < 0 then c7_k1 <= (others => '0');
            elsif v_k > 16 then c7_k1 <= to_unsigned(16, 5);
            else c7_k1 <= unsigned(v_k(4 downto 0)); end if;
            v_ad := cr_ad(6);
            if s_ink = '1' then
                pal_a <= s_enam & "11" & v_ad(1 downto 0) & s_shade & v_ad(4 downto 2);
            else
                if s_phase = '1' then v_ad(5) := '0'; end if;
                if s_shade = '0' then v_ad(4 downto 2) := "111"; end if;
                pal_a <= s_enam & v_ad(9 downto 2);
            end if;
            cr_fd(7) <= cr_fd(6);
            -- C8: a = min(coverage, 16 - 2 fade) (+ 7/8 fade in Ink)
            v_f := cr_fd(7);
            v_m := to_unsigned(16, 5) - (v_f & '0');
            if c7_k1 < v_m then v_a := c7_k1; else v_a := v_m; end if;
            if s_ink = '1' then
                if v_f >= 5 then v_a := v_a + resize(v_f, 5) - 1; else v_a := v_a + resize(v_f, 5); end if;
            end if;
            c8_a <= v_a;
            -- C9: the tile colour into fabric
            pal_f <= pal_q; c9_a <= c8_a;
            -- C10: tile x a: luma a/16 (two partial sums), chroma a/16 in quarters
            if c9_a(4) = '1' then
                d1_py0 <= shift_left(resize(signed(pal_f(30 downto 20)), 16), 4); d1_py1 <= (others => '0');
            else
                v_py := (others => '0');
                if c9_a(3) = '1' then v_py := shift_left(resize(signed(pal_f(30 downto 20)), 16), 3); end if;
                if c9_a(2) = '1' then v_py := v_py + shift_left(resize(signed(pal_f(30 downto 20)), 16), 2); end if;
                d1_py0 <= v_py;
                v_c := (others => '0');
                if c9_a(1) = '1' then v_c := shift_left(resize(signed(pal_f(30 downto 20)), 13), 1); end if;
                if c9_a(0) = '1' then v_c := v_c + resize(signed(pal_f(30 downto 20)), 13); end if;
                d1_py1 <= v_c;
            end if;
            v_a4 := c9_a(4 downto 2);
            if v_a4(2) = '1' then
                d1_pu <= shift_left(resize(signed(pal_f(19 downto 10)), 13), 2);
                d1_pv <= shift_left(resize(signed(pal_f(9 downto 0)), 13), 2);
            else
                v_c := (others => '0');
                if v_a4(1) = '1' then v_c := shift_left(resize(signed(pal_f(19 downto 10)), 13), 1); end if;
                if v_a4(0) = '1' then v_c := v_c + resize(signed(pal_f(19 downto 10)), 13); end if;
                d1_pu <= v_c;
                v_c := (others => '0');
                if v_a4(1) = '1' then v_c := shift_left(resize(signed(pal_f(9 downto 0)), 13), 1); end if;
                if v_a4(0) = '1' then v_c := v_c + resize(signed(pal_f(9 downto 0)), 13); end if;
                d1_pv <= v_c;
            end if;
            -- C11
            d2_py <= d1_py0 + resize(d1_py1, 16); d2_pu <= d1_pu; d2_pv <= d1_pv;
            -- C12: base + tile x a (10-bit wrap: slices, not resize); ground outside the generated avid
            v_ty := shift_right(d2_py, 4);
            v_tu := shift_right(d2_pu, 2);
            v_tv := shift_right(d2_pv, 2);
            if s_gav_sr(31) = '1' then
                co_y <= k_y0 + unsigned(v_ty(9 downto 0));
                co_u <= k_u0 + unsigned(v_tu(9 downto 0));
                co_v <= k_v0 + unsigned(v_tv(9 downto 0));
            else
                co_y <= to_unsigned(64, 10); co_u <= to_unsigned(512, 10); co_v <= to_unsigned(512, 10);
            end if;
        end if;
    end process p_col;

    ---------------------------------------------------------------------------
    -- Camera (kikuchi's filter): luma (or the Osc's drifting rings) summed per 8-px cell, x gain (serial, 7
    -- clocks), a vertical one-pole per cell in block RAM, a horizontal slew; four levels.
    ---------------------------------------------------------------------------
    p_src : process(clk)
        variable v_d : signed(13 downto 0);
        variable v_e : signed(16 downto 0);
        variable v_l : unsigned(7 downto 0);
        variable v_t : unsigned(13 downto 0);
        variable v_tri : unsigned(7 downto 0);
        variable v_ox : signed(13 downto 0);
        variable v_oy : signed(12 downto 0);
        variable v_g  : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            -- Osc: rings round (0.3, -0.1) screen heights from the centre, 256 virtual px apart, rolling out
            if data_in.avid = '1' then
                s_ox <= s_ox + signed(resize(s_xsr, 14));
            elsif s_avq = '1' then
                s_ox <= c_ox0;
                s_oy <= s_oy + signed(resize(s_ysr & '0', 21));
            end if;
            if s_zone = '1' then s_oy <= to_signed(-221184, 21); end if;
            v_ox := s_ox;
            if v_ox(13) = '1' then o1_ax <= unsigned(not v_ox(12 downto 0)); else o1_ax <= unsigned(v_ox(12 downto 0)); end if;
            v_oy := s_oy(20 downto 8);
            if v_oy(12) = '1' then o1_ay <= resize(unsigned(not v_oy(11 downto 0)), 13);
            else o1_ay <= resize(unsigned(v_oy(11 downto 0)), 13); end if;
            if o1_ax > o1_ay then o2_mx <= o1_ax; o2_mn <= o1_ay; else o2_mx <= o1_ay; o2_mn <= o1_ax; end if;
            o3_d <= resize(o2_mx, 14) + resize(o2_mn(12 downto 1), 14);
            v_t := o3_d - shift_left(resize(fe_T(7 downto 0), 14), 1);
            if v_t(8) = '1' then v_tri := not v_t(7 downto 0); else v_tri := v_t(7 downto 0); end if;
            s_osc_l <= to_unsigned(48, 8) + shift_right(v_tri, 1) + shift_right(v_tri, 3);

            -- 1: sample
            if s_osc = '1' then
                s_lin <= s_osc_l;
            else
                v_l := unsigned(data_in.y(9 downto 2));
                if v_l > 16 then s_lin <= v_l - 16; else s_lin <= (others => '0'); end if;
            end if;
            s_lav   <= data_in.avid;
            s_lc    <= s_wcol(2 downto 0);
            s_lcell <= s_wcol(10 downto 3);
            if data_in.avid = '1' then
                s_wcol <= s_wcol + 1;
                cs_ra  <= s_wcol(10 downto 3) + 1;
            else
                s_wcol <= (others => '0');
                cs_ra  <= (others => '0');
            end if;
            -- 2: sum eight; at the eighth, take the cell's state (read a cell ahead) for the update
            s_f1 <= '0';
            if s_lav = '0' then
                s_cur <= unsigned(cs_q(11 downto 0));
            else
                if s_lc = 0 then s_acc <= resize(s_lin, 11); else s_acc <= s_acc + s_lin; end if;
                if s_lc = 7 then
                    s_sum8  <= s_acc + s_lin;
                    s_old   <= s_cur;
                    s_cur   <= unsigned(cs_q(11 downto 0));
                    s_fcell <= s_lcell;
                    s_f1    <= '1';
                end if;
            end if;
            -- 3: gain, serial (sum8 x gq / 64 in 7 clocks); 4: state += (scaled - state) / 4
            sg_done <= '0';
            if s_f1 = '1' then
                sg_acc <= (others => '0'); sg_a <= s_sum8; sg_m <= s_gq; sg_c <= (others => '0'); sg_run <= '1';
            elsif sg_run = '1' then
                if sg_m(0) = '1' then v_g := resize(sg_acc, 12) + resize(sg_a, 12); else v_g := resize(sg_acc, 12); end if;
                sg_acc <= v_g(11 downto 1); sg_lb <= v_g(0);
                sg_m <= '0' & sg_m(6 downto 1);
                sg_c <= sg_c + 1;
                if sg_c = 6 then sg_run <= '0'; sg_done <= '1'; end if;
            end if;
            if s_f1 = '1' then s_old2 <= s_old; s_c2 <= s_fcell; end if;
            s_f3 <= '0';
            if sg_done = '1' then
                v_d := signed(resize(sg_acc & sg_lb, 14)) - signed(resize(s_old2, 14));
                v_d := signed(resize(s_old2, 14)) + shift_right(v_d, 2);
                s_new   <= unsigned(v_d(11 downto 0));
                s_wcell <= s_c2;
                s_f3    <= '1';
            end if;
            -- 5: write
            cs_we <= s_f3;
            cs_wa <= s_wcell;
            cs_wd <= "0000" & std_logic_vector(s_new);

            -- pixel side: each cell's state as it is updated (this line's; it lands ~5 px ahead of the output pixel,
            -- which the slew takes back), a slew across (jammed to the line's first cell), four levels
            if s_f3 = '1' then s_lv <= s_new; end if;
            v_e  := signed(resize(s_lv & "0000", 17)) - signed(resize(s_h1, 17));
            v_e  := signed(resize(s_h1, 17)) + shift_right(v_e, 3);
            if s_f3 = '1' and s_wcell = 0 then s_h1 <= s_new & "0000";
            else s_h1 <= unsigned(v_e(15 downto 0)); end if;
            if s_h1(15) = '1' then s_lev <= "11"; else s_lev <= s_h1(14 downto 13); end if;
        end if;
    end process p_src;

    ---------------------------------------------------------------------------
    -- Output conditioning: [1 2 1]/4 on Y, U and V, luma 13/16 toward black, blanking gate.
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_y  : unsigned(11 downto 0);
        variable v_dl : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            q1_y <= co_y; q2_y <= q1_y;
            q1_u <= co_u; q2_u <= q1_u;
            q1_v <= co_v; q2_v <= q1_v;
            v_y := resize(co_y, 12) + shift_left(resize(q1_y, 12), 1) + resize(q2_y, 12) + 2;
            f_y <= v_y(11 downto 2);
            v_y := resize(co_u, 12) + shift_left(resize(q1_u, 12), 1) + resize(q2_u, 12) + 2;
            f_u <= v_y(11 downto 2);
            v_y := resize(co_v, 12) + shift_left(resize(q1_v, 12), 1) + resize(q2_v, 12) + 2;
            f_v <= v_y(11 downto 2);
            if sr_q(0) = '1' then
                if f_y > 64 then v_dl := f_y - 64; else v_dl := (others => '0'); end if;
                o_y <= f_y - shift_right(v_dl, 3) - shift_right(v_dl, 4);
                o_u <= f_u; o_v <= f_v;
            else
                o_y <= to_unsigned(64, 10); o_u <= to_unsigned(512, 10); o_v <= to_unsigned(512, 10);
            end if;
        end if;
    end process p_out;

    data_out.y       <= std_logic_vector(o_y);
    data_out.u       <= std_logic_vector(o_u);
    data_out.v       <= std_logic_vector(o_v);
    data_out.hsync_n <= r_so(C_SO - C_LAT)(3);
    data_out.vsync_n <= r_so(C_SO - C_LAT)(2);
    data_out.field_n <= r_so(C_SO - C_LAT)(1);
    data_out.avid    <= r_sync(0);

end architecture argand;
