-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Gyroid v0.1.0 -- Tenbit.  Crystal lattices cut on four planes and stacked like sheets of cut paper.
--
-- A Fourier synthesiser for triply periodic surfaces: every surface is a short sum of sines of straight ramps,
--     F(P) = sum_i amp_i * wave(h_i . P + phase_i),      P = scale * R (x, y, depth)      (3 .. 6 terms)
-- evaluated on four parallel planes (depths 0, 1/6, 1/3, 1/2 of a cell).  Each plane is cut twice: network A is
-- F > t, network B is F < t' (they interlock and never touch).  The four cuts are resolved front to back: the
-- nearest layer that covers the pixel wins it, ONE blend with the next covering layer behind it, a contact shadow
-- from the layers in front, contour bands inside the solid, and a slope light.
--
--   K1  Mode     the surface: Gyroid / Primitive / Diamond / I-WP / Pinwheel / Hex / Checker / Quasi
--   K2  Scale    the cell, 48 .. 540 virtual px, exponential
--   K3  Axis     the view direction: [001] -> [011] -> [111] -> [112]
--   K4  Turn     the lattice turned in the plane of the screen, a full turn
--   K5  Light    flat cut paper .. every sheet shaded from its slope
--   K6  Camera   how far the picture raises the fill (x 1 / 1.5 / 2 / 2.5 from the top sheet down)
--   S7  Network  Double / Single       S8  Bands  On / Off       S9  Wave  Sine / Facet
--   S10 Palette  Ember and Ice / Rose and Moss        S11 Source  Video / Osc
--   P12 FILL     the solid fraction, 10 % .. 94 %, through each surface's quantile table
--
-- Engine (see SUMMARY.md):
--   per field   the field engine (a 32-bit accumulator machine, gyroid.py) computes the view frame, scale, turn,
--               drift and thresholds and, for every term, the per-pixel / per-line / layer increments and the line-0
--               seed (dot products with the term's h) into the free bank of the register file; at the zone start
--               the banks swap, the scalars are copied and the 6 wave tables are refilled.
--   per line    6 phase accumulators are loaded from the register file (seed, two increments) and the seeds
--               advance by their per-line steps.
--   per pixel   the 6 tables are read at theta_i + j delta_i, j = pixel mod 4: one sample of layer j a pixel, each
--               layer sampled every 4 px (staggered), linearly interpolated; slopes from the 4-px difference and
--               a line store of the sample stream; |grad| by max + 3/8 min; coverage = 1/2 + d / |grad|.
--
-- Chassis after kinetic/quasi: generated avid (parity-locked), one latency in every mode (C_LAT), virtual
-- 1080-line coordinates from the timing ID, output conditioning (chroma [1 2 2 2 2 2 2 2 1]/16 with the per-line
-- resync, luma [1 2 1]/4, luma 13/16), blanking gate.  Colours in the hardware convention (u = Cr, v = Cb).

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.gyroid_pkg.all;
use work.all;

architecture gyroid of program_top is
    -- IO-align pad: 2 register stages after the program's own output so the
    -- data_in -> data_out latency (42 + 2 = 44 clocks) is a multiple of 4,
    -- as the SDK requires; must match processing_delay_clks in the TOML.
    constant C_PROCESSING_DELAY_CLKS : natural := 44;
    signal s_io_align_in : t_video_stream_yuv444_30b;
    type t_io_align_pad is array (0 to 1) of t_video_stream_yuv444_30b;
    signal s_io_align_pad : t_io_align_pad;
    constant C_LAT : integer := 42;     -- = processing_delay_clks
    constant C_GMIN : integer := 6;     -- |grad| floor
    constant C_SIM_SNAP : boolean := false;   -- sim-only copies set this: knob glides jump straight to the knob

    -- TOML defaults: the glides start there
    constant C_DEF_K2  : integer := 815;
    constant C_DEF_K3  : integer := 630;
    constant C_DEF_K4  : integer := 57;
    constant C_DEF_K5  : integer := 200;
    constant C_DEF_K6  : integer := 1023;
    constant C_DEF_P12 : integer := 512;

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
    function f_vstep_x(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0 | 4 | 8 | 12 => return to_unsigned(4, 3);
            when 5 | 6 | 14     => return to_unsigned(3, 3);
            when others         => return to_unsigned(2, 3);
        end case;
    end function;
    -- twice the centre line's number (540 virtual lines down), by timing ID
    function f_ncl2(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(243, 11);
            when 4          => return to_unsigned(480, 11);
            when 8          => return to_unsigned(288, 11);
            when 12         => return to_unsigned(576, 11);
            when 5 | 6 | 14 => return to_unsigned(720, 11);
            when 1 | 2 | 10 => return to_unsigned(540, 11);
            when others     => return to_unsigned(1080, 11);
        end case;
    end function;
    -- Osc row step = (y step x 121) / 256, by timing ID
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
    function f_tri7(v : unsigned(7 downto 0)) return unsigned is
    begin
        if v(7) = '1' then return not v(6 downto 0); else return v(6 downto 0); end if;
    end function;


    -- line engine read addresses, steps 0 .. 17: term t = step / 3 reads seed, inc1, inc2 (low 6 bits of the bank)
    type t_la is array (0 to 31) of unsigned(5 downto 0);
    function f_la return t_la is
        variable v : t_la := (others => (others => '0'));
    begin
        for i in 0 to 17 loop
            case i mod 3 is
                when 0      => v(i) := to_unsigned(4 * (i / 3) + 3, 6);
                when 1      => v(i) := to_unsigned(4 * (i / 3), 6);
                when others => v(i) := to_unsigned(4 * (i / 3) + 1, 6);
            end case;
        end loop;
        return v;
    end function;
    constant C_LADDR : t_la := f_la;

    -- contact shadow: 16 levels of (e + 1024) / 64 -> darkening k / 8 (k = 0 .. 5, a smoothstep)
    type t_sk is array (0 to 15) of unsigned(2 downto 0);
    constant C_SK : t_sk := ("000", "000", "000", "000", "000", "000", "000", "001",
                             "001", "010", "010", "011", "011", "100", "101", "101");

    attribute no_rw_check : boolean;

    -- [A] timing / zone / width
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_ys   : unsigned(11 downto 0) := to_unsigned(256, 12);
    signal s_ncl2 : unsigned(10 downto 0) := to_unsigned(1080, 11);
    signal s_xsr  : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_zc   : unsigned(12 downto 0) := (others => '0');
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
    signal s_gav_sr   : t_bit_shift := (others => '0');   -- s_gav_sr(k) = g_avid delayed k + 1
    signal s_field_q  : std_logic := '1';
    signal s_st       : std_logic_vector(0 to 7) := (others => '0');   -- s_st(k) = g_start delayed k + 1

    -- [B] mode, switches (the knob glides run in the field engine)
    signal s_md : unsigned(2 downto 0) := (others => '0');
    signal s_mfirst : std_logic := '1';
    signal s_sw : std_logic_vector(4 downto 0) := (others => '0');    -- S7 .. S11, latched per field
    signal s_src : std_logic := '0';

    -- [C] field engine
    type t_rf is array (0 to 255) of signed(31 downto 0);
    function f_rfinit return t_rf is
        variable v : t_rf := (others => (others => '0'));
    begin
        for i in 0 to 255 loop v(i) := signed(C_GY_RF(i)); end loop;
        return v;
    end function;
    signal rf : t_rf := f_rfinit;
    attribute no_rw_check of rf : signal is true;
    signal rf_ra, rf_wa : unsigned(7 downto 0) := (others => '0');
    signal rf_q, rf_d, rf_wd : signed(31 downto 0) := (others => '0');
    signal rf_we : std_logic := '0';
    signal r_rom_a : unsigned(9 downto 0) := (others => '0');
    signal r_rom_q : std_logic_vector(15 downto 0) := (others => '0');
    signal u_pc   : unsigned(9 downto 0) := (others => '0');
    signal u_rom_q : std_logic_vector(15 downto 0) := (others => '0');
    signal u_ir   : std_logic_vector(15 downto 0) := (others => '0');
    signal u_st   : integer range 0 to 10 := 0;
    signal u_sum  : signed(32 downto 0) := (others => '0');
    signal u_bq   : signed(31 downto 0) := (others => '0');
    signal u_fadd : std_logic := '0';
    signal u_run, u_done : std_logic := '0';
    signal u_acc, u_ctl, u_prh : signed(31 downto 0) := (others => '0');
    signal u_prl, u_mb : unsigned(17 downto 0) := (others => '0');
    signal u_cnt  : unsigned(5 downto 0) := (others => '0');
    signal u_p    : unsigned(7 downto 0) := (others => '0');
    signal u_rfa, u_rfwa : unsigned(7 downto 0) := (others => '0');
    signal u_rfwe : std_logic := '0';
    signal u_roma : unsigned(9 downto 0) := (others => '0');
    signal u_en   : std_logic := '1';
    signal u_go   : std_logic := '0';
    signal c_mdc  : unsigned(2 downto 0) := (others => '0');      -- the mode the engine computed for
    signal l_bank : std_logic := '0';                             -- the line engine's bank (the engine writes the other)

    -- [C] zone work: scalar copy + table fill
    signal c_own : std_logic := '0';
    signal c_ra  : unsigned(7 downto 0) := (others => '0');
    signal c_cn  : unsigned(4 downto 0) := (others => '1');
    signal c_fgo : std_logic := '0';
    signal tf_run, tf_own : std_logic := '0';
    signal tf_c  : unsigned(12 downto 0) := (others => '0');      -- entry (11 .. 3), phase (2 .. 0)
    signal tf_bn, tf_b : unsigned(7 downto 0) := (others => '0');
    signal tf_b3 : unsigned(9 downto 0) := (others => '0');
    signal tf_pa : unsigned(13 downto 0) := (others => '0');
    signal tf_g  : unsigned(7 downto 0) := (others => '0');
    signal tf_wd : unsigned(7 downto 0) := (others => '0');
    signal tf_we, tf_wcl : std_logic := '0';
    signal tf_wa : unsigned(8 downto 0) := (others => '0');
    signal tf_roma : unsigned(9 downto 0) := (others => '0');

    -- [C] per-field scalars (copied at the zone start)
    signal c_m    : signed(12 downto 0) := (others => '0');       -- mid threshold (+ sum bias), units
    signal c_h0   : signed(15 downto 0) := to_signed(1000, 16);   -- 4 x half gap
    signal c_kcm  : unsigned(5 downto 0) := (others => '0');      -- camera gain m << e
    signal c_kce  : unsigned(3 downto 0) := (others => '0');
    signal c_lae  : unsigned(2 downto 0) := (others => '0');      -- light: the slope's shift
    signal c_l0   : unsigned(4 downto 0) := (others => '0');
    signal c_lmax : unsigned(4 downto 0) := (others => '0');
    signal c_bf   : unsigned(4 downto 0) := to_unsigned(16, 5);   -- band fade 0 .. 16
    signal c_shg  : unsigned(1 downto 0) := (others => '0');
    signal c_gf   : unsigned(6 downto 0) := (others => '0');      -- wave-table gain (0 .. 64)
    signal c_dbl, c_bon, c_tri, c_pal : std_logic := '1';
    signal c_cls  : std_logic_vector(5 downto 0) := (others => '0');

    -- [C] line engine and the 6 phase accumulators
    signal e_lc   : unsigned(6 downto 0) := (others => '1');
    signal e_zk, e_trig, e_run, e_first, l_first : std_logic := '0';
    signal e_own  : std_logic := '0';
    signal e_ra, e_wa : unsigned(7 downto 0) := (others => '0');
    signal e_wd, e_t : signed(23 downto 0) := (others => '0');
    signal e_we : std_logic := '0';
    signal e_ld1, e_ld2, e_clr, e_stp : std_logic_vector(0 to 5) := (others => '0');
    type t_u16x6 is array (0 to 5) of unsigned(15 downto 0);
    signal a_acc, a_op1, a_op2 : t_u16x6 := (others => (others => '0'));
    signal a_c4 : unsigned(1 downto 0) := (others => '0');

    -- [D] wave tables and the sample path
    type t_u8x6 is array (0 to 5) of unsigned(7 downto 0);
    signal t_q : t_u8x6 := (others => (others => '0'));
    signal s2_sg : std_logic_vector(0 to 5) := (others => '0');
    type t_s9x6 is array (0 to 5) of signed(8 downto 0);
    signal s3_v : t_s9x6 := (others => (others => '0'));
    type t_s10x3 is array (0 to 2) of signed(9 downto 0);
    signal s4_p : t_s10x3 := (others => (others => '0'));
    signal s5_a : signed(11 downto 0) := (others => '0');
    signal s5_b : signed(13 downto 0) := (others => '0');
    signal s4_m : signed(13 downto 0) := (others => '0');        -- mid - camera shift
    signal k_cs : signed(11 downto 0) := (others => '0');        -- camera shift of the mid (bipolar)
    signal c_kmid : unsigned(15 downto 0) := (others => '0');    -- the picture's mean cf (latched per line)
    signal k_acc  : signed(37 downto 0) := (others => '0');      -- one-pole mean of cf, 2^21 px
    signal s_kd   : signed(16 downto 0) := (others => '0');
    signal s6_s : signed(11 downto 0) := (others => '0');
    signal s6_on, a7 : std_logic := '0';
    type t_s12a is array (1 to 5) of signed(11 downto 0);
    signal s_dl : t_s12a := (others => (others => '0'));          -- s6_s delayed (s_dl(k) = k samples back)
    signal s7_d : signed(12 downto 0) := (others => '0');
    signal s7_gy : signed(7 downto 0) := (others => '0');
    signal s8_ad : unsigned(12 downto 0) := (others => '0');
    signal s8_ay : unsigned(12 downto 0) := (others => '0');
    signal s9_mx, s9_mn : unsigned(12 downto 0) := (others => '0');
    signal s10_g : unsigned(13 downto 0) := (others => '0');
    signal s11_g : unsigned(12 downto 0) := (others => '0');
    signal c5, c6 : unsigned(10 downto 0) := (others => '0');     -- render columns at stages 5, 6
    signal s_c4 : unsigned(1 downto 0) := (others => '0');       -- render column mod 4 at stage 7

    -- line store of the sample stream (low 8 bits of s >> shg), one entry per render pixel
    type t_ls is array (0 to 2047) of unsigned(7 downto 0);
    signal ls_ram : t_ls := (others => (others => '0'));
    attribute no_rw_check of ls_ram : signal is true;
    signal ls_q : unsigned(7 downto 0) := (others => '0');
    signal ls_wd : unsigned(7 downto 0) := (others => '0');
    signal ls_wa : unsigned(10 downto 0) := (others => '0');
    signal ls_we : std_logic := '0';

    -- light at the sample (stages 8 .. 11)
    signal q8_d : signed(13 downto 0) := (others => '0');
    signal q9_d, q10_d : signed(7 downto 0) := (others => '0');
    signal q11_lc : signed(4 downto 0) := (others => '0');       -- the light, clamped (v0.1.1)
    signal c_lmp, c_lmn : signed(9 downto 0) := (others => '0');

    -- [D] the four layers
    type t_s13x4 is array (0 to 3) of signed(12 downto 0);
    type t_s14x4 is array (0 to 3) of signed(13 downto 0);
    type t_u13x4 is array (0 to 3) of unsigned(12 downto 0);
    type t_s15x4 is array (0 to 3) of signed(14 downto 0);
    type t_u4x4 is array (0 to 3) of unsigned(3 downto 0);
    type t_u5x4 is array (0 to 3) of unsigned(4 downto 0);
    signal l_fi : t_s14x4 := (others => (others => '0'));        -- interpolated sample, Q2 (stage 8)
    signal l_d  : t_s13x4 := (others => (others => '0'));        -- 4-px difference = 4 x slope (Q2 / px)
    signal l_g  : t_u13x4 := (others => (others => '0'));        -- |grad| (one sample behind)
    signal l_hg : t_s14x4 := (others => (others => '0'));        -- h - |grad| / 2
    signal l_lt : t_u5x4 := (others => (others => '0'));         -- light, signed -15 .. 15 (two's complement bits)
    signal l9_e : t_s15x4 := (others => (others => '0'));        -- coverage numerator |F| - h + |grad| / 2
    signal l9_n : std_logic_vector(0 to 3) := (others => '0');
    signal k_off : unsigned(17 downto 0) := (others => '0');
    signal k_h1  : signed(14 downto 0) := (others => '0');

    -- camera / Osc (source side)
    signal s_ox  : unsigned(15 downto 0) := (others => '0');
    signal s_oy  : unsigned(15 downto 0) := (others => '0');
    signal s_ot  : unsigned(7 downto 0) := (others => '0');
    signal s_oxs : unsigned(8 downto 0) := to_unsigned(102, 9);
    signal s_oys : unsigned(9 downto 0) := to_unsigned(121, 10);
    signal s_osum : unsigned(7 downto 0) := (others => '0');
    signal s_lin : unsigned(7 downto 0) := (others => '0');
    signal s_lav : std_logic := '0';
    signal s_lc  : unsigned(2 downto 0) := (others => '0');
    signal s_lcell, s_fcell, s_wcell : unsigned(7 downto 0) := (others => '0');
    signal s_wcol : unsigned(10 downto 0) := (others => '0');
    signal s_acc, s_sum8 : unsigned(10 downto 0) := (others => '0');
    signal s_old, s_cur, s_new : unsigned(11 downto 0) := (others => '0');
    signal s_f1, s_f2 : std_logic := '0';
    type t_cs is array (0 to 255) of unsigned(15 downto 0);
    signal cs_ram : t_cs := (others => (others => '0'));
    attribute no_rw_check of cs_ram : signal is true;
    signal cs_ra, cs_wa : unsigned(7 downto 0) := (others => '0');
    signal cs_q, cs_wd : unsigned(15 downto 0) := (others => '0');
    signal cs_we : std_logic := '0';
    signal s_lv  : unsigned(11 downto 0) := (others => '0');
    signal s_h1  : unsigned(15 downto 0) := (others => '0');
    signal k_p   : unsigned(15 downto 0) := (others => '0');
    signal k_cf  : unsigned(15 downto 0) := (others => '0');

    -- [D] resolve
    signal r10_k, r10_k2 : unsigned(2 downto 0) := (others => '0');
    signal r10_e  : unsigned(13 downto 0) := (others => '0');
    signal r10_g  : unsigned(12 downto 0) := (others => '0');
    signal r10_n, r10_n2 : std_logic := '0';
    signal r10_l  : unsigned(4 downto 0) := (others => '0');
    signal r10_sh : t_u4x4 := (others => (others => '0'));
    signal r11_q  : unsigned(9 downto 0) := (others => '0');
    signal r11_t, r12_t : unsigned(13 downto 0) := (others => '0');
    signal r12_eb : signed(9 downto 0) := (others => '0');
    signal r13_st, r14_st : unsigned(3 downto 0) := (others => '0');
    -- coverage divider: remainder, quotient, saturation flag; its divisor pipe
    type t_w is array (0 to 2) of unsigned(12 downto 0);
    signal dw_w : t_w := (others => (others => '0'));
    type t_r is array (0 to 3) of unsigned(12 downto 0);
    type t_dq is array (0 to 3) of unsigned(2 downto 0);
    signal dv_r : t_r := (others => (others => '0'));
    signal dv_q : t_dq := (others => (others => '0'));
    signal dv_f : std_logic_vector(0 to 3) := (others => '0');
    type t_mk is array (11 to 20) of std_logic_vector(13 downto 0);   -- grd, k(2), k2(3), n, n2, -, light(5)
    signal r_mk : t_mk := (others => (others => '0'));
    type t_ssp is array (11 to 20) of unsigned(3 downto 0);
    signal r_ss : t_ssp := (others => (others => '0'));
    type t_cvp is array (15 to 18) of unsigned(3 downto 0);
    signal r_cv : t_cvp := (others => (others => '0'));
    signal r15_m  : unsigned(4 downto 0) := (others => '0');
    signal r16_pa : unsigned(7 downto 0) := (others => '0');
    signal r16_ba : unsigned(7 downto 0) := (others => '0');
    signal r17_f, r18_f : std_logic_vector(31 downto 0) := (others => '0');
    signal be_q, r18_b : unsigned(15 downto 0) := (others => '0');
    signal r19_dy : signed(10 downto 0) := (others => '0');
    signal r19_u, r19_v : unsigned(9 downto 0) := (others => '0');
    signal r19_byl, r20_byl : signed(11 downto 0) := (others => '0');
    signal r20_lo, r20_hi : signed(12 downto 0) := (others => '0');
    signal r19_cq : unsigned(3 downto 0) := (others => '0');
    signal r20_py : signed(13 downto 0) := (others => '0');
    signal r20_u, r20_v : unsigned(9 downto 0) := (others => '0');
    signal r21_y, r21_u, r21_v : unsigned(9 downto 0) := (others => '0');
    signal r21_k : unsigned(2 downto 0) := (others => '0');
    signal r22_y, r22_u, r22_v : unsigned(9 downto 0) := (others => '0');
    signal r22_sy : signed(14 downto 0) := (others => '0');
    signal r_oy, r_ou, r_ov : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal c_gy, c_gu, c_gv : unsigned(9 downto 0) := to_unsigned(512, 10);

    -- [F] output conditioning
    type t_u10 is array (natural range <>) of unsigned(9 downto 0);
    type t_cd is array (0 to 255) of unsigned(15 downto 0);
    signal cd_ram : t_cd := (others => x"8080");
    attribute no_rw_check of cd_ram : signal is true;
    signal cd_q : unsigned(15 downto 0) := x"8080";
    signal cd_wd, s_co : unsigned(15 downto 0) := x"8080";
    signal cd_wp, cd_wa, cd_ra : unsigned(7 downto 0) := (others => '0');
    signal s_yd : t_u10(1 to 5) := (others => to_unsigned(64, 10));
    signal s_bu, s_bv2, s_bud, s_bvd : unsigned(12 downto 0) := to_unsigned(4100, 13);
    signal s_hist : std_logic_vector(7 downto 0) := (others => '0');
    signal o1_ya : unsigned(11 downto 0) := (others => '0');
    signal o1_yb : unsigned(9 downto 0) := (others => '0');
    signal o2_y, o3_y : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal o2_u, o2_v, o3_u, o3_v : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal o4_y : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal o4_u, o4_v : unsigned(9 downto 0) := to_unsigned(512, 10);

begin

    ---------------------------------------------------------------------------
    -- Memories (one write statement each; registered reads)
    ---------------------------------------------------------------------------
    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            r_rom_q <= C_GY_ROM(to_integer(r_rom_a));
            u_rom_q <= C_GY_PROG(to_integer(u_pc));
        end if;
    end process p_rom;
    r_rom_a <= tf_roma when tf_own = '1' else u_roma;

    -- register file: line engine > scalar copy > field engine (reads); line engine > field engine (writes: the
    -- field engine's write waits for a free clock; its data is the accumulator, which holds still meanwhile)
    rf_ra <= e_ra when e_own = '1' else c_ra when c_own = '1' else u_rfa;
    rf_we <= e_we or u_rfwe;
    rf_wa <= e_wa when e_we = '1' else u_rfwa;
    rf_wd <= resize(e_wd, 32) when e_we = '1' else u_acc;
    p_rf : process(clk)
    begin
        if rising_edge(clk) then
            rf_q <= rf(to_integer(rf_ra));
            rf_d <= rf_q;
            if rf_we = '1' then rf(to_integer(rf_wa)) <= rf_wd; end if;
        end if;
    end process p_rf;

    -- the 6 wave tables: half a cycle each, written in the vblank zone only (full-class tables on one clock, the
    -- small-class tables on the next)
    g_tw : for j in 0 to 5 generate
        type t_tw is array (0 to 511) of unsigned(7 downto 0);
        signal tw_ram : t_tw := (others => (others => '0'));
        attribute no_rw_check of tw_ram : signal is true;
        signal tw_we : std_logic;
    begin
        tw_we <= tf_we when c_cls(j) = tf_wcl else '0';
        p_tw : process(clk)
        begin
            if rising_edge(clk) then
                t_q(j) <= tw_ram(to_integer(a_acc(j)(14 downto 6)));
                if tw_we = '1' then tw_ram(to_integer(tf_wa)) <= tf_wd; end if;
            end if;
        end process p_tw;
    end generate g_tw;

    -- sample line store: read 2 columns ahead of the write
    p_ls : process(clk)
    begin
        if rising_edge(clk) then
            ls_q <= ls_ram(to_integer(c5));
            if ls_we = '1' then ls_ram(to_integer(ls_wa)) <= ls_wd; end if;
        end if;
    end process p_ls;

    -- camera cell store
    p_cs : process(clk)
    begin
        if rising_edge(clk) then
            cs_q <= cs_ram(to_integer(cs_ra));
            if cs_we = '1' then cs_ram(to_integer(cs_wa)) <= cs_wd; end if;
        end if;
    end process p_cs;

    ---------------------------------------------------------------------------
    -- [A] TIMING + [B] CONTROLS
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
        variable v_k1 : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            s_ys  <= f_vstep_y(s_tid);
            s_xsr <= f_vstep_x(s_tid);
            s_ncl2 <= f_ncl2(s_tid);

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
                s_sw <= registers_in(6)(4 downto 0);
                s_src <= registers_in(6)(4);
                case to_integer(s_xsr) is
                    when 4      => s_oxs <= to_unsigned(204, 9);
                    when 3      => s_oxs <= to_unsigned(153, 9);
                    when others => s_oxs <= to_unsigned(102, 9);
                end case;
                -- K1 Mode: eighths with edge hysteresis (not at the two ends); the first field latches as is
                v_k1 := unsigned(registers_in(0));
                if s_mfirst = '1' or (v_k1(6 downto 3) /= "0000" and v_k1(6 downto 3) /= "1111") or
                   (v_k1(9 downto 7) = "000" and v_k1(6 downto 3) = "0000") or
                   (v_k1(9 downto 7) = "111" and v_k1(6 downto 3) = "1111") then
                    s_md <= v_k1(9 downto 7);
                end if;
                s_mfirst <= '0';
            end if;
            g_wm1 <= s_w - 1;
            s_oys <= f_oys(s_tid);

            -- sync delay, generated-avid and start-pulse shift registers
            s_hsync_sr(0) <= data_in.hsync_n; s_vsync_sr(0) <= data_in.vsync_n;
            s_gav_sr(0) <= g_avid;
            for i in 1 to C_LAT - 1 loop
                s_hsync_sr(i) <= s_hsync_sr(i - 1); s_vsync_sr(i) <= s_vsync_sr(i - 1);
                s_gav_sr(i) <= s_gav_sr(i - 1);
            end loop;
            s_field_q <= data_in.field_n;
            s_st <= g_start & s_st(0 to 6);
        end if;
    end process p_ctrl;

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
    -- [C] FIELD ENGINE (gyroid.py: ISA, program, emulator).  Started after the
    -- zone work from PC 0; runs on through the field; frozen while the line
    -- engine owns the register file (and one clock after, so the read port
    -- comes back to it before it resumes).  Six clocks an instruction plus the
    -- serial units: shifts (1 bit a clock), the multiplier (18 steps), MRD
    -- (PR >> k a bit a clock), the data ROM.  It also eases the knobs (CTL 0 ..
    -- 5 are the raw knobs; CTL 13 / 14 the glide's deadband / rate shifts).
    ---------------------------------------------------------------------------
    p_cpu : process(clk)
        variable v_op  : integer range 0 to 31;
        variable v_n   : integer range 0 to 63;
        variable v_k   : unsigned(4 downto 0);
        variable v_imm : signed(31 downto 0);
        variable v_b   : signed(31 downto 0);
        variable v_x, v_y : signed(32 downto 0);
        variable v_t   : signed(32 downto 0);
        variable v_lt  : std_logic;
    begin
        if rising_edge(clk) then
            if e_we = '0' then u_rfwe <= '0'; end if;                  -- a write waits for a free port clock
            if u_go = '1' then
                u_run <= '1'; u_done <= '0'; u_pc <= (others => '0'); u_st <= 0;
                c_mdc <= s_md;
            elsif s_zgo = '1' then
                u_run <= '0';                                          -- watchdog: never runs into the zone
            elsif u_run = '1' and u_en = '1' then
                v_op := to_integer(unsigned(u_ir(15 downto 11)));
                v_n  := to_integer(unsigned(u_ir(10 downto 5)));
                v_k  := unsigned(u_ir(4 downto 0));
                v_imm := resize(signed(u_ir(10 downto 0)), 32);
                case u_st is
                    when 0 => u_st <= 2;
                    when 2 =>
                        u_ir <= u_rom_q;
                        if u_rom_q(15 downto 11) = "11001" then            -- LDX: RF[P + k]
                            u_rfa <= u_p + resize(unsigned(u_rom_q(4 downto 0)), 8);
                        else
                            u_rfa <= resize(unsigned(u_rom_q(10 downto 5)), 8);
                        end if;
                        u_st <= 3;
                    when 3 =>
                        case v_n is
                            when 0  => u_ctl <= signed(resize(unsigned(registers_in(1)), 32));
                            when 1  => u_ctl <= signed(resize(unsigned(registers_in(2)), 32));
                            when 2  => u_ctl <= signed(resize(unsigned(registers_in(3)), 32));
                            when 3  => u_ctl <= signed(resize(unsigned(registers_in(4)), 32));
                            when 4  => u_ctl <= signed(resize(unsigned(registers_in(5)), 32));
                            when 5  => u_ctl <= signed(resize(unsigned(registers_in(7)), 32));
                            when 6  => u_ctl <= signed(resize(c_mdc, 32));
                            when 7  => u_ctl <= signed(resize(unsigned(s_sw(4 downto 0)), 32));
                            when 8  => u_ctl <= signed(resize(s_xsr, 32));
                            when 9  => u_ctl <= signed(resize(s_ys, 32));
                            when 10 => u_ctl <= signed(resize(s_w(11 downto 1), 32));
                            when 11 => u_ctl <= signed(resize(s_ncl2, 32));
                            when 12 => if l_bank = '1' then u_ctl <= to_signed(64, 32); else u_ctl <= to_signed(128, 32); end if;
                            when 13 => if C_SIM_SNAP then u_ctl <= (others => '0'); else u_ctl <= to_signed(4, 32); end if;
                            when 14 => if C_SIM_SNAP then u_ctl <= (others => '0'); else u_ctl <= to_signed(3, 32); end if;
                            when others => u_ctl <= (others => '0');
                        end case;
                        u_st <= 4;
                    when 4 =>
                        if v_op = 8 or v_op = 20 or v_op = 22 or v_op = 23 then u_bq <= v_imm; else u_bq <= rf_q; end if;
                        if v_op = 3 or v_op = 20 then u_fadd <= '1'; else u_fadd <= '0'; end if;
                        u_roma <= resize(unsigned(rf_q(9 downto 0)) + v_k, 10);
                        u_st <= 9;
                    when 9 =>
                        v_x := resize(u_acc, 33); v_y := resize(u_bq, 33);
                        if u_fadd = '1' then u_sum <= v_x + v_y; else u_sum <= v_x - v_y; end if;
                        if v_op = 15 then u_roma <= unsigned(u_acc(9 downto 0)); end if;
                        u_st <= 10;
                    when 10 =>
                        u_pc <= u_pc + 1;
                        u_st <= 0;
                        v_b := u_bq;
                        v_t := u_sum;
                        v_lt := u_sum(32);
                        case v_op is
                            when 1 | 25 => u_acc <= u_bq;
                            when 2  => u_rfwe <= '1'; u_rfwa <= to_unsigned(v_n, 8);
                            when 26 => u_rfwe <= '1'; u_rfwa <= u_p + resize(v_k, 8);
                            when 3 | 4 | 20 => u_acc <= v_t(31 downto 0);
                            when 6 | 22 => if v_lt = '0' then u_acc <= v_b; end if;
                            when 7 | 23 => if v_lt = '1' then u_acc <= v_b; end if;
                            when 8  => u_acc <= u_bq;
                            when 9  => u_acc <= u_acc and signed(resize(unsigned(u_ir(10 downto 0)), 32));
                            when 10 | 11 => u_cnt <= resize(v_k, 6); u_st <= 5;
                            when 16 => u_cnt <= unsigned(u_bq(5 downto 0)); u_st <= 5;
                            when 12 | 15 => u_cnt <= to_unsigned(2, 6); u_st <= 8;
                            when 13 | 24 =>
                                u_prh <= (others => '0'); u_prl <= (others => '0'); u_cnt <= to_unsigned(18, 6); u_st <= 6;
                                if v_op = 24 then u_mb <= resize(unsigned(u_ir(10 downto 0)), 18);
                                else u_mb <= unsigned(u_bq(17 downto 0)); end if;
                            when 14 => u_cnt <= resize(v_k, 6); u_st <= 7;
                            when 17 => u_acc <= u_ctl;
                            when 18 => u_p <= unsigned(u_acc(7 downto 0));
                            when 19 => u_run <= '0'; u_done <= '1';
                            when 27 => if u_acc /= 0 then u_pc <= unsigned(u_ir(9 downto 0)); end if;
                            when others => null;
                        end case;
                    when 5 =>
                        if u_cnt = 0 then
                            u_st <= 0;
                        else
                            u_cnt <= u_cnt - 1;
                            if v_op = 10 then u_acc <= shift_left(u_acc, 1); else u_acc <= shift_right(u_acc, 1); end if;
                        end if;
                    when 6 =>                                              -- PR = ACC x MB, one bit a clock
                        if u_cnt = 0 then
                            u_st <= 0;
                        else
                            u_cnt <= u_cnt - 1;
                            if u_mb(0) = '1' then v_t := resize(u_prh, 33) + resize(u_acc, 33);
                            else v_t := resize(u_prh, 33); end if;
                            u_prh <= v_t(32 downto 1);
                            u_prl <= v_t(0) & u_prl(17 downto 1);
                            u_mb <= '0' & u_mb(17 downto 1);
                        end if;
                    when 7 =>
                        if u_cnt = 0 then
                            u_acc <= u_prh(13 downto 0) & signed(u_prl);
                            u_st <= 0;
                        else
                            u_cnt <= u_cnt - 1;
                            u_prh <= u_prh(31) & u_prh(31 downto 1);
                            u_prl <= u_prh(0) & u_prl(17 downto 1);
                        end if;
                    when others =>                                         -- data ROM (ROM: unsigned, RDR: signed)
                        if u_cnt = 0 then
                            if v_op = 15 then u_acc <= signed(resize(unsigned(r_rom_q), 32));
                            else u_acc <= resize(signed(r_rom_q), 32); end if;
                            u_st <= 0;
                        else
                            u_cnt <= u_cnt - 1;
                        end if;
                end case;
            end if;
            u_en <= not (e_own or c_own);
        end if;
    end process p_cpu;

    ---------------------------------------------------------------------------
    -- [C] ZONE WORK: if the field engine finished, the banks swap and the
    -- scalars are copied to their port registers; the wave tables are refilled
    -- (entry n of 512 every 8 clocks: sine = ROM[j] >> 8 or triangle = j, j = n
    -- or 511 - n, times the gain by a radix-4 serial multiply, >> 6; small-class
    -- tables get 27/32 of it); then the line engine loads line 0 and the field
    -- engine starts.
    ---------------------------------------------------------------------------
    p_zone : process(clk)
        variable v_ix : unsigned(8 downto 0);
        variable v_d  : unsigned(9 downto 0);
        variable v_sm : unsigned(13 downto 0);
    begin
        if rising_edge(clk) then
            u_go <= '0';
            e_zk <= '0';
            c_fgo <= '0';
            if s_zone = '1' and s_zc = 40 then
                if u_done = '1' then
                    l_bank <= not l_bank;
                    c_cn <= (others => '0'); c_own <= '1';
                else
                    c_fgo <= '1';
                end if;
            elsif c_cn /= 31 then
                c_cn <= c_cn + 1;
            end if;
            -- scalar copy: RF 16 .. 29 (data on rf_d 3 clocks after the count)
            c_ra <= to_unsigned(16, 8) + resize(c_cn(3 downto 0), 8);
            if c_cn = 17 then c_own <= '0'; end if;
            case to_integer(c_cn) is
                when 3  => c_m <= rf_d(12 downto 0);
                when 4  => c_h0 <= rf_d(15 downto 0);
                when 5  => c_kcm <= unsigned(rf_d(5 downto 0)); c_kce <= unsigned(rf_d(11 downto 8));
                when 6  => c_lae <= unsigned(rf_d(10 downto 8));
                when 8  => c_l0 <= unsigned(rf_d(4 downto 0));
                when 9  => c_lmax <= unsigned(rf_d(4 downto 0));
                when 10 => c_bf <= unsigned(rf_d(4 downto 0));
                when 12 => c_shg <= unsigned(rf_d(1 downto 0));
                when 13 => c_gf <= unsigned(rf_d(6 downto 0));
                when 15 => c_dbl <= not rf_d(0); c_bon <= not rf_d(1); c_tri <= rf_d(2); c_pal <= rf_d(3);
                when 16 => c_cls <= std_logic_vector(rf_d(5 downto 0));
                when 18 => c_fgo <= '1';
                when others => null;
            end case;

            -- table fill
            tf_we <= '0';
            if c_fgo = '1' then
                tf_run <= '1'; tf_own <= '1'; tf_c <= (others => '0');
            elsif tf_run = '1' then
                tf_c <= tf_c + 1;
                v_ix := tf_c(11 downto 3);
                if v_ix(8) = '1' then v_ix := '0' & (not v_ix(7 downto 0)); end if;
                case to_integer(tf_c(2 downto 0)) is
                    when 0 =>
                        tf_roma <= resize(v_ix, 10);
                        -- the previous entry's product is complete: full-class write
                        tf_we <= '1'; tf_wcl <= '0'; tf_wd <= tf_pa(13 downto 6); tf_wa <= tf_c(11 downto 3) - 1;
                    when 1 =>
                        v_sm := tf_pa - shift_right(tf_pa, 3) - shift_right(tf_pa, 5);
                        tf_we <= '1'; tf_wcl <= '1'; tf_wd <= v_sm(13 downto 6); tf_wa <= tf_c(11 downto 3) - 1;
                    when 2 =>
                        if c_tri = '1' then tf_bn <= v_ix(7 downto 0);
                        else tf_bn <= unsigned(r_rom_q(15 downto 8)); end if;
                    when 3 =>
                        tf_b <= tf_bn; tf_b3 <= resize(tf_bn, 10) + shift_left(resize(tf_bn, 10), 1);
                        tf_pa <= (others => '0'); tf_g <= '0' & c_gf;
                    when others =>
                        case tf_g(7 downto 6) is
                            when "00"   => v_d := (others => '0');
                            when "01"   => v_d := resize(tf_b, 10);
                            when "10"   => v_d := shift_left(resize(tf_b, 10), 1);
                            when others => v_d := tf_b3;
                        end case;
                        tf_pa <= shift_left(tf_pa, 2) + resize(v_d, 14);
                        tf_g <= shift_left(tf_g, 2);
                end case;
                if tf_c(0) = '0' and tf_c(1) = '1' and tf_c(12) = '1' then   -- 4098: entry 512's two writes done
                    tf_run <= '0'; tf_own <= '0'; e_zk <= '1'; u_go <= '1';
                end if;
            end if;
            if tf_run = '1' and tf_c(12 downto 3) = 0 then tf_we <= '0'; end if;   -- no write before entry 0
        end if;
    end process p_zone;

    ---------------------------------------------------------------------------
    -- [C] LINE ENGINE: kicked after every line (once the tail pixels have left
    -- the accumulators) and once in the zone:
    --   steps 0 .. 17   reads: term t's seed, inc1, inc2 (data on rf_d 3 steps
    --                   later): clear + op1 <- seed, acc += op1 while op1 <- inc1,
    --                   then op2 <- inc2
    --   steps 32 .. 58  seed += per-line step for the next line
    -- Addresses in the line engine's bank (64 + or 128 +).
    ---------------------------------------------------------------------------
    p_line : process(clk)
        variable v_u : unsigned(6 downto 0);
    begin
        if rising_edge(clk) then
            e_trig <= s_gav_sr(8) and not s_gav_sr(7);      -- the accumulators run on to render column W + 10
            if e_zk = '1' then e_first <= '1'; elsif g_start = '1' then e_first <= '0'; end if;
            if g_start = '1' then l_first <= e_first; end if;

            if e_zk = '1' or e_trig = '1' then
                e_lc <= (others => '0'); e_run <= '0'; e_own <= '1';
            else
                if e_lc /= 127 then e_lc <= e_lc + 1; end if;
                if g_start = '1' then e_run <= '1'; end if;
                if e_lc = 64 then e_own <= '0'; end if;
            end if;

            -- read addresses
            if e_lc <= 17 then
                e_ra <= l_bank & (not l_bank) & C_LADDR(to_integer(e_lc(4 downto 0)));
            elsif e_lc >= 32 and e_lc <= 55 then
                v_u := e_lc - 32;
                if v_u(1 downto 0) = "00" then
                    e_ra <= l_bank & (not l_bank) & (to_unsigned(3, 6) + shift_left(resize(v_u(4 downto 2), 6), 2));
                else
                    e_ra <= l_bank & (not l_bank) & (to_unsigned(2, 6) + shift_left(resize(v_u(4 downto 2), 6), 2));
                end if;
            end if;

            -- load strobes (seen by p_acc at steps 3j + 3, 3j + 4, 3j + 5)
            for j in 0 to 5 loop
                e_clr(j) <= '0'; e_stp(j) <= '0'; e_ld1(j) <= '0'; e_ld2(j) <= '0';
                if e_lc = 3 * j + 2 then e_clr(j) <= '1'; e_ld1(j) <= '1'; end if;
                if e_lc = 3 * j + 3 then e_stp(j) <= '1'; e_ld1(j) <= '1'; end if;
                if e_lc = 3 * j + 4 then e_ld2(j) <= '1'; end if;
            end loop;

            -- seed advance: seed t on rf_d at 35 + 4t, its step at 36 + 4t, written back at 37 + 4t (24 bits:
            -- the phase is the low 24 bits)
            e_we <= '0';
            v_u := e_lc - 35;
            if e_lc >= 35 and e_lc <= 58 then
                if v_u(1 downto 0) = "00" then e_t <= rf_d(23 downto 0); end if;
                if v_u(1 downto 0) = "01" then
                    e_wd <= e_t + rf_d(23 downto 0);
                    e_wa <= l_bank & (not l_bank) & (to_unsigned(3, 6) + shift_left(resize(v_u(4 downto 2), 6), 2));
                    e_we <= '1';
                end if;
            end if;
        end if;
    end process p_line;

    p_acc : process(clk)
        variable v_o : unsigned(15 downto 0);
    begin
        if rising_edge(clk) then
            if g_start = '1' then a_c4 <= (others => '0'); else a_c4 <= a_c4 + 1; end if;
            for j in 0 to 5 loop
                if e_ld1(j) = '1' then a_op1(j) <= unsigned(rf_d(23 downto 8)); end if;
                if e_ld2(j) = '1' then a_op2(j) <= unsigned(rf_d(23 downto 8)); end if;
                if e_stp(j) = '1' or a_c4 /= 3 then v_o := a_op1(j); else v_o := a_op2(j); end if;
                if e_clr(j) = '1' then
                    a_acc(j) <= (others => '0');
                elsif e_stp(j) = '1' or e_run = '1' then
                    a_acc(j) <= a_acc(j) + v_o;
                end if;
            end loop;
        end if;
    end process p_acc;

    ---------------------------------------------------------------------------
    -- [D] SAMPLE PATH (render stages): 1 accumulators, 2 tables, 3 signs,
    -- 4 .. 6 sum (- mid threshold; zero before column 0), 7 4-px difference +
    -- line above, 8 .. 11 |grad| and the light (horizontal slope)
    ---------------------------------------------------------------------------
    p_samp : process(clk)
        variable v_y  : signed(11 downto 0);
        variable v_g  : unsigned(13 downto 0);
        variable v_ay : unsigned(7 downto 0);
        variable v_on : std_logic;
        variable v_c  : signed(16 downto 0);
        variable v_t  : signed(13 downto 0);
    begin
        if rising_edge(clk) then
            for j in 0 to 5 loop
                s2_sg(j) <= a_acc(j)(15);
                if s2_sg(j) = '1' then s3_v(j) <= signed('1' & (not t_q(j))); else s3_v(j) <= signed('0' & t_q(j)); end if;
            end loop;
            s4_p(0) <= resize(s3_v(0), 10) + resize(s3_v(1), 10);
            s4_p(1) <= resize(s3_v(2), 10) + resize(s3_v(3), 10);
            s4_p(2) <= resize(s3_v(4), 10) + resize(s3_v(5), 10);
            s5_a <= resize(s4_p(0), 12) + resize(s4_p(1), 12);
            -- the camera's bipolar shift of the mid: cs = clamp((cf - its mean) / 2), cf at T0 + 2 + c: brighter
            -- than the picture's mean grows network A, darker grows B
            v_c := shift_right(signed(resize(k_cf, 17)) - signed(resize(c_kmid, 17)), 1);   -- half strength
            if v_c > 2047 then k_cs <= to_signed(2047, 12);
            elsif v_c < -2048 then k_cs <= to_signed(-2048, 12);
            else k_cs <= v_c(11 downto 0); end if;
            s4_m <= resize(c_m, 14) - resize(k_cs, 14);
            s5_b <= resize(s4_p(2), 14) - s4_m;
            -- 6: the sum, forced to 0 before column 0 (the layers' interpolators start from 0) and after render
            --    column W + 10 (the window shows render columns 8 .. W + 7: every layer has a real sample each side)
            v_on := s_st(4) or s6_on;
            if s_gav_sr(14) = '1' and s_gav_sr(13) = '0' then s6_on <= '0'; else s6_on <= v_on; end if;
            v_t := resize(s5_a, 14) + s5_b;
            if v_on = '0' then s6_s <= (others => '0');
            elsif v_t > 2047 then s6_s <= to_signed(2047, 12);
            elsif v_t < -2048 then s6_s <= to_signed(-2048, 12);
            else s6_s <= v_t(11 downto 0); end if;
            a7 <= s_gav_sr(4) or s_gav_sr(16);              -- the layer interpolators: render columns 0 .. W + 11
            s_dl(1) <= s6_s;
            for i in 2 to 5 loop s_dl(i) <= s_dl(i - 1); end loop;
            -- 7: the 4-px difference (s_dl(4) = the same layer's previous sample) and the line above
            s7_d <= resize(s6_s, 13) - resize(s_dl(4), 13);
            v_y := shift_right(s6_s, to_integer(c_shg));
            ls_wd <= unsigned(v_y(7 downto 0)); ls_wa <= c6; ls_we <= '1';
            s7_gy <= signed(unsigned(v_y(7 downto 0)) - ls_q);
            -- 8: magnitudes (the first line has no line above)
            if s7_d(12) = '1' then s8_ad <= resize(unsigned(-s7_d(11 downto 0)), 13); else s8_ad <= resize(unsigned(s7_d(11 downto 0)), 13); end if;
            if s7_gy(7) = '1' then v_ay := unsigned(-s7_gy); else v_ay := unsigned(s7_gy); end if;
            if l_first = '1' then
                s8_ay <= (others => '0');
            else
                case to_integer(c_shg) is
                    when 0      => s8_ay <= resize(v_ay & "00", 13);
                    when 1      => s8_ay <= resize(v_ay & "000", 13);
                    when 2      => s8_ay <= resize(v_ay & "0000", 13);
                    when others => s8_ay <= v_ay & "00000";
                end case;
            end if;
            -- 9: max / min; 10: |grad| ~ max + min / 2; 11: floored, saturated
            if s8_ad > s8_ay then s9_mx <= s8_ad; s9_mn <= s8_ay; else s9_mx <= s8_ay; s9_mn <= s8_ad; end if;
            s10_g <= resize(s9_mx, 14) + resize(shift_right(s9_mn, 1), 14);
            v_g := s10_g;
            if v_g(13) = '1' then s11_g <= (others => '1');
            elsif v_g(12 downto 0) < C_GMIN then s11_g <= to_unsigned(C_GMIN, 13);
            else s11_g <= v_g(12 downto 0); end if;
            -- light at the sample: sat8(2 D >> e) (stages 8, 9), negatives nudged toward zero (stage 10)
            q8_d <= shift_right(shift_left(resize(s7_d, 14), 1), to_integer(c_lae));
            if q8_d > 127 then q9_d <= to_signed(127, 8); elsif q8_d < -127 then q9_d <= to_signed(-127, 8);
            else q9_d <= q8_d(7 downto 0); end if;
            if q9_d(7) = '1' then q10_d <= q9_d + 1; else q10_d <= q9_d; end if;
            -- the light's clamp, a stage ahead of its use: clamp(q, +-lm), lm = min(lmax, 15) (field constant)
            if c_lmax(4) = '1' then c_lmp <= to_signed(15, 10); else c_lmp <= signed(resize(c_lmax(3 downto 0), 10)); end if;
            c_lmn <= to_signed(0, 10) - c_lmp;
            if resize(q10_d, 10) > c_lmp then q11_lc <= c_lmp(4 downto 0);
            elsif resize(q10_d, 10) < c_lmn then q11_lc <= c_lmn(4 downto 0);
            else q11_lc <= resize(q10_d, 5); end if;
            -- render columns: c5 (line-store read), c6 (write); both park at 2047 in the blanking
            if s_st(3) = '1' then c5 <= (others => '0'); elsif c5 /= 2047 then c5 <= c5 + 1; end if;
            if s_st(4) = '1' then c6 <= (others => '0'); elsif c6 /= 2047 then c6 <= c6 + 1; end if;
            if s_st(5) = '1' then s_c4 <= (others => '0'); else s_c4 <= s_c4 + 1; end if;
        end if;
    end process p_samp;

    ---------------------------------------------------------------------------
    -- [D] LAYERS: when s_c4 = j, layer j's newest sample arrives: its 4-px
    -- difference (stage 8) and the |grad|, h - |grad| / 2 and light of the
    -- sample before (stage 12, the same slot).  Every layer steps by its own
    -- difference / 4 (Q2) every pixel: from 0 at the line start (the sum is 0
    -- before column 0) this lands exactly on each new sample, so the registers
    -- hold all four layers at the column 4 back (reset every line).
    -- 9: e = |F - m| - h + |grad| / 2 (two networks: ones' complement), the
    -- coverage numerator (covered when >= 0).  The camera's h for the layer
    -- that arrives 2 clocks later: h0 - cf x (1, 1.5, 2, 2.5), clipped at 0.
    ---------------------------------------------------------------------------
    p_layer : process(clk)
        variable v_l  : signed(9 downto 0);
        variable v_j  : unsigned(1 downto 0);
        variable v_h  : signed(18 downto 0);
        variable v_n  : std_logic;
        variable v_a  : signed(14 downto 0);
    begin
        if rising_edge(clk) then
            v_j := s_c4 + 2;
            if v_j(1) = '1' then
                if v_j(0) = '1' then k_off <= resize(k_cf & '0', 18) + resize(shift_right(k_cf, 1), 18);
                else k_off <= resize(k_cf & '0', 18); end if;
            else
                if v_j(0) = '1' then k_off <= resize(k_cf, 18) + resize(shift_right(k_cf, 1), 18);
                else k_off <= resize(k_cf, 18); end if;
            end if;
            v_h := resize(c_h0, 19) - signed(resize(k_off, 19));
            if v_h < 0 then k_h1 <= (others => '0'); else k_h1 <= v_h(14 downto 0); end if;

            -- light (v0.1.1): signed, bright on the up-slope side of each sheet: A +q, B -q, clamped to
            -- +-min(lmax, 15) (q11_lc = the clamped q, a stage early); a luma offset of 16 codes a step at the
            -- blend (stage 19)
            if s_dl(5)(11) = '1' and c_dbl = '1' then v_l := resize(to_signed(0, 5) - q11_lc, 10);
            else v_l := resize(q11_lc, 10); end if;
            for j in 0 to 3 loop
                if a7 = '0' then
                    l_fi(j) <= (others => '0'); l_d(j) <= (others => '0');
                else
                    l_fi(j) <= l_fi(j) + resize(l_d(j), 14);
                    if to_integer(s_c4) = j then l_d(j) <= s7_d; end if;
                end if;
                if to_integer(s_c4) = j then
                    l_g(j) <= s11_g;
                    -- h - |grad|/2; a gap under ~1 px (h < |grad|) closes fully: no half-covered seam where
                    -- the networks touch
                    if k_h1 < signed(resize(s11_g, 15)) then l_hg(j) <= resize(to_signed(0, 15) - signed(resize(shift_left(shift_right(s11_g, 1), 1), 15)), 14);
                    else l_hg(j) <= resize(k_h1 - signed(resize(shift_right(s11_g, 1), 15)), 14); end if;
                    l_lt(j) <= unsigned(v_l(4 downto 0));
                end if;
                v_n := l_fi(j)(13) and c_dbl;
                if v_n = '1' then v_a := resize(not l_fi(j), 15); else v_a := resize(l_fi(j), 15); end if;
                l9_e(j) <= v_a - resize(l_hg(j), 15);
                l9_n(j) <= v_n;
            end loop;
        end if;
    end process p_layer;

    ---------------------------------------------------------------------------
    -- [D] RESOLVE (10 .. 23): front k = the nearest covered layer, behind k2 =
    -- the next covered layer behind it, the shadow = the deepest-reaching
    -- shadow of the layers in front; coverage in eighths by a 3-step divider
    -- over |grad|; the band stripe in halves (|eb| against 5/16 |grad|); the
    -- mix (band x light) indexes the front palette; one blend (luma by
    -- coverage, chroma switched at half: the output's chroma filter is wider
    -- than the edge); the shadow.
    ---------------------------------------------------------------------------
    p_res : process(clk)
        variable v_k, v_k2 : integer range 0 to 4;
        variable v_e  : signed(14 downto 0);
        variable v_g  : unsigned(12 downto 0);
        variable v_n, v_n2 : std_logic;
        variable v_lt : unsigned(4 downto 0);
        variable v_t  : unsigned(13 downto 0);
        variable v_s  : unsigned(8 downto 0);
        variable v_e4 : unsigned(8 downto 0);
        variable v_c  : signed(15 downto 0);
        variable v_m  : unsigned(3 downto 0);
        variable v_dc : signed(9 downto 0);
        variable v_b  : unsigned(15 downto 0);
    begin
        if rising_edge(clk) then
            -- 10: the front / behind layers, per-layer shadow levels, the front's values
            v_k := 4; v_e := (others => '0'); v_g := (others => '1'); v_n := '0'; v_lt := (others => '0');
            for j in 3 downto 0 loop
                if l9_e(j)(14) = '0' then
                    v_k := j; v_e := l9_e(j); v_g := l_g(j); v_n := l9_n(j); v_lt := l_lt(j);
                end if;
            end loop;
            v_k2 := 4; v_n2 := '0';
            for j in 3 downto 1 loop
                if l9_e(j)(14) = '0' and j > v_k then v_k2 := j; v_n2 := l9_n(j); end if;
            end loop;
            r10_k <= to_unsigned(v_k, 3); r10_k2 <= to_unsigned(v_k2, 3);
            r10_e <= unsigned(v_e(13 downto 0));
            r10_g <= v_g; r10_n <= v_n; r10_n2 <= v_n2; r10_l <= v_lt;
            for j in 0 to 3 loop        -- (e + 1024) / 64 for -1024 <= e < 0 (layers in front never cover)
                if l9_e(j)(14 downto 10) = "11111" then r10_sh(j) <= unsigned(l9_e(j)(9 downto 6));
                else r10_sh(j) <= (others => '0'); end if;
            end loop;
            -- 11: the shadow from the layers in front; coverage divider stage 0; band coordinate (x 5/4) mod
            --     1024; the stripe's half-width 5/16 |grad|
            v_m := (others => '0');
            for j in 0 to 2 loop
                if j < to_integer(r10_k) and r10_sh(j) > v_m then v_m := r10_sh(j); end if;
            end loop;
            if r10_k = 4 and r10_sh(3) > v_m then v_m := r10_sh(3); end if;
            r_ss(11) <= v_m;
            r_mk(11) <= r10_k(2) & std_logic_vector(r10_k(1 downto 0)) & std_logic_vector(r10_k2) & r10_n & r10_n2
                        & '0' & std_logic_vector(r10_l);
            if r10_e >= resize(r10_g, 14) then dv_f(0) <= '1'; else dv_f(0) <= '0'; end if;
            dv_r(0) <= r10_e(12 downto 0); dw_w(0) <= r10_g;
            r11_q <= resize(r10_e(11 downto 0) + shift_right(r10_e(11 downto 0), 2), 10);
            r11_t <= resize(shift_right(r10_g, 2), 14) + resize(shift_right(r10_g, 4), 14);
            -- 12: stripe distance eb = 256 - |q - 512|
            if r11_q(9) = '1' then r12_eb <= resize(to_signed(768, 12) - signed(resize(r11_q, 12)), 10);
            else r12_eb <= resize(signed(resize(r11_q, 12)) - to_signed(256, 12), 10); end if;
            r12_t <= r11_t;
            -- 13: the stripe in halves: 0 below -5/16 |grad|, 8 above +5/16 |grad|, 4 between
            if signed(resize(r12_eb, 15)) >= signed(resize(r12_t, 15)) then r13_st <= to_unsigned(8, 4);
            elsif signed(resize(r12_eb, 15)) < -signed(resize(r12_t, 15)) then r13_st <= to_unsigned(0, 4);
            else r13_st <= to_unsigned(4, 4); end if;
            -- 12 .. 14: coverage quotient bits (divisor dw_w(i - 1))
            for i in 1 to 3 loop
                v_t := dv_r(i - 1) & '0';
                if v_t >= resize(dw_w(i - 1), 14) then
                    dv_r(i) <= resize(v_t - resize(dw_w(i - 1), 14), 13); dv_q(i) <= dv_q(i - 1)(1 downto 0) & '1';
                else
                    dv_r(i) <= v_t(12 downto 0); dv_q(i) <= dv_q(i - 1)(1 downto 0) & '0';
                end if;
                dv_f(i) <= dv_f(i - 1);
            end loop;
            for i in 1 to 2 loop dw_w(i) <= dw_w(i - 1); end loop;
            -- 14: st' = 8 - (8 - st) x fade / 16 (bands off: 8)
            if c_bon = '0' then r14_st <= to_unsigned(8, 4);
            elsif r13_st = 0 then r14_st <= 8 - resize(shift_right(c_bf, 1), 4);
            elsif r13_st = 4 then r14_st <= 8 - resize(shift_right(c_bf, 2), 4);
            else r14_st <= to_unsigned(8, 4); end if;
            -- 15: coverage 0 .. 8; mix M = 16 - st' x (16 - light) / 8
            if dv_f(3) = '1' then r_cv(15) <= to_unsigned(8, 4); else r_cv(15) <= '0' & dv_q(3); end if;
            for i in 16 to 18 loop r_cv(i) <= r_cv(i - 1); end loop;
            r15_m <= 16 - shift_left(resize(r14_st, 5), 1);       -- the mix is the band stripe only (v0.1.1)
            -- 16: palette addresses (mix step e = (15 M + 8) / 16)
            v_e4 := resize(shift_left(resize(r15_m, 9), 4) - resize(r15_m, 9) + 8, 9);
            r16_pa <= c_pal & unsigned(r_mk(15)(12 downto 11)) & r_mk(15)(7) & v_e4(7 downto 4);
            r16_ba <= "000" & c_pal & unsigned(r_mk(15)(10 downto 8)) & r_mk(15)(6);
            -- 17: front and behind colours (block RAM); 18: their fabric copies
            r17_f <= C_GY_PAL(to_integer(r16_pa));
            r18_f <= r17_f; r18_b <= be_q;
            -- 19: luma front - behind (behind: 6 / 5 / 5 bits); chroma switched at half coverage
            v_b := r18_b;
            r19_dy <= signed(resize(unsigned(r18_f(31 downto 22)), 11)) - signed(resize(unsigned(v_b(15 downto 10)) & "1000", 11));
            -- the blend base + the light, 16 luma codes a step (v0.1.1; clamped after the blend)
            r19_byl <= signed(resize(unsigned(v_b(15 downto 10)) & "1000", 12)) + shift_left(resize(signed(r_mk(18)(4 downto 0)), 12), 4);
            if r_cv(18) >= 4 then r19_u <= unsigned(r18_f(21 downto 12)); r19_v <= unsigned(r18_f(11 downto 2));
            else r19_u <= unsigned(v_b(9 downto 5)) & "10000"; r19_v <= unsigned(v_b(4 downto 0)) & "10000"; end if;
            r19_cq <= r_cv(18);
            -- 20: x coverage (eighths; 8 = all front)
            if r19_cq(3) = '1' then r20_py <= shift_left(resize(r19_dy, 14), 3);
            else r20_py <= resize(r19_dy * signed('0' & r19_cq(2 downto 0)), 14); end if;
            r20_byl <= r19_byl; r20_u <= r19_u; r20_v <= r19_v;
            r20_lo <= to_signed(64, 13) - resize(r19_byl, 13);      -- clamp bounds for the blend term py / 8
            r20_hi <= to_signed(940, 13) - resize(r19_byl, 13);
            -- 21: blend (front = the ground: the ground colour); the shadow's darkening in eighths
            if r_mk(20)(13) = '1' then
                r21_y <= c_gy; r21_u <= c_gu; r21_v <= c_gv;
            else
                v_c := resize(r20_byl, 16) + resize(shift_right(r20_py, 3), 16);
                if resize(shift_right(r20_py, 3), 13) < r20_lo then r21_y <= to_unsigned(64, 10);
                elsif resize(shift_right(r20_py, 3), 13) > r20_hi then r21_y <= to_unsigned(940, 10);
                else r21_y <= unsigned(v_c(9 downto 0)); end if;
                r21_u <= r20_u; r21_v <= r20_v;
            end if;
            r21_k <= C_SK(to_integer(r_ss(20)));
            for i in 12 to 20 loop r_mk(i) <= r_mk(i - 1); r_ss(i) <= r_ss(i - 1); end loop;
            -- 22: the shadow about black (luma (y - 64) k / 8; chroma (c - 512) / 8, / 4 or / 2)
            r22_sy <= (signed(resize(r21_y, 11)) - 64) * signed('0' & r21_k);
            r22_y <= r21_y;
            v_dc := signed((not r21_u(9)) & r21_u(8 downto 0));
            if r21_k >= 4 then r22_u <= unsigned(signed(r21_u) - resize(shift_right(v_dc, 1), 10));
            elsif r21_k >= 2 then r22_u <= unsigned(signed(r21_u) - resize(shift_right(v_dc, 2), 10));
            elsif r21_k = 1 then r22_u <= unsigned(signed(r21_u) - resize(shift_right(v_dc, 3), 10));
            else r22_u <= r21_u; end if;
            v_dc := signed((not r21_v(9)) & r21_v(8 downto 0));
            if r21_k >= 4 then r22_v <= unsigned(signed(r21_v) - resize(shift_right(v_dc, 1), 10));
            elsif r21_k >= 2 then r22_v <= unsigned(signed(r21_v) - resize(shift_right(v_dc, 2), 10));
            elsif r21_k = 1 then r22_v <= unsigned(signed(r21_v) - resize(shift_right(v_dc, 3), 10));
            else r22_v <= r21_v; end if;
            -- 23: out; the ground outside the window (render columns 8 .. W + 7, resolved 4 back: stage columns 12 .. W + 11)
            if s_gav_sr(32) = '1' then
                v_c := signed(resize(r22_y, 16)) - resize(shift_right(r22_sy, 3), 16); r_oy <= unsigned(v_c(9 downto 0));
                r_ou <= r22_u; r_ov <= r22_v;
            else
                r_oy <= c_gy; r_ou <= c_gu; r_ov <= c_gv;
            end if;
            s_hist <= s_hist(6 downto 0) & s_gav_sr(32);
            -- the ground colour of the palette
            if c_pal = '1' then
                c_gy <= unsigned(C_GY_BEH(24)(31 downto 22)); c_gu <= unsigned(C_GY_BEH(24)(21 downto 12)); c_gv <= unsigned(C_GY_BEH(24)(11 downto 2));
            else
                c_gy <= unsigned(C_GY_BEH(8)(31 downto 22)); c_gu <= unsigned(C_GY_BEH(8)(21 downto 12)); c_gv <= unsigned(C_GY_BEH(8)(11 downto 2));
            end if;
        end if;
    end process p_res;

    -- behind colours (block RAM, 6 / 5 / 5 bits): read at stage 17
    p_be : process(clk)
    begin
        if rising_edge(clk) then
            be_q <= unsigned(C_GY_BEH16(to_integer(r16_ba)));
        end if;
    end process p_be;

    ---------------------------------------------------------------------------
    -- [E] SOURCE: Osc lattice or camera luma ((Y >> 2) - 16), 8-pixel cells,
    -- each cell slewed down the screen (1/32 per line, the state in the cell
    -- store), then one slew across (1/16 per pixel); x the camera gain
    ---------------------------------------------------------------------------
    p_src : process(clk)
        variable v_l : unsigned(7 downto 0);
        variable v_m : unsigned(7 downto 0);
        variable v_s : unsigned(7 downto 0);
        variable v_d : signed(12 downto 0);
        variable v_e : signed(16 downto 0);
        variable v_w : unsigned(25 downto 0);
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
            s_osum <= v_s - shift_right(v_s, 3);
            if s_src = '1' then
                s_lin <= s_osum;
            else
                -- camera level = min(2 (Y/4 - 48), 255): black lifted, contrast x 2
                v_l := unsigned(data_in.y(9 downto 2));
                v_m := v_l - 48;
                if v_l <= 48 then s_lin <= (others => '0');
                elsif v_l >= 176 then s_lin <= (others => '1');
                else s_lin <= v_m(6 downto 0) & '0'; end if;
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
            s_f1 <= '0';
            if s_lav = '0' then
                s_cur <= cs_q(11 downto 0);
            else
                if s_lc = 0 then s_acc <= resize(s_lin, 11); else s_acc <= s_acc + s_lin; end if;
                if s_lc = 7 then
                    s_sum8  <= s_acc + s_lin;
                    s_old   <= s_cur;
                    s_cur   <= cs_q(11 downto 0);
                    s_fcell <= s_lcell;
                    s_f1    <= '1';
                end if;
            end if;
            v_d := signed(resize(s_sum8 & '0', 13)) - signed(resize(s_old, 13));
            v_d := signed(resize(s_old, 13)) + shift_right(v_d, 5);
            s_new   <= unsigned(v_d(11 downto 0));
            s_wcell <= s_fcell;
            s_f2    <= s_f1;
            cs_we <= s_f2;
            cs_wa <= s_wcell;
            cs_wd <= "0000" & s_new;
            -- pixel side: the cell stream, one slew across
            s_lv <= cs_q(11 downto 0);
            v_e  := signed(resize(s_lv & "0000", 17)) - signed(resize(s_h1, 17));
            v_e  := signed(resize(s_h1, 17)) + shift_right(v_e, 4);
            s_h1 <= unsigned(v_e(15 downto 0));
            -- camera offset cf = (h1 >> 6) x m << e >> 10  (h1 = 16 x the slewed cell level)
            k_p  <= s_h1(15 downto 6) * c_kcm;                  -- 10 bits of the level: no terraces
            v_w  := shift_left(resize(k_p, 26), to_integer(c_kce));
            k_cf <= v_w(25 downto 10);
            -- the zero of the mid shift: cf's running mean over the active picture (one pole, 2^21 px;
            -- black in -> 0, so the default frame has no shift), latched at each active-line end
            s_kd <= signed(resize(k_cf, 17)) - signed(resize(unsigned(k_acc(36 downto 21)), 17));
            if s_lav = '1' then k_acc <= k_acc + resize(s_kd, 38); end if;
            if s_lav = '1' and data_in.avid = '0' then c_kmid <= unsigned(k_acc(36 downto 21)); end if;
        end if;
    end process p_src;

    ---------------------------------------------------------------------------
    -- [F] OUTPUT CONDITIONING: chroma [1 2 2 2 2 2 2 2 1]/16 as two adjacent
    -- running 8-sums (8-bit chroma; the 8-back samples from a block-RAM ring;
    -- resynced to the ground on every line), luma [1 2 1]/4 at the chroma's
    -- group delay, luma 13/16 toward black, blanking gate.
    ---------------------------------------------------------------------------
    p_cd : process(clk)
    begin
        if rising_edge(clk) then
            cd_q <= cd_ram(to_integer(cd_ra));
            cd_ram(to_integer(cd_wa)) <= cd_wd;
        end if;
    end process p_cd;

    p_out : process(clk)
        variable v_sc : unsigned(13 downto 0);
        variable v_dl : unsigned(9 downto 0);
        variable v_y  : unsigned(11 downto 0);
        variable v_qu, v_qv : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            cd_wp <= cd_wp + 1;
            cd_wa <= cd_wp; cd_wd <= r_ou(9 downto 2) & r_ov(9 downto 2);
            cd_ra <= cd_wp - 5;
            s_co <= cd_q;
            v_qu := r_ou(9 downto 2) & "00"; v_qv := r_ov(9 downto 2) & "00";
            if s_hist = "00000000" then
                s_bu <= (c_gu(9 downto 2) & "00000") + 4; s_bv2 <= (c_gv(9 downto 2) & "00000") + 4;
            else
                s_bu  <= s_bu + v_qu - (s_co(15 downto 8) & "00");
                s_bv2 <= s_bv2 + v_qv - (s_co(7 downto 0) & "00");
            end if;
            s_bud <= s_bu; s_bvd <= s_bv2;
            s_yd(1) <= r_oy;
            for i in 2 to 5 loop s_yd(i) <= s_yd(i - 1); end loop;
            o1_ya <= resize(s_yd(3), 12) + resize(s_yd(5), 12) + 2;
            o1_yb <= s_yd(4);
            v_sc := resize(s_bu, 14) + s_bud;  o2_u <= v_sc(13 downto 4);
            v_sc := resize(s_bv2, 14) + s_bvd; o2_v <= v_sc(13 downto 4);
            v_y := o1_ya + shift_left(resize(o1_yb, 12), 1);
            o2_y <= v_y(11 downto 2);
            if o2_y > 64 then v_dl := o2_y - 64; else v_dl := (others => '0'); end if;
            o3_y <= o2_y - shift_right(v_dl, 3) - shift_right(v_dl, 4);
            o3_u <= o2_u; o3_v <= o2_v;
            if s_gav_sr(C_LAT - 2) = '1' then
                o4_y <= o3_y; o4_u <= o3_u; o4_v <= o3_v;
            else
                o4_y <= to_unsigned(64, 10); o4_u <= to_unsigned(512, 10); o4_v <= to_unsigned(512, 10);
            end if;
        end if;
    end process p_out;

    s_io_align_in.y       <= std_logic_vector(o4_y);
    s_io_align_in.u       <= std_logic_vector(o4_u);
    s_io_align_in.v       <= std_logic_vector(o4_v);
    s_io_align_in.hsync_n <= s_hsync_sr(C_LAT - 1);
    s_io_align_in.vsync_n <= s_vsync_sr(C_LAT - 1);
    s_io_align_in.field_n <= s_field_q;
    s_io_align_in.avid    <= s_gav_sr(C_LAT - 1);

    -- IO-align pad: video and syncs delayed together, so only the total
    -- latency changes (42 -> 44).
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

end architecture gyroid;
