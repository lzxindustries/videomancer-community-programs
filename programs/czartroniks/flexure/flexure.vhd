-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Flexure v0.1.0 -- Hardline.  Bridget Riley's "Movement in Squares" (1961): a black and white checkerboard
-- whose columns narrow to slivers along a fold line and widen again, so the plane seems to bend over an edge
-- and roll.  Black and white only (U = V = 512).  The fold rolls slowly across the sheet (Drift).
--
--   U(x) = q x + Lq Fdev(phi(x))     the column coordinate (checker cycles; q = 1 / (2 Period))
--   phi  = (x - X0) / Lambda - drift the fold phase (fold cycles); Lq = Lambda q = checker cycles per fold
--   Fdev = F - phi, F = the integral of the fold density S (mean 1, peaked at the fold): a per-field table of
--          128 bins (half a fold; the other half mirrors) holding T = Lq Fdev at each bin start and its step E,
--          so U is exact and piecewise linear in every bin.  S = the inverse of x = u - A sin u (Sine) or the
--          drum u = R asin(x / R) (Cylinder), A from P12, blended between eight stored shapes.
--   W(y)  the row coordinate, the same per line (Both) or plain (Columns)
--   checker = stripe(U) xor stripe(W), anti-aliased from the bin's density (1 px edges); squares under 2 px
--   fade to their mean grey.  Camera: bright picture areas break the black squares into a 4 x 4 screen of
--   shrinking dots (a halftone in the sheet's own squares); Fine: the grid lines thicken instead.
--
--   K1  X       the column fold position, -960 .. +960 virtual px about 320 px left of centre   (glided)
--   K2  Y       Both: the row fold position; Columns: pans the rows +-540 px                    (glided)
--   K3  Period  square size 20 .. 320 virtual px, exponential (default 80)                     (glided)
--   K4  Folds   folds across the screen width, 0.5 .. 5, exponential (default 1)               (glided)
--   K5  Drift   bipolar, centre = still: the folds roll 2^-12 .. 2^-3 fold per field; rows -3/4 (glided speed)
--   K6  Camera  dot-screen strength: 0 = the black-input picture                                (glided)
--   S7  Glide   Off = the knob value of this field, On = 1/16 of the gap per field
--   S8  Axes    Columns / Both (the rows fold too: a pillow)
--   S9  Profile Sine (the sheet folds away at X) / Cylinder (a drum centred at X, edges half a fold off)
--   S10 Weight  Bold (the checker) / Fine (the warped grid lines, 2 px and up)
--   S11 Source  Video / Osc
--   P12 COMPRESS  A = 0.12 (a plain checker with a faint ripple) .. 0.84 (50 %) .. 0.97 (hairlines)  (glided)
--
-- Sections (the integer model .hardline_work/rb_flexure/imodel.py mirrors each one):
--   [A] TIMING AND VIRTUAL COORDINATES   timing-ID steps, vblank zone, width, generated avid, sync delay
--   [B] CONTROLS                         +-1 hold, shared glide (7 channels), switches
--   [C] FIELD SEQUENCER                  13 slots of 24 clocks; one radix-4 serial multiplier shared with [D]
--   [D] FOLD TABLE WRITER                128 bins, 26 clocks each: shape blend, T = Lq Fdev, the bin density
--   [E] LINE ENGINE                      the next line's W and row density: one row pixel through the beam
--   [F] BEAM                             phase and column DDAs, the table, U; coverage, dots, fades, luma
--   [G] SOURCE FIELD                     Osc lattice, 8-px cells, vertical one-pole, horizontal one-pole,
--                                        tone table
--   [H] OUTPUT CONDITIONING              luma [1 2 1]/4, luma 13/16 toward black, blanking gate
--
-- Timing: T = the g_start clock.  The phase DDA holds pixel i at T + 8 + i (stage 0); a register "at stage S"
-- holds pixel i at T + 8 + i + S; U is at stage 6, the luma at stage 15.  Output column j = the [1 2 1] filter centred on
-- beam pixel j + 1.  One latency (28) in every mode.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.flexure_pkg.all;
use work.all;

architecture flexure of program_top is
    constant C_LAT : integer := 28;   -- = processing_delay_clks
    constant C_S0  : integer := 6;    -- the beam starts at s_st(C_S0)

    -- TOML defaults: the glides start there
    constant C_DEF_K1  : integer := 512;
    constant C_DEF_K2  : integer := 512;
    constant C_DEF_K3  : integer := 512;
    constant C_DEF_K4  : integer := 308;
    constant C_DEF_K5  : integer := 680;
    constant C_DEF_K6  : integer := 1023;
    constant C_DEF_P12 : integer := 512;

    constant C_HWB3 : integer := 5461;   -- Fine line half-width, 1/24 cycle (Q20 >> 3)

    ---------------------------------------------------------------------------
    -- [A] timing-ID steps
    ---------------------------------------------------------------------------
    -- x step in h (half virtual px) per pixel: 1080 = 2, 720p = 3, SD = 4 (SD = the centre 1440 virtual px)
    function f_vstep_x(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0 | 4 | 8 | 12 => return to_unsigned(4, 3);
            when 5 | 6 | 14     => return to_unsigned(3, 3);
            when others         => return to_unsigned(2, 3);
        end case;
    end function;
    -- log2(virtual px per line) x 256
    function f_yoct(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(551, 10);
            when 4          => return to_unsigned(299, 10);
            when 8          => return to_unsigned(488, 10);
            when 12         => return to_unsigned(232, 10);
            when 5 | 6 | 14 => return to_unsigned(150, 10);
            when 1 | 2 | 10 => return to_unsigned(256, 10);
            when others     => return to_unsigned(0, 10);
        end case;
    end function;
    -- the camera's vertical one-pole: 1/32 per line (progressive HD), 1/16 (1080i, 480p, 576p), 1/8 (480i, 576i)
    function f_vsh(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0 | 8          => return to_unsigned(3, 3);
            when 4 | 12 | 1 | 2 | 10 => return to_unsigned(4, 3);
            when others         => return to_unsigned(5, 3);
        end case;
    end function;
    -- the Osc lattice's line step: (ys * 121) >> 8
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
    -- interlaced modes (field lines are two pixels tall): 480i, 576i, 1080i; also the rows' AA scale
    function f_il(t : std_logic_vector(3 downto 0)) return std_logic is
    begin
        case to_integer(unsigned(t)) is
            when 0 | 8 | 1 | 2 | 10 => return '1';
            when others             => return '0';
        end case;
    end function;
    function f_tri7(v : unsigned(7 downto 0)) return unsigned is
    begin
        if v(7) = '1' then return not v(6 downto 0); else return v(6 downto 0); end if;
    end function;
    -- a + b or a - b on ONE carry chain (the low column makes the carry-in)
    function f_addsub(a, b : unsigned; sub : std_logic) return unsigned is
        variable v_a, v_b, v_r : unsigned(a'length + 1 downto 0);
    begin
        v_a := '0' & a & '1';
        if sub = '1' then v_b := '0' & (not b) & '1'; else v_b := '0' & b & '0'; end if;
        v_r := v_a + v_b;
        return v_r(a'length downto 1);
    end function;
    function f_smin(a, b : signed) return signed is
    begin
        if b < a then return b; else return a; end if;
    end function;
    function f_smax(a, b : signed) return signed is
    begin
        if b > a then return b; else return a; end if;
    end function;
    -- fade weights from a density (k, rm): squares (half a cycle) and sub-cells (an eighth) over 1 .. 2 px
    function f_fq(k : unsigned(4 downto 0); rm : unsigned(4 downto 0)) return unsigned is
    begin
        if k < 18 then return to_unsigned(16, 5);
        elsif k = 18 then return resize(rm(3 downto 0), 5);
        else return to_unsigned(0, 5); end if;
    end function;
    function f_fs(k : unsigned(4 downto 0); rm : unsigned(4 downto 0)) return unsigned is
    begin
        if k < 16 then return to_unsigned(16, 5);
        elsif k = 16 then return resize(rm(3 downto 0), 5);
        else return to_unsigned(0, 5); end if;
    end function;
    -- the shapes' A x 256 by row (the drum blend follows the same curve)
    function f_arow(l : unsigned(2 downto 0)) return integer is
    begin
        case to_integer(l) is
            when 0 => return 31;  when 1 => return 128; when 2 => return 183; when 3 => return 214;
            when 4 => return 232; when 5 => return 242; when others => return 248;
        end case;
    end function;
    function f_clamp16(v : signed(8 downto 0)) return unsigned is
    begin
        if v < 0 then return to_unsigned(0, 5);
        elsif v > 16 then return to_unsigned(16, 5);
        else return unsigned(v(4 downto 0)); end if;
    end function;
    function f_umin(a, b : unsigned) return unsigned is
    begin
        if b < a then return b; else return a; end if;
    end function;

    attribute no_rw_check : boolean;

    -- [A] timing / zone / width
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_xsr  : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_xs   : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_yoct : unsigned(9 downto 0) := (others => '0');
    signal s_xoct : unsigned(8 downto 0) := (others => '0');
    signal s_ksh  : std_logic := '0';
    signal s_vsh  : unsigned(2 downto 0) := to_unsigned(5, 3);
    signal s_xl   : unsigned(9 downto 0) := to_unsigned(960, 10);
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
    signal s_st       : std_logic_vector(0 to 12) := (others => '0');   -- s_st(k) = g_start delayed k + 1

    -- [B] knobs: +-1 hold (10 bits), glide (Q3)
    signal h_x : unsigned(9 downto 0) := to_unsigned(C_DEF_K1, 10);
    signal h_y : unsigned(9 downto 0) := to_unsigned(C_DEF_K2, 10);
    signal h_p : unsigned(9 downto 0) := to_unsigned(C_DEF_K3, 10);
    signal h_f : unsigned(9 downto 0) := to_unsigned(C_DEF_K4, 10);
    signal h_c : unsigned(9 downto 0) := to_unsigned(C_DEF_K6, 10);
    signal h_w : unsigned(9 downto 0) := to_unsigned(C_DEF_P12, 10);
    signal h_v : unsigned(9 downto 0) := to_unsigned(C_DEF_K5, 10);
    signal g_x : unsigned(12 downto 0) := to_unsigned(C_DEF_K1 * 8, 13);
    signal g_y : unsigned(12 downto 0) := to_unsigned(C_DEF_K2 * 8, 13);
    signal g_p : unsigned(12 downto 0) := to_unsigned(C_DEF_K3 * 8, 13);
    signal g_f : unsigned(12 downto 0) := to_unsigned(C_DEF_K4 * 8, 13);
    signal g_c : unsigned(12 downto 0) := to_unsigned(C_DEF_K6 * 8, 13);
    signal g_w : unsigned(12 downto 0) := to_unsigned(C_DEF_P12 * 8, 13);
    signal g_v : unsigned(12 downto 0) := to_unsigned(C_DEF_K5 * 8, 13);
    signal s_gm : unsigned(12 downto 0) := (others => '0');
    signal s_gd : signed(13 downto 0) := (others => '0');
    signal s_gr, s_gh : unsigned(9 downto 0) := (others => '0');
    signal z_gp, z_gc : unsigned(2 downto 0) := (others => '0');
    signal z_grun : std_logic := '0';
    signal s_glide : std_logic := '1';
    signal s_both, s_cyl, s_fine, s_src : std_logic := '0';

    -- [C] ROM and sequencer
    signal r_ex_a : unsigned(7 downto 0) := (others => '0');
    signal r_ex_q : unsigned(15 downto 0) := (others => '0');
    signal q_run, q_go : std_logic := '0';
    signal q_j  : unsigned(3 downto 0) := (others => '0');
    signal q_ph : unsigned(4 downto 0) := (others => '0');
    signal m_a, m_acc : signed(39 downto 0) := (others => '0');       -- the shared serial multiplier
    signal m_b : unsigned(15 downto 0) := (others => '0');
    signal m_a3 : signed(39 downto 0) := (others => '0');
    signal m_st : std_logic := '0';
    signal z_sx : unsigned(23 downto 0) := (others => '0');
    signal z_sn : unsigned(3 downto 0) := (others => '0');
    signal z_vn, z_vz : std_logic := '0';
    signal z_u, z_ls : unsigned(9 downto 0) := (others => '0');
    signal c_dl, c_dr : unsigned(23 downto 0) := (others => '0');      -- drift accumulators (fold cycles, Q24)
    signal z_o    : unsigned(11 downto 0) := (others => '0');
    signal z_jz   : std_logic := '0';
    signal z_lf   : unsigned(9 downto 0) := (others => '0');
    signal z_dx   : signed(12 downto 0) := (others => '0');
    signal z_dy   : signed(12 downto 0) := (others => '0');
    signal z_yv   : unsigned(10 downto 0) := (others => '0');
    signal c_qv, c_qx, c_qy : unsigned(23 downto 0) := (others => '0');   -- checker cycles per virtual px / pixel / line (Q24)
    signal c_phx, c_psy : unsigned(23 downto 0) := (others => '0');     -- fold cycles per pixel / line (Q24)
    signal c_lq   : unsigned(15 downto 0) := (others => '0');             -- checker cycles per fold (Q8)
    signal c_sh   : unsigned(3 downto 0) := to_unsigned(4, 4);            -- table step shift
    signal c_phl, c_pst : unsigned(23 downto 0) := (others => '0');       -- fold phase at pixel 0 / line 0
    signal c_u0, c_wl0 : unsigned(23 downto 0) := (others => '0');        -- q x at pixel 0 / q y at line 0
    signal c_wl, c_cl : unsigned(2 downto 0) := (others => '0');          -- shape row (sine)
    signal c_wf, c_cf : unsigned(7 downto 0) := (others => '0');          -- shape blend
    signal c_st   : unsigned(9 downto 0) := (others => '0');              -- tone table step
    signal c_kn   : unsigned(7 downto 0) := (others => '0');              -- tone table knee
    signal q_done : std_logic := '0';

    -- [D] fold table writer
    signal sr_a : unsigned(9 downto 0) := (others => '0');
    signal sr_q, sr_f : unsigned(15 downto 0) := (others => '0');
    signal w_run, w_cy : std_logic := '0';
    signal w_e  : unsigned(7 downto 0) := (others => '0');
    signal w_ph : unsigned(5 downto 0) := (others => '0');
    signal w_l  : unsigned(2 downto 0) := (others => '0');
    signal w_f  : unsigned(7 downto 0) := (others => '0');
    signal w_slo, w_s : unsigned(15 downto 0) := (others => '0');
    signal w_ds : signed(16 downto 0) := (others => '0');
    signal w_c  : unsigned(17 downto 0) := (others => '0');
    signal w_fd : signed(18 downto 0) := (others => '0');
    signal w_ld : std_logic := '0';
    signal w_sel : unsigned(1 downto 0) := (others => '0');
    signal lz_k : unsigned(4 downto 0) := (others => '0');
    signal ls_v : unsigned(15 downto 0) := (others => '0');
    signal ls_k : unsigned(3 downto 0) := (others => '0');
    signal dr_a : unsigned(7 downto 0) := (others => '0');
    signal dr_q, dr_f : unsigned(7 downto 0) := (others => '0');
    signal c_mq : unsigned(3 downto 0) := (others => '0');
    signal w_wt : signed(25 downto 0) := (others => '0');
    signal w_wk : unsigned(4 downto 0) := (others => '0');
    signal w_wrm : unsigned(4 downto 0) := to_unsigned(16, 5);
    signal w_t, w_tp : signed(25 downto 0) := (others => '0');
    signal w_shc : unsigned(3 downto 0) := (others => '0');
    signal w_ddq : signed(13 downto 0) := (others => '0');

    signal w_dd : signed(26 downto 0) := (others => '0');
    signal lz_in : unsigned(20 downto 0) := (others => '0');
    signal w_kp, c_kq : unsigned(4 downto 0) := (others => '0');
    signal w_rmp, c_rmq : unsigned(4 downto 0) := to_unsigned(16, 5);
    signal w_done : std_logic := '0';
    type t_tb is array (0 to 127) of std_logic_vector(47 downto 0);
    signal tb : t_tb := (others => (others => '0'));
    attribute no_rw_check of tb : signal is true;
    signal tb_ra, tb_wa : unsigned(6 downto 0) := (others => '0');
    signal tb_q, tb_f, tb_wd : std_logic_vector(47 downto 0) := (others => '0');
    signal tb_we : std_logic := '0';

    -- [E] line engine
    signal le_run, le_adv, le_inj, le_injw : std_logic := '0';
    signal le_ph : unsigned(3 downto 0) := (others => '0');
    signal le_psi, le_wl : unsigned(23 downto 0) := (others => '0');
    signal w_nx  : unsigned(19 downto 0) := (others => '0');
    signal kw_nx : unsigned(4 downto 0) := (others => '0');
    signal rmw_nx : unsigned(4 downto 0) := to_unsigned(16, 5);

    -- [F] beam
    signal b_run, b_end : std_logic := '0';
    signal b_cnt, b_mm1 : unsigned(11 downto 0) := (others => '0');
    signal b_ph : unsigned(23 downto 0) := (others => '0');
    signal b_ul : unsigned(23 downto 0) := (others => '0');
    signal w_cur : unsigned(19 downto 0) := (others => '0');
    signal kw_cur : unsigned(4 downto 0) := (others => '0');
    signal rmw_cur : unsigned(4 downto 0) := to_unsigned(16, 5);
    signal x1_fr, x2_fr, x3_fr : unsigned(6 downto 0) := (others => '0');
    signal x1_sg, x2_sg, x3_sg, x4_sg, x5_sg : std_logic := '0';
    signal x4_p  : signed(21 downto 0) := (others => '0');
    signal x4_t, x5_tp, x6_u : unsigned(19 downto 0) := (others => '0');
    signal x4_k, x5_k, x6_k : unsigned(4 downto 0) := (others => '0');
    signal x4_rm, x5_rm, x6_rm : unsigned(4 downto 0) := to_unsigned(16, 5);
    signal x8_eu, x8_ew, x8_c, x9_eu, x9_ew, x9_c, x10_eu, x10_ew, x10_c, x11_c, x12_c : std_logic := '0';
    signal x8_o1u, x8_o1w : signed(16 downto 0) := (others => '0');
    signal x8_o2u, x8_o2w : unsigned(14 downto 0) := (others => '0');
    signal x8_k, x9_k, x10_k : unsigned(4 downto 0) := (others => '0');
    signal x8_kk, x8_kkw : unsigned(4 downto 0) := (others => '0');
    signal x8_rm, x9_rm, x10_rm : unsigned(4 downto 0) := to_unsigned(16, 5);
    signal x8_hi, x9_hi, x10_hi, x11_hi, x12_hi : unsigned(4 downto 0) := (others => '0');
    signal x9_t1u, x9_t1w : signed(6 downto 0) := (others => '0');
    signal x9_t2u, x9_t2w : unsigned(6 downto 0) := (others => '0');
    signal x9b_p1u, x9b_p1w : signed(12 downto 0) := (others => '0');
    signal x9b_p2u, x9b_p2w : unsigned(11 downto 0) := (others => '0');
    signal x9b_eu, x9b_ew, x9b_c : std_logic := '0';
    signal x9b_hi, x9b_k : unsigned(4 downto 0) := (others => '0');
    signal x9b_rm : unsigned(4 downto 0) := to_unsigned(16, 5);
    signal x10_pu, x10_qu, x10_ru, x10_pw, x10_qw, x10_sw, x10_tw : unsigned(4 downto 0) := (others => '0');
    signal x11_cu, x11_cw : unsigned(4 downto 0) := (others => '0');
    signal x11_fsu, x11_fsw, x11_fqu, x11_fqw : unsigned(4 downto 0) := (others => '0');
    signal x12_cov : unsigned(4 downto 0) := (others => '0');
    signal x12_fs, x12_fq : unsigned(4 downto 0) := (others => '0');
    signal x13_v1, x13_t, x14_v2 : unsigned(4 downto 0) := (others => '0');
    signal x13_f : unsigned(4 downto 0) := (others => '0');
    signal x15_y : unsigned(9 downto 0) := to_unsigned(64, 10);

    -- [G] source field
    signal s_ox  : unsigned(15 downto 0) := (others => '0');
    signal s_oy  : unsigned(15 downto 0) := (others => '0');
    signal s_ot  : unsigned(7 downto 0) := (others => '0');
    signal s_oxs : unsigned(8 downto 0) := to_unsigned(102, 9);
    signal s_oys : unsigned(9 downto 0) := to_unsigned(121, 10);
    signal s_osum : unsigned(7 downto 0) := (others => '0');
    type t_lb is array (0 to 255) of std_logic_vector(15 downto 0);
    signal lb : t_lb := (others => x"0000");
    attribute no_rw_check of lb : signal is true;
    signal s_lb_ra : unsigned(7 downto 0) := (others => '0');
    signal s_lb_q  : std_logic_vector(15 downto 0) := x"0000";
    signal s_wcol  : unsigned(10 downto 0) := (others => '0');
    signal s_lin   : unsigned(7 downto 0) := (others => '0');
    signal s_lav, s_lav1, s_lvv, s_lvvd, s_f1, s_f2, s_fl, s_seen, s_rv, s_rv1 : std_logic := '0';
    signal s_lc    : unsigned(2 downto 0) := (others => '0');
    signal s_lcell, s_fcell, s_wcell : unsigned(7 downto 0) := (others => '0');
    signal s_acc, s_sum8 : unsigned(10 downto 0) := (others => '0');
    signal s_cur, s_old, s_new : unsigned(11 downto 0) := (others => '0');
    signal s_lv    : unsigned(11 downto 0) := (others => '0');
    signal s_h1 : unsigned(15 downto 0) := (others => '0');
    type t_gt is array (0 to 255) of unsigned(12 downto 0);
    signal gt_ram : t_gt := (others => (others => '0'));
    attribute no_rw_check of gt_ram : signal is true;
    signal gt_ra, gt_i : unsigned(7 downto 0) := (others => '0');
    signal gt_q, x_hf, x_hc, gt_wd : unsigned(12 downto 0) := (others => '0');
    signal x_ha : unsigned(14 downto 0) := (others => '0');
    signal gt_run : std_logic := '0';
    signal gt_acc : unsigned(17 downto 0) := (others => '0');

    -- [H] output conditioning
    signal s_yd1, s_yd2, s_yb : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_ya : unsigned(11 downto 0) := (others => '0');
    signal s_y26, s_y27, s_y28 : unsigned(9 downto 0) := to_unsigned(64, 10);

begin

    ---------------------------------------------------------------------------
    -- ROMs and RAMs (one write statement each; registered reads)
    ---------------------------------------------------------------------------
    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            r_ex_q <= C_FX_EUP(to_integer(r_ex_a));
            sr_q   <= C_FX_SHP(to_integer(sr_a));
            sr_f   <= sr_q;
        end if;
    end process p_rom;

    -- fold table: written by [D] in the zone, read by the beam (active) and the line engine (blanking)
    p_tbram : process(clk)
    begin
        if rising_edge(clk) then
            tb_q <= tb(to_integer(tb_ra));
            if tb_we = '1' then tb(to_integer(tb_wa)) <= tb_wd; end if;
        end if;
    end process p_tbram;

    -- tone table: written in the zone, read by the source path
    p_gtram : process(clk)
    begin
        if rising_edge(clk) then
            gt_q <= gt_ram(to_integer(gt_ra));
            if gt_run = '1' then gt_ram(to_integer(gt_i)) <= gt_wd; end if;
        end if;
    end process p_gtram;

    -- camera cell store: one 12-bit vertical one-pole state per 8-pixel cell (read a cell ahead of the write)
    p_lbram : process(clk)
    begin
        if rising_edge(clk) then
            s_lb_q <= lb(to_integer(s_lb_ra));
            if s_f2 = '1' then lb(to_integer(s_wcell)) <= "0000" & std_logic_vector(s_new); end if;
        end if;
    end process p_lbram;

    ---------------------------------------------------------------------------
    -- [A] TIMING + [B] CONTROLS + [C] the field sequencer (one small operation per zone clock; the zone is
    -- quasi-static but timed at the pixel clock)
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
        variable v_d   : signed(10 downto 0);
        variable v_s14 : signed(13 downto 0);
        variable v_m   : signed(21 downto 0);
        variable v_vk  : unsigned(9 downto 0);
        variable v_pl  : unsigned(15 downto 0);
        variable v_y13 : signed(12 downto 0);
    begin
        if rising_edge(clk) then
            -- [A] timing ID -> steps (decoded free-running)
            s_tid <= registers_in(8)(3 downto 0);
            s_xsr <= f_vstep_x(s_tid);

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
                s_both  <= registers_in(6)(1);
                s_cyl   <= registers_in(6)(2);
                s_fine  <= registers_in(6)(3);
                s_src   <= registers_in(6)(4);
                s_xs    <= s_xsr;
                s_yoct  <= f_yoct(s_tid);
                s_ksh   <= f_il(s_tid);
                s_vsh   <= f_vsh(s_tid);
                case to_integer(s_xsr) is
                    when 4      => s_oxs <= to_unsigned(204, 9); s_xoct <= to_unsigned(256, 9); s_xl <= to_unsigned(720, 10);
                    when 3      => s_oxs <= to_unsigned(153, 9); s_xoct <= to_unsigned(150, 9); s_xl <= to_unsigned(960, 10);
                    when others => s_oxs <= to_unsigned(102, 9); s_xoct <= to_unsigned(0, 9);   s_xl <= to_unsigned(960, 10);
                end case;
            end if;
            g_wm1 <= s_w - 1;
            b_mm1 <= s_w + 7;
            s_oys <= f_oys(s_tid);

            -- [B] shared hold + glide, five clocks per channel.  Hold: the knob moves the held value only by
            -- 2 counts or more (or to either end).  Glide On: 1/16 of the gap per field (the Drift speed 1/8),
            -- never slower than one step (1/8 count), landing exactly.  Glide Off: the held value, this field.
            q_go <= '0';
            if s_zgo = '1' then
                z_gp <= "000"; z_gc <= "000"; z_grun <= '1';
            elsif z_grun = '1' then
                case to_integer(z_gp) is
                    when 0 =>
                        case to_integer(z_gc) is
                            when 0      => s_gm <= g_x; s_gh <= h_x; s_gr <= unsigned(registers_in(0));
                            when 1      => s_gm <= g_y; s_gh <= h_y; s_gr <= unsigned(registers_in(1));
                            when 2      => s_gm <= g_p; s_gh <= h_p; s_gr <= unsigned(registers_in(2));
                            when 3      => s_gm <= g_f; s_gh <= h_f; s_gr <= unsigned(registers_in(3));
                            when 4      => s_gm <= g_c; s_gh <= h_c; s_gr <= unsigned(registers_in(5));
                            when 5      => s_gm <= g_w; s_gh <= h_w; s_gr <= unsigned(registers_in(7));
                            when others => s_gm <= g_v; s_gh <= h_v; s_gr <= unsigned(registers_in(4));
                        end case;
                        z_gp <= "001";
                    when 1 =>
                        v_d := signed(resize(s_gr, 11)) - signed(resize(s_gh, 11));
                        if s_gr = 0 or s_gr = 1023 or v_d > 1 or v_d < -1 then s_gh <= s_gr; end if;
                        z_gp <= "010";
                    when 2 =>
                        s_gd <= signed(resize(s_gh & "000", 14)) - signed(resize(s_gm, 14));
                        z_gp <= "011";
                    when 3 =>
                        if s_glide = '1' then
                            if z_gc = 6 then
                                if s_gd > 8 or s_gd < -8 then s_gd <= shift_right(s_gd, 3);
                                elsif s_gd > 0 then s_gd <= to_signed(1, 14);
                                elsif s_gd < 0 then s_gd <= to_signed(-1, 14);
                                end if;
                            else
                                if s_gd > 16 or s_gd < -16 then s_gd <= shift_right(s_gd, 4);
                                elsif s_gd > 0 then s_gd <= to_signed(1, 14);
                                elsif s_gd < 0 then s_gd <= to_signed(-1, 14);
                                end if;
                            end if;
                        end if;
                        z_gp <= "100";
                    when others =>
                        case to_integer(z_gc) is
                            when 0      => g_x <= unsigned(signed(s_gm) + s_gd(12 downto 0)); h_x <= s_gh;
                            when 1      => g_y <= unsigned(signed(s_gm) + s_gd(12 downto 0)); h_y <= s_gh;
                            when 2      => g_p <= unsigned(signed(s_gm) + s_gd(12 downto 0)); h_p <= s_gh;
                            when 3      => g_f <= unsigned(signed(s_gm) + s_gd(12 downto 0)); h_f <= s_gh;
                            when 4      => g_c <= unsigned(signed(s_gm) + s_gd(12 downto 0)); h_c <= s_gh;
                            when 5      => g_w <= unsigned(signed(s_gm) + s_gd(12 downto 0)); h_w <= s_gh;
                            when others => g_v <= unsigned(signed(s_gm) + s_gd(12 downto 0)); h_v <= s_gh;
                        end case;
                        z_gp <= "000";
                        if z_gc = 6 then z_grun <= '0'; q_go <= '1'; end if;
                        z_gc <= z_gc + 1;
                end case;
            end if;

            -- [C] the sequencer: 13 slots (q_j) of 24 clocks.  Slot 0: Drift and the small laws; slots 1 .. 7: one
            -- exponential each (ROM address at phase 1, data at 4, shifted right one place a clock, latched at
            -- 20); slots 8 .. 12: one product each on the shared multiplier (operands at 0, loaded at 1, read
            -- at 19).
            q_done <= '0';
            if q_go = '1' then
                q_run <= '1'; q_j <= (others => '0'); q_ph <= (others => '0');
            elsif q_run = '1' then
                if q_ph = 23 then
                    q_ph <= (others => '0');
                    if q_j = 12 then q_run <= '0'; q_done <= '1'; else q_j <= q_j + 1; end if;
                else
                    q_ph <= q_ph + 1;
                end if;
            end if;

            -- the serial exponent shifter
            if z_sn /= 0 then z_sx <= shift_right(z_sx, 1); z_sn <= z_sn - 1; end if;

            if q_run = '1' then
                case to_integer(q_j) is
                    when 0 =>                      -- Drift: |v - 512| (deadband 24), log speed, the accumulators
                        case to_integer(q_ph) is
                            when 1 =>
                                v_vk := g_v(12 downto 3);
                                z_vn <= not v_vk(9);
                                if v_vk(9) = '1' then z_u <= '0' & v_vk(8 downto 0);
                                else z_u <= '0' & (not v_vk(8 downto 0)); end if;
                            when 2 =>
                                if z_u < 24 then z_vz <= '1'; else z_vz <= '0'; end if;
                                z_u <= z_u - 24;
                            when 3 => z_ls <= z_u + shift_right(z_u, 4);
                            when 4 => r_ex_a <= z_ls(5 downto 0) & "00";
                            when 6 =>
                                if z_vz = '1' then z_sx <= (others => '0');
                                else z_sx <= resize(r_ex_q(15 downto 3), 24); end if;
                            when 8 | 9 | 10 | 11 | 12 | 13 | 14 | 15 =>
                                if z_ls(9 downto 6) > resize(q_ph(2 downto 0), 4) then z_sx <= shift_left(z_sx, 1); end if;
                            when 16 =>
                                c_dl <= f_addsub(c_dl, z_sx, z_vn);
                                c_dr <= f_addsub(c_dr, z_sx - shift_right(z_sx, 2), not z_vn);
                            when 17 =>                 -- tone table step and knee; the sine shape row and blend
                                if s_src = '1' then
                                    c_st <= resize(shift_right(g_c, 4), 10);
                                    c_kn <= to_unsigned(96, 8);
                                else
                                    c_st <= resize(shift_right(g_c, 4), 10) + resize(shift_right(g_c, 6), 10);
                                    c_kn <= to_unsigned(76, 8);
                                end if;
                                v_pl := shift_left(resize(g_w, 16), 2) + shift_left(resize(g_w, 16), 1);
                                c_wl <= v_pl(15 downto 13);
                                c_wf <= v_pl(12 downto 5);
                            when 18 =>                 -- folds: lf = 0.1045 x g_f (1/256 octave)
                                z_lf <= resize(shift_right(g_f, 3), 10) - resize(shift_right(g_f, 6), 10);
                            when 19 =>
                                z_lf <= z_lf - resize(shift_right(g_f, 8), 10) - resize(shift_right(g_f, 10), 10);
                            when 20 =>                 -- the column fold offset dX = 320 - XL - (gx - 4096) x 15 / 64
                                v_s14 := signed(resize(g_x, 14)) - 4096;
                                v_m := shift_left(resize(v_s14, 22), 4) - resize(v_s14, 22);
                                z_dx <= to_signed(320, 13) - signed(resize(s_xl, 13)) - resize(shift_right(v_m, 6), 13);
                            when 21 =>                 -- the row fold offset dY = -720 - (gy - 4096) x 135 / 1024; the row pan
                                v_s14 := signed(resize(g_y, 14)) - 4096;
                                v_m := shift_left(resize(v_s14, 22), 7) + shift_left(resize(v_s14, 22), 3) - resize(v_s14, 22);
                                z_dy <= to_signed(-720, 13) - resize(shift_right(v_m, 10), 13);
                                v_y13 := to_signed(540, 13) + resize(shift_right(v_m, 10), 13);
                                if s_both = '1' then z_yv <= to_unsigned(540, 11);
                                else z_yv <= unsigned(v_y13(10 downto 0)); end if;
                            when others => null;
                        end case;
                    when 1 | 2 | 3 | 4 | 5 | 6 | 7 =>
                        case to_integer(q_ph) is
                            when 0 =>                  -- the exponent, 1/256 octave: value = 2^(-o/256)
                                case to_integer(q_j) is
                                    when 1      => z_o <= to_unsigned(1362, 12) + resize(g_p(12 downto 3), 12);
                                    when 2      => z_o <= to_unsigned(1362, 12) + resize(g_p(12 downto 3), 12) - resize(s_xoct, 12);
                                    when 3      => z_o <= to_unsigned(1362, 12) + resize(g_p(12 downto 3), 12) - resize(s_yoct, 12);
                                    when 4      => z_o <= to_unsigned(3048, 12) - resize(z_lf, 12) - resize(s_xoct, 12);
                                    when 5      => z_o <= to_unsigned(3048, 12) - resize(z_lf, 12) - resize(s_yoct, 12);
                                    when 6      => z_o <= to_unsigned(362, 12) + resize(z_lf, 12) + resize(g_p(12 downto 3), 12);
                                    when others => z_o <= to_unsigned(3048, 12) - resize(z_lf, 12);
                                end case;
                            when 1 =>
                                r_ex_a <= (not z_o(7 downto 0)) + 1;
                                if z_o(7 downto 0) = 0 then z_jz <= '1'; else z_jz <= '0'; end if;
                            when 3 =>                  -- 65536 x 2^(-j/256) = EUP[256 - j] (65535 at j = 0), x 256, >> n
                                if z_jz = '1' then z_sx <= x"FFFF" & x"00"; else z_sx <= r_ex_q & x"00"; end if;
                                z_sn <= z_o(11 downto 8);
                            when 20 =>
                                case to_integer(q_j) is
                                    when 1      => c_qv <= z_sx;
                                    when 2      => c_qx <= z_sx;
                                    when 3      => c_qy <= z_sx;
                                    when 4      => c_phx <= z_sx;
                                    when 5      => c_psy <= z_sx;
                                    when 6      => c_lq <= z_sx(23 downto 8); c_sh <= to_unsigned(13, 4) - z_o(11 downto 8);
                                    when others => null;           -- Fv stays in z_sx for slots 8 and 9
                                end case;
                            when others => null;
                        end case;
                    when 8 =>
                        if q_ph = 19 then c_phl <= unsigned(m_acc(23 downto 0)) - c_dl; end if;
                    when 9 =>
                        if q_ph = 19 then c_pst <= unsigned(m_acc(23 downto 0)) - c_dr; end if;
                    when 10 =>
                        if q_ph = 19 then c_u0 <= unsigned(-m_acc(23 downto 0)); end if;
                    when 11 =>
                        if q_ph = 19 then c_wl0 <= unsigned(-m_acc(23 downto 0)); end if;
                    when others =>
                        if q_ph = 19 then
                            c_cf <= to_unsigned(f_arow(c_wl), 8) + unsigned(m_acc(15 downto 8));
                        end if;
                end case;
            end if;

            -- [A] sync delay, generated-avid and start-pulse shift registers (field_n is tied high by the
            -- core on every input, so it only gets a register)
            s_hsync_sr(0) <= data_in.hsync_n; s_vsync_sr(0) <= data_in.vsync_n;
            s_gav_sr(0) <= g_avid;
            for i in 1 to C_LAT - 1 loop
                s_hsync_sr(i) <= s_hsync_sr(i - 1); s_vsync_sr(i) <= s_vsync_sr(i - 1);
                s_gav_sr(i) <= s_gav_sr(i - 1);
            end loop;
            s_field_q <= data_in.field_n;
            s_st <= g_start & s_st(0 to 11);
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
    -- [C][D] the shared serial multiplier: signed m_a x unsigned m_b, two bits of m_b a clock (3 m_a is made
    -- in the clock after the load).  The sequencer
    -- loads it at phase 1 of a product slot; the table writer (which runs after the sequencer) on w_ld.
    ---------------------------------------------------------------------------
    p_mul : process(clk)
        variable v_p : signed(39 downto 0);
    begin
        if rising_edge(clk) then
            m_st <= '0';
            if q_run = '1' and q_ph = 1 then
                m_acc <= (others => '0'); m_st <= '1';
                case to_integer(q_j) is
                    when 8      => m_a <= resize(z_dx, 40); m_b <= z_sx(15 downto 0);             -- fold phase, column 0
                    when 9      => m_a <= resize(z_dy, 40); m_b <= z_sx(15 downto 0);             -- fold phase, line 0
                    when 10     => m_a <= signed(resize(c_qv, 40)); m_b <= resize(s_xl, 16);      -- q x at column 0
                    when 11     => m_a <= signed(resize(c_qv, 40)); m_b <= resize(z_yv, 16);      -- q y at line 0
                    when others => m_a <= to_signed(f_arow(c_wl + 1) - f_arow(c_wl), 40); m_b <= resize(c_wf, 16);  -- drum blend
                end case;
            elsif w_ld = '1' then
                m_acc <= (others => '0'); m_st <= '1';
                case to_integer(w_sel) is
                    when 0      => m_a <= resize(w_ds, 40); m_b <= resize(w_f, 16);
                    when 1      => m_a <= resize(w_fd, 40); m_b <= c_lq;
                    when others => m_a <= signed(resize(c_qx, 40)); m_b <= w_s;
                end case;
            elsif m_st = '1' then                -- 3a for the two-bit steps
                m_a3 <= m_a + (m_a(38 downto 0) & '0');
            else
                case m_b(1 downto 0) is
                    when "01"   => v_p := m_a;
                    when "10"   => v_p := m_a(38 downto 0) & '0';
                    when "11"   => v_p := m_a3;
                    when others => v_p := (others => '0');
                end case;
                m_acc <= m_acc + v_p;
                m_a <= m_a(37 downto 0) & "00";
                m_a3 <= m_a3(37 downto 0) & "00";
                m_b <= "00" & m_b(15 downto 2);
            end if;
        end if;
    end process p_mul;

    ---------------------------------------------------------------------------
    -- [D] FOLD TABLE WRITER (zone, after the sequencer): for each bin e = 0 .. 127 (one fold's first half)
    --   S = S_lo + f (S_hi - S_lo) / 256          the blended density (Q10, mean 1024)
    --   T = Lq (C - 1024 e) / 64                  Lq Fdev at the bin start (Q20 checker cycles); C = sum of S
    --   k, rm of D = q_x S / 16384                the bin's density in checker cycles per pixel (Q20), from
    --                                             the leading ones of q_x and S and a mantissa-product ROM
    -- 26 clocks a bin.  The step E = T_(e+1) - T_e is shifted right sh places a clock at a time during the
    -- next bin, which writes bin e - 1 at its phase 13; T_128 = 0 (mid-fold); bin 127 is written by bin 129.
    -- Before bin 0 the same normaliser gives (k, rm) of q_x for the plain rows.
    ---------------------------------------------------------------------------
    p_wr : process(clk)
        variable v_s18 : signed(17 downto 0);
        variable v_k   : unsigned(5 downto 0);
    begin
        if rising_edge(clk) then
            w_done <= '0';
            w_ld <= '0';
            dr_q <= C_FX_DR(to_integer(dr_a));
            dr_f <= dr_q;
            -- the step E is shifted right one place a clock, sh times
            if w_shc /= 0 then w_dd <= shift_right(w_dd, 1); w_shc <= w_shc - 1; end if;
            -- the normalisers: shift left until the leading one reaches the top (k counts down)
            if lz_in(20) = '0' and lz_k /= 0 then lz_in <= lz_in(19 downto 0) & '0'; lz_k <= lz_k - 1; end if;
            if ls_v(15) = '0' and ls_k /= 0 then ls_v <= ls_v(14 downto 0) & '0'; ls_k <= ls_k - 1; end if;
            if q_done = '1' then
                w_run <= '1'; w_e <= (others => '0'); w_ph <= (others => '0');
                w_c <= (others => '0'); w_cy <= s_cyl;
                if s_cyl = '1' then w_l <= "111"; w_f <= c_cf; else w_l <= c_wl; w_f <= c_wf; end if;
                lz_in <= resize(shift_right(c_qx, 4), 21); lz_k <= to_unsigned(20, 5);
            elsif w_run = '1' then
                if w_ph = 25 then w_ph <= (others => '0'); w_e <= w_e + 1; else w_ph <= w_ph + 1; end if;
                case to_integer(w_ph) is
                    when 0 =>
                        if w_cy = '1' then sr_a <= "111" & w_e(6 downto 0);
                        else sr_a <= w_l & w_e(6 downto 0); end if;
                    when 1 =>
                        if w_cy = '1' then sr_a <= "111" & w_e(6 downto 0);
                        else sr_a <= (w_l + 1) & w_e(6 downto 0); end if;
                    when 3 =>
                        if w_cy = '1' then w_slo <= to_unsigned(1024, 16); else w_slo <= sr_f; end if;
                    when 4 => w_ds <= signed(resize(sr_f, 17)) - signed(resize(w_slo, 17));
                    when 5 =>                  -- f x (S_hi - S_lo): loaded at 6, 3a at 7, 4 iterations
                        w_ld <= '1'; w_sel <= "00";
                    when 12 =>
                        v_s18 := signed(resize(w_slo, 18)) + resize(shift_right(m_acc, 8), 18);
                        w_s <= unsigned(v_s18(15 downto 0));
                        w_fd <= signed(resize(w_c, 19)) - signed(shift_left(resize(w_e, 19), 10));
                    when 13 =>                 -- Lq x Fd: loaded at 14, 3a at 15, 8 iterations; normalise S
                        w_ld <= '1'; w_sel <= "01";
                        ls_v <= w_s; ls_k <= to_unsigned(15, 4);
                        w_c <= w_c + resize(w_s, 18);
                        if w_e = 0 then
                            c_kq <= lz_k; c_rmq <= C_FX_RM(to_integer(lz_in(19 downto 16)));
                            c_mq <= lz_in(19 downto 16);
                        end if;
                    when 21 => dr_a <= ls_v(14 downto 11) & c_mq;
                    when 24 =>
                        if w_e >= 128 then w_t <= (others => '0');
                        else w_t <= resize(shift_right(m_acc, 6), 26); end if;
                    when 25 =>                 -- the step for bin e - 1; its T, k, rm wait for the write
                        w_dd <= resize(w_t, 27) - resize(w_tp, 27);
                        w_shc <= c_sh;
                        w_wt <= w_tp; w_wk <= w_kp; w_wrm <= w_rmp;
                        w_tp <= w_t;
                        v_k := resize(c_kq, 6) + resize(ls_k, 6) + resize(unsigned'("" & dr_f(5)), 6) - 10;
                        w_kp <= v_k(4 downto 0);
                        w_rmp <= unsigned(dr_f(4 downto 0));
                        if w_e = 129 then w_run <= '0'; w_done <= '1'; end if;
                    when others => null;
                end case;
                if w_ph = 12 then
                    if w_dd > 8191 then w_ddq <= to_signed(8191, 14);
                    elsif w_dd < -8192 then w_ddq <= to_signed(-8192, 14);
                    else w_ddq <= w_dd(13 downto 0); end if;
                end if;
            end if;
        end if;
    end process p_wr;
    tb_we <= '1' when w_run = '1' and w_ph = 13 and w_e >= 2 else '0';
    tb_wa <= w_e(6 downto 0) - 2;
    tb_wd <= "0000" & std_logic_vector(unsigned(w_wt(19 downto 0))) & std_logic_vector(w_ddq)
             & std_logic_vector(w_wk) & std_logic_vector(w_wrm);

    ---------------------------------------------------------------------------
    -- [E] LINE ENGINE: after each active line (and once in the zone, primed with line 0) it advances the
    -- row fold phase and the plain row coordinate and sends them through the beam's stages 0 .. 6 as one
    -- row pixel: U of that pixel is the next line's W (Both); its table k, rm are the row density.
    ---------------------------------------------------------------------------
    p_le : process(clk)
    begin
        if rising_edge(clk) then
            le_inj <= '0'; le_injw <= '0';
            if w_done = '1' then
                le_run <= '1'; le_adv <= '0'; le_ph <= (others => '0');
                le_psi <= c_pst; le_wl <= c_wl0;
            elsif b_end = '1' then
                le_run <= '1'; le_adv <= '1'; le_ph <= (others => '0');
            elsif le_run = '1' then
                le_ph <= le_ph + 1;
                case to_integer(le_ph) is
                    when 0 =>
                        if le_adv = '1' then le_psi <= le_psi + c_psy; le_wl <= le_wl + c_qy; end if;
                    when 1 => le_inj <= '1';      -- the beam's phase register takes psi (stage 0 at phase 3)
                    when 6 => le_injw <= '1';     -- its plain coordinate takes the row's (stage 5 at phase 8)
                    when 9 =>                     -- stage 6: W
                        if s_both = '1' then
                            w_nx <= x6_u; kw_nx <= x6_k + ("0000" & s_ksh); rmw_nx <= x6_rm;
                        else
                            w_nx <= le_wl(23 downto 4); kw_nx <= c_kq + ("0000" & s_ksh); rmw_nx <= c_rmq;
                        end if;
                        le_run <= '0';
                    when others => null;
                end case;
            end if;
        end if;
    end process p_le;

    ---------------------------------------------------------------------------
    -- [F] BEAM: the fold phase DDA (stage 0), the table (stages 1 .. 3), U (stage 6), the coverage
    -- (stages 7 .. 14) and the luma (stage 15).  In the blanking the line engine sends one row pixel through
    -- stages 0 .. 6.
    ---------------------------------------------------------------------------
    p_beam : process(clk)
        variable v_b   : unsigned(7 downto 0);
        variable v_fr  : unsigned(5 downto 0);
        variable v_idx : unsigned(6 downto 0);
        variable v_ps  : signed(25 downto 0);
        variable v_c   : std_logic;
        variable v_au, v_aw : unsigned(14 downto 0);
        variable v_bu, v_bw : unsigned(12 downto 0);
        variable v_oa, v_obu, v_obw : unsigned(14 downto 0);
        variable v_s17 : signed(16 downto 0);
        variable v_u15 : unsigned(14 downto 0);
        variable v_r   : signed(12 downto 0);
        variable v_ru  : unsigned(11 downto 0);
        variable v_t   : signed(10 downto 0);
        variable v_kk  : integer range 0 to 31;
    begin
        if rising_edge(clk) then
            -- stage 0: the fold phase DDA over W + 8 pixels; the line's row values are latched at its start
            b_end <= '0';
            if s_st(C_S0) = '1' then
                b_run <= '1'; b_cnt <= (others => '0');
                b_ph <= c_phl;
                w_cur <= w_nx; kw_cur <= kw_nx; rmw_cur <= rmw_nx;
            elsif b_run = '1' then
                b_ph <= b_ph + c_phx;
                b_cnt <= b_cnt + 1;
                if b_cnt = b_mm1 then b_run <= '0'; b_end <= '1'; end if;
            elsif le_inj = '1' then           -- the line engine's row pixel (in the blanking)
                b_ph <= le_psi;
            end if;
            -- the plain column coordinate q x, five clocks behind (stage 5)
            if s_st(C_S0 + 5) = '1' then b_ul <= c_u0;
            elsif le_injw = '1' then b_ul <= le_wl;
            else b_ul <= b_ul + c_qx; end if;

            -- 1: bin, mirror, interpolation weight (0 .. 64); the table address (the line engine borrows it)
            v_b := b_ph(23 downto 16); v_fr := b_ph(15 downto 10);
            x1_sg <= v_b(7);
            if v_b(7) = '1' then v_idx := not v_b(6 downto 0); x1_fr <= to_unsigned(64, 7) - resize(v_fr, 7);
            else v_idx := v_b(6 downto 0); x1_fr <= resize(v_fr, 7); end if;
            tb_ra <= v_idx;
            -- 2, 3: the table read and its fabric copy
            x2_fr <= x1_fr; x2_sg <= x1_sg;
            x3_fr <= x2_fr; x3_sg <= x2_sg;
            tb_f <= tb_q;
            -- 4: weight x step
            x4_p <= resize(signed('0' & x3_fr) * signed(tb_f(23 downto 10)), 22);
            x4_t <= unsigned(tb_f(43 downto 24));
            x4_k <= unsigned(tb_f(9 downto 5)); x4_rm <= unsigned(tb_f(4 downto 0));
            x4_sg <= x3_sg;
            -- 5: T + the scaled step (mod 1)
            if c_sh >= 6 then v_ps := shift_left(resize(x4_p, 26), to_integer(c_sh) - 6);
            else v_ps := shift_right(resize(x4_p, 26), 6 - to_integer(c_sh)); end if;
            x5_tp <= x4_t + unsigned(v_ps(19 downto 0));
            x5_k <= x4_k; x5_rm <= x4_rm; x5_sg <= x4_sg;
            -- 6: U = q x +- (T + step) (the second half of the fold mirrors)
            if x5_sg = '1' then x6_u <= b_ul(23 downto 4) - x5_tp; else x6_u <= b_ul(23 downto 4) + x5_tp; end if;
            x6_k <= x5_k; x6_rm <= x5_rm;

            -- 7: per axis (in Q20 >> 3): a = distance to the nearest square edge, b = to the nearest sub-cell edge
            -- (the dot screen is 4 x 4 per square), the edge flag (b is a square edge); the operands:
            -- Bold black cell: gap - b, gap; Bold white cell: gap + a; Fine: hw - a, a
            v_c := x6_u(19) xor w_cur(19);
            if x6_u(18) = '1' then v_au := not x6_u(17 downto 3); else v_au := x6_u(17 downto 3); end if;
            if x6_u(16) = '1' then v_bu := not x6_u(15 downto 3); else v_bu := x6_u(15 downto 3); end if;
            if w_cur(18) = '1' then v_aw := not w_cur(17 downto 3); else v_aw := w_cur(17 downto 3); end if;
            if w_cur(16) = '1' then v_bw := not w_cur(15 downto 3); else v_bw := w_cur(15 downto 3); end if;
            if x6_u(18 downto 16) = "000" or x6_u(18 downto 16) = "111" then x8_eu <= '1'; else x8_eu <= '0'; end if;
            if w_cur(18 downto 16) = "000" or w_cur(18 downto 16) = "111" then x8_ew <= '1'; else x8_ew <= '0'; end if;
            v_oa := x_ha;
            if s_fine = '1' or v_c = '1' then v_obu := v_au; v_obw := v_aw;
            else v_obu := resize(v_bu, 15); v_obw := resize(v_bw, 15); end if;
            if s_fine = '1' or v_c = '0' then
                x8_o1u <= signed(resize(v_oa, 17)) - signed(resize(v_obu, 17));
                x8_o1w <= signed(resize(v_oa, 17)) - signed(resize(v_obw, 17));
            else
                x8_o1u <= signed(resize(v_oa, 17)) + signed(resize(v_obu, 17));
                x8_o1w <= signed(resize(v_oa, 17)) + signed(resize(v_obw, 17));
            end if;
            if s_fine = '1' then x8_o2u <= v_au; x8_o2w <= v_aw;
            else x8_o2u <= resize(x_hc, 15); x8_o2w <= resize(x_hc, 15); end if;
            x8_c <= v_c; x8_hi <= x_hc(12 downto 8);
            x8_k <= x6_k; x8_rm <= x6_rm;
            if x6_k < 7 then x8_kk <= (others => '0'); else x8_kk <= x6_k - 7; end if;
            if kw_cur < 7 then x8_kkw <= (others => '0'); else x8_kkw <= kw_cur - 7; end if;

            -- 8: >> (k - 7), saturated (signed to -64 .. 63, unsigned to 127)
            v_kk := to_integer(x8_kk);
            v_s17 := shift_right(x8_o1u, v_kk);
            if v_s17 > 63 then x9_t1u <= to_signed(63, 7); elsif v_s17 < -64 then x9_t1u <= to_signed(-64, 7);
            else x9_t1u <= v_s17(6 downto 0); end if;
            v_u15 := shift_right(x8_o2u, v_kk);
            if v_u15 > 127 then x9_t2u <= to_unsigned(127, 7); else x9_t2u <= v_u15(6 downto 0); end if;
            v_kk := to_integer(x8_kkw);
            v_s17 := shift_right(x8_o1w, v_kk);
            if v_s17 > 63 then x9_t1w <= to_signed(63, 7); elsif v_s17 < -64 then x9_t1w <= to_signed(-64, 7);
            else x9_t1w <= v_s17(6 downto 0); end if;
            v_u15 := shift_right(x8_o2w, v_kk);
            if v_u15 > 127 then x9_t2w <= to_unsigned(127, 7); else x9_t2w <= v_u15(6 downto 0); end if;
            x9_eu <= x8_eu; x9_ew <= x8_ew; x9_c <= x8_c; x9_hi <= x8_hi;
            x9_k <= x8_k; x9_rm <= x8_rm;

            -- 9: x rm (the product; / 32 = 1/16 px)
            x9b_p1u <= resize(x9_t1u * signed('0' & x9_rm), 13);
            x9b_p2u <= resize(x9_t2u * x9_rm, 12);
            x9b_p1w <= resize(x9_t1w * signed('0' & rmw_cur), 13);
            x9b_p2w <= resize(x9_t2w * rmw_cur, 12);
            x9b_eu <= x9_eu; x9b_ew <= x9_ew; x9b_c <= x9_c; x9b_hi <= x9_hi;
            x9b_k <= x9_k; x9b_rm <= x9_rm;

            -- 10: per axis, in parallel: p = clamp(m1 + 8) the edge coverage, q = clamp(24 - m2) Fine's 1-px
            -- floor, r = min(2 m2, 16) a column gap's cap, s = clamp(m1 + 16) / t = min(m2, 16) a row gap's band
            v_r := shift_right(x9b_p1u, 5);
            x10_pu <= f_clamp16(resize(v_r, 9) + 8);
            v_ru := shift_right(x9b_p2u, 5);
            x10_qu <= f_clamp16(to_signed(24, 9) - signed(resize(v_ru, 9)));
            if v_ru > 8 then x10_ru <= to_unsigned(16, 5); else x10_ru <= resize(v_ru(3 downto 0) & '0', 5); end if;
            v_r := shift_right(x9b_p1w, 5);
            x10_pw <= f_clamp16(resize(v_r, 9) + 8);
            x10_sw <= f_clamp16(resize(v_r, 9) + 16);
            v_ru := shift_right(x9b_p2w, 5);
            x10_qw <= f_clamp16(to_signed(24, 9) - signed(resize(v_ru, 9)));
            if v_ru > 16 then x10_tw <= to_unsigned(16, 5); else x10_tw <= v_ru(4 downto 0); end if;
            x10_eu <= x9b_eu; x10_ew <= x9b_ew; x10_c <= x9b_c; x10_hi <= x9b_hi;
            x10_k <= x9b_k; x10_rm <= x9b_rm;

            -- 10b: per-axis coverage (0 .. 16 = white): Fine = max(p, q); a Bold black cell's internal gap: columns
            -- no wider than the gap, rows a band at least 2 px tall carrying the gap's light; else p
            if s_fine = '1' then
                if x10_qu > x10_pu then x11_cu <= x10_qu; else x11_cu <= x10_pu; end if;
                if x10_qw > x10_pw then x11_cw <= x10_qw; else x11_cw <= x10_pw; end if;
            else
                if x10_c = '0' and x10_eu = '0' then x11_cu <= f_umin(x10_pu, x10_ru); else x11_cu <= x10_pu; end if;
                if x10_c = '0' and x10_ew = '0' then x11_cw <= f_umin(x10_sw, x10_tw); else x11_cw <= x10_pw; end if;
            end if;
            x11_fqu <= f_fq(x10_k, x10_rm); x11_fqw <= f_fq(kw_cur + 1, rmw_cur);   -- rows fade an octave sooner
            x11_fsu <= f_fs(x10_k, x10_rm); x11_fsw <= f_fs(kw_cur + 1, rmw_cur);
            x11_c <= x10_c; x11_hi <= x10_hi;

            -- 12: combine: Bold white cell = the nearer black (min); Bold black cell and Fine = max
            if s_fine = '0' and x11_c = '1' then x12_cov <= f_umin(x11_cu, x11_cw);
            elsif x11_cu > x11_cw then x12_cov <= x11_cu; else x12_cov <= x11_cw; end if;
            x12_fs <= f_umin(x11_fsu, x11_fsw);
            x12_fq <= f_umin(x11_fqu, x11_fqw);
            x12_c <= x11_c; x12_hi <= x11_hi;

            -- 13: a Bold black cell whose dots are under 2 px takes its mean; the square fade's target and weight
            if s_fine = '0' and x12_c = '0' and x12_fs /= 16 then
                x13_v1 <= C_FX_MB(to_integer(x12_hi));
            else
                x13_v1 <= x12_cov;
            end if;
            if s_fine = '1' then x13_t <= C_FX_TF(to_integer(x12_hi)); x13_f <= x12_fs;
            else x13_t <= C_FX_TB(to_integer(x12_hi)); x13_f <= x12_fq; end if;

            -- 14: squares (Fine: lines) under 2 px fade to the mean grey
            v_t := signed(resize(x13_v1, 11)) - signed(resize(x13_t, 11));
            v_t := resize(shift_right(v_t * signed('0' & x13_f), 4), 11);
            v_t := v_t + signed(resize(x13_t, 11));
            x14_v2 <= unsigned(v_t(4 downto 0));

            -- 15: luma = 64 + v x 55
            x15_y <= to_unsigned(64, 10) + shift_left(resize(x14_v2, 10), 6) - shift_left(resize(x14_v2, 10), 3)
                     - resize(x14_v2, 10);
        end if;
    end process p_beam;

    ---------------------------------------------------------------------------
    -- [G] SOURCE FIELD: luma ((Y >> 2) - 16) or the Osc lattice -> 8-pixel cells -> vertical one-pole per cell
    -- in the cell store (the first line of a field loads it) -> a horizontal one-pole (1/16 per pixel, loaded
    -- at each line start; the read-ahead holds at the line's last cell) -> tone table (K6, written in the
    -- zone) = the dot gap (Q20 cycles >> 3).
    ---------------------------------------------------------------------------
    p_src : process(clk)
        variable v_l : unsigned(7 downto 0);
        variable v_s : unsigned(7 downto 0);
        variable v_d : signed(12 downto 0);
        variable v_e : signed(16 downto 0);
    begin
        if rising_edge(clk) then
            -- oscillator: 2-D triangle lattice, 640 x 540 virtual px, drifting
            if data_in.avid = '1' then
                s_ox <= s_ox + s_oxs;
            elsif s_avq = '1' then
                s_ox <= shift_left(resize(s_ot, 16), 7);                                      -- ot * 128
                s_oy <= s_oy + s_oys;
            end if;
            if s_zone = '1' and data_in.avid = '0' then   -- both phases restart from this field's drift
                s_ox <= shift_left(resize(s_ot, 16), 7);
                s_oy <= shift_left(resize(s_ot, 16), 6) + shift_left(resize(s_ot, 16), 5);   -- ot * 96
            end if;
            if s_zgo = '1' then s_ot <= s_ot + 1; end if;
            v_s := resize(f_tri7(s_ox(15 downto 8)), 8) + resize(f_tri7(s_oy(15 downto 8)), 8);
            s_osum <= v_s - shift_right(v_s, 3);

            -- 1: sample, cell counter, read the next cell's state
            if s_src = '1' then
                s_lin <= s_osum;
            else
                v_l := unsigned(data_in.y(9 downto 2));
                if v_l > 16 then s_lin <= v_l - 16; else s_lin <= (others => '0'); end if;
            end if;
            s_lav   <= data_in.avid;
            s_lc    <= s_wcol(2 downto 0);
            s_lcell <= s_wcol(10 downto 3);
            if data_in.avid = '1' and s_wcol(10 downto 3) + 1 < s_w(10 downto 3) then s_rv <= '1'; else s_rv <= '0'; end if;
            if data_in.avid = '1' then
                s_wcol  <= s_wcol + 1;
                s_lb_ra <= s_wcol(10 downto 3) + 1;
            else
                s_wcol  <= (others => '0');
                s_lb_ra <= (others => '0');
            end if;
            -- the first line of a field loads the one-pole instead of stepping it
            if s_zone = '1' and data_in.avid = '0' then
                s_fl <= '1'; s_seen <= '0';
            elsif data_in.avid = '1' and s_avq = '0' then
                if s_seen = '1' then s_fl <= '0'; end if;
                s_seen <= '1';
            end if;
            -- 2: sum eight; at the eighth, take the next cell's state (read a cell ahead)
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
            -- 3: state += (cell sum x 2 - state) >> vsh   (or = cell sum x 2 on the first line)
            v_d := signed(resize(s_sum8 & '0', 13)) - signed(resize(s_old, 13));
            v_d := signed(resize(s_old, 13)) + shift_right(v_d, to_integer(s_vsh));
            if s_fl = '1' then s_new <= s_sum8 & '0'; else s_new <= unsigned(v_d(11 downto 0)); end if;
            s_wcell <= s_fcell;
            s_f2    <= s_f1;

            -- pixel side: the cell stream (the line above's state, a cell ahead), two slews across, tone table
            s_lav1 <= s_lav; s_lvv <= s_lav1; s_lvvd <= s_lvv;
            s_rv1 <= s_rv;                                -- the read was of a cell on this line (not past its end)
            if s_rv1 = '1' then s_lv <= unsigned(s_lb_q(11 downto 0)); end if;
            if s_lvv = '1' and s_lvvd = '0' then
                s_h1 <= s_lv & "0000";
            else
                v_e  := signed(resize(s_lv & "0000", 17)) - signed(resize(s_h1, 17));
                v_e  := signed(resize(s_h1, 17)) + shift_right(v_e, 4);
                s_h1 <= unsigned(v_e(15 downto 0));
            end if;
            gt_ra <= s_h1(15 downto 8);
            x_hf  <= gt_q;
            -- the operand: Fine's line half-width max(1/24 cycle, 4 gap), or the gap
            x_hc <= x_hf;
            if s_fine = '1' and shift_left(resize(x_hf, 15), 2) > C_HWB3 then x_ha <= shift_left(resize(x_hf, 15), 2);
            elsif s_fine = '1' then x_ha <= to_unsigned(C_HWB3, 15);
            else x_ha <= resize(x_hf, 15); end if;

            -- tone table fill (zone): T(i) = min(65535, max(0, i - knee) x step)
            if q_run = '1' and q_j = 1 and q_ph = 0 then
                gt_run <= '1'; gt_i <= (others => '0'); gt_acc <= (others => '0');
            elsif gt_run = '1' then
                if gt_i >= c_kn then gt_acc <= gt_acc + resize(c_st, 18); end if;
                gt_i <= gt_i + 1;
                if gt_i = 255 then gt_run <= '0'; end if;
            end if;
        end if;
    end process p_src;

    ---------------------------------------------------------------------------
    -- [H] OUTPUT CONDITIONING: luma [1 2 1]/4, luma 13/16 toward black, blanking
    -- gate.  Chroma is 512 on every pixel.
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_dl : unsigned(9 downto 0);
        variable v_y  : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            s_yd1 <= x15_y; s_yd2 <= s_yd1;
            s_ya <= resize(x15_y, 12) + resize(s_yd2, 12) + 2;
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

    gt_wd <= to_unsigned(8191, 13) when gt_acc > 65535 else gt_acc(15 downto 3);

    data_out.y       <= std_logic_vector(s_y28);
    data_out.u       <= std_logic_vector(to_unsigned(512, 10));
    data_out.v       <= std_logic_vector(to_unsigned(512, 10));
    data_out.hsync_n <= s_hsync_sr(C_LAT - 1);
    data_out.vsync_n <= s_vsync_sr(C_LAT - 1);
    data_out.field_n <= s_field_q;
    data_out.avid    <= s_gav_sr(C_LAT - 1);

end architecture flexure;
