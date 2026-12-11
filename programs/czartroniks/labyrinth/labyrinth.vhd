-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Labyrinth v0.1.0 -- Hardline.  Turing patterns (A. M. Turing, "The Chemical Basis of Morphogenesis", 1952):
-- the labyrinth stripes of a zebra, a fingerprint, brain coral, and their spotted cousins.  Black and white only
-- (U = V = 512): one narrow-band field cut at a threshold, every edge anti-aliased over one pixel.
--
--   F   = sum_j a_j cos(K n_j . (p - c) + phi_j)      eight plane waves of one wavelength; Free directions are
--         three pairs about the 0 / 60 / 120 degree triad plus two singles, Crystal = 90 + j 180 / N degrees
--   T   = sigma (Balance + Fine offset) + camera gain x sigma x (mean luma - luma), clamped to +-1.4 sigma
--   Fill: white where F > T;  Contour: walls of constant width along F = T;  Fine inverts (black on white)
--   AA  = 1/2 + (F - T) / |grad (F - T)| from finite differences (previous pixel, the line above)
--
--   K1  X        pans the field, +-2048 virtual px                                        (glided)
--   K2  Y        +-2048 virtual px                                                        (glided)
--   K3  Period   wavelength 32 .. 256 virtual px, exponential                             (glided)
--   K4  Balance  the threshold: leopard (black spots on white) .. stripes .. white spots   (glided)
--   K5  Drift    bipolar, centre = still: the eight phases drift at eight related rates (the maze
--                reconnects); 2^-13 .. 2^-5 cycle per field; the speed glides 1/8
--   K6  Camera   (mean - luma) adds to the threshold: a Turing-pattern halftone            (glided)
--   S7  Glide    Off = the knob value of this field, On = 1/16 of the gap per field
--   S8  Order    Free (irregular directions) / Crystal (90 + j 180 / N: quasi-crystal rosettes)
--   S9  Edge     Fill / Contour (walls of constant width along the zero lines)
--   S10 Weight   Bold (white on black, equal) / Fine (black on white: thinner stripes, thin contour lines)
--   S11 Source   Video / Osc (the shell's drifting lattice at twice the camera gain)
--   P12 GROWTH   waves present: 0 % one (straight stripes), 25 % two, 50 % three (hexagons), 100 % eight
--                                                                                         (glided)
--
-- Sections (the integer model .hardline_work/rb_labyrinth/imodel.py mirrors each one):
--   [A] TIMING AND VIRTUAL COORDINATES   timing-ID steps, vblank zone, width, generated avid, sync delay
--   [B] CONTROLS                         +-1 hold, shared glide (7 channels), switches
--   [C] FIELD SEQUENCER                  one serial multiplier; preamble + 8 wave slots -> register file;
--                                        wave tables; the camera mean (serial divider)
--   [D] LINE ENGINE + WAVES              8 phase accumulators reloaded per line, 8 half-cycle tables, sum
--   [E] SOURCE FIELD                     luma (or Osc) -> 8-px cells -> vertical one-pole (cell store) ->
--                                        two horizontal one-poles -> (mean - luma) x gain -> threshold;
--                                        the field mean by feedback
--   [F] THRESHOLD, GRADIENT, COVERAGE    E = F - T, 2-tap box, AA scale, finite differences, divider
--   [G] OUTPUT CONDITIONING              luma [1 2 1]/4, luma 13/16 toward black, blanking gate
--
-- Stage numbering (as in quasi.vhd): a register "at stage S" holds DDA pixel n at T + S + n (T = the g_start
-- clock); s_gav_sr(k) covers pixels 0 .. W - 1 at stage k + 2.  Pixels 0 .. W + 7 are rendered.  The luma is
-- at stage 23; output column j is the [1 2 1] filter centred on pixel j + 1, at stage 29.  One latency (28).

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.labyrinth_pkg.all;
use work.all;

architecture labyrinth of program_top is
    constant C_LAT : integer := 28;   -- = processing_delay_clks

    -- TOML defaults: the glides start there
    constant C_DEF_K1  : integer := 512;
    constant C_DEF_K2  : integer := 512;
    constant C_DEF_K3  : integer := 341;
    constant C_DEF_K4  : integer := 512;
    constant C_DEF_K5  : integer := 660;
    constant C_DEF_K6  : integer := 1023;
    constant C_DEF_P12 : integer := 1023;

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
    -- lines per virtual px, x 32768: 256 * 32768 / ys
    function f_scy(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(7372, 16);
            when 4          => return to_unsigned(14564, 16);
            when 8          => return to_unsigned(8738, 16);
            when 12         => return to_unsigned(17476, 16);
            when 5 | 6 | 14 => return to_unsigned(21845, 16);
            when 1 | 2 | 10 => return to_unsigned(16384, 16);
            when others     => return to_unsigned(32768, 16);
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
    -- the camera mean's loop shift: 2^k >= the 8-px cells in a field (so the loop gain is 0.66 .. 1)
    function f_mk(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0 | 8      => return to_unsigned(0, 2);    -- 480i / 576i: 2^15
            when 4 | 12     => return to_unsigned(1, 2);    -- 480p / 576p: 2^16
            when 5 | 6 | 14 | 1 | 2 | 10 => return to_unsigned(2, 2);   -- 720p, 1080i: 2^17
            when others     => return to_unsigned(3, 2);    -- 1080p: 2^18
        end case;
    end function;
    -- interlaced modes (a field line is two pixels tall): 480i, 576i, 1080i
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
    -- the luma of a coverage step: 64 + 55 cov (white 944, 779 after the 13/16 scale)
    function f_ly(c : unsigned(4 downto 0)) return unsigned is
    begin
        return resize(to_unsigned(64, 11) + resize(c * to_unsigned(55, 6), 11), 10);
    end function;

    attribute no_rw_check : boolean;

    -- [A] timing / zone / width
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_ys   : unsigned(11 downto 0) := to_unsigned(256, 12);
    signal s_xsr  : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_xs   : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_ncl2 : unsigned(10 downto 0) := to_unsigned(1080, 11);
    signal s_scy  : unsigned(15 downto 0) := to_unsigned(32768, 16);
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_zc   : unsigned(11 downto 0) := (others => '0');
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
    signal s_gav_sr   : t_bit_shift := (others => '0');   -- s_gav_sr(k): pixels 0 .. W - 1 at stage k + 2
    signal s_field_q  : std_logic := '1';
    signal s_st       : std_logic_vector(0 to 11) := (others => '0');   -- s_st(k) = g_start delayed k + 1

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
    signal s_cry, s_con, s_fine, s_src, s_il : std_logic := '0';

    -- [C] ROMs
    signal r_ex_a : unsigned(8 downto 0) := (others => '0');
    signal r_ex_q, r_exf : unsigned(15 downto 0) := (others => '0');
    signal sn_a : unsigned(9 downto 0) := (others => '0');
    signal sn_q, sn_f : unsigned(15 downto 0) := (others => '0');

    -- [C] per-field serial multiplier and scratch
    signal f_a, f_acc : unsigned(39 downto 0) := (others => '0');
    signal f_b : unsigned(15 downto 0) := (others => '0');
    signal z_sel : unsigned(3 downto 0) := (others => '0');
    signal z_pre : std_logic := '0';
    signal z_oct  : unsigned(9 downto 0) := (others => '0');
    signal z_eo   : unsigned(11 downto 0) := (others => '0');
    signal z_glo  : std_logic := '0';
    signal z_gd   : unsigned(12 downto 0) := (others => '0');
    signal z_g    : unsigned(13 downto 0) := to_unsigned(8192, 14);
    signal z_u, z_ls : unsigned(9 downto 0) := (others => '0');
    signal z_vn, z_vz : std_logic := '0';
    signal z_bm   : unsigned(12 downto 0) := (others => '0');
    signal z_bn   : std_logic := '0';
    signal z_px, z_py : unsigned(11 downto 0) := (others => '0');   -- |pan| in virtual px
    signal z_pxn, z_pyn : std_logic := '0';
    signal z_po   : unsigned(12 downto 0) := (others => '0');
    signal z_c2   : signed(15 downto 0) := (others => '0');

    -- [C] per-field constants
    signal c_k32  : unsigned(26 downto 0) := to_unsigned(33554432, 27);   -- cycles per h, Q32
    signal c_kxs  : unsigned(25 downto 0) := (others => '0');             -- cycles per pixel, Q28
    signal c_kys  : unsigned(26 downto 0) := (others => '0');             -- cycles per line, Q28
    signal c_sh   : unsigned(2 downto 0) := (others => '0');              -- AA scale: e = E2 >> sh
    signal c_hw   : unsigned(7 downto 0) := to_unsigned(15, 8);           -- contour half-width, Q2 px
    signal c_f6   : unsigned(5 downto 0) := (others => '0');              -- the fading wave's amplitude / 64
    signal c_jf   : unsigned(3 downto 0) := to_unsigned(8, 4);            -- which wave fades (8 = none)
    signal c_sig  : unsigned(9 downto 0) := to_unsigned(510, 10);         -- sigma of F
    signal c_T0   : signed(11 downto 0) := (others => '0');               -- threshold without the camera
    signal c_T0c  : signed(11 downto 0) := (others => '0');               -- the same, clamped
    signal c_Tmax : unsigned(9 downto 0) := to_unsigned(715, 10);
    signal c_cg   : unsigned(8 downto 0) := (others => '0');              -- camera gain
    signal c_mean : unsigned(8 downto 0) := (others => '0');              -- camera mean, Q1 luma
    signal c_step : unsigned(20 downto 0) := (others => '0');             -- drift speed, Q24 cycles per field
    signal c_cxn, c_cyn : std_logic := '0';
    signal c_acx, c_acy : unsigned(15 downto 0) := (others => '0');       -- |pan centre| (Q1 px, Q1 lines)
    signal c_cst  : unsigned(15 downto 0) := (others => '0');             -- crystal angle step, Q16 turns

    -- [C] per-wave scratch
    signal w_al   : unsigned(15 downto 0) := (others => '0');             -- direction, Q16 turns
    signal w_cn, w_sn, w_rn : std_logic := '0';
    signal w_cm, w_sm : unsigned(13 downto 0) := (others => '0');
    signal w_rm   : unsigned(7 downto 0) := (others => '0');
    signal w_incm : unsigned(16 downto 0) := (others => '0');
    signal w_dsm  : unsigned(21 downto 0) := (others => '0');
    signal w_phi, w_sd : unsigned(23 downto 0) := (others => '0');

    -- [C] per-field tables: the threshold by (mean - luma), and the contour half-width x |grad|
    type t_tt is array (0 to 511) of unsigned(15 downto 0);
    signal tt_ram : t_tt := (others => (others => '0'));
    attribute no_rw_check of tt_ram : signal is true;
    signal tt_q, tt_wd : unsigned(15 downto 0) := (others => '0');
    signal tt_wa, tt_i : unsigned(8 downto 0) := (others => '0');
    signal tt_we, tt_run : std_logic := '0';
    signal tt_A : signed(19 downto 0) := (others => '0');
    type t_ht is array (0 to 255) of unsigned(15 downto 0);
    signal ht_ram : t_ht := (others => (others => '0'));
    attribute no_rw_check of ht_ram : signal is true;
    signal ht_q, ht_wd : unsigned(15 downto 0) := (others => '0');
    signal ht_wa, ht_i : unsigned(7 downto 0) := (others => '0');
    signal ht_we, ht_run : std_logic := '0';
    signal ht_A : unsigned(15 downto 0) := (others => '0');

    -- [C] register file: 0..7 seed (this line), 8..15 per-line step, 16..23 per-pixel step (Q18) << 6, 24..31 phase
    type t_rf is array (0 to 255) of unsigned(31 downto 0);
    signal rf_ram : t_rf := (others => (others => '0'));
    attribute no_rw_check of rf_ram : signal is true;
    signal rf_q, rf_d : unsigned(31 downto 0) := (others => '0');
    signal rf_wd : unsigned(31 downto 0);
    signal rf_ra, rf_wa : unsigned(4 downto 0);
    signal rf_we : std_logic;
    signal z_ra, e_ra, z_wa, e_wa : unsigned(4 downto 0) := (others => '0');
    signal z_wd, e_wd, e_t : unsigned(23 downto 0) := (others => '0');
    signal z_we, e_we, z_own : std_logic := '0';

    -- [D] line engine and the 8 phase accumulators
    signal e_lc   : unsigned(6 downto 0) := (others => '1');
    signal e_zk, e_trig, e_run, e_first, l_first : std_logic := '0';
    signal e_ld, e_clr, e_stp : std_logic_vector(0 to 7) := (others => '0');
    type t_u18x8 is array (0 to 7) of unsigned(17 downto 0);
    signal a_acc, a_op : t_u18x8 := (others => (others => '0'));

    -- [D] wave tables and their fill
    type t_u8x8 is array (0 to 7) of unsigned(7 downto 0);
    signal t_q, tf_wd : t_u8x8 := (others => (others => '0'));
    signal tf_wa : unsigned(8 downto 0) := (others => '0');
    signal tf_we, tf_run : std_logic := '0';
    signal tf_c : unsigned(9 downto 0) := (others => '0');
    signal tf_m, tf_m1, tf_m2 : unsigned(7 downto 0) := (others => '0');
    signal tf_pa : unsigned(9 downto 0) := (others => '0');
    signal tf_pb, tf_pab : unsigned(11 downto 0) := (others => '0');
    signal tf_pc, tf_pc1 : unsigned(13 downto 0) := (others => '0');

    -- [D] pixel path
    signal s3_sg : std_logic_vector(0 to 7) := (others => '0');
    type t_s9x8 is array (0 to 7) of signed(8 downto 0);
    signal s4_t : t_s9x8 := (others => (others => '0'));
    type t_s10x4 is array (0 to 3) of signed(9 downto 0);
    signal s5_p : t_s10x4 := (others => (others => '0'));
    signal s6_a, s6_b : signed(10 downto 0) := (others => '0');
    signal s7_f : signed(11 downto 0) := (others => '0');

    -- [F] threshold, gradient, coverage
    signal s8_e, s9_ep : signed(12 downto 0) := (others => '0');
    signal s9_e2 : signed(13 downto 0) := (others => '0');
    signal s10_e, s11_ep : signed(13 downto 0) := (others => '0');
    signal s10_ab : unsigned(7 downto 0) := (others => '0');
    signal s11_agx, s11_agy : unsigned(7 downto 0) := (others => '0');
    signal s11_e, s12_e, s13_e : signed(12 downto 0) := (others => '0');   -- e clamped to -4096 .. 4095
    signal s13_ae : unsigned(11 downto 0) := (others => '0');                -- |e|, at most 4095
    signal s12_mx, s12_mn : unsigned(7 downto 0) := (others => '0');
    signal s13_g, s14_g, s15_g, s16_g : unsigned(7 downto 0) := (others => '0');
    signal s14_a, s15_a : signed(13 downto 0) := (others => '0');
    signal s15_hg : unsigned(12 downto 0) := (others => '0');
    signal s16_ee : signed(13 downto 0) := (others => '0');
    type t_u8x5 is array (0 to 4) of unsigned(7 downto 0);
    type t_u4x5 is array (0 to 4) of unsigned(3 downto 0);
    signal dv_r, dv_w : t_u8x5 := (others => (others => '0'));
    signal dv_q : t_u4x5 := (others => (others => '0'));
    signal dv_z, dv_f : std_logic_vector(0 to 4) := (others => '0');
    signal s22_cov : unsigned(4 downto 0) := (others => '0');
    signal s23_y : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal c8, c10 : unsigned(10 downto 0) := (others => '0');

    -- [F] e line store (the line above at every other pixel, 8 bits modulo)
    type t_ph is array (0 to 1023) of unsigned(7 downto 0);
    signal ph_ram : t_ph := (others => (others => '0'));
    attribute no_rw_check of ph_ram : signal is true;
    signal ph_q, ph_wd : unsigned(7 downto 0) := (others => '0');
    signal ph_wa : unsigned(9 downto 0) := (others => '0');
    signal ph_we : std_logic := '0';

    -- [E] source field
    signal s_ox  : unsigned(15 downto 0) := (others => '0');
    signal s_oy  : unsigned(15 downto 0) := (others => '0');
    signal s_ot  : unsigned(7 downto 0) := (others => '0');
    signal s_oxs : unsigned(8 downto 0) := to_unsigned(102, 9);
    signal s_oys : unsigned(9 downto 0) := to_unsigned(121, 10);
    signal s_osum : unsigned(7 downto 0) := (others => '0');
    type t_lb is array (0 to 255) of std_logic_vector(15 downto 0);
    signal lb : t_lb := (others => x"0000");
    attribute no_rw_check of lb : signal is true;
    signal s_lb_wa, s_lb_ra : unsigned(7 downto 0) := (others => '0');
    signal s_lb_wd : std_logic_vector(15 downto 0) := x"0000";
    signal s_lb_we : std_logic := '0';
    signal s_lb_q  : std_logic_vector(15 downto 0) := x"0000";
    signal s_wcol  : unsigned(10 downto 0) := (others => '0');
    signal s_lin   : unsigned(7 downto 0) := (others => '0');
    signal s_lav, s_f1, s_f2 : std_logic := '0';
    signal s_lc    : unsigned(2 downto 0) := (others => '0');
    signal s_lcell, s_fcell, s_wcell : unsigned(7 downto 0) := (others => '0');
    signal s_acc, s_sum8 : unsigned(10 downto 0) := (others => '0');
    signal s_cur, s_old, s_new : unsigned(11 downto 0) := (others => '0');
    signal s_lv    : unsigned(11 downto 0) := (others => '0');
    signal s_h1, s_h2 : unsigned(15 downto 0) := (others => '0');
    signal m_acc, m_lacc : signed(27 downto 0) := (others => '0');       -- sum of (cell - reference)
    signal s_mk   : unsigned(1 downto 0) := (others => '0');
    signal k_l9    : unsigned(8 downto 0) := (others => '0');
    signal k_ti    : unsigned(8 downto 0) := (others => '0');
    signal k_tp    : signed(11 downto 0) := (others => '0');

    -- [G] output conditioning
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
            r_ex_q <= C_LB_TAB(to_integer(r_ex_a));
            r_exf  <= r_ex_q;
            sn_q   <= C_LB_SIN(to_integer(sn_a));
            sn_f   <= sn_q;
        end if;
    end process p_rom;

    -- register file: the zone sequencer owns the port in the zone, the line engine afterwards
    rf_ra <= z_ra when z_own = '1' else e_ra;
    rf_we <= z_we or e_we;
    rf_wa <= e_wa when e_we = '1' else z_wa;
    rf_wd <= x"00" & e_wd when e_we = '1' else x"00" & z_wd;
    p_rf : process(clk)
    begin
        if rising_edge(clk) then
            rf_q <= rf_ram(to_integer(rf_ra));
            rf_d <= rf_q;
            if rf_we = '1' then rf_ram(to_integer(rf_wa)) <= rf_wd; end if;
        end if;
    end process p_rf;

    -- the 8 wave tables: half a cycle each, written in the vblank zone only
    g_tw : for j in 0 to 7 generate
        type t_tw is array (0 to 511) of unsigned(7 downto 0);
        signal tw_ram : t_tw := (others => (others => '0'));
        attribute no_rw_check of tw_ram : signal is true;
    begin
        p_tw : process(clk)
        begin
            if rising_edge(clk) then
                t_q(j) <= tw_ram(to_integer(a_acc(j)(16 downto 8)));
                if tf_we = '1' then tw_ram(to_integer(tf_wa)) <= tf_wd(j); end if;
            end if;
        end process p_tw;
    end generate g_tw;

    -- e line store: read at stage 8 (fabric copy at 10), written at stage 11 (even pixels), never the same address
    p_phram : process(clk)
    begin
        if rising_edge(clk) then
            ph_q <= ph_ram(to_integer(c8(10 downto 1)));
            if ph_we = '1' then ph_ram(to_integer(ph_wa)) <= ph_wd; end if;
        end if;
    end process p_phram;

    -- the per-field tables: written in the zone, read by the pixel path
    p_ttram : process(clk)
    begin
        if rising_edge(clk) then
            tt_q <= tt_ram(to_integer(k_ti));
            if tt_we = '1' then tt_ram(to_integer(tt_wa)) <= tt_wd; end if;
        end if;
    end process p_ttram;
    p_htram : process(clk)
    begin
        if rising_edge(clk) then
            ht_q <= ht_ram(to_integer(s13_g));
            if ht_we = '1' then ht_ram(to_integer(ht_wa)) <= ht_wd; end if;
        end if;
    end process p_htram;

    -- luma cell store: one 12-bit vertical-slew state per 8-pixel cell (read a cell ahead of the write)
    p_lbram : process(clk)
    begin
        if rising_edge(clk) then
            s_lb_q <= lb(to_integer(s_lb_ra));
            if s_lb_we = '1' then lb(to_integer(s_lb_wa)) <= s_lb_wd; end if;
        end if;
    end process p_lbram;

    ---------------------------------------------------------------------------
    -- [A] TIMING + [B] CONTROLS + [C] the field sequencer (one small operation
    -- per zone clock; the zone is quasi-static but timed at the pixel clock)
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
        variable v_d   : signed(10 downto 0);
        variable v_s14 : signed(13 downto 0);
        variable v_vk  : unsigned(9 downto 0);
        variable v_wv  : boolean;
        variable v_j   : unsigned(2 downto 0);
        variable v_l   : unsigned(7 downto 0);
        variable v_18  : unsigned(17 downto 0);
        variable v_24  : unsigned(23 downto 0);
        variable v_c   : signed(15 downto 0);
        variable v_tc  : unsigned(9 downto 0);
        variable v_g   : unsigned(13 downto 0);
        variable v_pr  : unsigned(13 downto 0);
        variable v_r   : unsigned(28 downto 0);
        variable v_m   : signed(10 downto 0);
        variable v_ta  : signed(19 downto 0);
    begin
        if rising_edge(clk) then
            -- [A] timing ID -> steps (decoded free-running)
            s_tid  <= registers_in(8)(3 downto 0);
            s_ys   <= f_vstep_y(s_tid);
            s_xsr  <= f_vstep_x(s_tid);
            s_ncl2 <= f_ncl2(s_tid);
            s_scy  <= f_scy(s_tid);
            s_oys  <= f_oys(s_tid);

            -- [A] vblank zone: no avid for 1024 clocks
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
                s_cry   <= registers_in(6)(1);
                s_con   <= registers_in(6)(2);
                s_fine  <= registers_in(6)(3);
                s_src   <= registers_in(6)(4);
                s_xs    <= s_xsr;
                s_mk    <= f_mk(s_tid);
                s_il    <= f_il(s_tid);
                case to_integer(s_xsr) is
                    when 4      => s_oxs <= to_unsigned(204, 9);
                    when 3      => s_oxs <= to_unsigned(153, 9);
                    when others => s_oxs <= to_unsigned(102, 9);
                end case;
            end if;
            g_wm1 <= s_w - 1;

            -- [B] shared hold + glide, five clocks per channel.  Hold: the knob moves the held value only by
            -- 2 counts or more (or to either end).  Glide On: 1/16 of the gap per field (the Drift speed 1/8),
            -- never slower than one step (1/8 count), landing exactly.  Glide Off: the held value, this field.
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
                        if z_gc = 6 then z_grun <= '0'; end if;
                        z_gc <= z_gc + 1;
                end case;
            end if;

            -- [C] serial products (16 iterations).  A slot's operands are loaded at its first step (z_pre, one
            -- clock after the decode) and the product is read 20 clocks after the decode.  Preamble slots at zc = 64 + 24 k
            -- (k = 0 .. 7); wave j runs in zc = 512 + 256 j .. + 255 with products at local steps 32 .. 160.
            v_wv := s_zone = '1' and s_zc(11 downto 8) >= 2 and s_zc(11 downto 8) <= 9;
            v_j  := resize(s_zc(11 downto 8) - 2, 3);
            v_l  := s_zc(7 downto 0);
            z_pre <= '0';
            if s_zone = '1' and s_zc(11 downto 9) = "000" then
                case to_integer(s_zc(8 downto 0)) is
                    when 64  => z_sel <= to_unsigned(0, 4); z_pre <= '1';
                    when 88  => z_sel <= to_unsigned(1, 4); z_pre <= '1';
                    when 112 => z_sel <= to_unsigned(2, 4); z_pre <= '1';
                    when 136 => z_sel <= to_unsigned(3, 4); z_pre <= '1';
                    when 160 => z_sel <= to_unsigned(4, 4); z_pre <= '1';
                    when 184 => z_sel <= to_unsigned(5, 4); z_pre <= '1';
                    when 208 => z_sel <= to_unsigned(6, 4); z_pre <= '1';
                    when 232 => z_sel <= to_unsigned(7, 4); z_pre <= '1';
                    when others => null;
                end case;
            elsif v_wv and v_l(4 downto 0) = 0 and v_l(7 downto 5) >= 1 and v_l(7 downto 5) <= 5 then
                z_sel <= '1' & v_l(7 downto 5); z_pre <= '1';
            end if;
            if z_pre = '1' then
                f_acc <= (others => '0');
                f_a <= (others => '0'); f_b <= (others => '0');
                case to_integer(z_sel) is
                    when 0  => f_a <= resize(c_k32, 40); f_b <= resize(s_xs, 16);                 -- cycles per pixel
                    when 1  => f_a <= resize(c_k32, 40); f_b <= resize(s_ys, 16);                 -- cycles per line
                    when 2  => f_a <= resize(c_sig, 40); f_b <= resize(z_bm, 16);                 -- |Balance| x sigma
                    when 3  => f_a <= resize(c_sig, 40); f_b <= resize(g_c, 16);                  -- camera gain
                    when 4  =>                                                                    -- contour wall
                        f_a <= resize(r_exf, 40);
                        case to_integer(s_xs) is
                            when 4      => f_b <= to_unsigned(369, 16);
                            when 3      => f_b <= to_unsigned(492, 16);
                            when others => f_b <= to_unsigned(737, 16);
                        end case;
                    when 5  =>                                                                    -- pan x (px)
                        f_a <= resize(z_px, 40);
                        case to_integer(s_xs) is
                            when 4      => f_b <= to_unsigned(16384, 16);
                            when 3      => f_b <= to_unsigned(21845, 16);
                            when others => f_b <= to_unsigned(32768, 16);
                        end case;
                    when 6  => f_a <= resize(z_py, 40); f_b <= s_scy;                             -- pan y (lines)
                    when 7  => f_a <= resize(r_exf, 40); f_b <= resize(z_g(9 downto 0), 16);      -- crystal step
                    when 9  => f_a <= resize(c_kxs, 40); f_b <= resize(w_cm, 16);                 -- per-pixel step
                    when 10 => f_a <= resize(c_kys, 40); f_b <= resize(w_sm, 16);                 -- per-line step
                    when 11 => f_a <= resize(w_incm, 40); f_b <= c_acx;                           -- x offset of the centre
                    when 12 => f_a <= resize(w_dsm, 40); f_b <= c_acy;                            -- y offset of the centre
                    when others => f_a <= resize(c_step, 40); f_b <= resize(w_rm, 16);            -- drift step
                end case;
            else
                if f_b(0) = '1' then f_acc <= f_acc + f_a; end if;
                f_a <= f_a(38 downto 0) & '0';
                f_b <= '0' & f_b(15 downto 1);
            end if;

            -- the preamble
            if s_zone = '1' and s_zc(11 downto 9) = "000" then
                case to_integer(s_zc(8 downto 0)) is
                    when 48 =>                        -- growth, octaves, drift decode
                        if g_w > 4096 then z_glo <= '0'; else z_glo <= '1'; end if;
                        z_gd <= g_w - 4096;
                        z_oct <= resize(g_p(12 downto 4), 10) + resize(g_p(12 downto 5), 10);
                        v_vk := g_v(12 downto 3);
                        z_vn <= not v_vk(9);
                        if v_vk(9) = '1' then z_u <= '0' & v_vk(8 downto 0);
                        else z_u <= '0' & (not v_vk(8 downto 0)); end if;
                        v_s14 := signed(resize(g_f, 14)) - to_signed(4096, 14);     -- Balance
                        z_bn <= v_s14(13);
                        if v_s14(13) = '1' then z_bm <= unsigned(-v_s14(12 downto 0)); else z_bm <= unsigned(v_s14(12 downto 0)); end if;
                    when 49 =>
                        if z_glo = '1' then z_g <= to_unsigned(1024, 14) + resize(g_w(12 downto 1), 14);
                        else z_g <= to_unsigned(3072, 14) + resize(z_gd, 14); end if;
                        z_eo <= to_unsigned(0, 12) - resize(z_oct, 12);
                        if z_u < 24 then z_vz <= '1'; else z_vz <= '0'; end if;
                        z_u <= z_u - 24;
                        v_s14 := signed(resize(g_x, 14)) - to_signed(4096, 14);     -- pan x: 1/2 count = 1 virtual px
                        z_pxn <= v_s14(13);
                        if v_s14(13) = '1' then v_s14 := -v_s14; end if;
                        z_px <= unsigned(v_s14(12 downto 1));
                    when 50 =>
                        if z_glo = '0' then z_g <= z_g + resize(z_gd(12 downto 2), 14); end if;
                        z_ls <= z_u + resize(z_u(9 downto 4), 10);
                        v_s14 := signed(resize(g_y, 14)) - to_signed(4096, 14);
                        z_pyn <= v_s14(13);
                        if v_s14(13) = '1' then v_s14 := -v_s14; end if;
                        z_py <= unsigned(v_s14(12 downto 1));
                    when 51 =>
                        if z_glo = '0' then z_g <= z_g + resize(z_gd(12 downto 8), 14); end if;
                    when 52 =>
                        if z_g > 8192 then z_g <= to_unsigned(8192, 14); end if;
                    when 53 =>
                        r_ex_a <= to_unsigned(256, 9) + resize(z_g(13 downto 6), 9);
                        c_f6 <= z_g(9 downto 4);
                        c_jf <= z_g(13 downto 10);
                    when 54 => r_ex_a <= resize(z_eo(7 downto 0), 9);
                    when 56 =>
                        r_ex_a <= resize(z_ls(5 downto 0) & "00", 9);
                        c_sig <= r_exf(9 downto 0);
                    when 57 =>
                        case to_integer(z_eo(11 downto 8)) is
                            when 0      => c_k32 <= resize(r_exf & "00000000000", 27);
                            when 15     => c_k32 <= resize(r_exf & "0000000000", 27);
                            when 14     => c_k32 <= resize(r_exf & "000000000", 27);
                            when others => c_k32 <= resize(r_exf & "00000000", 27);
                        end case;
                    when 58 => c_Tmax <= c_sig + resize(c_sig(9 downto 2), 10);
                    when 59 =>
                        if z_vz = '1' then c_step <= (others => '0');
                        else c_step <= resize(r_exf(15 downto 7), 21); end if;
                    when 60 => c_Tmax <= c_Tmax + resize(c_sig(9 downto 3), 10);
                    when 61 => c_Tmax <= c_Tmax + resize(c_sig(9 downto 5), 10);
                    when 62 | 63 | 64 | 65 | 66 | 67 | 68 | 69 =>
                        if z_ls(9 downto 6) > resize(s_zc(2 downto 0) - 6, 4) then c_step <= shift_left(c_step, 1); end if;
                    when 71 => c_step <= shift_left(c_step, 3);
                    -- products
                    when 84  => c_kxs <= f_acc(29 downto 4);
                    when 108 =>
                        c_kys <= f_acc(37 downto 11);
                    when 109 =>                       -- AA scale from the line step's octave
                        if c_kys(26) = '1' then c_sh <= to_unsigned(6, 3);
                        elsif c_kys(25) = '1' then c_sh <= to_unsigned(5, 3);
                        elsif c_kys(24) = '1' then c_sh <= to_unsigned(4, 3);
                        elsif c_kys(23) = '1' then c_sh <= to_unsigned(3, 3);
                        elsif c_kys(22) = '1' then c_sh <= to_unsigned(2, 3);
                        elsif c_kys(21) = '1' then c_sh <= to_unsigned(1, 3);
                        else c_sh <= to_unsigned(0, 3); end if;
                    when 132 => c_T0 <= signed(f_acc(23 downto 12) + resize(f_acc(23 downto 14), 12));   -- x 1.25, unsigned
                    when 134 => if z_bn = '1' then c_T0 <= -c_T0; end if;
                    when 135 =>
                        if s_fine = '1' and s_con = '0' then c_T0 <= c_T0 + signed(resize(c_sig(9 downto 1), 12)); end if;
                    when 136 =>
                        if s_fine = '1' and s_con = '0' then c_T0 <= c_T0 + signed(resize(c_sig(9 downto 4), 12)); end if;
                    when 137 =>
                        if c_T0 > signed(resize(c_Tmax, 12)) then c_T0c <= signed(resize(c_Tmax, 12));
                        elsif c_T0 < -signed(resize(c_Tmax, 12)) then c_T0c <= -signed(resize(c_Tmax, 12));
                        else c_T0c <= c_T0; end if;
                    when 156 => c_cg <= f_acc(22 downto 14);
                    when 157 => if s_src = '1' then c_cg <= c_cg(7 downto 0) & '0'; end if;
                    when 158 => r_ex_a <= resize(z_oct(7 downto 0), 9);                 -- the wall's mantissa, at 161
                    when 180 =>
                        case to_integer(z_oct(9 downto 8)) is
                            when 0      => v_r := shift_right(f_acc(28 downto 0), 21);
                            when 1      => v_r := shift_right(f_acc(28 downto 0), 20);
                            when others => v_r := shift_right(f_acc(28 downto 0), 19);
                        end case;
                        if s_fine = '1' then
                            c_hw <= to_unsigned(6, 8);    -- Fine lines: 1.5 px half-width in every mode
                        else
                            c_hw <= v_r(7 downto 0);
                        end if;
                    when 204 => z_po <= f_acc(26 downto 14);
                    when 205 =>                       -- 2 npx +- the pan, Q1 px
                        case to_integer(s_xs) is
                            when 4      => v_c := to_signed(722, 16);
                            when 3      => v_c := to_signed(1282, 16);
                            when others => v_c := to_signed(1922, 16);
                        end case;
                        if z_pxn = '1' then z_c2 <= v_c - signed(resize(z_po, 16));
                        else z_c2 <= v_c + signed(resize(z_po, 16)); end if;
                    when 206 =>
                        c_cxn <= z_c2(15);
                        if z_c2(15) = '1' then c_acx <= unsigned(-z_c2); else c_acx <= unsigned(z_c2); end if;
                    when 228 => z_po <= f_acc(26 downto 14);
                    when 229 =>                       -- ncl2 -+ the pan, Q1 lines (Y up = the field up)
                        if z_pyn = '1' then z_c2 <= signed(resize(s_ncl2, 16)) + signed(resize(z_po, 16));
                        else z_c2 <= signed(resize(s_ncl2, 16)) - signed(resize(z_po, 16)); end if;
                        v_tc := resize(c_jf - 1, 10);
                        r_ex_a <= "110110" & v_tc(2 downto 0);                     -- 432 + n - 1: DD, at 233
                    when 230 =>
                        c_cyn <= z_c2(15);
                        if z_c2(15) = '1' then c_acy <= unsigned(-z_c2); else c_acy <= unsigned(z_c2); end if;
                    when 249 =>
                        v_tc := resize(c_jf - 1, 10);
                        r_ex_a <= "110101" & v_tc(2 downto 0);                     -- 424 + n - 1: DT, at 252
                    when 252 => c_cst <= r_exf - f_acc(25 downto 10);
                    -- the camera reference (the field's mean cell, Q1 luma) by feedback:
                    -- ref += sum(cell - ref) >> k, 2^k >= the cells in a field
                    when 300 =>
                        case to_integer(s_mk) is
                            when 0      => v_m := resize(shift_right(m_lacc, 15), 11);
                            when 1      => v_m := resize(shift_right(m_lacc, 16), 11);
                            when 2      => v_m := resize(shift_right(m_lacc, 17), 11);
                            when others => v_m := resize(shift_right(m_lacc, 18), 11);
                        end case;
                        v_m := signed(resize(c_mean, 11)) + v_m;
                        if v_m < 0 then c_mean <= (others => '0');
                        elsif v_m > 511 then c_mean <= (others => '1');
                        else c_mean <= unsigned(v_m(8 downto 0)); end if;
                    when others => null;
                end case;
            end if;

            -- the waves
            z_we <= '0';
            if s_zone = '1' and s_zc < 3072 then z_own <= '1'; else z_own <= '0'; end if;
            if v_wv then
                case to_integer(v_l) is
                    when 0 =>                         -- the direction (Crystal: 90 degrees + j x step)
                        r_ex_a <= "110010" & v_j;      -- 400 + j
                        if v_j = 0 then w_al <= to_unsigned(16384, 16); else w_al <= w_al + c_cst; end if;
                    when 1 => r_ex_a <= "110011" & v_j;     -- 408 + j: Free phase offset
                    when 2 => r_ex_a <= "110100" & v_j;     -- 416 + j: drift rate
                    when 3 => if s_cry = '0' then w_al <= r_exf(11 downto 0) & "0000"; end if;
                    when 4 =>                         -- the seed starts at a quarter cycle (+ the Free phase offset)
                        if s_cry = '0' then w_sd <= (r_exf(15 downto 14) + 1) & r_exf(13 downto 0) & x"00";
                        else w_sd <= to_unsigned(4194304, 24); end if;
                    when 5 => w_rm <= r_exf(7 downto 0); w_rn <= r_exf(15) xor z_vn;
                    when 6 =>                         -- cos, sin: quarter-wave ROM
                        if w_al(14) = '0' then sn_a <= not w_al(13 downto 4); else sn_a <= w_al(13 downto 4); end if;
                        w_cn <= w_al(15) xor w_al(14);
                    when 7 =>
                        if w_al(14) = '1' then sn_a <= not w_al(13 downto 4); else sn_a <= w_al(13 downto 4); end if;
                        w_sn <= w_al(15);
                    when 9  => w_cm <= sn_f(13 downto 0);
                    when 10 => w_sm <= sn_f(13 downto 0);
                    when 52 => w_incm <= f_acc(38 downto 22);              -- |per-pixel step|, Q20 cycles
                    when 53 =>                        -- the per-pixel step, Q18, stored << 6
                        v_18 := resize(w_incm(16 downto 2), 18);
                        if w_cn = '1' then v_18 := to_unsigned(0, 18) - v_18; end if;
                        z_we <= '1'; z_wa <= "10" & v_j; z_wd <= v_18 & "000000";
                    when 84 => w_dsm <= f_acc(39 downto 18);               -- |per-line step|, Q24 cycles
                    when 85 =>
                        v_24 := resize(w_dsm, 24);
                        if w_sn = '1' then v_24 := to_unsigned(0, 24) - v_24; end if;
                        z_we <= '1'; z_wa <= "01" & v_j; z_wd <= v_24;
                    when 116 | 148 | 181 =>           -- - x0, - y0, + phi on one adder
                        if v_l(0) = '1' then
                            w_sd <= f_addsub(w_sd, w_phi, '0');
                            z_we <= '1'; z_wa <= "11" & v_j; z_wd <= w_phi;
                        elsif v_l(7) = '0' then
                            w_sd <= f_addsub(w_sd, f_acc(20 downto 0) & "000", not (w_cn xor c_cxn));
                        else
                            w_sd <= f_addsub(w_sd, f_acc(24 downto 1), not (w_sn xor c_cyn));
                        end if;
                    when 176 => z_ra <= "11" & v_j;
                    when 180 => w_phi <= f_addsub(rf_d(23 downto 0), resize(f_acc(27 downto 7), 24), w_rn);
                    when 182 => z_we <= '1'; z_wa <= "00" & v_j; z_wd <= w_sd;
                    when others => null;
                end case;
            end if;

            -- [D] the wave tables (from zc 2592, after the waves have finished with the sine ROM): entry i of the
            -- half cycle = sine, 8 bits; wave j gets it whole (j below the fading wave), scaled by f6 / 64 (the
            -- fading wave) or zero (above it).  One entry per clock through a 6-step pipe.
            tf_we <= '0';
            if s_zone = '1' and s_zc = 2592 then
                tf_run <= '1'; tf_c <= (others => '0');
            elsif tf_run = '1' then
                tf_c <= tf_c + 1;
                if tf_c = 520 then tf_run <= '0'; end if;
                if tf_c(8) = '0' then sn_a <= tf_c(7 downto 0) & "01"; else sn_a <= (not tf_c(7 downto 0)) & "10"; end if;
                tf_m <= sn_f(13 downto 6);
                -- m * f6 in two steps of gated shifts
                if c_f6(0) = '1' then v_g := resize(tf_m, 14); else v_g := (others => '0'); end if;
                if c_f6(1) = '1' then tf_pa <= resize(v_g + shift_left(resize(tf_m, 14), 1), 10); else tf_pa <= v_g(9 downto 0); end if;
                if c_f6(2) = '1' then v_g := shift_left(resize(tf_m, 14), 2); else v_g := (others => '0'); end if;
                if c_f6(3) = '1' then tf_pb <= resize(v_g + shift_left(resize(tf_m, 14), 3), 12); else tf_pb <= v_g(11 downto 0); end if;
                if c_f6(4) = '1' then v_g := shift_left(resize(tf_m, 14), 4); else v_g := (others => '0'); end if;
                if c_f6(5) = '1' then tf_pc <= v_g + shift_left(resize(tf_m, 14), 5); else tf_pc <= v_g; end if;
                tf_m1 <= tf_m;
                tf_pab <= resize(tf_pa, 12) + tf_pb; tf_pc1 <= tf_pc; tf_m2 <= tf_m1;
                v_pr := resize(tf_pab, 14) + tf_pc1;
                for j in 0 to 7 loop
                    if j < to_integer(c_jf) then tf_wd(j) <= tf_m2;
                    elsif j = to_integer(c_jf) then tf_wd(j) <= v_pr(13 downto 6);
                    else tf_wd(j) <= (others => '0'); end if;
                end loop;
                v_tc := tf_c - 6;
                tf_wa <= v_tc(8 downto 0);
                if tf_c >= 6 and tf_c <= 517 then tf_we <= '1'; end if;
            end if;

            -- [C] the threshold table (zc 320 .. 831): entry i = clamp(T0 + ((i - 256) x gain) >> 4, +-Tmax), by
            -- accumulation; and the contour table (zc 320 .. 575): entry g = (half-width x g) >> 2
            tt_we <= '0'; ht_we <= '0';
            if s_zone = '1' and s_zc = 320 then
                tt_run <= '1'; tt_i <= (others => '0');
                tt_A <= shift_left(resize(c_T0, 20), 4) - shift_left(resize(signed('0' & c_cg), 20), 8);
                ht_run <= '1'; ht_i <= (others => '0'); ht_A <= (others => '0');
            else
                if tt_run = '1' then
                    v_ta := shift_right(tt_A, 4);
                    if v_ta > signed(resize(c_Tmax, 20)) then tt_wd <= resize(c_Tmax, 16);
                    elsif v_ta < -signed(resize(c_Tmax, 20)) then tt_wd <= unsigned(resize(-signed(resize(c_Tmax, 12)), 16));
                    else tt_wd <= unsigned(resize(v_ta(11 downto 0), 16)); end if;
                    tt_wa <= tt_i; tt_we <= '1';
                    tt_A <= tt_A + signed(resize(c_cg, 20));
                    tt_i <= tt_i + 1;
                    if tt_i = 511 then tt_run <= '0'; end if;
                end if;
                if ht_run = '1' then
                    ht_wd <= "00" & ht_A(15 downto 2);
                    ht_wa <= ht_i; ht_we <= '1';
                    ht_A <= ht_A + resize(c_hw, 16);
                    ht_i <= ht_i + 1;
                    if ht_i = 255 then ht_run <= '0'; end if;
                end if;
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
            s_st <= g_start & s_st(0 to 10);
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
    -- [D] LINE ENGINE.  Kicked after every line (once the tail pixels have left
    -- the accumulators) and once at the end of the zone:
    --   steps 0 .. 19   load: for each wave, clear the accumulator, add the seed
    --                   (the phase at the pre-pixel), then leave the per-pixel
    --                   step in the operand register.  The accumulators then
    --                   wait for g_start.
    --   steps 32 .. 64  advance each seed by its per-line step for the next line.
    -- Register-file data is on rf_d three steps after its address is issued.
    ---------------------------------------------------------------------------
    p_line : process(clk)
        variable v_u : unsigned(4 downto 0);
    begin
        if rising_edge(clk) then
            e_zk <= '0';
            if s_zone = '1' and s_zc = 3136 then e_zk <= '1'; end if;     -- after the field constants
            e_trig <= s_gav_sr(11) and not s_gav_sr(10);

            if e_zk = '1' then e_first <= '1'; elsif g_start = '1' then e_first <= '0'; end if;
            if g_start = '1' then l_first <= e_first; end if;

            if e_zk = '1' or e_trig = '1' then
                e_lc <= (others => '0'); e_run <= '0';
            else
                if e_lc /= 127 then e_lc <= e_lc + 1; end if;
                if g_start = '1' then e_run <= '1'; end if;
            end if;

            -- read addresses
            if e_lc(6 downto 4) = "000" then
                e_ra <= e_lc(0) & '0' & e_lc(3 downto 1);          -- seed j, step j
            elsif e_lc(1 downto 0) = "00" then
                e_ra <= "00" & e_lc(4 downto 2);                   -- seed j
            else
                e_ra <= "01" & e_lc(4 downto 2);                   -- per-line step j
            end if;

            -- load strobes: wave j's seed is on rf_d at step 2 j + 3, its step at 2 j + 4
            v_u := resize(e_lc - 2, 5);
            for j in 0 to 7 loop
                e_ld(j) <= '0'; e_clr(j) <= '0'; e_stp(j) <= '0';
                if e_lc >= 2 and e_lc <= 17 and to_integer(v_u(3 downto 1)) = j then
                    e_ld(j) <= '1';
                    e_clr(j) <= not v_u(0);
                    e_stp(j) <= v_u(0);
                end if;
            end loop;

            -- seed advance: seed j on rf_d at step 35 + 4 j, its step at 36 + 4 j, written back at 37 + 4 j
            e_we <= '0';
            if e_lc(1 downto 0) = "11" then e_t <= rf_d(23 downto 0); end if;
            if (e_lc(6 downto 5) = "01" and e_lc(1 downto 0) = "00" and e_lc(4 downto 2) /= 0) or e_lc = 64 then
                e_wd <= e_t + rf_d(23 downto 0);
                e_wa <= "00" & (e_lc(4 downto 2) - 1);
                e_we <= '1';
            end if;
        end if;
    end process p_line;

    p_acc : process(clk)
    begin
        if rising_edge(clk) then
            for j in 0 to 7 loop
                if e_ld(j) = '1' then a_op(j) <= rf_d(23 downto 6); end if;
                if e_clr(j) = '1' then
                    a_acc(j) <= (others => '0');
                elsif e_run = '1' or e_stp(j) = '1' then
                    a_acc(j) <= a_acc(j) + a_op(j);
                end if;
            end loop;
        end if;
    end process p_acc;

    ---------------------------------------------------------------------------
    -- [D] WAVES (stages 2 .. 7): accumulators (2), tables (3), signs (4),
    -- sum (5 .. 7).  [F] THRESHOLD, GRADIENT, COVERAGE (stages 8 .. 23)
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_e2 : signed(13 downto 0);
        variable v_d  : signed(14 downto 0);
        variable v_g8 : unsigned(7 downto 0);
        variable v_gx : signed(14 downto 0);
        variable v_ax : unsigned(14 downto 0);
        variable v_g  : unsigned(8 downto 0);
        variable v_t  : unsigned(8 downto 0);
        variable v_tp : signed(11 downto 0);
        variable v_c  : unsigned(4 downto 0);
        variable v_ne : signed(13 downto 0);
    begin
        if rising_edge(clk) then
            -- 3: the tables' own registers (g_tw); 4: the half-cycle sign (value = m or -m - 1)
            for j in 0 to 7 loop
                s3_sg(j) <= a_acc(j)(17);
                if s3_sg(j) = '1' then s4_t(j) <= signed('1' & (not t_q(j))); else s4_t(j) <= signed('0' & t_q(j)); end if;
            end loop;
            -- 5 .. 7: the sum of the eight
            for i in 0 to 3 loop
                s5_p(i) <= resize(s4_t(2 * i), 10) + resize(s4_t(2 * i + 1), 10);
            end loop;
            s6_a <= resize(s5_p(0), 11) + resize(s5_p(1), 11);
            s6_b <= resize(s5_p(2), 11) + resize(s5_p(3), 11);
            s7_f <= resize(s6_a, 12) + resize(s6_b, 12);
            -- 8: E = F + 4 - T (the camera's threshold inside pixels 0 .. W + 7, else the clamped T0)
            if (s_gav_sr(5) or s_gav_sr(13)) = '1' then v_tp := k_tp; else v_tp := c_T0c; end if;
            s8_e <= resize(s7_f, 13) + 4 - resize(v_tp, 13);
            -- 9: 2-tap box (one more bit, half the table noise)
            s9_ep <= s8_e;
            s9_e2 <= resize(s8_e, 14) + resize(s9_ep, 14);
            -- 10: the AA scale
            v_e2 := s9_e2;
            s10_e <= shift_right(v_e2, to_integer(c_sh));
            s10_ab <= ph_q;
            -- 11: finite differences: the previous pixel, the line above at every other pixel (held between)
            s11_ep <= s10_e;
            v_gx := resize(s10_e, 15) - resize(s11_ep, 15);
            v_ax := unsigned(abs(v_gx));
            if v_ax(14 downto 8) /= 0 then s11_agx <= (others => '1'); else s11_agx <= v_ax(7 downto 0); end if;
            -- (interlaced: half the line difference, so walls and lines keep their width in virtual px)
            if c10(0) = '0' then
                v_g8 := unsigned(s10_e(7 downto 0)) - s10_ab;
                if v_g8(7) = '1' then v_g8 := (not v_g8) + 1; end if;
                if l_first = '1' then s11_agy <= (others => '0');
                elsif s_il = '1' then s11_agy <= '0' & v_g8(7 downto 1);
                else s11_agy <= v_g8; end if;
            end if;
            ph_wd <= unsigned(s10_e(7 downto 0)); ph_wa <= c10(10 downto 1);
            ph_we <= (s_gav_sr(8) or s_gav_sr(16)) and not c10(0);
            if s10_e > 4095 then s11_e <= to_signed(4095, 13);
            elsif s10_e < -4096 then s11_e <= to_signed(-4096, 13);
            else s11_e <= s10_e(12 downto 0); end if;
            -- 12, 13: |grad| = max + min / 2, held to 2 .. 255; |e| (at most 1023)
            if s11_agx > s11_agy then s12_mx <= s11_agx; s12_mn <= s11_agy;
            else s12_mx <= s11_agy; s12_mn <= s11_agx; end if;
            s12_e <= s11_e;
            v_g := resize(s12_mx, 9) + resize(s12_mn(7 downto 1), 9);
            if v_g(8) = '1' then s13_g <= (others => '1');
            elsif v_g < 2 then s13_g <= to_unsigned(2, 8);
            else s13_g <= v_g(7 downto 0); end if;
            s13_e <= s12_e;
            v_ne := -resize(s12_e, 14);
            if s12_e(12) = '0' then s13_ae <= unsigned(s12_e(11 downto 0));
            elsif v_ne(12) = '1' then s13_ae <= (others => '1');
            else s13_ae <= unsigned(v_ne(11 downto 0)); end if;
            -- 14: Fill: e + |grad| / 2;  Contour: |grad| / 2 - |e| (the table of half-width x |grad| is read)
            if s_con = '1' then s14_a <= signed(resize(s13_g(7 downto 1), 14)) - signed(resize(s13_ae, 14));
            else s14_a <= resize(s13_e, 14) + signed(resize(s13_g(7 downto 1), 14)); end if;
            s14_g <= s13_g;
            -- 15: the table's fabric copy
            s15_hg <= ht_q(12 downto 0);
            s15_a <= s14_a; s15_g <= s14_g;
            -- 16: ee = 16 x coverage x |grad| / 16 - 1/2 (the divider's numerator)
            if s_con = '1' then s16_ee <= signed(resize(s15_hg, 14)) + resize(s15_a, 14);
            else s16_ee <= resize(s15_a, 14); end if;
            s16_g <= s15_g;
            -- 17: range tests; 18 .. 21: four quotient bits
            dv_z(0) <= s16_ee(13);
            if s16_ee >= signed(resize(s16_g, 14)) then dv_f(0) <= '1'; else dv_f(0) <= '0'; end if;
            dv_r(0) <= unsigned(s16_ee(7 downto 0));
            dv_w(0) <= s16_g;
            dv_q(0) <= (others => '0');
            for i in 1 to 4 loop
                v_t := dv_r(i - 1) & '0';
                if v_t >= resize(dv_w(i - 1), 9) then
                    dv_r(i) <= resize(v_t - resize(dv_w(i - 1), 9), 8);
                    dv_q(i) <= dv_q(i - 1)(2 downto 0) & '1';
                else
                    dv_r(i) <= v_t(7 downto 0);
                    dv_q(i) <= dv_q(i - 1)(2 downto 0) & '0';
                end if;
                dv_w(i) <= dv_w(i - 1);
                dv_z(i) <= dv_z(i - 1); dv_f(i) <= dv_f(i - 1);
            end loop;
            -- 22: coverage 0 .. 16 (Fine: inverted)
            if dv_z(4) = '1' then v_c := (others => '0');
            elsif dv_f(4) = '1' then v_c := to_unsigned(16, 5);
            else v_c := '0' & dv_q(4); end if;
            if s_fine = '1' then s22_cov <= to_unsigned(16, 5) - v_c; else s22_cov <= v_c; end if;
            -- 23: luma
            s23_y <= f_ly(s22_cov);

            -- pixel counters at stages 8 and 10 (the line store's read and write columns)
            if s_st(6) = '1' then c8 <= (others => '0'); else c8 <= c8 + 1; end if;
            if s_st(8) = '1' then c10 <= (others => '0'); else c10 <= c10 + 1; end if;
        end if;
    end process p_pix;

    ---------------------------------------------------------------------------
    -- [E] SOURCE FIELD: oscillator (2-D triangle lattice, drifting) or camera
    -- luma ((Y >> 2) - 16), averaged over 8-pixel cells, each cell slewed down
    -- the screen (one pole, 1/8 per line; the state lives in the cell store),
    -- then slewed across by two one-pole filters (1/8 per pixel).  The field's
    -- mean (of the cell sums) is accumulated for the zone's divider.  Pixel
    -- side: T = T0 + (mean - luma) x gain, clamped to +-Tmax.  All the filters
    -- decay, so none needs a resync.
    ---------------------------------------------------------------------------
    p_src : process(clk)
        variable v_l : unsigned(7 downto 0);
        variable v_s : unsigned(7 downto 0);
        variable v_d : signed(12 downto 0);
        variable v_e : signed(16 downto 0);
        variable v_m : signed(9 downto 0);
        variable v_p : unsigned(17 downto 0);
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

            -- 1: sample
            if s_src = '1' then
                s_lin <= s_osum;
            else
                v_l := unsigned(data_in.y(9 downto 2));
                if v_l > 16 then s_lin <= v_l - 16; else s_lin <= (others => '0'); end if;
            end if;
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
            -- 3: state += (cell sum * 2 - state) / 8; the field's sum of cell sums and cell count
            v_d := signed(resize(s_sum8 & '0', 13)) - signed(resize(s_old, 13));
            v_d := signed(resize(s_old, 13)) + shift_right(v_d, 3);
            s_new   <= unsigned(v_d(11 downto 0));
            s_wcell <= s_fcell;
            s_f2    <= s_f1;
            if s_zgo = '1' then
                m_lacc <= m_acc; m_acc <= (others => '0');
            elsif s_f1 = '1' then
                m_acc <= m_acc + resize(signed(resize(s_sum8(10 downto 2), 10)) - signed(resize(c_mean, 10)), 28);
            end if;
            -- 4: write
            s_lb_we <= s_f2;
            s_lb_wa <= s_wcell;
            s_lb_wd <= "0000" & std_logic_vector(s_new);

            -- pixel side: the cell stream (the line above's state), two slews across
            s_lv <= unsigned(s_lb_q(11 downto 0));
            v_e  := signed(resize(s_lv & "0000", 17)) - signed(resize(s_h1, 17));
            v_e  := signed(resize(s_h1, 17)) + shift_right(v_e, 3);
            s_h1 <= unsigned(v_e(15 downto 0));
            v_e  := signed(resize(s_h1, 17)) - signed(resize(s_h2, 17));
            v_e  := signed(resize(s_h2, 17)) + shift_right(v_e, 3);
            s_h2 <= unsigned(v_e(15 downto 0));
            -- threshold: d = reference - luma (Q1); the table holds clamp(T0 + ((d >> 1) x gain) >> 4, +-Tmax)
            k_l9 <= s_h2(15 downto 7);
            v_m := signed(resize(c_mean, 10)) - signed(resize(k_l9, 10));
            k_ti <= (not v_m(9)) & unsigned(v_m(8 downto 1));
            k_tp <= signed(tt_q(11 downto 0));
        end if;
    end process p_src;

    ---------------------------------------------------------------------------
    -- [G] OUTPUT CONDITIONING: luma [1 2 1]/4, luma 13/16 toward black, blanking
    -- gate.  Chroma is 512 on every pixel.
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_dl : unsigned(9 downto 0);
        variable v_y  : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            s_yd1 <= s23_y; s_yd2 <= s_yd1;
            s_ya <= resize(s23_y, 12) + resize(s_yd2, 12) + 2;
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

end architecture labyrinth;
