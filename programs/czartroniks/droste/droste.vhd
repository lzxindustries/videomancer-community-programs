-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- This file is part of Videomancer Community Programs.
-- See LICENSE file in the repository root for full license text.
--
-- droste.vhd  (Hardline set, v0.1.0 -- the Droste effect on nested square frames)
--
-- After M. C. Escher's "Print Gallery" (1956) as de Smit and Lenstra untwisted it (2003): a target of
-- square (or hexagonal) frames that contains a smaller copy of itself, wound into a spiral so that one
-- turn round the centre lands exactly k copies further in.  Black and white only (U = V = 512).
--
-- Polar chassis = Hypnos v1.1.0 by way of hardline/blaze: timing-ID virtual-1080 steps, generated avid,
-- centre glide, the log-domain polar engine (S1 .. S15), the analytic one-pixel box filter.  The field
-- is the Droste map as a shear of the log-polar plane (the spec's simpler form; the conformal map was
-- built first and cut for the fit):
--
--   lambda = log2(R / 512 virtual px)   R = max(|dx|, |dy|) (S9 Square) or r (S9 Round)
--   u'     = lambda / P + k theta + drift        P = log2 S (P12), theta in cycles, k = K4
--   v      = frac(u')                            the position inside a copy; + k per turn: seamless
--   phi    = N psi(v) + camera,  psi = (4^v - 1) / 3          N whole frames per copy (K3)
--   ink    = frac(phi) < duty ; Checker: XOR 32 rays
--   log2 w = log2 N + log2(2/3) - log2 P + log2|alpha| + 2v - log2 R_px     |alpha| = sqrt(1 + (kP ln2 / 2pi)^2)
--
-- Pipeline (stage N = N registers after s_dx; one latency, 41 clocks, in every mode):
--   S1 .. S15   |dx|, |dy| -> log2 hi, log2 lo -> log2 r, theta                       (Hypnos)
--   S16         lambda ; theta ; the AA constants minus the log2 radius
--   S17, S18    lambda / P (two products) ; k theta + drift
--   S19         v = u' + k theta + drift  (the vblank sequencer injects its own v here)
--   S20 .. S23  psi(v) (table, interpolated)          S20 .. S26  log2 w -> widen -> quantise
--   S24, S25    phi = N psi ; + camera
--   S26 .. S32  box filter (unit A: frames) ; S29 .. S32 unit B (Checker rays)
--   S33 .. S40  tone, checker XOR, luma [1 2 1] / 4, 13/16 toward black, blanking gate
--
-- Author: czartroniks

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.all;
use work.core_pkg.all;
use work.video_stream_pkg.all;
use work.droste_pkg.all;

architecture droste of program_top is
    -- Labelled knobs at program load: the firmware writes a labelled default as its label number
    -- (0 .. N-1), while a turned knob or a preset writes a 0 .. 1023 position.  A value under N is taken
    -- as the label number and replaced by the middle of that label's zone, (2k + 1) x 512 / N, so the
    -- program opens on the default the screen shows.
    function f_lbl16(v : unsigned(9 downto 0)) return unsigned is
    begin
        if v < 16 then
            case to_integer(v(3 downto 0)) is
                when 0  => return to_unsigned(32, 10);
                when 1  => return to_unsigned(96, 10);
                when 2  => return to_unsigned(160, 10);
                when 3  => return to_unsigned(224, 10);
                when 4  => return to_unsigned(288, 10);
                when 5  => return to_unsigned(352, 10);
                when 6  => return to_unsigned(416, 10);
                when 7  => return to_unsigned(480, 10);
                when 8  => return to_unsigned(544, 10);
                when 9  => return to_unsigned(608, 10);
                when 10 => return to_unsigned(672, 10);
                when 11 => return to_unsigned(736, 10);
                when 12 => return to_unsigned(800, 10);
                when 13 => return to_unsigned(864, 10);
                when 14 => return to_unsigned(928, 10);
                when others => return to_unsigned(992, 10);
            end case;
        end if;
        return v;
    end function;
    signal s_lbl2 : unsigned(9 downto 0) := (others => '0');   -- K3, label number -> zone middle
    -- IO-align pad: 3 register stages after the program's own output so the
    -- data_in -> data_out latency (41 + 3 = 44 clocks) is a multiple of 4,
    -- as the SDK requires; must match processing_delay_clks in the TOML.
    constant C_PROCESSING_DELAY_CLKS : natural := 44;
    signal s_io_align_in : t_video_stream_yuv444_30b;
    type t_io_align_pad is array (0 to 2) of t_video_stream_yuv444_30b;
    signal s_io_align_pad : t_io_align_pad;
    -- data_in -> data_out sync latency; must match processing_delay_clks in the TOML

    constant C_MID   : unsigned(9 downto 0) := to_unsigned(512, 10);
    constant C_DB    : integer := 14;                 -- centre-knob detent deadband
    constant C_GL    : integer := 4;                  -- centre glide shift (1/16 of the gap per field)
    constant C_LREF  : integer := 9 * 16384;          -- log2(512 virtual px), Q14

    -- EBR delay lines: written at stage W, read by the logic building stage C, X = C - 2 - W behind
    constant C_XH   : integer := 15 - 2 - 8;          -- log2 hi + flags      S8  -> S15
    constant C_XC   : integer := 29 - 2 - 18;         -- ray phase, 1/w       S18 -> S29
    constant C_XS   : integer := 36;                  -- syncs: aligned with S36

    constant C_SQ_END : integer := 84;

    type t_ki is array(0 to 4) of unsigned(10 downto 0);
    constant C_KC : t_ki := (to_unsigned(199, 11), to_unsigned(399, 11), to_unsigned(598, 11),
                             to_unsigned(798, 11), to_unsigned(1196, 11));

    attribute no_rw_check : boolean;

    ----------------------------------------------------------------------
    -- controls: glided knobs and the per-field terms (written in the vblank zone by the sequencer,
    -- read directly by the pixel path)
    ----------------------------------------------------------------------
    type t_gl   is array(0 to 4) of unsigned(13 downto 0);      -- K1 K2 K5 K6 P12, Q4
    signal s_gl   : t_gl := (to_unsigned(540 * 16, 14), to_unsigned(534 * 16, 14), to_unsigned(680 * 16, 14),
                             to_unsigned(1023 * 16, 14), to_unsigned(512 * 16, 14));
    signal s_gd, s_gs : signed(14 downto 0) := (others => '0');
    signal s_glide : std_logic := '1';                          -- S7
    signal s_chk, s_rnd, s_fine, s_src : std_logic := '0';      -- S8 S9 S10 S11
    signal s_first : std_logic := '1';                          -- first field: stepped knobs latch unconditionally
    signal s_fcen  : std_logic := '1';                          -- first field: the centre snaps (no glide in)
    signal s_ni    : unsigned(3 downto 0) := to_unsigned(3, 4); -- K3: N = 3 + ni
    signal s_ki    : unsigned(2 downto 0) := to_unsigned(0, 3); -- K4: k = 1 2 3 4 6

    signal s_cxs   : signed(21 downto 0) := to_signed(960 * 256, 22);   -- centre (glided), Q8
    signal s_cys   : signed(21 downto 0) := to_signed(540 * 256, 22);
    signal c_gd    : signed(21 downto 0) := (others => '0');
    signal c_sn, c_gm : std_logic := '0';
    signal s_W3, s_H3 : unsigned(11 downto 0) := (others => '0');       -- 1.5 x width / height

    signal s_sq    : unsigned(7 downto 0) := (others => '0');
    signal s_zc    : unsigned(10 downto 0) := (others => '0');          -- clocks without avid (sat. 1024)
    -- DRIFT (K5): speed per field and the accumulated copy phase (Q20 = one copy)
    signal s_vneg, s_vzero : std_logic := '1';
    signal s_av    : unsigned(9 downto 0) := (others => '0');
    signal s_u     : unsigned(9 downto 0) := (others => '0');
    signal s_ls    : unsigned(9 downto 0) := (others => '0');
    signal s_ssh   : unsigned(2 downto 0) := (others => '0');
    signal s_spd   : unsigned(24 downto 0) := (others => '0');
    signal s_dacc  : unsigned(19 downto 0) := (others => '0');
    -- the copy ratio and its derived terms
    signal s_P12   : unsigned(14 downto 0) := to_unsigned(8191, 15);    -- P = log2 S, Q12
    signal s_invP  : unsigned(13 downto 0) := to_unsigned(2048, 14);    -- 1 / P, Q12
    signal s_kap   : unsigned(12 downto 0) := to_unsigned(397, 13);     -- kappa, Q14
    signal s_lgP   : signed(11 downto 0) := (others => '0');            -- log2 P, Q6
    signal s_la    : unsigned(7 downto 0) := (others => '0');           -- log2 |alpha|, Q6
    signal s_C1    : signed(11 downto 0) := to_signed(68, 12);          -- AA constant (frames), Q6
    signal s_C2    : signed(11 downto 0) := to_signed(150, 12);         -- AA constant (rays), Q6
    signal s_g     : unsigned(7 downto 0) := (others => '0');           -- camera gain (Osc: x 2 at the product)
    -- sequencer injection into the pixel path's v register (psi table: 4^v)
    signal s_inj   : std_logic := '0';
    signal s_injv  : unsigned(15 downto 0) := (others => '0');

    -- serial multiplier (signed x 12 unsigned, 12 clocks)
    signal sm_a    : signed(27 downto 0) := (others => '0');
    signal sm_b    : unsigned(11 downto 0) := (others => '0');
    signal sm_acc  : signed(27 downto 0) := (others => '0');
    signal sm_n    : unsigned(3 downto 0) := (others => '0');
    -- serial divider (2^25 / P, 26 clocks)
    signal dv_d    : unsigned(14 downto 0) := to_unsigned(8191, 15);
    signal dv_n    : unsigned(25 downto 0) := (others => '0');
    signal dv_r    : unsigned(15 downto 0) := (others => '0');
    signal dv_q    : unsigned(15 downto 0) := (others => '0');
    signal dv_c    : unsigned(4 downto 0) := (others => '0');
    -- serial normaliser for log2 (16 bit, up to 15 clocks)
    signal lz_x    : unsigned(15 downto 0) := (others => '0');
    signal lz_n    : unsigned(3 downto 0) := (others => '0');

    -- pixel-path views of the per-field terms
    signal w_N     : unsigned(4 downto 0);

    ----------------------------------------------------------------------
    -- raster measurement + generated avid
    ----------------------------------------------------------------------
    signal s_prev_vsync : std_logic := '1';
    signal s_vs_pulse   : std_logic := '0';
    signal s_saw_avid   : std_logic := '0';
    signal s_xcnt  : unsigned(11 downto 0) := (others => '0');
    signal s_W     : unsigned(11 downto 0) := to_unsigned(720, 12);
    signal s_Wv    : std_logic := '0';
    signal s_Wp2, s_Wm2, s_xl : unsigned(11 downto 0) := (others => '0');
    signal s_xfl   : std_logic := '0';
    signal s_Wl    : unsigned(11 downto 0) := to_unsigned(720, 12);
    signal s_H     : unsigned(11 downto 0) := to_unsigned(480, 12);
    signal s_ystp  : unsigned(9 downto 0) := to_unsigned(256, 10);
    signal s_mcls  : std_logic_vector(1 downto 0) := "00";
    signal s_lacc  : unsigned(19 downto 0) := (others => '0');
    signal s_lref  : signed(19 downto 0) := to_signed(C_LREF, 20);
    signal s_avid_q, s_avid_r : std_logic := '0';
    signal s_hs_q, s_hs_r     : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_rsr   : std_logic_vector(2 downto 0) := (others => '0');
    signal g_pc    : unsigned(3 downto 0) := "1000";
    signal g_cnt   : unsigned(11 downto 0) := (others => '0');

    -- coordinate accumulators
    signal s_dx, s_dyc : signed(14 downto 0) := (others => '0');
    signal s_dyb      : signed(22 downto 0) := (others => '0');
    signal s_gav_p    : std_logic := '0';
    signal s_newframe : std_logic := '1';

    ----------------------------------------------------------------------
    -- EBR delay lines (one write, one registered read each; a read never meets the write address)
    ----------------------------------------------------------------------
    type t_dl32 is array(0 to 255) of std_logic_vector(31 downto 0);
    type t_dl16 is array(0 to 255) of std_logic_vector(15 downto 0);
    type t_dl4  is array(0 to 255) of std_logic_vector(3 downto 0);
    signal dlh  : t_dl32;      -- log2 hi + quadrant flags
    signal dlc  : t_dl16;      -- ray phase & unit B's 1/w
    signal dls  : t_dl4;       -- syncs
    attribute no_rw_check of dlh : signal is true;
    attribute no_rw_check of dlc : signal is true;
    attribute no_rw_check of dls : signal is true;
    signal s_wa : unsigned(7 downto 0) := (others => '0');
    signal dlh_q : std_logic_vector(31 downto 0) := (others => '0');
    signal dlc_q : std_logic_vector(15 downto 0) := (others => '0');
    signal dls_q, s_sy37, s_sy38, s_sy39, s_sy40 : std_logic_vector(3 downto 0) := "0110";

    ----------------------------------------------------------------------
    -- pixel pipeline
    ----------------------------------------------------------------------
    -- S1..S8: |dx|,|dy| -> hi/lo -> log2 hi, log2 lo (Q14, EBR PWL tables)
    signal s1_a, s1_b : unsigned(12 downto 0) := (others => '0');
    signal s1_dxs, s1_dys : std_logic := '0';
    signal s2_hi, s2_lo : unsigned(12 downto 0) := (others => '0');
    signal s2_sw, s2_dxs, s2_dys, s2_lz : std_logic := '0';
    signal s3_hi, s3_lo : unsigned(12 downto 0) := (others => '0');
    signal s3_mh, s3_ml : unsigned(3 downto 0) := (others => '0');
    signal s4_ih, s4_il : unsigned(7 downto 0) := (others => '0');
    signal s4_th, s4_tl, s5_th, s5_tl, s6_th, s6_tl : unsigned(3 downto 0) := (others => '0');
    signal s4_mh, s4_ml, s5_mh, s5_ml, s6_mh, s6_ml, s7_mh, s7_ml : unsigned(3 downto 0) := (others => '0');
    signal lvh_q, lsh_q, lvl_q, lsl_q : std_logic_vector(15 downto 0) := (others => '0');
    signal s6_lvh, s6_lsh, s6_lvl, s6_lsl : std_logic_vector(15 downto 0) := (others => '0');
    signal s7_lph, s7_lpl : unsigned(10 downto 0) := (others => '0');
    signal s7_lvh, s7_lvl : unsigned(13 downto 0) := (others => '0');
    signal s8_lh, s8_ll : unsigned(17 downto 0) := (others => '0');
    type t_q is array(3 to 8) of std_logic_vector(3 downto 0);    -- sw, dxs, dys, lz
    signal qsr : t_q := (others => (others => '0'));

    -- S9..S15: u = log2(hi/lo) -> g(u) = 0.5 log2(1+4^-u), atan(2^-u)
    signal s9_ua  : unsigned(17 downto 0) := (others => '0');
    signal s10_ia : unsigned(7 downto 0) := (others => '0');
    signal s10_tu, s11_tu, s12_tu : unsigned(6 downto 0) := (others => '0');
    signal ug_q, ugs_q, ua_q, uas_q : std_logic_vector(15 downto 0) := (others => '0');
    signal s12_g, s12_gs, s12_a, s12_as : std_logic_vector(15 downto 0) := (others => '0');
    signal s12_tu8 : signed(7 downto 0) := (others => '0');
    signal s13_gp  : signed(21 downto 0) := (others => '0');
    signal s13_ap  : signed(21 downto 0) := (others => '0');
    signal s13_g, s13_a : unsigned(15 downto 0) := (others => '0');
    signal s14_g   : unsigned(13 downto 0) := (others => '0');
    signal s14_a   : unsigned(15 downto 0) := (others => '0');
    signal s15_lr  : unsigned(17 downto 0) := (others => '0');   -- log2 r, Q14 (real pixels)
    signal s15_th  : unsigned(17 downto 0) := (others => '0');   -- polar angle, 2^18/turn

    -- S16..S19: the field
    signal s15_lh  : unsigned(17 downto 0) := (others => '0');   -- log2 hi, Q14 (real pixels)
    signal s16_lam : signed(19 downto 0) := (others => '0');     -- log2(radius / 512 virtual px), Q14
    signal s16_th, s17_th, s18_th : unsigned(15 downto 0) := (others => '0');   -- theta, Q16 cycles
    signal s16_a, s17_a, s18_a, s19_a : signed(11 downto 0) := (others => '0');  -- C1 - log2 radius, Q6
    signal s16_lb  : signed(11 downto 0) := (others => '0');     -- C2 - log2 r, Q6
    signal s17_uh  : signed(27 downto 0) := (others => '0');
    signal s17_ul  : signed(27 downto 0) := (others => '0');
    signal s17_kth : unsigned(15 downto 0) := (others => '0');
    signal s17_hb, s18_hb : unsigned(4 downto 0) := (others => '0');
    signal s18_u   : unsigned(15 downto 0) := (others => '0');   -- frac(lambda / P), Q16 copies
    signal s18_v0  : unsigned(15 downto 0) := (others => '0');   -- k theta + drift, Q16 copies
    signal s19_v   : unsigned(15 downto 0) := (others => '0');   -- v, Q16
    -- S20..S25: psi and the phase
    signal pv_q, ps_q, s21_pv, s21_ps : std_logic_vector(15 downto 0) := (others => '0');
    signal s20_vt, s21_vt : unsigned(7 downto 0) := (others => '0');
    signal s22_pp  : unsigned(16 downto 0) := (others => '0');
    signal s22_pv  : unsigned(15 downto 0) := (others => '0');
    signal s23_psi : unsigned(15 downto 0) := (others => '0');
    signal s24_phn : unsigned(15 downto 0) := (others => '0');
    signal s25_phi : unsigned(15 downto 0) := (others => '0');

    -- S20..S26: filter width (unit A = frames)
    signal s20_lw, s21_lg, s22_lw : signed(11 downto 0) := (others => '0');
    signal s23_h, s23_sat : std_logic := '0';
    signal s23_iw  : integer range -16 to 0 := -16;
    signal s23_ri, s24_ri, s25_ri, s26_ri, s27_ri, s28_ri, s29_ri : integer range 0 to 15 := 0;
    signal s23_rh, s24_rh, s25_rh, s26_rh, s27_rh, s28_rh, s29_rh, s30_rh : std_logic := '0';
    signal s24_w, s25_w : unsigned(15 downto 0) := (others => '1');
    signal s26_phi : unsigned(17 downto 0) := (others => '0');
    signal s26_wh, s27_wh : unsigned(14 downto 0) := (others => '0');
    signal s24_ds, s25_ds, s26_ds, s27_ds, s28_ds : unsigned(2 downto 0) := to_unsigned(4, 3);

    -- S29..S32: unit B (rays)
    signal s29b_h, s30b_h : unsigned(4 downto 0) := (others => '0');
    signal s29b_flat, s30b_flat, s31b_flat : std_logic := '0';
    signal s29b_sc : unsigned(15 downto 0) := (others => '0');
    signal s30b_e  : signed(15 downto 0) := (others => '0');
    signal s31b_d  : signed(16 downto 0) := (others => '0');
    signal s31b_sh : unsigned(3 downto 0) := (others => '0');
    signal s32b_c5 : unsigned(4 downto 0) := (others => '0');

    -- S27..S32: one-pixel box filter -> coverage 0..256
    signal s27_lo18 : unsigned(17 downto 0) := (others => '0');
    signal s27_hi  : unsigned(15 downto 0) := (others => '0');
    signal s28_k, s28_full, s29_full, s30_full, s31_full : std_logic := '0';
    signal s28_mh, s28_ml : unsigned(15 downto 0) := (others => '0');
    signal s29_n   : unsigned(15 downto 0) := (others => '0');
    signal s30_nsh : unsigned(9 downto 0) := (others => '0');
    signal s31_cp  : unsigned(10 downto 0) := (others => '0');
    signal s32_cov : unsigned(8 downto 0) := (others => '0');

    -- S33..S40: tone, checker, output conditioning
    signal s33_tone : unsigned(8 downto 0) := (others => '0');
    signal s33_c5  : unsigned(4 downto 0) := (others => '0');
    signal s34_a   : signed(15 downto 0) := (others => '0');
    signal s35_mix, s36_m, s37_m, s38_m : unsigned(8 downto 0) := (others => '0');
    signal s38_f   : unsigned(10 downto 0) := (others => '0');
    signal s39_y   : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal o_y     : unsigned(9 downto 0) := to_unsigned(64, 10);

    ----------------------------------------------------------------------
    -- source field (camera luma or the Osc lattice -> 8-px cells -> vertical slew -> two horizontal slews)
    ----------------------------------------------------------------------
    signal s_ot    : unsigned(7 downto 0) := (others => '0');
    signal s_osum  : unsigned(7 downto 0) := (others => '0');
    signal s_lin   : unsigned(7 downto 0) := (others => '0');
    signal s_lav   : std_logic := '0';
    signal s_wcol  : unsigned(10 downto 0) := (others => '0');
    signal s_lc    : unsigned(2 downto 0) := (others => '0');
    signal s_lcell, s_fcell, s_wcell : unsigned(7 downto 0) := (others => '0');
    signal s_acc   : unsigned(10 downto 0) := (others => '0');
    signal s_sum8  : unsigned(10 downto 0) := (others => '0');
    signal s_old, s_new : unsigned(11 downto 0) := (others => '0');
    signal s_f1, s_f2 : std_logic := '0';
    type t_lb is array (0 to 255) of std_logic_vector(15 downto 0);
    signal lb_ram  : t_lb := (others => (others => '0'));
    attribute no_rw_check of lb_ram : signal is true;
    signal lb_q    : std_logic_vector(15 downto 0) := (others => '0');
    signal lb_ra, lb_wa : unsigned(7 downto 0) := (others => '0');
    signal lb_wd   : std_logic_vector(15 downto 0) := (others => '0');
    signal lb_we   : std_logic := '0';
    signal s_h1, s_h2 : unsigned(15 downto 0) := (others => '0');
    signal s_cam   : unsigned(15 downto 0) := (others => '0');      -- camera phase, Q16 cycles
    signal s_sh4   : std_logic := '1';                              -- camera slews 1/16 (1080) or 1/8

    function f_sat(x : unsigned; w : integer) return unsigned is
    begin
        if x > to_unsigned(2**w - 1, x'length) then
            return to_unsigned(2**w - 1, w);
        end if;
        return resize(x, w);
    end function;

    function f_duty(c : unsigned(2 downto 0)) return unsigned is
    begin
        case to_integer(c) is
            when 0      => return to_unsigned(10923, 16);
            when 1      => return to_unsigned(11648, 16);
            when 2      => return to_unsigned(16384, 16);
            when 3      => return to_unsigned(23296, 16);
            when others => return to_unsigned(32768, 16);
        end case;
    end function;

    function f_tri7(v : unsigned(7 downto 0)) return unsigned is
    begin
        if v(7) = '1' then return not v(6 downto 0); else return v(6 downto 0); end if;
    end function;

    -- one-pole step: s + (t - s) >> sh, sh = 4 (1080) or 3 (the slews of the camera field)
    function f_slew(s, t : unsigned(15 downto 0); sh4 : std_logic) return unsigned is
        variable d, r : signed(16 downto 0);
    begin
        d := signed(resize(t, 17)) - signed(resize(s, 17));
        if sh4 = '1' then d := shift_right(d, 4); else d := shift_right(d, 3); end if;
        r := signed(resize(s, 17)) + d;
        return unsigned(r(15 downto 0));
    end function;

    -- Exact signed product a * m, radix-4 Booth on m (from Hypnos v1.0.2)
    function bmul(a : signed; m : signed) return signed is
        constant NA  : natural := a'length;
        constant NML : natural := m'length;
        constant NM  : natural := NML + (NML mod 2);
        constant NP  : natural := NA + NML;
        constant NPP : natural := NM / 2;
        type t_pp is array (0 to 7) of signed(NP - 1 downto 0);
        variable va   : signed(NA - 1 downto 0);
        variable vm   : signed(NM - 1 downto 0);
        variable me   : std_logic_vector(NM downto 0);
        variable a1, a2, mag, pp, corr : signed(NP - 1 downto 0);
        variable d    : std_logic_vector(2 downto 0);
        variable p    : t_pp;
    begin
        va := a;
        vm := resize(m, NM);
        me := std_logic_vector(vm) & '0';
        a1 := resize(va, NP);
        a2 := shift_left(a1, 1);
        corr := (others => '0');
        for i in 0 to 7 loop
            p(i) := (others => '0');
        end loop;
        for i in 0 to NPP - 1 loop
            d := me(2 * i + 2 downto 2 * i);
            case d is
                when "001" | "010" | "101" | "110" => mag := a1;
                when "011" | "100"                 => mag := a2;
                when others                        => mag := (others => '0');
            end case;
            if d(2) = '1' and d /= "111" then
                pp := not mag;
                corr(2 * i) := '1';
            else
                pp := mag;
            end if;
            p(i) := shift_left(pp, 2 * i);
        end loop;
        p(NPP) := corr;
        return ((p(0) + p(1)) + (p(2) + p(3))) + ((p(4) + p(5)) + (p(6) + p(7)));
    end function;

begin

    p_lbl : process(clk)
    begin
        if rising_edge(clk) then
            s_lbl2 <= f_lbl16(unsigned(registers_in(2)));
        end if;
    end process;

    ------------------------------------------------------------------------
    -- raster measurement + GENERATED AVID (Hypnos / cubist v0.3.3): start 2 or 3 clocks after the
    -- source's first avid rise, whichever keeps the hsync->start parity at the source's usual value,
    -- fixed field-latched width.  The vblank zone = no avid for 1024 clocks.
    ------------------------------------------------------------------------
    p_measure : process(clk)
    begin
        if rising_edge(clk) then
            s_avid_q <= data_in.avid;
            s_avid_r <= data_in.avid and not s_avid_q;
            s_hs_q   <= data_in.hsync_n;
            s_hs_r   <= s_hs_q and not data_in.hsync_n;

            -- per-mode steps from the timing ID: s_ystp = the field line pitch in x-pixel units
            -- (the camera field's slews: 1/16 per line / pixel at 1080, 1/8 in the other modes)
            case to_integer(unsigned(registers_in(8)(3 downto 0))) is
                when 0          => s_ystp <= to_unsigned(569, 10); s_mcls <= "10";  -- 480i
                when 4          => s_ystp <= to_unsigned(288, 10); s_mcls <= "10";  -- 480p
                when 8          => s_ystp <= to_unsigned(480, 10); s_mcls <= "10";  -- 576i
                when 12         => s_ystp <= to_unsigned(240, 10); s_mcls <= "10";  -- 576p
                when 5 | 6 | 14 => s_ystp <= to_unsigned(256, 10); s_mcls <= "01";  -- 720p
                when 1 | 2 | 10 => s_ystp <= to_unsigned(512, 10); s_mcls <= "00";  -- 1080i
                when others     => s_ystp <= to_unsigned(256, 10); s_mcls <= "00";  -- 1080p
            end case;
            -- log2(s): SD 1 octave, 720p log2(1.5) = 0.585 (Q14 9585)
            case s_mcls is
                when "10"   => s_lref <= to_signed(C_LREF - 16384, 20);
                when "01"   => s_lref <= to_signed(C_LREF - 9585, 20);
                when others => s_lref <= to_signed(C_LREF, 20);
            end case;

            if data_in.avid = '1' then
                s_xcnt <= s_xcnt + 1;
                s_zc   <= (others => '0');
            else
                if s_zc(10) = '0' then s_zc <= s_zc + 1; end if;
                if s_avid_q = '1' then                    -- avid just fell: hold the count for the latch
                    s_xl   <= s_xcnt;
                    s_xcnt <= (others => '0');
                    s_lacc <= s_lacc + s_ystp;
                end if;
            end if;
            -- one clock later: hysteresis, analog line lengths wander +/-1 px (the first line latches
            -- unconditionally); the thresholds W +- 2 are registered (W is quasi-static)
            s_xfl <= s_avid_q and not data_in.avid;
            if s_xfl = '1' and s_xl > 16 and (s_Wv = '0' or s_xl > s_Wp2 or s_xl < s_Wm2) then
                s_W  <= s_xl;
                s_Wv <= '1';
            end if;
            s_Wp2 <= s_W + 2;
            s_Wm2 <= s_W - 2;
            if s_vs_pulse = '1' then
                if s_lacc(19 downto 8) > 8 then
                    s_H <= s_lacc(19 downto 8);
                end if;
                s_lacc <= (others => '0');
            end if;
            s_W3 <= s_W + shift_right(s_W, 1);
            if s_mcls = "00" then s_sh4 <= '1'; else s_sh4 <= '0'; end if;
            s_H3 <= s_H + shift_right(s_H, 1);

            if s_hs_r = '1' then
                g_ph  <= '0';
                g_arm <= '1';
            else
                g_ph <= not g_ph;
            end if;
            g_rsr <= g_rsr(1 downto 0) & '0';
            if s_avid_r = '1' and g_arm = '1' then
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
            if (g_sel = '0' and g_rsr(1) = '1') or (g_sel = '1' and g_rsr(2) = '1') then
                g_avid <= '1';
                g_cnt  <= (others => '0');
            elsif g_avid = '1' then
                if g_cnt + 1 >= s_Wl then g_avid <= '0'; end if;
                g_cnt <= g_cnt + 1;
            end if;
        end if;
    end process p_measure;

    ------------------------------------------------------------------------
    -- per-field sequencer.  The field tick is the first vsync edge after active video (analog vsync
    -- serrates); it restarts the sequence, which advances one small operation per clock while the
    -- vblank zone is set (no avid for 1024 clocks: the pixel path is idle, so the sequencer may
    -- inject its own v into the psi stage):
    --   8 .. 31   five knobs, 4 states each (3 used): the glided value moves only when the knob is
    --             2 counts or more away (pot jitter: a hold, not an ease), then by 1/16 of the gap per
    --             field (S7 On; K1 / K2 glide in pixels below) or to the knob itself (S7 Off)
    --   32 ..     K3 / K4 steps, the drift speed (psi table = 4^x) and the copy phase, the centre, P from
    --             P12 (psi table), 1 / P (serial divider), kappa (serial multiplier), log2 P, the AA
    --             constants and the camera gain
    ------------------------------------------------------------------------
    p_frame : process(clk)
        variable v_ch   : integer range 0 to 7;
        variable v_k    : signed(10 downto 0);
        variable v_sh   : signed(14 downto 0);
        variable v_mv   : boolean;
        variable v_gc, v_gdl : signed(21 downto 0);
        variable v_z    : unsigned(3 downto 0);
        variable v_s    : unsigned(5 downto 0);
        variable v_p5   : unsigned(12 downto 0);
        variable v_z5   : unsigned(2 downto 0);
        variable v_g, v_gl : unsigned(13 downto 0);
        variable v_reg  : unsigned(9 downto 0);
        variable v_wh   : unsigned(11 downto 0);
        variable v_lg   : signed(11 downto 0);
        variable v_r    : unsigned(15 downto 0);
        variable v_v    : signed(10 downto 0);
        variable v_ps   : unsigned(18 downto 0);
        variable v_m    : unsigned(17 downto 0);
    begin
        if rising_edge(clk) then
            s_prev_vsync <= data_in.vsync_n;
            s_vs_pulse   <= '0';
            if data_in.avid = '1' then s_saw_avid <= '1'; end if;

            -- serial units; the sequencer's loads (below) override these steps
            if sm_n /= 0 then                                     -- multiplier
                if sm_b(0) = '1' then sm_acc <= sm_acc + sm_a; end if;
                sm_a <= shift_left(sm_a, 1);
                sm_b <= shift_right(sm_b, 1);
                sm_n <= sm_n - 1;
            end if;
            if dv_c /= 0 then                                     -- divider: restoring, MSB first
                v_r := dv_r(14 downto 0) & dv_n(25);
                dv_n <= dv_n(24 downto 0) & '0';
                if v_r >= resize(dv_d, 16) then
                    dv_r <= v_r - resize(dv_d, 16);
                    dv_q <= dv_q(14 downto 0) & '1';
                else
                    dv_r <= v_r;
                    dv_q <= dv_q(14 downto 0) & '0';
                end if;
                dv_c <= dv_c - 1;
            end if;
            if s_ssh /= 0 then                                    -- speed: mantissa << octave, 1 bit per clock
                s_spd <= shift_left(s_spd, 1);
                s_ssh <= s_ssh - 1;
            end if;
            if lz_x(15) = '0' and lz_n /= 15 then                 -- normaliser: 15 - lz_n = the msb position
                lz_x <= lz_x(14 downto 0) & '0';
                lz_n <= lz_n + 1;
            end if;

            v_ch := to_integer(s_sq(4 downto 2));
            if s_sq(6) = '0' then v_gc := s_cxs; v_wh := s_W; else v_gc := s_cys; v_wh := s_H; end if;   -- 48..50 vs 66..68
            -- the knob and its glided value for this channel (v_ch: 2 K1, 3 K2, 4 K5, 5 K6, 6 P12, 7 none)
            case v_ch is
                when 2      => v_reg := unsigned(registers_in(0)); v_gl := s_gl(0);
                when 3      => v_reg := unsigned(registers_in(1)); v_gl := s_gl(1);
                when 4      => v_reg := unsigned(registers_in(4)); v_gl := s_gl(2);
                when 5      => v_reg := unsigned(registers_in(5)); v_gl := s_gl(3);
                when others => v_reg := unsigned(registers_in(7)); v_gl := s_gl(4);
            end case;
            -- log2 (Q6): msb & linear mantissa
            v_lg := signed(resize((to_unsigned(15, 4) - lz_n) & lz_x(14 downto 9), 12));
            -- K1 (state 34) or K2 (state 48) about the detent
            if s_sq(4) = '0' then v_g := s_gl(0); else v_g := s_gl(1); end if;
            v_k := signed(resize(v_g(13 downto 4), 11)) - to_signed(512, 11);
            if abs(v_k) < C_DB then v_k := (others => '0'); end if;

            if data_in.vsync_n = '0' and s_prev_vsync = '1' and s_saw_avid = '1' then
                s_vs_pulse <= '1';
                s_saw_avid <= '0';
                s_glide <= registers_in(6)(0);            -- S7 Glide
                s_chk   <= registers_in(6)(1);            -- S8 Motif: Frames / Checker
                s_rnd   <= registers_in(6)(2);            -- S9 Frame: Square / Round
                s_fine  <= registers_in(6)(3);            -- S10 Weight
                s_src   <= registers_in(6)(4);            -- S11 Source
                s_Wl    <= s_W;
                s_sq    <= to_unsigned(8, 8);
                s_inj   <= '0';

            elsif s_sq /= 0 and s_zc(10) = '1' then
                if s_sq = C_SQ_END then s_sq <= (others => '0'); else s_sq <= s_sq + 1; end if;

                if s_sq(7 downto 5) = "000" then
                    case to_integer(s_sq(1 downto 0)) is
                        when 1 =>
                            s_gd <= signed(shift_left(resize(v_reg, 15), 4)) - signed(resize(v_gl, 15));
                        when 2 =>
                            v_mv := s_gd > 31 or s_gd < -31 or v_reg = 0 or v_reg = 1023;
                            v_sh := shift_right(s_gd, 4);
                            if not v_mv then                                    s_gs <= (others => '0');
                            elsif s_glide = '0' or v_ch < 4 or v_sh = 0 then    s_gs <= s_gd;
                            else                                                s_gs <= v_sh; end if;
                        when 3 =>
                            v_sh := signed(resize(v_gl, 15)) + s_gs;
                            case v_ch is
                                when 2      => s_gl(0) <= unsigned(v_sh(13 downto 0));
                                when 3      => s_gl(1) <= unsigned(v_sh(13 downto 0));
                                when 4      => s_gl(2) <= unsigned(v_sh(13 downto 0));
                                when 5      => s_gl(3) <= unsigned(v_sh(13 downto 0));
                                when 6      => s_gl(4) <= unsigned(v_sh(13 downto 0));
                                when others => null;
                            end case;
                        when others => null;
                    end case;
                else
                    case to_integer(s_sq) is
                        when 32 =>
                            -- PERIOD (K3): 16 steps, N = 3 .. 18; ARMS (K4): 5 steps, k = 1 2 3 4 6.
                            -- Hysteresis with the two end exceptions; the first field latches unconditionally.
                            v_z := s_lbl2(9 downto 6);
                            v_s := s_lbl2(5 downto 0);
                            if s_first = '1' or (v_z /= s_ni and ((v_s >= 8 and v_s <= 55) or (v_z = 0 and v_s < 8) or (v_z = 15 and v_s > 55))) then
                                s_ni <= v_z;
                            end if;
                            v_p5 := shift_left(resize(unsigned(registers_in(3)), 13), 2) + resize(unsigned(registers_in(3)), 13);
                            v_z5 := v_p5(12 downto 10);
                            v_s  := v_p5(9 downto 4);
                            if s_first = '1' or (v_z5 /= s_ki and ((v_s >= 8 and v_s <= 55) or (v_z5 = 0 and v_s < 8) or (v_z5 = 4 and v_s > 55))) then
                                s_ki <= v_z5;
                            end if;
                            s_first <= '0';
                            -- DRIFT (K5, glided like the other knobs): bipolar about 512
                            v_v := signed(resize(s_gl(2)(13 downto 4), 11)) - to_signed(512, 11);
                            s_vneg <= v_v(10);
                            s_av <= unsigned(resize(abs(v_v), 10));
                        when 34 =>
                            -- centre x = W / 2 + (K1 - 512) * 1.5 W / 512 (detent +-14 counts)
                            sm_a <= resize(v_k, 28); sm_b <= s_W3; sm_acc <= (others => '0'); sm_n <= to_unsigned(12, 4);
                        -- DRIFT decode (Hypnos): |v| < 24 still; else 2^-12 .. 2^-4 copy per field, exponential
                        when 35 =>
                            if s_av < 24 then s_vzero <= '1'; s_u <= (others => '0');
                            else              s_vzero <= '0'; s_u <= s_av - 24; end if;
                        when 36 =>
                            s_ls <= s_u + shift_right(s_u, 5) + shift_right(s_u, 6);    -- Q6 octaves, 0 .. 509
                        when 37 =>
                            -- 2^frac = 4^(frac / 2) = 3 psi + 1: inject frac / 2 into the psi stage
                            s_injv <= '0' & s_ls(5 downto 0) & "000000000";
                            s_inj  <= '1';
                        when 44 =>
                            v_m := shift_left(resize(s23_psi, 18), 1) + resize(s23_psi, 18) + to_unsigned(65536, 18);
                            if s_vzero = '1' then s_spd <= (others => '0');
                            else                  s_spd <= resize(v_m, 25); end if;
                            s_ssh <= s_ls(8 downto 6);
                            -- next: P12 into the psi stage (P = 0.5 + 4.5 psi(P12))
                            s_injv <= s_gl(4) & "00";
                        -- centre: target = W / 2 + product / 2; the glides share one datapath, x at 48..50,
                        -- y at 66..68 (ease, never slower than 1 px / field, land exactly; S7 Off: snap)
                        when 48 | 66 =>
                            c_gd <= shift_left(resize(signed('0' & v_wh(11 downto 1)), 22), 8) + resize(shift_right(sm_acc, 1), 22) - v_gc;
                            if s_sq(6) = '0' then      -- centre y = H / 2 + (K2 - 512) * 1.5 H / 512
                                sm_a <= resize(v_k, 28); sm_b <= s_H3; sm_acc <= (others => '0'); sm_n <= to_unsigned(12, 4);
                            else                       -- kappa = P * KC(k) >> 12
                                sm_a <= signed(resize(s_P12, 28)); sm_b <= resize(C_KC(to_integer(s_ki)), 12);
                                sm_acc <= (others => '0'); sm_n <= to_unsigned(12, 4);
                            end if;
                        when 49 | 67 =>
                            -- under 1 px to go: land; under 16 px: 1 px per field; else 1/16 of the gap
                            if s_glide = '0' or s_fcen = '1' or c_gd(21 downto 8) = 0 or c_gd(21 downto 8) = -1 then c_sn <= '1'; else c_sn <= '0'; end if;
                            if c_gd(21 downto 12) = 0 or c_gd(21 downto 12) = -1 then c_gm <= '1'; else c_gm <= '0'; end if;
                        when 50 | 68 =>
                            if    c_sn = '1' then v_gdl := c_gd;
                            elsif c_gm = '1' then
                                if c_gd(21) = '0' then v_gdl := to_signed(256, 22); else v_gdl := to_signed(-256, 22); end if;
                            else  v_gdl := shift_right(c_gd, C_GL); end if;
                            if s_sq(6) = '0' then s_cxs <= v_gc + v_gdl;
                            else                  s_cys <= v_gc + v_gdl; s_fcen <= '0'; end if;
                        when 51 =>
                            -- P = 0.5 + 4.5 psi(P12), Q16 -> Q12
                            v_ps := to_unsigned(32768, 19) + shift_left(resize(s23_psi, 19), 2) + resize(shift_right(s23_psi, 1), 19);
                            s_P12 <= v_ps(18 downto 4);
                            s_inj <= '0';
                        when 52 =>
                            -- 1 / P = 2^25 / P12 (Q13)
                            dv_n <= (25 => '1', others => '0');
                            dv_d <= s_P12;
                            dv_r <= (others => '0'); dv_q <= (others => '0'); dv_c <= to_unsigned(26, 5);
                            -- log2 P (Q6)
                            lz_x <= '0' & s_P12; lz_n <= (others => '0');
                        when 53 =>
                            -- the copy phase: Drift up = zoom in (the frames flow out of the centre)
                            if s_vneg = '1' then s_dacc <= s_dacc + s_spd(23 downto 8);
                            else                 s_dacc <= s_dacc - s_spd(23 downto 8); end if;
                        when 69 =>
                            s_lgP <= v_lg - to_signed(768, 12);
                        when 80 =>
                            s_kap <= unsigned(sm_acc(24 downto 12));
                        when 81 =>
                            s_la <= to_unsigned(C_LA(to_integer(s_kap(12 downto 7))), 8);
                        when 82 =>
                            s_C1 <= to_signed(C_L2N(to_integer(s_ni)) - 37, 12) - s_lgP + signed(resize(s_la, 12));
                            s_C2 <= to_signed(150, 12);
                        when 83 =>
                            s_invP <= dv_q(14 downto 1);
                        when 84 =>
                            -- CAMERA (K6): 3 bands at white (Q2 luma x gain = Q16 cycles); Osc at 2 x
                            v_g := s_gl(3);
                            s_g <= v_g(13 downto 6) - v_g(13 downto 9);
                        when others => null;
                    end case;
                end if;
            end if;
        end if;
    end process p_frame;

    w_N <= resize(s_ni, 5) + 3;

    ------------------------------------------------------------------------
    -- coordinate accumulators on the GENERATED avid.  dx loads -cx at each line start and steps per
    -- pixel; dy seeds at the first line of the frame and steps per line by s_ystp (Q.8, seeded +0.5).
    ------------------------------------------------------------------------
    p_acc : process(clk)
        variable v_dy0 : signed(22 downto 0);
    begin
        if rising_edge(clk) then
            s_gav_p <= g_avid;
            if s_vs_pulse = '1' then
                s_newframe <= '1';
            elsif g_avid = '1' and s_gav_p = '0' then
                if s_newframe = '1' then
                    v_dy0 := shift_left(-resize(s_cys(21 downto 8), 23), 8);
                    v_dy0(7) := '1';                                   -- +0.5
                    s_dyc <= v_dy0(22 downto 8);
                    s_dyb <= v_dy0 + signed(resize(s_ystp, 23));
                    s_newframe <= '0';
                else
                    s_dyc <= s_dyb(22 downto 8);
                    s_dyb <= s_dyb + signed(resize(s_ystp, 23));
                end if;
                s_dx <= -resize(s_cxs(21 downto 8), 15);
            elsif g_avid = '1' then
                s_dx <= s_dx + 1;
            end if;
        end if;
    end process p_acc;

    ------------------------------------------------------------------------
    -- EBR delay lines.  Write address = free-running counter; each read runs X behind it.
    ------------------------------------------------------------------------
    p_dl : process(clk)
    begin
        if rising_edge(clk) then
            s_wa <= s_wa + 1;
            dlh(to_integer(s_wa)) <= "0000000000" & qsr(8) & std_logic_vector(s8_lh);
            dlh_q  <= dlh(to_integer(s_wa - C_XH));
            dlc(to_integer(s_wa)) <= std_logic_vector(s18_th(10 downto 0)) & std_logic_vector(s18_hb);
            dlc_q  <= dlc(to_integer(s_wa - C_XC));
            dls(to_integer(s_wa)) <= g_avid & data_in.hsync_n & data_in.vsync_n & data_in.field_n;
            dls_q  <= dls(to_integer(s_wa - C_XS));
        end if;
    end process p_dl;

    -- table ROMs (EBR): every address is a register, every read is registered
    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            lvh_q <= C_LOGV(to_integer(s4_ih));
            lsh_q <= C_LOGS(to_integer(s4_ih));
            lvl_q <= C_LOGV(to_integer(s4_il));
            lsl_q <= C_LOGS(to_integer(s4_il));
            ug_q  <= C_UG(to_integer(s10_ia));
            ugs_q <= C_UGS(to_integer(s10_ia));
            ua_q  <= C_UA(to_integer(s10_ia));
            uas_q <= C_UAS(to_integer(s10_ia));
            pv_q  <= C_PV(to_integer(s19_v(15 downto 8)));
            ps_q  <= C_PS(to_integer(s19_v(15 downto 8)));
        end if;
    end process p_rom;

    ------------------------------------------------------------------------
    -- S1..S8: |dx|,|dy| (13-bit), hi = max, lo = min, and their log2 (Q14):
    -- priority-encode, normalise, 256-segment PWL from EBR.   (Hypnos)
    ------------------------------------------------------------------------
    p_logs : process(clk)
        variable va, vb : unsigned(14 downto 0);
        variable vh, vl : unsigned(12 downto 0);
        variable mh, ml : integer range 0 to 12;
    begin
        if rising_edge(clk) then
            -- S1
            va := unsigned(abs(s_dx));
            vb := unsigned(abs(s_dyc));
            s1_a <= f_sat(va, 13);
            s1_b <= f_sat(vb, 13);
            s1_dxs <= s_dx(14);
            s1_dys <= s_dyc(14);
            -- S2
            if s1_a >= s1_b then s2_hi <= s1_a; s2_lo <= s1_b; s2_sw <= '0';
            else                 s2_hi <= s1_b; s2_lo <= s1_a; s2_sw <= '1'; end if;
            if s1_a = 0 or s1_b = 0 then s2_lz <= '1'; else s2_lz <= '0'; end if;
            s2_dxs <= s1_dxs;
            s2_dys <= s1_dys;
            -- S3: msb (hi >= 1 always: the exact centre reads as 1)
            vh := s2_hi; if vh = 0 then vh := to_unsigned(1, 13); end if;
            vl := s2_lo; if vl = 0 then vl := to_unsigned(1, 13); end if;
            mh := 0; ml := 0;
            for i in 0 to 12 loop
                if vh(i) = '1' then mh := i; end if;
                if vl(i) = '1' then ml := i; end if;
            end loop;
            s3_hi <= vh; s3_lo <= vl;
            s3_mh <= to_unsigned(mh, 4); s3_ml <= to_unsigned(ml, 4);
            -- S4: normalise -> 8-bit segment index + 4-bit fraction
            vh := shift_left(s3_hi, 12 - to_integer(s3_mh));
            vl := shift_left(s3_lo, 12 - to_integer(s3_ml));
            s4_ih <= vh(11 downto 4); s4_th <= vh(3 downto 0);
            s4_il <= vl(11 downto 4); s4_tl <= vl(3 downto 0);
            s4_mh <= s3_mh; s4_ml <= s3_ml;
            -- S5, S6 (EBR read, fabric register)
            s5_th <= s4_th; s5_tl <= s4_tl; s5_mh <= s4_mh; s5_ml <= s4_ml;
            s6_th <= s5_th; s6_tl <= s5_tl; s6_mh <= s5_mh; s6_ml <= s5_ml;
            s6_lvh <= lvh_q; s6_lsh <= lsh_q; s6_lvl <= lvl_q; s6_lsl <= lsl_q;
            -- S7
            s7_lph <= resize(unsigned(s6_lsh(6 downto 0)) * s6_th, 11);
            s7_lpl <= resize(unsigned(s6_lsl(6 downto 0)) * s6_tl, 11);
            s7_lvh <= unsigned(s6_lvh(13 downto 0));
            s7_lvl <= unsigned(s6_lvl(13 downto 0));
            s7_mh <= s6_mh; s7_ml <= s6_ml;
            -- S8: log2 = msb + PWL(mantissa), Q14
            s8_lh <= shift_left(resize(s7_mh, 18), 14) + resize(s7_lvh, 18) + resize(shift_right(s7_lph, 4), 18);
            s8_ll <= shift_left(resize(s7_ml, 18), 14) + resize(s7_lvl, 18) + resize(shift_right(s7_lpl, 4), 18);

            -- quadrant flags ride along
            qsr(3) <= s2_sw & s2_dxs & s2_dys & s2_lz;
            for i in 4 to 8 loop qsr(i) <= qsr(i - 1); end loop;
        end if;
    end process p_logs;

    ------------------------------------------------------------------------
    -- S9..S15: u = log2(hi/lo) >= 0 ;  log2 r = log2 hi + 0.5 log2(1 + 4^-u) and the octant
    -- angle atan(2^-u), both from EBR tables (1/16 octave steps, interpolated).   (Hypnos)
    ------------------------------------------------------------------------
    p_polar : process(clk)
        variable vu   : unsigned(17 downto 0);
        variable vmag : unsigned(17 downto 0);
        variable q    : std_logic_vector(3 downto 0);
        variable vlh  : unsigned(17 downto 0);
        variable vth  : unsigned(17 downto 0);
    begin
        if rising_edge(clk) then
            -- S9
            vu := s8_lh - s8_ll;
            if qsr(8)(0) = '1' then vu := to_unsigned(16 * 16384 - 1, 18); end if;
            s9_ua <= vu;
            -- S10
            s10_ia <= s9_ua(17 downto 10);
            s10_tu <= s9_ua(9 downto 3);
            -- S11, S12 (EBR read, fabric register)
            s11_tu <= s10_tu;
            s12_tu <= s11_tu;
            s12_tu8 <= signed(resize(s11_tu, 8));
            s12_g <= ug_q; s12_gs <= ugs_q; s12_a <= ua_q; s12_as <= uas_q;
            -- S13: interpolation products (slopes are negative)
            s13_gp <= resize(bmul(signed(s12_gs(10 downto 0)), s12_tu8), 22);
            s13_ap <= resize(bmul(signed(s12_as(10 downto 0)), s12_tu8), 22);
            s13_g  <= unsigned(s12_g);
            s13_a  <= unsigned(s12_a);
            -- S14
            s14_g <= resize(unsigned(signed(resize(s13_g, 17)) + resize(shift_right(s13_gp, 7), 17)), 14);
            s14_a <= resize(unsigned(signed(resize(s13_a, 17)) + resize(shift_right(s13_ap, 7), 17)), 16);
            -- S15: log2 r ; full polar angle from the octant angle + swap + signs
            vlh := unsigned(dlh_q(17 downto 0));
            s15_lr <= vlh + resize(s14_g, 18);
            s15_lh <= vlh;
            q := dlh_q(21 downto 18);
            if q(3) = '1' then vmag := to_unsigned(65536, 18) - resize(s14_a, 18);
            else               vmag := resize(s14_a, 18); end if;
            if    q(2) = '0' and q(1) = '0' then vth := vmag;
            elsif q(2) = '1' and q(1) = '0' then vth := to_unsigned(131072, 18) - vmag;
            elsif q(2) = '1' and q(1) = '1' then vth := to_unsigned(131072, 18) + vmag;
            else                                 vth := to_unsigned(0, 18) - vmag; end if;
            s15_th <= vth;
        end if;
    end process p_polar;

    ------------------------------------------------------------------------
    -- S16..S19: the Droste map -> v, the position inside a copy.
    ------------------------------------------------------------------------
    p_field : process(clk)
        variable vs  : unsigned(17 downto 0);
        variable va, vb : unsigned(15 downto 0);
        variable vu  : signed(26 downto 0);
        variable vlb : signed(11 downto 0);
        variable vhb : signed(12 downto 0);
    begin
        if rising_edge(clk) then
            -- S16: lambda = log2 hi (Square: the L-infinity radius) or log2 r (Round) - LREF (Q14) ;
            -- theta (Q16) ; the AA constants minus the log2 radius (Q6)
            if s_rnd = '1' then vs := s15_lr; else vs := s15_lh; end if;
            s16_lam <= signed(resize(vs, 20)) - s_lref;
            s16_th  <= s15_th(17 downto 2);
            s16_a   <= s_C1 - signed(resize(vs(17 downto 8), 12));
            s16_lb  <= s_C2 - signed(resize(s15_lr(17 downto 8), 12));
            -- S17: lambda / P as two products ; k theta (whole copies per turn: seamless) ; unit B's 1/w
            -- in half octaves (rounded up, as unit A's)
            s17_uh <= bmul(s16_lam, signed('0' & s_invP(13 downto 7)));
            s17_ul <= bmul(s16_lam, signed('0' & s_invP(6 downto 0)));
            case to_integer(s_ki) is
                when 0      => va := s16_th;                    vb := (others => '0');
                when 1      => va := shift_left(s16_th, 1);     vb := (others => '0');
                when 2      => va := shift_left(s16_th, 1);     vb := s16_th;
                when 3      => va := shift_left(s16_th, 2);     vb := (others => '0');
                when others => va := shift_left(s16_th, 2);     vb := shift_left(s16_th, 1);
            end case;
            s17_kth <= va + vb;
            s17_th  <= s16_th;
            s17_a   <= s16_a;
            vlb := s16_lb;
            if vlb < -1023 then vlb := to_signed(-1023, 12); end if;
            vhb := resize(vlb, 13) + 31;
            vhb(4 downto 0) := (others => '0');
            if vhb >= 0 then s17_hb <= (others => '0');
            else
                vhb := -vhb;
                if vhb(12 downto 5) > 31 then s17_hb <= (others => '1');
                else s17_hb <= unsigned(vhb(9 downto 5)); end if;
            end if;
            -- S18: Q26 -> Q16 copies (the fraction) ; v0 = k theta + drift (Q16 copies)
            vu := shift_left(resize(s17_uh, 27), 7) + resize(s17_ul, 27);
            s18_u  <= unsigned(vu(25 downto 10));
            s18_v0 <= s17_kth + s_dacc(19 downto 4);
            s18_th <= s17_th;
            s18_hb <= s17_hb;
            s18_a  <= s17_a;
            -- S19: v = frac(u' + k theta + drift) ; the vblank sequencer injects here
            if s_inj = '1' then s19_v <= s_injv;
            else                s19_v <= s18_u + s18_v0; end if;
            s19_a <= s18_a;
        end if;
    end process p_field;

    ------------------------------------------------------------------------
    -- S20..S26: psi(v) (interpolated table), phi = N psi + camera ; in parallel the filter width
    -- log2 w = a + 2v (Q6), widened near Nyquist (knee at an 8-px period, flat grey at 4 px),
    -- rounded UP to a half octave so the divide is a shift.   (Hypnos S31..S35)
    ------------------------------------------------------------------------
    p_phase : process(clk)
        variable vlg : signed(11 downto 0);
        variable vlw : signed(11 downto 0);
        variable vm3 : unsigned(9 downto 0);
        variable viw : integer;
        variable vsh : integer;
        variable vw  : unsigned(15 downto 0);
        variable vm  : unsigned(6 downto 0);
        variable vrr : signed(12 downto 0);
        variable vq  : integer range -40 to 8;
        variable vp  : unsigned(20 downto 0);
    begin
        if rising_edge(clk) then
            -- S20 (EBR read) ; log2 w
            s20_vt <= s19_v(7 downto 0);
            s20_lw <= s19_a + signed(resize(s19_v(15 downto 9), 12));
            -- S21 (fabric register) ; clamp
            s21_pv <= pv_q; s21_ps <= ps_q; s21_vt <= s20_vt;
            vlg := s20_lw;
            if vlg > 255 then vlg := to_signed(255, 12); end if;
            s21_lg <= vlg;
            -- S22: interpolation product ; widen: lg >= 0 saturates, -192 < lg < 0: 384 - 3 |lg|
            s22_pp <= resize(unsigned(s21_ps(8 downto 0)) * s21_vt, 17);
            s22_pv <= unsigned(s21_pv);
            if s21_lg >= 0 then
                s22_lw <= to_signed(255, 12);
            elsif s21_lg > -192 then
                vm3 := resize(unsigned(-s21_lg), 10);
                s22_lw <= to_signed(384, 12) - signed(resize(shift_left(vm3, 1) + vm3, 12));
            else
                s22_lw <= s21_lg;
            end if;
            -- S23: psi (Q16) ; clamp to 16 octaves, quantise UP to a half octave: w in {1, sqrt2} * 2^Iw
            s23_psi <= s22_pv + resize(s22_pp(16 downto 8), 16);
            vlw := s22_lw;
            if vlw < -1023 then vlw := to_signed(-1023, 12); end if;
            vlw := vlw + 31;
            vlw(4 downto 0) := (others => '0');
            if vlw >= 0 then s23_sat <= '1'; else s23_sat <= '0'; end if;
            s23_h <= vlw(5);
            viw := to_integer(shift_right(vlw, 6));
            if viw > 0 then viw := 0; end if;
            s23_iw <= viw;
            if vlw >= 0 then vrr := (others => '0'); else vrr := -resize(vlw, 13); end if;
            s23_ri <= to_integer(shift_right(vrr, 6)) mod 16;
            s23_rh <= vrr(5);
            -- S24: phi = N psi (the fraction) ; filter width w (Q16) = {64, 91} * 2^(Iw + 10) ; duty code
            vp := s23_psi * w_N;
            s24_phn <= vp(15 downto 0);
            if s23_sat = '1' then
                vw := (others => '1');
            else
                vsh := s23_iw + 10;
                if s23_h = '1' then vm := to_unsigned(91, 7); else vm := to_unsigned(64, 7); end if;
                if vsh >= 0 then vw := resize(shift_left(resize(vm, 16), vsh), 16);
                else             vw := resize(shift_right(resize(vm, 16), -vsh), 16); end if;
                if vw = 0 then vw := to_unsigned(1, 16); end if;
            end if;
            s24_w  <= vw;
            s24_ri <= s23_ri; s24_rh <= s23_rh;
            -- duty: Bold 1/2 (code 4).  Fine: a line 1/6 of the period (0), never under 2 px (1 px at SD),
            -- up to 1/2: w steps by half octaves, so the floor c * w is one of codes 1 .. 4
            vq := 2 * s23_iw;
            if s23_h = '1' then vq := vq + 1; end if;
            if s_mcls /= "10" then vq := vq + 2; end if;
            if s_fine = '0' or s23_sat = '1' then s24_ds <= to_unsigned(4, 3);
            elsif vq <= -6 then                   s24_ds <= to_unsigned(0, 3);
            elsif vq = -5 then                    s24_ds <= to_unsigned(1, 3);
            elsif vq = -4 then                    s24_ds <= to_unsigned(2, 3);
            elsif vq = -3 then                    s24_ds <= to_unsigned(3, 3);
            else                                  s24_ds <= to_unsigned(4, 3); end if;
            -- S25: + camera
            s25_phi <= s24_phn + s_cam;
            s25_w <= s24_w; s25_ri <= s24_ri; s25_rh <= s24_rh; s25_ds <= s24_ds;
            -- S26: phase, half width
            s26_phi <= "00" & s25_phi;
            s26_wh  <= s25_w(15 downto 1);
            s26_ri  <= s25_ri; s26_rh <= s25_rh; s26_ds <= s25_ds;
        end if;
    end process p_phase;

    ------------------------------------------------------------------------
    -- S29..S32: unit B, the Checker's 32 rays.  Signed distance (in cycles) to the nearer edge of the
    -- band frac(32 theta) in [0, 1/2), times 1 / w = a one-pixel ramp, 17 levels.  Its 1/w comes from
    -- log2(32 / 2 pi) - log2 r in half octaves; rays finer than about 3 px: flat grey.
    ------------------------------------------------------------------------
    p_sect : process(clk)
        variable vh  : unsigned(4 downto 0);
        variable ve  : unsigned(15 downto 0);
        variable vq  : signed(16 downto 0);
        variable vr  : unsigned(5 downto 0);
    begin
        if rising_edge(clk) then
            -- S29
            vh := unsigned(dlc_q(4 downto 0));
            if vh < 3 then s29b_flat <= '1'; else s29b_flat <= '0'; end if;
            if vh > 24 then s29b_h <= to_unsigned(24, 5); else s29b_h <= vh; end if;
            s29b_sc <= unsigned(dlc_q(15 downto 5)) & "00000";
            -- S30: offset from the band's middle (1/4 cycle), wrapping
            s30b_e <= signed(s29b_sc - to_unsigned(16384, 16));
            s30b_h <= s29b_h; s30b_flat <= s29b_flat;
            -- S31: distance inside the band = 1/4 - |offset|
            if s30b_e(15) = '1' then ve := unsigned(s30b_e); else ve := unsigned(not s30b_e) + 1; end if;
            s31b_d <= to_signed(16384, 17) + resize(signed(ve), 17);
            vr := resize(s30b_h, 6) + 1;
            s31b_sh <= to_unsigned(12, 4) - vr(4 downto 1);
            s31b_flat <= s30b_flat;
            -- S32: coverage = 1/2 + distance / w, 0 .. 16
            vq := shift_right(s31b_d, to_integer(s31b_sh));
            if s31b_flat = '1' then s32b_c5 <= to_unsigned(8, 5);
            elsif vq > 7 then       s32b_c5 <= to_unsigned(16, 5);
            elsif vq < -8 then      s32b_c5 <= to_unsigned(0, 5);
            else                    s32b_c5 <= unsigned(vq(4 downto 0)) + 8; end if;
        end if;
    end process p_sect;

    ------------------------------------------------------------------------
    -- S27..S32: one-pixel box filter of the band square-wave (Hypnos S36..S41).
    --   band = frac in [0, D) ; P(x) = floor(x) * D + min(frac x, D)
    --   coverage = (P(phi + w/2) - P(phi - w/2)) / w   (divide = * 2^-log2 w)
    ------------------------------------------------------------------------
    p_cov : process(clk)
        variable vn  : signed(17 downto 0);
        variable vs  : unsigned(24 downto 0);
        variable vc  : unsigned(9 downto 0);
        variable vD  : unsigned(15 downto 0);
    begin
        if rising_edge(clk) then
            -- S27
            s27_lo18 <= s26_phi - resize(s26_wh, 18);
            s27_hi   <= s26_phi(15 downto 0) + resize(s26_wh, 16);
            s27_wh   <= s26_wh;
            s27_ds   <= s26_ds;
            s27_ri <= s26_ri; s27_rh <= s26_rh;
            -- S28
            if s27_hi < s27_lo18(15 downto 0) then s28_k <= '1'; else s28_k <= '0'; end if;
            vD := f_duty(s27_ds);
            if s27_hi >= s27_lo18(15 downto 0) and s27_hi < vD then s28_full <= '1'; else s28_full <= '0'; end if;
            if s27_hi < vD then s28_mh <= s27_hi; else s28_mh <= vD; end if;
            if s27_lo18(15 downto 0) < vD then s28_ml <= s27_lo18(15 downto 0); else s28_ml <= vD; end if;
            s28_ds <= s27_ds;
            s28_ri <= s27_ri; s28_rh <= s27_rh;
            -- S29
            vn := signed(resize(s28_mh, 18)) - signed(resize(s28_ml, 18));
            if s28_k = '1' then vn := vn + signed(resize(f_duty(s28_ds), 18)); end if;
            if vn < 0 then vn := (others => '0'); end if;
            s29_n   <= unsigned(vn(15 downto 0));
            s29_ri  <= s28_ri; s29_rh <= s28_rh; s29_full <= s28_full;
            -- S30: (N << Ri) >> 7
            vs := shift_left(resize(s29_n, 25), s29_ri);
            s30_nsh <= vs(16 downto 7);
            s30_rh  <= s29_rh; s30_full <= s29_full;
            -- S31: / 2, or * sqrt2/2 = .70703 (shift-adds) on a half-octave step
            if s30_rh = '1' then
                s31_cp <= resize(shift_right(s30_nsh, 1) + shift_right(s30_nsh, 3)
                                 + shift_right(s30_nsh, 4) + shift_right(s30_nsh, 6), 11);
            else
                s31_cp <= resize(shift_right(s30_nsh, 1), 11);
            end if;
            s31_full <= s30_full;
            -- S32: coverage 0..256
            vc := resize(s31_cp, 10);
            if vc > 256 or s31_full = '1' then vc := to_unsigned(256, 10); end if;
            s32_cov <= resize(vc, 9);
        end if;
    end process p_cov;

    ------------------------------------------------------------------------
    -- S33..S40: tone, checker, output conditioning.
    --   Checker: tone XOR ray = |tone - ray| (17 ray levels).
    --   Output: [1 2 1] / 4 with replicated picture edges, luma 11/16 (white = 768), blanking gate.
    --   U = V = 512 always.
    ------------------------------------------------------------------------
    p_out : process(clk)
        variable vm  : signed(15 downto 0);
        variable vl, vr : unsigned(8 downto 0);
        variable vf  : unsigned(17 downto 0);
    begin
        if rising_edge(clk) then
            -- S33
            s33_tone <= s32_cov;
            if s_chk = '1' then s33_c5 <= s32b_c5; else s33_c5 <= (others => '0'); end if;
            -- S34: tone - ray (the ray's 17 levels on the 0 .. 256 scale)
            s34_a <= signed(resize(s33_tone, 16)) - signed(resize(s33_c5 & "0000", 16));
            -- S35: XOR = |tone - ray| (exact where either is solid; at the cell corners a triangle)
            vm := abs(s34_a);
            s35_mix <= unsigned(vm(8 downto 0));
            -- S36..S38: three-pixel window; the centre is s37_m
            s36_m <= s35_mix; s37_m <= s36_m; s38_m <= s37_m;
            s_sy37 <= dls_q; s_sy38 <= s_sy37; s_sy39 <= s_sy38; s_sy40 <= s_sy39;
            if dls_q(3) = '1' then vr := s36_m; else vr := s37_m; end if;
            if s_sy38(3) = '1' then vl := s38_m; else vl := s37_m; end if;
            s38_f <= resize(vl, 11) + shift_left(resize(s37_m, 11), 1) + resize(vr, 11);
            -- S39: Y = 64 + f * 11 / 16
            vf := shift_left(resize(s38_f, 18), 3) + shift_left(resize(s38_f, 18), 1) + resize(s38_f, 18) + 8;
            s39_y <= to_unsigned(64, 10) + vf(13 downto 4);
            -- S40: blanking gate on the generated, aligned avid
            if s_sy39(3) = '1' then o_y <= s39_y; else o_y <= to_unsigned(64, 10); end if;
        end if;
    end process p_out;

    ------------------------------------------------------------------------
    -- SOURCE FIELD: camera luma (Y >> 2) - 16, or the Osc lattice (512 virtual px triangles, drifting),
    -- averaged over 8-pixel cells, each cell slewed down the screen (one pole; the state lives in the
    -- cell store), then slewed across by two one-pole filters (reset to cell 0 at each line start),
    -- times the gain = a phase.  Free-running and tapped shallow: the bend sits a few dozen pixels
    -- beside the subject, which is never shown.  All filters decay, so none needs a resync.
    ------------------------------------------------------------------------
    p_lbram : process(clk)
    begin
        if rising_edge(clk) then
            lb_q <= lb_ram(to_integer(lb_ra));
            if lb_we = '1' then lb_ram(to_integer(lb_wa)) <= lb_wd; end if;
        end if;
    end process p_lbram;

    p_src : process(clk)
        variable v_l   : unsigned(7 downto 0);
        variable v_ox, v_oy : unsigned(7 downto 0);
        variable v_d   : signed(12 downto 0);
        variable v_c   : unsigned(17 downto 0);
    begin
        if rising_edge(clk) then
            -- oscillator: two triangle waves from the pixel and line counters, drifting one step a field
            if s_vs_pulse = '1' then s_ot <= s_ot + 1; end if;
            if s_mcls = "10" then v_ox := s_xcnt(7 downto 0) + s_ot; v_oy := s_lacc(15 downto 8) + s_ot;
            else                  v_ox := s_xcnt(8 downto 1) + s_ot; v_oy := s_lacc(16 downto 9) + s_ot; end if;
            s_osum <= resize(f_tri7(v_ox), 8) + resize(f_tri7(v_oy), 8);

            -- 1: the sample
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
                s_wcol <= s_wcol + 1;
                lb_ra  <= s_wcol(10 downto 3);
            else
                s_wcol <= (others => '0');
                lb_ra  <= (others => '0');
            end if;
            -- 2: sum eight; at the eighth, take this cell's state (written back only after its last read)
            s_f1 <= '0';
            if s_lav = '1' then
                if s_lc = 0 then s_acc <= resize(s_lin, 11); else s_acc <= s_acc + s_lin; end if;
                if s_lc = 7 then
                    s_sum8  <= s_acc + s_lin;
                    s_old   <= unsigned(lb_q(11 downto 0));
                    s_fcell <= s_lcell;
                    s_f1    <= '1';
                end if;
            end if;
            -- 3: state += (cell mean * 16 - state) >> 4 (1080) or 3
            v_d := signed(resize(s_sum8 & '0', 13)) - signed(resize(s_old, 13));
            if s_sh4 = '1' then v_d := shift_right(v_d, 4); else v_d := shift_right(v_d, 3); end if;
            v_d := signed(resize(s_old, 13)) + v_d;
            s_new   <= unsigned(v_d(11 downto 0));
            s_wcell <= s_fcell;
            s_f2    <= s_f1;
            -- 4: write
            lb_we <= s_f2;
            lb_wa <= s_wcell;
            lb_wd <= "0000" & std_logic_vector(s_new);

            -- pixel side: the cell stream (the line above's state), two slews across, gain.  They start
            -- from cell 0 at the first pixel and HOLD through blanking (the last pixels of the picture
            -- read the stream after the line end).
            if data_in.avid = '1' and s_lav = '0' then
                s_h1 <= unsigned(lb_q(11 downto 0)) & "0000";
                s_h2 <= unsigned(lb_q(11 downto 0)) & "0000";
            elsif data_in.avid = '1' then
                s_h1 <= f_slew(s_h1, unsigned(lb_q(11 downto 0)) & "0000", s_sh4);
                s_h2 <= f_slew(s_h2, s_h1, s_sh4);
            end if;
            v_c := s_h2(15 downto 6) * s_g;
            if s_src = '1' then s_cam <= v_c(14 downto 0) & '0'; else s_cam <= v_c(15 downto 0); end if;
        end if;
    end process p_src;

    s_io_align_in.y       <= std_logic_vector(o_y);
    s_io_align_in.u       <= std_logic_vector(C_MID);
    s_io_align_in.v       <= std_logic_vector(C_MID);
    s_io_align_in.avid    <= s_sy40(3);
    s_io_align_in.hsync_n <= s_sy40(2);
    s_io_align_in.vsync_n <= s_sy40(1);
    s_io_align_in.field_n <= s_sy40(0);

    -- IO-align pad: video and syncs delayed together, so only the total
    -- latency changes (41 -> 44).
    p_io_align_pad : process(clk)
    begin
        if rising_edge(clk) then
            s_io_align_pad(0) <= s_io_align_in;
            for i in 1 to 2 loop
                s_io_align_pad(i) <= s_io_align_pad(i - 1);
            end loop;
        end if;
    end process p_io_align_pad;

    data_out <= s_io_align_pad(2);

end architecture droste;
