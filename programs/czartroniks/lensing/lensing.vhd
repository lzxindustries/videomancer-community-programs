-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- lensing.vhd  (Hardline, v0.1.0) -- a checkerboard seen through a gravitational lens, in black and white
--
-- Art reference: gravitational lensing; Einstein rings (the "Cosmic Horseshoe"); the lensed checkerboard
-- figures in general-relativity textbooks.  A full-screen checker lies behind an invisible point mass: far
-- away it is barely bent, near the mass the cells stretch round it into a ring of long arcs (the Einstein
-- ring), and inside the ring lies a second, inverted and shrunken image of the whole checker, its cells
-- running down into a grey eye.  An external shear distorts the ring.  The checker slides behind the lens.
--
--   source = image - deflection:  (u, v) = ((x, y) (1 - k) + c - centre + g (X, -Y)) / P,  k = E^2 / r^2
--   in cycles of the period P (x, y relative to the mass c, X, Y to the screen centre; the checker is fixed
--   to the screen, the shear applied about its centre):
--   u = (n - W/2) (1 + g)/P - x k/P                   the far field a per-pixel DDA
--   v = (dy + cy - H/2) (1 - g)/P - y k/P             the far field per line on the serial multiplier
--   x k / P = 2^(log2|x| - 2 (log2 r - log2 E) - log2 P)   (one exp2 table read each; y likewise)
--
-- computed on the Hypnos polar chassis (log2 r from two integer logs, no CORDIC, no divide):
--   Checker              band(u) XOR band(v) = a + b - 2ab of the two coverages (Fine: OR = a + b - ab)
--   Stripes              band(u) alone
--   Negative mass        the deflection reversed (u = x (1 + k) ...): no ring, the checker pours into a
--                        vanishing point (the negative-mass / wormhole lens of Cramer et al. 1995)
--   anti-aliasing        the lens map is a gradient map, so du/dy = dv/dx, and its trace is exactly 2/P
--                        (for either sign of the mass): |grad u| = |du/dx| + |dv/dx|, |grad v| = |dv/dx| +
--                        |2/P - du/dx|, all from the horizontal differences; per family Hypnos's knee and
--                        half-octave width and its one-pixel box filter; cells finer than about 2 px fade to
--                        flat grey (the eye)
--   camera               AC-coupled DUTY: the slewed luma x K6 minus its field mean moves the bands'
--                        thresholds (brighter than the mean: white cells grow; darker: a thin net)
--
--   K1  X        the mass, +-1/2 screen width (detent at the centre)
--   K2  Y        the mass, +-1/2 screen height (detent)
--   K3  Period   the checker period, 360 -> 22.5 virtual px (exponential, clockwise = finer)
--   K4  Shear    external shear g (about the screen centre), bipolar +-0.5 with a centre detent: the cells
--                stretch into bricks one way or the other, the ring distorts
--   K5  Drift    bipolar (Hypnos v1.1.0 Speed): centre +-24 counts = still; the checker slides diagonally
--                (up = toward the lower right), the lensed images stream round the ring; exponential
--                2^-12 .. 2^-2 cycle per field; wraps exactly one period
--   K6  Camera   AC-coupled duty from the slewed luma; 0 = the clean figure
--   S7  Glide    On: X, Y, Period, Shear, Drift's speed, Camera and Mass ease 1/16 per field, never slower
--                than half a count, landing exactly / Off: no easing (the value latched this field)
--   S8  Target   Checker / Stripes
--   S9  Mass     Normal (the Einstein ring and the inverted inner image) / Negative (a vanishing funnel)
--   S10 Weight   Bold (equal bands) / Fine (1/8 lines: a lensed net)
--   S11 Source   Video / Osc (a slow drifting triangle wave in the camera's place, at twice its level)
--   P12 MASS     the Einstein radius E: 30 px (a dimple) .. 270 px (50 %) .. 800 px (the ring wider than the
--                screen is tall, the inverted image filling the frame), virtual
--
-- Chassis: timing / generated avid / log-polar engine / box-filter AA from hypnos.vhd v1.1.0 by way of
-- hardline streamline v0.1.0; the source field (gain table, slews, vertical IIR) after kinetic riley.
-- Luma only: U = V = 512 on every pixel.  One latency (49) in every mode.  22 EBR.
--
-- Stage numbering: stage N = N registers after s_dx.  o_y is stage 47.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.all;
use work.core_pkg.all;
use work.video_stream_pkg.all;
use work.lensing_pkg.all;

architecture lensing of program_top is
    -- IO-align pad: 3 register stages after the program's own output so the
    -- data_in -> data_out latency (49 + 3 = 52 clocks) is a multiple of 4,
    -- as the SDK requires; must match processing_delay_clks in the TOML.
    constant C_PROCESSING_DELAY_CLKS : natural := 52;
    signal s_io_align_in : t_video_stream_yuv444_30b;
    type t_io_align_pad is array (0 to 2) of t_video_stream_yuv444_30b;
    signal s_io_align_pad : t_io_align_pad;

    constant C_MID   : unsigned(9 downto 0) := to_unsigned(512, 10);
    constant C_DB    : integer := 14;                 -- X / Y / Shear / Drift detent deadband
    constant C_GL    : integer := 4;                  -- glide one-pole shift (1/16 per field)
    constant C_GMIN  : integer := 32;                 -- ... never slower than half a knob count per field
    constant C_AMAX  : integer := 27525;              -- the duty excursion clamp, 0.42 cycle (Q16)

    -- TOML defaults (the holds and glides start there)
    constant C_DEF_K1  : integer := 470;
    constant C_DEF_K2  : integer := 490;
    constant C_DEF_K3  : integer := 500;
    constant C_DEF_K4  : integer := 560;
    constant C_DEF_K5  : integer := 680;
    constant C_DEF_K6  : integer := 1023;
    constant C_DEF_P12 : integer := 512;

    constant C_XA   : integer := 5;                   -- log2 hi / lo: stage 8 -> EBR output = stage 14
    constant C_XB   : integer := 4;                   -- flags: stage 19 -> stage 24
    constant C_XC   : integer := 6;                   -- phases + duty: stage 26 -> stage 33
    constant C_XS   : integer := 46;                  -- syncs: delay 49

    attribute no_rw_check : boolean;

    ----------------------------------------------------------------------
    -- field-latched controls + per-field terms
    ----------------------------------------------------------------------
    signal s_init   : std_logic := '1';               -- first field: latch and snap unconditionally
    -- the seven knobs K1 K2 K3 K4 K5 K6 P12 as one ring (hold, Q6 glide): one datapath serves all
    type t_g7 is array(0 to 6) of unsigned(15 downto 0);
    signal r_g : t_g7 := (to_unsigned(C_DEF_K1 * 64, 16), to_unsigned(C_DEF_K2 * 64, 16), to_unsigned(C_DEF_K3 * 64, 16),
                          to_unsigned(C_DEF_K4 * 64, 16), to_unsigned(C_DEF_K5 * 64, 16), to_unsigned(C_DEF_K6 * 64, 16),
                          to_unsigned(C_DEF_P12 * 64, 16));
    signal s_ri     : unsigned(2 downto 0) := (others => '0');
    signal s_rp     : unsigned(1 downto 0) := (others => '0');
    signal s_rh     : unsigned(9 downto 0) := (others => '0');
    signal s_rt     : unsigned(15 downto 0) := (others => '0');
    signal s_kd     : signed(16 downto 0) := (others => '0');
    signal s_glide  : std_logic := '1';               -- S7
    signal s_str    : std_logic := '0';               -- S8  0 Checker / 1 Stripes
    signal s_neg    : std_logic := '0';               -- S9  0 Normal / 1 Negative mass
    signal s_fine   : std_logic := '0';               -- S10 0 Bold / 1 Fine
    signal s_src    : std_logic := '0';               -- S11 0 Video / 1 Osc

    signal s_cx, s_cy : signed(13 downto 0) := (others => '0');
    -- PERIOD
    signal s_lp     : unsigned(11 downto 0) := to_unsigned(1674, 12);  -- log2 P (x pixels), Q8
    signal s_ex     : unsigned(3 downto 0) := to_unsigned(7, 4);
    signal s_isc    : unsigned(3 downto 0) := (others => '0');          -- 1/P: serial shift count
    signal s_nlp14, s_kbt : signed(20 downto 0) := (others => '0');     -- -log2 P (Q14), -log2 P / 2
    signal s_inv    : unsigned(29 downto 0) := (others => '0');          -- 1/P, Q30
    signal s_s2     : unsigned(17 downto 0) := (others => '0');          -- 2/P per pixel, Q16 (the trace)
    -- SHEAR
    signal s_su     : unsigned(17 downto 0) := (others => '0');          -- u per pixel (1 + g)/P, Q18
    signal s_iv8    : signed(22 downto 0) := (others => '0');            -- (1 - g)/P, Q22
    signal s_u0     : unsigned(19 downto 0) := (others => '0');          -- u at pixel -2, Q18
    signal s_v0     : signed(31 downto 0) := (others => '0');            -- the line offset, Q22
    -- MASS
    signal s_lehi   : std_logic := '0';
    signal s_LE     : unsigned(17 downto 0) := to_unsigned(122750, 18);  -- log2 E (x pixels), Q14
    -- camera gain, duty, offsets
    signal s_gain   : unsigned(7 downto 0) := to_unsigned(148, 8);
    signal s_offuv  : unsigned(15 downto 0) := to_unsigned(16384, 16);
    -- the camera's field mean: the sum of the IIR writes, normalised by a per-mode reciprocal
    signal s_msum   : unsigned(27 downto 0) := (others => '0');
    signal s_mean   : unsigned(11 downto 0) := (others => '0');
    -- DRIFT: decode, serial shifter, the phase accumulator (Q20 cycles)
    signal s_vneg, s_vzero : std_logic := '0';
    signal s_av, s_u, s_ls : unsigned(9 downto 0) := (others => '0');
    signal s_spd    : unsigned(19 downto 0) := (others => '0');
    signal s_ssh    : unsigned(3 downto 0) := (others => '0');
    signal s_anim   : unsigned(19 downto 0) := (others => '0');
    -- per-mode constants (timing ID)
    signal s_ls8    : unsigned(8 downto 0) := (others => '0');
    signal s_ls14   : unsigned(14 downto 0) := (others => '0');

    -- vblank sequencer + serial multiplier (loaded by the sequencer and the line start; the accumulator
    -- may start at an offset)
    signal s_seq   : unsigned(7 downto 0) := (others => '0');
    signal s_prev_vsync : std_logic := '1';
    signal s_vs_pulse, s_vs_d : std_logic := '0';
    signal s_saw_avid   : std_logic := '0';
    signal sm_a    : signed(31 downto 0) := (others => '0');
    signal sm_b    : unsigned(15 downto 0) := (others => '0');
    signal sm_acc  : signed(31 downto 0) := (others => '0');
    signal sm_n    : unsigned(4 downto 0) := (others => '0');
    signal t2_a    : unsigned(7 downto 0) := (others => '0');
    signal t2_q, t2_r : std_logic_vector(15 downto 0) := (others => '0');

    ----------------------------------------------------------------------
    -- raster measurement + generated avid (hypnos)
    ----------------------------------------------------------------------
    signal s_xcnt  : unsigned(11 downto 0) := (others => '0');
    signal s_W     : unsigned(11 downto 0) := to_unsigned(720, 12);
    signal s_Wl    : unsigned(11 downto 0) := to_unsigned(720, 12);
    signal s_H     : unsigned(11 downto 0) := to_unsigned(480, 12);
    signal s_ystp  : unsigned(9 downto 0) := to_unsigned(256, 10);
    signal s_mcls  : std_logic_vector(1 downto 0) := "00";
    signal s_lacc  : unsigned(19 downto 0) := (others => '0');
    signal s_avid_q, s_avid_r : std_logic := '0';
    signal s_hs_q, s_hs_r     : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_rsr   : std_logic_vector(2 downto 0) := (others => '0');
    signal g_pc    : unsigned(3 downto 0) := "1000";
    signal g_cnt   : unsigned(11 downto 0) := (others => '0');

    signal s_dx       : signed(14 downto 0) := (others => '0');
    signal s_dyc      : signed(14 downto 0);
    signal s_dyq      : signed(22 downto 0) := (others => '0');   -- dy, Q8 x-pixel units
    signal g_go       : std_logic;
    signal s_newframe : std_logic := '1';
    signal s_lc       : unsigned(4 downto 0) := (others => '1');   -- clocks since the line start (saturating)
    signal s_uu       : unsigned(19 downto 0) := (others => '0');  -- u far field (Q18, mod 4): stage 24
    signal s_vv       : unsigned(17 downto 0) := (others => '0');  -- v far field (Q16, mod 4): stage 24

    ----------------------------------------------------------------------
    -- EBR delay lines (one write, one registered read each)
    ----------------------------------------------------------------------
    type t_dl48 is array(0 to 255) of std_logic_vector(47 downto 0);
    type t_dl16 is array(0 to 255) of std_logic_vector(15 downto 0);
    signal dla  : t_dl48 := (others => (others => '0'));      -- log2 hi, log2 lo, flags (stage 8)
    signal dlb  : t_dl16 := (others => (others => '0'));      -- flags, kbig (stage 19)
    signal dlc  : t_dl48 := (others => (others => '0'));      -- u, v, the duty (stage 26)
    signal dls  : t_dl16 := (others => (others => '0'));      -- generated avid + syncs
    attribute no_rw_check of dla : signal is true;
    attribute no_rw_check of dlb : signal is true;
    attribute no_rw_check of dlc : signal is true;
    attribute no_rw_check of dls : signal is true;
    signal s_wa : unsigned(7 downto 0) := (others => '0');
    signal dla_q, dlc_q : std_logic_vector(47 downto 0) := (others => '0');
    signal dla_d, dlc_d : std_logic_vector(47 downto 0);
    signal dlb_q : std_logic_vector(15 downto 0) := (others => '0');
    signal dlb_d : std_logic_vector(15 downto 0);
    signal dls_q : std_logic_vector(15 downto 0) := x"0006";
    signal dls_d : std_logic_vector(15 downto 0);
    type t_sy is array(46 to 47) of std_logic_vector(3 downto 0);
    signal sy : t_sy := (others => "0110");

    ----------------------------------------------------------------------
    -- [D] source field
    ----------------------------------------------------------------------
    signal s_ox    : unsigned(15 downto 0) := (others => '0');
    signal s_ot    : unsigned(7 downto 0) := (others => '0');
    signal s_oxs   : unsigned(8 downto 0) := to_unsigned(102, 9);
    signal s_rcp   : unsigned(15 downto 0) := to_unsigned(1036, 16);  -- 2^28 / (IIR writes per field)
    signal s_osum  : unsigned(7 downto 0) := (others => '0');
    -- gain table: (level - 16) * gain >> 5 (Osc: level * 2 gain >> 5), refilled every field
    signal wt_ram  : t_dl16 := (others => (others => '0'));
    attribute no_rw_check of wt_ram : signal is true;
    signal wt_ra   : unsigned(7 downto 0);
    signal wt_q    : std_logic_vector(15 downto 0) := (others => '0');
    signal wt_d    : std_logic_vector(15 downto 0);
    signal wt_i    : unsigned(7 downto 0) := (others => '0');
    signal wt_acc  : unsigned(16 downto 0) := (others => '0');
    signal wt_run  : std_logic := '0';
    signal s_sl    : unsigned(9 downto 0) := (others => '0');
    signal s_sv0, s_sv, s_svd : std_logic := '0';
    signal s_col, s_bcol, s_ecol : unsigned(10 downto 0) := (others => '0');
    signal s_bsum, s_eb : unsigned(14 downto 0) := (others => '0');
    signal s_bv, s_ev : std_logic := '0';
    signal lb_ram  : t_dl16 := (others => (others => '0'));
    attribute no_rw_check of lb_ram : signal is true;
    signal lb_q    : std_logic_vector(15 downto 0) := (others => '0');
    signal s_eq, lb_wd : unsigned(15 downto 0) := (others => '0');
    signal lb_wa   : unsigned(7 downto 0) := (others => '0');
    signal lb_we, s_efirst : std_logic := '0';
    -- the duty excursion per 8-px sample (target) and at pixel rate (one-pole), Q16 cycles
    signal s_ct    : signed(15 downto 0) := (others => '0');
    signal s_cv    : signed(15 downto 0) := (others => '0');

    ----------------------------------------------------------------------
    -- pixel pipeline
    ----------------------------------------------------------------------
    -- S1..S8: |dx|,|dy| -> hi/lo -> log2 hi, log2 lo (Q14)
    signal s1_a, s1_b : unsigned(12 downto 0) := (others => '0');
    signal s1_dxs, s1_dys : std_logic := '0';
    signal s2_hi, s2_lo : unsigned(12 downto 0) := (others => '0');
    signal s2_sw, s2_dxs, s2_dys, s2_lz, s2_xz, s2_yz : std_logic := '0';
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
    type t_q is array(3 to 8) of std_logic_vector(5 downto 0);    -- sw, dxs, dys, lz, xz, yz
    signal qsr : t_q := (others => (others => '0'));

    -- S9..S15: u = log2(hi/lo) -> log2 r ; log2|y| - log2 P, log2|x| - log2 P
    signal s9_ua  : unsigned(17 downto 0) := (others => '0');
    signal s10_ia : unsigned(7 downto 0) := (others => '0');
    signal s10_tu, s11_tu, s12_tu : unsigned(4 downto 0) := (others => '0');
    signal ug_q, ugs_q : std_logic_vector(15 downto 0) := (others => '0');
    signal s12_g, s12_gs : std_logic_vector(15 downto 0) := (others => '0');
    signal s13_gp : signed(21 downto 0) := (others => '0');
    signal s13_g  : unsigned(15 downto 0) := (others => '0');
    signal s14_g  : unsigned(13 downto 0) := (others => '0');
    signal s15_lr : unsigned(17 downto 0) := (others => '0');    -- log2 r (x pixels), Q14
    signal s15_ey, s15_ex, s16_ey, s16_ex : signed(20 downto 0) := (others => '0');
    signal s15_f  : std_logic_vector(3 downto 0) := "0000";      -- xs, ys, xz, yz
    type t_f is array(16 to 19) of std_logic_vector(3 downto 0);
    signal fsr : t_f := (others => (others => '0'));

    -- S16..S19: dL ; the exp2 exponents ; kbig
    signal s16_dl : signed(19 downto 0) := (others => '0');
    signal s17_ey, s17_ex : signed(20 downto 0) := (others => '0');
    signal s17_kb, s18_kb, s19_kb : std_logic := '0';
    signal ksr     : std_logic_vector(24 to 31) := (others => '0');  -- kbig after the B line

    -- S18..S24: the two exp2 chains: 0 = y k / P, 1 = x k / P (18 bits each, mod 4 cycles)
    type t_s6x2  is array(0 to 1) of signed(5 downto 0);
    type t_u21x2 is array(0 to 1) of unsigned(20 downto 0);
    type t_u16x2 is array(0 to 1) of unsigned(15 downto 0);
    type t_u14x2 is array(0 to 1) of unsigned(13 downto 0);
    type t_u10x2 is array(0 to 1) of unsigned(9 downto 0);
    type t_u11x2 is array(0 to 1) of unsigned(10 downto 0);
    type t_u9x2  is array(0 to 1) of unsigned(8 downto 0);
    type t_u8x2  is array(0 to 1) of unsigned(7 downto 0);
    type t_u6x2  is array(0 to 1) of unsigned(5 downto 0);
    type t_u4x2  is array(0 to 1) of unsigned(3 downto 0);
    type t_u2x2  is array(0 to 1) of unsigned(1 downto 0);
    type t_v16x2 is array(0 to 1) of std_logic_vector(15 downto 0);
    type t_bx2   is array(0 to 1) of std_logic;
    type t_u19x2 is array(0 to 1) of unsigned(18 downto 0);
    type t_u5x2  is array(0 to 1) of unsigned(4 downto 0);
    type t_u3x2  is array(0 to 1) of unsigned(2 downto 0);
    type t_s9x2  is array(0 to 1) of signed(8 downto 0);
    type t_s8x2  is array(0 to 1) of signed(7 downto 0);
    type t_u15x2 is array(0 to 1) of unsigned(14 downto 0);
    signal s18_xa  : t_u8x2 := (others => (others => '0'));
    signal s18_t, s19_t, s20_t : t_u6x2 := (others => (others => '0'));
    signal s18_k, s19_k, s20_k, s21_k, s22_k : t_s6x2 := (others => (others => '0'));
    signal exm_q, exs_q : t_v16x2 := (others => (others => '0'));
    signal s20_m, s21_m, s22_mt : t_u16x2 := (others => (others => '0'));
    signal s20_s   : t_u8x2 := (others => (others => '0'));
    signal s21_ep  : t_u14x2 := (others => (others => '0'));
    signal s23_y1  : t_u21x2 := (others => (others => '0'));
    signal s23_f   : t_u2x2 := (others => (others => '0'));
    signal s24_my, s24_mx : unsigned(17 downto 0) := (others => '0');

    -- S25..S28: u, v ; the camera duty ; differences ; magnitudes ; the two gradient norms ; phases
    signal s25_u, s25_v, s26_u, s26_v : unsigned(17 downto 0) := (others => '0');
    signal s26_a   : signed(15 downto 0) := (others => '0');
    signal s26_du, s26_dv : unsigned(17 downto 0) := (others => '0');
    signal s27_mdu, s27_mdv, s27_mt : unsigned(16 downto 0) := (others => '0');
    signal s28_g   : t_u19x2 := (others => (others => '0'));

    -- S29..S33: per family: H8 = log2 of the norm, the Weight knee, the half-octave width
    signal s29_p   : t_u5x2 := (others => (others => '0'));
    signal s29_m   : t_u3x2 := (others => (others => '0'));
    signal s29_nz  : t_bx2 := (others => '0');
    signal s30_h   : t_s9x2 := (others => (others => '0'));
    signal s31_c0, s31_c1 : t_s8x2 := (others => (others => '0'));
    signal s31_fl  : t_bx2 := (others => '0');
    signal s32_ri, s33_ri, s34_ri, s35_ri, s36_ri : t_u4x2 := (others => (others => '0'));
    signal s32_rh, s33_rh, s34_rh, s35_rh, s36_rh, s37_rh : t_bx2 := (others => '0');
    signal s32_sat : t_bx2 := (others => '0');
    signal s33_wh  : t_u15x2 := (others => (others => '1'));

    -- S34..S39: one-pixel box filter -> coverage 0..256 (0 = u or the squares, 1 = v), duty per pixel
    signal s34_lo, s34_hi, s35_mh, s36_n : t_u16x2 := (others => (others => '0'));
    signal s34_D   : t_u16x2 := (others => (others => '0'));
    type t_s18x2 is array(0 to 1) of signed(17 downto 0);
    signal s35_ml  : t_s18x2 := (others => (others => '0'));
    signal s35_full, s36_full, s37_full, s38_full : t_bx2 := (others => '0');
    signal s37_nsh : t_u10x2 := (others => (others => '0'));
    signal s38_cp  : t_u11x2 := (others => (others => '0'));
    signal s39_cov : t_u9x2 := (others => (others => '0'));

    -- S40..S47: weave, shadow, luma, output conditioning
    signal s40_pp  : unsigned(9 downto 0) := (others => '0');
    signal s40_ab  : unsigned(5 downto 0) := (others => '0');
    signal s40_a   : unsigned(8 downto 0) := (others => '0');
    signal s41_c, s42_c : unsigned(8 downto 0) := (others => '0');
    signal s43_y, s44_y, s45_y, s45_f, s46_y : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal o_y     : unsigned(9 downto 0) := to_unsigned(64, 10);

    -- the half filter width w / 2 (Q16) for a reciprocal 2^ri * {1, sqrt 2}: w = {64, 91} << (10 - ri - rh), 0 -> 1
    -- (a 5-input decode per bit instead of a barrel shifter)
    function f_wh(ri : unsigned(3 downto 0); rh : std_logic) return unsigned is
        variable v_sh : integer range -9 to 10;
        variable v_m  : integer range 0 to 127;
        variable v_w  : integer range 0 to 131071;
        variable v_r  : unsigned(14 downto 0);
    begin
        v_r := (others => '0');
        for i in 0 to 15 loop
            for h in 0 to 1 loop
                if to_integer(ri) = i and ((h = 1 and rh = '1') or (h = 0 and rh = '0')) then
                    v_sh := 10 - i - h;
                    if h = 1 then v_m := 91; else v_m := 64; end if;
                    if v_sh >= 0 then v_w := (v_m * (2 ** v_sh)) mod 65536; else v_w := v_m / (2 ** (-v_sh)); end if;
                    if v_w = 0 then v_w := 1; end if;
                    v_r := to_unsigned(v_w / 2, 15);
                end if;
            end loop;
        end loop;
        return v_r;
    end function;

    -- Exact signed product a * m, radix-4 Booth on m (hypnos), one stage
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

    ------------------------------------------------------------------------
    -- raster measurement + GENERATED AVID (hypnos / cubist v0.3.3): start 2 or 3 clocks after the
    -- source's first avid rise, whichever keeps the hsync -> start parity, fixed field-latched width.
    ------------------------------------------------------------------------
    g_go <= '1' when (g_sel = '0' and g_rsr(1) = '1') or (g_sel = '1' and g_rsr(2) = '1') else '0';
    p_measure : process(clk)
    begin
        if rising_edge(clk) then
            s_avid_q <= data_in.avid;
            s_avid_r <= data_in.avid and not s_avid_q;
            s_hs_q   <= data_in.hsync_n;
            s_hs_r   <= s_hs_q and not data_in.hsync_n;

            -- per-mode steps from the timing ID (decoded free-running): s_ystp = the field-line
            -- pitch in x-pixel units (Q8); the camera mean's reciprocal; the Osc step; log2 of the x step
            case to_integer(unsigned(registers_in(8)(3 downto 0))) is
                when 0          => s_ystp <= to_unsigned(569, 10); s_mcls <= "10"; s_rcp <= to_unsigned(12274, 16);  -- 480i
                when 4          => s_ystp <= to_unsigned(288, 10); s_mcls <= "10"; s_rcp <= to_unsigned(6214, 16);   -- 480p
                when 8          => s_ystp <= to_unsigned(480, 10); s_mcls <= "10"; s_rcp <= to_unsigned(10356, 16);  -- 576i
                when 12         => s_ystp <= to_unsigned(240, 10); s_mcls <= "10"; s_rcp <= to_unsigned(5178, 16);   -- 576p
                when 5 | 6 | 14 => s_ystp <= to_unsigned(256, 10); s_mcls <= "01"; s_rcp <= to_unsigned(2330, 16);   -- 720p
                when 1 | 2 | 10 => s_ystp <= to_unsigned(512, 10); s_mcls <= "00"; s_rcp <= to_unsigned(2071, 16);   -- 1080i
                when others     => s_ystp <= to_unsigned(256, 10); s_mcls <= "00"; s_rcp <= to_unsigned(1036, 16);   -- 1080p
            end case;
            case s_mcls is
                when "10"   => s_oxs <= to_unsigned(204, 9); s_ls8 <= to_unsigned(256, 9); s_ls14 <= to_unsigned(16384, 15);
                when "01"   => s_oxs <= to_unsigned(153, 9); s_ls8 <= to_unsigned(150, 9); s_ls14 <= to_unsigned(9585, 15);
                when others => s_oxs <= to_unsigned(102, 9); s_ls8 <= to_unsigned(0, 9);   s_ls14 <= to_unsigned(0, 15);
            end case;

            if data_in.avid = '1' then
                s_xcnt <= s_xcnt + 1;
            elsif s_avid_q = '1' then                 -- avid just fell
                if s_xcnt > 16 and (s_xcnt > s_W + 2 or s_xcnt + 2 < s_W) then
                    s_W <= s_xcnt;
                end if;
                s_xcnt <= (others => '0');
                s_lacc <= s_lacc + s_ystp;
            end if;
            if s_vs_pulse = '1' then
                if s_lacc(19 downto 8) > 8 then
                    s_H <= s_lacc(19 downto 8);
                end if;
                s_lacc <= (others => '0');
            end if;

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
            if g_go = '1' then
                g_avid <= '1';
                g_cnt  <= (others => '0');
            elsif g_avid = '1' then
                if g_cnt + 1 >= s_Wl then g_avid <= '0'; end if;
                g_cnt <= g_cnt + 1;
            end if;
        end if;
    end process p_measure;

    ------------------------------------------------------------------------
    -- per-field control latch + vblank sequencer (one small op per state).  The field tick is the
    -- first vsync EDGE after active video (analog vsync serrates).
    ------------------------------------------------------------------------
    p_frame : process(clk)
        variable v_raw  : unsigned(9 downto 0);
        variable v_e    : signed(10 downto 0);
        variable v_t    : unsigned(15 downto 0);
        variable v_st   : signed(15 downto 0);
        variable v_gn   : unsigned(15 downto 0);
        variable v_u11  : unsigned(10 downto 0);
        variable v_m7   : unsigned(6 downto 0);
        variable v_d16  : unsigned(15 downto 0);
        variable v_dh   : signed(13 downto 0);
        variable v_g    : signed(15 downto 0);
    begin
        if rising_edge(clk) then
            s_prev_vsync <= data_in.vsync_n;
            s_vs_pulse   <= '0';
            s_vs_d       <= s_vs_pulse;
            -- the serial multiplier: sm_acc += sm_a while bits of sm_b remain (16 clocks after a load)
            if sm_n /= 0 then
                if sm_b(0) = '1' then sm_acc <= sm_acc + sm_a; end if;
                sm_a <= shift_left(sm_a, 1);
                sm_b <= shift_right(sm_b, 1);
                sm_n <= sm_n - 1;
            end if;
            if data_in.avid = '1' then s_saw_avid <= '1'; end if;

            -- the camera's field sum: the IIR writes (>> 4), accumulated over the active picture (normalised to the
            -- mean on the serial multiplier at sequencer state 79, cleared at 62; no writes happen in the vblank)
            if lb_we = '1' then
                s_msum <= s_msum + resize(lb_wd(15 downto 4), 28);
            end if;

            -- DRIFT mantissa << (octave + 2), one bit per clock (Hypnos); loaded at sequencer state 225
            -- (a negative speed loads the one's complement and shifts in ones: -(m << k) - 1)
            if s_ssh /= 0 then
                s_spd <= s_spd(18 downto 0) & s_vneg;
                s_ssh <= s_ssh - 1;
            end if;
            if s_seq = 225 and data_in.avid = '0' then
                if s_vzero = '1' then s_spd <= (others => '0'); s_ssh <= (others => '0');
                else
                    v_m7 := '1' & s_ls(5 downto 0);                  -- 64 + f
                    if s_vneg = '1' then v_m7 := not v_m7; end if;
                    s_spd <= (19 downto 9 => s_vneg) & v_m7 & s_vneg & s_vneg;   -- (64 + f) << 2, signed
                    s_ssh <= s_ls(9 downto 6);
                end if;
            end if;
            -- v far field for each line on the serial multiplier, started 2 clocks into the line (|dy| is
            -- then at stage 1): |dy| x ((1 - g)/P, or its one's complement above the mass), the accumulator
            -- starting at the line offset; read 23 clocks into the line (stage 24 of pixel -2)
            if s_lc = 1 then
                if s1_dys = '1' then sm_a <= not resize(s_iv8, 32); else sm_a <= resize(s_iv8, 32); end if;
                sm_b <= resize(s1_b, 16); sm_acc <= s_v0; sm_n <= to_unsigned(16, 5);
            end if;
            -- 1/P: the table value shifted left one bit per clock (loaded at state 223)
            if s_isc /= 0 then
                s_inv <= s_inv(28 downto 0) & '0';
                s_isc <= s_isc - 1;
            end if;

            if data_in.vsync_n = '0' and s_prev_vsync = '1' and s_saw_avid = '1' then
                s_vs_pulse <= '1';
                s_saw_avid <= '0';
                s_glide <= registers_in(6)(0);
                s_str   <= registers_in(6)(1);
                s_neg   <= registers_in(6)(2);
                s_fine  <= registers_in(6)(3);
                s_src   <= registers_in(6)(4);
                s_Wl    <= s_W;
                s_seq   <= to_unsigned(250, 8);
                s_ri    <= (others => '0');
                s_rp    <= (others => '0');

            elsif s_seq /= 0 and data_in.avid = '0' then
                s_seq <= s_seq - 1;

                -- KNOB RING (states 249 .. 229, three per knob): +-1-count hold against pot jitter (about the
                -- glided value, which lands exactly on the held target), then
                -- the glide: 1/16 of the gap per field, never slower than half a count, landing exactly.
                -- Glide off (or the first field): the held value itself, the same field.
                if s_seq <= 249 and s_seq >= 229 then
                    case s_rp is
                        when "00" =>
                            case to_integer(s_ri) is
                                when 0      => v_raw := unsigned(registers_in(0));
                                when 1      => v_raw := unsigned(registers_in(1));
                                when 2      => v_raw := unsigned(registers_in(2));
                                when 3      => v_raw := unsigned(registers_in(3));
                                when 4      => v_raw := unsigned(registers_in(4));
                                when 5      => v_raw := unsigned(registers_in(5));
                                when others => v_raw := unsigned(registers_in(7));
                            end case;
                            v_e := signed('0' & v_raw) - signed('0' & r_g(0)(15 downto 6));
                            if s_init = '1' or (v_e /= 0 and v_e /= 1 and v_e /= -1) then s_rh <= v_raw; else s_rh <= r_g(0)(15 downto 6); end if;
                            s_rp <= "01";
                        when "01" =>
                            -- X, Y, Shear and Drift: a detent at the centre
                            if (s_ri(2 downto 1) = "00" or s_ri = 3 or s_ri = 4) and s_rh > 512 - C_DB and s_rh < 512 + C_DB then
                                v_t := to_unsigned(32768, 16);
                            else v_t := s_rh & "000000"; end if;
                            s_rt <= v_t;
                            s_kd <= signed('0' & v_t) - signed('0' & r_g(0));
                            s_rp <= "10";
                        when others =>
                            if s_kd < 16 * C_GMIN and s_kd > -16 * C_GMIN then
                                if s_kd(16) = '0' then v_st := to_signed(C_GMIN, 16); else v_st := to_signed(-C_GMIN, 16); end if;
                            else
                                v_st := resize(shift_right(s_kd, C_GL), 16);
                            end if;
                            if s_glide = '0' or s_init = '1' or (s_kd <= C_GMIN and s_kd >= -C_GMIN) then v_gn := s_rt;
                            else v_gn := unsigned(signed(r_g(0)) + v_st); end if;
                            for i in 0 to 5 loop
                                r_g(i) <= r_g(i + 1);
                            end loop;
                            r_g(6) <= v_gn;
                            s_ri <= s_ri + 1;
                            s_rp <= "00";
                    end case;
                end if;

                case to_integer(s_seq) is
                    -- the mass: cx = W/2 + (K1 - 512) Wv / 1024 (serial) ; DRIFT (K5, Hypnos v1.1.0 shape):
                    -- bipolar, |v| < 24 counts = still; exponential, 2^-12 .. 2^-2 cycle per field
                    -- (piecewise-linear mantissa 1 + f/64, octave = ls / 64)
                    when 228 =>
                        sm_a <= resize(signed((not r_g(0)(15)) & r_g(0)(14 downto 3)), 32);   -- (g - 32768) >> 3
                        case s_mcls is
                            when "10"   => sm_b <= to_unsigned(960, 16);
                            when "01"   => sm_b <= to_unsigned(1280, 16);
                            when others => sm_b <= to_unsigned(1920, 16);
                        end case;
                        sm_acc <= (others => '0'); sm_n <= to_unsigned(16, 5);
                        s_vneg <= not r_g(4)(15);
                        if r_g(4)(15) = '1' then s_av <= '0' & r_g(4)(14 downto 6);
                        else                     s_av <= '0' & not r_g(4)(14 downto 6); end if;
                    -- PERIOD: log2 P = 2174 - K3 (Q8, virtual px: 360 -> 22.5) - log2(x step)
                    when 227 =>
                        s_lp <= to_unsigned(2174, 12) - resize(r_g(2)(15 downto 6), 12) - resize(s_ls8, 12);
                        v_u11 := resize(s_av, 11) - 24;              -- u = |v| - 24; the borrow is the dead zone
                        s_vzero <= v_u11(10);
                        s_u <= v_u11(9 downto 0);
                    when 226 =>
                        s_nlp14 <= to_signed(0, 21) - signed(resize(s_lp & "000000", 21));
                        t2_a <= (not s_lp(7 downto 0)) + 1;                                 -- (-j) & 255
                        if s_lp(7 downto 0) = 0 then s_ex <= s_lp(11 downto 8);
                        else s_ex <= s_lp(11 downto 8) + 1; end if;
                        s_ls <= s_u + shift_right(s_u, 2) + shift_right(s_u, 4);
                    -- (225: the drift shifter loads, above)
                    when 225 =>
                        s_kbt <= shift_right(s_nlp14, 1);
                    -- 1/P = 2^((-j & 255) / 256) / 2^ex  (Q30): the table value, then 15 - ex serial shifts
                    when 223 =>
                        s_inv <= resize(unsigned(t2_r), 30);
                        s_isc <= to_unsigned(15, 4) - s_ex;
                    -- the phase accumulator (one cycle = 2^20, wraps forever without a seam) ; offsets
                    -- centre each ink band on the integer levels.  Checker: the drift slides u and v (the
                    -- checker moves diagonally); Squares: the drift moves the squares' phase
                    when 212 =>
                        s_anim <= s_anim + s_spd;
                    when 211 =>
                        if s_fine = '1' then v_d16 := to_unsigned(4096, 16); else v_d16 := to_unsigned(16384, 16); end if;
                        v_d16 := v_d16 - s_anim(19 downto 4);
                        s_offuv <= v_d16;
                    when 209 =>
                        s_cx <= signed(resize(s_W(11 downto 1), 14)) + resize(shift_right(sm_acc, 13), 14);
                        sm_a <= resize(signed((not r_g(1)(15)) & r_g(1)(14 downto 3)), 32); sm_b <= resize(s_H, 16);
                        sm_acc <= (others => '0'); sm_n <= to_unsigned(16, 5);
                    when 208 =>
                        s_s2 <= resize(s_inv(29 downto 13), 18);        -- 2/P per pixel, Q16 (inv >> 13)
                    -- SHEAR (about the screen centre): (1 +- g)/P = (inv >> 14) (16384 + K4q / 2 or 49152 - K4q / 2),
                    -- g = (K4 - 512) / 1024; u steps by (1 + g)/P per pixel, v by (1 - g)/P per x-pixel row
                    when 190 =>
                        s_cy <= signed(resize(s_H(11 downto 1), 14)) + resize(shift_right(sm_acc, 13), 14);
                        sm_a <= signed(resize(s_inv(29 downto 14), 32)); sm_b <= to_unsigned(16384, 16) + shift_right(r_g(3), 1);
                        sm_acc <= (others => '0'); sm_n <= to_unsigned(16, 5);
                    when 172 =>
                    -- u at pixel -2 (Q22): offuv - (W/2 + 2) (1 + g)/P (one's complement of the factor)
                        s_su <= unsigned(sm_acc(30 downto 13));                -- Q18
                        sm_a <= resize(signed(not sm_acc(31 downto 9)), 32);
                        sm_b <= resize(s_W(11 downto 1), 16) + 2;
                        sm_acc <= signed(shift_left(resize(s_offuv, 32), 6)); sm_n <= to_unsigned(16, 5);
                    when 154 =>
                        s_u0 <= unsigned(sm_acc(23 downto 4));
                        sm_a <= signed(resize(s_inv(29 downto 14), 32)); sm_b <= to_unsigned(49152, 16) - shift_right(r_g(3), 1);
                        sm_acc <= (others => '0'); sm_n <= to_unsigned(16, 5);
                    when 136 =>
                        s_iv8  <= resize(sm_acc(31 downto 9), 23);             -- (1 - g)/P, Q22
                    -- the v line offset (Q22): offuv + (cy - H/2) (1 - g)/P
                    when 135 =>
                        v_dh := s_cy - signed(resize(s_H(11 downto 1), 14));
                        if v_dh(13) = '1' then sm_a <= not resize(s_iv8, 32); v_dh := to_signed(0, 14) - v_dh;
                        else sm_a <= resize(s_iv8, 32); end if;
                        sm_b <= unsigned(resize(v_dh, 16));
                        sm_acc <= signed(shift_left(resize(s_offuv, 32), 6)); sm_n <= to_unsigned(16, 5);
                    when 118 =>
                        s_v0 <= sm_acc;
                    -- MASS: log2 E = 4.91 + 3.17 t (t < 1/2) or 8.08 + 1.57 (t - 1/2) octaves (virtual px)
                    when 117 =>
                        s_lehi <= r_g(6)(15);
                        if r_g(6)(15) = '0' then sm_a <= signed(resize(r_g(6), 32)); sm_b <= to_unsigned(3246, 16);
                        else sm_a <= signed(resize(r_g(6)(14 downto 0), 32)); sm_b <= to_unsigned(1605, 16); end if;
                        sm_acc <= (others => '0'); sm_n <= to_unsigned(16, 5);
                    -- CAMERA gain = K6 149 / 1024 (0 .. 148); the table refill starts at state 82
                    when 100 =>
                        if s_lehi = '0' then s_LE <= to_unsigned(80396, 18) + unsigned(sm_acc(28 downto 11)) - resize(s_ls14, 18);
                        else s_LE <= to_unsigned(132335, 18) + unsigned(sm_acc(28 downto 11)) - resize(s_ls14, 18); end if;
                        sm_a <= signed(resize(r_g(5)(15 downto 6), 32)); sm_b <= to_unsigned(149, 16);
                        sm_acc <= (others => '0'); sm_n <= to_unsigned(16, 5);
                    when 83 =>
                        s_gain <= unsigned(sm_acc(17 downto 10));
                    when 80 => s_init <= '0';
                    -- the camera's field mean = (sum >> 12) x 2^28 / writes >> 16
                    when 79 =>
                        sm_a <= signed(resize(s_msum(27 downto 12), 32)); sm_b <= s_rcp;
                        sm_acc <= (others => '0'); sm_n <= to_unsigned(16, 5);
                    when 62 =>
                        s_mean <= unsigned(sm_acc(27 downto 16));
                        s_msum <= (others => '0');
                    when others => null;
                end case;
            end if;
        end if;
    end process p_frame;

    ------------------------------------------------------------------------
    -- coordinate accumulators on the GENERATED avid (hypnos): dx in real pixels (it starts at pixel -2
    -- so pixel -1 has a real left neighbour for the gradient, and runs on through the blanking), dy in
    -- x-pixel units.  The u DDA runs 24 clocks behind (stage 24); v is loaded per line from the serial
    -- multiplier at the same point.
    ------------------------------------------------------------------------
    p_acc : process(clk)
        variable v_dy0 : signed(22 downto 0);
    begin
        if rising_edge(clk) then
            if g_go = '1' then
                if s_newframe = '1' then
                    v_dy0 := shift_left(resize(-s_cy, 23), 8);
                    v_dy0(7) := '1';                                   -- +0.5
                    s_dyq <= v_dy0;
                    s_newframe <= '0';
                else
                    s_dyq <= s_dyq + signed(resize(s_ystp, 23));
                end if;
                s_dx <= not resize(s_cx, 15) - 1;                     -- -cx - 2
            else
                s_dx <= s_dx + 1;
            end if;
            if s_vs_pulse = '1' then s_newframe <= '1'; end if;

            if g_go = '1' then s_lc <= (others => '0');
            elsif s_lc /= 31 then s_lc <= s_lc + 1; end if;
            if s_lc = 23 then
                s_uu <= s_u0;
                s_vv <= unsigned(sm_acc(23 downto 6));
            else
                s_uu <= s_uu + resize(s_su, 20);
            end if;
        end if;
    end process p_acc;
    s_dyc <= s_dyq(22 downto 8);

    ------------------------------------------------------------------------
    -- EBR delay lines.  Write address = free-running counter; each read runs X behind it (never the
    -- written address).
    ------------------------------------------------------------------------
    dla_d <= "000000" & qsr(8) & std_logic_vector(s8_ll) & std_logic_vector(s8_lh);
    dlb_d <= "00000000000" & s19_kb & fsr(19);
    dlc_d <= std_logic_vector(s26_a) & std_logic_vector(s26_v(15 downto 0)) & std_logic_vector(s26_u(15 downto 0));
    dls_d <= x"000" & g_avid & data_in.hsync_n & data_in.vsync_n & data_in.field_n;
    p_dl : process(clk)
    begin
        if rising_edge(clk) then
            s_wa <= s_wa + 1;
            dla(to_integer(s_wa)) <= dla_d;
            dla_q <= dla(to_integer(s_wa - C_XA));
            dlb(to_integer(s_wa)) <= dlb_d;
            dlb_q <= dlb(to_integer(s_wa - C_XB));
            dlc(to_integer(s_wa)) <= dlc_d;
            dlc_q <= dlc(to_integer(s_wa - C_XC));
            dls(to_integer(s_wa)) <= dls_d;
            dls_q <= dls(to_integer(s_wa - C_XS));
            sy(46) <= dls_q(3 downto 0);
            sy(47) <= sy(46);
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
            exm_q(0) <= C_EXM(to_integer(s18_xa(0)));
            exs_q(0) <= C_EXS(to_integer(s18_xa(0)));
            exm_q(1) <= C_EXM(to_integer(s18_xa(1)));
            exs_q(1) <= C_EXS(to_integer(s18_xa(1)));
            t2_q  <= C_T2(to_integer(t2_a));
            t2_r  <= t2_q;
        end if;
    end process p_rom;

    ------------------------------------------------------------------------
    -- [D] SOURCE FIELD (kinetic riley): luma or the Osc wave -> x K6 (a table refilled every field:
    -- (level - 16) * gain >> 5, Osc level * 2 gain >> 5) -> horizontal one-pole (1/8 per pixel), reloaded at
    -- every line start -> vertical 1/16 IIR on every 8th column -> linear interpolation back to pixel
    -- rate.  s_cv is the AC-coupled duty excursion in Q16 cycles (white at 100 %: 2.0 less the field mean,
    -- clamped to 0.42); it is tapped unaligned (the camera is never shown).
    ------------------------------------------------------------------------
    wt_d  <= x"03FF" when wt_acc(16 downto 15) /= "00" else "000000" & std_logic_vector(wt_acc(14 downto 5));
    wt_ra <= s_osum when s_src = '1' else unsigned(data_in.y(9 downto 2));
    p_src : process(clk)
        variable v_hd, v_hn : signed(16 downto 0);
        variable v_xa  : signed(19 downto 0);
        variable v_cd  : signed(16 downto 0);
        variable v_d   : signed(17 downto 0);
        variable v_a   : signed(17 downto 0);
        variable v_x   : unsigned(6 downto 0);
        variable v_g   : unsigned(8 downto 0);
    begin
        if rising_edge(clk) then
            -- RAMs (one write each)
            wt_q <= wt_ram(to_integer(wt_ra));
            if wt_run = '1' then wt_ram(to_integer(wt_i)) <= wt_d; end if;
            lb_q <= lb_ram(to_integer(s_col(10 downto 3)));
            if lb_we = '1' then lb_ram(to_integer(lb_wa)) <= std_logic_vector(lb_wd); end if;

            -- gain table fill (vblank, 256 clocks after the sequencer has the gain): entry i =
            -- (max(i - 16, 0) * gain) >> 5, by accumulation; Osc: (i * 2 gain) >> 5; clamped at 1023
            if s_src = '1' then v_g := s_gain & '0'; else v_g := '0' & s_gain; end if;
            if s_seq = 82 then
                wt_run <= '1'; wt_i <= (others => '0'); wt_acc <= (others => '0');
            elsif wt_run = '1' then
                if s_src = '1' or wt_i(7 downto 4) /= "0000" then wt_acc <= wt_acc + v_g; end if;
                wt_i <= wt_i + 1;
                if wt_i = 255 then wt_run <= '0'; end if;
            end if;

            -- oscillator: a triangle wave across the screen, 640 virtual px, drifting (it stands in for a moving camera)
            if data_in.avid = '1' then
                s_ox <= s_ox + s_oxs;
            elsif s_avid_q = '1' then
                s_ox <= shift_left(resize(s_ot, 16), 7);
            end if;
            if s_vs_pulse = '1' then s_ot <= s_ot + 1; end if;
            if s_vs_d = '1' then
                s_ox <= shift_left(resize(s_ot, 16), 7);
            end if;
            if s_ox(15) = '1' then v_x := not s_ox(14 downto 8); else v_x := s_ox(14 downto 8); end if;
            s_osum <= v_x & '0';

            -- the source sample (10 bits), already scaled by K6: fabric copy of the table read
            s_sl <= unsigned(wt_q(9 downto 0));
            s_sv0 <= data_in.avid; s_sv <= s_sv0; s_svd <= s_sv;
            if s_sv = '1' then s_col <= s_col + 1; else s_col <= (others => '0'); end if;

            -- horizontal one-pole, 1/8 per pixel, in 16x the sample (loaded with the first sample of a line)
            if s_sv = '1' and s_svd = '0' then
                s_bsum <= shift_left(resize(s_sl, 15), 4);
            elsif s_sv = '1' then
                v_hd := signed(resize(shift_left(resize(s_sl, 15), 4), 17)) - signed(resize(s_bsum, 17)) + 4;
                v_hn := signed(resize(s_bsum, 17)) + shift_right(v_hd, 3);
                s_bsum <= unsigned(v_hn(14 downto 0));
            end if;
            s_bv <= s_sv; s_bcol <= s_col;

            -- vertical IIR on every 8th column: q += (box - q + 8) >> 4
            s_eb <= s_bsum; s_eq <= unsigned(lb_q);
            if s_bv = '1' and s_bcol(2 downto 0) = "111" then s_ev <= '1'; else s_ev <= '0'; end if;
            s_ecol <= s_bcol;
            v_d := signed(resize(s_eb, 18)) - signed(resize(s_eq, 18)) + 8;
            v_a := signed(resize(s_eq, 18)) + shift_right(v_d, 4);
            lb_wd <= unsigned(v_a(15 downto 0));
            lb_we <= s_ev; lb_wa <= s_ecol(10 downto 3);
            if s_ecol(10 downto 3) = 0 then s_efirst <= '1'; else s_efirst <= '0'; end if;


            -- the duty excursion: each 8-px sample less the field mean, clamped to +-0.42 cycle, then smoothed to
            -- pixel rate by a one-pole (1/4 per pixel); the first sample of a line loads directly
            v_xa := signed(resize(lb_wd & "000", 20)) - signed(resize(s_mean & "0000000", 20));
            if v_xa > C_AMAX then v_xa := to_signed(C_AMAX, 20);
            elsif v_xa < -C_AMAX then v_xa := to_signed(-C_AMAX, 20); end if;
            v_cd := resize(s_ct, 17) - resize(s_cv, 17);
            s_cv <= s_cv + resize(shift_right(v_cd, 2), 16);
            if lb_we = '1' then
                s_ct <= v_xa(15 downto 0);
                if s_efirst = '1' then s_cv <= v_xa(15 downto 0); end if;
            end if;
        end if;
    end process p_src;

    ------------------------------------------------------------------------
    -- S1..S8: |dx|,|dy| (13-bit), hi = max, lo = min, and their log2 (Q14)  (hypnos)
    ------------------------------------------------------------------------
    p_logs : process(clk)
        variable va, vb : unsigned(14 downto 0);
        variable vh, vl : unsigned(12 downto 0);
        variable mh, ml : integer range 0 to 12;
    begin
        if rising_edge(clk) then
            va := unsigned(abs(s_dx));
            vb := unsigned(abs(s_dyc));
            s1_a <= va(12 downto 0);          -- the mass stays within the picture's reach: no clamp
            s1_b <= vb(12 downto 0);
            s1_dxs <= s_dx(14);
            s1_dys <= s_dyc(14);
            -- S2
            if s1_a >= s1_b then s2_hi <= s1_a; s2_lo <= s1_b; s2_sw <= '0';
            else                 s2_hi <= s1_b; s2_lo <= s1_a; s2_sw <= '1'; end if;
            if s1_a = 0 or s1_b = 0 then s2_lz <= '1'; else s2_lz <= '0'; end if;
            if s1_a = 0 then s2_xz <= '1'; else s2_xz <= '0'; end if;
            if s1_b = 0 then s2_yz <= '1'; else s2_yz <= '0'; end if;
            s2_dxs <= s1_dxs;
            s2_dys <= s1_dys;
            -- S3: msb (the exact centre reads as 1)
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
            -- S8
            s8_lh <= shift_left(resize(s7_mh, 18), 14) + resize(s7_lvh, 18) + resize(shift_right(s7_lph, 4), 18);
            s8_ll <= shift_left(resize(s7_ml, 18), 14) + resize(s7_lvl, 18) + resize(shift_right(s7_lpl, 4), 18);

            qsr(3) <= s2_sw & s2_dxs & s2_dys & s2_lz & s2_xz & s2_yz;
            for i in 4 to 8 loop qsr(i) <= qsr(i - 1); end loop;
        end if;
    end process p_logs;

    ------------------------------------------------------------------------
    -- S9..S15: u = log2(hi/lo) ; log2 r = log2 hi + 0.5 log2(1 + 4^-u) (EBR table, interpolated)
    -- (hypnos) ; log2|y| - log2 P and log2|x| - log2 P from the delay line (the swap picks which is which)
    ------------------------------------------------------------------------
    p_polar : process(clk)
        variable vu   : unsigned(17 downto 0);
        variable q    : std_logic_vector(5 downto 0);
        variable vlh, vll, vly, vlx : unsigned(17 downto 0);
    begin
        if rising_edge(clk) then
            -- S9
            vu := s8_lh - s8_ll;
            if qsr(8)(2) = '1' then vu := to_unsigned(16 * 16384 - 1, 18); end if;
            s9_ua <= vu;
            -- S10
            s10_ia <= s9_ua(17 downto 10);
            s10_tu <= s9_ua(9 downto 5);
            -- S11, S12
            s11_tu <= s10_tu;
            s12_tu <= s11_tu;
            s12_g <= ug_q; s12_gs <= ugs_q;
            -- S13: interpolation product (the slope is negative)
            s13_gp <= resize(bmul(signed(s12_gs(10 downto 0)), signed('0' & s12_tu)), 22);
            s13_g  <= unsigned(s12_g);
            -- S14
            s14_g <= resize(unsigned(signed(resize(s13_g, 17)) + resize(shift_right(s13_gp, 5), 17)), 14);
            -- S15
            vlh := unsigned(dla_q(17 downto 0));
            vll := unsigned(dla_q(35 downto 18));
            q := dla_q(41 downto 36);                 -- sw, dxs, dys, lz, xz, yz
            s15_lr <= vlh + resize(s14_g, 18);
            if q(5) = '1' then vlx := vll; vly := vlh; else vlx := vlh; vly := vll; end if;
            s15_ey <= signed(resize(vly, 21)) + s_nlp14;
            s15_ex <= signed(resize(vlx, 21)) + s_nlp14;
            s15_f <= q(4) & q(3) & q(1) & q(0);       -- xs, ys, xz, yz
        end if;
    end process p_polar;

    ------------------------------------------------------------------------
    -- S16..S19: dL = log2 r - log2 E ; the exp2 exponents E = log2|y| (|x|) - log2 P - 2 dL ; kbig (k/P
    -- past a cycle per px: the eye, flat)
    ------------------------------------------------------------------------
    p_field : process(clk)
    begin
        if rising_edge(clk) then
            -- S16
            s16_dl <= signed(resize(s15_lr, 20)) - signed(resize(s_LE, 20));
            s16_ey <= s15_ey; s16_ex <= s15_ex;
            fsr(16) <= s15_f;
            -- S17
            s17_ey <= s16_ey - shift_left(resize(s16_dl, 21), 1);
            s17_ex <= s16_ex - shift_left(resize(s16_dl, 21), 1);
            if s16_dl(19 downto 8) <= s_kbt(20 downto 8) then s17_kb <= '1'; else s17_kb <= '0'; end if;
            fsr(17) <= fsr(16);
            -- S18, S19
            s18_kb <= s17_kb;
            fsr(18) <= fsr(17);
            s19_kb <= s18_kb;
            fsr(19) <= fsr(18);
        end if;
    end process p_field;

    ------------------------------------------------------------------------
    -- S18..S24: the two exp2 chains (multipole's phase chain): 2^E = mantissa (EBR PWL) << integer part,
    -- as a cycle count Q16 mod 4 cycles: y k / P (0) and x k / P (1)
    ------------------------------------------------------------------------
    p_exp : process(clk)
        variable v_e   : signed(20 downto 0);
        variable v_k   : signed(8 downto 0);
        variable v_sh  : unsigned(5 downto 0);
        variable v_w48 : unsigned(47 downto 0);
        variable v_w24 : unsigned(23 downto 0);
    begin
        if rising_edge(clk) then
            for c in 0 to 1 loop
                -- S18
                if c = 0 then v_e := s17_ey; else v_e := s17_ex; end if;
                s18_xa(c) <= unsigned(v_e(13 downto 6));
                s18_t(c)  <= unsigned(v_e(5 downto 0));
                v_k := resize(shift_right(v_e, 14), 9) + 2;
                if v_k < -16 then v_k := to_signed(-16, 9);
                elsif v_k > 16 then v_k := to_signed(16, 9); end if;
                s18_k(c) <= v_k(5 downto 0);
                -- S19 (EBR read)
                s19_t(c) <= s18_t(c); s19_k(c) <= s18_k(c);
                -- S20 (fabric register)
                s20_m(c) <= unsigned(exm_q(c));
                s20_s(c) <= unsigned(exs_q(c)(7 downto 0));
                s20_t(c) <= s19_t(c); s20_k(c) <= s19_k(c);
                -- S21: the interpolation product
                s21_ep(c) <= resize(s20_s(c) * s20_t(c)(5 downto 2), 14);
                s21_m(c)  <= s20_m(c); s21_k(c) <= s20_k(c);
                -- S22: the mantissa, Q14
                s22_mt(c) <= s21_m(c) + resize(shift_right(s21_ep(c), 4), 16);
                s22_k(c)  <= s21_k(c);
                -- S23, S24: (mantissa << (k + 16)) bits 33 .. 16, in two steps
                v_sh := unsigned(resize(s22_k(c), 6) + 16);
                v_w48 := shift_left(resize(s22_mt(c), 48), to_integer(v_sh(5 downto 2) & "00"));
                s23_y1(c) <= v_w48(33 downto 13);
                s23_f(c)  <= v_sh(1 downto 0);
            end loop;
            -- S24
            v_w24 := shift_left(resize(s23_y1(0), 24), to_integer(s23_f(0)));
            s24_my <= v_w24(20 downto 3);
            v_w24 := shift_left(resize(s23_y1(1), 24), to_integer(s23_f(1)));
            s24_mx <= v_w24(20 downto 3);
        end if;
    end process p_exp;

    ------------------------------------------------------------------------
    -- S25..S28: u = u_far - x k/P, v = v_far - y k/P (x, y > 0 subtract: one's complement), mod 4 cycles ;
    -- the camera duty a (s_cv) ; the horizontal differences du, dv and t = 2/P - du
    -- (= dv/dy: the trace of the lens Jacobian is 2) ; their magnitudes (one's complement) ; the L1 norms
    -- |grad u| = |du| + |dv| (du/dy = dv/dx: the Jacobian is symmetric) and |grad v| = |dv| + |t|
    ------------------------------------------------------------------------
    p_uv : process(clk)
        variable v_yk, v_xk : unsigned(17 downto 0);
        variable v_t   : unsigned(17 downto 0);
    begin
        if rising_edge(clk) then
            -- S25 (the DDA, v and the B line are stage-24 values; B = xs ys xz yz, kbig)
            if dlb_q(0) = '1' then v_yk := (others => '0');
            elsif (dlb_q(2) xor s_neg) = '0' then v_yk := not s24_my;
            else v_yk := s24_my; end if;
            if dlb_q(1) = '1' then v_xk := (others => '0');
            elsif (dlb_q(3) xor s_neg) = '0' then v_xk := not s24_mx;
            else v_xk := s24_mx; end if;
            s25_u <= s_uu(19 downto 2) + v_xk;
            s25_v <= s_vv + v_yk;
            ksr(24) <= dlb_q(4);
            for i in 25 to 31 loop ksr(i) <= ksr(i - 1); end loop;
            -- S26: the duty excursion ; differences (the C line takes u, v and a here)
            s26_a <= s_cv;
            s26_u <= s25_u; s26_v <= s25_v;
            s26_du <= s25_u - s26_u;
            s26_dv <= s25_v - s26_v;
            -- S27: magnitudes
            if s26_du(17) = '1' then s27_mdu <= not s26_du(16 downto 0); else s27_mdu <= s26_du(16 downto 0); end if;
            if s26_dv(17) = '1' then s27_mdv <= not s26_dv(16 downto 0); else s27_mdv <= s26_dv(16 downto 0); end if;
            v_t := s_s2 - s26_du;
            if v_t(17) = '1' then s27_mt <= not v_t(16 downto 0); else s27_mt <= v_t(16 downto 0); end if;
            -- S28: the two norms, |grad u| = |du| + |dv| and |grad v| = |dv| + |t|
            s28_g(0) <= resize(s27_mdv, 19) + resize(s27_mdu, 19);
            s28_g(1) <= resize(s27_mdv, 19) + resize(s27_mt, 19);
        end if;
    end process p_uv;

    ------------------------------------------------------------------------
    -- S29..S33 per family (0 = u, 1 = v): H8 = log2 of the L1 norm in eighths of an octave (3-bit linear mantissa, less
    -- log2(4/3) ~ 3/8) ; the Weight knee (Bold: knee at 1/4 cycle per px, flat at 1/2; Fine: knee at
    -- 1/12, a 2-px line), rounded UP to a half octave so the divide is a shift (hypnos) ; flat at the eye
    ------------------------------------------------------------------------
    p_grad : process(clk)
        variable v_p   : integer range 0 to 18;
        variable v_n   : unsigned(18 downto 0);
        variable v_v   : signed(7 downto 0);
    begin
        if rising_edge(clk) then
            for c in 0 to 1 loop
                    -- S29: leading one, the 3 bits below it
                    v_p := 0;
                    for i in 0 to 18 loop
                        if s28_g(c)(i) = '1' then v_p := i; end if;
                    end loop;
                    v_n := shift_left(s28_g(c), 18 - v_p);
                    s29_p(c) <= to_unsigned(v_p, 5);
                    s29_m(c) <= v_n(17 downto 15);
                    if s28_g(c) = 0 then s29_nz(c) <= '0'; else s29_nz(c) <= '1'; end if;
                    -- S30: H8 = 8 (p - 16) + m - 3
                    if s29_nz(c) = '0' then s30_h(c) <= to_signed(-255, 9);
                    else s30_h(c) <= shift_left(signed(resize(s29_p(c), 9)), 3) + signed(resize(s29_m(c), 9)) - 131; end if;
                    -- S31: the two candidates, already rounded up to a half octave: (H8 + 3) / 4 and (2 H8 + K + 3) / 4
                    v_v := resize(shift_right(s30_h(c) + 3, 2), 8);
                    if s30_h(c) < -127 then v_v := to_signed(-32, 8); end if;
                    s31_c0(c) <= v_v;
                    if s_fine = '1' then
                        s31_c1(c) <= resize(shift_right(shift_left(resize(s30_h(c), 10), 1) + 32, 2), 8);
                        if s30_h(c) > -29 then s31_fl(c) <= '1'; else s31_fl(c) <= '0'; end if;
                    else
                        s31_c1(c) <= resize(shift_right(shift_left(resize(s30_h(c), 10), 1) + 19, 2), 8);
                        if s30_h(c) > -16 then s31_fl(c) <= '1'; else s31_fl(c) <= '0'; end if;
                    end if;
                    -- S32: select ; flat at >= 0 (or kbig) ; the reciprocal 2^-log2 w = 2^ri * {1, sqrt 2}
                    if s31_fl(c) = '1' then v_v := s31_c1(c); else v_v := s31_c0(c); end if;
                    if v_v >= 0 or ksr(31) = '1' then
                        s32_sat(c) <= '1'; s32_ri(c) <= (others => '0'); s32_rh(c) <= '0';
                    else
                        s32_sat(c) <= '0';
                        v_v := to_signed(0, 8) - v_v;
                        if v_v > 31 then v_v := to_signed(31, 8); end if;
                        s32_ri(c) <= unsigned(v_v(4 downto 1));
                        s32_rh(c) <= v_v(0);
                    end if;
                    -- S33: half the filter width, w / 2 (Q16): w = {64, 91} << (10 - ri - rh) (flat: all ones)
                    if s32_sat(c) = '1' then s33_wh(c) <= (others => '1');
                    else s33_wh(c) <= f_wh(s32_ri(c), s32_rh(c)); end if;
                    s33_ri(c) <= s32_ri(c); s33_rh(c) <= s32_rh(c);
                    s34_ri(c) <= s33_ri(c); s34_rh(c) <= s33_rh(c);
                    s35_ri(c) <= s34_ri(c); s35_rh(c) <= s34_rh(c);
                    s36_ri(c) <= s35_ri(c); s36_rh(c) <= s35_rh(c);
                    s37_rh(c) <= s36_rh(c);
            end loop;
        end if;
    end process p_grad;

    ------------------------------------------------------------------------
    -- S34..S39: one-pixel box filter of the band square wave (hypnos), 0 = u (or the squares), 1 = v; the
    -- phases and the duty come out of the C line as stage-33 values.  Duty per pixel: Bold D = 1/2 + a
    -- (u) and 1/2 - |a| (v); Fine D = 1/8 + a/4 (both).  All by bit tricks, no adders.
    --   ink = frac in [0, D) ; P(x) = floor(x) D + min(frac x, D) ; coverage = (P(ph + w/2) - P(ph - w/2)) / w
    ------------------------------------------------------------------------
    p_cov : process(clk)
        variable vn, vl : signed(17 downto 0);
        variable vs  : unsigned(24 downto 0);
        variable vc  : unsigned(9 downto 0);
        variable vph : unsigned(15 downto 0);
        variable va  : signed(15 downto 0);
        variable vf, vdp, vdm : unsigned(15 downto 0);
    begin
        if rising_edge(clk) then
            va := signed(dlc_q(47 downto 32));
            vdp := unsigned(va) xor x"8000";                                   -- 1/2 + a
            if va(15) = '1' then vdm := vdp; else vdm := unsigned(not va) xor x"8000"; end if;   -- 1/2 - |a| (- 1)
            vf := unsigned(resize(shift_right(va, 2), 16)) xor x"2000";        -- 1/8 + a/4 (|a/4| < 1/8)
            vf(15 downto 14) := "00";
            for c in 0 to 1 loop
                -- S34
                if c = 0 then vph := unsigned(dlc_q(15 downto 0)); else vph := unsigned(dlc_q(31 downto 16)); end if;
                s34_lo(c) <= vph - resize(s33_wh(c), 16);
                s34_hi(c) <= vph + resize(s33_wh(c), 16);
                if s_fine = '1' then s34_D(c) <= vf;
                elsif c = 0 then s34_D(c) <= vdp;
                else s34_D(c) <= vdm; end if;
                -- S35
                if s34_hi(c) >= s34_lo(c) and s34_hi(c) < s34_D(c) then s35_full(c) <= '1'; else s35_full(c) <= '0'; end if;
                if s34_hi(c) < s34_D(c) then s35_mh(c) <= s34_hi(c); else s35_mh(c) <= s34_D(c); end if;
                vl := signed(resize(s34_lo(c), 18)) - signed(resize(s34_D(c), 18));       -- lo - D (its sign: lo < D)
                if s34_hi(c) < s34_lo(c) then                                            -- wrapped: + D folded in
                    if vl(17) = '1' then s35_ml(c) <= vl; else s35_ml(c) <= (others => '0'); end if;
                else
                    if vl(17) = '1' then s35_ml(c) <= signed(resize(s34_lo(c), 18)); else s35_ml(c) <= signed(resize(s34_D(c), 18)); end if;
                end if;
                -- S36
                vn := signed(resize(s35_mh(c), 18)) - s35_ml(c);
                if vn < 0 then vn := (others => '0'); end if;
                s36_n(c) <= unsigned(vn(15 downto 0));
                s36_full(c) <= s35_full(c);
                -- S37: (N << ri) >> 7
                vs := shift_left(resize(s36_n(c), 25), to_integer(s36_ri(c)));
                s37_nsh(c) <= vs(16 downto 7);
                s37_full(c) <= s36_full(c);
                -- S38: / 2, or * (about) sqrt2 / 2 on a half-octave step
                if s37_rh(c) = '1' then
                    s38_cp(c) <= resize(shift_right(s37_nsh(c), 1) + shift_right(s37_nsh(c), 2), 11);
                else
                    s38_cp(c) <= resize(shift_right(s37_nsh(c), 1), 11);
                end if;
                s38_full(c) <= s37_full(c);
                -- S39: coverage 0..256
                vc := resize(s38_cp(c), 10);
                if vc > 256 or s38_full(c) = '1' then vc := to_unsigned(256, 10); end if;
                s39_cov(c) <= resize(vc, 9);
            end loop;
        end if;
    end process p_cov;

    ------------------------------------------------------------------------
    -- S40..S47: weave (Checker Bold: XOR = a + b - 2ab ; Fine: OR = a + b - ab, coverages in 16ths ;
    -- Squares: the one family), Inside Black (min with the shadow's outside weight), luma 64 .. 940, then
    -- the output conditioning: [1 2 1]/4, luma 13/16 toward black (white 775), blanking gate.
    -- U = V = 512 always.
    ------------------------------------------------------------------------
    p_out : process(clk)
        variable v_c  : signed(11 downto 0);
        variable v_p  : unsigned(9 downto 0);
        variable v_s  : unsigned(18 downto 0);
        variable v_f  : unsigned(11 downto 0);
        variable v_d  : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            -- S40
            s40_pp <= s39_cov(0)(8 downto 4) * s39_cov(1)(8 downto 4);
            s40_ab <= resize(s39_cov(0)(8 downto 4), 6) + resize(s39_cov(1)(8 downto 4), 6);
            s40_a  <= s39_cov(0);
            -- S41
            v_p := s40_pp;
            if s_fine = '0' then v_p := shift_left(v_p, 1); end if;
            v_c := signed(resize(s40_ab & "0000", 12)) - signed(resize(v_p, 12));
            if s_str = '1' then s41_c <= s40_a;
            elsif v_c > 256 then s41_c <= to_unsigned(256, 9);
            elsif v_c < 0 then s41_c <= (others => '0');
            else s41_c <= unsigned(v_c(8 downto 0)); end if;
            -- S42
            s42_c <= s41_c;
            -- S43: y = 64 + c * 876 / 256   (876 = 1024 - 128 - 16 - 4)
            v_s := shift_left(resize(s42_c, 19), 10) - shift_left(resize(s42_c, 19), 7)
                   - shift_left(resize(s42_c, 19), 4) - shift_left(resize(s42_c, 19), 2);
            s43_y <= to_unsigned(64, 10) + v_s(17 downto 8);
            -- S44, S45: [1 2 1] / 4 around the stage-44 pixel
            s44_y <= s43_y;
            s45_y <= s44_y;
            v_f := resize(s43_y, 12) + shift_left(resize(s44_y, 12), 1) + resize(s45_y, 12) + 2;
            s45_f <= v_f(11 downto 2);
            -- S46: luma 13/16 toward black
            if s45_f > 64 then v_d := s45_f - 64; else v_d := (others => '0'); end if;
            s46_y <= s45_f - shift_right(v_d, 3) - shift_right(v_d, 4);
            -- S47: blanking gate on the aligned generated avid
            if sy(46)(3) = '1' then o_y <= s46_y; else o_y <= to_unsigned(64, 10); end if;
        end if;
    end process p_out;

    s_io_align_in.y       <= std_logic_vector(o_y);
    s_io_align_in.u       <= std_logic_vector(C_MID);
    s_io_align_in.v       <= std_logic_vector(C_MID);
    s_io_align_in.avid    <= sy(47)(3);
    s_io_align_in.hsync_n <= sy(47)(2);
    s_io_align_in.vsync_n <= sy(47)(1);
    s_io_align_in.field_n <= sy(47)(0);

    -- IO-align pad: video and syncs delayed together, so only the total
    -- latency changes (49 -> 52).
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

end architecture lensing;
