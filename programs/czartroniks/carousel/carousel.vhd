-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- carousel.vhd  (Vellum, v0.1.0) -- concentric rings of translucent discs turning against each other
--
-- Art reference: Islamic and Mughal rosettes of concentric bead rings; Yayoi Kusama's infinity dots;
-- the conformal log-polar lattice of circles, in which every ring of discs is a scaled copy of the last.
--
-- In bead units (Ub = ln r N / 2pi out, V = theta N / 2pi round; the map is conformal, so the discs stay
-- round) ring k sits at Ub = (k + Z) alpha and its N beads at V = j + c_k.  Three candidate discs per
-- pixel: the nearest bead of ring k0 = floor(Ub / alpha - Z), the nearest of ring k0 + 1, and the second
-- bead of the nearer of the two (the disc radius is capped so that no other disc can reach the pixel):
--   d^2 = du^2 + (dv - sigma_k du)^2 < R^2       (sigma: the Twist shear, +- by ring under Counter)
--   coverage = clamp(1/2 + (R^2 - d^2) S), S = pi r / (rho0 N) in half-octave steps (1-px edges, 17 levels)
--   Grey: films 1 and 2 by ring parity (Counter) or bead parity (Locked), four greys; Ink: overlap parity
--   R^2 = rho0^2 + G (camera - its running mean), clamped: the camera swells and shrinks the discs
--   the discs fade to their mean grey where the beads fall under ~4 px (the dust at the centre)
--
--   K1  X        the centre (a little left of the screen centre at 512), +-1.5 screens
--   K2  Y        the centre (a little above), +-1.5 screens
--   K3  Scale    ring spacing alpha 0.45 .. 1.4 bead (exponential; the disc radius is 0.62 alpha)
--   K4  Beads    N = 6 8 12 18 24 32 (stepped, hysteresis with the end exceptions)
--   K5  Drift    bipolar (Hypnos v1.1.0): the rings zoom outward (or inward) forever, turning against
--                each other at half the rate; centre = still
--   K6  Camera   how far the luma swells / shrinks the discs (0 = the clean figure)
--   S7  Glide    On: X, Y, Scale, Drift speed, Camera, Twist ease (1/16, Drift 1/8 per field) / Off: none
--   S8  Turn     Counter (alternate rings turn and lean against each other; films by ring) /
--                Locked (all rings turn together; films by bead: spokes)
--   S9  Tone     Grey (films) / Ink (overlap parity)
--   S10 Weight   Bold (discs) / Fine (circles: a compass drawing)
--   S11 Source   Video / Osc (a slow triangle lattice in the camera's place, at 2 x its gain)
--   P12 TWIST    the shear 0 .. 1.2: round discs -> leaning ovals -> a woven vortex of spiral arms
--
-- Chassis: hypnos.vhd v1.1.0 by way of hardline dipole (timing, generated avid, log-polar engine, output
-- conditioning); Hardline flute's microcoded per-field engine (as in Vellum corolla); a separatrix-style
-- camera path.  Luma only: U = V = 512.  One latency (40) in every mode.  Stage N = N registers after s_dx.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.all;
use work.core_pkg.all;
use work.video_stream_pkg.all;
use work.carousel_pkg.all;

architecture carousel of program_top is
    -- Labelled knobs at program load: the firmware writes a labelled default as its label number
    -- (0 .. N-1), while a turned knob or a preset writes a 0 .. 1023 position.  A value under N is taken
    -- as the label number and replaced by the middle of that label's zone, (2k + 1) x 512 / N, so the
    -- program opens on the default the screen shows.
    function f_lbl6(v : unsigned(9 downto 0)) return unsigned is
    begin
        if v < 6 then
            case to_integer(v(2 downto 0)) is
                when 0  => return to_unsigned(85, 10);
                when 1  => return to_unsigned(256, 10);
                when 2  => return to_unsigned(426, 10);
                when 3  => return to_unsigned(597, 10);
                when 4  => return to_unsigned(768, 10);
                when others => return to_unsigned(938, 10);
            end case;
        end if;
        return v;
    end function;
    signal s_lbl3 : unsigned(9 downto 0) := (others => '0');   -- K4, label number -> zone middle
    constant C_PROCESSING_DELAY_CLKS : integer := 40;      -- = processing_delay_clks in the TOML

    constant C_MID   : unsigned(9 downto 0) := to_unsigned(512, 10);
    constant ST_OUT : integer := 39;                  -- output register stage
    constant C_XL   : integer := 4;                   -- log2 hi + flags: written at stage 7, read as stage 12
    constant C_XV   : integer := 6;                   -- V: written at stage 15, read as stage 22
    constant C_XB   : integer := 11;                  -- kh, fd: written at stage 16, read as stage 28
    constant C_XS   : integer := 37;                  -- syncs

    attribute no_rw_check : boolean;

    -- the ring table (block RAM, filled per field)
    signal pt_ram  : t_cr_rom := C_CR_PT;
    attribute no_rw_check of pt_ram : signal is true;
    signal pt_q    : std_logic_vector(15 downto 0) := (others => '0');
    signal pt_wd   : std_logic_vector(15 downto 0) := (others => '0');
    signal pt_wa, pt_b : unsigned(7 downto 0) := (others => '0');
    signal pt_we, pt_run, pt_par, e_run_q : std_logic := '0';
    signal pt_p    : signed(20 downto 0) := (others => '0');

    ----------------------------------------------------------------------
    -- the per-field engine (Hardline flute's): microprogram + register file in block RAM
    ----------------------------------------------------------------------
    constant OP_LD   : std_logic_vector(3 downto 0) := x"0";
    constant OP_ADD  : std_logic_vector(3 downto 0) := x"1";
    constant OP_SUB  : std_logic_vector(3 downto 0) := x"2";
    constant OP_MUL  : std_logic_vector(3 downto 0) := x"3";
    constant OP_LDI  : std_logic_vector(3 downto 0) := x"4";
    constant OP_ADDI : std_logic_vector(3 downto 0) := x"5";
    constant OP_SUBI : std_logic_vector(3 downto 0) := x"6";
    constant OP_MULI : std_logic_vector(3 downto 0) := x"7";
    constant OP_ST   : std_logic_vector(3 downto 0) := x"8";
    constant OP_IN   : std_logic_vector(3 downto 0) := x"9";
    constant OP_OUT  : std_logic_vector(3 downto 0) := x"A";
    constant OP_SHR  : std_logic_vector(3 downto 0) := x"B";
    constant OP_SKIP : std_logic_vector(3 downto 0) := x"C";
    constant OP_JMP  : std_logic_vector(3 downto 0) := x"D";
    constant OP_CALL : std_logic_vector(3 downto 0) := x"E";
    constant OP_SPC  : std_logic_vector(3 downto 0) := x"F";      -- 0 return, 1 halt, 2 normalise
    signal rf_ram : t_cr_rf := C_CR_RFI;
    attribute no_rw_check of rf_ram : signal is true;
    signal rf_q  : std_logic_vector(31 downto 0) := (others => '0');
    signal e_run : std_logic := '0';
    signal e_ph  : unsigned(1 downto 0) := "11";
    signal e_pc, e_lr : unsigned(8 downto 0) := (others => '0');
    signal e_ir  : std_logic_vector(15 downto 0) := x"F001";
    signal e_irf : std_logic_vector(15 downto 0) := x"F001";
    signal x_mul, x_shr, x_nrm, x_halt, x_out, x_st : std_logic := '0';
    signal x_gate, x_subr, x_shift, x_cz : std_logic := '0';
    signal e_acc, e_b : signed(36 downto 0) := (others => '0');
    signal e_cnt : unsigned(4 downto 0) := (others => '0');
    signal e_out : std_logic;
    signal w_in  : unsigned(15 downto 0);
    signal ft_adr : unsigned(7 downto 0) := (others => '0');
    signal ft_q  : std_logic_vector(15 downto 0) := (others => '0');

    -- the engine's outputs (power-up values = its first run at 720p and the TOML defaults)
    signal s_cx     : signed(13 downto 0) := to_signed(590, 14);
    signal s_cy     : signed(13 downto 0) := to_signed(315, 14);
    signal s_na     : unsigned(2 downto 0) := "100";                     -- N = 2^na (+ 2^nb if n2)
    signal s_nb     : unsigned(1 downto 0) := "01";
    signal s_n2     : std_logic := '1';
    signal s_z10    : unsigned(10 downto 0) := (others => '0');          -- Z, Q10 rings (mod 2)
    signal s_za     : unsigned(15 downto 0) := (others => '0');          -- Z alpha, Q14 (mod 4)
    signal s_al     : unsigned(14 downto 0) := to_unsigned(11238, 15);   -- alpha, Q14
    signal s_ia     : unsigned(15 downto 0) := to_unsigned(23885, 16);   -- 1 / alpha, Q14
    signal s_r02    : unsigned(15 downto 0) := to_unsigned(11891, 16);   -- rho0^2, Q16
    signal s_rm2    : unsigned(15 downto 0) := to_unsigned(16384, 16);   -- the camera's cap, Q16
    signal s_sg     : unsigned(10 downto 0) := to_unsigned(245, 11);     -- the shear, Q10
    signal s_ubo    : unsigned(16 downto 0) := to_unsigned(19032, 17);   -- Ub offset of the mode, Q14
    signal s_ks     : signed(12 downto 0) := to_signed(-1210, 13);       -- the AA scale, log2, Q7
    signal s_lf     : signed(12 downto 0) := to_signed(450, 13);         -- the fade start, log2, Q7
    signal s_ym     : unsigned(9 downto 0) := to_unsigned(427, 10);      -- the fade target
    signal s_gc     : unsigned(9 downto 0) := to_unsigned(295, 10);      -- the camera gain
    -- the bead-phase constants (Q15 beads mod 2): e0 = V - C0[k0 parity] -+ m, e1 = V - C1[parity] +- m
    signal s_c0e    : unsigned(15 downto 0) := to_unsigned(53248, 16);
    signal s_c0o    : unsigned(15 downto 0) := to_unsigned(45056, 16);
    signal s_c1e    : unsigned(15 downto 0) := to_unsigned(50413, 16);
    signal s_c1o    : unsigned(15 downto 0) := to_unsigned(47891, 16);

    signal s_glide  : std_logic := '1';               -- S7
    signal s_lock   : std_logic := '0';               -- S8  0 Counter / 1 Locked
    signal s_ink    : std_logic := '0';               -- S9  0 Grey / 1 Ink
    signal s_fine   : std_logic := '0';               -- S10 0 Bold / 1 Fine
    signal s_src    : std_logic := '0';               -- S11 0 Video / 1 Osc
    signal s_mc     : unsigned(11 downto 0) := (others => '0');          -- the camera's running mean
    signal s_wc     : unsigned(1 downto 0) := "00";                      -- mode class for the engine

    ----------------------------------------------------------------------
    -- raster measurement, vblank zone, generated avid (hypnos)
    ----------------------------------------------------------------------
    signal s_xcnt  : unsigned(11 downto 0) := (others => '0');
    signal s_W     : unsigned(11 downto 0) := to_unsigned(720, 12);
    signal s_Wl    : unsigned(11 downto 0) := to_unsigned(720, 12);
    signal s_Wp2, s_Wm2 : unsigned(11 downto 0) := to_unsigned(720, 12);       -- W +- 2, registered
    signal s_H     : unsigned(11 downto 0) := to_unsigned(480, 12);
    signal s_ystp  : unsigned(9 downto 0) := to_unsigned(256, 10);
    signal s_mcls  : std_logic_vector(1 downto 0) := "00";
    signal s_lacc  : unsigned(19 downto 0) := (others => '0');
    signal s_nac   : unsigned(10 downto 0) := (others => '0');
    signal s_zgo   : std_logic := '0';
    signal s_prev_vsync : std_logic := '1';
    signal s_vs_pulse, s_vs_d : std_logic := '0';
    signal s_saw_avid   : std_logic := '0';
    signal s_avid_q, s_avid_r : std_logic := '0';
    signal s_hs_q, s_hs_r     : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_rsr   : std_logic_vector(2 downto 0) := (others => '0');
    signal g_pc    : unsigned(3 downto 0) := "1000";
    signal g_cnt   : unsigned(11 downto 0) := (others => '0');
    signal g_go    : std_logic;

    signal s_dx       : signed(13 downto 0) := (others => '0');
    signal s_dyq      : signed(22 downto 0) := (others => '0');   -- dy, Q8 x-pixel units
    signal s_newframe : std_logic := '1';

    ----------------------------------------------------------------------
    -- EBR delay lines (one write, one registered read each)
    ----------------------------------------------------------------------
    type t_dl32 is array(0 to 255) of std_logic_vector(31 downto 0);
    type t_dl16 is array(0 to 255) of std_logic_vector(15 downto 0);
    signal dll  : t_dl32 := (others => (others => '0'));      -- log2 hi + flags (stage 8)
    signal dlv  : t_dl16 := (others => (others => '0'));      -- V (stage 16)
    signal dlb  : t_dl16 := (others => (others => '0'));      -- kh, fd (stage 18)
    signal dls  : t_dl16 := (others => (others => '0'));      -- generated avid + syncs
    attribute no_rw_check of dll : signal is true;
    attribute no_rw_check of dlv : signal is true;
    attribute no_rw_check of dlb : signal is true;
    attribute no_rw_check of dls : signal is true;
    signal s_wa : unsigned(7 downto 0) := (others => '0');
    signal dll_q : std_logic_vector(31 downto 0) := (others => '0');
    signal dlv_q : std_logic_vector(15 downto 0) := (others => '0');
    signal dlb_q : std_logic_vector(15 downto 0) := (others => '0');
    signal dls_q : std_logic_vector(15 downto 0) := x"0006";
    signal dll_d : std_logic_vector(31 downto 0);
    signal dlv_d : std_logic_vector(15 downto 0);
    signal dlb_d : std_logic_vector(15 downto 0);
    signal dls_d : std_logic_vector(15 downto 0);
    type t_sy is array(ST_OUT - 1 to ST_OUT) of std_logic_vector(3 downto 0);
    signal sy : t_sy := (others => "0110");

    ----------------------------------------------------------------------
    -- [D] source field: luma (or the Osc lattice) -> 8-px cells -> vertical one-pole per cell (12-bit
    -- state in block RAM) -> two horizontal one-poles -> the camera (12 bits)
    ----------------------------------------------------------------------
    signal s_ox, s_oy : unsigned(15 downto 0) := (others => '0');
    signal s_ot    : unsigned(7 downto 0) := (others => '0');
    signal s_oxs   : unsigned(8 downto 0) := to_unsigned(102, 9);
    signal s_oys   : unsigned(9 downto 0) := to_unsigned(121, 10);
    signal s_osum  : unsigned(7 downto 0) := (others => '0');
    signal lb      : t_dl16 := (others => x"0000");
    attribute no_rw_check of lb : signal is true;
    signal s_lb_wa, s_lb_ra : unsigned(7 downto 0) := (others => '0');
    signal s_lb_wd : std_logic_vector(15 downto 0) := x"0000";
    signal s_lb_we : std_logic := '0';
    signal s_lb_q  : std_logic_vector(15 downto 0) := x"0000";
    signal s_lastc : unsigned(7 downto 0) := to_unsigned(89, 8);
    signal s_wcol  : unsigned(10 downto 0) := (others => '0');
    signal s_lin   : unsigned(7 downto 0) := (others => '0');
    signal s_lav, s_lav2, s_f1, s_f2 : std_logic := '0';
    signal s_lc    : unsigned(2 downto 0) := (others => '0');
    signal s_lcell, s_fcell, s_wcell : unsigned(7 downto 0) := (others => '0');
    signal s_acc, s_sum8 : unsigned(10 downto 0) := (others => '0');
    signal s_cur, s_old, s_new : unsigned(11 downto 0) := (others => '0');
    signal s_lv    : unsigned(11 downto 0) := (others => '0');
    signal s_h1, s_h2 : unsigned(15 downto 0) := (others => '0');
    signal s_vsh   : unsigned(1 downto 0) := "00";
    signal s_em    : unsigned(29 downto 0) := (others => '0');            -- running mean of the cells

    ----------------------------------------------------------------------
    -- pixel pipeline
    ----------------------------------------------------------------------
    type t_q is array(2 to 7) of std_logic_vector(3 downto 0);     -- sw, x < 0, y < 0, zero
    signal qsr : t_q := (others => (others => '0'));
    -- S1..S8: |x|, |y| -> hi / lo -> log2 hi, log2 lo (Q14)
    signal s1_a, s1_b : unsigned(11 downto 0) := (others => '0');
    signal s1_xs, s1_ys : std_logic := '0';
    signal s2_hi, s2_lo, s3_hi, s3_lo : unsigned(11 downto 0) := (others => '0');
    signal s3_mh, s3_ml : unsigned(3 downto 0) := (others => '0');
    signal s4_ih, s4_il : unsigned(7 downto 0) := (others => '0');
    signal s4_th, s4_tl, s5_th, s5_tl, s6_th, s6_tl : unsigned(2 downto 0) := (others => '0');
    signal s4_mh, s4_ml, s5_mh, s5_ml, s6_mh, s6_ml : unsigned(3 downto 0) := (others => '0');
    signal lvh_q, lsh_q, lvl_q, lsl_q : std_logic_vector(15 downto 0) := (others => '0');
    signal s6_lvh, s6_lsh, s6_lvl, s6_lsl : std_logic_vector(15 downto 0) := (others => '0');
    signal s7_lh, s7_ll : unsigned(17 downto 0) := (others => '0');
    -- S8..S14: u = log2(hi/lo) -> log2 r, angle
    signal s8_ua   : unsigned(17 downto 0) := (others => '0');
    signal s9_ia   : unsigned(7 downto 0) := (others => '0');
    signal s9_tu, s10_tu, s11_tu : unsigned(7 downto 0) := (others => '0');
    signal ug_q, ugs_q, ua_q, uas_q : std_logic_vector(15 downto 0) := (others => '0');
    signal s11_g, s11_gs, s11_a, s11_as : std_logic_vector(15 downto 0) := (others => '0');
    signal s12_gp, s12_ap : signed(21 downto 0) := (others => '0');
    signal s12_g, s12_a : unsigned(15 downto 0) := (others => '0');
    signal s13_g   : unsigned(13 downto 0) := (others => '0');
    signal s13_a   : unsigned(15 downto 0) := (others => '0');
    signal s14_l   : unsigned(17 downto 0) := (others => '0');               -- log2 r, Q14
    signal s14_th  : unsigned(17 downto 0) := (others => '0');               -- the angle, 2^18 per turn
    -- S15..S24: the lattice
    signal s15_lc  : unsigned(16 downto 0) := (others => '0');
    signal s15_kq, s15_fl : signed(13 downto 0) := (others => '0');
    signal s15_v   : unsigned(15 downto 0) := (others => '0');               -- Q15 beads mod 2
    signal s16_kh  : signed(5 downto 0) := (others => '0');
    signal s16_fd  : unsigned(3 downto 0) := (others => '0');
    signal s16_ub  : unsigned(19 downto 0) := (others => '0');               -- Q14 beads
    signal s18_pt  : std_logic_vector(15 downto 0) := (others => '0');
    signal s17_u16, s18_u16 : unsigned(15 downto 0) := (others => '0');      -- Ub mod 4 beads, carried
    signal s13_dll : std_logic_vector(21 downto 0) := (others => '0');       -- log2 hi + flags, fabric copy
    signal s23_v   : unsigned(15 downto 0) := (others => '0');               -- V, fabric copy
    signal s29_kh  : signed(5 downto 0) := (others => '0');                  -- kh, fabric copy
    signal s29_fd  : unsigned(3 downto 0) := (others => '0');
    signal s19_du, s20_du : signed(15 downto 0) := (others => '0');
    signal s19_par : std_logic := '0';
    type t_od is array(20 to 31) of std_logic;
    signal ods     : t_od := (others => '0');                                -- k0 parity
    signal s21_d11 : signed(11 downto 0) := (others => '0');
    signal s21_du1 : signed(15 downto 0) := (others => '0');
    signal s21_au0, s22_au0, s23_au0, s24_au0 : unsigned(12 downto 0) := (others => '0');
    signal s22_au1, s23_au1, s24_au1 : unsigned(12 downto 0) := (others => '0');
    signal s22_ml, s22_mh : signed(19 downto 0) := (others => '0');
    signal s23_mm  : signed(16 downto 0) := (others => '0');
    signal s24_e0, s24_e1 : unsigned(15 downto 0) := (others => '0');
    type t_pb is array(25 to 31) of std_logic_vector(1 downto 0);
    signal pbs     : t_pb := (others => "00");
    -- S25..S28: squares (table + cross term), the two distances
    signal s25_hu0, s25_hu1, s25_hv0, s25_hv1 : unsigned(7 downto 0) := (others => '0');
    signal s25_lu0, s25_lu1, s25_lv0, s25_lv1 : unsigned(4 downto 0) := (others => '0');
    signal sq0_q, sq1_q, sq2_q, sq3_q : std_logic_vector(15 downto 0) := (others => '0');
    signal s26_cu0, s26_cu1, s26_cv0, s26_cv1, s27_cu0, s27_cu1, s27_cv0, s27_cv1 : unsigned(12 downto 0) := (others => '0');
    signal s27_qu0, s27_qu1, s27_qv0, s27_qv1 : unsigned(15 downto 0) := (others => '0');
    type t_d2 is array(0 to 1) of unsigned(17 downto 0);
    signal s28_d   : t_d2 := (others => (others => '0'));
    -- the camera: R^2 (stages 23..28)
    signal s23_cam : unsigned(11 downto 0) := (others => '0');
    signal s24_dc  : signed(10 downto 0) := (others => '0');
    signal s25_gl, s25_gh : signed(17 downto 0) := (others => '0');
    signal s26_pr  : signed(20 downto 0) := (others => '0');
    signal s27_r2  : signed(19 downto 0) := (others => '0');
    signal s28_r2  : unsigned(15 downto 0) := (others => '0');
    -- S29..S31: coverage, 17 levels
    type t_w2 is array(0 to 1) of signed(17 downto 0);
    type t_c2 is array(0 to 1) of unsigned(4 downto 0);
    signal s29_v   : t_w2 := (others => (others => '0'));
    signal s30_v   : t_w2 := (others => (others => '0'));
    signal s31_c   : t_c2 := (others => (others => '0'));
    signal s30_kh  : signed(5 downto 0) := (others => '0');
    signal s30_fd, s31_fd, s32_fd, s33_fd : unsigned(3 downto 0) := (others => '0');
    -- S32..S39: films, tone, fade, output conditioning
    signal s32_s   : unsigned(6 downto 0) := (others => '0');
    signal s33_yt  : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s34_dy  : signed(15 downto 0) := (others => '0');
    signal s35_y, s36_y, s37_y, s37_f, s38_y : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal o_y     : unsigned(9 downto 0) := to_unsigned(64, 10);

    -- a + b or a - b on ONE carry chain (riley; the low column makes the carry-in)
    function f_addsub(a, b : unsigned; sub : std_logic) return unsigned is
        variable v_a, v_b, v_r : unsigned(a'length + 1 downto 0);
    begin
        v_a := '0' & a & '1';
        if sub = '1' then v_b := '0' & (not b) & '1'; else v_b := '0' & b & '0'; end if;
        v_r := v_a + v_b;
        return v_r(a'length downto 1);
    end function;

    -- Exact signed product a * m, radix-4 Booth on m (hypnos)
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

    -- x * N mod 2^19 for N = 2^a (+ 2^b when two)
    function nmul(x : unsigned(18 downto 0); a : unsigned(2 downto 0); b : unsigned(1 downto 0); two : std_logic) return unsigned is
        variable va, vb : unsigned(18 downto 0);
    begin
        va := shift_left(x, to_integer(a));
        if two = '0' then vb := (others => '0');
        else vb := shift_left(x, to_integer(b)); end if;
        return va + vb;
    end function;

    -- clamp(v >> m, -8, 8) for m = 0 .. 13 without a wide barrel: the four result bits and a saturation
    -- flag (any bit above them differing from the sign)
    function f_cov(v : signed(17 downto 0); m : unsigned(3 downto 0)) return signed is
        variable vx : std_logic_vector(17 downto 0);
        variable so : std_logic_vector(18 downto 0);
        variable b4 : std_logic_vector(3 downto 0);
        variable st : std_logic;
        variable r  : signed(4 downto 0);
    begin
        for i in 0 to 17 loop vx(i) := v(i) xor v(17); end loop;
        so(18) := '0';
        for i in 17 downto 0 loop so(i) := so(i + 1) or vx(i); end loop;
        b4 := (others => '0'); st := '0';
        for k in 0 to 13 loop
            if to_integer(m) = k then
                b4 := std_logic_vector(v(k + 3 downto k));
                st := so(k + 3);
            end if;
        end loop;
        if st = '1' then
            if v(17) = '1' then r := to_signed(-8, 5); else r := to_signed(8, 5); end if;
        else
            r := signed(v(17) & b4);
        end if;
        return r;
    end function;

    function f_tri7(v : unsigned(7 downto 0)) return unsigned is
    begin
        if v(7) = '1' then return not v(6 downto 0); else return v(6 downto 0); end if;
    end function;

begin

    p_lbl : process(clk)
    begin
        if rising_edge(clk) then
            s_lbl3 <= f_lbl6(unsigned(registers_in(3)));
        end if;
    end process;

    ------------------------------------------------------------------------
    -- raster measurement, vblank zone (no avid for 1024 clocks), field tick (the first vsync EDGE after
    -- active video), GENERATED AVID (hypnos / cubist v0.3.3)
    ------------------------------------------------------------------------
    g_go <= '1' when (g_sel = '0' and g_rsr(1) = '1') or (g_sel = '1' and g_rsr(2) = '1') else '0';
    p_measure : process(clk)
    begin
        if rising_edge(clk) then
            s_avid_q <= data_in.avid;
            s_avid_r <= data_in.avid and not s_avid_q;
            s_hs_q   <= data_in.hsync_n;
            s_hs_r   <= s_hs_q and not data_in.hsync_n;

            -- per-mode steps from the timing ID (decoded free-running): s_ystp = the field-line pitch
            -- in x-pixel units (Q8); the Osc lattice's steps per pixel / per field line
            case to_integer(unsigned(registers_in(8)(3 downto 0))) is
                when 0          => s_ystp <= to_unsigned(569, 10); s_mcls <= "10"; s_oys <= to_unsigned(537, 10);  -- 480i
                when 4          => s_ystp <= to_unsigned(288, 10); s_mcls <= "10"; s_oys <= to_unsigned(272, 10);  -- 480p
                when 8          => s_ystp <= to_unsigned(480, 10); s_mcls <= "10"; s_oys <= to_unsigned(453, 10);  -- 576i
                when 12         => s_ystp <= to_unsigned(240, 10); s_mcls <= "10"; s_oys <= to_unsigned(226, 10);  -- 576p
                when 5 | 6 | 14 => s_ystp <= to_unsigned(256, 10); s_mcls <= "01"; s_oys <= to_unsigned(181, 10);  -- 720p
                when 1 | 2 | 10 => s_ystp <= to_unsigned(512, 10); s_mcls <= "00"; s_oys <= to_unsigned(242, 10);  -- 1080i
                when others     => s_ystp <= to_unsigned(256, 10); s_mcls <= "00"; s_oys <= to_unsigned(121, 10);  -- 1080p
            end case;
            -- per class: Osc x step, the camera's vertical slew, the engine's mode class
            case s_mcls is
                when "10"   => s_oxs <= to_unsigned(204, 9); s_vsh <= "00"; s_wc <= "10";
                when "01"   => s_oxs <= to_unsigned(153, 9); s_vsh <= "01"; s_wc <= "01";
                when others => s_oxs <= to_unsigned(102, 9); s_vsh <= "10"; s_wc <= "00";
            end case;

            s_Wp2 <= s_W + 2;
            s_Wm2 <= s_W - 2;
            if data_in.avid = '1' then
                s_xcnt <= s_xcnt + 1;
            elsif s_avid_q = '1' then                 -- avid just fell (W +- 2 registered: a hysteresis of 2 px)
                if s_xcnt > 16 and (s_xcnt > s_Wp2 or s_xcnt < s_Wm2) then
                    s_W <= s_xcnt;
                end if;
                s_xcnt <= (others => '0');
                s_lacc <= s_lacc + s_ystp;
            end if;

            -- the field tick: the first vsync edge after active video
            s_prev_vsync <= data_in.vsync_n;
            s_vs_pulse   <= '0';
            s_vs_d       <= s_vs_pulse;
            if data_in.avid = '1' then s_saw_avid <= '1'; end if;
            if data_in.vsync_n = '0' and s_prev_vsync = '1' and s_saw_avid = '1' then
                s_vs_pulse <= '1';
                s_saw_avid <= '0';
                if s_lacc(19 downto 8) > 8 then s_H <= s_lacc(19 downto 8); end if;
                s_lacc <= (others => '0');
                s_Wl   <= s_W;
            end if;

            -- the vblank zone: no avid for 1024 clocks starts the engine (and latches the switches,
            -- the camera's mean and the last camera cell)
            s_zgo <= '0';
            if data_in.avid = '1' then
                s_nac <= (others => '0');
            elsif s_nac /= 1024 then
                s_nac <= s_nac + 1;
                if s_nac = 1023 then s_zgo <= '1'; end if;
            end if;
            if s_zgo = '1' then
                s_glide <= registers_in(6)(0);
                s_lock  <= registers_in(6)(1);
                s_ink   <= registers_in(6)(2);
                s_fine  <= registers_in(6)(3);
                s_src   <= registers_in(6)(4);
                s_lastc <= s_W(10 downto 3) - 1;
                case s_mcls is
                    when "10"   => s_mc <= resize(shift_right(s_em, 14), 12);
                    when "01"   => s_mc <= resize(shift_right(s_em, 17), 12);
                    when others => s_mc <= resize(shift_right(s_em, 18), 12);
                end case;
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
    -- THE PER-FIELD ENGINE (Hardline flute's, as in Vellum corolla).  Started at every vblank zone from
    -- address 0 (a stalled or garbled run cannot outlive a field); three clocks per micro-op (register-file
    -- read, the ROM word copied to fabric / operand, decode and next address / execute), serial multiply
    -- (18 steps) and shift.  ACC = 37 bits; MUL = ACC(17:0) x operand(17:0), both signed.  The
    -- microprogram (carousel.py) does the knob holds and glides, Beads, the centre, Scale, the Twist, the
    -- Drift speed and phases and every per-field constant.
    ------------------------------------------------------------------------
    with e_irf(3 downto 0) select w_in <=
        resize(unsigned(s_wc), 16)  when x"8",
        resize(s_W, 16)             when x"9",
        resize(s_H, 16)             when x"A",
        unsigned(ft_q)              when x"B",
        resize(e_cnt, 16)           when x"C",
        resize(s_mc, 16)            when x"D",
        (others => '0')             when x"E" | x"F",
        resize(s_lbl3, 16)          when x"3",
        resize(unsigned(registers_in(to_integer(unsigned(e_irf(2 downto 0))))), 16) when others;

    e_out <= '1' when e_run = '1' and e_ph = "10" and x_out = '1' else '0';

    p_eng : process(clk)
        variable v_op  : std_logic_vector(3 downto 0);
        variable v_arg : std_logic_vector(11 downto 0);
        variable v_gate, v_sub, v_shift, v_last, v_cond, v_fetch, v_nz : std_logic;
        variable v_bx  : signed(36 downto 0);
        variable v_t   : signed(37 downto 0);
        variable v_sum : signed(36 downto 0);
    begin
        if rising_edge(clk) then
            v_op := e_irf(15 downto 12);
            v_arg := e_irf(11 downto 0);
            v_fetch := '0';
            ft_q <= C_CR_FT(to_integer(ft_adr));
            if e_ph = "00" then
                rf_q <= rf_ram(to_integer(unsigned(e_ir(7 downto 0))));
            end if;
            if e_run = '1' and e_ph = "10" and x_st = '1' then
                rf_ram(to_integer(unsigned(e_irf(7 downto 0)))) <= std_logic_vector(e_acc(31 downto 0));
            end if;

            if s_zgo = '1' then
                e_run <= '1'; e_pc <= (others => '0'); e_ph <= "11";
            elsif e_run = '1' then
                case e_ph is
                    when "11" =>                          -- fetch (first micro-op)
                        v_fetch := '1';
                        e_ph <= "00";
                    when "00" =>                          -- register-file read
                        e_irf <= e_ir;
                        e_ph <= "01";
                    when "01" =>                          -- operand, accumulator clear, next address
                        case v_op is
                            when OP_LD | OP_ADD | OP_SUB => e_b <= resize(signed(rf_q), 37);
                            when OP_LDI | OP_ADDI | OP_SUBI => e_b <= resize(signed(v_arg), 37);
                            when OP_IN   => e_b <= signed(resize(w_in, 37));
                            when OP_MUL  => e_b <= shift_left(resize(signed(rf_q(17 downto 0)), 37), 18);
                            when OP_MULI => e_b <= shift_left(resize(signed(v_arg), 37), 18);
                            when others  => null;
                        end case;
                        if v_op = OP_LD or v_op = OP_LDI or v_op = OP_IN then
                            e_acc <= (others => '0');
                        elsif v_op = OP_MUL or v_op = OP_MULI then
                            e_acc(36 downto 18) <= (others => '0');
                        end if;
                        if v_op = OP_MUL or v_op = OP_MULI then e_cnt <= to_unsigned(17, 5);
                        elsif v_op = OP_SHR then e_cnt <= unsigned(v_arg(4 downto 0)) - 1;
                        elsif v_op = OP_SPC then e_cnt <= (others => '0'); end if;
                        case v_arg(2 downto 0) is
                            when "000"  => v_cond := e_acc(36);
                            when "001"  => v_cond := s_glide;
                            when "010"  => v_cond := s_lock;
                            when "011"  => v_cond := s_fine;
                            when "100"  => v_cond := s_ink;
                            when "101"  => v_cond := s_src;
                            when others => v_cond := '0';
                        end case;
                        v_cond := v_cond xor v_arg(3);
                        if v_op = OP_SKIP and v_cond = '1' then e_pc <= e_pc + 2;
                        elsif v_op = OP_JMP then e_pc <= unsigned(v_arg(8 downto 0));
                        elsif v_op = OP_CALL then e_pc <= unsigned(v_arg(8 downto 0)); e_lr <= e_pc + 1;
                        elsif v_op = OP_SPC and v_arg(1 downto 0) = "00" then e_pc <= e_lr;
                        else e_pc <= e_pc + 1; end if;
                        x_mul <= '0'; x_shr <= '0'; x_nrm <= '0'; x_halt <= '0'; x_out <= '0'; x_st <= '0';
                        x_gate <= '0'; x_subr <= '0'; x_shift <= '0'; x_cz <= '0';
                        case v_op is
                            when OP_LD | OP_ADD | OP_LDI | OP_ADDI | OP_IN => x_gate <= '1';
                            when OP_SUB | OP_SUBI => x_gate <= '1'; x_subr <= '1';
                            when OP_MUL | OP_MULI => x_mul <= '1'; x_shift <= '1'; x_gate <= e_acc(0);
                            when OP_SHR  =>
                                x_shr <= '1'; x_shift <= '1';
                                if v_arg(4 downto 0) = "00001" then x_cz <= '1'; end if;
                            when OP_ST   => x_st <= '1';
                            when OP_OUT  => x_out <= '1';
                            when OP_SPC  => x_nrm <= v_arg(1); x_halt <= v_arg(0) and not v_arg(1);
                            when others  => null;
                        end case;
                        e_ph <= "10";
                    when others =>                        -- execute (the adder sees registers only)
                        v_gate := x_gate; v_sub := x_subr; v_shift := x_shift; v_last := '1';
                        if e_acc(36 downto 5) = 0 then v_nz := '0'; else v_nz := '1'; end if;
                        if v_gate = '0' then v_bx := (others => '0');
                        elsif v_sub = '1' then v_bx := not e_b;
                        else v_bx := e_b; end if;
                        v_t := (e_acc & '1') + (v_bx & (v_sub and v_gate));
                        v_sum := v_t(37 downto 1);
                        if x_mul = '1' or x_shr = '1' then
                            if x_cz = '0' then v_last := '0'; end if;
                            e_cnt <= e_cnt - 1;
                            if e_cnt = 1 then x_cz <= '1'; x_subr <= x_mul; end if;   -- the next step is the last
                            if x_mul = '1' then x_gate <= v_sum(1); end if;           -- the next multiplier bit
                        elsif x_nrm = '1' and v_nz = '1' then          -- normalise: shift right until < 32
                            v_shift := '1'; v_last := '0';
                            e_cnt <= e_cnt + 1;
                        end if;
                        if x_halt = '1' then e_run <= '0'; end if;
                        if v_shift = '1' then e_acc <= v_sum(36) & v_sum(36 downto 1);
                        else e_acc <= v_sum; end if;
                        if v_last = '1' then
                            v_fetch := '1';
                            e_ph <= "00";
                        end if;
                end case;
            end if;
            if v_fetch = '1' then
                e_ir <= C_CR_UC(to_integer(e_pc));
            end if;

            -- the engine's output registers
            if e_out = '1' then
                case to_integer(unsigned(e_irf(4 downto 0))) is
                    when 0  => ft_adr <= unsigned(e_acc(7 downto 0));
                    when 1  => s_cx   <= e_acc(13 downto 0);
                    when 2  => s_cy   <= e_acc(13 downto 0);
                    when 3  => s_na   <= unsigned(e_acc(2 downto 0)); s_nb <= unsigned(e_acc(4 downto 3)); s_n2 <= e_acc(5);
                    when 4  => s_z10  <= unsigned(e_acc(10 downto 0));
                    when 5  => s_za   <= unsigned(e_acc(15 downto 0));
                    when 6  => s_al   <= unsigned(e_acc(14 downto 0));
                    when 7  => s_ia   <= unsigned(e_acc(15 downto 0));
                    when 8  => s_r02  <= unsigned(e_acc(15 downto 0));
                    when 9  => s_rm2  <= unsigned(e_acc(15 downto 0));
                    when 10 => s_sg   <= unsigned(e_acc(10 downto 0));
                    when 11 => s_ubo  <= unsigned(e_acc(16 downto 0));
                    when 12 => s_ks   <= e_acc(12 downto 0);
                    when 13 => s_lf   <= e_acc(12 downto 0);
                    when 14 => s_ym   <= unsigned(e_acc(9 downto 0));
                    when 16 => s_gc   <= unsigned(e_acc(9 downto 0));
                    when 17 => s_c0e  <= unsigned(e_acc(15 downto 0));
                    when 18 => s_c0o  <= unsigned(e_acc(15 downto 0));
                    when 19 => s_c1e  <= unsigned(e_acc(15 downto 0));
                    when 20 => s_c1o  <= unsigned(e_acc(15 downto 0));
                    when others => null;
                end case;
            end if;
        end if;
    end process p_eng;

    ------------------------------------------------------------------------
    -- coordinate accumulators on the GENERATED avid (hypnos): dx in real pixels, dy in x-pixel units
    ------------------------------------------------------------------------
    p_acc : process(clk)
        variable v_dy0 : signed(22 downto 0);
    begin
        if rising_edge(clk) then
            if s_vs_pulse = '1' then
                s_newframe <= '1';
            elsif g_go = '1' then
                -- one clock before the line: dx = -cx - 1, so the pixel left of the picture is a
                -- real one for the output filter
                if s_newframe = '1' then
                    v_dy0 := shift_left(resize(-s_cy, 23), 8);
                    v_dy0(7) := '1';                                   -- +0.5
                    s_dyq <= v_dy0;
                    s_newframe <= '0';
                else
                    s_dyq <= s_dyq + signed(resize(s_ystp, 23));
                end if;
                s_dx <= not s_cx;
            elsif g_avid = '1' then
                s_dx <= s_dx + 1;
            end if;
        end if;
    end process p_acc;

    ------------------------------------------------------------------------
    -- EBR delay lines.  Write address = free-running counter; each read runs X behind it.
    ------------------------------------------------------------------------
    dll_d <= "0000000000" & qsr(7)(3 downto 1) & std_logic_vector(s7_lh) & "0";
    dlv_d <= std_logic_vector(s15_v);
    dls_d <= x"000" & g_avid & data_in.hsync_n & data_in.vsync_n & data_in.field_n;
    p_dl : process(clk)
    begin
        if rising_edge(clk) then
            s_wa <= s_wa + 1;
            dll(to_integer(s_wa)) <= dll_d;
            dll_q <= dll(to_integer(s_wa - C_XL));
            dlv(to_integer(s_wa)) <= dlv_d;
            dlv_q <= dlv(to_integer(s_wa - C_XV));
            dlb(to_integer(s_wa)) <= dlb_d;
            dlb_q <= dlb(to_integer(s_wa - C_XB));
            dls(to_integer(s_wa)) <= dls_d;
            dls_q <= dls(to_integer(s_wa - C_XS));
            sy(ST_OUT - 1) <= dls_q(3 downto 0);
            sy(ST_OUT) <= sy(ST_OUT - 1);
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
            ug_q  <= C_UG(to_integer(s9_ia));
            ugs_q <= C_UGS(to_integer(s9_ia));
            ua_q  <= C_UA(to_integer(s9_ia));
            uas_q <= C_UAS(to_integer(s9_ia));
            sq0_q <= C_SQ(to_integer(s25_hu0));
            sq1_q <= C_SQ(to_integer(s25_hu1));
            sq2_q <= C_SQ(to_integer(s25_hv0));
            sq3_q <= C_SQ(to_integer(s25_hv1));
        end if;
    end process p_rom;

    ------------------------------------------------------------------------
    -- [D] SOURCE FIELD (patchbay separatrix): luma (Y >> 2) - 16, or the Osc lattice, summed over 8-px
    -- cells; each cell slewed down the screen (one pole, 1/8 .. 1/32 per line by mode; the 12-bit state
    -- lives in the cell store, read one cell ahead, the last cell held); then slewed across by two
    -- one-pole filters (1/16 per pixel), loaded with the line's first cell at its first pixel and held
    -- after its last.  A running mean of the cells (about a frame) is latched at each vblank zone.  The
    -- camera is tapped unaligned (it is never shown): the pixel path reads it about 33 px ahead.
    ------------------------------------------------------------------------
    p_src : process(clk)
        variable v_l   : unsigned(7 downto 0);
        variable v_s   : unsigned(7 downto 0);
        variable v_d   : signed(12 downto 0);
        variable v_e   : signed(16 downto 0);
        variable v_ra  : unsigned(7 downto 0);
        variable v_m   : unsigned(29 downto 0);
    begin
        if rising_edge(clk) then
            -- oscillator: 2-D triangle lattice, 640 x 540 virtual px, drifting (both phases restart at
            -- the field tick, after the field's drift step)
            if data_in.avid = '1' then
                s_ox <= s_ox + s_oxs;
            elsif s_avid_q = '1' then
                s_ox <= shift_left(resize(s_ot, 16), 7);
                s_oy <= s_oy + s_oys;
            end if;
            if s_vs_pulse = '1' then s_ot <= s_ot + 1; end if;
            if s_vs_d = '1' then
                s_ox <= shift_left(resize(s_ot, 16), 7);
                s_oy <= shift_left(resize(s_ot, 16), 6) + shift_left(resize(s_ot, 16), 5);
            end if;
            v_s := resize(f_tri7(s_ox(15 downto 8)), 8) + resize(f_tri7(s_oy(15 downto 8)), 8);
            s_osum <= v_s - shift_right(v_s, 3);

            -- the cell store (one write)
            s_lb_q <= lb(to_integer(s_lb_ra));
            if s_lb_we = '1' then lb(to_integer(s_lb_wa)) <= s_lb_wd; end if;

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
                s_wcol <= s_wcol + 1;
                v_ra := s_wcol(10 downto 3) + 1;
                if v_ra > s_lastc then v_ra := s_lastc; end if;
                s_lb_ra <= v_ra;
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
            -- 3: state += (cell sum * 2 - state) >> (3 + mode)
            v_d := signed(resize(s_sum8 & '0', 13)) - signed(resize(s_old, 13));
            v_d := shift_right(v_d, 3 + to_integer(s_vsh));
            v_d := signed(resize(s_old, 13)) + v_d;
            s_new   <= unsigned(v_d(11 downto 0));
            s_wcell <= s_fcell;
            s_f2    <= s_f1;
            -- 4: write ; the running mean M += new - M >> (14 / 17 / 18 by mode)
            s_lb_we <= s_f2;
            s_lb_wa <= s_wcell;
            s_lb_wd <= "0000" & std_logic_vector(s_new);
            if s_lb_we = '1' then
                case s_mcls is
                    when "10"   => v_m := shift_right(s_em, 14);
                    when "01"   => v_m := shift_right(s_em, 17);
                    when others => v_m := shift_right(s_em, 18);
                end case;
                s_em <= s_em + unsigned(s_lb_wd(11 downto 0)) - v_m;
            end if;

            -- pixel side: the store's output (the line above's state), two slews across; loaded at the
            -- line's first pixel, held in the blanking
            s_lv   <= unsigned(s_lb_q(11 downto 0));
            s_lav2 <= s_lav;
            if s_lav = '1' and s_lav2 = '0' then
                s_h1 <= s_lv & "0000";
                s_h2 <= s_lv & "0000";
            elsif s_lav = '1' then
                v_e  := signed(resize(s_lv & "0000", 17)) - signed(resize(s_h1, 17));
                v_e  := signed(resize(s_h1, 17)) + shift_right(v_e, 4);
                s_h1 <= unsigned(v_e(15 downto 0));
                v_e  := signed(resize(s_h1, 17)) - signed(resize(s_h2, 17));
                v_e  := signed(resize(s_h2, 17)) + shift_right(v_e, 4);
                s_h2 <= unsigned(v_e(15 downto 0));
            end if;
        end if;
    end process p_src;

    ------------------------------------------------------------------------
    -- S1..S7: |x|, |y| -> hi = max, lo = min -> log2 hi, log2 lo (Q14)  (hypnos, 12-bit)
    ------------------------------------------------------------------------
    p_logs : process(clk)
        variable vh, vl : unsigned(11 downto 0);
        variable va  : signed(14 downto 0);
        variable vb  : signed(15 downto 0);
        variable mh, ml : integer range 0 to 11;
        variable vp  : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            -- S1
            va := abs(resize(s_dx, 15));
            vb := abs(resize(s_dyq(22 downto 8), 16));
            if va > 4095 then s1_a <= to_unsigned(4095, 12); else s1_a <= unsigned(va(11 downto 0)); end if;
            if vb > 4095 then s1_b <= to_unsigned(4095, 12); else s1_b <= unsigned(vb(11 downto 0)); end if;
            s1_xs <= s_dx(13);
            s1_ys <= s_dyq(22);
            -- S2
            if s1_a >= s1_b then s2_hi <= s1_a; s2_lo <= s1_b; qsr(2)(3) <= '0';
            else                 s2_hi <= s1_b; s2_lo <= s1_a; qsr(2)(3) <= '1'; end if;
            qsr(2)(2) <= s1_xs;
            qsr(2)(1) <= s1_ys;
            if s1_a = 0 or s1_b = 0 then qsr(2)(0) <= '1'; else qsr(2)(0) <= '0'; end if;
            -- S3: msb (zero reads as 1)
            vh := s2_hi; if vh = 0 then vh := to_unsigned(1, 12); end if;
            vl := s2_lo; if vl = 0 then vl := to_unsigned(1, 12); end if;
            mh := 0; ml := 0;
            for i in 0 to 11 loop
                if vh(i) = '1' then mh := i; end if;
                if vl(i) = '1' then ml := i; end if;
            end loop;
            s3_hi <= vh; s3_lo <= vl;
            s3_mh <= to_unsigned(mh, 4); s3_ml <= to_unsigned(ml, 4);
            -- S4: normalise -> 8-bit segment index + 3-bit fraction
            vh := shift_left(s3_hi, 11 - to_integer(s3_mh));
            vl := shift_left(s3_lo, 11 - to_integer(s3_ml));
            s4_ih <= vh(10 downto 3); s4_th <= vh(2 downto 0);
            s4_il <= vl(10 downto 3); s4_tl <= vl(2 downto 0);
            s4_mh <= s3_mh; s4_ml <= s3_ml;
            -- S5 (EBR read), S6 (fabric register)
            s5_th <= s4_th; s5_tl <= s4_tl; s5_mh <= s4_mh; s5_ml <= s4_ml;
            s6_th <= s5_th; s6_tl <= s5_tl; s6_mh <= s5_mh; s6_ml <= s5_ml;
            s6_lvh <= lvh_q; s6_lsh <= lsh_q; s6_lvl <= lvl_q; s6_lsl <= lsl_q;
            -- S7: log2 = msb + T(i) + (slope t) >> 3
            vp := resize(unsigned(s6_lsh(6 downto 0)) * s6_th, 10);
            s7_lh <= (shift_left(resize(s6_mh, 18), 14) + resize(unsigned(s6_lvh(13 downto 0)), 18)) + resize(shift_right(vp, 3), 18);
            vp := resize(unsigned(s6_lsl(6 downto 0)) * s6_tl, 10);
            s7_ll <= (shift_left(resize(s6_ml, 18), 14) + resize(unsigned(s6_lvl(13 downto 0)), 18)) + resize(shift_right(vp, 3), 18);
            for i in 3 to 7 loop qsr(i) <= qsr(i - 1); end loop;
        end if;
    end process p_logs;

    ------------------------------------------------------------------------
    -- S8..S14: u = log2(hi/lo) ; log2 r = log2 hi + 0.5 log2(1 + 4^-u) ; the octant angle atan(2^-u)
    -- (EBR tables, 8-bit interpolation) ; the full angle from the swap and signs  (hypnos)
    ------------------------------------------------------------------------
    p_polar : process(clk)
        variable vu   : signed(18 downto 0);
        variable vmag : unsigned(17 downto 0);
        variable q    : std_logic_vector(2 downto 0);
    begin
        if rising_edge(clk) then
            -- S8
            vu := signed(resize(s7_lh, 19)) - signed(resize(s7_ll, 19));
            if qsr(7)(0) = '1' or vu(18) = '1' then s8_ua <= to_unsigned(262143, 18);
            else s8_ua <= unsigned(vu(17 downto 0)); end if;
            -- S9
            s9_ia <= s8_ua(17 downto 10);
            s9_tu <= s8_ua(9 downto 2);
            -- S10, S11
            s10_tu <= s9_tu;
            s11_tu <= s10_tu;
            s11_g <= ug_q; s11_gs <= ugs_q; s11_a <= ua_q; s11_as <= uas_q;
            -- S12: interpolation products (slopes are negative)
            s12_gp <= resize(bmul(signed(s11_gs(10 downto 0)), signed('0' & s11_tu(7 downto 3))), 22);
            s12_ap <= resize(bmul(signed(s11_as(10 downto 0)), signed('0' & s11_tu(7 downto 2))), 22);
            s12_g  <= unsigned(s11_g);
            s12_a  <= unsigned(s11_a);
            -- S13
            s13_g <= resize(unsigned(signed(resize(s12_g, 17)) + resize(shift_right(s12_gp, 5), 17)), 14);
            s13_a <= resize(unsigned(signed(resize(s12_a, 17)) + resize(shift_right(s12_ap, 6), 17)), 16);
            -- S13: log2 hi and the flags from the delay line into fabric ; S14
            s13_dll <= dll_q(21 downto 0);
            s14_l <= unsigned(s13_dll(18 downto 1)) + resize(s13_g, 18);
            q := s13_dll(21 downto 19);                -- sw, x < 0, y < 0
            if q(2) = '1' then vmag := to_unsigned(65536, 18) - resize(s13_a, 18);
            else               vmag := resize(s13_a, 18); end if;
            if    q(1) = '0' and q(0) = '0' then s14_th <= vmag;
            elsif q(1) = '1' and q(0) = '0' then s14_th <= to_unsigned(131072, 18) - vmag;
            elsif q(1) = '1' and q(0) = '1' then s14_th <= to_unsigned(131072, 18) + vmag;
            else                                 s14_th <= to_unsigned(0, 18) - vmag; end if;
        end if;
    end process p_polar;

    ------------------------------------------------------------------------
    -- the ring table: for each 1/4-bead bin of Ub, the last ring at or below the bin start (its position
    -- P mod 4 beads in Q14, LSB dropped, and its parity), filled in 256 clocks when the engine halts
    -- (the rings are at least 0.45 bead apart: one ring at most per bin)
    ------------------------------------------------------------------------
    p_pt : process(clk)
        variable v_n : signed(20 downto 0);
    begin
        if rising_edge(clk) then
            pt_q <= pt_ram(to_integer(s16_ub(19 downto 12)));
            if pt_we = '1' then pt_ram(to_integer(pt_wa)) <= pt_wd; end if;
            e_run_q <= e_run;
            pt_we <= '0';
            if e_run_q = '1' and e_run = '0' then
                pt_run <= '1';
                pt_b   <= (others => '0');
                pt_p   <= signed(resize(s_za, 21)) - signed(resize(s_al, 21));
                pt_par <= '1';
            elsif pt_run = '1' then
                v_n := pt_p + signed(resize(s_al, 21));
                if v_n <= signed(resize(pt_b & x"000", 21)) then
                    pt_p <= v_n;
                    pt_wd <= std_logic_vector(v_n(15 downto 1)) & (not pt_par);
                    pt_par <= not pt_par;
                else
                    pt_wd <= std_logic_vector(pt_p(15 downto 1)) & pt_par;
                end if;
                pt_we <= '1';
                pt_wa <= pt_b;
                pt_b <= pt_b + 1;
                if pt_b = 255 then pt_run <= '0'; end if;
            end if;
        end if;
    end process p_pt;

    ------------------------------------------------------------------------
    -- S15..S24: the lattice.  Ub = N (log2 r) ln2 / 2pi + the mode's offset (Q14 beads, CSD + shifts),
    -- V = theta N (Q15 beads mod 2); the ring k0 from the ring table (one correction: the bin may hold
    -- the next ring); du0 = Ub - P (Q14, mod 4); the shear m = sigma du0 (Q15); the bead phases
    -- e0 = V - C0 -+ m, e1 = V - C1 +- m (the nearest bead's parity in bit 15)
    ------------------------------------------------------------------------
    dlb_d <= "000000" & std_logic_vector(s16_fd) & std_logic_vector(s16_kh);
    p_lat : process(clk)
        variable v20 : signed(19 downto 0);
        variable v21 : signed(20 downto 0);
        variable v19 : unsigned(18 downto 0);
        variable v23 : signed(22 downto 0);
        variable v16 : signed(15 downto 0);
        variable vab : signed(15 downto 0);
        variable vc  : unsigned(15 downto 0);
        variable vn  : unsigned(19 downto 0);
    begin
        if rising_edge(clk) then
            -- S15: Lc = L ln2 / 2pi (Q14 beads per N; x 16: 2 - 1/4 + 1/64 - 1/2048), the AA and fade logs, V
            v21 := (signed(resize(s14_l & '0', 21)) - signed(resize(shift_right(s14_l, 2), 21)))
                   + (signed(resize(shift_right(s14_l, 6), 21)) - signed(resize(shift_right(s14_l, 11), 21)));
            v21 := shift_right(v21, 4);
            s15_lc <= unsigned(v21(16 downto 0));
            s15_kq <= signed(resize(shift_right(s14_l, 7), 14)) + resize(s_ks, 14);
            s15_fl <= signed(resize(shift_right(s14_l, 7), 14)) - resize(s_lf, 14);
            v19 := nmul('0' & s14_th, s_na, s_nb, s_n2);
            s15_v <= v19(18 downto 3);
            -- S16: Ub = N Lc + the mode's offset (also the ring table's address) ; the AA half octave ; the fade
            if s_n2 = '1' then
                vn := shift_left(resize(s15_lc, 20), to_integer(s_nb));
            else
                vn := (others => '0');
            end if;
            s16_ub <= shift_left(resize(s15_lc, 20), to_integer(s_na)) + vn + resize(s_ubo, 20);
            v20 := resize(shift_right(s15_kq, 6), 20);
            if v20 > 9 then s16_kh <= to_signed(9, 6);
            elsif v20 < -18 then s16_kh <= to_signed(-18, 6);
            else s16_kh <= v20(5 downto 0); end if;
            v20 := resize(shift_right(s15_fl, 4), 20);
            if v20 > 8 then s16_fd <= to_unsigned(8, 4);
            elsif v20 < 0 then s16_fd <= to_unsigned(0, 4);
            else s16_fd <= unsigned(v20(3 downto 0)); end if;
            -- S17: the table read (EBR) ; S18: its fabric copy ; Ub carried
            s18_pt <= pt_q;
            s17_u16 <= s16_ub(15 downto 0); s18_u16 <= s17_u16;
            -- S19: du = Ub - P
            s19_du <= signed(s18_u16 - unsigned(s18_pt(15 downto 1) & '0'));
            s19_par <= s18_pt(0);
            -- S20: the bin may hold the next ring
            if s19_du >= signed(resize(s_al, 16)) then
                s20_du <= s19_du - signed(resize(s_al, 16));
                ods(20) <= not s19_par;
            else
                s20_du <= s19_du;
                ods(20) <= s19_par;
            end if;
            for i in 21 to 31 loop ods(i) <= ods(i - 1); end loop;
            -- S21: du0 Q11 saturated (the shear operand), |du0| Q13, du1 = du0 - alpha
            v16 := shift_right(s20_du, 3);
            if v16 > 2047 then s21_d11 <= to_signed(2047, 12);
            elsif v16 < -2047 then s21_d11 <= to_signed(-2047, 12);
            else s21_d11 <= v16(11 downto 0); end if;
            v16 := shift_right(s20_du, 1);
            vab := abs(v16);
            if vab > 8191 then s21_au0 <= to_unsigned(8191, 13); else s21_au0 <= unsigned(vab(12 downto 0)); end if;
            s21_du1 <= s20_du - signed(resize(s_al, 16));
            -- S22: m = sigma du0 in two Booth halves ; |du1| Q13
            s22_ml <= resize(bmul(s21_d11, signed('0' & s_sg(5 downto 0))), 20);
            s22_mh <= resize(bmul(s21_d11, signed('0' & s_sg(10 downto 6))), 20);
            v16 := shift_right(s21_du1, 1);
            vab := abs(v16);
            if vab > 8191 then s22_au1 <= to_unsigned(8191, 13); else s22_au1 <= unsigned(vab(12 downto 0)); end if;
            s22_au0 <= s21_au0;
            -- S23: m = (hi << 6 + lo) >> 6 (Q15) ; V from its delay line into fabric
            s23_v <= unsigned(dlv_q);
            v23 := resize(shift_left(resize(s22_mh, 23), 6), 23) + resize(s22_ml, 23);
            s23_mm <= resize(shift_right(v23, 6), 17);
            s23_au0 <= s22_au0; s23_au1 <= s22_au1;
            -- S24: e0 = V - C0 - m (Counter and k0 odd: + m), e1 = V - C1 - m (Counter and k0 even: + m)
            if ods(23) = '1' then vc := s_c0o; else vc := s_c0e; end if;
            s24_e0 <= f_addsub(s23_v - vc, unsigned(s23_mm(15 downto 0)), not (ods(23) and not s_lock));
            if ods(23) = '1' then vc := s_c1o; else vc := s_c1e; end if;
            s24_e1 <= f_addsub(s23_v - vc, unsigned(s23_mm(15 downto 0)), not ((not ods(23)) and not s_lock));
            s24_au0 <= s23_au0; s24_au1 <= s23_au1;
        end if;
    end process p_lat;

    ------------------------------------------------------------------------
    -- S25..S28: |dv| (Q13), the squares by a 256-entry table + cross term, the two distances
    --   d_a^2 = du0^2 + dv0^2 (ring k0), d_c^2 = du1^2 + dv1^2 (ring k0 + 1)
    ------------------------------------------------------------------------
    p_sq : process(clk)
        variable vav : unsigned(14 downto 0);
        variable v13 : unsigned(12 downto 0);
    begin
        if rising_edge(clk) then
            -- S25: |dv| = |frac - 1/2|, Q13 ; table addresses
            if s24_e0(14) = '1' then vav := '0' & s24_e0(13 downto 0); else vav := to_unsigned(16384, 15) - s24_e0(14 downto 0); end if;
            v13 := vav(14 downto 2);
            s25_hv0 <= v13(12 downto 5); s25_lv0 <= v13(4 downto 0);
            if s24_e1(14) = '1' then vav := '0' & s24_e1(13 downto 0); else vav := to_unsigned(16384, 15) - s24_e1(14 downto 0); end if;
            v13 := vav(14 downto 2);
            s25_hv1 <= v13(12 downto 5); s25_lv1 <= v13(4 downto 0);
            s25_hu0 <= s24_au0(12 downto 5); s25_lu0 <= s24_au0(4 downto 0);
            s25_hu1 <= s24_au1(12 downto 5); s25_lu1 <= s24_au1(4 downto 0);
            pbs(25) <= s24_e1(15) & s24_e0(15);
            for i in 26 to 31 loop pbs(i) <= pbs(i - 1); end loop;
            -- S26: cross terms (table reads in flight)
            s26_cu0 <= resize(s25_hu0 * s25_lu0, 13); s26_cu1 <= resize(s25_hu1 * s25_lu1, 13);
            s26_cv0 <= resize(s25_hv0 * s25_lv0, 13); s26_cv1 <= resize(s25_hv1 * s25_lv1, 13);
            -- S27: table data into fabric
            s27_qu0 <= unsigned(sq0_q); s27_qu1 <= unsigned(sq1_q); s27_qv0 <= unsigned(sq2_q); s27_qv1 <= unsigned(sq3_q);
            s27_cu0 <= s26_cu0; s27_cu1 <= s26_cu1; s27_cv0 <= s26_cv0; s27_cv1 <= s26_cv1;
            -- S28: d^2 = T(hu) + (hu lu) >> 4 + T(hv) + (hv lv) >> 4
            s28_d(0) <= (resize(s27_qu0, 18) + resize(shift_right(s27_cu0, 4), 18))
                        + (resize(s27_qv0, 18) + resize(shift_right(s27_cv0, 4), 18));
            s28_d(1) <= (resize(s27_qu1, 18) + resize(shift_right(s27_cu1, 4), 18))
                        + (resize(s27_qv1, 18) + resize(shift_right(s27_cv1, 4), 18));
        end if;
    end process p_sq;

    ------------------------------------------------------------------------
    -- the camera -> R^2 = clamp(rho0^2 + ((camera - mean) >> 2) G >> 2, 0, cap)  (stages 23..28)
    ------------------------------------------------------------------------
    p_r2 : process(clk)
        variable v21 : signed(20 downto 0);
        variable v20 : signed(19 downto 0);
        variable v13 : signed(12 downto 0);
    begin
        if rising_edge(clk) then
            s23_cam <= s_h2(15 downto 4);
            v13 := signed(resize(s23_cam, 13)) - signed(resize(s_mc, 13));
            s24_dc  <= resize(shift_right(v13, 2), 11);
            s25_gl  <= resize(bmul(s24_dc, signed('0' & s_gc(4 downto 0))), 18);
            s25_gh  <= resize(bmul(s24_dc, signed('0' & s_gc(9 downto 5))), 18);
            v21 := resize(shift_left(resize(s25_gh, 21), 5), 21) + resize(s25_gl, 21);
            s26_pr  <= v21;
            s27_r2  <= signed(resize(s_r02, 20)) + resize(shift_right(s26_pr, 2), 20);
            v20 := s27_r2;
            if v20 < 0 then s28_r2 <= (others => '0');
            elsif v20 > signed(resize(s_rm2, 20)) then s28_r2 <= s_rm2;
            else s28_r2 <= unsigned(v20(15 downto 0)); end if;
        end if;
    end process p_r2;

    ------------------------------------------------------------------------
    -- S29..S31: coverage per candidate, clamp(1/2 + v S) in 17 levels, v = R^2 - d^2; S = 2^(kh / 2)
    -- (x 1.5 on an odd half octave), applied as a right shift by m = 4 - kh / 2 (0 .. 13) of v
    -- saturated to 17 bits
    ------------------------------------------------------------------------
    p_cov : process(clk)
        variable vd  : signed(19 downto 0);
        variable vs  : signed(17 downto 0);
        variable vm  : signed(5 downto 0);
        variable v17 : unsigned(16 downto 0);
    begin
        if rising_edge(clk) then
            s29_kh <= signed(dlb_q(5 downto 0)); s29_fd <= unsigned(dlb_q(9 downto 6));
            s30_kh <= s29_kh;
            s30_fd <= s29_fd; s31_fd <= s30_fd; s32_fd <= s31_fd; s33_fd <= s32_fd;
            for c in 0 to 1 loop
                -- S29: v = R^2 - d^2, saturated to 17 bits
                vd := signed(resize(s28_r2, 20)) - signed(resize(s28_d(c), 20));
                if vd > 65535 then s29_v(c) <= to_signed(65535, 18);
                elsif vd < -65536 then s29_v(c) <= to_signed(-65536, 18);
                else s29_v(c) <= vd(17 downto 0); end if;
                -- S30: x 1.5 on an odd half octave
                vs := s29_v(c);
                -- (|1.5 v| < 2^17: the low 17 bits are added, the sign is v's; no self-add of the sign net)
                if s29_kh(0) = '1' then
                    v17 := unsigned(vs(16 downto 0)) + unsigned(vs(17 downto 1));
                    s30_v(c) <= signed(vs(17) & v17);
                else
                    s30_v(c) <= vs;
                end if;
                -- S31: 8 + clamp(v >> (4 - kh / 2), -8, 8)
                vm := to_signed(4, 6) - shift_right(s30_kh, 1);
                s31_c(c) <= unsigned(f_cov(s30_v(c), unsigned(vm(3 downto 0))) + 8);
            end loop;
        end if;
    end process p_cov;

    ------------------------------------------------------------------------
    -- S32..S39: films (Grey: weights 1 / 2 by ring parity under Counter, by bead parity under Locked;
    -- Ink: plain count), tone, the fade to the mean grey, then [1 2 1]/4, luma 13/16 toward black
    -- (white 775), blanking gate.  U = V = 512 always.
    ------------------------------------------------------------------------
    p_out : process(clk)
        variable wa, wc : std_logic;                     -- '1' = weight 2
        variable va, vc : unsigned(5 downto 0);
        variable vf  : unsigned(4 downto 0);
        variable vt  : unsigned(5 downto 0);
        variable vy  : unsigned(15 downto 0);
        variable vd  : signed(10 downto 0);
        variable v_f : unsigned(11 downto 0);
        variable v_d : unsigned(9 downto 0);
        variable vq  : signed(15 downto 0);
    begin
        if rising_edge(clk) then
            -- S32: weights, the sum
            if s_ink = '1' then
                wa := '0'; wc := '0';
            elsif s_lock = '1' then
                wa := pbs(31)(0); wc := pbs(31)(1);
            else
                wa := ods(31); wc := not ods(31);
            end if;
            if wa = '1' then va := resize(s31_c(0) & '0', 6); else va := resize(s31_c(0), 6); end if;
            if wc = '1' then vc := resize(s31_c(1) & '0', 6); else vc := resize(s31_c(1), 6); end if;
            s32_s <= resize(va, 7) + resize(vc, 7);
            -- S33: Grey 64 + min(s, 48) 73 / 4 ; Ink 64 + (the triangle of s mod 32) 219 / 4
            if s_ink = '1' then
                vf := s32_s(4 downto 0);
                if vf <= 16 then vt := resize(vf, 6); else vt := resize(32 - vf, 6); end if;
                vy := shift_left(resize(vt, 16), 8) - shift_left(resize(vt, 16), 5)
                      - shift_left(resize(vt, 16), 2) - resize(vt, 16);                   -- t x 219
            else
                if s32_s > 48 then vt := to_unsigned(48, 6); else vt := s32_s(5 downto 0); end if;
                vy := shift_left(resize(vt, 16), 6) + shift_left(resize(vt, 16), 3)
                      + resize(vt, 16);                                                    -- s x 73
            end if;
            s33_yt <= 64 + vy(11 downto 2);
            -- S34: (y - mean) fd
            vd := signed(resize(s33_yt, 11)) - signed(resize(s_ym, 11));
            s34_dy <= resize(vd * signed('0' & s33_fd), 16);
            -- S35: y = mean + dy / 8
            vq := signed(resize(s_ym, 16)) + shift_right(s34_dy, 3);
            s35_y <= unsigned(vq(9 downto 0));
            -- S36, S37: [1 2 1] / 4 around the stage-36 pixel
            s36_y <= s35_y;
            s37_y <= s36_y;
            v_f := resize(s35_y, 12) + shift_left(resize(s36_y, 12), 1) + resize(s37_y, 12) + 2;
            s37_f <= v_f(11 downto 2);
            -- S38: luma 13/16 toward black
            if s37_f > 64 then v_d := s37_f - 64; else v_d := (others => '0'); end if;
            s38_y <= s37_f - shift_right(v_d, 3) - shift_right(v_d, 4);
            -- S39: blanking gate on the aligned generated avid
            if sy(ST_OUT - 1)(3) = '1' then o_y <= s38_y; else o_y <= to_unsigned(64, 10); end if;
        end if;
    end process p_out;

    data_out.y       <= std_logic_vector(o_y);
    data_out.u       <= std_logic_vector(C_MID);
    data_out.v       <= std_logic_vector(C_MID);
    data_out.avid    <= sy(ST_OUT)(3);
    data_out.hsync_n <= sy(ST_OUT)(2);
    data_out.vsync_n <= sy(ST_OUT)(1);
    data_out.field_n <= sy(ST_OUT)(0);

end architecture carousel;
