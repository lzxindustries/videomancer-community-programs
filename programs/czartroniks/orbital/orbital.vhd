-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Orbital v0.1.0 -- Patchbay: hydrogen orbitals.
--
-- The patch:
--   H / V ramps (centred) -> polar coordinate generator (log2 r, angle; log-domain converters)
--   log2 r -> RADIAL function generator r^l (c0 - r) e^(-r/n), evaluated in the log domain per pixel
--             (two exp2 converters and a log converter: log|R| = l log r + log|c0 - r| - r log2e / n + LN)
--   angle + SPIN integrator -> ANGULAR waveshaper (associated-Legendre slice, five harmonics; table per field)
--   RADIAL x ANGULAR -> log-domain multiplier -> |psi|, sign ; camera luma (slewed, AC-coupled) x K6 -> + psi
--   log |psi| -> staircase quantiser (Bands) -> colouriser (Colours set, Colour) ; sign -> family (Phase)
--   |grad log psi| (finite differences, line store) -> edge softness (anti-aliasing class)
--   below the 2^-8 floor (the nodal lines and ring, the far cloud) -> the ground (Ground: black / paper)
--   beat LFO -> cos -> the next angular state (l + 1) folded into ANGULAR (EXCITE: the cloud sloshes and beats)
--
--   K1  Orbital  1s 2s 2p 3p 3d 4d 4f 5f 5g (a stepped selector, hysteresis, both ends reachable)
--   K2  Zoom     +-1.5 octaves
--   K3  Spin     bipolar, square law, +-8 deadband
--   K4  Bands    5 .. 28 bands from the floor to the peak
--   K5  Colour   eight colourings (U / V swap and inversions; the centre zone = the designed palette)
--   K6  Camera   AC-coupled camera (or Osc) added to psi, 0 .. 100 %
--   S7  Look     Bands / Lines      S8 Phase  Sign / Mono      S9 Ground Black / Paper
--   S10 Colours  Textbook / Neon    S11 Source Video / Osc
--   P12 EXCITE   how much of the next angular state is mixed in (and how fast it beats)
--
-- Engine: a vblank-zone writer with one serial shift-add multiplier rebuilds the angular table (128
-- entries, Y = c0 + sum c_j sin(j theta)) every field and scales the camera mean.  Pixel path: log-domain polar
-- engine, the radial converter, an interpolated angular-table read, log converters (psi = R x Y as a sum of
-- logs), the camera by an LNS add, the staircase and the colouriser RAM.  Generated avid; one latency (44);
-- virtual 1080-line coordinates; output conditioning: chroma [1 2 2 2 2 2 2 2 1]/16 (two 8-sums, per-line
-- resync), luma [1 2 1]/4 and 13/16, the blanking gate.  Colours in the hardware convention (U = Cr).

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.orbital_pkg.all;
use work.all;

architecture orbital of program_top is
    -- Labelled knobs at program load: the firmware writes a labelled default as its label number
    -- (0 .. N-1), while a turned knob or a preset writes a 0 .. 1023 position.  A value under N is taken
    -- as the label number and replaced by the middle of that label's zone, (2k + 1) x 512 / N, so the
    -- program opens on the default the screen shows.
    function f_lbl8(v : unsigned(9 downto 0)) return unsigned is
    begin
        if v < 8 then
            case to_integer(v(2 downto 0)) is
                when 0  => return to_unsigned(64, 10);
                when 1  => return to_unsigned(192, 10);
                when 2  => return to_unsigned(320, 10);
                when 3  => return to_unsigned(448, 10);
                when 4  => return to_unsigned(576, 10);
                when 5  => return to_unsigned(704, 10);
                when 6  => return to_unsigned(832, 10);
                when others => return to_unsigned(960, 10);
            end case;
        end if;
        return v;
    end function;
    function f_lbl9(v : unsigned(9 downto 0)) return unsigned is
    begin
        if v < 9 then
            case to_integer(v(3 downto 0)) is
                when 0  => return to_unsigned(56, 10);
                when 1  => return to_unsigned(170, 10);
                when 2  => return to_unsigned(284, 10);
                when 3  => return to_unsigned(398, 10);
                when 4  => return to_unsigned(512, 10);
                when 5  => return to_unsigned(625, 10);
                when 6  => return to_unsigned(739, 10);
                when 7  => return to_unsigned(853, 10);
                when others => return to_unsigned(967, 10);
            end case;
        end if;
        return v;
    end function;
    signal s_lbl0 : unsigned(9 downto 0) := (others => '0');   -- K1, label number -> zone middle
    signal s_lbl4 : unsigned(9 downto 0) := (others => '0');   -- K5, label number -> zone middle
    constant C_LAT : integer := 44;   -- = processing_delay_clks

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
    function f_tri7(v : unsigned(7 downto 0)) return unsigned is
    begin
        if v(7) = '1' then return not v(6 downto 0); else return v(6 downto 0); end if;
    end function;
    function f_msb(v : unsigned) return unsigned is
        variable m : integer range 0 to 31 := 0;
    begin
        for i in 0 to v'length - 1 loop
            if v(v'low + i) = '1' then m := i; end if;
        end loop;
        return to_unsigned(m, 5);
    end function;
    -- 2^26 / (active pixels per field), by the timing ID (the camera mean = (sum >> 17) x this >> 9)
    function f_rcp(t : std_logic_vector(3 downto 0)) return signed is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_signed(384, 10);
            when 4          => return to_signed(194, 10);
            when 8          => return to_signed(324, 10);
            when 12         => return to_signed(162, 10);
            when 5 | 6 | 14 => return to_signed(73, 10);
            when 1 | 2 | 10 => return to_signed(65, 10);
            when others     => return to_signed(32, 10);
        end case;
    end function;
    -- 256 sin(2 pi a / 256), a mod 256
    function f_s8(a : unsigned(7 downto 0)) return signed is
        variable q : unsigned(6 downto 0);
        variable v : signed(9 downto 0);
    begin
        if a(6) = '1' then q := to_unsigned(64, 7) - resize(a(5 downto 0), 7);
        else q := resize(a(5 downto 0), 7); end if;
        v := signed(resize(C_SIN8(to_integer(q)), 10));
        if a(7) = '1' then return -v; else return v; end if;
    end function;
    -- bipolar knob: |k - 512| - 8 outside a +-8 deadband
    function f_bm(k : unsigned(9 downto 0)) return unsigned is
        variable v_s : signed(10 downto 0);
        variable v_m : unsigned(9 downto 0);
    begin
        v_s := signed(resize(k, 11)) - 512;
        if v_s > -9 and v_s < 9 then
            v_m := (others => '0');
        elsif v_s(10) = '1' then
            v_m := unsigned(not v_s(9 downto 0)) - 7;
        else
            v_m := unsigned(v_s(9 downto 0)) - 8;
        end if;
        return v_m(8 downto 0);
    end function;
    -- exp2 converter output: mantissa (Q15) >> (15 - ip), saturating, 0 below 1
    function f_ex(m : unsigned(15 downto 0); ip : signed(6 downto 0)) return unsigned is
    begin
        if ip > 15 then return to_unsigned(65535, 16);
        elsif ip < 0 then return to_unsigned(0, 16);
        else return shift_right(m, 15 - to_integer(unsigned(ip(3 downto 0)))); end if;
    end function;

    attribute no_rw_check : boolean;

    -- ROMs (registered address -> registered data)
    signal lx_a, ly_a, lg_a, lyy_a : unsigned(8 downto 0) := (others => '0');
    signal lx_q, ly_q, lg_q, lyy_q : unsigned(5 downto 0) := (others => '0');
    signal ex1_a, ex2_a : unsigned(8 downto 0) := (others => '0');
    signal ex1_q, ex2_q : unsigned(15 downto 0) := (others => '0');
    signal ug_a, ft_a, pl_a : unsigned(7 downto 0) := (others => '0');
    signal ug_q : std_logic_vector(31 downto 0) := (others => '0');
    signal ft_q : signed(15 downto 0) := (others => '0');
    signal pl_q : std_logic_vector(23 downto 0) := x"108080";

    -- angular table Y | slope (128 entries, written in the zone)
    type t_w24 is array (0 to 127) of std_logic_vector(23 downto 0);
    signal yt : t_w24 := (others => (others => '0'));
    attribute no_rw_check of yt : signal is true;
    signal yt_ra, yt_wa : unsigned(6 downto 0) := (others => '0');
    signal yt_q : std_logic_vector(23 downto 0) := (others => '0');
    signal yt_we : std_logic := '0';
    signal yt_wd : std_logic_vector(23 downto 0) := (others => '0');

    -- colouriser RAM (family, band, sub-step), written in the zone from the palette ROM
    type t_ct is array (0 to 255) of std_logic_vector(23 downto 0);
    signal ct : t_ct := (others => x"108080");
    attribute no_rw_check of ct : signal is true;
    signal ct_ra, ct_wa : unsigned(7 downto 0) := (others => '0');
    signal ct_q : std_logic_vector(23 downto 0) := x"108080";
    signal ct_we : std_logic := '0';
    signal c_run, c_v1 : std_logic := '0';
    signal c_e : unsigned(7 downto 0) := (others => '0');
    signal c_e1 : unsigned(7 downto 0) := (others => '0');
    signal c_acc : unsigned(13 downto 0) := (others => '0');

    -- gradient line store (every 4th pixel): log2 |psi| (Q5)
    type t_ls is array (0 to 511) of std_logic_vector(15 downto 0);
    signal lst : t_ls := (others => (others => '0'));
    attribute no_rw_check of lst : signal is true;
    signal lst_ra, lst_wa : unsigned(8 downto 0) := (others => '0');
    signal lst_q, lst_f : std_logic_vector(15 downto 0) := (others => '0');
    signal lst_wd : std_logic_vector(15 downto 0) := (others => '0');
    signal lst_we : std_logic := '0';

    -- sync delay ring
    type t_sr is array (0 to 255) of std_logic_vector(3 downto 0);
    signal sring : t_sr := (others => "0111");
    attribute no_rw_check of sring : signal is true;
    signal sr_wp, sr_rp : unsigned(7 downto 0) := (others => '0');
    signal sr_q, sr_o : std_logic_vector(3 downto 0) := "0111";

    -- chroma box delay ring (8-bit U | V)
    type t_cr is array (0 to 15) of std_logic_vector(15 downto 0);
    signal cring : t_cr := (others => x"8080");
    attribute no_rw_check of cring : signal is true;
    signal s_dp : unsigned(3 downto 0) := to_unsigned(0, 4);
    signal s_dr : unsigned(3 downto 0) := to_unsigned(10, 4);
    signal s_qa, s_fa : std_logic_vector(15 downto 0) := x"8080";

    -- camera cell store: one 12-bit vertical-slew state per 8-pixel cell
    type t_lb is array (0 to 255) of std_logic_vector(15 downto 0);
    signal lb : t_lb := (others => x"0000");
    attribute no_rw_check of lb : signal is true;
    signal s_lb_wa, s_lb_ra : unsigned(7 downto 0) := (others => '0');
    signal s_lb_wd : std_logic_vector(15 downto 0) := x"0000";
    signal s_lb_we : std_logic := '0';
    signal s_lb_q  : std_logic_vector(15 downto 0) := x"0000";
    signal s_wcol  : unsigned(10 downto 0) := (others => '0');
    signal s_lin   : unsigned(7 downto 0) := (others => '0');
    signal s_lav, s_lav2, s_f1, s_f2 : std_logic := '0';
    signal s_hc    : unsigned(4 downto 0) := (others => '0');
    signal s_lc    : unsigned(2 downto 0) := (others => '0');
    signal s_lcell, s_fcell, s_wcell : unsigned(7 downto 0) := (others => '0');
    signal s_acc, s_sum8 : unsigned(10 downto 0) := (others => '0');
    signal s_cur, s_old, s_new : unsigned(11 downto 0) := (others => '0');
    signal s_lv    : unsigned(11 downto 0) := (others => '0');
    signal s_h1 : unsigned(15 downto 0) := (others => '0');
    signal s_ac    : signed(12 downto 0) := (others => '0');
    signal s_aa, s_aa2 : unsigned(11 downto 0) := (others => '0');
    signal s_am, s_am2 : unsigned(4 downto 0) := (others => '0');
    signal s_asg, s_az, s_bsg, s_bz, s_cz, s_csg2, s_con, s_csg : std_logic := '0';
    signal s_af    : unsigned(8 downto 0) := (others => '0');
    signal s_lc2   : signed(15 downto 0) := (others => '0');
    signal s_msum  : unsigned(28 downto 0) := (others => '0');
    signal zs_sum  : unsigned(28 downto 0) := (others => '0');

    -- oscillator source (Source = Osc): 2-D triangle lattice, drifting
    signal s_ox, s_oy : unsigned(15 downto 0) := (others => '0');
    signal s_ot  : unsigned(7 downto 0) := (others => '0');
    signal s_oxs : unsigned(8 downto 0) := to_unsigned(102, 9);
    signal s_oys : unsigned(9 downto 0) := to_unsigned(121, 10);
    signal s_osum : unsigned(7 downto 0) := (others => '0');

    -- timing / zone / width
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_ys   : unsigned(11 downto 0) := to_unsigned(256, 12);
    signal s_xsr, s_xs : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_zc   : unsigned(11 downto 0) := (others => '0');
    signal s_avq  : std_logic := '0';
    signal s_hcnt, s_wmax : unsigned(11 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := to_unsigned(1920, 12);

    -- knobs (glided, Q3: K2 K4 K6 P12) and switches
    type t_g4 is array (0 to 3) of unsigned(12 downto 0);
    signal s_g : t_g4 := (to_unsigned(512 * 8, 13), to_unsigned(512 * 8, 13), to_unsigned(1023 * 8, 13),
                          to_unsigned(300 * 8, 13));
    signal s_gm : unsigned(12 downto 0) := (others => '0');
    signal s_gd : signed(14 downto 0) := (others => '0');
    signal s_gr : unsigned(9 downto 0) := (others => '0');
    signal z_gp : std_logic_vector(1 downto 0) := "00";
    signal z_gc : integer range 0 to 7 := 0;
    signal z_grun : std_logic := '0';
    signal s_look, s_mono, s_paper, s_pal, s_src : std_logic := '0';

    -- per-field values
    signal z_rk   : unsigned(3 downto 0) := to_unsigned(5, 4);
    signal z_zoom : signed(13 downto 0) := (others => '0');
    signal z_m    : unsigned(8 downto 0) := (others => '0');
    signal z_neg  : std_logic := '0';
    signal z_k5z  : unsigned(2 downto 0) := "000";
    signal z_e    : unsigned(6 downto 0) := to_unsigned(14, 7);
    signal z_binc : unsigned(9 downto 0) := (others => '0');
    signal z_beat : unsigned(15 downto 0) := (others => '0');
    signal z_spin : unsigned(19 downto 0) := (others => '0');
    signal z_l    : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal z_c0x  : unsigned(12 downto 0) := to_unsigned(3072, 13);
    signal z_ns   : std_logic := '1';
    signal z_ls   : unsigned(13 downto 0) := to_unsigned(8669, 14);
    signal z_ln9  : signed(15 downto 0) := to_signed(180, 16);
    signal z_lk9  : signed(15 downto 0) := to_signed(3855, 16);
    signal z_z9   : signed(14 downto 0) := to_signed(3191, 15);
    signal z_g6   : signed(15 downto 0) := to_signed(6143, 16);
    signal z_g6z  : std_logic := '0';
    signal z_bm   : unsigned(6 downto 0) := to_unsigned(43, 7);
    signal z_iv   : unsigned(6 downto 0) := to_unsigned(47, 7);
    type t_u6x5 is array (0 to 4) of unsigned(5 downto 0);
    signal z_thr  : t_u6x5 := (to_unsigned(16, 6), to_unsigned(8, 6), to_unsigned(4, 6), to_unsigned(2, 6), to_unsigned(1, 6));
    signal z_mean : unsigned(11 downto 0) := (others => '0');
    signal c_x0   : signed(13 downto 0) := (others => '0');
    signal y_acc  : signed(19 downto 0) := (others => '0');

    -- writer: serial shift-add multiplier, sequencer
    signal w_st   : unsigned(4 downto 0) := (others => '0');
    signal w_run  : std_logic := '0';
    signal mu_a   : unsigned(11 downto 0) := (others => '0');
    signal mu_s   : signed(24 downto 0) := (others => '0');
    signal mu_neg : std_logic := '0';
    signal mu_k   : unsigned(3 downto 0) := (others => '0');
    signal mu_busy : std_logic := '0';
    signal mu_ld, w_wt : std_logic := '0';
    signal mu_ra  : signed(12 downto 0) := (others => '0');
    signal mu_rb  : signed(9 downto 0) := (others => '0');
    signal w_sin, w_ce, w_se, w_beta : signed(9 downto 0) := (others => '0');
    signal w_j    : unsigned(2 downto 0) := (others => '0');
    signal w_t    : signed(22 downto 0) := (others => '0');
    type t_s13x6 is array (0 to 5) of signed(12 downto 0);
    signal cj     : t_s13x6 := (others => (others => '0'));
    signal yi     : unsigned(6 downto 0) := (others => '0');
    signal yj     : unsigned(2 downto 0) := (others => '0');
    signal va, vs : unsigned(7 downto 0) := (others => '0');
    signal ya     : signed(15 downto 0) := (others => '0');
    signal ycur, yprev, y0s : signed(11 downto 0) := (others => '0');
    signal y_hp   : std_logic := '0';
    signal kt_a   : unsigned(8 downto 0) := (others => '0');
    signal kt_q   : unsigned(15 downto 0) := (others => '0');

    -- generated avid
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc  : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt : unsigned(11 downto 0) := (others => '0');
    signal g_start : std_logic := '0';

    -- beam (stage 0)
    signal bx : signed(13 downto 0) := (others => '0');
    signal by : signed(12 downto 0) := (others => '0');

    -- pixel path
    signal av : std_logic_vector(1 to C_LAT) := (others => '0');
    type t_fl is array (1 to 14) of std_logic_vector(2 downto 0);        -- swap, x < 0, y >= 0
    signal fl : t_fl := (others => (others => '0'));
    signal p1_ax, p1_ay, p2_ax, p2_ay : unsigned(11 downto 0) := (others => '0');
    signal p2_mx, p2_my, p3_mx, p3_my, p4_mx, p4_my, p5_mx, p5_my : unsigned(3 downto 0) := (others => '0');
    signal p3_fx, p3_fy, p4_fx, p4_fy, p5_fx, p5_fy : unsigned(8 downto 0) := (others => '0');
    signal p5_cx, p5_cy : unsigned(5 downto 0) := (others => '0');
    signal p6_lx, p6_ly : unsigned(12 downto 0) := (others => '0');
    signal p7_u : unsigned(12 downto 0) := (others => '0');
    signal p7_lh, p8_lh, p9_lh, p10_lh, p11_lh, p12_lh : unsigned(12 downto 0) := (others => '0');
    signal p8_f, p9_f, p10_f : unsigned(2 downto 0) := (others => '0');
    signal p10_g, p11_g : unsigned(8 downto 0) := (others => '0');
    signal p10_gs : unsigned(4 downto 0) := (others => '0');
    signal p10_a, p11_a : unsigned(11 downto 0) := (others => '0');
    signal p10_as : unsigned(5 downto 0) := (others => '0');
    signal p11_pg : unsigned(7 downto 0) := (others => '0');
    signal p11_pa : unsigned(8 downto 0) := (others => '0');
    signal p12_ug : unsigned(8 downto 0) := (others => '0');
    signal p12_ua : unsigned(11 downto 0) := (others => '0');
    signal p13_lr : unsigned(13 downto 0) := (others => '0');
    signal p13_tq : unsigned(12 downto 0) := (others => '0');
    signal p14_th : unsigned(13 downto 0) := (others => '0');
    signal p14_rb : signed(14 downto 0) := (others => '0');
    signal p15_ip1, p15_ip2, p16_ip1, p16_ip2, p17_ip1, p17_ip2 : signed(6 downto 0) := (others => '0');
    signal p15_lm, p16_lm, p17_lm, p18_lm : signed(17 downto 0) := (others => '0');
    signal p15_yf, p16_yf, p17_yf : unsigned(2 downto 0) := (others => '0');
    signal p17_m1, p17_m2 : unsigned(15 downto 0) := (others => '0');
    signal p17_y : signed(11 downto 0) := (others => '0');
    signal p17_ys : signed(9 downto 0) := (others => '0');
    signal p18_rb, p18_dec : unsigned(15 downto 0) := (others => '0');
    signal p18_y : signed(11 downto 0) := (others => '0');
    signal p18_py : signed(13 downto 0) := (others => '0');
    signal p19_v : signed(16 downto 0) := (others => '0');
    signal p19_s, p20_s, p21_s, p22_s, p23_s, p24_s, p25_s : signed(17 downto 0) := (others => '0');
    signal p19_yv : signed(12 downto 0) := (others => '0');
    signal p20_av, p21_av : unsigned(15 downto 0) := (others => '0');
    signal p20_ay, p21_ay : unsigned(10 downto 0) := (others => '0');
    type t_sg is array (20 to 26) of std_logic;
    signal psg : t_sg := (others => '0');
    signal p21_mv, p22_mv, p23_mv, p24_mv : unsigned(3 downto 0) := (others => '0');
    signal p21_my, p22_my, p23_my, p24_my : unsigned(3 downto 0) := (others => '0');
    signal p22_fv, p23_fv, p24_fv, p22_fy, p23_fy, p24_fy : unsigned(8 downto 0) := (others => '0');
    signal p24_cv, p24_cy : unsigned(5 downto 0) := (others => '0');
    signal p25_lg, p25_ly : unsigned(13 downto 0) := (others => '0');
    signal p26_lp, p27_lp : signed(17 downto 0) := (others => '0');
    signal p27_d : signed(18 downto 0) := (others => '0');
    signal p27_sp, p27_sc, p27_con : std_logic := '0';
    signal p27_lc : signed(15 downto 0) := (others => '0');
    signal p28_big, p29_big, p30_big : signed(17 downto 0) := (others => '0');
    signal p28_far, p29_far, p30_far : std_logic := '0';
    type t_sgb is array (28 to 37) of std_logic;
    signal sgb : t_sgb := (others => '0');
    signal p30_f : signed(15 downto 0) := (others => '0');
    signal p31_l : signed(17 downto 0) := (others => '0');
    signal p32_lev : signed(17 downto 0) := (others => '0');
    signal p32_lq, p33_lq, p34_lq, p35_lq : unsigned(9 downto 0) := (others => '0');
    signal p33_prod : unsigned(16 downto 0) := (others => '0');
    type t_bp is array (33 to 37) of std_logic;
    signal pos : t_bp := (others => '0');
    signal p34_phi : unsigned(13 downto 0) := (others => '0');
    signal p34_dlx, p35_dlx, p35_dly : unsigned(9 downto 0) := (others => '0');
    signal p35_k, p36_k, p37_k : unsigned(4 downto 0) := (others => '0');
    signal p35_f, p36_f, p37_f : unsigned(7 downto 0) := (others => '0');
    signal p31_g0, p32_g0, p33_g0, p34_g0, p35_g0 : std_logic := '0';
    signal p31_ix, p32_ix, p33_ix, p34_ix, p35_ix : unsigned(8 downto 0) := (others => '0');
    signal c30 : unsigned(10 downto 0) := (others => '0');
    signal h_lqa, h_lqc : unsigned(9 downto 0) := (others => '0');
    signal p36_gl : unsigned(10 downto 0) := (others => '0');
    signal p37_cl : unsigned(2 downto 0) := (others => '0');
    type t_bk is array (38 to 40) of std_logic;
    signal bk : t_bk := (others => '0');
    signal p40_c : std_logic_vector(23 downto 0) := x"108080";
    signal s_y41, s_u41, s_v41 : unsigned(9 downto 0) := to_unsigned(512, 10);
    type t_yd is array (1 to 5) of unsigned(9 downto 0);
    signal yd : t_yd := (others => to_unsigned(64, 10));

    -- output conditioning
    signal s_bau, s_bav, s_baud, s_bavd : unsigned(10 downto 0) := to_unsigned(1024, 11);
    signal s_bah : std_logic_vector(7 downto 0) := (others => '0');
    signal s_y42, s_y43, s_y44 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u43, s_v43, s_u44, s_v44 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_av44 : std_logic := '0';
    constant C_KY : unsigned(9 downto 0) := to_unsigned(64, 10);
    constant C_KU : unsigned(9 downto 0) := to_unsigned(512, 10);
    constant C_KV : unsigned(9 downto 0) := to_unsigned(512, 10);
    -- the paper ground (cream; U = Cr, V = Cb)
    constant C_PY : unsigned(9 downto 0) := to_unsigned(880, 10);
    constant C_PU : unsigned(9 downto 0) := to_unsigned(520, 10);
    constant C_PV : unsigned(9 downto 0) := to_unsigned(488, 10);

begin

    p_lbl : process(clk)
    begin
        if rising_edge(clk) then
            s_lbl0 <= f_lbl9(unsigned(registers_in(0)));
            s_lbl4 <= f_lbl8(unsigned(registers_in(4)));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    p_roms : process(clk)
    begin
        if rising_edge(clk) then
            lx_q  <= C_LOG9(to_integer(lx_a));
            ly_q  <= C_LOG9(to_integer(ly_a));
            lg_q  <= C_LOG9(to_integer(lg_a));
            lyy_q <= C_LOG9(to_integer(lyy_a));
            ex1_q <= C_EXP9(to_integer(ex1_a));
            ex2_q <= C_EXP9(to_integer(ex2_a));
            ug_q  <= C_UGA(to_integer(ug_a));
            ft_q  <= C_FT(to_integer(ft_a));
            pl_q  <= C_OPAL(to_integer(pl_a));
            kt_q  <= C_K4T(to_integer(kt_a));
        end if;
    end process p_roms;

    p_yt : process(clk)
    begin
        if rising_edge(clk) then
            yt_q <= yt(to_integer(yt_ra));
            if yt_we = '1' then yt(to_integer(yt_wa)) <= yt_wd; end if;
        end if;
    end process p_yt;

    p_ct : process(clk)
    begin
        if rising_edge(clk) then
            ct_q <= ct(to_integer(ct_ra));
            if ct_we = '1' then ct(to_integer(ct_wa)) <= pl_q; end if;
        end if;
    end process p_ct;

    p_lst : process(clk)
    begin
        if rising_edge(clk) then
            lst_q <= lst(to_integer(lst_ra));
            if lst_we = '1' then lst(to_integer(lst_wa)) <= lst_wd; end if;
        end if;
    end process p_lst;

    p_lb : process(clk)
    begin
        if rising_edge(clk) then
            s_lb_q <= lb(to_integer(s_lb_ra));
            if s_lb_we = '1' then lb(to_integer(s_lb_wa)) <= s_lb_wd; end if;
        end if;
    end process p_lb;

    -- syncs: written every clock, read C_LAT - 2 back, then two registers
    p_sring : process(clk)
    begin
        if rising_edge(clk) then
            sr_q <= sring(to_integer(sr_rp));
            sring(to_integer(sr_wp)) <= '0' & data_in.field_n & data_in.vsync_n & data_in.hsync_n;
            sr_wp <= sr_wp + 1;
            sr_rp <= sr_wp - (C_LAT - 3);
            sr_o <= sr_q;
        end if;
    end process p_sring;

    -- chroma box input, 8 samples back
    p_cring : process(clk)
    begin
        if rising_edge(clk) then
            s_dp <= s_dp + 1; s_dr <= s_dr + 1;
            s_qa <= cring(to_integer(s_dr));
            cring(to_integer(s_dp)) <= std_logic_vector(s_u41(9 downto 2)) & std_logic_vector(s_v41(9 downto 2));
            s_fa <= s_qa;
        end if;
    end process p_cring;

    ---------------------------------------------------------------------------
    -- Controls, vblank zone, glides, per-field decodes
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
        variable v_g  : unsigned(9 downto 0);
        variable v_t  : unsigned(18 downto 0);
        variable v_x  : signed(14 downto 0);
        variable v_k  : unsigned(9 downto 0);
        variable v_9  : unsigned(13 downto 0);
        variable v_ri : integer range 0 to 8;
        variable v_n  : unsigned(9 downto 0);
        variable v_m  : unsigned(4 downto 0);
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            s_ys  <= f_vstep_y(s_tid);
            s_xsr <= f_vstep_x(s_tid);
            s_oys <= f_oys(s_tid);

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
                s_look  <= registers_in(6)(0);
                s_mono  <= registers_in(6)(1);
                s_paper <= registers_in(6)(2);
                s_pal   <= registers_in(6)(3);
                s_src   <= registers_in(6)(4);
                s_xs    <= s_xsr;
                case to_integer(s_xsr) is
                    when 4      => s_oxs <= to_unsigned(204, 9);
                    when 3      => s_oxs <= to_unsigned(153, 9);
                    when others => s_oxs <= to_unsigned(102, 9);
                end case;
            end if;

            -- glide (1/8 of the gap per field, +-2-code deadband): four clocks per channel (K2 K4 K6 P12)
            if s_zgo = '1' then
                z_gp <= "00"; z_gc <= 0; z_grun <= '1';
            elsif z_grun = '1' then
                case z_gp is
                    when "00" =>
                        s_gm <= s_g(z_gc);
                        case z_gc is
                            when 0      => s_gr <= unsigned(registers_in(1));
                            when 1      => s_gr <= unsigned(registers_in(3));
                            when 2      => s_gr <= unsigned(registers_in(5));
                            when others => s_gr <= unsigned(registers_in(7));
                        end case;
                        z_gp <= "11";
                    when "11" =>
                        s_gd <= signed(resize(s_gr & "000", 15)) - signed(resize(s_gm, 15));
                        z_gp <= "01";
                    when "01" =>
                        if s_gd > 16 or s_gd < -16 then s_gd <= shift_right(s_gd, 3);
                        else s_gd <= (others => '0'); end if;
                        z_gp <= "10";
                    when others =>
                        s_g(z_gc) <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                        z_gp <= "00";
                        if z_gc = 3 then z_grun <= '0'; end if;
                        if z_gc /= 7 then z_gc <= z_gc + 1; end if;
                end case;
            end if;

            if s_zone = '1' then
                case to_integer(s_zc) is
                    when 32 =>
                        -- Orbital: nine zones of k x 9 / 1024, latched 8 codes inside a zone; both ends always reachable
                        v_k := s_lbl0;
                        v_9 := shift_left(resize(v_k, 14), 3) + resize(v_k, 14);
                        if v_k < 8 then z_rk <= to_unsigned(0, 4);
                        elsif v_k > 1015 then z_rk <= to_unsigned(8, 4);
                        elsif v_9(9 downto 0) >= 72 and v_9(9 downto 0) <= 951 then z_rk <= v_9(13 downto 10);
                        end if;
                        -- zoom = 6 (g - 512), built unsigned (6 g - 3072) so no sign net feeds both carry inputs
                        v_9 := resize(s_g(0)(12 downto 3), 14);
                        z_zoom <= signed(shift_left(v_9, 2) + shift_left(v_9, 1)) - 3072;
                        z_m <= f_bm(unsigned(registers_in(2)));
                        z_neg <= not registers_in(2)(9);
                        kt_a <= '0' & s_g(1)(12 downto 5);
                        -- Colour: 8 zones of 128 codes, latched 8 codes inside a zone, the ends always selected
                        v_k := s_lbl4;
                        if v_k < 8 then z_k5z <= "100";
                        elsif v_k > 1015 then z_k5z <= "011";
                        elsif v_k(6 downto 3) /= "0000" and v_k(6 downto 3) /= "1111" then
                            z_k5z <= v_k(9 downto 7) xor "100";
                        end if;
                        -- Camera gain: log2 K6 (msb + linear mantissa), K6 = 0 -> off
                        v_g := s_g(2)(12 downto 3);
                        v_m := f_msb(v_g);
                        v_n := shift_left(v_g, 9 - to_integer(v_m(3 downto 0)));
                        z_g6 <= signed(resize(v_m(3 downto 0) & v_n(8 downto 0), 16)) + 1536;
                        if v_g = 0 then z_g6z <= '1'; else z_g6z <= '0'; end if;
                        v_g := s_g(3)(12 downto 3);
                        z_e <= resize(v_g(9 downto 5), 7) + resize(v_g(9 downto 8), 7) + 3;
                        z_binc <= resize(v_g(9 downto 1), 10) + 218;
                    when 33 =>
                        z_beat <= z_beat + z_binc;
                        v_ri := to_integer(z_rk);
                        z_l   <= C_RN_L(v_ri)(2 downto 0);
                        z_c0x <= C_RN_C0(v_ri)(12 downto 0);
                        z_ns  <= C_RN_NS(v_ri)(0);
                        z_ls  <= C_RN_LS(v_ri)(13 downto 0);
                        z_ln9 <= C_RN_LN(v_ri);
                        z_lk9 <= C_RN_LK(v_ri);
                    when 34 =>
                        z_z9 <= resize(shift_right(signed(resize(z_ls, 16)) + resize(z_zoom, 16), 2), 15) + 1024;
                        kt_a(8) <= '1';
                    when 35 =>
                        z_bm <= kt_q(13 downto 7); z_iv <= kt_q(6 downto 0);
                    when 36 =>
                        z_thr(0) <= kt_q(5 downto 0);
                        z_thr(1) <= resize(shift_right(resize(kt_q(5 downto 0), 7) + 1, 1), 6);
                        z_thr(2) <= resize(shift_right(resize(kt_q(5 downto 0), 7) + 3, 2), 6);
                        z_thr(3) <= resize(shift_right(resize(kt_q(5 downto 0), 7) + 7, 3), 6);
                        z_thr(4) <= resize(shift_right(resize(kt_q(5 downto 0), 7) + 15, 4), 6);
                    when 51 =>
                        -- x of the first pixel, xs (1 - W) in quarter virtual px (W = the standard width)
                        case to_integer(s_xs) is
                            when 4      => c_x0 <= to_signed(-2876, 14);
                            when 3      => c_x0 <= to_signed(-3837, 14);
                            when others => c_x0 <= to_signed(-3838, 14);
                        end case;
                    when others => null;
                end case;
            end if;
        end if;
    end process p_ctrl;

    ---------------------------------------------------------------------------
    -- Writer (zone): one serial shift-add multiplier (13 clocks a product); spin,
    -- the excite coefficients, the angular table (128 entries, five harmonic
    -- products each), the camera mean.  Clock-enabled by the zone (it pauses
    -- outside it) and restarted at zone clock 38; done in ~9,400 clocks.
    ---------------------------------------------------------------------------

    p_eng : process(clk)
        variable v_a  : signed(12 downto 0);
        variable v_b  : signed(9 downto 0);
        variable v_go : std_logic;
        variable v_d  : unsigned(1 downto 0);
        variable v_p  : signed(23 downto 0);
        variable v_y  : signed(15 downto 0);
        variable v_ys : signed(12 downto 0);
        variable v_i  : integer range 0 to 35;
        variable v_ua : unsigned(11 downto 0);
        variable v_ub : unsigned(9 downto 0);
        variable v_ad, v_sm : signed(14 downto 0);
        variable v_cr : unsigned(19 downto 0);
    begin
        if rising_edge(clk) then
            yt_we <= '0'; ct_we <= '0';
            w_sin <= f_s8(va);                               -- registered: va must settle a clock first
            if s_zone = '1' then
                -- multiplier: a load clock (operand magnitudes), then one multiplier bit a clock
                if mu_ld = '1' then
                    mu_ld <= '0';
                    if mu_ra(12) = '1' then v_ua := unsigned(resize(-mu_ra, 12)); else v_ua := unsigned(mu_ra(11 downto 0)); end if;
                    mu_a <= v_ua;
                    if mu_rb(9) = '1' then v_ub := unsigned(-mu_rb); else v_ub := unsigned(mu_rb); end if;
                    mu_s <= signed(resize(v_ub, 25));
                    mu_neg <= mu_ra(12) xor mu_rb(9);
                elsif mu_busy = '1' then
                    if mu_s(0) = '1' then v_ad := signed(resize(mu_a, 15)); else v_ad := (others => '0'); end if;
                    if mu_neg = '1' then v_sm := mu_s(24 downto 10) - v_ad; else v_sm := mu_s(24 downto 10) + v_ad; end if;
                    mu_s <= v_sm(14) & v_sm & mu_s(9 downto 1);
                    if mu_k = 9 then mu_busy <= '0'; end if;
                    mu_k <= mu_k + 1;
                elsif mu_k = 10 then
                    mu_k <= (others => '0');
                end if;

                -- colouriser job: entry (family, 4 band + sub-step) <- palette ROM at min((idx + 2) iv / 32, 63)
                if s_zc = 40 then
                    c_run <= '1'; c_e <= (others => '0'); c_acc <= shift_left(resize(z_iv, 14), 1);
                elsif c_run = '1' then
                    pl_a(7) <= s_pal; pl_a(6) <= c_e(7);
                    if c_acc(13 downto 11) /= "000" then pl_a(5 downto 0) <= (others => '1');
                    else pl_a(5 downto 0) <= c_acc(10 downto 5); end if;
                    if c_e(6 downto 0) = "1111111" then c_acc <= shift_left(resize(z_iv, 14), 1);
                    else c_acc <= c_acc + resize(z_iv, 14); end if;
                    c_e1 <= c_e; c_e <= c_e + 1;
                    if c_e = 255 then c_run <= '0'; end if;
                end if;
                -- pl_a is registered one clock after c_e, pl_q one more: write entry e when pl_q holds it
                if s_zc = 40 then c_v1 <= '0'; else c_v1 <= c_run; end if;
                if c_v1 = '1' then ct_we <= '1'; ct_wa <= c_e1; end if;

                -- sequencer
                v_go := '0'; v_a := (others => '0'); v_b := (others => '0');
                -- start at zone clock 38 (a run left over from a short sim vblank finishes first)
                if s_zc = 38 and w_run = '0' then
                    w_st <= to_unsigned(1, 5); w_run <= '1';
                elsif w_run = '1' and mu_busy = '0' and mu_k = 0 and w_wt = '1' then
                    w_wt <= '0';                                 -- one clock for the registered sine
                elsif w_run = '1' and mu_busy = '0' and mu_k = 0 then
                    case to_integer(w_st) is
                        when 1 => va <= resize(z_e, 8); w_wt <= '1'; w_st <= w_st + 1;
                        when 2 => w_se <= w_sin; va <= to_unsigned(64, 8) - resize(z_e, 8); w_wt <= '1'; w_st <= w_st + 1;
                        when 3 => w_ce <= w_sin; va <= z_beat(15 downto 8) + 64; w_wt <= '1'; w_st <= w_st + 1;
                        when 4 =>                                    -- beta = sin e cos(beat)
                            v_a := resize(w_se, 13); v_b := w_sin; v_go := '1'; w_st <= w_st + 1;
                        when 5 =>                                    -- Spin m^2
                            w_beta <= resize(shift_right(mu_s(22 downto 0), 8), 10);
                            v_a := signed(resize(z_m, 13)); v_b := signed(resize(z_m, 10)); v_go := '1';
                            w_st <= w_st + 1;
                        when 6 =>                                    -- x 170
                            v_a := resize(mu_s(20 downto 8), 13); v_b := to_signed(170, 10); v_go := '1';
                            w_st <= w_st + 1;
                        when 7 =>                                    -- spin
                            if z_m /= 0 then
                                if z_neg = '1' then z_spin <= z_spin - unsigned(mu_s(17 downto 4));
                                else z_spin <= z_spin + unsigned(mu_s(17 downto 4)); end if;
                            end if;
                            w_j <= (others => '0');
                            w_st <= w_st + 1;
                        when 8 =>                                    -- cos e x B_l[j]
                            v_i := to_integer(z_l) * 6 + to_integer(w_j);
                            v_a := resize(C_B10(v_i), 13); v_b := w_ce; v_go := '1';
                            w_st <= w_st + 1;
                        when 9 =>                                    -- beta x B_l+1[j]
                            w_t <= mu_s(22 downto 0);
                            v_i := (to_integer(z_l) + 1) * 6 + to_integer(w_j);
                            v_a := resize(C_B10(v_i), 13); v_b := w_beta; v_go := '1';
                            w_st <= w_st + 1;
                        when 10 =>                                   -- c_j
                            v_p := resize(w_t, 24) + resize(mu_s(22 downto 0), 24);
                            cj(5) <= resize(shift_right(v_p, 8), 13);
                            for k in 0 to 4 loop cj(k) <= cj(k + 1); end loop;
                            if w_j = 5 then w_st <= w_st + 1; else w_st <= to_unsigned(8, 5); end if;
                            w_j <= w_j + 1;
                        when 11 =>                                   -- the angular stream
                            yi <= (others => '0'); yj <= to_unsigned(1, 3); va <= (others => '0'); vs <= (others => '0');
                            ya <= resize(cj(0), 16); y_hp <= '0'; w_wt <= '1';
                            w_st <= w_st + 1;
                        when 12 =>
                            v_a := cj(1); v_b := w_sin; v_go := '1';     -- c1 .. c5 rotate through cj(1)
                            -- the next product's sine address now (the registered sine has 13 clocks)
                            if yj = 5 then va <= vs + 2; vs <= vs + 2; else va <= va + vs; end if;
                            w_st <= w_st + 1;
                        when 13 =>
                            v_y := ya + resize(shift_right(mu_s(22 downto 0), 8), 16);
                            for k in 1 to 4 loop cj(k) <= cj(k + 1); end loop; cj(5) <= cj(1);
                            if yj = 5 then
                                ycur <= v_y(11 downto 0);
                                ya <= resize(cj(0), 16);
                                yj <= to_unsigned(1, 3);
                                w_st <= to_unsigned(14, 5);
                            else
                                ya <= v_y;
                                yj <= yj + 1;
                                w_st <= to_unsigned(12, 5);
                            end if;
                        when 14 =>                                   -- write the previous entry with its slope
                            if y_hp = '1' then
                                v_ys := resize(ycur, 13) - resize(yprev, 13);   -- |slope| <= 302, |Y| <= 1448: no clamps
                                yt_we <= '1'; yt_wa <= yi - 1;
                                yt_wd <= std_logic_vector(resize(yprev, 14)) & std_logic_vector(v_ys(9 downto 0));
                            else
                                y0s <= ycur;
                            end if;
                            yprev <= ycur; y_hp <= '1';
                            yi <= yi + 1;
                            if yi = 127 then w_st <= to_unsigned(15, 5); else w_st <= to_unsigned(12, 5); end if;
                        when 15 =>                                   -- the last entry wraps to the first
                            v_ys := resize(y0s, 13) - resize(yprev, 13);
                            yt_we <= '1'; yt_wa <= to_unsigned(127, 7);
                            yt_wd <= std_logic_vector(resize(yprev, 14)) & std_logic_vector(v_ys(9 downto 0));
                            w_st <= w_st + 1;
                        when 16 =>                                   -- camera mean = (sum >> 17) x 2^26 / pixels >> 9
                            v_a := signed(resize(zs_sum(28 downto 17), 13)); v_b := f_rcp(s_tid); v_go := '1';
                            w_st <= w_st + 1;
                        when 17 =>
                            if mu_s(22 downto 17) /= "000000" then z_mean <= x"FF0";
                            else z_mean <= unsigned(mu_s(16 downto 9)) & "0000"; end if;
                            w_run <= '0';
                        when others => w_run <= '0';
                    end case;
                end if;
                if v_go = '1' then
                    mu_ra <= v_a; mu_rb <= v_b; mu_ld <= '1';
                    mu_k <= (others => '0'); mu_busy <= '1';
                end if;
            end if;
        end if;
    end process p_eng;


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
    -- Source: oscillator (2-D triangle lattice, drifting) or camera luma
    -- ((Y >> 2) - 16), 8-pixel cells, a vertical slew (1/8 per line, the state in
    -- the cell store), two horizontal slews (1/8 per pixel); AC-coupled against
    -- the previous field's mean; log2 |ac| (msb + linear mantissa) + the K6 gain.
    ---------------------------------------------------------------------------
    p_src : process(clk)
        variable v_l : unsigned(7 downto 0);
        variable v_s : unsigned(7 downto 0);
        variable v_d : signed(12 downto 0);
        variable v_e : signed(16 downto 0);
        variable v_n : unsigned(11 downto 0);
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
                v_l := unsigned(data_in.y(9 downto 2));
                if v_l > 16 then s_lin <= v_l - 16; else s_lin <= (others => '0'); end if;
            end if;
            s_lav   <= data_in.avid;
            s_lc    <= s_wcol(2 downto 0);
            s_lcell <= s_wcol(10 downto 3);
            if data_in.avid = '1' then
                s_wcol  <= s_wcol + 1;
                -- next cell's state (prefetch); the last cell reads itself, never past the line
                if resize(s_wcol(10 downto 3), 9) + 1 >= s_w(11 downto 3) then s_lb_ra <= s_wcol(10 downto 3);
                else s_lb_ra <= s_wcol(10 downto 3) + 1; end if;
            else
                s_wcol  <= (others => '0');
                s_lb_ra <= (others => '0');
            end if;
            if s_zgo = '1' then
                zs_sum <= s_msum; s_msum <= (others => '0');
            elsif s_lav = '1' then
                s_msum <= s_msum + s_lin;
            end if;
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
            v_d := signed(resize(s_sum8 & '0', 13)) - signed(resize(s_old, 13));
            v_d := signed(resize(s_old, 13)) + shift_right(v_d, 3);
            s_new   <= unsigned(v_d(11 downto 0));
            s_wcell <= s_fcell;
            s_f2    <= s_f1;
            s_lb_we <= s_f2;
            s_lb_wa <= s_wcell;
            s_lb_wd <= "0000" & std_logic_vector(s_new);

            -- the displayed camera runs ~30 px ahead of the beam: hold the last cell for 31 clocks past
            -- the line end (no edge stripe), then load cell 0 so the slew settles for the next line
            s_lav2 <= s_lav;
            if s_lav2 = '1' then s_hc <= (others => '0'); elsif s_hc /= 31 then s_hc <= s_hc + 1; end if;
            if s_lav2 = '1' or s_hc = 31 then s_lv <= unsigned(s_lb_q(11 downto 0)); end if;
            v_e  := signed(resize(s_lv & "0000", 17)) - signed(resize(s_h1, 17));
            v_e  := signed(resize(s_h1, 17)) + shift_right(v_e, 3);
            s_h1 <= unsigned(v_e(15 downto 0));
            -- AC coupling, |ac|, msb, mantissa, + gain
            s_ac <= signed(resize(s_h1(15 downto 4), 13)) - signed(resize(z_mean, 13));
            if s_ac(12) = '1' then s_aa <= unsigned(resize(-s_ac, 12)); else s_aa <= unsigned(s_ac(11 downto 0)); end if;
            s_asg <= s_ac(12);
            if s_ac = 0 then s_az <= '1'; else s_az <= '0'; end if;
            s_am <= f_msb(s_aa); s_aa2 <= s_aa; s_bsg <= s_asg; s_bz <= s_az;
            v_n := shift_left(s_aa2, 11 - to_integer(s_am(3 downto 0)));
            s_af <= v_n(10 downto 2); s_am2 <= s_am; s_csg2 <= s_bsg; s_cz <= s_bz;
            s_lc2 <= signed(resize(s_am2(3 downto 0) & s_af, 16)) + z_g6;
            s_con <= not (s_cz or z_g6z);
            s_csg <= s_csg2;
        end if;
    end process p_src;

    ---------------------------------------------------------------------------
    -- Beam (stage 0): x in quarter virtual px (2 xs per pixel), y per field line
    ---------------------------------------------------------------------------
    p_beam : process(clk)
    begin
        if rising_edge(clk) then
            if s_zone = '1' and s_zc = 60 then
                y_acc <= signed(resize(s_ys(11 downto 1), 20)) - 138240;
            elsif g_start = '1' then
                by <= y_acc(18 downto 6);
                y_acc <= y_acc + signed(resize(s_ys, 20));
            end if;
            if g_start = '1' then
                bx <= c_x0;
            elsif g_avid = '1' then
                bx <= bx + signed(resize(s_xs & '0', 14));
            end if;
        end if;
    end process p_beam;

    ---------------------------------------------------------------------------
    -- Pixel path
    ---------------------------------------------------------------------------
    ---------------------------------------------------------------------------
    -- Pixel path
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_a   : signed(13 downto 0);
        variable v_b   : signed(12 downto 0);
        variable v_ax, v_ay : unsigned(11 downto 0);
        variable v_n12 : unsigned(11 downto 0);
        variable v_u   : unsigned(12 downto 0);
        variable v_t   : unsigned(13 downto 0);
        variable v_x1  : signed(15 downto 0);
        variable v_lm  : signed(20 downto 0);
        variable v_la, v_lb : signed(20 downto 0);
        variable v_v   : signed(16 downto 0);
        variable v_y   : signed(12 downto 0);
        variable v_n16 : unsigned(15 downto 0);
        variable v_n11 : unsigned(10 downto 0);
        variable v_ad  : unsigned(18 downto 0);
        variable v_lv  : unsigned(10 downto 0);
        variable v_dd  : signed(18 downto 0);
        variable v_mx, v_mn : unsigned(9 downto 0);
        variable v_thr : unsigned(8 downto 0);
        variable v_rp  : unsigned(15 downto 0);
        variable v_jj  : unsigned(1 downto 0);
        variable v_kk  : unsigned(4 downto 0);
        variable v_fz  : std_logic;
        variable v_u8, v_v8, v_sw : unsigned(7 downto 0);
        variable v_by, v_bu, v_bv, v_ty : unsigned(9 downto 0);
        variable v_s11 : unsigned(10 downto 0);
        variable v_d11 : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            av(1) <= g_avid;
            for k in 2 to C_LAT loop av(k) <= av(k - 1); end loop;
            for k in 2 to 14 loop fl(k) <= fl(k - 1); end loop;

            -- 1: |x|, |y| (zero reads as 1), swap / quadrant flags
            if bx(13) = '1' then v_a := -bx; else v_a := bx; end if;
            v_ax := unsigned(v_a(11 downto 0));
            if by(12) = '1' then v_b := -by; else v_b := by; end if;
            v_ay := unsigned(v_b(11 downto 0));
            if v_ay = 0 then v_ay := to_unsigned(1, 12); end if;
            p1_ax <= v_ax; p1_ay <= v_ay;
            if v_ay >= v_ax then fl(1)(2) <= '1'; else fl(1)(2) <= '0'; end if;
            fl(1)(1) <= bx(13); fl(1)(0) <= not by(12);
            -- 2: msb
            p2_ax <= p1_ax; p2_ay <= p1_ay;
            p2_mx <= f_msb(p1_ax)(3 downto 0); p2_my <= f_msb(p1_ay)(3 downto 0);
            -- 3: normalise -> 9-bit fraction (Q9), ROM addresses
            v_n12 := shift_left(p2_ax, 11 - to_integer(p2_mx)); p3_fx <= v_n12(10 downto 2); lx_a <= v_n12(10 downto 2);
            v_n12 := shift_left(p2_ay, 11 - to_integer(p2_my)); p3_fy <= v_n12(10 downto 2); ly_a <= v_n12(10 downto 2);
            p3_mx <= p2_mx; p3_my <= p2_my;
            -- 4: ROM ; 5: fabric
            p4_fx <= p3_fx; p4_fy <= p3_fy; p4_mx <= p3_mx; p4_my <= p3_my;
            p5_cx <= lx_q; p5_cy <= ly_q; p5_fx <= p4_fx; p5_fy <= p4_fy; p5_mx <= p4_mx; p5_my <= p4_my;
            -- 6: log2 |x|, log2 |y| (Q9)
            p6_lx <= shift_left(resize(p5_mx, 13), 9) + resize(p5_fx, 13) + resize(p5_cx, 13);
            p6_ly <= shift_left(resize(p5_my, 13), 9) + resize(p5_fy, 13) + resize(p5_cy, 13);
            -- 7: u = log2(hi / lo)
            if fl(6)(2) = '1' then v_u := p6_ly - p6_lx; p7_lh <= p6_ly;
            else v_u := p6_lx - p6_ly; p7_lh <= p6_lx; end if;
            p7_u <= v_u;
            -- 8: table address, 3-bit fraction
            ug_a <= p7_u(12 downto 5); p8_f <= p7_u(4 downto 2); p8_lh <= p7_lh;
            -- 9: ROM ; 10: fabric
            p9_f <= p8_f; p9_lh <= p8_lh;
            p10_g <= unsigned(ug_q(31 downto 23)); p10_gs <= unsigned(ug_q(22 downto 18));
            p10_a <= unsigned(ug_q(17 downto 6)); p10_as <= unsigned(ug_q(5 downto 0));
            p10_f <= p9_f; p10_lh <= p9_lh;
            -- 11: interpolation products
            p11_pg <= p10_gs * p10_f; p11_pa <= p10_as * p10_f;
            p11_g <= p10_g; p11_a <= p10_a; p11_lh <= p10_lh;
            -- 12
            p12_ug <= p11_g - resize(p11_pg(7 downto 3), 9);
            p12_ua <= p11_a - resize(p11_pa(8 downto 3), 12);
            p12_lh <= p11_lh;
            -- 13: log2 r (Q9) ; octant angle
            p13_lr <= resize(p12_lh, 14) + resize(p12_ug, 14);
            if fl(12)(2) = '1' then p13_tq <= resize(p12_ua, 13);
            else p13_tq <= to_unsigned(4096, 13) - resize(p12_ua, 13); end if;
            -- 14: full angle (2^14 per turn, from +z up, clockwise) ; log2 r in a0 (rung scale and zoom)
            if fl(13)(1) = '0' and fl(13)(0) = '0' then p14_th <= resize(p13_tq, 14);
            elsif fl(13)(1) = '0' then p14_th <= to_unsigned(8192, 14) - resize(p13_tq, 14);
            elsif fl(13)(0) = '1' then p14_th <= to_unsigned(8192, 14) + resize(p13_tq, 14);
            else p14_th <= to_unsigned(0, 14) - resize(p13_tq, 14); end if;
            p14_rb <= signed(resize(p13_lr, 15)) - z_z9;
            -- 15: the two exp2 converters' addresses (r in a0 x 256, the decay in Q9 octaves) ; l log r + LN ;
            --     the angular table address
            v_x1 := resize(p14_rb, 16) + 4096;
            ex1_a <= unsigned(v_x1(8 downto 0)); p15_ip1 <= v_x1(15 downto 9);
            v_x1 := resize(p14_rb, 16) + resize(z_lk9, 16);
            ex2_a <= unsigned(v_x1(8 downto 0)); p15_ip2 <= v_x1(15 downto 9);
            -- l x rho as ONE add of gated operands (no sign net on both carry inputs: router1 self-add hang)
            v_la := (others => '0'); v_lb := (others => '0');
            if z_l = 4 then v_la := shift_left(resize(p14_rb, 21), 2);
            elsif z_l = 2 or z_l = 3 then v_la := shift_left(resize(p14_rb, 21), 1); end if;
            if z_l = 1 or z_l = 3 then v_lb := resize(p14_rb, 21); end if;
            v_lm := v_la + v_lb;
            p15_lm <= resize(v_lm + resize(z_ln9, 21), 18);
            v_t := p14_th + z_spin(19 downto 6);
            yt_ra <= v_t(13 downto 7); p15_yf <= v_t(6 downto 4);
            -- 16: ROM / RAM ; 17: fabric
            p16_ip1 <= p15_ip1; p16_ip2 <= p15_ip2; p16_lm <= p15_lm; p16_yf <= p15_yf;
            p17_m1 <= ex1_q; p17_m2 <= ex2_q; p17_ip1 <= p16_ip1; p17_ip2 <= p16_ip2; p17_lm <= p16_lm;
            p17_y <= signed(yt_q(21 downto 10)); p17_ys <= signed(yt_q(9 downto 0)); p17_yf <= p16_yf;
            -- 18: exp2 shifts ; angular interpolation product
            p18_rb <= f_ex(p17_m1, p17_ip1); p18_dec <= f_ex(p17_m2, p17_ip2); p18_lm <= p17_lm;
            p18_py <= p17_ys * signed('0' & p17_yf); p18_y <= p17_y;
            -- 19: c0 - r ; l log r + LN - decay ; Y
            p19_v <= signed(resize(z_c0x, 17)) - signed(resize(p18_rb, 17));
            p19_s <= p18_lm - signed(resize(p18_dec, 18));
            p19_yv <= resize(p18_y, 13) + resize(shift_right(p18_py, 3), 13);
            -- 20: magnitudes (zero reads as 1) ; the sign of psi
            v_v := p19_v; if v_v(16) = '1' then v_v := -v_v; end if;
            p20_av <= unsigned(v_v(15 downto 0));
            if v_v = 0 then p20_av <= to_unsigned(1, 16); end if;
            v_y := p19_yv; if v_y(12) = '1' then v_y := -v_y; end if;
            p20_ay <= unsigned(v_y(10 downto 0));
            if v_y = 0 then p20_ay <= to_unsigned(1, 11); end if;
            if z_c0x /= 0 then psg(20) <= p19_v(16) xor z_ns xor p19_yv(12);
            else psg(20) <= z_ns xor p19_yv(12); end if;
            for k in 21 to 26 loop psg(k) <= psg(k - 1); end loop;
            p20_s <= p19_s;
            -- 21: msb
            p21_av <= p20_av; p21_ay <= p20_ay; p21_s <= p20_s;
            p21_mv <= f_msb(p20_av)(3 downto 0); p21_my <= f_msb(p20_ay)(3 downto 0);
            -- 22: normalise, ROM addresses
            v_n16 := shift_left(p21_av, 15 - to_integer(p21_mv)); p22_fv <= v_n16(14 downto 6); lg_a <= v_n16(14 downto 6);
            v_n11 := shift_left(p21_ay, 10 - to_integer(p21_my)); p22_fy <= v_n11(9 downto 1); lyy_a <= v_n11(9 downto 1);
            p22_mv <= p21_mv; p22_my <= p21_my; p22_s <= p21_s;
            -- 23: ROM ; 24: fabric
            p23_fv <= p22_fv; p23_fy <= p22_fy; p23_mv <= p22_mv; p23_my <= p22_my; p23_s <= p22_s;
            p24_cv <= lg_q; p24_cy <= lyy_q; p24_fv <= p23_fv; p24_fy <= p23_fy; p24_mv <= p23_mv; p24_my <= p23_my;
            p24_s <= p23_s;
            -- 25: log2 |c0 - r|, log2 |Y| (Q9)
            if z_c0x /= 0 then p25_lg <= shift_left(resize(p24_mv, 14), 9) + resize(p24_fv, 14) + resize(p24_cv, 14);
            else p25_lg <= (others => '0'); end if;
            p25_ly <= shift_left(resize(p24_my, 14), 9) + resize(p24_fy, 14) + resize(p24_cy, 14);
            p25_s <= p24_s;
            -- 26: log2 |psi| = log2 |R| + log2 |Y|
            p26_lp <= p25_s + signed(resize(p25_lg, 18)) + signed(resize(p25_ly, 18));
            -- 27: the camera (log2 |gain x ac|, sign, on) ; d = L psi - L cam
            p27_d <= resize(p26_lp, 19) - resize(s_lc2, 19);
            p27_lp <= p26_lp; p27_lc <= s_lc2; p27_sp <= psg(26); p27_sc <= s_csg; p27_con <= s_con;
            -- 28: the larger term, |d| -> F table address (same / opposite sign)
            --     (camera off: big = L psi and 'far', so stage 31 passes it through)
            if p27_d(18) = '0' then sgb(28) <= p27_sp; v_ad := unsigned(p27_d);
            else sgb(28) <= p27_sc; v_ad := unsigned(-p27_d); end if;
            if p27_d(18) = '0' or p27_con = '0' then p28_big <= p27_lp; else p28_big <= resize(p27_lc, 18); end if;
            if v_ad(18 downto 12) /= "0000000" or p27_con = '0' then p28_far <= '1'; else p28_far <= '0'; end if;
            ft_a <= (p27_sp xor p27_sc) & v_ad(11 downto 5);
            if p27_con = '0' then sgb(28) <= p27_sp; end if;
            for k in 29 to 37 loop sgb(k) <= sgb(k - 1); end loop;
            -- 29: ROM ; 30: fabric
            p29_big <= p28_big; p29_far <= p28_far;
            p30_f <= ft_q; p30_big <= p29_big; p30_far <= p29_far;
            -- 31: L = big + F (or L psi with the camera off) ; line store read (the pixel's group, the row above)
            if p30_far = '1' then p31_l <= p30_big;
            else p31_l <= p30_big + resize(p30_f, 18); end if;
            if av(30) = '1' then c30 <= c30 + 1; else c30 <= (others => '0'); end if;
            lst_ra <= c30(10 downto 2); p31_ix <= c30(10 downto 2);
            if c30(1 downto 0) = "00" then p31_g0 <= '1'; else p31_g0 <= '0'; end if;
            -- 32: level above the floor ; log2 |psi| for the gradient (Q5)
            p32_lev <= p31_l - 8192;
            if p31_l(17) = '1' then p32_lq <= (others => '0');
            elsif p31_l(16 downto 14) /= "000" then p32_lq <= (others => '1');
            else p32_lq <= unsigned(p31_l(13 downto 4)); end if;
            p32_g0 <= p31_g0; p32_ix <= p31_ix;
            -- 33: band phase product ; the line store data (fabric)
            if p32_lev(17) = '1' or p32_lev = 0 then v_lv := (others => '0'); pos(33) <= '0';
            elsif p32_lev(16 downto 13) /= "0000" then v_lv := (others => '1'); pos(33) <= '1';
            else v_lv := unsigned(p32_lev(12 downto 2)); pos(33) <= '1'; end if;
            p33_prod <= v_lv(10 downto 1) * z_bm;
            for k in 34 to 37 loop pos(k) <= pos(k - 1); end loop;
            lst_f <= lst_q;
            p33_lq <= p32_lq; p33_g0 <= p32_g0; p33_ix <= p32_ix;
            -- 34: phase (Q8 bands) ; |d log| across ; the group's values (this row, the row above)
            if pos(33) = '1' then p34_phi <= resize(p33_prod(16 downto 3), 14); else p34_phi <= (others => '0'); end if;
            --     (|d| in one's complement: one carry chain)
            v_d11 := resize(p33_lq, 11) - resize(p34_lq, 11);
            if av(34) = '0' then p34_dlx <= (others => '0');
            elsif v_d11(10) = '1' then p34_dlx <= not v_d11(9 downto 0);
            else p34_dlx <= v_d11(9 downto 0); end if;
            if p33_g0 = '1' then h_lqa <= unsigned(lst_f(9 downto 0)); h_lqc <= p33_lq; end if;
            p34_lq <= p33_lq; p34_g0 <= p33_g0; p34_ix <= p33_ix;
            -- 35: band, fraction ; |d log| down
            if p34_phi(13 downto 8) > 31 then p35_k <= (others => '1'); else p35_k <= p34_phi(12 downto 8); end if;
            p35_f <= p34_phi(7 downto 0);
            v_d11 := resize(h_lqc, 11) - resize(h_lqa, 11);
            if v_d11(10) = '1' then p35_dly <= not v_d11(9 downto 0); else p35_dly <= v_d11(9 downto 0); end if;
            p35_dlx <= p34_dlx; p35_lq <= p34_lq; p35_g0 <= p34_g0; p35_ix <= p34_ix;
            -- 36: |grad log psi| ~ max + min / 2 ; line store write (the group's first pixel)
            if p35_dlx >= p35_dly then v_mx := p35_dlx; v_mn := p35_dly; else v_mx := p35_dly; v_mn := p35_dlx; end if;
            p36_gl <= resize(v_mx, 11) + resize(v_mn(9 downto 1), 11);
            p36_k <= p35_k; p36_f <= p35_f;
            lst_we <= av(35) and p35_g0; lst_wa <= p35_ix; lst_wd <= "000000" & std_logic_vector(p35_lq);
            -- 37: edge softness class (per-field thresholds)
            if p36_gl >= z_thr(0) then p37_cl <= "000";
            elsif p36_gl >= z_thr(1) then p37_cl <= "001";
            elsif p36_gl >= z_thr(2) then p37_cl <= "010";
            elsif p36_gl >= z_thr(3) then p37_cl <= "011";
            elsif p36_gl >= z_thr(4) then p37_cl <= "100";
            else p37_cl <= "101"; end if;
            p37_k <= p36_k; p37_f <= p36_f;
            -- 38: soft staircase, fringe -> colouriser RAM address ; black (below the floor / off the lines)
            v_thr := to_unsigned(256, 9) - shift_right(to_unsigned(256, 9), to_integer(p37_cl));
            if resize(p37_f, 9) < v_thr then
                v_jj := "00";
            else
                v_rp := shift_left(resize(resize(p37_f, 9) - v_thr, 16), to_integer(p37_cl));
                if v_rp > 255 then v_jj := "11"; else v_jj := v_rp(7 downto 6); end if;
            end if;
            v_kk := p37_k; v_fz := '0';
            if p37_cl >= 2 and resize(p37_f, 10) >= to_unsigned(256, 10) - shift_right(to_unsigned(512, 10), to_integer(p37_cl)) then
                v_fz := '1';
                if p37_k >= 29 then v_kk := (others => '1'); else v_kk := p37_k + 2; end if;
            end if;
            ct_ra(7) <= sgb(37) and not s_mono; ct_ra(6 downto 2) <= v_kk; ct_ra(1 downto 0) <= v_jj;
            if pos(37) = '0' or (s_look = '1' and v_fz = '0') then bk(38) <= '1'; else bk(38) <= '0'; end if;
            for k in 39 to 40 loop bk(k) <= bk(k - 1); end loop;
            -- 39: RAM ; 40: fabric
            p40_c <= ct_q;
            -- 41: Colour (swap U / V, invert U, invert V) ; the ground (black / paper) ; black off the generated avid
            v_u8 := unsigned(p40_c(15 downto 8)); v_v8 := unsigned(p40_c(7 downto 0));
            if z_k5z(0) = '1' then v_sw := v_u8; v_u8 := v_v8; v_v8 := v_sw; end if;
            if z_k5z(1) = '1' then v_u8 := not v_u8; end if;
            if z_k5z(2) = '1' then v_v8 := not v_v8; end if;
            if av(40) = '0' then
                s_y41 <= C_KY; s_u41 <= C_KU; s_v41 <= C_KV;
            elsif bk(40) = '1' and s_paper = '1' then
                s_y41 <= C_PY; s_u41 <= C_PU; s_v41 <= C_PV;
            elsif bk(40) = '1' then
                s_y41 <= C_KY; s_u41 <= C_KU; s_v41 <= C_KV;
            else
                s_y41 <= unsigned(p40_c(23 downto 16)) & "10"; s_u41 <= v_u8 & "10"; s_v41 <= v_v8 & "10";
            end if;
            s_bah <= s_bah(6 downto 0) & av(40);
        end if;
    end process p_pix;

    ---------------------------------------------------------------------------
    -- Output conditioning: chroma [1 2 2 2 2 2 2 2 1]/16 (two adjacent 8-sums of
    -- the 8-bit samples, resynced to black once 8 blank samples are in), luma
    -- [1 2 1]/4 at the same centre, luma 13/16, the blanking gate
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_s : unsigned(11 downto 0);
        variable v_dl : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            yd(1) <= s_y41;
            for k in 2 to 5 loop yd(k) <= yd(k - 1); end loop;
            -- 42: chroma sums ; luma [1 2 1]
            if s_bah = "00000000" then
                s_bau <= to_unsigned(1024, 11); s_bav <= to_unsigned(1024, 11);
            else
                s_bau <= s_bau + s_u41(9 downto 2) - unsigned(s_fa(15 downto 8));
                s_bav <= s_bav + s_v41(9 downto 2) - unsigned(s_fa(7 downto 0));
            end if;
            s_baud <= s_bau; s_bavd <= s_bav;
            v_s := resize(yd(5), 12) + shift_left(resize(yd(4), 12), 1) + resize(yd(3), 12);
            s_y42 <= v_s(11 downto 2);
            -- 43: chroma out ; luma 13/16
            v_s := resize(s_bau, 12) + s_baud; s_u43 <= v_s(11 downto 2);
            v_s := resize(s_bav, 12) + s_bavd; s_v43 <= v_s(11 downto 2);
            if s_y42 > 64 then v_dl := s_y42 - 64; else v_dl := (others => '0'); end if;
            s_y43 <= s_y42 - shift_right(v_dl, 3) - shift_right(v_dl, 4);
            -- 44: blanking gate
            if av(43) = '1' then
                s_y44 <= s_y43; s_u44 <= s_u43; s_v44 <= s_v43;
            else
                s_y44 <= C_KY; s_u44 <= C_KU; s_v44 <= C_KV;
            end if;
            s_av44 <= av(43);
        end if;
    end process p_out;

    data_out.y       <= std_logic_vector(s_y44);
    data_out.u       <= std_logic_vector(s_u44);
    data_out.v       <= std_logic_vector(s_v44);
    data_out.hsync_n <= sr_o(0);
    data_out.vsync_n <= sr_o(1);
    data_out.field_n <= sr_o(2);
    data_out.avid    <= s_av44;

end architecture orbital;
